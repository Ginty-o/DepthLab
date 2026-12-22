//! Reuse only verified, accepted single-take poses. The ROI is expressed in exported coordinates.
use depthlab_stereo::{
    native::{Native, Region},
    tracking::Pose,
};
use depthlab_usb::{
    Result,
    session::{self, Event},
};
use std::{fs::File, io::Write, path::Path};

pub(super) fn row(line: &str, id: u32, tick: u32) -> Result<Option<Pose>> {
    row_for_take(line, id, tick, 1)
}
pub(super) fn row_for_take(line: &str, id: u32, tick: u32, take: usize) -> Result<Option<Pose>> {
    let cols: Vec<_> = line.split(',').collect();
    if cols.len() < 16
        || cols[0].parse::<u32>()? != id
        || cols[1].parse::<u32>()? != tick
        || cols[15].parse::<usize>()? != take
    {
        return Err("pose file is not for this single recording".into());
    }
    match cols[3] {
        "control" | "lost" | "weak" => return Ok(None),
        "ok" => (),
        _ => return Err("unknown pose status".into()),
    }
    let vals = cols[6..13]
        .iter()
        .map(|x| x.parse::<f32>())
        .collect::<std::result::Result<Vec<_>, _>>()?;
    if !vals.iter().all(|x| x.is_finite())
        || (vals[3..].iter().map(|x| x * x).sum::<f32>() - 1.).abs() > 0.001
    {
        return Err("invalid pose".into());
    }
    let mut p = Pose::identity();
    p.translation.vector.copy_from_slice(&vals[..3]);
    p.rotation = depthlab_stereo::native::rotation([vals[3], vals[4], vals[5], vals[6]]);
    Ok(Some(p))
}
pub(super) fn texture_ids(csv: &str) -> Vec<u32> {
    csv.lines()
        .skip(1)
        .filter_map(|line| {
            let mut c = line.split(',');
            if c.nth(3)? != "ok" || c.nth(11)? != "1" {
                return None;
            }
            let id = c.next()?.parse().ok()?;
            (c.next()?.parse::<i32>().ok()?.unsigned_abs() <= 25).then_some(id)
        })
        .collect()
}
pub struct Settings {
    pub dual: Option<bool>,
    pub hq: bool,
    pub stride: usize,
    pub plane: Option<[f32; 6]>,
    pub relief: bool,
    pub photo: Option<u32>,
}
pub fn run(root: &Path, args: &[String], mode: &str) -> Result<()> {
    let dual = mode.starts_with("--dual").then_some(mode == "--dual");
    let hq = dual.is_some() || mode == "--hq";
    let adaptive = mode != "--fine";
    let relief = mode == "--relief";
    let (args, photo) = match args {
        [head @ .., key, id] if key == "--photo" && (relief || hq) => (head, Some(id.parse()?)),
        _ => (args, None),
    };
    let (args, plane) = if args.len() == 18 {
        let mut values = [0.; 6];
        for (a, b) in values.iter_mut().zip(&args[12..]) {
            *a = b.parse::<f32>()?
        }
        (&args[..12], Some(values))
    } else {
        (args, None)
    };
    let [
        take,
        poses,
        out,
        pitch,
        budget,
        stride,
        x0,
        x1,
        y0,
        y1,
        z0,
        z1,
    ] = args
    else {
        return Err(
            "--fine, --relief, --hq or --refine TAKE.dlfr TAKE.poses.csv NEW.ply PITCH MIB STRIDE X0 X1 Y0 Y1 Z0 Z1 [CX CY CZ NX NY NZ] [--photo ID for relief or HQ]".into(),
        );
    };
    let region = Region {
        min: [x0.parse()?, y0.parse()?, z0.parse()?],
        max: [x1.parse()?, y1.parse()?, z1.parse()?],
        pitch: pitch.parse()?,
        budget_mib: budget.parse()?,
        adaptive,
    };

    let stride = stride.parse::<usize>()?;
    if stride == 0 {
        return Err("stride must be positive".into());
    }
    build(
        root,
        Path::new(take),
        Path::new(poses),
        Path::new(out),
        region,
        Settings {
            dual,
            hq,
            stride,
            plane,
            relief,
            photo,
        },
        &Default::default(),
    )
    .map(drop)
}
pub fn build(
    root: &Path,
    take: &Path,
    poses: &Path,
    out: &Path,
    region: Region,
    settings: Settings,
    progress: &std::sync::atomic::AtomicUsize,
) -> Result<super::viewport::Scene> {
    let Settings {
        dual,
        hq,
        stride,
        plane,
        relief,
        photo,
    } = settings;
    if dual.is_some() && (plane.is_some() || relief) {
        return Err("dual requires a native XYZ box without relief".into());
    }
    let dims = region.dimensions(dual.is_none())?;
    let mut grid = depthlab_stereo::oriented::Grid::default();
    let mut sparse = dual
        .map(|_| depthlab_reconstruction::Field::new(region.pitch, region.budget_mib))
        .transpose()?;
    if out.extension().is_none_or(|x| x != "ply")
        || [
            "ply",
            "png",
            "fine.txt",
            "photo.ply",
            "smooth.ply",
            "support.png",
            "open.png",
        ]
        .iter()
        .any(|s| out.with_extension(s).exists())
    {
        return Err("choose a new PLY stem".into());
    }
    let csv = std::fs::read_to_string(poses)?;
    let mut rows = csv.lines();
    if !rows.next().is_some_and(|h| {
        h.split(',').take(16).eq(
            "id,tick,points,status,support,rms,tx,ty,tz,qx,qy,qz,qw,imu_before,imu_after,take"
                .split(','),
        )
    }) {
        return Err("invalid pose header".into());
    }
    if hq && photo.is_some_and(|id| !texture_ids(&csv).contains(&id)) {
        return Err("choose an accepted texture ID within 2.5 ms of stereo".into());
    }
    let model = super::depth::model(root)?;
    let mut native = Native::new(
        &model,
        if dual.is_some() {
            Region {
                min: [0.; 3],
                max: [4.; 3],
                pitch: 1.,
                budget_mib: 1,
                adaptive: false,
            }
        } else {
            region
        },
    )?;
    if hq {
        native.use_layers()?;
    }
    if let Some(a) = plane {
        native.orient(a)?
    }
    let mut pairs = super::live::Pairer::default();
    let mut accepted = 0usize;
    let mut info =
        format!("crop {region:?} shape {dims:?} stride {stride} hq {hq} plane {plane:?}\n");
    println!("{info}");
    let start = std::time::Instant::now();
    let mut color = super::photo::Frame::default();
    let mut audit = [0; 7];
    let report = session::replay(File::open(take)?, |_, e| {
        let Event::Usb(f) = e else { return Ok(()) };
        if f.channel == 2 && photo == Some(f.id) {
            color.capture(f.ticks, f.packet)?;
        }
        if let Some(p) = pairs.accept(f)? {
            let line = rows.next().ok_or("truncated poses")?;
            let pose = row(line, p.left.id, p.left.tick)?;
            if let (Some(id), Some(pos)) = (photo, pose)
                && line.split(',').nth(16).and_then(|s| s.parse::<u32>().ok()) == Some(id)
            {
                color.match_pose(p.left.tick, pos)?;
            }
            if let Some(pose) = pose {
                accepted += 1;
                if (accepted - 1).is_multiple_of(stride) {
                    let coarse = native.add(&model, &p.left.data, &p.right.data, pose)?;
                    progress.store(native.frames, std::sync::atomic::Ordering::Relaxed);
                    let log = native.frames == 1 || native.frames.is_multiple_of(50);
                    if log || sparse.is_some() {
                        let (cloud, sigma) =
                            native.inspect_crop(&model, Some((pose, region)), &mut audit)?;
                        if let Some(field) = sparse.as_mut() {
                            let eye = model.native_eye(pose);
                            let mut points = grid
                                .observations(&model, pose, &cloud, region.min, region.max)
                                .into_iter()
                                .filter_map(|o| {
                                    depthlab_reconstruction::Surfel::from_ray(
                                        eye,
                                        o.xyz,
                                        o.normal,
                                        o.confidence,
                                    )
                                })
                                .collect::<Vec<_>>();
                            field.integrate(model.native_eye(pose), &mut points)?;
                        }
                        if !log {
                            return Ok(());
                        }
                        let line = format!(
                            "view {} pair {} coarse {coarse} native {} depth_noise_proxy_p10_50_90 {sigma:.4?}\n",
                            native.frames,
                            p.left.id,
                            cloud.len()
                        );
                        print!("{line}");
                        info += &line;
                    }
                }
            }
        }
        Ok(())
    })?;
    report.verify()?;
    if !report.link.is_some_and(session::Link::rapid) || rows.next().is_some() {
        return Err("single Rapid recording required".into());
    }
    info += &format!(
        "middle-slice probes [out, no seed, no left match, no right match, disagreement, local reject, supported] {audit:?}\n"
    );
    let count = native.frames;
    let mut support = None;
    let (mesh, stats) = if let Some(field) = sparse {
        let o = field.extract(dual.unwrap_or(false))?;
        let stats = format!(
            "sparse nodes {} competing {} coarsened {}\n",
            o.nodes, o.competing, o.coarsened
        );
        support = Some(o.confidence);
        (
            depthlab_stereo::tracking::Mesh {
                vertices: o.vertices,
                faces: o.faces,
            },
            stats,
        )
    } else {
        native.surface(relief)?
    };
    info += &stats;
    info += &format!(
        "{count}/{accepted} views, {} vertices, {} triangles, {:.2}s\n",
        mesh.vertices.len(),
        mesh.faces.len(),
        start.elapsed().as_secs_f32()
    );
    if let Some(id) = photo {
        let visible = color.save(&model, &mesh, &out.with_extension("photo.ply"))?;
        info += &format!(
            "Texture frame {id} projected on {visible} vertices. Gray means no sample. Approximate alignment only.\n"
        );
    }
    if hq {
        let edges = if photo.is_some() {
            color.boundaries(&model, &mesh)?
        } else {
            vec![false; mesh.vertices.len()]
        };
        let smoothed = mesh.fair_protected(region.pitch, |i| edges[i]);
        let moved = mesh
            .vertices
            .iter()
            .zip(&smoothed.vertices)
            .filter(|(a, b)| a != b)
            .count();
        info += &format!(
            "color pins {} moved {moved} max bound {:.4} mm in separate smooth.ply\n",
            edges.iter().filter(|&&x| x).count(),
            region.pitch * 0.25
        );
        smoothed.save(&out.with_extension("smooth.ply"))?;
    }
    mesh.save(out)?;
    let mut scene = super::scan::render(mesh);
    if let Some(values) = support {
        scene.set_support(&values);
        super::depth::save_image(&mut scene, &out.with_extension("support.png"))?;
        scene.show_open();
        super::depth::save_image(&mut scene, &out.with_extension("open.png"))?;
        scene.reset_mode();
    }
    if let Some([x, y, z, ..]) = plane {
        let r = region
            .min
            .into_iter()
            .chain(region.max)
            .map(f32::abs)
            .fold(0., f32::max)
            * 1.42;
        scene.frame_region([x - r, y - r, z - r], [x + r, y + r, z + r]);
    } else {
        scene.frame_region(region.min, region.max);
    }
    super::depth::save_image(&mut scene, &out.with_extension("png"))?;
    File::create_new(out.with_extension("fine.txt"))?.write_all(info.as_bytes())?;
    println!("{info}");
    Ok(scene)
}
#[test]
fn exact_pose() {
    assert_eq!(
        texture_ids(
            "header\n1,9,1,ok,0,0,0,0,0,0,0,0,1,,,1,7,-25\n1,9,1,ok,0,0,0,0,0,0,0,0,1,,,1,8,26\n1,9,1,lost,0,0,0,0,0,0,0,0,1,,,1,9,1"
        ),
        vec![7]
    );
    let s = "1,9,5000,ok,100,0,1,2,3,0,0,0,1,,,1";
    assert_eq!(row(s, 1, 9).unwrap().unwrap().translation.vector.z, 3.);
    assert!(row(s, 1, 10).is_err());
    assert!(row(s, 2, 9).is_err());
    assert!(row(&s.replace(",,,1", ",,,2"), 1, 9).is_err());
    assert!(row(&s.replace("1,2,3", "NaN,2,3"), 1, 9).is_err());
    assert!(row(&s.replace("0,0,0,1", "0,0,0,0"), 1, 9).is_err());
    assert!(row(&s.replace("ok", "lost"), 1, 9).unwrap().is_none());
}
