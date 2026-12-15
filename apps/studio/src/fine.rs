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
    let cols: Vec<_> = line.split(',').collect();
    if cols.len() < 16
        || cols[0].parse::<u32>()? != id
        || cols[1].parse::<u32>()? != tick
        || cols[15] != "1"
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
pub struct Settings {
    pub stride: usize,
    pub plane: Option<[f32; 6]>,
    pub relief: bool,
    pub photo: Option<u32>,
}
pub fn run(root: &Path, args: &[String], adaptive: bool, relief: bool) -> Result<()> {
    let (args, photo) = match args {
        [head @ .., key, id] if key == "--photo" && relief => (head, Some(id.parse()?)),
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
            "--fine, --relief or --refine TAKE.dlfr TAKE.poses.csv NEW.ply PITCH MIB STRIDE X0 X1 Y0 Y1 Z0 Z1 [CX CY CZ NX NY NZ] [--photo ID for relief]".into(),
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
        stride,
        plane,
        relief,
        photo,
    } = settings;
    let dims = region.shape()?;
    if out.extension().is_none_or(|x| x != "ply")
        || ["ply", "png", "fine.txt", "photo.ply"]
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
    let model = super::depth::model(root)?;
    let mut native = Native::new(&model, region)?;
    if let Some(a) = plane {
        native.orient(a)?
    }
    let mut pairs = super::live::Pairer::default();
    let mut accepted = 0usize;
    let mut info = format!("crop {region:?} shape {dims:?} stride {stride} plane {plane:?}\n");
    println!("{info}");
    let start = std::time::Instant::now();
    let mut color = super::photo::Frame::default();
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
                    if native.frames == 1 || native.frames.is_multiple_of(50) {
                        let (cloud, sigma) = native.inspect(&model)?;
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
    let count = native.frames;
    let (mesh, stats) = native.surface(relief)?;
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
    mesh.save(out)?;
    let mut scene = super::scan::render(mesh);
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
    let s = "1,9,5000,ok,100,0,1,2,3,0,0,0,1,,,1";
    assert_eq!(row(s, 1, 9).unwrap().unwrap().translation.vector.z, 3.);
    assert!(row(s, 1, 10).is_err());
    assert!(row(s, 2, 9).is_err());
    assert!(row(&s.replace(",,,1", ",,,2"), 1, 9).is_err());
    assert!(row(&s.replace("1,2,3", "NaN,2,3"), 1, 9).is_err());
    assert!(row(&s.replace("0,0,0,1", "0,0,0,0"), 1, 9).is_err());
    assert!(row(&s.replace("ok", "lost"), 1, 9).unwrap().is_none());
}
