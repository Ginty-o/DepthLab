//! Calibrated RGB-D observations for offline feature checks. No pose input to projection.
use depthlab_stereo::{
    gpu::Preview,
    tracking::{Pose, rectified},
};
use depthlab_usb::{
    Result,
    session::{self, Event},
};
use std::{
    collections::BTreeMap,
    fs::File,
    io::{BufWriter, Write},
    path::Path,
};
pub fn run(root: &Path, take: &Path, poses: &Path, out: &Path, with_motion: bool) -> Result<()> {
    collect(root, take, poses, out, with_motion, None, None)
}

type Packet = (super::live::Pair, Pose);

/// Decode the recording once. A short bounded queue overlaps rectification
/// with motion and color extraction without retaining a second copy of a take.
pub fn detail_inputs(
    root: &Path,
    take: &Path,
    poses: &Path,
    out: &Path,
    rays: &Path,
    matched: Option<(&Path, super::precompute::Cache)>,
    cancel: &std::sync::atomic::AtomicBool,
) -> Result<()> {
    let ready = matched
        .as_ref()
        .map(|(path, _)| path.with_extension("ready"));
    let model = super::depth::model(root)?;
    let (tx, rx) = std::sync::mpsc::sync_channel::<Packet>(4);
    std::thread::scope(|scope| {
        let worker = scope.spawn(move || {
            let job = || -> Result<()> {
                if let Some((path, cache)) = matched {
                    return super::dense::stream(&model, rx, rays, path, cache);
                }
                let mut writer = super::rays::Writer::new(&model, rays)?;
                for (pair, pose) in rx {
                    writer.add(&model, &pair, pose)?;
                }
                writer.finish()
            };
            job().map_err(|e| e.to_string())
        });
        let result = collect(root, take, poses, out, true, Some((tx, cancel)), None);
        let written = worker.join().map_err(|_| "Stereo input worker stopped")?;
        written?;
        result?;
        if let Some(path) = ready {
            File::create_new(path)?.sync_all()?;
        }
        Ok(())
    })
}

fn collect(
    root: &Path,
    take: &Path,
    poses: &Path,
    out: &Path,
    with_motion: bool,
    dense: Option<(
        std::sync::mpsc::SyncSender<Packet>,
        &std::sync::atomic::AtomicBool,
    )>,
    limit: Option<session::Prefix>,
) -> Result<()> {
    let mut seen = 0usize;
    let m = super::depth::model(root)?;
    let mut gpu = Preview::detailed()?;
    let csv = std::fs::read_to_string(poses)?;
    let mut rows = csv.lines().skip(1);
    let mut pairs = super::live::Pairer::default();
    // Stream selected exposures to the new private directory. Publish the
    // manifest only when the complete recording and clock offsets verify.
    let wanted: std::collections::BTreeSet<u32> = csv
        .lines()
        .skip(1)
        .filter_map(|l| l.split(',').nth(16)?.parse().ok())
        .collect();
    let mut matched = std::collections::BTreeSet::new();
    let mut times = BTreeMap::new();
    let mut links = vec![];
    let view = m.view(Pose::identity());
    std::fs::create_dir(out)?;

    let mut samples = vec![];
    let report = session::parallel_take(
        super::interrupted::open_take(take, limit)?,
        limit,
        |_, e| {
            if with_motion && let Event::Motion(m) = &e {
                samples.push((m.ticks, m.axes));
            }
            if let Event::Usb(f) = e {
                if f.channel == 2 {
                    if times.insert(f.id, f.ticks).is_some() {
                        return Err("duplicate texture id".into());
                    }
                    if wanted.contains(&f.id) {
                        File::create_new(out.join(format!("{}.nv12", f.id)))?
                            .write_all(f.packet.get(64..64 + 3456000).ok_or("short NV12 frame")?)?;
                    }
                }
                if let Some(p) = pairs.accept(f)? {
                    let row = rows.next().ok_or("short poses")?;
                    let pose = super::fine::row(row, p.left.id, p.left.tick)?;
                    if dense.is_some() && pose.is_none() {
                        return Ok(());
                    }
                    if let Some(id) = row.split(',').nth(16).filter(|v| !v.is_empty())
                        && row.split(',').nth(3) != Some("control")
                    {
                        let id: u32 = id.parse()?;
                        let t = p.left.tick;
                        if !matched.insert(id) {
                            return Err("ambiguous texture pose".into());
                        }
                        let points = gpu.compute(&m, &p.left.data, &p.right.data)?;
                        let mut file =
                            BufWriter::new(File::create_new(out.join(format!("{id}.xyz")))?);
                        for (point, v) in points.iter().zip(rectified(&m, &points)) {
                            if let Some([x, y, _]) = m.texture_pixel(&view, point.xyz) {
                                for a in [x, y, v.x, v.y, v.z, point.confidence] {
                                    file.write_all(&a.to_le_bytes())?
                                }
                            }
                        }
                        file.flush()?;
                        links.push((p.left.id, t, id));
                    }
                    if let (Some((tx, cancel)), Some(pose)) = (&dense, pose) {
                        seen += 1;
                        if (seen - 1).is_multiple_of(12) {
                            if cancel.load(std::sync::atomic::Ordering::Acquire)
                                || out
                                    .parent()
                                    .is_some_and(|dir| dir.join("cancel.request").exists())
                            {
                                return Err("Detail cancelled".into());
                            }
                            tx.send((p, pose))
                                .map_err(|_| "Cannot write rectified stereo input")?;
                        }
                    }
                }
            }
            Ok(())
        },
        |_| Ok(()),
    )?;
    super::interrupted::verify_take(&report, limit)?;
    if !report.link.is_some_and(session::Link::rapid) || rows.next().is_some() {
        return Err("require matching Rapid pose table".into());
    }
    if with_motion {
        write_motion(&out.join("motion.csv"), &samples)?;
    }
    let mut meta = BufWriter::new(File::create_new(out.join("frames.csv"))?);
    writeln!(meta, "id,tick,color,dt")?;
    let mut count = 0;
    let mut offsets = BTreeMap::<i32, usize>::new();
    for (pair, t, id) in links {
        if let Some(u) = times.get(&id) {
            let dt = u.wrapping_sub(t) as i32;
            *offsets.entry(dt).or_default() += 1;
            if dt.unsigned_abs() <= 25 {
                writeln!(meta, "{pair},{t},{id},{dt}")?;
                count += 1;
            }
        }
    }
    meta.flush()?;
    println!("{count} synchronized exposures out of {}", times.len());
    let outside = offsets
        .iter()
        .filter(|(dt, _)| dt.unsigned_abs() > 25)
        .map(|(_, n)| n)
        .sum::<usize>();
    println!(
        "Color minus stereo offsets (100 us ticks, limit +/-25) {offsets:?}, {outside} outside timing window"
    );
    Ok(())
}

pub fn landmarks(dir: &Path, out: &Path) -> Result<()> {
    use depthlab_stereo::tracking::landmarks::View;
    let mut archive = vec![];
    let mut file = BufWriter::new(File::create_new(out)?);
    writeln!(file, "i,j,ti,tj,px,py,pz,qx,qy,qz,rms")?;
    let mut n = 0;
    let mut long = 0;
    for row in std::fs::read_to_string(dir.join("frames.csv"))?
        .lines()
        .skip(1)
    {
        let mut cols = row.split(',');
        let id = cols.next().ok_or("id")?.parse::<u32>()?;
        let tick = cols.next().ok_or("tick")?.parse::<u32>()?;
        let color = cols.next().ok_or("color")?.parse::<u32>()?;
        let img = std::fs::read(dir.join(format!("{color}.nv12")))?;
        let xyz = std::fs::read(dir.join(format!("{color}.xyz")))?;
        if !xyz.len().is_multiple_of(24) {
            return Err("invalid ray buffer".into());
        }
        let rays = xyz.chunks_exact(24).map(|r| {
            std::array::from_fn(|i| f32::from_le_bytes(r[i * 4..i * 4 + 4].try_into().unwrap()))
        });
        let v = View::extract(img.get(..1920 * 1200).ok_or("missing luma")?, rays)
            .ok_or("bad frame")?;
        if v.coverage < 3 || v.len() < 15 {
            continue;
        }
        for &(i, ti, ref old) in &archive {
            if let Some(link) = v.register(old) {
                n += 1;
                if id > i + 120 {
                    long += 1;
                }
                for (p, q) in link.pairs {
                    writeln!(
                        file,
                        "{i},{id},{ti},{tick},{},{},{},{},{},{},{}",
                        p.x, p.y, p.z, q.x, q.y, q.z, link.rms
                    )?;
                }
            }
        }
        if archive.len() >= 48 {
            archive.remove(1);
        }
        archive.push((id, tick, v));
    }
    file.flush()?;
    println!(
        "{} retained views, {n} links, {long} revisits",
        archive.len()
    );
    Ok(())
}

/// Export measured samples only after the raw take verifies. Keep device axes and ticks.
pub fn motion(take: &Path, out: &Path) -> Result<()> {
    let mut samples = vec![];
    let report = session::replay(File::open(take)?, |_, e| {
        if let Event::Motion(m) = e {
            samples.push((m.ticks, m.axes));
        }
        Ok(())
    })?;
    report.verify()?;
    if !report.link.is_some_and(session::Link::rapid) || samples.is_empty() {
        return Err("expected a Rapid take with motion".into());
    }
    write_motion(out, &samples)
}
fn write_motion(out: &Path, samples: &[(u32, [i16; 6])]) -> Result<()> {
    if samples.is_empty() {
        return Err("missing IMU samples".into());
    }
    let mut f = BufWriter::new(File::create_new(out)?);
    writeln!(f, "tick,ax,ay,az,gx,gy,gz")?;
    for (tick, v) in samples {
        writeln!(
            f,
            "{tick},{},{},{},{},{},{}",
            v[0], v[1], v[2], v[3], v[4], v[5]
        )?;
    }
    f.flush()?;
    Ok(())
}

#[test]
#[ignore = "Requires a private single-take project and its calibrated cameras"]
fn review_rgbd() -> Result<()> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let recipe = std::path::PathBuf::from(std::env::var_os("DEPTHLAB_REVIEW").unwrap());
    let dest = std::path::PathBuf::from(std::env::var_os("DEPTHLAB_REVIEW_OUT").unwrap());
    let p = super::project::Project::load(&recipe)?;
    assert_eq!(p.takes.len(), 1);
    let take = &p.takes[0];
    let out = dest.join("color");
    collect(
        &root,
        take,
        &recipe.with_extension("poses.csv"),
        &out,
        true,
        None,
        p.prefixes.get(take).copied(),
    )?;
    landmarks(&out, &dest.join("native.csv"))
}
