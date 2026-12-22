//! Offline replay through the same read-only recovery boundary and GPU decoder as Studio.
use depthlab_stereo::{
    gpu::Preview,
    tracking::{Recovery, Tracker, rectified},
};
use depthlab_usb::{
    Result,
    session::{self, Event},
};
use std::{
    fs::File,
    io::{BufWriter, Write},
    path::{Path, PathBuf},
    time::Instant,
};

#[test]
#[ignore = "Local single-take Rapid recording and calibration required"]
fn review_poses() -> Result<()> {
    let recipe = PathBuf::from(std::env::var_os("DEPTHLAB_REVIEW").unwrap());
    let dest = PathBuf::from(std::env::var_os("DEPTHLAB_REVIEW_OUT").unwrap());
    let name = std::env::var("DEPTHLAB_TRACE")?;
    let p = super::project::Project::load(&recipe)?;
    assert_eq!(p.takes.len(), 1);
    let path = &p.takes[0];
    let limit = p.prefixes.get(path).copied();
    let open = || crate::interrupted::open_take(path, limit);
    let mut gyro = vec![];
    let audit = session::parallel_take(
        open()?,
        limit,
        |_, e| {
            if let Event::Motion(m) = e {
                gyro.push((m.ticks, [m.axes[3], m.axes[4], m.axes[5]]));
            }
            Ok(())
        },
        |_| Ok(()),
    )?;
    crate::interrupted::verify_take(&audit, limit)?;
    let window = audit.mapping_start() as usize..audit.mapping_end() as usize;
    let m = crate::depth::model(&Path::new(env!("CARGO_MANIFEST_DIR")).join("../.."))?;
    let mut out = BufWriter::new(File::create_new(dest.join(name))?);
    let mut tracker = Tracker::default();
    tracker.recovery = Recovery::Guarded;
    let mut detail = Preview::detailed()?;
    let mut zero = crate::zero::Zero::default();
    let mut last = None;
    let mut ordinal = 0;
    let mut colors = std::collections::BTreeMap::new();
    let mut published = 0;
    let dropout = std::env::var_os("DEPTHLAB_DROPOUT").is_some();
    let start = Instant::now();
    let report = crate::rebuild::decode(
        open()?,
        limit,
        &m,
        window,
        true,
        |pair, prep| {
            let tick = pair.left.tick;
            let n = ordinal;
            ordinal += 1;
            zero.observe(n, tick, &gyro);
            if let Some((ct, _)) = pair.color.as_ref() {
                *colors.entry(tick.wrapping_sub(*ct) as i32).or_insert(0) += 1;
            }
            let Some((planes, mut pts)) = prep else {
                return Ok(());
            };
            if (2500..4000).contains(&pts.len()) {
                let more = detail.borrowed(&m, &planes)?;
                if crate::scan::agrees(&m, &pts, &more) {
                    pts = more;
                }
            }
            // Two missing stereo intervals. Raw timestamps, motion and all other
            // measurements are preserved. Never synthesize a return pose.
            if dropout && ((800..816).contains(&n) || (2600..2624).contains(&n)) {
                pts.clear();
            }
            let begin = Instant::now();
            let cloud = rectified(&m, &pts);
            let spin = last.replace(tick).and_then(|s| zero.step(&gyro, s, tick));
            let fix = if cloud.len() >= 4000 {
                tracker.verified(depthlab_stereo::tracking::Observation {
                    tick,
                    model: &m,
                    points: &pts,
                    cloud: &cloud,
                    images: &planes,
                    spin,
                    color: pair.color.as_ref().map(|(t, y)| (*t, y.as_slice())),
                })
            } else {
                if cloud.len() >= 2500 {
                    tracker.sparse_hint(&cloud, spin);
                } else {
                    tracker.missing(spin);
                }
                None
            };
            let us = begin.elapsed().as_micros();
            write!(
                out,
                "{n},{tick},{us},{},{}",
                pts.len(),
                tracker.constraint().0
            )?;
            if let Some(f) = fix {
                published += 1;
                let t = f.pose.translation.vector;
                let q = f.pose.rotation.quaternion();
                write!(
                    out,
                    ",{},{},{},{},{},{},{}",
                    t.x, t.y, t.z, q.i, q.j, q.k, q.w
                )?;
            } else {
                write!(out, ",,,,,,,")?;
            }
            let [x, y, z] = spin.unwrap_or([f32::NAN; 3]);
            write!(out, ",{x},{y},{z}")?;
            let a = if pts.len() >= 4000 {
                tracker.assessment()
            } else {
                Default::default()
            };
            for v in a.axes {
                write!(out, ",{v}")?;
            }
            write!(out, ",{},{},{}", a.ratio, a.ir, a.color_links)?;
            for v in a.slip.iter().chain(a.correction.iter()) {
                write!(out, ",{v}")?;
            }
            writeln!(
                out,
                ",{},{},{},{}",
                a.gyro_error.unwrap_or(f32::NAN),
                u8::from(a.held),
                u8::from(a.ambiguous),
                u8::from(a.recovered)
            )?;
            Ok(())
        },
        |_| Ok(()),
    )?;
    crate::interrupted::verify_take(&report, limit)?;
    println!(
        "{} pairs, {published} published, {:?}, color dt {colors:?}",
        ordinal,
        start.elapsed()
    );
    out.flush()?;
    Ok(())
}

#[test]
#[ignore = "Uses a local project and writes a new private comparison surface"]
fn review_guarded_mesh() -> Result<()> {
    let recipe = PathBuf::from(std::env::var_os("DEPTHLAB_REVIEW").unwrap());
    let mut project = crate::project::Project::load(&recipe)?;
    assert!(!project.hybrid && !project.auto && project.layout.is_none());
    project.recovery = Recovery::Guarded;
    let dest = PathBuf::from(std::env::var_os("DEPTHLAB_REVIEW_OUT").unwrap())
        .join(std::env::var("DEPTHLAB_TRIAL")?);
    std::fs::create_dir(&dest)?;
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let (msg, _) = crate::scan::reconstruct(&root, &project, &dest.join("trial.ply"), false)?;
    println!("{msg}");
    Ok(())
}

#[test]
#[ignore = "Needs a standard comparison surface and private recording"]
fn review_guarded_detail() -> Result<()> {
    let recipe = PathBuf::from(std::env::var_os("DEPTHLAB_REVIEW").unwrap());
    let p = crate::project::Project::load(&recipe)?;
    let dest = PathBuf::from(std::env::var_os("DEPTHLAB_REVIEW_OUT").unwrap())
        .join(std::env::var("DEPTHLAB_TRIAL")?);
    let root = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .canonicalize()?;
    let take = &p.takes[0];
    let mesh = crate::detail::controlled(
        &root,
        take,
        &dest.join("trial.poses.csv"),
        &dest.join("trial.detail"),
        crate::detail::Job {
            limit: p.prefixes.get(take).copied(),
            source: None,
            quality: Default::default(),
            standard_pitch: p.voxel,
        },
        &std::sync::atomic::AtomicBool::new(false),
        Default::default(),
    )?;
    println!(
        "{} vertices, {} triangles",
        mesh.vertices.len(),
        mesh.faces.len()
    );
    Ok(())
}
