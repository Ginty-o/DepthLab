//! Replay the long markerless return fixture without starting Studio or USB.
use depthlab_stereo::{
    gpu::Preview,
    tracking::{Pose, Recovery, Tracker, rectified},
};
use depthlab_usb::{
    Result,
    session::{self, Event},
};
use std::{
    fs::File,
    io::{BufWriter, Write},
    path::Path,
    time::Instant,
};

#[test]
#[ignore = "requires calibrated GPU and private E164 return recording"]
fn markerless_return_fixture() -> Result<()> {
    let input = std::env::var("DEPTHLAB_RETURN_FIXTURE")?;
    let mut out = BufWriter::new(File::create_new(std::env::var("DEPTHLAB_RETURN_TRACE")?)?);
    let m = crate::depth::model(&Path::new(env!("CARGO_MANIFEST_DIR")).join("../.."))?;
    let mut gyro = Vec::new();
    let audit = session::parallel(
        File::open(&input)?,
        |_, e| {
            if let Event::Motion(f) = e {
                gyro.push((f.ticks, [f.axes[3], f.axes[4], f.axes[5]]));
            }
            Ok(())
        },
        |_| Ok(()),
    )?;
    audit.verify()?;
    let window = audit.mapping_start() as usize..audit.mapping_end() as usize;
    println!(
        "mapping {window:?} stereo {} imu {}",
        audit.frames[1],
        gyro.len()
    );
    let mut detail = Preview::detailed()?;
    let mut t = Tracker::default();
    t.recovery = Recovery::Map;
    t.new_take();
    let mut zero = crate::zero::Zero::default();
    let mut n = 0;
    let mut prev = None;
    let mut last: Option<Pose> = None;
    let mut trials = Vec::new();
    let mut follow = Vec::new();
    let mut continued = 0;
    let mut jumps = 0;
    assert_eq!(window, 35..3777);
    assert_eq!(audit.frames[1], 3822);
    assert_eq!(gyro.len(), 79410);
    let mut saved: Vec<(
        usize,
        Vec<nalgebra::Vector3<f32>>,
        depthlab_stereo::gpu::Rectified,
        Pose,
    )> = Vec::new();
    let mut masked = Vec::new();
    let mut returns = Vec::new();
    let mut times = Vec::new();
    let mut gap = None;
    let mut losses = vec![];
    let mut legacy = Tracker::default();
    legacy.recovery = Recovery::Adaptive;
    legacy.new_take();
    let mut old_returns = 0;
    let mut old_trials = Vec::new();
    let mut old_masked = Vec::new();
    let mut heading = nalgebra::UnitQuaternion::<f32>::identity();
    writeln!(
        out,
        "pair,points,keys,features,candidates,tracked,us,spin,gyro_drift,tx,ty,tz,rx,ry,rz,rms"
    )?;
    let report = crate::rebuild::decode(
        File::open(&input)?,
        None,
        &m,
        window.clone(),
        false,
        |pair, prep| {
            let i = n;
            n += 1;
            let tick = pair.left.tick;
            zero.observe(i, tick, &gyro);
            let Some((planes, mut pts)) = prep else {
                return Ok(());
            };
            if (2500..4000).contains(&pts.len()) {
                let more = detail.borrowed(&m, &planes)?;
                if crate::scan::agrees(&m, &pts, &more) {
                    pts = more;
                }
            }
            let cloud = rectified(&m, &pts);
            let spin = prev.and_then(|p| zero.step(&gyro, p, tick));
            prev = Some(tick);
            let v = nalgebra::Vector3::from(spin.unwrap_or_default());
            heading *= nalgebra::UnitQuaternion::from_scaled_axis(v);
            if i < 1538 {
                assert!(
                    legacy
                        .natural(&cloud, &planes, m.baseline as f32, spin)
                        .is_some()
                );
            }
            if i == 1538 {
                for frames in [8, 38, 120] {
                    trials.push((frames, t.clone()));
                    old_trials.push((frames, legacy.clone()));
                }
                // Test previously mapped views after an arbitrary gap without
                // a usable gyro chain. The rig was moved to a different view.
                for (frame, cloud, planes, expected) in &saved {
                    let mut old = legacy.clone();
                    for _ in 0..40 {
                        old.missing(None);
                    }
                    old_returns += usize::from(
                        old.natural(cloud, planes, m.baseline as f32, None)
                            .is_some(),
                    );
                    let mut other = t.clone();
                    for _ in 0..40 {
                        other.missing(None);
                    }
                    let now = Instant::now();
                    let found = other.natural(cloud, planes, m.baseline as f32, None);
                    let us = now.elapsed().as_micros();
                    let error = found.map(|f| {
                        let d: Pose = f.pose.inverse() * *expected;
                        (d.translation.vector.norm(), d.rotation.angle().to_degrees())
                    });
                    returns.push((*frame, error, other.return_stats().1, us));
                }
            }
            old_trials.retain_mut(|(frames, other)| {
                let first = 1538 + *frames;
                if i < first {
                    other.missing(spin);
                    return true;
                }
                if other
                    .natural(&cloud, &planes, m.baseline as f32, spin)
                    .is_some()
                {
                    old_masked.push((*frames, i - first));
                    false
                } else {
                    i - first < 19
                }
            });
            let now = Instant::now();
            let fix = if cloud.len() >= 4000 {
                t.natural(&cloud, &planes, m.baseline as f32, spin)
            } else {
                if t.accepted > 0 {
                    t.sparse_hint(&cloud, spin);
                }
                None
            };
            let us = now.elapsed().as_micros();
            times.push(us);
            follow.retain_mut(|(remaining, other): &mut (usize, Tracker)| {
                if other
                    .natural(&cloud, &planes, m.baseline as f32, spin)
                    .is_some()
                {
                    continued += 1;
                }
                *remaining -= 1;
                *remaining > 0
            });
            trials.retain_mut(|(frames, other)| {
                let first = 1538 + *frames;
                if i < first {
                    other.missing(spin);
                    return true;
                }
                if let Some(f) = other.natural(&cloud, &planes, m.baseline as f32, spin) {
                    let err = fix.as_ref().map(|a| {
                        let d = a.pose.inverse() * f.pose;
                        (d.translation.vector.norm(), d.rotation.angle().to_degrees())
                    });
                    follow.push((20, other.clone()));
                    masked.push((*frames, i - first, err, other.return_stats().1));
                    false
                } else {
                    i - first < 180
                }
            });
            let (keys, features, _, _, _) = t.visual_stats();
            write!(
                out,
                "{i},{},{keys},{features},{},{},{us},{},",
                cloud.len(),
                t.return_stats().0,
                u8::from(fix.is_some()),
                v.norm().to_degrees()
            )?;
            if let Some(f) = fix {
                let drift = heading.angle_to(&f.pose.rotation).to_degrees();
                if let Some(older) = last {
                    jumps += usize::from(
                        (older.inverse() * f.pose).translation.vector.norm() > 14. || drift > 1.,
                    );
                }
                if let Some(start) = gap.take() {
                    losses.push((start, i));
                    println!(
                        "return at {i} after {} misses. gyro disagreement {drift:.2} degrees",
                        i - start
                    );
                }
                heading = f.pose.rotation;
                let p = f.pose.translation.vector;
                let q = f.pose.rotation.scaled_axis();
                writeln!(
                    out,
                    "{drift},{},{},{},{},{},{},{}",
                    p.x, p.y, p.z, q.x, q.y, q.z, f.rms
                )?;
                last = Some(f.pose);
                if matches!(i, 35 | 190 | 353 | 617 | 844 | 1008 | 1154 | 1275 | 1495) {
                    saved.push((i, cloud, planes, f.pose));
                }
            } else {
                if gap.is_none() {
                    println!(
                        "lost {i}, points {} stats {:?} gyro {:.3} deg",
                        cloud.len(),
                        t.visual_stats(),
                        v.norm().to_degrees()
                    );
                }
                gap.get_or_insert(i);
                writeln!(
                    out,
                    "{},,,,,,,",
                    last.map_or(0., |p| heading.angle_to(&p.rotation).to_degrees())
                )?;
            }
            if i % 250 == 0 {
                out.flush()?;
            }
            Ok(())
        },
        |_| Ok(()),
    )?;
    report.verify()?;
    println!("Adaptive earlier views {old_returns}/9, returns in 20 frames {old_masked:?}");
    println!("Earlier views (pair, error mm/deg, map, us): {returns:?}");
    println!(
        "Masked (gap,delay,error mm/deg,map): {masked:?}, retained {continued}/60, jumps {jumps}"
    );
    out.flush()?;
    times.sort_unstable();
    println!(
        "accepted {}/{} gaps {losses:?} open {gap:?} relocations {} visual {:?} candidates {:?} median/p95/p99 us {}/{}/{}",
        t.accepted,
        window.len(),
        t.relocalizations,
        t.visual_stats(),
        t.return_stats(),
        times[times.len() / 2],
        times[times.len() * 95 / 100],
        times[times.len() * 99 / 100]
    );
    assert_eq!(t.accepted, window.len());
    assert_eq!(jumps, 0);
    assert!(gap.is_none() && losses.is_empty());
    assert_eq!(returns.len(), 9);
    assert_eq!(returns.iter().filter(|r| r.1.is_some()).count(), 9);
    assert!(
        returns
            .iter()
            .all(|r| r.1.is_none_or(|(mm, deg)| mm < 5. && deg < 2.))
    );
    assert_eq!(masked.len(), 3);
    assert!(
        masked
            .iter()
            .all(|r| r.1 == 0 && r.3 == 1 && r.2.is_some_and(|(mm, deg)| mm < 5. && deg < 2.))
    );
    assert_eq!(continued, 60);
    Ok(())
}

#[test]
#[ignore = "private E164 comparison mesh, requires a new output directory"]
fn rebuild_return_fixture() -> Result<()> {
    let input = std::path::PathBuf::from(std::env::var("DEPTHLAB_RETURN_FIXTURE")?);
    let out = std::path::PathBuf::from(std::env::var("DEPTHLAB_RETURN_DIR")?);
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let mut project = crate::project::Project::load(&input.with_extension("dlproj"))?;
    assert_eq!(project.takes, [input]);
    assert_eq!(project.recovery, Recovery::Adaptive);
    project.recovery = Recovery::Map;
    std::fs::create_dir(&out)?;
    let (msg, _) = crate::scan::reconstruct(&root, &project, &out.join("Recovered.ply"), false)?;
    println!("{msg}");
    assert!(msg.starts_with("3742 tracked / 0 lost / 80 excluded"));
    Ok(())
}
