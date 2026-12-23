//! Check against independent odd rows from non-key frames. Never used
//! to construct or accept graph links. Compare exactly the same source rays.
use depthlab_stereo::{
    H, W,
    gpu::Preview,
    tracking::{Pose, rectified},
};
use depthlab_usb::{
    Result,
    session::{self, Event},
};
use nalgebra::Vector3;
use std::{fs, path::PathBuf};
type V = Vector3<f32>;
struct View {
    poses: [Pose; 2],
    z: Vec<f32>,
    index: usize,
    added: bool,
}
impl View {
    fn error(&self, p: V) -> Option<f32> {
        let u = (660. * p.x / p.z + 384.).round() as isize;
        let v = (330. * p.y / p.z + 157.5).round() as isize;
        if !(0..W as isize).contains(&u) || !(0..H as isize / 2).contains(&v) || p.z <= 0. {
            return None;
        }
        let z = self.z[v as usize * W + u as usize];
        (z > 0.).then_some((p.z - z).abs())
    }
}
#[test]
#[ignore = "Private Scan 03 DLFR plus baseline and adjusted pose CSVs"]
fn independent_room_depth() -> Result<()> {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
    let path = |s| PathBuf::from(std::env::var_os(s).unwrap());
    let m = crate::depth::model(&root)?;
    let take = path("DEPTHLAB_ROOM_TAKE");
    let compare = std::env::var_os("DEPTHLAB_COMPARE_TRACKING").is_some();
    // Use only for recordings where the original tracker failed before
    // the usual five-second minimum. Keep long-baseline checks separate.
    let separation = if compare && std::env::var_os("DEPTHLAB_SHORT_ROOM").is_some() {
        40
    } else {
        200
    };
    let limit = if compare && take.extension().is_some_and(|e| e == "partial") {
        Some(session::inspect(fs::File::open(&take)?)?.0)
    } else {
        None
    };
    let first = fs::read_to_string(path("DEPTHLAB_ROOM_BASE"))?;
    let second = fs::read_to_string(path("DEPTHLAB_ROOM_OUTPUT").with_extension("poses.csv"))?;
    let mut rows = first.lines().skip(1).zip(second.lines().skip(1));
    let mut gpu = Preview::room_interleaved()?;
    let mut pairer = crate::live::Pairer::default();
    let mut views: Vec<View> = vec![];
    let mut scores = [[0u64; 5]; 2];
    let mut added_score = [0u64; 2];
    let mut lost = 0;
    let mut added = 0;
    let mut last: Option<(usize, Pose)> = None;
    let mut n = 0;
    let r = session::parallel_take(
        fs::File::open(take)?,
        limit,
        |_, e| {
            let Event::Usb(f) = e else { return Ok(()) };
            let Some(pair) = pairer.accept(f)? else {
                return Ok(());
            };
            let (a, b) = rows.next().ok_or("Missing poses")?;
            let read = |row: &str| crate::fine::row_for_take(row, pair.left.id, pair.left.tick, 1);
            let (before, after) = (read(a)?, read(b)?);
            if !compare {
                assert_eq!(before.is_some(), after.is_some());
            }
            let Some(q) = after else {
                lost += usize::from(before.is_some());
                return Ok(());
            };
            let p = before.unwrap_or(q);
            let extra = before.is_none();
            added += usize::from(extra);
            let i = n;
            n += 1;
            if !compare
                && last.is_none_or(|(j, k)| {
                    i - j >= 6
                        && (i - j >= 20
                            || k.rotation.angle_to(&p.rotation) >= 0.06
                            || (k.translation.vector - p.translation.vector).norm() >= 45.)
                })
            {
                last = Some((i, p));
                return Ok(());
            }
            if i % (if compare { 11 } else { 23 }) != 4 {
                return Ok(());
            }
            let pair = m.prepare(&pair.left.data, &pair.right.data)?;
            let points = gpu.borrowed(&m, &pair)?;
            let cloud = rectified(&m, &points);
            let mut z = vec![0.; W * H / 2];
            for s in &cloud {
                let x = (s.x / s.z * 660. + 384.).round() as usize;
                let y = (s.y / s.z * 330. + 157.5).round() as usize;
                if x < W && y < H / 2 {
                    z[x + y * W] = s.z;
                }
            }
            for v in &views {
                if extra || v.added {
                    // No before pose exists. Check each new sample against
                    // a view the original solver also accepted, separately.
                    if extra != v.added && i - v.index <= 200 {
                        let d = v.poses[1].inverse() * q;
                        for &s in cloud.iter().step_by(5) {
                            if let Some(err) = v.error(d * s + d.translation.vector) {
                                added_score[0] += 1;
                                added_score[1] += (err.min(50.) * 1000.).round() as u64;
                            }
                        }
                    }
                    continue;
                }
                if i - v.index < separation || v.poses[0].rotation.angle_to(&p.rotation) > 0.65 {
                    continue;
                }
                let a = v.poses[0].inverse() * p;
                let b = v.poses[1].inverse() * q;
                for &s in cloud.iter().step_by(5) {
                    if let (Some(d), Some(e)) = (
                        v.error(a * s + a.translation.vector),
                        v.error(b * s + b.translation.vector),
                    ) {
                        for (score, err) in scores.iter_mut().zip([d, e]) {
                            score[0] += 1;
                            score[1] += (err.min(50.) * 1000.).round() as u64;
                            for (j, cutoff) in [5., 15., 30.].iter().enumerate() {
                                score[2 + j] += u64::from(err <= *cutoff);
                            }
                        }
                    }
                }
            }
            views.push(View {
                poses: [p, q],
                z,
                index: i,
                added: extra,
            });
            Ok(())
        },
        |_| Ok(()),
    )?;
    crate::interrupted::verify_take(&r, limit)?;
    if compare {
        println!(
            "additional poses {added}, previously admitted now lost {lost}, extra vs common {} rays, capped mean {:.3} mm",
            added_score[0],
            added_score[1] as f64 / 1000. / added_score[0].max(1) as f64
        );
    }
    assert!(rows.next().is_none());
    for [count, total, five, fifteen, thirty] in scores {
        println!(
            "{} held-out frames / {count} common rays / {:.3} mm capped mean / 5,15,30 mm inliers {five} {fifteen} {thirty}",
            views.len(),
            total as f64 / count as f64 / 1000.
        );
    }
    assert!(scores[0][0] > 1000 && scores[0][0] == scores[1][0]);
    Ok(())
}

// Compare two passes of a single project on stereo rows absent from
// registration. Sample one of every 11 accepted views. Use the nearest
// first-pass camera by pose, never select it by the errors being reported.
#[test]
#[ignore = "Two private Room passes, their combined rebuild and a GPU"]
fn room_pass_overlap() -> Result<()> {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
    let m = crate::depth::model(&root)?;
    let mut gpu = Preview::room_interleaved()?;
    let path = |k| PathBuf::from(std::env::var_os(k).unwrap());
    let recipe = crate::project::Project::load(&path("DEPTHLAB_ROOM_RECIPE"))?;
    assert_eq!(recipe.takes.len(), 2);
    let text = fs::read_to_string(path("DEPTHLAB_ROOM_OUTPUT").with_extension("poses.csv"))?;
    let mut rows = text.lines().skip(1);
    let mut atlas = Vec::<View>::new();
    let mut errors = Vec::new();
    let mut supported = 0;
    for (part, file) in recipe.takes.iter().enumerate() {
        let mut pairer = crate::live::Pairer::default();
        let mut n = 0;
        let limit = recipe.prefixes.get(file).copied();
        let report = session::parallel_take(
            crate::interrupted::open_take(file, limit)?,
            limit,
            |_, ev| {
                let Event::Usb(f) = ev else { return Ok(()) };
                let Some(p) = pairer.accept(f)? else {
                    return Ok(());
                };
                let Some(pose) = crate::fine::row_for_take(
                    rows.next().ok_or("pose missing")?,
                    p.left.id,
                    p.left.tick,
                    part + 1,
                )?
                else {
                    return Ok(());
                };
                n += 1;
                if n % 11 != 1 {
                    return Ok(());
                }
                let image = m.prepare(&p.left.data, &p.right.data)?;
                let pts = gpu.borrowed(&m, &image)?;
                let cloud = rectified(&m, &pts);
                if part == 0 {
                    let mut z = vec![0.; W * H / 2];
                    for v in cloud {
                        let x = (660. * v.x / v.z + 384.).round() as isize;
                        let y = (330. * v.y / v.z + 157.5).round() as isize;
                        if (0..W as isize).contains(&x) && (0..H as isize / 2).contains(&y) {
                            z[y as usize * W + x as usize] = v.z;
                        }
                    }
                    atlas.push(View {
                        poses: [pose; 2],
                        z,
                        index: n,
                        added: false,
                    });
                } else {
                    let distance = |v: &View| {
                        let d = v.poses[0].inverse() * pose;
                        d.translation.vector.norm() + 2000. * d.rotation.angle()
                    };
                    let view = atlas
                        .iter()
                        .min_by(|a, b| distance(a).total_cmp(&distance(b)))
                        .ok_or("empty first pass")?;
                    let d = view.poses[0].inverse() * pose;
                    let mut e: Vec<_> = cloud
                        .iter()
                        .filter_map(|v| view.error(d * *v + d.translation.vector))
                        .collect();
                    let count = e.len();
                    if count >= 200 {
                        let median = *e.select_nth_unstable_by(count / 2, f32::total_cmp).1;
                        println!(
                            "pass2 {n} ref {} shared {count} median {median:.2}",
                            view.index
                        );
                        supported += 1;
                        errors.extend(e);
                    }
                }
                Ok(())
            },
            |_| Ok(()),
        )?;
        crate::interrupted::verify_take(&report, limit)?;
        println!("pass {} tracked {n}", part + 1);
    }
    assert!(rows.next().is_none() && supported >= 3);
    errors.sort_by(f32::total_cmp);
    let n = errors.len();
    println!(
        "cross pass {supported} views {n} rays median {:.3} p90 {:.3} <=30mm {}",
        errors[n / 2],
        errors[n * 9 / 10],
        errors.partition_point(|v| *v <= 30.)
    );
    Ok(())
}

// Export a thin, independent set of odd-row stereo measurements for
// revisited landmarks. Native room poses stay read-only.
#[test]
#[ignore = "Private single Room session, calibrated GPU, optional new local audit file"]
fn room_return_samples() -> Result<()> {
    use std::io::Write;
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
    let m = crate::depth::model(&root)?;
    let path = |k| PathBuf::from(std::env::var_os(k).unwrap());
    let recipe = path("DEPTHLAB_ROOM_RECIPE");
    let p = crate::project::Project::load(&recipe)?;
    assert!(p.room && p.takes.len() == 1);
    let take = &p.takes[0];
    let limit = p.prefixes.get(take).copied();
    let text = fs::read_to_string(recipe.with_extension("poses.csv"))?;
    let mut rows = text.lines().skip(1);
    let mut out = std::env::var_os("DEPTHLAB_ROOM_SAMPLES")
        .map(fs::File::create_new)
        .transpose()?
        .map(std::io::BufWriter::new);
    let mut live = super::level::Level::default();
    let mut lock_pair = None;
    let mut gpu = Preview::room_interleaved()?;
    let mut pairer = crate::live::Pairer::default();
    let mut imu = Vec::new();
    let mut frames = Vec::new();
    let mut n = 0u32;
    let report = session::parallel_take(
        crate::interrupted::open_take(take, limit)?,
        limit,
        |_, ev| {
            if let Event::Motion(a) = ev {
                imu.push((a.ticks, a.axes));
                return Ok(());
            }
            let Event::Usb(f) = ev else { return Ok(()) };
            let Some(pair) = pairer.accept(f)? else {
                return Ok(());
            };
            n += 1;
            let Some(pose) = crate::fine::row_for_take(
                rows.next().ok_or("missing pose")?,
                pair.left.id,
                pair.left.tick,
                1,
            )?
            else {
                return Ok(());
            };
            frames.push((n, pair.left.tick, pose));
            if !live.locked() {
                live.observe(
                    pair.left.tick,
                    Some(pose),
                    &imu[imu.len().saturating_sub(1280)..],
                );
                if live.locked() {
                    lock_pair = Some(n);
                }
            }
            let Some(out) = out.as_mut() else {
                return Ok(());
            };
            if !n.is_multiple_of(10) {
                return Ok(());
            }
            let image = m.prepare(&pair.left.data, &pair.right.data)?;
            let pts = gpu.borrowed(&m, &image)?;
            let cloud = rectified(&m, &pts);
            out.write_all(&n.to_le_bytes())?;
            out.write_all(&(cloud.len() as u32).to_le_bytes())?;
            for v in cloud {
                for x in (pose * v + pose.translation.vector).iter() {
                    out.write_all(&x.to_le_bytes())?;
                }
            }
            Ok(())
        },
        |_| Ok(()),
    )?;
    crate::interrupted::verify_take(&report, limit)?;
    if let Some(mut out) = out {
        out.flush()?;
    }
    assert!(rows.next().is_none());
    let mesh = recipe.with_extension("ply");
    let size = crate::fair::read_viewer(&mesh)?.vertices.len();
    let saved = super::finish::metadata::Data::read(&mesh, size)
        .ok_or("invalid room metadata")?
        .up
        .ok_or("no saved up")?;
    let y = V::from(live.world(&m).ok_or("failed to level in replay")?);
    let difference = y.angle(&saved).to_degrees();
    println!("Locked on pair {lock_pair:?}, live vs saved vertical {difference:.3} deg");
    assert!(difference < 3.0);
    assert!((super::level::basis(saved) * saved - V::y()).norm() < 1e-4);

    let ups: Vec<_> = frames
        .iter()
        .filter_map(|&(i, t, p)| super::finish::accel(&imu, t).map(|a| (i, p * a)))
        .collect();
    for (i, v) in &ups {
        println!("up {i} {} {} {}", v.x, v.y, v.z);
    }
    println!("{} poses {} quiet gravity windows", frames.len(), ups.len());
    Ok(())
}

#[test]
#[ignore = "Private Room recording, GPU and a new output directory"]
fn room_build_check() -> Result<()> {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let recipe = std::path::PathBuf::from(std::env::var_os("DEPTHLAB_ROOM_RECIPE").unwrap());
    let out = std::path::PathBuf::from(std::env::var_os("DEPTHLAB_ROOM_RESULT").unwrap());
    assert!(!out.exists());
    let project = crate::project::Project::load(&recipe)?;
    assert!(project.room);
    let (message, scene) = crate::scan::build(&root, &recipe, &out)?;
    println!("{message}");
    if std::env::var_os("DEPTHLAB_CHECK_RGB").is_some() {
        assert!(!out.with_extension("rgb").exists());
        crate::tint::verify_room(&project, &out, &scene.points)?;
    }
    let d =
        super::finish::metadata::Data::read(&out, scene.points.len()).expect("bound Room layers");
    println!(
        "Depth support {}, measured {}, distant {}",
        d.support.len(),
        d.recovered.len(),
        d.far.len()
    );
    Ok(())
}
