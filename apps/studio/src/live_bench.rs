//! Paced private replay through the actual capture workers. Never opens USB.
use super::*;
use depthlab_usb::session::{self, Event};

#[test]
#[ignore = "requires a private single-take project, poses and GPU"]
fn paced_surface() -> Result<()> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .canonicalize()?;
    let recipe = PathBuf::from(std::env::var_os("DEPTHLAB_CHECKPOINT").ok_or("missing recipe")?);
    let project = crate::project::Project::load(&recipe)?;
    let [take] = project.takes.as_slice() else {
        return Err("expected one take".into());
    };
    let limit = project.prefixes.get(take).copied();
    let trace = std::fs::read_to_string(recipe.with_extension("poses.csv"))?;
    let mut rows = trace.lines().skip(1);
    let mut pairs = Pairer::default();
    let mut frames = Vec::new();
    let mut motion = Vec::new();
    let mut n = 0;
    let skip: usize = std::env::var("DEPTHLAB_SKIP")
        .unwrap_or_default()
        .parse()
        .unwrap_or(0);
    let report = session::parallel_take(
        crate::interrupted::open_take(take, limit)?,
        limit,
        |_, ev| {
            if let Event::Motion(ref m) = ev {
                motion.push((m.ticks, [m.axes[3], m.axes[4], m.axes[5]]));
            }
            if let Event::Usb(f) = ev
                && let Some(p) = pairs.accept(f)?
            {
                let pose =
                    crate::fine::row(rows.next().ok_or("missing pose")?, p.left.id, p.left.tick)?;
                if pose.is_some() {
                    n += 1;
                }
                if (skip == 0 || n > skip) && frames.len() < 560 {
                    frames.push(p);
                }
            }
            Ok(())
        },
        |_| Ok(()),
    )?;
    crate::interrupted::verify_take(&report, limit)?;
    assert!(rows.next().is_none() && frames.len() == 560);
    let standard = if std::env::var_os("DEPTHLAB_CHECK_STANDARD").is_some() {
        frames
            .iter()
            .map(|p| (p.left.data.clone(), p.right.data.clone()))
            .collect::<Vec<_>>()
    } else {
        vec![]
    };
    let check: Vec<_> = frames
        .iter()
        .zip(trace.lines().skip(1))
        .filter(|(_, row)| row.split(',').nth(3) == Some("ok"))
        .step_by(12)
        .map(|(p, _)| {
            let clone = |q: &Plane| Plane {
                id: q.id,
                tick: q.tick,
                data: q.data.clone(),
            };
            Pair {
                color: None,
                left: clone(&p.left),
                right: clone(&p.right),
                ordinal: p.ordinal,
                at: p.at,
            }
        })
        .collect();
    let stats = Shared::default();
    let control = Arc::<DepthControl>::default();
    control
        .exposure
        .replay_history(report.exposure_changes.clone());
    let feed = {
        let mut s = stats.lock().unwrap();
        s.far = 550.;
        s.rapid = true;
        s.recovery = project.recovery;
        s.replay_start = if skip == 0 {
            report.mapping_start() as usize
        } else {
            0
        };
        s.replay_end = frames.len();
        s.dense_preview = true;
        s.warm_enabled = std::env::var("DEPTHLAB_PRECOMPUTE").as_deref() != Ok("0");
        s.standard_pitch = s.warm_enabled.then_some(1.);
        s.detail_retry = true;
        s.fusion.clone()
    };
    let (tx, rx) = mpsc::sync_channel(3);
    let (ready, wait) = mpsc::channel();
    let s = stats.clone();
    let c = control.clone();
    let mut imu = motion.into_iter().peekable();
    let base = root.clone();
    let worker = thread::spawn(move || {
        process(&base, rx, s, ready, c, true, true).map_err(|e| e.to_string())
    });
    wait.recv()?;
    let start = Instant::now();
    let mut first = None;
    let mut fine = None;
    for (i, mut pair) in frames.into_iter().enumerate() {
        thread::sleep(
            (start + Duration::from_millis(i as u64 * 25))
                .saturating_duration_since(Instant::now()),
        );
        while imu
            .peek()
            .is_some_and(|(t, _)| (t.wrapping_sub(pair.left.tick) as i32) <= 25)
        {
            let (t, g) = imu.next().unwrap();
            control.push_motion(t, g);
        }
        pair.at = Instant::now();
        pair.ordinal = i;
        pairs.enqueue(&tx, pair)?;
        let f = feed.lock().unwrap();
        if f.fine.is_some() {
            fine.get_or_insert(start.elapsed());
        }
        if f.triangles > 0 {
            first.get_or_insert(start.elapsed());
        }
        if i % 80 == 79 {
            println!(
                "{i} frames={} revisions={} triangles={}",
                f.frames, f.revisions, f.triangles
            );
        }
    }
    drop(tx);
    worker.join().unwrap()?;
    let mut s = stats.lock().unwrap();
    s.times.sort_by(f32::total_cmp);
    let f = feed.lock().unwrap();
    println!(
        "first={first:?} dropped={} processed={} tracked={} lost={} p95={:.1} ms, wall={:?}, integration={:?}, publication={:?}",
        pairs.drops,
        s.frames,
        s.tracked,
        s.lost,
        s.times[s.frames * 95 / 100],
        start.elapsed(),
        f.compute,
        f.publish
    );
    println!(
        "first detail={fine:?} matches={} cached={} detail updates={} triangles={} matching={:?} refine={:?}",
        f.matched,
        f.cached,
        f.refinements,
        f.fine.as_ref().map_or(0, |g| g.triangles()),
        f.matching,
        f.refine
    );
    println!(
        "Standard prepared {} poses",
        s.integrated.as_ref().map_or(0, |p| p.len())
    );
    assert!(first.is_some() && f.error.is_none());
    assert_eq!(pairs.drops, 0);
    assert_eq!(s.frames, 560);
    if s.warm_enabled {
        assert!(fine.is_some() && f.refinements > 0 && f.cached > 0);
    }
    if let Some(dir) = std::env::var_os("DEPTHLAB_PREVIEW_REPORT") {
        let dir = PathBuf::from(dir);
        std::fs::create_dir(&dir)?;
        let dump = |name: &str, data: &[u8]| -> Result<()> {
            use std::io::Write;
            std::fs::File::create_new(dir.join(name))?.write_all(data)?;
            Ok(())
        };
        if let Some(layer) = &f.fine {
            dump("fine.bin", bytemuck::cast_slice(layer.vertices()))?;
        }
        if let Some(coarse) = &f.surface {
            let xyz = coarse.points.iter().map(|p| p.xyz).collect::<Vec<_>>();
            dump("coarse.bin", bytemuck::cast_slice(&xyz))?;
        }
        if f.cached > 0 && skip == 0 {
            let model = crate::depth::model(&root)?;
            compare(&dir, &model, std::mem::take(&mut s.warm), check)?;
            if !standard.is_empty() {
                let prefix = s.integrated.take().expect("No usable standard prefix");
                verify_standard(&root, &model, &s, prefix, standard)?;
            }
        }
    }
    Ok(())
}

/// Compare after replay only. This diagnostic never passes a recovered prefix to Finish.
fn compare(
    dir: &Path,
    model: &depthlab_stereo::Model,
    cache: crate::precompute::Cache,
    pairs: Vec<Pair>,
) -> Result<()> {
    use depthlab_stereo::dense::{DEPTHS, FULL, HALF, Matcher};
    let mut gpu = Matcher::calibrated(model)?;
    let mut luma = vec![0; FULL];
    let mut z = vec![0.; DEPTHS];
    let mut half = vec![0; HALF];
    let mut fresh = vec![0.; DEPTHS];
    let mut reduced = vec![0; HALF];
    let start = Instant::now();
    let scratch = cache.publish(dir).ok_or("no scratch")?;
    let mut reader = crate::precompute::Reader::open(dir, model).ok_or("no reader")?;
    let write = start.elapsed();
    let mut read = Duration::ZERO;
    let mut calc = Duration::ZERO;
    let mut hits = 0;
    for p in &pairs {
        let at = Instant::now();
        let hit = reader.copy(p, &mut half, &mut z);
        read += at.elapsed();
        if !hit {
            continue;
        }
        hits += 1;
        let at = Instant::now();
        gpu.native(&p.left.data, &p.right.data, &mut luma, &mut fresh)?;
        crate::dense::reduce(&luma, &mut reduced);
        calc += at.elapsed();
        assert!(z == fresh && half == reduced);
    }
    println!(
        "exact matches {hits}/{} publish={write:?} read={read:?} fresh={calc:?}",
        pairs.len()
    );
    drop(reader);
    drop(scratch);
    Ok(())
}

fn verify_standard(
    root: &Path,
    model: &depthlab_stereo::Model,
    stats: &Stats,
    prefix: crate::warm_standard::Prepared,
    samples: Vec<(Vec<u8>, Vec<u8>)>,
) -> Result<()> {
    use depthlab_stereo::{gpu::Rectifier, volume::Volume};
    let run = |prepared: Option<crate::warm_standard::Prepared>| -> Result<_> {
        let mut rect = Rectifier::default();
        let mut v = Volume::new(1.)?;
        let mut gate = prepared.map(|p| p.begin(model, 550., &mut v).expect("same recipe"));
        let mut w = crate::rebuild::Worker::start(root, v, 550.);
        let start = Instant::now();
        let mut reused = 0;
        for ((l, r), (&(id, tick, _, _), row)) in samples
            .iter()
            .zip(stats.trace.iter().zip(&stats.live_trace))
        {
            let Some(pose) = row.pose else { continue };
            let planes = rect.prepare(model, l, r)?;
            if let Some(g) = &mut gate
                && g.reuse(id, tick, pose, &planes)?
            {
                reused += 1;
                continue;
            }
            w.send(pose, planes)?;
        }
        if let Some(g) = gate {
            g.complete()?;
        }
        let v = w.finish()?;
        println!(
            "standard after pose estimation: reused {reused}, {:?}, blocks {}",
            start.elapsed(),
            v.block_count()
        );
        Ok(v.mesh(model))
    };
    let a = run(None)?;
    let b = run(Some(prefix))?;
    println!("standard comparison {} faces", a.faces.len());
    assert!(!a.faces.is_empty() && a.faces == b.faces && a.vertices == b.vertices);
    Ok(())
}
