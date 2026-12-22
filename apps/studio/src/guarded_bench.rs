//! Replay a regular or recovered recording at sensor cadence through Studio.
//! This never opens a device or enables feedback commands.
use super::*;
use depthlab_usb::session::{self, Event};

#[test]
#[ignore = "Requires private recording, calibration, GPU and wall clock playback"]
fn paced_guarded_scan() -> Result<()> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let recipe = PathBuf::from(std::env::var_os("DEPTHLAB_REVIEW").unwrap());
    let p = crate::project::Project::load(&recipe)?;
    // A live continuation starts its own local preview. Rebuild alone
    // aligns it against the preceding recordings.
    let path = if p.room {
        p.takes.last().expect("room recording")
    } else {
        assert_eq!(p.takes.len(), 1);
        &p.takes[0]
    };
    let limit = p.prefixes.get(path).copied();
    let open = || crate::interrupted::open_take(path, limit);
    let report = session::parallel_take(open()?, limit, |_, _| Ok(()), |_| Ok(()))?;
    crate::interrupted::verify_take(&report, limit)?;
    let c = Arc::<DepthControl>::default();
    c.exposure.replay_history(report.exposure_changes.clone());
    let stats = Shared::default();
    let (monitor, join) = crate::revisit::Monitor::start(
        Arc::new(crate::depth::model(&root)?),
        stats.lock().unwrap().fusion.clone(),
        p.far,
    );
    {
        let mut s = stats.lock().unwrap();
        s.monitor = monitor.clone();
        s.wifi_rate = (report.link == Some(session::Link::WirelessScan))
            .then_some(report.wifi_profile.rate());
        s.rapid = true;
        s.far = p.far;
        s.room = p.room;
        s.detail_retry = !p.room;
        s.live_detail = !p.room;
        s.dense_preview = !p.room || p.dense_preview;
        if p.room {
            s.rgb.enable(true);
        }
        s.replay_start = report.mapping_start() as usize;
        s.replay_end = report.mapping_end() as usize;
        s.recovery = depthlab_stereo::tracking::Recovery::Guarded;
    }
    let (send, receive) = mpsc::sync_channel(32);
    let (ready, wait) = mpsc::channel();
    let worker_stats = stats.clone();
    let control = c.clone();
    let job = thread::spawn(move || {
        process(&root, receive, worker_stats, ready, control, true, true).map_err(|e| e.to_string())
    });
    wait.recv()?;
    let mut pairs = Pairer {
        rate: stats
            .lock()
            .unwrap()
            .wifi_rate
            .unwrap_or(depthlab_usb::wifi::Rate::Hz40),
        use_color: true,
        ..Default::default()
    };
    let mut start = None;
    let audit = session::parallel_take(
        open()?,
        limit,
        |_, event| {
            match event {
                Event::Motion(m) => c.push_imu(m.ticks, m.axes),
                Event::Usb(f) => {
                    if f.channel == 2 {
                        monitor.color(f.ticks, f.packet);
                    }
                    if let Some(mut pair) = pairs.accept(f)? {
                        let epoch = *start.get_or_insert_with(Instant::now);
                        let at = epoch
                            + Duration::from_micros(
                                (pair.ordinal as u64) * 1_000_000 / u64::from(pairs.rate.hz()),
                            );
                        thread::sleep(at.saturating_duration_since(Instant::now()));
                        pair.at = Instant::now();
                        pairs.enqueue(&send, pair)?;
                    }
                }
                _ => {}
            }
            Ok(())
        },
        |_| Ok(()),
    )?;
    crate::interrupted::verify_take(&audit, limit)?;
    drop(send);
    job.join().unwrap()?;
    drop(monitor);
    stats.lock().unwrap().monitor.close();
    join.join().unwrap();
    let mut s = stats.lock().unwrap();
    let dest = PathBuf::from(std::env::var_os("DEPTHLAB_REVIEW_OUT").unwrap());
    write_trace(&s, &dest.join(std::env::var("DEPTHLAB_TRACE")?))?;
    s.times.sort_by(f32::total_cmp);
    let ms = [50, 95, 99, 100].map(|pct| s.times[(s.times.len() - 1) * pct / 100]);
    println!(
        "paired {}, drops {}, accepted {}, held/lost {}, ms {:?}, warning {:?}",
        pairs.count,
        pairs.drops,
        s.tracked,
        s.lost,
        ms,
        s.monitor.warning()
    );
    assert_eq!(s.frames, report.frames[1] as usize);
    assert_eq!(pairs.drops, 0);
    Ok(())
}

#[test]
fn trace_rows_match_the_recipe_with_missing_and_valid_observations() {
    use depthlab_stereo::tracking::{Pose, Recovery};
    for (recovery, width) in [(Recovery::Guarded, 31), (Recovery::Map, 18)] {
        let mut stats = Stats {
            recovery,
            ..Default::default()
        };
        for k in 0..3 {
            stats.trace.push((k, 250 * k, 5000, 300.));
            stats.times.push(1.);
            stats.live_trace.push(LiveSample {
                active: k > 0,
                assessment: (k > 0).then(Default::default),
                pose: (k == 2).then(Pose::identity),
                matches: 0,
                conflict: false,
                short: false,
                gyro: false,
                visual: false,
            });
        }
        let mut out = vec![];
        trace_rows(&stats, &mut out).unwrap();
        let text = String::from_utf8(out).unwrap();
        assert_eq!(text.lines().count(), 4);
        for row in text.lines() {
            assert_eq!(row.split(',').count(), width);
        }
    }
}
