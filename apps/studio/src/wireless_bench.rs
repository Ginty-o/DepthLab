//! Offline capacity test. Real JPEG bytes, simulated arrival/tick schedule.
//! Exercises Room depth, pose, preview fusion and bounded queue. No scanner I/O.
use super::*;
use depthlab_usb::{
    session::{self, Event},
    wifi::{ColorClock, Profile, decode},
};

#[test]
#[ignore = "Private Wi-Fi take and local GPU"]
fn wifi_preview_budget() -> Result<()> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let path = PathBuf::from(std::env::var_os("DEPTHLAB_ROOM_TAKE").ok_or("missing take")?);
    let mut stereo = Vec::new();
    let mut rgb = Vec::new();
    let report = session::survey(std::fs::File::open(path)?, None, |_, event| {
        if let Event::Jpeg {
            stereo: pair, jpeg, ..
        } = event
        {
            let v = if pair { &mut stereo } else { &mut rgb };
            if v.len() < 125 {
                v.push(jpeg.to_vec());
            }
        }
        Ok(())
    })?;
    report.verify()?;
    assert_eq!(report.wifi_profile, Profile::Full);
    let first = report.mapping_start() as usize + 5;
    let n = stereo
        .len()
        .min(rgb.len())
        .min(report.mapping_end() as usize)
        - first;
    assert!(n > 30);
    for hz in [30usize, 40, 60] {
        let (tx, rx) = mpsc::sync_channel(3);
        let (ready, wait) = mpsc::channel();
        let stats = Shared::default();
        {
            let mut s = stats.lock().unwrap();
            s.room = true;
            s.rapid = true;
            s.replay_end = hz * 3;
            s.rgb.enable(true);
            s.far = crate::room::FAR;
            s.recovery = depthlab_stereo::tracking::Recovery::Guarded;
        }
        let base = root.clone();
        let s = stats.clone();
        let worker = thread::spawn(move || {
            process(&base, rx, s, ready, Arc::default(), true, true).map_err(|e| e.to_string())
        });
        wait.recv()?;
        let mut p = Pairer {
            use_color: true,
            ..Default::default()
        };
        let mut clock = ColorClock::default();
        let mut decode_times = vec![];
        let start = Instant::now();
        for i in 0..3 * hz {
            let deadline = start + Duration::from_secs_f64(i as f64 / hz as f64);
            thread::sleep(deadline.saturating_duration_since(Instant::now()));
            let ticks = (i * 10000 / hz) as u32;
            let k = first + i % n;
            let t = Instant::now();
            if clock.due(ticks) {
                decode::frames(false, i as u32, ticks, &rgb[k], |f| {
                    stats.lock().unwrap().rgb.camera(ticks, f.packet);
                    p.accept(f)?;
                    Ok(())
                })?;
            }
            decode::frames(true, i as u32, ticks, &stereo[k], |f| {
                if let Some(pair) = p.accept(f)? {
                    p.enqueue(&tx, pair)?;
                }
                Ok(())
            })?;
            decode_times.push(t.elapsed().as_secs_f64() * 1000.);
        }
        let feed = start.elapsed().as_secs_f64();
        drop(tx);
        worker.join().map_err(|_| "worker panic")??;
        let mut s = stats.lock().unwrap();
        decode_times.sort_by(f64::total_cmp);
        s.times.sort_by(f32::total_cmp);
        let f = s.fusion.lock().unwrap();
        println!(
            "sim {hz}/10 feed={feed:.3}s frames={} skipped={} RGB={} tracked={} lost={} decode_submit_p95={:.2}ms worker_p95={:.2}ms triangles={} drain_total={:.3}s",
            s.frames,
            p.drops,
            p.texture,
            s.tracked,
            s.lost,
            decode_times[decode_times.len() * 95 / 100],
            s.times[s.times.len() * 95 / 100],
            f.triangles,
            start.elapsed().as_secs_f64()
        );
        assert_eq!(s.frames + p.drops, hz * 3);
        assert_eq!(p.texture, 30);
        assert!(s.good > 0 && s.tracked > 0 && f.error.is_none());
    }
    Ok(())
}

/// Synthetic image shift and return on the SAME scene for both sensor windows.
/// Does not model 3-D parallax, rolling shutter or radio behavior.
#[test]
#[ignore = "Private full-view Wi-Fi take and local GPU"]
fn wifi_image_return() -> Result<()> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let path = PathBuf::from(std::env::var_os("DEPTHLAB_ROOM_TAKE").ok_or("missing take")?);
    let mut retained = None;
    let mut input = Pairer::default();
    let report = session::replay(std::fs::File::open(path)?, |_, ev| {
        if let Event::Usb(f) = ev
            && let Some(pair) = input.accept(f)?
            && pair.ordinal == 60
        {
            retained = Some(pair);
        }
        Ok(())
    })?;
    report.verify()?;
    assert_eq!(report.wifi_profile, Profile::Full);
    assert!((report.mapping_start()..report.mapping_end()).contains(&60));
    let reference = retained.ok_or("no reference")?;
    for profile in [Profile::Full, Profile::Motion] {
        let hz = profile.rate().hz();
        let (tx, rx) = mpsc::sync_channel(3);
        let (ready, wait) = mpsc::channel();
        let stats = Shared::default();
        {
            let mut s = stats.lock().unwrap();
            s.room = true;
            s.rapid = true;
            s.replay_end = 4 * hz as usize;
            s.wifi_rate = Some(profile.rate());
            s.far = crate::room::FAR;
            s.recovery = depthlab_stereo::tracking::Recovery::Guarded;
        }
        let base = root.clone();
        let s = stats.clone();
        let worker = thread::spawn(move || {
            process(&base, rx, s, ready, Arc::default(), true, true).map_err(|e| e.to_string())
        });
        wait.recv()?;
        let start = Instant::now();
        for id in 0..4 * hz {
            let tick = id * 10000 / hz;
            let offset = 20 - (tick.abs_diff(20000).min(10000) * 20 + 5000) / 10000;
            let shifted = |source: &Plane| {
                let mut data = vec![0; source.data.len()];
                let (cols, rows) = if profile.cropped() {
                    (128..1408, 119..1143)
                } else {
                    (0..1536, 0..1263)
                };
                for row in rows {
                    let from = row * 1536 + cols.start;
                    let to = row * 1536 + cols.end - offset as usize;
                    data[from + offset as usize..row * 1536 + cols.end]
                        .copy_from_slice(&source.data[from..to]);
                }
                Plane { id, tick, data }
            };
            let deadline = start + Duration::from_micros(100 * u64::from(tick));
            thread::sleep(deadline.saturating_duration_since(Instant::now()));
            tx.send(Pair {
                ordinal: id as usize,
                left: shifted(&reference.left),
                right: shifted(&reference.right),
                color: None,
                at: Instant::now(),
            })?;
        }
        drop(tx);
        worker.join().map_err(|_| "worker panic")??;
        let s = stats.lock().unwrap();
        let positions: Vec<_> = s.live_trace.iter().filter_map(|f| f.pose).collect();
        let first = positions.first().ok_or("no poses")?;
        let last = positions.last().unwrap();
        let error = first.inverse() * last;
        println!(
            "synthetic {profile:?} Hz={hz} tracked={} lost={} return_mm={:.3} angle_deg={:.3}",
            s.tracked,
            s.lost,
            error.translation.vector.norm(),
            error.rotation.angle().to_degrees()
        );
        assert_eq!(s.frames, 4 * hz as usize);
        assert!(s.live_trace.last().unwrap().pose.is_some());
    }
    Ok(())
}
