use super::*;
fn packet(kind: u8, sensor: u8, body: &[u8]) -> Vec<u8> {
    let mut b = vec![0; 64];
    b[..4].copy_from_slice(&[61, 64, kind, sensor]);
    b[8..12].copy_from_slice(&(body.len() as u32).to_be_bytes());
    b[12..16].copy_from_slice(&15u32.to_be_bytes());
    b[56..64].copy_from_slice(&[254, 1].repeat(4));
    b.extend(body);
    b
}
fn mixed_payload() -> Vec<u8> {
    let mut imu = vec![4, 61, 160, 0];
    for i in 0u16..10 {
        imu.extend([0, 0]);
        imu.extend((i * 12).to_le_bytes());
        imu.extend([255; 12]);
    }
    imu.extend([254, 1, 254, 1]);
    let jpeg = [255, 216, 255, 217, 254, 1, 254, 1];
    [
        packet(6, 0, &imu),
        packet(0, 16, &jpeg),
        packet(7, 0, &jpeg),
    ]
    .concat()
}
fn fixture() -> Vec<u8> {
    let body = mixed_payload();
    let mut out = MAGIC.to_vec();
    for (i, b) in body.chunks(17).enumerate() {
        put(
            &mut out,
            Link::Wifi,
            i as u64,
            Block {
                us: i as u64,
                kind: 1,
                data: b.to_vec(),
            },
        )
        .unwrap()
    }
    put(
        &mut out,
        Link::Wifi,
        body.len().div_ceil(17) as u64,
        Block {
            us: 500,
            kind: 0,
            data: 3u64.to_le_bytes().to_vec(),
        },
    )
    .unwrap();
    out
}
#[test]
fn buffered_and_direct_recordings_replay_the_same_packets() -> Result<()> {
    for enabled in [false, true] {
        let path = std::env::temp_dir().join(format!(
            "depthlab-buffered-{enabled}-{}.dlfr",
            std::process::id()
        ));
        let s = Arc::<BufferStatus>::default();
        s.enabled.store(enabled, Ordering::Relaxed);
        let report = write_buffered(Link::Wifi, 3, &path, s.clone(), |w| {
            for b in mixed_payload().chunks(17) {
                w.push(1, b)?;
            }
            Ok(())
        })?;
        assert_eq!(report.frames, [1; 3]);
        assert_eq!(s.pending.load(Ordering::Relaxed), 0);
        assert_eq!(s.written.load(Ordering::Relaxed), path.metadata()?.len());
        let mut count = 0;
        replay(File::open(&path)?, |_, e| {
            if let Event::Motion(m) = e {
                assert_eq!(m.axes, [-1; 6]);
                count += 1;
            }
            Ok(())
        })?;
        assert_eq!(count, 10);
        std::fs::remove_file(path)?;
    }
    Ok(())
}
#[test]
fn fragmented_mixed_stream() {
    let mut count = 0;
    let mut images = 0;
    let r = indexed(
        &fixture()[..],
        |_, e| {
            if let Event::Motion(m) = e {
                assert_eq!(m.axes, [-1; 6]);
                count += 1
            }
            Ok(())
        },
        |i| {
            assert_eq!(i.bracket, Some((12, 24)));
            images += 1;
            Ok(())
        },
    )
    .unwrap();
    assert_eq!((images, count, r.frames), (3, 10, [1; 3]));
    assert!(r.verify().is_err());
}
#[test]
fn rejects_corruption_and_incomplete_files() {
    let data = fixture();
    let bad = |b: &[u8]| assert!(replay(b, |_, _| Ok(())).is_err());
    for i in [0, 8, 10, 18, 26, 30, data.len() - 1] {
        let mut b = data.clone();
        b[i] ^= 1;
        bad(&b);
    }
    bad(&data[..data.len() - 1]);
    bad(&data[..data.len() - 38]);
    bad(&[data, vec![0]].concat());
}
#[test]
fn no_interpolation_across_gaps_or_boundaries() {
    let m = [u32::MAX - 5, 6, 19, 45];
    assert_eq!(timeline::bracket(&m, 0), Some((m[0], 6)));
    assert_eq!(timeline::bracket(&m, 19), Some((19, 19)));
    for t in [u32::MAX - 9, 21, 46] {
        assert_eq!(timeline::bracket(&m, t), None)
    }
}
#[test]
fn queue_backpressure_fails_closed() {
    let (tx, _rx) = sync_channel(1);
    let w = Writer {
        remaining: Arc::new(AtomicU64::new(u64::MAX)),
        start: Instant::now(),
        tx,
    };
    w.push(1, &[1]).unwrap();
    assert!(w.push(1, &[2]).is_err());
}
#[test]
fn usb_stereo_mismatch() {
    let mut s = timeline::State::default();
    let mut packet = packet(0, 16, &[]);
    packet[8..12].copy_from_slice(&1941440u32.to_be_bytes());
    packet.resize(1941505, 0);
    assert!(
        s.feed(Link::Usb, 1, &packet, 0, &mut |_, _| Ok(()))
            .is_err()
    );
}
#[test]
fn rejects_loss_even_with_enough_samples() {
    let mut r = Report {
        frames: [60; 3],
        seconds: 3,
        samples: 2600,
        cooling: 10,
        link: Some(Link::Usb),
        ..Default::default()
    };
    r.verify().unwrap();
    r.missing[2] = 1;
    assert!(r.verify().is_err());
    r.missing[2] = 0;
    r.motion_gaps = 1;
    assert!(r.verify().is_err())
}

#[test]
fn sparse_texture_is_rapid_only() {
    let mut r = Report {
        link: Some(Link::RapidShort),
        seconds: 6,
        frames: [239, 239, 9],
        samples: 4800,
        cooling: 25,
        ..Default::default()
    };
    r.verify().unwrap();
    r.link = Some(Link::Usb);
    assert!(r.verify().is_err());
    r.link = Some(Link::Rapid);
    r.uncovered = 1;
    assert!(r.verify().is_err());
    r.uncovered = 0;
    r.timing_outliers[0] = 1;
    assert!(r.verify().is_err());
}

#[test]
fn pause_marker_matches_stream_and_cannot_repeat() {
    let mut bytes = MAGIC.to_vec();
    put(
        &mut bytes,
        Link::RapidShort,
        0,
        Block {
            us: 1,
            kind: 4,
            data: 90u64.to_le_bytes().to_vec(),
        },
    )
    .unwrap();
    assert!(
        replay(&bytes[..], |_, _| Ok(()))
            .unwrap_err()
            .to_string()
            .contains("invalid pause marker")
    );
}

#[test]
fn continuous_budget_and_pause_tail() {
    let mut r = Report {
        link: Some(Link::RapidFill),
        seconds: 32,
        frames: [1279, 1279, 47],
        samples: 25600,
        cooling: 129,
        ..Default::default()
    };
    r.verify().unwrap();
    assert_eq!(r.mapping_end(), 1235);
    r.missing = [1, 1, 0];
    assert!(r.verify().is_err());
    r.skipped_pair = Some(57);
    r.verify().unwrap();
    assert_eq!(r.mapping_end(), 1234);
    r.missing = [1, 0, 0];
    assert!(r.verify().is_err());
    r.missing = [2, 2, 0];
    assert!(r.verify().is_err());
    r.skipped_pair = None;
    r.missing = [0; 3];
    r.link = Some(Link::RapidShort);
    assert!(r.verify().is_err());
    r.link = Some(Link::RapidFill);
    r.frames = [355, 355, 13];
    assert!(r.verify().is_err());
    r.pause_pair = Some(311);
    r.verify().unwrap();
    assert_eq!(r.mapping_end(), 311);
    r.pause_pair = Some(340);
    assert!(r.verify().is_err());
    r.pause_pair = Some(u64::MAX);
    assert!(r.verify().is_err());
    r.pause_pair = Some(311);
    r.cooling = 5;
    assert!(r.verify().is_err());
}

#[test]
fn manual_report_needs_explicit_end_and_sensor_coverage() {
    for count in [4879u64, 108079, 144079] {
        let mut r = Report {
            link: Some(Link::RapidFill),
            seconds: 0,
            frames: [count, count, count / 27],
            samples: count as usize * 20,
            cooling: count as usize / 10,
            ..Default::default()
        };
        assert!(r.verify().is_err());
        r.pause_pair = Some(count - 44);
        r.verify().unwrap();
        assert_eq!(r.mapping_end() - r.mapping_start(), count - 79);
        r.start_pair = Some(35);
        assert!(r.verify().is_err());
        r.start_pair = None;
        r.seconds = 32;
        assert!(r.verify().is_err());
        r.seconds = 0;
        for at in [count - 31, count - 57, u64::MAX] {
            r.pause_pair = Some(at);
            assert!(r.verify().is_err());
        }
        r.pause_pair = Some(count - 44);
        r.motion_gaps = 1;
        assert!(r.verify().is_err());
    }
}

/// Hardware-free, opt-in throughput test. Generated timestamps, IMU and
/// repeated images. Never treat this as a real sweep or a precision test.
#[test]
#[cfg(windows)]
#[ignore = "needs verified RapidFill source, fresh test output, 25 GiB and 130 s"]
fn long_writer_replay() -> Result<()> {
    use std::time::Duration;
    let source = std::env::var("DEPTHLAB_SOAK_SOURCE")?;
    let dst = std::path::PathBuf::from(std::env::var("DEPTHLAB_SOAK_OUTPUT")?);
    assert!(dst.ends_with("synthetic-125.dlfr"));
    assert!(storage::available(dst.parent().unwrap())? > 25 << 30);
    let mut frames: [Vec<Vec<u8>>; 3] = Default::default();
    let mut counts = [0; 3];
    let source_report = replay(File::open(source)?, |_, e| {
        if let Event::Usb(f) = e {
            let k = f.channel;
            let n = counts[k];
            if (k < 2 && ((2..4).contains(&n) || (54..62).contains(&n)))
                || (k == 2 && (1..5).contains(&n))
            {
                frames[k].push(f.packet.to_vec());
            }
            counts[k] += 1;
        }
        Ok(())
    })?;
    source_report.verify()?;
    assert_eq!(source_report.link, Some(Link::RapidFill));
    assert_eq!(frames.each_ref().map(Vec::len), [10, 10, 4]);
    let report = write_session(Link::RapidFill, 0, &dst, |w| {
        let mut stream = crate::stream::Stream::rapid_fill();
        let mut imu = packet(6, 0, &[0; 164]);
        imu[64..68].copy_from_slice(&[4, 61, 160, 0]);
        let clock = Instant::now();
        let mut texture = 0;
        let mut lag = Duration::ZERO;
        for i in 0..5079u32 {
            let target = Duration::from_millis(25 * i as u64);
            std::thread::sleep(target.saturating_sub(clock.elapsed()));
            lag = lag.max(clock.elapsed().saturating_sub(target));
            let t = (u32::MAX - 510001).wrapping_add(i * 250);
            for g in 0..2 {
                for (j, s) in imu[68..].chunks_exact_mut(16).enumerate() {
                    let [a, b, c, d] = t.wrapping_add(g * 125 + j as u32 * 25 / 2).to_be_bytes();
                    s[..4].copy_from_slice(&[b, a, d, c]);
                }
                w.push(2, &imu)?;
            }
            if i % 10 == 0 {
                w.push(3, &[0; 10])?;
            }
            if i % 400 == 0 {
                println!("pair {i} max delay {lag:?} free {}", w.remaining());
            }
            if i == 5035 {
                w.push(4, &5035u64.to_le_bytes())?;
            }
            let on = (35..5035).contains(&i);
            for (ch, images) in frames.iter_mut().enumerate() {
                let (slot, id) = if ch < 2 {
                    (
                        if on {
                            2 + i as usize % 8
                        } else {
                            i as usize % 2
                        },
                        i,
                    )
                } else if i % 27 == 0 {
                    texture += 1;
                    (2 * usize::from(on) + texture as usize % 2, texture)
                } else {
                    continue;
                };
                let v = &mut images[slot];
                v[4..8].copy_from_slice(&id.to_be_bytes());
                v[12..16].copy_from_slice(&t.wrapping_add(14).to_be_bytes());
                for b in v.chunks(MAX) {
                    w.push(1, b)?;
                    stream.push(b)?;
                }
            }
        }
        stream.finish_paused(5035)?;
        println!("paced stream {:?} max delay {lag:?}", clock.elapsed());
        Ok(())
    })?;
    println!("synthetic replay {report:?}");
    report.verify()?;
    assert_eq!(report.mapping_end() - report.mapping_start(), 5000);
    Ok(())
}

#[test]
fn ordered_read_ahead_preserves_checks_and_cancellation() {
    let bytes = fixture();
    let mut events = vec![];
    let mut other = vec![];
    let a = indexed(
        &bytes[..],
        |t, _| {
            events.push(t);
            Ok(())
        },
        |_| Ok(()),
    )
    .unwrap();
    let b = parallel(
        &bytes[..],
        |t, _| {
            other.push(t);
            Ok(())
        },
        |_| Ok(()),
    )
    .unwrap();
    assert_eq!(format!("{a:?}"), format!("{b:?}"));
    assert_eq!(events, other);
    assert!(parallel(&bytes[..], |_, _| Err("cancel".into()), |_| Ok(())).is_err());
    let mut corrupt = bytes.clone();
    corrupt[33] ^= 1;
    for invalid in [
        &corrupt[..],
        &bytes[..bytes.len() - 1],
        &[bytes.as_slice(), &[1]].concat()[..],
    ] {
        assert!(parallel(invalid, |_, _| Ok(()), |_| Ok(())).is_err());
    }
}

#[test]
fn end_check_failure_flushes_prefix_without_a_clean_footer() {
    for enabled in [false, true] {
        failed_capture(enabled);
    }
}
fn failed_capture(enabled: bool) {
    let path = std::env::temp_dir().join(format!(
        "depthlab-failed-take-{}-{}.partial",
        std::process::id(),
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_nanos()
    ));
    let status = Arc::<BufferStatus>::default();
    status.enabled.store(enabled, Ordering::Relaxed);
    let result = write_buffered(Link::RapidFill, 6, &path, status.clone(), |w| {
        w.push(3, &[0; 10])?;
        Err("Return to ambient unverified".into())
    });
    assert!(
        result
            .unwrap_err()
            .to_string()
            .contains("Return to ambient")
    );
    let mut events = 0;
    assert_eq!(status.pending.load(Ordering::Relaxed), 0);
    assert_eq!(
        status.written.load(Ordering::Relaxed),
        path.metadata().unwrap().len()
    );
    let read = replay(File::open(&path).unwrap(), |_, ev| {
        if matches!(ev, Event::Cooling(_)) {
            events += 1;
        }
        Ok(())
    });
    assert_eq!(events, 1);
    let err = read.unwrap_err();
    assert_eq!(
        err.downcast_ref::<std::io::Error>().unwrap().kind(),
        std::io::ErrorKind::UnexpectedEof
    );
    std::fs::remove_file(path).unwrap();
}
