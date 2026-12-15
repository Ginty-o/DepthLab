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
fn fixture() -> Vec<u8> {
    let mut imu = vec![4, 61, 160, 0];
    for i in 0u16..10 {
        imu.extend([0, 0]);
        imu.extend((i * 12).to_le_bytes());
        imu.extend([255; 12]);
    }
    imu.extend([254, 1, 254, 1]);
    let jpeg = [255, 216, 255, 217, 254, 1, 254, 1];
    let body = [
        packet(6, 0, &imu),
        packet(0, 16, &jpeg),
        packet(7, 0, &jpeg),
    ]
    .concat();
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
