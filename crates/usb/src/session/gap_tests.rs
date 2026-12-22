//! Offline wire-level tests. Neither test opens a device.
use super::*;
use crate::stream::Stream;
use std::{fs::File, io::Write};

#[test]
#[ignore = "requires private E165 unverified recording"]
fn gap_fixture_original_transfers() -> Result<()> {
    let f = File::open(std::env::var("DEPTHLAB_GAP_PREFIX")?)?;
    let size = f.metadata()?.len();
    assert_eq!(size, 12_742_061_729);
    let mut input = BufReader::with_capacity(2 << 20, f);
    header(&mut input)?;
    let mut remaining = size - 8;
    let mut p = Packet::default();
    let mut continuous = Stream::continuous_fill();
    let mut previous = Stream::rapid_fill();
    let mut old_stop = None;
    let mut n = 0u64;
    while remaining > 0 {
        p.read(&mut input)?;
        p.verify();
        assert!(p.valid && !p.end());
        assert_eq!(p.buf[0], Link::RapidFill as u8);
        assert_eq!(p.buf[2..10], n.to_le_bytes());
        n += 1;
        if p.buf[1] == 1 {
            let data = &p.buf[22..];
            if old_stop.is_none()
                && let Err(e) = previous.push(data)
            {
                old_stop = Some(e.to_string());
            }
            continuous.push(data)?;
        }
        remaining -= p.buf.len() as u64 + 8;
    }
    assert_eq!(
        old_stop.as_deref(),
        Some("Stream 0: Frame discontinuity 19321->19323, ticks 500")
    );
    assert_eq!(continuous.pairs(), 3176);
    println!(
        "{n} complete blocks, legacy {old_stop:?}, continuous {}",
        continuous.summary()
    );
    Ok(())
}

// Check the real strides, phase transitions, index, checksums and footer with
// a disposable session. The synthetic dark tail is independent of the fixture.
#[test]
#[ignore = "writes and reads about 690 MB of generated USB data"]
fn gap_fixture_synthetic_round_trip() -> Result<()> {
    use crate::session::{Block, put};
    let dir = std::env::temp_dir();
    let path = dir.join(format!(
        "depthlab-gap-{}-{}.bin",
        std::process::id(),
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)?
            .as_nanos()
    ));
    let mut out = std::io::BufWriter::new(File::create_new(&path)?);
    out.write_all(MAGIC)?;
    let mut n = 0;
    let mut live = Stream::continuous_fill();
    let position = std::cell::Cell::new((8u64, 0u64));
    let mut split_at = (0, 0);
    let mut emit = |kind, bytes: &[u8]| -> Result<()> {
        for part in bytes.chunks(MAX) {
            put(
                &mut out,
                Link::RapidFill,
                n,
                Block {
                    kind,
                    us: n,
                    data: part.to_vec(),
                },
            )?;
            if kind == 1 {
                live.push(part)?;
            }
            n += 1;
            position.set((position.get().0 + 30 + part.len() as u64, n));
        }
        Ok(())
    };
    let mut imu = vec![0u8; 228];
    imu[..4].copy_from_slice(&[61, 64, 6, 0]);
    imu[8..12].copy_from_slice(&164u32.to_be_bytes());
    imu[56..64].copy_from_slice(&[254, 1].repeat(4));
    imu[64..68].copy_from_slice(&[4, 61, 160, 0]);
    let mut ordinal = 0u64;
    for i in 0..174u32 {
        let t = (u32::MAX - 18001).wrapping_add(i * 250);
        for j in 0..2 {
            for (k, sample) in imu[68..].chunks_exact_mut(16).enumerate() {
                let [a, b, c, d] = t.wrapping_add(j * 125 + k as u32 * 25 / 2).to_be_bytes();
                sample[..4].copy_from_slice(&[b, a, d, c]);
            }
            emit(2, &imu)?;
        }
        if i % 10 == 0 {
            emit(3, &[0; 10])?;
        }
        if i == 74 {
            split_at = position.get();
        }
        if i == 87 {
            emit(
                6,
                &[
                    ordinal.to_le_bytes().to_vec(),
                    2000u16.to_le_bytes().to_vec(),
                ]
                .concat(),
            )?;
        }
        if i == 130 {
            emit(4, &ordinal.to_le_bytes())?;
        }
        for (kind, sensor, len, declared) in [
            (0, 0, 1941504, 1941441u32),
            (0, 16, 1941505, 1941440),
            (7, 0, 3456065, 1),
        ] {
            let color = kind == 7;
            if (color && i % 27 != 0) || (!color && matches!(i, 60 | 110)) {
                continue;
            }
            let id = if color {
                i / 27
            } else {
                (u32::MAX - 70).wrapping_add(i)
            };
            let mut b = vec![if (35..130).contains(&i) { 27 } else { 3 }; len];
            b[..64].fill(0);
            b[..4].copy_from_slice(&[61, 64, kind, sensor]);
            b[4..8].copy_from_slice(&id.to_be_bytes());
            b[8..12].copy_from_slice(&declared.to_be_bytes());
            b[12..16].copy_from_slice(&t.wrapping_add(14).to_be_bytes());
            b[56..64].copy_from_slice(&[254, 1].repeat(4));
            b[1600] = i as u8;
            b[1601] = 255;
            emit(1, &b)?;
            ordinal += u64::from(sensor == 16);
        }
    }
    emit(0, &0u64.to_le_bytes())?;
    out.flush()?;
    drop(out);
    live.finish_paused(128)?;
    let indexed = super::indexed(File::open(&path)?, |_, _| Ok(()), |_| Ok(()));
    let parallel = super::parallel(File::open(&path)?, |_, _| Ok(()), |_| Ok(()));
    let (bytes, next) = split_at;
    let truncated =
        || -> Result<_> { Ok(File::open(&path)?.take(bytes + 1941504 + 8 * 30 + 412_000)) };
    let (good, reason) = prefix::inspect(truncated()?)?;
    assert!(reason.contains("footer"));
    assert_eq!((good.pairs, good.missing, good.end), (73, 1, 73));
    let run = |limit| parallel_take(truncated()?, Some(limit), |_, _| Ok(()), |_| Ok(()));
    let r = run(good)?;
    assert!(r.unpaired_left && r.interrupted && r.verify().is_err());
    assert_eq!(r.mapping_end(), 73);
    assert!(
        run(Prefix {
            fingerprint: good.fingerprint ^ 1,
            ..good
        })
        .is_err()
    );
    assert!(super::parallel(truncated()?, |_, _| Ok(()), |_| Ok(())).is_err());
    let (paused, _) = prefix::inspect(File::open(&path)?.take(position.get().0 - 38))?;
    assert_eq!((paused.pairs, paused.end, paused.missing), (172, 128, 2));
    // Supply a checksum-valid jump by multiple periods after the 73 good pairs.
    let mut bad = vec![0; 1941504];
    bad[..4].copy_from_slice(&[61, 64, 0, 0]);
    bad[4..8].copy_from_slice(&(u32::MAX - 70).wrapping_add(80).to_be_bytes());
    bad[8..12].copy_from_slice(&1941441u32.to_be_bytes());
    bad[12..16].copy_from_slice(&(u32::MAX - 18001).wrapping_add(80 * 250 + 14).to_be_bytes());
    bad[56..64].copy_from_slice(&[254, 1].repeat(4));
    let mut burst = vec![];
    for (k, chunk) in bad.chunks(MAX).enumerate() {
        put(
            &mut burst,
            Link::RapidFill,
            next + k as u64,
            Block {
                kind: 1,
                us: next + k as u64,
                data: chunk.to_vec(),
            },
        )?;
    }
    let interrupted = |tail: Vec<u8>| -> Result<_> {
        prefix::inspect(
            File::open(&path)?
                .take(bytes)
                .chain(std::io::Cursor::new(tail)),
        )
    };
    let (saved, reason) = interrupted(burst.clone())?;
    assert!(reason.contains("burst"), "{reason}");
    assert_eq!(saved.pairs, 73);
    burst[99] ^= 1;
    let (saved, reason) = interrupted(burst)?;
    assert!(reason.contains("checksum"));
    assert_eq!(saved.blocks, next);
    assert_eq!(saved.pairs, 73);
    std::fs::remove_file(path)?;
    for r in [indexed?, parallel?] {
        r.verify()?;
        assert_eq!(r.missing, [2, 2, 0]);
        assert_eq!(r.frames, [172, 172, 7]);
        assert_eq!(r.mapping_end(), 128);
        assert_eq!(r.exposure_changes, [(86, 2000)]);
        println!("{r:?}");
    }
    Ok(())
}

#[test]
#[ignore = "requires a private interrupted recording"]
fn inspect_interruption() -> Result<()> {
    for path in std::env::split_paths(&std::env::var_os("DEPTHLAB_INTERRUPTED").unwrap()) {
        let (prefix, reason) = prefix::inspect(File::open(&path)?)?;
        println!("{prefix:?} {reason}");
        let mut last = [None; 2];
        let r = parallel_take(
            File::open(path)?,
            Some(prefix),
            |_, _| Ok(()),
            |i| {
                if i.channel < 2 {
                    if let Some((id, t, us)) = last[i.channel]
                        && i.id.wrapping_sub(id) > 1
                    {
                        println!(
                            "eye {} {} -> {} tick delta {} host delta {}us",
                            i.channel,
                            id,
                            i.id,
                            i.ticks.wrapping_sub(t),
                            i.host_us - us
                        );
                    }
                    last[i.channel] = Some((i.id, i.ticks, i.host_us));
                }
                Ok(())
            },
        )?;
        assert!(r.interrupted && r.verify().is_err());
        assert_eq!(r.mapping_end(), prefix.end);
        println!("{r:?}");
    }
    Ok(())
}

#[test]
#[ignore = "E186 private wireless Room trial, writes a fresh offline fixture"]
fn wireless_mapping_boundary() -> Result<()> {
    use crate::session::{Block, put};
    let mut input = BufReader::new(File::open(std::env::var("DEPTHLAB_ROOM_TAKE")?)?);
    header(&mut input)?;
    let mut out = File::create_new(std::env::var("DEPTHLAB_WIFI_FIXTURE")?)?;
    out.write_all(MAGIC)?;
    let mut n = 0;
    let mut p = Packet::default();
    let mut inserted = false;
    loop {
        p.read(&mut input)?;
        p.verify();
        assert!(p.valid);
        assert_eq!(p.buf[0], Link::WirelessScan as u8);
        let us = u64::from_le_bytes(p.buf[10..18].try_into()?);
        let kind = p.buf[1];
        if kind == 6 && !inserted {
            // The short attended test logged the first exposure change on
            // the same iteration that both light responses were verified.
            put(
                &mut out,
                Link::WirelessScan,
                n,
                Block {
                    kind: 5,
                    us,
                    data: p.buf[22..30].to_vec(),
                },
            )?;
            n += 1;
            inserted = true;
        }
        put(
            &mut out,
            Link::WirelessScan,
            n,
            Block {
                kind,
                us,
                data: p.buf[22..].to_vec(),
            },
        )?;
        n += 1;
        if p.end() {
            break;
        }
    }
    drop(out);
    assert!(inserted);
    let report = crate::session::survey(
        File::open(std::env::var("DEPTHLAB_WIFI_FIXTURE")?)?,
        None,
        |_, _| Ok(()),
    )?;
    report.verify()?;
    assert_eq!(report.mapping_start()..report.mapping_end(), 39..115);
    assert_eq!(report.frames, [127; 3]);
    Ok(())
}
