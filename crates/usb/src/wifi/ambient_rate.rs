//! Operator-only. No illumination enable, lighting commands only request dark.
//! Hold the reader open through camera STOP. Preserve original packet order.
use super::*;
use crate::trace::Header;
use std::{fs::File, io::Write};
#[test]
#[ignore = "Attended direct Wi-Fi ambient rate check, 3 seconds, no lighting"]
fn ambient_rate_check() -> Result<()> {
    if std::env::var("DL_ATTENDED").as_deref() != Ok("wifi-ambient") {
        return Err("Attended ambient test only".into());
    }
    let rate = Rate::from_hz(std::env::var("DL_HZ")?.parse()?).ok_or("unsupported rate")?;
    let rgb_test = std::env::var("DL_VARY").as_deref() == Ok("network-rgb10");
    let (mode, color, late) = match std::env::var("DL_VARY").as_deref() {
        Err(_) | Ok("default") => (0, 1, false),
        Ok("late") => (0, 1, true),
        Ok("feature") => (0, 0, true),
        Ok("network" | "network-rgb10") => (1, 1, true),
        Ok("early") => (1, 1, false),
        Ok("network-feature") => (1, 0, true),
        _ => return Err("unsupported variation".into()),
    };
    println!("mode={mode} texture={color} late={late}");
    let mut file = File::create_new(std::env::var("DL_FRESH_DATA")?)?;
    let mut s = Session::open(true)?;
    s.snapshot()?;
    if s.read::<1>(51)? != [0] {
        return Err("IMU busy".into());
    }
    let mut data = s
        .data
        .as_ref()
        .ok_or("missing camera socket")?
        .try_clone()?;
    data.set_read_timeout(Some(MS(50)))?;
    s.ctrl.set_read_timeout(Some(MS(5000)))?;
    s.set(26, &[0, 0])?;
    s.dark()?;
    let mut guard = Shutdown {
        s: &mut s,
        done: false,
    };
    let reader = std::thread::spawn(move || -> std::io::Result<Vec<u8>> {
        let mut raw = Vec::new();
        let mut b = vec![0; 131072];
        let start = Instant::now();
        let mut last = start;
        loop {
            match data.read(&mut b) {
                Ok(0) => return Err(std::io::Error::other("EOF before quiet")),
                Ok(n) => {
                    last = Instant::now();
                    raw.extend_from_slice(&b[..n]);
                }
                Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) => {
                    if !raw.is_empty() && last.elapsed() >= MS(850) {
                        return Ok(raw);
                    }
                }
                Err(e) => return Err(e),
            }
            if raw.len() > 128 * 1024 * 1024 || start.elapsed() > MS(14000) {
                return Err(std::io::Error::other(
                    "Input did not settle or exceeded rate trial budget",
                ));
            }
        }
    });
    let s = &mut guard.s;
    let trial = (|| -> Result<()> {
        s.set(20, &[mode])?;
        s.set(17, &if late { Rate::Hz20 } else { rate }.command())?;
        s.set(36, &[0])?;
        s.set(31, &[1])?;
        s.set(30, &[1, 0, 0])?;
        s.snapshot()?;
        s.set(51, &[1])?;
        if s.read::<1>(51)? != [1] {
            return Err("IMU start".into());
        }
        s.set(26, &[1, color])?;
        if late {
            s.set(17, &rate.command())?;
        }
        if rgb_test {
            // Volatile period only. Check actual intervals even when acknowledged.
            let response = s.set(17, &[16, 0, 1, 134, 160]);
            println!("RGB 100000us={response:?}");
            response?;
        }
        println!("period_ack_us={}", rate.period_us());
        s.set(18, &[16, 11, 184])?;
        s.set(18, &[8, 2, 138])?;
        s.set(19, &[8, 1, 144])?;
        let start = Instant::now();
        while start.elapsed() < MS(3000) {
            s.telemetry()?.validate()?;
            if reader.is_finished() {
                return Err("image input interrupted".into());
            }
            std::thread::sleep(MS(175));
        }
        Ok(())
    })();
    let t = Instant::now();
    let shutdown = guard.stop();
    let color_restore = if rgb_test {
        guard.s.set(17, &[16, 0, 0, 195, 80])
    } else {
        Ok(())
    };
    println!("RGB reset={color_restore:?}");
    let restored = guard.s.set(17, &Rate::Hz20.command());
    let reset = if mode != 0 {
        guard.s.set(20, &[0])
    } else {
        Ok(())
    };
    guard.done = shutdown.is_ok();
    println!("mode restore={reset:?}");
    println!(
        "camera stop and IMU readback={shutdown:?} restore 50000={restored:?} stop_ms={}",
        t.elapsed().as_millis()
    );
    shutdown?;
    color_restore?;
    restored?;
    reset?;
    guard.s.snapshot()?;
    trial?;
    let raw = reader.join().map_err(|_| "reader failed")??;
    let mut tail = Vec::new();
    guard.s.receive(&mut tail, MS(350), false)?;
    println!("quiet tail bytes={} total={}", tail.len(), raw.len());
    if !tail.is_empty() {
        return Err("late input".into());
    }
    file.write_all(&raw)?;
    summarize(&raw)
}
fn summarize(raw: &[u8]) -> Result<()> {
    let mut bytes = raw;
    let mut images: [Vec<(u32, u32)>; 2] = Default::default();
    let mut samples = 0;
    while !bytes.is_empty() {
        let h = Header::parse(bytes.get(..64).ok_or("partial")?).ok_or("header")?;
        let n = 64 + h.declared as usize;
        let p = bytes.get(..n).ok_or("partial payload")?;
        if h.kind == 6 {
            samples += 10;
        } else {
            let ch = match (h.kind, h.sensor) {
                (0, 16) => 0,
                (7, 0) => 1,
                _ => return Err("unexpected camera".into()),
            };
            let ticks = u32::from_be_bytes(p[12..16].try_into()?);
            let mut decoder = zune_jpeg::JpegDecoder::new(std::io::Cursor::new(&p[64..n - 4]));
            decoder.decode_headers()?;
            let info = decoder.info().ok_or("missing image info")?;
            if images[ch].is_empty() {
                println!("ch={ch} {}x{}", info.width, info.height);
            }
            if !matches!(
                (ch, info.width, info.height),
                (0, 1536, 2528) | (0, 1280, 2048) | (1, 1280, 800)
            ) {
                return Err("unexpected image size".into());
            }
            decoder.decode()?;
            images[ch].push((h.frame, ticks));
        }
        bytes = &bytes[n..];
    }
    println!("IMU samples {samples}");
    for (ch, v) in images.iter().enumerate() {
        if v.len() < 2 {
            println!("ch={ch} count={}", v.len());
            continue;
        }
        let mut dt = std::collections::BTreeMap::new();
        let mut gaps = 0;
        for w in v.windows(2) {
            *dt.entry(w[1].1.wrapping_sub(w[0].1)).or_insert(0) += 1;
            gaps += usize::from(w[1].0.wrapping_sub(w[0].0) != 1);
        }
        println!(
            "ch={ch} count={} fps={:.3} gaps={gaps} ticks={dt:?}",
            v.len(),
            10000. * (v.len() - 1) as f64 / v.last().unwrap().1.wrapping_sub(v[0].1) as f64
        );
    }
    Ok(())
}

// Private offline crop registration. Do not read from a device.
#[test]
#[ignore = "Local stationary camera fixtures"]
fn crop_images() -> Result<()> {
    use zune_jpeg::{
        JpegDecoder,
        zune_core::{colorspace::ColorSpace, options::DecoderOptions},
    };
    let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../local/E187");
    for stem in ["ambient30", "network-feature30", "network30", "ambient40"] {
        let raw = std::fs::read(dir.join(format!("{stem}.bin")))?;
        let mut bytes = raw.as_slice();
        let mut sum = Vec::<u16>::new();
        let mut i = 0;
        while !bytes.is_empty() {
            let h = Header::parse(bytes.get(..64).ok_or("partial")?).ok_or("header")?;
            let n = 64 + h.declared as usize;
            let p = bytes.get(..n).ok_or("partial")?;
            if h.kind == 0 {
                i += 1;
                if i > 5 {
                    let data = JpegDecoder::new_with_options(
                        std::io::Cursor::new(&p[64..n - 4]),
                        DecoderOptions::default().jpeg_set_out_colorspace(ColorSpace::Luma),
                    )
                    .decode()?;
                    if sum.is_empty() {
                        sum.resize(data.len(), 0);
                    }
                    assert_eq!(sum.len(), data.len());
                    for (a, b) in sum.iter_mut().zip(data) {
                        *a += u16::from(b);
                    }
                }
            }
            bytes = &bytes[n..];
        }
        std::fs::write(
            dir.join(format!("{stem}.sum")),
            sum.into_iter()
                .flat_map(u16::to_le_bytes)
                .collect::<Vec<_>>(),
        )?;
    }
    Ok(())
}
