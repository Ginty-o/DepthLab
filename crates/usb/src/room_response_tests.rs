use super::super::{Stream, fold};
use crate::{
    Result,
    session::{self, Event},
};
use std::fs::File;

#[test]
#[ignore = "private interrupted Room startup, read only"]
fn interrupted_room_startup() -> Result<()> {
    let path = std::env::var_os("DEPTHLAB_ROOM_FAULT").unwrap();
    // DLFR does not store the command instant. Exercise a range of
    // plausible boundaries before the observed step at pair 37.
    for onset in [30, 33, 36] {
        replay(&path, true, onset)?;
    }
    Ok(())
}

#[test]
#[ignore = "private completed Room session, read only"]
fn complete_room_capture() -> Result<()> {
    replay(
        &std::env::var_os("DEPTHLAB_ROOM_COMPLETE").unwrap(),
        false,
        33,
    )
}

fn replay(path: &std::ffi::OsStr, interrupted: bool, onset: u64) -> Result<()> {
    let prefix = if interrupted {
        Some(session::inspect(File::open(path)?)?.0)
    } else {
        None
    };
    let mut s = Stream::continuous_fill();
    s.enable_room_response();
    let mut ambient = 0.;
    let mut seen = 0;
    let mut first = None;
    let mut legacy = None;
    let mut first_tile = None;
    let mut light_pairs = 0;
    let mut previous = 0;
    let report = session::parallel_take(
        File::open(path)?,
        prefix,
        |_, event| {
            if let Event::Usb(f) = event {
                for part in f.packet.chunks(123457) {
                    s.push(part)?;
                }
                if s.pairs() >= onset && ambient == 0. && s.texture_stats().0 >= 2 {
                    (seen, ambient) = s.texture_stats();
                    s.mark_onset();
                }
                if s.pairs() != previous {
                    previous = s.pairs();
                    if s.room.as_ref().unwrap().evidence.last() == Some(&true) {
                        first_tile.get_or_insert(s.pairs());
                        light_pairs += 1;
                    }
                }
                if s.texture_stats().0 > seen && ambient > 0. {
                    if s.light_response(ambient) && first.is_none() {
                        first = Some(s.pairs());
                        println!("response: {}", s.response_details(ambient));
                    }
                    let r = s.room.take();
                    if s.light_response(ambient) {
                        legacy.get_or_insert(s.pairs());
                    }
                    s.room = r;
                }
            }
            Ok(())
        },
        |_| Ok(()),
    )?;
    println!(
        "onset={onset} frames={:?} missing={:?} pause={:?} first_tile={first_tile:?} light_pairs={light_pairs} first_verified={first:?} standard={legacy:?}",
        report.frames, report.missing, report.pause_pair
    );
    assert!(matches!(first, Some(48..=75)));
    if interrupted {
        assert!(report.interrupted && report.verify().is_err());
        assert_eq!(first, Some(55));
        assert_eq!(first_tile, Some(37));
        assert!(legacy.is_none() && s.light_response(ambient));
        assert!(s.finish_paused(s.pairs() as usize).is_err());
    } else {
        report.verify()?;
        s.finish_paused(report.pause_pair.unwrap() as usize)?;
    }
    Ok(())
}

// Synthetic pixel fixtures exercise the native sampler. Drive the same
// rolling windows as the USB path without any device or file I/O.
const PIXELS: usize = 1536 * 1263;
fn pattern() -> Vec<u8> {
    [3, 3, 3, 3, 1, 1, 1, 1].repeat(PIXELS / 8)
}

fn means(pixels: [&[u8]; 2]) -> [f64; 2] {
    pixels.map(|p| p.iter().map(|&x| x as u64).sum::<u64>() as f64 / p.len() as f64)
}
fn pairs(s: &mut Stream, count: usize, pixels: [&[u8]; 2]) {
    repeated_pairs(s, count, pixels, means(pixels));
}
fn repeated_pairs(s: &mut Stream, count: usize, pixels: [&[u8]; 2], means: [f64; 2]) {
    for _ in 0..count {
        s.pairs += 1;
        let levels = s.rapid.as_mut().unwrap();
        levels.push(means);
        let r = s.room.as_deref_mut().unwrap();
        r.observe(levels, pixels);
        fold(levels, &mut s.folded, &mut s.bright, Some(r));
    }
}

fn start(base: &[u8]) -> Stream {
    let mut s = Stream::continuous_fill();
    s.enable_room_response();
    pairs(&mut s, 33, [base; 2]);
    s.channels[2].count = 3;
    s.channels[2].mean = 59.;
    s
}

#[test]
fn dim_room_needs_sustained_stereo_and_white_and_is_opt_in() {
    let dark = vec![1; PIXELS];
    let lit = pattern();
    let mut s = start(&dark);
    s.mark_onset();
    pairs(&mut s, 15, [&lit; 2]);
    assert!(s.light_response(38.));
    assert!(!s.light_response(58.));
    s.channels[2].count = 2;
    assert!(!s.light_response(38.));
    s.channels[2].count = 3;
    let r = s.room.take();
    assert!(!s.light_response(38.));
    s.room = r;
    pairs(&mut s, 2, [&dark; 2]);
    assert!(s.light_response(38.));
    pairs(&mut s, 1, [&dark; 2]);
    assert!(!s.light_response(38.));
}

#[test]
fn uniform_patch_noise_gain_and_single_eye_are_insufficient() {
    let dark = vec![1; PIXELS];
    let lit = pattern();
    let flat = vec![2; PIXELS];
    let mut patch = lit.clone();
    patch[1536 * 390..].fill(2);
    let mut seed = 1u32;
    let noise: Vec<_> = (0..PIXELS)
        .map(|_| {
            seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
            1 + ((seed >> 16) % 3) as u8
        })
        .collect();
    for (label, (left, right)) in [
        (&lit, &dark),
        (&flat, &lit),
        (&flat, &flat),
        (&patch, &patch),
        (&noise, &noise),
    ]
    .into_iter()
    .enumerate()
    {
        let mut s = start(&dark);
        s.mark_onset();
        pairs(&mut s, 22, [left, right]);
        assert!(
            !s.light_response(38.),
            "case {label} {}",
            s.response_details(38.)
        );
    }
    let base = [2, 2, 2, 2, 0, 0, 0, 0].repeat(PIXELS / 8);
    let scaled = [4, 4, 4, 4, 0, 0, 0, 0].repeat(PIXELS / 8);
    let mut s = start(&base);
    s.mark_onset();
    pairs(&mut s, 22, [&scaled; 2]);
    assert!(!s.light_response(38.));
}

#[test]
fn reject_early_late_or_uncommanded_transition() {
    let dark = vec![1; PIXELS];
    let lit = pattern();
    for timing in 0..4 {
        let mut s = start(&dark);
        match timing {
            0 => {
                pairs(&mut s, 2, [&lit; 2]);
                s.mark_onset();
            }
            1 => {
                s.mark_onset();
                pairs(&mut s, 8, [&dark; 2]);
            }
            2 => {
                s.mark_onset();
                pairs(&mut s, 1, [&lit; 2]);
                pairs(&mut s, 9, [&dark; 2]);
            }
            _ => {}
        }
        pairs(&mut s, 22, [&lit; 2]);
        assert!(!s.light_response(38.));
    }
}

#[test]
fn room_rollover_keeps_loss_evidence_and_requires_both_eyes_dark_at_stop() {
    let dark = vec![1; PIXELS];
    let lit = pattern();
    let mut s = start(&dark);
    s.mark_onset();
    pairs(&mut s, 340, [&lit; 2]);
    let pause = s.pairs() as usize;
    pairs(&mut s, 42, [&dark, &lit]);
    assert!(
        s.finish_paused(pause)
            .unwrap_err()
            .to_string()
            .contains("ambient")
    );
    pairs(&mut s, 12, [&dark; 2]);
    s.finish_paused(pause).unwrap();
    let mut s = start(&dark);
    s.mark_onset();
    pairs(&mut s, 20, [&lit; 2]);
    pairs(&mut s, 60, [&dark; 2]);
    // Subsequent strong returns must not count twice.
    let strong = [5, 5, 5, 5, 1, 1, 1, 1].repeat(PIXELS / 8);
    pairs(&mut s, 260, [&strong; 2]);
    let pause = s.pairs() as usize;
    pairs(&mut s, 44, [&dark; 2]);
    assert!(
        s.finish_paused(pause)
            .unwrap_err()
            .to_string()
            .contains("Sustained")
    );
}

#[test]
fn sub_half_rise_requires_a_quiet_baseline() {
    let dark = vec![1; PIXELS];
    let weak = [2, 2, 2, 1, 1, 1, 1, 1].repeat(PIXELS / 8);
    let mut s = start(&dark);
    s.mark_onset();
    pairs(&mut s, 22, [&weak; 2]);
    assert!(s.light_response(38.));
    // The same weak pattern following an unstable baseline must fail.
    let flicker = [2, 2, 1, 1, 1, 1, 1, 1].repeat(PIXELS / 8);
    let mut s = Stream::continuous_fill();
    s.enable_room_response();
    for i in 0..33 {
        let p = if i % 2 == 0 { &dark } else { &flicker };
        pairs(&mut s, 1, [p; 2]);
    }
    s.channels[2].count = 3;
    s.channels[2].mean = 59.;
    s.mark_onset();
    pairs(&mut s, 22, [&weak; 2]);
    assert!(!s.light_response(38.));
    assert!(s.response_details(38.).contains("no sustained"));
}

#[test]
#[ignore = "private E176 IR-only wall and hallway flashes, read only"]
fn independent_ir_windows() -> Result<()> {
    let root = std::path::PathBuf::from(std::env::var_os("DEPTHLAB_ROOM_FLASHES").unwrap());
    for (name, lit) in [("hall176.dlfr", 19), ("room176a.dlfr", 18)] {
        // 20 Hz captures have no startup discard or white. Align their
        // first fifteen real ambient pairs with the normal baseline window.
        // Only exercise the stereo evidence, never synthesize RGB approval.
        let aligned = || {
            let mut r = super::Room::default();
            r.evidence.resize(10, false);
            (r, vec![[0.; 2]; 10])
        };
        let (mut r, mut levels) = aligned();
        let (mut dark, mut tail) = aligned();
        let mut left = Vec::new();
        let mut id = 0;
        let mut scores = Vec::new();
        let mut runtime = std::time::Duration::ZERO;
        let report = crate::recording::replay(File::open(root.join(name))?, |f| {
            if f.channel == 2 {
                return Ok(());
            }
            let start = crate::planes::pixel_start(false);
            let image = &f.packet[start..start + PIXELS];
            if f.channel == 0 {
                id = f.id;
                left.clear();
                left.extend_from_slice(image);
            } else {
                assert_eq!(id, f.id);
                if scores.len() == lit - 1 {
                    r.onset = Some(levels.len() as u64);
                }
                let images = [left.as_slice(), image];
                let value = means(images);
                // Simulate a missing light using the real post-flash tail.
                if scores.len() >= lit + 10 {
                    if tail.len() == 26 {
                        dark.onset = Some(tail.len() as u64);
                    }
                    tail.push(value);
                    dark.observe(&tail, images);
                }
                levels.push(value);
                let now = std::time::Instant::now();
                r.observe(&levels, images);
                runtime += now.elapsed();
                scores.push(r.common);
            }
            Ok(())
        })?;
        assert_eq!(report.missing[..2], [0, 0]);
        let hits = |v: &[usize]| v.iter().filter(|&&n| n >= super::MIN_TILES).count();
        println!(
            "{name} lit tiles {:?}, dark peak {}/108, {:.0} us/pair",
            &scores[lit..lit + 7],
            dark.peak,
            runtime.as_secs_f64() * 1e6 / scores.len() as f64
        );
        assert!(r.timely && !r.recent() && !r.residual());
        assert!(tail.len() >= 39 && dark.onset.is_some());
        assert!(!dark.timely && !dark.evidence.iter().any(|&v| v));
        assert!(hits(&scores[lit..lit + 7]) >= 6);
        assert_eq!(hits(&scores[lit + 10..]), 0);
    }
    Ok(())
}

#[test]
#[ignore = "private E183 continuous Room interruption"]
fn moving_room_watchdog() -> Result<()> {
    let path = std::env::var_os("DEPTHLAB_ROOM_MOVING").unwrap();
    let limit = session::inspect(File::open(&path)?)?.0;
    let mut s = Stream::continuous_fill();
    s.enable_room_response();
    let mut ambient = 0.;
    let mut seen = 0;
    let mut last = 0;
    let mut global = 0;
    let mut longest = 0;
    let mut end = 0;
    let mut matched = Vec::new();
    let mut peak = std::time::Duration::ZERO;
    let report = session::parallel_take(
        File::open(path)?,
        Some(limit),
        |us, event| {
            let Event::Usb(f) = event else { return Ok(()) };
            for chunk in f.packet.chunks(123457) {
                s.push(chunk)?;
            }
            end = us;
            let (n, y) = s.texture_stats();
            if ambient == 0. && s.pairs() >= 33 && n >= 2 {
                ambient = y;
                seen = n;
                s.mark_onset();
            }
            if ambient > 0. && n > seen {
                let t = std::time::Instant::now();
                let accepted = s.light_response(ambient);
                peak = peak.max(t.elapsed());
                if accepted {
                    if last > 0 {
                        longest = longest.max(us - last);
                    }
                    last = us;
                    seen = n;
                    if y > ambient * 1.08 + 1. {
                        global = us;
                    } else {
                        println!("color {n} {}", s.response_details(ambient));
                        matched.push(n);
                    }
                }
            }
            Ok(())
        },
        |_| Ok(()),
    )?;
    println!(
        "longest confirmed interval {longest} us, last absolute check {} us before end, final check {} us before end, peak cost {peak:?}",
        end - global,
        end - last
    );
    assert!(report.interrupted && report.verify().is_err());
    assert_eq!(report.frames[1], 911);
    assert_eq!(report.exposure_changes, [(57, 2000)]);
    // The last saved packet can precede the host timer firing.
    // Five 40 Hz pairs follow the final color sample in this fixture.
    assert!(end - global > 1_450_000 && end - last < 6 * 25_000);
    assert!(longest.max(end - last) < 1_500_000);
    assert_eq!(matched, [33, 34]);
    assert!(s.finish_paused(911).is_err());
    Ok(())
}

use super::super::watch::Watch;
use std::time::Duration;

#[test]
fn verified_room_warns_for_darkness_but_requires_both_streams() {
    let dark = vec![1; PIXELS];
    let lit = pattern();
    let ms = Duration::from_millis;
    let mut s = start(&dark);
    let mut w = Watch::default();
    s.mark_onset();
    w.start(2);
    pairs(&mut s, 15, [&lit; 2]);
    w.update(ms(500), &mut s, 38.).unwrap();
    assert!(w.verified() && !w.weak());
    assert!(w.update(ms(2001), &mut s, 38.).is_err());
    s.channels[2].count = 4;
    s.channels[2].mean = 24.;
    // New RGB with an old IR window cannot keep the scanner running.
    assert!(w.update(ms(2001), &mut s, 38.).is_err());
    pairs(&mut s, 24, [&lit; 2]);
    let room = s.room.take();
    assert!(w.update(ms(2001), &mut s, 38.).is_err());
    s.room = room;
    w.update(ms(2001), &mut s, 38.).unwrap();
    assert!(w.weak());
    pairs(&mut s, 25, [&dark; 2]);
    s.channels[2].count = 5;
    w.update(ms(2700), &mut s, 38.).unwrap();
    pairs(&mut s, 40, [&dark; 2]);
    assert!(w.update(ms(4201), &mut s, 38.).is_err());
}

#[test]
fn room_warns_and_recovers_across_rolling_windows_and_ends_dark() {
    let dark = vec![1; PIXELS];
    let lit = pattern();
    let mut s = start(&dark);
    s.mark_onset();
    let mut w = Watch::default();
    w.start(2);
    pairs(&mut s, 15, [&lit; 2]);
    w.update(Duration::from_millis(375), &mut s, 38.).unwrap();
    let levels = means([&lit; 2]);
    for i in 1..=2430 {
        if i < 1000 {
            repeated_pairs(&mut s, 1, [&dark; 2], [1.; 2]);
        } else {
            repeated_pairs(&mut s, 1, [&lit; 2], levels);
        }
        if i % 27 == 0 {
            s.channels[2].count += 1;
            s.channels[2].mean = if i < 270 { 24. } else { 69. };
        }
        w.update(Duration::from_millis(375 + i * 25), &mut s, 38.)
            .unwrap();
        if i == 900 {
            assert!(w.weak());
        }
    }
    assert!(!w.weak());
    let stop = s.pairs() as usize;
    pairs(&mut s, 44, [&dark; 2]);
    s.finish_paused(stop).unwrap();
}

#[test]
fn verified_room_ends_in_a_dim_view_and_still_checks_both_eyes() {
    let dark = vec![1; PIXELS];
    let lit = pattern();
    let mut s = start(&dark);
    s.mark_onset();
    let mut w = Watch::default();
    w.start(2);
    pairs(&mut s, 15, [&lit; 2]);
    w.update(Duration::from_millis(375), &mut s, 38.).unwrap();
    assert!(w.verified());
    pairs(&mut s, 150, [&dark; 2]);
    let stop = s.pairs() as usize;
    pairs(&mut s, 44, [&lit, &dark]);
    assert!(s.finish_paused(stop).is_err());
    pairs(&mut s, 15, [&dark; 2]);
    s.finish_paused(stop).unwrap();
}

#[test]
fn no_room_fallback_during_startup_or_after_a_stale_frame() {
    let dark = vec![1; PIXELS];
    let lit = pattern();
    let ms = Duration::from_millis;
    let mut s = start(&dark);
    s.mark_onset();
    pairs(&mut s, 15, [&lit; 2]);
    let mut w = Watch::default();
    w.start(2);
    assert!(w.update(ms(1051), &mut s, 58.).is_err());
    assert!(!w.verified());
    w.start(2);
    w.update(ms(500), &mut s, 38.).unwrap();
    s.channels[2].count = 4;
    s.channels[2].mean = 24.;
    w.update(ms(810), &mut s, 38.).unwrap();
    pairs(&mut s, 24, [&lit; 2]);
    assert!(w.update(ms(2311), &mut s, 38.).is_err());
}

#[test]
#[ignore = "private E184 Room sweeps, offline only"]
fn room_sweep_response() -> Result<()> {
    for (k, expected) in [(1, 610), (2, 443)] {
        let path = std::env::var_os(format!("DEPTHLAB_ROOM_SWEEP_{k}")).unwrap();
        let limit = session::inspect(File::open(&path)?)?.0;
        let mut s = Stream::continuous_fill();
        s.enable_room_response();
        let mut start = None;
        let mut w = Watch::default();
        let mut end = 0;
        let report = session::parallel_take(
            File::open(path)?,
            Some(limit),
            |us, e| {
                let Event::Usb(f) = e else { return Ok(()) };
                for chunk in f.packet.chunks(123457) {
                    s.push(chunk)?;
                }
                end = us;
                let (n, y) = s.texture_stats();
                if start.is_none() && s.pairs() >= 33 && n >= 2 {
                    start = Some((us, y));
                    w.start(n);
                    s.mark_onset();
                }
                if let Some((t, ambient)) = start {
                    w.update(Duration::from_micros(us - t), &mut s, ambient)?;
                }
                Ok(())
            },
            |_| Ok(()),
        )?;
        assert!(report.interrupted && report.verify().is_err());
        assert_eq!(report.frames[1], expected);
        assert!(w.verified());
        let (t, ambient) = start.unwrap();
        w.update(Duration::from_micros(end - t + 30000), &mut s, ambient)?;
        assert!(w.weak());
        assert!(s.finish_paused(expected as usize).is_err());
    }
    Ok(())
}

#[test]
#[ignore = "Private E185 Room take. Replay image evidence and timer without USB."]
fn room_weak_return_sweep() -> Result<()> {
    let path = std::env::var_os("DEPTHLAB_ROOM_WEAK").unwrap();
    let limit = session::inspect(File::open(&path)?)?.0;
    let mut s = Stream::continuous_fill();
    s.enable_room_response();
    let mut w = Watch::default();
    let mut start = None;
    let mut seen = 0;
    let mut end = 0;
    let mut last = 0;
    let mut gap = 0;
    let mut peak = 0;
    let mut hits = 0;
    let mut count = 0;
    let report = session::parallel_take(
        File::open(path)?,
        Some(limit),
        |us, e| {
            let Event::Usb(f) = e else { return Ok(()) };
            for c in f.packet.chunks(123457) {
                s.push(c)?;
            }
            let (n, y) = s.texture_stats();
            end = us;
            if count != s.pairs() {
                count = s.pairs();
                hits += usize::from(s.room.as_ref().unwrap().evidence.last() == Some(&true));
            }
            if seen != n {
                if last != 0 {
                    peak = peak.max(us - last);
                }
                seen = n;
                last = us;
            }
            if start.is_none() && count >= 33 && n >= 2 {
                s.mark_onset();
                w.start(n);
                start = Some((us, y));
            }
            if let Some((t, ambient)) = start {
                w.update(Duration::from_micros(us - t), &mut s, ambient)?;
                if s.room.as_ref().unwrap().recent() {
                    gap = us;
                }
            }
            Ok(())
        },
        |_| Ok(()),
    )?;
    println!(
        "color age {} / stereo age {} / peak color gap {peak} / positive pairs {hits} / {report:?}",
        end - last,
        end - gap
    );
    assert_eq!(report.frames[1], 4479);
    assert!(count.abs_diff(4479) <= 1);
    let (t, ambient) = start.unwrap();
    w.update(Duration::from_micros(end - t + 30000), &mut s, ambient)?;
    assert!(w.verified() && w.weak());
    assert!(report.interrupted);
    Ok(())
}
