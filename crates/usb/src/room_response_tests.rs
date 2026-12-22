use super::super::{Stream, fold};
use crate::{
    Result,
    session::{self, Event},
};
use std::fs::File;

#[test]
#[ignore = "private interrupted Room startup, read only"]
fn interrupted_room_startup() -> Result<()> {
    replay(std::env::var_os("DEPTHLAB_ROOM_FAULT").unwrap(), true)
}

#[test]
#[ignore = "private completed Room session, read only"]
fn complete_room_capture() -> Result<()> {
    replay(std::env::var_os("DEPTHLAB_ROOM_COMPLETE").unwrap(), false)
}

fn replay(path: std::ffi::OsString, interrupted: bool) -> Result<()> {
    let prefix = if interrupted {
        Some(session::inspect(File::open(&path)?)?.0)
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
    let report = session::parallel_take(
        File::open(path)?,
        prefix,
        |_, event| {
            if let Event::Usb(f) = event {
                for part in f.packet.chunks(123457) {
                    s.push(part)?;
                }
                // The host command isn't stored in DLFR. Replay a typical
                // pre-light command boundary after the second texture frame.
                if s.pairs() >= 33 && ambient == 0. && s.texture_stats().0 >= 2 {
                    (seen, ambient) = s.texture_stats();
                    s.mark_onset();
                }
                if s.room.as_ref().unwrap().common >= 24 {
                    first_tile.get_or_insert(s.pairs());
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
        "frames={:?} missing={:?} pause={:?} first_tile={first_tile:?} first_verified={first:?} standard={legacy:?}",
        report.frames, report.missing, report.pause_pair
    );
    assert!(matches!(first, Some(48..=75)));
    if interrupted {
        assert!(report.interrupted && report.verify().is_err());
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

fn pairs(s: &mut Stream, count: usize, pixels: [&[u8]; 2]) {
    let means = pixels.map(|p| p.iter().map(|&x| x as u64).sum::<u64>() as f64 / p.len() as f64);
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
