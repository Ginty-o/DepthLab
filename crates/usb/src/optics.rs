//! Supervised optical probes with ambient controls. The separate rapid
//! timing experiment is isolated from the fixed three-second sessions.
#[path = "optics_timing.rs"]
mod rapid;
use crate::{
    Result,
    button::open_hid,
    camera::{Profile, cooling},
    initialization,
    live::{self, Light},
    planes::planes,
    readiness,
};
pub(crate) use rapid::Bracket;
pub use rapid::timing;
pub fn trial(name: &str) -> Result<()> {
    let light = match name {
        "texture" => Light::Texture,
        "ir" => Light::Infrared,
        _ => return Err("Expected texture or ir".into()),
    };
    run(light, None, Profile::Reference)
}

/// Supervised stationary IR capture with the existing monitored optical trial.
pub fn ir_pair_burst(dir: &std::path::Path) -> Result<()> {
    ir_at(dir, "2000")
}

fn ir_profile(value: &str) -> Result<Profile> {
    match value {
        "650" => Ok(Profile::ShortMono),
        "2000" => Ok(Profile::Reference),
        "4000" => Ok(Profile::LongMono),
        _ => Err("Expected mono exposure 650, 2000 or 4000".into()),
    }
}

#[test]
fn fixed_mono_profiles() {
    for v in [650, 2000, 4000] {
        assert_eq!(
            ir_profile(&v.to_string()).unwrap().settings(),
            (v, 400, 3000)
        );
    }
    for v in ["0", "-1", "8000", "auto"] {
        assert!(ir_profile(v).is_err());
    }
}

/// One monitored IR pulse. Vary camera integration only, never emitter power.
pub fn ir_at(dir: &std::path::Path, value: &str) -> Result<()> {
    let profile = ir_profile(value)?;
    std::fs::create_dir(dir)?;
    println!("mono_exposure_request={value} gain=400");
    run(Light::Infrared, Some(dir), profile)
}

pub fn white_chart(dir: &std::path::Path) -> Result<()> {
    white_at(dir, "3000")
}

fn white_profile(value: &str) -> Result<Profile> {
    match value {
        "1000" => Ok(Profile::ShortColor),
        "2000" => Ok(Profile::MidColor),
        "3000" => Ok(Profile::Reference),
        _ => Err("Expected texture exposure 1000, 2000 or 3000".into()),
    }
}

#[test]
fn only_texture_exposure_changes() {
    for v in [1000, 2000, 3000] {
        assert_eq!(
            white_profile(&v.to_string()).unwrap().settings(),
            (2000, 400, v)
        );
    }
    assert!(white_profile("4000").is_err());
}

pub fn white_at(dir: &std::path::Path, value: &str) -> Result<()> {
    let profile = white_profile(value)?;
    std::fs::create_dir(dir)?;
    println!("texture_exposure_request={value}");
    run(Light::Texture, Some(dir), profile)
}

fn run(light: Light, dir: Option<&std::path::Path>, profile: Profile) -> Result<()> {
    initialization::idle()?;
    cooling(&open_hid()?, "before")?;
    initialization::idle()?;
    let result = live::optical_probe(light, profile);
    initialization::shutdown()?;
    cooling(&open_hid()?, "after")?;
    initialization::idle()?;
    println!("idle=true quiet=true");
    let burst = result?;
    verify(light, dir, burst)
}
pub(crate) fn verify(
    light: Light,
    dir: Option<&std::path::Path>,
    burst: live::Burst,
) -> Result<()> {
    if !burst.data[1].is_empty() {
        return Err("Secondary input active".into());
    }
    let frames = planes(&burst.data[0]);
    if let Some(dir) = dir {
        use std::io::Write;
        std::fs::File::create_new(dir.join("ep83.bin"))?.write_all(&burst.data[0])?;
        for f in &frames {
            println!(
                "frame,{},{},{},{}",
                f.packet_offset, f.channel, f.id, f.counter
            );
        }
    }
    let mut ok = true;
    for channel in ["mono0", "mono16", "luma"] {
        let means: Vec<f64> = frames
            .iter()
            .filter(|p| p.channel == channel)
            .map(|p| p.pixels.iter().map(|&v| v as u64).sum::<u64>() as f64 / p.pixels.len() as f64)
            .collect();
        if means.len() < 40 {
            return Err("Too few frames".into());
        }
        let avg = |s: &[f64]| s.iter().sum::<f64>() / s.len() as f64;
        let before = avg(&means[5..12]);
        let after = avg(&means[means.len() - 7..]);
        if light == Light::Infrared && channel != "luma" {
            let edge = |idx: usize| {
                let p = frames
                    .iter()
                    .filter(|p| p.channel == channel)
                    .nth(idx)
                    .unwrap();
                let total: u64 = p
                    .pixels
                    .chunks_exact(p.width as usize)
                    .map(|row| {
                        row.windows(2)
                            .map(|w| u64::from(w[0].abs_diff(w[1])))
                            .sum::<u64>()
                    })
                    .sum();
                total as f64 / ((p.width - 1) * p.height) as f64
            };
            println!(
                "{channel} mean_neighbor_difference={:.3},{:.3},{:.3}",
                edge(9),
                edge(20),
                edge(means.len() - 4)
            );
        }
        let selected = (light == Light::Texture) == (channel == "luma");
        let peak = means[14..31].iter().copied().fold(0.0, f64::max);
        let count = means[14..31].iter().filter(|&&v| bright(before, v)).count();
        println!(
            "{channel} n={} before={before:.3} peak={peak:.3} after={after:.3} bright_frames={count} transition={:.2?}",
            means.len(),
            &means[14..31]
        );
        if selected && (count < 3 || !returned(before, after)) {
            ok = false
        }
    }
    println!("{}", readiness::validate(&frames)?);
    if !ok {
        return Err("Optical change or recovery inconclusive".into());
    }
    Ok(())
}
fn bright(base: f64, v: f64) -> bool {
    v > base * 1.5 + 1.0
}
fn returned(base: f64, v: f64) -> bool {
    (base - v).abs() <= 1.0 + base * 0.2
}
#[test]
fn optical_controls() {
    assert!(bright(1., 12.) && returned(1., 1.1));
    assert!(!bright(6., 6.2));
    assert!(!returned(6., 35.));
}
