//! Fixed, one-factor ambient probes. No fan writes or illumination.
use crate::{Result, button::open_hid, initialization, live, planes::planes};

#[derive(Clone, Copy, Default)]
pub(crate) enum Profile {
    #[default]
    Reference,
    ShortMono,
    LongMono,
    LowGain,
    HighGain,
    ShortColor,
}
impl Profile {
    pub(crate) fn settings(self) -> (u16, u16, u16) {
        match self {
            Self::Reference => (2000, 400, 3000),
            Self::LongMono => (4000, 400, 3000),
            Self::ShortMono => (650, 400, 3000),
            Self::HighGain => (2000, 1200, 3000),
            Self::LowGain => (2000, 0, 3000),
            Self::ShortColor => (2000, 400, 1000),
        }
    }
}
fn profile(name: &str) -> Result<Profile> {
    Ok(match name {
        "reference" => Profile::Reference,
        "mono4000" => Profile::LongMono,
        "mono650" => Profile::ShortMono,
        "gain1200" => Profile::HighGain,
        "gain0" => Profile::LowGain,
        "color1000" => Profile::ShortColor,
        _ => {
            return Err(
                "Expected reference, mono650, mono4000, gain0, gain1200 or color1000".into(),
            );
        }
    })
}
pub(crate) fn report(op: u8, sensor: u8, value: u16) -> [u8; 9] {
    let [hi, lo] = value.to_be_bytes();
    let mut b = [48, 3, 16, op, 8, sensor, hi, lo, 0];
    b[8] = b[1..8].iter().fold(0u8, |s, v| s.wrapping_add(*v));
    b
}
pub(crate) fn cooling(hid: &hidapi::HidDevice, stage: &str) -> Result<()> {
    let (target, actual, h) = crate::status::cooling_snapshot(hid)?;
    println!(
        "{stage} target={target} actual_raw={actual} blocked={} cpu={} girder={} mono={:?} color={}",
        h.fan_blocked, h.cpu_temp, h.girder_temp, h.mono_temp, h.color_temp
    );
    if target == 0 || actual == 0 || h.fan_blocked != 0 || h.mipi_error != 0 {
        return Err("Check cooling or sensor diagnostics".into());
    }
    Ok(())
}
pub fn trial(name: &str) -> Result<()> {
    let p = profile(name)?;
    initialization::idle()?;
    cooling(&open_hid()?, "before")?;
    initialization::idle()?;
    let result = live::camera_probe(p);
    let cleanup = initialization::shutdown();
    cleanup?;
    cooling(&open_hid()?, "after")?;
    initialization::idle()?;
    let burst = result?;
    if !burst.data[1].is_empty() {
        return Err("Unexpected secondary input".into());
    }
    let frames = planes(&burst.data[0]);
    println!(
        "profile={name} settings={:?} idle=true quiet=true",
        p.settings()
    );
    let offsets: Vec<_> = frames
        .iter()
        .filter(|f| f.channel == "luma")
        .filter_map(|f| {
            frames
                .iter()
                .filter(|g| g.channel == "mono0")
                .map(|g| f.counter.wrapping_sub(g.counter) as i32)
                .min_by_key(|d| d.unsigned_abs())
        })
        .collect();
    println!("nearest_texture_minus_mono_ticks={offsets:?}");
    for channel in ["mono0", "mono16", "luma"] {
        let s: Vec<_> = frames.iter().filter(|f| f.channel == channel).collect();
        if s.len() < 5 {
            return Err("Insufficient frames".into());
        }
        let means: Vec<_> = s[s.len() - 4..]
            .iter()
            .map(|f| f.pixels.iter().map(|&x| x as u64).sum::<u64>() as f64 / f.pixels.len() as f64)
            .collect();
        let ticks: Vec<_> = s
            .windows(2)
            .map(|w| w[1].counter.wrapping_sub(w[0].counter))
            .collect();
        println!(
            "{channel} mean={:.5} last4={means:.4?} ticks={ticks:?}",
            means.iter().sum::<f64>() / 4.0
        );
    }
    println!("{}", crate::readiness::validate(&frames)?);
    Ok(())
}
#[test]
fn known_commands() {
    assert_eq!(report(18, 8, 650), [48, 3, 16, 18, 8, 8, 2, 138, 193]);
    assert_eq!(report(19, 8, 400), [48, 3, 16, 19, 8, 8, 1, 144, 199]);
    assert_eq!(report(18, 16, 3000), [48, 3, 16, 18, 8, 16, 11, 184, 0]);
    assert!(profile("unknown").is_err());
}
