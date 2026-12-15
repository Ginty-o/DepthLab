//! Fixed, one-factor ambient probes. No fan writes or illumination.
use crate::{Result, button::open_hid, initialization, live, planes::planes};

#[derive(Clone, Copy, Default)]
pub(crate) enum Profile {
    #[default]
    Reference,
    KeyStream,
    Lighting,
    LightRepeat,
    ShortMono,
    LongMono,
    LowGain,
    HighGain,
    ShortColor,
    MidColor,
}
impl Profile {
    pub(crate) fn settings(self) -> (u16, u16, u16) {
        match self {
            Self::Reference | Self::KeyStream | Self::Lighting | Self::LightRepeat => {
                (2000, 400, 3000)
            }
            Self::LongMono => (4000, 400, 3000),
            Self::ShortMono => (650, 400, 3000),
            Self::HighGain => (2000, 1200, 3000),
            Self::LowGain => (2000, 0, 3000),
            Self::MidColor => (2000, 400, 2000),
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
                "Expected reference, mono650, mono4000, gain0, gain1200, color1000, load1, load3, load8, stream15, stream30, stream60, keys60, lighting30, lighting80, stream300, stream900, stream1800 or stream3600".into(),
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
    cooling_to(hid, stage, None).map(|_| ())
}
pub(crate) fn cooling_to(
    hid: &hidapi::HidDevice,
    stage: &str,
    w: Option<&crate::session::Writer>,
) -> Result<(i8, u8)> {
    let (target, actual, h) = crate::status::cooling_snapshot(hid)?;
    if let Some(w) = w {
        w.cooling(target, actual, &h)?;
    }
    println!(
        "{stage} target={target} actual_raw={actual} blocked={} cpu={} girder={} mono={:?} color={} current_raw={} voltage_raw={} mipi={}",
        h.fan_blocked,
        h.cpu_temp,
        h.girder_temp,
        h.mono_temp,
        h.color_temp,
        h.battery_current_raw,
        h.battery_voltage_raw,
        h.mipi_error
    );
    if h.cpu_temp > 45
        || h.girder_temp > 40
        || h.mono_temp.iter().any(|t| *t > 45)
        || target == 0
        || actual == 0
        || h.fan_blocked != 0
        || h.mipi_error != 0
    {
        return Err("Check cooling or sensor diagnostics".into());
    }
    Ok((h.cpu_temp, target))
}
fn load_seconds(name: &str) -> Option<u64> {
    match name {
        "load1" => Some(1),
        "load3" => Some(3),
        "load8" => Some(8),
        "stream15" => Some(15),
        "stream30" => Some(30),
        "stream60" | "keys60" => Some(60),
        "lighting30" => Some(30),
        "lighting80" => Some(80),
        "stream300" => Some(300),
        "stream900" => Some(900),
        "stream1800" => Some(1800),
        "stream3600" => Some(3600),
        _ => None,
    }
}
pub fn trial(name: &str) -> Result<()> {
    let load = load_seconds(name);
    let p = if name == "lighting30" {
        Profile::LightRepeat
    } else if name == "lighting80" {
        Profile::Lighting
    } else if name == "keys60" {
        Profile::KeyStream
    } else if load.is_some() {
        Profile::Reference
    } else {
        profile(name)?
    };
    initialization::idle()?;
    cooling(&open_hid()?, "before")?;
    initialization::idle()?;
    let result = live::camera_probe(p, load);
    initialization::shutdown()
        .map_err(|e| format!("{e}, acquisition={:?}", result.as_ref().err()))?;
    cooling(&open_hid()?, "after")?;
    initialization::idle()?;
    if result.is_err() {
        eprintln!("profile={name} idle=true quiet=true");
    }
    let burst = result?;
    if !burst.data[1].is_empty() {
        return Err("Unexpected secondary input".into());
    }
    if load.is_some_and(|n| n >= 15) {
        println!("profile={name} idle=true quiet=true");
        return Ok(());
    }
    let frames = planes(&burst.data[0]);
    if let Some(seconds) = load {
        let verdict = crate::readiness::validate(&frames)?;
        let n = frames.iter().filter(|f| f.channel == "mono0").count() as u64;
        if n.abs_diff(seconds * 20) > 2 {
            return Err(
                format!("Unexpected load frame count {n} over {seconds}s {verdict}").into(),
            );
        }
        println!("profile={name} idle=true quiet=true {verdict}");
        return Ok(());
    }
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
    for seconds in [900, 1800, 3600] {
        assert_eq!(load_seconds(&format!("stream{seconds}")), Some(seconds));
    }
    assert_eq!(load_seconds("stream999999"), None);
    assert_eq!(report(18, 8, 650), [48, 3, 16, 18, 8, 8, 2, 138, 193]);
    assert_eq!(report(19, 8, 400), [48, 3, 16, 19, 8, 8, 1, 144, 199]);
    assert_eq!(report(18, 16, 3000), [48, 3, 16, 18, 8, 16, 11, 184, 0]);
    assert!(profile("unknown").is_err());
}

#[test]
fn bounded_load_profiles() {
    for n in 0..=100 {
        assert_eq!(
            load_seconds(&format!("load{n}")),
            matches!(n, 1 | 3 | 8).then_some(n)
        );
    }
    assert_eq!(load_seconds("reference"), None);
    for n in 0..=100 {
        assert_eq!(
            load_seconds(&format!("stream{n}")),
            matches!(n, 15 | 30 | 60).then_some(n)
        );
    }
}
