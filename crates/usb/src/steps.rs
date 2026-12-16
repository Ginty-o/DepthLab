//! Fixed ambient experiments. No unbounded control values or optical enables.
use crate::{
    Result,
    button::open_hid,
    camera::{cooling, report},
    control::send,
    initialization, live,
    planes::planes,
    readiness,
};
use hidapi::HidDevice;
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Plan {
    Pre,
    Inherit,
    WhiteBalance,
    WbStages,
    WbTrial,
    WbRestart,
    Mono,
    Gain,
    Color,
    Reset,
    Short,
    Fast,
    // Only wired into the supervised rapid IR probe, never the ambient CLI.
    RapidTiming,
    Split,
    SplitReset,
    Bracket,
    BrightGain,
    MotionChart,
    TextureGain,
    AutoExposure,
}
impl Plan {
    pub(crate) fn initial(self) -> Option<(u16, u16, u16)> {
        match self {
            Self::Pre | Self::Short | Self::Split => Some((650, 400, 1000)),
            Self::Inherit
            | Self::WhiteBalance
            | Self::WbStages
            | Self::WbTrial
            | Self::WbRestart => None,
            Self::BrightGain | Self::MotionChart => Some((8000, 400, 3000)),
            _ => Some((2000, 400, 3000)),
        }
    }
    fn changes(self) -> (u8, u8, &'static [u16]) {
        match self {
            Self::TextureGain => (19, 16, &[200, 650, 200, 650, 200]),
            Self::Bracket => (18, 8, &[650, 2000, 4000, 8000, 2000]),
            Self::BrightGain => (19, 8, &[0, 400, 1200, 2000, 400]),
            Self::Mono => (18, 8, &[650, 4000, 2000, 650]),
            Self::Gain => (19, 8, &[0, 1200, 0, 1200, 400]),
            Self::Color => (18, 16, &[1000, 2000, 3000, 1000, 3000]),
            _ => (0, 0, &[]),
        }
    }
    pub(crate) fn advance(
        self,
        h: &HidDevice,
        ms: u128,
        offset: usize,
        index: &mut usize,
    ) -> Result<()> {
        let (op, id, values) = self.changes();
        if let Some(&v) = values.get(*index)
            && ms >= 775 + 700 * (*index as u128)
        {
            send(h, &report(op, id, v))?;
            println!("change ms={ms} offset={offset} op={op} selector={id} value={v}");
            *index += 1;
        }
        Ok(())
    }
}
pub fn trial(name: &str) -> Result<()> {
    capture(name, None)
}
pub fn capture(name: &str, dir: Option<&std::path::Path>) -> Result<()> {
    let plan = match name {
        "auto-exposure"=>Plan::AutoExposure,
        "texture-gain"=>Plan::TextureGain,
        "bracket"=>Plan::Bracket,
        "motion-chart"=>Plan::MotionChart,
        "bright-gain"=>Plan::BrightGain,
        "pre" => Plan::Pre,
        "wb-restart" => Plan::WbRestart,
        "wb-trial" => Plan::WbTrial,
        "wb-stages" => Plan::WbStages,
        "white-balance" => Plan::WhiteBalance,
        "inherit" => Plan::Inherit,
        "mono" => Plan::Mono,
        "gain" => Plan::Gain,
        "color" => Plan::Color,
        "reset" => Plan::Reset,
        "short" => Plan::Short,
        "fast" => Plan::Fast,
        "split" => Plan::Split,
        "split-reset" => Plan::SplitReset,
        _ => return Err(
            "Expected motion-chart, auto-exposure, texture-gain, wb-restart, wb-trial, wb-stages, white-balance, bracket, bright-gain, pre, inherit, mono, gain, color, short, fast, split, split-reset or reset"
                .into(),
        ),
    };
    if let Some(path) = dir {
        std::fs::create_dir(path)?;
    }
    initialization::idle()?;
    cooling(&open_hid()?, "before")?;
    initialization::idle()?;
    let result = live::steps(plan);
    initialization::shutdown()?;
    cooling(&open_hid()?, "after")?;
    initialization::idle()?;
    println!("plan={plan:?} idle=true quiet=true");
    let burst = result?;
    if !burst.data[1].is_empty() {
        return Err("Unexpected secondary input".into());
    }
    let data = &burst.data[0];
    if let Some(path) = dir {
        use std::io::Write;
        std::fs::File::create_new(path.join("ep83.bin"))?.write_all(data)?;
    }
    let frames = planes(data);
    for f in &frames {
        let offset = f.packet_offset;
        let (sum, sq) = f.pixels.iter().fold((0u64, 0u64), |(s, q), &x| {
            let v = u64::from(x);
            (s + v, q + v * v)
        });
        let mean = sum as f64 / f.pixels.len() as f64;
        let sd = (sq as f64 / f.pixels.len() as f64 - mean * mean)
            .max(0.)
            .sqrt();
        println!(
            "frame,{offset},{},{},{},{mean:.5},{sd:.5}",
            f.channel, f.id, f.counter
        );
    }
    if plan == Plan::WbRestart {
        // One deliberate stop/start. Validate each continuous segment independently.
        let split = frames
            .windows(2)
            .position(|w| {
                let delta = w[1].counter.wrapping_sub(w[0].counter);
                (1200..70000).contains(&delta)
            })
            .ok_or("No restart gap")?
            + 1;
        for part in [&frames[..split], &frames[split..]] {
            let n = part.iter().filter(|f| f.channel == "mono0").count();
            if !(30..=60).contains(&n) {
                return Err("Unexpected restart segment length".into());
            }
            println!("segment {}", readiness::validate(part)?);
        }
        return Ok(());
    }
    let expected = if plan == Plan::Fast { 250 } else { 500 };
    println!("{}", readiness::validate_at(&frames, expected)?);
    let n = frames.iter().filter(|f| f.channel == "mono0").count();
    if n.abs_diff(if plan == Plan::Fast { 80 } else { 100 }) > 2 {
        return Err("Unexpected count for requested period".into());
    }
    Ok(())
}
#[test]
fn fixed_profiles() {
    assert_eq!(
        Plan::TextureGain.changes(),
        (19, 16, &[200, 650, 200, 650, 200][..])
    );
    assert_eq!(Plan::Bracket.changes().2.last(), Some(&2000));
    assert_eq!(Plan::BrightGain.changes().2.last(), Some(&400));
    assert_eq!(Plan::Pre.initial(), Some((650, 400, 1000)));
    assert_eq!(Plan::WhiteBalance.initial(), None);
    assert!(Plan::WhiteBalance.changes().2.is_empty());
    assert_eq!(Plan::Inherit.initial(), None);
    assert_eq!(Plan::Gain.changes().2.last(), Some(&400));
    assert_eq!(Plan::Color.changes().2.last(), Some(&3000));
    assert_eq!(Plan::Mono.changes().2.last(), Some(&650));
}

// E49-family wired logs. Keep automatic exposure temporary and bracketed.
pub(crate) struct AutoExposure<'a>(pub &'a HidDevice, pub usize);
impl AutoExposure<'_> {
    fn set(&self, enabled: bool) -> Result<()> {
        let v = u8::from(enabled);
        send(self.0, &[48, 3, 16, 130, 7, 16, v, 172 + v])
    }
    pub fn lighting(&mut self, enabled: bool) -> Result<()> {
        self.1 = 1;
        self.set(enabled)?;
        if !enabled {
            send(self.0, &report(19, 16, 200))?;
            send(self.0, &report(18, 16, 2000))?;
        }
        Ok(())
    }
    pub fn advance(&mut self, ms: u128, offset: usize) -> Result<()> {
        if let Some(&time) = [0, 900, 3500, 4200].get(self.1)
            && ms >= time
        {
            let enabled = self.1 == 1;
            self.1 += 1;
            self.set(enabled)?;
            if !enabled {
                send(self.0, &report(19, 16, 200))?;
                send(self.0, &report(18, 16, 1000))?;
            }
            println!("ae_step={enabled} ms={ms} offset={offset}");
        }
        Ok(())
    }
    pub fn finish(&mut self) -> Result<()> {
        if self.1 != 0 {
            self.set(false)?;
            send(self.0, &report(19, 16, 200))?;
            send(self.0, &report(18, 16, 3000))?;
            self.1 = 0;
        }
        Ok(())
    }
}
impl Drop for AutoExposure<'_> {
    fn drop(&mut self) {
        if let Err(e) = self.finish() {
            eprintln!("AE cleanup failed {e}")
        }
    }
}
