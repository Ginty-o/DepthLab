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
    Mono,
    Gain,
    Color,
    Reset,
    Short,
    Fast,
    Split,
    SplitReset,
}
impl Plan {
    pub(crate) fn initial(self) -> Option<(u16, u16, u16)> {
        match self {
            Self::Pre | Self::Short | Self::Split => Some((650, 400, 1000)),
            Self::Inherit => None,
            _ => Some((2000, 400, 3000)),
        }
    }
    fn changes(self) -> (u8, u8, &'static [u16]) {
        match self {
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
    let plan = match name {
        "pre" => Plan::Pre,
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
            "Expected pre, inherit, mono, gain, color, short, fast, split, split-reset or reset"
                .into(),
        ),
    };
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
    let frames = planes(data);
    for f in &frames {
        let offset = f.pixels.as_ptr() as usize - data.as_ptr() as usize - 64;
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
    assert_eq!(Plan::Pre.initial(), Some((650, 400, 1000)));
    assert_eq!(Plan::Inherit.initial(), None);
    assert_eq!(Plan::Gain.changes().2.last(), Some(&400));
    assert_eq!(Plan::Color.changes().2.last(), Some(&3000));
    assert_eq!(Plan::Mono.changes().2.last(), Some(&650));
}
