//! Wireless camera timing. One device tick is 100 microseconds.
//! A successful write alone says nothing about the delivered image cadence.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum Rate {
    #[default]
    Hz20 = 20,
    Hz25 = 25,
    Hz30 = 30,
    Hz40 = 40,
}
impl Rate {
    pub fn from_hz(hz: u8) -> Option<Self> {
        match hz {
            20 => Some(Self::Hz20),
            25 => Some(Self::Hz25),
            30 => Some(Self::Hz30),
            40 => Some(Self::Hz40),
            _ => None,
        }
    }
    pub fn hz(self) -> u32 {
        self as u32
    }
    pub fn period_us(self) -> u32 {
        1_000_000 / self.hz()
    }
    pub fn matches(self, ticks: u32) -> bool {
        (ticks as u64 * self.hz() as u64).abs_diff(10000) <= self.hz() as u64
    }
    pub fn slow(self, actual: u64) -> bool {
        actual * 5 < u64::from(self.hz()) * 4
    }
    pub(super) fn command(self) -> [u8; 5] {
        let [a, b, c, d] = self.period_us().to_be_bytes();
        [8, a, b, c, d]
    }
}
#[test]
fn periods_and_clock_quantization() {
    for (rate, period, dt) in [
        (Rate::Hz20, 50000, 500),
        (Rate::Hz25, 40000, 400),
        (Rate::Hz30, 33333, 333),
        (Rate::Hz40, 25000, 250),
    ] {
        assert_eq!(rate.period_us(), period);
        assert_eq!(Rate::from_hz(rate as u8), Some(rate));
        assert!(rate.matches(dt) && rate.matches(dt + 1));
        assert!(!rate.matches(dt * 2));
        assert!(rate.slow((rate.hz() / 2).into()));
        assert!(!rate.slow(rate.hz().into()));
    }
    assert_eq!(Rate::Hz20.command(), [8, 0, 0, 195, 80]);
    assert_eq!(Rate::Hz40.command(), [8, 0, 0, 97, 168]);
    assert_eq!(Rate::from_hz(60), None);
}

/// Supported capture combinations. Clock experiments use Rate, not a selectable profile.
#[derive(Clone, Copy, Default, Debug, Eq, PartialEq)]
pub enum Profile {
    #[default]
    Full,
    Motion,
}
impl Profile {
    pub fn rate(self) -> Rate {
        match self {
            Self::Full => Rate::Hz20,
            Self::Motion => Rate::Hz25,
        }
    }
    pub fn cropped(self) -> bool {
        self != Self::Full
    }
    pub(crate) fn marker(self) -> [u8; 2] {
        [1, self.rate() as u8]
    }
    pub(crate) fn parse(bytes: &[u8]) -> Option<Self> {
        [Self::Full, Self::Motion]
            .into_iter()
            .find(|p| p.marker() == bytes)
    }
}

/// Schedule RGB on the camera clock. Keep phase through missing frames and wrap.
/// Wire loss and raw recording counts are measured upstream of this sampler.
#[derive(Default)]
pub struct ColorClock(Option<u32>);
impl ColorClock {
    pub fn due(&mut self, ticks: u32) -> bool {
        let due = self.0.get_or_insert(ticks);
        let elapsed = ticks.wrapping_sub(*due);
        if (elapsed as i32) < 0 {
            return false;
        }
        *due = due.wrapping_add((1 + elapsed / 1000) * 1000);
        true
    }
}
#[test]
fn live_color_follows_device_time() {
    for rate in [25, 30, 40, 60] {
        let mut clock = ColorClock::default();
        let start = u32::MAX - 2000;
        assert_eq!(
            (0..rate * 30)
                .filter(|i| clock.due(start.wrapping_add(i * 10000 / rate)))
                .count(),
            300
        );
        assert!(clock.due(start.wrapping_add(350000)));
        assert!(!clock.due(start.wrapping_add(350001)));
    }
}
