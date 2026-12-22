//! Manual stereo exposure for Studio RapidFill. Power and gain remain fixed.
use std::sync::Mutex;
pub(crate) const LEVELS: [u16; 3] = [650, 2000, 4000];
const MIN_PAIRS: u64 = 16;

#[derive(Default)]
struct State {
    enabled: bool,
    auto: bool,
    request: usize,
    applied: usize,
    last: u64,
    trend: i8,
    history: Vec<(u64, u16)>,
    omitted: usize,
}
#[derive(Default)]
pub struct Controls(Mutex<State>);

impl Controls {
    pub fn enable(&self) {
        self.0.lock().unwrap().enabled = true;
    }
    pub fn status(&self) -> Option<(u16, u16, bool)> {
        let s = self.0.lock().unwrap();
        s.enabled
            .then_some((LEVELS[s.applied], LEVELS[s.request], s.auto))
    }
    pub fn automatic(&self, v: bool) {
        let mut s = self.0.lock().unwrap();
        s.auto = v;
        s.trend = 0;
        s.request = s.applied;
    }
    pub fn step(&self, up: bool) {
        let mut s = self.0.lock().unwrap();
        if !s.enabled {
            return;
        }
        s.auto = false;
        s.request = if up {
            (s.request + 1).min(2)
        } else {
            s.request.saturating_sub(1)
        };
    }
    /// Estimate only sustained extremes, never change exposure on one dark / blank image.
    pub fn observe(&self, left: &[u8], right: &[u8], n: u64) {
        self.observe_profile(left, right, n, crate::wifi::Profile::Full);
    }
    pub fn observe_profile(
        &self,
        left: &[u8],
        right: &[u8],
        n: u64,
        profile: crate::wifi::Profile,
    ) {
        if !n.is_multiple_of(4) {
            return;
        }
        let mut s = self.0.lock().unwrap();
        if !s.enabled || !s.auto || s.request != s.applied || n < s.last + MIN_PAIRS {
            return;
        }
        let meter = |a: &[u8]| {
            let mut count = 0;
            let mut clipped = 0;
            let mut sum = 0u64;
            let mut sq = 0u64;
            for (i, &b) in a.iter().enumerate().step_by(509) {
                // Pairer omits sensor row zero. Padding is not a scene measurement.
                if profile.cropped() && !crate::wifi::decode::crop_pixel(i + 1536) {
                    continue;
                }
                let v = u64::from(b);
                sum += v;
                sq += v * v;
                count += 1;
                clipped += u64::from(b >= 250);
            }
            (
                count > 64 && clipped * 20 > count,
                count > 64 && sum < count * 40 && sq * count > sum * sum + count * count * 16,
            )
        };
        let (l, r) = (meter(left), meter(right));
        let direction = if l.0 || r.0 {
            -1
        } else if l.1 && r.1 {
            1
        } else {
            0
        };
        if direction == 0 || s.trend.signum() != direction {
            s.trend = 0;
        }
        s.trend += direction;
        if s.trend.abs() >= 4 {
            s.request = s.request.saturating_add_signed(direction as isize).min(2);
            s.trend = 0;
        }
    }
    #[cfg(any(windows, test))]
    pub(crate) fn next(&self, n: u64) -> Option<u16> {
        let s = self.0.lock().unwrap();
        (s.enabled && s.request != s.applied && n >= s.last + MIN_PAIRS)
            .then_some(LEVELS[s.request])
    }
    #[cfg(any(windows, test))]
    pub(crate) fn ack(&self, n: u64, value: u16) {
        let mut s = self.0.lock().unwrap();
        s.applied = LEVELS.iter().position(|&v| v == value).unwrap();
        s.last = n;
        s.trend = 0;
        if s.history.len() < 16384 {
            s.history.push((n, value));
        } else {
            s.omitted += 1;
        }
    }
    /// Zero-based stereo ordinal. An ACK after N pairs precedes pair N.
    pub fn changed_at(&self, pair: usize) -> bool {
        let s = self.0.lock().unwrap();
        s.history
            .binary_search_by_key(&(pair as u64), |&(n, _)| n)
            .is_ok()
    }
    /// Replay only. Never import a schedule into a live control.
    pub fn replay_history(&self, history: Vec<(u64, u16)>) {
        let mut s = self.0.lock().unwrap();
        if !s.enabled {
            s.history = history;
        }
    }
    #[cfg(any(windows, test))]
    pub(crate) fn restore_value(&self) -> Option<u16> {
        self.status()
            .and_then(|(applied, _, _)| (applied != LEVELS[0]).then_some(LEVELS[0]))
    }
    pub fn log(&self) -> String {
        let s = self.0.lock().unwrap();
        let mut csv = String::from("completed_pairs,command_ack_raw\n0,650\n");
        for (n, value) in &s.history {
            csv.push_str(&format!("{n},{value}\n"));
        }
        if s.omitted > 0 {
            csv.push_str(&format!("# omitted={}\n", s.omitted));
        }
        csv
    }
}

/// Wait for release between actions, including at the arm / stream boundary.
#[cfg(any(windows, test))]
#[derive(Default)]
pub(crate) struct Edges(bool);
#[cfg(any(windows, test))]
impl Edges {
    pub(crate) fn scan(&mut self, raw: [u8; 3], settings: &Controls) -> bool {
        let ready = self.0;
        self.0 = raw == [0; 3];
        if ready {
            match raw {
                [1, 0, 0] => return true,
                [0, 1..=3, 0] => settings.step(true),
                [0, 0, 1..=3] => settings.step(false),
                _ => {}
            }
        }
        false
    }
}
#[test]
fn shutdown_returns_to_initial_shutter_and_replay_is_read_only() {
    let c = Controls::default();
    assert_eq!(c.restore_value(), None);
    c.enable();
    c.step(true);
    assert_eq!(c.restore_value(), None); // pending, no ACK
    c.ack(88, 2000);
    assert!(c.changed_at(88) && !c.changed_at(87));
    c.ack(120, 4000);
    assert_eq!(c.restore_value(), Some(650));
    c.ack(156, 650);
    assert_eq!(c.restore_value(), None);
    assert!(c.log().contains("120,4000\n156,650"));
    c.replay_history(vec![(20, 2000)]);
    assert!(!c.changed_at(20));
    let replay = Controls::default();
    replay.replay_history(vec![(88, 2000), (120, 4000)]);
    assert!(replay.changed_at(120) && !replay.changed_at(121));
    assert!(replay.status().is_none());
}
#[test]
fn held_and_mixed_buttons_do_not_repeat_or_trigger() {
    let c = Controls::default();
    let mut edges = Edges::default();
    assert!(!edges.scan([1, 0, 0], &c));
    c.enable();
    for raw in [[0; 3], [1, 1, 0], [1, 0, 0], [0; 3], [0, 1, 0], [0, 3, 0]] {
        assert!(!edges.scan(raw, &c));
    }
    assert_eq!(c.next(15), None);
    assert_eq!(c.next(16), Some(2000));
    c.step(true);
    c.ack(16, 2000);
    assert_eq!(c.next(31), None);
    assert_eq!(c.next(32), Some(4000));
    c.ack(32, 4000);
    edges.scan([0; 3], &c);
    edges.scan([0, 0, 1], &c);
    assert_eq!(c.next(48), Some(2000));
    edges.scan([0; 3], &c);
    assert!(edges.scan([1, 0, 0], &c));
    assert!(!edges.scan([1, 0, 0], &c));
    assert!(c.log().contains("32,4000"));
}
#[test]
fn metering_has_hysteresis_and_manual_override() {
    let c = Controls::default();
    c.enable();
    c.automatic(true);
    let black = vec![0; 50000];
    let white = vec![255; 50000];
    let dark = [10, 30].repeat(25000);
    for n in 1..=32 {
        c.observe(&black, &dark, n);
    }
    assert_eq!(c.next(32), None);
    for n in 33..48 {
        c.observe(&dark, &dark, n);
    }
    assert_eq!(c.next(47), None);
    c.observe(&dark, &dark, 48);
    assert_eq!(c.next(48), Some(2000));
    c.ack(48, 2000);
    for n in 49..=76 {
        c.observe(&white, &dark, n);
    }
    assert_eq!(c.next(76), Some(650));
    c.step(true);
    assert_eq!(c.status(), Some((2000, 2000, false)));
}

#[test]
fn padding_does_not_trigger_a_false_exposure_increase() {
    let c = Controls::default();
    c.enable();
    c.automatic(true);
    let mut luma = vec![0; 1536 * 1263];
    for (i, b) in luma.iter_mut().enumerate() {
        if crate::wifi::decode::crop_pixel(i + 1536) {
            *b = 50;
        }
    }
    for n in 16..=40 {
        c.observe_profile(&luma, &luma, n, crate::wifi::Profile::Motion);
    }
    assert_eq!(c.status(), Some((650, 650, true)));
}
