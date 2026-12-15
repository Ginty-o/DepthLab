//! Poll the existing camera HID owner without competing with cooling reads.
use crate::{Result, status::read_keys};
use hidapi::HidDevice;

const CUES: [(u128, &str); 8] = [
    (1500, "Tap SCAN once"),
    (5500, "Double tap PLUS"),
    (9500, "Hold MINUS until RELEASE"),
    (13000, "RELEASE"),
    (16000, "Tap SCAN and PLUS together"),
    (20000, "Tap PLUS and MINUS together"),
    (24000, "Tap SCAN and MINUS together"),
    (28000, "Rest"),
];
#[derive(Default)]
pub(super) struct Poll {
    next: u128,
    previous: Option<[u8; 3]>,
    count: [u32; 2],
    max_gap: [u128; 2],
    last: u128,
    cue: usize,
}
impl Poll {
    pub(super) fn advance(&mut self, h: &HidDevice, ms: u128) -> Result<()> {
        if ms < self.next {
            return Ok(());
        }
        let phase = usize::from(ms >= 30000);
        let period = [50, 100][phase];
        let value = read_keys(h)?;
        if self.previous != Some(value) {
            println!("key_ms={ms} period={period} raw={value:?}");
            self.previous = Some(value);
        }
        self.max_gap[phase] = self.max_gap[phase].max(ms - self.last);
        self.last = ms;
        self.next = ms + period;
        self.count[phase] += 1;
        if self.cue < 16 {
            let (when, label) = CUES[self.cue % 8];
            if ms >= when + 30000 * (self.cue / 8) as u128 {
                println!("prompt_ms={ms}  {label}");
                self.cue += 1;
            }
        }
        Ok(())
    }
    pub(super) fn report(self) {
        println!(
            "key_counts={:?} max_gap_ms={:?} prompts={} last={:?}",
            self.count, self.max_gap, self.cue, self.previous
        )
    }
}
#[test]
fn prompt_spacing() {
    assert!(CUES.windows(2).all(|p| p[1].0 >= p[0].0 + 2000));
    assert!(CUES.last().unwrap().0 <= 28000);
}
