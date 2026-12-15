//! Owner moves an external room light. All scanner emitters stay off.
use crate::{Result, steps::AutoExposure};
const AUTOMATIC: [bool; 4] = [false, true, true, false];
const TIMES: [u128; 4] = [0, 800, 6000, 13500];
#[derive(Default)]
pub(super) struct Trial {
    repeat: bool,
    step: usize,
    last: u64,
}
impl Trial {
    pub(super) fn repeat() -> Self {
        Self {
            repeat: true,
            ..Self::default()
        }
    }
    pub(super) fn advance(&mut self, ae: &mut AutoExposure<'_>, ms: u128) -> Result<()> {
        let block = self.step / 4;
        if block >= 4 || (self.repeat && block > 0) {
            return Ok(());
        }
        let stage = self.step % 4;
        let target = if self.repeat {
            [0, 800, 7000, 19000][stage]
        } else {
            20000 * block as u128 + TIMES[stage]
        };
        if ms < target {
            return Ok(());
        }
        if ms > target + 500 {
            return Err("Lighting schedule delayed".into());
        }
        let automatic = self.repeat || AUTOMATIC[block];
        match stage {
            0 | 1 => {
                if stage == 0 || !automatic {
                    ae.lighting(automatic)?;
                }
                println!("control_ms={ms} automatic={automatic} stage={stage}");
            }
            2 => println!("light_ms={ms}  Aim room light AWAY from chart"),
            _ => println!("light_ms={ms}  Aim room light AT chart"),
        }
        self.step += 1;
        Ok(())
    }
    pub(super) fn observe(&mut self, ms: u128, (n, mean): (u64, f64)) {
        if n > self.last {
            println!("brightness,{ms},{n},{mean:.4}");
            self.last = n;
        }
    }
    pub(super) fn check(self) -> Result<()> {
        let (steps, frames) = if self.repeat { (4, 597) } else { (16, 1597) };
        if self.step != steps || self.last < frames {
            return Err("Lighting sequence incomplete".into());
        }
        Ok(())
    }
}
#[test]
fn balanced_lighting() {
    assert_eq!(AUTOMATIC.iter().filter(|x| **x).count(), 2);
    assert!(TIMES.windows(2).all(|t| t[1] > t[0] + 500));
}
