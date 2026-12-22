//! Continuous optical supervision. Both lights are required at startup.
//! After verified Room startup, supervise stream freshness independently
//! of reflectivity. Darkness is guidance, never a light control command.
use super::Stream;
use crate::Result;
use std::time::Duration;

const START: Duration = Duration::from_millis(1050);
const TIMEOUT: Duration = Duration::from_millis(1500);

#[derive(Default)]
pub(crate) struct Watch {
    accepted: u64,
    response: Option<Duration>,
    seen: u64,
    arrived: Duration,
    last_pair: u64,
    pair_at: Duration,
    weak: bool,
}

impl Watch {
    pub(crate) fn start(&mut self, texture: u64) {
        *self = Self {
            accepted: texture,
            seen: texture,
            ..Default::default()
        };
    }

    pub(crate) fn verified(&self) -> bool {
        self.response.is_some()
    }
    pub(crate) fn weak(&self) -> bool {
        self.weak
    }

    // Times are relative to the illumination request. A new RGB sample
    // can arrive before the corresponding stereo pair has been decoded.
    pub(crate) fn update(&mut self, elapsed: Duration, s: &mut Stream, ambient: f64) -> Result<()> {
        let (n, _) = s.texture_stats();
        if s.pairs() > self.last_pair {
            self.last_pair = s.pairs();
            self.pair_at = elapsed;
        }
        if n > self.seen {
            self.arrived = elapsed;
            self.seen = n;
        }
        if self.verified()
            && s.room.is_some()
            && (elapsed.saturating_sub(self.pair_at) > TIMEOUT
                || elapsed.saturating_sub(self.arrived) > TIMEOUT)
        {
            return Err("Room stereo or color frames stopped arriving.".into());
        }
        if n > self.accepted && s.light_response(ambient) {
            self.accepted = n;
            self.weak = false;
            if let Some(room) = s.room.as_mut() {
                room.verified = true;
            }
            self.response = Some(elapsed);
            return Ok(());
        }
        let Some(last) = self.response else {
            if elapsed >= START {
                return Err("No verified brightness increase on all cameras.".into());
            }
            return Ok(());
        };
        self.weak = elapsed.saturating_sub(last) > TIMEOUT;
        if self.weak && s.room.is_none() {
            return Err("Sustained camera brightness response lost.".into());
        }
        Ok(())
    }
}
