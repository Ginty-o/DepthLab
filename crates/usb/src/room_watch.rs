//! Continuous optical supervision. Both lights are required at startup.
//! Room may relinquish white fill only after a confirmed shutdown command.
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
    accepted_pair: u64,
    ambient_color: bool,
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
    pub(crate) fn ambient_color(&self) -> bool {
        self.ambient_color
    }

    // Times are relative to the illumination request. A new RGB sample
    // can arrive before the corresponding stereo pair has been decoded.
    pub(crate) fn update(
        &mut self,
        elapsed: Duration,
        s: &mut Stream,
        ambient: f64,
        end_fill: impl FnOnce() -> Result<()>,
    ) -> Result<()> {
        let (n, y) = s.texture_stats();
        if s.pairs() > self.last_pair {
            self.last_pair = s.pairs();
            self.pair_at = elapsed;
        }
        if n > self.seen {
            self.arrived = elapsed;
            self.seen = n;
        }
        if !self.ambient_color && n > self.accepted && s.light_response(ambient) {
            self.accepted = n;
            self.accepted_pair = self.last_pair;
            self.response = Some(elapsed);
            return Ok(());
        }
        let Some(last) = self.response else {
            if elapsed >= START {
                return Err("No verified brightness increase on all cameras.".into());
            }
            return Ok(());
        };
        let spatial = self.last_pair.saturating_sub(self.accepted_pair) >= 8
            && elapsed.saturating_sub(self.pair_at) <= Duration::from_millis(150)
            && s.room.as_ref().is_some_and(|r| r.recent());
        if self.ambient_color {
            // Require a new color sample and recent spatial support in both
            // eyes. A stale RGB frame or an IR outage still trips the timer.
            if n > self.accepted && spatial && y > 0. {
                self.accepted = n;
                self.accepted_pair = self.last_pair;
                self.response = Some(elapsed);
            } else if elapsed.saturating_sub(last) > TIMEOUT {
                return Err(
                    "Room lost stereo illumination or fresh color frames after fill shutdown."
                        .into(),
                );
            }
            return Ok(());
        }
        if elapsed.saturating_sub(last) <= TIMEOUT {
            return Ok(());
        }
        if !spatial
            || n <= self.accepted
            || y <= 0.
            || elapsed.saturating_sub(self.arrived) > Duration::from_millis(950)
        {
            return Err("Sustained camera brightness response lost.".into());
        }
        // One-way transition. Never re-arm the fill light during a take.
        end_fill().map_err(|e| format!("White fill shutdown unconfirmed: {e}"))?;
        self.ambient_color = true;
        self.accepted_pair = self.last_pair;
        self.accepted = n;
        self.response = Some(elapsed);
        Ok(())
    }
}
