//! Independent admission of poses to the visible map. Local odometry can
//! continue through uncertainty without changing any published surface.
use super::*;
#[path = "evidence/choices.rs"]
mod choices;
#[path = "evidence/color.rs"]
mod color;
#[path = "evidence/support.rs"]
mod support;
use choices::Decision;

pub struct Observation<'a> {
    pub tick: u32,
    pub model: &'a Model,
    pub points: &'a [Point],
    pub cloud: &'a [V],
    pub images: &'a Rectified,
    pub spin: Option<[f32; 3]>,
    pub color: Option<(u32, &'a [u8])>,
}
#[derive(Default, Clone, Copy, Debug)]
pub struct Assessment {
    pub axes: [f32; 6],
    pub ratio: f32,
    pub ir: usize,
    pub slip: V,
    pub gyro_error: Option<f32>,
    pub color_links: usize,
    pub correction: V,
    pub held: bool,
    pub recovered: bool,
    pub ambiguous: bool,
    pub underconstrained: bool,
}
#[derive(Clone, Default)]
pub(in crate::tracking) struct Guard {
    pub(in crate::tracking) clock: FrameClock,
    last: Option<(u32, Pose, Arc<Vec<Feature>>)>,
    atlas: color::Archive,
    pub(in crate::tracking) offset: Pose,
    pub report: Assessment,
    paused: bool,
    room_gap: bool,
    suspicion: usize,
    uncertain: bool,
    previous_slip: V,
}
impl Guard {
    // Let the room tracker independently verify a short interruption. A gyro
    // conflict or competing visual match still requires visual recovery.
    pub(in crate::tracking) fn gap_pose(&self, tick: u32) -> Option<Pose> {
        let (time, pose, _) = self.last.as_ref()?;
        (self.paused
            && self.room_gap
            && *time == tick
            && self.report.gyro_error.is_some_and(|e| e < 0.008)
            && self.report.ratio > 0.001
            && self.suspicion == 0)
            .then(|| self.offset * pose)
    }
    pub(in crate::tracking) fn resume_room(&mut self) {
        if self.room_gap {
            self.paused = false;
            self.room_gap = false;
        }
    }

    fn sliding(&mut self, result: &mut Assessment, speed: f32) -> bool {
        let moving = speed > 0.6;
        let weak = result.ratio < 0.005 && result.axes[0].min(result.axes[1]) < 0.014;
        result.underconstrained = weak;
        let suspect = weak && moving && (result.ir < 9 || result.slip.norm() > 1.6);
        let slip = weak
            && result.ir >= 12
            && result.slip.norm() > 1.8
            && result.slip.dot(&self.previous_slip) > 2.5;
        self.previous_slip = result.slip;
        if suspect {
            self.suspicion += 1;
        } else {
            self.suspicion = 0;
        }
        slip || (self.suspicion >= 6 && (result.axes[0].min(result.axes[1]) < 0.010 || speed > 2.5))
    }

    pub(in crate::tracking) fn break_chain(&mut self) {
        self.last = None;
        self.paused = false;
        self.room_gap = false;
        self.uncertain = false;
        self.previous_slip = V::zeros();
        self.report = Assessment::default();
        self.suspicion = 0;
        self.atlas.reset();
    }
}

fn median(samples: &[V]) -> V {
    let mut a = Vec::with_capacity(samples.len());
    V::from_fn(|i, _| {
        a.clear();
        a.extend(samples.iter().map(|v| v[i]));
        *a.select_nth_unstable_by(samples.len() / 2, f32::total_cmp)
            .1
    })
}

// Measure translation independently of the ICP residual at the same time.
// A flat grid of projector dots can follow the instrument. Require distributed
// stable corners, and treat texture disagreement as evidence, never a pose alone.
fn motion(now: &[Feature], old: &[Feature], delta: Pose) -> Option<(V, usize)> {
    let m = pairs(now, old, Some(delta));
    if m.len() < 9 {
        return None;
    }
    let shifts: Vec<_> = m.iter().map(|&(a, b)| b - transform(delta, a)).collect();
    let d = median(&shifts);
    let mut good = vec![];
    let mut tiles = 0u16;
    for (&(a, _), &s) in m.iter().zip(&shifts) {
        if (s - d).norm_squared() > 5.76 {
            continue;
        }
        // A stationary pattern in the IR sensor is weak evidence of scene motion.
        let b = transform(delta, a) + s;
        if (a.xy() / a.z - b.xy() / b.z).norm() * 660. < 1.5 {
            continue;
        }
        good.push(s);
        if let Some(j) = project(a) {
            tiles |= 1 << ((j % W) * 4 / W + (j / W) * 4 / (H / 2) * 4);
        }
    }
    if good.len() < 9 || good.len() * 2 < m.len() || tiles.count_ones() < 3 {
        return None;
    }
    Some((median(&good), good.len()))
}

fn gyro_conflict(radians: Option<f32>) -> bool {
    radians.is_some_and(|v| !v.is_finite() || v > 0.014)
}

/// A sensor tick is 100 us. Use the declared capture profile. A dropped
/// USB pair and an ordinary 20 Hz Wi-Fi interval are both 500 ticks.
#[derive(Clone, Copy, Default)]
pub(in crate::tracking) struct FrameClock(Option<u32>);
impl FrameClock {
    pub(in crate::tracking) fn cropped_room(self) -> bool {
        self.0 == Some(25)
    }
    pub(in crate::tracking) fn wireless(self) -> bool {
        self.0.is_some()
    }
    pub(in crate::tracking) fn consecutive(self, now: u32, old: u32) -> bool {
        let hz = u64::from(self.0.unwrap_or(40));
        (u64::from(now.wrapping_sub(old)) * hz).abs_diff(10000) <= hz
    }
}
impl Tracker {
    /// Set from the session header before the first frame of each take.
    pub fn set_wireless_rate(&mut self, hz: Option<u32>) {
        self.evidence.clock = FrameClock(hz);
    }
    pub fn assessment(&self) -> Assessment {
        self.evidence.report
    }

    pub fn verified(&mut self, o: Observation<'_>) -> Option<Fix> {
        let interrupted = self.restarting || self.failures >= 4;
        let fix = self.natural(o.cloud, o.images, o.model.baseline as f32, o.spin);
        let mut result = Assessment::default();
        let mut fix = if let Some(fix) = fix {
            fix
        } else {
            self.evidence.report = Assessment {
                held: true,
                ..result
            };
            self.evidence.last = None;
            // A lost local tracker may resume from distinct archived color
            // views, with independent depth and inertial checks.
            let Decision::Verified(world) = self.evidence.atlas.check(
                &o,
                Pose::identity(),
                &mut result,
                true,
                self.evidence.clock,
            )?
            else {
                return None;
            };
            let pose = self.evidence.offset.inverse() * world.delta;
            if self.heading_conflict(pose) {
                return None;
            }
            self.reference = Some(Reference::build(o.cloud, pose, true));
            self.last = pose;
            self.step = None;
            self.recent.clear();
            self.restarting = false;
            self.accepted += 1;
            self.lost = self.lost.saturating_sub(1);
            self.failures = 0;
            self.relocalizations += 1;
            self.evidence.paused = false;
            result.recovered = true;
            Fix {
                pose,
                support: world.count,
                rms: world.rms,
            }
        };
        if let Some(r) = &self.reference {
            (result.axes, result.ratio) = support::measure(r, o.cloud, fix.pose);
        }
        let g = &mut self.evidence;
        let f = corners(&o.images.0, o.cloud, false);
        let mut speed = 0.;
        let mut visual_agreement = false;
        if let Some((tick, old, prior)) = &g.last
            && g.clock.consecutive(o.tick, *tick)
        {
            let delta = old.inverse() * fix.pose;
            speed = delta.translation.vector.norm();
            visual_agreement = self.room_consensus
                && self.room_motion.is_some_and(|m| {
                    (m.translation.vector - delta.translation.vector).norm() < 1.25
                        && m.rotation.angle_to(&delta.rotation) < 0.006
                });
            result.gyro_error = o
                .spin
                .map(|s| (delta.rotation.scaled_axis() - V::from(s)).norm());
            if let Some((d, n)) = motion(&f, prior, delta) {
                result.ir = n;
                result.slip = old.rotation * d;
            }
        }
        g.last = Some((o.tick, fix.pose, Arc::new(f)));
        let mut proposed = g.offset * fix.pose;
        let decision = if result.recovered {
            Decision::Unknown
        } else {
            g.atlas
                .check(&o, proposed, &mut result, false, g.clock)
                .unwrap_or_default()
        };
        let mut applied = Pose::identity();
        let inconsistent = gyro_conflict(result.gyro_error);
        // Coherent color flow, depth support and the fitted pose can
        // explain a weak wall axis. Never override a gyro or place conflict.
        let uncertain = g.sliding(&mut result, speed) && !visual_agreement;
        // In wireless Room captures a delayed JPEG is useful for checking
        // overlap, but cannot unpause the current pose. Do not latch a
        // transient gyro rejection until an unavailable same-frame JPEG.
        // Conflicting positions still pause. Every rejected frame stays out.
        let wireless_room = self.room_baseline.is_some() && g.clock.wireless();
        if interrupted && !result.recovered && g.atlas.established() && !wireless_room {
            if !g.paused {
                g.room_gap = true;
            }
            g.paused = true;
        }
        if (inconsistent && !wireless_room) || matches!(decision, Decision::Unresolved) {
            g.paused = true;
            g.room_gap = false;
            result.ambiguous = matches!(decision, Decision::Unresolved);
        }
        if let Decision::Verified(vote) = decision
            && !inconsistent
        {
            let d = vote.delta;
            let pivot = transform(proposed, center(o.cloud));
            let shift = transform(d, pivot) - pivot;
            let w: f32 = if g.paused || shift.norm() > 4. || d.rotation.angle() > 0.04 {
                1.
            } else {
                0.65
            };
            // Room landmarks can be metres from the camera. A small angular
            // update about that surface can move the camera by centimetres.
            // Limit the incremental color correction on a continuous lock.
            // Measured stereo motion and verified recovery remain independent.
            let w = if self.room_baseline.is_some()
                && (g.clock.wireless()
                    || (!g.paused && !interrupted && !uncertain && !result.underconstrained))
            {
                let camera = proposed.translation.vector;
                let excursion = (transform(d, camera) - camera).norm().max(shift.norm());
                w.min(1.0 / excursion.max(1.))
                    .min(0.004 / d.rotation.angle().max(0.004))
            } else {
                w
            };
            let r = nalgebra::UnitQuaternion::identity().slerp(&d.rotation, w);
            applied = Pose::from_parts((pivot + shift * w - r * pivot).into(), r);
            g.offset = applied * g.offset;
            g.offset.rotation.renormalize();
            proposed = g.offset * fix.pose;
            result.recovered |= g.paused;
            g.suspicion = 0;
            g.paused = false;
            g.room_gap = false;
        }
        result.held =
            g.paused || inconsistent || (uncertain && (wireless_room || result.color_links == 0));
        result.recovered |= g.uncertain && !result.held;
        g.uncertain = result.held;
        result.correction = g.offset.translation.vector;
        g.report = result;
        g.atlas.remember(&o, proposed, !result.held, applied);
        if result.held {
            return None;
        }
        fix.pose = proposed;
        Some(fix)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn adjacent_frames_use_the_declared_rate_even_at_rollover() {
        let before = u32::MAX - 60;
        for (hz, ticks) in [(40, 250), (25, 400), (20, 500), (30, 333)] {
            let mut tracker = Tracker::default();
            tracker.set_wireless_rate((hz != 40).then_some(hz));
            let c = tracker.evidence.clock;
            assert!(c.consecutive(before.wrapping_add(ticks), before));
            assert!(c.consecutive(before.wrapping_add(ticks + 1), before));
            assert!(!c.consecutive(before.wrapping_add(2 * ticks), before));
            assert!(!c.consecutive(before, before));
        }
        assert!(!FrameClock::default().consecutive(500, 0));
    }
    #[test]
    fn flat_surface_slides_need_motion_or_consistent_disagreement() {
        let mut g = Guard::default();
        let mut a = Assessment::default();
        for _ in 0..9 {
            assert!(!g.sliding(&mut a, 0.1));
        }
        for _ in 0..5 {
            assert!(!g.sliding(&mut a, 2.));
        }
        assert!(g.sliding(&mut a, 2.));
        a.ir = 16;
        assert!(!g.sliding(&mut a, 2.));
        a.slip.x = 2.;
        assert!(!g.sliding(&mut a, 2.));
        assert!(g.sliding(&mut a, 2.));
        a.axes = [0.1; 6];
        a.ratio = 0.2;
        assert!(!g.sliding(&mut a, 2.));
        assert!(!a.underconstrained);
        g.break_chain();
        assert_eq!(g.previous_slip, V::zeros());
        assert_eq!(g.suspicion, 0);
    }

    #[test]
    fn independent_ir_shift_and_stationary_pattern() {
        let f: Vec<_> = (0..24)
            .map(|j| Feature {
                p: V::new(
                    (j % 6) as f32 * 45. - 112.,
                    (j / 6) as f32 * 46. - 69.,
                    300.,
                ),
                bits: 1u128 << j,
            })
            .collect();
        let shifted: Vec<_> = f
            .iter()
            .map(|v| Feature {
                p: v.p + V::x() * 5.,
                bits: v.bits,
            })
            .collect();
        let predicted = Pose::translation(2., 0., 0.);
        let (slip, n) = motion(&f, &shifted, predicted).unwrap();
        assert_eq!(n, 24);
        assert!((slip - 3. * V::x()).norm() < 0.01);
        assert!(motion(&f, &f, predicted).is_none());
        assert!(motion(&f[..5], &shifted, predicted).is_none());
    }
    #[test]
    fn gyro_is_an_angular_veto_only_on_measured_intervals() {
        assert!(!gyro_conflict(None));
        assert!(!gyro_conflict(Some(0.003)));
        assert!(gyro_conflict(Some(0.045)));
        assert!(gyro_conflict(Some(f32::NAN)));
    }
}
