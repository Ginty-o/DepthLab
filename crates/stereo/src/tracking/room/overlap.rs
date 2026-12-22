//! Room-only re-entry after a short featureless interval. Never integrate a
//! single-plane observation or use a gyro prediction as a depth measurement.
use super::super::natural::evidence::FrameClock;
use super::super::{H, N, Pose, V, W, project};
use nalgebra::UnitQuaternion;
use std::collections::VecDeque;
struct Anchor {
    pose: Pose,
    depth: Vec<f32>,
}
impl Anchor {
    fn new(pose: Pose, cloud: &[V]) -> Self {
        let mut depth = vec![0.; N];
        for &p in cloud {
            if let Some(i) = project(p) {
                depth[i] = p.z;
            }
        }
        Self { pose, depth }
    }
    // Validate the candidate directly against archived measured depths, on
    // separate rays from ICP. Require both spatial spread and depth relief.
    fn supports(&self, pose: Pose, cloud: &[V]) -> bool {
        let rel = self.pose.inverse() * pose;
        if rel.rotation.angle() > 0.6 || rel.translation.vector.norm() > 95. {
            return false;
        }
        let mut hits = 0;
        let mut known = 0;
        let mut tiles = 0u16;
        let mut depths = [0usize; 32];
        for &v in cloud.iter().skip(13).step_by(41) {
            let p = rel * v + rel.translation.vector;
            let Some(i) = project(p) else { continue };
            let z = self.depth[i];
            if z <= 0. {
                continue;
            }
            known += 1;
            if (z - p.z).abs() < 2.0 {
                hits += 1;
                tiles |= 1 << ((i % W) * 4 / W + (i / W) * 4 / (H / 2) * 4);
                depths[((z / 16.) as usize).min(31)] += 1;
            }
        }
        let diverse = depths
            .windows(3)
            .all(|b| b.iter().sum::<usize>() * 10 <= hits * 9);
        hits >= 180 && hits * 100 >= known * 70 && tiles.count_ones() >= 6 && diverse
    }
}
#[derive(Default)]
pub(super) struct History {
    anchors: VecDeque<Anchor>,
    heading: Option<UnitQuaternion<f32>>,
    prior: u32,
    last: u32,
    votes: u8,
}
impl History {
    pub(super) fn step(&mut self, tick: u32, spin: Option<[f32; 3]>, clock: FrameClock) {
        self.heading =
            if clock.consecutive(tick, self.prior) && tick.wrapping_sub(self.last) <= 40000 {
                self.heading
                    .zip(spin)
                    .map(|(q, s)| q * UnitQuaternion::from_scaled_axis(V::from(s)))
            } else {
                None
            };
        self.prior = tick;
    }
    pub(super) fn failed(&mut self) {
        self.votes = 0;
    }
    pub(super) fn record(&mut self, tick: u32, pose: Pose, cloud: &[V]) {
        self.heading = Some(pose.rotation);
        self.last = tick;
        self.votes = 0;
        if self.anchors.back().is_some_and(|a| {
            let d = a.pose.inverse() * pose;
            d.rotation.angle() < 0.055 && d.translation.vector.norm() < 9.
        }) {
            return;
        }
        if self.anchors.len() >= 16 {
            self.anchors.pop_front();
        }
        self.anchors.push_back(Anchor::new(pose, cloud));
    }
    pub(super) fn verify(&mut self, tick: u32, proposal: Option<Pose>, cloud: &[V]) -> bool {
        let good = proposal.zip(self.heading).is_some_and(|(p, h)| {
            h.angle_to(&p.rotation) < 0.035 && tick.wrapping_sub(self.last) <= 40000 && {
                let mut supporting = self.anchors.iter().rev().filter(|a| a.supports(p, cloud));
                supporting.next().is_some_and(|first| {
                    supporting.any(|other| {
                        let d = first.pose.inverse() * other.pose;
                        d.rotation.angle() >= 0.055 || d.translation.vector.norm() >= 9.
                    })
                })
            }
        });
        self.votes = if good {
            self.votes.saturating_add(1)
        } else {
            0
        };
        self.votes >= 3
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn cloud(flat: bool) -> Vec<V> {
        (20..300)
            .flat_map(|v| {
                (48..720).map(move |u| {
                    let z = if flat || u < 384 { 120. } else { 220. };
                    V::new(
                        (u as f32 - 384.) * z / 660.,
                        (v as f32 - 158.) * z / 330.,
                        z,
                    )
                })
            })
            .collect()
    }
    #[test]
    fn reentry_needs_depth_spread_distinct_anchors_and_continuous_motion() {
        let frame = cloud(false);
        let flat = cloud(true);
        let pose = Pose::identity();
        assert!(!Anchor::new(pose, &flat).supports(pose, &flat));
        let mut h = History::default();
        h.record(0, pose, &frame);
        h.record(0, pose, &frame);
        assert_eq!(h.anchors.len(), 1);
        let second = Pose::translation(10., 0., 0.);
        let other: Vec<_> = frame
            .iter()
            .map(|p| p - second.translation.vector)
            .collect();
        h.record(0, second, &other);
        assert_eq!(h.anchors.len(), 2);
        for k in 1..=3 {
            h.step(k * 250, Some([0.; 3]), FrameClock::default());
            assert_eq!(h.verify(k * 250, Some(pose), &frame), k == 3);
        }
        assert!(!h.verify(750, Some(Pose::translation(0., 0., 10.)), &frame));
        h.step(1000, None, FrameClock::default());
        assert!(!h.verify(1000, Some(pose), &frame));
        assert!(h.heading.is_none());
        h.record(1000, pose, &frame);
        h.step(1500, Some([0.; 3]), FrameClock::default());
        assert!(h.heading.is_none());
        h.record(1500, pose, &frame);
        h.step(1750, Some([0., 0., 0.1]), FrameClock::default());
        assert!(!h.verify(1750, Some(pose), &frame));
        assert_eq!(h.votes, 0);
    }
}
