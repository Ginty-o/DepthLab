//! Detect a disagreement between independently matched camera landmarks and
//! the mapper. Distances here compare two placements of the same feature.
use nalgebra::Vector3;
use std::collections::VecDeque;

type V = Vector3<f32>;

struct Vote {
    old: u32,
    new: u32,
    delta: V,
    count: usize,
}

fn median(values: &mut [f32]) -> f32 {
    let n = values.len() / 2;
    *values.select_nth_unstable_by(n, f32::total_cmp).1
}

impl Vote {
    // Caller has already checked mutual image matches, 3D extent and rigid fit.
    fn from_link(old: u32, new: u32, shifts: &[V]) -> Option<Self> {
        if new <= old || shifts.len() < 10 || shifts.iter().any(|v| !v.norm_squared().is_finite()) {
            return None;
        }
        let mut buf = Vec::with_capacity(shifts.len());
        let delta = V::from_fn(|i, _| {
            buf.clear();
            buf.extend(shifts.iter().map(|d| d[i]));
            median(&mut buf)
        });
        let size = delta.norm();
        if !(8.0..=1000.).contains(&size) {
            return None;
        }
        buf.clear();
        buf.extend(shifts.iter().map(|d| (d - delta).norm()));
        if median(&mut buf) > (size * 0.08).clamp(1.5, 5.) {
            return None;
        }
        Some(Self {
            old,
            new,
            delta,
            count: shifts.len(),
        })
    }

    fn confirms(&self, prev: &Vote) -> bool {
        // Several matches against one bad image are only one observation.
        if self.new <= prev.new || self.count + prev.count < 26 {
            return false;
        }
        let a = self.delta.norm();
        let b = prev.delta.norm();
        let aligned = self.delta.dot(&prev.delta) >= 0.94 * a * b;
        // Same displacement on separate visits, or successive slips along one axis.
        aligned
            && ((self.delta - prev.delta).norm() <= (a.max(b) * 0.15).max(2.0)
                || (prev.new == self.old && self.new - prev.old <= 24000))
    }
}

#[derive(Default)]
pub(super) struct Guard(VecDeque<Vote>);
impl Guard {
    pub(super) fn observe(&mut self, old: u32, new: u32, shifts: &[V]) -> Option<f32> {
        let vote = Vote::from_link(old, new, shifts)?;
        self.0.retain(|v| new >= v.new && new - v.new <= 40000);
        let confirmed = self.0.iter().any(|v| vote.confirms(v));
        let distance = vote.delta.norm();
        if self.0.len() >= 192 {
            self.0.pop_front();
        }
        self.0.push_back(vote);
        confirmed.then_some(distance)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn motion_and_isolated_matches_do_not_warn() {
        let mut g = Guard::default();
        // Motion is already compensated in world coordinates, including rotation.
        let pose =
            depthlab_stereo::tracking::Pose::new(V::new(120., -17., 46.), V::new(0.11, 0., -0.32));
        let residuals: Vec<_> = (0..60)
            .map(|i| {
                let world = V::new(i as f32, 14., 290.);
                let camera = pose.inverse() * (world - pose.translation.vector);
                world - (pose * camera + pose.translation.vector)
            })
            .collect();
        let slip = V::new(24., 3., 0.);
        let scatter: Vec<_> = (0..20).map(|i| slip + V::y() * (i as f32 - 10.)).collect();
        for t in [7000, 14000] {
            assert!(g.observe(100, t, &residuals).is_none());
            assert!(g.observe(100, t, &[slip; 9]).is_none());
            assert!(g.observe(100, t, &scatter).is_none());
            assert!(g.observe(100, t, &[V::repeat(f32::NAN); 30]).is_none());
        }
        assert!(g.observe(100, 20000, &[slip; 24]).is_none());
        assert!(g.observe(200, 20000, &[slip; 24]).is_none());
        assert!(g.observe(100, 27000, &[-slip; 24]).is_none());
        assert!(g.observe(100, 69000, &[slip; 24]).is_none());
    }

    #[test]
    fn separate_views_confirm_both_persistent_and_accumulating_slips() {
        let mut g = Guard::default();
        let slip = V::new(-4.5, 19.6, -9.8);
        assert!(g.observe(200, 7200, &[slip; 17]).is_none());
        let mut later = [slip; 11];
        later[0] = V::zeros();
        assert_eq!(g.observe(200, 27700, &later), Some(slip.norm()));
        let mut g = Guard::default();
        assert!(g.observe(200, 7200, &[V::x() * 62.; 10]).is_none());
        assert_eq!(g.observe(7200, 14200, &[V::x() * 15.; 18]), Some(15.));
    }
}
