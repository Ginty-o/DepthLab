//! Independent constraints, stable identity growth and fusion decisions for Rapid.
use super::*;
#[derive(Default, Clone)]
struct Candidate {
    point: V,
    seen: u8,
    tick: u32,
}
#[derive(Default, Clone)]
pub struct Assist {
    marker: Hybrid,
    pending: Vec<Candidate>,
    streak: u32,
    last: Option<(u32, Pose)>,
    divergent: bool,
    locked: bool,
}
impl Assist {
    pub fn locked(&self) -> bool {
        self.locked
    }
    pub fn map(&self) -> &[V] {
        self.marker.map()
    }
    // Retain only measured positions across pauses, never an old motion estimate.
    pub(super) fn new_take(&mut self) {
        let map = std::mem::take(&mut self.marker.map);
        *self = Self::default();
        self.locked = !map.is_empty();
        self.marker.map = map;
    }
    // No relabeling or eviction.
    fn grow(&mut self, t: u32, dots: &[V], p: Pose) {
        self.pending.retain(|c| t.wrapping_sub(c.tick) <= 2000);
        for &d in dots {
            let q = transform(p, d);
            if !q.iter().all(|v| v.is_finite()) || self.map().iter().any(|x| (x - q).norm() < 5.) {
                continue;
            }
            if let Some(i) = self.pending.iter().position(|c| (c.point - q).norm() < 2.) {
                let c = &mut self.pending[i];
                if c.tick == t || (c.point - q).norm() > 0.55 {
                    continue;
                }
                c.seen += 1;
                c.tick = t;
                c.point += (q - c.point) / c.seen as f32;
                if c.seen >= 4 {
                    self.marker.map.push(self.pending.swap_remove(i).point);
                }
            } else {
                self.pending.push(Candidate {
                    point: q,
                    seen: 1,
                    tick: t,
                })
            }
        }
    }
    pub fn update(
        &mut self,
        t: u32,
        dots: &[V],
        geo: Option<(Pose, f32)>,
        gyro: &[(u32, [i16; 3])],
        strength: f32,
    ) -> Estimate {
        let init = self.map().is_empty();
        let mut f = self
            .marker
            .update(t, dots, if init { geo } else { None }, gyro, false);
        let weak = strength < 0.035;
        let Some(mut obs) = f.obs.take() else {
            self.streak = 0;
            // A stale baseline cannot be substituted for a different coordinate frame.
            if self.locked
                && (weak
                    || self.divergent
                    || self.last.is_none_or(|(last, _)| t.wrapping_sub(last) > 750))
            {
                f.measured = None;
                f.blocked = true;
            } else {
                f.measured = geo.map(|g| g.0);
                if f.measured.is_some() {
                    f.prediction = None
                }
            }
            return f;
        };
        let p = obs.pose;
        let mut coherent = true;
        if let Some((last, q)) = self.last {
            let dt = t.wrapping_sub(last);
            if dt > 1500 {
                self.streak = 0
            } else {
                let delta = q.inverse() * p;
                let motion = rotation(gyro, last, t);
                let rot = motion.map_or(delta.rotation.angle(), |r| {
                    (Pose::new(V::zeros(), r).rotation.inverse() * delta.rotation).angle()
                });
                coherent = rot < if motion.is_some() { 0.055 } else { 0.12 }
                    && delta.translation.vector.norm() < 6. + dt as f32 * 0.055;
            }
        }
        self.streak = if coherent { self.streak + 1 } else { 1 };
        self.last = Some((t, p));
        let gap = geo
            .map(|(g, _)| rms(self.map(), &obs.matches, g))
            .unwrap_or_default();
        f.conflict =
            gap > 0.85 || geo.is_some_and(|(g, _)| (g.inverse() * p).rotation.angle() > 0.02);
        if f.conflict {
            self.divergent = true
        }
        if !coherent || ((f.conflict || self.divergent || geo.is_none()) && self.streak < 2) {
            f.measured = None;
            f.blocked = true;
            return f;
        }
        self.locked |= self.streak >= 2;
        if self.streak >= 3 && gap < 0.45 && geo.is_some() {
            self.divergent = false
        }
        // Use fewer virtual anchors when the depth fit is noisy. Drop them on slip.
        let constraint = geo.filter(|_| !weak && !self.divergent && !f.conflict && gap < 0.55);
        obs.geometry = constraint;
        if let Some(j) = joint(self.map(), &obs.matches, constraint) {
            obs.pose = j;
            f.measured = Some(j);
            f.rms = rms(self.map(), &obs.matches, j);
        }
        if self.streak >= 2 && f.rms < 0.4 {
            self.grow(t, dots, p)
        }
        f.obs = Some(obs);
        f
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn fixture() -> Vec<V> {
        [
            (0., 0.),
            (30., 12.),
            (-15., 54.),
            (14., 43.),
            (76., 11.),
            (35., 29.),
        ]
        .into_iter()
        .map(|(x, y)| V::new(x, y, 305.))
        .collect()
    }
    #[test]
    fn slip_hold_and_return() {
        let mut h = Assist::default();
        let dots = fixture();
        let geo = |d| Some((Pose::translation(0., d, 0.), 0.25));
        for i in 0..3 {
            assert!(h.update(250 * i, &dots, geo(0.), &[], 0.1).obs.is_some())
        }
        let f = h.update(750, &dots, geo(140.), &[], 0.001);
        assert!(f.conflict && f.measured.unwrap().translation.vector.norm() < 0.01);
        let lost = h.update(1000, &dots[..4], geo(140.), &[], 0.2);
        assert!(lost.blocked && lost.measured.is_none());
        assert!(h.update(1250, &dots, geo(140.), &[], 0.2).blocked);
        assert!(h.update(1500, &dots, geo(140.), &[], 0.2).obs.is_some());
    }
    #[test]
    fn weak_axis_and_geometry_only() {
        let mut h = Assist::default();
        let g = Some((Pose::identity(), 0.1));
        assert!(h.update(0, &[], g, &[], 0.01).measured.is_some());
        for t in [250, 500] {
            h.update(t, &fixture(), g, &[], 0.1);
        }
        assert!(h.update(750, &[], g, &[], 0.1).measured.is_some());
        assert!(h.update(1000, &[], g, &[], 0.001).blocked);
    }
    #[test]
    fn gyro_disagreement_quarantines_rotation() {
        let mut h = Assist::default();
        let dots = fixture();
        let g = Some((Pose::identity(), 0.1));
        let gyro: Vec<_> = (0..=20).map(|i| (i * 25 / 2, [0, 0, 26000])).collect();
        h.update(0, &dots, g, &gyro, 0.1);
        let f = h.update(250, &dots, g, &gyro, 0.1);
        assert!(f.used_gyro && f.blocked && f.measured.is_none());
    }
    #[test]
    fn grow_beyond_256_and_preserve_ids_on_restart() {
        let mut h = Assist::default();
        let scene: Vec<_> = (0..360)
            .map(|i| V::new(i as f32 * 8., (i * i % 73) as f32, 320.))
            .collect();
        for i in 1..=4 {
            h.grow(250 * i, &scene, Pose::identity());
        }
        assert_eq!(h.map().len(), scene.len());
        let saved = h.map().to_vec();
        h.new_take();
        assert_eq!(h.map(), saved);
        assert!(h.locked());
        assert!(
            h.update(0, &[], Some((Pose::identity(), 0.2)), &[], 0.5)
                .blocked
        );
    }
    #[test]
    fn stable_growth_and_recent_relocation() {
        let mut h = Assist::default();
        let mut a = fixture();
        let g = Some((Pose::identity(), 0.2));
        h.update(0, &a, g, &[], 0.1);
        for i in 0..14 {
            let d = V::new(95. + i as f32 * 11., (i * i % 47) as f32, 310.);
            a.push(d);
            for j in 0..4 {
                let t = 250 * (1 + i * 4 + j);
                let f = h.update(t, &a, g, &[], 0.1);
                assert!(f.obs.is_some());
                assert_eq!(h.map().len(), 6 + i as usize + usize::from(j == 3));
            }
            a.remove(0);
        }
        assert_eq!(h.map().len(), 20);
        let f = h.update(20000, &a, None, &[], 0.1);
        assert!(f.recovered && f.blocked);
        let f = h.update(20250, &a, None, &[], 0.1);
        assert!(f.obs.is_some() && f.count == 6);
    }
}
