//! Static constellation in rectified coordinates. Predictions never authorize fusion.
#[path = "assist.rs"]
mod assist;
#[path = "bridge.rs"]
pub mod bridge;
#[path = "navigate.rs"]
pub mod navigate;
#[path = "patches.rs"]
mod patches;
use crate::{markers, tracking::Pose};
pub use assist::Assist;
use nalgebra::Vector3;
pub(crate) use patches::StereoFlow;
pub type V = Vector3<f32>;
fn transform(p: Pose, x: V) -> V {
    p * x + p.translation.vector
}
/// Device ticks are 100 microseconds. Accept only contiguous, bracketed intervals.
pub fn rotation(samples: &[(u32, [i16; 3])], start: u32, end: u32) -> Option<V> {
    let dt = end.wrapping_sub(start);
    if !(1..=1500).contains(&dt) {
        return None;
    }
    let mut sum = V::zeros();
    let mut covered = 0;
    let i = samples
        .partition_point(|(t, _)| (t.wrapping_sub(start) as i32) < 0)
        .saturating_sub(1);
    for pair in samples[i..].windows(2) {
        if covered == dt as i32 {
            break;
        }
        let (a, v) = pair[0];
        let (b, w) = pair[1];
        let lo = (a.wrapping_sub(start) as i32).max(0);
        let hi = (b.wrapping_sub(start) as i32).min(dt as i32);
        if hi <= lo {
            continue;
        }
        if lo != covered || !matches!(b.wrapping_sub(a), 12 | 13) {
            return None;
        }
        let avg = |i: usize| (v[i] as f32 + w[i] as f32) * 0.5;
        sum += V::new(-avg(1), avg(0), avg(2)) * (hi - lo) as f32;
        covered = hi;
    }
    let r = sum * (0.00013335648 / 10000.);
    (covered == dt as i32 && r.norm() < 0.22).then_some(r)
}
#[derive(Default, Clone)]
pub struct Hybrid {
    map: Vec<V>,
    last: Option<Pose>,
    tick: Option<u32>,
    age: u32,
    recent: Vec<usize>,
}
#[derive(Clone)]
pub struct Observation {
    pub pose: Pose,
    pub geometry: Option<(Pose, f32)>,
    pub matches: Vec<(usize, V)>,
}
#[derive(Default)]
pub struct Estimate {
    pub measured: Option<Pose>,
    pub prediction: Option<Pose>,
    pub used_gyro: bool,
    pub visual: bool,
    pub count: usize,
    pub rms: f32,
    pub conflict: bool,
    pub blocked: bool,
    pub recovered: bool,
    pub obs: Option<Observation>,
}
fn rms(map: &[V], pairs: &[(usize, V)], p: Pose) -> f32 {
    (pairs
        .iter()
        .map(|&(i, v)| (transform(p, v) - map[i]).norm_squared())
        .sum::<f32>()
        / pairs.len() as f32)
        .sqrt()
}
// A geometry pose contributes virtual anchors around the observed surface,
// avoiding a rotation penalty tied to distance from the world origin.
fn joint(map: &[V], pairs: &[(usize, V)], geo: Option<(Pose, f32)>) -> Option<Pose> {
    let mut data: Vec<_> = pairs.iter().map(|&(i, x)| (x, map[i])).collect();
    if let Some((p, e)) = geo {
        let c = pairs.iter().map(|x| x.1).sum::<V>() / pairs.len() as f32;
        for _ in 0..if e < 0.3 { 2 } else { 1 } {
            for d in [V::x(), V::y(), V::z()] {
                for s in [-65., 65.] {
                    let v = c + d * s;
                    data.push((v, transform(p, v)));
                }
            }
        }
    }
    markers::fit(&data)
}
impl Hybrid {
    pub fn map(&self) -> &[V] {
        &self.map
    }
    pub fn update(
        &mut self,
        tick: u32,
        dots: &[V],
        geo: Option<(Pose, f32)>,
        gyro: &[(u32, [i16; 3])],
        allow_origin: bool,
    ) -> Estimate {
        let mut out = Estimate {
            measured: geo.map(|g| g.0),
            ..Default::default()
        };
        let dt = self.tick.map(|t| tick.wrapping_sub(t)).unwrap_or(u32::MAX);
        let motion = self.tick.and_then(|t| rotation(gyro, t, tick));
        self.tick = Some(tick);
        self.age = self.age.saturating_add(dt);
        let prediction = if let (Some(last), Some(r)) = (self.last, motion)
            && self.age <= 1500
        {
            out.used_gyro = true;
            Some(last * Pose::new(V::zeros(), r))
        } else {
            None
        };
        if self.map.is_empty()
            && (geo.is_some() || allow_origin)
            && (5..=64).contains(&dots.len())
            && markers::register(dots, dots, Pose::identity()).is_some()
        {
            let p = out.measured.unwrap_or_default();
            self.map = dots.iter().map(|&v| transform(p, v)).collect();
            out.measured = Some(p);
        }
        // A lost or stale prior cannot disambiguate a repeated pattern.
        let prior = self.last.filter(|_| self.age <= 1500);
        let seed = prediction.or(out.measured).or(prior);
        let fix = seed
            .and_then(|p| markers::register(&self.map, dots, p))
            .or_else(|| {
                geo.filter(|_| prediction.is_some())
                    .and_then(|(g, _)| markers::register(&self.map, dots, g))
            })
            .or_else(|| {
                let f = if self.map.len() > 16 {
                    // Limit triangle matching to recent identities. Verify against the full map.
                    let active: Vec<_> = self.recent.iter().map(|&i| self.map[i]).collect();
                    markers::relocate(&active, dots)
                        .and_then(|(p, _, _)| markers::register(&self.map, dots, p))
                } else {
                    markers::relocate(&self.map, dots)
                };
                out.recovered = f.is_some();
                f
            });
        if let Some((p, _, _)) = fix {
            let mut seen = vec![false; self.map.len()];
            let mut pairs = vec![];
            for &v in dots {
                let q = transform(p, v);
                if let Some((i, _)) = self
                    .map
                    .iter()
                    .enumerate()
                    .find(|(_, x)| (**x - q).norm() < 0.65)
                    && !seen[i]
                {
                    pairs.push((i, v));
                    seen[i] = true;
                }
            }
            if pairs.len() >= 5 {
                let disagreement = geo.is_some_and(|(g, _)| {
                    rms(&self.map, &pairs, g) > 2. || (g.inverse() * p).rotation.angle() > 0.035
                });
                if disagreement {
                    out.conflict = true
                } else if let Some(j) = joint(&self.map, &pairs, geo) {
                    let err = rms(&self.map, &pairs, j);
                    if err <= 0.85 {
                        out.measured = Some(j);
                        out.count = pairs.len();
                        out.rms = err;
                        out.obs = Some(Observation {
                            pose: j,
                            geometry: geo,
                            matches: pairs,
                        });
                    }
                }
            }
        }
        if let Some(p) = out.measured {
            self.last = Some(p);
            self.age = 0;
        } else {
            self.last = prediction;
            out.prediction = prediction;
        }
        out
    }
}
/// Alternating robust landmark centroids and rigid camera fits. Hold first view fixed.
pub fn adjust(seed: &[V], obs: &mut [Observation]) -> Option<(Vec<V>, f32, f32)> {
    if obs.len() < 4
        || seed.len() < 5
        || obs
            .iter()
            .any(|v| v.matches.len() < 5 || v.matches.iter().any(|(j, _)| *j >= seed.len()))
    {
        return None;
    }
    let mut map = seed.to_vec();
    let mut current = obs.to_vec();
    let score = |m: &[V], views: &[Observation]| {
        (views
            .iter()
            .map(|v| rms(m, &v.matches, v.pose).powi(2))
            .sum::<f32>()
            / views.len() as f32)
            .sqrt()
    };
    let before = score(&map, obs);
    for _ in 0..8 {
        let mut sums = seed.to_vec();
        let mut weights = vec![1.; seed.len()];
        for v in &current {
            for &(i, x) in &v.matches {
                let q = transform(v.pose, x);
                let w = 1. / (1. + (q - map[i]).norm_squared() / 0.09);
                sums[i] += w * q;
                weights[i] += w;
            }
        }
        for (i, x) in map.iter_mut().enumerate() {
            *x = sums[i] / weights[i];
        }
        for v in current.iter_mut().skip(1) {
            v.pose = joint(&map, &v.matches, v.geometry)?;
        }
    }
    let after = score(&map, &current);
    if !after.is_finite()
        || after >= before
        || current.iter().zip(obs.iter()).any(|(a, b)| {
            let d = a.pose.inverse() * b.pose;
            d.rotation.angle() > 0.02
                || d.translation.vector.norm() > 4.
                || rms(&map, &a.matches, a.pose) > 0.9
        })
    {
        return None;
    }
    obs.clone_from_slice(&current);
    Some((map, before, after))
}

#[cfg(test)]
mod tests {
    use super::*;
    fn fixture() -> [V; 6] {
        [
            (0., 0.),
            (30., 12.),
            (-15., 54.),
            (14., 43.),
            (76., 11.),
            (35., 29.),
        ]
        .map(|(x, y)| V::new(x, y, 305.))
    }
    #[test]
    fn measured_only_and_disagreement() {
        let mut h = Hybrid::default();
        let a = fixture();
        assert!(h.update(0, &a, None, &[], false).measured.is_none());
        assert!(h.map().is_empty());
        let g = |x| Some((Pose::translation(x, 0., 0.), 0.5));
        assert_eq!(h.update(250, &a, g(0.), &[], false).count, 6);
        let mut b = a.map(|v| v - V::x());
        b[2].x += 30.;
        let f = h.update(500, &b, g(1.6), &[], false);
        assert_eq!(f.count, 5);
        assert!((1.1..1.5).contains(&f.measured.unwrap().translation.x));
        let f = h.update(750, &a, g(4.), &[], false);
        assert!(f.conflict && f.obs.is_none());
        assert_eq!(f.measured, Some(Pose::translation(4., 0., 0.)));
        assert_eq!(h.update(1000, &a[..4], None, &[], false).measured, None);
        let p = Pose::new(V::new(31., 3., 1.), V::new(0., 0., 0.25));
        let b = a.map(|v| p.inverse() * (v - p.translation.vector));
        let f = h.update(1250, &b, None, &[], false);
        assert!(f.recovered && f.count == 6);
        assert!(
            (p.inverse() * f.measured.unwrap())
                .translation
                .vector
                .norm()
                < 0.01
        );
    }
    #[test]
    fn no_identity_fallback_on_ambiguous_return() {
        let dots: Vec<_> = (0..9)
            .map(|i| V::new((i % 3) as f32 * 20., (i / 3) as f32 * 20., 320.))
            .collect();
        let mut h = Hybrid::default();
        assert_eq!(h.update(0, &dots, None, &[], true).count, 9);
        assert!(h.update(3000, &dots, None, &[], true).measured.is_none());
    }
    #[test]
    fn bounded_prediction_and_wrap() {
        let start = u32::MAX - 65;
        let t = |i: u32| start.wrapping_add(i * 250);
        let mut data: Vec<_> = (0..=140)
            .map(|i| (start.wrapping_add(i * 25 / 2), [100, 200, 300]))
            .collect();
        let r = rotation(&data, t(0), t(1)).unwrap();
        assert!((r - V::new(-200., 100., 300.) * 0.00013335648 * 0.025).norm() < 1e-7);
        let mut h = Hybrid::default();
        h.update(start, &fixture(), None, &data, true);
        for i in 1..=7 {
            let f = h.update(t(i), &[], None, &data, true);
            assert!(f.measured.is_none() && f.obs.is_none());
            assert_eq!(f.prediction.is_some(), i <= 6);
        }
        data.remove(7);
        assert!(rotation(&data, t(0), t(1)).is_none());
        assert!(rotation(&data, t(1), t(8)).is_none());
    }
    #[test]
    fn joint_map_reduces_noise_and_fixes_origin() {
        let a = fixture();
        let mut h = Hybrid::default();
        let mut obs = vec![];
        for i in 0..20 {
            let p = Pose::translation(i as f32, 0., 0.);
            let mut b = a.map(|x| x - p.translation.vector);
            b[0].x += if i == 0 {
                0.21
            } else {
                0.01 * (i as f32).sin()
            };
            obs.push(
                h.update(i * 250, &b, Some((p, 0.2)), &[], false)
                    .obs
                    .unwrap(),
            );
        }
        let first = obs[0].pose;
        let (map, before, after) = adjust(h.map(), &mut obs).unwrap();
        assert_eq!(first, obs[0].pose);
        assert!(after < before * 0.6 && (map[0] - a[0]).norm() < 0.06);
        assert!(adjust(&a, &mut obs[..3]).is_none());
        obs[2].matches[0].1.x += 50.;
        let old = obs[1].pose;
        assert!(adjust(&map, &mut obs).is_none());
        assert_eq!(obs[1].pose, old);
    }
    #[test]
    fn marker_recovery_reseeds_surface_tracker() {
        use crate::tracking::Tracker;
        let cloud: Vec<_> = (0..280 * 145)
            .map(|i| {
                let x = (i % 280) as f32 - 134.;
                let y = (i / 280 * 2) as f32 - 146.;
                let z = 300. + 11. * (x / 42.).sin() + 9. * (y / 36.).cos();
                V::new(x, y, 660.) * (z / 660.)
            })
            .collect();
        let mut tracker = Tracker::default();
        let mut h = Hybrid::default();
        let a = fixture();
        let g = tracker.update(&cloud).unwrap();
        let f = h.update(0, &a, Some((g.pose, g.rms)), &[], false);
        tracker.anchor(&cloud, Some(g), &f).unwrap();
        assert!(tracker.update(&[]).is_none());
        let f = h.update(250, &a, None, &[], false);
        tracker.anchor(&cloud, None, &f).unwrap();
        assert_eq!(
            (tracker.accepted, tracker.lost, tracker.failures),
            (2, 0, 0)
        );
        assert!(tracker.update(&cloud).is_some());
    }
}
