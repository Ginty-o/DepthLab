//! Causal corrections in the marker map. Never add identities from a rescue.
use super::*;
#[cfg(test)]
#[path = "navigation_tests.rs"]
mod tests;
use crate::tracking::{Fix, Tracker};

#[derive(Default)]
pub struct Navigator {
    pub assist: Assist,
    patches: patches::Bank,
    last: Option<(u32, Pose)>,
    previous_dual: bool,
}
fn near(map: &[V], dots: &[V], p: Pose, limit: f32) -> Vec<(usize, V)> {
    let mut pairs: Vec<(usize, V)> = vec![];
    for &d in dots {
        let x = transform(p, d);
        let mut choices = map
            .iter()
            .enumerate()
            .filter(|(_, v)| (**v - x).norm_squared() < limit * limit);
        if let Some((i, _)) = choices.next()
            && choices.next().is_none()
        {
            if let Some(a) = pairs.iter_mut().find(|a| a.0 == i) {
                if (map[i] - x).norm_squared() < (map[i] - transform(p, a.1)).norm_squared() {
                    a.1 = d
                }
            } else {
                pairs.push((i, d))
            }
        }
    }
    pairs
}
// Vote for translation with orientation held by gyro or depth. Refine only
// after unique identities agree, and constrain narrow triples about their center.
fn rescue(map: &[V], dots: &[V], seed: Pose, prior: Option<Pose>) -> Option<Observation> {
    if dots.len() < 3 {
        return None;
    }
    let mut best = near(map, dots, seed, 1.4);
    if best.len() < 5 {
        for &(i, d) in &near(map, dots, seed, 7.) {
            let mut trial = seed;
            trial.translation.vector += map[i] - transform(seed, d);
            let pairs = near(map, dots, trial, 1.25);
            if pairs.len() > best.len() {
                best = pairs;
            }
        }
    }
    if best.len() < 3 {
        return None;
    }
    let fit = joint(map, &best, None)?;
    let mut pairs = near(map, dots, fit, 0.95);
    if pairs.len() < 3 {
        return None;
    }
    let mut p = joint(map, &pairs, None)?;
    if let Some(pred) = prior {
        let c = pairs.iter().map(|a| a.1).sum::<V>() / pairs.len() as f32;
        let x = transform(p, c);
        if (x - transform(pred, c)).norm() > 9. || (pred.inverse() * p).rotation.angle() > 0.045 {
            return None;
        }
        let mut guide = pred;
        guide.translation.vector = x - guide.rotation * c;
        p = joint(map, &pairs, Some((guide, 0.5)))?;
    } else if pairs.len() < 5 {
        return None;
    }
    pairs.retain(|&(i, d)| (map[i] - transform(p, d)).norm() < 0.95);
    while pairs.len() > 3 && rms(map, &pairs, p) > 0.55 {
        let i = pairs
            .iter()
            .enumerate()
            .max_by(|(_, a), (_, b)| {
                let error = |(i, d): (usize, V)| (map[i] - transform(p, d)).norm_squared();
                error(**a).total_cmp(&error(**b))
            })?
            .0;
        pairs.swap_remove(i);
    }
    let minimum = if prior.is_some() { 3 } else { 5 };
    if pairs.len() < minimum || rms(map, &pairs, p) > 0.55 {
        return None;
    }
    joint(map, &pairs, None)?;
    Some(Observation {
        pose: p,
        geometry: None,
        matches: pairs,
    })
}
// A pair cannot solve six degrees of freedom. Only corroborate an
// independently solved depth pose for one frame, with bracketed gyro.
fn corroborate(map: &[V], dots: &[V], g: Pose, prior: Pose) -> Option<Vec<(usize, V)>> {
    let delta = prior.inverse() * g;
    if delta.rotation.angle() > 0.005 || delta.translation.vector.norm() > 4. {
        return None;
    }
    let pairs = near(map, dots, g, 0.9);
    let &[(i, a), (j, b)] = pairs.as_slice() else {
        return None;
    };
    if (a - b).norm() < 30. || (g.rotation * (a - b) - (map[i] - map[j])).norm() > 0.45 {
        return None;
    }
    Some(pairs)
}
impl Navigator {
    pub fn new_take(&mut self) {
        self.assist.new_take();
        self.last = None;
        self.patches = Default::default();
        self.previous_dual = false;
    }
    pub fn step(
        &mut self,
        tracker: &mut Tracker,
        cloud: &[V],
        s: bridge::Sample,
        gyro: &[(u32, [i16; 3])],
        fix: Option<Fix>,
        frame: (&crate::gpu::Rectified, f32),
    ) -> (Option<Fix>, Estimate) {
        let t = s.tick;
        let prior = self
            .last
            .and_then(|(last, p)| Some(p * Pose::new(V::zeros(), rotation(gyro, last, t)?)));
        // A sparse first cloud can still define a world frame from a
        // non-degenerate stereo constellation. Never reset an existing map.
        let origin = tracker.accepted == 0
            && self.last.is_none()
            && self.assist.map().is_empty()
            && fix.is_none()
            && cloud.len() >= 4000
            && s.dots.len() >= 6
            && markers::register(&s.dots, &s.dots, Pose::identity()).is_some();
        let geo = if origin {
            Some((Pose::identity(), 0.))
        } else {
            s.geo
        };
        let mut e = self
            .assist
            .update(t, &s.dots, geo, gyro, tracker.constraint().0);
        if origin && e.obs.is_none() {
            e.measured = None;
        }
        if self.assist.locked() && e.obs.is_none() {
            let mut all = s.dots;
            all.extend(s.extra);
            let mut visual = false;
            if let Some(obs) = prior
                .into_iter()
                .chain(s.geo.map(|a| a.0))
                .find_map(|seed| rescue(self.assist.map(), &all, seed, prior))
                .or_else(|| {
                    let seed = prior.or_else(|| s.geo.map(|a| a.0))?;
                    let m = self.assist.map();
                    let features = self.patches.measure(t, m, seed, frame.0, frame.1);
                    visual = !features.is_empty();
                    all.extend(features);
                    rescue(m, &all, seed, prior).or_else(|| {
                        let g = s.geo.filter(|(_, e)| *e < 0.95)?.0;
                        let (last, prev) = self.last?;
                        let dt = t.wrapping_sub(last);
                        let delta = prev.inverse() * g;
                        if dt > 501
                            || delta.translation.vector.norm() > 12.
                            || delta.rotation.angle() > 0.04
                            || (prior.is_some() && (seed.inverse() * g).rotation.angle() > 0.018)
                        {
                            return None;
                        }
                        let pairs = patches::validate(m, &all, g, frame.1).or_else(|| {
                            if self.previous_dual
                                || dt.abs_diff(250) > 1
                                || fix.as_ref()?.support < 500
                            {
                                return None;
                            }
                            corroborate(m, &all, g, prior?)
                        })?;
                        if pairs.len() < 4 && prior.is_none() {
                            return None;
                        }
                        Some(Observation {
                            pose: g,
                            matches: pairs,
                            geometry: s.geo,
                        })
                    })
                })
            {
                e.measured = Some(obs.pose);
                e.count = obs.matches.len();
                e.rms = rms(self.assist.map(), &obs.matches, obs.pose);
                e.recovered = true;
                e.used_gyro = prior.is_some();
                e.visual = visual;
                e.obs = Some(obs);
                e.blocked = false;
                e.prediction = None;
            }
        }
        self.previous_dual = e.count == 2;
        let f = if let Some(p) = e.measured {
            self.last = Some((t, p));
            if e.obs.is_some() {
                if e.count >= 3
                    && e.rms < 0.55
                    && let Some(o) = &e.obs
                {
                    self.patches.remember(t, o, frame.0, frame.1, e.visual)
                }
                tracker.anchor(cloud, fix, &e);
                Some(Fix {
                    pose: p,
                    support: e.count,
                    rms: e.rms,
                })
            } else {
                fix
            }
        } else {
            None
        };
        (f, e)
    }
}
