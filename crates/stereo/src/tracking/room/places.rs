//! Persistent Wi-Fi room landmarks. Color supplies place identity. A match
//! needs metrically consistent stereo rays on both visits and an independent
//! depth overlap test. The projected IR pattern never supplies identity.
use super::visual::Frame;
use super::{Pose, V};
use nalgebra::UnitQuaternion;
use std::collections::VecDeque;
mod rescue;

#[derive(Clone, Copy)]
pub(super) struct Feature {
    pub p: V,
    pub bits: u128,
    pub tile: usize,
}
struct Key {
    tick: u32,
    at: usize,
    pose: Pose,
    features: Vec<Feature>,
    rays: Vec<V>,
}
#[derive(Clone, Copy)]
struct Match {
    now: V,
    old: V,
    tile: usize,
}
#[derive(Clone, Copy)]
pub(super) struct Return {
    at: usize,
    pub correction: Pose,
    pub hits: usize,
    pub support: usize,
    pub rms: f32,
}

#[derive(Default)]
pub(super) struct Atlas {
    pub tick: u32,
    pub cropped: bool,
    follow: Option<(u32, Pose, usize)>,
    pub constraints: super::trajectory::Constraints,
    keys: VecDeque<Key>,
    index: usize,
    pending: Option<Return>,
    pub returns: usize,
    pub distant: usize,
    pub recovered: usize,
}

fn pairs(first: &Key, next: &Key) -> Vec<Match> {
    let mut matches = vec![];
    let mut used = vec![false; first.features.len()];
    let delta = first.pose.inverse() * next.pose;
    for f in &next.features {
        let mut best = 129;
        let mut second = 129;
        let mut at = 0;
        for (i, b) in first.features.iter().enumerate() {
            let distance = (f.bits ^ b.bits).count_ones();
            if distance < best {
                second = best;
                best = distance;
                at = i;
            } else if distance < second {
                second = distance;
            }
        }
        if best > 34 || best * 5 >= second * 4 || used[at] {
            continue;
        }
        let p = first.features[at].p;
        if (delta * f.p + delta.translation.vector - p).norm() > 750. {
            continue;
        }
        used[at] = true;
        matches.push(Match {
            now: next.pose * f.p + next.pose.translation.vector,
            old: first.pose * p + first.pose.translation.vector,
            tile: f.tile,
        });
    }
    matches
}

fn solve(a: V, b: V, up: V) -> Option<UnitQuaternion<f32>> {
    let u = a - up * a.dot(&up);
    let v = b - up * b.dot(&up);
    let angle = u.cross(&v).dot(&up).atan2(u.dot(&v));
    (angle.abs() < 0.23).then(|| UnitQuaternion::from_scaled_axis(up * angle))
}
fn error(m: Match, p: Pose) -> f32 {
    (p * m.now + p.translation.vector - m.old).norm_squared()
}

// With the IMU vertical fixed, two separated matches determine yaw and
// translation. Refit on the consensus and demand broad horizontal support.
fn estimate(matches: &[Match], up: V) -> Option<(Pose, usize)> {
    if matches.len() < 9 {
        return None;
    }
    let mut best = 0;
    let mut pose = Pose::identity();
    let every = matches.len().div_ceil(17);
    for (i, a) in matches.iter().enumerate().step_by(every) {
        for b in matches.iter().skip(i + 1).step_by(every) {
            let u = a.now - b.now;
            let v = a.old - b.old;
            if u.cross(&up).norm() < 240. || (u.norm() - v.norm()).abs() > 65. {
                continue;
            }
            let Some(q) = solve(u, v, up) else { continue };
            let t = (a.old + b.old - q * (a.now + b.now)) * 0.5;
            let hypothesis = Pose::from_parts(t.into(), q);
            let n = matches
                .iter()
                .filter(|&&m| error(m, hypothesis) < 45. * 45.)
                .count();
            if n > best {
                pose = hypothesis;
                best = n;
            }
        }
    }
    let mut hits = 0;
    for tol in [50., 35.] {
        let ok: Vec<_> = matches
            .iter()
            .filter(|&&m| error(m, pose) < tol * tol)
            .collect();
        hits = ok.len();
        let tiles = ok.iter().fold(0u32, |a, m| a | (1 << m.tile));
        if hits < 9 || hits * 5 < matches.len() * 3 || tiles.count_ones() < 4 {
            return None;
        }
        let a = ok.iter().map(|m| m.now).sum::<V>() / hits as f32;
        let b = ok.iter().map(|m| m.old).sum::<V>() / hits as f32;
        let (mut dot, mut cross, mut spread) = (0., 0., 0.);
        for m in ok {
            let u = m.now - a;
            let v = m.old - b;
            let h = u - up * u.dot(&up);
            dot += h.dot(&v);
            cross += h.cross(&v).dot(&up);
            spread += h.norm_squared();
        }
        if spread < 120. * 120. * hits as f32 {
            return None;
        }
        let angle = cross.atan2(dot);
        if angle.abs() > 0.22 {
            return None;
        }
        let q = UnitQuaternion::from_scaled_axis(up * angle);
        pose = Pose::from_parts((b - q * a).into(), q);
    }
    Some((pose, hits))
}

fn verify(first: &Key, next: &Key, frame: &Frame, delta: Pose) -> Option<(usize, f32)> {
    let inv = (delta * next.pose).inverse() * first.pose;
    let mut hits = 0;
    let mut seen = 0;
    let mut sum = 0.;
    for &ray in &first.rays {
        let p = inv * ray + inv.translation.vector;
        if let Some(z) = super::visual::depth_at(frame, p) {
            seen += 1;
            if (z - p.z).abs() < (p.z * 0.028).clamp(27., 80.) {
                hits += 1;
                sum += (z - p.z).powi(2);
            }
        }
    }
    (hits >= 44 && hits * 10 >= seen * 7).then(|| (hits, (sum / hits as f32).sqrt()))
}
fn distance(p: Pose, q: Pose, c: V) -> f32 {
    (p * c + p.translation.vector - q * c - q.translation.vector).norm()
        + 1000. * p.rotation.angle_to(&q.rotation)
}
// Pool only the coherent mode around the winning landmark vote. Average the
// camera center, not the translation at the arbitrary world origin.
fn consensus(best: Return, votes: &[Return], pose: Pose) -> Return {
    let mut target = best.correction * pose;
    let mut weight = 0.;
    for v in votes {
        if distance(v.correction, best.correction, pose.translation.vector) > 55. {
            continue;
        }
        let add = v.hits.clamp(8, 40) as f32 / (v.rms + 12.);
        weight += add;
        target = target.lerp_slerp(&(v.correction * pose), add / weight);
    }
    Return {
        correction: target * pose.inverse(),
        ..best
    }
}
fn bounded(pose: Pose, delta: Pose, gain: f32) -> Pose {
    let target = delta * pose;
    let translation = (target.translation.vector - pose.translation.vector).norm();
    let rotation = target.rotation.angle_to(&pose.rotation);
    let w = gain
        .min(if gain > 0.5 { 24. } else { 12. } / translation.max(1.))
        .min(if gain > 0.5 { 0.009 } else { 0.004 } / rotation.max(0.00001));
    // A relative correction is composed several more times in follow and
    // the visual anchors. Roundoff in that inverse must not compound.
    let mut result = pose.lerp_slerp(&target, w) * pose.inverse();
    result.rotation.renormalize();
    result
}
impl Atlas {
    fn record(&mut self, correction: Pose) {
        if self.constraints.applied.len() < 24000 {
            self.constraints.applied.push((self.tick, correction));
        }
    }
    pub fn locate(
        &mut self,
        frame: &Frame,
        m: &super::Model,
        cloud: &[V],
        pose: Pose,
        up: V,
        lost: bool,
    ) -> Option<Return> {
        self.index += 1;
        if lost {
            self.follow = None;
        }
        if !self.index.is_multiple_of(if lost { 2 } else { 5 }) {
            if let Some((tick, delta, count)) = self.follow.take()
                && matches!(self.tick.wrapping_sub(tick), 399..=401)
                && !lost
            {
                let portion = bounded(pose, delta, 0.42);
                if count > 1 {
                    self.follow = Some((self.tick, delta * portion.inverse(), count - 1));
                }
                self.record(portion);
                return Some(Return {
                    correction: portion,
                    at: self.index,
                    hits: 0,
                    support: 0,
                    rms: 0.,
                });
            }
            return None;
        }
        self.follow = None;
        let mut next = Key {
            tick: self.tick,
            at: self.index,
            pose,
            features: frame.features(m, cloud),
            rays: Vec::new(),
        };
        let pending = self.pending.take();
        if next.features.len() < 12 {
            return None;
        }
        let mut choices = vec![];
        for key in &self.keys {
            let dt = self.index - key.at;
            if !lost && dt < 20 {
                continue;
            }
            let d = (pose.translation.vector - key.pose.translation.vector).norm();
            let angle = pose.rotation.angle_to(&key.pose.rotation);
            if angle > 1.2 || d > 2600. {
                continue;
            }
            choices.push((d + angle * 1400., key));
        }
        choices.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut votes = vec![];
        for (_, key) in choices.into_iter().take(24) {
            let ms = pairs(key, &next);
            if let Some((correction, hits)) = estimate(&ms, up)
                && distance(correction, Pose::identity(), pose.translation.vector) < 850.
                && let Some((support, rms)) = verify(key, &next, frame, correction)
            {
                if !lost && self.constraints.ties.len() < 64000 {
                    self.constraints.ties.push(super::trajectory::Tie {
                        earlier: key.tick,
                        later: self.tick,
                        relative: key.pose.inverse() * (correction * pose),
                        links: hits,
                    });
                }
                votes.push(Return {
                    at: key.at,
                    correction,
                    hits,
                    support,
                    rms,
                });
            }
        }
        let mut change = None;
        let center = pose.translation.vector;
        if !self.cropped {
            // Full-field 20 Hz has different feature overlap. Keep its existing
            // return policy until the new estimator also passes its walk.
            votes.sort_by_key(|v| v.at);
            if let Some(&best) = votes.first() {
                let consistent = |v: &Return| distance(v.correction, best.correction, center) < 65.;
                let confirms = pending.as_ref().is_some_and(consistent)
                    || votes.iter().skip(1).any(consistent);
                let conflict = votes.iter().skip(1).any(|v| {
                    v.hits >= best.hits && distance(v.correction, best.correction, center) > 110.
                });
                if !conflict && confirms {
                    let d = best.correction;
                    let target = d * pose;
                    let large = distance(d, Pose::identity(), center) > 85.;
                    let w = if large || lost { 1. } else { 0.45 };
                    next.pose = pose.lerp_slerp(&target, w);
                    if !lost {
                        self.record(next.pose * pose.inverse());
                    }
                    change = Some(Return {
                        correction: next.pose * pose.inverse(),
                        ..best
                    });
                    self.returns += 1;
                    self.distant += usize::from(self.index - best.at > 200);
                    self.pending = Some(Return {
                        correction: Pose::identity(),
                        ..best
                    });
                } else if !conflict {
                    self.pending = Some(best);
                }
            }
        } else {
            // Prefer the largest coherent set. An old, isolated match is not
            // sufficient to swing the live camera across a room.
            let mut rank = None;
            for &v in &votes {
                let mut n = 0;
                let mut score = 0;
                for w in &votes {
                    if distance(v.correction, w.correction, center) < 60. {
                        n += 1;
                        score += w.hits.min(40);
                    }
                }
                let repeats = pending
                    .as_ref()
                    .is_some_and(|w| distance(w.correction, v.correction, center) < 55.);
                if n < 2 && !repeats {
                    continue;
                }
                // Re-observations from before an excursion can correct drift
                // which a large cluster of adjacent frames cannot detect.
                if self.index - v.at > 200 && n >= 2 {
                    score += if self.index - v.at > 500 { 190 } else { 110 };
                }
                if rank.is_none_or(|(s, _, _): (usize, usize, Return)| score > s) {
                    rank = Some((score, n, v));
                }
            }
            let mut unresolved = false;
            if let Some((_, n, best)) = rank {
                let best = if n >= 2 && !lost {
                    consensus(best, &votes, pose)
                } else {
                    best
                };
                let conflict = votes
                    .iter()
                    .filter(|v| distance(v.correction, best.correction, center) > 110.)
                    .count()
                    >= n
                    && (self.index - best.at <= 200 || n < 2);
                let target = best.correction * pose;
                let translation = (target.translation.vector - center).norm();
                let rotation = target.rotation.angle_to(&pose.rotation);
                // The local gyro check precedes global registration. A map
                // correction must not masquerade as an instantaneous turn.
                if !conflict && (!lost || (rotation < 0.07 && translation < 450.)) {
                    let correction = if lost {
                        best.correction
                    } else {
                        bounded(
                            pose,
                            best.correction,
                            if n >= 2 && self.index - best.at > 200 {
                                0.7
                            } else {
                                0.38
                            },
                        )
                    };
                    next.pose = correction * pose;
                    if !lost {
                        self.record(correction);
                        if translation > 18. || rotation > 0.006 {
                            self.follow = Some((self.tick, target * next.pose.inverse(), 4));
                        }
                    }
                    change = Some(Return { correction, ..best });
                    self.returns += 1;
                    self.distant += usize::from(self.index - best.at > 200);
                    self.pending = Some(Return {
                        correction: target * next.pose.inverse(),
                        ..best
                    });
                    unresolved = !lost && (translation > 80. || rotation > 0.05);
                } else {
                    unresolved = true;
                }
            } else if let Some(&best) = votes.iter().max_by_key(|v| v.hits) {
                unresolved = distance(best.correction, Pose::identity(), center) > 85.;
                self.pending = Some(best);
            }
            if unresolved {
                return change;
            }
        }
        if lost {
            self.recovered += usize::from(change.is_some());
            return change;
        }
        if self.keys.back().is_none_or(|k| {
            self.index - k.at >= 15
                && (self.index - k.at >= 40
                    || (pose.translation.vector - k.pose.translation.vector).norm() > 70.
                    || pose.rotation.angle_to(&k.pose.rotation) > 0.06)
        }) {
            next.rays = cloud
                .iter()
                .step_by(cloud.len().div_ceil(1400).max(1))
                .copied()
                .collect();
            if self.keys.len() >= 384 {
                self.keys.pop_front();
            }
            self.keys.push_back(next);
        }
        change
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn repeated_corrections_remain_rigid() {
        let mut p = Pose::translation(300., 200., 100.);
        let turn = Pose::new(V::zeros(), V::y() * 0.002);
        for _ in 0..400 {
            p = bounded(p, turn, 0.38) * p;
            assert!((p.rotation.quaternion().norm_squared() - 1.).abs() < 0.0001);
        }
    }
    #[test]
    fn pool_a_single_mode_and_bound_its_correction() {
        let pose = Pose::translation(1200., 0., 0.);
        let vote = |x| Return {
            at: 1,
            correction: Pose::translation(x, 0., 0.),
            hits: 20,
            support: 80,
            rms: 2.,
        };
        let best = vote(100.);
        let c = consensus(best, &[best, vote(120.), vote(-600.)], pose);
        assert!((c.correction.translation.x - 110.).abs() < 0.01);
        let corrected = bounded(pose, c.correction, 0.7) * pose;
        assert!((corrected.translation.x - 1224.).abs() < 0.01);
        let near = bounded(pose, c.correction, 0.38) * pose;
        assert!((near.translation.x - 1212.).abs() < 0.01);
    }
    #[test]
    fn revisit_handles_height_and_heading_error_but_needs_spread() {
        let drift = Pose::new(V::new(180., -80., 140.), V::y() * 0.14);
        let mut matches: Vec<_> = (0..20)
            .map(|i| {
                let now = V::new((i % 5) as f32 * 160., (i / 5) as f32 * 100., 1500.);
                Match {
                    now,
                    old: drift * now + drift.translation.vector,
                    tile: i,
                }
            })
            .collect();
        for m in &mut matches[16..] {
            m.old.z += 80.;
        }
        let (fit, n) = estimate(&matches, V::y()).unwrap();
        assert_eq!(n, 16);
        assert!(distance(fit, drift, V::zeros()) < 0.01);
        for m in &mut matches {
            m.tile = 0;
        }
        assert!(estimate(&matches, V::y()).is_none());
        for (i, m) in matches.iter_mut().enumerate() {
            m.tile = i;
            m.now.x = 0.;
        }
        assert!(estimate(&matches, V::y()).is_none());
    }
    #[test]
    fn a_large_revisit_cannot_teleport_a_tracked_camera() {
        let pose = Pose::translation(2500., 400., -500.);
        let delta = Pose::translation(-550., 300., 10.) * Pose::rotation(V::y() * 0.2);
        let updated = bounded(pose, delta, 0.38) * pose;
        assert!((updated.translation.vector - pose.translation.vector).norm() <= 12.001);
        assert!(updated.rotation.angle_to(&pose.rotation) <= 0.00401);
    }
    #[test]
    fn repeated_descriptors_have_no_unique_matches() {
        let key = Key {
            tick: 1,
            at: 1,
            pose: Pose::identity(),
            rays: vec![],
            features: vec![
                Feature {
                    bits: 11,
                    p: V::z() * 1500.,
                    tile: 1
                };
                20
            ],
        };
        assert!(pairs(&key, &key).is_empty());
    }
}
