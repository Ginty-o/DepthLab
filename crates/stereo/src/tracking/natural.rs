//! Sparse stereo-backed natural features. Retrieval proposes a pose only.
//! Require independent held-out depths before installing a new reference.
use super::*;
#[path = "evidence.rs"]
pub(super) mod evidence;
#[path = "scan_map.rs"]
mod scan_map;
use crate::gpu::Rectified;
use std::{collections::VecDeque, sync::Arc};

#[derive(Clone, Copy)]
struct Feature {
    p: V,
    bits: u128,
}
const D: usize = W / 4;
#[cfg(test)]
fn features(image: &[f32], points: &[V]) -> Vec<Feature> {
    corners(image, points, false)
}
fn corners(image: &[f32], points: &[V], adaptive: bool) -> Vec<Feature> {
    // Average over the projected pattern before looking for larger corners.
    let mut a = vec![0f32; D * (H / 4)];
    for (row, out) in image.chunks_exact(W * 4).zip(a.chunks_exact_mut(D)) {
        for (x, z) in out.iter_mut().enumerate() {
            for j in 0..4 {
                *z += row[4 * x + j * W..4 * x + j * W + 4].iter().sum::<f32>() / 16.;
            }
        }
    }
    if adaptive {
        lighting::normalize(&mut a);
    }
    let mut cells = vec![(0f32, 0, V::zeros()); D.div_ceil(8) * (H / 4).div_ceil(8)];
    for &p in points.iter().step_by(2) {
        let Some(j) = project(p) else { continue };
        let x = (j % W) / 4;
        let y = j / W / 2;
        if !(6..D - 6).contains(&x) || !(6..H / 4 - 6).contains(&y) {
            continue;
        }
        let i = y * D + x;
        let mut xx = 0.;
        let mut yy = 0.;
        let mut xy = 0.;
        for k in [i - D, i - 1, i, i + 1, i + D] {
            let u = a[k + 1] - a[k - 1];
            let v = a[k + D] - a[k - D];
            xx += u * u;
            yy += v * v;
            xy += u * v;
        }
        let score = (xx * yy - xy * xy) / (xx + yy + 1.);
        let slot = &mut cells[y / 8 * D.div_ceil(8) + x / 8];
        if score > slot.0.max(150f32) {
            *slot = (score, i, p)
        }
    }
    let mut out = Vec::new();
    for (_, i, p) in cells.into_iter().filter(|c| c.1 != 0) {
        let mut bits = 0;
        let mut state = 531u32;
        let mut sample = || {
            state = state.wrapping_mul(1664525).wrapping_add(1013904223);
            let n = (state >> 16) as usize;
            a[i - 5 * D - 5 + n % 11 + (n / 11 % 11) * D]
        };
        for _ in 0..128 {
            bits = (bits << 1) | u128::from(sample() > sample())
        }
        out.push(Feature { p, bits });
    }
    out
}
type Pair = (V, V);
fn transform(p: Pose, v: V) -> V {
    p * v + p.translation.vector
}
fn pairs(now: &[Feature], old: &[Feature], prior: Option<Pose>) -> Vec<Pair> {
    correspondences(now, old, prior, false)
}
// Weak binary matches may vote for a translation around the integrated heading.
// Only a rigid, spatially distributed consensus proceeds to held-out depth checks.
fn vote(
    now: &[Feature],
    old: &[Feature],
    heading: nalgebra::UnitQuaternion<f32>,
) -> Option<(Pose, usize)> {
    let matches = correspondences(now, old, None, true);
    let mut best = Vec::new();
    for &(p, q) in &matches {
        let t = q - heading * p;
        let agreeing: Vec<_> = matches
            .iter()
            .copied()
            .filter(|&(x, y)| (heading * x + t - y).norm_squared() < 36.)
            .collect();
        if agreeing.len() > best.len() {
            best = agreeing
        }
    }
    let (seed, _) = consensus(&best)?;
    if seed.rotation.angle_to(&heading) > 0.1 {
        return None;
    }
    consensus(&pairs(now, old, Some(seed))).or_else(|| consensus(&best))
}

fn correspondences(
    now: &[Feature],
    old: &[Feature],
    prior: Option<Pose>,
    loose: bool,
) -> Vec<Pair> {
    let mut seen = vec![None; old.len()];
    for f in now {
        let guess = prior.map(|p| transform(p, f.p));
        let mut best = (129, 0);
        let mut next = 129;
        for (j, c) in old.iter().enumerate() {
            if guess.is_some_and(|g| (g - c.p).norm_squared() > 25. * 25.) {
                continue;
            }
            let e = (c.bits ^ f.bits).count_ones();
            if e < best.0 {
                next = best.0;
                best = (e, j)
            } else {
                next = next.min(e)
            }
        }
        if (best.0 <= 39 && best.0 * 5 < next * 4) || (loose && best.0 <= 46 && best.0 < next) {
            let slot = &mut seen[best.1];
            if slot.is_none_or(|(cost, _)| cost > best.0) {
                *slot = Some((best.0, f.p))
            }
        }
    }
    seen.into_iter()
        .zip(old)
        .filter_map(|(v, c)| Some((v?.1, c.p)))
        .collect()
}
fn consensus(m: &[Pair]) -> Option<(Pose, usize)> {
    if m.len() < 7 {
        return None;
    }
    let mut seed = 12345u32;
    let mut pick = || {
        seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
        m[(seed >> 8) as usize % m.len()]
    };
    let inliers = |p: Pose| {
        m.iter()
            .copied()
            .filter(|&(a, b)| (transform(p, a) - b).norm_squared() < 9.)
            .collect::<Vec<_>>()
    };
    let mut best = Vec::new();
    for _ in 0..96 {
        if let Some(p) = crate::markers::fit(&[pick(), pick(), pick()]) {
            let hits = inliers(p);
            if hits.len() > best.len() {
                best = hits
            }
        }
    }
    let good = inliers(crate::markers::fit(&best)?);
    if good.len() < 7 || good.len() * 3 < m.len() {
        return None;
    }
    let c = good[0].0;
    if !good.iter().any(|(a, _)| {
        good.iter()
            .any(|(b, _)| (a - c).cross(&(b - c)).norm() > 900.)
    }) {
        return None;
    }
    Some((crate::markers::fit(&good)?, good.len()))
}

use crate::hybrid::StereoFlow;
struct Key {
    pose: Pose,
    features: Vec<Feature>,
    normalized: Vec<Feature>,
    cloud: Vec<V>,
    sketch: Option<scan_map::Sketch>,
    templates: Vec<StereoFlow>,
}
#[derive(Default, Clone)]
pub(super) struct Atlas {
    keys: VecDeque<Arc<Key>>,
    observations: usize,
    flows: usize,
    stereo: usize,
    recovered: usize,
    occupancy: std::sync::OnceLock<Arc<scan_map::Pyramid>>,
    proposals: usize,
    map_returns: usize,
    pub(super) heading: Option<nalgebra::UnitQuaternion<f32>>,
}
impl Atlas {
    pub(super) fn reset_heading(&mut self) {
        self.heading = None;
    }
}
impl Key {
    fn track(&self, images: &Rectified, b: f32, seed: Pose) -> Vec<Pair> {
        self.templates
            .iter()
            .filter_map(|p| p.follow(images, b, seed))
            .collect()
    }
}
impl Tracker {
    pub fn return_stats(&self) -> (usize, usize) {
        (self.atlas.proposals, self.atlas.map_returns)
    }
    pub fn visual_stats(&self) -> (usize, usize, usize, usize, usize) {
        let a = &self.atlas;
        (a.keys.len(), a.observations, a.flows, a.stereo, a.recovered)
    }
    // A short, uninterrupted gyro chain can veto a geometrically plausible
    // repeat of a different side of the object. It never supplies position.
    pub(super) fn heading_conflict(&self, pose: Pose) -> bool {
        let limit = if self.recovery.uses_map() {
            // Tolerate gradual integration error, not a sudden change of side.
            0.025 + 0.00012 * self.failures as f32
        } else {
            0.14
        };
        self.recovery.adaptive()
            && (1..=160).contains(&self.failures)
            && self
                .atlas
                .heading
                .is_some_and(|q| q.angle_to(&pose.rotation) > limit)
    }
    fn predict_heading(&mut self, spin: Option<[f32; 3]>) {
        let old = if self.failures == 0 {
            Some(self.last.rotation)
        } else {
            self.atlas.heading
        };
        self.atlas.heading = old
            .zip(spin)
            .map(|(r, v)| r * nalgebra::UnitQuaternion::from_scaled_axis(V::from(v)));
    }
    pub fn missing(&mut self, spin: Option<[f32; 3]>) {
        self.predict_heading(spin);
        self.update(&[]);
    }
    // Sparse geometry can propose a seed for the next fully supported view.
    // No weak frame enters the trajectory, keyframe bank, atlas or fusion.
    fn sparse_step(&self, points: &[V], spin: Option<[f32; 3]>) -> Option<(Fix, Pose)> {
        let gyro = V::from(spin?);
        if gyro.norm() > 0.05
            || self.failures >= 32
            || self.recent.is_empty()
            || points.len() < 2500
        {
            return None;
        }
        let (base, velocity) = match self.tentative {
            Some(v) => v,
            None if self.failures == 0 => (self.last, self.step?),
            _ => return None,
        };
        let reference = Reference::build(&self.recent, base, true);
        let seed = Pose::new(velocity.translation.vector * 0.85, gyro);
        let (delta, support, rms) = reference.align_prior(points, seed, true, true)?;
        let residual = delta.inverse() * seed;
        let pose = base * delta;
        let total = self.last.inverse() * pose;
        if rms > 0.85
            || residual.rotation.angle() > 0.012
            || residual.translation.vector.norm() > 4.
            || delta.translation.vector.norm() > 7.
            || total.translation.vector.norm() > 55.
            || total.rotation.angle() > 0.35
        {
            return None;
        }
        Some((Fix { pose, support, rms }, delta))
    }
    pub fn sparse_hint(&mut self, points: &[V], spin: Option<[f32; 3]>) {
        if self.recovery.enabled()
            && points.len() < 4000
            && let Some((f, d)) = self.sparse_step(points, spin)
        {
            self.predict_heading(spin);
            self.tentative = Some((f.pose, d));
            self.recent.clear();
            self.recent.extend_from_slice(points);
            self.failures += 1;
            self.lost += 1;
        } else {
            self.missing(spin);
        }
    }
    pub fn natural(
        &mut self,
        points: &[V],
        images: &Rectified,
        b: f32,
        spin: Option<[f32; 3]>,
    ) -> Option<Fix> {
        self.predict_heading(spin);
        let adaptive = self.recovery.adaptive();
        let changing = adaptive && self.light.observe(images);
        if self.tentative.is_some()
            && points.len() >= 4000
            && let Some((fix, step)) = self.sparse_step(points, spin)
        {
            self.reference = Some(Reference::build(points, fix.pose, true));
            self.recent.clear();
            self.recent.extend_from_slice(points);
            self.last = fix.pose;
            self.step = Some(step);
            self.tentative = None;
            self.accepted += 1;
            self.failures = 0;
            self.bridged += 1;
            return Some(fix);
        }
        let fix = self.markerless(points, None, spin);
        if points.len() < 4000 {
            return fix;
        }
        if let Some(ref measured) = fix {
            if changing || self.accepted % 12 != 1 {
                return fix;
            }
            let a = &mut self.atlas;
            let f = corners(&images.0, points, false);
            a.observations += f.len();
            if let Some(k) = a.keys.back() {
                let delta = k.pose.inverse() * measured.pose;
                let flow = pairs(&f, &k.features, Some(delta));
                a.flows += flow
                    .iter()
                    .filter(|&&(p, q)| (transform(delta, p) - q).norm() < 3.)
                    .count();
                a.stereo += k
                    .track(images, b, delta)
                    .iter()
                    .filter(|&&(p, q)| (transform(delta, p) - q).norm() < 2.)
                    .count();
                if delta.translation.vector.norm() < 10. && delta.rotation.angle() < 0.05 {
                    return fix;
                }
            }
            if f.len() >= 12 || self.recovery.uses_map() {
                if self.recovery.uses_map() {
                    a.occupancy.take();
                    scan_map::make_room(&mut a.keys);
                } else if a.keys.len() >= 32 {
                    a.keys.remove(1);
                }
                let templates = f
                    .iter()
                    .step_by(f.len().div_ceil(32).max(1))
                    .filter_map(|x| StereoFlow::new(x.p, images, b))
                    .collect();
                a.keys.push_back(Arc::new(Key {
                    pose: measured.pose,
                    features: f,
                    normalized: if adaptive {
                        corners(&images.0, points, true)
                    } else {
                        vec![]
                    },
                    cloud: points.to_vec(),
                    sketch: self
                        .recovery
                        .uses_map()
                        .then(|| scan_map::Sketch::build(points)),
                    templates,
                }));
            }
            return fix;
        }
        if self.atlas.keys.is_empty() {
            return None;
        }
        let f = corners(&images.0, points, false);
        let normalized = if adaptive {
            corners(&images.0, points, true)
        } else {
            vec![]
        };
        let a = &mut self.atlas;
        let mut proposals = Vec::new();
        let n = a.keys.len();
        let mut indices: Vec<_> = (0..n).collect();
        if let Some(heading) = a.heading {
            indices
                .sort_by_key(|&j| (a.keys[j].pose.rotation.angle_to(&heading) * 10000.) as usize);
        }
        // Retain the origin and cycle through the archive even under gyro drift.
        let mut choices = vec![0, n.saturating_sub(1)];
        let nearby = if adaptive && self.failures >= 8 && a.heading.is_some() {
            8
        } else {
            3
        };
        choices.extend(indices.iter().take(nearby).copied());
        if n > 0 {
            choices.extend((0..3).map(|i| (self.failures * 3 + i) % n))
        }
        choices.sort_unstable();
        choices.dedup();
        for j in choices.into_iter().filter(|&j| j < n) {
            let k = &a.keys[j];
            for (source, reference) in [(&f, &k.features), (&normalized, &k.normalized)] {
                if source.is_empty() || reference.is_empty() {
                    continue;
                }
                let m = pairs(source, reference, None);
                let Some((seed, count)) = consensus(&m).or_else(|| {
                    let r = k.pose.rotation.inverse() * a.heading?;
                    if r.angle() > 0.38 {
                        return None;
                    }
                    vote(source, reference, r)
                }) else {
                    continue;
                };
                proposals.push((j, seed, count));
                break;
            }
        }
        // The best descriptor score may be a repeated pattern. Retain distinct
        // anchors and try the next candidate if depth rejects the first one.
        a.proposals += proposals.len();
        let a = &self.atlas;
        proposals.sort_by_key(|&(_, _, count)| std::cmp::Reverse(count));
        let check = |(index, mut seed, _): (usize, Pose, usize)| -> Option<Fix> {
            let key = &a.keys[index];
            let flow = key.track(images, b, seed);
            if let Some((refined, _)) = consensus(&flow) {
                let diff = seed.inverse() * refined;
                if diff.translation.vector.norm() < 8. && diff.rotation.angle() < 0.03 {
                    seed = refined
                }
            }
            let reference = Reference::build(&key.cloud, key.pose, true);
            let (local, support, rms) = reference.fit(
                points,
                seed,
                points.len() < 16500,
                self.recovery.enabled(),
                adaptive,
            )?;
            let change = seed.inverse() * local;
            if change.translation.vector.norm() > 12.
                || change.rotation.angle() > 0.045
                || rms > 0.85
            {
                return None;
            }
            let (pose, _, _) = reference
                .validate(points, local, support, rms)
                .or_else(|| {
                    // Occlusion can hide most rays. Require independent distributed visual correspondences too.
                    let matches = pairs(&f, &key.features, Some(local));
                    let good: Vec<_> = matches
                        .iter()
                        .copied()
                        .filter(|&(p, q)| (transform(local, p) - q).norm() < 2.5)
                        .collect();
                    if good.len() < 12 || good.len() * 2 < matches.len() || rms > 0.65 {
                        return None;
                    }
                    consensus(&good)?;
                    Some((key.pose * local, support, rms))
                })?;
            if self.heading_conflict(pose) {
                return None;
            }
            if !self.restarting
                && self.failures == 1
                && let Some(v) = spin
            {
                let step = self.last.inverse() * pose;
                if (step.rotation.scaled_axis() - V::from(v)).norm() > 0.035
                    || step.translation.vector.norm() > 14.
                {
                    return None;
                }
            }
            Some(Fix { pose, support, rms })
        };
        let mut verified = proposals
            .iter()
            .copied()
            .take(if adaptive { 3 } else { 1 })
            .filter_map(check);
        let aligned = verified.next();
        let mapped = if self.recovery.uses_map() && aligned.is_none() {
            scan_map::recover(self, points, spin)
        } else {
            None
        };
        let from_map = aligned.is_none();
        let Fix { pose, support, rms } = aligned.or(mapped)?;
        // Ambiguous independent anchors must not move the map.
        if adaptive
            && verified.any(|other| {
                let d = pose.inverse() * other.pose;
                d.translation.vector.norm() > 8. || d.rotation.angle() > 0.035
            })
        {
            return None;
        }
        self.reference = Some(Reference::build(points, pose, true));
        self.step = None;
        self.recent.clear();
        self.last = pose;
        self.restarting = false;
        self.accepted += 1;
        self.failures = 0;
        self.lost -= 1;
        self.relocalizations += 1;
        self.atlas.recovered += 1;
        self.atlas.map_returns += usize::from(from_map);
        Some(Fix { pose, support, rms })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn rigid_consensus_rejects_collinear_and_outliers() {
        let p = Pose::new(V::new(31., 11., -24.), V::new(0.08, 0.1, 0.12));
        let mut m = Vec::new();
        for i in 0..42 {
            let a = V::new((i % 7) as f32 * 17., (i / 7) as f32 * 15., 300.);
            m.push((a, transform(p, a)));
        }
        assert!(consensus(&m[..7]).is_none());
        for (a, b) in &mut m[..15] {
            *b = *a * 2.
        }
        let (q, n) = consensus(&m).unwrap();
        assert_eq!(n, 27);
        assert!((q.inverse() * p).translation.vector.norm() < 0.01);
    }
    #[test]
    fn natural_corners_repeat_without_matching_blanks_or_duplicate_patterns() {
        let pts = super::super::markerless_tests::terrain();
        let mut image = vec![0.; W * H];
        let mut rng = 1u32;
        for j in 0..W * H / 16 {
            rng = rng.wrapping_mul(1664525).wrapping_add(1013904223);
            for k in 0..16 {
                image[(j / D * 4 + k / 4) * W + j % D * 4 + k % 4] = (rng >> 24) as f32;
            }
        }
        let f = features(&image, &pts);
        assert!(f.len() > 30);
        let shifted: Vec<_> = image.iter().map(|x| x * 0.75 + 10.).collect();
        let g = features(&shifted, &pts);
        assert!(pairs(&f, &g, None).len() > f.len() * 8 / 10);
        assert!(pairs(&f, &[&g[..], &g[..]].concat(), None).is_empty());
        assert!(features(&vec![10.; W * H], &pts).is_empty());
    }
    #[test]
    fn visual_return_requires_depth_and_skips_blank_frames() {
        let pts = super::super::markerless_tests::terrain();
        let mut image = vec![0.; W * H];
        let mut rng = 1234u32;
        for pixel in &mut image {
            rng = rng.wrapping_mul(1664525).wrapping_add(1013904223);
            *pixel = (rng >> 24) as f32;
        }
        let images = Rectified(image.clone(), image);
        let mut t = Tracker::default();
        let first = t.natural(&pts, &images, 40., None).unwrap();
        assert_eq!(t.atlas.keys.len(), 1);
        for _ in 0..25 {
            t.missing(Some([0.; 3]));
        }
        assert_eq!(t.accepted, 1);
        // An unrelated local reference and an identical image over a featureless plane
        // cannot register or consume an identity from the older archive.
        t.reference = Some(Reference::new(&[], Pose::identity()));
        t.origin = None;
        let plane: Vec<_> = pts.iter().map(|p| p * (310. / p.z)).collect();
        assert!(t.natural(&plane, &images, 40., None).is_none());
        let found = t.natural(&pts, &images, 40., None).unwrap();
        assert_eq!(t.atlas.recovered, 1);
        assert!(
            (found.pose.inverse() * first.pose)
                .translation
                .vector
                .norm()
                < 0.05
        );
        assert_eq!((t.accepted, t.lost), (2, 26));
    }

    #[test]
    fn a_broken_or_stale_gyro_chain_cannot_veto_return() {
        let mut t = Tracker {
            recovery: Recovery::Adaptive,
            ..Default::default()
        };
        t.missing(Some([0., 0.1, 0.]));
        t.missing(Some([0., 0.1, 0.]));
        assert!(t.heading_conflict(Pose::identity()));
        t.missing(None);
        assert!(!t.heading_conflict(Pose::identity()));
        t.atlas.heading = Some(nalgebra::UnitQuaternion::from_scaled_axis(V::new(
            0., 0.3, 0.,
        )));
        t.failures = 161;
        assert!(!t.heading_conflict(Pose::identity()));
    }
    #[test]
    fn adaptive_templates_reject_bad_depth_and_conflicting_locations() {
        let pts = super::super::markerless_tests::terrain();
        let mut rng = 3u32;
        let image: Vec<_> = (0..W * H)
            .map(|_| {
                rng = rng.wrapping_mul(1664525).wrapping_add(1013904223);
                (rng >> 24) as f32 * 0.72
            })
            .collect();
        let images = Rectified(image.clone(), image);
        let f = corners(&images.0, &pts, false);
        assert!(f.len() >= 12);
        let make = |cloud: Vec<V>, pose| {
            Arc::new(Key {
                pose,
                features: f.clone(),
                normalized: Vec::new(),
                sketch: None,
                cloud,
                templates: Vec::new(),
            })
        };
        let mut t = Tracker {
            recovery: Recovery::Adaptive,
            ..Default::default()
        };
        t.natural(&pts, &images, 40., None).unwrap();
        t.atlas.keys.clear();
        t.reference = Some(Reference::new(&[], Pose::identity()));
        t.origin = None;
        // Same visual votes, unrelated depths. The first candidate must fail.
        t.atlas.keys.push_back(make(
            pts.iter().map(|p| p * (400. / p.z)).collect(),
            Pose::identity(),
        ));
        assert!(t.natural(&pts, &images, 40., None).is_none());
        t.atlas.keys.push_back(make(pts.clone(), Pose::identity()));
        let mut conflict = t.clone();
        conflict
            .atlas
            .keys
            .push_back(make(pts.clone(), Pose::translation(40., 0., 0.)));
        assert!(conflict.natural(&pts, &images, 40., None).is_none());
        assert_eq!(conflict.accepted, 1);
        let good = t.natural(&pts, &images, 40., None).unwrap();
        assert!(good.pose.translation.vector.norm() < 0.05);
        assert_eq!(t.atlas.recovered, 1);
    }
    #[test]
    fn normalized_corners_survive_gain_offset_and_exposure_quarantine() {
        let pts = super::super::markerless_tests::terrain();
        let mut rng = 231u32;
        let mut image = vec![0.; W * H];
        for j in 0..W * H / 16 {
            rng = rng.wrapping_mul(1664525).wrapping_add(1013904223);
            for k in 0..16 {
                image[(j / D * 4 + k / 4) * W + j % D * 4 + k % 4] = (rng >> 24) as f32 / 4.;
            }
        }
        let brighter: Vec<_> = image.iter().map(|x| x * 3. + 15.).collect();
        let f = corners(&image, &pts, true);
        let g = corners(&brighter, &pts, true);
        assert!(f.len() > 30 && pairs(&f, &g, None).len() * 10 > 9 * f.len());
        assert!(corners(&vec![10.; W * H], &pts, true).is_empty());
        let images = Rectified(brighter.clone(), brighter);
        let mut t = Tracker {
            recovery: Recovery::Adaptive,
            ..Default::default()
        };
        t.exposure_change();
        assert!(t.natural(&pts, &images, 40., None).is_some());
        assert!(t.atlas.keys.is_empty());
        t.new_take();
        assert!(!t.light.observe(&images));
        let low = Rectified(image.clone(), image);
        assert!(t.light.observe(&low));
        assert!(t.light.observe(&low));
        assert!(!t.light.observe(&low));
    }
    #[test]
    fn binocular_flow_recovers_translation_and_rejects_occlusion() {
        let make = |shift: usize, occ: bool| {
            let mut frame = Rectified(vec![0.; W * H], vec![0.; W * H]);
            for (eye, im) in [&mut frame.0, &mut frame.1].into_iter().enumerate() {
                if occ && eye == 1 {
                    continue;
                }
                for k in 0..49 {
                    im[(310 + 2 * (k / 7)) * W + 378 + shift + 2 * (k % 7) - 80 * eye] =
                        ((k * 47) % 233) as f32
                }
            }
            frame
        };
        let t = StereoFlow::new(V::new(0., 0., 330.), &make(0, false), 40.).unwrap();
        let (p, q) = t.follow(&make(6, false), 40., Pose::identity()).unwrap();
        assert!((p - q - V::new(3., 0., 0.)).norm() < 0.1);
        assert!(t.follow(&make(6, true), 40., Pose::identity()).is_none());
    }
}
