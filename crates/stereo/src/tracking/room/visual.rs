//! Short-baseline visual-inertial motion in metric rectified camera coordinates.
//! Track patches of the color image, not the pattern projected by the scanner.
//! The IMU rotates the search window. Stereo gives scale and an independent
//! check of the solution. No integration of accelerometer position.
use super::{Model, Pose, V};
use nalgebra::{UnitQuaternion, Vector2};

const W: usize = 480;
const H: usize = 300;
type Pixel = Vector2<f32>;

fn project(m: &Model, p: V) -> Option<Pixel> {
    let (lens, r, t) = &m.texture;
    let c = r * (m.axes * p.cast::<f64>()) + t;
    if c.z <= 1. {
        return None;
    }
    let [x, y] = crate::distort(*lens, c.x / c.z, c.y / c.z);
    let u = Pixel::new(x as f32, y as f32) * 0.25 - Pixel::repeat(0.375);
    (u.x >= 5. && u.y >= 5. && u.x < (W - 5) as f32 && u.y < (H - 5) as f32).then_some(u)
}
fn index(p: Pixel) -> usize {
    p.y.round() as usize * W + p.x.round() as usize
}

struct Corner {
    p: V,
    uv: Pixel,
}
pub(super) struct Frame {
    y: Vec<i16>,
    corners: Vec<Corner>,
    depth: Vec<f32>,
}
impl Frame {
    pub fn new(m: &Model, y: &[u8], cloud: &[V]) -> Option<Self> {
        if y.len() != 16 * W * H || cloud.len() < 200 {
            return None;
        }
        let mut image = vec![0i16; W * H];
        for (src, out) in y.chunks_exact(W * 16).zip(image.chunks_exact_mut(W)) {
            for (x, z) in out.iter_mut().enumerate() {
                let i = 4 * x;
                *z = (0..4)
                    .map(|j| {
                        let k = i + j * W * 4;
                        src[k] as i16 + src[k + 1] as i16 + src[k + 2] as i16 + src[k + 3] as i16
                    })
                    .sum::<i16>()
                    / 4;
            }
        }
        // Uniform coverage. Every candidate is tied to an actual stereo ray.
        let spacing = if cloud.len() < 4500 {
            8
        } else if cloud.len() < 12000 {
            12
        } else {
            24
        };
        let mut cells: [(f32, Option<Corner>); 60 * 38] = std::array::from_fn(|_| (0., None));
        let mut depth = vec![0f32; crate::W * crate::H / 2];
        for &p in cloud {
            if !(320.0..=3400.0).contains(&p.z) {
                continue;
            }
            if let Some(i) = super::super::project(p) {
                if depth[i] != 0. && depth[i] <= p.z {
                    continue;
                }
                depth[i] = p.z;
            }
            let Some(uv) = project(m, p) else { continue };
            let i = index(uv);
            let cell = &mut cells[(i / W / spacing) * (W / spacing) + i % W / spacing];
            let (mut a, mut b, mut c) = (0., 0., 0.);
            for j in [i - 1, i + 1, i, i - W, i + W] {
                let dx = (image[j + 1] - image[j - 1]) as f32;
                let dy = (image[j + W] - image[j - W]) as f32;
                a += dx * dx;
                b += dy * dy;
                c += dx * dy;
            }
            let score = (a * b - c * c) / (a + b + 1.);
            if score > cell.0.max(if spacing == 8 { 16. } else { 50. }) {
                *cell = (score, Some(Corner { p, uv }));
            }
        }
        Some(Self {
            y: image,
            depth,
            corners: cells.into_iter().filter_map(|(_, c)| c).collect(),
        })
    }
}
// Sparse-depth fallback. Rotation comes exclusively from the gyro. Obtain
// angular motion over the whole RGB field, independently of stereo holes.
// A depth proxy is used for a short search only. A candidate must also
// agree with measured rays in another subset before it can enter the map.
fn ray(m: &Model, uv: Pixel, z: f32) -> Option<V> {
    let (lens, r, t) = &m.texture;
    let [fx, fy, cx, cy, ..] = *lens;
    let xy = (uv.cast::<f64>() + nalgebra::Vector2::repeat(0.375)) * 4.;
    let mut x = (xy.x - cx) / fx;
    let mut y = (xy.y - cy) / fy;
    for _ in 0..5 {
        let [a, b] = crate::distort(*lens, x, y);
        x += (xy.x - a) / fx;
        y += (xy.y - b) / fy;
    }
    let a = m.axes.transpose() * r.transpose();
    let d = a * nalgebra::Vector3::new(x, y, 1.);
    let o = -(a * t);
    let p = (o + d * ((f64::from(z) - o.z) / d.z)).cast::<f32>();
    ((project(m, p)? - uv).norm() < 0.1).then_some(p)
}

impl Frame {
    pub fn wide(
        &self,
        m: &Model,
        now: &Frame,
        spin: UnitQuaternion<f32>,
        velocity: V,
        cloud: &[V],
    ) -> Option<Motion> {
        if spin.angle() > 0.10 || cloud.len() < 200 {
            return None;
        }
        let mut depths: Vec<f32> = cloud.iter().map(|p| p.z).collect();
        let z = median(&mut depths);
        if !(320.0..=3400.).contains(&z) {
            return None;
        }
        let mut matches = Vec::new();
        let seed = Pose::from_parts(velocity.into(), spin);
        let inv = seed.inverse();
        for y in (16..H - 30).step_by(24) {
            for x in (16..W - 30).step_by(24) {
                let mut score = 60f32;
                let mut key = None;
                for j in y..y + 20 {
                    for k in x..x + 20 {
                        let i = j * W + k;
                        let dx = (self.y[i + 1] - self.y[i - 1]) as f32;
                        let dy = (self.y[i + W] - self.y[i - W]) as f32;
                        let gx = (self.y[i + W + 1] - self.y[i + W - 1]) as f32;
                        let gy = (self.y[i + W * 2] - self.y[i]) as f32;
                        let s = (dx * gy - dy * gx).abs();
                        if s > score {
                            score = s;
                            key = Some(Pixel::new(k as f32, j as f32));
                        }
                    }
                }
                let Some(uv) = key else { continue };
                let Some(proxy) = ray(m, uv, z) else { continue };
                let p = neighbor(self, proxy, true)
                    .and_then(|d| ray(m, uv, d))
                    .unwrap_or(proxy);
                let predicted = inv.rotation * p;
                let Some(center) = project(m, predicted + inv.translation.vector) else {
                    continue;
                };
                let Some(target) = flow(self, now, uv, center) else {
                    continue;
                };
                let Some(back) = flow(now, self, target, uv) else {
                    continue;
                };
                if (back - uv).norm() < 1.1 {
                    matches.push(Match { predicted, target })
                }
            }
        }
        if matches.len() < 15 {
            return None;
        }
        estimate(m, self, cloud, &matches, seed)
            .and_then(|v| self.check(m, now, cloud, v, false))
            .or_else(|| self.check(m, now, cloud, bearings(m, &matches, seed)?, true))
    }
    fn check(
        &self,
        m: &Model,
        now: &Frame,
        cloud: &[V],
        mut motion: Motion,
        distributed: bool,
    ) -> Option<Motion> {
        if motion.links < 12 || motion.delta.translation.vector.norm() > 55. {
            return None;
        }
        let mut errors = Vec::new();
        let mut seen = 0;
        let mut tiles = 0u32;
        for q in cloud.iter().skip(1).step_by(2) {
            let p = motion.delta * *q + motion.delta.translation.vector;
            let Some(d) = neighbor(self, p, true) else {
                continue;
            };
            seen += 1;
            if (p.z - d).abs() < (p.z * 0.028).clamp(20., 82.) {
                let i = super::super::project(p)?;
                tiles |= 1 << (i % crate::W * 6 / crate::W + 6 * (i / crate::W * 2 * 5 / crate::H));
                errors.push(p.z - d);
            }
        }
        let n = errors.len();
        let strong = motion.links >= 35 && motion.delta.translation.vector.norm() < 32.;
        // A well-spread bearing fit independently constrains the motion even
        // when stereo sees one patch. In that case require high agreement
        // there. Mixed surfaces require a majority across several tiles.
        let bias = if n > 0 {
            median(&mut errors).abs()
        } else {
            f32::INFINITY
        };
        let alt = distributed
            && motion.links >= 40
            && n >= 100
            && bias < 10.
            && motion.delta.translation.vector.norm() < 22.
            && (n * 10 >= seen * 8 || (tiles.count_ones() >= 4 && n * 2 > seen));
        if (!alt
            && (n < if strong { 12 } else { 26 }
                || n * 10 < seen * 7
                || tiles.count_ones() < 2
                || bias > 16.))
            || !self.consistent_edges(m, now, cloud, motion.delta)
        {
            return None;
        }
        motion.support = n;
        motion.rms = (errors.iter().map(|e| e * e).sum::<f32>() / n as f32).sqrt();
        Some(motion)
    }
    // Test the normal of a continuous RGB edge, never the position along it.
    // e.g. a skirting board can veto vertical slip but cannot fix sideways motion.
    fn consistent_edges(&self, m: &Model, now: &Frame, cloud: &[V], delta: Pose) -> bool {
        let (mut seen, mut hits) = (0usize, 0usize);
        let mut tiles = 0u32;
        for &p in cloud.iter().step_by((cloud.len() / 650).max(1)) {
            let Some(a) = project(m, p) else { continue };
            let Some(b) = project(m, delta * p + delta.translation.vector) else {
                continue;
            };
            let i = index(a);
            let j = index(b);
            for (n, t) in [(1, W), (W, 1)] {
                let Some(g) = edge(&now.y, i, n, t) else {
                    continue;
                };
                seen += 1;
                tiles |= 1 << (a.x as usize / 80 + 6 * (a.y as usize / 60));
                if [j - 2 * n, j - n, j, j + n, j + 2 * n]
                    .into_iter()
                    .any(|k| edge(&self.y, k, n, t).is_some_and(|v| v.signum() == g.signum()))
                {
                    hits += 1;
                }
            }
        }
        seen < 12 || tiles.count_ones() < 4 || hits * 4 >= seen
    }
}
fn edge(y: &[i16], i: usize, n: usize, t: usize) -> Option<i16> {
    let v = y[i + n] - y[i - n];
    (v.abs() >= 45
        && [i - t * 3, i + t * 3]
            .into_iter()
            .all(|k| (y[k + n] - y[k - n]) * v.signum() >= 24))
    .then_some(v)
}
#[test]
fn line_checks_need_continuity_and_polarity() {
    let mut y = vec![0; W * H];
    for j in 24..35 {
        y[j * W + 44..j * W + 52].fill(90);
    }
    let i = 29 * W + 43;
    assert_eq!(edge(&y, i, 1, W), Some(90));
    assert_eq!(edge(&y, i + 8, 1, W), Some(-90));
    assert_eq!(edge(&y, i, W, 1), None);
    y[i + 1 + 3 * W] = 0;
    assert_eq!(edge(&y, i, 1, W), None);
}

// Solve the three metric translation components with fixed IMU rotation.
// The depth at holes is approximate, so use robust reprojection residuals,
// require 2-D spread and defer publication to the disjoint stereo check.
fn bearings(m: &Model, matches: &[Match], seed: Pose) -> Option<Motion> {
    if matches.len() < 20 {
        return None;
    }
    let inv = seed.inverse();
    let mut t = inv.translation.vector;
    for _ in 0..4 {
        let mut info = nalgebra::Matrix3::zeros();
        let mut b = V::zeros();
        for q in matches {
            let p = q.predicted + t;
            let Some(uv) = project(m, p) else { continue };
            let Some(x) = project(m, p + V::x()) else {
                continue;
            };
            let Some(y) = project(m, p + V::y()) else {
                continue;
            };
            let Some(z) = project(m, p + V::z()) else {
                continue;
            };
            let j = nalgebra::Matrix2x3::from_columns(&[x - uv, y - uv, z - uv]);
            let v = q.target - uv;
            let w = 1. / (1. + v.norm_squared());
            info += j.transpose() * j * w;
            b += j.transpose() * v * w;
        }
        let eig = info.symmetric_eigen().eigenvalues;
        if eig.min() < 0.012 * eig.max() {
            return None;
        }
        t += info.try_inverse()? * b;
    }
    let mut bins = 0u32;
    let mut links = 0;
    for q in matches {
        if let Some(uv) = project(m, q.predicted + t)
            && (uv - q.target).norm() < 1.35
        {
            links += 1;
            bins |= 1 << (uv.x as usize / 80 + 6 * (uv.y as usize / 60));
        }
    }
    if links < 16 || links * 10 < matches.len() * 7 || bins.count_ones() < 6 || t.norm() > 48. {
        return None;
    }
    Some(Motion {
        delta: Pose::from_parts(t.into(), inv.rotation).inverse(),
        links,
        support: 0,
        rms: 0.,
    })
}

// Mean-free patch residual with a competing-peak test. Refine the minimum
// in both axes to avoid accumulating whole-pixel roundoff on a slow walk.

fn cost(a: &[i16], b: &[i16], u: usize, v: usize) -> i32 {
    let (mut sum, mut sq) = (0i32, 0i32);
    for row in 0..7 {
        let offset = row * W;
        let i = u + offset - 3 * W - 3;
        let j = v + offset - 3 * W - 3;
        for k in 0..7 {
            let d = i32::from(a[i + k] - b[j + k]);
            sum += d;
            sq += d * d;
        }
    }
    sq - (i64::from(sum) * i64::from(sum) / 49) as i32
}
fn flow(old: &Frame, now: &Frame, uv: Pixel, center: Pixel) -> Option<Pixel> {
    const R: usize = 8;
    let base = index(center);
    let (x, y) = (base % W, base / W);
    if !(R + 4..W - R - 4).contains(&x) || !(R + 4..H - R - 4).contains(&y) {
        return None;
    }
    let u = index(uv);
    let mut errors = [0; 17 * 17];
    let mut best = (i32::MAX, 0);
    for (k, e) in errors.iter_mut().enumerate() {
        let j = base + (k / 17) * W + k % 17 - R * (W + 1);
        *e = cost(&old.y, &now.y, u, j);
        if *e < best.0 {
            best = (*e, k)
        }
    }
    let (err, k) = best;
    if k % 17 == 0 || k % 17 == 16 || k / 17 == 0 || k / 17 == 16 {
        return None;
    }
    let second = errors
        .iter()
        .enumerate()
        .filter(|(j, _)| (j % 17).abs_diff(k % 17) > 2 || (j / 17).abs_diff(k / 17) > 2)
        .map(|(_, e)| *e)
        .min()?;
    if err as f32 + 64. > second as f32 * 0.7 {
        return None;
    }
    let refine = |s: usize| {
        let l = errors[k - s] as f32 - err as f32;
        let r = errors[k + s] as f32 - err as f32;
        0.5 * (l - r) / (l + r + 1.)
    };
    let v = Pixel::new(
        (x + k % 17 - R) as f32 + refine(1),
        (y + k / 17 - R) as f32 + refine(17),
    );
    Some(v + uv - uv.map(f32::round))
}
struct Match {
    predicted: V,
    target: Pixel,
}
pub(super) struct Motion {
    pub delta: Pose,
    pub links: usize,
    pub rms: f32,
    pub support: usize,
}
fn median(v: &mut [f32]) -> f32 {
    let k = v.len() / 2;
    *v.select_nth_unstable_by(k, f32::total_cmp).1
}
pub(super) fn depth_at(now: &Frame, p: V) -> Option<f32> {
    let i = super::super::project(p)?;
    let z = now.depth[i];
    if z > 0. {
        return Some(z);
    }
    if !(1..crate::W - 1).contains(&(i % crate::W)) {
        return None;
    }
    [i + 1, i - 1, i + crate::W, i.wrapping_sub(crate::W)]
        .into_iter()
        .filter_map(|k| now.depth.get(k))
        .copied()
        .find(|&d| d > 0.)
}
// Preserve two disjoint ray samples on sparse distant walls. A fixed
// 1-in-13 stride can discard nearly every ray with a usable predecessor.
fn neighbor(now: &Frame, p: V, sparse: bool) -> Option<f32> {
    if let Some(z) = depth_at(now, p) {
        return Some(z);
    }
    if !sparse {
        return None;
    }
    let i = super::super::project(p)?;
    if !(3..crate::W - 3).contains(&(i % crate::W)) {
        return None;
    }
    // Search a compact neighborhood. Ambiguous foreground/background votes are invalid.
    let mut sum = 0.;
    let mut count = 0;
    let mut lo = f32::MAX;
    let mut hi = 0f32;
    for off in [-1isize, 0, 1] {
        let k = i.wrapping_add_signed(off * crate::W as isize);
        if let Some(row) = now.depth.get(k - 3..=k + 3) {
            for &z in row {
                if z > 0. {
                    sum += z;
                    lo = lo.min(z);
                    hi = hi.max(z);
                    count += 1;
                }
            }
        }
    }
    (count >= 2 && hi - lo < lo * 0.04).then(|| sum / count as f32)
}
fn stride(cloud: &[V]) -> usize {
    if cloud.len() < 4200 {
        2
    } else if cloud.len() < 12000 {
        4
    } else {
        13
    }
}
fn estimate(m: &Model, old: &Frame, cloud: &[V], matched: &[Match], seed: Pose) -> Option<Motion> {
    if matched.len() < 8 {
        return None;
    }
    // Solve camera translation in the new camera. Heading is fixed to the
    // independently measured rotation. Back-project the depth change then
    // robustly vote on the two remaining components in physical units.
    let inv = seed.inverse();
    let mut shift = inv.translation.vector;
    let mut votes = [Vec::new(), Vec::new(), Vec::new()];
    for _ in 0..3 {
        for v in &mut votes {
            v.clear()
        }
        // Estimate axial motion from hundreds of corresponding depth rays,
        // not the handful of RGB corners (often on occlusion boundaries).
        // Residuals are in the previous camera. Change sign when inverting.
        for &q in cloud.iter().step_by(stride(cloud)) {
            let p = seed.rotation * (q - shift);
            let Some(z) = neighbor(old, p, cloud.len() < 4500) else {
                continue;
            };
            let dz = p.z - z;
            if dz.abs() < 100. {
                votes[2].push(dz);
            }
        }
        if votes[2].len()
            < if cloud.len() < 2500 {
                24
            } else if cloud.len() < 4200 {
                48
            } else {
                90
            }
        {
            return None;
        }
        shift.z += median(&mut votes[2]);
        for f in matched {
            let p = f.predicted + shift;
            let Some(uv) = project(m, p) else { continue };
            let Some(x) = project(m, p + V::x()) else {
                continue;
            };
            let Some(y) = project(m, p + V::y()) else {
                continue;
            };
            let Some(j) = nalgebra::Matrix2::from_columns(&[x - uv, y - uv]).try_inverse() else {
                continue;
            };
            let v = j * (f.target - uv);
            votes[0].push(v.x);
            votes[1].push(v.y);
        }
        if votes[0].len() < 8 {
            return None;
        }
        shift.x += median(&mut votes[0]);
        shift.y += median(&mut votes[1]);
    }
    if shift.norm() > 110. || !shift.iter().all(|v| v.is_finite()) {
        return None;
    }
    let mut cells = 0u32;
    let mut links = 0;
    for f in matched {
        let p = f.predicted + shift;
        if let Some(uv) = project(m, p)
            && (uv - f.target).norm() < 1.45
        {
            links += 1;
            cells |= 1 << (uv.x as usize / 80 + 6 * (uv.y as usize / 60));
        }
    }
    if links < 8
        || links * 5 < matched.len() * 3
        || cells.count_ones()
            < if links >= 14 && cloud.len() < 3000 {
                3
            } else {
                4
            }
    {
        return None;
    }
    let delta = Pose::from_parts(shift.into(), inv.rotation).inverse();
    Some(Motion {
        delta,
        links,
        rms: 0.,
        support: 0,
    })
}
impl Frame {
    pub fn track(
        &self,
        m: &Model,
        now: &Frame,
        spin: UnitQuaternion<f32>,
        velocity: V,
        cloud: &[V],
    ) -> Option<Motion> {
        if self.corners.len() < 8 || spin.angle() > 0.24 {
            return None;
        }
        let seed = Pose::from_parts(velocity.into(), spin);
        let inv = seed.inverse();
        let matches: Vec<_> = self
            .corners
            .iter()
            .filter_map(|c| {
                let predicted = inv.rotation * c.p;
                let center = project(m, predicted + inv.translation.vector)?;
                let target = flow(self, now, c.uv, center)?;
                Some(Match { predicted, target })
            })
            .collect();
        let mut motion = estimate(m, self, cloud, &matches, seed)?;
        // Check overlap on an independent spread of stereo rays, including
        // textureless areas. A moving screen or reflection cannot set scale.
        // Stereo error grows quadratically with range. At longer ranges
        // a fixed millimetre band can veto a frame with almost unanimous
        // color flow. Allow up to 0.70 px of pairwise disparity scatter
        // only on a strong visual consensus, still checking signed bias.
        let strong = motion.links >= 16 && motion.links * 5 >= matches.len() * 4;
        let mut signed = Vec::new();
        let (mut known, mut hits, mut sum, mut bins) = (0, 0, 0., 0u16);
        for &q in cloud.iter().skip(3).step_by(stride(cloud)) {
            let p = motion.delta * q + motion.delta.translation.vector;
            let Some(z) = neighbor(self, p, cloud.len() < 4500) else {
                continue;
            };
            known += 1;
            let d = p.z - z;
            let mut limit = (0.018 * p.z).clamp(14., 52.);
            if strong {
                let disparity = 0.70 * p.z * p.z / (crate::F * m.baseline) as f32;
                limit = limit.max(disparity.min(90.));
            }
            signed.push(d);
            if d.abs() < limit {
                hits += 1;
                sum += d * d;
                if let Some(i) = super::super::project(p) {
                    bins |=
                        1 << (i % crate::W * 4 / crate::W + 4 * (i / crate::W * 2 * 4 / crate::H));
                }
            }
        }
        if hits
            < if cloud.len() < 2500 {
                24
            } else if cloud.len() < 4200 {
                48
            } else {
                90
            }
            || hits * 100 < known * 60
            || bins.count_ones() < if strong && cloud.len() < 3000 { 2 } else { 4 }
            || median(&mut signed).abs() > 14.
        {
            return None;
        }
        motion.support = hits;
        motion.rms = (sum / hits as f32).sqrt();
        Some(motion)
    }
}

// Sample a repeatable color corner independently of the (moving) IR dot
// pattern. Keep the actual nearby measured ray for scale.
impl Frame {
    pub(super) fn features(&self, m: &Model, cloud: &[V]) -> Vec<super::places::Feature> {
        use super::places::Feature;
        let mut map = vec![None; W * H];
        for &p in cloud {
            if (320.0..=3400.).contains(&p.z)
                && let Some(uv) = project(m, p)
            {
                map[index(uv)] = Some(p);
            }
        }
        let mut cells = [(0f32, 0usize); 32 * 20];
        let y = &self.y;
        for j in 16..H - 16 {
            for i in 16..W - 16 {
                let k = j * W + i;
                if (y[k + 2] - y[k - 2]).abs() + (y[k + 2 * W] - y[k - 2 * W]).abs() < 14 {
                    continue;
                }
                let (mut a, mut b, mut c) = (0., 0., 0.);
                for l in [k - 1, k + 1, k, k - W, k + W] {
                    let dx = (y[l + 1] - y[l - 1]) as f32;
                    let dy = (y[l + W] - y[l - W]) as f32;
                    a += dx * dx;
                    b += dy * dy;
                    c += dx * dy;
                }
                let s = (a * b - c * c) / (a + b + 1.);
                let cell = &mut cells[j / 15 * 32 + i / 15];
                if s > cell.0.max(90.) {
                    *cell = (s, k);
                }
            }
        }
        let mut features = vec![];
        for (_, k) in cells.into_iter().filter(|(_, k)| *k != 0) {
            let mut points = vec![];
            for j in 0..5 {
                let row = k + j * W - 2 * W;
                points.extend(map[row - 2..=row + 2].iter().flatten().copied());
            }
            if points.len() < 3 {
                continue;
            }
            points.sort_unstable_by(|a, b| a.z.total_cmp(&b.z));
            let p = points[points.len() / 2];
            if points[points.len() * 3 / 4].z - points[points.len() / 4].z > p.z * 0.04 {
                continue;
            }
            let uv = Pixel::new((k % W) as f32, (k / W) as f32);
            let Some(base) = project(m, p) else { continue };
            let (Some(x), Some(v)) = (project(m, p + V::x()), project(m, p + V::y())) else {
                continue;
            };
            let Some(inv) = nalgebra::Matrix2::from_columns(&[x - base, v - base]).try_inverse()
            else {
                continue;
            };
            let offset = inv * (uv - base);
            // Normalize the descriptor footprint to metric scale across
            // visits from different distances. Clamp for very near geometry.
            let scale = (1850. / p.z).clamp(0.6, 1.85);
            let half = (15. * scale).ceil() as usize + 2;
            if !(half..W - half).contains(&(k % W)) || !(half..H - half).contains(&(k / W)) {
                continue;
            }
            let mut seed = 1619u32;
            let mut sample = || {
                seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                let [a, b, c, d] = seed.to_le_bytes();
                let axis = |a: u8, b: u8| {
                    (15. + (f32::from((a >> 4) + (b >> 4)) - 15.) * scale).round() as isize
                };
                let i = k.wrapping_add_signed(axis(a, b) - 15 + (axis(c, d) - 15) * W as isize);
                y[i - 1] + y[i + 1] + y[i - W] + y[i + W] + y[i] * 2
            };
            let mut bits = 0;
            for _ in 0..128 {
                bits = (bits << 1) | u128::from(sample() > sample());
            }
            features.push(Feature {
                p: p + V::new(offset.x, offset.y, 0.),
                bits,
                tile: k % W / 80 + (k / W / 60) * 6,
            });
        }
        features
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn image(shift: usize) -> Vec<u8> {
        let data: Vec<_> = (0..W * H)
            .scan(1u32, |s, _| {
                *s = s.wrapping_mul(1664525).wrapping_add(1013904223);
                Some((*s >> 25) as u8)
            })
            .collect();
        (0..W * H * 16)
            .map(|i| data[(i / (W * 16)) * W + ((i / 4 + shift) % W)])
            .collect()
    }
    fn wall(z: f32) -> Vec<V> {
        (0..crate::H / 2)
            .step_by(2)
            .flat_map(|y| {
                (0..crate::W).step_by(3).map(move |x| {
                    V::new((x as f32 - 384.) / 660., (y as f32 - 158.) / 330., 1.) * z
                })
            })
            .collect()
    }
    fn setup() -> Model {
        let mut m = Model::new(&depthlab_calibration::synthetic::reference()).unwrap();
        m.texture = (
            [1600., 1600., 960., 600., 0., 0., 0., 0., 0.],
            m.axes.transpose(),
            nalgebra::Vector3::zeros(),
        );
        m
    }
    #[test]
    fn wide_slide_checks_the_independent_depth_and_gyro() {
        let m = setup();
        let cloud = wall(1600.);
        let a = Frame::new(&m, &image(0), &cloud).unwrap();
        let b = Frame::new(&m, &image(3), &cloud).unwrap();
        let p = a
            .wide(&m, &b, UnitQuaternion::identity(), V::zeros(), &cloud)
            .unwrap();
        assert!((p.delta.translation.vector - V::new(12., 0., 0.)).norm() < 1.);
        assert!(
            a.wide(&m, &b, UnitQuaternion::identity(), V::zeros(), &wall(1900.))
                .is_none()
        );
        assert!(
            a.wide(
                &m,
                &b,
                UnitQuaternion::from_scaled_axis(V::x() * 0.2),
                V::zeros(),
                &cloud
            )
            .is_none()
        );
    }
    #[test]
    fn lateral_slide_on_textured_plane_and_wrong_depth() {
        let m = setup();
        let cloud = wall(1600.);
        assert!(!super::super::has_relief(&cloud));
        let a = Frame::new(&m, &image(0), &cloud).unwrap();
        let b = Frame::new(&m, &image(3), &cloud).unwrap();
        let step = a
            .track(&m, &b, UnitQuaternion::identity(), V::zeros(), &cloud)
            .unwrap();
        assert!((step.delta.translation.vector - V::new(12., 0., 0.)).norm() < 0.35);
        assert!(step.links >= 40 && step.support >= 90);
        let incompatible = wall(1900.);
        let different = Frame::new(&m, &image(3), &incompatible).unwrap();
        assert!(
            a.track(
                &m,
                &different,
                UnitQuaternion::identity(),
                V::zeros(),
                &incompatible
            )
            .is_none()
        );
        assert!(
            a.track(
                &m,
                &b,
                UnitQuaternion::from_scaled_axis(V::y() * 0.45),
                V::zeros(),
                &cloud
            )
            .is_none()
        );
    }
    #[test]
    fn projection_agrees_with_native_color_mapping() {
        let m = Model::new(&depthlab_calibration::synthetic::reference()).unwrap();
        let view = m.view(Pose::identity());
        for xyz in [[-250., -100., 1250.], [40., 300., 2700.], [325., 0., 1100.]] {
            let p = V::from(xyz);
            let raw = m.axes.cast::<f32>() * p;
            let [x, y, _] = m.texture_pixel(&view, raw.into()).unwrap();
            let expected = (Pixel::new(x, y) - Pixel::repeat(1.5)) / 4.;
            assert!((project(&m, p).unwrap() - expected).norm() < 0.001);
        }
    }
    #[test]
    fn blank_or_repeated_texture_is_not_a_position() {
        let m = setup();
        let cloud = wall(1600.);
        let y = image(0);
        assert!(Frame::new(&m, &y[..900], &cloud).is_none());
        for stride in [1, 4] {
            let tiled: Vec<u8> = (0..y.len())
                .map(|i| y[(i / 4) % stride + ((i / (16 * W)) % stride) * W])
                .collect();
            let f = Frame::new(&m, &tiled, &cloud).unwrap();
            assert!(
                f.wide(&m, &f, UnitQuaternion::identity(), V::zeros(), &cloud)
                    .is_none()
            );
            assert!(
                f.track(&m, &f, UnitQuaternion::identity(), V::zeros(), &cloud)
                    .is_none()
            );
        }
    }
}
