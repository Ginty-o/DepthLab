//! Weak Room stereo. Compare each stereo pair in its own projector frame.
//! Only static pairs can share intensities. While moving, warp metric matches
//! into the current eye and require new independent left/right evidence.
use crate::{F, H, Model, Point, W, gpu::Rectified, tracking::Pose};
use nalgebra::Vector3;
type V = Vector3<f32>;
mod wide;
pub use wide::stationary_wall;
const STEP: usize = 12;
const NX: usize = W.div_ceil(STEP);
const NY: usize = H.div_ceil(STEP);

#[derive(Default)]
pub struct Temporal {
    last: Option<(u32, Pose, Vec<V>)>,
    stack: Vec<Rectified>,
    start: Option<Pose>,
    pub stationary: usize,
    pub measured: usize,
    pub confirmed: usize,
}
fn project(p: V) -> Option<(usize, usize)> {
    if !(600.0..=3600.).contains(&p.z) {
        return None;
    }
    let x = p.x * 660. / p.z + 384.;
    let y = p.y * 660. / p.z + 316.;
    if !(0.0..W as f32).contains(&x) || !(0.0..H as f32).contains(&y) {
        return None;
    }
    Some((x as usize / STEP, y as usize / STEP))
}
fn history(prev: &[V], delta: Pose) -> Vec<f32> {
    let mut z = vec![0f32; NX * NY];
    for p in prev {
        let q = delta * *p + delta.translation.vector;
        if let Some((x, y)) = project(q) {
            let old = &mut z[y * NX + x];
            if *old == 0. || q.z < *old {
                *old = q.z;
            }
        }
    }
    z
}
// Zero-mean local contrast. Invalidate a whole patch when it crosses a crop.
fn filtered(src: &[f32]) -> Vec<f32> {
    let mut dst = vec![f32::NAN; src.len()];
    for i in W * 3 + 3..src.len() - W * 3 - 3 {
        let n = [src[i - 3], src[i + 3], src[i - 3 * W], src[i + 3 * W]];
        if src[i] >= 0. && n.iter().all(|x| *x >= 0.) {
            dst[i] = src[i] - n.iter().sum::<f32>() * 0.25;
        }
    }
    dst
}
fn patch(a: &[f32], i: usize) -> ([f32; 64], f32) {
    let mut out = [0.; 64];
    let mut energy = 0.;
    for (row, part) in out.chunks_exact_mut(8).enumerate() {
        let offset = i - 10 * W - 10 + row * 3 * W;
        let strip = &a[offset..offset + 22];
        for j in 0..8 {
            part[j] = strip[j * 3];
            energy += part[j] * part[j];
        }
    }
    (out, energy)
}
fn stereo(a: &[f32], b: &[f32], i: usize) -> Option<(f32, f32)> {
    let (left, e) = patch(a, i);
    if !e.is_finite() || e < 48. {
        return None;
    }
    let mut scores = [-1f32; 92];
    let mut peak = 0;
    for d in 16..=90 {
        let (right, energy) = patch(b, i - d);
        if !energy.is_finite() || energy < 48. {
            continue;
        }
        let mut sums = [0.; 8];
        for k in 0..64 {
            sums[k % 8] += left[k] * right[k];
        }
        scores[d] = sums.iter().sum::<f32>() / (e * energy).sqrt();
        if scores[d] > scores[peak] {
            peak = d
        }
    }
    let score = scores[peak];
    if score < 0.52
        || !(17..=89).contains(&peak)
        || scores
            .iter()
            .enumerate()
            .any(|(i, s)| i.abs_diff(peak) > 2 && *s > score - 0.09)
    {
        return None;
    }
    // A right patch that prefers a different nearby foreground is occluded.
    let (right, energy) = patch(b, i - peak);
    for delta in [-12isize, -6, -3, 3, 6, 12] {
        let (test, t) = patch(a, i.wrapping_add_signed(delta));
        let dot = right.iter().zip(test).map(|(a, b)| a * b).sum::<f32>();
        if dot >= (score - 0.04) * (energy * t).sqrt() {
            return None;
        }
    }
    let lo = scores[peak - 1];
    let hi = scores[peak + 1];
    if lo <= -1. || hi <= -1. || 2. * score - lo - hi < 0.12 {
        return None;
    }
    let d = peak as f32 + 0.5 * (hi - lo) / (2. * score - hi - lo);
    Some((d, score))
}
fn neighbors(z: &[f32], idx: usize, d: f32, fb: f32) -> (usize, bool) {
    let mut count = 0;
    let mut mask = 0;
    for i in 0..9 {
        let other = z[idx + (i / 3) * NX + i % 3 - NX - 1];
        if other > 0. && (fb / other - d).abs() < 0.63 {
            count += 1;
            mask |= 1 << i;
        }
    }
    // Reject line-like support along a single grid row, column or diagonal.
    (
        count,
        [0b000111000, 0b010010010, 0b100010001, 0b001010100]
            .iter()
            .all(|m| mask & !m != 0),
    )
}

#[cfg(test)]
mod tests;

impl Temporal {
    pub fn reset(&mut self) {
        self.last = None;
        self.stack.clear();
        self.start = None;
    }

    /// Input poses are confirmed, full-scale, rectified camera poses in mm.
    /// Output has no role in estimating the pose that produced it.
    pub fn update(&mut self, m: &Model, id: u32, pose: Pose, image: &Rectified) -> Vec<Point> {
        let mut prev = self.last.take();
        if prev
            .as_ref()
            .is_none_or(|(last, _, _)| id.wrapping_sub(*last) != 1)
        {
            self.stack.clear();
            self.start = None;
            prev = None;
        }
        if let Some(origin) = self.start {
            let delta = origin.inverse() * pose;
            if delta.translation.vector.norm() > 3.
                || delta.rotation.angle() > 0.002
                || !self.stack[0].stationary_with(image)
            {
                self.stack.clear();
                self.start = None;
            }
        }
        self.start.get_or_insert(pose);
        self.stack.push(image.clone());
        let mean = if self.stack.len() == 7 {
            let avg = Rectified::stationary_mean(&self.stack).ok();
            self.stack.clear();
            self.start = None;
            self.stationary += 1;
            avg
        } else {
            None
        };
        let source = mean.as_ref().unwrap_or(image);
        // Stagger the lattice so successive passes sample different pixels.
        let dx = (id as usize % 4) * 3;
        let dy = (id as usize / 4 % 4) * 3;
        let fb = (m.baseline * F) as f32;
        let left = filtered(&source.0);
        let right = filtered(&source.1);
        let mut obs = Vec::new();
        let mut z = vec![0.; NX * NY];
        for y in (24 + dy..H - 27).step_by(STEP) {
            for x in (108 + dx..W - 27).step_by(STEP) {
                let i = y * W + x;
                if let Some((d, c)) = stereo(&left, &right, i) {
                    let depth = fb / d;
                    if !(720.0..=3400.).contains(&depth) {
                        continue;
                    }
                    let slot = y / STEP * NX + x / STEP;
                    z[slot] = depth;
                    obs.push((slot, i, d, c));
                }
            }
        }
        self.measured += obs.len();
        let mut good = vec![];
        let mut result = vec![];
        let old = prev.and_then(|(_, p, q)| {
            let delta = pose.inverse() * p;
            (delta.rotation.angle() < 0.12 && delta.translation.vector.norm() < 110.)
                .then(|| history(&q, delta))
        });
        for (slot, i, d, c) in obs {
            let (n, area) = neighbors(&z, slot, d, fb);
            if n < 4 || !area {
                continue;
            }
            let p = V::new((i % W) as f32 - 384., (i / W) as f32 - 316., 660.)
                * (m.baseline as f32 / d);
            good.push(p);
            if old
                .as_ref()
                .is_some_and(|v| neighbors(v, slot, d, fb).0 >= 2)
            {
                result.push(m.point(i, d, c, source.0[i]));
            }
        }
        if let Some(avg) = mean {
            result.extend(stationary_wall(m, &avg));
        }
        self.confirmed += result.len();
        self.last = Some((id, pose, good));
        result
    }
}
