//! Align small, observed patches without changing the recording trajectory.
//! All coordinates here refer to calibrated depth pixels and millimeters.
use super::*;
use nalgebra::{SMatrix, SVector, UnitQuaternion};
type Row = SVector<f64, 6>;

impl Frame {
    fn ray(&self, x: usize, y: usize) -> V {
        let s = self.scale as f32;
        V::new(
            ((x as f32 + 0.5) / s - 384.25) / 660.,
            ((y as f32 + 0.5) / s - 316.25) / 660.,
            1.,
        )
    }
    fn project(&self, p: V) -> Option<(usize, usize, f32, f32)> {
        if p.z < 100. {
            return None;
        }
        let s = self.scale as f32;
        let u = (p.x * (660. / p.z) + 384.25) * s - 0.5;
        let v = (p.y * (660. / p.z) + 316.25) * s - 0.5;
        if !(0.0..(self.w - 1) as f32).contains(&u) || !(0.0..(self.h - 1) as f32).contains(&v) {
            return None;
        }
        Some((u as usize, v as usize, u.fract(), v.fract()))
    }
    // A bilinear sample must have four mutually compatible, real depths.
    #[inline]
    pub(super) fn sample(&self, i: usize, a: f32, b: f32) -> Option<f32> {
        let z = self.depth[i];
        let x = self.depth[i + 1];
        let y = self.depth[i + self.w];
        let d = self.depth[i + self.w + 1];
        if z == 0. || x.max(y).max(d).max(z) - x.min(y).min(d).min(z) > 0.60 {
            return None;
        }
        Some((z + (x - z) * a) * (1. - b) + (y + (d - y) * a) * b)
    }
    pub(super) fn subpixel(&self, u: f32, v: f32, i: usize) -> f32 {
        let (a, b) = (u - 0.5, v - 0.5);
        if a < 0. || b < 0. || a >= (self.w - 1) as f32 || b >= (self.h - 1) as f32 {
            return self.depth[i];
        }
        self.sample(a as usize + self.w * b as usize, a.fract(), b.fract())
            .unwrap_or(self.depth[i])
    }
    // Symmetric pairs fit the intercept of a local tangent plane. Never
    // extrapolate from a single side across a hole or foreground boundary.
    fn patch(&self, i: usize, z: f32) -> (f32, f32) {
        let mut weight = 2.;
        let mut shift = 0.;
        let mut variation = 0.;
        for d in [1, self.w, self.w - 1, self.w + 1] {
            let a = self.depth[i - d] - z;
            let b = self.depth[i + d] - z;
            if a.abs().max(b.abs()) > 0.55 {
                continue;
            }
            let e = 0.5 * (a + b);
            let w = 1. / (1. + (e / 0.19).powi(2));
            shift += w * e;
            weight += w;
            variation += w * e.abs();
        }
        (
            z + shift / weight,
            (0.70 + 0.05 * weight) / (1. + (variation / weight / 0.19).powi(2)),
        )
    }
}

fn nearby(index: usize, n: usize) -> impl Iterator<Item = usize> {
    [-3, -1, 1, 3]
        .into_iter()
        .filter_map(move |d| index.checked_add_signed(d).filter(|&j| j < n))
}
fn relative(f: &Frame, g: &Frame) -> (Matrix3<f32>, V) {
    let r = g.r * f.r.transpose();
    (r, g.v - r * f.v)
}
fn align(frames: &[Frame], index: usize) -> Option<(Matrix3<f32>, V)> {
    if index == 0 {
        return None;
    }
    let f = &frames[index];
    let mut h = SMatrix::<f64, 6, 6>::zeros();
    let mut rhs = Row::zeros();
    let mut test = Vec::new();
    let pivot = V::new(0., 0., 300.);
    let mut regions = 0u32;
    for j in nearby(index, frames.len()) {
        let g = &frames[j];
        let (r, t) = relative(f, g);
        let step = 11 * f.scale;
        for y in (step..f.h - step).step_by(step) {
            for x in (step..f.w - step).step_by(step) {
                let z = f.depth[x + y * f.w];
                if z == 0. {
                    continue;
                }
                let p = f.ray(x, y) * z;
                let q = r * p + t;
                let Some((u, v, a, b)) = g.project(q) else {
                    continue;
                };
                let k = u + v * g.w;
                let Some(d) = g.sample(k, a, b) else { continue };
                if (q.z - d).abs() > 1.2 || u < 2 || v < 2 || u + 2 >= g.w || v + 2 >= g.h {
                    continue;
                }
                let ids = [k - 2, k + 2, k - 2 * g.w, k + 2 * g.w];
                if ids.iter().any(|&m| (g.depth[m] - d).abs() > 1.6) {
                    continue;
                }
                let along =
                    (g.ray(u + 2, v) * g.depth[ids[1]]) - (g.ray(u - 2, v) * g.depth[ids[0]]);
                let down =
                    (g.ray(u, v + 2) * g.depth[ids[3]]) - (g.ray(u, v - 2) * g.depth[ids[2]]);
                let Some(n) = along.cross(&down).try_normalize(1e-5) else {
                    continue;
                };
                if n.z < 0.65 {
                    continue;
                }
                let err = f64::from(n.dot(&q) * (d / q.z - 1.));
                let normal = r.transpose() * n;
                let rot = (p - pivot).cross(&normal) / 100.;
                let row = Row::new(
                    normal.x.into(),
                    normal.y.into(),
                    normal.z.into(),
                    rot.x.into(),
                    rot.y.into(),
                    rot.z.into(),
                );
                if (x / step + 3 * y / step).is_multiple_of(5) {
                    test.push((row, err));
                    continue;
                }
                regions |= 1 << ((x * 4 / f.w) + (y * 4 / f.h) * 4);
                let w = 1. / (1. + (err / 0.28).powi(2));
                h += row * row.transpose() * w;
                rhs += row * (err * w);
            }
        }
    }
    if test.len() < 60 || regions.count_ones() < 4 {
        return None;
    }
    // Regularize unobserved directions. Corrections are against immutable
    // neighboring views, never accumulated along the trajectory.
    let penalty = h.trace() * 0.027;
    let delta = (h + SMatrix::identity() * penalty).cholesky()?.solve(&rhs) * 0.6;
    if !delta.iter().all(|v| v.is_finite()) || delta.norm() > 0.32 {
        return None;
    }
    let mut before = 0.;
    let mut after = 0.;
    for (row, e) in test {
        before += e.abs().min(0.75);
        after += (e - row.dot(&delta)).abs().min(0.75);
    }
    if after >= before * 0.993 {
        return None;
    }
    let rot = UnitQuaternion::from_scaled_axis(
        delta.fixed_rows::<3>(3).into_owned().cast::<f32>() / 100.,
    )
    .to_rotation_matrix()
    .into_inner();
    let shift = pivot - rot * pivot + delta.fixed_rows::<3>(0).into_owned().cast::<f32>();
    Some((rot.transpose() * f.r, rot.transpose() * (f.v - shift)))
}

fn refine(frames: &[Frame], index: usize) -> (Vec<f32>, Vec<u8>) {
    let f = &frames[index];
    let others = nearby(index, frames.len())
        .map(|j| {
            let g = &frames[j];
            let (r, t) = relative(f, g);
            (g, r, t)
        })
        .collect::<Vec<_>>();
    let mut out = vec![0.; f.depth.len()];
    let mut evidence = vec![0; out.len()];
    for y in 1..f.h - 1 {
        for x in 1..f.w - 1 {
            let i = y * f.w + x;
            let original = f.depth[i];
            if original == 0. {
                continue;
            }
            let (z, w) = f.patch(i, original);
            let ray = f.ray(x, y);
            let mut shift = 0.;
            let mut support = 0.;
            let mut rivals = [0usize; 2];
            let mut variance = 0.;
            for (g, r, t) in &others {
                let dir = r * ray;
                if dir.z < 0.65 {
                    continue;
                }
                let q = dir * z + t;
                let Some((u, v, a, b)) = g.project(q) else {
                    continue;
                };
                let Some(d) = g.sample(u + g.w * v, a, b) else {
                    continue;
                };
                let e = (d - q.z) / dir.z;
                if e.abs() > 0.65 {
                    // Ignore unrelated foreground occlusions. Only repeated,
                    // nearby contradictions can veto an isolated measurement.
                    if e.abs() < 2.4 {
                        rivals[usize::from(e > 0.)] += 1;
                    }
                    continue;
                }
                let wt = 1. / (1. + (e / 0.30).powi(2));
                support += wt;
                shift += wt * e;
                variance += wt * e * e;
            }
            if support < 0.25 && rivals.into_iter().max().unwrap() >= 3 {
                continue;
            }
            // A missing neighbor at a silhouette cannot contradict this return.
            // The final vote already needs three views. Penalize actual rivals
            // and disagreement without charging occlusion twice.
            let disputed = (rivals[0] + rivals[1]) as f32;
            let confidence = (0.94 + 0.06 * (support / 2.).min(1.))
                / (1. + (variance / 0.21 + disputed * 0.48) / (1. + support));
            out[i] = z + (shift / (2. + support)).clamp(-0.18, 0.18);
            evidence[i] = (255. * (0.65 + 0.35 * w) * confidence * f.light(x, y))
                .round()
                .clamp(1., 255.) as u8;
        }
    }
    (out, evidence)
}

pub(super) fn prepare(frames: &mut [Frame], check: &mut impl FnMut() -> Result<()>) -> Result<()> {
    let mut corrections = vec![];
    for i in 0..frames.len() {
        check()?;
        corrections.push(align(frames, i));
    }
    let count = corrections.iter().flatten().count();
    let _ = writeln!(
        std::io::stdout().lock(),
        "Patch updates {count}/{} views",
        frames.len()
    );
    for (c, f) in corrections.into_iter().zip(frames.iter_mut()) {
        if let Some((r, v)) = c {
            f.r = r;
            f.v = v;
        }
    }
    let workers = std::thread::available_parallelism().map_or(4, |n| n.get().clamp(1, 12));
    // Retain just three original predecessors across batches. A frame may
    // never vote for a neighbor using a value that neighbor helped refine.
    let mut queue = std::collections::VecDeque::new();
    for first in (0..frames.len()).step_by(workers) {
        check()?;
        let end = (first + workers).min(frames.len());
        let view = &*frames;
        std::thread::scope(|scope| -> Result<()> {
            let tasks = (first..end)
                .map(|i| scope.spawn(move || refine(view, i)))
                .collect::<Vec<_>>();
            for (i, t) in tasks.into_iter().enumerate() {
                queue.push_back((first + i, t.join().map_err(|_| "surface worker failed")?));
            }
            Ok(())
        })?;
        while queue.len() > 3 || end == frames.len() && !queue.is_empty() {
            let (i, (d, c)) = queue.pop_front().unwrap();
            frames[i].depth = d;
            frames[i].confidence = c;
            frames[i].luma.clear();
            frames[i].luma.shrink_to_fit();
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    fn plane(w: usize, h: usize, z: f32) -> Frame {
        Frame {
            r: Matrix3::identity(),
            v: V::zeros(),
            depth: vec![z; w * h],
            luma: vec![],
            confidence: vec![],
            scale: 1,
            w,
            h,
        }
    }
    #[test]
    fn subpixel_rejects_holes_and_nearby_steps() {
        let mut f = plane(6, 6, 300.);
        f.depth[15] = 300.2;
        assert!((f.sample(14, 0.5, 0.5).unwrap() - 300.05).abs() < 0.0001);
        for wrong in [0., 299., 305.] {
            f.depth[15] = wrong;
            assert!(f.sample(14, 0.5, 0.5).is_none());
            assert_eq!(f.patch(14, 300.).0, 300.);
        }
    }
    #[test]
    fn repeated_rivals_suppress_but_never_inpaint() {
        let mut v: Vec<_> = (0..7).map(|_| plane(32, 32, 300.)).collect();
        v[3].depth[512 + 16] = 301.2;
        v[3].depth[512 + 20] = 0.;
        v[3].depth[512 + 24] = 310.;
        let (d, c) = refine(&v, 3);
        assert_eq!((d[528], c[528]), (0., 0));
        assert_eq!((d[532], c[532]), (0., 0));
        assert_eq!(d[536], 310.);
        assert!(c[536] < c[523]);
        assert_eq!(d[523], 300.);
    }
    #[test]
    fn bounded_update_improves_depth_and_preserves_anchor() {
        let mut v: Vec<_> = (0..3).map(|_| plane(768, 632, 300.)).collect();
        assert!(align(&v, 1).is_none());
        v[1].v.z = 0.2;
        assert!(align(&v, 0).is_none());
        let (_, t) = align(&v, 1).unwrap();
        assert!(t.z > 0. && t.z < 0.18);
        v[1].v.z = 1.1;
        assert!(align(&v, 1).is_none());
    }
}
