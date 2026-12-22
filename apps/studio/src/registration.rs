//! Rigid landmark fitting with optional trimmed closest-point refinement.
//! All coordinates are millimeters. Never fit scale, reflections or nonrigid warps.
use super::{geometry_tools::V, workbench::Geometry};
use nalgebra::{Matrix3, Vector3};
use std::collections::HashMap;
type R = Matrix3<f32>;
#[derive(Clone, Copy, Debug)]
pub struct Transform {
    pub r: R,
    pub t: V,
}
impl Transform {
    pub fn map(self, x: V) -> V {
        self.r * x + self.t
    }
}
fn rigid(pairs: &[(V, V)]) -> Result<Transform, String> {
    if pairs.len() < 3 {
        return Err("Choose at least three matching pairs".into());
    }
    let (mut a, mut b) = (Vector3::<f64>::zeros(), Vector3::<f64>::zeros());
    for (p, q) in pairs {
        a += p.cast();
        b += q.cast();
    }
    a /= pairs.len() as f64;
    b /= pairs.len() as f64;
    let mut h = Matrix3::<f64>::zeros();
    for (p, q) in pairs {
        h += (p.cast() - a) * (q.cast() - b).transpose();
    }
    let svd = h.svd(true, true);
    let s = svd.singular_values;
    if s[1] < 1e-5_f64.max(0.0001 * s[0]) {
        return Err("Spread the points across the surface, away from a straight line.".into());
    }
    let u = svd.u.unwrap().transpose();
    let mut v = svd.v_t.unwrap().transpose();
    if (v * u).determinant() < 0. {
        v.column_mut(2).neg_mut();
    }
    let r = v * u;
    Ok(Transform {
        r: r.cast(),
        t: (b - r * a).cast(),
    })
}
fn rms(pairs: &[(V, V)], x: Transform) -> f32 {
    (pairs
        .iter()
        .map(|&(a, b)| (x.map(a) - b).norm_squared())
        .sum::<f32>()
        / pairs.len().max(1) as f32)
        .sqrt()
}
type Grid = HashMap<[i32; 3], Vec<V>>;
fn cell(v: V) -> [i32; 3] {
    v.map(|x| (x / 2.).floor() as i32).into()
}
fn correspond(grid: &Grid, source: &[V], x: Transform) -> Vec<(V, V)> {
    let mut pairs = Vec::new();
    for &q in source {
        let a = x.map(q);
        let [i, j, k] = cell(a);
        let mut best = 4.;
        let mut hit = None;
        for u in i - 1..=i + 1 {
            for v in j - 1..=j + 1 {
                for w in k - 1..=k + 1 {
                    if let Some(bin) = grid.get(&[u, v, w]) {
                        for &p in bin {
                            let d = (p - a).norm_squared();
                            if d < best {
                                best = d;
                                hit = Some(p)
                            }
                        }
                    }
                }
            }
        }
        if let Some(p) = hit {
            pairs.push((q, p))
        }
    }
    pairs.sort_by(|&(a, b), &(c, d)| {
        (x.map(a) - b)
            .norm_squared()
            .total_cmp(&(x.map(c) - d).norm_squared())
    });
    pairs
}
pub struct Fit {
    pub pose: Transform,
    pub landmarks: f32,
    pub sample: usize,
    pub matched: usize,
    pub residual: f32,
    pub iterations: usize,
}
pub fn fit(
    base: &Geometry,
    add: &Geometry,
    landmarks: &[(V, V)],
    refine: bool,
) -> Result<Fit, String> {
    let mut x = rigid(landmarks)?;
    let initial = rms(landmarks, x);
    if !initial.is_finite() || initial > 3. {
        return Err(format!(
            "Landmarks disagree by {initial:.2} mm RMS. Check order and units."
        ));
    }
    let mut grid = Grid::new();
    for i in (0..base.vertices.len()).step_by(base.vertices.len().div_ceil(400000).max(1)) {
        let v = base.at(i as u32);
        let bin = grid.entry(cell(v)).or_default();
        if bin.len() < 128 {
            bin.push(v)
        }
    }
    let sample: Vec<_> = (0..add.vertices.len())
        .step_by(add.vertices.len().div_ceil(8000).max(1))
        .map(|i| add.at(i as u32))
        .collect();
    let mut pairs = correspond(&grid, &sample, x);
    let floor = (sample.len() / 10).max(25);
    let mut iterations = 0;
    if refine {
        for _ in 0..14 {
            if pairs.len() < floor {
                break;
            }
            let trimmed = &pairs[..pairs.len() * 4 / 5];
            let Ok(next) = rigid(trimmed) else { break };
            if rms(landmarks, next) > initial + 0.5 || rms(trimmed, x) - rms(trimmed, next) < 0.0001
            {
                break;
            }
            let test = correspond(&grid, &sample, next);
            let n = trimmed.len();
            if test.len() < floor
                || test.len() < n
                || test.len() * 100 < pairs.len() * 98
                || rms(&test[..n], next) >= rms(trimmed, x)
            {
                break;
            }
            pairs = test;
            x = next;
            iterations += 1;
        }
    }
    if pairs.len() < floor {
        return Err(format!(
            "Only {} of {} sampled vertices match within 2 mm. Choose better landmarks or more overlap.",
            pairs.len(),
            sample.len()
        ));
    }
    Ok(Fit {
        pose: x,
        landmarks: rms(landmarks, x),
        sample: sample.len(),
        matched: pairs.len(),
        residual: rms(&pairs, x),
        iterations,
    })
}
#[cfg(test)]
mod tests {
    use super::*;
    fn surface(p: &[V]) -> Geometry {
        Geometry {
            vertices: p.iter().map(|q| [q.x, q.y, q.z, 0., 0., 1., 1.]).collect(),
            faces: vec![],
        }
    }
    #[test]
    fn recovers_motion_with_partial_overlap_and_noisy_seeds() {
        let r = nalgebra::Rotation3::from_euler_angles(0.27, -0.4, 0.65).into_inner();
        let t = V::new(35., -12., 200.);
        let p: Vec<_> = (0..800)
            .map(|i| V::new((i % 20) as f32, (i / 20) as f32, (i as f32 * 0.23).sin()))
            .collect();
        let q: Vec<_> = p[..600].iter().map(|v| r * v + t).collect();
        let pairs: Vec<_> = [0, 19, 490, 582]
            .map(|i| (p[i], q[i] + V::new(0.14, 0.08, 0.02)))
            .to_vec();
        let f = fit(&surface(&q), &surface(&p), &pairs, true).unwrap();
        assert!(f.iterations > 0 && f.matched >= 600 && f.matched < 800);
        assert!((f.pose.r - r).norm() < 0.0001 && (f.pose.t - t).norm() < 0.001);
        assert!(fit(&surface(&[V::zeros()]), &surface(&p), &pairs, true).is_err());
    }
    #[test]
    fn rejects_lines_and_cannot_mirror() {
        let mut q = [V::zeros(), V::x(), V::y(), V::z()].map(|v| (v, -v));
        let x = rigid(&q).unwrap();
        assert!((x.r.determinant() - 1.).abs() < 1e-5 && rms(&q, x) > 0.1);
        q[2] = q[1];
        assert!(rigid(&q[..3]).is_err());
    }
}
