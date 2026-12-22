//! Robust rigid loop corrections, with an anchored block Laplacian.
//! Coalesce all feature matches of a pair before each linear solve.
pub mod depth;
use crate::Result;
use nalgebra::{Isometry3, Matrix6, SMatrix, UnitQuaternion, Vector3, Vector6};
use std::io::{Read, Write};

type M = Matrix6<f64>;
type V = Vector6<f64>;
type X = Vector3<f64>;
type Pose = Isometry3<f64>;
struct Edge {
    i: usize,
    j: usize,
    h: M,
}
fn dot(x: &[V], y: &[V]) -> f64 {
    x.iter().zip(y).map(|(a, b)| a.dot(b)).sum()
}
fn apply(edges: &[Edge], p: &[V], out: &mut [V]) {
    for (v, u) in out.iter_mut().zip(p) {
        *v = u * 1e-6;
    }
    for e in edges {
        let v = e.h * (p[e.i] - p[e.j]);
        out[e.i] += v;
        out[e.j] -= v;
    }
    out[0] = V::zeros();
}
fn solve(edges: &[Edge], mut rhs: Vec<V>) -> Result<Vec<V>> {
    let n = rhs.len();
    rhs[0] = V::zeros();
    let mut inv = vec![M::identity() * 1e-6; n];
    for e in edges {
        inv[e.i] += e.h;
        inv[e.j] += e.h;
    }
    for a in &mut inv {
        *a = a.try_inverse().ok_or("singular pose block")?;
    }
    let mut x = vec![V::zeros(); n];
    let mut p = x.clone();
    let mut q = x.clone();
    let mut r = rhs.clone();
    let mut old = 0.;
    let tol = dot(&rhs, &rhs).max(1.) * 1e-24;
    for _ in 0..(n * 6).min(1200) {
        if dot(&r, &r) < tol {
            apply(edges, &x, &mut q);
            for (v, b) in q.iter_mut().zip(&rhs) {
                *v -= b;
            }
            if dot(&q, &q) < tol * 100. {
                return Ok(x);
            }
            break;
        }
        for k in 0..n {
            q[k] = inv[k] * r[k];
        }
        let rho = dot(&q, &r);
        let beta = if old == 0. { 0. } else { rho / old };
        for k in 0..n {
            p[k] = q[k] + p[k] * beta;
        }
        apply(edges, &p, &mut q);
        let alpha = rho / dot(&p, &q);
        if !alpha.is_finite() || alpha <= 0. {
            break;
        }
        for k in 0..n {
            x[k] += p[k] * alpha;
            r[k] -= q[k] * alpha;
        }
        old = rho;
    }
    Err("solver residual did not converge".into())
}
pub(crate) fn optimize(n: usize, samples: Vec<[f64; 9]>, scale: f64) -> Result<Vec<Pose>> {
    scheduled(n, samples, scale, |_| 1.)
}
pub(crate) fn scheduled(
    n: usize,
    mut samples: Vec<[f64; 9]>,
    scale: f64,
    weight: impl Fn(usize) -> f64,
) -> Result<Vec<Pose>> {
    if !(2..=1400).contains(&n)
        || samples.is_empty()
        || !(0.01..=10.).contains(&scale)
        || samples.iter().any(|r| {
            !r.iter().all(|x| x.is_finite())
                || r[0] < 0.
                || r[0] >= r[1]
                || r[1] >= n as f64
                || r[0].fract() != 0.
                || r[1].fract() != 0.
                || r[8] <= 0.
        })
    {
        return Err("invalid motion graph".into());
    }
    let key = |r: &[f64; 9]| (r[0] as usize, r[1] as usize);
    samples.sort_by_key(key);
    let pivot = X::new(0., 0., 300.);
    let reg = M::from_diagonal(&V::new(16., 16., 16., 1., 1., 1.)) * scale;
    let mut poses = vec![Pose::identity(); n];
    for cut in [20., 8., 3., 1.6, 0.9, 0.65, 0.5, 0.45] {
        let mut edges = Vec::new();
        let mut rhs = vec![V::zeros(); n];
        let prev = poses
            .iter()
            .map(|p| {
                let mut s = V::zeros();
                s.fixed_rows_mut::<3>(0)
                    .copy_from(&(p.rotation.scaled_axis() * 150.));
                s.fixed_rows_mut::<3>(3)
                    .copy_from(&(p.rotation * pivot + p.translation.vector - pivot));
                s
            })
            .collect::<Vec<_>>();
        for i in 1..n {
            let reg = reg * weight(i);
            edges.push(Edge {
                i: i - 1,
                j: i,
                h: reg,
            });
            let d = reg * (prev[i] - prev[i - 1]);
            rhs[i] -= d;
            rhs[i - 1] += d;
        }
        for block in samples.chunk_by(|a, b| key(a) == key(b)) {
            let (i, j) = key(&block[0]);
            let norm = (30. / block.len() as f64).min(1.);
            let mut h = M::zeros();
            for a in block {
                let u = poses[i].rotation * X::new(a[2], a[3], a[4]) + poses[i].translation.vector;
                let v = poses[j].rotation * X::new(a[5], a[6], a[7]) + poses[j].translation.vector;
                let d = u - v;
                let w = norm * a[8] / (1. + d.norm_squared() / (cut * cut));

                let t = ((u + v) * 0.5 - pivot) / 150.;
                let jac = SMatrix::<f64, 3, 6>::from_row_slice(&[
                    0., t.z, -t.y, 1., 0., 0., -t.z, 0., t.x, 0., 1., 0., t.y, -t.x, 0., 0., 0., 1.,
                ]);
                h += jac.transpose() * jac * w;
                let b = jac.transpose() * d * w;
                rhs[i] -= b;
                rhs[j] += b;
            }
            edges.push(Edge { i, j, h });
        }
        for (pose, v) in poses.iter_mut().zip(solve(&edges, rhs)?) {
            let rot = UnitQuaternion::from_scaled_axis(v.fixed_rows::<3>(0).into_owned() / 150.);
            let shift = v.fixed_rows::<3>(3).into_owned() + pivot - rot * pivot;
            *pose = Pose::from_parts(shift.into(), rot) * *pose;
        }
    }
    Ok(poses)
}
pub fn run(mut input: impl Read, mut out: impl Write) -> Result<()> {
    let mut h = [0u8; 16];
    input.read_exact(&mut h)?;
    let n = u32::from_le_bytes(h[..4].try_into()?) as usize;
    let k = u32::from_le_bytes(h[4..8].try_into()?) as usize;
    let scale = f64::from_le_bytes(h[8..].try_into()?);
    if k > 1_000_000 {
        return Err("motion graph too large".into());
    }
    let mut data = vec![[0.; 9]; k];
    input.read_exact(bytemuck::cast_slice_mut(&mut data))?;
    for pose in optimize(n, data, scale)? {
        let matrix = pose.to_homogeneous().transpose();
        out.write_all(bytemuck::cast_slice(matrix.as_slice()))?;
    }
    Ok(())
}
#[test]
fn fixed_origin_and_known_translation() {
    let mut rows = vec![];
    for i in 0..20 {
        let x = (i % 4) as f64 * 60. - 90.;
        let y = (i / 4) as f64 * 50. - 100.;
        rows.push([0., 1., x, y, 300., x + 0.3, y, 300., 1.]);
    }
    let pose = optimize(2, rows, 1.).unwrap();
    assert_eq!(pose[0], Pose::identity());
    assert!((pose[1].translation.x + 0.3).abs() < 0.02);
    assert!(optimize(1, vec![], 1.).is_err());
}
