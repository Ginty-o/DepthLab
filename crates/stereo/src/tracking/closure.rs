//! Rigid corrections in world coordinates. Each edge contains matching world points, older first.
use super::{Pose, V};
use nalgebra::{DMatrix, DVector, Point3, SMatrix};
use std::collections::BTreeMap;
#[derive(Clone)]
pub struct Edge {
    pub old: u32,
    pub new: u32,
    pub pairs: Vec<(V, V)>,
}
#[derive(Clone, Default)]
pub struct Solution {
    pub knots: BTreeMap<u32, Pose>,
    pub before: f32,
    pub after: f32,
    pub loops: usize,
}
fn origin() -> V {
    V::new(0., 0., 320.)
}
fn moved(p: Pose, x: V) -> V {
    p.transform_point(&Point3::from(x)).coords
}
fn median(mut x: Vec<f32>) -> f32 {
    x.sort_unstable_by(f32::total_cmp);
    x[x.len() / 2]
}
fn jac(x: V) -> SMatrix<f64, 3, 6> {
    let [a, b, c]: [f64; 3] = ((x - origin()) / 300.).cast::<f64>().into();
    SMatrix::from_row_slice(&[
        0., c, -b, 1., 0., 0., -c, 0., a, 0., 1., 0., b, -a, 0., 0., 0., 1.,
    ])
}
impl Solution {
    pub fn at(&self, t: u32) -> Pose {
        let lo = self.knots.range(..=t).next_back();
        let hi = self.knots.range(t..).next();
        match (lo, hi) {
            (Some((&a, p)), Some((&b, q))) if a != b => {
                let s = (t - a) as f32 / (b - a) as f32;
                let r = p.rotation.slerp(&q.rotation, s);
                let v = moved(*p, origin()).lerp(&moved(*q, origin()), s) - r * origin();
                Pose::from_parts(v.into(), r)
            }
            (Some((_, p)), _) | (_, Some((_, p))) => *p,
            _ => Pose::identity(),
        }
    }
}
pub fn solve(edges: &[Edge]) -> Option<Solution> {
    solve_with_rates(edges, &BTreeMap::new())
}
pub fn solve_with_rates(edges: &[Edge], increments: &BTreeMap<(u32, u32), V>) -> Option<Solution> {
    let mut map = BTreeMap::new();
    let mut unique = std::collections::BTreeSet::new();
    let mut loops = 0;
    let mut rigidity = vec![];
    for e in edges {
        if !unique.insert((e.old, e.new))
            || e.old >= e.new
            || e.pairs.len() < 10
            || e.pairs
                .iter()
                .any(|(a, b)| !a.iter().chain(b.iter()).all(|v| v.is_finite()))
        {
            return None;
        }
        // Compare lengths on training pairs only. Exact rigid data needs no angular shrinkage.
        let (a, b) = e.pairs[1];
        let mut span = 0.0_f32;
        for (k, &(x, y)) in e.pairs.iter().enumerate() {
            if k % 4 != 0 {
                span = span.max((x - a).norm());
                rigidity.push(((x - a).norm() - (y - b).norm()).abs());
            }
        }
        if span < 1. {
            return None;
        }
        map.insert(e.old, 0);
        map.insert(e.new, 0);
        loops += usize::from(e.new - e.old > 30000);
    }
    let n = map.len();
    if loops < 3 || !(4..=96).contains(&n) {
        return None;
    }
    for (k, v) in map.values_mut().enumerate() {
        *v = k;
    }
    // Scale regularization with squared length disagreement. A low-noise
    // observation set needs a tighter final residual cutoff too.
    let relative_noise = f64::from((median(rigidity) / 0.1).clamp(0., 1.));
    let angular_weight = 0.006 * relative_noise.powi(2);
    let times: Vec<_> = map.keys().copied().collect();
    let mut poses = vec![Pose::identity(); n];
    let mut connected = vec![false; n];
    connected[0] = true;
    for _ in 0..n {
        for i in 1..n {
            if times[i] - times[i - 1] <= 8100 && (connected[i - 1] || connected[i]) {
                connected[i - 1] = true;
                connected[i] = true;
            }
        }
        for e in edges {
            let (i, j) = (map[&e.old], map[&e.new]);
            if connected[i] || connected[j] {
                connected[i] = true;
                connected[j] = true;
            }
        }
    }
    if connected.iter().any(|x| !*x) {
        return None;
    }
    for scale in [20., 3., 1.2, 0.7, (0.45 * relative_noise).max(0.035)] {
        let mut h = DMatrix::<f64>::identity(n * 6, n * 6) * 0.001;
        let mut rhs = DVector::<f64>::zeros(n * 6);
        for e in edges {
            let (i, j) = (map[&e.old], map[&e.new]);
            for (k, &(a, b)) in e.pairs.iter().enumerate() {
                if k % 4 == 0 {
                    continue;
                }
                let x = moved(poses[i], a);
                let y = moved(poses[j], b);
                let err = (y - x).cast::<f64>();
                let w = 1.
                    / ((e.pairs.len() as f64)
                        * 0.75
                        * (1. + err.norm_squared() / (scale * scale)).sqrt());
                let parts = [(i * 6, jac(x)), (j * 6, -jac(y))];
                for (u, aa) in &parts {
                    let wt = aa.transpose() * w;
                    let v = wt * err;
                    for l in 0..6 {
                        rhs[u + l] += v[l];
                    }
                    for (z, bb) in &parts {
                        let block = wt * bb;
                        for l in 0..6 {
                            for m in 0..6 {
                                h[(u + l, z + m)] += block[(l, m)];
                            }
                        }
                    }
                }
            }
        }
        for l in 0..6 {
            h[(l, l)] += 1e8;
            if l < 3 {
                // Dampen angular excursions where the matches constrain only a small image patch.
                for (i, p) in poses.iter().enumerate().skip(1) {
                    let k = i * 6 + l;
                    h[(k, k)] += angular_weight;
                    rhs[k] -= angular_weight * f64::from(p.rotation.scaled_axis()[l]) * 300.;
                }
            }
        }
        // Regularize changes to the measured visual-inertial increments over short intervals.
        for i in 1..n {
            let prev = poses[i - 1];
            let cur = poses[i];
            let correction = increments
                .get(&(times[i - 1], times[i]))
                .copied()
                .unwrap_or_default();
            if !correction.iter().all(|x| x.is_finite()) || correction.norm() > 0.018 {
                return None;
            }
            let r = ((cur.rotation * prev.rotation.inverse()).scaled_axis() - correction) * 300.;
            let d = moved(cur, origin()) - moved(prev, origin());
            if times[i] - times[i - 1] > 8100 {
                continue;
            }
            for k in 0..6 {
                let w = if k < 3 { 0.08 } else { 0.045 };
                let v = if k < 3 { r[k] } else { d[k - 3] } as f64;
                let j = i * 6 + k;
                h[(j, j)] += w;
                h[(j - 6, j - 6)] += w;
                h[(j - 6, j)] -= w;
                h[(j, j - 6)] -= w;
                rhs[j] -= w * v;
                rhs[j - 6] += w * v;
            }
        }
        let delta = h.cholesky()?.solve(&rhs);
        for (i, p) in poses.iter_mut().enumerate() {
            let v = |k| {
                V::new(
                    delta[i * 6 + k] as f32,
                    delta[i * 6 + k + 1] as f32,
                    delta[i * 6 + k + 2] as f32,
                )
            };
            let mut step = Pose::new(v(3), v(0) / 300.);
            step.translation.vector += origin() - step.rotation * origin();
            *p = step * *p;
            p.rotation.renormalize();
            if !p.to_homogeneous().iter().all(|x| x.is_finite())
                || p.rotation.angle() > 0.075
                || (moved(*p, origin()) - origin()).norm() > 30.
            {
                eprintln!(
                    "unsafe correction angle={} shift={}",
                    p.rotation.angle(),
                    (moved(*p, origin()) - origin()).norm()
                );
                return None;
            }
        }
    }
    let mut before = vec![];
    let mut after = vec![];
    for e in edges.iter().filter(|e| e.new - e.old > 30000) {
        let check = |a: Pose, b: Pose| {
            median(
                e.pairs
                    .iter()
                    .step_by(4)
                    .map(|&(p, q)| (moved(a, p) - moved(b, q)).norm())
                    .collect(),
            )
        };
        before.push(check(Pose::identity(), Pose::identity()));
        after.push(check(poses[map[&e.old]], poses[map[&e.new]]));
    }
    before.sort_by(f32::total_cmp);
    after.sort_by(f32::total_cmp);
    let k = after.len() * 9 / 10;
    if after[k] > before[k] || after[k] > 3. {
        return None;
    }
    let before = median(before);
    let after = median(after);
    if after >= before * 0.95 || after > 2.0 {
        return None;
    }
    Some(Solution {
        knots: times.into_iter().zip(poses).collect(),
        before,
        after,
        loops,
    })
}
#[test]
fn reversible_rigid_loop() {
    let mut edges = vec![];
    for i in 0..6 {
        for j in i + 1..6 {
            let f = |k: u32| Pose::new(V::new(k as f32, 0., 0.), V::new(0., 0.001 * k as f32, 0.));
            let pairs = (0..64)
                .map(|k| {
                    let a = V::new((k % 8) as f32 * 15., (k / 8) as f32 * 13., 305.);
                    (moved(f(i), a), moved(f(j), a))
                })
                .collect();
            edges.push(Edge {
                old: i * 40000,
                new: j * 40000,
                pairs,
            });
        }
    }
    let sol = solve(&edges).unwrap();
    assert!(sol.after < 0.05);
    assert!(solve(&edges[..2]).is_none());
    let mut repeated = edges.clone();
    repeated.push(edges[0].clone());
    assert!(solve(&repeated).is_none());
    repeated.pop();
    repeated[0].pairs[0].0.x = f32::NAN;
    assert!(solve(&repeated).is_none());
    for e in &edges {
        for &(a, b) in &e.pairs {
            assert!((moved(sol.at(e.old), a) - moved(sol.at(e.new), b)).norm() < 0.05);
        }
    }
    let mut noisy = edges.clone();
    for e in &mut noisy {
        e.pairs[3].1.y += 25.;
    }
    let fitted = solve(&noisy).unwrap();
    assert!(fitted.after < 0.05);
    for e in &mut edges {
        for (a, b) in &mut e.pairs {
            *b = *a;
        }
    }
    assert!(solve(&edges).is_none());
}
