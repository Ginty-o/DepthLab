//! Room finish. Lock the first accepted pose. Solve only observed degrees of
//! freedom and score a disjoint set of depth patches before moving any poses.
use super::{Pose, V};
use nalgebra::{Matrix3, SMatrix, SVector, UnitQuaternion};

type Twist = SVector<f32, 6>;
type Block = SMatrix<f32, 6, 6>;
const SIDE: usize = 16;
const NX: usize = crate::W / SIDE;
const NY: usize = crate::H.div_ceil(SIDE);
fn tile(p: V) -> Option<usize> {
    if p.z <= 0. {
        return None;
    }
    let x = 660. * p.x / p.z + 384.5;
    let y = 660. * p.y / p.z + 316.5;
    (x >= 0. && x < crate::W as f32 && y >= 0. && y < crate::H as f32)
        .then(|| y as usize / SIDE * NX + x as usize / SIDE)
}
#[derive(Clone, Copy)]
struct Plane {
    p: V,
    n: V,
}
fn fit(v: &mut [V]) -> Option<Plane> {
    if v.len() < 10 {
        return None;
    }
    let k = v.len() / 2;
    let z = v.select_nth_unstable_by(k, |a, b| a.z.total_cmp(&b.z)).1.z;
    let mut sum = V::zeros();
    let mut count = 0.;
    for &p in v.iter() {
        if (p.z - z).abs() < z * 0.035 {
            sum += p;
            count += 1.;
        }
    }
    if count < 10. || count < 0.8 * v.len() as f32 {
        return None;
    }
    let p = sum / count;
    let mut cov = Matrix3::zeros();
    for &q in v.iter() {
        if (q.z - z).abs() < z * 0.035 {
            cov += (q - p) * (q - p).transpose();
        }
    }
    let eig = (cov / count).symmetric_eigen();
    let i = eig.eigenvalues.imin();
    let min = eig.eigenvalues[i];
    let mid = eig.eigenvalues[(i + 1) % 3].min(eig.eigenvalues[(i + 2) % 3]);
    let normal = eig.eigenvectors.column(i).into_owned();
    (mid > (z * 0.002).powi(2) && min < mid * 0.15 && normal.dot(&p).abs() > 0.25 * z)
        .then_some(Plane { p, n: normal })
}
struct Key {
    index: usize,
    pose: Pose,
    patches: Vec<Option<Plane>>,
}
impl Key {
    fn new(index: usize, pose: Pose, cloud: &[V]) -> Self {
        let mut cells = vec![Vec::new(); NX * NY];
        for &p in cloud {
            if let Some(i) = tile(p) {
                cells[i].push(p);
            }
        }
        let patches = cells
            .into_iter()
            .map(|mut v| {
                fit(&mut v).map(|s| Plane {
                    p: pose * s.p + pose.translation.vector,
                    n: pose * s.n,
                })
            })
            .collect();
        Self {
            index,
            pose,
            patches,
        }
    }
}
#[derive(Default, Debug, Clone)]
pub struct Report {
    pub keys: usize,
    pub links: usize,
    pub loops: usize,
    pub checks: usize,
    pub before_mm: f32,
    pub after_mm: f32,
    pub max_mm: f32,
    pub max_rad: f32,
    pub applied: bool,
}
#[derive(Default)]
pub struct Graph {
    keys: Vec<Key>,
}
struct Edge {
    a: usize,
    b: usize,
    h: Block,
    rhs: Twist,
}
struct Test {
    a: usize,
    b: usize,
    p: V,
    q: V,
    n: V,
}
fn held(i: usize) -> bool {
    (i % NX + 3 * (i / NX)).is_multiple_of(5)
}
impl Graph {
    pub fn add(&mut self, index: usize, pose: Pose, cloud: &[V]) {
        if let Some(last) = self.keys.last() {
            let dt = index.saturating_sub(last.index);
            if dt < 6
                || (dt < 20
                    && pose.rotation.angle_to(&last.pose.rotation) < 0.06
                    && (pose.translation.vector - last.pose.translation.vector).norm() < 45.)
            {
                return;
            }
        }
        self.keys.push(Key::new(index, pose, cloud));
    }
    fn link(&self, a: usize, b: usize, long: bool, tests: &mut Vec<Test>) -> Option<Edge> {
        let first = &self.keys[a];
        let second = &self.keys[b];
        let inv = first.pose.inverse();
        let mut normal = Matrix3::zeros();
        let mut h = Block::zeros();
        let mut rhs = Twist::zeros();
        let mut check = Vec::new();
        let mut count = 0;
        let mut overlap = 0;
        let mut sectors = 0u16;
        for (i, p) in second.patches.iter().enumerate() {
            let Some(p) = p else { continue };
            let v = inv * p.p + inv.translation.vector;
            let Some(j) = tile(v) else { continue };
            let Some(q) = first.patches[j] else { continue };
            if held(i) != held(j) {
                continue;
            }
            overlap += 1;
            let d = p.p - q.p;
            let r = q.n.dot(&d);
            if d.norm() > v.z * 0.05 + 20. || p.n.dot(&q.n).abs() < 0.94 || r.abs() > 45. {
                continue;
            }
            if held(i) {
                check.push(Test {
                    a,
                    b,
                    p: p.p,
                    q: q.p,
                    n: q.n,
                });
                continue;
            }
            count += 1;
            sectors |= 1 << ((i % NX) / (NX / 4) + 4 * ((i / NX) / (NY / 4)));
            let c = p.p.cross(&q.n) * 0.001;
            let j = Twist::new(q.n.x, q.n.y, q.n.z, c.x, c.y, c.z);
            let w = 1. / (1. + (r / 14.).powi(2));
            normal += q.n * q.n.transpose() * w;
            h += j * j.transpose() * w;
            rhs -= j * (w * r);
        }
        if count < 60
            || check.len() < 5
            || sectors.count_ones() < 5
            || (count + check.len()) * 100 < overlap * 60
        {
            return None;
        }
        // A solitary wall cannot anchor tangential motion. A nonlocal link
        // additionally needs three independent normals and rotational leverage.
        let eig = normal.symmetric_eigen().eigenvalues;
        if eig.sum() - eig.max() < eig.sum() * 0.035 {
            return None;
        }
        if long
            && (eig.min() < eig.sum() * 0.017
                || h.symmetric_eigen().eigenvalues.min() < 0.0004 * eig.sum()
                || check.len() < 12)
        {
            return None;
        }
        tests.extend(check);
        Some(Edge { a, b, h, rhs })
    }
    pub fn solve(&self, poses: &mut [Pose]) -> Report {
        let n = self.keys.len();
        let mut report = Report {
            keys: n,
            ..Default::default()
        };
        if n < 3 {
            return report;
        }
        let mut edges = Vec::new();
        let mut tests = Vec::new();
        for b in 1..n {
            edges.push(Edge {
                a: b - 1,
                b,
                h: Block::identity() * 95.,
                rhs: Twist::zeros(),
            });
            let p = self.keys[b].pose;
            let mut candidates = Vec::new();
            for a in 0..b {
                let q = self.keys[a].pose;
                let dist = (p.translation.vector - q.translation.vector).norm();
                let turn = p.rotation.angle_to(&q.rotation);
                if dist > 650. || turn > 0.65 {
                    continue;
                }
                let dt = self.keys[b].index - self.keys[a].index;
                if dt < 140 {
                    if [1, 3, 6].contains(&(b - a))
                        && let Some(e) = self.link(a, b, false, &mut tests)
                    {
                        report.links += 1;
                        edges.push(e);
                    }
                } else {
                    candidates.push((dist + turn * 900., a));
                }
            }
            candidates.sort_by(|x, y| x.0.total_cmp(&y.0));
            let mut used = None;
            for (_, a) in candidates.into_iter().take(12) {
                if used.is_some_and(|k: usize| k.abs_diff(a) < 5) {
                    continue;
                }
                let excursion = self.keys[a + 1..b].iter().any(|k| {
                    (k.pose.translation.vector - p.translation.vector).norm() > 400.
                        || k.pose.rotation.angle_to(&p.rotation) > 0.5
                });
                if excursion && let Some(e) = self.link(a, b, true, &mut tests) {
                    edges.push(e);
                    report.loops += 1;
                    if used.replace(a).is_some() {
                        break;
                    }
                }
            }
        }
        report.checks = tests.len();
        if tests.len() < 40 {
            return report;
        }
        let x = solve_blocks(n, &edges);
        let corr: Vec<_> = x.iter().map(correction).collect();
        let mut before = 0.;
        let mut after = 0.;
        let mut returned = [0., 0.];
        for t in &tests {
            let a = corr[t.a];
            let b = corr[t.b];
            let da = t.n.dot(&(t.p - t.q)).abs().min(25.);
            let db = (a * t.n)
                .dot(&(b * t.p + b.translation.vector - a * t.q - a.translation.vector))
                .abs()
                .min(25.);
            before += da;
            after += db;
            if self.keys[t.b].index - self.keys[t.a].index >= 140 {
                returned[0] += da;
                returned[1] += db;
            }
        }
        report.before_mm = before / tests.len() as f32;
        report.after_mm = after / tests.len() as f32;
        if !after.is_finite() || after >= before * 0.995 || returned[1] > returned[0] * 1.01 {
            return report;
        }
        let mut j = 0;
        let mut fixed = Vec::with_capacity(poses.len());
        for (i, &p) in poses.iter().enumerate() {
            while j + 1 < n && self.keys[j + 1].index <= i {
                j += 1;
            }
            let mut twist = x[j];
            if j + 1 < n {
                let k = self.keys[j].index;
                let f = (i - k) as f32 / (self.keys[j + 1].index - k) as f32;
                twist += (x[j + 1] - twist) * f;
            }
            let q = correction(&twist) * p;
            let motion = (q.translation.vector - p.translation.vector).norm();
            let turn = q.rotation.angle_to(&p.rotation);
            if !motion.is_finite() || !turn.is_finite() || motion > 65. || turn > 0.035 {
                return report;
            }
            report.max_mm = report.max_mm.max(motion);
            report.max_rad = report.max_rad.max(turn);
            fixed.push(q);
        }
        poses.copy_from_slice(&fixed);
        report.applied = true;
        report
    }
}
fn correction(x: &Twist) -> Pose {
    Pose::from_parts(
        V::new(x[0], x[1], x[2]).into(),
        UnitQuaternion::from_scaled_axis(V::new(x[3], x[4], x[5]) * 0.001),
    )
}
// Matrix-free conjugate gradients. A small zero-centered prior limits
// extrapolation in directions unsupported by the data.
fn solve_blocks(n: usize, edges: &[Edge]) -> Vec<Twist> {
    let mut x = vec![Twist::zeros(); n];
    let mut r = x.clone();
    for e in edges {
        r[e.a] -= e.rhs;
        r[e.b] += e.rhs;
    }
    r[0] = Twist::zeros();
    let mut p = r.clone();
    let norm = |v: &[Twist]| v.iter().map(Twist::norm_squared).sum::<f32>();
    let mut rr = norm(&r);
    for _ in 0..120 {
        if rr < 1e-6 {
            break;
        }
        let mut ap: Vec<_> = p.iter().map(|v| v * 0.25).collect();
        for e in edges {
            let y = e.h * (p[e.b] - p[e.a]);
            ap[e.b] += y;
            ap[e.a] -= y;
        }
        ap[0] = Twist::zeros();
        let den = p.iter().zip(&ap).map(|(a, b)| a.dot(b)).sum::<f32>();
        if den <= 0. {
            break;
        }
        let alpha = rr / den;
        for i in 1..n {
            x[i] += p[i] * alpha;
            r[i] -= ap[i] * alpha;
        }
        let next = norm(&r);
        for i in 1..n {
            p[i] = r[i] + p[i] * (next / rr);
        }
        rr = next;
    }
    x
}

#[cfg(test)]
mod tests {
    use super::*;
    // Analytic room. Render independent rays from known poses, then corrupt
    // the trajectory without changing the measurements.
    fn scene(pose: Pose, flat: bool) -> Vec<V> {
        let mut cloud = Vec::new();
        let eye = pose.translation.vector;
        for y in (0..632).step_by(3) {
            for x in (0..768).step_by(3) {
                let ray = V::new((x as f32 - 384.) / 660., (y as f32 - 316.) / 660., 1.);
                let d = pose * ray;
                let mut z = (2850. - eye.z) / d.z;
                if !flat {
                    z = z
                        .min((825. - eye.x) / d.x.max(0.001))
                        .min((640. - eye.y) / d.y.max(0.001));
                }
                cloud.push(ray * (z + ((x * 7 + y * 5) % 9) as f32 * 0.5 - 2.));
            }
        }
        cloud
    }
    #[test]
    fn known_return_reduces_endpoint_error_and_flat_wall_cannot_close() {
        for flat in [false, true] {
            let mut g = Graph::default();
            let mut estimates = vec![];
            let mut truth = vec![];
            for k in 0..=240 {
                let t = k as f32 / 240.;
                let p = Pose::translation(490. * (t * std::f32::consts::PI).sin(), 0., 0.);
                let estimate =
                    Pose::new(V::new(17., -11., 13.) * t, V::new(0.003, -0.004, 0.006) * t) * p;
                if k % 10 == 0 {
                    g.add(k, estimate, &scene(p, flat));
                }
                estimates.push(estimate);
                truth.push(p);
            }
            let orig = estimates.clone();
            let r = g.solve(&mut estimates);
            let err =
                |v: &[Pose]| (v[240].translation.vector - truth[240].translation.vector).norm();
            let angle = |v: &[Pose]| v[240].rotation.angle();
            println!(
                "flat={flat} {r:?} end {} -> {} mm, {} -> {} rad",
                err(&orig),
                err(&estimates),
                angle(&orig),
                angle(&estimates)
            );
            assert_eq!(estimates[0], orig[0]);
            if flat {
                assert_eq!(r.loops, 0);
                assert_eq!(orig, estimates);
            } else {
                assert!(
                    r.loops > 0
                        && r.applied
                        && err(&estimates) < err(&orig) * 0.5
                        && angle(&estimates) < angle(&orig)
                );
            }
        }
    }
}
