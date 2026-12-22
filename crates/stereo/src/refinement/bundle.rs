//! Joint robust adjustment. Remove each shared 3D point by its Schur
//! complement without constructing a dense camera-by-camera Hessian.
use super::*;
use nalgebra::{Matrix6, SMatrix, Vector6};
use std::collections::BTreeMap;
type V = Vector6<f64>;
type H = Matrix6<f64>;
type J = SMatrix<f64, 3, 6>;
type Track = Vec<(usize, X)>;

fn root(parent: &mut [usize], mut i: usize) -> usize {
    while parent[i] != i {
        parent[i] = parent[parent[i]];
        i = parent[i];
    }
    i
}

// Each observed feature has a single, verbatim coordinate in all of its edges.
fn tracks(links: &[Link], indices: &[usize]) -> Vec<Track> {
    let mut parent = vec![];
    let mut nodes = BTreeMap::new();
    for l in links.iter().filter(|l| !l.held()) {
        for &(x, y) in &l.points {
            let [i, j] = [(indices[l.i], x), (indices[l.j], y)].map(|(i, p)| {
                let key = (i, [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()]);
                let k = *nodes.entry(key).or_insert_with(|| {
                    parent.push(parent.len());
                    parent.len() - 1
                });
                root(&mut parent, k)
            });
            parent[j] = i;
        }
    }
    let mut groups = BTreeMap::new();
    for ((i, x), k) in nodes {
        groups
            .entry(root(&mut parent, k))
            .or_insert_with(Vec::new)
            .push((i, X::from(x.map(f64::from_bits))));
    }
    groups
        .into_values()
        .filter(|v| v.windows(2).all(|w| w[0].0 != w[1].0))
        .collect()
}

struct Term {
    view: usize,
    j: J,
}
struct System {
    diag: Vec<H>,
    neighbor: Vec<V>,
    terms: Vec<Term>,
    ends: Vec<usize>,
}
fn dot(a: &[V], b: &[V]) -> f64 {
    a.iter().zip(b).map(|(x, y)| x.dot(y)).sum()
}
impl System {
    fn apply(&self, x: &[V], y: &mut [V]) {
        for i in 0..x.len() {
            y[i] = self.diag[i] * x[i];
            if i > 0 {
                y[i] -= self.neighbor[i].component_mul(&x[i - 1]);
                y[i - 1] -= self.neighbor[i].component_mul(&x[i]);
            }
        }
        let mut first = 0;
        for &end in &self.ends {
            let group = &self.terms[first..end];
            let b = group.iter().map(|v| v.j * x[v.view]).sum::<X>();
            for v in group {
                y[v.view] -= v.j.transpose() * b;
            }
            first = end;
        }
        y[0] = V::zeros();
    }
    fn solve(&self, mut r: Vec<V>) -> Result<Vec<V>> {
        let n = r.len();
        let mut inv = self.diag.clone();
        for t in &self.terms {
            inv[t.view] -= t.j.transpose() * t.j;
        }
        for m in &mut inv {
            *m = m.try_inverse().ok_or("Singular bundle")?;
        }
        r[0] = V::zeros();
        let mut step = vec![V::zeros(); n];
        let mut p = step.clone();
        let mut q = step.clone();
        let tol = dot(&r, &r).max(1.) * 1e-18;
        let mut old = 0.;
        for _ in 0..(6 * n).min(800) {
            if dot(&r, &r) < tol {
                return Ok(step);
            }
            for i in 0..n {
                q[i] = inv[i] * r[i];
            }
            let a = dot(&q, &r);
            let beta = if old == 0. { 0. } else { a / old };
            for i in 0..n {
                p[i] = q[i] + beta * p[i];
            }
            self.apply(&p, &mut q);
            let alpha = a / dot(&p, &q);
            if !alpha.is_finite() || alpha <= 0. {
                break;
            }
            for i in 0..n {
                step[i] += alpha * p[i];
                r[i] -= alpha * q[i];
            }
            old = a;
        }
        Err("Bundle residual did not converge".into())
    }
}
fn six(a: X, b: X) -> V {
    V::new(a.x, a.y, a.z, b.x, b.y, b.z)
}
fn jac(point: X) -> J {
    let v = (point - pivot()) / 150.;
    J::from_row_slice(&[
        0., v.z, -v.y, 1., 0., 0., -v.z, 0., v.x, 0., 1., 0., v.y, -v.x, 0., 0., 0., 1.,
    ])
}
pub(super) fn adjust(
    cams: &[Camera],
    initial: &[Pose],
    groups: [(&[Link], &[usize]); 2],
    spin: &[Option<UnitQuaternion<f64>>],
    check: &impl Fn() -> Result<()>,
) -> Result<Vec<Pose>> {
    let mut landmarks = vec![];
    for ((data, ids), scale) in groups.into_iter().zip([1., 0.28]) {
        let valid = tracks(data, ids);
        if valid.iter().map(Vec::len).sum::<usize>() < 20 {
            return Err("Too few unambiguous landmarks".into());
        }
        landmarks.extend(valid.into_iter().map(|t| (t, scale)));
    }
    let n = cams.len();
    let mut t = initial.to_vec();
    let mut anchor = vec![2.0f64; n];
    for i in 1..n {
        let d = (transform(t[i], pivot()) - transform(t[i - 1], pivot())).norm();
        let a = 2. + ((d - 1.2) * 8.).clamp(0., 60.);
        anchor[i - 1] = anchor[i - 1].max(a);
        anchor[i] = anchor[i].max(a);
    }
    for cutoff in [1.2, 0.8, 0.55, 0.45, 0.4, 0.4] {
        check()?;
        let mut sys = System {
            diag: vec![H::zeros(); n],
            neighbor: vec![V::zeros(); n],
            terms: vec![],
            ends: vec![],
        };
        let mut rhs = vec![V::zeros(); n];
        let mut delta = vec![];
        for i in 0..n {
            let d = six(
                (t[i].rotation * initial[i].rotation.inverse()).scaled_axis() * 150.,
                transform(t[i], pivot()) - transform(initial[i], pivot()),
            );
            delta.push(d);
            sys.diag[i] = H::identity() * (anchor[i] + 1e-7);
            rhs[i] -= anchor[i] * d;
            if i == 0 {
                continue;
            }
            let mut prior = V::new(4., 4., 4., 1., 1., 1.) * interval_weight(cams, i);
            let mut g = prior.component_mul(&(d - delta[i - 1]));
            if let Some(q) = spin[i - 1] {
                let rot = |k: usize| t[k].rotation * cams[k].pose.rotation;
                let e = (rot(i) * (rot(i - 1) * q).inverse()).scaled_axis() * 150.;
                let weight = 8. / (1. + e.norm_squared() / 0.44f64.powi(2));
                prior += six(X::repeat(weight), X::zeros());
                g += six(e * weight, X::zeros());
            }
            rhs[i] -= g;
            rhs[i - 1] += g;
            sys.neighbor[i] = prior;
            sys.diag[i] += H::from_diagonal(&prior);
            sys.diag[i - 1] += H::from_diagonal(&prior);
        }
        let mut points = vec![];
        for (group, scale) in &landmarks {
            points.clear();
            points.extend(group.iter().map(|&(i, p)| (i, transform(t[i], p), 0.)));
            let mut mean = points.iter().map(|t| t.1).sum::<X>() / points.len() as f64;
            let mut support = 0.;
            for _ in 0..2 {
                let mut sum = X::zeros();
                support = 0.;
                for (_, p, w) in &mut points {
                    *w = scale / (1. + (*p - mean).norm_squared() / (cutoff * cutoff));
                    sum += *p * *w;
                    support += *w;
                }
                mean = sum / support;
            }
            for &(i, p, w) in &points {
                let j = jac(p);
                sys.diag[i] += j.transpose() * j * w;
                rhs[i] -= j.transpose() * (p - mean) * w;
                sys.terms.push(Term {
                    view: i,
                    j: j * (w / support.sqrt()),
                });
            }
            sys.ends.push(sys.terms.len());
        }
        for (p, d) in t.iter_mut().zip(sys.solve(rhs)?) {
            let r = UnitQuaternion::from_scaled_axis(d.fixed_rows::<3>(0).into_owned() / 150.);
            let step = d.fixed_rows::<3>(3).into_owned() + pivot() - r * pivot();
            *p = Pose::from_parts(step.into(), r) * *p;
        }
    }
    Ok(t)
}
