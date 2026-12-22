//! Calibrated visual-inertial alignment after the scan. All 3D coordinates
//! use the rectified tracking frame in millimeters.
mod correspond;
mod features;
mod sift;
#[cfg(test)]
mod tests;
use crate::Result;
pub use correspond::associate;
pub use features::{color, infrared};
use nalgebra::{Isometry3, Matrix3, UnitQuaternion, Vector3};
type X = Vector3<f64>;
type Pose = Isometry3<f64>;
#[derive(Clone, Copy)]
pub struct Camera {
    pub id: u32,
    pub tick: u32,
    pub pose: Pose,
}

#[derive(Default)]
pub struct Features {
    xyz: Vec<X>,
    desc: Vec<[f32; 128]>,
}
#[derive(Clone)]
pub struct Link {
    pub i: usize,
    pub j: usize,
    pub points: Vec<(X, X)>,
}
impl Link {
    pub fn held(&self) -> bool {
        (self.i * 47 + self.j * 31).is_multiple_of(5)
    }
}
pub fn coverage(n: usize, links: &[Link]) -> usize {
    let mut used = vec![false; n];
    for l in links.iter().filter(|l| !l.held()) {
        used[l.i] = true;
        used[l.j] = true;
    }
    used.into_iter().filter(|x| *x).count()
}
fn transform(t: Pose, x: X) -> X {
    t.rotation * x + t.translation.vector
}
fn rigid(samples: &[(X, X)]) -> Option<Pose> {
    if samples.len() < 3 {
        return None;
    }
    let n = samples.len() as f64;
    let a = samples.iter().map(|p| p.0).sum::<X>() / n;
    let b = samples.iter().map(|p| p.1).sum::<X>() / n;
    let cov = samples.iter().fold(Matrix3::zeros(), |m, (x, y)| {
        m + (y - b) * (x - a).transpose()
    });
    let svd = cov.try_svd(true, true, 1e-12, 48)?;
    let (mut u, vt) = (svd.u?, svd.v_t?);
    if svd.singular_values[1] < 1e-7 {
        return None;
    }
    if (u * vt).determinant() < 0. {
        u.column_mut(2).neg_mut();
    }
    let r = UnitQuaternion::from_matrix(&(u * vt));
    Some(Pose::from_parts((b - r * a).into(), r))
}
mod bundle;
mod inertial;
mod verify;
pub use inertial::Rate;
fn pivot() -> X {
    X::new(0., 0., 300.)
}
fn quantile(mut v: Vec<f64>, p: f64) -> f64 {
    v.sort_unstable_by(f64::total_cmp);
    let index = (v.len() - 1) as f64 * p;
    let (i, j) = (index.floor() as usize, index.ceil() as usize);
    v[i] + (v[j] - v[i]) * index.fract()
}
fn median3(values: &[X]) -> X {
    X::from_fn(|i, _| quantile(values.iter().map(|p| p[i]).collect(), 0.5))
}
fn sample(cams: &[Camera], p: &[Pose], id: u32) -> Pose {
    let j = cams.partition_point(|c| c.id < id);
    if j == cams.len() {
        return p[j - 1];
    }
    if j == 0 || cams[j].id == id {
        return p[j];
    }
    let i = j - 1;
    let w = (id - cams[i].id) as f64 / (cams[j].id - cams[i].id) as f64;
    let r = p[i].rotation.slerp(&p[j].rotation, w);
    let v = transform(p[i], pivot()) * (1. - w) + transform(p[j], pivot()) * w;
    Pose::from_parts((v - r * pivot()).into(), r)
}
fn training(links: &[Link], ids: &[usize], weight: f64) -> Vec<[f64; 9]> {
    links
        .iter()
        .filter(|l| !l.held())
        .flat_map(|l| {
            l.points.iter().map(move |&(a, b)| {
                [
                    ids[l.i] as f64,
                    ids[l.j] as f64,
                    a.x,
                    a.y,
                    a.z,
                    b.x,
                    b.y,
                    b.z,
                    weight,
                ]
            })
        })
        .collect()
}
fn quality(cams: &[Camera], links: &[Link], ids: &[usize], p: &[Pose]) -> Result<[f64; 4]> {
    let mut pre = vec![];
    let mut post = vec![];
    let mut pairs = 0;
    let range = cams.last().unwrap().id - cams[0].id;
    for held in [true, false] {
        let (mut bad, mut long, mut count) = (0, 0, 0);
        for link in links.iter().filter(|l| l.held() == held) {
            let (i, j) = (link.i, link.j);
            if held {
                pairs += 1;
            }
            for &(a, b) in &link.points {
                let e = (transform(p[ids[i]], a) - transform(p[ids[j]], b)).norm();
                if !e.is_finite() {
                    return Err("Invalid residual".into());
                }
                count += 1;
                bad += usize::from(e > 10.);
                long += usize::from(e < 3. && cams[j].id - cams[i].id > range / 4);
                if held {
                    pre.push((a - b).norm());
                    post.push(e);
                }
            }
        }
        if bad * 100 > count {
            return Err("Too many gross trajectory conflicts".into());
        }
        if long < 10 {
            return Err("Insufficient long-baseline agreement".into());
        }
    }
    if pairs < 3 || pre.len() < 10 {
        return Err("Not enough independent validation pairs".into());
    }
    let scores = [
        quantile(pre.clone(), 0.5),
        quantile(post.clone(), 0.5),
        quantile(pre, 0.9),
        quantile(post, 0.9),
    ];
    if scores[1] >= scores[0] || scores[3] >= scores[2] {
        return Err(format!("No held-out improvement {scores:.3?}").into());
    }
    Ok(scores)
}
pub struct Graph<'a> {
    pub cameras: &'a [Camera],
    pub links: Vec<Link>,
}
// IR keyframes are sampled every 12 accepted pairs. A color exposure can
// lie only one pair from an IR keyframe. Weight adjacent corrections by
// inverse elapsed time so closely spaced nodes cannot drift independently.
fn interval_weight(cams: &[Camera], i: usize) -> f64 {
    (3000. / (cams[i].tick - cams[i - 1].tick) as f64).clamp(1., 12.)
}
pub struct Solution {
    knots: Vec<Camera>,
    delta: Vec<Pose>,
    pub corrected: Vec<Pose>,
    pub color_metrics: [f64; 4],
    pub ir_metrics: [f64; 4],
}
impl Solution {
    /// Apply the same pivot-aware corrections used by the volume to a tracked row.
    pub fn apply(&self, c: Camera) -> Pose {
        sample(&self.knots, &self.delta, c.id) * c.pose
    }
}
fn validate(g: &Graph<'_>) -> Result<()> {
    let n = g.cameras.len();
    if !(5..=600).contains(&n)
        || g.cameras
            .windows(2)
            .any(|w| w[0].id >= w[1].id || w[0].tick >= w[1].tick)
        || g.links.iter().any(|l| {
            l.i >= l.j
                || l.j >= n
                || l.points.len() < 7
                || l.points
                    .iter()
                    .any(|(a, b)| !a.iter().chain(b.iter()).all(|v| v.is_finite()))
        })
    {
        return Err("Invalid surface graph".into());
    }
    let seen = coverage(n, &g.links);
    if seen * 100 < n * 68 {
        return Err(format!(
            "Only {seen} of {n} linked views, need {}",
            (n * 68).div_ceil(100)
        )
        .into());
    }
    Ok(())
}

pub fn align(
    rgb: Graph<'_>,
    mut ir: Graph<'_>,
    depth: &[Vec<f32>],
    imu: &[Rate],
    check: &impl Fn() -> Result<()>,
    report: &mut impl FnMut(String),
) -> Result<Solution> {
    check()?;
    validate(&rgb)?;
    validate(&ir)?;
    let identity: Vec<_> = (0..rgb.cameras.len()).collect();
    let prior =
        crate::trajectory::optimize(identity.len(), training(&rgb.links, &identity, 1.), 1.)?;
    let hint: Vec<_> = ir
        .cameras
        .iter()
        .map(|c| sample(rgb.cameras, &prior, c.id))
        .collect();
    verify::screen(ir.cameras, depth, &mut ir.links, &hint, check)?;
    report(format!(
        "{} verified IR links, {}/{} linked views after checks",
        ir.links.len(),
        coverage(ir.cameras.len(), &ir.links),
        ir.cameras.len()
    ));
    validate(&ir)?;
    let mut cams = [rgb.cameras, ir.cameras].concat();
    cams.sort_by_key(|c| c.id);
    cams.dedup_by_key(|c| c.id);
    if cams.windows(2).any(|c| c[0].tick >= c[1].tick) {
        return Err("Inconsistent sensor times".into());
    }
    let lookup = |g: &Graph<'_>| {
        g.cameras
            .iter()
            .map(|c| cams.binary_search_by_key(&c.id, |x| x.id).unwrap())
            .collect::<Vec<_>>()
    };
    let (a, b) = (lookup(&rgb), lookup(&ir));
    let mut edges = training(&rgb.links, &a, 1.);
    edges.extend(training(&ir.links, &b, 0.28));
    let mut seen = vec![false; cams.len()];
    for e in &edges {
        seen[e[0] as usize] = true;
        seen[e[1] as usize] = true;
    }
    let mut last = cams[0].id;
    for (k, c) in cams.iter().enumerate() {
        if c.id - last > 160 {
            return Err("Unconstrained interval over four seconds".into());
        }
        if seen[k] {
            last = c.id;
        }
    }
    check()?;
    let initial =
        crate::trajectory::scheduled(cams.len(), edges, 1., |i| interval_weight(&cams, i))?;
    let spin = inertial::motion(&cams, &initial, imu)?;
    let p = bundle::adjust(
        &cams,
        &initial,
        [(&rgb.links, &a), (&ir.links, &b)],
        &spin,
        check,
    )?;
    let color_metrics = quality(rgb.cameras, &rgb.links, &a, &p)
        .map_err(|e| format!("Color verification failed. {e}"))?;
    let ir_metrics = quality(ir.cameras, &ir.links, &b, &p)
        .map_err(|e| format!("IR verification failed. {e}"))?;
    let positions: Vec<_> = p.iter().map(|&t| transform(t, pivot())).collect();
    let (index, peak) = positions
        .windows(2)
        .enumerate()
        .map(|(i, v)| {
            (
                i,
                (v[1] - v[0]).norm() / (cams[i + 1].id - cams[i].id) as f64,
            )
        })
        .max_by(|a, b| a.1.total_cmp(&b.1))
        .unwrap();
    let max = positions
        .iter()
        .map(|v| (v - pivot()).norm())
        .fold(0., f64::max);
    report(format!(
        "Peak displacement {max:.3} mm, peak step {peak:.3} mm/pair at {} to {}, color {color_metrics:.3?}, IR {ir_metrics:.3?}",
        cams[index].id,
        cams[index + 1].id
    ));
    if positions.iter().any(|v| !v.iter().all(|x| x.is_finite())) || max > 40. || peak > 3. {
        return Err("Implausible correction".into());
    }
    let corrected = ir
        .cameras
        .iter()
        .zip(b)
        .map(|(c, i)| p[i] * c.pose)
        .collect();
    Ok(Solution {
        knots: cams,
        delta: p,
        corrected,
        color_metrics,
        ir_metrics,
    })
}
