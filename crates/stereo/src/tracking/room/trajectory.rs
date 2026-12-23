//! Metric visual observations for the Room trajectory optimizer.
use super::Pose;
#[derive(Clone, Copy)]
pub struct Tie {
    pub earlier: u32,
    pub later: u32,
    pub relative: Pose,
    pub links: usize,
}
#[derive(Default)]
pub struct Constraints {
    pub ties: Vec<Tie>,
    pub applied: Vec<(u32, Pose)>,
}
use super::V;
use nalgebra::UnitQuaternion;
use std::collections::HashMap;

#[derive(Default, Debug)]
pub struct Audit {
    pub links: usize,
    pub revisits: usize,
    pub checks: usize,
    pub before_mm: f32,
    pub after_mm: f32,
    pub max_change_mm: f32,
    pub max_yaw_rad: f32,
    pub applied: bool,
}
struct Edge {
    a: usize,
    b: usize,
    relative: Pose,
    weight: f32,
    visual: bool,
}
fn energy(x: &[V]) -> f32 {
    x.iter().map(V::norm_squared).sum()
}

// Solve x[b]-x[a] = measurement on a sparse connected graph with
// x[0] fixed. The same normal equations serve all three components.
fn solve(n: usize, edges: &[Edge], obs: &[V], weights: &[f32]) -> Vec<V> {
    let mut x = vec![V::zeros(); n];
    let mut residual = x.clone();
    for ((e, v), w) in edges.iter().zip(obs).zip(weights) {
        let t = *v * *w;
        residual[e.a] -= t;
        residual[e.b] += t;
    }
    residual[0] = V::zeros();
    let mut search = residual.clone();
    let mut tmp = x.clone();
    let mut prev = energy(&residual);
    let tolerance = (prev * 1e-11).max(1e-15);
    for _ in 0..(2 * n).min(1600) {
        if prev < tolerance {
            break;
        }
        tmp.fill(V::zeros());
        for (e, w) in edges.iter().zip(weights) {
            let t = (search[e.b] - search[e.a]) * *w;
            tmp[e.a] -= t;
            tmp[e.b] += t;
        }
        tmp[0] = V::zeros();
        let den = tmp.iter().zip(&search).map(|(a, b)| a.dot(b)).sum::<f32>();
        if den <= 0. {
            break;
        }
        let alpha = prev / den;
        for i in 1..n {
            x[i] += search[i] * alpha;
            residual[i] -= tmp[i] * alpha;
        }
        let next = energy(&residual);
        for i in 1..n {
            search[i] = residual[i] + search[i] * (next / prev);
        }
        prev = next;
    }
    x
}

fn residual(a: Pose, b: Pose, rel: Pose) -> f32 {
    let target = a * rel;
    (target.translation.vector - b.translation.vector).norm()
        + 1000. * target.rotation.angle_to(&b.rotation)
}

fn optimize(poses: &[Pose], up: V, edges: &[Edge]) -> Vec<Pose> {
    let mut weights: Vec<_> = edges.iter().map(|e| e.weight).collect();
    let angles: Vec<_> = edges
        .iter()
        .map(|e| {
            let predicted = poses[e.a].rotation * e.relative.rotation;
            let yaw = (predicted * poses[e.b].rotation.inverse())
                .scaled_axis()
                .dot(&up);
            V::x() * yaw
        })
        .collect();
    let mut fixed = poses.to_vec();
    for _ in 0..3 {
        let heading = solve(poses.len(), edges, &angles, &weights);
        for ((p, src), q) in fixed.iter_mut().zip(poses).zip(heading) {
            p.rotation = UnitQuaternion::from_scaled_axis(up * q.x) * src.rotation;
        }
        let shifts: Vec<_> = edges
            .iter()
            .map(|e| {
                fixed[e.a].rotation * e.relative.translation.vector + poses[e.a].translation.vector
                    - poses[e.b].translation.vector
            })
            .collect();
        let transit = solve(poses.len(), edges, &shifts, &weights);
        for ((p, src), t) in fixed.iter_mut().zip(poses).zip(transit) {
            p.translation.vector = src.translation.vector + t;
        }
        for (w, e) in weights.iter_mut().zip(edges) {
            if e.visual {
                let r = residual(fixed[e.a], fixed[e.b], e.relative);
                *w = e.weight / (1. + (r / 55.).powi(2));
            }
        }
    }
    fixed
}

impl Constraints {
    /// Only one continuous wireless Room take. No poses are created for
    /// discarded frames. Validation compares different query times from
    /// training, keeping all matches of a query in the same partition.
    pub fn refine(&self, ticks: &[u32], poses: &mut [Pose], up: V) -> Audit {
        let mut report = Audit::default();
        let Some(up) = up.try_normalize(0.8) else {
            return report;
        };
        let n = poses.len();
        if n < 80
            || n != ticks.len()
            || n > 24000
            || self.ties.len() < 20
            || self.ties.len() >= 64000
        {
            return report;
        }
        let index: HashMap<_, _> = ticks
            .iter()
            .copied()
            .enumerate()
            .map(|(i, k)| (k, i))
            .collect();
        if index.len() != n {
            return report;
        }
        let corrections: HashMap<_, _> = self.applied.iter().copied().collect();
        let mut keep = vec![false; n];
        for i in (0..n).step_by(12) {
            keep[i] = true
        }
        keep[n - 1] = true;
        for t in &self.ties {
            if let (Some(&i), Some(&j)) = (index.get(&t.earlier), index.get(&t.later)) {
                keep[i] = true;
                keep[j] = true;
            }
        }
        for i in 1..n {
            if corrections.contains_key(&ticks[i]) || ticks[i].wrapping_sub(ticks[i - 1]) > 501 {
                keep[i] = true;
                keep[i - 1] = true;
            }
        }
        let ids: Vec<_> = (0..n).filter(|&i| keep[i]).collect();
        let mut slots = vec![0usize; n];
        for (k, &i) in ids.iter().enumerate() {
            slots[i] = k
        }
        let nodes: Vec<_> = ids.iter().map(|&i| poses[i]).collect();
        let mut edges = vec![];
        let mut checks = vec![];
        let mut counts = vec![0usize; n];
        let mut span = std::collections::HashSet::new();
        let mut tests = std::collections::HashSet::new();
        for t in &self.ties {
            if let Some(&j) = index.get(&t.later) {
                counts[j] += 1
            }
        }
        for t in &self.ties {
            let (Some(&i), Some(&j)) = (index.get(&t.earlier), index.get(&t.later)) else {
                continue;
            };
            if j <= i || j - i < 16 {
                continue;
            }
            let edge = Edge {
                a: slots[i],
                b: slots[j],
                relative: t.relative,
                weight: (t.links as f32 / 20.).clamp(0.45, 2.) / (counts[j] as f32).sqrt(),
                visual: true,
            };
            if (ticks[j] / 3000).is_multiple_of(5) {
                tests.insert(ticks[j] / 3000);
                checks.push(edge);
            } else {
                if j - i >= 200 {
                    report.revisits += 1;
                    span.insert(ticks[j] / 3000);
                }
                edges.push(edge);
            }
        }
        report.links = edges.len();
        report.checks = checks.len();
        if span.len() < 3
            || tests.len() < 3
            || checks.len() < 10
            || report.revisits < 6
            || edges.len() < 20
        {
            return report;
        }
        for (k, w) in ids.windows(2).enumerate() {
            let (i, j) = (w[0], w[1]);
            // A visual update already applied to the live map is not a
            // measured camera step. Undo it once, before adding odometry.
            let mut raw = poses[j];
            if let Some(c) = corrections.get(&ticks[j]) {
                raw = c.inverse() * raw;
            }
            let dt = ticks[j].wrapping_sub(ticks[i]) as f32;
            // Dense, distributed loop evidence can correct integrated drift.
            // Sparse tracks retain the stronger local motion prior.
            let prior = if span.len() >= 12
                && tests.len() >= 8
                && report.revisits >= 100
                && report.checks >= 50
            {
                10.
            } else {
                35.
            };
            let weight = prior / (dt / 400.).clamp(1., 100.);
            edges.push(Edge {
                a: k,
                b: k + 1,
                relative: poses[i].inverse() * raw,
                weight,
                visual: false,
            });
        }
        let solved = optimize(&nodes, up, &edges);
        let cost = |p: &[Pose]| {
            checks
                .iter()
                .map(|e| residual(p[e.a], p[e.b], e.relative).min(500.))
                .sum::<f32>()
                / checks.len() as f32
        };
        report.before_mm = cost(&nodes);
        report.after_mm = cost(&solved);
        let mut result = poses.to_vec();
        for (k, w) in ids.windows(2).enumerate() {
            let (i, j) = (w[0], w[1]);
            let first = solved[k] * nodes[k].inverse();
            let last = solved[k + 1] * nodes[k + 1].inverse();
            for u in i + 1..=j {
                let alpha = (u - i) as f32 / (j - i) as f32;
                let q = if u == j {
                    solved[k + 1]
                } else {
                    first.lerp_slerp(&last, alpha) * poses[u]
                };
                let d = (q.translation.vector - poses[u].translation.vector).norm();
                let angle = q.rotation.angle_to(&poses[u].rotation);
                if !(d.is_finite() && angle.is_finite()) {
                    return report;
                }
                report.max_change_mm = report.max_change_mm.max(d);
                report.max_yaw_rad = report.max_yaw_rad.max(angle);
                result[u] = q;
            }
        }
        if report.max_change_mm < 850.
            && report.max_yaw_rad < 0.25
            && report.after_mm < 0.98 * report.before_mm
        {
            report.applied = true;
            poses.copy_from_slice(&result);
        }
        report
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    #[ignore = "Local Room trace plus matching visual links"]
    fn trajectory_trace() {
        use nalgebra::Quaternion;
        use std::io::Write;
        let path = std::path::PathBuf::from(std::env::var_os("DEPTHLAB_ROOM_TRACE").unwrap());
        let mut c = Constraints::default();
        fn pose(v: &[&str]) -> Pose {
            let p = |i: usize| v[i].parse::<f32>().unwrap();
            Pose::from_parts(
                V::new(p(0), p(1), p(2)).into(),
                UnitQuaternion::new_normalize(Quaternion::new(p(6), p(3), p(4), p(5))),
            )
        }
        for row in std::fs::read_to_string(path.with_extension("links.csv"))
            .unwrap()
            .lines()
        {
            let v: Vec<_> = row.split(',').collect();
            let earlier = v[0].parse().unwrap();
            let later = v[1].parse().unwrap();
            let relative = pose(&v[3..]);
            if earlier == later {
                c.applied.push((later, relative))
            } else {
                c.ties.push(Tie {
                    earlier,
                    later,
                    relative,
                    links: v[2].parse().unwrap(),
                })
            }
        }
        let mut ticks = vec![];
        let mut poses = vec![];
        for row in std::fs::read_to_string(&path).unwrap().lines().skip(1) {
            let v: Vec<_> = row.split(',').collect();
            if v[5] == "true" && !v[10].is_empty() {
                ticks.push(v[1].parse().unwrap());
                poses.push(pose(&v[10..]));
            }
        }
        let v: Vec<_> = std::env::var("DEPTHLAB_UP")
            .unwrap()
            .split(',')
            .map(|s| s.parse::<f32>().unwrap())
            .collect();
        let audit = c.refine(&ticks, &mut poses, V::new(v[0], v[1], v[2]));
        println!("{audit:?}");
        let mut output =
            std::fs::File::create_new(std::env::var_os("DEPTHLAB_TRAJECTORY_OUT").unwrap())
                .unwrap();
        writeln!(output, "tick,tx,ty,tz,qx,qy,qz,qw").unwrap();
        for (t, p) in ticks.into_iter().zip(poses) {
            let a = p.translation.vector;
            let b = p.rotation.quaternion();
            writeln!(
                output,
                "{t},{},{},{},{},{},{},{}",
                a.x, a.y, a.z, b.i, b.j, b.k, b.w
            )
            .unwrap()
        }
    }
}

#[cfg(test)]
mod synthetic {
    use super::*;
    fn path() -> (Vec<Pose>, Vec<u32>, Constraints) {
        let poses = (0..600)
            .map(|i| Pose::translation(i as f32 * 0.4, 0., 0.))
            .collect();
        let ticks = (0..600).map(|i| i * 400).collect();
        let ties = (250..600)
            .step_by(4)
            .map(|j| Tie {
                earlier: (j - 250) * 400,
                later: j * 400,
                links: 25,
                relative: Pose::identity(),
            })
            .collect();
        (
            poses,
            ticks,
            Constraints {
                ties,
                applied: vec![],
            },
        )
    }
    #[test]
    fn independent_revisits_can_remove_drift_without_moving_origin() {
        let (mut p, t, c) = path();
        let audit = c.refine(&t, &mut p, V::y());
        assert!(audit.applied && audit.after_mm < audit.before_mm * 0.2);
        assert_eq!(p[0], Pose::identity());
        assert!((p[510].translation.vector - p[260].translation.vector).norm() < 20.);
    }
    #[test]
    fn no_change_on_duplicate_times_single_revisit_or_bad_holdout() {
        let (mut p, t, mut c) = path();
        let orig = p.clone();
        assert!(!c.refine(&vec![0; t.len()], &mut p, V::y()).applied);
        for e in &mut c.ties {
            if (e.later / 3000).is_multiple_of(5) {
                e.relative = Pose::translation(100., 0., 0.)
            }
        }
        assert!(!c.refine(&t, &mut p, V::y()).applied);
        c.ties = vec![c.ties[0]; 150];
        assert!(!c.refine(&t, &mut p, V::y()).applied);
        assert_eq!(p, orig);
    }
}
