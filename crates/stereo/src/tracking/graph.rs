//! Offline anchored SE(3) pose graph. Edges map eye j into eye i.
use super::{Pose, Reference, V, project};
use crate::Result;
use nalgebra::{DMatrix, SVector};
type Twist = SVector<f64, 6>;
fn residual(p: Pose) -> Twist {
    let t = p.translation.vector;
    let a = p.rotation.scaled_axis() * 300.;
    Twist::new(
        t.x as f64, t.y as f64, t.z as f64, a.x as f64, a.y as f64, a.z as f64,
    )
}
fn dist(a: Pose, b: Pose) -> f32 {
    residual(a.inverse() * b).norm() as f32
}
struct Edge {
    i: usize,
    j: usize,
    rel: Pose,
    weight: f64,
}
fn solve(initial: &[Pose], edges: &[Edge]) -> Result<Vec<Pose>> {
    let n = initial.len();
    let mut poses = initial.to_vec();
    // Left increments in the common world frame. First-order log near identity,
    // with a shared weighted graph Laplacian for all six components.
    for _ in 0..12 {
        let mut h = DMatrix::<f64>::identity(n - 1, n - 1) * 0.015;
        let mut rhs = DMatrix::<f64>::zeros(n - 1, 6);
        for e in edges {
            let r = residual(poses[e.i] * e.rel * poses[e.j].inverse());
            let w = e.weight / (1. + r.norm_squared() / 9.);
            for (a, b, sign) in [(e.i, e.j, -1.), (e.j, e.i, 1.)] {
                if a == 0 {
                    continue;
                }
                h[(a - 1, a - 1)] += w;
                if b > 0 {
                    h[(a - 1, b - 1)] -= w;
                }
                for k in 0..6 {
                    rhs[(a - 1, k)] += sign * w * r[k];
                }
            }
        }
        let d = h.cholesky().ok_or("singular pose graph")?.solve(&rhs);
        if !d.iter().all(|x| x.is_finite()) {
            return Err("nonfinite graph".into());
        }
        if d.amax() < 0.00001 {
            break;
        }
        for i in 1..n {
            let v = |k| {
                V::new(
                    d[(i - 1, k)] as f32,
                    d[(i - 1, k + 1)] as f32,
                    d[(i - 1, k + 2)] as f32,
                )
            };
            poses[i] = Pose::new(v(0), v(3) / 300.) * poses[i];
            poses[i].rotation.renormalize();
        }
    }
    Ok(poses)
}
pub struct Key {
    pub index: usize,
    pub pose: Pose,
    pub(super) points: Vec<V>,
    reference: Reference,
}
impl Key {
    pub fn new(index: usize, pose: Pose, points: Vec<V>) -> Self {
        let reference = Reference::new(&points, Pose::identity());
        Self {
            index,
            pose,
            points,
            reference,
        }
    }
    // Fixed validation rays with a one-unit cost for missing correspondences.
    fn score(&self, other: &Self, rel: Pose, phase: usize) -> (f64, usize, usize) {
        let mut sum = 0.;
        let mut count = 0;
        let mut visible = 0;
        for &p in other.points.iter().skip(phase).step_by(34) {
            let depth = |x: Pose| {
                let q = x * p + x.translation.vector;
                let z = self.reference.grid[project(q)?].z;
                (z > 0.).then_some((q.z - z).abs().min(2.))
            };
            let depth = depth(rel);
            visible += usize::from(depth.is_some());
            sum += depth.unwrap_or(1.0) as f64;
            count += 1;
        }
        (sum, count, visible)
    }
}
fn revisit(p: &[Pose], i: usize, j: usize) -> bool {
    j >= i + 6
        && dist(p[i], p[j]) < 70.
        && p[i + 1..j]
            .iter()
            .any(|&x| dist(p[i], x) > dist(p[i], p[j]) + 30.)
}
/// First register keyframes against the previous fused model, then close loops.
pub fn refine_model(keys: &mut [Key], poses: &mut [Pose]) -> Result<String> {
    validate_span(keys, poses)?;
    let model = super::model::refine(keys, poses)?;
    let graph = refine(keys, poses, false)?;
    Ok(format!("{model}\n{graph}"))
}
pub fn optimize(keys: &[Key], poses: &mut [Pose]) -> Result<String> {
    refine(keys, poses, false)
}
/// Retain the measured map as a trust region, even when the background dominates ICP.
pub fn refine(keys: &[Key], poses: &mut [Pose], anchored: bool) -> Result<String> {
    validate_span(keys, poses)?;
    let p: Vec<_> = keys.iter().map(|k| k.pose).collect();
    run_graph(keys, poses, anchored, p)
}
fn validate_span(keys: &[Key], poses: &[Pose]) -> Result<()> {
    if keys.len() < 3
        || keys.len() > 64
        || keys[0].index != 0
        || keys.last().unwrap().index + 1 != poses.len()
        || keys.windows(2).any(|a| a[0].index >= a[1].index)
    {
        return Err("invalid keyframe span".into());
    }
    Ok(())
}
fn run_graph(keys: &[Key], poses: &mut [Pose], anchored: bool, p: Vec<Pose>) -> Result<String> {
    let mut edges = vec![];
    let mut loops = 0;
    let mut pairs = vec![];
    let mut attempts = 0;
    for j in 1..p.len() {
        edges.push(Edge {
            i: j - 1,
            j,
            rel: p[j - 1].inverse() * p[j],
            weight: 0.7,
        });
        let mut candidates: Vec<_> = (0..j).filter(|&i| revisit(&p, i, j)).collect();
        candidates.sort_by(|&a, &b| dist(p[a], p[j]).total_cmp(&dist(p[b], p[j])));
        candidates.truncate(3);
        candidates.extend(j.saturating_sub(2)..j);
        for i in candidates {
            let (a, b) = (&keys[i], &keys[j]);
            let base = p[i].inverse() * p[j];
            let closure = j - i > 2;
            attempts += usize::from(closure);
            let Some((f, _, e)) = a.reference.align(&b.points, base) else {
                continue;
            };
            let Some((r, _, g)) = b.reference.align(&a.points, base.inverse()) else {
                continue;
            };
            if e.max(g) > 0.85 || dist(f, r.inverse()) > 2. || dist(f, base) > 10. {
                continue;
            }
            let rel = f.lerp_slerp(&r.inverse(), 0.5);
            let (before, n, visible) = a.score(b, base, 5);
            let (after, _, new_visible) = a.score(b, rel, 5);
            if n < 120 || new_visible * 10 < visible * 9 || after > before * 1.01 {
                continue;
            }
            loops += usize::from(closure);
            edges.push(Edge {
                i,
                j,
                rel,
                weight: if closure { 2. } else { 1. },
            });
            pairs.push((i, j));
        }
    }
    if pairs.is_empty() {
        return Err("no verified geometric edges".into());
    }
    let solution = solve(&p, &edges)?;
    let score = |x: &[Pose]| {
        let mut s = 0.;
        let mut n = 0;
        let mut seen = 0;
        for &(i, j) in &pairs {
            for (a, b) in [(i, j), (j, i)] {
                let (v, c, vis) = keys[a].score(&keys[b], x[a].inverse() * x[b], 13);
                seen += vis;
                s += v;
                n += c;
            }
        }
        (s / n as f64, seen)
    };
    let (before, seen) = score(&p);
    let mut best = before;
    let mut result = p.clone();
    for alpha in [1., 0.5, 0.25, 0.125, 0.0625] {
        if !anchored && alpha < 0.25 {
            continue;
        }
        let candidate: Vec<_> = p
            .iter()
            .zip(&solution)
            .map(|(a, b)| a.lerp_slerp(b, alpha))
            .collect();
        if anchored
            && (loops == 0
                || candidate.iter().zip(&p).any(|(&a, &b)| {
                    let d = a * b.inverse();
                    [
                        V::new(0., 0., 320.),
                        V::new(100., 80., 300.),
                        V::new(-100., -80., 300.),
                    ]
                    .iter()
                    .any(|&v| (d * v + d.translation.vector - v).norm() > 0.45)
                }))
        {
            continue;
        }
        let (cost, vis) = score(&candidate);
        if vis * 100 < seen * 99 {
            continue;
        }
        if cost < best && candidate.iter().zip(&p).all(|(&a, &b)| dist(a, b) < 12.) {
            best = cost;
            result = candidate;
        }
    }
    if pairs.len() < 3 || best >= before * 0.9999 {
        best = before;
    }
    if best < before {
        for j in 1..keys.len() {
            let (lo, hi) = (keys[j - 1].index, keys[j].index);
            let correction = |k: usize| result[k] * p[k].inverse();
            for (idx, pose) in poses[lo + 1..=hi].iter_mut().enumerate() {
                *pose = correction(j - 1)
                    .lerp_slerp(&correction(j), (idx + 1) as f32 / (hi - lo) as f32)
                    * *pose;
                pose.rotation.renormalize();
            }
        }
    }
    Ok(format!(
        "{} keys, {} geometric edges, {loops}/{attempts} loop candidates verified, capped depth residual {before:.6} -> {best:.6}, applied {}",
        p.len(),
        pairs.len(),
        best < before
    ))
}
#[test]
fn drift_and_outlier() {
    let p: Vec<_> = (0..11)
        .map(|i| {
            Pose::new(
                V::new(i as f32 * 0.1, 0., 0.),
                V::new(0., 0.0001 * i as f32, 0.),
            )
        })
        .collect();
    let mut edges: Vec<_> = (1..p.len())
        .map(|j| Edge {
            i: j - 1,
            j,
            rel: p[j - 1].inverse() * p[j],
            weight: 1.,
        })
        .collect();
    edges.push(Edge {
        i: 0,
        j: 10,
        rel: Pose::identity(),
        weight: 3.,
    });
    edges.push(Edge {
        i: 0,
        j: 8,
        rel: Pose::translation(500., 0., 0.),
        weight: 1.,
    });
    let x = solve(&p, &edges).unwrap();
    assert_eq!(x[0], p[0]);
    assert!(dist(x[0], x[10]) < 0.1);
    assert!(!revisit(&p, 0, 10));
    let mut q = p;
    q[5] = Pose::translation(80., 0., 0.);
    assert!(revisit(&q, 0, 10));
}
#[test]
fn geometric_return() {
    // A relief surface viewed on an out-and-back path. Only the input trajectory drifts.
    let scene: Vec<_> = (85..230)
        .flat_map(|y| {
            (250..530).map(move |x| {
                let x = x as f32 - 384.;
                let y = y as f32 * 2. - 316.;
                let z = 300. + 11. * (x / 42.).sin() + 9. * (y / 36.).cos();
                V::new(x, y, 660.) * (z / 660.)
            })
        })
        .collect();
    let mut poses = vec![];
    let mut keys = vec![];
    for i in 0..9 {
        let z = i.min(8 - i) as f32 * 10.;
        let pose = Pose::translation(0., 0., z + i as f32 * 0.1);
        poses.push(pose);
        keys.push(Key::new(
            i,
            pose,
            scene.iter().map(|p| p - V::z() * z).collect(),
        ));
    }
    let mut modeled = poses.clone();
    let report = optimize(&keys, &mut poses).unwrap();
    let tested = refine_model(&mut keys, &mut modeled).unwrap();
    assert!(tested.contains("model accepted"));
    assert_eq!(modeled[0], Pose::identity());
    assert!(dist(modeled[0], modeled[8]) < 0.5);
    println!("{report}");
    assert!(report.contains("applied true"));
    assert_eq!(poses[0], Pose::identity());
    assert!(dist(poses[0], poses[8]) < 0.4);
}
