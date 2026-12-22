//! Small rigid corrections for stereo-only finishing. Match overlapping, locally smooth
//! depth samples across the scan. Never alter live poses or the input depth maps.
use super::{Edge, M, Pose, V, X, solve};
use crate::Result;
use nalgebra::{Matrix3, UnitQuaternion, Vector3};

type P = Vector3<f32>;
type R = Matrix3<f32>;

pub struct DepthView<'a> {
    pub rows: [f32; 12],
    pub depth: &'a [f32],
}
pub struct Alignment {
    pub rows: Vec<[f32; 12]>,
    pub before: f64,
    pub after: f64,
    pub samples: usize,
    pub applied: bool,
    pub revisits: usize,
}
#[derive(Clone, Copy)]
struct Camera {
    r: R,
    t: P,
}
impl Camera {
    fn from(rows: [f32; 12]) -> Self {
        let r = R::from_fn(|i, j| rows[4 * i + j]);
        let t = P::new(rows[3], rows[7], rows[11]);
        Self { r, t }
    }
    fn rows(self) -> [f32; 12] {
        std::array::from_fn(|k| {
            if k % 4 == 3 {
                self.t[k / 4]
            } else {
                self.r[(k / 4, k % 4)]
            }
        })
    }
    fn shift(self, p: &Pose) -> Self {
        let r = self.r
            * p.rotation
                .to_rotation_matrix()
                .matrix()
                .transpose()
                .cast::<f32>();
        Self {
            r,
            t: self.t - r * p.translation.vector.cast::<f32>(),
        }
    }
}
#[derive(Clone, Copy)]
struct Sample {
    p: P,
    n: P,
}
fn sample(z: &[f32], x: usize, y: usize) -> Option<Sample> {
    let i = y * 768 + x;
    let d = z[i];
    if !(100.0..=600.).contains(&d) {
        return None;
    }
    let [l, r, t, b] = [i - 4, i + 4, i - 3072, i + 3072].map(|k| z[k]);
    let range = (d * 0.012).min(5.);
    if [l, r, t, b]
        .iter()
        .any(|a| !a.is_finite() || (*a - d).abs() > range)
        || (l + r - 2. * d).abs() > 1.1
        || (t + b - 2. * d).abs() > 1.1
    {
        return None;
    }
    let ray = P::new((x as f32 - 383.75) / 660., (y as f32 - 315.75) / 660., 1.);
    let dx = (r - l) * 82.5 / d;
    let dy = (b - t) * 82.5 / d;
    let n = P::new(-dx, -dy, 1. + ray.x * dx + ray.y * dy).normalize();
    (n.dot(&ray) > 0.4).then_some(Sample { p: ray * d, n })
}
fn samples(z: &[f32], offset: usize) -> Vec<Sample> {
    (offset..628)
        .step_by(14)
        .flat_map(|y| {
            (offset..764)
                .step_by(14)
                .filter_map(move |x| sample(z, x, y))
        })
        .collect()
}
struct Match {
    a: P,
    b: P,
    n: P,
}
fn pairs(a: Camera, b: Camera, source: &[Sample], dest: &[f32], mut add: impl FnMut(Match)) {
    let r = b.r * a.r.transpose();
    let t = b.t - r * a.t;
    for s in source {
        let q = r * s.p + t;
        if q.z < 95. {
            continue;
        }
        let x = (q.x * 660. / q.z + 383.75).round() as i32;
        let y = (q.y * 660. / q.z + 315.75).round() as i32;
        if !(4..764).contains(&x) || !(4..628).contains(&y) {
            continue;
        }
        if let Some(v) = sample(dest, x as usize, y as usize)
            && (r * s.n).dot(&v.n) > 0.85
        {
            add(Match {
                a: q,
                b: v.p,
                n: v.n,
            })
        }
    }
}
#[derive(Default, Clone, Copy)]
struct Score {
    hits: usize,
    seen: usize,
    sum: f64,
}
impl Score {
    fn push(&mut self, m: Match) {
        let d = (m.a - m.b).dot(&m.n).abs();
        self.seen += 1;
        self.hits += usize::from((m.a.z - m.b.z).abs() < 4. && d < 2.);
        self.sum += f64::from(d.min(2.));
    }
    fn mean(self) -> f64 {
        self.sum / self.seen.max(1) as f64
    }
    fn valid(self) -> bool {
        self.seen >= 45 && self.hits * 100 >= self.seen * 55
    }
}
fn score(a: Camera, b: Camera, s: &[Sample], d: &[f32]) -> Score {
    let mut out = Score::default();
    pairs(a, b, s, d, |m| out.push(m));
    out
}
fn evaluate(
    c: &[Camera],
    s: &[Vec<Sample>],
    v: &[DepthView],
    links: &[(usize, usize)],
) -> (Score, Vec<Score>) {
    let mut total = Score::default();
    let mut local = vec![Score::default(); c.len()];
    for &(i, j) in links {
        for (a, b) in [(i, j), (j, i)] {
            let sc = score(c[a], c[b], &s[a], v[b].depth);
            for dst in [&mut total, &mut local[a]] {
                dst.seen += sc.seen;
                dst.sum += sc.sum;
                dst.hits += sc.hits;
            }
        }
    }
    (total, local)
}
fn regressed(a: Score, b: Score) -> bool {
    a.seen >= 200 && (b.seen * 4 < a.seen * 3 || b.mean() > a.mean() * 1.25 + 0.15)
}
fn eligible(before: Score, after: Score) -> bool {
    before.seen >= 1000
        && after.seen * 100 >= before.seen * 98
        && after.hits * 100 >= before.hits * 99
        && after.mean() < 0.96 * before.mean()
}
// Index occupied world tiles, then verify each proposed loop against both
// measured images. Rank deterministically and spread hypotheses across time.
// The index only proposes pairs. It cannot add a pose constraint by itself.
fn spatial(
    c: &[Camera],
    train: &[Vec<Sample>],
    views: &[DepthView],
    check: &impl Fn() -> Result<()>,
) -> Result<Vec<(usize, usize)>> {
    use std::collections::HashMap;
    let mut index = HashMap::<[i32; 3], Vec<usize>>::new();
    let mut sizes = Vec::new();
    let mut loops = Vec::new();
    for (j, cloud) in train.iter().enumerate() {
        if j % 8 == 0 {
            check()?;
        }
        let cam = c[j];
        let mut tiles = cloud
            .iter()
            .map(|s| {
                let p = cam.r.transpose() * (s.p - cam.t);
                [p.x, p.y, p.z].map(|v| (v / 12.).floor() as i32)
            })
            .collect::<Vec<_>>();
        tiles.sort_unstable();
        tiles.dedup();
        sizes.push(tiles.len());
        let mut counts = vec![0usize; j];
        for tile in tiles {
            let list = index.entry(tile).or_default();
            for &i in list.iter() {
                counts[i] += 1;
            }
            list.push(j);
        }
        let mut candidates = counts
            .into_iter()
            .enumerate()
            .filter_map(|(i, n)| {
                let sum = sizes[i] + sizes[j];
                (j - i >= 12 && n >= 20 && 10 * n >= sum)
                    .then(|| (std::cmp::Reverse(n * 10000 / sum), i))
            })
            .collect::<Vec<_>>();
        candidates.sort_unstable();
        let mut used = Vec::<usize>::new();
        for (_, i) in candidates.into_iter().take(80) {
            if used.iter().any(|v| v.abs_diff(i) < 10) {
                continue;
            }
            used.push(i);
            let confirmed = |a: usize, b: usize| {
                let mut s = Score::default();
                let mut normals = P::zeros();
                pairs(c[a], c[b], &train[a], views[b].depth, |m| {
                    let n = m.n;
                    let old = s.hits;
                    s.push(m);
                    if s.hits > old {
                        normals += n;
                    }
                });
                // Flat patches alone do not identify an arbitrary return.
                s.hits >= 80 && s.hits * 10 >= s.seen * 7 && normals.norm() < 0.993 * s.hits as f32
            };
            if confirmed(i, j) && confirmed(j, i) {
                loops.push((i, j));
            }
            if used.len() >= 4 {
                break;
            }
        }
    }
    Ok(loops)
}
pub fn revisit_links(
    views: &[DepthView],
    check: &impl Fn() -> Result<()>,
) -> Result<Vec<(usize, usize)>> {
    if views.len() > 600
        || views
            .iter()
            .any(|v| v.depth.len() != 768 * 632 || v.rows.iter().any(|v| !v.is_finite()))
    {
        return Err("Invalid spatial link input".into());
    }
    let c = views
        .iter()
        .map(|v| Camera::from(v.rows))
        .collect::<Vec<_>>();
    let train = views
        .iter()
        .map(|v| samples(v.depth, 5))
        .collect::<Vec<_>>();
    spatial(&c, &train, views, check)
}
/// Inputs must already have passed calibration, pose, and depth validation.
pub fn align(views: &[DepthView], check: &impl Fn() -> Result<()>) -> Result<Alignment> {
    let n = views.len();
    if !(6..=400).contains(&n)
        || views
            .iter()
            .any(|v| v.depth.len() != 768 * 632 || v.rows.iter().any(|x| !x.is_finite()))
    {
        return Err("Invalid depth alignment input".into());
    }
    let base: Vec<_> = views.iter().map(|v| Camera::from(v.rows)).collect();
    let mut cameras = base.clone();
    let mut poses = vec![Pose::identity(); n];
    let train: Vec<_> = views.iter().map(|v| samples(v.depth, 5)).collect();
    let hold: Vec<_> = views.iter().map(|v| samples(v.depth, 12)).collect();
    // A fixed set of temporal separations bounds work even for long takes.
    // Both directions must overlap before a pair enters the fit. Use different
    // source pixels for the acceptance test, retaining the original pair list.
    let mut links = vec![];
    for j in 1..n {
        if j % 16 == 0 {
            check()?;
        }
        for d in [1, 3, 9, 22, 40, 64, 80, 96, 120, 144, 176, 208, 256, 320] {
            let Some(i) = j.checked_sub(d) else { continue };
            if score(base[i], base[j], &train[i], views[j].depth).valid()
                && score(base[j], base[i], &train[j], views[i].depth).valid()
            {
                links.push((i, j));
            }
        }
    }
    let temporal = links.len();
    for link in spatial(&base, &train, views, check)? {
        if !links.contains(&link) {
            links.push(link);
        }
    }
    let (before, old) = evaluate(&base, &hold, views, &links);
    let mut result = Alignment {
        rows: views.iter().map(|v| v.rows).collect(),
        before: before.mean(),
        after: before.mean(),
        samples: before.seen,
        applied: false,
        revisits: links.len() - temporal,
    };
    if before.seen < 1000 {
        return Ok(result);
    }
    let pivot = X::new(0., 0., 300.);
    let reg = M::from_diagonal(&V::new(4., 4., 4., 1., 1., 1.));
    // Recompute projective correspondences after each rigid update. The block
    // solve anchors camera zero. Scale angular terms by a 150 mm lever arm.
    for cut in [2., 1.3, 0.85, 0.6, 0.45] {
        check()?;
        let mut edges = Vec::new();
        let mut rhs = vec![V::zeros(); n];
        let now: Vec<_> = poses
            .iter()
            .map(|p| {
                let mut a = V::zeros();
                a.fixed_rows_mut::<3>(0)
                    .copy_from(&(p.rotation.scaled_axis() * 150.));
                a.fixed_rows_mut::<3>(3)
                    .copy_from(&(p.rotation * pivot + p.translation.vector - pivot));
                a
            })
            .collect();
        for j in 1..n {
            // Tie each view weakly to its tracked position and more strongly
            // to its predecessor. An unconstrained plane must not slide freely.
            for (i, w) in [(0, 0.6), (j - 1, 35.)] {
                let h = reg * w;
                let b = h * (now[i] - now[j]);
                rhs[i] -= b;
                rhs[j] += b;
                edges.push(Edge { i, j, h });
            }
        }
        for &(i, j) in &links {
            let mut h = M::zeros();
            let mut rhs_i = V::zeros();
            for (a, b, sign) in [(i, j, 1.), (j, i, -1.)] {
                let dest = cameras[b];
                pairs(cameras[a], dest, &train[a], views[b].depth, |m| {
                    if (m.a.z - m.b.z).abs() > 5. {
                        return;
                    }
                    let e = f64::from((m.a - m.b).dot(&m.n));
                    let w = 1. / (1. + (e / cut).powi(2));
                    let normal = (dest.r.transpose() * m.n).cast::<f64>();
                    let pos = (dest.r.transpose() * (m.b - dest.t)).cast::<f64>();
                    let rot = ((pos - pivot) / 150.).cross(&normal);
                    let v = V::new(rot.x, rot.y, rot.z, normal.x, normal.y, normal.z);
                    h += v * v.transpose() * w;
                    rhs_i -= v * (sign * e * w);
                });
            }
            rhs[i] += rhs_i;
            rhs[j] -= rhs_i;
            edges.push(Edge { i, j, h });
        }
        let Ok(delta) = solve(&edges, rhs) else {
            return Ok(result);
        };
        for (i, v) in delta.into_iter().enumerate() {
            let rot = UnitQuaternion::from_scaled_axis(v.fixed_rows::<3>(0).into_owned() / 150.);
            let t = v.fixed_rows::<3>(3).into_owned() + pivot - rot * pivot;
            poses[i] = Pose::from_parts(t.into(), rot) * poses[i];
            let p = poses[i];
            if !v.iter().all(|x| x.is_finite())
                || p.rotation.angle() > 0.035
                || (p.rotation * pivot + p.translation.vector - pivot).norm() > 6.
            {
                return Ok(result);
            }
            cameras[i] = base[i].shift(&p);
        }
    }
    check()?;
    let (after, new) = evaluate(&cameras, &hold, views, &links);
    result.after = after.mean();
    if eligible(before, after) && !old.into_iter().zip(new).any(|(a, b)| regressed(a, b)) {
        result.rows = cameras.into_iter().map(Camera::rows).collect();
        result.applied = true;
    }
    Ok(result)
}

/// Reject foreground samples contradicted by repeated observations of free
/// space. Unknown and nearer depths do not vote against a point. Depth values
/// are never synthesized or pulled to the consensus plane.
pub fn screen(
    full: &mut [f32],
    i: usize,
    views: &[DepthView],
    poses: &[[f32; 12]],
) -> Result<(usize, usize)> {
    if full.len() != 1536 * 1264
        || views.len() != poses.len()
        || i >= views.len()
        || views.iter().any(|v| v.depth.len() != 768 * 632)
    {
        return Err("Unexpected depth screening dimensions".into());
    }
    let src = Camera::from(poses[i]);
    let mut neighbors = vec![];
    for gap in [1, 3, 7, 15, 32, 64, 96] {
        for j in [i.checked_sub(gap), i.checked_add(gap)]
            .into_iter()
            .flatten()
            .filter(|&j| j < views.len())
        {
            let dst = Camera::from(poses[j]);
            let r = dst.r * src.r.transpose();
            neighbors.push((r, dst.t - r * src.t, views[j].depth));
        }
    }
    let mut seen = 0;
    let mut dropped = 0;
    for (k, z) in full.iter_mut().enumerate() {
        if *z == 0. {
            continue;
        }
        if !(100.0..=600.).contains(z) {
            return Err("Invalid full-resolution depth".into());
        }
        seen += 1;
        let p = P::new((k % 1536) as f32 - 768., (k / 1536) as f32 - 632., 1320.) * (*z / 1320.);
        let mut yes = 0;
        let mut no = 0;
        for &(r, t, d) in &neighbors {
            let q = r * p + t;
            if q.z < 95. {
                continue;
            }
            let u = (q.x * 660. / q.z + 383.75).round() as i32;
            let v = (q.y * 660. / q.z + 315.75).round() as i32;
            if !(1..767).contains(&u) || !(1..631).contains(&v) {
                continue;
            }
            let a = (u + 768 * v) as usize;
            let tol = (q.z * 0.0026).clamp(0.7, 1.4);
            let delta = d[a] - q.z;
            if delta.abs() <= tol {
                yes += 1;
                // At most 14 neighbors. Four agreements make a 3:1 veto impossible.
                if yes >= 4 {
                    break;
                }
            } else if delta > tol * 1.5
                && [a - 1, a + 1, a - 768, a + 768]
                    .iter()
                    .filter(|&&b| d[b] > q.z + tol)
                    .count()
                    >= 3
            {
                no += 1;
            }
        }
        if no >= 3 && no > yes * 3 {
            dropped += 1;
            *z = 0.;
        }
    }
    Ok((seen, dropped))
}

#[cfg(test)]
mod tests {
    use super::*;
    const ID: [f32; 12] = [1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1., 0.];
    fn plane(z: &[f32], error: f32) -> DepthView<'_> {
        let mut v = DepthView { rows: ID, depth: z };
        v.rows[11] = error;
        v
    }
    #[test]
    fn reject_only_repeated_clear_foreground_conflicts() {
        let mut frame = vec![0.; 1536 * 1264];
        let k = 1536 * 632 + 768;
        let z = vec![300.; 768 * 632];
        let empty = vec![0.; 768 * 632];
        let views: Vec<_> = (0..8).map(|_| plane(&z, 0.)).collect();
        let rows = [ID; 8];
        for (d, expect) in [(300., 300.), (305., 305.), (295., 0.)] {
            frame[k] = d;
            assert_eq!(
                screen(&mut frame, 0, &views, &rows).unwrap(),
                (1, usize::from(expect == 0.))
            );
            assert_eq!(frame[k], expect);
        }
        let views: Vec<_> = (0..8)
            .map(|j| plane(if j < 4 { &z } else { &empty }, 0.))
            .collect();
        frame[k] = 295.;
        assert_eq!(screen(&mut frame, 0, &views, &rows).unwrap(), (1, 0));
        assert_eq!(frame[k], 295.);
        assert!(screen(&mut frame, 8, &views, &rows).is_err());
        frame[1] = f32::NAN;
        assert!(screen(&mut frame, 0, &views, &rows).is_err());
    }
    #[test]
    fn corrected_revisit_preserves_anchor_and_in_plane_dimensions() {
        let z = vec![300.; 768 * 632];
        let frames: Vec<_> = (0..8)
            .map(|i| plane(&z, if i < 4 { 0. } else { 1.1 }))
            .collect();
        let result = align(&frames, &|| Ok(())).unwrap();
        assert!(result.applied);
        assert_eq!(result.rows[0], ID);
        assert!(result.after < result.before * 0.2);
        for r in result.rows {
            let c = Camera::from(r);
            assert!(c.t.z.abs() < 0.1 && c.t.xy().norm() < 0.05);
            assert!((c.r.transpose() * c.r - R::identity()).norm() < 1e-5);
            assert!((c.r.determinant() - 1.).abs() < 1e-5);
        }
    }
    #[test]
    fn keep_original_when_already_aligned_or_lacking_overlap() {
        let z = vec![300.; 768 * 632];
        for jump in [0., 18.] {
            let v: Vec<_> = (0..6)
                .map(|i| plane(&z, if i < 3 { 0. } else { jump }))
                .collect();
            let result = align(&v, &|| Ok(())).unwrap();
            assert!(!result.applied);
            assert!(v.iter().zip(result.rows).all(|(a, b)| a.rows == b));
        }
        let v: Vec<_> = (0..6).map(|_| plane(&z, 0.)).collect();
        assert!(align(&v, &|| Err("cancel".into())).is_err());
        assert!(align(&v[1..], &|| Ok(())).is_err());
    }
    #[test]
    fn nonperiodic_return_after_excursion_needs_real_overlap() {
        let z = (0..768 * 632)
            .map(|i| 300. + (i % 768) as f32 * 0.11 * ((i / 768 / 55 % 2) as f32 - 0.5) * 2.)
            .collect::<Vec<_>>();
        let varied = (0..768 * 632)
            .map(|i| 300. + ((i % 768) as f32 * 0.017).sin() * 12.)
            .collect::<Vec<_>>();
        let mut views: Vec<_> = (0..18).map(|_| plane(&z, 0.)).collect();
        for v in &mut views[1..17] {
            v.rows[3] = 410.;
        }
        views[0] = plane(&varied, 0.);
        views[17] = plane(&varied, 0.65);
        let pairs = revisit_links(&views, &|| Ok(())).unwrap();
        assert!(pairs.contains(&(0, 17)) && !pairs.contains(&(0, 15)));
        views[17] = plane(&varied, 8.);
        assert!(
            !revisit_links(&views, &|| Ok(()))
                .unwrap()
                .contains(&(0, 17))
        );
        let flat = vec![300.; 768 * 632];
        let views: Vec<_> = (0..18).map(|_| plane(&flat, 0.)).collect();
        assert!(revisit_links(&views, &|| Ok(())).unwrap().is_empty());
    }
    #[test]
    fn guard_against_cherry_picking_and_local_regression() {
        let a = Score {
            seen: 2000,
            hits: 1850,
            sum: 800.,
        };
        assert!(eligible(a, Score { sum: 600., ..a }));
        assert!(!eligible(
            a,
            Score {
                sum: 500.,
                seen: 1900,
                ..a
            }
        ));
        assert!(!eligible(
            a,
            Score {
                sum: 500.,
                hits: 1500,
                ..a
            }
        ));
        assert!(regressed(a, Score { sum: 1400., ..a }));
        assert!(regressed(a, Score { seen: 1400, ..a }));
    }
}
