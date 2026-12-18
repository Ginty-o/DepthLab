//! Short-baseline marker odometry. No identity assumptions about the sticker layout.
use crate::{Model, tracking::Pose};
use nalgebra::{Matrix3, UnitQuaternion, Vector3};
type V = Vector3<f32>;
pub fn triangulate(m: &Model, left: &[u8], right: &[u8]) -> Vec<V> {
    detect_pair(m, left, right, false, false, false)
}
pub fn windowed(m: &Model, left: &[u8], right: &[u8]) -> Vec<V> {
    detect_pair(m, left, right, true, false, false)
}
pub fn rapid(m: &Model, left: &[u8], right: &[u8]) -> Vec<V> {
    detect_pair(m, left, right, true, true, false)
}
/// Secondary candidates for matching against a trusted map only.
pub fn oblique(m: &Model, left: &[u8], right: &[u8]) -> Vec<V> {
    detect_pair(m, left, right, true, true, true)
}
fn detect_pair(
    m: &Model,
    left: &[u8],
    right: &[u8],
    fast: bool,
    rapid: bool,
    wide: bool,
) -> Vec<V> {
    let detect = |side, raw: &[u8]| {
        let rings = if wide {
            crate::ellipse::oblique(raw)
        } else if fast {
            let bright = crate::ellipse::find(raw);
            if rapid || bright.len() >= 3 {
                bright
            } else {
                crate::marker_windows::find(raw)
            }
        } else {
            let boosted: Vec<_> = raw.iter().map(|v| v.saturating_mul(8)).collect();
            depthlab_core::board::annuli(&boosted, 1536, &(2..120).step_by(2).collect::<Vec<_>>())
        };
        rings
            .into_iter()
            .map(|([x, y], d, _)| (m.rectify(side, [x, y + 1.]), d))
            .collect::<Vec<_>>()
    };
    let (l, r) = (detect(0, left), detect(1, right));
    // Two lowest scores per observation let us reject ambiguous matches in
    // linear time after generating candidates, even on long rows of stickers.
    let mut best_l = vec![[f64::INFINITY; 2]; l.len()];
    let mut best_r = vec![[f64::INFINITY; 2]; r.len()];
    let mut pairs = vec![];
    for (i, &([x, y], a)) in l.iter().enumerate() {
        for (j, &([u, v], b)) in r.iter().enumerate() {
            let z = 660. * m.baseline / (x - u);
            if !(120.0..=900.).contains(&z)
                || (y - v).abs() > if wide { 0.85 } else { 0.55 }
                || (a / b - 1.).abs() > 0.3
            {
                continue;
            }
            let score = (y - v).abs() + 0.2 * (a / b - 1.).abs();
            let q =
                V::new((x - 384.) as f32, ((y + v) * 0.5 - 316.) as f32, 660.) * (z / 660.) as f32;
            for best in [&mut best_l[i], &mut best_r[j]] {
                if score < best[0] {
                    best[1] = best[0];
                    best[0] = score;
                } else {
                    best[1] = best[1].min(score);
                }
            }
            pairs.push((i, j, score, q));
        }
    }
    pairs
        .iter()
        .filter(|&&(i, j, s, _)| best_l[i][1] >= s + 0.08 && best_r[j][1] >= s + 0.08)
        .map(|x| x.3)
        .collect()
}
pub(crate) fn fit(matches: &[(V, V)]) -> Option<Pose> {
    if matches.len() < 3 {
        return None;
    }
    let n = matches.len() as f32;
    let x = matches.iter().map(|p| p.0).sum::<V>() / n;
    let y = matches.iter().map(|p| p.1).sum::<V>() / n;
    let h = matches
        .iter()
        .map(|&(a, b)| (b - y) * (a - x).transpose())
        .sum::<Matrix3<f32>>();
    let s = h.try_svd(true, true, f32::EPSILON, 64)?;
    if s.singular_values[1] < 4. {
        return None;
    }
    let (mut u, v) = (s.u?, s.v_t?);
    if (u * v).determinant() < 0. {
        u.column_mut(2).neg_mut();
    }
    // U and V are orthogonal and the reflection was removed above.
    let r =
        UnitQuaternion::from_rotation_matrix(&nalgebra::Rotation3::from_matrix_unchecked(u * v));
    Some(Pose::from_parts((y - r * x).into(), r))
}
pub fn register(reference: &[V], points: &[V], seed: Pose) -> Option<(Pose, usize, f32)> {
    let mut pairs = vec![];
    let predicted: Vec<_> = points
        .iter()
        .map(|&p| seed * p + seed.translation.vector)
        .collect();
    let nearest = |v: V, set: &[V]| {
        let mut best = (usize::MAX, 36.);
        let mut second = f32::INFINITY;
        for (i, p) in set.iter().enumerate() {
            let d = (p - v).norm_squared();
            if d < best.1 {
                second = best.1;
                best = (i, d);
            } else {
                second = second.min(d);
            }
        }
        (best.0 != usize::MAX && best.1 < 0.6 * second).then_some(best.0)
    };
    for (i, &q) in predicted.iter().enumerate() {
        if let Some(j) = nearest(q, reference)
            && nearest(reference[j], &predicted) == Some(i)
        {
            pairs.push((points[i], reference[j]));
        }
    }
    if pairs.len() < 5 || pairs.len() * 2 < reference.len().min(points.len()) {
        return None;
    }
    let inliers = |p: Pose| {
        pairs
            .iter()
            .copied()
            .filter(|&(a, b)| (p * a + p.translation.vector - b).norm() < 0.65)
            .collect::<Vec<_>>()
    };
    let mut best = vec![];
    // Deterministic, bounded three-point hypotheses.
    'hypotheses: for i in 0..pairs.len().min(100) {
        for step in 1..=6 {
            let pick = |k: usize| pairs[(i + k * step) % pairs.len()];
            if let Some(p) = fit(&[pick(0), pick(1), pick(3)]) {
                let good = inliers(p);
                if good.len() > best.len() {
                    best = good;
                    if best.len() == pairs.len() {
                        break 'hypotheses;
                    }
                }
            }
        }
    }
    let keep = inliers(fit(&best)?);
    if keep.len() < 5 || keep.len() * 3 < pairs.len() * 2 {
        return None;
    }
    let p = fit(&keep)?;
    let rms = (keep
        .iter()
        .map(|&(a, b)| (p * a + p.translation.vector - b).norm_squared())
        .sum::<f32>()
        / keep.len() as f32)
        .sqrt();
    (rms < 0.4).then_some((p, keep.len(), rms))
}
#[test]
fn marker_motion() {
    let a: Vec<_> = (0..20)
        .map(|i| V::new((i % 5) as f32 * 12., (i / 5) as f32 * 12., 300.))
        .collect();
    let p = Pose::new(V::new(1., -1., 0.5), V::new(0.004, 0.002, 0.01));
    let mut b: Vec<_> = a
        .iter()
        .map(|v| p.inverse() * (*v - p.translation.vector))
        .collect();
    b[2].z += 3.;
    b.remove(5);
    b.reverse();
    let (fix, n, rms) = register(&a, &b, Pose::identity()).unwrap();
    assert_eq!(n, 18);
    assert!(rms < 0.001 && (p.inverse() * fix).translation.vector.norm() < 0.01);
    assert!(register(&a[..5], &a[..5], Pose::identity()).is_none());
    assert!(register(&a, &[], p).is_none());
}
/// Independent pose check using known board IDs. Reserve every fifth site for scoring.
pub fn board_motion(m: &Model, dir: &std::path::Path) -> crate::Result<()> {
    let read = |idx: usize| -> crate::Result<Vec<V>> {
        let data = depthlab_calibration::load(&dir.join(format!("pose-{idx:02}.csv")))?;
        if data
            .iter()
            .any(|v| v.len() != 40 || v.iter().flatten().any(|x| !x.is_finite()))
        {
            return Err("need all 40 sites in three cameras".into());
        }
        data[0]
            .iter()
            .zip(&data[1])
            .map(|(&l, &r)| {
                let [x, y] = m.rectify(0, l);
                let [u, v] = m.rectify(1, r);
                if x <= u || (y - v).abs() > 1. {
                    return Err("inconsistent board stereo".into());
                }
                Ok(
                    (nalgebra::Vector3::new(x - 384., (y + v) * 0.5 - 316., 660.)
                        * (m.baseline / (x - u)))
                        .cast::<f32>(),
                )
            })
            .collect()
    };
    let reference = read(1)?;
    let mut errors = vec![];
    for i in 2..=15 {
        let pts = match read(i) {
            Ok(pts) => pts,
            Err(e) => {
                println!("pose {i} rejected: {e}");
                continue;
            }
        };
        let pairs: Vec<_> = pts
            .iter()
            .copied()
            .zip(reference.iter().copied())
            .enumerate()
            .filter(|(j, _)| j % 5 != 0)
            .map(|(_, p)| p)
            .collect();
        let p = fit(&pairs).ok_or("degenerate markers")?;
        let mut check = vec![];
        for j in (0..40).step_by(5) {
            let err = (p * pts[j] + p.translation.vector - reference[j]).norm();
            errors.push(err);
            check.push(err);
        }
        let rms = (check.iter().map(|x| x * x).sum::<f32>() / 8.).sqrt();
        println!(
            "pose {i} translation {:.2} angle {:.2} held-out rms {rms:.4}",
            p.translation.vector.norm(),
            p.rotation.angle().to_degrees()
        );
    }
    if errors.is_empty() {
        return Err("no valid board comparisons".into());
    }
    errors.sort_by(f32::total_cmp);
    println!(
        "{} held-out 3D distances median {:.4} p95 {:.4}",
        errors.len(),
        errors[errors.len() / 2],
        errors[errors.len() * 95 / 100]
    );
    Ok(())
}
#[test]
fn image_motion() {
    let mut rig = depthlab_calibration::synthetic::reference();
    rig.lenses[..2].fill([1320., 1320., 768., 632., 0., 0., 0., 0., 0.]);
    rig.extrinsics[0] = [0., 0., 0., -96., 0., 0.];
    let m = Model::new(&rig).unwrap();
    let image = |dx: i32| {
        let mut im = vec![20u8; 1536 * 1263];
        for i in 0..9 {
            let x = 650 + (i % 3) * 120 + dx;
            let y = 300 + i * 72;
            for a in -18i32..=18 {
                for b in -18i32..=18 {
                    if (64..=256).contains(&(a * a + b * b)) {
                        im[((y + a) * 1536 + x + b) as usize] = 1;
                    }
                }
            }
        }
        im
    };
    let a = triangulate(&m, &image(0), &image(-480));
    let fast = windowed(&m, &image(0), &image(-480));
    assert_eq!(fast.len(), 9);
    assert!(register(&a, &fast, Pose::identity()).unwrap().2 < 0.01);
    let b = triangulate(&m, &image(-5), &image(-485));
    let mut h = crate::hybrid::Hybrid::default();
    h.update(0, &fast, Some((Pose::identity(), 0.4)), &[], false);
    let shifted = windowed(&m, &image(-5), &image(-485));
    let estimate = h.update(
        250,
        &shifted,
        Some((Pose::translation(1.5, 0., 0.), 0.4)),
        &[],
        false,
    );
    assert_eq!(estimate.count, 9);
    assert!((1.1..1.35).contains(&estimate.measured.unwrap().translation.x));
    let (pose, n, e) = register(&a, &b, Pose::identity()).unwrap();
    assert_eq!(n, 9);
    assert!(e < 0.01 && (pose.translation.vector - V::x()).norm() < 0.02);
}

#[path = "constellation.rs"]
mod constellation;

/// Match small irregular constellations without trusting a stale pose. Reject
/// competing rigid interpretations instead of resolving them by list order.
pub fn relocate(reference: &[V], points: &[V]) -> Option<(Pose, usize, f32)> {
    if reference.len().min(points.len()) < 5 {
        return None;
    }
    if reference.len().max(points.len()) > 16 {
        return constellation::locate(reference, points);
    }
    let mut best: Option<(Pose, usize, f32)> = None;
    let mut ambiguous = false;
    let mut trials = 0;
    for i in 0..points.len() - 2 {
        for j in i + 1..points.len() - 1 {
            let ab = (points[i] - points[j]).norm();
            for (a, &x) in reference.iter().enumerate() {
                for (b, &y) in reference.iter().enumerate() {
                    if a == b || ((x - y).norm() - ab).abs() > 0.8 {
                        continue;
                    }
                    for k in j + 1..points.len() {
                        let ac = (points[i] - points[k]).norm();
                        let bc = (points[j] - points[k]).norm();
                        for (c, &z) in reference.iter().enumerate() {
                            if a == c
                                || b == c
                                || ((x - z).norm() - ac).abs() > 0.8
                                || ((y - z).norm() - bc).abs() > 0.8
                            {
                                continue;
                            }
                            trials += 1;
                            if trials > 1500 {
                                return None;
                            }
                            let Some(seed) = fit(&[(points[i], x), (points[j], y), (points[k], z)])
                            else {
                                continue;
                            };
                            let Some((p, n, rms)) = register(reference, points, seed) else {
                                continue;
                            };
                            if let Some((last, count, _)) = best {
                                if n < count {
                                    continue;
                                }
                                if n == count {
                                    let delta = last.inverse() * p;
                                    if delta.rotation.angle() > 0.02
                                        || delta.translation.vector.norm() > 3.
                                    {
                                        ambiguous = true;
                                    }
                                    continue;
                                }
                            }
                            best = Some((p, n, rms));
                            ambiguous = false;
                        }
                    }
                }
            }
        }
    }
    if ambiguous { None } else { best }
}
#[test]
fn lost_and_found() {
    let a = [
        (0., 0.),
        (30., 12.),
        (-15., 54.),
        (14., 43.),
        (76., 11.),
        (35., 29.),
    ]
    .map(|(x, y)| V::new(x, y, 305.));
    let p = Pose::new(V::new(31., 3., 1.), V::new(0., 0., 0.25));
    let mut b = a.map(|v| p.inverse() * (v - p.translation.vector));
    b.reverse();
    assert!(register(&a, &b, Pose::identity()).is_none());
    let (q, n, _) = relocate(&a, &b[..5]).unwrap();
    assert_eq!(n, 5);
    assert!((p.inverse() * q).translation.vector.norm() < 0.01);
    assert!(relocate(&a, &b[..4]).is_none());
    let grid: Vec<_> = (0..9)
        .map(|i| V::new((i % 3) as f32 * 12., (i / 3) as f32 * 12., 300.))
        .collect();
    assert!(relocate(&grid, &grid).is_none());
}
