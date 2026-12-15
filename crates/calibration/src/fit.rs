//! Joint damped least squares. Accumulate only the 39 shared and 6 local columns per view.
use super::*;
use nalgebra::{DMatrix, DVector};
const SHARED: usize = 39;
fn residual(rig: &Rig, pose: Pose, data: &Views) -> DVector<f64> {
    let y = rig.predict(pose);
    DVector::from_iterator(
        240,
        y.iter()
            .flatten()
            .flatten()
            .zip(data.iter().flatten().flatten())
            .map(|(a, b)| if b.is_nan() { 0. } else { a - b }),
    )
}
pub fn peak_error(rig: &Rig, pose: Pose, data: &Views) -> f64 {
    residual(rig, pose, data).amax()
}
pub fn rms(rig: &Rig, pose: Pose, data: &Views) -> [f64; 3] {
    let r = residual(rig, pose, data);
    std::array::from_fn(|i| {
        let n = data[i].iter().filter(|p| p[0].is_finite()).count();
        (r.rows(i * 80, 80).norm_squared() / n as f64).sqrt()
    })
}
fn shift(r: &mut Rig, i: usize, d: f64) {
    if i < 27 {
        r.lenses[i / 9][i % 9] += d
    } else {
        r.extrinsics[(i - 27) / 6][(i - 27) % 6] += d
    }
}
fn optimize(
    mut rig: Rig,
    mut poses: Vec<Pose>,
    views: &[Views],
    shared: usize,
    initializer: bool,
    fixed_radial: bool,
) -> Result<(Rig, Vec<Pose>)> {
    let n = shared + 6 * poses.len();
    let cost = |r: &Rig, ps: &[Pose]| {
        ps.iter()
            .zip(views)
            .map(|(&p, v)| residual(r, p, v).norm_squared())
            .sum::<f64>()
    };
    let mut best = cost(&rig, &poses);
    if !best.is_finite() {
        return Err("invalid initial projection".into());
    }
    let mut lambda = 1e-3;
    for _ in 0..if shared == 0 { 24 } else { 120 } {
        let mut normal = DMatrix::<f64>::zeros(n, n);
        let mut rhs = DVector::<f64>::zeros(n);
        for (s, (&p, v)) in poses.iter().zip(views).enumerate() {
            let base = residual(&rig, p, v);
            let mut j = DMatrix::zeros(240, shared + 6);
            for i in 0..shared + 6 {
                let mut r = rig.clone();
                let mut q = p;
                let eps = if i < shared && i < 27 && i % 9 < 4 {
                    1e-4
                } else {
                    1e-7
                };
                if i < shared {
                    // Keep k2 and k3 at the seed when edge coverage is weak.
                    if fixed_radial && i < 27 && matches!(i % 9, 5 | 8) {
                        continue;
                    }
                    shift(&mut r, i, eps)
                } else {
                    q[i - shared] += eps;
                }
                j.set_column(i, &((residual(&r, q, v) - &base) / eps));
            }
            let a = j.tr_mul(&j);
            let b = j.tr_mul(&base);
            let map = |i| if i < shared { i } else { i + s * 6 };
            for i in 0..shared + 6 {
                rhs[map(i)] -= b[i];
                for k in 0..shared + 6 {
                    normal[(map(i), map(k))] += a[(i, k)];
                }
            }
        }
        let mut accepted = false;
        for _ in 0..14 {
            let mut damped = normal.clone();
            for i in 0..n {
                damped[(i, i)] += lambda * normal[(i, i)].max(1e-8);
            }
            let Some(factor) = damped.cholesky() else {
                return Err("singular calibration".into());
            };
            let step = factor.solve(&rhs);
            let mut r = rig.clone();
            let mut ps = poses.clone();
            for i in 0..shared {
                shift(&mut r, i, step[i]);
            }
            for (p, d) in ps.iter_mut().flatten().zip(step.iter().skip(shared)) {
                *p += d
            }
            let next = cost(&r, &ps);
            if next.is_finite() && next <= best {
                let done = best - next < (if shared == 0 { 1e-7 } else { 1e-11 }) * (1. + best);
                rig = r;
                poses = ps;
                best = next;
                accepted = true;
                lambda = (lambda / 3.).max(1e-12);
                if done {
                    return Ok((rig, poses));
                }
                break;
            }
            lambda *= 10.;
        }
        if !accepted {
            return Err("no decreasing calibration step".into());
        }
    }
    if initializer {
        return Ok((rig, poses));
    }
    Err(format!("iteration limit, shared={shared}, SSE={best}").into())
}
// A pair of NaNs is an explicit mask. Never infer ID from a shortened list.
pub fn check(v: &Views) -> Result<()> {
    let grid = depthlab_core::board::grid();
    let mut common = [true; 40];
    for c in v {
        if c.len() != 40 {
            return Err("need exactly 40 ID slots".into());
        }
        let mut quadrants = [0; 4];
        let mut count = 0;
        for (i, &[x, y]) in c.iter().enumerate() {
            if x.is_nan() && y.is_nan() {
                common[i] = false;
                continue;
            }
            if !x.is_finite() || !y.is_finite() {
                return Err("invalid marker coordinates".into());
            }
            count += 1;
            let [u, w] = grid[i];
            if u != 3. && w != 2. {
                quadrants[usize::from(u > 3.) + 2 * usize::from(w > 2.)] += 1;
            }
        }
        if count < 28
            || quadrants.contains(&0)
            || [11, 25, 27, 30]
                .iter()
                .filter(|&&i| c[i][0].is_finite())
                .count()
                < 3
        {
            return Err("insufficient distributed markers or anchors".into());
        }
    }
    if common.iter().filter(|&&x| x).count() < 18 {
        return Err("too few shared IDs".into());
    }
    Ok(())
}
/// Display only. Missing observations carry zero weight. Full fits still require check().
pub fn preview_pose(r: &Rig, h: &[depthlab_core::board::Hint; 3]) -> Option<Pose> {
    let mut count = 0;
    let v: Views = std::array::from_fn(|k| {
        h[k].measured
            .iter()
            .map(|&site| match site {
                Some([x, y]) => {
                    count += 1;
                    [x, y + f64::from(k != 2)]
                }
                None => [f64::NAN; 2],
            })
            .collect()
    });
    if count < 24 {
        return None;
    }
    let start = [0., -5f64.to_radians(), 0., 20., 0., 375.];
    let (_, poses) = optimize(
        r.clone(),
        vec![start],
        std::slice::from_ref(&v),
        0,
        true,
        false,
    )
    .ok()?;
    let p = poses[0];
    let err = residual(r, p, &v).norm_squared() / count as f64;
    (err < 9. && (220.0..650.0).contains(&p[5])).then_some(p)
}
pub fn locate(r: &Rig, v: &Views) -> Result<Pose> {
    check(v)?;
    let (_, poses) = optimize(
        r.clone(),
        vec![r.seed_pose(v)],
        std::slice::from_ref(v),
        0,
        false,
        false,
    )?;
    Ok(poses[0])
}
#[derive(Serialize, Deserialize, Debug)]
pub struct Profile {
    pub format: String,
    pub pitch: f64,
    pub rig: Rig,
    pub training_rms: [f64; 3],
    pub poses: Vec<Pose>,
}
fn check_span(poses: &[Pose], factor: f64) -> Result<()> {
    for i in [0, 1, 5] {
        let (lo, hi) = poses
            .iter()
            .map(|p| {
                if i == 5 {
                    p[5]
                } else {
                    guide::tilt(*p)[i].to_radians()
                }
            })
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), x| {
                (lo.min(x), hi.max(x))
            });
        let minimum = if i == 5 { 60. } else { 0.18 };
        if hi - lo < minimum * factor {
            return Err(format!(
                "insufficient tilt or distance variation {i} span {}",
                hi - lo
            )
            .into());
        }
    }
    Ok(())
}
pub fn solve(seed: &Rig, views: &[Views]) -> Result<Profile> {
    solve_with_policy(seed, views, false)
}
pub fn solve_with_policy(seed: &Rig, views: &[Views], fixed_radial: bool) -> Result<Profile> {
    seed.validate()?;
    if !(12..=40).contains(&views.len()) {
        return Err("need 12–40 distinct board views".into());
    }
    let initial = views
        .iter()
        .map(|v| -> Result<Pose> {
            check(v)?;
            Ok(optimize(
                seed.clone(),
                vec![seed.seed_pose(v)],
                std::slice::from_ref(v),
                0,
                true,
                false,
            )?
            .1[0])
        })
        .collect::<Result<Vec<_>>>()?;
    check_span(&initial, 0.5)?;
    for (i, p) in initial.iter().enumerate() {
        if initial[..i].iter().any(|q| {
            (translation(*p) - translation(*q)).norm() < 2.
                && (rotation(*p).inverse() * rotation(*q)).angle() < 0.01
        }) {
            return Err("duplicate calibration pose".into());
        }
    }
    let (rig, poses) = optimize(seed.clone(), initial, views, SHARED, false, fixed_radial)?;
    rig.validate()?;
    check_span(&poses, 1.)?;
    let mut training_rms = [0.; 3];
    for (&p, v) in poses.iter().zip(views) {
        let err = rms(&rig, p, v);
        if err.iter().any(|&x| !x.is_finite() || x > 2.) || residual(&rig, p, v).amax() > 6. {
            return Err("large calibration residual, inspect observations".into());
        }
        for k in 0..3 {
            training_rms[k] += err[k] * err[k] / views.len() as f64;
        }
    }
    Ok(Profile {
        format: "DepthLab candidate 1".into(),
        pitch: PITCH,
        rig,
        training_rms: training_rms.map(f64::sqrt),
        poses,
    })
}
