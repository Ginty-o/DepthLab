use super::*;
pub fn reference() -> Rig {
    Rig {
        lenses: [
            [
                1318., 1316., 801., 615., -0.138, 0.12, 0.0002, -0.0003, -0.015,
            ],
            [
                1322., 1320., 706., 626., -0.137, 0.125, -0.00015, 0.00005, -0.018,
            ],
            [
                1514., 1513., 960., 604., -0.136, 0.131, -0.00008, -0.00033, -0.023,
            ],
        ],
        extrinsics: [
            [0.001, 0.176, -0.001, -96.3, 0.02, 8.5],
            [-0.003, 0.128, -0.002, -72.6, 0.12, 3.3],
        ],
    }
}
pub fn seed() -> Rig {
    let mut s = reference();
    for l in &mut s.lenses {
        l[0] *= 1.025;
        l[1] *= 0.98;
        l[2] += 12.;
        l[3] -= 9.;
        l[4..].copy_from_slice(&[-0.1, 0., 0., 0., 0.]);
    }
    for p in &mut s.extrinsics {
        p[0] += 0.006;
        p[1] -= 0.008;
        p[3] += 1.2;
        p[4] += 0.7;
        p[5] -= 1.3;
    }
    s
}
pub fn poses() -> Vec<Pose> {
    (0..15)
        .map(|i| {
            let [a, b] = guide::angles(i / 3);
            [
                a.to_radians(),
                b.to_radians(),
                (i as f64 - 7.) * 0.012,
                14. + ((i * 3 % 7) as f64 - 3.) * 10.,
                ((i * 5 % 9) as f64 - 4.) * 6.,
                guide::DEPTH[i % 3],
            ]
        })
        .collect()
}
pub fn samples(noise: f64) -> Vec<Views> {
    let r = reference();
    let mut x = 7729u32;
    poses()
        .into_iter()
        .map(|p| {
            let mut v = r.predict(p);
            for a in v.iter_mut().flatten().flatten() {
                x = x.wrapping_mul(1664525).wrapping_add(1013904223);
                *a += noise * (2. * x as f64 / u32::MAX as f64 - 1.);
            }
            v
        })
        .collect()
}
pub fn trial(noise: f64) -> Result<()> {
    let s = fit::solve(&seed(), &samples(noise))?;
    let truth = reference();
    let v = truth.predict([0.19, -0.17, 0.12, -15., 19., 355.]);
    let pose = fit::locate(&s.rig, &v)?;
    let held = fit::rms(&s.rig, pose, &v);
    let baseline = |r: &Rig| translation(r.extrinsics[0]).norm();
    let delta = (baseline(&s.rig) - baseline(&truth)).abs();
    let focal = s
        .rig
        .lenses
        .iter()
        .zip(truth.lenses)
        .flat_map(|(a, b)| [(a[0] - b[0]).abs(), (a[1] - b[1]).abs()])
        .fold(0., f64::max);
    println!(
        "noise_bound={noise} train={:?} held={held:?} baseline_error={delta} focal_max_error={focal}",
        s.training_rms
    );
    if delta > 0.2
        || focal > 6.
        || held.iter().any(|x| *x > 0.3)
        || noise == 0. && (focal > 0.005 || delta > 0.001)
    {
        return Err("synthetic recovery failed".into());
    }
    Ok(())
}
