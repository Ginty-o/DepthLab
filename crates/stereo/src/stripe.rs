//! Offline stripe metrology. Caller must isolate the same stripe in both
//! rectified eyes. No device commands or assumed projector calibration.
#[derive(Clone, Copy, Debug)]
pub struct Peak {
    pub x: f64,
    pub sigma: f64,
}

/// Fit a Gaussian around a single unclipped maximum on a local background.
pub fn center(row: &[u8]) -> Option<Peak> {
    if row.len() < 9 {
        return None;
    }
    let (i, &peak) = row.iter().enumerate().max_by_key(|p| p.1)?;
    if i < 3 || i + 3 >= row.len() || peak >= 250 {
        return None;
    }
    let mut tails = [row[0], row[1], row[row.len() - 2], row[row.len() - 1]];
    tails.sort_unstable();
    let base = (f64::from(tails[1]) + f64::from(tails[2])) * 0.5;
    let height = f64::from(peak) - base;
    if height < 24.
        || row
            .iter()
            .enumerate()
            .any(|(j, &v)| j.abs_diff(i) > 3 && f64::from(v) - base > 0.35 * height)
    {
        return None;
    }
    let [a, b, c] = [i - 1, i, i + 1].map(|j| (f64::from(row[j]) - base).ln());
    let curvature = 2. * b - a - c;
    let sigma = curvature.sqrt().recip();
    let delta = (c - a) * 0.5 / curvature;
    if !(0.55..=2.).contains(&sigma) || !(-0.5..=0.5).contains(&delta) {
        return None;
    }
    Some(Peak {
        x: i as f64 + delta,
        sigma,
    })
}

/// Origins must refer to the same rectified row in native pixels.
pub fn triangulate(
    left: (&[u8], usize),
    right: (&[u8], usize),
    focal: f64,
    baseline: f64,
) -> Option<f64> {
    let a = center(left.0)?;
    let b = center(right.0)?;
    if !(0.6..=1.67).contains(&(a.sigma / b.sigma)) {
        return None;
    }
    let disp = (left.1 as f64 + a.x) - (right.1 as f64 + b.x);
    let z = focal * baseline / disp;
    (focal > 0. && baseline > 0. && z.is_finite() && z > 0.).then_some(z)
}

#[test]
fn synthetic_profiles() {
    let signal = |x: f64| -> [u8; 17] {
        std::array::from_fn(|i| {
            (21. + 175. * (-0.5 * ((i as f64 - x) / 1.1).powi(2)).exp()).round() as u8
        })
    };
    let mut errors = vec![];
    for i in 0..300 {
        let z = 210. + i as f64 * 0.5;
        let phase = 7.52 + f64::from(i % 49) / 50.;
        let right_x = 800. + phase - 1320. * 96. / z;
        let start = (right_x - 7.5).floor() as usize;
        let recovered = triangulate(
            (&signal(phase), 800),
            (&signal(right_x - start as f64), start),
            1320.,
            96.,
        )
        .unwrap();
        errors.push((z - recovered).abs());
    }
    errors.sort_by(f64::total_cmp);
    println!(
        "stripe height errors median {:.5}, p95 {:.5}, max {:.5}",
        errors[150], errors[285], errors[299]
    );
    assert!(errors[299] < 0.02);
    let mut two = signal(8.);
    two[3] = 180;
    assert!(center(&two).is_none());
    assert!(center(&[44; 17]).is_none());
    two[3] = 21;
    two[8] = 255;
    assert!(center(&two).is_none());
    assert!(triangulate((&signal(8.), 0), (&signal(8.), 100), 1320., 96.).is_none());
}
