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

#[test]
fn noise_distance_and_stripe_identification() {
    let f = 1320.;
    let baseline = 96.71636585482686;
    let mut state = 19u32;
    let mut signal = |x: f64| -> [u8; 17] {
        std::array::from_fn(|i| {
            state = state.wrapping_mul(1664525).wrapping_add(1013904223);
            let noise = 6. * (state as f64 / u32::MAX as f64 - 0.5);
            (24. + noise + 155. * (-0.5 * ((i as f64 - x) / 1.1).powi(2)).exp()).round() as u8
        })
    };
    let mut previous = 0.;
    for z in [200., 300., 400., 500.] {
        let mut errors = vec![];
        for i in 0..2000 {
            let x = 7.5 + (i % 101) as f64 / 101.;
            let rx = 1000. + x - f * baseline / z;
            let start = (rx - 7.5).floor() as usize;
            let l = signal(x);
            let r = signal(rx - start as f64);
            if let Some(h) = triangulate((&l, 1000), (&r, start), f, baseline) {
                errors.push((h - z).abs());
                if i == 0 {
                    let wrong = triangulate((&l, 1000), (&r, start + 12), f, baseline).unwrap();
                    assert!((wrong - z).abs() > 2.);
                }
            }
        }
        errors.sort_by(f64::total_cmp);
        assert!(errors.len() > 1900);
        let p95 = errors[errors.len() * 95 / 100];
        println!(
            "simulated stripe z {z}, n {}, median {:.5} p95 {p95:.5}",
            errors.len(),
            errors[errors.len() / 2]
        );
        assert!(p95 > previous);
        previous = p95;
    }
}

/// Candidate association for a rectified row with known disparity bounds.
/// Reject ambiguity in either eye. Does not infer projector or stripe identity.
pub fn isolated_pairs(left: &[f64], right: &[f64], lo: f64, hi: f64) -> Vec<(usize, usize)> {
    if !(lo > 0. && hi.is_finite() && hi >= lo && left.iter().chain(right).all(|x| x.is_finite())) {
        return vec![];
    }
    let possible = |l: f64, r: f64| (lo..=hi).contains(&(l - r));
    let mut pairs = vec![];
    for (i, &l) in left.iter().enumerate() {
        let mut candidates = right.iter().enumerate().filter(|&(_, &r)| possible(l, r));
        if let Some((j, &r)) = candidates.next()
            && candidates.next().is_none()
            && left.iter().filter(|&&x| possible(x, r)).count() == 1
        {
            pairs.push((i, j));
        }
    }
    pairs
}

#[test]
fn association_and_scale_sensitivity() {
    let right = [100., 112., 124., 136.];
    let left = right.map(|x| x + 422.4);
    assert_eq!(isolated_pairs(&left, &right, 420., 425.).len(), 4);
    assert!(isolated_pairs(&left, &right, 410., 435.).is_empty());
    assert!(isolated_pairs(&[522., 523.], &[100.], 420., 425.).is_empty());
    assert_eq!(
        isolated_pairs(&left, &right[1..], 420., 425.),
        [(1, 0), (2, 1), (3, 2)]
    );
    assert!(isolated_pairs(&left, &[f64::NAN], 420., 425.).is_empty());
    // Illustrative 1320 px focal length, 96 mm baseline. Perturb one term at a time.
    let depth = |baseline: f64, offset: f64| 1320. * baseline / (422.4 + offset);
    assert!((depth(96., 0.) - 300.).abs() < 1e-9);
    assert!(depth(96.02, 0.) - 300. > 0.05);
    assert!(300. - depth(96., 0.08) > 0.05);
}
