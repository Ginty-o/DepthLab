use super::*;

fn pair(seed: u32, a: usize, b: usize) -> Rectified {
    let mut state = seed;
    let left: Vec<_> = (0..W * H)
        .map(|_| {
            state = state.wrapping_mul(1664525).wrapping_add(1013904223);
            (state >> 26) as f32 + 70.
        })
        .collect();
    let mut right = vec![-1.; W * H];
    for y in 0..H {
        let d = if y < H / 2 { a } else { b };
        for x in 0..W - d {
            right[y * W + x] = left[y * W + x + d] * 0.83 + 7.;
        }
    }
    Rectified(left, right)
}

#[test]
fn changing_patterns_separate_steps_and_break_on_gaps() {
    let m = Model::new(&depthlab_calibration::synthetic::reference()).unwrap();
    let mut t = Temporal::default();
    let a = Pose::identity();
    let b = Pose::translation(19., 0., 0.);
    let stereo = pair(103, 32, 63);
    assert!(t.update(&m, 12, a, &stereo).is_empty());
    let pts = t.update(&m, 13, b, &pair(91, 32, 63));
    assert!(pts.len() > 1700);
    let rays = crate::tracking::rectified(&m, &pts);
    for p in rays {
        let d = m.baseline as f32 * 660. / p.z;
        assert!((d - 32.).abs() < 0.6 || (d - 63.).abs() < 0.6);
    }
    assert_eq!(t.stack.len(), 1);
    assert!(t.update(&m, 15, a, &stereo).is_empty());
    assert!(
        t.update(&m, 16, Pose::translation(160., 0., 0.), &stereo)
            .is_empty()
    );
    t.reset();
    assert!(t.update(&m, 17, a, &stereo).is_empty());
    for i in 18..24 {
        t.update(&m, i, a, &stereo);
    }
    assert_eq!(t.stationary, 1);
}

#[test]
fn wide_weak_patches_preserve_the_observed_depth() {
    let m = Model::new(&depthlab_calibration::synthetic::reference()).unwrap();
    let mut weak = pair(161, 22, 22);
    for src in [&mut weak.0, &mut weak.1] {
        for x in src {
            if *x >= 0. {
                *x = 3. + 0.012 * *x;
            }
        }
    }
    let points = stationary_wall(&m, &weak);
    assert!(points.len() > 350);
    for v in crate::tracking::rectified(&m, &points) {
        assert!((m.baseline as f32 * 660. / v.z - 22.).abs() < 0.15);
    }
}
#[test]
fn repeated_texture_invalid_pixels_and_no_signal_fail_closed() {
    let pattern: Vec<_> = (0..W * H).map(|i| ((i % 8) * 22) as f32).collect();
    let m = Model::new(&depthlab_calibration::synthetic::reference()).unwrap();
    for v in [pattern, vec![-1.; W * H], vec![80.; W * H]] {
        let mut t = Temporal::default();
        let im = Rectified(v.clone(), v);
        assert!(stationary_wall(&m, &im).is_empty());
        t.update(&m, 0, Pose::identity(), &im);
        assert_eq!(t.measured, 0);
    }
}
