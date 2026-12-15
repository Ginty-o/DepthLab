use super::*;

fn fixture() -> Vec<V> {
    vec![
        V::new(-67., 2., 310.),
        V::new(17., -39., 321.),
        V::new(5., 58., 300.),
        V::new(72., 8., 302.),
        V::new(-42., -47., 330.),
        V::new(71., 60., 320.),
    ]
}

#[test]
fn sweep_truth_with_occlusion_reordering_and_false_dots() {
    let map = fixture();
    for i in 0..1200 {
        let t = i as f32 * 0.031;
        let p = Pose::new(
            V::new(55. * t.sin(), 24. * t.cos(), 17. * t.sin()),
            V::new(0.08 * t.cos(), 0.12 * t.sin(), 0.03 * t.sin()),
        );
        let prior = p * Pose::new(
            V::new(3. * t.cos(), -2. * t.sin(), 0.8),
            V::new(0.001, -0.001, 0.),
        );
        let mut dots: Vec<_> = map
            .iter()
            .cycle()
            .skip(i % 6)
            .take(3 + i % 4)
            .enumerate()
            .map(|(k, &v)| transform(p.inverse(), v) + V::z() * 0.12 * (k as f32 + t).sin())
            .collect();
        dots.reverse();
        dots.push(dots[0]);
        dots.push(V::new(-130., 0., 450.));
        let o = rescue(&map, &dots, prior, Some(prior)).unwrap();
        assert_eq!(o.matches.len(), 3 + i % 4);
        let d = p.inverse() * o.pose;
        assert!(
            d.rotation.angle() < 0.004
                && (transform(d, V::z() * 310.) - V::z() * 310.).norm() < 0.25
        );
    }
}

#[test]
fn degenerate_ambiguous_and_stale() {
    let map = fixture();
    let p = Pose::identity();
    for dots in [
        vec![],
        vec![map[0]; 6],
        map[..2].to_vec(),
        map.iter().map(|v| v + 20. * V::x()).collect(),
    ] {
        assert!(rescue(&map, &dots, p, Some(p)).is_none());
    }
    assert!(rescue(&map, &map[..4], p, None).is_none());
    let row: Vec<_> = (0..7).map(|i| V::new(i as f32 * 30., 0., 300.)).collect();
    assert!(rescue(&row, &row, p, Some(p)).is_none());
    let double: Vec<_> = map.iter().flat_map(|v| [*v, *v + V::x() * 0.2]).collect();
    assert!(rescue(&double, &map, p, Some(p)).is_none());
}

#[test]
fn gyro_clock_wrap_scale_and_bias() {
    let start = u32::MAX - 80;
    let samples: Vec<_> = (0..=20)
        .map(|i| (start.wrapping_add(i * 25 / 2), [1000, 0, 0]))
        .collect();
    let r = rotation(&samples, start, start.wrapping_add(250)).unwrap();
    assert!((r - V::y() * 0.003333912).norm() < 1e-6);
    assert!(rotation(&samples[1..], start, start.wrapping_add(250)).is_none());
    assert!(rotation(&samples, start, start.wrapping_add(251)).is_none());
}

#[test]
fn paired_support_cannot_hide_slip() {
    let map = fixture();
    let dots = &map[..2];
    let p = Pose::identity();
    assert!(corroborate(&map, dots, p, p).is_some());
    assert!(corroborate(&map, &dots[..1], p, p).is_none());
    assert!(corroborate(&map, dots, Pose::translation(1., 0., 0.), p).is_none());
    assert!(corroborate(&map, dots, p, Pose::new(V::zeros(), 0.006 * V::z())).is_none());
    assert!(corroborate(&map, &[dots[0], dots[1] + 0.5 * V::x()], p, p).is_none());
    let short = [dots[0], dots[0] + 10. * V::y()];
    assert!(corroborate(&short, &short, p, p).is_none());
}

#[test]
fn no_depth_no_fusion_after_lock() {
    let mut n = Navigator::default();
    let mut tracker = Tracker::default();
    let data = crate::gpu::Rectified(vec![0.; crate::W * crate::H], vec![0.; crate::W * crate::H]);
    let map = fixture();
    let gyro: Vec<_> = (0..=64).map(|i| (i * 25 / 2, [0; 3])).collect();
    let points = vec![V::z() * 320.; 4100];
    for t in [0, 250] {
        let f = tracker.guided(&points, None, [0.; 3]);
        let s = bridge::Sample {
            tick: t,
            geo: f.as_ref().map(|f| (f.pose, f.rms)),
            dots: map.clone(),
            ..Default::default()
        };
        let (pose, _) = n.step(&mut tracker, &points, s, &gyro, f, (&data, 80.));
        assert!(pose.is_some());
    }
    assert!(n.assist.locked());
    let f = tracker.update(&[]);
    let (pose, e) = n.step(
        &mut tracker,
        &[],
        bridge::Sample {
            tick: 500,
            ..Default::default()
        },
        &gyro,
        f,
        (&data, 80.),
    );
    assert!(pose.is_none() && e.measured.is_none());
}
