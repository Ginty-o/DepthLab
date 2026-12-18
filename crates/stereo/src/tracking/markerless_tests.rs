//! No images, dot detections or assisted poses. The surface lives in world space.
use super::*;

pub(super) fn terrain() -> Vec<V> {
    (90..226)
        .flat_map(|y| {
            (246..522).map(move |x| {
                let x = x as f32 - 384.;
                let y = y as f32 * 2. - 316.;
                let z = 305.
                    + 13. * (x / 38. + y / 61.).sin()
                    + 8. * (y / 26.).cos()
                    + 4. * (x / 15.).cos();
                V::new(x, y, 660.) * (z / 660.)
            })
        })
        .collect()
}

#[test]
fn gyro_alone_cannot_move_a_plane() {
    let mut t = Tracker::default();
    let flat: Vec<_> = terrain().iter().map(|v| v * (300. / v.z)).collect();
    for pts in [&flat[..], &[], &flat[..]] {
        assert!(t.markerless(pts, None, Some([0.01, 0., 0.])).is_none());
    }
    assert_eq!(t.accepted, 0);
}

#[test]
#[ignore = "explicit 1200-frame markerless motion regression"]
fn markerless_sweep() {
    sweep(Recovery::Standard);
}
#[test]
#[ignore = "1200 measured poses with brightness and visibility changes"]
fn adaptive_markerless_sweep() {
    sweep(Recovery::Adaptive);
}
#[test]
#[ignore = "1200 measured poses with scan-wide recovery enabled"]
fn map_markerless_sweep() {
    sweep(Recovery::Map);
}
fn sweep(recovery: Recovery) {
    let world = terrain();
    let mut t = Tracker {
        recovery,
        ..Default::default()
    };
    let images = [12., 36.].map(|v| crate::gpu::Rectified(vec![v; W * H], vec![v; W * H]));
    let mut last = Pose::identity();
    let mut errors = Vec::new();
    let mut points = Vec::with_capacity(world.len());
    for i in 0..1200usize {
        let s = i as f32 * std::f32::consts::TAU / 1199.;
        let truth = Pose::new(
            V::new(24. * (s * 3.).sin(), 9. * s.sin(), 17. * (s * 2.).sin()),
            V::new(
                0.04 * s.sin(),
                -0.065 * (3. * s).sin(),
                0.08 * (2. * s).sin(),
            ),
        );
        let inv = truth.inverse();
        points.clear();
        for (k, p) in world.iter().enumerate() {
            let h = ((k + 35791 * i) as u32).wrapping_mul(2654435761);
            if h.is_multiple_of(13) || (i % 240 > 165 && p.x > 42.) {
                continue;
            }
            let q = inv * (p - truth.translation.vector);
            points.push(q * (1. + (((h >> 12) % 101) as f32 - 50.) * 0.002 / q.z));
        }
        let spin = (last.inverse() * truth).rotation.scaled_axis() + V::new(0.00001, 0., -0.00001);
        let hint = (i % 83 != 0).then_some(spin.into());
        let fix = if recovery.adaptive() {
            if i.is_multiple_of(108) {
                t.exposure_change();
            }
            t.natural(&points, &images[(i / 27) % 2], 96., hint)
        } else {
            t.markerless(&points, None, hint)
        };
        if let Some(f) = fix {
            let delta = truth.inverse() * f.pose;
            let point = V::new(55., 40., 320.);
            errors.push((delta * point + delta.translation.vector - point).norm());
        }
        last = truth;
    }
    if recovery.adaptive() {
        assert_eq!(t.light_transitions(), 44);
    }
    errors.sort_by(f32::total_cmp);
    println!(
        "{} measured, median {:.3}, p95 {:.3}, max {:.3} mm",
        errors.len(),
        errors[errors.len() / 2],
        errors[errors.len() * 95 / 100],
        errors.last().unwrap()
    );
    assert!(errors.len() >= 1199 && *errors.last().unwrap() < 2.);
}

#[test]
fn tentative_never_publishes_weak_frames() {
    let world = terrain();
    let band = |half: f32| {
        world
            .iter()
            .copied()
            .filter(|p| (p.y / p.z * 660.).abs() < half && (p.x / p.z * 660.).abs() < 84.5)
            .collect::<Vec<_>>()
    };
    let full = band(29.);
    let thin = band(19.);
    assert!(full.len() >= 4000 && (2500..4000).contains(&thin.len()));
    let mut t = Tracker {
        recovery: Recovery::Sparse,
        ..Tracker::default()
    };
    for _ in 0..2 {
        t.markerless(&full, None, Some([0.; 3])).unwrap();
    }
    for _ in 0..3 {
        t.sparse_hint(&thin, Some([0.; 3]));
    }
    assert!(t.tentative.is_some());
    assert_eq!((t.accepted, t.lost), (2, 3));
    let mut pause = t.clone();
    pause.new_take();
    assert!(pause.tentative.is_none());
    let mut blank = t.clone();
    blank.sparse_hint(&[], Some([0.; 3]));
    assert!(blank.tentative.is_none());
    let mut gap = t.clone();
    gap.sparse_hint(&thin, None);
    assert!(gap.tentative.is_none());
    let image = crate::gpu::Rectified(vec![0.; W * H], vec![0.; W * H]);
    let recovered = t.natural(&full, &image, 96., Some([0.; 3])).unwrap();
    assert!(
        recovered.pose.translation.vector.norm() < 0.05,
        "{:?}",
        recovered.pose
    );
    for &v in &full {
        let motion = recovered.pose * v + recovered.pose.translation.vector - v;
        assert!(
            motion.norm() < 0.05,
            "stationary scene shifted by {motion:?}"
        );
    }
    assert_eq!((t.accepted, t.lost, t.bridged), (3, 3, 1));
}

#[test]
fn adaptive_darkness_and_false_planes_cannot_commit_a_pose() {
    let mut t = Tracker {
        recovery: Recovery::Adaptive,
        ..Default::default()
    };
    let clean = terrain();
    let plane = clean.iter().map(|p| p * (300. / p.z)).collect::<Vec<_>>();
    let images = crate::gpu::Rectified(vec![0.; W * H], vec![0.; W * H]);
    assert!(t.natural(&plane, &images, 40., Some([0.; 3])).is_none());
    t.natural(&clean, &images, 40., Some([0.; 3])).unwrap();
    t.natural(&clean, &images, 40., Some([0.; 3])).unwrap();
    for i in 0..80 {
        if i == 0 {
            t.exposure_change();
        }
        t.sparse_hint(&clean[..2400], Some([0.001, 0., 0.]));
    }
    assert!(t.natural(&plane, &images, 40., Some([0.; 3])).is_none());
    assert_eq!(t.accepted, 2);
    let f = t.natural(&clean, &images, 40., Some([0.; 3])).unwrap();
    assert!(f.pose.translation.vector.norm() < 0.05);
}

#[test]
fn independent_rays_veto_even_a_perfect_training_fit() {
    let mut cloud = terrain();
    // This fixture only covers the center four tiles. The stricter check
    // needs at least five, even for an otherwise perfect identity match.
    let narrow = Reference::build(&cloud, Pose::identity(), true);
    assert!(!narrow.corroborates(&cloud, Pose::identity()));
    for v in &mut cloud {
        v.x *= 1.6;
    }
    let r = Reference::build(&cloud, Pose::identity(), true);
    assert!(r.corroborates(&cloud, Pose::identity()));
    for p in cloud.iter_mut().skip(8).step_by(17) {
        *p *= 1.15;
    }
    assert!(!r.agrees(&cloud, Pose::identity()));
    assert!(!r.corroborates(&cloud, Pose::identity()));
    assert!(r.fit(&cloud, Pose::identity(), true, true, true).is_none());
}
