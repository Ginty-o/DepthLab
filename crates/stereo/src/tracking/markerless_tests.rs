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
    let world = terrain();
    let mut t = Tracker::default();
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
        if let Some(f) = t.markerless(&points, None, hint) {
            let delta = truth.inverse() * f.pose;
            let point = V::new(55., 40., 320.);
            errors.push((delta * point + delta.translation.vector - point).norm());
        }
        last = truth;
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
