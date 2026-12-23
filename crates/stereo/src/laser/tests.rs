use super::*;
use nalgebra::Isometry3;
const FB: f64 = 1320. * 96.;

fn scene(rows: std::ops::Range<usize>, mm: f64, spacing: Option<usize>) -> [Vec<[f64; 2]>; 2] {
    let mut views = [vec![], vec![]];
    for y in rows.step_by(3) {
        for k in 0..10 {
            let x = if let Some(s) = spacing {
                (200 + k * s) as f64
            } else {
                [201., 259., 386., 502., 580., 727., 780., 912., 1083., 1325.][k]
            };
            let d = FB / mm
                + if spacing.is_none() {
                    (x - 768.) / 1700. + (y as f64 - 632.) / 3500.
                } else {
                    0.
                };
            views[0].push([x, y as f64]);
            views[1].push([x - d, y as f64 + 0.12]);
        }
    }
    views
}
#[test]
fn depth_does_not_use_a_target_range_or_force_a_label() {
    for mm in [520., 1500., 3000., 5000., 9000.] {
        let mut v = scene(150..1100, mm, None);
        v[0].drain(100..250);
        v[1].drain(750..800);
        let found = reconstruct(&v, FB);
        assert_eq!(found.len(), 1);
        assert!(supported(&found[0].samples).len() > 1000);
        assert!(supported(&found[0].samples[..8]).is_empty());
        assert!((found[0].axis_mm() - mm).abs() < 1e-5);
        assert!(
            found[0]
                .samples
                .iter()
                .all(|p| p.table_row.is_none() && p.score > 0.)
        );
    }
    assert!(Table::read(&[0; 8896]).is_none());
    let mut t = Table(vec![(V::x(), -42.)]);
    assert_eq!(t.label(V::new(42., 0., 3000.)), Some(0));
    t.0.push((V::x(), -41.));
    assert_eq!(t.label(V::new(42., 0., 3000.)), None);
}
#[test]
fn reject_periodic_wall_duplicate_coordinates_and_unconstrained_row() {
    assert!(reconstruct(&scene(100..1200, 3000., Some(32)), FB).is_empty());
    let mut v = scene(130..1060, 2750., None);
    v[0].extend_from_within(..);
    assert!(reconstruct(&v, FB).is_empty());
    assert!(reconstruct(&scene(200..305, 3000., None), FB).is_empty());
}
#[test]
fn independent_surfaces_and_a_step_have_no_intermediate_sheet() {
    for height in [450, 780] {
        let mut a = scene(160..160 + height, 3000., None);
        let [l, r] = scene(160 + height..1060, 1720., None);
        a[0].extend(l);
        a[1].extend(r);
        let mut found = reconstruct(&a, FB);
        found.sort_by(|a, b| a.axis_mm().total_cmp(&b.axis_mm()));
        assert_eq!(found.len(), 2);
        assert!((found[0].axis_mm() - 1720.).abs() < 1.);
        assert!((found[1].axis_mm() - 3000.).abs() < 1.);
        assert!(
            found
                .iter()
                .flat_map(|s| &s.samples)
                .all(|p| p.xyz.z < 1850. || p.xyz.z > 2850.)
        );
    }
}
#[test]
fn motion_needs_independent_evidence_and_duplicates_never_vote_twice() {
    let a = reconstruct(&scene(150..1100, 3000., None), FB).remove(0);
    let b = reconstruct(&scene(150..1100, 3200., None), FB).remove(0);
    assert!(a.consistent(&b, Isometry3::translation(0., 0., -200.), 5.));
    assert!(!a.consistent(&b, Isometry3::identity(), 5.));
    let m = Model::new(&depthlab_calibration::synthetic::reference()).unwrap();
    let p = a.samples[0];
    assert!(repeat(&m, &[vec![p, p], vec![], vec![]]).is_empty());
    assert_eq!(repeat(&m, &[vec![p], vec![p], vec![]]).len(), 1);
    assert!(repeat(&m, &[vec![p], vec![b.samples[0]], vec![]]).is_empty());
}
