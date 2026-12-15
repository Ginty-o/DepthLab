//! Explicit planar prior on a user-confirmed rectangle in native export coordinates.
use crate::{Model, Result, tracking::Pose};
use nalgebra::Vector3 as V;
#[derive(Clone, Copy)]
pub struct Patch {
    center: V<f32>,
    normal: V<f32>,
    u: V<f32>,
    v: V<f32>,
    half: V<f32>,
}
impl Patch {
    pub fn new(values: [f32; 12]) -> Result<Self> {
        if !values.iter().all(|x| x.is_finite()) {
            return Err("invalid rectangle".into());
        }
        let a = |i| V::from_column_slice(&values[i..i + 3]);
        let normal = a(3).try_normalize(1e-5).ok_or("missing normal")?;
        let v = normal
            .cross(&a(6))
            .try_normalize(1e-5)
            .ok_or("parallel axis")?;
        let half = a(9);
        if half.min() <= 0. || half.z > 10. || half.max() > 500. {
            return Err("invalid patch half extents".into());
        }
        Ok(Self {
            center: a(0),
            normal,
            u: v.cross(&normal),
            v,
            half,
        })
    }
    fn displacement(&self, p: V<f32>) -> f32 {
        let a = p - self.center;
        let h = a.dot(&self.normal);
        if h.abs() <= self.half.z
            && a.dot(&self.u).abs() <= self.half.x
            && a.dot(&self.v).abs() <= self.half.y
        {
            h
        } else {
            0.
        }
    }
    pub(crate) fn constrain(&self, m: &Model, pose: Pose, points: &mut [V<f32>]) {
        let a = m.axes.cast::<f32>();
        let r = a * pose.rotation.to_rotation_matrix().into_inner();
        let t = a * pose.translation.vector;
        let n = r.transpose() * self.normal;
        for p in points {
            *p -= n * self.displacement(r * *p + t);
        }
    }
}
#[test]
fn only_explicit_rectangle() {
    let p = Patch::new([0., 0., 100., 0., 0., 1., 1., 0., 0., 20., 5., 2.]).unwrap();
    for (x, y, z, h) in [
        (0., 0., 101., 1.),
        (0., 0., 99., -1.),
        (21., 0., 101., 0.),
        (0., 6., 101., 0.),
        (0., 0., 103., 0.),
    ] {
        assert_eq!(p.displacement(V::new(x, y, z)), h)
    }
    assert!(Patch::new([0.; 12]).is_err())
}
