//! Keep distant measurements out of pose estimation. Retain camera coordinates
//! until both optimizers have settled, then compare in world space.
use super::{EXTENDED, FAR};
use depthlab_stereo::{
    Model,
    gpu::{Preview, Rectified},
    tracking,
};
use nalgebra::Vector3;
use std::collections::BTreeMap;
type V = Vector3<f32>;

#[derive(Default)]
pub struct Moving {
    gpu: Option<Preview>,
    failed: bool,
    count: usize,
}
impl Moving {
    pub fn sample(&mut self, model: &Model, images: &Rectified, ordinal: usize) -> Vec<V> {
        if !ordinal.is_multiple_of(5) || self.failed || self.count >= 2_000_000 {
            return Vec::new();
        }
        let mut run = || -> depthlab_usb::Result<_> {
            if self.gpu.is_none() {
                self.gpu = Some(Preview::extended_room()?);
            }
            let pts = self.gpu.as_mut().unwrap().borrowed(model, images)?;
            let mut rays: Vec<_> = tracking::rectified(model, &pts)
                .into_iter()
                .zip(pts)
                .filter_map(|(v, p)| (band(v.z).is_some() && p.confidence >= 0.72).then_some(v))
                .collect();
            let stride = rays.len().div_ceil(5000).max(1);
            if stride > 1 {
                rays = rays.into_iter().step_by(stride).collect();
            }
            self.count += rays.len();
            Ok(rays)
        };
        run().unwrap_or_else(|e| {
            self.failed = true;
            crate::console::report!("Skipping optional moving range samples {e}");
            Vec::new()
        })
    }
}
fn band(z: f32) -> Option<(i32, f32, usize)> {
    if z <= FAR || z > EXTENDED || !z.is_finite() {
        return None;
    }
    Some(if z < 6000. {
        (0, 75., 3)
    } else if z < 10000. {
        (1, 125., 4)
    } else {
        (2, 220., 6)
    })
}
type Key = (i32, [i32; 3]);
struct Cell {
    first: V,
    sum: V,
    last: usize,
    count: usize,
    needed: usize,
    moved: bool,
}
impl Cell {
    fn confirmed(&self) -> bool {
        self.moved && self.count >= self.needed
    }
}
#[derive(Default)]
pub struct Grid(BTreeMap<Key, Cell>);
impl Grid {
    pub fn observe(&mut self, k: usize, pose: tracking::Pose, p: V) {
        let Some((b, pitch, needed)) = band(p.z) else {
            return;
        };
        let origin = pose.translation.vector;
        let q = pose * p + origin;
        if !q.iter().all(|v| v.is_finite() && v.abs() < 100_000.) {
            return;
        }
        let key = (b, q.map(|v| (v / pitch).round() as i32).into());
        if self.0.len() >= 400_000 && !self.0.contains_key(&key) {
            return;
        }
        let c = self.0.entry(key).or_insert(Cell {
            first: origin,
            sum: V::zeros(),
            last: usize::MAX,
            count: 0,
            needed,
            moved: false,
        });
        if c.count > 0 && k.saturating_sub(c.last) < 4 {
            return;
        }
        c.moved |= (origin - c.first).norm() >= 35.;
        c.last = k;
        c.sum += q;
        c.count += 1;
    }
    pub fn confirmed(&self) -> Vec<V> {
        let mut out = vec![];
        for (&(b, xyz), c) in &self.0 {
            if !c.confirmed() {
                continue;
            }
            let mut contacts = 0;
            for axis in 0..3 {
                for sign in [-1, 1] {
                    let mut nbr = xyz;
                    nbr[axis] += sign;
                    contacts += usize::from(self.0.get(&(b, nbr)).is_some_and(Cell::confirmed));
                }
            }
            if contacts >= 2 {
                out.push(c.sum / c.count as f32);
            }
        }
        out
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn repeated_motion_compensated_depth_survives_but_single_view_scatter_does_not() {
        for (depth, n, step) in [(4500., 3, 75.), (7500., 4, 125.), (14080., 6, 220.)] {
            let mut g = Grid::default();
            for i in 0..n {
                let origin = V::new(i as f32 * 50., 0., 0.);
                let pose = tracking::Pose::from_parts(
                    origin.into(),
                    nalgebra::UnitQuaternion::from_scaled_axis(V::y() * 0.01 * i as f32),
                );
                for j in -1..=1 {
                    let p = pose.rotation.inverse() * (V::new(j as f32 * step, 0., depth) - origin);
                    for _ in 0..8 {
                        g.observe(5 * i, pose, p);
                    }
                }
                g.observe(5 * i, pose, V::new(2400., 0., depth));
                if i < n - 1 {
                    assert!(g.confirmed().is_empty());
                }
            }
            let q = g.confirmed();
            assert_eq!(q.len(), 1);
            assert!((q[0].z - depth).abs() < 0.01);
        }
        assert!(band(3400.).is_none());
        assert!(band(f32::NAN).is_none());
        assert!(band(22000.).is_none());
    }
}
