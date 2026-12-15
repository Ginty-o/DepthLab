//! Independently spaced depth images for vetoing unsupported TSDF surfaces.
use crate::tracking::{Mesh, Pose};
use nalgebra::Vector3;
type V = Vector3<f32>;
#[derive(Clone, Default)]
pub(crate) struct Views(Vec<(Pose, Vec<f32>)>);
fn index(p: V) -> Option<usize> {
    if p.z <= 0. {
        return None;
    }
    let x = (p.x * 220. / p.z + 128.).floor();
    let y = (p.y * 220. / p.z + 316. / 3.).floor();
    ((0.0..256.).contains(&x) && (0.0..211.).contains(&y)).then(|| y as usize * 256 + x as usize)
}
impl Views {
    pub fn add(&mut self, p: Pose, points: &[V]) {
        if self.0.len() >= 96
            || self
                .0
                .iter()
                .any(|(q, _)| (q.translation.vector - p.translation.vector).norm() < 6.)
        {
            return;
        }
        let mut image = vec![f32::INFINITY; 256 * 211];
        for &v in points {
            if let Some(i) = index(v) {
                image[i] = image[i].min(v.z)
            }
        }
        self.0.push((p, image))
    }
    fn supported(&self, v: V) -> bool {
        let (mut yes, mut no) = (0, 0);
        for (p, image) in &self.0 {
            let w = p
                .rotation
                .inverse_transform_vector(&(v - p.translation.vector));
            if let Some(i) = index(w) {
                let d = image[i] - w.z;
                if d.abs() < 3. {
                    yes += 1
                } else if d.is_finite() && d > 6. {
                    no += 1
                }
            }
        }
        yes >= 3 && yes >= no
    }
    pub fn filter(&self, mut mesh: Mesh) -> Mesh {
        let keep: Vec<_> = mesh.vertices.iter().map(|&p| self.supported(p)).collect();
        mesh.faces.retain(|face| face.iter().all(|&i| keep[i]));
        mesh.compact()
    }
}
#[test]
fn distinguish_occlusion_from_free_space() {
    let mut views = Views::default();
    let a = V::new(0., 0., 300.);
    for i in 0..6 {
        let t = V::x() * 10. * i as f32;
        views.add(
            Pose::translation(t.x, 0., 0.),
            &[a - t, (a - t) * 1.3, (a - t) * 0.8 + V::y() * 10.],
        );
    }
    assert!(views.supported(a));
    assert!(!views.supported(a * 0.8));
    assert!(!views.supported(a * 1.3));
}
