//! Immutable indexed buffers. Reuse them across all camera updates.
use super::{
    mesh_gpu::{Buffers, Draw},
    viewport::Scene,
    workbench::Geometry,
};
use depthlab_stereo::tracking::Mesh;
use nalgebra::{Matrix3, Matrix4, Vector3 as V};
use std::sync::Arc;
#[derive(Clone)]
pub struct Layer {
    model: Arc<Geometry>,
    faces: Arc<Buffers>,
}
impl Layer {
    #[cfg(test)]
    pub fn vertices(&self) -> &[[f32; 7]] {
        &self.model.vertices
    }
    pub fn triangles(&self) -> usize {
        self.faces.ordinary.len()
    }
    fn build(vertices: Vec<[f32; 7]>, faces: &[[usize; 3]]) -> Self {
        let ordinary = faces.iter().map(|f| f.map(|i| i as u32)).collect();
        Self {
            model: Arc::new(Geometry {
                vertices,
                faces: vec![],
            }),
            faces: Arc::new(Buffers {
                ordinary,
                selected: vec![],
            }),
        }
    }
    pub fn from_scene(s: &Scene) -> Self {
        let vertices = s
            .points
            .iter()
            .zip(&s.normals)
            .map(|(p, &[a, b, c])| {
                let [x, y, z] = p.xyz;
                [x, y, z, a, b, c, 1.]
            })
            .collect();
        Self::build(vertices, &s.faces)
    }
    pub fn from_mesh(mesh: Mesh) -> Self {
        let mut normals = vec![V::zeros(); mesh.vertices.len()];
        for &[a, b, c] in &mesh.faces {
            let n =
                (mesh.vertices[b] - mesh.vertices[a]).cross(&(mesh.vertices[c] - mesh.vertices[a]));
            for k in [a, b, c] {
                normals[k] += n;
            }
        }
        let vertices = mesh
            .vertices
            .iter()
            .zip(normals)
            .map(|(v, n)| {
                let n = n.try_normalize(1e-8).unwrap_or_default();
                [v.x, v.y, v.z, n.x, n.y, n.z, 1.]
            })
            .collect();
        Self::build(vertices, &mesh.faces)
    }
}

/// Clip coordinates match the CPU preview including the upright sensor flip,
/// half-pixel center and pointer-relative pan/zoom.
pub struct Camera {
    matrix: Matrix4<f32>,
    rotation: Matrix3<f32>,
    following: bool,
}
impl Camera {
    pub fn follow(view: Matrix4<f32>, size: [f32; 2], pan: [f32; 2], zoom: f32) -> Self {
        let [w, h] = size;
        let r = (w / 768.).min(h / 632.) * zoom;
        let mut projection = Matrix4::zeros();
        projection[(0, 0)] = -1320. * r / w;
        projection[(1, 1)] = 1320. * r / h;
        projection[(0, 2)] = (2. * pan[0] - r) / w;
        projection[(1, 2)] = (r - 2. * pan[1]) / h;
        // Near ~79 mm, far 8 m. 160 is also the depth-bias factor in mesh_gpu.
        projection[(2, 2)] = 1.02;
        projection[(2, 3)] = -160.;
        projection[(3, 2)] = 1.;
        Self {
            matrix: projection * view,
            rotation: view.fixed_view::<3, 3>(0, 0).into_owned(),
            following: true,
        }
    }
    pub fn orbit(
        center: [f32; 3],
        size: [f32; 2],
        pan: [f32; 2],
        scale: f32,
        angles: [f32; 2],
        basis: nalgebra::Rotation3<f32>,
    ) -> Self {
        let [w, h] = size;
        let [yaw, pitch] = angles;
        let rotation = (nalgebra::Rotation3::from_axis_angle(&V::x_axis(), pitch)
            * nalgebra::Rotation3::from_axis_angle(&V::y_axis(), yaw)
            * basis)
            .into_inner();
        let mut projection = Matrix4::identity();
        projection[(0, 0)] = -2. * scale / w;
        projection[(1, 1)] = 2. * scale / h;
        projection[(0, 3)] = 2. * pan[0] / w;
        projection[(1, 3)] = -2. * pan[1] / h;
        projection[(2, 2)] = 1. / 8192.;
        Self {
            matrix: projection
                * rotation.to_homogeneous()
                * Matrix4::new_translation(&-V::from(center)),
            rotation,
            following: false,
        }
    }
    pub fn draw(&self, layer: &Layer, coarse: bool) -> Draw {
        Draw {
            model: layer.model.clone(),
            colors: None,
            faces: layer.faces.clone(),
            matrix: self.matrix,
            rotation: self.rotation,
            material: if coarse {
                if self.following { 8 } else { 9 }
            } else {
                10
            },
            light: 0.86,
            cut: [0.; 4],
            wire: false,
        }
    }
}
#[test]
fn camera_matches_cpu_pixel_center_and_depth() {
    use nalgebra::Vector4;
    let c = Camera::follow(Matrix4::identity(), [1536., 1264.], [17., -31.], 1.);
    let pixel = |p: Vector4<f32>| {
        let clip = c.matrix * p;
        [
            (1. + clip.x / clip.w) * 768.,
            (1. - clip.y / clip.w) * 632.,
            clip.z / clip.w,
        ]
    };
    let center = pixel(Vector4::new(0., 0., 300., 1.));
    let near = pixel(Vector4::new(10., 10., 220., 1.));
    assert!((center[0] - 784.).abs() < 0.001 && (center[1] - 600.).abs() < 0.001);
    assert!(near[0] < center[0] && near[1] < center[1] && near[2] < center[2]);
    let orbit = Camera::orbit(
        [10., 0., 220.],
        [800., 600.],
        [0., 0.],
        2.,
        [0., 0.],
        nalgebra::Rotation3::identity(),
    );
    assert!((orbit.matrix * Vector4::new(10., 0., 220., 1.) - Vector4::w()).norm() < 1e-5);
    let leveled = Camera::orbit(
        [10., 0., 220.],
        [800., 600.],
        [0., 0.],
        2.,
        [0., 0.],
        crate::room::level::basis(V::x()),
    );
    let up = leveled.matrix * Vector4::new(22., 0., 220., 1.);
    assert!(up.x.abs() < 1e-6 && up.y > 0. && up.z.abs() < 1e-6);
}
