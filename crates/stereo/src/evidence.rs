//! Reproject an exported surface into separated rectified depth maps.
//! Missing samples and nearer occluders do not count against a vertex.
use crate::{
    Model, Point,
    tracking::{Mesh, Pose, rectified},
};
use nalgebra::Vector3;
#[derive(Clone, Copy, Default)]
pub struct Votes {
    pub agree: u32,
    pub free: u32,
    pub hidden: u32,
    pub ambiguous: u32,
}
impl Votes {
    pub fn conflict(&self) -> bool {
        self.free >= 3 && self.free * 2 > self.agree
    }
    fn vote(&mut self, near: f32, far: f32, z: f32, count: u16) {
        if count < 2 || !near.is_finite() {
            return;
        }
        let limit = (0.8 + 0.000009 * z * z).min(5.);
        if near > z + limit * 1.5 {
            self.free += 1
        } else if far < z - limit {
            self.hidden += 1
        } else if (near - z).abs() <= limit && (far - z).abs() <= limit {
            self.agree += 1
        } else {
            self.ambiguous += 1
        }
    }
}
fn cell(q: Vector3<f32>) -> Option<usize> {
    if q.z <= 0. {
        return None;
    }
    let x = 330. * q.x / q.z + 192.;
    let y = 330. * q.y / q.z + 158.;
    ((0.0..384.).contains(&x) && (0.0..316.).contains(&y)).then(|| y as usize * 384 + x as usize)
}
pub struct Audit {
    pub votes: Vec<Votes>,
    poses: Vec<Pose>,
}
impl Audit {
    pub fn new(mesh: &Mesh) -> Self {
        Self {
            votes: vec![Votes::default(); mesh.vertices.len()],
            poses: vec![],
        }
    }
    pub fn views(&self) -> usize {
        self.poses.len()
    }
    pub fn distinct(&self, pose: Pose) -> bool {
        !self.poses.iter().any(|p| {
            (p.translation.vector - pose.translation.vector).norm_squared() < 25.
                && p.rotation.angle_to(&pose.rotation) < 0.035
        })
    }
    pub fn observe(&mut self, m: &Model, mesh: &Mesh, pose: Pose, points: &[Point]) {
        if !self.distinct(pose) {
            return;
        }
        self.poses.push(pose);
        let mut bins = vec![(f32::INFINITY, 0f32, 0u16); 384 * 316];
        for (p, v) in points.iter().zip(rectified(m, points)) {
            if p.confidence >= 0.75
                && let Some(i) = cell(v)
            {
                let b = &mut bins[i];
                b.0 = b.0.min(v.z);
                b.1 = b.1.max(v.z);
                b.2 = b.2.saturating_add(1);
            }
        }
        let view = m.view(pose);
        for (p, v) in mesh.vertices.iter().zip(&mut self.votes) {
            let q = view.axes * *p + view.offset;
            if let Some(i) = cell(q) {
                let (near, far, count) = bins[i];
                v.vote(near, far, q.z, count);
            }
        }
    }
}
#[test]
fn supported_hidden_unknown_and_free() {
    let mut v = Votes::default();
    for _ in 0..6 {
        v.vote(200., 201., 300., 3);
        v.vote(290., 320., 300., 2);
        v.vote(330., 330., 300., 1);
    }
    assert!(!v.conflict());
    assert_eq!((v.hidden, v.ambiguous), (6, 6));
    for _ in 0..3 {
        v.vote(308., 309., 300., 2);
    }
    assert!(v.conflict());
    for _ in 0..7 {
        v.vote(299., 300., 300., 3);
    }
    assert!(!v.conflict());
}
