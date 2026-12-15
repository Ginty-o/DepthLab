//! Sparse signed distance blocks, projective model prediction and dual-grid extraction.
use crate::{
    Model, Result,
    tracking::{Mesh, Pose},
};
use nalgebra::Vector3;
use std::collections::HashMap;
type V = Vector3<f32>;
type Key = [i32; 3];
#[derive(Clone, Copy, Default)]
struct Sample {
    d: f32,
    n: u32,
    last: u32,
    distance2: f32,
    vote: f32,
    first: u16,
    baseline: bool,
}
#[test]
fn preview_votes_do_not_change_the_standard_map() {
    let mut a = Volume::preview(2.5).unwrap();
    a.frames = 10;
    let mut block = Box::new([Sample::default(); 512]);
    block[0].n = 3;
    block[1].n = 4;
    a.blocks.insert([0; 3], block);
    assert!(a.get([0; 3]).is_none());
    assert!(a.get([1, 0, 0]).is_some());
    assert_eq!(Volume::new(2.5).unwrap().min_votes, 2);
}
fn address(k: Key) -> (Key, usize) {
    let [x, y, z] = k.map(|a| (a & 7) as usize);
    (k.map(|a| a >> 3), x + 8 * y + 64 * z)
}
fn vec(k: Key) -> V {
    V::from(k.map(|a| a as f32))
}
fn shift(mut k: Key, axis: usize, by: i32) -> Key {
    k[axis] += by;
    k
}
#[derive(Clone)]
pub struct Volume {
    blocks: HashMap<Key, Box<[Sample; 512]>>,
    size: f32,
    frames: u32,
    min_votes: u32,
    views: crate::visibility::Views,
    eyes: Option<Vec<V>>,
}
impl Volume {
    pub fn new(size: f32) -> Result<Self> {
        if !(0.5..=4.).contains(&size) {
            return Err("voxel size outside 0.5..4".into());
        }
        Ok(Self {
            blocks: HashMap::new(),
            size,
            frames: 0,
            min_votes: 2,
            views: Default::default(),
            eyes: None,
        })
    }
    /// Require repeated support once the live preview has warmed up.
    pub fn preview(size: f32) -> Result<Self> {
        Ok(Self {
            min_votes: 4,
            ..Self::new(size)?
        })
    }
    /// Reject single-view sheets on offline replay. Require separated camera centers.
    pub fn require_baseline(&mut self) {
        assert_eq!(self.frames, 0);
        self.eyes = Some(vec![]);
    }
    pub fn include_all_views(&mut self) {
        self.eyes = None;
        self.views = Default::default();
    }
    fn get(&self, k: Key) -> Option<f32> {
        let (b, i) = address(k);
        let v = self.blocks.get(&b)?[i];
        if self.eyes.is_some() && (!v.baseline || v.n < 6) {
            return None;
        }
        (v.n >= self.frames.min(self.min_votes)).then_some(v.d)
    }
    /// One vote per voxel per view, in grid units. Positive faces the observing camera.
    pub fn integrate(&mut self, pose: Pose, points: &[V]) -> Result<()> {
        if let Some(eyes) = &mut self.eyes {
            if eyes.len() >= u16::MAX as usize {
                return Err("camera limit".into());
            }
            eyes.push(pose.translation.vector);
            self.views.add(pose, points);
        }
        self.frames += 1;
        let z = pose * V::z();
        let eye = pose.translation.vector / self.size;
        for &p in points {
            if p.z <= 0. || !p.iter().all(|a| a.is_finite()) {
                continue;
            }
            let offset = pose * p / self.size;
            let surface = eye + offset;
            let ray = offset / offset.norm();
            for step in -3..=3 {
                let at = surface + ray * step as f32;
                let k = at.map(|a| a.round() as i32).into();
                let (key, i) = address(k);
                if self.blocks.len() >= 60000 {
                    return Err("volume block limit reached, use coarser resolution".into());
                }
                let b = self
                    .blocks
                    .entry(key)
                    .or_insert_with(|| Box::new([Sample::default(); 512]));
                let s = &mut b[i];
                let offset = surface - vec(k);
                let d = offset.dot(&z);
                if d.abs() > 3. {
                    continue;
                }
                // Prefer the ray nearest the voxel center, independent of raster order.
                let distance2 = (offset - ray * offset.dot(&ray)).norm_squared();
                if s.last == self.frames {
                    if distance2 > s.distance2 || (distance2 == s.distance2 && d >= s.vote) {
                        continue;
                    }
                    s.d += (d - s.vote) / s.n as f32;
                } else {
                    if let Some(eyes) = &self.eyes {
                        if s.n == 0 {
                            s.first = (self.frames - 1) as u16
                        } else if !s.baseline
                            && (eyes[s.first as usize] - pose.translation.vector).norm_squared()
                                >= 144.
                        {
                            s.baseline = true
                        }
                    }
                    s.last = self.frames;
                    s.n += 1;
                    s.d += (d - s.d) / s.n as f32;
                }
                s.distance2 = distance2;
                s.vote = d;
            }
        }
        Ok(())
    }
    // Predict a zero crossing near measured depth. Never extrapolate over a missing voxel.
    pub fn predict(&self, pose: Pose, points: &[V]) -> Vec<V> {
        let z = pose * V::z();
        let eye = pose.translation.vector / self.size;
        points
            .iter()
            .filter_map(|&p| {
                let w = eye + pose * p / self.size;
                let k = w.map(|a| a.round() as i32).into();
                let delta = self.get(k)? + (vec(k) - w).dot(&z);
                (delta.abs() < 1.5).then(|| p * (1. + delta * self.size / p.z))
            })
            .collect()
    }
    pub(crate) fn import_fine(size: f32) -> Self {
        Self {
            size,
            blocks: HashMap::new(),
            frames: 2,
            min_votes: 2,
            views: Default::default(),
            eyes: None,
        }
    }
    pub(crate) fn set_fine(&mut self, k: Key, d: f32) -> Result<()> {
        let (key, i) = address(k);
        if self.blocks.len() >= 60000 && !self.blocks.contains_key(&key) {
            return Err("fine extraction block budget exceeded, reduce region".into());
        }
        let block = self
            .blocks
            .entry(key)
            .or_insert_with(|| Box::new([Sample::default(); 512]));
        block[i] = Sample {
            d,
            n: 2,
            ..Default::default()
        };
        Ok(())
    }
    pub(crate) fn extract(&self) -> Mesh {
        let mut edges = Vec::new();
        for (&key, b) in &self.blocks {
            for (i, s) in b.iter().enumerate() {
                if s.n < self.frames.min(self.min_votes)
                    || s.d.abs() > 2.
                    || (self.eyes.is_some() && (!s.baseline || s.n < 6))
                {
                    continue;
                }
                let k = std::array::from_fn(|j| 8 * key[j] + ((i >> (3 * j)) & 7) as i32);
                for axis in 0..3 {
                    let Some(d) = self.get(shift(k, axis, 1)) else {
                        continue;
                    };
                    if (d < 0.) != (s.d < 0.) {
                        edges.push((k, axis, s.d < 0.))
                    }
                }
            }
        }
        edges.sort_unstable();
        let mut ids = HashMap::new();
        let mut vertices = vec![];
        let mut faces = vec![];
        for (k, a, negative) in edges {
            let u = (a + 1) % 3;
            let v = (a + 2) % 3;
            let cells = [
                k,
                shift(k, u, -1),
                shift(shift(k, u, -1), v, -1),
                shift(k, v, -1),
            ];
            let mut quad = cells.map(|c| {
                *ids.entry(c).or_insert_with(|| {
                    let mut ds = [0.; 8];
                    for (i, d) in ds.iter_mut().enumerate() {
                        let Some(val) =
                            self.get(std::array::from_fn(|j| c[j] + ((i >> j) & 1) as i32))
                        else {
                            return usize::MAX;
                        };
                        *d = val;
                    }
                    let mut pos = V::zeros();
                    let mut n = 0.;
                    for i in 0..8 {
                        for j in 0..3 {
                            let h = i | (1 << j);
                            if (ds[i] < 0.) == (ds[h] < 0.) {
                                continue;
                            }
                            let mut p =
                                V::from(std::array::from_fn::<_, 3, _>(|l| ((i >> l) & 1) as f32));
                            p[j] = ds[i] / (ds[i] - ds[h]);
                            pos += p;
                            n += 1.;
                        }
                    }
                    if n == 0. {
                        return usize::MAX;
                    }
                    vertices.push((vec(c) + pos / n) * self.size);
                    vertices.len() - 1
                })
            });
            if quad.contains(&usize::MAX) {
                continue;
            }
            if !negative {
                quad.reverse()
            }
            let [i, j, k, l] = quad;
            faces.extend([[i, j, k], [i, k, l]]);
        }
        Mesh { vertices, faces }.compact()
    }
    pub fn mesh(&self, model: &Model) -> Mesh {
        let mut mesh = self.extract();
        if self.eyes.is_some() {
            mesh = self.views.filter(mesh)
        }
        let r = model.axes.cast::<f32>();
        for v in &mut mesh.vertices {
            *v = r * *v
        }
        mesh
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn baseline_rejects_stationary_sheet() {
        let mut v = Volume::new(1.).unwrap();
        v.require_baseline();
        let cloud: Vec<_> = (-12..=12)
            .flat_map(|x| (-12..=12).map(move |y| V::new(x as f32, y as f32, 290.4)))
            .collect();
        for _ in 0..8 {
            v.integrate(Pose::identity(), &cloud).unwrap()
        }
        assert!(v.extract().faces.is_empty());
        let moved: Vec<_> = cloud.iter().map(|p| p - V::x() * 18.).collect();
        v.integrate(Pose::translation(18., 0., 0.), &moved).unwrap();
        assert!(!v.extract().faces.is_empty());
    }
    #[test]
    fn curved_sheet_keeps_unobserved_strip_open() {
        // A partial cylinder at known poses, intentionally missing a 12-unit band.
        let mut volume = Volume::new(1.).unwrap();
        let mut points = Vec::new();
        for j in -40..=40 {
            for i in -100..=100 {
                let x = i as f32 * 0.2;
                if x.abs() < 6. {
                    continue;
                }
                points.push(V::new(
                    x,
                    j as f32 * 0.5,
                    280. - (30_f32.powi(2) - x * x).sqrt(),
                ));
            }
        }
        for shift in [-5., 0., 5.] {
            let pose = Pose::new(V::x() * shift, V::zeros());
            let cloud: Vec<_> = points.iter().map(|p| p - pose.translation.vector).collect();
            volume.integrate(pose, &cloud).unwrap();
        }
        let mesh = volume.extract();
        assert!(mesh.faces.len() > 1000);
        let mut errors: Vec<_> = mesh
            .vertices
            .iter()
            .map(|p| {
                assert!(p.x.abs() > 4.);
                (p.x.hypot(p.z - 280.) - 30.).abs()
            })
            .collect();
        errors.sort_by(f32::total_cmp);
        println!("known cylinder p95 {}", errors[errors.len() * 95 / 100]);
        assert!(errors[errors.len() * 95 / 100] < 0.25);
    }
    #[test]
    fn nearest_ray_is_order_independent() {
        let mut v = Volume::new(1.).unwrap();
        let mut p = [V::new(0.40, 0., 100.4), V::new(0., 0., 100.1)];
        for _ in 0..3 {
            v.integrate(Pose::identity(), &p).unwrap();
            assert!((v.get([0, 0, 100]).unwrap() - 0.1).abs() < 1e-4);
            p.reverse();
        }
        assert_eq!(v.blocks[&[0, 0, 12]][256].n, 3);
    }
    #[test]
    fn opposite_surfaces_and_unknown_space() {
        let mut v = Volume::new(1.).unwrap();
        let p: Vec<_> = (-20..=20)
            .flat_map(|i| (-20..=20).map(move |j| V::new(i as f32, j as f32, 100.25)))
            .collect();
        let back = Pose::new(V::new(0., 0., 230.), V::y() * std::f32::consts::PI);
        for pose in [Pose::identity(), back] {
            for _ in 0..2 {
                v.integrate(pose, &p).unwrap()
            }
        }
        let mesh = v.extract();
        assert!(mesh.faces.len() > 5000);
        for z in [100.25, 129.75] {
            assert!(
                mesh.vertices
                    .iter()
                    .filter(|x| (x.z - z).abs() < 0.01)
                    .count()
                    > 1200
            )
        }
        for f in mesh.faces {
            let [a, b, c] = f.map(|i| mesh.vertices[i]);
            assert!((a - b).norm() < 2. && (b - c).norm() < 2.);
            assert!((b - a).cross(&(c - a)).z * (a.z - 115.) > 0.);
        }
        assert!(
            v.predict(Pose::identity(), &[V::new(0., 0., 115.)])
                .is_empty()
        );
        assert!((v.predict(Pose::identity(), &[V::new(0., 0., 100.7)])[0].z - 100.25).abs() < 0.01);
    }
}
