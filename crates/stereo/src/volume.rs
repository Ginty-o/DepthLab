//! Sparse signed distance blocks, projective model prediction and dual-grid extraction.
pub mod detail;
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
    weight: f32,
    last_weight: f32,
    first: u32,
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
// Dual cell vertex shared by the streaming and final extractors.
fn crossing(c: Key, ds: [f32; 8], pitch: f32) -> Option<V> {
    let mut pos = V::zeros();
    let mut n = 0.;
    for i in 0..8 {
        for j in 0..3 {
            let h = i | (1 << j);
            if (ds[i] < 0.) == (ds[h] < 0.) {
                continue;
            }
            let mut p = V::from(std::array::from_fn::<_, 3, _>(|l| ((i >> l) & 1) as f32));
            p[j] = ds[i] / (ds[i] - ds[h]);
            pos += p;
            n += 1.;
        }
    }
    (n > 0.).then(|| (vec(c) + pos / n) * pitch)
}
#[derive(Clone)]
pub struct Volume {
    blocks: HashMap<Key, Box<[Sample; 512]>>,
    block_limit: usize,
    size: f32,
    frames: u32,
    min_votes: u32,
    quality: bool,
    views: crate::visibility::Views,
    eyes: Option<Vec<V>>,
}
impl Volume {
    pub fn new(size: f32) -> Result<Self> {
        if !(0.5..=4.).contains(&size) && !crate::tracking::room::PITCHES.contains(&size) {
            return Err("invalid object or room voxel size".into());
        }
        Ok(Self {
            blocks: HashMap::new(),
            block_limit: 60_000,
            size,
            frames: 0,
            min_votes: 2,
            quality: false,
            views: Default::default(),
            eyes: None,
        })
    }
    /// Three GiB upper bound for voxel storage in continuous offline replay.
    /// Allocate on demand. The index and mesh extraction need additional RAM.
    pub fn continuous_replay(&mut self) {
        self.block_limit = (3usize << 30) / std::mem::size_of::<[Sample; 512]>();
    }
    /// Limit replay allocations on constrained hosts. Zero means unknown.
    pub fn reserve_for_extraction(&mut self, free: u64) {
        if free != 0 {
            let bytes = free.saturating_sub(384 << 20) / 2;
            self.block_limit = self
                .block_limit
                .min((bytes / size_of::<[Sample; 512]>() as u64) as usize);
        }
    }
    /// Adopt only ordinary, same-pitch observations. Keep the replay's own
    /// allocation budget. A different recipe must start fresh.
    pub fn resume_standard(&mut self, previous: Self) -> bool {
        if self.frames != 0
            || self.size != previous.size
            || self.min_votes != previous.min_votes
            || self.quality
            || previous.quality
            || self.eyes.is_some()
            || previous.eyes.is_some()
            || previous.blocks.len() > self.block_limit
        {
            return false;
        }
        self.blocks = previous.blocks;
        self.frames = previous.frames;
        true
    }
    pub fn block_count(&self) -> usize {
        self.blocks.len()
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
        if self.quality && v.weight < 0.32 {
            return None;
        }
        if self.eyes.is_some() && (!v.baseline || v.n < 6) {
            return None;
        }
        (v.n >= self.frames.min(self.min_votes)).then_some(v.d)
    }
    /// One vote per voxel per view, in grid units. Positive faces the observing camera.
    pub fn integrate(&mut self, pose: Pose, points: &[V]) -> Result<()> {
        self.accumulate(pose, points, None)
    }
    pub fn integrate_adaptive(
        &mut self,
        pose: Pose,
        m: &Model,
        points: &[crate::Point],
        far: f32,
        left: &[u8],
        motion: f32,
    ) -> Result<()> {
        if (self.frames > 0 && !self.quality) || left.len() != 1536 * 1263 || !motion.is_finite() {
            return Err("invalid adaptive input".into());
        }
        self.quality = true;
        self.min_votes = 3;
        let (p, w) = crate::quality::adaptive(m, points, far, left, motion);
        self.accumulate(pose, &p, Some(&w))
    }
    pub fn integrate_quality(
        &mut self,
        pose: Pose,
        m: &Model,
        points: &[crate::Point],
        far: f32,
        patch: Option<crate::patch::Patch>,
    ) -> Result<()> {
        if self.frames > 0 && !self.quality {
            return Err("mixed fusion modes".into());
        }
        self.quality = true;
        self.min_votes = 3;
        let (mut p, w) = crate::quality::filter(m, points, far);
        if let Some(plane) = patch {
            plane.constrain(m, pose, &mut p);
        }
        self.accumulate(pose, &p, Some(&w))
    }
    fn accumulate(&mut self, pose: Pose, points: &[V], weights: Option<&[f32]>) -> Result<()> {
        if self.quality != weights.is_some() {
            return Err("mixed fusion modes".into());
        }
        if let Some(eyes) = &mut self.eyes {
            eyes.push(pose.translation.vector);
            self.views.add(pose, points);
        }
        self.frames = self
            .frames
            .checked_add(1)
            .ok_or("volume frame counter overflow")?;
        let z = pose * V::z();
        let eye = pose.translation.vector / self.size;
        for (idx, &p) in points.iter().enumerate() {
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
                if self.blocks.len() >= self.block_limit && !self.blocks.contains_key(&key) {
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
                    if weights.is_none() {
                        s.d += (d - s.vote) / s.n as f32;
                    } else {
                        let prior = (s.weight - s.last_weight).max(0.);
                        s.d = if prior > 0.001 {
                            (s.d * s.weight - s.vote * s.last_weight) / prior
                        } else {
                            0.
                        };
                        s.weight = prior;
                    }
                } else {
                    if let Some(eyes) = &self.eyes {
                        if s.n == 0 {
                            s.first = self.frames - 1
                        } else if !s.baseline
                            && (eyes[s.first as usize] - pose.translation.vector).norm_squared()
                                >= 144.
                        {
                            s.baseline = true
                        }
                    }
                    s.last = self.frames;
                    s.n += 1;
                    if weights.is_none() {
                        s.d += (d - s.d) / s.n as f32;
                    }
                }
                if let Some(weights) = weights {
                    let robust = if s.weight >= 2. {
                        1. / (1. + ((d - s.d) / 1.5).powi(2))
                    } else {
                        1.
                    };
                    s.last_weight = weights[idx] * robust;
                    s.weight += s.last_weight;
                    s.d += (d - s.d) * s.last_weight / s.weight;
                }
                s.distance2 = distance2;
                s.vote = d;
            }
        }
        Ok(())
    }
    /// Compare incoming geometry with existing, voted voxels before integrating it.
    pub fn agreement(&self, pose: Pose, points: &[V]) -> (usize, usize) {
        let z = pose * V::z();
        let eye = pose.translation.vector / self.size;
        let mut hit = 0;
        let mut seen = 0;
        for &p in points.iter().step_by(5) {
            let w = eye + pose * p / self.size;
            let k = w.map(|a| a.round() as i32).into();
            if let Some(d) = self.get(k) {
                seen += 1;
                if (d + (vec(k) - w).dot(&z)).abs() < 1.0 {
                    hit += 1;
                }
            }
        }
        (hit, seen)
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
            block_limit: 60_000,
            frames: 2,
            quality: false,
            min_votes: 2,
            views: Default::default(),
            eyes: None,
        }
    }
    pub(crate) fn set_fine(&mut self, k: Key, d: f32) -> Result<()> {
        let (key, i) = address(k);
        if self.blocks.len() >= self.block_limit && !self.blocks.contains_key(&key) {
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
    fn edges(&self) -> Vec<(Key, usize, bool)> {
        self.bounded_edges(usize::MAX).expect("unbounded")
    }
    fn bounded_edges(&self, limit: usize) -> Result<Vec<(Key, usize, bool)>> {
        let mut edges = Vec::new();
        for (&key, b) in &self.blocks {
            for (i, s) in b.iter().enumerate() {
                if s.n < self.frames.min(self.min_votes)
                    || (self.quality && s.weight < 0.32)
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
                        if edges.len() >= limit {
                            return Err("standard edge budget exceeded".into());
                        }
                        edges.push((k, axis, s.d < 0.))
                    }
                }
            }
        }
        edges.sort_unstable();
        Ok(edges)
    }
    /// Bound topology scratch independently of the volume. The public
    /// preview and research extractors keep their previous limits.
    pub fn replay_mesh(&self, model: Option<&Model>, free: u64) -> Result<Mesh> {
        let limit = if free == 0 {
            8_000_000
        } else {
            (free.saturating_sub(384 << 20) / 512).min(8_000_000) as usize
        };
        let mut mesh = self.triangulate(self.bounded_edges(limit)?, |k| self.get(k));
        if self.eyes.is_some() {
            mesh = self.views.filter(mesh)
        }
        if let Some(m) = model {
            let r = m.axes.cast::<f32>();
            for v in &mut mesh.vertices {
                *v = r * *v;
            }
        }
        Ok(mesh)
    }
    pub(crate) fn extract(&self) -> Mesh {
        self.triangulate(self.edges(), |k| self.get(k))
    }
    /// Consume fusion accumulators before allocating the output mesh.
    pub fn frozen_mesh(mut self, model: &Model) -> Result<(Mesh, [usize; 3])> {
        if !self.quality || self.eyes.is_some() {
            return Err("expected quality volume".into());
        }
        let edges = self.edges();
        let n = self.frames.min(self.min_votes);
        let mut stats = [0; 3];
        let frozen: HashMap<_, _> = self
            .blocks
            .drain()
            .map(|(k, b)| {
                let block = crate::frozen::Frozen::pack(
                    |i| {
                        let s = b[i];
                        (s.n >= n && s.weight >= 0.32).then_some(s.d)
                    },
                    &mut stats,
                );
                (k, block)
            })
            .collect();
        let mut mesh = self.triangulate(edges, |k| {
            let (key, i) = address(k);
            frozen.get(&key)?.get(i)
        });
        let r = model.axes.cast::<f32>();
        for v in &mut mesh.vertices {
            *v = r * *v
        }
        Ok((mesh, stats))
    }
    fn triangulate(
        &self,
        edges: Vec<(Key, usize, bool)>,
        get: impl Fn(Key) -> Option<f32>,
    ) -> Mesh {
        let mut mesh = Mesh {
            vertices: vec![],
            faces: vec![],
        };
        self.append_edges(edges, get, &mut HashMap::new(), &mut mesh);
        mesh.compact()
    }
    // Fixed-pitch reconstruction carries the cells touching a slab cut forward.
    // Key by integer lattice cell, never by the rounded vertex position.
    fn append_edges(
        &self,
        edges: Vec<(Key, usize, bool)>,
        get: impl Fn(Key) -> Option<f32>,
        ids: &mut HashMap<Key, usize>,
        mesh: &mut Mesh,
    ) {
        let Mesh { vertices, faces } = mesh;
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
                        let Some(val) = get(std::array::from_fn(|j| c[j] + ((i >> j) & 1) as i32))
                        else {
                            return usize::MAX;
                        };
                        *d = val;
                    }
                    let Some(v) = crossing(c, ds, self.size) else {
                        return usize::MAX;
                    };
                    vertices.push(v);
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
            if self.quality
                && (vertices[i] - vertices[k]).norm_squared()
                    > (vertices[j] - vertices[l]).norm_squared()
            {
                faces.extend([[i, j, l], [j, k, l]]);
            } else {
                faces.extend([[i, j, k], [i, k, l]]);
            }
        }
    }
    /// Preserve supplied world coordinates when registration already used surveyed poses.
    pub fn world_mesh(&self) -> Mesh {
        let mut mesh = self.extract();
        if self.eyes.is_some() {
            mesh = self.views.filter(mesh)
        }
        mesh
    }
    pub fn mesh(&self, model: &Model) -> Mesh {
        let mut mesh = self.world_mesh();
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
    fn offline_budget_precedes_allocation_and_limits_crossings() {
        let mut v = Volume::new(1.).unwrap();
        v.reserve_for_extraction(0);
        assert_eq!(v.block_limit, 60000);
        v.reserve_for_extraction(512 << 20);
        assert!(v.block_limit < 60000);
        v.frames = 4;
        let mut b = Box::new([Sample::default(); 512]);
        for (i, x) in b.iter_mut().enumerate() {
            x.n = 3;
            x.d = if i % 2 == 0 { 1. } else { -1. };
        }
        v.blocks.insert([0; 3], b);
        assert!(v.bounded_edges(5).is_err());
        assert!(v.bounded_edges(5000).unwrap().len() > 5);
    }
    #[test]
    fn continuous_budget_is_lazy_and_only_limits_new_blocks() {
        let mut v = Volume::new(1.).unwrap();
        assert_eq!(v.block_limit, 60_000);
        v.continuous_replay();
        assert_eq!(v.block_count(), 0);
        assert!(v.block_limit > 60_000);
        assert!(v.block_limit * std::mem::size_of::<[Sample; 512]>() <= 3usize << 30);
        v.block_limit = 1;
        let sample = [V::new(0., 0., 100.)];
        v.integrate(Pose::identity(), &sample).unwrap();
        v.integrate(Pose::identity(), &sample).unwrap();
        assert!(
            v.integrate(Pose::identity(), &[V::new(16., 0., 100.)])
                .is_err()
        );
        assert_eq!(v.block_count(), 1);
    }
    #[test]
    fn quality_vote_replacement_and_temporal_outlier() {
        let mut map = Volume::new(1.).unwrap();
        map.quality = true;
        map.min_votes = 3;
        let p = V::new(0., 0., 300.);
        for _ in 0..4 {
            map.accumulate(
                Pose::identity(),
                &[V::new(0.15, 0., 301.), p],
                Some(&[0.5, 1.]),
            )
            .unwrap();
        }
        let (k, i) = address([0, 0, 300]);
        let s = map.blocks[&k][i];
        assert_eq!(s.n, 4);
        assert_eq!(s.weight, 4.);
        assert!(s.d.abs() < 1e-6);
        map.accumulate(Pose::identity(), &[V::new(0., 0., 302.)], Some(&[1.]))
            .unwrap();
        let d = map.get([0, 0, 300]).unwrap();
        assert!(d > 0. && d < 0.2);
        assert!(map.integrate(Pose::identity(), &[p]).is_err());
    }
    #[test]
    fn reject_small_islands_without_dropping_other_objects() {
        let m = Mesh {
            vertices: vec![V::zeros(); 11],
            faces: vec![[0, 1, 2], [2, 1, 3], [4, 5, 6], [7, 8, 9], [8, 9, 10]],
        };
        let c = m.components(Some(2));
        assert_eq!(c.faces.len(), 4);
        assert_eq!(c.vertices.len(), 8);
    }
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

#[test]
fn agreement_precedes_integration() {
    let pose = Pose::identity();
    let mut v = Volume::preview(1.5).unwrap();
    let sheet = |z: f32| {
        (-30..30)
            .flat_map(|i| (-30..30).map(move |j| V::new(i as f32, j as f32, z)))
            .collect::<Vec<_>>()
    };
    let surface = sheet(300.);
    assert_eq!(v.agreement(pose, &surface), (0, 0));
    for _ in 0..3 {
        v.integrate(pose, &surface).unwrap();
    }
    let (hit, n) = v.agreement(pose, &surface);
    assert!(n > 160 && hit * 10 > n * 9);
    let (false_hit, n) = v.agreement(pose, &sheet(303.));
    assert!(n > 160 && false_hit * 3 < n);
    assert_eq!(v.agreement(pose, &sheet(330.)), (0, 0));
}

#[test]
fn extended_baseline_does_not_alias_the_first_view() {
    let mut vol = Volume::new(1.).unwrap();
    vol.require_baseline();
    vol.frames = 65536;
    vol.eyes = Some(vec![V::new(60., 0., 0.); 65536]);
    let point = [V::new(0., 0., 100.)];
    vol.integrate(Pose::identity(), &point).unwrap();
    vol.integrate(Pose::identity(), &point).unwrap();
    let v = vol
        .blocks
        .values()
        .flat_map(|b| b.iter())
        .find(|v| v.n == 2)
        .unwrap();
    assert_eq!(v.first, 65536);
    assert!(!v.baseline);
}
