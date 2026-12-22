//! Multi-resolution projective fusion. Every tile shares a native-coordinate lattice.
use super::{Key, Volume, address, shift, vec};
use crate::{Result, tracking::Mesh};
use nalgebra::{Matrix3, Vector3};
use std::{
    collections::HashMap,
    io::{Read, Seek, SeekFrom, Write},
};
#[path = "fusion.rs"]
mod fusion;
mod progressive;
mod refine;
mod slabs;
pub use progressive::Progressive;
pub use slabs::reconstruct_tiled;
pub use slabs::{Refinement, reconstruct_refined};
type V = Vector3<f32>;
#[derive(Default, Clone, Copy)]
struct Vote {
    mean: f32,
    sum: f32,
    scatter: f32,
    hits: u16,
    near: u16,
}
impl Vote {
    fn observe(&mut self, d: f32, w: f32, pitch: f32, coarse: bool) {
        let err = d - self.mean;
        let weight = if self.hits < 3 {
            w
        } else {
            w / (1. + (err / (pitch * 1.65)).powi(2))
        };
        let a = weight / (weight + self.sum);
        self.mean += a * err;
        self.scatter = (1. - a) * (self.scatter + a * err * err);
        self.sum += weight;
        self.hits += 1;
        // Coarse nodes are two pitches apart. A plane exactly on a node
        // still needs a measured sign on the neighboring node.
        if d.abs() < pitch * if coarse { 2.25 } else { 1.85 } {
            self.near += 1;
        }
    }
    fn valid(self, pitch: f32) -> Option<f32> {
        (self.hits >= 3
            && self.sum >= 1.5
            && self.scatter < (pitch * 1.70).powi(2)
            && self.near >= 2
            && self.near * 5 >= self.hits)
            .then_some(self.mean)
    }
}
struct Grid {
    idx: HashMap<Key, usize>,
    data: Vec<Vec<Vote>>,
    fine: Vec<bool>,
    pitch: f32,
    // Distance scale for depth evidence can exceed the output cell pitch.
    vote_pitch: f32,
}
fn is_fine(census: &HashMap<Key, (u16, u16)>, k: Key) -> bool {
    let detail = |k: &Key| {
        census
            .get(k)
            .is_some_and(|&(seen, sharp)| sharp >= 3 && sharp * 2 >= seen)
    };
    detail(&k) || (0..3).any(|axis| detail(&shift(k, axis, -1)) || detail(&shift(k, axis, 1)))
}
fn slot(i: usize, fine: bool) -> usize {
    if fine {
        i
    } else {
        ((i & 6) >> 1) | ((i & 48) >> 2) | ((i & 384) >> 3)
    }
}
impl Grid {
    // Combine surrounding usable votes after topology cleanup. Odd nodes of
    // coarse tiles carry interpolated geometry, never extra observations.
    fn support(&self, p: &V) -> u8 {
        let k = (p / self.pitch).map(|x| x.floor() as i32);
        let mut confidence = 0.;
        let mut count = 0;
        for corner in 0..8 {
            let key = std::array::from_fn(|j| k[j] + ((corner >> j) & 1));
            let (block, i) = address(key);
            let Some(&id) = self.idx.get(&block) else {
                continue;
            };
            let fine = self.fine[id];
            let v = self.data[id][slot(i, fine)];
            if v.valid(self.vote_pitch).is_none() {
                continue;
            }
            let strength = (v.sum / 14.).min(1.).sqrt();
            let near = (v.near as f32 / v.hits as f32).sqrt();
            let stable = 1. / (1. + v.scatter / (self.vote_pitch * self.vote_pitch));
            confidence += strength * near * stable * if fine { 1. } else { 0.90 };
            count += 1;
        }
        (255. * confidence / count.max(1) as f32).round() as u8
    }

    fn measured(&self, k: Key) -> Option<f32> {
        let (block, i) = address(k);
        let id = *self.idx.get(&block)?;
        self.data[id][slot(i, self.fine[id])].valid(self.vote_pitch)
    }
    fn get(&self, k: Key) -> Option<f32> {
        let (block, i) = address(k);
        let id = *self.idx.get(&block)?;
        if self.fine[id] || i & 73 == 0 {
            return self.data[id][slot(i, self.fine[id])].valid(self.vote_pitch);
        }
        // Even lattice nodes span neighboring tiles. Require all interpolation endpoints.
        let mut total = 0.;
        let mut n = 0;
        let bits = (k[0] & 1) | ((k[1] & 1) << 1) | ((k[2] & 1) << 2);
        for j in 0..8 {
            if j & bits != j {
                continue;
            }
            let corner = std::array::from_fn(|a| (k[a] & !1) + (((j >> a) & 1) * 2));
            total += self.measured(corner)?;
            n += 1;
        }
        Some(total / n as f32)
    }
    fn integrate(&mut self, active: &[Key], f: &Frame) {
        // Partition by block so workers never share a voxel. Camera order stays
        // fixed regardless of scheduling. Small adapter crops can run inline.
        let mut jobs: Vec<_> = active
            .iter()
            .filter_map(|k| self.idx.get(k).map(|&id| (id, *k)))
            .collect();
        let vote_pitch = self.vote_pitch;
        if jobs.len() < 3000 {
            for (id, key) in jobs {
                Self::integrate_tile(key, &mut self.data[id], f, self.pitch, vote_pitch);
            }
            return;
        }
        jobs.sort_unstable_by_key(|v| v.0);
        let workers =
            std::thread::available_parallelism().map_or(6, |v| v.get().div_ceil(2).clamp(1, 12));
        let chunk = self.data.len().div_ceil(workers);
        let pitch = self.pitch;
        std::thread::scope(|scope| {
            for (i, blocks) in self.data.chunks_mut(chunk).enumerate() {
                let start = chunk * i;
                let a = jobs.partition_point(|v| v.0 < start);
                let b = jobs.partition_point(|v| v.0 < start + blocks.len());
                let batch = &jobs[a..b];
                if !batch.is_empty() {
                    scope.spawn(move || {
                        for &(id, k) in batch {
                            Self::integrate_tile(k, &mut blocks[id - start], f, pitch, vote_pitch);
                        }
                    });
                }
            }
        });
    }
    fn integrate_tile(tile: Key, block: &mut [Vote], f: &Frame, pitch: f32, vote_pitch: f32) {
        let scale = f.scale as f32;
        let origin = f.r * (vec(tile) * (8. * pitch)) + f.v;
        let step = if block.len() == 512 { 1 } else { 2 };

        let dx = f.r.column(0) * (pitch * step as f32);
        for k in (0..8).step_by(step) {
            for j in (0..8).step_by(step) {
                let mut xyz =
                    origin + (f.r.column(2) * k as f32 + f.r.column(1) * j as f32) * pitch;
                for i in (0..8).step_by(step) {
                    let z = xyz.z;
                    let a = 660. * scale / z;
                    let u = xyz.x * a + 384. * scale + 0.25 * scale;
                    let v = xyz.y * a + 316. * scale + 0.25 * scale;
                    let x = u.floor() as i32;
                    let y = v.floor() as i32;
                    xyz += dx;
                    if x < 0 || y < 0 || x >= f.w as i32 || y >= f.h as i32 || z < 100. {
                        continue;
                    }
                    let (x, y) = (x as usize, y as usize);
                    let at = x + f.w * y;
                    let nearest = f.depth[at];
                    if nearest == 0. {
                        continue;
                    }
                    let d = if f.confidence.is_empty() {
                        nearest
                    } else {
                        f.subpixel(u, v, at)
                    } - z;
                    if d.abs() > vote_pitch * 2.75 {
                        continue;
                    }
                    block[slot(i + 8 * j + 64 * k, step == 1)].observe(
                        d,
                        (280. / z).powi(2).clamp(0.4, 1.2) * f.light(x, y),
                        vote_pitch,
                        step == 2,
                    );
                }
            }
        }
    }
    fn extract(&self) -> Result<Mesh> {
        let blocks = self.idx.keys().copied().collect::<Vec<_>>();
        let edges = self.edges(&blocks)?;
        let mut v = Volume::import_fine(self.pitch);
        v.quality = true;
        Ok(v.triangulate(edges, |k| self.get(k))
            .without_collapsed_faces())
    }
    fn edges(&self, blocks: &[Key]) -> Result<Vec<(Key, usize, bool)>> {
        let workers = std::thread::available_parallelism().map_or(4, |n| n.get().clamp(1, 12));
        let count = std::sync::atomic::AtomicUsize::new(0);
        // Budget edges independently from votes. Keep more for small or mainly coarse grids.
        let votes = self
            .data
            .iter()
            .map(|v| v.len() * size_of::<Vote>())
            .sum::<usize>();
        let budget = ((2400usize << 20).saturating_sub(votes) / 160).min(10_000_000);
        let mut edges = std::thread::scope(|scope| -> Result<Vec<_>> {
            let jobs = blocks
                .chunks(blocks.len().div_ceil(workers).max(1))
                .map(|part| {
                    let count = &count;
                    scope.spawn(move || {
                        let mut result = vec![];
                        for &block in part {
                            let before = result.len();
                            for i in 0..512 {
                                let k =
                                    std::array::from_fn(|j| 8 * block[j] + ((i >> (3 * j)) & 7));
                                let Some(d) = self.get(k) else { continue };
                                if d.abs() > self.pitch * 1.9 {
                                    continue;
                                }
                                for axis in 0..3 {
                                    if let Some(e) = self.get(shift(k, axis, 1))
                                        && (e < 0.) != (d < 0.)
                                        && (d - e).abs() < self.pitch * 2.8
                                    {
                                        result.push((k, axis, d < 0.));
                                    }
                                }
                            }
                            let n = result.len() - before;
                            if count.fetch_add(n, std::sync::atomic::Ordering::Relaxed) + n > budget
                            {
                                return None;
                            }
                        }
                        Some(result)
                    })
                })
                .collect::<Vec<_>>();
            let mut edges = vec![];
            for job in jobs {
                edges.extend(
                    job.join()
                        .map_err(|_| "edge worker failed")?
                        .ok_or("detail edge memory budget exceeded, increase pitch")?,
                );
            }
            Ok(edges)
        })?;
        edges.sort_unstable();
        Ok(edges)
    }
}
struct Frame {
    r: Matrix3<f32>,
    v: V,
    depth: Vec<f32>,
    luma: Vec<u8>,
    confidence: Vec<u8>,
    scale: usize,
    w: usize,
    h: usize,
}
fn word(reader: &mut impl Read) -> Result<u32> {
    let mut b = [0; 4];
    reader.read_exact(&mut b)?;
    Ok(u32::from_le_bytes(b))
}
impl Frame {
    // Use actual local return, including the delay between command and shutter.
    // Brightness modulates the weight only, never the measured range or sign.
    fn light(&self, x: usize, y: usize) -> f32 {
        if !self.confidence.is_empty() {
            return self.confidence[x + y * self.w] as f32 / 255.;
        }
        if self.luma.is_empty() {
            return 1.;
        }
        let v = self.luma[x / self.scale + 768 * (y / self.scale)] as f32;
        0.72 + 0.28 * (v / 12.).min((255. - v) / 25.).clamp(0., 1.)
    }
    fn relief(&self, k: usize, stride: usize, pitch: f32) -> bool {
        let z = self.depth[k];
        [stride, stride * self.w].into_iter().any(|d| {
            let (a, b) = (self.depth[k - d], self.depth[k + d]);
            // Second difference rejects sloping planes. At a step require
            // agreement with at least one neighbor to avoid isolated spikes.
            a > 0.
                && b > 0.
                && (a + b - 2. * z).abs() > pitch * 0.90
                && (z - a).abs().min((z - b).abs()) < pitch * 1.35
        })
    }
    fn read(reader: &mut impl Read, scale: usize, lit: bool) -> Result<Self> {
        let mut a = [0.; 12];
        for v in &mut a {
            *v = f32::from_bits(word(reader)?);
        }
        let r = Matrix3::from_row_slice(&[a[0], a[1], a[2], a[4], a[5], a[6], a[8], a[9], a[10]]);
        let v = V::new(a[3], a[7], a[11]);
        if !a.iter().all(|x| x.is_finite())
            || v.norm() > 5000.
            || (r.transpose() * r - Matrix3::identity()).norm() > 1e-4
            || r.determinant() < 0.999
        {
            return Err("invalid camera transform".into());
        }
        let w = 768 * scale;
        let h = 632 * scale;
        let mut depth = vec![0f32; w * h];
        reader.read_exact(bytemuck::cast_slice_mut(&mut depth))?;
        #[cfg(target_endian = "big")]
        depth
            .iter_mut()
            .for_each(|z| *z = f32::from_bits(z.to_bits().swap_bytes()));
        if depth
            .iter()
            .any(|z| *z != 0. && !(100.0..=600.0).contains(z))
        {
            return Err("invalid depth".into());
        }
        let mut luma = vec![0; if lit { 768 * 632 } else { 0 }];
        reader.read_exact(&mut luma)?;
        Ok(Self {
            r,
            v,
            depth,
            luma,
            confidence: vec![],
            scale,
            w,
            h,
        })
    }
    fn tiles(&self, pitch: f32, vote_pitch: f32) -> HashMap<Key, bool> {
        let mut touched = HashMap::new();
        let scale = self.scale as f32;
        let stride = 2 * self.scale;
        for y in (stride..self.h - stride).step_by(stride) {
            for x in (stride..self.w - stride).step_by(stride) {
                let k = x + y * self.w;
                let z = self.depth[k];
                if z == 0. {
                    continue;
                }
                let u = (x as f32 + 0.25 * (2. - scale)) / scale - 384.;
                let v = (y as f32 + 0.25 * (2. - scale)) / scale - 316.;
                let p = self.r.transpose() * (V::new(u * z / 660., v * z / 660., z) - self.v);
                let ray = self.r.transpose() * V::new(u / 660., v / 660., 1.);
                let edge = self.relief(k, stride, pitch);
                // Include the signed band on both sides of a tile boundary.
                for delta in [0., -2.25, 2.25] {
                    let tile =
                        ((p + ray * (delta * vote_pitch)) / (pitch * 8.)).map(|x| x.floor() as i32);
                    *touched.entry(tile.into()).or_insert(false) |= edge;
                }
            }
        }
        touched
    }
}
/// Select observed blocks before allocating accumulators. Process every tile once per view.
pub fn reconstruct(reader: &mut (impl Read + Seek), pitch: f32) -> Result<Mesh> {
    reconstruct_checked(reader, pitch, || Ok(()))
}
pub fn reconstruct_checked(
    reader: &mut (impl Read + Seek),
    pitch: f32,
    check: impl FnMut() -> Result<()>,
) -> Result<Mesh> {
    reconstruct_supported(reader, pitch, check).map(|q| q.0)
}
pub fn reconstruct_supported(
    reader: &mut (impl Read + Seek),
    pitch: f32,
    check: impl FnMut() -> Result<()>,
) -> Result<(Mesh, Vec<u8>)> {
    reconstruct_mode(reader, pitch, check, None)
}
fn reconstruct_mode(
    reader: &mut (impl Read + Seek),
    pitch: f32,
    mut check: impl FnMut() -> Result<()>,
    slabs: Option<slabs::Limits>,
) -> Result<(Mesh, Vec<u8>)> {
    check()?;
    let mut magic = [0; 8];
    reader.read_exact(&mut magic)?;
    let n = word(reader)?;
    let scale = word(reader)? as usize;
    let lit = &magic == b"DLVOL041";
    if (!lit && &magic != b"DLVOL040")
        || !matches!(scale, 1 | 2)
        || !(6..=600).contains(&n)
        || !(0.18..=1.0).contains(&pitch)
    {
        return Err("bad detail volume header or pitch".into());
    }
    let start = std::time::Instant::now();
    let mut census = HashMap::<Key, (u16, u16)>::new();
    let mut schedule = vec![];
    let mut entries = 0usize;
    let vote_pitch = slabs.as_ref().map_or(pitch, |s| s.vote_pitch);
    let mut frames = Vec::new();
    if let Some(plan) = slabs.as_ref().and_then(|s| s.refine) {
        let frame_bytes = 768 * 632 * (scale as u64).pow(2) * 5;
        if frame_bytes * n as u64 + (8 << 30) > plan.available {
            return Err("Not enough memory for joint surface verification".into());
        }
        for _ in 0..n {
            check()?;
            frames.push(Frame::read(reader, scale, lit)?);
        }
        refine::prepare(&mut frames, &mut check)?;
    }
    // A small batch overlaps tile lookup for adjacent views. Consume the
    // resulting schedules in camera order. Do not retain decoded depth maps.
    for first in (0..n).step_by(6) {
        check()?;
        std::thread::scope(|scope| -> Result<()> {
            let mut batch = vec![];
            for i in first..(first + 6).min(n) {
                if let Some(f) = frames.get(i as usize) {
                    batch.push(scope.spawn(move || f.tiles(pitch, vote_pitch)));
                } else {
                    let f = Frame::read(reader, scale, lit)?;
                    batch.push(scope.spawn(move || f.tiles(pitch, vote_pitch)));
                }
            }
            for task in batch {
                let tiles = task.join().map_err(|_| "tile census failed")?;
                entries += tiles.len();
                let (max_keys, max_entries) = if slabs.is_some() {
                    (5_000_000, 80_000_000)
                } else {
                    (1_250_000, 24_000_000)
                };
                if census.len() + tiles.len() > max_keys || entries > max_entries {
                    return Err("excessive sparse volume footprint".into());
                }
                for (&k, &fine) in &tiles {
                    let c = census.entry(k).or_default();
                    c.0 += 1;
                    c.1 += u16::from(fine);
                }
                schedule.push(tiles.into_keys().collect::<Vec<_>>());
            }
            Ok(())
        })?;
    }
    if reader.read(&mut [0; 1])? != 0 {
        return Err("trailing depth data".into());
    }
    if let Some(mut limits) = slabs {
        // Account for cached depth/confidence before committing the global output.
        for frame in &frames {
            limits.output_bytes = limits
                .output_bytes
                .saturating_sub(frame.depth.capacity() * 4 + frame.confidence.capacity());
        }
        limits.frames = frames;
        return slabs::run(reader, pitch, (scale, lit), census, schedule, limits, check);
    }
    let mut grid = Grid {
        idx: HashMap::new(),
        data: vec![],
        fine: vec![],
        pitch,
        vote_pitch,
    };
    // Preserve a one-block margin on either side of recurring relief.
    // Flat interiors remain on the coarser sub-lattice.
    for (&k, &(seen, _)) in &census {
        if seen < 4 {
            continue;
        }
        if grid.idx.len() >= 210_000 {
            return Err("detail tile budget exceeded, increase pitch".into());
        }
        grid.idx.insert(k, grid.fine.len());
        let fine = is_fine(&census, k);
        grid.fine.push(fine);
        grid.data
            .push(vec![Vote::default(); if fine { 512 } else { 64 }]);
    }
    let _ = writeln!(
        std::io::stdout().lock(),
        "{} tiles, {} fine, {n} views",
        grid.fine.len(),
        grid.fine.iter().filter(|&&b| b).count()
    );
    reader.seek(SeekFrom::Start(16))?;
    let _ = writeln!(
        std::io::stdout().lock(),
        "tile selection {:?}",
        start.elapsed()
    );
    let gpu = if !lit && std::env::var("DEPTHLAB_GPU_FUSION").as_deref() == Ok("1") {
        Some(fusion::Integrator::new(&grid)?)
    } else {
        None
    };
    for keys in schedule {
        check()?;
        let f = Frame::read(reader, scale, lit)?;
        if let Some(gpu) = &gpu {
            gpu.add(&grid, &keys, &f);
        } else {
            grid.integrate(&keys, &f);
        }
    }
    if let Some(gpu) = gpu {
        gpu.finish(&mut grid)?;
    }
    let _ = writeln!(
        std::io::stdout().lock(),
        "votes ready {:?}",
        start.elapsed()
    );
    check()?;
    let mesh = grid.extract()?;
    let _ = writeln!(std::io::stdout().lock(), "extracted {:?}", start.elapsed());
    let mesh = mesh.components(Some(96));
    if mesh.faces.is_empty() {
        return Err("no supported surface".into());
    }
    let mut support = Vec::with_capacity(mesh.vertices.len());
    for chunk in mesh.vertices.chunks(16384) {
        check()?;
        support.extend(chunk.iter().map(|p| grid.support(p)));
    }
    Ok((mesh, support))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Cursor;
    #[test]
    fn coarse_samples_cross_into_fine_without_duplicate_nodes() {
        let mut g = Grid {
            pitch: 0.5,
            vote_pitch: 0.5,
            idx: HashMap::from([([-1, 0, 0], 0), ([0, 0, 0], 1)]),
            fine: vec![false, true],
            data: vec![vec![Vote::default(); 64], vec![Vote::default(); 512]],
        };
        let ids: std::collections::HashSet<_> = (0..512)
            .filter(|i| i & 73 == 0)
            .map(|i| slot(i, false))
            .collect();
        assert_eq!(ids.len(), 64);
        for x in -8..8 {
            let (b, i) = address([x, 2, 2]);
            let id = g.idx[&b];
            if !g.fine[id] && i & 73 != 0 {
                continue;
            }
            for _ in 0..4 {
                g.data[id][slot(i, g.fine[id])].observe(
                    x as f32 * 0.0625,
                    1.,
                    g.pitch,
                    !g.fine[id],
                );
            }
        }
        for x in -8..8 {
            assert_eq!(g.get([x, 2, 2]), Some(x as f32 * 0.0625));
        }
        g.idx.remove(&[0, 0, 0]);
        assert_eq!(g.get([-1, 2, 2]), None);
    }
    fn data(n: u32) -> Vec<u8> {
        let mut d = b"DLVOL040".to_vec();
        d.extend(n.to_le_bytes());
        d.extend(1u32.to_le_bytes());
        for k in 0..n {
            let sign = if k < n / 2 { 1.0f32 } else { -1. };
            for v in [sign, 0., 0., 0., 0., 1., 0., 0., 0., 0., sign, 300.] {
                d.extend(v.to_le_bytes());
            }
            let mut row = vec![0u8; 768 * 632 * 4];
            for j in 292..340 {
                for i in 349..419 {
                    // A shallow relief on only one side of a slab, plus a detached speck.
                    let z = if sign > 0. && i < 384 {
                        296.65f32
                    } else {
                        297.65
                    };
                    let at = (j * 768 + i) * 4;
                    row[at..at + 4].copy_from_slice(&z.to_le_bytes());
                }
            }
            row[..4].copy_from_slice(&223f32.to_le_bytes());
            d.extend(row);
        }
        d
    }
    #[test]
    fn slab_cuts_preserve_topology_geometry_and_confidence() {
        let raw = data(10);
        let mut archive = b"DLVOL041".to_vec();
        archive.extend(&raw[8..16]);
        let luma = (0..768 * 632).map(|i| (i % 256) as u8).collect::<Vec<_>>();
        for frame in raw[16..].chunks_exact(48 + 4 * 768 * 632) {
            archive.extend(frame);
            archive.extend(&luma);
        }
        // One X column per job cuts through both surfaces, a step and X=0.
        for (pitch, bytes) in [(0.35, &raw), (0.20, &archive)] {
            let (whole, expected) =
                reconstruct_supported(&mut Cursor::new(bytes), pitch, || Ok(())).unwrap();
            let limits = slabs::Limits {
                vote_pitch: pitch,
                refine: None,
                frames: vec![],
                tiles: 1,
                output_bytes: 64 << 20,
            };
            let (joined, actual) =
                reconstruct_mode(&mut Cursor::new(bytes), pitch, || Ok(()), Some(limits)).unwrap();
            assert!(whole.faces.len() > 300);
            assert_eq!(whole.vertices.len(), joined.vertices.len());
            assert!(whole.vertices == joined.vertices);
            assert!(whole.faces == joined.faces);
            assert!(expected == actual);
        }
    }

    #[test]
    fn slab_output_budget_and_cancellation_are_enforced() {
        let raw = data(10);
        let limits = slabs::Limits {
            vote_pitch: 0.2,
            refine: None,
            frames: vec![],
            tiles: 4,
            output_bytes: 1,
        };
        let failure = reconstruct_mode(&mut Cursor::new(&raw), 0.2, || Ok(()), Some(limits));
        assert!(
            failure
                .err()
                .unwrap()
                .to_string()
                .contains("output exceeds")
        );
        for scale in [0.19, 0.51, f32::NAN] {
            assert!(
                reconstruct_tiled(&mut Cursor::new(&raw), 0.2, scale, 16 << 30, || Ok(())).is_err()
            );
        }
        assert!(reconstruct_tiled(&mut Cursor::new(&raw), 0.2, 0.48, 1 << 30, || Ok(())).is_err());
        let mut checks = 0;
        let stopped = reconstruct_tiled(&mut Cursor::new(&raw), 0.2, 0.2, 16 << 30, || {
            checks += 1;
            if checks > 15 {
                return Err("interrupted".into());
            }
            Ok(())
        });
        assert_eq!(stopped.err().unwrap().to_string(), "interrupted");
    }

    #[test]
    fn refined_resource_and_stop_guards_precede_large_allocations() {
        let mut plan = Refinement {
            available: 9 << 30,
            adaptive: true,
            gpu: false,
        };
        let raw = data(10);
        let fail = |p| {
            reconstruct_refined(&mut Cursor::new(&raw), 0.20, p, || Ok(()))
                .err()
                .unwrap()
                .to_string()
        };
        assert!(fail(plan).contains("10 GiB"));
        plan.available = 12 << 30;
        let mut header = b"DLVOL041".to_vec();
        header.extend(600u32.to_le_bytes());
        header.extend(2u32.to_le_bytes());
        let err = reconstruct_refined(&mut Cursor::new(&header), 0.20, plan, || Ok(()))
            .err()
            .unwrap()
            .to_string();
        assert!(err.contains("enough memory"));
        let mut checks = 0;
        let err = reconstruct_refined(&mut Cursor::new(&raw), 0.20, plan, || {
            checks += 1;
            if checks == 13 {
                Err("operator stop".into())
            } else {
                Ok(())
            }
        })
        .err()
        .unwrap()
        .to_string();
        assert_eq!(err, "operator stop");
    }

    #[test]
    fn tilted_plane_spike_and_step_get_distinct_treatment() {
        let raw = data(10);
        let mut f = Frame::read(&mut &raw[16..], 1, false).unwrap();
        let k = 315 * 768 + 375;
        f.depth.fill(300.);
        f.depth[k - 2] = 299.;
        f.depth[k + 2] = 301.;
        assert!(!f.relief(k, 2, 0.4));
        f.depth[k - 2] = 301.;
        assert!(!f.relief(k, 2, 0.4));
        f.depth[k - 2] = 300.;
        assert!(f.relief(k, 2, 0.4));
    }
    #[test]
    fn mixed_returns_favor_clean_depth_without_creating_depth() {
        let raw = data(10);
        let mut f = Frame::read(&mut &raw[16..], 1, false).unwrap();
        f.luma = vec![60; 768 * 632];
        f.luma[1] = 0;
        f.luma[2] = 255;
        let mut weighted = Vote::default();
        let mut equal = Vote::default();
        for (x, d) in [(0, 0.), (1, 0.22), (2, 0.22)] {
            weighted.observe(d, f.light(x, 0), 0.4, false);
            equal.observe(d, 1., 0.4, false);
        }
        assert!(weighted.valid(0.4).unwrap() < equal.valid(0.4).unwrap());
        let mut archive = b"DLVOL041".to_vec();
        archive.extend(&raw[8..16]);
        for frame in raw[16..].chunks_exact(48 + 4 * 768 * 632) {
            archive.extend(frame);
            archive.extend(&f.luma);
        }
        let (m, s) = reconstruct_supported(&mut Cursor::new(&archive), 0.35, || Ok(())).unwrap();
        assert_eq!(m.vertices.len(), s.len());
        assert!(s.iter().any(|&v| v > 30));
        archive.pop();
        assert!(reconstruct(&mut Cursor::new(&archive), 0.35).is_err());
    }
    #[test]
    fn known_steps_with_noise_partial_dropout_and_mixed_returns() {
        let mut raw = b"DLVOL041".to_vec();
        raw.extend(12u32.to_le_bytes());
        raw.extend(1u32.to_le_bytes());
        let mut seed = 17u32;
        for i in 0..12 {
            // Three levels at unknown grid phases. Alternate motion and local
            // clipping. Deliberately bias only the poorly exposed observations.
            let t = (i as f32 - 5.5) * 0.29;
            for a in [1., 0., 0., t, 0., 1., 0., 0., 0., 0., 1., 270.17] {
                raw.extend(a.to_le_bytes());
            }
            let mut depth = vec![0f32; 768 * 632];
            let mut light = vec![80u8; 768 * 632];
            for y in 270..362 {
                for x in 315..453 {
                    let k = x + y * 768;
                    seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                    if seed % 19 == 1 {
                        continue;
                    }
                    let u = (x as f32 - 383.75) * 270.17 / 660. - t;
                    let step = if u < -8. {
                        0.
                    } else if u > 8. {
                        2.
                    } else {
                        0.50
                    };
                    let bias = if i % 4 == 0 && step > 0. {
                        light[k] = if i % 8 == 0 { 0 } else { 255 };
                        0.10
                    } else {
                        0.
                    };
                    let z = 270.17 - step + bias + 0.08 * ((seed >> 16) as f32 / 65536. - 0.5);
                    depth[k] = f32::from_bits(z.to_bits().to_le());
                }
            }
            raw.extend(bytemuck::cast_slice::<_, u8>(&depth));
            raw.extend(&light);
        }
        for (pitch, scale, adaptive) in [
            (0.20, 0.48, Some(false)),
            (0.20, 0.48, Some(true)),
            (0.20, 0.20, None),
            (0.20, 0.48, None),
            (0.38, 0.38, None),
            (0.48, 0.48, None),
        ] {
            let (m, support) = if let Some(adaptive) = adaptive {
                reconstruct_refined(
                    &mut Cursor::new(&raw),
                    pitch,
                    Refinement {
                        available: 16 << 30,
                        gpu: false,
                        adaptive,
                    },
                    || Ok(()),
                )
            } else {
                reconstruct_tiled(&mut Cursor::new(&raw), pitch, scale, 16 << 30, || Ok(()))
            }
            .unwrap();
            assert_eq!(support.len(), m.vertices.len());
            let levels = [-16., 0., 16.].map(|x| {
                let mut z: Vec<_> = m
                    .vertices
                    .iter()
                    .filter(|v| (v.x - x).abs() < 4. && v.y.abs() < 10.)
                    .map(|v| v.z)
                    .collect();
                eprintln!("band {x} samples {}", z.len());
                assert!(z.len() > 200);
                z.sort_by(f32::total_cmp);
                z[z.len() / 2]
            });
            let heights = [levels[0] - levels[1], levels[0] - levels[2]];
            eprintln!(
                "grid {pitch} depth scale {scale} adaptive {adaptive:?}, synthetic step estimates {heights:?}"
            );
            assert!((heights[0] - 0.50).abs() < 0.05 && (heights[1] - 2.).abs() < 0.05);
        }
    }
    #[test]
    fn opposing_observations_retain_two_distinct_surfaces_and_step() {
        let mesh = reconstruct(&mut Cursor::new(data(10)), 0.35).unwrap();
        assert!(mesh.faces.len() > 250);
        for z in [-3.35, -2.35, 2.35] {
            assert!(
                mesh.vertices
                    .iter()
                    .filter(|p| (p.z - z).abs() < 0.08)
                    .count()
                    > 100
            );
        }
        assert!(
            mesh.vertices
                .iter()
                .all(|p| p.z.abs() > 1.9 && p.z.abs() < 3.6)
        );
        assert!(mesh.faces.iter().all(|t| {
            t.iter()
                .all(|&i| mesh.vertices[i].z.signum() == mesh.vertices[t[0]].z.signum())
        }));
    }
    #[test]
    fn failure_on_bad_input_or_insufficient_evidence() {
        let mut d = data(6);
        assert!(reconstruct(&mut Cursor::new(&d), 0.4).is_err());
        assert!(reconstruct(&mut Cursor::new(&d), 0.).is_err());
        assert!(reconstruct(&mut Cursor::new(&d[..256]), 0.4).is_err());
        d[16..20].copy_from_slice(&(-1f32).to_le_bytes());
        assert!(reconstruct(&mut Cursor::new(&d), 0.4).is_err());
        d[16..20].copy_from_slice(&1f32.to_le_bytes());
        d[64..68].copy_from_slice(&f32::NAN.to_le_bytes());
        assert!(reconstruct(&mut Cursor::new(&d), 0.4).is_err());
    }
    #[test]
    fn low_confidence_or_competing_depths_are_unknown() {
        let mut v = Vote::default();
        v.observe(0., 1., 0.5, false);
        v.observe(0., 1., 0.5, false);
        assert!(v.valid(0.5).is_none());
        let mut mixed = Vote::default();
        for i in 0..10 {
            mixed.observe(if i % 2 == 0 { 0.91 } else { -0.91 }, 1., 0.5, false);
        }
        assert!(mixed.valid(0.5).is_none());
    }
}
