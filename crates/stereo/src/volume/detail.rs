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
    fn observe(&mut self, d: f32, w: f32, pitch: f32) {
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
        if d.abs() < pitch * 1.85 {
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
}
fn slot(i: usize, fine: bool) -> usize {
    if fine {
        i
    } else {
        ((i & 6) >> 1) | ((i & 48) >> 2) | ((i & 384) >> 3)
    }
}
impl Grid {
    fn measured(&self, k: Key) -> Option<f32> {
        let (block, i) = address(k);
        let id = *self.idx.get(&block)?;
        self.data[id][slot(i, self.fine[id])].valid(self.pitch)
    }
    fn get(&self, k: Key) -> Option<f32> {
        let (block, i) = address(k);
        let id = *self.idx.get(&block)?;
        if self.fine[id] || i & 73 == 0 {
            return self.data[id][slot(i, self.fine[id])].valid(self.pitch);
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
        if jobs.len() < 3000 {
            for (id, key) in jobs {
                Self::integrate_tile(key, &mut self.data[id], f, self.pitch);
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
                            Self::integrate_tile(k, &mut blocks[id - start], f, pitch);
                        }
                    });
                }
            }
        });
    }
    fn integrate_tile(tile: Key, block: &mut [Vote], f: &Frame, pitch: f32) {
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
                    let x = (xyz.x * a + 384. * scale + 0.25 * scale).floor() as i32;
                    let y = (xyz.y * a + 316. * scale + 0.25 * scale).floor() as i32;
                    xyz += dx;
                    if x < 0 || y < 0 || x >= f.w as i32 || y >= f.h as i32 || z < 100. {
                        continue;
                    }
                    let d = f.depth[x as usize + f.w * y as usize] - z;
                    if d.abs() > pitch * 2.75 {
                        continue;
                    }
                    block[slot(i + 8 * j + 64 * k, step == 1)].observe(
                        d,
                        (280. / z).powi(2).clamp(0.4, 1.2),
                        pitch,
                    );
                }
            }
        }
    }
    fn extract(&self) -> Result<Mesh> {
        let blocks = self.idx.keys().copied().collect::<Vec<_>>();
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
        let mut v = Volume::import_fine(self.pitch);
        v.quality = true;
        Ok(v.triangulate(edges, |k| self.get(k))
            .without_collapsed_faces())
    }
}
struct Frame {
    r: Matrix3<f32>,
    v: V,
    depth: Vec<f32>,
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
    fn read(reader: &mut impl Read, scale: usize) -> Result<Self> {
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
        Ok(Self {
            r,
            v,
            depth,
            scale,
            w,
            h,
        })
    }
    fn tiles(&self, pitch: f32) -> HashMap<Key, bool> {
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
                let edge = [self.depth[k + stride], self.depth[k + stride * self.w]]
                    .iter()
                    .any(|&d| d > 0. && (z - d).abs() > pitch * 1.2);
                // Include the signed band on both sides of a tile boundary.
                for delta in [0., -1.7, 1.7] {
                    let tile =
                        ((p + ray * (delta * pitch)) / (pitch * 8.)).map(|x| x.floor() as i32);
                    *touched.entry(tile.into()).or_insert(false) |= edge || z < 260.;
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
    mut check: impl FnMut() -> Result<()>,
) -> Result<Mesh> {
    check()?;
    let mut magic = [0; 8];
    reader.read_exact(&mut magic)?;
    let n = word(reader)?;
    let scale = word(reader)? as usize;
    if &magic != b"DLVOL040"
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
    // A small batch overlaps tile lookup for adjacent views. Consume the
    // resulting schedules in camera order. Do not retain decoded depth maps.
    for first in (0..n).step_by(6) {
        check()?;
        std::thread::scope(|scope| -> Result<()> {
            let mut batch = vec![];
            for _ in first..(first + 6).min(n) {
                let f = Frame::read(reader, scale)?;
                batch.push(scope.spawn(move || f.tiles(pitch)));
            }
            for task in batch {
                let tiles = task.join().map_err(|_| "tile census failed")?;
                entries += tiles.len();
                if census.len() + tiles.len() > 1_250_000 || entries > 24_000_000 {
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
    let mut grid = Grid {
        idx: HashMap::new(),
        data: vec![],
        fine: vec![],
        pitch,
    };
    for (k, (seen, sharp)) in census {
        if seen < 4 {
            continue;
        }
        if grid.idx.len() >= 210_000 {
            return Err("detail tile budget exceeded, increase pitch".into());
        }
        grid.idx.insert(k, grid.fine.len());
        grid.fine.push(sharp >= 3 && sharp * 2 >= seen);
        grid.data.push(vec![
            Vote::default();
            if sharp >= 3 && sharp * 2 >= seen {
                512
            } else {
                64
            }
        ]);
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
    let gpu = if std::env::var("DEPTHLAB_GPU_FUSION").as_deref() == Ok("1") {
        Some(fusion::Integrator::new(&grid)?)
    } else {
        None
    };
    for keys in schedule {
        check()?;
        let f = Frame::read(reader, scale)?;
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
    Ok(mesh)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Cursor;
    #[test]
    fn coarse_samples_cross_into_fine_without_duplicate_nodes() {
        let mut g = Grid {
            pitch: 0.5,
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
                g.data[id][slot(i, g.fine[id])].observe(x as f32 * 0.0625, 1., g.pitch);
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
        v.observe(0., 1., 0.5);
        v.observe(0., 1., 0.5);
        assert!(v.valid(0.5).is_none());
        let mut mixed = Vote::default();
        for i in 0..10 {
            mixed.observe(if i % 2 == 0 { 0.91 } else { -0.91 }, 1., 0.5);
        }
        assert!(mixed.valid(0.5).is_none());
    }
}
