//! Reusable DX12 preview buffers. Only the processing worker waits on the GPU.
use super::{H, Model, Point, Result, W};
use wgpu::*;
#[derive(Default)]
pub(super) struct Scratch(pub Vec<f32>, pub Vec<f32>);
#[derive(Default)]
pub struct Rectifier([Scratch; 2]);
impl Rectifier {
    pub fn prepare(&mut self, model: &Model, l: &[u8], r: &[u8]) -> Result<Rectified> {
        let (a, b) = model.rectified_reuse(l, r, &mut self.0)?;
        Ok(Rectified(a, b))
    }
}
#[derive(Clone)]
pub struct Rectified(pub(crate) Vec<f32>, pub(crate) Vec<f32>);
impl Rectified {
    /// Require stable, high-contrast image structure in both cameras. Flat or
    /// noisy tiles cannot certify stillness even if the solver reports zero motion.
    pub fn stationary_with(&self, other: &Self) -> bool {
        [(&self.0, &other.0), (&self.1, &other.1)]
            .into_iter()
            .all(|(a, b)| {
                // Compare temporal change with the cost of a two-pixel
                // shift. Use the strongest textured tiles, ignoring read noise.
                let mut tiles = Vec::new();
                for y in (8..H - 32).step_by(32) {
                    for x in (8..W - 32).step_by(32) {
                        let (mut energy, mut diff) = (0., 0.);
                        for row in (y..y + 32).step_by(2) {
                            for k in (row * W + x..row * W + x + 32).step_by(2) {
                                // Average each 2 by 2 cell before comparing
                                // neighboring cells to suppress shot noise.
                                let cell = |p: &[f32], i: usize| {
                                    (p[i] + p[i + 1] + p[i + W] + p[i + W + 1]) * 0.25
                                };
                                let v = cell(a, k);
                                let w = cell(b, k);
                                let u = cell(a, k + 2);
                                let t = cell(a, k + 2 * W);
                                if v.min(w).min(u).min(t) < 0. {
                                    continue;
                                }
                                energy += (v - u).powi(2) + (v - t).powi(2);
                                diff += (v - w).powi(2);
                            }
                        }
                        if energy > 100. {
                            tiles.push((energy, diff));
                        }
                    }
                }
                tiles.sort_unstable_by(|a, b| b.0.total_cmp(&a.0));
                tiles.truncate(16);
                let stable = tiles
                    .iter()
                    .filter(|(energy, diff)| *diff < 0.15 * energy)
                    .count();
                tiles.len() >= 5 && stable * 4 >= tiles.len() * 3
            })
    }
    /// Only for a stationary camera and scene. Invalid rectification pixels stay masked.
    pub fn stationary_mean(frames: &[Self]) -> Result<Self> {
        let Some(first) = frames.first() else {
            return Err("No rectified pairs".into());
        };
        let mut mean = Self(first.0.clone(), first.1.clone());
        for (i, f) in frames.iter().enumerate().skip(1) {
            for (dst, src) in [(&mut mean.0, &f.0), (&mut mean.1, &f.1)] {
                for (a, &b) in dst.iter_mut().zip(src) {
                    if *a < 0. || b < 0. {
                        *a = -1.;
                    } else {
                        *a += (b - *a) / (i + 1) as f32;
                    }
                }
            }
        }
        Ok(mean)
    }
    /// Difference of stationary, identically exposed images for tests of
    /// projected structure independent of the ambient texture.
    pub fn illuminated_difference(mut self, ambient: &Self) -> Self {
        for (dst, src) in [(&mut self.0, &ambient.0), (&mut self.1, &ambient.1)] {
            for (a, &b) in dst.iter_mut().zip(src) {
                *a = if *a < 0. || b < 0. {
                    -1.
                } else {
                    (*a - b).max(0.)
                };
            }
        }
        self
    }
    /// Process-local fingerprint of both planes for verified same-job reuse.
    pub fn sample_key(&self) -> u64 {
        use std::hash::{DefaultHasher, Hasher};
        let mut h = DefaultHasher::new();
        for s in [&self.0, &self.1] {
            h.write_usize(s.len());
            h.write(bytemuck::cast_slice(s));
        }
        h.finish()
    }
}
impl Model {
    pub fn prepare(&self, l: &[u8], r: &[u8]) -> Result<Rectified> {
        let (l, r) = self.rectified(l, r)?;
        Ok(Rectified(l, r))
    }
}
#[derive(Clone, Copy, PartialEq)]
enum Raster {
    Normal,
    Odd,
    Candidates,
}
pub struct Preview {
    raster: Raster,
    pub(crate) device: Device,
    pub(crate) queue: Queue,
    pipeline: ComputePipeline,
    bind: BindGroup,
    input: Buffer,
    output: Buffer,
    read: Buffer,
    pub name: String,
    /// Host elapsed time for upload through map completion, excluding CPU filtering.
    pub transfer_and_compute: std::time::Duration,
    passes: u32,
    room: bool,
    far: f32,
}
pub const ROOM_FAR: f32 = 3400.;
/// Experimental target range. Allow 5% positive error at the last station
/// instead of keeping only short estimates or snapping them to 20 m.
pub const EXTENDED_FAR: f32 = 20_000.;
pub const EXTENDED_LIMIT: f32 = EXTENDED_FAR * 1.05;
const BYTES: u64 = (W * H * 8) as u64;
impl Preview {
    pub fn new() -> Result<Self> {
        Self::with_slopes(true)
    }
    pub fn with_slopes(slopes: bool) -> Result<Self> {
        Self::create(if slopes { 2 } else { 1 })
    }
    pub fn detailed() -> Result<Self> {
        Self::create(5)
    }
    pub fn shadow() -> Result<Self> {
        Self::create(6)
    }
    fn create(passes: u32) -> Result<Self> {
        Self::configured(passes, 0., Raster::Normal)
    }
    /// Wide disparity search for low-contrast room surfaces. No optical changes.
    pub fn room() -> Result<Self> {
        Self::configured(1, ROOM_FAR, Raster::Normal)
    }
    /// Keep zero disparity as a competing hypothesis for distant scenes.
    pub fn extended_room() -> Result<Self> {
        Self::configured(1, EXTENDED_LIMIT, Raster::Normal)
    }
    /// Same range and consistency checks as Room, on complementary rows.
    pub fn room_interleaved() -> Result<Self> {
        Self::configured(1, ROOM_FAR, Raster::Odd)
    }
    /// Offline only. The 12 m ceiling is a diagnostic search bound.
    pub fn hallway() -> Result<Self> {
        Self::configured(1, 12000., Raster::Normal)
    }
    /// Apply the exact hallway checks on the complementary scanlines.
    pub fn hallway_interleaved() -> Result<Self> {
        Self::configured(1, 12000., Raster::Odd)
    }
    /// Offline diagnostic only. One forward estimate per solvable ray,
    /// including ambiguous correlations and disparity search endpoints.
    pub fn hallway_candidates() -> Result<Self> {
        Self::configured(1, 12000., Raster::Candidates)
    }
    fn configured(passes: u32, far: f32, raster: Raster) -> Result<Self> {
        let room = far > 0.;
        let instance = Instance::default();
        let adapter = pollster::block_on(instance.request_adapter(&RequestAdapterOptions {
            power_preference: PowerPreference::HighPerformance,
            ..Default::default()
        }))?;
        let name = adapter.get_info().name;
        let (device, queue) =
            pollster::block_on(adapter.request_device(&DeviceDescriptor::default()))?;
        let shader = device.create_shader_module(ShaderModuleDescriptor {
            label: None,
            source: ShaderSource::Wgsl(include_str!("preview.wgsl").into()),
        });
        let pipeline = device.create_compute_pipeline(&ComputePipelineDescriptor {
            label: None,
            layout: None,
            module: &shader,
            entry_point: Some("main"),
            compilation_options: PipelineCompilationOptions {
                constants: &[
                    ("room", f64::from(room)),
                    ("stress", f64::from(far > ROOM_FAR)),
                    ("extended", f64::from(far == EXTENDED_LIMIT)),
                    ("odd_rows", f64::from(raster == Raster::Odd)),
                    ("all_rays", f64::from(raster == Raster::Candidates)),
                ],
                ..Default::default()
            },
            cache: None,
        });
        let buf = |usage, size| {
            device.create_buffer(&BufferDescriptor {
                label: None,
                size,
                usage,
                mapped_at_creation: false,
            })
        };
        let input = buf(BufferUsages::STORAGE | BufferUsages::COPY_DST, BYTES);
        let size = BYTES * u64::from(passes);
        let output = buf(BufferUsages::STORAGE | BufferUsages::COPY_SRC, size);
        let read = buf(BufferUsages::COPY_DST | BufferUsages::MAP_READ, size);
        let bind = device.create_bind_group(&BindGroupDescriptor {
            label: None,
            layout: &pipeline.get_bind_group_layout(0),
            entries: &[
                BindGroupEntry {
                    binding: 0,
                    resource: input.as_entire_binding(),
                },
                BindGroupEntry {
                    binding: 1,
                    resource: output.as_entire_binding(),
                },
            ],
        });
        Ok(Self {
            raster,
            device,
            queue,
            pipeline,
            bind,
            input,
            output,
            read,
            name,
            passes,
            room,
            far,
            transfer_and_compute: Default::default(),
        })
    }
    pub fn compute(&mut self, m: &Model, left: &[u8], right: &[u8]) -> Result<Vec<Point>> {
        self.prepared(m, m.prepare(left, right)?)
    }
    pub fn prepared(&mut self, m: &Model, planes: Rectified) -> Result<Vec<Point>> {
        self.borrowed(m, &planes)
    }
    pub fn borrowed(&mut self, m: &Model, Rectified(l, r): &Rectified) -> Result<Vec<Point>> {
        let start = std::time::Instant::now();
        self.queue
            .write_buffer(&self.input, 0, bytemuck::cast_slice(l));
        self.queue
            .write_buffer(&self.input, BYTES / 2, bytemuck::cast_slice(r));
        let mut enc = self.device.create_command_encoder(&Default::default());
        {
            let mut p = enc.begin_compute_pass(&Default::default());
            p.set_pipeline(&self.pipeline);
            p.set_bind_group(0, &self.bind, &[]);
            p.dispatch_workgroups(W as u32 / 64, H as u32 / 2, self.passes * 2);
        }
        enc.copy_buffer_to_buffer(&self.output, 0, &self.read, 0, self.read.size());
        self.queue.submit([enc.finish()]);
        let (tx, rx) = std::sync::mpsc::channel();
        self.read.slice(..).map_async(MapMode::Read, move |v| {
            let _ = tx.send(v);
        });
        self.device.poll(PollType::wait_indefinitely())?;
        rx.recv()??;
        self.transfer_and_compute = start.elapsed();
        let data = self.read.slice(..).get_mapped_range()?;
        let v: &[[f32; 2]] = bytemuck::cast_slice(&data);
        if self.raster == Raster::Candidates {
            let points = v
                .iter()
                .enumerate()
                .filter(|(_, p)| p[0] > 0.)
                .map(|(i, &[d, c])| m.point(i, d, c, l[i]))
                .collect();
            drop(data);
            self.read.unmap();
            return Ok(points);
        }
        let (minimum, reverse, neighbor) = if self.room {
            (
                (super::F * m.baseline / f64::from(self.far)) as f32,
                0.65,
                0.7,
            )
        } else {
            (65., 1.2, 1.5)
        };
        let mut points = Vec::with_capacity(110000);
        let mut room_grid = self.room.then(|| vec![0f32; W * H / 2]);
        for i in 0..W * H / 2 {
            for (pass, field) in v.chunks_exact(W * H).enumerate() {
                let (a, b) = field.split_at(W * H / 2);
                let [d, c] = a[i];
                if d < minimum || (b[i - d.round() as usize][0] - d).abs() > reverse {
                    continue;
                }
                // Under 2:1 compression alternate pixels land between right
                // samples. Check neighbors on the same disparity phase.
                let stride = if pass == 2 { 2 } else { 1 };
                let count = [
                    i - stride,
                    i + stride,
                    i - W,
                    i + W,
                    i - W - stride,
                    i - W + stride,
                    i + W - stride,
                    i + W + stride,
                ]
                .iter()
                .filter(|&&j| {
                    let x = (j % W) as f32 - (i % W) as f32;
                    let delta = match pass {
                        1 => ((j / W) as f32 - (i / W) as f32) * 3.,
                        2 => -0.5 * x,
                        3 => x,
                        _ => 0.,
                    };
                    (a[j][0] - d + delta).abs() < neighbor
                })
                .count();
                if pass == 5 && (count < 7 || c < 0.90) {
                    continue;
                }
                if count >= 5 && (pass < 2 || (count >= 6 && c >= 0.86)) {
                    let j = i + i / W * W;
                    if let Some(grid) = &mut room_grid {
                        grid[i] = d;
                    } else {
                        points.push(m.point(j, d, c, l[j]));
                    }
                    break;
                }
            }
        }
        if let Some(grid) = room_grid {
            for i in room_regions(grid) {
                let j = i + i / W * W + usize::from(self.raster == Raster::Odd) * W;
                let [d, c] = v[i];
                points.push(m.point(j, d, c, l[j]));
            }
        }
        drop(data);
        self.read.unmap();
        Ok(points)
    }
}

// Low-contrast matching can produce isolated false clusters. Require a
// connected disparity region before any candidate reaches registration.
fn room_regions(mut grid: Vec<f32>) -> impl Iterator<Item = usize> {
    let mut valid = vec![false; grid.len()];
    let mut region = Vec::new();
    for i in 0..grid.len() {
        if grid[i] == 0. {
            continue;
        }
        region.clear();
        region.push((i, std::mem::take(&mut grid[i])));
        let mut head = 0;
        while head < region.len() {
            let (k, d) = region[head];
            head += 1;
            // The matcher always masks a border at least three samples wide.
            for n in [k - 1, k + 1, k - W, k + W] {
                if grid[n] > 0. && (grid[n] - d).abs() < 0.85 {
                    region.push((n, std::mem::take(&mut grid[n])));
                }
            }
        }
        // Overlapping 21 by 21 windows share measurements. Reject tiny isolated islands.
        if region.len() >= 96 {
            for &(k, _) in &region {
                valid[k] = true;
            }
        }
    }
    valid
        .into_iter()
        .enumerate()
        .filter_map(|(k, ok)| ok.then_some(k))
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn stationary_pair_needs_structure_and_both_eyes() {
        let plane = |offset: usize| {
            (0..W * H)
                .map(|k| if (k + offset) % 16 < 8 { 12. } else { 2. })
                .collect()
        };
        let a = Rectified(plane(0), plane(0));
        assert!(a.stationary_with(&a));
        assert!(!a.stationary_with(&Rectified(plane(0), plane(2))));
        let blank = Rectified(vec![1.; W * H], vec![1.; W * H]);
        assert!(!blank.stationary_with(&blank));
        assert!(Rectified::stationary_mean(&[]).is_err());
    }
    #[test]
    #[ignore = "explicit GPU long range sweep"]
    fn extended_room_sweep() {
        let m = Model::new(&depthlab_calibration::synthetic::reference()).unwrap();
        let fb = super::super::F * m.baseline;
        let mut gpu = Preview::extended_room().unwrap();
        // Sample the same continuous, non-periodic pattern in each eye.
        let plane = |shift: f64, seed: u32| {
            let mut a = vec![0.; W * H];
            for y in 160..400 {
                for x in 250..600 {
                    let u = x as f64 + shift;
                    let mut value = 0.;
                    for k in -3..=3 {
                        let i = u.floor() as i32 + k;
                        let t = (seed + (y * W) as u32 + i as u32).wrapping_mul(2654435761);
                        let v = ((t ^ (t >> 13)).wrapping_mul(2246822519) % 101) as f64;
                        value += v * (-0.5 * (u - i as f64).powi(2)).exp();
                    }
                    a[y * W + x] = 10. + value as f32 * 0.7;
                }
            }
            a
        };
        let mut run = |shift, seed| {
            let pts = gpu
                .prepared(&m, Rectified(plane(0., 0), plane(shift, seed)))
                .unwrap();
            let mut depth: Vec<_> = crate::tracking::rectified(&m, &pts)
                .into_iter()
                .map(|p| p.z)
                .collect();
            depth.sort_unstable_by(f32::total_cmp);
            assert!(
                depth
                    .iter()
                    .all(|z| (0. ..=EXTENDED_LIMIT + 0.01).contains(z))
            );
            let median = depth.get(depth.len() / 2).copied().unwrap_or_default();
            println!(
                "baseline {:.2} shift {shift:.3} matched {} median {median:.1} mm",
                m.baseline,
                depth.len()
            );
            (depth.len(), median)
        };
        for z in [6000., 12000., 18000., 19500., 20000.] {
            let (n, mid) = run(fb / z, 0);
            // A hard depth cutoff necessarily removes some boundary samples.
            assert!(n > 300 && (f64::from(mid) - z).abs() < z * 0.05);
        }
        for (shift, seed) in [(fb / 30000., 0), (0., 0), (fb / 14000., 90000)] {
            assert!(run(shift, seed).0 < 30);
        }
    }

    #[test]
    #[ignore = "explicit GPU room sweep"]
    fn room_sweep() {
        let m = Model::new(&depthlab_calibration::synthetic::reference()).unwrap();
        let mut gpu = Preview::room().unwrap();
        let plane = |d: usize, seed: u32| {
            let mut a = vec![2.; W * H];
            for y in 160..400 {
                for x in 250..600 {
                    let t = (seed + (y * W + x) as u32).wrapping_mul(2654435761);
                    a[y * W + x - d] +=
                        ((t ^ (t >> 13)).wrapping_mul(2246822519) % 5) as f32 * 0.22;
                }
            }
            a
        };
        for z in [500., 1000., 1400., 2000., 3000., 4200.] {
            let d = (super::super::F * m.baseline / z).round() as usize;
            let points = gpu
                .prepared(&m, Rectified(plane(0, 0), plane(d, 0)))
                .unwrap();
            let correct = crate::tracking::rectified(&m, &points)
                .iter()
                .filter(|v| (660. * m.baseline / f64::from(v.z) - d as f64).abs() < 0.5)
                .count();
            println!("room {z} mm shift {d}: {correct}/{}", points.len());
            if z > 3400. {
                assert!(points.len() < 20)
            } else {
                assert!(correct > 20000 && correct * 100 >= points.len() * 99)
            }
        }
        let false_matches = gpu
            .prepared(&m, Rectified(plane(0, 0), plane(21, 90000)))
            .unwrap()
            .len();
        println!("unrelated {false_matches}");
        assert_eq!(false_matches, 0);
        let mut stress = Preview::hallway().unwrap();
        let pts = stress
            .prepared(&m, Rectified(plane(0, 0), plane(10, 0)))
            .unwrap();
        assert!(pts.len() > 20000);
        let test = Rectified(plane(0, 0), plane(10, 0));
        let odd = Preview::hallway_interleaved()
            .unwrap()
            .borrowed(&m, &test)
            .unwrap();
        assert!(odd.len() > 20000);
        let mut raw = Preview::hallway_candidates().unwrap();
        let all = raw.borrowed(&m, &test).unwrap();
        let mut seen = vec![false; W * H];
        for p in &all {
            assert!(!std::mem::replace(&mut seen[m.ray_index(p).unwrap()], true));
        }
        for (parity, subset) in [&pts, &odd].into_iter().enumerate() {
            for p in subset {
                let j = m.ray_index(p).unwrap();
                assert!(seen[j] && (j / W) % 2 == parity);
            }
        }
        let junk = raw
            .prepared(&m, Rectified(plane(0, 0), plane(21, 90000)))
            .unwrap();
        println!(
            "Both rows checked {} of {} candidates. Unrelated candidates {}",
            pts.len() + odd.len(),
            all.len(),
            junk.len()
        );
        assert!(junk.len() > 20000);
        assert!(
            raw.prepared(&m, Rectified(vec![1.; W * H], vec![1.; W * H]))
                .unwrap()
                .is_empty()
        );
        assert!(
            stress
                .prepared(&m, Rectified(plane(0, 0), plane(21, 90000)))
                .unwrap()
                .is_empty()
        );
        assert!(
            gpu.prepared(&m, Rectified(vec![3.; W * H], vec![3.; W * H]))
                .unwrap()
                .is_empty()
        );
    }
    #[test]
    #[ignore = "explicit GPU near-range and overlap sweep"]
    fn near_field_overlap() {
        let model = Model::new(&depthlab_calibration::synthetic::reference()).unwrap();
        let mut gpu = Preview::detailed().unwrap();
        for shift in [160usize, 213, 266, 319, 355, 399, 426, 456, 490, 510] {
            let mut l = vec![0.; W * H];
            let mut r = l.clone();
            for y in 180..420 {
                for x in shift + 16..W - 16 {
                    let t = ((y * W + x) as u32).wrapping_mul(2654435761);
                    let val = 35. + ((t ^ (t >> 13)).wrapping_mul(2246822519) % 180) as f32;
                    l[y * W + x] = val;
                    r[y * W + x - shift] = val;
                }
            }
            let pts = gpu.prepared(&model, Rectified(l, r)).unwrap();
            let cloud = crate::tracking::rectified(&model, &pts);
            let good = cloud
                .iter()
                .filter(|p| (660. * model.baseline / f64::from(p.z) - shift as f64).abs() < 0.5)
                .count();
            println!("shift {shift} correct {good} of {}", cloud.len());
            if shift < 500 {
                assert!(good > 20000 && good * 100 >= cloud.len() * 99);
            } else {
                assert!(cloud.len() < 50);
            }
        }
    }
    #[test]
    #[ignore = "explicit GPU verification on the development host"]
    fn detailed_recovers_dim_stereo_without_filling_blanks() {
        let model = Model::new(&depthlab_calibration::synthetic::reference()).unwrap();
        let mut gpu = Preview::detailed().unwrap();
        let plane = |shift: usize| {
            let mut pixels = vec![20.; W * H];
            for y in 140..400 {
                for x in 320..620 {
                    let k = ((y * W + x) as u32).wrapping_mul(2654435761);
                    let v = (k ^ (k >> 13)).wrapping_mul(2246822519);
                    pixels[y * W + x - shift] = 18. + (v % 5) as f32;
                }
            }
            pixels
        };
        let field = gpu
            .prepared(&model, Rectified(plane(0), plane(165)))
            .unwrap();
        let cloud = crate::tracking::rectified(&model, &field);
        let correct = cloud
            .iter()
            .filter(|p| (660. * model.baseline / p.z as f64 - 165.).abs() < 0.5)
            .count();
        println!(
            "dim plane {} of {} within half disparity",
            correct,
            cloud.len()
        );
        assert!(correct > 25000 && correct * 100 >= cloud.len() * 99);
        // Synthetic horizontal compression. Left source pixels at even x
        // map to successive right pixels. Odd samples linearly interpolate.
        let mut left = vec![20.; W * H];
        let mut right = left.clone();
        for y in 140..400 {
            let row = y * W;
            for x in 0..151 {
                let k = ((row + x) as u32).wrapping_mul(2654435761);
                right[row + 160 + x] = ((k ^ (k >> 13)).wrapping_mul(2246822519) % 120) as f32;
            }
            for x in 0..150 {
                left[row + 320 + 2 * x] = right[row + 160 + x];
                left[row + 321 + 2 * x] = (right[row + 160 + x] + right[row + 161 + x]) * 0.5;
            }
        }
        let field = gpu.prepared(&model, Rectified(left, right)).unwrap();
        let cloud = crate::tracking::rectified(&model, &field);
        let correct = cloud
            .iter()
            .filter(|p| {
                let x = 384. + 660. * p.x / p.z;
                (660. * model.baseline / p.z as f64 - x as f64 * 0.5).abs() < 1.
            })
            .count();
        println!(
            "compressed plane {} of {} within one disparity",
            correct,
            cloud.len()
        );
        assert!(correct > 5000 && correct * 100 >= cloud.len() * 95);
        let blank = vec![20.; W * H];
        assert!(
            gpu.prepared(&model, Rectified(blank.clone(), blank))
                .unwrap()
                .is_empty()
        );
    }
}

#[cfg(test)]
#[test]
#[ignore = "explicit GPU verification"]
fn faint_texture_with_blank_and_unrelated_controls() {
    let m = Model::new(&depthlab_calibration::synthetic::reference()).unwrap();
    let mut gpu = Preview::shadow().unwrap();
    let plane = |d: usize, seed: u32| {
        let mut a = vec![6.; W * H];
        for y in 120..350 {
            for x in 320..600 {
                let k = (seed + (y * W + x) as u32).wrapping_mul(2654435761);
                a[y * W + x - d] =
                    6. + ((k ^ (k >> 13)).wrapping_mul(2246822519) % 5) as f32 * 0.46;
            }
        }
        a
    };
    let pts = gpu
        .prepared(&m, Rectified(plane(0, 0), plane(160, 0)))
        .unwrap();
    let correct = crate::tracking::rectified(&m, &pts)
        .into_iter()
        .filter(|p| (660. * m.baseline / p.z as f64 - 160.).abs() < 0.5)
        .count();
    let unrelated = gpu
        .prepared(&m, Rectified(plane(0, 0), plane(160, 90000)))
        .unwrap()
        .len();
    println!("faint {correct}/{} unrelated {unrelated}", pts.len());
    assert!(correct > 10000 && correct * 100 >= pts.len() * 99 && unrelated < 10);
    assert!(
        gpu.prepared(&m, Rectified(vec![6.; W * H], vec![6.; W * H]))
            .unwrap()
            .is_empty()
    );
}
