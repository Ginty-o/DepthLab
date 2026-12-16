//! Full sampling for offline USB reconstruction. No hardware I/O.
pub use super::fine_volume::Region;
use super::{
    H, Model, Point, Result, W,
    fine_volume::Fine,
    gpu::Preview,
    tracking::{Mesh, Pose},
};
use wgpu::*;
const N: usize = 4 * W * H;
const S: usize = W * H / 2;
pub(crate) fn buffer(device: &Device, size: u64, usage: BufferUsages) -> Buffer {
    device.create_buffer(&BufferDescriptor {
        label: None,
        size,
        usage,
        mapped_at_creation: false,
    })
}
pub(crate) fn compute(d: &Device, src: &str, name: &str) -> ComputePipeline {
    let shader = d.create_shader_module(ShaderModuleDescriptor {
        label: None,
        source: ShaderSource::Wgsl(src.into()),
    });
    d.create_compute_pipeline(&ComputePipelineDescriptor {
        label: None,
        layout: None,
        module: &shader,
        entry_point: Some(name),
        compilation_options: Default::default(),
        cache: None,
    })
}
pub(crate) fn bind(d: &Device, p: &ComputePipeline, b: &[&Buffer]) -> BindGroup {
    let entries: Vec<_> = b
        .iter()
        .enumerate()
        .map(|(i, x)| BindGroupEntry {
            binding: i as u32,
            resource: x.as_entire_binding(),
        })
        .collect();
    d.create_bind_group(&BindGroupDescriptor {
        label: None,
        layout: &p.get_bind_group_layout(0),
        entries: &entries,
    })
}
pub(crate) fn readback(
    d: &Device,
    q: &Queue,
    src: &Buffer,
    dst: &Buffer,
    size: u64,
) -> Result<BufferView> {
    let mut enc = d.create_command_encoder(&Default::default());
    enc.copy_buffer_to_buffer(src, 0, dst, 0, size);
    q.submit([enc.finish()]);
    let (tx, rx) = std::sync::mpsc::channel();
    dst.slice(..size).map_async(MapMode::Read, move |v| {
        let _ = tx.send(v);
    });
    d.poll(PollType::wait_indefinitely())?;
    rx.recv()??;
    Ok(dst.slice(..size).get_mapped_range()?)
}
type Map = Vec<(u32, f32, f32)>;
fn warp(map: &Map, data: &[u8]) -> Vec<f32> {
    map.iter()
        .map(|&(j, a, b)| {
            if j == 0 {
                return -1.;
            }
            let row = |i: usize| data[i] as f32 * (1. - a) + data[i + 1] as f32 * a;
            row(j as usize) * (1. - b) + row(j as usize + 1536) * b
        })
        .collect()
}
pub struct Native {
    gpu: Preview,
    pipe: ComputePipeline,
    group: BindGroup,
    images: Buffer,
    seeds: Buffer,
    field: Buffer,
    staging: std::sync::OnceLock<Buffer>,
    maps: [Map; 2],
    volume: Fine,
    pub frames: usize,
}
pub fn basis([x, y, z, i, j, k]: [f32; 6]) -> Result<Pose> {
    use nalgebra::{Matrix3, UnitQuaternion, Vector3 as V};
    if ![x, y, z, i, j, k]
        .iter()
        .all(|v| v.is_finite() && v.abs() <= 5000.)
    {
        return Err("invalid plane".into());
    }
    let n = V::new(i, j, k)
        .try_normalize(1e-6)
        .ok_or("invalid normal")?;
    let up = if n.y.abs() < 0.98 { V::y() } else { V::x() };
    let u = up.cross(&n).normalize();
    let v = n.cross(&u);
    let rot = UnitQuaternion::from_matrix(&Matrix3::from_columns(&[u, v, n]));
    Ok(Pose::from_parts(V::new(x, y, z).into(), rot))
}
#[test]
fn oriented_basis() {
    let p = basis([2., 3., 4., 0., -1., 1.]).unwrap();
    assert!(
        (p * nalgebra::Vector3::z() - nalgebra::Vector3::new(0., -1., 1.).normalize()).norm()
            < 1e-5
    );
    assert!(basis([0.; 6]).is_err());
}
impl Model {
    /// Native left-camera points to a shallow local patch, positive toward the scanner.
    pub fn local_samples(&self, pose: Pose, roi: Pose, cloud: &[Point]) -> Vec<[f32; 4]> {
        let a = self.axes.cast::<f32>();
        let rot = roi.rotation.inverse().to_rotation_matrix().into_inner();
        let r = rot * a * pose.rotation.to_rotation_matrix().into_inner() * a.transpose();
        let t = rot * (a * pose.translation.vector - roi.translation.vector);
        cloud
            .iter()
            .filter_map(|p| {
                let v = -(r * nalgebra::Vector3::from(p.xyz) + t);
                (v.x.abs() < 32. && v.y.abs() < 36. && (-4.0..10.).contains(&v.z)).then_some([
                    v.x,
                    v.y,
                    v.z,
                    p.confidence,
                ])
            })
            .collect()
    }
}
impl Native {
    /// Rectified ray index and depth, for fixed-camera temporal comparisons.
    pub fn rays(&self, m: &Model) -> Result<Vec<(usize, f32, f32)>> {
        let a = m.axes.transpose().cast::<f32>();
        Ok(self
            .inspect(m)?
            .0
            .into_iter()
            .filter_map(|p| {
                let v = a * nalgebra::Vector3::from(p.xyz);
                let x = (1320. * v.x / v.z + 768.).round() as usize;
                let y = (1320. * v.y / v.z + 632.).round() as usize;
                (x < 1536 && y < 1264).then_some((y * 1536 + x, v.z, p.confidence))
            })
            .collect())
    }
    pub fn use_local(&mut self) -> Result<()> {
        self.select_refiner("local_refine")
    }
    /// Offline compact windows and expanded seed search in gaps.
    pub fn use_detail(&mut self) -> Result<()> {
        self.select_refiner("detail_refine")
    }
    fn select_refiner(&mut self, entry: &str) -> Result<()> {
        if self.frames != 0 {
            return Err("cannot switch during replay".into());
        }
        let d = &self.gpu.device;
        self.pipe = compute(d, include_str!("native.wgsl"), entry);
        self.group = bind(d, &self.pipe, &[&self.images, &self.seeds, &self.field]);
        Ok(())
    }
    pub fn orient(&mut self, plane: [f32; 6]) -> Result<()> {
        if self.frames != 0 {
            return Err("cannot move an active volume".into());
        }
        self.volume.plane = Some(basis(plane)?);
        Ok(())
    }

    pub fn new(m: &Model, r: Region) -> Result<Self> {
        r.shape()?;
        let gpu = Preview::detailed()?;
        let d = &gpu.device;
        let pipe = compute(d, include_str!("native.wgsl"), "refine");
        let input = BufferUsages::STORAGE | BufferUsages::COPY_DST;
        let images = buffer(d, (8 * N) as u64, input);
        let seeds = buffer(d, (8 * S) as u64, input);
        let field = buffer(
            d,
            (32 * N) as u64,
            BufferUsages::STORAGE | BufferUsages::COPY_SRC,
        );
        let group = bind(d, &pipe, &[&images, &seeds, &field]);
        let volume = Fine::new(d, &field, r)?;
        let maps = [m.warp_map(0, 2), m.warp_map(1, 2)];
        Ok(Self {
            gpu,
            pipe,
            group,
            images,
            seeds,
            field,
            staging: Default::default(),
            maps,
            volume,
            frames: 0,
        })
    }
    pub fn add(&mut self, m: &Model, left: &[u8], right: &[u8], pose: Pose) -> Result<usize> {
        let points = self.gpu.compute(m, left, right)?;
        let mut seeds = vec![0.; 2 * S];
        let r = m.axes.transpose().cast::<f32>();
        for pt in &points {
            let v = r * nalgebra::Vector3::from(pt.xyz);
            let x = (660. * v.x / v.z + 384.).round() as usize;
            let y = (330. * v.y / v.z + 158.).round() as usize;
            let d = (1320. * m.baseline) as f32 / v.z;
            if x >= W || y >= H / 2 || (d * 0.5).round() as usize > x {
                continue;
            }
            seeds[y * W + x] = d;
            let xr = x - (d * 0.5).round() as usize;
            let cell = &mut seeds[S + y * W + xr];
            *cell = d.max(*cell);
        }
        let (l, r) = std::thread::scope(|s| {
            let l = s.spawn(|| warp(&self.maps[0], left));
            let r = warp(&self.maps[1], right);
            (l.join().unwrap(), r)
        });
        self.submit(m, &l, &r, &seeds, pose);
        Ok(points.len())
    }
    fn submit(&mut self, m: &Model, l: &[f32], r: &[f32], seeds: &[f32], pose: Pose) {
        let q = &self.gpu.queue;
        q.write_buffer(&self.images, 0, bytemuck::cast_slice(l));
        q.write_buffer(&self.images, (4 * N) as u64, bytemuck::cast_slice(r));
        q.write_buffer(&self.seeds, 0, bytemuck::cast_slice(seeds));
        let mut enc = self.gpu.device.create_command_encoder(&Default::default());
        {
            let mut pass = enc.begin_compute_pass(&Default::default());
            pass.set_pipeline(&self.pipe);
            pass.set_bind_group(0, &self.group, &[]);
            pass.dispatch_workgroups(96, 158, 2);
        }
        self.volume.integrate(q, &mut enc, m, pose);
        q.submit([enc.finish()]);
        self.frames += 1;
    }
    pub fn inspect(&self, m: &Model) -> Result<(Vec<Point>, [f32; 3])> {
        let d = &self.gpu.device;
        let dst = self.staging.get_or_init(|| {
            buffer(
                d,
                self.field.size(),
                BufferUsages::MAP_READ | BufferUsages::COPY_DST,
            )
        });
        let bytes = readback(d, &self.gpu.queue, &self.field, dst, self.field.size())?;
        let field = bytemuck::cast_slice::<u8, [f32; 4]>(&bytes);
        let mut cloud = vec![];
        let mut sigma = vec![];
        for (i, &[disp, c, s, uniqueness]) in field[..N].iter().enumerate() {
            let x = i % 1536;
            let y = i / 1536;
            let rx = x as f32 - disp;
            if disp <= 0. || rx < 0. || x == 0 || x >= 1535 || y == 0 || y >= 1263 {
                continue;
            }
            let k = N + i - x + rx as usize;
            let (a, b) = (field[k], field[k + 1]);
            let continuous = (a[0] - b[0]).abs() < 1. && a[0].min(b[0]) > 0.;
            let r = if continuous {
                std::array::from_fn(|j| a[j] + rx.fract() * (b[j] - a[j]))
            } else {
                field[N + i - disp.round() as usize]
            };
            let tolerance = (0.32 + 2. * (s + r[2])).clamp(0.45, 0.95);
            let err = (disp - r[0]).abs();
            if r[0] <= 0. || err > tolerance {
                continue;
            }
            let certainty = (1. - 0.65 * err / tolerance) * (uniqueness * r[3]).sqrt();
            let disp = if continuous {
                disp + (r[0] - disp) * (s / (s + r[2] + 0.001)).clamp(0.2, 0.8)
            } else {
                disp
            };
            if [1, 1536].iter().any(|&k| {
                (field[i - k][0] - disp)
                    .abs()
                    .min((field[i + k][0] - disp).abs())
                    > 1.6
            }) {
                continue;
            }
            let xyz = m
                .xyz(x as f64 * 0.5, y as f64 * 0.5, disp as f64 * 0.5)
                .cast::<f32>();
            cloud.push(Point {
                xyz: xyz.into(),
                confidence: (c * r[1]).sqrt() * certainty,
                intensity: 0,
            });
            sigma.push(s * (1320. * m.baseline) as f32 / (disp * disp));
        }
        drop(bytes);
        dst.unmap();
        if sigma.is_empty() {
            return Err("empty refinement".into());
        }
        sigma.sort_unstable_by(f32::total_cmp);
        let quantiles = [10, 50, 90].map(|p| sigma[p * sigma.len() / 100]);
        Ok((cloud, quantiles))
    }
    pub fn finish(self) -> Result<Mesh> {
        self.finish_report().map(|p| p.0)
    }
    pub fn finish_report(self) -> Result<(Mesh, String)> {
        self.surface(false)
    }
    pub fn surface(self, relief: bool) -> Result<(Mesh, String)> {
        if self.frames < 3 {
            return Err("need at least 3 observations".into());
        }
        self.volume
            .finish(&self.gpu.device, &self.gpu.queue, self.frames, relief)
    }
}
pub fn rotation([x, y, z, w]: [f32; 4]) -> nalgebra::UnitQuaternion<f32> {
    nalgebra::UnitQuaternion::new_normalize(nalgebra::Quaternion::new(w, x, y, z))
}
