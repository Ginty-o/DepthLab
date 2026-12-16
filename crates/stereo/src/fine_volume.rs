//! Bounded GPU slabs in native first-view coordinates. No voxel allocation outside the box.
use super::{
    Model, Result,
    native::{bind, buffer, compute, readback},
    tracking::{Mesh, Pose},
    volume::Volume,
};
use wgpu::*;
#[derive(Clone, Copy, Debug)]
pub struct Region {
    pub min: [f32; 3],
    pub max: [f32; 3],
    pub pitch: f32,
    pub budget_mib: u32,
    pub adaptive: bool,
}
impl Region {
    pub fn bytes_per_voxel(self) -> u64 {
        if self.adaptive { 16 } else { 8 }
    }
    pub fn shape(self) -> Result<[u32; 3]> {
        self.dimensions(true)
    }
    pub fn dimensions(self, dense: bool) -> Result<[u32; 3]> {
        if !(0.05..=2.).contains(&self.pitch) || !(1..=1024).contains(&self.budget_mib) {
            return Err("pitch must be 0.05..2 and volume budget 1..1024 MiB".into());
        }
        let mut dims = [0; 3];
        for (k, d) in dims.iter_mut().enumerate() {
            if !(-5000.0..=5000.).contains(&self.min[k])
                || !(-5000.0..=5000.).contains(&self.max[k])
            {
                return Err("invalid crop coordinates".into());
            }
            *d = ((self.max[k] - self.min[k]) / self.pitch).floor() as u32;
            if !(3..4096).contains(d) {
                return Err("invalid or oversized crop".into());
            }
            *d += 1;
        }
        let bytes = dims.iter().map(|&n| n as u64).product::<u64>() * self.bytes_per_voxel();
        if dense && bytes > self.budget_mib as u64 * 1048576 {
            return Err(format!(
                "volume needs {} MiB, reduce region or increase pitch",
                bytes.div_ceil(1048576)
            )
            .into());
        }
        Ok(dims)
    }
}
struct Slab {
    z: u32,
    depth: u32,
    data: Buffer,
    params: Buffer,
    group: BindGroup,
}
pub(crate) struct Fine {
    pub(crate) strict: bool,
    pub(crate) layers: bool,
    region: Region,
    pub(crate) plane: Option<Pose>,
    dims: [u32; 3],
    slabs: Vec<Slab>,
    pipe: ComputePipeline,
    read: Buffer,
}
impl Fine {
    pub fn new(device: &Device, field: &Buffer, region: Region) -> Result<Self> {
        let dims = region.shape()?;
        let pipe = compute(device, include_str!("fine.wgsl"), "integrate");
        let layer = u64::from(dims[0]) * u64::from(dims[1]) * region.bytes_per_voxel();
        if layer > device.limits().max_storage_buffer_binding_size {
            return Err("crop plane exceeds GPU storage binding, shrink X or Y".into());
        }
        let chunk = (64 * 1024 * 1024 / layer).max(1).min(dims[2] as u64) as u32;
        let read = buffer(
            device,
            layer * u64::from(chunk),
            BufferUsages::COPY_DST | BufferUsages::MAP_READ,
        );
        let mut slabs = vec![];
        for z in (0..dims[2]).step_by(chunk as usize) {
            let depth = chunk.min(dims[2] - z);
            let data = buffer(
                device,
                layer * u64::from(depth),
                BufferUsages::STORAGE | BufferUsages::COPY_SRC,
            );
            let params = buffer(device, 96, BufferUsages::UNIFORM | BufferUsages::COPY_DST);
            let group = bind(device, &pipe, &[field, &data, &params]);
            slabs.push(Slab {
                z,
                depth,
                data,
                params,
                group,
            });
        }
        Ok(Self {
            strict: false,
            layers: false,
            region,
            plane: None,
            dims,
            slabs,
            pipe,
            read,
        })
    }
    pub fn integrate(&self, q: &Queue, enc: &mut CommandEncoder, m: &Model, pose: Pose) {
        let mut view = m.view(pose);
        if let Some(p) = self.plane {
            view.offset += view.axes * p.translation.vector;
            view.axes *= p.rotation.to_rotation_matrix().into_inner();
        }
        let [w, h, _] = self.dims;
        let mut pass = enc.begin_compute_pass(&Default::default());
        pass.set_pipeline(&self.pipe);
        for s in &self.slabs {
            let mut params = [[0f32; 4]; 6];
            for (i, row) in params.iter_mut().take(3).enumerate() {
                *row = [
                    view.axes[(i, 0)],
                    view.axes[(i, 1)],
                    view.axes[(i, 2)],
                    view.offset[i],
                ];
            }
            params[3] = [w, h, s.depth, 1 + u32::from(self.region.adaptive)].map(f32::from_bits);
            let [x, y, z] = self.region.min;
            params[4] = [x, y, z + s.z as f32 * self.region.pitch, self.region.pitch];
            params[5][2] = if self.layers { 1. } else { 0. };
            params[5][1] = if self.strict { 1. } else { 0. };
            params[5][0] = (1320. * m.baseline) as f32;
            q.write_buffer(&s.params, 0, bytemuck::cast_slice(&params));
            pass.set_bind_group(0, &s.group, &[]);
            pass.dispatch_workgroups(w.div_ceil(8), h.div_ceil(8), s.depth.div_ceil(4));
        }
    }
    pub fn finish(
        self,
        d: &Device,
        q: &Queue,
        frames: usize,
        relief: bool,
    ) -> Result<(Mesh, String)> {
        // Sub-0.1 crops are intended for repeated views. Discard weak secondary sheets.
        let min_weight = if self.region.pitch < 0.1 {
            (frames as f32 * 0.025)
                .max((frames as f32 * 0.45).min(3.5))
                .clamp(2., 12.)
        } else {
            2.
        };
        let mut support = 0u64;
        let mut diverse = 0u64;
        let mut rejected = 0u64;
        let mut scatter = 0f64;
        let stride = 1 + usize::from(self.region.adaptive);
        let mut map = Volume::import_fine(self.region.pitch);
        let [w, h, _] = self.dims;
        if relief && (!self.region.adaptive || w * h > 4000000) {
            return Err("relief requires adaptive fusion and at most four million columns".into());
        }
        let mut sheet = relief.then(|| crate::relief::Relief::new(w as usize, h as usize));
        for s in self.slabs {
            let bytes = readback(d, q, &s.data, &self.read, s.data.size())?;
            for (i, cell) in bytemuck::cast_slice::<u8, [f32; 2]>(&bytes)
                .chunks_exact(stride)
                .enumerate()
            {
                if let Some(sheet) = sheet.as_mut() {
                    sheet.push(i % (w * h) as usize, s.z + i as u32 / (w * h), cell);
                    continue;
                }
                let [sum, weight] = cell[0];
                if self.region.adaptive {
                    if weight < 1.5 {
                        continue;
                    }
                    let [sq, mask] = cell[1];
                    let phases = (mask as u32 & 0xffff).count_ones();
                    if self.layers && (mask as u32 >> 16) as f32 > 4. + weight * 3. {
                        rejected += 1;
                        continue;
                    }
                    let var = (sq / weight - (sum / weight).powi(2)).max(0.);
                    // Budget more evidence for scattered rays or repeated phases.
                    let needed =
                        min_weight * 0.30 * (1. + var * 0.15) * if phases < 3 { 1.5 } else { 1. };
                    if weight < needed {
                        continue;
                    }
                    if sum.abs() <= weight {
                        support += 1;
                        diverse += u64::from(phases >= 4);
                        scatter += var as f64;
                    }
                } else if weight < min_weight {
                    continue;
                }
                let i = i as u32;
                map.set_fine(
                    [(i % w) as i32, (i / w % h) as i32, (s.z + i / w / h) as i32],
                    sum / weight,
                )?;
            }
            drop(bytes);
            self.read.unmap();
        }
        let mut mesh = if let Some(sheet) = sheet {
            sheet.mesh(self.region)
        } else {
            map.extract()
        };
        for v in &mut mesh.vertices {
            *v += nalgebra::Vector3::from(self.region.min);
            if let Some(p) = self.plane {
                *v = p * *v + p.translation.vector;
            }
        }
        if mesh.faces.is_empty() {
            return Err("no supported surface within crop".into());
        }
        let stats = if relief {
            "Single supported surface per local XY column\n".into()
        } else if self.region.adaptive {
            format!(
                "free-space rejects {rejected}, near-surface voxels {support}, at least four phase bins {diverse}, clipped residual scatter RMS {:.5}\n",
                self.region.pitch as f64 * (scatter / support.max(1) as f64).sqrt()
            )
        } else {
            String::new()
        };
        Ok((mesh, stats))
    }
}
#[test]
fn bounded() {
    let mut r = Region {
        min: [0.; 3],
        max: [100.; 3],
        pitch: 0.1,
        budget_mib: 512,
        adaptive: false,
    };
    assert!(r.shape().is_err());
    r.max = [10.; 3];
    assert_eq!(r.shape().unwrap(), [101; 3]);
    r.pitch = 0.05;
    assert_eq!(r.shape().unwrap(), [201; 3]);
    r.adaptive = true;
    r.budget_mib = 64;
    assert!(r.shape().is_err());
    r.adaptive = false;
    assert!(r.shape().is_ok());
    r.pitch = 0.049;
    assert!(r.shape().is_err());
    r.pitch = 0.1;
    r.min[1] = f32::NAN;
    assert!(r.shape().is_err());
}
