//! Native detail fusion. Hold only the active tile votes on the adapter.
//! A capped staging slice brings them back once after all views.
use super::{Frame, Grid, Key, Result, Vote, vec};
use crate::native::{bind, buffer, compute, readback};
use wgpu::*;
const BATCH: u64 = 16 << 20;
pub(super) struct Integrator {
    d: Device,
    q: Queue,
    kernel: ComputePipeline,
    group: BindGroup,
    depth: Buffer,
    evidence: Buffer,
    params: Buffer,
    tiles: Buffer,
    votes: Buffer,
    offsets: Vec<u32>,
}
impl Integrator {
    pub fn new(grid: &Grid) -> Result<Self> {
        let mut bytes = 0u64;
        let offsets = grid
            .fine
            .iter()
            .map(|&f| {
                let start = bytes / 16;
                bytes += if f { 8192 } else { 1024 };
                start as u32 | if f { 0 } else { 1 << 31 }
            })
            .collect::<Vec<_>>();
        if bytes == 0 || bytes > 1536 << 20 {
            return Err("surface exceeds GPU budget".into());
        }
        let adapter =
            pollster::block_on(Instance::default().request_adapter(&RequestAdapterOptions {
                power_preference: PowerPreference::HighPerformance,
                ..Default::default()
            }))?;
        if adapter.get_info().device_type == DeviceType::Cpu {
            return Err("hardware compute unavailable".into());
        }
        let mut limits = Limits::default();
        limits.max_storage_buffer_binding_size =
            limits.max_storage_buffer_binding_size.max(bytes as _);
        limits.max_buffer_size = limits.max_buffer_size.max(bytes);
        let (d, q) = pollster::block_on(adapter.request_device(&DeviceDescriptor {
            required_limits: limits,
            ..Default::default()
        }))?;
        let store = BufferUsages::STORAGE;
        let depth = buffer(
            &d,
            (crate::dense::FULL * 4) as u64,
            store | BufferUsages::COPY_DST,
        );
        let evidence = buffer(
            &d,
            crate::dense::FULL as u64,
            store | BufferUsages::COPY_DST,
        );
        let params = buffer(&d, 64, BufferUsages::UNIFORM | BufferUsages::COPY_DST);
        let tiles = buffer(
            &d,
            grid.idx.len() as u64 * 16,
            store | BufferUsages::COPY_DST,
        );
        let votes = buffer(&d, bytes, store | BufferUsages::COPY_SRC);
        let kernel = compute(&d, include_str!("fusion.wgsl"), "integrate");
        let group = bind(&d, &kernel, &[&depth, &tiles, &votes, &params, &evidence]);
        Ok(Self {
            d,
            q,
            kernel,
            group,
            depth,
            evidence,
            params,
            tiles,
            votes,
            offsets,
        })
    }
    pub fn add(&self, grid: &Grid, keys: &[Key], frame: &Frame) {
        let active = keys
            .iter()
            .filter_map(|k| {
                let slot = *grid.idx.get(k)?;
                let p = frame.r * (vec(*k) * (grid.pitch * 8.)) + frame.v;
                Some([
                    p.x.to_bits(),
                    p.y.to_bits(),
                    p.z.to_bits(),
                    self.offsets[slot],
                ])
            })
            .collect::<Vec<_>>();
        if active.is_empty() {
            return;
        }
        let n = active.len() as u32;
        let mut info = [0f32; 16];
        for j in 0..3 {
            info[4 * j..4 * j + 3].copy_from_slice(frame.r.column(j).as_slice());
        }
        info[15] = grid.vote_pitch;
        if !frame.confidence.is_empty() {
            info[3] = 1.;
            self.q.write_buffer(&self.evidence, 0, &frame.confidence);
        }
        info[12..15].copy_from_slice(&[grid.pitch, frame.scale as f32, n as f32]);
        self.q
            .write_buffer(&self.params, 0, bytemuck::cast_slice(&info));
        self.q
            .write_buffer(&self.tiles, 0, bytemuck::cast_slice(&active));
        self.q
            .write_buffer(&self.depth, 0, bytemuck::cast_slice(&frame.depth));
        let mut e = self.d.create_command_encoder(&Default::default());
        {
            let mut p = e.begin_compute_pass(&Default::default());
            p.set_pipeline(&self.kernel);
            p.set_bind_group(0, &self.group, &[]);
            p.dispatch_workgroups(n.min(32768), n.div_ceil(32768), 1);
        }
        self.q.submit([e.finish()]);
    }
    pub fn finish(self, grid: &mut Grid) -> Result<()> {
        let staging = buffer(
            &self.d,
            BATCH,
            BufferUsages::MAP_READ | BufferUsages::COPY_DST,
        );
        let mut start = 0;
        let mut dst = grid.data.iter_mut().flatten();
        while start < self.votes.size() {
            let n = BATCH.min(self.votes.size() - start);
            let slice = buffer(&self.d, n, BufferUsages::COPY_SRC | BufferUsages::COPY_DST);
            let mut e = self.d.create_command_encoder(&Default::default());
            e.copy_buffer_to_buffer(&self.votes, start, &slice, 0, n);
            self.q.submit([e.finish()]);
            {
                let values = readback(&self.d, &self.q, &slice, &staging, n)?;
                for &[mean, sum, scatter, h] in bytemuck::cast_slice::<u8, [f32; 4]>(&values) {
                    let hits = h as u32;
                    if !mean.is_finite()
                        || !scatter.is_finite()
                        || !sum.is_finite()
                        || hits >> 10 > hits & 1023
                        || hits & 1023 > 600
                    {
                        return Err("invalid GPU vote".into());
                    }
                    *dst.next().ok_or("excess votes")? = Vote {
                        mean,
                        sum,
                        scatter,
                        hits: (hits & 1023) as u16,
                        near: (hits >> 10) as u16,
                    };
                }
            }
            staging.unmap();
            start += n;
        }
        if dst.next().is_some() {
            return Err("incomplete GPU votes".into());
        }
        Ok(())
    }
}
