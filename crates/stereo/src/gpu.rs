//! Reusable DX12 preview buffers. Only the processing worker waits on the GPU.
use super::{H, Model, Point, Result, W};
use wgpu::*;
pub struct Rectified(Vec<f32>, Vec<f32>);
impl Model {
    pub fn prepare(&self, l: &[u8], r: &[u8]) -> Result<Rectified> {
        let (l, r) = self.rectified(l, r)?;
        Ok(Rectified(l, r))
    }
}
pub struct Preview {
    device: Device,
    queue: Queue,
    pipeline: ComputePipeline,
    bind: BindGroup,
    input: Buffer,
    output: Buffer,
    read: Buffer,
    pub name: String,
    slopes: bool,
}
const BYTES: u64 = (W * H * 8) as u64;
impl Preview {
    pub fn new() -> Result<Self> {
        Self::with_slopes(true)
    }
    pub fn with_slopes(slopes: bool) -> Result<Self> {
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
            compilation_options: Default::default(),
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
        let size = if slopes { BYTES * 2 } else { BYTES };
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
            device,
            queue,
            pipeline,
            bind,
            input,
            output,
            read,
            name,
            slopes,
        })
    }
    pub fn compute(&mut self, m: &Model, left: &[u8], right: &[u8]) -> Result<Vec<Point>> {
        self.prepared(m, m.prepare(left, right)?)
    }
    pub fn prepared(&mut self, m: &Model, Rectified(l, r): Rectified) -> Result<Vec<Point>> {
        self.queue
            .write_buffer(&self.input, 0, bytemuck::cast_slice(&l));
        self.queue
            .write_buffer(&self.input, BYTES / 2, bytemuck::cast_slice(&r));
        let mut enc = self.device.create_command_encoder(&Default::default());
        {
            let mut p = enc.begin_compute_pass(&Default::default());
            p.set_pipeline(&self.pipeline);
            p.set_bind_group(0, &self.bind, &[]);
            p.dispatch_workgroups(W as u32 / 64, H as u32 / 2, if self.slopes { 4 } else { 2 });
        }
        enc.copy_buffer_to_buffer(&self.output, 0, &self.read, 0, self.read.size());
        self.queue.submit([enc.finish()]);
        let (tx, rx) = std::sync::mpsc::channel();
        self.read.slice(..).map_async(MapMode::Read, move |v| {
            let _ = tx.send(v);
        });
        self.device.poll(PollType::wait_indefinitely())?;
        rx.recv()??;
        let data = self.read.slice(..).get_mapped_range()?;
        let v: &[[f32; 2]] = bytemuck::cast_slice(&data);
        let mut points = Vec::with_capacity(110000);
        for i in 0..W * H / 2 {
            for (pass, field) in v.chunks_exact(W * H).enumerate() {
                let (a, b) = field.split_at(W * H / 2);
                let [d, c] = a[i];
                if d < 65. || (b[i - d.round() as usize][0] - d).abs() > 1.2 {
                    continue;
                }
                let count = [
                    i - 1,
                    i + 1,
                    i - W,
                    i + W,
                    i - W - 1,
                    i - W + 1,
                    i + W - 1,
                    i + W + 1,
                ]
                .iter()
                .filter(|&&j| {
                    let delta = if pass == 0 {
                        0.
                    } else {
                        (j as i32 / W as i32 - i as i32 / W as i32) as f32 * 3.
                    };
                    (a[j][0] - d + delta).abs() < 1.5
                })
                .count();
                if count >= 5 {
                    let j = i + i / W * W;
                    points.push(m.point(j, d, c, l[j]));
                    break;
                }
            }
        }
        drop(data);
        self.read.unmap();
        Ok(points)
    }
}
