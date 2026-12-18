//! Whole-frame, two-scale offline matching. No tracking or live device access.
use super::{
    H, Result, W,
    native::{buffer, compute, readback},
};
use wgpu::*;

pub const HALF: usize = W * H;
pub const FULL: usize = 4 * HALF;
pub const BYTES: usize = 2 * FULL;
pub const DEPTHS: usize = HALF + FULL;
const RAW: usize = 1536 * 1263;
/// Identity of the stereo warp and metric scale for short-lived capture reuse.
pub fn calibration_key(m: &super::Model) -> u64 {
    use std::hash::{DefaultHasher, Hasher};
    let mut h = DefaultHasher::new();
    for v in m
        .axes
        .iter()
        .chain(m.right.iter())
        .chain(m.lens.iter().flatten())
        .chain([&m.baseline])
    {
        h.write_u64(v.to_bits());
    }
    h.finish()
}
struct Warp {
    pixels: Buffer,
    kernel: ComputePipeline,
    group: BindGroup,
}
pub struct Matcher {
    warp: Option<Warp>,
    device: Device,
    queue: Queue,
    input: Buffer,
    output: Buffer,
    staging: Buffer,
    steps: Vec<(ComputePipeline, BindGroup, [u32; 3])>,
    pub name: String,
}
impl Matcher {
    pub fn new(baseline: f32) -> Result<Self> {
        if !(80.0..=110.).contains(&baseline) {
            return Err("Invalid stereo baseline".into());
        }
        let adapter =
            pollster::block_on(Instance::default().request_adapter(&RequestAdapterOptions {
                power_preference: PowerPreference::HighPerformance,
                ..Default::default()
            }))?;
        let info = adapter.get_info();
        if info.device_type == DeviceType::Cpu {
            return Err("No hardware GPU".into());
        }
        let (d, q) = pollster::block_on(adapter.request_device(&DeviceDescriptor::default()))?;
        let bytes = (DEPTHS * 4) as u64;
        let storage = BufferUsages::STORAGE;
        let input = buffer(
            &d,
            BYTES as u64,
            storage | BufferUsages::COPY_DST | BufferUsages::COPY_SRC,
        );
        let images = buffer(&d, bytes * 2, storage);
        let seeds = buffer(&d, HALF as u64 * 8, storage);
        let fine = buffer(&d, FULL as u64 * 8, storage);
        let output = buffer(&d, bytes, storage | BufferUsages::COPY_SRC);
        let staging = buffer(&d, bytes, BufferUsages::COPY_DST | BufferUsages::MAP_READ);
        let scale = buffer(&d, 16, BufferUsages::UNIFORM | BufferUsages::COPY_DST);
        q.write_buffer(&scale, 0, &(baseline * 660.).to_le_bytes());
        let proposals = buffer(&d, HALF as u64 * 8, storage);
        let buffers = [&input, &images, &seeds, &fine, &output, &scale, &proposals];
        let mut steps = vec![];
        for (entry, slots, groups) in [
            ("prepare", &[0, 1][..], [48, 79, 2]),
            ("search", &[1, 6], [12, 632, 2]),
            ("consensus", &[1, 2, 6], [48, 79, 2]),
            ("refine", &[1, 2, 3], [96, 158, 2]),
            ("check", &[0, 1, 2, 3, 4, 5], [48, 79, 1]),
        ] {
            let pipe = compute(&d, include_str!("dense.wgsl"), entry);
            let entries = slots
                .iter()
                .map(|&i| BindGroupEntry {
                    binding: i as u32,
                    resource: buffers[i].as_entire_binding(),
                })
                .collect::<Vec<_>>();
            let group = d.create_bind_group(&BindGroupDescriptor {
                label: Some(entry),
                layout: &pipe.get_bind_group_layout(0),
                entries: &entries,
            });
            steps.push((pipe, group, groups));
        }
        Ok(Self {
            warp: None,
            device: d,
            queue: q,
            input,
            output,
            staging,
            steps,
            name: info.name,
        })
    }
    pub fn calibrated(m: &super::Model) -> Result<Self> {
        let mut matcher = Self::new(m.baseline as f32)?;
        let d = &matcher.device;
        let pixels = buffer(
            d,
            (RAW * 2) as u64,
            BufferUsages::STORAGE | BufferUsages::COPY_DST,
        );
        let table = buffer(
            d,
            (BYTES * 12) as u64,
            BufferUsages::STORAGE | BufferUsages::COPY_DST,
        );
        for eye in 0..2 {
            let maps = m
                .warp_map(eye, 2)
                .into_iter()
                .map(|(j, a, b)| {
                    [
                        if j == 0 { 0 } else { j + (eye * RAW) as u32 },
                        a.to_bits(),
                        b.to_bits(),
                    ]
                })
                .collect::<Vec<_>>();
            matcher.queue.write_buffer(
                &table,
                (eye * FULL * 12) as u64,
                bytemuck::cast_slice(&maps),
            );
        }
        let kernel = compute(d, include_str!("rectify.wgsl"), "rectify");
        let group = super::native::bind(d, &kernel, &[&pixels, &table, &matcher.input]);
        matcher.warp = Some(Warp {
            pixels,
            kernel,
            group,
        });
        Ok(matcher)
    }
    /// Remap straight into the persistent disparity input. Only retain the
    /// left luma and depth maps needed for downstream features and fusion.
    pub fn native(
        &mut self,
        left: &[u8],
        right: &[u8],
        luma: &mut [u8],
        depth: &mut [f32],
    ) -> Result<()> {
        if left.len() != RAW || right.len() != RAW || depth.len() != DEPTHS || luma.len() != FULL {
            return Err("bad native dimensions".into());
        }
        let w = self.warp.as_ref().ok_or("missing calibration")?;
        self.queue.write_buffer(&w.pixels, 0, left);
        self.queue.write_buffer(&w.pixels, RAW as u64, right);
        let mut enc = self.device.create_command_encoder(&Default::default());
        {
            let mut pass = enc.begin_compute_pass(&Default::default());
            pass.set_pipeline(&w.kernel);
            pass.set_bind_group(0, &w.group, &[]);
            pass.dispatch_workgroups(3, 2528, 1);
        }
        self.execute(enc, depth, Some(luma))
    }
    pub fn process(&mut self, pixels: &[u8], depth: &mut [f32]) -> Result<()> {
        if pixels.len() != BYTES || depth.len() != DEPTHS {
            return Err("Wrong stereo buffer dimensions".into());
        }
        self.queue.write_buffer(&self.input, 0, pixels);
        self.execute(
            self.device.create_command_encoder(&Default::default()),
            depth,
            None,
        )
    }
    fn execute(
        &self,
        mut enc: CommandEncoder,
        depth: &mut [f32],
        luma: Option<&mut [u8]>,
    ) -> Result<()> {
        for (kernel, group, [x, y, z]) in &self.steps {
            let mut pass = enc.begin_compute_pass(&Default::default());
            pass.set_pipeline(kernel);
            pass.set_bind_group(0, group, &[]);
            pass.dispatch_workgroups(*x, *y, *z);
        }
        self.queue.submit([enc.finish()]);
        {
            let mapped = readback(
                &self.device,
                &self.queue,
                &self.output,
                &self.staging,
                self.output.size(),
            )?;
            depth.copy_from_slice(bytemuck::cast_slice(&mapped));
        }
        self.staging.unmap();
        if let Some(luma) = luma {
            {
                let mapped = readback(
                    &self.device,
                    &self.queue,
                    &self.input,
                    &self.staging,
                    FULL as u64,
                )?;
                luma.copy_from_slice(&mapped);
            }
            self.staging.unmap();
        }
        Ok(())
    }
}

#[test]
#[ignore = "requires a hardware compute adapter"]
fn known_disparity_and_missing_texture() {
    let baseline = 96.71636;
    let mut matcher = Matcher::new(baseline).unwrap();
    let mut pixels = vec![0; BYTES];
    let mut out = vec![-1.; DEPTHS];
    assert!(matcher.process(&pixels[1..], &mut out).is_err());
    let mut seed = 13u32;
    for value in &mut pixels[..FULL] {
        seed ^= seed << 13;
        seed ^= seed >> 17;
        seed ^= seed << 5;
        *value = 24 + (seed % 200) as u8;
    }
    // Synthetic parallel plane. No image content is available to the left
    // of the overlap or in the right camera's last 400 columns.
    for y in 0..H * 2 {
        let start = y * W * 2;
        pixels.copy_within(start + 400..start + W * 2, FULL + start);
    }
    matcher.process(&pixels, &mut out).unwrap();
    for (map, scale) in [(&out[..HALF], 1), (&out[HALF..], 2)] {
        let mut errors = vec![];
        let mut total = 0;
        for row in map
            .chunks_exact(W * scale)
            .skip(30 * scale)
            .take((H - 60) * scale)
        {
            assert!(row[..150 * scale].iter().all(|&z| z == 0.));
            for &z in &row[230 * scale..(W - 30) * scale] {
                total += 1;
                if z > 0. {
                    errors.push((z - 660. * baseline / 200.).abs());
                }
            }
        }
        errors.sort_unstable_by(f32::total_cmp);
        println!(
            "{} scale {scale}: {} / {total}, median {} mm",
            matcher.name,
            errors.len(),
            errors[errors.len() / 2]
        );
        assert!(errors.len() * 100 > total * 95);
        assert!(errors[errors.len() * 9 / 10] < 0.2);
    }
    pixels.fill(110);
    matcher.process(&pixels, &mut out).unwrap();
    assert!(out.iter().all(|&z| z == 0.));
}
