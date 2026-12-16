//! Offline DX12 binocular score benchmark. Input from scripts/gpu30.py.
use std::{
    fs::File,
    io::{Read, Write},
    time::Instant,
};
use wgpu::*;
const TILE: u64 = 720 * 720 * 27 * 8;
const FRAME: u64 = 1536 * 1264 * 16 + 64;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<_> = std::env::args_os().collect();
    if args.len() != 3 {
        return Err("usage: sweep30 INPUT NEW_OUTPUT".into());
    }
    let mut file = File::open(&args[1])?;
    let mut magic = [0; 8];
    file.read_exact(&mut magic)?;
    let bytes = file.metadata()?.len() - 8;
    if &magic != b"D30TEST1" || bytes == 0 || !bytes.is_multiple_of(FRAME) {
        return Err("invalid frame file".into());
    }
    let adapter =
        pollster::block_on(Instance::default().request_adapter(&RequestAdapterOptions {
            power_preference: PowerPreference::HighPerformance,
            ..Default::default()
        }))?;
    println!("{}", adapter.get_info().name);
    let (device, queue) = pollster::block_on(adapter.request_device(&DeviceDescriptor::default()))?;
    let shader = device.create_shader_module(ShaderModuleDescriptor {
        label: None,
        source: ShaderSource::Wgsl(include_str!("sweep30.wgsl").into()),
    });
    let pipeline = device.create_compute_pipeline(&ComputePipelineDescriptor {
        label: None,
        layout: None,
        module: &shader,
        entry_point: Some("main"),
        compilation_options: Default::default(),
        cache: None,
    });
    let buf = |size, usage| {
        device.create_buffer(&BufferDescriptor {
            label: None,
            size,
            usage,
            mapped_at_creation: false,
        })
    };
    let input = buf(FRAME, BufferUsages::STORAGE | BufferUsages::COPY_DST);
    let tiles = [0, 1].map(|_| buf(TILE, BufferUsages::STORAGE | BufferUsages::COPY_SRC));
    let read = buf(TILE * 2, BufferUsages::COPY_DST | BufferUsages::MAP_READ);
    let entries: Vec<_> = [&input, &tiles[0], &tiles[1]]
        .iter()
        .enumerate()
        .map(|(binding, b)| BindGroupEntry {
            binding: binding as u32,
            resource: b.as_entire_binding(),
        })
        .collect();
    let group = device.create_bind_group(&BindGroupDescriptor {
        label: None,
        layout: &pipeline.get_bind_group_layout(0),
        entries: &entries,
    });
    let mut frame = vec![0; FRAME as usize];
    let start = Instant::now();
    for i in 0..bytes / FRAME {
        file.read_exact(&mut frame)?;
        queue.write_buffer(&input, 0, &frame);
        let mut enc = device.create_command_encoder(&Default::default());
        {
            let mut p = enc.begin_compute_pass(&Default::default());
            p.set_pipeline(&pipeline);
            p.set_bind_group(0, &group, &[]);
            p.dispatch_workgroups(90, 90, 54);
        }
        queue.submit([enc.finish()]);
        if i % 4 == 3 {
            device.poll(PollType::wait_indefinitely())?;
        }
    }
    let mut enc = device.create_command_encoder(&Default::default());
    for (i, t) in tiles.iter().enumerate() {
        enc.copy_buffer_to_buffer(t, 0, &read, i as u64 * TILE, TILE);
    }
    queue.submit([enc.finish()]);
    let (tx, rx) = std::sync::mpsc::channel();
    read.slice(..).map_async(MapMode::Read, move |r| {
        let _ = tx.send(r);
    });
    device.poll(PollType::wait_indefinitely())?;
    rx.recv()??;
    let data = read.slice(..).get_mapped_range()?;
    println!(
        "{} frames with file reads, upload and readback {:?}",
        bytes / FRAME,
        start.elapsed()
    );
    File::create_new(&args[2])?.write_all(&data)?;
    Ok(())
}
