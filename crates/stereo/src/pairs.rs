//! Match all feature pairs in bounded batches. RootSIFT normalization preserves
//! the descriptor counts and order used by the independent rigid verifier.
use crate::{
    Result,
    native::{bind, buffer, compute, readback},
};
use std::io::{Read, Write};
use wgpu::*;
fn word(r: &mut impl Read) -> Result<usize> {
    let mut x = [0; 4];
    r.read_exact(&mut x)?;
    Ok(u32::from_le_bytes(x) as usize)
}
fn root(d: &mut [f32]) -> Result<()> {
    if d.iter().any(|v| !(0.0..=255.).contains(v)) {
        return Err("bad SIFT".into());
    }
    let total = d.iter().sum::<f32>().max(1.);
    for v in d {
        *v = (*v / total).sqrt();
    }
    Ok(())
}
pub fn run(mut input: impl Read, mut output: impl Write) -> Result<()> {
    let frames = word(&mut input)?;
    let pairs = word(&mut input)?;
    if !(2..=600).contains(&frames) || pairs > 180000 {
        return Err("invalid pairing dimensions".into());
    }
    let mut spans = vec![];
    let mut descriptors = Vec::<f32>::new();
    for _ in 0..frames {
        let n = word(&mut input)?;
        if n > 512 {
            return Err("too many descriptors".into());
        }
        let start = descriptors.len();
        spans.push([(start / 128) as u32, n as u32]);
        descriptors.resize(start + n * 128, 0.);
        input.read_exact(bytemuck::cast_slice_mut(&mut descriptors[start..]))?;
        for d in descriptors[start..].chunks_exact_mut(128) {
            root(d)?;
        }
    }
    let mut jobs = Vec::new();
    for _ in 0..pairs {
        let i = word(&mut input)?;
        let j = word(&mut input)?;
        if i >= j || j >= frames {
            return Err("invalid view index".into());
        }
        let [x, n] = spans[i];
        let [y, m] = spans[j];
        if n < 7 || m < 7 {
            return Err("sparse view".into());
        }
        jobs.extend([[x, n, y, m], [y, m, x, n]]);
    }
    if jobs.is_empty() {
        return Ok(());
    }
    let adapter =
        pollster::block_on(Instance::default().request_adapter(&RequestAdapterOptions {
            power_preference: PowerPreference::HighPerformance,
            ..Default::default()
        }))?;
    let (d, q) = pollster::block_on(adapter.request_device(&DeviceDescriptor::default()))?;
    let bytes = descriptors.len() as u64 * 4;
    if bytes > d.limits().max_storage_buffer_binding_size {
        return Err("feature batch exceeds adapter".into());
    }
    let read = BufferUsages::STORAGE | BufferUsages::COPY_DST;
    let desc = buffer(&d, bytes, read);
    q.write_buffer(&desc, 0, bytemuck::cast_slice(&descriptors));
    const N: usize = 512;
    let param = buffer(&d, N as u64 * 16, read);
    let size = N as u64 * 512 * 8;
    let dst = buffer(&d, size, BufferUsages::STORAGE | BufferUsages::COPY_SRC);
    let stage = buffer(&d, size, BufferUsages::MAP_READ | BufferUsages::COPY_DST);
    let kernel = compute(&d, include_str!("pairs.wgsl"), "nearest");
    let group = bind(&d, &kernel, &[&desc, &param, &dst]);
    for batch in jobs.chunks(N) {
        q.write_buffer(&param, 0, bytemuck::cast_slice(batch));
        let mut enc = d.create_command_encoder(&Default::default());
        {
            let mut p = enc.begin_compute_pass(&Default::default());
            p.set_pipeline(&kernel);
            p.set_bind_group(0, &group, &[]);
            p.dispatch_workgroups(8, batch.len() as u32, 1);
        }
        q.submit([enc.finish()]);
        {
            let view = readback(&d, &q, &dst, &stage, batch.len() as u64 * 4096)?;
            let scores = bytemuck::cast_slice::<u8, [u32; 2]>(&view);
            for (entry, result) in batch.chunks_exact(2).zip(scores.chunks_exact(1024)) {
                let (left, right) = result.split_at(512);
                let a = &left[..entry[0][1] as usize];
                let b = &right[..entry[0][3] as usize];
                if a.iter().chain(b).any(|v| v[1] == 2) {
                    output.write_all(&u32::MAX.to_le_bytes())?;
                    continue;
                }
                let mut hits = vec![];
                for (i, &[j, ok]) in a.iter().enumerate() {
                    if ok == 1 && b.get(j as usize) == Some(&[i as u32, 1]) {
                        hits.push([i as u32, j]);
                    }
                }
                output.write_all(&(hits.len() as u32).to_le_bytes())?;
                output.write_all(bytemuck::cast_slice(&hits))?;
            }
        }
        stage.unmap();
    }
    Ok(())
}
#[test]
fn normalized_descriptor() {
    let mut d = [0., 2., 6.];
    root(&mut d).unwrap();
    assert_eq!(d, [0., 0.5, 0.75f32.sqrt()]);
    assert!(root(&mut [f32::NAN]).is_err());
}

/// Metric landmark extraction from detected image corners. Only the central
/// depth sample and its clamped 5x5 neighborhood are read per keypoint.
pub fn landmarks(mut input: impl Read, mut out: impl Write, path: &std::path::Path) -> Result<()> {
    use crate::dense::{FULL, HALF};
    use std::io::{Seek, SeekFrom};
    let mut file = std::fs::File::open(path)?;
    let mut magic = [0; 8];
    file.read_exact(&mut magic)?;
    let n = word(&mut file)?;
    if &magic != b"DLMATCH1" || n != word(&mut input)? || n > 600 {
        return Err("invalid input frame count".into());
    }
    file.seek(SeekFrom::Start(16))?;
    let mut depth = vec![0f32; HALF];
    for _ in 0..n {
        if word(&mut file)? != word(&mut input)? || word(&mut file)? != word(&mut input)? {
            return Err("incorrect frame selection".into());
        }
        file.read_exact(bytemuck::cast_slice_mut(&mut depth))?;
        file.seek(SeekFrom::Current((FULL * 4) as i64))?;
        let count = word(&mut input)?;
        if count > 10000 {
            return Err("invalid keypoint count".into());
        }
        let mut corners = vec![[0f32; 3]; count];
        input.read_exact(bytemuck::cast_slice_mut(&mut corners))?;
        let keep = select_ir(&depth, corners);
        out.write_all(&(keep.len() as u32).to_le_bytes())?;
        out.write_all(bytemuck::cast_slice(&keep))?;
    }
    Ok(())
}

pub(crate) fn select_ir(depth: &[f32], corners: Vec<[f32; 3]>) -> Vec<[u32; 2]> {
    let count = corners.len();
    let mut seen = std::collections::HashSet::new();
    let mut keep = vec![];
    let mut valid = 0;
    for (i, [u, v, light]) in corners.into_iter().enumerate() {
        if !(0.0..768.).contains(&u) || !(0.0..632.).contains(&v) || light <= 65. {
            continue;
        }
        let x = (u.round_ties_even() as i32).min(767);
        let y = (v.round_ties_even() as i32).min(631);
        let at = |x: i32, y: i32| depth[(x.clamp(0, 767) + 768 * y.clamp(0, 631)) as usize];
        let mut patch: [f32; 25] =
            std::array::from_fn(|k| at(x + k as i32 % 5 - 2, y + k as i32 / 5 - 2));
        let z = *patch.select_nth_unstable_by(12, f32::total_cmp).1;
        if !(z > 155. && z < 550. && (z - at(x, y)).abs() < 1.) {
            continue;
        }
        valid += 1;
        if seen.insert([
            (u / 4.).round_ties_even() as i32,
            (v / 4.).round_ties_even() as i32,
        ]) {
            keep.push([i as u32, z.to_bits()]);
            if keep.len() == 420 {
                break;
            }
        }
    }
    if valid < 8 || count < 10 {
        keep.clear();
    }

    keep
}
