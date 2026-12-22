//! Streaming native depth maps for verified post-processing only.
use depthlab_stereo::dense::{BYTES, DEPTHS, Matcher};
use depthlab_usb::Result;
use std::{
    fs::File,
    io::{BufWriter, Read, Write},
    path::Path,
    time::Instant,
};

fn count(len: u64) -> Result<usize> {
    let frame = 56 + BYTES as u64;
    let rest = len.checked_sub(12).ok_or("Short rays header")?;
    if !rest.is_multiple_of(frame) || !(1..=600).contains(&(rest / frame)) {
        return Err("Expected 1 to 600 complete stereo frames".into());
    }
    Ok((rest / frame) as usize)
}

pub fn run(source: &Path, out: &Path) -> Result<()> {
    let mut src = File::open(source)?;
    let frames = count(src.metadata()?.len())?;
    let mut h = [0u8; 12];
    src.read_exact(&mut h)?;
    if &h[..8] != b"DLRAYS01" {
        return Err("Invalid rays header".into());
    }
    let b = f32::from_le_bytes(h[8..].try_into()?);
    let mut gpu = Matcher::new(b)?;
    println!("Rust stereo / {} / {frames} pairs", gpu.name);
    let mut w = BufWriter::new(File::create_new(out)?);
    w.write_all(b"DLMATCH1")?;
    w.write_all(&(frames as u32).to_le_bytes())?;
    w.write_all(&b.to_le_bytes())?;
    let mut data = vec![0; BYTES];
    let mut depth = vec![0.; DEPTHS];
    let start = Instant::now();
    let mut last = None;
    let dir = out.parent().ok_or("Output directory required")?;
    for index in 0..frames {
        if dir.join("cancel.request").exists() {
            return Err("Detail cancelled".into());
        }
        let mut row = [0u8; 56];
        src.read_exact(&mut row)?;
        let id = u32::from_le_bytes(row[..4].try_into()?);
        if last.is_some_and(|v| id <= v) {
            return Err("Unordered stereo pairs".into());
        }
        last = Some(id);
        src.read_exact(&mut data)?;
        gpu.process(&data, &mut depth)?;
        w.write_all(&row[..8])?;
        w.write_all(bytemuck::cast_slice(&depth))?;
        if index % 20 == 0 || index + 1 == frames {
            println!(
                "GPU depth {}/{frames} {:.2} s",
                index + 1,
                start.elapsed().as_secs_f32()
            );
        }
    }
    w.flush()?;
    Ok(())
}
#[test]
fn reject_incomplete_or_oversized_jobs() {
    let n = 56 + BYTES as u64;
    for len in [0, 11, 12, 12 + n - 1, 12 + n + 1, 12 + 601 * n] {
        assert!(count(len).is_err());
    }
    assert_eq!(count(12 + 600 * n).unwrap(), 600);
}

/// Compact left luminance for sparse registration. The native pair stays on the GPU.
pub fn stream(
    model: &depthlab_stereo::Model,
    rx: std::sync::mpsc::Receiver<(super::live::Pair, depthlab_stereo::tracking::Pose)>,
    rays: &Path,
    matched: &Path,
) -> Result<()> {
    use depthlab_stereo::dense::{FULL, HALF};
    use std::io::{Seek, SeekFrom};
    let mut gpu: Option<Matcher> = None;
    let mut inputs = BufWriter::new(File::create_new(rays)?);
    let mut output = BufWriter::new(File::create_new(matched)?);
    let base = (model.baseline as f32).to_le_bytes();
    inputs.write_all(b"DLPYRA01")?;
    inputs.write_all(&base)?;
    output.write_all(b"DLMATCH1")?;
    output.write_all(&0u32.to_le_bytes())?;
    output.write_all(&base)?;
    let mut luma = vec![0; FULL];
    let mut half = vec![0; HALF];
    let mut depth = vec![0.; DEPTHS];
    let mut cache = matched
        .parent()
        .and_then(|dir| super::precompute::Reader::open(dir, model));
    let mut hits = 0;
    let mut count = 0u32;
    for (pair, pose) in rx {
        if count >= 600 {
            return Err("too many pairs".into());
        }
        let id = pair.left.id.to_le_bytes();
        let tick = pair.left.tick.to_le_bytes();
        if cache
            .as_mut()
            .is_some_and(|file| file.copy(&pair, &mut half, &mut depth))
        {
            hits += 1;
        } else {
            let gpu = match gpu.as_mut() {
                Some(m) => m,
                None => gpu.insert(Matcher::calibrated(model)?),
            };
            gpu.native(&pair.left.data, &pair.right.data, &mut luma, &mut depth)?;
            reduce(&luma, &mut half);
        }
        inputs.write_all(&id)?;
        inputs.write_all(&tick)?;
        inputs.write_all(bytemuck::cast_slice(&model.rectified_rows(pose)))?;
        inputs.write_all(&half)?;
        output.write_all(&id)?;
        output.write_all(&tick)?;
        output.write_all(bytemuck::cast_slice(&depth))?;
        count += 1;
    }
    inputs.flush()?;
    output.seek(SeekFrom::Start(8))?;
    output.write_all(&count.to_le_bytes())?;
    output.flush()?;
    println!(
        "{} calibrated pairs on {} / {hits} reused",
        count,
        gpu.as_ref().map_or("capture cache", |g| g.name.as_str())
    );
    Ok(())
}

pub fn reduce(luma: &[u8], half: &mut [u8]) {
    for (src, dst) in luma.chunks_exact(3072).zip(half.chunks_exact_mut(768)) {
        for (i, out) in dst.iter_mut().enumerate() {
            let j = i * 2;
            *out = ((src[j] as u16
                + src[j + 1] as u16
                + src[j + 1536] as u16
                + src[j + 1537] as u16
                + 2)
                >> 2) as u8;
        }
    }
}
