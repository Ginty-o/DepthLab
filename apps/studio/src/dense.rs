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
