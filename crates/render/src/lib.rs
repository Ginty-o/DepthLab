//! Percentile preview, independent of vendor storage.
use depthlab_core::{DepthFrame, valid};
use std::{fs::File, path::Path};
type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

pub fn save_png(frame: &DepthFrame, out: &Path) -> Result<(f32, f32)> {
    let (width, height) = frame.dimensions();
    let mut depths: Vec<_> = frame
        .samples()
        .iter()
        .copied()
        .filter(|v| valid(*v))
        .collect();
    if depths.is_empty() {
        return Err("No positive finite values".into());
    }
    depths.sort_unstable_by(f32::total_cmp);
    let lo = depths[depths.len() / 100];
    let hi = depths[depths.len() * 99 / 100];
    let mut pixels = Vec::with_capacity(frame.samples().len() * 3);
    for &v in frame.samples() {
        let t = ((v - lo) / (hi - lo).max(f32::EPSILON)).clamp(0., 1.);
        pixels.extend_from_slice(&if valid(v) {
            [
                (247. - 225. * t) as u8,
                (235. - 184. * t) as u8,
                (171. - 72. * t) as u8,
            ]
        } else {
            [5, 10, 18]
        });
    }
    let mut enc = png::Encoder::new(File::create_new(out)?, width, height);
    enc.set_color(png::ColorType::Rgb);
    enc.set_depth(png::BitDepth::Eight);
    let mut w = enc.write_header()?;
    w.write_image_data(&pixels)?;
    w.finish()?;

    Ok((lo, hi))
}

/// Stretch the dim ambient texture for inspection. Preserve the original bytes separately.
pub fn save_luma(y: &[u8], width: u32, height: u32, out: &Path) -> Result<u8> {
    if y.is_empty() || u64::from(width) * u64::from(height) != y.len() as u64 {
        return Err("Invalid luma dimensions".into());
    }
    let mut hist = [0usize; 256];
    for &v in y {
        hist[v as usize] += 1
    }
    let mut count = 0;
    let hi = hist
        .iter()
        .position(|n| {
            count += n;
            count >= y.len() - y.len() / 1000
        })
        .unwrap()
        .max(1);
    let pixels: Vec<u8> = y
        .iter()
        .map(|&v| ((v as usize * 255 / hi).min(255)) as u8)
        .collect();
    let mut enc = png::Encoder::new(File::create_new(out)?, width, height);
    enc.set_color(png::ColorType::Grayscale);
    enc.set_depth(png::BitDepth::Eight);
    let mut w = enc.write_header()?;
    w.write_image_data(&pixels)?;
    w.finish()?;
    Ok(hi as u8)
}

/// Fixed six-frame average for a static scene only.
pub fn average_six(frames: [&[u8]; 6]) -> Result<Vec<u8>> {
    let mut acc = vec![0u16; frames[0].len()];
    for frame in frames {
        if frame.len() != acc.len() || frame.iter().all(|v| *v == 0) {
            return Err("Missing or mismatched luma plane".into());
        }
        for (sum, v) in acc.iter_mut().zip(frame) {
            *sum += u16::from(*v);
        }
    }
    Ok(acc.into_iter().map(|s| ((s + 3) / 6) as u8).collect())
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn mean() {
        assert_eq!(average_six([&[255, 1]; 6]).unwrap(), [255, 1]);
        assert!(average_six([&[0]; 6]).is_err());
    }
}
pub mod color;
