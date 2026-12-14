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
