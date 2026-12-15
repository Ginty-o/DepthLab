//! Provisional full-range BT.601 display conversion. Optional preview normalization, no calibration.
use super::{File, Path, Result};
fn rgb(y: u8, u: u8, v: u8) -> [u8; 3] {
    let y = i32::from(y) * 256;
    let u = i32::from(u) - 128;
    let v = i32::from(v) - 128;
    [y + 359 * v, y - 88 * u - 183 * v, y + 454 * u].map(|a| ((a + 128) >> 8).clamp(0, 255) as u8)
}
pub fn save_color(
    y: &[u8],
    chroma: &[u8],
    width: u32,
    height: u32,
    swap: bool,
    out: &Path,
) -> Result<()> {
    save_preview(y, chroma, width, height, swap, None, out)
}

/// Optional display adjustment only. Never apply to measurement planes.
pub fn save_preview(
    y: &[u8],
    chroma: &[u8],
    width: u32,
    height: u32,
    swap: bool,
    white: Option<[u8; 3]>,
    out: &Path,
) -> Result<()> {
    if white.is_some_and(|w| w.contains(&0)) {
        return Err("White reference channels must be positive".into());
    }
    if y.is_empty()
        || !width.is_multiple_of(2)
        || !height.is_multiple_of(2)
        || u64::from(width) * u64::from(height) != y.len() as u64
        || chroma.len() != y.len() / 2
    {
        return Err("Invalid 4:2:0 planes".into());
    }
    let w = width as usize;
    let mut pixels = Vec::with_capacity(3 * y.len());
    for (index, &luma) in y.iter().enumerate() {
        let p = index / w / 2 * w + ((index % w) & !1);
        let [u, v] = [chroma[p], chroma[p + 1]];
        let pixel = if swap {
            rgb(luma, v, u)
        } else {
            rgb(luma, u, v)
        };
        pixels.extend_from_slice(&match white {
            None => pixel,
            Some(w) => neutral(pixel, w),
        });
    }
    let mut enc = png::Encoder::new(File::create_new(out)?, width, height);
    enc.set_color(png::ColorType::Rgb);
    enc.set_depth(png::BitDepth::Eight);
    let mut writer = enc.write_header()?;
    writer.write_image_data(&pixels)?;
    writer.finish()?;
    Ok(())
}
#[test]
fn neutral_and_clamp() {
    assert_eq!(rgb(31, 128, 128), [31; 3]);
    assert_eq!(rgb(128, 0, 255), [255, 81, 0]);
}

fn neutral(pixel: [u8; 3], white: [u8; 3]) -> [u8; 3] {
    std::array::from_fn(|i| {
        let w = u32::from(white[i]);
        ((u32::from(pixel[i]) * 210 + w / 2) / w).min(255) as u8
    })
}

#[test]
fn white_reference_display() {
    let w = [212, 223, 226];
    assert_eq!(neutral(w, w), [210; 3]);
    assert_eq!(neutral([0, 128, 255], [1, 1, 1]), [0, 255, 255]);
}
