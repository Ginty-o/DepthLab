//! Thumbnail decoder shared by project and scan rows.
use eframe::egui::ColorImage;
use std::{fs, io::BufReader, path::Path};
pub(super) fn thumbnail(path: &Path) -> Option<ColorImage> {
    let mut reader = png::Decoder::new(BufReader::new(fs::File::open(path).ok()?))
        .read_info()
        .ok()?;
    let size = reader.output_buffer_size()?;
    if size > 16 << 20 {
        return None;
    }
    let mut buf = vec![0; size];
    let info = reader.next_frame(&mut buf).ok()?;
    if info.color_type != png::ColorType::Rgb || info.bit_depth != png::BitDepth::Eight {
        return None;
    }
    let (w, h) = (info.width as usize, info.height as usize);
    let mut preview = Vec::with_capacity(144 * 104 * 3);
    for y in 0..104 {
        for x in 0..144 {
            let p = ((y * h / 104) * w + x * w / 144) * 3;
            preview.extend_from_slice(&buf[p..p + 3]);
        }
    }
    Some(ColorImage::from_rgb([144, 104], &preview))
}
