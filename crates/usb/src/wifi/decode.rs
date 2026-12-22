//! Adapt the two JPEGs to the calibrated frame buffers used by Studio.
//! The recording always retains the original Wi-Fi bytes and transport ID.
use crate::{Result, recording::Frame};
use std::io::Cursor;
use zune_jpeg::{
    JpegDecoder,
    zune_core::{colorspace::ColorSpace, options::DecoderOptions},
};

pub fn frames(
    stereo: bool,
    id: u32,
    ticks: u32,
    jpeg: &[u8],
    mut send: impl FnMut(Frame<'_>) -> Result<()>,
) -> Result<()> {
    let (w, h, space) = if stereo {
        (1536, 2528, ColorSpace::Luma)
    } else {
        (1280, 800, ColorSpace::RGB)
    };
    let mut decoder = JpegDecoder::new_with_options(
        Cursor::new(jpeg),
        DecoderOptions::default().jpeg_set_out_colorspace(space),
    );
    decoder.decode_headers()?;
    let info = decoder.info().ok_or("missing wireless JPEG header")?;
    if (info.width as usize, info.height as usize) != (w, h) {
        return Err("unexpected wireless image dimensions".into());
    }
    let pixels = decoder.decode()?;
    if pixels.len() != w * h * if stereo { 1 } else { 3 } {
        return Err("invalid wireless plane size".into());
    }
    if stereo {
        for (channel, plane) in pixels.chunks_exact(1536 * 1264).enumerate() {
            send(Frame {
                channel,
                id,
                ticks,
                packet: plane,
            })?;
        }
    } else {
        let packet = texture(&pixels);
        send(Frame {
            channel: 2,
            id,
            ticks,
            packet: &packet,
        })?;
    }
    Ok(())
}

// The texture camera covers the same nominal 16:10 field. Expand to the
// calibration grid, preserving full-range luma and interleaved UV.
fn texture(pixels: &[u8]) -> Vec<u8> {
    const W: usize = 1920;
    const Y: usize = W * 1200;
    let mut data = vec![0; 64 + Y * 3 / 2];
    for y in 0..1200 {
        let row = ((2 * y + 1) / 3) * 1280;
        for x in 0..W {
            let i = 3 * (row + (2 * x + 1) / 3);
            let (r, g, b) = (pixels[i] as i32, pixels[i + 1] as i32, pixels[i + 2] as i32);
            data[64 + y * W + x] = ((77 * r + 150 * g + 29 * b + 128) >> 8) as u8;
            if (x | y) & 1 == 0 {
                let uv = 64 + Y + y / 2 * W + x;
                data[uv] = (128 + ((-43 * r - 85 * g + 128 * b + 128) >> 8)).clamp(0, 255) as u8;
                data[uv + 1] =
                    (128 + ((128 * r - 107 * g - 21 * b + 128) >> 8)).clamp(0, 255) as u8;
            }
        }
    }
    data
}

#[test]
fn texture_maps_both_corners_and_uv() {
    let mut src = vec![0; 1280 * 800 * 3];
    src[0] = 255;
    *src.last_mut().unwrap() = 255;
    let dst = texture(&src);
    assert_eq!(dst[64], 77);
    let uv = 64 + 1920 * 1200;
    assert_eq!(dst[uv - 1], 29);
    assert!(dst[uv] < 128 && dst[uv + 1] > 220);
    assert!(frames(true, 0, 0, &[0; 64], |_| unreachable!()).is_err());
}
