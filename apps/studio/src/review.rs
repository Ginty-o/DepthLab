//! Preview cache only. Measurements and exports must use the original packets.
use depthlab_usb::{
    Result, recording,
    session::{self, Event},
};
use std::{
    fs::File,
    io::{Cursor, Read, Seek},
    path::Path,
};
use zune_jpeg::{
    JpegDecoder,
    zune_core::{colorspace::ColorSpace, options::DecoderOptions},
};

pub struct View {
    pub id: u32,
    pub tick: u32,
    pub size: [usize; 2],
    pub pixels: Vec<u8>,
}
#[derive(Default)]
pub struct Take {
    pub cameras: [Vec<View>; 3],
    pub source: String,
    pub imu: usize,
    pub cpu: Option<i8>,
    pub fan: Option<u8>,
    pub timing: u64,
    pub tail: usize,
}
impl Take {
    fn plane(&mut self, k: usize, id: u32, tick: u32, w: usize, data: &[u8]) -> Result<()> {
        let h = data.len() / w;
        let size = [w / 4, h / 4];
        if self.cameras[k].len() >= 1300 {
            return Err("Review supports up to 1300 frames per camera".into());
        }
        let mut pixels = Vec::with_capacity(size[0] * size[1]);
        for y in (0..size[1]).rev() {
            let row = &data[(4 * y + 1) * w..(4 * y + 2) * w];
            pixels.extend(row.chunks_exact(4).rev().map(|p| p[1]));
        }
        self.cameras[k].push(View {
            id,
            tick,
            size,
            pixels,
        });
        Ok(())
    }
    fn usb(&mut self, f: recording::Frame<'_>) -> Result<()> {
        if f.channel == 2 {
            self.plane(2, f.id, f.ticks, 1920, &f.packet[64..64 + 1920 * 1200])
        } else {
            self.plane(f.channel, f.id, f.ticks, 1536, &f.packet[1536..1536 * 1264])
        }
    }
    fn event(&mut self, e: Event<'_>) -> Result<()> {
        match e {
            Event::Usb(f) => self.usb(f)?,
            Event::Cooling(c) => {
                self.cpu = Some(c[2] as i8);
                self.fan = Some(c[0]);
            }
            Event::Motion(_) => self.imu += 1,
            Event::Jpeg {
                stereo,
                id,
                ticks,
                jpeg,
            } => {
                let options = DecoderOptions::default().jpeg_set_out_colorspace(ColorSpace::Luma);
                let mut d = JpegDecoder::new_with_options(Cursor::new(jpeg), options);
                d.decode_headers()?;
                let info = d.info().ok_or("No JPEG header")?;
                let (w, h) = if stereo { (1536, 2528) } else { (1280, 800) };
                if (info.width as usize, info.height as usize) != (w, h) {
                    return Err("Unexpected JPEG dimensions".into());
                }
                let data = d.decode()?;
                if data.len() != w * h {
                    return Err("Unexpected JPEG plane".into());
                }
                if stereo {
                    let (a, b) = data.split_at(data.len() / 2);
                    self.plane(0, id, ticks, w, a)?;
                    self.plane(1, id, ticks, w, b)?;
                } else {
                    self.plane(2, id, ticks, w, &data)?;
                }
            }
        }
        Ok(())
    }
    pub fn open(path: &Path) -> Result<Self> {
        let mut file = File::open(path)?;
        let mut magic = [0; 8];
        file.read_exact(&mut magic)?;
        file.rewind()?;
        let mut t = Self::default();
        match &magic {
            b"DLFR0002" => {
                let report = session::replay(file, |_, e| t.event(e))?;
                report.verify()?;
                t.source = match report.link {
                    Some(
                        session::Link::Rapid | session::Link::RapidShort | session::Link::RapidFill,
                    ) => "USB Rapid",
                    Some(session::Link::Usb) => "USB",
                    _ => "Wi-Fi",
                }
                .into();
                t.timing = report.timing_outliers.iter().sum();
                t.tail = report.partial_bytes;
            }
            b"DLFR0001" => {
                let report = recording::replay(file, |f| t.usb(f))?;
                if report.missing != [0; 3]
                    || report.repeats_or_resets != [0; 3]
                    || report.queue_drops != [0; 3]
                {
                    return Err("Frame sequence incomplete".into());
                }
                t.source = "USB legacy".into();
                t.tail = report.partial_tail;
                t.timing = report.timing_outliers.iter().sum();
            }
            _ => return Err("Choose a DepthLab DLFR recording".into()),
        }
        if t.cameras.iter().any(Vec::is_empty) {
            return Err("Missing camera stream".into());
        }
        Ok(t)
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn rotation_and_size() {
        let mut t = Take::default();
        t.plane(0, 12, 1, 8, &(0..64).collect::<Vec<_>>()).unwrap();
        assert_eq!(t.cameras[0][0].pixels, [45, 41, 13, 9]);
    }
}
