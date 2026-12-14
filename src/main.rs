use nusb::MaybeFuture;
use std::{
    env,
    fs::{self, File},
    io::{Read, Seek, SeekFrom},
    path::{Path, PathBuf},
};
type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;
const W: usize = 640;
const H: usize = 512;
const SIZE: usize = W * H * 4;
const CHUNK: usize = 500;
fn usb() -> Result<()> {
    let mut found = false;
    for dev in nusb::list_devices()
        .wait()?
        .filter(|d| d.vendor_id() == 0x2207 && d.product_id() == 0x2001)
    {
        found = true;
        println!(
            "USB 2207:2001 candidate. Product: {:?}",
            dev.product_string()
        );
        if !dev
            .interfaces()
            .any(|i| i.interface_number() == 2 && i.class() == 255)
        {
            println!("Expected vendor interface 2 missing. Skipping.");
            continue;
        }
        let handle = dev.open().wait()?;
        let config = handle.active_configuration()?;
        for iface in config.interfaces().filter(|i| i.interface_number() == 2) {
            for alt in iface.alt_settings() {
                println!("Interface 2 class {:02x}", alt.class());
                for ep in alt.endpoints() {
                    println!(
                        "  0x{:02x} {:?} {:?}, max packet {} bytes",
                        ep.address(),
                        ep.direction(),
                        ep.transfer_type(),
                        ep.max_packet_size()
                    );
                }
            }
        }
    }
    if !found {
        println!("No USB 2207:2001 device present. Wi-Fi connections are separate.");
    }
    Ok(())
}
struct Recording {
    folder: PathBuf,
    count: usize,
}
fn chunk_bytes(count: usize, index: usize) -> usize {
    count.saturating_sub(index * CHUNK).min(CHUNK) * SIZE
}
fn value(b: &[u8]) -> f32 {
    f32::from_le_bytes([b[0], b[1], b[2], b[3]])
}
fn valid(v: f32) -> bool {
    v.is_finite() && v > 0.0
}
impl Recording {
    fn chunk(&self, i: usize) -> PathBuf {
        self.folder.join(format!("DepthImg_{i}.dat"))
    }
    fn open(dir: &Path) -> Result<Self> {
        let xml = fs::read_to_string(dir.join("scan.proj"))?;
        if xml.matches("<Count>").count() != 1
            || !xml.contains("<Path>frame0</Path>")
            || !xml.contains("<ScanMode>far</ScanMode>")
        {
            return Err(
                "Expected a finalized single frame0 IR Rapid project in the tested format".into(),
            );
        }
        let count: usize = xml
            .split_once("<Count>")
            .and_then(|(_, x)| x.split_once("</Count>"))
            .ok_or("Missing frame count")?
            .0
            .trim()
            .parse()?;
        if !(1..=10_000_000).contains(&count) {
            return Err("Bad frame count".into());
        }
        let r = Self {
            folder: dir.join("frame0"),
            count,
        };
        for i in 0..count.div_ceil(CHUNK) {
            if fs::metadata(r.chunk(i))?.len() != chunk_bytes(count, i) as u64 {
                return Err(
                    format!("Chunk {i} length mismatch. Check format and finish saving.").into(),
                );
            }
        }
        Ok(r)
    }
    fn audit(&self) -> Result<()> {
        let mut data = vec![0; SIZE];
        let mut total = 0u64;
        let mut empty = 0;
        for i in 0..self.count.div_ceil(CHUNK) {
            let mut f = File::open(self.chunk(i))?;
            for _ in 0..chunk_bytes(self.count, i) / SIZE {
                f.read_exact(&mut data)?;
                let n = data.chunks_exact(4).filter(|b| valid(value(b))).count();
                total += n as u64;
                empty += usize::from(n == 0);
            }
        }
        println!(
            "{} frames, {} chunks, {}x{}, {} positive finite samples, {} empty frames",
            self.count,
            self.count.div_ceil(CHUNK),
            W,
            H,
            total,
            empty
        );
        Ok(())
    }
    fn render(&self, idx: usize, out: &Path) -> Result<()> {
        if idx >= self.count {
            return Err("Index outside project".into());
        }
        let mut f = File::open(self.chunk(idx / CHUNK))?;
        f.seek(SeekFrom::Start(((idx % CHUNK) * SIZE) as u64))?;
        let mut buf = vec![0; SIZE];
        f.read_exact(&mut buf)?;
        let mut depths: Vec<_> = buf
            .chunks_exact(4)
            .map(value)
            .filter(|v| valid(*v))
            .collect();
        if depths.is_empty() {
            return Err("No positive finite values".into());
        }
        depths.sort_unstable_by(f32::total_cmp);
        let lo = depths[depths.len() / 100];
        let hi = depths[depths.len() * 99 / 100];
        let mut pixels = Vec::with_capacity(W * H * 3);
        for v in buf.chunks_exact(4).map(value) {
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
        let mut enc = png::Encoder::new(File::create_new(out)?, W as u32, H as u32);
        enc.set_color(png::ColorType::Rgb);
        enc.set_depth(png::BitDepth::Eight);
        let mut w = enc.write_header()?;
        w.write_image_data(&pixels)?;
        w.finish()?;
        println!("Frame {idx}, positive depth p01..p99 {lo:.2}..{hi:.2} (native units)");
        Ok(())
    }
}
fn main() -> Result<()> {
    let a: Vec<_> = env::args_os().collect();
    match (a.get(1).and_then(|x| x.to_str()), a.len()) {
        (Some("usb"), 2) => usb(),
        (Some("audit"), 3) => Recording::open(Path::new(&a[2]))?.audit(),
        (Some("frame"), 5) => Recording::open(Path::new(&a[2]))?.render(
            a[3].to_str().ok_or("Invalid index")?.parse()?,
            Path::new(&a[4]),
        ),
        _ => Err("Usage: depthlab usb | audit PROJECT | frame PROJECT INDEX NEW.png".into()),
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn chunks() {
        assert_eq!(chunk_bytes(1626, 3), 165150720);
        assert_eq!(chunk_bytes(500, 0), 655360000);
        assert_eq!(chunk_bytes(500, 1), 0);
    }
    #[test]
    fn samples() {
        assert_eq!(value(&[0, 0, 128, 63]), 1.0);
        for v in [0., -1., f32::NAN, f32::INFINITY] {
            assert!(!valid(v));
        }
    }
}
