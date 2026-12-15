//! Offline import for the observed EXStar Hub 2.1.0-14 IR Rapid layout.
pub mod calibration;
use depthlab_core::{DepthFrame, valid};
use std::{
    fs::{self, File},
    io::{Read, Seek, SeekFrom},
    path::{Path, PathBuf},
};
type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;
const W: usize = 640;
const H: usize = 512;
const SIZE: usize = W * H * 4;
const CHUNK: usize = 500;

#[derive(Debug)]
pub struct Audit {
    pub frames: usize,
    pub chunks: usize,
    pub positive: u64,
    pub empty: usize,
    pub width: usize,
    pub height: usize,
}
pub struct Recording {
    folder: PathBuf,
    count: usize,
}
fn chunk_bytes(count: usize, index: usize) -> usize {
    count.saturating_sub(index * CHUNK).min(CHUNK) * SIZE
}
fn value(b: &[u8]) -> f32 {
    f32::from_le_bytes([b[0], b[1], b[2], b[3]])
}

impl Recording {
    fn chunk(&self, i: usize) -> PathBuf {
        self.folder.join(format!("DepthImg_{i}.dat"))
    }
    pub fn open(dir: &Path) -> Result<Self> {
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
    pub fn audit(&self) -> Result<Audit> {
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

        Ok(Audit {
            frames: self.count,
            chunks: self.count.div_ceil(CHUNK),
            positive: total,
            empty,
            width: W,
            height: H,
        })
    }
    pub fn frame(&self, idx: usize) -> Result<DepthFrame> {
        if idx >= self.count {
            return Err("Index outside project".into());
        }
        let mut f = File::open(self.chunk(idx / CHUNK))?;
        f.seek(SeekFrom::Start(((idx % CHUNK) * SIZE) as u64))?;
        let mut buf = vec![0; SIZE];
        f.read_exact(&mut buf)?;

        DepthFrame::new(W as u32, H as u32, buf.chunks_exact(4).map(value).collect())
            .ok_or_else(|| "Invalid frame dimensions".into())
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
