//! RAM-first capture is explicitly volatile until Stop. Keep the exact byte
//! stream so all existing packet CRCs, frame IDs, and recovery checks survive.
use super::packed::Page;
use std::{
    collections::VecDeque,
    io::{self, Write},
    sync::atomic::{AtomicBool, AtomicU64, Ordering::Relaxed},
};

const PAGE: usize = 1 << 20;
#[derive(Default)]
pub struct BufferStatus {
    pub enabled: AtomicBool,
    pub resident: AtomicU64,
    pub pending: AtomicU64,
    pub written: AtomicU64,
    pub spilling: AtomicBool,
}

pub(super) struct Spool<'a, W> {
    dst: W,
    pages: VecDeque<Page>,
    tail: Vec<u8>,
    scratch: Vec<u8>,
    status: &'a BufferStatus,
    spill: bool,
    headroom: fn() -> bool,
}
impl<'a, W: Write> Spool<'a, W> {
    pub fn new(dst: W, status: &'a BufferStatus) -> Self {
        Self {
            dst,
            pages: VecDeque::new(),
            tail: vec![],
            scratch: vec![0; PAGE],
            status,
            spill: !status.enabled.load(Relaxed),
            headroom: super::storage::headroom,
        }
    }
    pub fn destination(&self) -> &W {
        &self.dst
    }
    fn direct(&mut self, data: &[u8]) -> io::Result<()> {
        self.dst.write_all(data)?;
        self.status.written.fetch_add(data.len() as u64, Relaxed);
        Ok(())
    }
    fn drain_page(&mut self) -> io::Result<()> {
        if let Some(p) = self.pages.front() {
            self.dst.write_all(p.bytes(&mut self.scratch)?)?;
            self.status.pending.fetch_sub(PAGE as u64, Relaxed);
            self.status.resident.fetch_sub(p.size() as u64, Relaxed);
            self.status.written.fetch_add(PAGE as u64, Relaxed);
            self.pages.pop_front();
        }
        Ok(())
    }
    pub fn finish(&mut self) -> io::Result<()> {
        while !self.pages.is_empty() {
            self.drain_page()?;
        }
        let tail = std::mem::take(&mut self.tail);
        self.direct(&tail)?;
        self.status.pending.store(0, Relaxed);
        self.dst.flush()
    }
}
impl<W: Write> Write for Spool<'_, W> {
    fn flush(&mut self) -> io::Result<()> {
        self.dst.flush()
    }
    fn write(&mut self, mut input: &[u8]) -> io::Result<usize> {
        let len = input.len();
        while !input.is_empty() {
            if self.spill && self.pages.is_empty() && self.tail.is_empty() {
                self.direct(input)?;
                break;
            }
            if self.tail.is_empty()
                && (!self.spill
                    && (!(self.headroom)()
                        || self.tail.try_reserve_exact(PAGE).is_err()
                        || self.pages.try_reserve(1).is_err()))
            {
                self.spill = true;
                self.status.spilling.store(true, Relaxed);
                if self.pages.is_empty() {
                    continue;
                }
            }
            // Under pressure replace the oldest pages incrementally rather
            // than blocking the USB thread for a full multi-GB save.
            if self.spill && self.tail.is_empty() {
                self.drain_page()?;
                self.drain_page()?;
                if self.pages.is_empty() {
                    continue;
                }
                self.tail
                    .try_reserve_exact(PAGE)
                    .map_err(|_| io::ErrorKind::OutOfMemory)?;
            }
            let n = (PAGE - self.tail.len()).min(input.len());
            self.tail.extend_from_slice(&input[..n]);
            self.status.pending.fetch_add(n as u64, Relaxed);
            input = &input[n..];
            if self.tail.len() == PAGE {
                let p = Page::new(std::mem::take(&mut self.tail));
                self.status.resident.fetch_add(p.size() as u64, Relaxed);
                self.pages.push_back(p);
            }
        }
        Ok(len)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn pressure_spills_fifo_inclusive_of_tail_and_stops_buffering() {
        let state = BufferStatus::default();
        state.enabled.store(true, Relaxed);
        let mut s = Spool::new(vec![], &state);
        s.headroom = || true;
        let raw: Vec<u8> = (0..(7 * PAGE + 301))
            .map(|i| ((i >> 4) % 255) as u8)
            .collect();
        for block in raw[..3 * PAGE].chunks(1751) {
            s.write_all(block).unwrap();
        }
        s.flush().unwrap();
        assert!(s.dst.is_empty());
        assert!(state.resident.load(Relaxed) < 2 * PAGE as u64);
        s.headroom = || false;
        for block in raw[3 * PAGE..].chunks(32457) {
            s.write_all(block).unwrap();
        }
        assert!(state.spilling.load(Relaxed));
        assert!(s.pages.is_empty());
        s.finish().unwrap();
        assert_eq!(s.dst, raw);
        assert_eq!(state.pending.load(Relaxed), 0);
        assert_eq!(state.resident.load(Relaxed), 0);
    }

    #[test]
    #[ignore = "requires a private take"]
    fn round_trip_entire_recording_in_memory() -> io::Result<()> {
        use std::io::Read;
        struct Compare(std::fs::File, Vec<u8>);
        impl Write for Compare {
            fn write(&mut self, s: &[u8]) -> io::Result<usize> {
                self.1.resize(s.len(), 0);
                self.0.read_exact(&mut self.1)?;
                assert!(s == self.1);
                Ok(s.len())
            }
            fn flush(&mut self) -> io::Result<()> {
                Ok(())
            }
        }
        let path = std::env::var_os("DEPTHLAB_BUFFER_TAKE").unwrap();
        let mut file = std::fs::File::open(&path)?;
        let status = BufferStatus::default();
        status.enabled.store(true, Relaxed);
        let mut s = Spool::new(Compare(std::fs::File::open(path)?, vec![]), &status);
        let start = std::time::Instant::now();
        let size = io::copy(&mut file, &mut s)?;
        let pending = status.pending.load(Relaxed);
        eprintln!(
            "{size} bytes buffered in {:?}, {pending} pending, {} resident, {} written",
            start.elapsed(),
            status.resident.load(Relaxed),
            status.written.load(Relaxed)
        );
        assert_eq!(pending + status.written.load(Relaxed), size);
        s.finish()?;
        assert_eq!(status.written.load(Relaxed), size);
        assert_eq!(status.resident.load(Relaxed), 0);
        assert_eq!(status.pending.load(Relaxed), 0);
        assert_eq!(size, file.metadata()?.len());
        Ok(())
    }

    #[test]
    fn sink_failure_is_not_reported_as_a_save() {
        let state = BufferStatus::default();
        state.enabled.store(true, Relaxed);
        let mut s = Spool::new(&mut [0u8; 0][..], &state);
        s.headroom = || true;
        s.write_all(&vec![7; PAGE + 1]).unwrap();
        assert!(s.finish().is_err());
        assert_eq!(state.pending.load(Relaxed), PAGE as u64 + 1);
        assert_eq!(state.written.load(Relaxed), 0);
    }

    #[test]
    #[ignore = "requires a private take"]
    fn benchmark_capture_buffer() -> io::Result<()> {
        use std::io::Read;
        let mut src = std::fs::File::open(std::env::var_os("DEPTHLAB_BUFFER_TAKE").unwrap())?;
        let mut raw = vec![0; PAGE];
        let mut unpacked = vec![0; PAGE];
        let (mut bytes, mut packed) = (0, 0);
        let (mut t, mut u) = (std::time::Duration::ZERO, std::time::Duration::ZERO);
        while src.read_exact(&mut raw).is_ok() {
            let now = std::time::Instant::now();
            let p = Page::new(raw.clone());
            t += now.elapsed();
            bytes += PAGE;
            packed += p.size();
            let now = std::time::Instant::now();
            let b = p.bytes(&mut unpacked)?;
            u += now.elapsed();
            assert!(raw.as_slice() == b);
        }
        eprintln!(
            "{} bytes, {} stored, {:.1} MiB/s encode {:.1} MiB/s decode",
            bytes,
            packed,
            bytes as f64 / PAGE as f64 / t.as_secs_f64(),
            bytes as f64 / PAGE as f64 / u.as_secs_f64()
        );
        Ok(())
    }
}
