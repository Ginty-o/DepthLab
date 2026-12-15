//! Incremental TX2 full-frame decoder. Retain one packet and one prior image per channel.
use crate::{Result, trace::Header};
const MAX: usize = 3_456_065;
#[derive(Default)]
struct Channel {
    report_timing: bool,
    last: Option<(u32, u32)>,
    count: u64,
    previous: Vec<u8>,
    mean: f64,
}
impl Channel {
    fn accept(&mut self, id: u32, tick: u32, pixels: &[u8]) -> Result<()> {
        if let Some((prev, t)) = self.last {
            let dt = tick.wrapping_sub(t);
            if id != prev.wrapping_add(1) || (!self.report_timing && !(499..=501).contains(&dt)) {
                return Err(format!("Frame discontinuity {prev}->{id}, ticks {dt}").into());
            }
            if pixels.iter().all(|p| *p == pixels[0]) || self.previous == pixels {
                return Err(format!("Flat or repeated frame {id}").into());
            }
        }
        self.last = Some((id, tick));
        self.count += 1;
        self.mean = pixels.iter().map(|&p| u64::from(p)).sum::<u64>() as f64 / pixels.len() as f64;
        self.previous.clear();
        self.previous.extend_from_slice(pixels);
        Ok(())
    }
}
pub(crate) fn layout(b: &[u8]) -> Result<(Header, usize, usize, usize)> {
    let h = Header::parse(&b[..64]).ok_or("Missing TX2 header at packet boundary")?;
    let (i, stride, len) = match (h.kind, h.sensor, h.declared) {
        (0, 0, 1941441) => (0, 1941504, 1536 * 1263),
        (0, 16, 1941440) => (1, 1941505, 1536 * 1263),
        (7, 0, 1) => (2, MAX, 1920 * 1200),
        _ => return Err("Unknown full-frame packet".into()),
    };
    Ok((h, i, stride, len))
}
#[derive(Default)]
pub struct Stream {
    buf: Vec<u8>,
    channels: [Channel; 3],
    pending: Option<(u32, u32)>,
    pairs: u64,
    bytes: u64,
}
impl Stream {
    pub(crate) fn recording() -> Self {
        let mut s = Self::default();
        s.channels[2].report_timing = true;
        s
    }
    pub fn push(&mut self, b: &[u8]) -> Result<()> {
        if b.len() > 262144 {
            return Err("Oversized transfer".into());
        }
        if self.buf.capacity() == 0 {
            self.buf.reserve_exact(MAX + 64 + 262144)
        }
        self.bytes += b.len() as u64;
        self.buf.extend_from_slice(b);
        while self.buf.len() >= 64 {
            let (h, i, stride, len) = layout(&self.buf)?;
            if self.buf.len() < stride + 64 {
                break;
            }
            layout(&self.buf[stride..])?;
            let tick = u32::from_be_bytes(self.buf[12..16].try_into()?);
            let start = crate::planes::pixel_start(i == 2);
            self.channels[i]
                .accept(h.frame, tick, &self.buf[start..start + len])
                .map_err(|e| format!("Stream {i}: {e}"))?;
            if i == 0 {
                if self.pending.replace((h.frame, tick)).is_some() {
                    return Err("Unpaired left frame".into());
                }
            } else if i == 1 {
                if self.pending.take() != Some((h.frame, tick)) {
                    return Err("Stereo ID or tick mismatch".into());
                }
                self.pairs += 1;
            }
            if self.pairs.abs_diff(self.channels[2].count) > 2 {
                return Err("Texture stream falling behind or ahead".into());
            }
            self.buf.drain(..stride);
        }
        Ok(())
    }
    pub(crate) fn texture_stats(&self) -> (u64, f64) {
        (self.channels[2].count, self.channels[2].mean)
    }
    pub fn summary(&self) -> String {
        let [a, b, y] = &self.channels;
        format!(
            "bytes={} pairs={} texture={} mean={:.2},{:.2},{:.2} retained_capacity={}",
            self.bytes,
            self.pairs,
            y.count,
            a.mean,
            b.mean,
            y.mean,
            self.buf.capacity()
                + self
                    .channels
                    .iter()
                    .map(|c| c.previous.capacity())
                    .sum::<usize>()
        )
    }
    pub fn pairs(&self) -> u64 {
        self.pairs
    }
    pub fn finish(&self, seconds: u64) -> Result<()> {
        if self.pairs < 5
            || self.pairs.abs_diff(self.channels[2].count) > 1
            || self.channels[0].count.abs_diff(seconds * 20) > 2
        {
            return Err(format!("Stream count check failed {}", self.summary()).into());
        }
        Ok(())
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    fn packet(i: usize, id: u32) -> Vec<u8> {
        let (sensor, size, decl) = [
            (0, 1941504, 1941441u32),
            (16, 1941505, 1941440),
            (0, MAX, 1),
        ][i];
        let mut p = vec![0; size];
        p[..4].copy_from_slice(&[61, 64, if i == 2 { 7 } else { 0 }, sensor]);
        p[4..8].copy_from_slice(&id.to_be_bytes());
        p[8..12].copy_from_slice(&decl.to_be_bytes());
        p[12..16].copy_from_slice(&(id * 500).to_be_bytes());
        p[56..64].copy_from_slice(&[254, 1, 254, 1, 254, 1, 254, 1]);
        p[if i == 2 { 64 } else { 1536 }] = id as u8;
        p
    }
    fn feed(s: &mut Stream, p: &[u8]) -> Result<()> {
        for part in p.chunks(123457) {
            s.push(part)?
        }
        Ok(())
    }
    #[test]
    fn fragmented_bounded() {
        let mut s = Stream::default();
        let mut capacity = 0;
        for id in 1..=20 {
            for i in 0..3 {
                feed(&mut s, &packet(i, id)).unwrap()
            }
            if id == 2 {
                capacity = s.buf.capacity()
            }
            if id > 2 {
                assert_eq!(s.buf.capacity(), capacity)
            }
        }
        s.push(&packet(0, 21)[..64]).unwrap();
        s.finish(1).unwrap();
        assert_eq!(s.pairs(), 20);
        assert_eq!(s.channels[2].count, 20);
        assert!(s.finish(3).is_err());
    }
    #[test]
    fn bad_pair_and_boundary() {
        let mut s = Stream::default();
        feed(&mut s, &packet(0, 1)).unwrap();
        feed(&mut s, &packet(1, 2)).unwrap();
        assert!(s.push(&packet(2, 1)[..64]).is_err());
        assert!(Stream::default().push(&[0; 64]).is_err());
    }
    #[test]
    fn hour_of_counters_and_faults() {
        let mut c = Channel::default();
        let (mut id, mut t) = (u32::MAX - 1000, u32::MAX - 5000);
        for i in 0..72000 {
            c.accept(id, t, &[0, 1, (i % 251) as u8]).unwrap();
            id = id.wrapping_add(1);
            t = t.wrapping_add(500);
        }
        assert_eq!(c.count, 72000);
        assert!(c.accept(id, t.wrapping_add(2), &[1, 2]).is_err());
        assert!(c.accept(id, t.wrapping_sub(2), &[1, 2]).is_err());
        assert!(c.accept(id, t.wrapping_add(1), &[1, 2]).is_ok());
    }
    #[test]
    fn transport_faults() {
        let mut s = Stream::default();
        assert!(s.push(&vec![0; 262145]).is_err());
        let mut s = Stream::default();
        feed(&mut s, &packet(0, 1)).unwrap();
        let mut b = packet(1, 1);
        b[15] ^= 1;
        feed(&mut s, &b).unwrap();
        assert!(s.push(&packet(2, 1)[..64]).is_err());
        let mut s = Stream::default();
        for id in 1..=3 {
            feed(&mut s, &packet(0, id)).unwrap();
            feed(&mut s, &packet(1, id)).unwrap();
        }
        assert!(s.push(&packet(0, 4)[..64]).is_err());
    }
    #[test]
    fn recording_distinguishes_jitter_from_loss() {
        let mut s = Stream::recording();
        let c = &mut s.channels[2];
        c.accept(1, 0, &[0, 1]).unwrap();
        c.accept(2, 440, &[1, 2]).unwrap();
        assert!(c.accept(4, 1440, &[3, 4]).is_err());
        let c = &mut s.channels[0];
        c.accept(1, 0, &[0, 1]).unwrap();
        assert!(c.accept(2, 440, &[1, 2]).is_err());
    }
    #[test]
    fn channel_integrity() {
        let mut c = Channel::default();
        c.accept(u32::MAX, u32::MAX, &[0, 0]).unwrap();
        c.accept(0, 499, &[1, 2]).unwrap();
        assert!(c.accept(2, 999, &[3, 4]).is_err());
        assert!(c.accept(1, 999, &[1, 2]).is_err());
        assert!(c.accept(1, 999, &[1, 1]).is_err());
        assert!(c.accept(1, 9999, &[2, 3]).is_err());
    }
}
