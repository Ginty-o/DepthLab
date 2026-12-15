//! DLFR v1. All records are whole TX2 packets. No fixed host transport or wall clock.
use crate::{Result, stream::layout};
use std::{
    fs::File,
    io::{BufWriter, Read, Write},
    path::Path,
    sync::mpsc::{SyncSender, TrySendError, sync_channel},
    thread,
};
const MAGIC: &[u8; 8] = b"DLFR0001";
const MAX: usize = 3_456_065;
#[derive(Debug, Default, Clone, PartialEq, Eq)]
pub struct Report {
    pub frames: [u64; 3],
    pub missing: [u64; 3],
    pub repeats_or_resets: [u64; 3],
    pub first_ticks: [Option<u32>; 3],
    pub timing_outliers: [u64; 3],
    pub bytes: u64,
    pub queue_drops: [u64; 3],
    pub partial_tail: usize,
}
#[derive(Default)]
struct Stats {
    report: Report,
    prev: [Option<(u32, u32)>; 3],
}
#[derive(Debug)]
pub struct Frame<'a> {
    pub channel: usize,
    pub id: u32,
    pub ticks: u32,
    pub packet: &'a [u8],
}
pub(crate) fn frame(b: &[u8]) -> Result<Frame<'_>> {
    if b.len() < 64 {
        return Err("Short header".into());
    }
    let (h, i, n, _) = layout(b)?;
    if b.len() != n {
        return Err("Invalid packet length".into());
    }
    Ok(Frame {
        channel: i,
        id: h.frame,
        ticks: u32::from_be_bytes(b[12..16].try_into()?),
        packet: b,
    })
}
impl Stats {
    fn observe(&mut self, f: &Frame<'_>) {
        let i = f.channel;
        let r = &mut self.report;
        if let Some((id, t)) = self.prev[i] {
            let delta = f.id.wrapping_sub(id);
            match delta {
                0 | 0x80000000.. => r.repeats_or_resets[i] += 1,
                1 => {
                    let dt = f.ticks.wrapping_sub(t);
                    if r.frames[i] == 1 {
                        r.first_ticks[i] = Some(dt)
                    }
                    if dt.abs_diff(500) > 1 {
                        r.timing_outliers[i] += 1
                    }
                }
                _ => r.missing[i] += u64::from(delta - 1),
            }
        }
        r.frames[i] += 1;
        r.bytes += f.packet.len() as u64;
        self.prev[i] = Some((f.id, f.ticks));
    }
}
pub(crate) fn checksum(b: &[u8]) -> u64 {
    b.iter().fold(0xcbf29ce484222325u64, |v, x| {
        (v ^ u64::from(*x)).wrapping_mul(0x100000001b3)
    })
}
fn write_frame(w: &mut impl Write, b: &[u8]) -> Result<()> {
    w.write_all(&(b.len() as u32).to_le_bytes())?;
    w.write_all(&checksum(b).to_le_bytes())?;
    w.write_all(b)?;
    Ok(())
}
fn end(w: &mut impl Write, r: &Report) -> Result<()> {
    w.write_all(&0u32.to_le_bytes())?;
    for n in [
        r.bytes,
        r.partial_tail as u64,
        r.queue_drops[0],
        r.queue_drops[1],
        r.queue_drops[2],
    ] {
        w.write_all(&n.to_le_bytes())?
    }
    w.flush()?;
    Ok(())
}
fn number<const N: usize>(r: &mut impl Read) -> Result<[u8; N]> {
    let mut b = [0; N];
    r.read_exact(&mut b)?;
    Ok(b)
}
/// Visits verified frames in capture order. Check final result before accepting the session.
pub fn replay(mut r: impl Read, mut visit: impl FnMut(Frame<'_>) -> Result<()>) -> Result<Report> {
    if &number::<8>(&mut r)? != MAGIC {
        return Err("Expected DLFR0001".into());
    }
    let mut stats = Stats::default();
    let mut b = Vec::new();
    loop {
        let n = u32::from_le_bytes(number(&mut r)?) as usize;
        if n == 0 {
            break;
        }
        if !(64..=MAX).contains(&n) {
            return Err("Invalid DLFR size".into());
        }
        let hash = u64::from_le_bytes(number(&mut r)?);
        b.resize(n, 0);
        r.read_exact(&mut b)?;
        if checksum(&b) != hash {
            return Err("Frame checksum mismatch".into());
        }
        let f = frame(&b)?;
        stats.observe(&f);
        visit(f)?;
    }
    let mut result = stats.report;
    if u64::from_le_bytes(number(&mut r)?) != result.bytes || result.bytes == 0 {
        return Err("Missing frames or invalid footer".into());
    }
    result.partial_tail = usize::try_from(u64::from_le_bytes(number(&mut r)?))?;
    for d in &mut result.queue_drops {
        *d = u64::from_le_bytes(number(&mut r)?)
    }
    if result.partial_tail >= MAX || r.read(&mut [0])? != 0 {
        return Err("Invalid recording tail".into());
    }
    Ok(result)
}
/// Reassemble fragmented full-frame USB or relay input. Never publish incomplete pixels.
#[derive(Default)]
pub struct Decoder {
    buf: Vec<u8>,
}
impl Decoder {
    pub fn push(&mut self, b: &[u8], mut visit: impl FnMut(Frame<'_>) -> Result<()>) -> Result<()> {
        for chunk in b.chunks(262144) {
            self.buf.extend_from_slice(chunk);
            while self.buf.len() >= 64 {
                let (_, _, n, _) = layout(&self.buf)?;
                if self.buf.len() < n {
                    break;
                }
                visit(frame(&self.buf[..n])?)?;
                self.buf.drain(..n);
            }
        }
        Ok(())
    }
    pub fn pending(&self) -> usize {
        self.buf.len()
    }
}
enum Message {
    Packet(Vec<u8>),
    Finish([u64; 3], usize),
}
pub struct Recorder {
    tx: Option<SyncSender<Message>>,
    worker: Option<thread::JoinHandle<std::result::Result<Report, String>>>,
    drops: [u64; 3],
}
fn enqueue(tx: &SyncSender<Message>, f: Frame<'_>, drops: &mut [u64; 3]) -> Result<()> {
    match tx.try_send(Message::Packet(f.packet.to_vec())) {
        Ok(()) => Ok(()),
        Err(TrySendError::Full(_)) => {
            drops[f.channel] += 1;
            Ok(())
        }
        Err(TrySendError::Disconnected(_)) => Err("Recorder disconnected".into()),
    }
}
impl Recorder {
    /// Create exclusively. A slow consumer drops whole incoming packets, never arbitrary bytes.
    pub fn create(path: &Path) -> Result<Self> {
        let file = File::create_new(path)?;
        let (tx, rx) = sync_channel(24);
        let worker = thread::spawn(move || {
            let run = || -> Result<Report> {
                let mut w = BufWriter::new(file);
                w.write_all(MAGIC)?;
                let mut stats = Stats::default();
                for msg in rx {
                    match msg {
                        Message::Packet(b) => {
                            stats.observe(&frame(&b)?);
                            write_frame(&mut w, &b)?;
                        }
                        Message::Finish(drops, tail) => {
                            if stats.report.bytes == 0 {
                                return Err("Empty capture".into());
                            }
                            stats.report.queue_drops = drops;
                            stats.report.partial_tail = tail;
                            end(&mut w, &stats.report)?;
                            w.get_ref().sync_all()?;
                            return Ok(stats.report);
                        }
                    }
                }
                Err("Incomplete recording".into())
            };
            run().map_err(|e| e.to_string())
        });
        Ok(Self {
            tx: Some(tx),
            worker: Some(worker),
            drops: [0; 3],
        })
    }
    pub fn submit(&mut self, f: Frame<'_>) -> Result<()> {
        enqueue(self.tx.as_ref().unwrap(), frame(f.packet)?, &mut self.drops)
    }
    pub fn finish(mut self, tail: usize) -> Result<Report> {
        if tail >= MAX {
            return Err("Invalid partial packet".into());
        }
        let _ = self
            .tx
            .take()
            .unwrap()
            .send(Message::Finish(self.drops, tail));
        Ok(self
            .worker
            .take()
            .unwrap()
            .join()
            .map_err(|_| "Recorder panicked")??)
    }
}
impl Drop for Recorder {
    fn drop(&mut self) {
        self.tx.take();
        if let Some(w) = self.worker.take() {
            let _ = w.join();
        }
    }
}
/// Import an existing raw stream. Offline import applies backpressure so no queue drops occur.
pub fn import(mut r: impl Read, path: &Path) -> Result<Report> {
    let mut w = BufWriter::new(File::create_new(path)?);
    w.write_all(MAGIC)?;
    let mut stats = Stats::default();
    let mut dec = Decoder::default();
    let mut b = vec![0; 262144];
    loop {
        let n = r.read(&mut b)?;
        if n == 0 {
            break;
        }
        dec.push(&b[..n], |f| {
            stats.observe(&f);
            write_frame(&mut w, f.packet)
        })?;
    }
    if stats.report.bytes == 0 {
        return Err("No complete packets".into());
    }
    stats.report.partial_tail = dec.pending();
    end(&mut w, &stats.report)?;
    Ok(stats.report)
}

#[cfg(test)]
mod tests {
    use super::*;
    fn packet(id: u32, t: u32) -> Vec<u8> {
        let mut b = vec![0; 1941504];
        b[..2].copy_from_slice(b"=@");
        b[4..8].copy_from_slice(&id.to_be_bytes());
        b[8..12].copy_from_slice(&1941441u32.to_be_bytes());
        b[12..16].copy_from_slice(&t.to_be_bytes());
        b[56..64].copy_from_slice(&[254, 1].repeat(4));
        b
    }
    #[test]
    fn gap_vs_jitter() {
        let mut s = Stats::default();
        for (id, t) in [(u32::MAX, 0), (0, 440), (2, 1440), (2, 1440), (1, 0)] {
            s.observe(&Frame {
                channel: 2,
                id,
                ticks: t,
                packet: &[],
            })
        }
        assert_eq!(s.report.missing[2], 1);
        assert_eq!(s.report.repeats_or_resets[2], 2);
        assert_eq!(s.report.timing_outliers[2], 1);
        assert_eq!(s.report.first_ticks[2], Some(440));
    }
    #[test]
    fn stalled_and_closed_sink() {
        let (tx, rx) = sync_channel(1);
        let mut lost = [0; 3];
        let b = packet(9, 500);
        for _ in 0..3 {
            enqueue(&tx, frame(&b).unwrap(), &mut lost).unwrap()
        }
        assert_eq!(lost, [2, 0, 0]);
        drop(rx);
        assert!(enqueue(&tx, frame(&b).unwrap(), &mut lost).is_err());
    }
    #[test]
    fn fragment_replay_and_corruption() {
        let b = packet(99, 987);
        let mut dec = Decoder::default();
        let mut v = MAGIC.to_vec();
        for part in b.chunks(7777) {
            dec.push(part, |f| write_frame(&mut v, f.packet)).unwrap()
        }
        assert_eq!(dec.pending(), 0);
        end(
            &mut v,
            &Report {
                bytes: b.len() as u64,
                ..Default::default()
            },
        )
        .unwrap();
        let report = replay(&v[..], |f| {
            assert_eq!(f.packet, b);
            Ok(())
        })
        .unwrap();
        assert_eq!(report.frames, [1, 0, 0]);
        assert!(replay(&v[..v.len() - 1], |_| Ok(())).is_err());
        v[130] ^= 1;
        assert!(replay(&v[..], |_| panic!("bad frame delivered")).is_err());
        assert!(replay(&b"DLFR0001xxxx"[..], |_| Ok(())).is_err());
    }
    #[test]
    fn transport_independent_round_trip() {
        struct Fake;
        impl crate::sdk::Acquisition for Fake {
            fn ambient(
                &mut self,
                _: u64,
                sink: &mut dyn FnMut(Frame<'_>) -> Result<()>,
            ) -> Result<usize> {
                for id in [1, 2, 4] {
                    sink(frame(&packet(id, id * 500))?)?
                }
                Ok(42)
            }
        }
        let path = std::env::temp_dir().join(format!(
            "dlfr-{}-{:?}.test",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        let a = crate::sdk::record(&mut Fake, 2, &path).unwrap();
        assert!(Recorder::create(&path).is_err());
        let b = replay(File::open(&path).unwrap(), |_| Ok(())).unwrap();
        std::fs::remove_file(path).unwrap();
        assert_eq!(a, b);
        assert_eq!(a.partial_tail, 42);
        assert_eq!(a.missing[0], 1);
    }
}
