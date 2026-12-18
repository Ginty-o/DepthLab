//! DLFR0002. Record native reads without re-encoding or synchronizing by receipt time.
mod storage;
/// Free bytes for a library, without opening the scanner.
pub fn free_space(path: &std::path::Path) -> std::io::Result<u64> {
    storage::available(path)
}
#[cfg(test)]
mod tests;
mod timeline;
use crate::Result;
use std::sync::{
    Arc,
    atomic::{AtomicU64, Ordering},
};
use std::{
    fs::File,
    io::{BufWriter, Read, Write},
    path::Path,
    sync::mpsc::sync_channel,
    time::Instant,
};
pub(crate) use storage::RESERVE;
pub use timeline::{Event, Index, Report};
const MAGIC: &[u8; 8] = b"DLFR0002";
const MAX: usize = 262144;
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Link {
    Usb = 1,
    Wifi = 2,
    Rapid = 3,
    RapidShort = 4,
    RapidFill = 5,
}
impl Link {
    pub fn rapid(self) -> bool {
        matches!(self, Self::Rapid | Self::RapidShort | Self::RapidFill)
    }
}
struct Block {
    kind: u8,
    us: u64,
    data: Vec<u8>,
}
fn put(w: &mut impl Write, link: Link, n: u64, b: Block) -> std::io::Result<()> {
    let mut bytes = vec![link as u8, b.kind];
    bytes.extend(n.to_le_bytes());
    bytes.extend(b.us.to_le_bytes());
    bytes.extend((b.data.len() as u32).to_le_bytes());
    bytes.extend(b.data);
    w.write_all(&bytes)?;
    w.write_all(&crate::recording::checksum(&bytes).to_le_bytes())
}
pub(crate) struct Writer {
    remaining: Arc<AtomicU64>,
    start: Instant,
    tx: std::sync::mpsc::SyncSender<Block>,
}
impl Writer {
    pub(crate) fn remaining(&self) -> u64 {
        self.remaining.load(Ordering::Acquire)
    }
    pub(crate) fn push(&self, kind: u8, data: &[u8]) -> Result<()> {
        if data.len() > MAX || data.is_empty() {
            return Err("invalid block size".into());
        }
        self.tx
            .try_send(Block {
                kind,
                us: self.start.elapsed().as_micros() as u64,
                data: data.to_vec(),
            })
            .map_err(|e| format!("recording stopped, input lost: {e}"))?;
        Ok(())
    }
    pub(crate) fn cooling(&self, t: u8, a: u8, h: &crate::health::Health) -> Result<()> {
        self.push(
            3,
            &[
                t,
                a,
                h.cpu_temp as u8,
                h.girder_temp as u8,
                h.mono_temp[0] as u8,
                h.mono_temp[1] as u8,
                h.color_temp as u8,
                h.fan_blocked,
                h.mipi_error,
                h.power_size,
            ],
        )
    }
}
#[cfg(windows)]
fn usb(seconds: u64, w: &Writer) -> Result<()> {
    use crate::{
        button::open_hid, camera::cooling_to, initialization as init, status::StatusClient,
    };
    init::idle()?;
    if StatusClient::open()?.imu_switch()? != 0 {
        return Err("IMU busy".into());
    }
    cooling_to(&open_hid()?, "before", Some(w))?;
    init::idle()?;
    let result = crate::live::sensors(seconds, w);
    init::shutdown().map_err(|e| format!("{e}, capture={result:?}"))?;
    if StatusClient::open()?.imu_switch()? != 0 {
        return Err("IMU off unconfirmed".into());
    }
    cooling_to(&open_hid()?, "after", Some(w))?;
    init::idle()?;
    result
}
/// Active ambient capture. Caller must ensure exclusive access and a monitored target.
pub fn record(link: Link, seconds: u64, path: &Path) -> Result<Report> {
    if !(2..=30).contains(&seconds) {
        return Err("expected 2..30 seconds".into());
    }
    if link.rapid() {
        return Err("use supervised depth recording".into());
    }
    write_session(link, seconds, path, |w| match link {
        #[cfg(windows)]
        Link::Usb => usb(seconds, w),
        #[cfg(not(windows))]
        Link::Usb => Err("USB capture requires Windows".into()),
        Link::Wifi => crate::wifi::sensors(seconds, w),
        _ => unreachable!(),
    })
}
pub(crate) fn write_session(
    link: Link,
    seconds: u64,
    path: &Path,
    capture: impl FnOnce(&Writer) -> Result<()>,
) -> Result<Report> {
    let continuous = link == Link::RapidFill && seconds == 0;
    let folder = path.parent().unwrap_or(Path::new(".")).to_owned();
    let remaining = Arc::new(AtomicU64::new(if continuous {
        let available = storage::available(&folder)?;
        if available < 2 * RESERVE {
            return Err("Need at least 6 GiB free for continuous capture".into());
        }
        available
    } else {
        u64::MAX
    }));
    let space = remaining.clone();
    let file = File::create_new(path)?;
    let (tx, rx) = sync_channel::<Block>(256);
    let worker = std::thread::spawn(move || -> std::io::Result<()> {
        let mut out = BufWriter::new(file);
        out.write_all(MAGIC)?;
        let mut pending = 0u64;
        let mut next = 0;
        let mut checkpoint = 0;
        for (i, b) in rx.into_iter().enumerate() {
            pending += b.data.len() as u64 + 30;
            put(&mut out, link, i as u64, b)?;
            if continuous && pending >= next {
                next = pending + (64 << 20);
                space.store(storage::available(&folder).unwrap_or(0), Ordering::Release);
                if pending >= checkpoint {
                    out.flush()?;
                    out.get_ref().sync_data()?;
                    checkpoint = pending + (512 << 20);
                }
            }
        }
        out.flush()?;
        out.get_ref().sync_all()
    });
    let w = Writer {
        remaining,
        start: Instant::now(),
        tx,
    };
    let result = capture(&w);
    if result.is_ok() {
        let _ = w.tx.send(Block {
            kind: 0,
            us: w.start.elapsed().as_micros() as u64,
            data: seconds.to_le_bytes().to_vec(),
        });
    }
    drop(w);
    let disk = worker.join().map_err(|_| "disk thread failed")?;
    result.map_err(|e| format!("{e}, disk={disk:?}"))?;
    disk?;
    replay(File::open(path)?, |_, _| Ok(()))
}
/// Host microseconds reflect observation of the final fragment. Only trust events after successful replay.
pub fn replay(input: impl Read, visit: impl FnMut(u64, Event<'_>) -> Result<()>) -> Result<Report> {
    indexed(input, visit, |_| Ok(()))
}
pub fn indexed(
    mut input: impl Read,
    mut visit: impl FnMut(u64, Event<'_>) -> Result<()>,
    mut index: impl FnMut(Index) -> Result<()>,
) -> Result<Report> {
    let mut magic = [0; 8];
    input.read_exact(&mut magic)?;
    if &magic != MAGIC {
        return Err("expected DLFR0002".into());
    }
    let mut state = timeline::State::default();
    let mut buf = vec![];
    let mut last = 0;
    let mut source = None;
    for n in 0u64.. {
        buf.resize(22, 0);
        input.read_exact(&mut buf)?;
        let link = match buf[0] {
            1 => Link::Usb,
            2 => Link::Wifi,
            3 => Link::Rapid,
            4 => Link::RapidShort,
            5 => Link::RapidFill,
            _ => return Err("invalid transport".into()),
        };
        let us = u64::from_le_bytes(buf[10..18].try_into()?);
        let len = u32::from_le_bytes(buf[18..22].try_into()?) as usize;
        if !(1..=MAX).contains(&len)
            || buf[2..10] != n.to_le_bytes()
            || us < last
            || *source.get_or_insert(link) != link
        {
            return Err("invalid block metadata".into());
        }
        last = us;
        buf.resize(22 + len, 0);
        input.read_exact(&mut buf[22..])?;
        let mut hash = [0; 8];
        input.read_exact(&mut hash)?;
        if hash != crate::recording::checksum(&buf).to_le_bytes() {
            return Err("block checksum".into());
        }
        let data = &buf[22..];
        if buf[1] == 0 {
            if input.read(&mut [0])? != 0 {
                return Err("trailing bytes".into());
            }
            return state.finish(link, u64::from_le_bytes(data.try_into()?), index);
        }
        state.feed(link, buf[1], data, us, &mut visit)?;
        state.drain_index(&mut index, false)?;
    }
    unreachable!()
}
