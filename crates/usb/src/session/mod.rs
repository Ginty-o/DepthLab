//! DLFR0002. Record native reads without re-encoding or synchronizing by receipt time.
mod stream;
pub use stream::{
    parallel, parallel_take,
    prefix::{Prefix, inspect},
    survey,
};
mod packed;
mod spool;
mod storage;
pub use spool::BufferStatus;
/// Free bytes for a library, without opening the scanner.
pub fn free_space(path: &std::path::Path) -> std::io::Result<u64> {
    storage::available(path)
}
#[cfg(test)]
mod tests;
pub(crate) mod timeline;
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
    WirelessScan = 6,
}
impl Link {
    pub fn rapid(self) -> bool {
        matches!(
            self,
            Self::Rapid | Self::RapidShort | Self::RapidFill | Self::WirelessScan
        )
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
    write_buffered(link, seconds, path, Arc::default(), capture)
}
pub(crate) fn write_buffered(
    link: Link,
    seconds: u64,
    path: &Path,
    status: Arc<BufferStatus>,
    capture: impl FnOnce(&Writer) -> Result<()>,
) -> Result<Report> {
    let continuous = matches!(link, Link::RapidFill | Link::WirelessScan) && seconds == 0;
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
        let mut out = BufWriter::new(spool::Spool::new(file, &status));
        out.write_all(MAGIC)?;
        let mut pending = 0u64;
        let mut next = 0;
        let mut checkpoint = 0;
        for (i, b) in rx.into_iter().enumerate() {
            pending += b.data.len() as u64 + 30;
            put(&mut out, link, i as u64, b)?;
            if continuous && pending >= next {
                next = pending + (64 << 20);
                // Reserve space for the complete original even while compressed in RAM.
                out.flush()?;
                let owed = status.pending.load(Ordering::Relaxed);
                space.store(
                    storage::available(&folder)
                        .unwrap_or(0)
                        .saturating_sub(owed),
                    Ordering::Release,
                );
                if pending >= checkpoint && status.written.load(Ordering::Relaxed) > 0 {
                    out.get_ref().destination().sync_data()?;
                    checkpoint = pending + (512 << 20);
                }
            }
        }
        out.flush()?;
        out.get_mut().finish()?;
        out.get_ref().destination().sync_all()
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
    if link == Link::WirelessScan {
        // Every JPEG already passed the live decoder. Recheck the persisted
        // checksums, envelope and sensor timeline before publishing.
        survey(File::open(path)?, None, |_, _| Ok(()))
    } else {
        replay(File::open(path)?, |_, _| Ok(()))
    }
}
/// Host microseconds reflect observation of the final fragment. Only trust events after successful replay.
pub fn replay(input: impl Read, visit: impl FnMut(u64, Event<'_>) -> Result<()>) -> Result<Report> {
    indexed(input, visit, |_| Ok(()))
}
pub use stream::indexed;
