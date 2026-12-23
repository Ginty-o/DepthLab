//! TX2 Lite direct Wi-Fi bench diagnostic. Never run unattended.
pub mod records;
use super::Session;
#[cfg(test)]
mod tests;
use crate::Result;

// Deliberately separate from Studio. Direct AP with an attending operator only.
use std::{
    fs::File,
    io::{ErrorKind, Read, Write},
    path::Path,
    time::{Duration, Instant},
};
const MS: fn(u64) -> Duration = Duration::from_millis;

fn idle(s: &mut Session) -> Result<()> {
    s.snapshot()?;
    if s.read::<1>(20)? != [0]
        || s.field(28, &[0])? != ZERO
        || s.read::<1>(51)? != [0]
        || s.read::<1>(29)? != [0]
        || s.read::<2>(26)? != [0, 0]
        || s.read::<1>(31)? != [1]
        || s.read::<3>(30)? != [0; 3]
    {
        return Err("Need dark full-frame idle".into());
    }
    Ok(())
}

struct Restore<'a> {
    s: &'a mut Session,
    reset: bool,
    done: bool,
}
impl Restore<'_> {
    fn stop(&mut self) -> Result<()> {
        let s = &mut self.s;
        let dark = s.set(29, &[0]);
        let _ = s.ctrl.set_read_timeout(Some(MS(5000)));
        let reset = if self.reset { s.set(28, &ZERO) } else { Ok(()) };
        let stop = s.set(26, &[0, 0]);
        let mode = s.read::<1>(29);
        if dark.is_err() || reset.is_err() || stop.is_err() || !matches!(mode, Ok([0])) {
            return Err("STOP unconfirmed. Power off the scanner now".into());
        }
        println!("laser_mode=0 camera_stop_ack=true");
        s.set(31, &[1])?;
        s.set(30, &[0, 0, 0])?;
        idle(s)?;
        self.done = true;
        Ok(())
    }
}
impl Drop for Restore<'_> {
    fn drop(&mut self) {
        if !self.done
            && let Err(e) = self.stop()
        {
            eprintln!("Power off scanner. Restore failed: {e}");
        }
    }
}
// Gate the one permitted transition on fresh dark records from this connection.
// Observing bytes (or an open socket) alone says nothing about the stream type.
#[derive(Default)]
struct DarkStream {
    consumed: usize,
    previous: Option<(u32, u32, Instant)>,
    count: usize,
    armed: bool,
}
impl DarkStream {
    fn check(&mut self, raw: &[u8]) -> Result<()> {
        use crate::trace::Header;
        if self.armed {
            return Ok(());
        }
        while raw.len() - self.consumed >= 64 {
            let b = &raw[self.consumed..];
            let h = Header::parse(&b[..64]).ok_or("unexpected preview header")?;
            let n = h.declared as usize;
            if !(4..=8 * 1024 * 1024).contains(&n) {
                return Err("unexpected record length".into());
            }
            if b.len() < n + 64 {
                break;
            }
            let body = &b[64..64 + n];
            if !body.ends_with(&[254, 1, 254, 1]) {
                return Err("preview trailer".into());
            }
            match (h.kind, h.sensor) {
                (4, 0) if n == 260 => {
                    let ticks = u32::from_be_bytes(b[12..16].try_into()?);
                    if let Some((id, prev, _)) = self.previous
                        && (h.frame.wrapping_sub(id) != 1 || ticks.wrapping_sub(prev) != 500)
                    {
                        return Err("preflight time gap".into());
                    }
                    for (part, (kind, sensor)) in
                        body[..256]
                            .chunks_exact(64)
                            .zip([(4, 0), (3, 0), (4, 16), (3, 16)])
                    {
                        let child = Header::parse(part).ok_or("dark record")?;
                        if (child.kind, child.sensor, child.declared, child.frame)
                            != (kind, sensor, 0, h.frame)
                            || part[12..16] != b[12..16]
                        {
                            return Err("unexpected dark record".into());
                        }
                    }
                    self.count += 1;
                    self.previous = Some((h.frame, ticks, Instant::now()));
                }
                (1 | 7, 0)
                    if body.starts_with(&[255, 216])
                        && body.ends_with(&[255, 217, 254, 1, 254, 1]) => {}
                _ => return Err("unexpected data before pulse".into()),
            }
            self.consumed += 64 + n;
        }
        Ok(())
    }
    fn arm(&mut self) -> Result<()> {
        if self.armed
            || self.count < 4
            || self
                .previous
                .is_none_or(|(_, _, last)| last.elapsed() >= MS(150))
        {
            return Err("missing or stale dark data".into());
        }
        self.armed = true;
        Ok(())
    }
}

type Monitor = std::sync::Mutex<DarkStream>;
fn collect(mut stream: std::net::TcpStream, monitor: &Monitor) -> Result<Vec<u8>> {
    let start = Instant::now();
    let mut buf = vec![0; 131072];
    let mut raw = vec![];
    let mut last = start;
    loop {
        match stream.read(&mut buf) {
            Ok(0) => return Err("data closed early".into()),
            Ok(n) => {
                last = Instant::now();
                raw.extend_from_slice(&buf[..n]);
                let mut state = monitor.lock().map_err(|_| "preview monitor failed")?;
                if let Err(e) = state.check(&raw) {
                    state.previous = None;
                    return Err(e);
                }
            }
            Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) => {
                if !raw.is_empty() && last.elapsed() >= MS(800) {
                    return Ok(raw);
                }
            }
            Err(e) => return Err(e.into()),
        }
        if raw.len() > 128 * 1024 * 1024 || start.elapsed() > MS(9000) {
            return Err("data missing or did not settle".into());
        }
    }
}
// E72's lower recorded profile only. No public raw setting, continuous
// mode, power adjustment, or retry. Mode zero before level and trigger reset.
const LOW: [u8; 3] = [0, 3, 32];
const ZERO: [u8; 3] = [0; 3];
fn preflight(s: &mut Session) -> Result<()> {
    let t = s.telemetry()?;
    t.validate()?;
    if t.mode != 0
        || t.elapsed > MS(100)
        || s.read::<1>(29)? != [0]
        || s.field(28, &[0])? != ZERO
        || s.read::<1>(31)? != [6]
        || s.read::<3>(30)? != [1, 0, 0]
        || s.field(17, &[8])? != [8, 0, 0, 195, 80]
        || s.read::<2>(26)? != [1, 0]
    {
        return Err("Scanner not in verified dark 20 Hz configuration".into());
    }
    Ok(())
}
fn pulse(s: &mut Session, monitor: &Monitor) -> Result<()> {
    preflight(s)?;
    monitor
        .lock()
        .map_err(|_| "preview monitor failed")?
        .arm()?;
    s.ctrl.set_read_timeout(Some(MS(150)))?;
    s.ctrl.set_write_timeout(Some(MS(150)))?;
    // All errors after this point return through the outer stop guard.
    // No console, file, data socket reads or image processing in this window.
    let start = Instant::now();
    let result = (|| -> Result<()> {
        s.set(28, &LOW)?;
        if s.field(28, &[0])? != LOW || s.read::<1>(29)? != [0] || start.elapsed() > MS(80) {
            return Err("Profile readback or latency failed".into());
        }
        s.set(29, &[1])?;
        if s.read::<1>(29)? != [1] {
            return Err("Mode readback failed".into());
        }
        std::thread::sleep(MS(250).saturating_sub(start.elapsed()));
        Ok(())
    })();
    let off = s.set(29, &[0]);
    let elapsed = start.elapsed();
    let zero = s.set(28, &ZERO);
    if off.is_err() || zero.is_err() || s.read::<1>(29)? != [0] || s.field(28, &[0])? != ZERO {
        return Err("Laser stop unconfirmed. Power off immediately".into());
    }
    s.ctrl.set_read_timeout(Some(MS(1500)))?;
    println!(
        "mode_off_ack_ms={} level_restored=true",
        elapsed.as_millis()
    );
    result?;
    s.snapshot()?;
    if elapsed > MS(400) {
        return Err("Delayed laser stop".into());
    }
    Ok(())
}

pub fn dark_trial(path: &Path) -> Result<()> {
    trial(path, false)
}
pub fn line_trial(path: &Path) -> Result<()> {
    if std::env::var("DL_ATTENDED").as_deref() != Ok("laser-wall-once") {
        return Err("Attended direct wall trial only".into());
    }
    trial(path, true)
}
fn trial(path: &Path, active: bool) -> Result<()> {
    let mut file = File::create_new(path)?;
    let mut s = Session::open(true)?;
    idle(&mut s)?;
    let data = s.data.as_ref().ok_or("missing data socket")?.try_clone()?;
    data.set_read_timeout(Some(MS(50)))?;
    s.dark()?;
    let mut guard = Restore {
        s: &mut s,
        reset: false,
        done: false,
    };
    let monitor = std::sync::Arc::new(Monitor::default());
    let progress = monitor.clone();
    let reader =
        std::thread::spawn(move || collect(data, &progress).map_err(|err| err.to_string()));
    let trial = (|| -> Result<()> {
        let s = &mut guard.s;
        s.set(17, &[8, 0, 0, 195, 80])?;
        s.set(31, &[6])?;
        s.set(30, &[1, 0, 0])?;
        let output = s.read::<1>(31)?;
        let grab = s.read::<3>(30)?;
        println!("output={output:?} grab={grab:?}");
        if output != [6] || grab != [1, 0, 0] || s.read::<1>(29)? != [0] {
            return Err("dark setup mismatch".into());
        }
        s.set(26, &[1, 1])?;
        s.set(18, &[8, 3, 32])?;
        s.set(19, &[8, 0, 150])?;
        println!(
            "camera clock={:?} level={:?} trigger={:?}",
            s.field(17, &[8])?,
            s.field(28, &[0])?,
            s.read::<2>(26)?
        );
        let start = Instant::now();
        while start.elapsed() < MS(950) {
            s.telemetry()?.validate()?;
            if reader.is_finished() || s.read::<1>(29)? != [0] {
                return Err("dark stream failed".into());
            }
            std::thread::sleep(MS(100));
        }
        if active {
            if reader.is_finished() {
                return Err("camera stalled".into());
            }
            guard.reset = true;
            pulse(s, &monitor)?;
            guard.reset = false;
        }
        std::thread::sleep(MS(450));
        Ok(())
    })();
    let stopped = guard.stop();
    if let Err(e) = stopped {
        eprintln!("Stop verification failed, power off. {e}");
        return Err(e);
    }
    let collected = reader.join();
    trial?;
    let raw = collected.map_err(|_| "data reader failed")??;
    println!("bytes={} quiet=true", raw.len());
    file.write_all(&raw)?;
    Ok(())
}

pub(super) fn status() -> Result<()> {
    let mut s = Session::open(true)?;
    s.snapshot()?;
    let [mode] = s.read::<1>(0x1d)?;
    println!("laser_mode={mode}");
    let level = s.field(0x1c, &[0])?;
    let [0, hi, lo] = level[..] else {
        return Err("laser level selector or length mismatch".into());
    };
    println!("laser_level_raw={}", u16::from_be_bytes([hi, lo]));
    println!(
        "output={} grab={:?}",
        s.read::<1>(0x1f)?[0],
        s.read::<3>(0x1e)?
    );
    println!("trigger={:?}", s.read::<2>(0x1a)?);
    Ok(())
}
