//! Monitored direct AP trials and streaming ambient sessions.
use super::{Session, wire};
use crate::Result;
use std::{
    fs::File,
    io::{ErrorKind, Read, Write},
    path::Path,
    time::{Duration, Instant},
};
impl Session {
    pub(super) fn set(&mut self, code: u8, args: &[u8]) -> Result<()> {
        self.seq += 1;
        let ack = self
            .exchange(&wire::message(Some(self.seq), 16, code, args))
            .map_err(|e| format!("control {code}: {e}"))?;
        if !ack.is_empty() {
            return Err("unexpected control acknowledgement".into());
        }
        Ok(())
    }
    pub(super) fn dark(&mut self) -> Result<()> {
        for (id, p) in [(29, &[0u8][..]), (32, &[8, 0]), (32, &[16, 0]), (34, &[0])] {
            self.set(id, p)?
        }
        Ok(())
    }
    pub(super) fn receive(&mut self, b: &mut Vec<u8>, span: Duration, watch: bool) -> Result<()> {
        self.receive_to(b, span, watch, None)
    }
    fn receive_to(
        &mut self,
        b: &mut Vec<u8>,
        span: Duration,
        watch: bool,
        w: Option<&crate::session::Writer>,
    ) -> Result<()> {
        let start = Instant::now();
        let mut next = Duration::from_millis(200);
        let mut buf = vec![0; 131072];
        while start.elapsed() < span {
            if watch && start.elapsed() >= next {
                self.snapshot_to(w)?;
                next = start.elapsed() + Duration::from_millis(200)
            }
            match self
                .data
                .as_mut()
                .ok_or("missing data socket")?
                .read(&mut buf)
            {
                Ok(0) => return Err("data socket closed".into()),
                Ok(n) => {
                    if let Some(w) = w {
                        w.push(1, &buf[..n])?;
                        continue;
                    }
                    if b.len() + n > 96 * 1024 * 1024 {
                        return Err("capture limit".into());
                    }
                    b.extend_from_slice(&buf[..n]);
                }
                Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) => {}
                Err(e) => return Err(e.into()),
            }
        }
        Ok(())
    }
}
pub fn ambient(path: &Path) -> Result<()> {
    capture(path, Trial::Ambient)
}
pub fn combined(path: &Path) -> Result<()> {
    capture(path, Trial::Combined)
}
#[derive(Clone, Copy, PartialEq)]
enum Trial {
    Ambient,
    Combined,
    White,
    Infrared,
}
pub fn white(path: &Path) -> Result<()> {
    capture(path, Trial::White)
}
pub fn infrared(path: &Path) -> Result<()> {
    capture(path, Trial::Infrared)
}
fn pulse(s: &mut Session, b: &mut Vec<u8>, mode: Trial) -> Result<()> {
    s.receive(b, Duration::from_millis(1200), true)?;
    s.snapshot()?;
    let white = mode == Trial::White;
    s.ctrl.set_read_timeout(Some(Duration::from_millis(500)))?;
    let start = Instant::now();
    let trial = (|| -> Result<()> {
        if white {
            s.set(33, &[16, 11, 184])?;
            s.set(32, &[16, 1])?;
        } else {
            s.set(36, &[0])?;
            s.set(34, &[1])?;
            s.set(35, &[1, 44])?;
        }
        s.receive(
            b,
            Duration::from_millis(370).saturating_sub(start.elapsed()),
            true,
        )
    })();
    let off = if white {
        s.set(32, &[16, 0])
    } else {
        s.set(34, &[0])
    };
    s.ctrl.set_read_timeout(Some(Duration::from_secs(5)))?;
    if let Err(e) = off {
        let _ = s.dark();
        return Err(format!("Light off unconfirmed, switch scanner off. {e}").into());
    }
    let elapsed = start.elapsed().as_millis();
    trial?;
    s.snapshot()?;
    writeln!(std::io::stdout().lock(), "pulse_off_ack_ms={elapsed}")?;
    s.receive(b, Duration::from_millis(1350), true)
}
fn capture(path: &Path, mode: Trial) -> Result<()> {
    run(Some(File::create_new(path)?), mode, 3, None)
}
pub(crate) fn sensors(seconds: u64, w: &crate::session::Writer) -> Result<()> {
    run(None, Trial::Combined, seconds, Some(w))
}
fn run(
    out: Option<File>,
    mode: Trial,
    seconds: u64,
    w: Option<&crate::session::Writer>,
) -> Result<()> {
    let imu = mode == Trial::Combined;

    let mut s = Session::open(true)?;
    s.snapshot_to(w)?;
    s.data
        .as_ref()
        .ok_or("no data")?
        .set_read_timeout(Some(Duration::from_millis(30)))?;
    s.ctrl.set_read_timeout(Some(Duration::from_secs(5)))?;
    s.set(26, &[0, 0])?;
    s.set(20, &[0])?;
    s.set(17, &[8, 0, 0, 195, 80])?;
    s.dark()?;
    s.set(36, &[0])?;
    s.set(31, &[1])?;
    s.set(30, &[1, 0, 0])?;
    s.snapshot_to(w)?;
    let mut b = Vec::new();
    if imu && s.read::<1>(51)? != [0] {
        return Err("IMU busy".into());
    }
    let trial = (|| -> Result<()> {
        if imu {
            s.set(51, &[1])?;
            if s.read::<1>(51)? != [1] {
                return Err("IMU on".into());
            }
        }
        s.set(26, &[1, 1])?;
        s.set(18, &[16, 11, 184])?;
        s.set(18, &[8, 7, 208])?;
        s.set(19, &[8, 1, 144])?;
        if matches!(mode, Trial::White | Trial::Infrared) {
            return pulse(&mut s, &mut b, mode);
        }
        if w.is_some() {
            return s.receive_to(&mut b, Duration::from_secs(seconds), true, w);
        }
        if imu {
            s.receive(&mut b, Duration::from_millis(750), true)?;
            let wb = s.field(129, &[16])?;
            if wb.len() != 4 || wb[0] != 16 {
                return Err("Unexpected balance".into());
            }
            writeln!(std::io::stdout().lock(), "live_rgb={:?}", &wb[1..])?;
            s.receive(&mut b, Duration::from_millis(2250), true)
        } else {
            s.receive(&mut b, Duration::from_secs(3), true)
        }
    })();

    let started = Instant::now();
    let stop = s.set(26, &[0, 0]);
    let stop_ms = started.elapsed().as_millis();
    let reset = if imu { s.set(51, &[0]) } else { Ok(()) };
    if w.is_none() {
        println!("active_bytes={}", b.len());
    }
    if let Err(e) = stop {
        return Err(format!("STOP unconfirmed, power off scanner. {e}, trial={trial:?}").into());
    }
    println!("stop acknowledged ms={stop_ms}");
    if imu {
        reset?;
        if s.read::<1>(51)? != [0] {
            return Err("IMU off unconfirmed".into());
        }
        println!("imu_off=true");
    }
    let active = b.len();
    s.receive_to(
        &mut b,
        Duration::from_millis(500),
        false,
        w.filter(|_| trial.is_ok()),
    )?;
    let mut tail = Vec::new();
    s.receive(&mut tail, Duration::from_millis(300), false)?;
    s.snapshot_to(w)?;
    if w.is_some() {
        trial?;
        if !tail.is_empty() {
            return Err("late bytes".into());
        }
        println!("late_bytes=0");
        return Ok(());
    }
    println!("drained={} late_bytes={}", b.len() - active, tail.len());
    out.ok_or("missing output")?.write_all(&b)?;
    trial?;
    let report = super::images::replay(&b[..], |_| Ok(()))?;
    println!("{report:?}");
    if imu && (report.imu_samples < 2300 || !report.covers_images()) {
        return Err("IMU does not cover full capture".into());
    }
    if report.stereo < 55 || report.missing != [0, 0] {
        return Err("wireless frame loss".into());
    }
    if active == 0 || !tail.is_empty() {
        return Err("missing or unsettled wireless images".into());
    }
    Ok(())
}
