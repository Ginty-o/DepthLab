//! Fixed, monitored three-second ambient trial on the direct AP.
use super::{Session, wire};
use crate::Result;
use std::{
    fs::File,
    io::{ErrorKind, Read, Write},
    path::Path,
    time::{Duration, Instant},
};
impl Session {
    fn set(&mut self, code: u8, args: &[u8]) -> Result<()> {
        self.seq += 1;
        let ack = self
            .exchange(&wire::message(Some(self.seq), 16, code, args))
            .map_err(|e| format!("control {code}: {e}"))?;
        if !ack.is_empty() {
            return Err("unexpected control acknowledgement".into());
        }
        Ok(())
    }
    fn dark(&mut self) -> Result<()> {
        for (id, p) in [(29, &[0u8][..]), (32, &[8, 0]), (32, &[16, 0]), (34, &[0])] {
            self.set(id, p)?
        }
        Ok(())
    }
    fn receive(&mut self, b: &mut Vec<u8>, span: Duration, watch: bool) -> Result<()> {
        let start = Instant::now();
        let mut next = Duration::from_millis(200);
        let mut buf = vec![0; 131072];
        while start.elapsed() < span {
            if watch && start.elapsed() >= next {
                self.snapshot()?;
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
    let mut out = File::create_new(path)?;
    let mut s = Session::open(true)?;
    s.snapshot()?;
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
    s.snapshot()?;
    let mut b = Vec::with_capacity(96 * 1024 * 1024);
    let trial = (|| -> Result<()> {
        s.set(26, &[1, 1])?;
        s.set(18, &[16, 11, 184])?;
        s.set(18, &[8, 7, 208])?;
        s.set(19, &[8, 1, 144])?;
        s.receive(&mut b, Duration::from_secs(3), true)
    })();
    let started = Instant::now();
    let stop = s.set(26, &[0, 0]);
    println!("active_bytes={}", b.len());
    if let Err(e) = stop {
        return Err(format!("STOP unconfirmed, power off scanner. {e}, trial={trial:?}").into());
    }
    println!("stop acknowledged ms={}", started.elapsed().as_millis());
    let active = b.len();
    s.receive(&mut b, Duration::from_millis(500), false)?;
    let mut tail = Vec::new();
    s.receive(&mut tail, Duration::from_millis(300), false)?;
    s.snapshot()?;
    println!("drained={} late_bytes={}", b.len() - active, tail.len());
    out.write_all(&b)?;
    trial?;
    let report = super::images::replay(&b[..], |_| Ok(()))?;
    println!("{report:?}");
    if report.stereo < 55 || report.missing != [0, 0] {
        return Err("wireless frame loss".into());
    }
    if active == 0 || !tail.is_empty() {
        return Err("missing or unsettled wireless images".into());
    }
    Ok(())
}
