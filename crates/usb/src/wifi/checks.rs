//! Fixed comparison trials. No persistent writes. Raw device fields stay private.
use super::{Session, wire};
use crate::Result;
use std::{io::Write, path::Path, time::Duration};
impl Session {
    pub(super) fn field(&mut self, id: u8, p: &[u8]) -> Result<Vec<u8>> {
        self.seq += 1;
        self.exchange(&wire::message(Some(self.seq), 3, id, p))
    }
    fn compare(&mut self, dir: &Path) -> Result<()> {
        let [imu] = self.read::<1>(51)?;
        println!("imu={imu}");
        for sensor in [8, 16] {
            for id in [25, 24, 23, 22] {
                let b = self.field(id, &[sensor])?;
                let expected = if id == 22 { 9 } else { 5 };
                if b.len() != expected || b[0] != sensor {
                    return Err("camera selector or size".into());
                }
                let v: Vec<_> = b[1..]
                    .chunks_exact(2)
                    .map(|a| u16::from_be_bytes([a[0], a[1]]))
                    .collect();
                println!("sensor={sensor} property={id} native={v:?}");
            }
        }
        for (name, addr, n) in [
            ("calibration", 0xc0000u32, 140u32),
            ("time", 0xbff84, 12),
            ("board", 0xbffc8, 32),
            ("balance", 0xbffe8, 24),
        ] {
            let mut p = addr.to_be_bytes().to_vec();
            p.extend(n.to_be_bytes());
            let b = self.field(9, &p)?;
            if b.len() != n as usize {
                return Err(format!("{name} unexpected size {}", b.len()).into());
            }
            if name == "balance" {
                #[cfg(windows)]
                println!("saved={:?}", crate::white::decode(&b)?);
            } else {
                if b != std::fs::read(dir.join(name))? {
                    return Err(format!("{name} differs").into());
                }
                println!("{name} bytes={n} USB match");
            }
        }
        Ok(())
    }
}
pub fn compare(dir: &Path) -> Result<()> {
    let mut s = Session::open(true)?;
    s.snapshot()?;
    s.compare(dir)?;
    s.compare(dir)?;
    s.snapshot()
}
pub fn motion(path: &Path) -> Result<()> {
    let mut f = std::fs::File::create_new(path)?;
    let mut s = Session::open(true)?;
    s.snapshot()?;
    if s.read::<1>(51)? != [0] {
        return Err("IMU already on".into());
    }
    s.data
        .as_ref()
        .unwrap()
        .set_read_timeout(Some(Duration::from_millis(25)))?;
    let mut buf = Vec::new();
    s.receive(&mut buf, Duration::from_millis(250), false)?;
    if !buf.is_empty() {
        return Err("data before IMU".into());
    }
    let trial = (|| -> Result<()> {
        s.set(51, &[1])?;
        if s.read::<1>(51)? != [1] {
            return Err("IMU on readback".into());
        }
        s.receive(&mut buf, Duration::from_secs(2), true)
    })();
    s.set(51, &[0])
        .map_err(|e| format!("IMU off unconfirmed {e}"))?;
    if s.read::<1>(51)? != [0] {
        return Err("IMU off readback".into());
    }
    let n = buf.len();
    s.receive(&mut buf, Duration::from_millis(250), false)?;
    let mut tail = Vec::new();
    s.receive(&mut tail, Duration::from_millis(250), false)?;
    println!(
        "IMU off confirmed, active={n} drained={} late={}",
        buf.len() - n,
        tail.len()
    );
    f.write_all(&buf)?;
    trial?;
    s.snapshot()?;
    let report = super::images::replay(&buf[..], |_| Err("Unexpected image".into()))?;
    println!("{report:?}");
    if report.imu_samples < 1500 || n == 0 || !tail.is_empty() {
        return Err("IMU data unconfirmed".into());
    }
    Ok(())
}

/// Two observed stock sounds during an idle green indication. Release by passive timeout.
pub fn cues() -> Result<()> {
    signal(true)
}
pub fn indicator() -> Result<()> {
    signal(false)
}
fn signal(audio: bool) -> Result<()> {
    let mut s = Session::open(true)?;
    s.snapshot()?;
    for i in 0..7 {
        s.set(48, &[1, 0, 255, 1, 0, 0, 1, 0, 0])?;
        if audio && i == 1 {
            s.set(50, b"fail.pcm")?
        }
        if audio && i == 4 {
            s.set(50, b"ca.pcm")?
        }
        println!("slot={i} acknowledged");
        std::thread::sleep(Duration::from_secs(1));
    }
    drop(s);
    std::thread::sleep(Duration::from_secs(8));
    Session::open(false)?;
    Ok(())
}
