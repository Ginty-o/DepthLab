//! Bounded camera experiment from the E09 TX2 trace.
use crate::{Result, button::open_hid, open_scanner, trace::Header};
use hidapi::HidDevice;
use nusb::{
    MaybeFuture,
    transfer::{Bulk, In},
};
use std::{
    fs::File,
    io::Write,
    path::Path,
    time::{Duration, Instant},
};

const STOP: &[u8] = &[0x30, 3, 16, 26, 7, 0, 0, 52];
const START: &[u8] = &[0x30, 3, 16, 26, 7, 1, 1, 54];
const DARK: [&[u8]; 4] = [
    &[0x30, 3, 16, 29, 6, 0, 54],
    &[0x30, 3, 16, 32, 7, 8, 0, 66],
    &[0x30, 3, 16, 32, 7, 16, 0, 74],
    &[0x30, 3, 16, 34, 6, 0, 59],
];
fn ack(id: u8, b: &[u8]) -> bool {
    let b = b.strip_prefix(&[48]).unwrap_or(b);
    b.starts_with(&[3, 16, id, 6, 0, 25 + id])
}
fn send(h: &HidDevice, msg: &[u8]) -> Result<()> {
    let mut b = [0; 255];
    b[..msg.len()].copy_from_slice(msg);
    if !matches!(h.write(&b)?, 0 | 255) {
        return Err("Short control write".into());
    }
    let mut r = [0; 512];
    let n = h.read_timeout(&mut r, 3000)?;
    if !ack(msg[3], &r[..n]) {
        return Err(format!(
            "Unconfirmed command {:02x}, reply {:02x?}",
            msg[3],
            &r[..n.min(7)]
        )
        .into());
    }
    Ok(())
}
struct CameraPipe(nusb::Endpoint<Bulk, nusb::transfer::Out>, bool);
impl CameraPipe {
    fn set(&mut self, open: bool) -> Result<()> {
        let opcode = if open { 1 } else { 2 };
        let bytes = vec![0xa5, 0, opcode, 0, 0, 0, 1, 0, 0xa6 + opcode, 0x49];
        self.1 |= open;
        let c = self
            .0
            .transfer_blocking(bytes.into(), Duration::from_millis(500));
        c.status?;
        if c.actual_len != 10 {
            return Err("Short camera pipe write".into());
        }
        self.1 = open;
        Ok(())
    }
}
impl Drop for CameraPipe {
    fn drop(&mut self) {
        if self.1 && self.set(false).is_err() {
            eprintln!("Camera pipe close failed")
        }
    }
}
struct Stop<'a>(&'a HidDevice, bool);
impl Stop<'_> {
    fn finish(&mut self) -> Result<()> {
        send(self.0, STOP)?;
        self.1 = false;
        Ok(())
    }
}
impl Drop for Stop<'_> {
    fn drop(&mut self) {
        if self.1 && send(self.0, STOP).is_err() {
            eprintln!("Stop unconfirmed. Power off scanner.")
        }
    }
}
// Bound stale data on both sides of a capture. Drain only the observed image endpoint.
fn drain(ep: &mut nusb::Endpoint<Bulk, In>) -> Result<usize> {
    let start = Instant::now();
    let mut total = 0;
    loop {
        if ep.pending() == 0 {
            ep.submit(ep.allocate(256 * 1024));
        }
        if let Some(c) = ep.wait_next_complete(Duration::from_millis(200)) {
            c.status?;
            total += c.actual_len;
        } else {
            ep.cancel_all();
            while ep.pending() > 0 {
                let c = ep
                    .wait_next_complete(Duration::from_secs(1))
                    .ok_or("Drain cancellation timed out")?;
                match c.status {
                    Ok(()) | Err(nusb::transfer::TransferError::Cancelled) => total += c.actual_len,
                    Err(e) => return Err(e.into()),
                }
            }
            return Ok(total);
        }
        if total > 128 * 1024 * 1024 || start.elapsed() > Duration::from_secs(2) {
            return Err("Camera stream did not settle".into());
        }
    }
}
pub fn capture(dir: &Path) -> Result<Vec<String>> {
    let state = crate::status::StatusClient::open()?.connection()?.0;
    if state.channel != 0 || state.state != 0 {
        return Err("Scanner is not idle".into());
    }
    let dev = open_scanner()?;
    let iface = dev.claim_interface(2).wait()?;
    let mut eps = [
        iface.endpoint::<Bulk, In>(0x83)?,
        iface.endpoint::<Bulk, In>(0x84)?,
    ];
    let h = open_hid()?;
    std::fs::create_dir(dir)?;
    send(&h, &[48, 3, 16, 5, 7, 0, 0, 31])?;
    send(&h, STOP)?;
    send(&h, &[48, 3, 16, 20, 6, 0, 45])?;
    send(&h, &[48, 3, 16, 17, 10, 8, 0, 0, 195, 80, 73])?;
    for msg in DARK {
        send(&h, msg)?
    }
    send(&h, &[48, 3, 16, 18, 8, 16, 11, 184, 0])?;
    send(&h, &[48, 3, 16, 18, 8, 8, 7, 208, 12])?;
    let mut pipe = CameraPipe(iface.endpoint(2)?, false);
    pipe.set(false)?;
    std::thread::sleep(Duration::from_millis(100));
    let before = drain(&mut eps[0])?;
    pipe.set(true)?;
    const BLOCK: usize = 256 * 1024;
    const CAP: usize = 384 * BLOCK;
    let mut data = [Vec::with_capacity(CAP), Vec::with_capacity(CAP)];
    for ep in &mut eps {
        for _ in 0..4 {
            ep.submit(ep.allocate(BLOCK));
        }
    }
    let mut stop = Stop(&h, true);
    send(&h, START)?;
    let t = Instant::now();
    let mut sizes = [vec![], vec![]];
    while t.elapsed() < Duration::from_millis(2600) && data.iter().all(|d| d.len() <= CAP - BLOCK) {
        for (i, ep) in eps.iter_mut().enumerate() {
            if let Some(c) = ep.wait_next_complete(Duration::from_millis(1)) {
                c.status?;
                if sizes[i].len() < 12 {
                    sizes[i].push(c.actual_len)
                }
                data[i].extend_from_slice(&c.buffer[..c.actual_len]);
                ep.submit(ep.allocate(BLOCK));
            }
        }
    }
    let elapsed = t.elapsed();
    stop.finish()?;
    pipe.set(false)?;
    let after = drain(&mut eps[0])?;
    let mut out = vec![format!(
        "Camera trigger and stop acknowledged, read window {elapsed:?}, drained before/after {before}/{after} bytes"
    )];
    for (i, ep) in eps.iter_mut().enumerate() {
        ep.cancel_all();
        let d = &data[i];
        let name = format!("ep{:02x}.bin", ep.endpoint_address());
        File::create_new(dir.join(&name))?.write_all(d)?;
        out.push(format!(
            "{name}: {} bytes, first transfers {:?}",
            d.len(),
            sizes[i]
        ));
        for (off, h) in d
            .windows(64)
            .enumerate()
            .filter_map(|(i, b)| Some((i, Header::parse(b)?)))
            .take(10)
        {
            out.push(format!("{off}: {h:?}"));
        }
    }
    Ok(out)
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn fixed_reports() {
        for m in DARK.into_iter().chain([STOP, START]) {
            assert_eq!(m.len(), m[4] as usize + 1);
            assert_eq!(
                m[1..m.len() - 1]
                    .iter()
                    .fold(0u8, |a, b| a.wrapping_add(*b)),
                m[m.len() - 1]
            );
        }
        assert!(ack(26, &[3, 16, 26, 6, 0, 51]));
        assert!(!ack(26, &[3, 16, 26, 6, 1, 52]));
        assert!(!ack(26, &[3, 16, 26, 6, 0]));
    }
}
