//! Explicit bounded IMU A/B test. Never trigger a camera.
use crate::{Result, button::open_hid, control::send, open_scanner, status::StatusClient};
use nusb::{
    MaybeFuture,
    transfer::{Bulk, In},
};
use std::{
    io::Write,
    path::Path,
    time::{Duration, Instant},
};
pub(crate) const ON: &[u8] = &[48, 3, 16, 51, 6, 1, 77];
pub(crate) const OFF: &[u8] = &[48, 3, 16, 51, 6, 0, 76];
pub(crate) struct Reset<'a>(pub(crate) &'a hidapi::HidDevice, pub(crate) bool);
impl Drop for Reset<'_> {
    fn drop(&mut self) {
        if self.1 && send(self.0, OFF).is_err() {
            eprintln!("IMU restore unconfirmed. Check --modes before reuse.")
        }
    }
}
pub fn sample(path: &Path, extended: bool) -> Result<String> {
    {
        let mut client = StatusClient::open()?;
        if client.connection()?.0.state != 0 || client.imu_switch()? != 0 {
            return Err("Require idle device with IMU off".into());
        }
    }
    let dev = open_scanner()?;
    let iface = dev.claim_interface(2).wait()?;
    let mut ep = iface.endpoint::<Bulk, In>(0x84)?;
    let hid = open_hid()?;
    let mut file = std::fs::File::create_new(path)?;
    let mut records = Vec::new();
    ep.submit(ep.allocate(1024));
    if ep.wait_next_complete(Duration::from_millis(250)).is_some() {
        return Err("Unexpected IMU baseline activity".into());
    }
    let mut reset = Reset(&hid, true);
    send(&hid, ON)?;
    let t = Instant::now();
    let window = Duration::from_secs(if extended { 75 } else { 2 });
    while t.elapsed() < window && records.len() < 7000 {
        if let Some(c) = ep.wait_next_complete(Duration::from_millis(20)) {
            c.status?;
            records.push((t.elapsed().as_micros(), c.buffer[..c.actual_len].to_vec()));
            ep.submit(ep.allocate(1024));
        }
    }
    send(&hid, OFF)?;
    reset.1 = false;
    let mut tail = 0;
    while tail < 128 {
        if let Some(c) = ep.wait_next_complete(Duration::from_millis(150)) {
            c.status?;
            tail += 1;
            ep.submit(ep.allocate(1024));
        } else {
            break;
        }
    }
    ep.cancel_all();
    drop(reset);
    drop(hid);
    let restored = StatusClient::open()?.imu_switch()?;
    for (micros, data) in &records {
        file.write_all(&(*micros as u64).to_le_bytes())?;
        file.write_all(&(data.len() as u32).to_le_bytes())?;
        file.write_all(data)?;
    }
    if restored != 0 || tail == 128 {
        return Err("IMU did not settle".into());
    }
    Ok(format!(
        "IMU off/on/off, {} transfers, {} bytes, {} tail, switch readback {restored}",
        records.len(),
        records.iter().map(|r| r.1.len()).sum::<usize>(),
        tail
    ))
}
