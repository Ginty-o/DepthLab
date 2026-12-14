//! Shared internal HID acknowledgement validation. Only fixed operations are exposed.
use crate::Result;
use hidapi::HidDevice;
pub(super) fn ack(id: u8, b: &[u8]) -> bool {
    let b = b.strip_prefix(&[48]).unwrap_or(b);
    b.starts_with(&[3, 16, id, 6, 0, 25 + id])
}
pub(super) fn send(h: &HidDevice, msg: &[u8]) -> Result<()> {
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
pub(crate) const WIRED: &[u8] = &[48, 3, 16, 5, 7, 0, 0, 31];
