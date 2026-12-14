use super::{Result, open_scanner};
use nusb::{
    MaybeFuture,
    transfer::{Bulk, In, TransferError},
};
use std::time::{Duration, Instant};

const INPUTS: [u8; 2] = [0x83, 0x84];
const LIMIT: usize = 32;

/// Both endpoints are polled concurrently. Keep only counts, never payloads.
pub fn listen(seconds: u64) -> Result<Vec<String>> {
    Ok(observe(seconds)?.0)
}
#[cfg(windows)]
pub(crate) fn quiet() -> Result<bool> {
    Ok(observe(1)?.1)
}
fn observe(seconds: u64) -> Result<(Vec<String>, bool)> {
    let duration = window(seconds)?;
    let device = open_scanner()?;
    let iface = device.claim_interface(2).wait()?;
    let mut endpoints = INPUTS
        .into_iter()
        .map(|ep| iface.endpoint::<Bulk, In>(ep))
        .collect::<std::result::Result<Vec<_>, _>>()?;
    let mut totals = [(0usize, 0usize); 2];
    for ep in &mut endpoints {
        let buf = ep.allocate(ep.max_packet_size() * 64);
        ep.submit(buf);
    }
    let start = Instant::now();
    while start.elapsed() < duration && endpoints.iter().any(|ep| ep.pending() > 0) {
        for (ep, (count, bytes)) in endpoints.iter_mut().zip(&mut totals) {
            if ep.pending() == 0 {
                continue;
            }
            if let Some(c) = ep.wait_next_complete(Duration::from_millis(10)) {
                c.status
                    .map_err(|e| format!("0x{:02x}: {e}", ep.endpoint_address()))?;
                *count += 1;
                *bytes += c.actual_len;
                if *count < LIMIT {
                    ep.submit(ep.allocate(ep.max_packet_size() * 64));
                }
            }
        }
    }
    let mut quiet = true;
    let mut lines = vec![format!(
        "Input window {:.2}s, limit {LIMIT} completions per endpoint",
        start.elapsed().as_secs_f64()
    )];
    for (ep, (count, bytes)) in endpoints.iter_mut().zip(totals) {
        let mut tail = 0;
        if ep.pending() > 0 {
            ep.cancel_all();
            let c = ep
                .wait_next_complete(Duration::from_secs(2))
                .ok_or("USB cancellation did not complete")?;
            match c.status {
                Ok(()) | Err(TransferError::Cancelled) => tail = c.actual_len,
                Err(e) => return Err(e.into()),
            }
        }
        quiet &= count == 0 && tail == 0;
        lines.push(format!(
            "0x{:02x}: {count} completions, {bytes} bytes, {tail} additional bytes during shutdown",
            ep.endpoint_address()
        ));
    }
    Ok((lines, quiet))
}
fn window(seconds: u64) -> Result<Duration> {
    if !(1..=30).contains(&seconds) {
        return Err("Choose 1 through 30 seconds".into());
    }
    Ok(Duration::from_secs(seconds))
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn bounded_window() {
        assert!(window(0).is_err());
        assert!(window(31).is_err());
        assert_eq!(window(30).unwrap().as_secs(), 30);
    }
    #[test]
    fn input_only() {
        assert!(INPUTS.iter().all(|ep| ep & 0x80 != 0));
    }
}
