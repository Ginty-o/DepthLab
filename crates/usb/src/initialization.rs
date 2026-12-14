//! No optical enable. Verify cleanup even after an acquisition or validation error.
use crate::{Result, listen, live, readiness, status::StatusClient};
use std::time::{Duration, Instant};
pub(crate) fn idle() -> Result<u128> {
    let t = Instant::now();
    let mut c = StatusClient::open()?;
    loop {
        let s = c.connection()?.0;
        if s.channel != 0 {
            return Err(format!("Expected channel 0, got {s:?}. Check wireless ownership.").into());
        }
        if s.state == 0 {
            return Ok(t.elapsed().as_millis());
        }
        if s.state != 1 || t.elapsed() >= Duration::from_secs(9) {
            return Err("Scanner did not settle".into());
        }
        std::thread::sleep(Duration::from_millis(200))
    }
}
pub fn check(interrupt: bool) -> Result<String> {
    let wait = idle()?;
    let result = live::probe(interrupt);
    let settle = shutdown().map_err(|e| format!("{e}, acquisition={:?}", result.as_ref().err()))?;
    finish(result?, interrupt, wait, settle)
}
pub(crate) fn shutdown() -> Result<u128> {
    let settle = idle();
    let quiet = listen::quiet();
    if !matches!(quiet, Ok(true)) || settle.is_err() {
        return Err(format!("Shutdown unverified: settle={settle:?}, quiet={quiet:?}").into());
    }
    settle
}
fn finish(burst: live::Burst, interrupt: bool, wait: u128, settle: u128) -> Result<String> {
    if burst.data[0].is_empty() || !burst.data[1].is_empty() {
        return Err("Unexpected input activity".into());
    }
    let verdict = if interrupt {
        if burst.data[0].len() > 256 * 1024 {
            return Err("Missed early stop".into());
        }
        "early_stop_verified".to_owned()
    } else {
        readiness::verify(&burst.data[0])?
    };
    Ok(format!(
        "{verdict} bytes={} drain_before={} drain_after={} wait_ms={wait} settle_ms={} quiet=true",
        burst.data[0].len(),
        burst.before,
        burst.after,
        settle
    ))
}

/// Explicit handoff only after ending the wireless session. Never trigger cameras here.
pub fn select_usb() -> Result<()> {
    let s = StatusClient::open()?.connection()?.0;
    if s.channel != 1 || s.state != 0 {
        return Err(format!("Expected idle channel 1, got {s:?}").into());
    }
    {
        let h = crate::button::open_hid()?;
        crate::control::send(&h, crate::control::WIRED)?;
    }
    let s = StatusClient::open()?.connection()?.0;
    println!("After wired request: {s:?}");
    idle()?;
    Ok(())
}
