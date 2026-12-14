//! Only count reports from the observed scanner-specific HID collection.
//! Do not accept a keyboard, mouse or other generic input collection.
use crate::{Result, open_scanner};
use std::time::{Duration, Instant};

fn matches_scanner(vid: u16, pid: u16, interface: i32, page: u16, usage: u16) -> bool {
    (vid, pid, interface, page, usage) == (0x2207, 0x2001, 3, 0x00ff, 1)
}
pub fn check_button() -> Result<String> {
    let _scanner = open_scanner()?;

    let device = open_hid()?;
    count_reports(device)
}
pub(crate) fn open_hid() -> Result<hidapi::HidDevice> {
    let api = hidapi::HidApi::new()?;

    let mut candidates = api.device_list().filter(|d| {
        matches_scanner(
            d.vendor_id(),
            d.product_id(),
            d.interface_number(),
            d.usage_page(),
            d.usage(),
        )
    });
    let d = candidates
        .next()
        .ok_or("Expected scanner HID collection unavailable")?;
    if candidates.next().is_some() {
        return Err("Ambiguous scanner HID collection".into());
    }
    Ok(d.open_device(&api)?)
}
fn count_reports(device: hidapi::HidDevice) -> Result<String> {
    eprintln!("Scanner HID open. Counting reports for up to 60 seconds.");
    let mut buffer = [0u8; 1024];
    let mut reports = 0;
    let mut bytes = 0;
    let start = Instant::now();
    while start.elapsed() < Duration::from_secs(60) && reports < 64 {
        let n = device.read_timeout(&mut buffer, 250)?;
        if n > 0 {
            reports += 1;
            bytes += n;
        }
    }
    Ok(format!(
        "Scanner HID: {reports} reports, {bytes} bytes over {:.2}s",
        start.elapsed().as_secs_f64()
    ))
}

#[test]
fn rejects_unrelated_collections() {
    assert!(matches_scanner(0x2207, 0x2001, 3, 0xff, 1));
    assert!(!matches_scanner(0x2207, 0x2001, 3, 1, 6));
    assert!(!matches_scanner(0x2207, 0x2001, 2, 0xff, 1));
}
