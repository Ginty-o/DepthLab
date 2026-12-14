//! Descriptor inspection and explicit claim check. No vendor commands.
use nusb::MaybeFuture;
type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

pub fn inspect() -> Result<Vec<String>> {
    let mut lines = Vec::new();
    let mut found = false;
    for dev in nusb::list_devices()
        .wait()?
        .filter(|d| d.vendor_id() == 0x2207 && d.product_id() == 0x2001)
    {
        found = true;
        lines.push(format!(
            "USB 2207:2001 candidate. Product: {:?}",
            dev.product_string()
        ));
        if !dev
            .interfaces()
            .any(|i| i.interface_number() == 2 && i.class() == 255)
        {
            lines.push("Expected vendor interface 2 missing. Skipping.".into());
            continue;
        }
        let handle = dev.open().wait()?;
        let speed = handle
            .speed()
            .map_or_else(|| "unknown".to_owned(), |s| format!("{s:?}"));
        lines.push(format!("USB link speed: {speed}"));
        let config = handle.active_configuration()?;
        for iface in config.interfaces().filter(|i| i.interface_number() == 2) {
            for alt in iface.alt_settings() {
                lines.push(format!("Interface 2 class {:02x}", alt.class()));
                for ep in alt.endpoints() {
                    lines.push(format!(
                        "  0x{:02x} {:?} {:?}, max packet {} bytes",
                        ep.address(),
                        ep.direction(),
                        ep.transfer_type(),
                        ep.max_packet_size()
                    ));
                }
            }
        }
    }
    if !found {
        lines.push("No USB 2207:2001 device present. Wi-Fi connections are separate.".into());
    }
    Ok(lines)
}

/// Only run on an idle scanner. Drop both handles before returning.
pub fn check_claim() -> Result<()> {
    let mut matches = nusb::list_devices().wait()?.filter(|d| {
        d.vendor_id() == 0x2207
            && d.product_id() == 0x2001
            && d.product_string() == Some("Einstar2")
            && d.interfaces()
                .any(|i| i.interface_number() == 2 && i.class() == 0xff)
    });
    let dev = matches.next().ok_or("No matching EINSTAR 2 interface")?;
    if matches.next().is_some() {
        return Err("Multiple scanners detected. Connect just one.".into());
    }
    let device = dev.open().wait()?;
    let interface = device.claim_interface(2).wait()?;
    if interface.interface_number() != 2 {
        return Err("Unexpected interface".into());
    }
    drop(interface);
    drop(device);
    Ok(())
}
