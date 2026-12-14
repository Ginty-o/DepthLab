//! Sequential diagnostics via one handle. Host times include USB latency.
use super::Result;
use depthlab_usb::status::StatusClient;
use std::time::{Duration, Instant};

pub fn monitor() -> Result<()> {
    let mut client = StatusClient::open()?;
    println!(
        "elapsed_ms,channel,state_before,flags,current_raw,voltage_raw,cpu,girder,mono0,mono1,color,connect,battery,polarity,level,charge,usb_type,wifi_channel,wifi_quality,fan_blocked,mipi_error,gauge,state_after"
    );
    let started = Instant::now();
    for _ in 0..12 {
        let before = client.connection()?.0;
        let h = client.health()?;
        let after = client.connection()?.0;
        let values = [
            i64::from(before.channel),
            before.state.into(),
            h.init_flags.into(),
            h.battery_current_raw.into(),
            h.battery_voltage_raw.into(),
            h.cpu_temp.into(),
            h.girder_temp.into(),
            h.mono_temp[0].into(),
            h.mono_temp[1].into(),
            h.color_temp.into(),
            h.connect_status.into(),
            h.battery_status.into(),
            h.type_c_polarity.into(),
            h.power_size.into(),
            h.charge_status.into(),
            h.usb_type.into(),
            h.wifi_channel.into(),
            h.wifi_quality.into(),
            h.fan_blocked.into(),
            h.mipi_error.into(),
            h.gauge_status.into(),
            after.state.into(),
        ];
        println!(
            "{},{}",
            started.elapsed().as_millis(),
            values.map(|v| v.to_string()).join(",")
        );
        std::thread::sleep(Duration::from_secs(1));
    }
    Ok(())
}
