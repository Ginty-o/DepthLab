//! TX2 health payload. Raw codes only until cross-checked against independent indications.
#[derive(Debug, PartialEq, Eq)]
pub struct Health {
    pub init_flags: u8,
    pub battery_current_raw: i32,
    pub battery_voltage_raw: u32,
    pub cpu_temp: i8,
    pub girder_temp: i8,
    pub mono_temp: [i8; 2],
    pub color_temp: i8,
    pub connect_status: u8,
    pub battery_status: u8,
    pub type_c_polarity: u8,
    pub power_size: u8,
    pub charge_status: u8,
    pub usb_type: u8,
    pub wifi_channel: u8,
    pub wifi_quality: u8,
    pub fan_blocked: u8,
    pub mipi_error: u8,
    pub gauge_status: u8,
}
impl From<[u8; 25]> for Health {
    fn from(b: [u8; 25]) -> Self {
        Self {
            init_flags: b[0],
            battery_current_raw: i32::from_le_bytes([b[1], b[2], b[3], b[4]]),
            battery_voltage_raw: u32::from_le_bytes([b[5], b[6], b[7], b[8]]),
            cpu_temp: b[9] as i8,
            girder_temp: b[10] as i8,
            mono_temp: [b[11] as i8, b[12] as i8],
            color_temp: b[13] as i8,
            connect_status: b[14],
            battery_status: b[15],
            type_c_polarity: b[16],
            power_size: b[17],
            charge_status: b[18],
            usb_type: b[19],
            wifi_channel: b[20],
            wifi_quality: b[21],
            fan_blocked: b[22],
            mipi_error: b[23],
            gauge_status: b[24],
        }
    }
}
#[test]
fn preserves_codes_and_byte_order() {
    let h = Health::from([
        3, 254, 255, 255, 255, 0, 15, 0, 0, 255, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16,
    ]);
    assert_eq!(h.battery_current_raw, -2);
    assert_eq!(h.battery_voltage_raw, 3840);
    assert_eq!(
        [
            h.cpu_temp,
            h.girder_temp,
            h.mono_temp[0],
            h.mono_temp[1],
            h.color_temp
        ],
        [-1, 2, 3, 4, 5]
    );
    assert_eq!(
        [
            h.connect_status,
            h.battery_status,
            h.type_c_polarity,
            h.power_size,
            h.charge_status,
            h.usb_type,
            h.wifi_channel,
            h.wifi_quality,
            h.fan_blocked,
            h.mipi_error,
            h.gauge_status
        ],
        [6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16]
    );
}
