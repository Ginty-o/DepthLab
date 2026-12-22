//! Fixed operations from TX2 logs and plugin field mappings. No generic report sender.
use crate::{Result, button::open_hid, open_scanner};
use std::time::{Duration, Instant};

#[derive(Debug)]
struct DeviceStatus(u8);
impl std::fmt::Display for DeviceStatus {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "Device returned status {}", self.0)
    }
}
impl std::error::Error for DeviceStatus {}

#[derive(Debug, PartialEq)]
pub struct Connection {
    pub channel: u8,
    pub state: u8,
}

#[derive(Clone, Copy)]
enum Sensor {
    A = 8,
    B = 16,
}
#[derive(Clone, Copy)]
enum Property {
    Period = 0x16,
    Exposure = 0x17,
    Gain = 0x18,
    Size = 0x19,
}
#[derive(Clone, Copy)]
enum Query {
    Firmware,
    Calibration,
    CalTime,
    Board,
    SavedWhite,
    WhiteBalance,
    FanTarget,
    FanActual,
    Connection,
    Camera(Sensor, Property),
    Health,
    Keys,
    Imu,
    Mode,
}
impl Query {
    fn code(self) -> u8 {
        match self {
            Self::Firmware => 0,
            Self::Calibration | Self::CalTime | Self::Board | Self::SavedWhite => 9,
            Self::WhiteBalance => 0x81,
            Self::FanTarget => 0x50,
            Self::FanActual => 0x51,
            Self::Connection => 5,
            Self::Health => 4,
            Self::Keys => 7,
            Self::Imu => 0x33,
            Self::Mode => 0x14,
            Self::Camera(_, p) => p as u8,
        }
    }
    fn sensor(self) -> Option<u8> {
        match self {
            Self::Firmware
            | Self::Calibration
            | Self::CalTime
            | Self::Board
            | Self::SavedWhite
            | Self::FanTarget
            | Self::FanActual
            | Self::Connection
            | Self::Health
            | Self::Keys
            | Self::Imu
            | Self::Mode => None,
            Self::WhiteBalance => Some(Sensor::B as u8),
            Self::Camera(s, _) => Some(s as u8),
        }
    }
    fn report(self) -> [u8; 255] {
        let mut b = [0; 255];
        let field: Option<(u32, u32)> = match self {
            Self::Calibration => Some((0xc0000, 140)),
            Self::CalTime => Some((0xbff84, 12)),
            Self::Board => Some((0xbffc8, 32)),
            _ => None,
        };
        if let Some((offset, size)) = field {
            b[..5].copy_from_slice(&[48, 3, 3, 9, 13]);
            b[5..9].copy_from_slice(&offset.to_be_bytes());
            b[9..13].copy_from_slice(&size.to_be_bytes());
            b[13] = sum(&b[1..13]);
            return b;
        }
        if matches!(self, Self::SavedWhite) {
            // EXStar fixed 24-byte white balance field only.
            b[..14].copy_from_slice(&[48, 3, 3, 9, 13, 0, 11, 255, 232, 0, 0, 0, 24, 38]);
            return b;
        }
        let len = if self.sensor().is_some() { 6 } else { 5 };
        b[..6].copy_from_slice(&[
            0x30,
            3,
            3,
            self.code(),
            len as u8,
            self.sensor().unwrap_or_default(),
        ]);
        b[len] = sum(&b[1..len]);
        b
    }
    fn decode(self, buf: &[u8]) -> Result<Vec<u8>> {
        let b = buf.strip_prefix(&[0x30]).unwrap_or(buf);
        if b.len() < 6 || b[..3] != [3, 3, self.code()] {
            return Err("Unexpected HID reply header".into());
        }
        let len = b[3] as usize;
        if len < 6 || len > b.len() || sum(&b[..len - 1]) != b[len - 1] {
            return Err("Invalid HID reply length or checksum".into());
        }
        if b[4] != 0 {
            return Err(DeviceStatus(b[4]).into());
        }
        let data = &b[5..len - 1];

        let expected = match self {
            Self::Firmware => 37,
            Self::Calibration => 140,
            Self::CalTime => 12,
            Self::Board => 32,
            Self::SavedWhite => 24,
            Self::WhiteBalance => 4,
            Self::Connection => 2,
            Self::Keys => 3,
            Self::FanTarget | Self::FanActual | Self::Imu | Self::Mode => 1,
            Self::Health => 25,
            Self::Camera(_, Property::Period) => 9,
            Self::Camera(..) => 5,
        };
        if data.len() != expected || self.sensor().is_some_and(|s| data[0] != s) {
            return Err("Unexpected response shape or sensor".into());
        }
        Ok(data.to_vec())
    }
    fn request(self, h: &hidapi::HidDevice) -> Result<Vec<u8>> {
        let report = self.report();
        let sent = h.write(&report)?;
        // Windows native HID may complete synchronously with a zero count. Always require a matching reply.
        if sent != 0 && sent != report.len() {
            return Err("Short HID request".into());
        }
        let mut buf = [0; 512];
        let n = h.read_timeout(&mut buf, 1000)?;
        if n == 0 {
            return Err("Status query timed out".into());
        }

        self.decode(&buf[..n])
    }
}
pub(crate) fn read_keys(h: &hidapi::HidDevice) -> Result<[u8; 3]> {
    Query::Keys
        .request(h)?
        .try_into()
        .map_err(|_| "Unexpected key size".into())
}
pub(crate) fn read_white_balance(hid: &hidapi::HidDevice) -> Result<[u8; 3]> {
    let data = Query::WhiteBalance.request(hid)?;
    Ok([data[1], data[2], data[3]])
}
pub(crate) fn wb_stage(hid: &hidapi::HidDevice, stage: &str) -> Result<()> {
    match read_white_balance(hid) {
        Ok(rgb) => println!("wb_stage={stage} rgb={rgb:?}"),
        Err(e) if matches!(e.downcast_ref::<DeviceStatus>(), Some(DeviceStatus(252))) => {
            println!("wb_stage={stage} status=252")
        }
        Err(e) => return Err(e),
    }
    Ok(())
}
fn sum(bytes: &[u8]) -> u8 {
    bytes.iter().fold(0u8, |a, b| a.wrapping_add(*b))
}
/// Exclusive owner of this client's request/response sequence. No session or imaging controls.
pub struct StatusClient {
    hid: hidapi::HidDevice,
    _device: nusb::Device,
}
impl StatusClient {
    pub fn open() -> Result<Self> {
        let dev = open_scanner()?;
        Ok(Self {
            hid: open_hid()?,
            _device: dev,
        })
    }
    pub(crate) fn into_parts(self) -> (nusb::Device, hidapi::HidDevice) {
        (self._device, self.hid)
    }
    pub fn connection(&mut self) -> Result<(Connection, Duration)> {
        let start = Instant::now();
        let data = Query::Connection.request(&self.hid)?;
        Ok((parse_state(&data), start.elapsed()))
    }

    /// For a verified Studio owner only. The firmware reverts to waiting
    /// when these reports cease. Do not take over a wireless channel.
    pub fn connected(&mut self, chirp: bool) -> Result<()> {
        let s = self.connection()?.0;
        if s.channel != 0 || s.state > 1 {
            return Err("USB scanner no longer available".into());
        }
        if chirp {
            crate::control::send(&self.hid, CALIBRATION_CUE)?;
        }
        crate::control::send(&self.hid, crate::indicator::GREEN)
    }
    /// One stock scanner sound. No volume changes or user-supplied filenames.
    pub fn cue(&mut self, name: &str) -> Result<()> {
        let bytes: &[u8] = match name {
            "calibration" => CALIBRATION_CUE,
            "failure" => FAILURE_CUE,
            _ => return Err("Expected calibration or failure".into()),
        };
        if self.connection()?.0
            != (Connection {
                channel: 0,
                state: 0,
            })
        {
            return Err("Idle USB required".into());
        }
        crate::control::send(&self.hid, bytes)
    }
    pub fn imu_switch(&mut self) -> Result<u8> {
        Ok(Query::Imu.request(&self.hid)?[0])
    }
    pub fn camera_mode(&mut self) -> Result<u8> {
        Ok(Query::Mode.request(&self.hid)?[0])
    }
    /// Live texture RGB register bytes, distinct from the saved floating-point gains.
    pub fn white_balance(&mut self) -> Result<[u8; 3]> {
        read_white_balance(&self.hid)
    }
    /// E49 fixed reads only. Keep board data private.
    pub fn calibration_info(&mut self) -> Result<(String, [Vec<u8>; 3])> {
        if self.connection()?.0
            != (Connection {
                channel: 0,
                state: 0,
            })
        {
            return Err("Idle USB required".into());
        }
        let fw = String::from_utf8(Query::Firmware.request(&self.hid)?)?;
        if !fw.contains("_V1.71_") {
            return Err("Unverified firmware".into());
        }
        let mut fields = [vec![], vec![], vec![]];
        for (field, q) in fields
            .iter_mut()
            .zip([Query::Calibration, Query::CalTime, Query::Board])
        {
            *field = q.request(&self.hid)?;
            if q.request(&self.hid)? != *field {
                return Err("Inconsistent calibration reads".into());
            }
        }
        Ok((fw, fields))
    }
    pub fn saved_white_balance(&mut self) -> Result<[f32; 4]> {
        crate::white::decode(&Query::SavedWhite.request(&self.hid)?)
    }
    pub fn fan(&mut self) -> Result<(u8, u8)> {
        Ok((
            Query::FanTarget.request(&self.hid)?[0],
            Query::FanActual.request(&self.hid)?[0],
        ))
    }
    pub fn health(&mut self) -> Result<crate::health::Health> {
        let payload: [u8; 25] = Query::Health
            .request(&self.hid)?
            .try_into()
            .map_err(|_| "Unexpected health size")?;
        Ok(payload.into())
    }
    pub fn keys(&mut self) -> Result<[u8; 3]> {
        read_keys(&self.hid)
    }
    pub fn camera_ranges(&mut self) -> Result<Vec<CameraRanges>> {
        [Sensor::A, Sensor::B]
            .into_iter()
            .map(|sensor| {
                let read = |property| Query::Camera(sensor, property).request(&self.hid);
                let gain = read(Property::Gain)?;
                let exposure = read(Property::Exposure)?;
                let period = read(Property::Period)?;
                Ok(CameraRanges {
                    selector: sensor as u8,
                    gain: range(&gain[1..5])?,
                    exposure: range(&exposure[1..5])?,
                    usb_period: range(&period[1..5])?,
                    wifi_period: range(&period[5..9])?,
                })
            })
            .collect()
    }
    pub fn camera_limits(&mut self) -> Result<[(u16, u16); 2]> {
        let mut dims = [(0, 0); 2];
        for (i, q) in [
            Query::Camera(Sensor::A, Property::Size),
            Query::Camera(Sensor::B, Property::Size),
        ]
        .into_iter()
        .enumerate()
        {
            let data = q.request(&self.hid)?;
            dims[i] = (
                u16::from_be_bytes([data[1], data[2]]),
                u16::from_be_bytes([data[3], data[4]]),
            );
        }
        Ok(dims)
    }
}

pub use crate::sdk::CameraRanges;
fn range(b: &[u8]) -> Result<std::ops::RangeInclusive<u16>> {
    let [a, b, c, d] = *b else {
        return Err("Invalid range length".into());
    };
    let max = u16::from_be_bytes([a, b]);
    let min = u16::from_be_bytes([c, d]);
    if min > max {
        return Err("Inverted range".into());
    }
    Ok(min..=max)
}
fn parse_state(data: &[u8]) -> Connection {
    // Paired log entries label [1,0] as deviceConnectStatus 1 and deviceChannel 0.
    Connection {
        channel: data[1],
        state: data[0],
    }
}

pub(crate) const FAILURE_CUE: &[u8] = b"\x30\x03\x10\x32\x0dfail.pcm\x5c";
pub(crate) const CALIBRATION_CUE: &[u8] = b"\x30\x03\x10\x32\x0bca.pcm\x82";
pub(crate) fn cooling_snapshot(h: &hidapi::HidDevice) -> Result<(u8, u8, crate::health::Health)> {
    let t = Query::FanTarget.request(h)?[0];
    let a = Query::FanActual.request(h)?[0];
    let health: [u8; 25] = Query::Health
        .request(h)?
        .try_into()
        .map_err(|_| "Bad health length")?;
    Ok((t, a, health.into()))
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn fixed_telemetry() {
        assert_eq!(Query::Imu.decode(&[3, 3, 51, 7, 0, 0, 64]).unwrap(), [0]);
        assert_eq!(Query::Mode.decode(&[3, 3, 20, 7, 0, 0, 33]).unwrap(), [0]);
        assert_eq!(Query::Health.report()[..6], [48, 3, 3, 4, 5, 15]);
        assert_eq!(Query::Keys.report()[..6], [48, 3, 3, 7, 5, 18]);
        assert_eq!(
            Query::Keys.decode(&[3, 3, 7, 9, 0, 0, 1, 0, 23]).unwrap(),
            [0, 1, 0]
        );
        assert!(Query::Health.decode(&[3, 3, 4, 6, 0, 16]).is_err());
        assert_eq!(range(&[32, 108, 0, 100]).unwrap(), 100..=8300);
        assert!(range(&[0, 100, 32, 108]).is_err());
        assert!(
            Query::Camera(Sensor::B, Property::Period)
                .decode(&[3, 3, 22, 15, 0, 16, 0, 100, 0, 100, 0, 100, 0, 100, 203])
                .is_ok()
        );
    }
    #[test]
    fn saved_balance_packet() {
        let q = Query::SavedWhite;
        assert_eq!(
            q.report()[..14],
            [48, 3, 3, 9, 13, 0, 11, 255, 232, 0, 0, 0, 24, 38]
        );
        let mut response = vec![3, 3, 9, 30, 0];
        response.extend_from_slice(b"AADAPwAAgD8AAIA/AACgPw==");
        response.push(sum(&response));
        assert_eq!(
            crate::white::decode(&q.decode(&response).unwrap()).unwrap(),
            [1.5, 1., 1., 1.25]
        );
        response[6] ^= 1;
        assert!(q.decode(&response).is_err());
    }
    #[test]
    fn white_balance_queries() {
        let q = Query::WhiteBalance;
        assert_eq!(q.report()[..7], [0x30, 3, 3, 0x81, 6, 16, 0x9d]);
        assert_eq!(
            q.decode(&[3, 3, 129, 10, 0, 16, 115, 128, 105, 253])
                .unwrap(),
            [16, 115, 128, 105]
        );
        let b = [48, 3, 3, 129, 10, 0, 16, 113, 128, 105, 251, 0];
        assert_eq!(q.decode(&b).unwrap(), [16, 113, 128, 105]);
        assert!(q.decode(&b[..10]).is_err());
        for (i, v) in [(6, 8), (5, 1), (3, 128)] {
            let mut bad = b;
            bad[i] = v;
            bad[10] = sum(&bad[1..10]);
            assert!(q.decode(&bad).is_err());
        }
        assert!(q.decode(&[3, 3, 129, 10, 0, 16, 113, 128, 105, 0]).is_err());
    }
    #[test]
    fn fan_queries() {
        assert_eq!(Query::FanTarget.report()[..6], [48, 3, 3, 80, 5, 91]);
        assert_eq!(Query::FanActual.report()[..6], [48, 3, 3, 81, 5, 92]);
        assert_eq!(
            Query::FanActual.decode(&[3, 3, 81, 7, 0, 255, 93]).unwrap(),
            [255]
        );
        assert!(Query::FanActual.decode(&[3, 3, 81, 7, 0, 255, 94]).is_err());
    }
    #[test]
    fn status_before_channel() {
        let data = Query::Connection
            .decode(&[3, 3, 5, 8, 0, 1, 0, 20])
            .unwrap();
        assert_eq!(
            parse_state(&data),
            Connection {
                channel: 0,
                state: 1
            }
        );
    }
    #[test]
    fn requests_match_observed_reports() {
        assert_eq!(Query::Firmware.report()[..6], [48, 3, 3, 0, 5, 11]);
        for (q, bytes) in [
            (Query::Calibration, [0, 12, 0, 0, 0, 0, 0, 140]),
            (Query::CalTime, [0, 11, 255, 132, 0, 0, 0, 12]),
            (Query::Board, [0, 11, 255, 200, 0, 0, 0, 32]),
        ] {
            let b = q.report();
            assert_eq!(b[5..13], bytes);
            assert_eq!(b[13], sum(&b[1..13]));
        }

        assert_eq!(Query::Connection.report()[..6], [0x30, 3, 3, 5, 5, 0x10]);
        assert_eq!(
            Query::Camera(Sensor::A, Property::Size).report()[..7],
            [0x30, 3, 3, 0x19, 6, 8, 0x2d]
        );
        assert_eq!(
            Query::Camera(Sensor::B, Property::Size).report()[..7],
            [0x30, 3, 3, 0x19, 6, 16, 0x35]
        );
    }
    #[test]
    fn response_checks() {
        let a = [3, 3, 5, 8, 0, 0, 0, 19];
        assert_eq!(Query::Connection.decode(&a).unwrap(), [0, 0]);
        for n in 0..a.len() {
            assert!(Query::Connection.decode(&a[..n]).is_err())
        }
        let mut bad = a;
        bad[6] = 1;
        assert!(Query::Connection.decode(&bad).is_err());
        let b = [0x30, 3, 3, 25, 11, 0, 8, 6, 0, 4, 240, 44, 0];
        assert!(Query::Camera(Sensor::A, Property::Size).decode(&b).is_ok());
        assert!(Query::Camera(Sensor::B, Property::Size).decode(&b).is_err());
    }
}

#[path = "fan.rs"]
pub mod fan;
