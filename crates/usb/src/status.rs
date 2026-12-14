//! Fixed read queries observed in TX2 status logs. No generic report sender.
use crate::{Result, button::open_hid, open_scanner};
use std::time::{Duration, Instant};

#[derive(Debug, PartialEq)]
pub struct Connection {
    pub channel: u8,
    pub state: u8,
}

#[derive(Clone, Copy)]
enum Query {
    Connection,
    SizeA,
    SizeB,
}
impl Query {
    fn code(self) -> u8 {
        match self {
            Self::Connection => 5,
            _ => 0x19,
        }
    }
    fn sensor(self) -> Option<u8> {
        match self {
            Self::Connection => None,
            Self::SizeA => Some(8),
            Self::SizeB => Some(16),
        }
    }
    fn report(self) -> [u8; 255] {
        let mut b = [0; 255];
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
            return Err(format!("Device returned status {}", b[4]).into());
        }
        let data = &b[5..len - 1];
        match self.sensor() {
            None if data.len() == 2 => (),
            Some(id) if data.len() == 5 && data[0] == id => (),
            _ => return Err("Unexpected response shape or sensor".into()),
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
    pub fn connection(&mut self) -> Result<(Connection, Duration)> {
        let start = Instant::now();
        let data = Query::Connection.request(&self.hid)?;
        Ok((parse_state(&data), start.elapsed()))
    }
    pub fn camera_limits(&mut self) -> Result<[(u16, u16); 2]> {
        let mut dims = [(0, 0); 2];
        for (i, q) in [Query::SizeA, Query::SizeB].into_iter().enumerate() {
            let data = q.request(&self.hid)?;
            dims[i] = (
                u16::from_be_bytes([data[1], data[2]]),
                u16::from_be_bytes([data[3], data[4]]),
            );
        }
        Ok(dims)
    }
}
fn parse_state(data: &[u8]) -> Connection {
    // Paired log entries label [1,0] as deviceConnectStatus 1 and deviceChannel 0.
    Connection {
        channel: data[1],
        state: data[0],
    }
}

#[cfg(test)]
mod tests {
    use super::*;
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
        assert_eq!(Query::Connection.report()[..6], [0x30, 3, 3, 5, 5, 0x10]);
        assert_eq!(Query::SizeA.report()[..7], [0x30, 3, 3, 0x19, 6, 8, 0x2d]);
        assert_eq!(Query::SizeB.report()[..7], [0x30, 3, 3, 0x19, 6, 16, 0x35]);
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
        assert!(Query::SizeA.decode(&b).is_ok());
        assert!(Query::SizeB.decode(&b).is_err());
    }
}
