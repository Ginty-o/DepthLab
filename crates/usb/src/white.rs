//! E51 only. No persistent write path or arbitrary register access.
use crate::{Result, control::send, status::read_white_balance};

use hidapi::HidDevice;

pub(super) fn decode(data: &[u8]) -> Result<[f32; 4]> {
    // Exactly 16 bytes in canonical padded Base64.
    let Some(encoded) = data.strip_suffix(b"==").filter(|v| v.len() == 22) else {
        return Err("Bad white balance record length".into());
    };
    let mut bytes = [0u8; 16];
    let (mut bits, mut n, mut out) = (0u16, 0, 0);
    for &ch in encoded {
        let value = match ch {
            b'A'..=b'Z' => ch - b'A',
            b'a'..=b'z' => ch - b'a' + 26,
            b'0'..=b'9' => ch - b'0' + 52,
            b'+' => 62,
            b'/' => 63,
            _ => return Err("Invalid encoded gain".into()),
        };
        bits = (bits << 6) | u16::from(value);
        n += 6;
        if n >= 8 {
            n -= 8;
            bytes[out] = (bits >> n) as u8;
            out += 1;
        }
    }
    if bits & 15 != 0 {
        return Err("Bad padding bits".into());
    }
    let gains =
        std::array::from_fn(|i| f32::from_le_bytes(bytes[i * 4..i * 4 + 4].try_into().unwrap()));
    if gains.iter().any(|x| !x.is_finite() || *x <= 0.) {
        return Err("Invalid saved gains".into());
    }
    Ok(gains)
}

const ORIGINAL: [u8; 3] = [107, 128, 100];
const CALIBRATED: [u8; 3] = [113, 128, 105];

fn report(rgb: [u8; 3]) -> [u8; 10] {
    let [r, g, b] = rgb;
    let mut msg = [48u8, 3, 16, 129, 9, 16, r, g, b, 0];
    msg[9] = msg[1..9].iter().copied().fold(0u8, u8::wrapping_add);
    msg
}

pub(super) struct Trial<'a> {
    hid: &'a HidDevice,
    armed: bool,
}
impl<'a> Trial<'a> {
    pub(super) fn new(hid: &'a HidDevice) -> Self {
        Self { hid, armed: false }
    }
    fn verify(&self, want: [u8; 3]) -> Result<()> {
        let rgb = read_white_balance(self.hid)?;
        println!("wb_verified_read={rgb:?}");
        if rgb != want {
            return Err(format!("Expected {want:?}, got {rgb:?}").into());
        }
        Ok(())
    }
    pub(super) fn after_restart(&self) -> Result<()> {
        let rgb = read_white_balance(self.hid)?;
        println!("post_restart_rgb={rgb:?}");
        if rgb != ORIGINAL && rgb != CALIBRATED {
            return Err("Unexpected gain after restart".into());
        }
        Ok(())
    }
    pub(super) fn step(&mut self, i: u128) -> Result<()> {
        match i {
            0 | 4 => self.verify(ORIGINAL),
            1 => {
                self.armed = true;
                send(self.hid, &report(CALIBRATED))
            }
            2 => self.verify(CALIBRATED),
            3 => send(self.hid, &report(ORIGINAL)),
            _ => Err("Unknown trial step".into()),
        }?;
        if i == 4 {
            self.armed = false;
        }
        Ok(())
    }
}
impl Drop for Trial<'_> {
    fn drop(&mut self) {
        if self.armed {
            let result = send(self.hid, &report(ORIGINAL)).and_then(|_| self.verify(ORIGINAL));
            eprintln!("Emergency white balance restoration: {result:?}");
        }
    }
}
#[test]
fn fixed_gains() {
    assert_eq!(
        report(CALIBRATED),
        [48, 3, 16, 129, 9, 16, 113, 128, 105, 7]
    );
    assert_eq!(report(ORIGINAL)[9], 252);
    assert_eq!(
        decode(b"AADAPwAAgD8AAIA/AACgPw==").unwrap(),
        [1.5, 1., 1., 1.25]
    );
    assert!(decode(b"AADAPwAAgD8AAIA/AACgPx==").is_err());
    assert!(decode(b"!ADAPwAAgD8AAIA/AACgPw==").is_err());
    assert!(decode(b"AAAA").is_err());
    assert!(decode(b"AAAAAAAAAAAAAAAAAAAAAA==").is_err());
}
