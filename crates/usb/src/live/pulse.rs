//! Fixed, supervised E09 illumination trials. Never expose gain or power controls.
use super::{DARK, Result, send};
use hidapi::HidDevice;
#[derive(Clone, Copy, PartialEq)]
pub enum Light {
    Ambient,
    Texture,
    Infrared,
}
const WHITE_LEVEL: &[u8] = &[48, 3, 16, 33, 8, 16, 11, 184, 15];
const TEXTURE: &[u8] = &[48, 3, 16, 32, 7, 16, 1, 75];
const IR: &[u8] = &[48, 3, 16, 34, 6, 1, 60];
const LEVEL: &[u8] = &[48, 3, 16, 35, 7, 1, 44, 106];
impl Light {
    fn commands(self) -> &'static [&'static [u8]] {
        match self {
            Self::Ambient => &[],
            Self::Texture => &[WHITE_LEVEL, TEXTURE],
            Self::Infrared => &[&[48, 3, 16, 36, 6, 0, 61], IR, IR, LEVEL],
        }
    }
    fn off(self) -> Option<&'static [u8]> {
        match self {
            Self::Ambient => None,
            Self::Texture => Some(DARK[2]),
            Self::Infrared => Some(DARK[3]),
        }
    }
}
pub(super) struct Pulse<'a> {
    device: &'a HidDevice,
    mode: Light,
}
impl<'a> Pulse<'a> {
    pub(super) fn begin(device: &'a HidDevice, mode: Light) -> Result<Self> {
        let guard = Self { device, mode };
        for msg in mode.commands() {
            send(device, msg)?
        }
        Ok(guard)
    }
    pub(super) fn end(&mut self) -> Result<()> {
        if let Some(off) = self.mode.off() {
            send(self.device, off)?;
            if self.mode == Light::Infrared {
                send(self.device, off)?
            }
        }
        self.mode = Light::Ambient;
        Ok(())
    }
}
impl Drop for Pulse<'_> {
    fn drop(&mut self) {
        if self.end().is_err() {
            eprintln!("Illumination off unconfirmed. Power off scanner.")
        }
    }
}
#[test]
fn fixed_pairs() {
    for mode in [Light::Texture, Light::Infrared] {
        let off = mode.off().unwrap();
        let on = mode.commands().iter().find(|m| m[3] == off[3]).unwrap();
        assert_eq!(on[..on.len() - 2], off[..off.len() - 2]);
        assert_eq!((on[on.len() - 2], off[off.len() - 2]), (1, 0));
        for msg in mode.commands() {
            assert_eq!(msg.len(), msg[4] as usize + 1);
            assert_eq!(
                msg[1..msg.len() - 1]
                    .iter()
                    .fold(0u8, |a, b| a.wrapping_add(*b)),
                msg[msg.len() - 1]
            );
        }
    }
}
