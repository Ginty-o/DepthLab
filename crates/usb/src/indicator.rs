//! Two repetitions of the EXStar green idle indication and passive timeout.
use crate::{Result, button::open_hid, control::send, status::StatusClient};
use std::{thread::sleep, time::Duration};
pub(crate) const GREEN: &[u8] = &[48, 3, 16, 48, 14, 1, 0, 255, 1, 0, 0, 1, 0, 0, 83];
pub fn check() -> Result<()> {
    for n in 1..=2 {
        let state = StatusClient::open()?.connection()?.0;
        if state.channel != 0 || state.state != 0 {
            return Err("Scanner busy".into());
        }
        {
            let h = open_hid()?;
            for _ in 0..8 {
                send(&h, GREEN)?;
                sleep(Duration::from_secs(1));
            }
        }
        println!(
            "Cycle {n} after indication: {:?}",
            StatusClient::open()?.connection()?.0
        );
        sleep(Duration::from_secs(8));
        let s = StatusClient::open()?.connection()?.0;
        println!("After quiet: {s:?}");
        if s.state != 0 {
            return Err("Indication did not settle".into());
        }
    }
    Ok(())
}
#[test]
fn logged_indication() {
    assert_eq!(GREEN[4] as usize + 1, GREEN.len());
    assert_eq!(
        GREEN[1..14].iter().fold(0u8, |a, b| a.wrapping_add(*b)),
        GREEN[14]
    );
}
