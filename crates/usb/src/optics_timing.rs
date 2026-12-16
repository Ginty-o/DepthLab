//! Supervised 4-second 40 Hz IR probe. Log requested changes against completed
//! stereo pairs. Their actual effect must be measured in the images offline.
use super::*;
use std::{io::Write, time::Duration};

const REQUESTS: [u16; 8] = [650, 2000, 4000, 2000, 650, 2000, 4000, 2000];

#[derive(Default)]
pub(crate) struct Bracket(usize);

impl Bracket {
    pub(crate) fn complete(&self) -> bool {
        self.0 == REQUESTS.len()
    }
    pub(crate) fn next(&mut self, n: u64, lit: Duration) -> Result<Option<u16>> {
        let Some(&raw) = REQUESTS.get(self.0) else {
            return Ok(None);
        };
        let want = 52 + 16 * self.0 as u64;
        if n < want {
            return Ok(None);
        }
        if n != want || lit.as_millis() > 3500 {
            return Err("Late exposure transition".into());
        }
        self.0 += 1;
        Ok(Some(raw))
    }
}

pub fn timing(dir: &std::path::Path) -> Result<()> {
    std::fs::create_dir(dir)?;
    let mut output = std::fs::File::create_new(dir.join("ep83.bin"))?;
    let mut raw = Vec::<u8>::new();
    const LIMIT: usize = 1024 * 1024 * 1024;
    raw.try_reserve_exact(LIMIT)?;
    let c = crate::sdk::DepthControl::default();
    let mut decoder = crate::recording::Decoder::default();
    let mut metadata = Vec::with_capacity(520);
    initialization::idle()?;
    cooling(&open_hid()?, "before")?;
    initialization::idle()?;
    println!("mono_exposure_request=2000 gain=400 rapid_timing=true");
    let result = live::timing_probe(&c, &mut |bytes| {
        decoder.push(bytes, |f| {
            if raw.len() + f.packet.len() > LIMIT {
                return Err("Memory limit".into());
            }
            metadata.push((raw.len(), f.channel, f.id, f.ticks));
            raw.extend_from_slice(f.packet);
            if f.channel == 1 {
                // Consumer progress follows decoded, retained right-eye packets.
                c.processed();
            }
            Ok(())
        })?;
        c.heartbeat();
        Ok(())
    });
    initialization::shutdown()?;
    cooling(&open_hid()?, "after")?;
    initialization::idle()?;
    println!("idle=true quiet=true");
    result?;
    output.write_all(&raw)?;
    for (offset, channel, id, tick) in metadata {
        println!(
            "frame,{offset},{},{id},{tick}",
            ["mono0", "mono16", "luma"][channel]
        );
    }
    Ok(())
}

#[test]
fn schedule_counts_once_and_finishes_at_reference() {
    let mut b = Bracket::default();
    let mut sent = Vec::new();
    for n in 35..195 {
        let d = Duration::from_millis((n - 35) * 25);
        if let Some(v) = b.next(n, d).unwrap() {
            sent.push(v)
        }
        assert_eq!(b.next(n, d).unwrap(), None);
    }
    assert!(b.complete());
    assert_eq!(sent, REQUESTS);
    assert_eq!(sent.last(), Some(&2000));
    assert!(Bracket::default().next(53, Duration::ZERO).is_err());
    assert!(Bracket::default().next(52, Duration::from_secs(4)).is_err());
}
