//! Decode only the observed E21 capture envelope. Keep both counter words separate.
use crate::{Result, trace::Header};
#[derive(Debug)]
pub struct Sample {
    pub packet_us: u64,
    pub word0: u16,
    pub word1: u16,
    pub axes: [i16; 6],
}
/// Candidate counter order validated across the four E21 recordings.
pub fn check_cadence(samples: &[Sample]) -> Result<()> {
    if samples.len() < 2 {
        return Err("Too few motion samples".into());
    }
    let tick = |s: &Sample| u32::from(s.word0) << 16 | u32::from(s.word1);
    for pair in samples.windows(2) {
        if !matches!(tick(&pair[1]).wrapping_sub(tick(&pair[0])), 12 | 13) {
            return Err("Motion counter discontinuity".into());
        }
    }
    Ok(())
}
#[test]
fn motion_rollover() {
    let sample = |t: u32| Sample {
        packet_us: 0,
        word0: (t >> 16) as u16,
        word1: t as u16,
        axes: [0; 6],
    };
    assert!(check_cadence(&[sample(u32::MAX - 10), sample(1), sample(14)]).is_ok());
    for n in [0, 1, 11, 14, 25, 65535] {
        assert!(check_cadence(&[sample(0), sample(n)]).is_err())
    }
}
pub fn decode(data: &[u8]) -> Result<Vec<Sample>> {
    if data.is_empty() || !data.len().is_multiple_of(240) {
        return Err("Incomplete or empty motion capture".into());
    }
    let mut out = vec![];
    let mut last = None;
    for record in data.chunks_exact(240) {
        let packet_us = u64::from_le_bytes(record[..8].try_into()?);
        if last.is_some_and(|t| t > packet_us) {
            return Err("Host timestamp regressed".into());
        }
        last = Some(packet_us);
        let h = Header::parse(&record[12..76]).ok_or("Bad motion header")?;
        if record[8..12] != 228u32.to_le_bytes()
            || h.kind != 6
            || h.sensor != 0
            || h.declared != 164
            || record[76..80] != [4, 61, 160, 0]
        {
            return Err("Unknown motion packet shape".into());
        }
        for s in record[80..].chunks_exact(16) {
            out.push(Sample {
                packet_us,
                word0: u16::from_le_bytes([s[0], s[1]]),
                word1: u16::from_le_bytes([s[2], s[3]]),
                axes: std::array::from_fn(|i| i16::from_le_bytes([s[4 + i * 2], s[5 + i * 2]])),
            })
        }
    }
    Ok(out)
}
#[test]
fn checked_shape() {
    let mut r = [0; 240];
    r[8] = 228;
    r[12..15].copy_from_slice(&[61, 64, 6]);
    r[23] = 164;
    r[68..80].copy_from_slice(&[254, 1, 254, 1, 254, 1, 254, 1, 4, 61, 160, 0]);
    r[84] = 254;
    r[85] = 255;
    let samples = decode(&r).unwrap();
    assert_eq!(samples.len(), 10);
    assert_eq!(samples[0].axes[0], -2);
    assert!(decode(&r[..239]).is_err());
    r[14] = 7;
    assert!(decode(&r).is_err());
}
