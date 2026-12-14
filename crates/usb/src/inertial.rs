//! Decode only the observed E21 capture envelope. Keep both counter words separate.
use crate::{Result, trace::Header};
#[derive(Debug)]
pub struct Sample {
    pub packet_us: u64,
    pub word0: u16,
    pub word1: u16,
    pub axes: [i16; 6],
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
