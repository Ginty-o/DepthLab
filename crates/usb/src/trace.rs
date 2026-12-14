//! Offline TX2 header validation. Never emit raw lines, payloads or device identifiers.
use crate::Result;
use std::{
    collections::BTreeMap,
    fs::File,
    io::{BufRead, BufReader},
    path::Path,
};

#[derive(Debug, PartialEq)]
pub struct Header {
    pub kind: u8,
    pub frame: u32,
    pub declared: u32,
    pub sensor: u8,
}
impl Header {
    pub fn parse(b: &[u8]) -> Option<Self> {
        if b.len() != 64 || b[..2] != [0x3d, 64] || b[56..] != [254, 1, 254, 1, 254, 1, 254, 1] {
            return None;
        }
        Some(Self {
            kind: b[2],
            sensor: b[3],
            frame: u32::from_be_bytes(b[4..8].try_into().ok()?),
            declared: u32::from_be_bytes(b[8..12].try_into().ok()?),
        })
    }
}
fn check(line: &str) -> Option<Header> {
    let hex = line.split_once("headData: \"")?.1.split_once('"')?.0;
    if !hex.is_ascii() || hex.len() != 128 {
        return None;
    }
    let mut b = [0u8; 64];
    for (i, v) in b.iter_mut().enumerate() {
        *v = u8::from_str_radix(&hex[2 * i..2 * i + 2], 16).ok()?;
    }
    let h = Header::parse(&b)?;
    let labels = format!(
        "pkt_type= {} packet byte= {} frame ID= {} sensor info= {} ",
        h.kind, h.declared, h.frame, h.sensor
    );
    line.contains(&labels).then_some(h)
}
pub fn audit(path: &Path) -> Result<Vec<String>> {
    let mut counts = BTreeMap::new();
    let mut matched = 0;
    let mut rejected = 0;
    for line in BufReader::new(File::open(path)?).split(b'\n') {
        let bytes = line?;
        let line = String::from_utf8_lossy(&bytes);
        if !line.contains("Wired Connect:##### magic") {
            continue;
        }
        if let Some(h) = check(&line) {
            *counts
                .entry((h.kind, h.sensor, h.declared))
                .or_insert(0usize) += 1;
            matched += 1;
        } else {
            rejected += 1;
        }
    }
    if matched == 0 || rejected != 0 {
        return Err(format!("Header checks: {matched} matched, {rejected} unrecognized").into());
    }
    Ok(counts
        .into_iter()
        .map(|((kind, sensor, len), n)| {
            format!("{n} matching headers: type {kind}, sensor {sensor}, declared {len}")
        })
        .collect())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn reject_corrupt_header() {
        let mut data = [0u8; 64];
        data[..12].copy_from_slice(&[61, 64, 0, 0, 0, 0, 0, 32, 0, 29, 159, 193]);
        data[56..].copy_from_slice(&[254, 1, 254, 1, 254, 1, 254, 1]);
        let h = Header::parse(&data).unwrap();
        assert_eq!(h.frame, 32);
        assert_eq!(h.declared, 1941441);
        assert!(Header::parse(&data[..63]).is_none());
        data[60] = 0;
        assert!(Header::parse(&data).is_none());
    }
}
