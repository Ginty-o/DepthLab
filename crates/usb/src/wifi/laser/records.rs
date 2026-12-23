//! Read-only TX2 line stream. Coordinates only, no assumption on channel three.
use crate::{Result, trace::Header};
use std::io::Read;

#[derive(Debug)]
pub struct Event {
    pub id: u32,
    pub ticks: u32,
    pub eyes: [Vec<[f64; 2]>; 2],
}

fn take<'a>(b: &mut &'a [u8], n: usize) -> Result<&'a [u8]> {
    let (v, rest) = b.split_at_checked(n).ok_or("short line record")?;
    *b = rest;
    Ok(v)
}
fn word(b: &mut &[u8]) -> Result<usize> {
    Ok(u32::from_le_bytes(take(b, 4)?.try_into()?) as usize)
}
fn long(b: &mut &[u8]) -> Result<u64> {
    Ok(u64::from_le_bytes(take(b, 8)?.try_into()?))
}
fn packed(b: &mut &[u8], n: usize, bits: usize) -> Result<Vec<u32>> {
    if bits > 16 || n > 65536 {
        return Err("line width/count".into());
    }
    let mut words = take(b, (n * bits).div_ceil(32) * 4)?;
    let mut out = vec![0; n];
    if bits == 0 {
        return Ok(out);
    }
    let mask = (1 << bits) - 1;
    // A full block interleaves four independent lanes. Tail uses scalar packing.
    let mut chunks = out.chunks_exact_mut(128);
    for chunk in chunks.by_ref() {
        let mut lane = [0u64; 4];
        let mut left = 0;
        for group in chunk.chunks_exact_mut(4) {
            if left < bits {
                for x in &mut lane {
                    *x |= (word(&mut words)? as u64) << left;
                }
                left += 32;
            }
            for (x, v) in group.iter_mut().zip(&mut lane) {
                *x = (*v as u32) & mask;
                *v >>= bits
            }
            left -= bits;
        }
    }
    let (mut value, mut left) = (0u64, 0);
    for x in chunks.into_remainder() {
        if left < bits {
            value |= (word(&mut words)? as u64) << left;
            left += 32;
        }
        *x = (value as u32) & mask;
        value >>= bits;
        left -= bits;
    }
    Ok(out)
}

fn decode(mut data: &[u8]) -> Result<Vec<[f64; 2]>> {
    let size = data.len();
    let words = long(&mut data)?;
    let n = word(&mut data)?;
    if !(256..=21845).contains(&n)
        || word(&mut data)? != 16
        || word(&mut data)? != 0xfebbeacc
        || words > 1 << 19
    {
        return Err("unknown line header".into());
    }
    let signs = take(&mut data, 3 * n / 8 + 1)?;
    let mut page = take(&mut data, words as usize * 4)?;
    if word(&mut data)? != 0xfebbeaee || long(&mut data)? != size as u64 || !data.is_empty() {
        return Err("line footer".into());
    }
    let total = word(&mut page)?;
    let offset = word(&mut page)?;
    if total != 3 * n / 256 * 256 || total < 2 * n || offset == 0 || offset > page.len() / 4 + 1 {
        return Err("line page size".into());
    }
    let mut low = take(&mut page, 4 * (offset - 1))?;
    let bytes = word(&mut page)?;
    if bytes > page.len() {
        return Err("block table length".into());
    }
    let mut meta = &take(&mut page, bytes.next_multiple_of(4))?[..bytes];
    let mask = word(&mut page)?;
    if mask & !0xfffe != 0 {
        return Err("exception width".into());
    }
    let mut high: [Vec<u32>; 17] = Default::default();
    for (width, hi) in high.iter_mut().enumerate().skip(2) {
        if mask & (1 << (width - 1)) != 0 {
            let count = word(&mut page)?;
            if count == 0 || count > total {
                return Err("exception size".into());
            }
            *hi = packed(&mut page, count, width)?;
            hi.reverse();
        }
    }
    let mut deltas = Vec::with_capacity(total);
    for _ in 0..total / 256 {
        let block = take(&mut meta, 2)?;
        let width = block[0] as usize;
        let mut v = packed(&mut low, 256, width)?;
        if block[1] > 0 {
            let max = take(&mut meta, 1)?[0] as usize;
            if max <= width || max > 16 {
                return Err("exception bits".into());
            }
            let mut seen = [false; 256];
            for &at in take(&mut meta, block[1] as usize)? {
                let i = at as usize;
                if std::mem::replace(&mut seen[i], true) {
                    return Err("duplicate exception".into());
                }
                let upper = if max == width + 1 {
                    1
                } else {
                    high[max - width].pop().ok_or("missing high bits")?
                };
                v[i] |= upper << width;
            }
        }
        deltas.extend(v)
    }
    if !low.is_empty() || !meta.is_empty() || high.iter().any(|v| !v.is_empty()) {
        return Err("line block mismatch".into());
    }
    // The last (incompletely observed) variable byte tail belongs only to channel 3.
    let mut xy = [0i64; 2];
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        for (axis, v) in xy.iter_mut().enumerate() {
            let j = axis * n + i;
            let sign = if i == 0 || signs[j / 8] & (1 << (j % 8)) != 0 {
                1
            } else {
                -1
            };
            *v += sign * i64::from(deltas[j]);
        }
        let p = [xy[0] as f64 * 2500. / 65535., xy[1] as f64];
        if !(0.0..1536.).contains(&p[0]) || !(0.0..1264.).contains(&p[1]) {
            return Err("invalid sensor coordinate".into());
        }
        out.push(p)
    }
    Ok(out)
}

/// A gap, unknown data profile or mixed-eye time stops the diagnostic.
pub fn replay(mut input: impl Read, mut visit: impl FnMut(Event) -> Result<()>) -> Result<usize> {
    let mut last = None;
    let mut count = 0;
    let mut h = [0; 64];
    let mut buf = Vec::new();
    while input.read(&mut h[..1])? != 0 {
        input.read_exact(&mut h[1..])?;
        let header = Header::parse(&h).ok_or("line header")?;
        let size = header.declared as usize;
        if !(4..=8388608).contains(&size) {
            return Err("packet size".into());
        }
        buf.resize(size, 0);
        input.read_exact(&mut buf)?;
        let mut body = buf
            .strip_suffix(&[254, 1, 254, 1])
            .ok_or("invalid trailer")?;
        match (header.kind, header.sensor) {
            (1 | 7, 0) if body.starts_with(&[255, 216]) && body.ends_with(&[255, 217]) => continue,
            (4, 0 | 4) => {}
            _ => return Err("unexpected stream".into()),
        }
        let ticks = u32::from_be_bytes(h[12..16].try_into()?);
        let id = header.frame;
        if last.is_some_and(|expected| expected != (id, ticks)) {
            return Err("line event gap".into());
        }
        last = Some((id.wrapping_add(1), ticks.wrapping_add(500)));
        let mut eyes: [Vec<[f64; 2]>; 2] = Default::default();
        for (i, (k, s)) in [(4, 0), (3, 0), (4, 16), (3, 16)].into_iter().enumerate() {
            let child = take(&mut body, 64)?;
            let a = Header::parse(child).ok_or("inner header")?;
            if (a.kind, a.sensor, a.frame) != (k, s + header.sensor, id)
                || child[12..16] != h[12..16]
            {
                return Err("unpaired sensor".into());
            }
            let contents = take(&mut body, a.declared as usize)?;
            if k == 4 && header.sensor == 4 {
                eyes[i / 2] = decode(contents)?;
            } else if !contents.is_empty() {
                return Err("unexpected line data".into());
            }
        }
        if !body.is_empty() {
            return Err("line padding".into());
        }
        visit(Event { id, ticks, eyes })?;
        count += 1;
    }
    if count == 0 {
        return Err("no events".into());
    }
    Ok(count)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn delta_prefix_and_truncation() {
        let mut bytes = vec![];
        for word in [30u32, 0, 256, 16, 0xfebbeacc] {
            bytes.extend(word.to_le_bytes());
        }
        bytes.extend([255; 97]);
        bytes.extend(768u32.to_le_bytes());
        bytes.extend(25u32.to_le_bytes());
        bytes.extend([255; 96]);
        bytes.extend(6u32.to_le_bytes());
        bytes.extend([1, 0, 1, 0, 1, 0, 0, 0, 0, 0, 0, 0]);
        bytes.extend(0xfebbeaeeu32.to_le_bytes());
        bytes.extend(((bytes.len() + 8) as u64).to_le_bytes());
        assert_eq!(decode(&bytes).unwrap()[255], [256. * 2500. / 65535., 256.]);
        for n in 0..bytes.len() {
            assert!(decode(&bytes[..n]).is_err());
        }
        for i in 0..bytes.len() {
            let mut corrupt = bytes.clone();
            corrupt[i] ^= 255;
            let _ = decode(&corrupt);
        }
    }
    #[test]
    fn mixed_sensors_and_gaps_fail() {
        let mut data = super::super::tests::dark_data();
        assert_eq!(replay(&data[..], |_| Ok(())).unwrap(), 4);
        for i in [3, 64 + 3, 64 + 14, 324 + 6, 324 + 14, 323] {
            data[i] ^= 4;
            assert!(replay(&data[..], |_| Ok(())).is_err());
            data[i] ^= 4;
        }
    }
}
