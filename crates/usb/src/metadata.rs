//! Fixed-size Base64 fields from the E49/E82 USB and wireless reads.
use crate::Result;
pub(crate) fn decode<const N: usize>(data: &[u8]) -> Result<[u8; N]> {
    let len = (N * 8).div_ceil(6);
    if data.len() != N.div_ceil(3) * 4 || data[len..].iter().any(|&b| b != b'=') {
        return Err("metadata length or padding".into());
    }
    let mut bytes = [0; N];
    let (mut bits, mut n, mut out) = (0u16, 0, 0);
    for &ch in &data[..len] {
        let v = match ch {
            b'A'..=b'Z' => ch - b'A',
            b'a'..=b'z' => ch - b'a' + 26,
            b'0'..=b'9' => ch - b'0' + 52,
            b'+' => 62,
            b'/' => 63,
            _ => return Err("invalid metadata alphabet".into()),
        };
        bits = (bits << 6) | u16::from(v);
        n += 6;
        if n >= 8 {
            n -= 8;
            bytes[out] = (bits >> n) as u8;
            out += 1;
        }
    }
    if bits & ((1 << n) - 1) != 0 {
        return Err("metadata padding bits".into());
    }
    Ok(bytes)
}
/// Match the private board name without printing it. Physical roles of scalars unknown.
pub fn board(encoded: &[u8], text: &str) -> Result<[f32; 2]> {
    let record = decode::<23>(encoded)?;
    let mut fields = text.split_whitespace();
    if fields.next().map(str::as_bytes) != Some(&record[..15]) {
        return Err("board identifier mismatch".into());
    }
    let mut values = [0.; 2];
    for (v, chunk) in values.iter_mut().zip(record[15..].chunks_exact(4)) {
        *v = f32::from_le_bytes(chunk.try_into()?);
        let cached: f32 = fields.next().ok_or("missing board value")?.parse()?;
        if !v.is_finite() || !cached.is_finite() || (*v - cached).abs() > 0.005 {
            return Err("board field mismatch".into());
        }
    }
    if fields.next().is_some() {
        return Err("extra board data".into());
    }
    Ok(values)
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn board_identity_and_rounding() {
        let b = b"QUJDREVGR0hJSktMTU5PAACAPwAAAEA=";
        assert_eq!(board(b, "ABCDEFGHIJKLMNO 1.00 2").unwrap(), [1., 2.]);
        assert!(board(b, "ABCDEFGHIJKLMNP 1 2").is_err());
        assert!(board(b, "ABCDEFGHIJKLMNO 1 2.01").is_err());
        assert!(board(b, "ABCDEFGHIJKLMNO NaN 2").is_err());
        assert!(decode::<23>(&b[..31]).is_err());
        assert!(decode::<2>(b"AAF=").is_err());
    }
}
