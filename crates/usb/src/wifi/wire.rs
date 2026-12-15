use crate::Result;
use std::io::Read;
fn sum(b: &[u8]) -> u8 {
    b.iter().fold(0u8, |a, b| a.wrapping_add(*b))
}
pub(super) fn message(seq: Option<u32>, group: u8, code: u8, payload: &[u8]) -> Vec<u8> {
    let mut b = vec![3, group, code];
    if let Some(n) = seq {
        b.insert(0, 250);
        b.extend(n.to_be_bytes());
    }
    b.push(
        (b.len() + payload.len() + 2)
            .try_into()
            .expect("fixed small command"),
    );
    b.extend(payload);
    b.push(sum(&b));
    b
}
pub(super) fn response(r: &mut impl Read, request: &[u8]) -> Result<Vec<u8>> {
    let n = if request[0] == 250 { 9 } else { 4 };
    let mut b = [0; 255];
    r.read_exact(&mut b[..n])?;
    if b[..n - 1] != request[..n - 1] {
        return Err(format!("unmatched response prefix {:02x?}", &b[..n]).into());
    }
    let size = b[n - 1] as usize;
    if size < n + 2 {
        return Err("short wireless length".into());
    }
    r.read_exact(&mut b[n..size])?;
    if sum(&b[..size - 1]) != b[size - 1] {
        return Err("wireless checksum mismatch".into());
    }
    if b[n] != 0 {
        return Err(format!("wireless device status {}", b[n]).into());
    }
    Ok(b[n + 1..size - 1].to_vec())
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn reference() {
        let q = message(None, 3, 5, &[]);
        assert_eq!(q, [3, 3, 5, 5, 16]);
        assert_eq!(
            response(&mut &[3, 3, 5, 8, 0, 0, 1, 20][..], &q).unwrap(),
            [0, 1]
        );
        let q = message(Some(3), 3, 20, &[]);
        assert_eq!(q, [250, 3, 3, 20, 0, 0, 0, 3, 10, 33]);
        let a = [250, 3, 3, 20, 0, 0, 0, 3, 12, 0, 0, 35];
        let b = [a, a].concat();
        struct Split<'a>(&'a [u8]);
        impl Read for Split<'_> {
            fn read(&mut self, x: &mut [u8]) -> std::io::Result<usize> {
                self.0.read(&mut x[..1])
            }
        }
        let mut s = Split(&b);
        for _ in 0..2 {
            assert_eq!(response(&mut s, &q).unwrap(), [0]);
        }
        for i in 0..a.len() {
            let mut c = a;
            c[i] ^= 1;
            assert!(response(&mut &c[..], &q).is_err());
            assert!(response(&mut &a[..i], &q).is_err())
        }
        let mut c = a;
        c[8] = 255;
        assert!(response(&mut &c[..], &q).is_err());
    }
}
