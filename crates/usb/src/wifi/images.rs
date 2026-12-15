//! Direct AP JPEG transport. Preserve the two views stacked in sensor order.
use crate::{Result, trace::Header};
use std::io::Read;
#[derive(Debug, Default, PartialEq, Eq)]
pub struct Summary {
    pub stereo: u64,
    pub texture: u64,
    pub missing: [u64; 2],
    pub timing_outliers: [u64; 2],
    pub offset_range: Option<(i32, i32)>,
    pub bytes: u64,
}
pub struct Image<'a> {
    pub stereo: bool,
    pub id: u32,
    pub ticks: u32,
    pub jpeg: &'a [u8],
}
/// Validate framing and sequence, leaving pixel decompression to the consumer.
pub fn replay(
    mut input: impl Read,
    mut sink: impl FnMut(Image<'_>) -> Result<()>,
) -> Result<Summary> {
    let mut result = Summary::default();
    let mut last: [Option<(u32, u32)>; 2] = [None; 2];
    let mut body = Vec::new();
    let mut pending = None;
    loop {
        let mut b = [0; 64];
        if input.read(&mut b[..1])? == 0 {
            break;
        }
        input.read_exact(&mut b[1..])?;
        let h = Header::parse(&b).ok_or("invalid wireless header")?;
        let k = match (h.kind, h.sensor) {
            (0, 16) => 0,
            (7, 0) => 1,
            _ => return Err("unknown wireless image".into()),
        };
        let n = h.declared as usize;
        if !(8..=8 * 1024 * 1024).contains(&n) {
            return Err("invalid wireless length".into());
        }
        body.resize(n, 0);
        input.read_exact(&mut body)?;
        if !body.starts_with(&[255, 216]) || !body.ends_with(&[255, 217, 254, 1, 254, 1]) {
            return Err("invalid JPEG framing".into());
        }
        let t = u32::from_be_bytes(b[12..16].try_into()?);
        if let Some((id, prev)) = last[k] {
            let d = h.frame.wrapping_sub(id);
            if d == 0 || d >= 1 << 31 {
                return Err("duplicate or reversed frame".into());
            }
            result.missing[k] += u64::from(d - 1);
            if d == 1 && t.wrapping_sub(prev).abs_diff(500) > 1 {
                result.timing_outliers[k] += 1
            }
        }
        last[k] = Some((h.frame, t));
        if k == 0 {
            if pending.replace(t).is_some() {
                return Err("missing wireless texture".into());
            }
            result.stereo += 1;
        } else {
            let diff = t.wrapping_sub(pending.take().ok_or("missing wireless stereo")?) as i32;
            let (lo, hi) = result.offset_range.get_or_insert((diff, diff));
            *lo = (*lo).min(diff);
            *hi = (*hi).max(diff);
            result.texture += 1;
        }
        result.bytes += (n + 64) as u64;
        sink(Image {
            stereo: k == 0,
            id: h.frame,
            ticks: t,
            jpeg: &body[..n - 4],
        })?;
    }
    if pending.is_some() || result.stereo == 0 {
        return Err("empty or incomplete wireless sequence".into());
    }
    Ok(result)
}
#[cfg(test)]
mod tests {
    use super::*;
    fn pair(id: u32) -> Vec<u8> {
        let mut v = vec![];
        for i in 0..2 {
            let mut b = [0; 64];
            b[..4].copy_from_slice(if i == 0 {
                &[61, 64, 0, 16]
            } else {
                &[61, 64, 7, 0]
            });
            b[4..8].copy_from_slice(&id.to_be_bytes());
            b[11] = 8;
            b[12..16].copy_from_slice(&(id * 500 + i * 20).to_be_bytes());
            b[56..].copy_from_slice(&[254, 1].repeat(4));
            v.extend(b);
            v.extend([255, 216, 255, 217, 254, 1, 254, 1]);
        }
        v
    }
    #[test]
    fn faults() {
        let a = pair(1);
        for i in 0..a.len() {
            assert!(replay(&a[..i], |_| Ok(())).is_err());
        }
        let parse = |v: Vec<u8>| replay(&v[..], |_| Ok(()));
        assert!(parse([pair(2), pair(1)].concat()).is_err());
        assert!(parse([pair(1), pair(1)].concat()).is_err());
        let r = parse([pair(1), pair(3)].concat()).unwrap();
        assert_eq!(r.missing, [1, 1]);
        assert_eq!(r.offset_range, Some((20, 20)));
        let mut b = pair(1);
        b[8] = 255;
        assert!(parse(b).is_err());
    }
    #[test]
    fn loopback() {
        use std::{
            io::Write,
            net::{TcpListener, TcpStream},
            thread,
            time::Duration,
        };
        let server = TcpListener::bind("127.0.0.1:0").unwrap();
        let mut client = TcpStream::connect(server.local_addr().unwrap()).unwrap();
        let (rx, addr) = server.accept().unwrap();
        assert_eq!(addr, client.local_addr().unwrap());
        rx.set_read_timeout(Some(Duration::from_secs(2))).unwrap();
        drop(server);
        let worker = thread::spawn(move || {
            for i in 1..4 {
                for b in pair(i).chunks(13) {
                    client.write_all(b).unwrap()
                }
                thread::sleep(Duration::from_millis(5))
            }
        });
        let r = replay(rx, |_| Ok(())).unwrap();
        worker.join().unwrap();
        assert_eq!(r.stereo, 3);
        assert_eq!(r.missing, [0, 0]);
    }
}
