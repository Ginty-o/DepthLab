//! Private RAM pages only. Base plus bit-packed offsets for each 32-byte
//! neighborhood. A noisy page can always fall back to its exact original.
use std::io::{self, ErrorKind};
const BLOCK: usize = 32;

#[inline]
fn encode<const B: usize>(src: &[u8], base: u8, out: &mut Vec<u8>) {
    for group in src.chunks_exact(8) {
        let mut word = 0u64;
        for (i, &v) in group.iter().enumerate() {
            word |= u64::from(v - base) << (i * B);
        }
        out.extend_from_slice(&word.to_le_bytes()[..B]);
    }
}
#[inline]
fn decode<const B: usize>(src: &[u8], base: u8, dest: &mut [u8]) {
    for (chunk, group) in src.chunks_exact(B).zip(dest.chunks_exact_mut(8)) {
        let mut bytes = [0; 8];
        bytes[..B].copy_from_slice(chunk);
        let word = u64::from_le_bytes(bytes);
        for (i, v) in group.iter_mut().enumerate() {
            *v = base.wrapping_add(((word >> (i * B)) & ((1 << B) - 1)) as u8);
        }
    }
}

pub(super) enum Page {
    Raw(Vec<u8>),
    Packed(Vec<u8>),
}
impl Page {
    pub fn size(&self) -> usize {
        match self {
            Self::Raw(v) | Self::Packed(v) => v.capacity(),
        }
    }
    pub fn new(raw: Vec<u8>) -> Self {
        let mut out = vec![];
        if !raw.len().is_multiple_of(BLOCK) || out.try_reserve_exact(raw.len()).is_err() {
            return Self::Raw(raw);
        }
        for x in raw.chunks_exact(BLOCK) {
            if out.len() + 34 >= raw.len() {
                return Self::Raw(raw);
            }
            let lo = *x.iter().min().unwrap();
            let hi = *x.iter().max().unwrap();
            let bits = 8 - (hi - lo).leading_zeros() as u8;
            out.extend_from_slice(&[lo, bits]);
            match bits {
                0 => (),
                1 => encode::<1>(x, lo, &mut out),
                2 => encode::<2>(x, lo, &mut out),
                3 => encode::<3>(x, lo, &mut out),
                4 => encode::<4>(x, lo, &mut out),
                5 => encode::<5>(x, lo, &mut out),
                6 => encode::<6>(x, lo, &mut out),
                7 => encode::<7>(x, lo, &mut out),
                _ => out.extend_from_slice(x),
            }
        }
        out.shrink_to_fit();
        Self::Packed(out)
    }
    pub fn bytes<'a>(&'a self, scratch: &'a mut [u8]) -> io::Result<&'a [u8]> {
        let Self::Packed(data) = self else {
            let Self::Raw(data) = self else {
                unreachable!()
            };
            return Ok(data);
        };
        let mut src = data.as_slice();
        for dest in scratch.chunks_exact_mut(BLOCK) {
            if src.len() < 2 {
                return Err(ErrorKind::UnexpectedEof.into());
            }
            let (base, bits) = (src[0], src[1]);
            let len = bits as usize * 4;
            if bits > 8 || src.len() < len + 2 {
                return Err(ErrorKind::InvalidData.into());
            }
            let block = &src[2..len + 2];
            match bits {
                0 => dest.fill(base),
                1 => decode::<1>(block, base, dest),
                2 => decode::<2>(block, base, dest),
                3 => decode::<3>(block, base, dest),
                4 => decode::<4>(block, base, dest),
                5 => decode::<5>(block, base, dest),
                6 => decode::<6>(block, base, dest),
                7 => decode::<7>(block, base, dest),
                _ => dest.copy_from_slice(block),
            }
            src = &src[len + 2..];
        }
        if !src.is_empty() {
            return Err(ErrorKind::InvalidData.into());
        }
        Ok(scratch)
    }
}
#[test]
fn all_widths_and_raw_fallback() {
    let data: Vec<u8> = (0..900)
        .flat_map(|i| {
            let mask = (1u16 << (i % 9)) - 1;
            (0..BLOCK).map(move |k| {
                (if k == 0 {
                    mask
                } else {
                    (k * 119) as u16 & mask
                }) as u8
            })
        })
        .collect();
    let mut buf = vec![0; data.len()];
    let p = Page::new(data.clone());
    assert!(p.size() < data.len());
    assert_eq!(p.bytes(&mut buf).unwrap(), data);
    let noise = [2, 255, 0, 1].repeat(2048);
    let p = Page::new(noise.clone());
    assert!(matches!(p, Page::Raw(_)));
    assert_eq!(p.bytes(&mut buf).unwrap(), noise);
    assert!(Page::Packed(vec![1, 9]).bytes(&mut buf).is_err());
}
