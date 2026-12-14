//! Observed TX2 texture framing. A leading fragment and a trailing partial frame are normal.
use crate::trace::Header;
pub const WIDTH: usize = 1920;
pub const HEIGHT: usize = 1200;
const Y: usize = WIDTH * HEIGHT;
const STRIDE: usize = 64 + Y * 3 / 2 + 1;
pub fn luma_frames(data: &[u8]) -> Vec<(u32, &[u8])> {
    let mut previous = None;
    let mut frames = Vec::new();
    for (offset, h) in data
        .windows(64)
        .enumerate()
        .filter_map(|(i, b)| Some((i, Header::parse(b)?)))
    {
        if let Some((pos, id)) = previous.take()
            && offset == pos + STRIDE
        {
            frames.push((id, &data[pos + 64..pos + 64 + Y]));
        }
        if h.kind == 7 && h.sensor == 0 && h.declared == 1 {
            previous = Some((offset, h.frame))
        }
    }
    frames
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn resync_and_require_next_header() {
        let mut d = vec![0; STRIDE + 67];
        for p in [3, 3 + STRIDE] {
            d[p..p + 12].copy_from_slice(&[61, 64, 7, 0, 0, 0, 0, 8, 0, 0, 0, 1]);
            d[p + 56..p + 64].copy_from_slice(&[254, 1, 254, 1, 254, 1, 254, 1]);
        }
        d[67] = 123;
        let (id, y) = luma_frames(&d)[0];
        assert_eq!((id, y.len(), y[0]), (8, Y, 123));
        assert!(luma_frames(&d[..d.len() - 1]).is_empty());

        d.copy_within(3..67, 100);
        assert!(luma_frames(&d).is_empty());
    }
}
