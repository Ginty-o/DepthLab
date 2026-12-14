//! Observed TX2 texture framing. A leading fragment and a trailing partial frame are normal.
use crate::planes::planes;
pub const WIDTH: usize = 1920;
pub const HEIGHT: usize = 1200;
#[cfg(test)]
const Y: usize = WIDTH * HEIGHT;
#[cfg(test)]
const STRIDE: usize = 64 + Y * 3 / 2 + 1;
pub fn luma_frames(data: &[u8]) -> Vec<(u32, &[u8])> {
    planes(data)
        .into_iter()
        .filter(|f| f.channel == "luma")
        .map(|f| (f.id, f.pixels))
        .collect()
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
