//! The Wi-Fi crop is copied onto the full calibrated canvas. Black padding
//! is outside the observed domain, including the blur and bilinear taps.
use super::{Model, gpu::Rectified};

pub struct CropMask([Vec<usize>; 2]);
fn observed(j: usize) -> bool {
    // The first sensor row was stripped. The blur uses [-2,+2] in each
    // dimension and the bilinear interpolation also reads the next pixel.
    (130..1405).contains(&(j % 1536)) && (121..1140).contains(&(j / 1536))
}
impl CropMask {
    pub fn new(m: &Model) -> Self {
        Self(std::array::from_fn(|eye| {
            m.maps[eye]
                .get_or_init(|| m.warp_map(eye, 1))
                .iter()
                .enumerate()
                .filter_map(|(i, &(src, _, _))| (!observed(src as usize)).then_some(i))
                .collect()
        }))
    }
    pub fn apply(&self, planes: &mut Rectified) {
        for (v, ids) in [&mut planes.0, &mut planes.1].into_iter().zip(&self.0) {
            for &i in ids {
                v[i] = -1.;
            }
        }
    }
}
#[test]
fn mask_keeps_exactly_the_pixels_with_all_source_taps() {
    for (x, y) in [(130, 121), (1404, 1139), (740, 533)] {
        assert!(observed(y * 1536 + x));
    }
    for (x, y) in [(129, 121), (1405, 121), (130, 120), (130, 1140), (0, 0)] {
        assert!(!observed(y * 1536 + x));
    }
    let mut p = Rectified(vec![0., 18., 13.], vec![0., 20., 41.]);
    CropMask([vec![1], vec![2]]).apply(&mut p);
    assert_eq!(p.0, [0., -1., 13.]);
    assert_eq!(p.1, [0., 20., -1.]);
}
