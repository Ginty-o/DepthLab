//! Source-independent depth images. Units are native until calibration is verified.
pub mod board;
pub struct DepthFrame {
    width: u32,
    height: u32,
    samples: Vec<f32>,
}
impl DepthFrame {
    pub fn new(width: u32, height: u32, samples: Vec<f32>) -> Option<Self> {
        if samples.is_empty() || (width as usize).checked_mul(height as usize)? != samples.len() {
            return None;
        }
        Some(Self {
            width,
            height,
            samples,
        })
    }
    pub fn dimensions(&self) -> (u32, u32) {
        (self.width, self.height)
    }
    pub fn samples(&self) -> &[f32] {
        &self.samples
    }
}
pub fn valid(v: f32) -> bool {
    v.is_finite() && v > 0.0
}

#[test]
fn rejects_bad_dimensions() {
    assert!(DepthFrame::new(2, 1, vec![1.]).is_none());
    assert!(DepthFrame::new(0, 0, vec![]).is_none());
}
