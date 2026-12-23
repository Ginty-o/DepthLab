//! Reuse the complementary Room raster when a cropped frame is sparse.
use super::*;

/// Optional second pass. Its failure may only remove supplemental rays.
pub struct Rows(Option<Preview>);
impl Rows {
    /// Prepare before the first capture so the first weak frame doesn't
    /// have to wait for graphics initialization on the processing thread.
    pub fn prepare() -> Self {
        Self(match Preview::room_interleaved() {
            Ok(g) => Some(g),
            Err(e) => {
                crate::console::report!("Room supplemental stereo unavailable: {e}");
                None
            }
        })
    }
    pub fn sample(
        &mut self,
        model: &Model,
        image: &Rectified,
        pts: &mut Vec<Point>,
    ) -> std::time::Duration {
        if !(420..6000).contains(&pts.len()) {
            return Default::default();
        };
        Self::run(&mut self.0, model, image, pts)
    }
    /// After the pose has been accepted, stronger frames can use the other
    /// raster too. Keep only observations in empty pixel slots.
    pub fn complete(&mut self, model: &Model, image: &Rectified, pts: &mut Vec<Point>) {
        Self::run(&mut self.0, model, image, pts);
    }
    fn run(
        slot: &mut Option<Preview>,
        model: &Model,
        image: &Rectified,
        pts: &mut Vec<Point>,
    ) -> std::time::Duration {
        let Some(gpu) = slot.as_mut() else {
            return Default::default();
        };
        match gpu.borrowed(model, image) {
            Ok(extra) => {
                tracking::room::supplement(model, pts, extra);
                gpu.transfer_and_compute
            }
            Err(e) => {
                *slot = None;
                crate::console::report!("Room supplemental stereo unavailable: {e}");
                Default::default()
            }
        }
    }
}
