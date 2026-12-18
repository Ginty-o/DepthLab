//! Exposure events are hints. Image evidence catches unlogged fill pulses and
//! delayed responses. Never rescale the planes used for disparity or fusion.
use super::{Recovery, Tracker};
use crate::gpu::Rectified;

#[derive(Clone, Default)]
pub(super) struct Lighting {
    previous: Option<[f32; 2]>,
    settle: u8,
    pub(super) transitions: usize,
}

fn level(image: &[f32]) -> f32 {
    let (mut sum, mut count) = (0., 0);
    for &v in image.iter().step_by(113) {
        if v >= 0. {
            sum += v.min(220.);
            count += 1;
        }
    }
    sum / count.max(1) as f32
}

impl Lighting {
    pub(super) fn observe(&mut self, images: &Rectified) -> bool {
        let levels = [level(&images.0), level(&images.1)];
        if let Some(prev) = self.previous.replace(levels) {
            let jump = |a: f32, b: f32| a > 1.35 * b + 2.;
            if (0..2).all(|i| jump(levels[i], prev[i])) || (0..2).all(|i| jump(prev[i], levels[i]))
            {
                self.settle = self.settle.max(2);
                self.transitions += 1;
            }
        }
        let active = self.settle > 0;
        self.settle = self.settle.saturating_sub(1);
        active
    }
}

impl Tracker {
    /// A command can precede its optical effect. Quarantine new visual templates
    /// only. The geometry solver and its independent validation remain active.
    pub fn exposure_change(&mut self) {
        if self.recovery == Recovery::Adaptive {
            self.light.settle = 4;
        }
    }
    pub fn light_transitions(&self) -> usize {
        self.light.transitions
    }
}

// Scale the corner score against image contrast. Descriptor bits compare
// intensities within a patch and already cancel a common gain and offset.
pub(super) fn normalize(samples: &mut [f32]) {
    let (mut sum, mut sq, mut n) = (0_f64, 0_f64, 0_f64);
    for &x in samples.iter().filter(|&&x| x >= 0.) {
        sum += x as f64;
        sq += (x as f64).powi(2);
        n += 1.;
    }
    if n < 32. {
        return;
    }
    let mean = sum / n;
    let sd = (sq / n - mean * mean).max(0.).sqrt();
    let gain = (32. / sd.max(1.)).clamp(0.5, 3.) as f32;
    for x in samples {
        *x = (x.max(0.) - mean as f32) * gain;
    }
}
