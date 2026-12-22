//! Per-take angular zero from quiet, disjoint windows during Rapid preroll.
//! No global calibration or pose interpolation. Motion or gaps disable correction.
use depthlab_stereo::hybrid::{V, rotation};
type Samples = [(u32, [i16; 3])];
#[derive(Default)]
pub struct Zero {
    windows: Vec<V>,
    pub wifi_rate: Option<depthlab_usb::wifi::Rate>,
}
impl Zero {
    pub fn rate(&self) -> depthlab_usb::wifi::Rate {
        self.wifi_rate.unwrap_or(depthlab_usb::wifi::Rate::Hz40)
    }
    pub fn observe(&mut self, ordinal: usize, t: u32, s: &Samples) {
        if !matches!(ordinal, 0 | 8 | 16 | 24 | 32) {
            return;
        }
        let end = s.partition_point(|(k, _)| (k.wrapping_sub(t) as i32) < 0);
        if end < 144 || t.wrapping_sub(s[end - 1].0) > 14 {
            return;
        }
        let a = &s[end - 144..end];
        if a.windows(2)
            .any(|p| !matches!(p[1].0.wrapping_sub(p[0].0), 12 | 13))
        {
            return;
        }
        let mut sum = V::zeros();
        let mut energy = 0.;
        for &(_, [x, y, z]) in a {
            let rate = V::new(-(y as f32), x as f32, z as f32) * 0.00013335648;
            sum += rate;
            energy += rate.norm_squared();
        }
        let mean = sum / 144.;
        if mean.norm() < 0.012 && energy / 144. - mean.norm_squared() < 0.0065f32.powi(2) {
            self.windows.push(mean)
        }
    }
    fn bias(&self) -> V {
        if self.windows.len() < 2 {
            return V::zeros();
        }
        let mut group = self.windows.clone();
        if group.len() >= 4 {
            let mut center = V::zeros();
            for k in 0..3 {
                group.sort_by(|a, b| a[k].total_cmp(&b[k]));
                center[k] = (group[group.len() / 2][k] + group[(group.len() - 1) / 2][k]) * 0.5;
            }
            group.retain(|x| (x - center).norm() < 0.0015);
            if group.len() + 1 < self.windows.len() {
                return V::zeros();
            }
        }
        let avg = group.iter().copied().sum::<V>() / group.len() as f32;
        if group.iter().all(|w| (w - avg).norm() < 0.0015) {
            avg
        } else {
            V::zeros()
        }
    }
    pub fn step(&self, s: &Samples, start: u32, end: u32) -> Option<[f32; 3]> {
        let dt = end.wrapping_sub(start);
        if !self.rate().matches(dt) {
            return None;
        }
        Some((rotation(s, start, end)? - self.bias() * (dt as f32 / 10000.)).into())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn per_take_zero_requires_stationary_contiguous_windows() {
        let samples: Vec<_> = (0..1000u32).map(|i| (i * 25 / 2, [-3, -29, 44])).collect();
        let mut z = Zero::default();
        z.observe(0, 2000, &samples);
        assert_eq!(z.bias(), V::zeros());
        z.observe(8, 4000, &samples);
        assert!(z.bias().norm() > 0.005);
        let step = z.step(&samples, 5000, 5250).unwrap();
        assert!(V::from(step).norm() < 1e-8);
        assert!(z.step(&samples, 5000, 5500).is_none());
        let b = z.bias();
        z.windows.extend([b, V::zeros()]);
        assert!((z.bias() - b).norm() < 1e-7);
        z.windows.push(V::zeros());
        assert_eq!(z.bias(), V::zeros());
        let mut broken = samples.clone();
        broken.remove(405);
        assert!(z.step(&broken, 5000, 5250).is_none());
        let mut moving = Zero::default();
        for (_, w) in &mut broken {
            w[1] = 500;
        }
        for k in [0, 8, 16] {
            moving.observe(k, 2000 + k as u32 * 250, &broken)
        }
        assert_eq!(moving.bias(), V::zeros());
    }
}
