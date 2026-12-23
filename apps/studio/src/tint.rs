//! Calibrated texture for display. Color is never fed back to the tracker or volume.
use depthlab_stereo::{Model, Point, View, tracking::Pose};
use eframe::egui::{Color32, ColorImage};
use std::sync::Arc;

mod saved;
#[cfg(test)]
pub use saved::verify_room;
pub use saved::{Review, imported, review};
pub type Colors = Arc<Vec<[u8; 4]>>;
const W: usize = 1920;
const H: usize = 1200;
const UNKNOWN: [u8; 4] = [128, 128, 128, 0];
const MAX_DT: u32 = 125;

fn delta(a: u32, b: u32) -> u32 {
    (a.wrapping_sub(b) as i32).unsigned_abs()
}
pub(super) fn data(packet: &[u8]) -> Option<&[u8]> {
    packet.get(64..64 + W * H * 3 / 2)
}

// Meter the median so a bright screen or window does not sink a dim room.
// Cap shadow gain in very dark frames to limit sensor noise. Never change
// the actual NV12, tracking inputs, histogram, or saved vertex colors.
fn curve(colors: impl Iterator<Item = [u8; 4]>) -> [u8; 256] {
    let mut hist = [0usize; 256];
    let mut n = 0;
    for [r, g, b, alpha] in colors {
        if alpha != 0 {
            hist[(77 * r as usize + 150 * g as usize + 29 * b as usize + 128) >> 8] += 1;
            n += 1;
        }
    }
    let mut sum = 0;
    let y = hist
        .iter()
        .position(|h| {
            sum += h;
            sum * 2 >= n
        })
        .unwrap_or(255)
        .max(1) as f32;
    let gain = if n == 0 {
        1.
    } else {
        (148. * (255. - y) / (107. * y)).clamp(1., 6.)
    };
    std::array::from_fn(|i| {
        let v = i as f32;
        (255. * gain * v / (255. + (gain - 1.) * v)).round() as u8
    })
}
fn apply(lut: &[u8; 256], mut c: [u8; 4]) -> [u8; 4] {
    if c[3] != 0 {
        for v in &mut c[..3] {
            *v = lut[*v as usize];
        }
    }
    c
}
pub fn brighten(colors: &Colors) -> Colors {
    let lut = curve(colors.iter().copied());
    if lut[32] == 32 && lut[128] == 128 {
        return colors.clone();
    }
    Arc::new(colors.iter().map(|&c| apply(&lut, c)).collect())
}
pub fn brighten_camera(image: &mut ColorImage) {
    let lut = curve(image.pixels.iter().map(Color32::to_array));
    for c in &mut image.pixels {
        *c = pixel(apply(&lut, c.to_array()));
    }
}

#[test]
fn auto_brightness_is_display_only_and_preserves_endpoints() {
    let raw = Arc::new(vec![
        [30, 30, 30, 255],
        UNKNOWN,
        [40, 40, 40, 255],
        [255; 4],
        [30, 30, 30, 255],
    ]);
    let shown = brighten(&raw);
    assert_eq!(shown[1], UNKNOWN);
    assert_eq!(shown[3], [255; 4]);
    assert_eq!(raw[0][0], 30);
    assert!(shown[0][0] > 100 && shown[2][0] > shown[0][0]);
    let ramp = curve(raw.iter().copied());
    assert_eq!(ramp[0], 0);
    assert!(ramp.windows(2).all(|x| x[0] <= x[1]));
    let bright = Arc::new(vec![[160, 180, 210, 255]; 5]);
    assert_eq!(brighten(&bright), bright);
    let mut image = ColorImage::filled([2, 2], Color32::from_gray(30));
    brighten_camera(&mut image);
    assert_eq!(image.pixels[0], pixel(shown[0]));
}

pub fn pixel(c: [u8; 4]) -> Color32 {
    Color32::from_rgb(c[0], c[1], c[2])
}

pub(super) fn thumbnail(data: &[u8]) -> ColorImage {
    let (w, h) = (W / 8, H / 8);
    let pixels = (0..w * h)
        .rev()
        .map(|k| {
            let i = (k / w * 8 + 4) * W + k % w * 8 + 4;
            let [r, g, b] = crate::photo::color(data, i);
            Color32::from_rgb(r, g, b)
        })
        .collect();
    ColorImage::new([w, h], pixels)
}

/// Project in raw sensor coordinates. Only the standalone thumbnail needs a flip.
/// The nearest visible sample in a small bin rejects color leaking through a
/// foreground object. Prefer centered, well-exposed views over clipped samples.
struct Paint {
    colors: Vec<[u8; 4]>,
    score: Vec<u16>,
    blend: Vec<u32>,
    front: Vec<f32>,
}
impl Paint {
    fn new(n: usize) -> Self {
        Self {
            colors: vec![UNKNOWN; n],
            score: vec![0; n],
            blend: vec![],
            front: vec![f32::INFINITY; W * H / 4],
        }
    }
    fn add(&mut self, m: &Model, view: &View, bytes: &[u8], at: impl Fn(usize) -> [f32; 3]) {
        self.front.fill(f32::INFINITY);
        // Process twice to keep scratch memory independent of mesh size.
        let project = |i| {
            let [x, y, z] = m.texture_pixel(view, at(i))?;
            let (x, y) = (x.round(), y.round());
            if !(0.0..W as f32).contains(&x) || !(0.0..H as f32).contains(&y) || !z.is_finite() {
                return None;
            }
            let (x, y) = (x as usize, y as usize);
            Some((x, y, z, (y / 2) * (W / 2) + x / 2))
        };
        for i in 0..self.colors.len() {
            if let Some((_, _, z, k)) = project(i) {
                self.front[k] = self.front[k].min(z);
            }
        }
        for (i, c) in self.colors.iter_mut().enumerate() {
            let Some((x, y, z, k)) = project(i) else {
                continue;
            };
            if z > self.front[k] + (z * 0.004).max(0.6) {
                continue;
            }
            let offset = y * W + x;
            let exposure = if (10..248).contains(&bytes[offset]) {
                4000
            } else {
                0
            };
            let score = exposure + 2000 - (x.abs_diff(W / 2) + y.abs_diff(H / 2)) as u16;
            if !self.blend.is_empty() {
                blend(
                    c,
                    &mut self.score[i],
                    &mut self.blend[i],
                    crate::photo::color(bytes, offset),
                    score,
                );
            } else if score > self.score[i] {
                self.score[i] = score;
                let [r, g, b] = crate::photo::color(bytes, offset);
                *c = [r, g, b, 255];
            }
        }
    }
}

// Avoid averaging across sharp color changes or mixing clipped views
// into well exposed ones. A stronger inconsistent sample starts a new group.
fn blend(c: &mut [u8; 4], best: &mut u16, total: &mut u32, rgb: [u8; 3], score: u16) {
    let weight = u32::from(score);
    if *total > 0 && score >= 4000 && *best >= 4000 && (0..3).all(|j| rgb[j].abs_diff(c[j]) <= 36) {
        let n = *total + weight;
        for j in 0..3 {
            c[j] = ((u32::from(c[j]) * *total + u32::from(rgb[j]) * weight + n / 2) / n) as u8;
        }
        *total = n;
        *best = score.max(*best);
    } else if score > *best {
        *best = score;
        *total = weight;
        *c = [rgb[0], rgb[1], rgb[2], 255];
    }
}
#[test]
fn compatible_views_blend_but_dark_and_foreground_do_not() {
    let (mut c, mut best, mut total) = (UNKNOWN, 0, 0);
    for (v, w) in [(90, 5000), (110, 5000), (3, 1800), (211, 4700)] {
        blend(&mut c, &mut best, &mut total, [v; 3], w);
    }
    assert_eq!(c, [100, 100, 100, 255]);
    assert_eq!(total, 10000);
}

type Up = Option<[f32; 3]>;
type Depth = (u32, Vec<Point>, Arc<Model>, Up);
type ColoredFrame = (Vec<Point>, Colors, View, Up);
type Pair = (Depth, Vec<u8>);
/// Latest-only preview. USB and depth workers can deliver in either order.
/// No stale frame carry or unbounded queue when either stream stalls.
#[derive(Default)]
pub struct Stream {
    pub enabled: bool,
    images: std::collections::VecDeque<(u32, Vec<u8>)>,
    depths: std::collections::VecDeque<Depth>,
    pair: Option<Pair>,
    last: Option<u32>,
}
impl Stream {
    pub fn enable(&mut self, yes: bool) {
        if !yes {
            *self = Self::default()
        } else {
            self.enabled = true
        }
    }
    pub fn camera(&mut self, t: u32, packet: &[u8]) {
        if !self.enabled || self.last.is_some_and(|v| delta(t, v) < 1000) {
            return;
        }
        let Some(bytes) = data(packet) else { return };
        self.last = Some(t);

        if let Some(i) = self.depths.iter().position(|d| delta(t, d.0) < MAX_DT) {
            self.pair = Some((self.depths.remove(i).unwrap(), bytes.to_vec()));
        } else {
            if self.images.len() >= 4 {
                self.images.pop_front();
            }
            self.images.push_back((t, bytes.to_vec()));
        }
    }
    // If a color sample already exists, pairing takes one bounded depth copy
    // and no waiting. The UI performs projection after taking the pair.
    pub fn pending_image(&self, t: u32) -> bool {
        self.enabled && self.images.iter().any(|(tick, _)| delta(*tick, t) < MAX_DT)
    }
    pub fn depth(&mut self, t: u32, points: &[Point], model: &Arc<Model>, up: Up) {
        if !self.enabled || points.is_empty() {
            return;
        }
        let depth = || (t, points.to_vec(), model.clone(), up);
        if let Some(i) = self.images.iter().position(|f| delta(t, f.0) < MAX_DT) {
            self.pair = Some((depth(), self.images.remove(i).unwrap().1));
        } else {
            if self.depths.len() >= 3 {
                self.depths.pop_front();
            }
            self.depths.push_back(depth());
        }
    }
    pub fn take(&mut self) -> Option<impl FnOnce() -> ColoredFrame + use<>> {
        let ((_, points, m, up), bytes) = self.pair.take()?;
        Some(move || {
            let mut paint = Paint::new(points.len());
            paint.add(&m, &m.view(Pose::identity()), &bytes, |i| points[i].xyz);
            (points, Arc::new(paint.colors), m.view(Pose::identity()), up)
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn nv12_thumbnail_is_upright_and_chromatic() {
        assert!(data(&[0; 64]).is_none());
        let mut img = vec![128; W * H * 3 / 2];
        let i = (H - 4) * W + W - 4;
        img[i] = 100;
        img[W * H + (H / 2 - 2) * W + W - 3] = 220;
        let t = thumbnail(&img);
        assert!(t.pixels[0].r() > 220 && t.pixels[0].b() == 100);
        assert_eq!(t.pixels[240 * 150 - 1], Color32::from_gray(128));
    }
}

#[test]
fn instant_color_works_in_both_orders_and_does_not_show_occluded_points() {
    let mut rig = depthlab_calibration::synthetic::reference();
    rig.extrinsics[1] = [0., 0., 0., -50., 0., 0.];
    let model = Arc::new(Model::new(&rig).unwrap());
    let packet = vec![128; 64 + W * H * 3 / 2];
    let points = [
        [50., 0., 500.],
        [50., 0., 600.],
        [50., 0., -10.],
        [9000., 0., 300.],
    ]
    .map(|xyz| Point {
        xyz,
        intensity: 0,
        confidence: 1.,
    });
    for reverse in [false, true] {
        let mut s = Stream::default();
        s.enable(true);
        if reverse {
            s.depth(200, &points, &model, None);
        }
        s.camera(240, &packet);
        assert_eq!(s.pending_image(200), !reverse);
        assert!(!s.pending_image(510));
        if !reverse {
            s.depth(200, &points, &model, None);
        }
        assert!(!s.pending_image(200));
        let (p, colors, _, _) = s.take().unwrap()();
        assert_eq!(p[0].xyz, points[0].xyz);
        assert_eq!(
            colors.as_slice(),
            &[[128, 128, 128, 255], UNKNOWN, UNKNOWN, UNKNOWN]
        );
        assert!(s.take().is_none());
        s.depth(5040, &points, &model, None);
        s.camera(5200, &packet);
        assert!(s.take().is_none());
        s.enable(false);
        assert!(s.images.is_empty() && s.depths.is_empty());
    }
}
