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

/// Display only. Preserve the camera bytes and the unknown-color sentinel.
pub fn brighten(colors: &Colors) -> Colors {
    let lut: [u8; 256] = std::array::from_fn(|v| (255. * (v as f32 / 255.).sqrt()).round() as u8);
    Arc::new(
        colors
            .iter()
            .map(|&c| {
                if c[3] == 0 {
                    c
                } else {
                    [
                        lut[c[0] as usize],
                        lut[c[1] as usize],
                        lut[c[2] as usize],
                        255,
                    ]
                }
            })
            .collect(),
    )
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

type Depth = (u32, Vec<Point>, Arc<Model>);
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
    pub fn depth(&mut self, t: u32, points: &[Point], model: &Arc<Model>) {
        if !self.enabled || points.is_empty() {
            return;
        }
        let depth = || (t, points.to_vec(), model.clone());
        if let Some(i) = self.images.iter().position(|f| delta(t, f.0) < MAX_DT) {
            self.pair = Some((depth(), self.images.remove(i).unwrap().1));
        } else {
            if self.depths.len() >= 3 {
                self.depths.pop_front();
            }
            self.depths.push_back(depth());
        }
    }
    pub fn take(&mut self) -> Option<impl FnOnce() -> (Vec<Point>, Colors, View) + use<>> {
        let ((_, points, m), bytes) = self.pair.take()?;
        Some(move || {
            let mut paint = Paint::new(points.len());
            paint.add(&m, &m.view(Pose::identity()), &bytes, |i| points[i].xyz);
            (points, Arc::new(paint.colors), m.view(Pose::identity()))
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
            s.depth(200, &points, &model);
        }
        s.camera(240, &packet);
        if !reverse {
            s.depth(200, &points, &model);
        }
        let (p, colors, _) = s.take().unwrap()();
        assert_eq!(p[0].xyz, points[0].xyz);
        assert_eq!(
            colors.as_slice(),
            &[[128, 128, 128, 255], UNKNOWN, UNKNOWN, UNKNOWN]
        );
        assert!(s.take().is_none());
        s.depth(5040, &points, &model);
        s.camera(5200, &packet);
        assert!(s.take().is_none());
        s.enable(false);
        assert!(s.images.is_empty() && s.depths.is_empty());
    }
}
