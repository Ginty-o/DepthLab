//! Instrument view. The raw camera remains visible even if registration fails.
use depthlab_stereo::{Model, Point, tracking::Pose};
use eframe::egui::*;
#[derive(Default, Clone)]
pub struct Track {
    path: Vec<Option<[f32; 3]>>,
    heading: [f32; 3],
    pub valid: bool,
    pub locked: usize,
}
impl Track {
    pub fn push(&mut self, pose: Option<Pose>) {
        // Limit drawing work to the most recent trail on extended captures.
        if self.path.len() >= 4096 {
            self.path.drain(..1024);
        }
        self.valid = pose.is_some();
        if let Some(p) = pose {
            self.path.push(Some(p.translation.vector.into()));
            self.heading = p
                .rotation
                .to_rotation_matrix()
                .matrix()
                .column(2)
                .into_owned()
                .into();
            self.locked += 1;
        } else if matches!(self.path.last(), Some(Some(_))) {
            self.path.push(None);
        }
    }
    pub fn draw(&self, ui: &mut Ui) {
        if self.path.is_empty() {
            return;
        }
        let (rect, _) = ui.allocate_exact_size(vec2(168., 114.), Sense::hover());
        let p = ui.painter_at(rect);
        p.rect_filled(rect, 6., Color32::from_rgb(12, 22, 33));
        let color = if self.valid {
            super::MINT
        } else {
            Color32::LIGHT_RED
        };
        let last = self.path.iter().rev().flatten().next().unwrap();
        let radius = self
            .path
            .iter()
            .flatten()
            .map(|v| v[0].abs().max(v[2].abs()))
            .fold(30., f32::max);
        let xy = |v: &[f32; 3]| rect.center() + vec2(-v[0], -v[2]) * 37. / radius;
        let center = rect.center();
        p.circle_stroke(center, 4., (1., Color32::WHITE));
        for pair in self.path.windows(2) {
            if let [Some(a), Some(b)] = pair {
                p.line_segment([xy(a), xy(b)], (1.6, super::MINT));
            }
        }
        let end = xy(last);
        p.circle_filled(end, 3.5, color);
        if self.valid {
            p.arrow(
                end,
                vec2(-self.heading[0], -self.heading[2]) * 15.,
                (2., Color32::GOLD),
            );
        }
        p.text(
            rect.left_top() + vec2(6., 4.),
            Align2::LEFT_TOP,
            if self.valid {
                "PATH   /   TOP"
            } else {
                "LOST   /   LAST POSE"
            },
            FontId::monospace(11.),
            color,
        );
        p.text(
            rect.left_bottom() + vec2(6., -4.),
            Align2::LEFT_BOTTOM,
            format!("X{:.0}  Y{:.0}  Z{:.0}", last[0], last[1], last[2]),
            FontId::monospace(11.),
            Color32::WHITE,
        );
    }
}
pub fn camera(m: &Model, pts: &[Point]) -> ColorImage {
    depth_camera(m, pts, false)
}
pub fn depth_camera(m: &Model, pts: &[Point], room: bool) -> ColorImage {
    let mut im = ColorImage::filled([192, 158], Color32::from_rgb(7, 15, 22));
    for pt in pts.iter().step_by(2) {
        if let Some(i) = m.ray_index(pt) {
            let pix = (157 - i / 768 / 4) * 192 + (191 - i % 768 / 4);
            let t = ((pt.xyz[2] - 150.) / if room { super::room::FAR - 150. } else { 500. })
                .clamp(0., 1.);
            im.pixels[pix] = Color32::from_rgb(
                (245. - 215. * t) as u8,
                (150. + 65. * t) as u8,
                (60. + 190. * t) as u8,
            );
        }
    }
    im
}
/// Rectified left view is flipped in both axes, like camera().
pub fn annotate(im: &mut ColorImage, dots: &[depthlab_stereo::hybrid::V], conflict: bool) -> usize {
    let bg = Color32::from_rgb(7, 15, 22);
    let coverage = im.pixels.iter().filter(|&&p| p != bg).count() * 100 / im.pixels.len();
    for v in dots {
        let x = 191 - ((384. + 660. * v.x / v.z) / 4.).floor() as i32;
        let y = 157 - ((316. + 660. * v.y / v.z) / 4.).floor() as i32;
        for a in -4..=4 {
            for b in -4..=4 {
                if (9..=18).contains(&(a * a + b * b))
                    && (0..192).contains(&(x + a))
                    && (0..158).contains(&(y + b))
                {
                    im.pixels[((y + b) * 192 + x + a) as usize] = if conflict {
                        Color32::RED
                    } else {
                        Color32::YELLOW
                    };
                }
            }
        }
    }
    coverage
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn overlay_tracks_flipped_camera() {
        let mut im = ColorImage::filled([192, 158], Color32::from_rgb(7, 15, 22));
        assert_eq!(
            annotate(
                &mut im,
                &[depthlab_stereo::hybrid::V::new(40., -40., 330.)],
                false
            ),
            0
        );
        assert_eq!(im.pixels[98 * 192 + 78], Color32::YELLOW);
        assert_eq!(im.pixels[98 * 192 + 75], Color32::from_rgb(7, 15, 22));
    }
    #[test]
    fn breaks_on_loss() {
        let mut t = Track::default();
        for p in [Some(Pose::identity()), None, None, Some(Pose::identity())] {
            t.push(p);
        }
        assert_eq!(t.locked, 2);
        assert_eq!(t.path.len(), 3);
        assert!(t.path[1].is_none());
    }
}
