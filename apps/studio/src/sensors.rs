//! Tiny, strided previews of unadjusted camera samples. No exposure feedback loop.
use super::{MINT, MUTED};
use eframe::egui::*;
pub struct Sample {
    image: ColorImage,
    bins: [u32; 32],
    low: usize,
    high: usize,
}
impl Sample {
    pub fn texture(packet: &[u8]) -> Option<Self> {
        let data = crate::tint::data(packet)?;
        let mut sample = Self::from_plane(&data[..1920 * 1200], 1920)?;
        sample.image = crate::tint::thumbnail(data);
        Some(sample)
    }
    pub fn from_plane(data: &[u8], width: usize) -> Option<Self> {
        if width < 128 || data.len() / width < 80 {
            return None;
        }
        let h = data.len() / width;
        let mut pixels = Vec::with_capacity(128 * 80);
        let mut bins = [0; 32];
        let (mut low, mut high) = (0, 0);
        for y in (0..80).rev() {
            let offset = (2 * y + 1) * h / 160 * width;
            for x in (0..128).rev() {
                let value = data[offset + (2 * x + 1) * width / 256];
                bins[value as usize / 8] += 1;
                low += usize::from(value <= 4);
                high += usize::from(value >= 251);
                pixels.push(value);
            }
        }
        Some(Self {
            image: ColorImage::from_gray([128, 80], &pixels),
            bins,
            low,
            high,
        })
    }
}
#[derive(Default)]
pub struct Panel {
    textures: [Option<TextureHandle>; 3],
    samples: [Option<Sample>; 3],
    hide: bool,
    lifted: bool,
}
impl Panel {
    pub fn update(&mut self, ctx: &Context, mut next: [Option<Sample>; 3], lift: bool) {
        if self.lifted != lift && next[2].is_none() {
            next[2] = self.samples[2].take();
        }
        self.lifted = lift;
        for (i, s) in next.into_iter().enumerate() {
            if let Some(mut s) = s {
                let im = if i == 2 {
                    let mut im = s.image.clone();
                    if lift {
                        crate::tint::brighten_camera(&mut im);
                    }
                    im
                } else {
                    std::mem::replace(&mut s.image, ColorImage::filled([1, 1], Color32::BLACK))
                };
                if let Some(t) = &mut self.textures[i] {
                    t.set(im, TextureOptions::LINEAR);
                } else {
                    self.textures[i] =
                        Some(ctx.load_texture(format!("Camera {i}"), im, TextureOptions::LINEAR));
                }
                self.samples[i] = Some(s);
            }
        }
    }
    pub fn ui(&mut self, ui: &mut Ui, depth: f32, far: f32) {
        if self.samples.iter().all(Option::is_none) {
            return;
        }
        if ui
            .small_button(if self.hide {
                "Show cameras"
            } else {
                "Hide cameras"
            })
            .clicked()
        {
            self.hide = !self.hide;
        }
        if far == super::room::EXTENDED {
            if depth > 0. && depth.is_finite() {
                ui.small(format!("Near map median {:.2} m", depth / 1000.));
            } else {
                ui.small("No nearby map depth");
            }
        } else if depth > 0. && depth.is_finite() {
            let outside = far > 0. && depth > far;
            let color = if outside { Color32::YELLOW } else { MINT };
            ui.colored_label(color, format!("Distance   {depth:.0} mm"));
            if far > 0. {
                ui.small(if outside {
                    format!("Beyond {far:.0} mm limit")
                } else {
                    format!("Far limit {far:.0} mm")
                });
            }
        } else {
            ui.colored_label(MUTED, "Waiting for depth");
        }
        if self.hide {
            return;
        }
        for (i, name) in ["Left", "Right", "RGB"].iter().enumerate() {
            let (Some(t), Some(s)) = (&self.textures[i], &self.samples[i]) else {
                continue;
            };
            ui.horizontal(|ui| {
                let width = if i == 2 { 100. } else { 81. };
                ui.image((t.id(), vec2(width, 62.))).on_hover_ui(|ui| {
                    ui.image((t.id(), vec2(width * 3., 186.)));
                });
                ui.vertical(|ui| {
                    ui.set_width(79.);
                    ui.label(*name);
                    let (r, _) = ui.allocate_exact_size(vec2(76., 20.), Sense::hover());
                    let peak = (*s.bins.iter().max().unwrap() as f32).sqrt();
                    for (j, &bin) in s.bins.iter().enumerate() {
                        let x = r.left() + j as f32 * r.width() / 32. + 1.;
                        let height = (bin as f32).sqrt() / peak * r.height();
                        let color = if j == 31 { Color32::YELLOW } else { MINT };
                        ui.painter().line_segment(
                            [pos2(x, r.bottom()), pos2(x, r.bottom() - height)],
                            (1.7, color),
                        );
                    }
                    let label = if s.high > 1024 {
                        "Bright"
                    } else if s.low > 3072 {
                        "Dark"
                    } else {
                        "Exposure"
                    };
                    ui.small(label).on_hover_text(format!(
                        "Near black {:.0}%   /   Near white {:.0}%",
                        s.low as f32 / 102.4,
                        s.high as f32 / 102.4
                    ));
                });
            });
        }
    }
}
#[test]
fn histogram_tracks_both_ends_and_orientation() {
    let mut v = vec![0; 1536 * 1263];
    let n = v.len() / 2;
    v[n..].fill(255);
    let x = Sample::from_plane(&v, 1536).unwrap();
    assert_eq!((x.low, x.high, x.bins[31]), (5120, 5120, 5120));
    assert_eq!(x.image.pixels[0], Color32::WHITE);
    assert!(Sample::from_plane(&[], 0).is_none());
}
