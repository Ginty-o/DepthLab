//! Appearance-only Gaussians seeded directly from the measured ray footprint.
use depthlab_stereo::{H, Point, W};
use eframe::egui::*;

#[derive(Clone, Copy)]
pub struct Sample {
    pub rgb: [u8; 3],
    pub valid: bool,
    /// 0 unverified, 1 original checked rows, 2 interleaved checked rows.
    pub class: u8,
    pub ray: u32,
}
const WIDTH: f32 = 0.87;
impl Sample {
    pub fn camera(&self) -> [f32; 2] {
        let i = self.ray as usize;
        [(W - 1 - i % W) as f32, (H - 1 - i / W) as f32]
    }
    // Ray directions come from the rectified sensor. A rotation leaves
    // distance to the optical center invariant, even without the original rig.
    fn rectified(&self, p: Point) -> [f32; 3] {
        let [x, y] = self.camera();
        let u = (383. - x) / 660.;
        let v = (315. - y) / 660.;
        let z = (p.xyz.iter().map(|x| x * x).sum::<f32>() / (1. + u * u + v * v)).sqrt();
        [u * z, v * z, z]
    }
    fn opacity(&self) -> u8 {
        if self.class == 0 { 121 } else { 236 }
    }
    /// 32-byte .splat, native axes, meters, isotropic scale and identity rotation.
    pub fn record(&self, p: &Point) -> [u8; 32] {
        let mut bytes = [0; 32];
        let sigma = WIDTH * self.rectified(*p)[2] / 660000.;
        for (k, &x) in p.xyz.iter().enumerate() {
            bytes[4 * k..4 * k + 4].copy_from_slice(&(x / 1000.).to_le_bytes());
            bytes[12 + 4 * k..16 + 4 * k].copy_from_slice(&sigma.to_le_bytes());
        }
        bytes[24..27].copy_from_slice(&self.rgb);
        bytes[27] = self.opacity();
        bytes[28..].copy_from_slice(&[255, 128, 128, 128]);
        bytes
    }
}
#[derive(Default, Copy, Clone, PartialEq)]
pub enum Set {
    #[default]
    All,
    Checked,
    Original,
    Weak,
}
pub struct Survey {
    pub samples: Vec<Sample>,
    pub camera: Vec<[f32; 3]>,
    pub set: Set,
    pub gaussian: bool,
    pub width: f32,
    pub count: usize,
    threshold: f32,
}
impl Survey {
    pub fn new(samples: Vec<Sample>, points: &[Point]) -> Self {
        assert_eq!(points.len(), samples.len());
        Self {
            camera: samples
                .iter()
                .zip(points)
                .map(|(s, &p)| s.rectified(p))
                .collect(),
            count: samples.len(),
            samples,
            set: Set::All,
            gaussian: true,
            width: WIDTH,
            threshold: 0.,
        }
    }
    pub fn reset(&mut self) {
        self.set = Set::All;
        self.threshold = 0.;
        self.width = WIDTH;
        self.gaussian = true;
    }
    pub fn includes(&self, i: usize, p: Point) -> bool {
        let class = self.samples[i].class;
        p.confidence >= self.threshold
            && match self.set {
                Set::All => true,
                Set::Checked => class > 0,
                Set::Original => class == 1,
                Set::Weak => class == 0,
            }
    }
    pub fn ui(&mut self, ui: &mut Ui, mode: &mut usize) -> bool {
        let mut changed = false;
        ui.horizontal_wrapped(|ui| {
            for (set, label, hint) in [
                (
                    Set::All,
                    "All estimates",
                    "One depth hypothesis on every solvable ray",
                ),
                (
                    Set::Checked,
                    "Checked",
                    "Both row sets with reverse, contrast and neighborhood checks",
                ),
                (
                    Set::Original,
                    "Original",
                    "The previous checked half-height cloud",
                ),
                (
                    Set::Weak,
                    "Unchecked only",
                    "Forward estimates excluded from the checked cloud",
                ),
            ] {
                changed |= ui
                    .selectable_value(&mut self.set, set, label)
                    .on_hover_text(hint)
                    .changed();
            }
            ui.separator();
            changed |= ui
                .selectable_value(mode, 5, "Camera RGB")
                .on_hover_text("Exposure lifted for display. Gray indicates no color sample.")
                .changed();
            changed |= ui
                .selectable_value(mode, 6, "Match status")
                .on_hover_text("Teal passed checks. Orange is unverified.")
                .changed();
            changed |= ui.checkbox(&mut self.gaussian, "Gaussian splats").changed();
        });
        ui.horizontal_wrapped(|ui| {
            changed |= ui
                .add(Slider::new(&mut self.threshold, 0.0..=1.).text("Min. correlation"))
                .changed();
            if self.gaussian {
                changed |= ui
                    .add(Slider::new(&mut self.width, 0.4..=2.0).text("Splat radius"))
                    .changed();
            }
            if matches!(self.set, Set::All | Set::Weak) {
                ui.colored_label(
                    Color32::from_rgb(255, 185, 110),
                    "Includes unverified depths",
                );
            }
        });
        changed
    }
    pub fn tint(&self, i: usize, mode: usize) -> Option<Color32> {
        let s = self.samples[i];
        match mode {
            5 => Some(Color32::from_rgb(s.rgb[0], s.rgb[1], s.rgb[2])),
            6 => Some(if s.class > 0 {
                Color32::from_rgb(50, 222, 189)
            } else {
                Color32::from_rgb(242, 132, 64)
            }),
            _ => None,
        }
    }
    pub fn splat(
        &self,
        i: usize,
        center: Pos2,
        depth: f32,
        color: Color32,
        pitch: f32,
    ) -> Projected {
        Projected {
            depth,
            center,
            i,
            color,
            opacity: self.samples[i].opacity() as f32 / 255.,
            sigma: (pitch * self.width).clamp(0.52, 6.),
        }
    }
}
pub struct Projected {
    i: usize,
    depth: f32,
    center: Pos2,
    sigma: f32,
    color: Color32,
    opacity: f32,
}
/// Composite far to near with bounded Gaussian support. No surface is built.
pub fn composite(items: &mut [Projected], image: &mut ColorImage, ids: &mut [usize]) {
    let [w, h] = image.size;
    items.sort_unstable_by(|a, b| b.depth.total_cmp(&a.depth));
    for s in items {
        let reach = s.sigma * 2.75;
        let [x, y] = [s.center.x, s.center.y];
        let inv = 0.5 / (s.sigma * s.sigma);
        for row in ((y - reach).ceil() as usize)..((y + reach + 1.) as usize).min(h) {
            let dy = (row as f32 - y).powi(2);
            for col in ((x - reach).ceil() as usize)..((x + reach + 1.) as usize).min(w) {
                let d = ((col as f32 - x).powi(2) + dy) * inv;
                if d > 3.78 {
                    continue;
                }
                let a = s.opacity * (-d).exp();
                let k = row * w + col;
                let dst = image.pixels[k];
                let mix = |v: u8, u: u8| (u as f32 + a * (v as f32 - u as f32)).round() as u8;
                let c = s.color;
                image.pixels[k] = Color32::from_rgb(
                    mix(c.r(), dst.r()),
                    mix(c.g(), dst.g()),
                    mix(c.b(), dst.b()),
                );
                if a > 0.26 {
                    ids[k] = s.i;
                }
            }
        }
    }
}

#[test]
fn splats_obey_depth_and_use_metric_scales() {
    let example = Sample {
        class: 1,
        ray: 0,
        rgb: [255, 0, 0],
        valid: true,
    };
    let p = Point {
        xyz: [1., 2., 1000.],
        confidence: 1.,
        intensity: 1,
    };
    let bytes = example.record(&p);
    assert_eq!(f32::from_le_bytes(bytes[8..12].try_into().unwrap()), 1.);
    assert!(
        (f32::from_le_bytes(bytes[12..16].try_into().unwrap())
            - WIDTH * example.rectified(p)[2] / 660000.)
            .abs()
            < 1e-7
    );
    assert_eq!(&bytes[24..], &[255, 0, 0, 236, 255, 128, 128, 128]);
    let mut cloud = Survey::new(
        vec![
            example,
            Sample {
                class: 0,
                ..example
            },
        ],
        &[p, p],
    );
    for (set, want) in [
        (Set::All, [true, true]),
        (Set::Checked, [true, false]),
        (Set::Weak, [false, true]),
    ] {
        cloud.set = set;
        assert_eq!([0, 1].map(|i| cloud.includes(i, p)), want);
    }
    for reverse in [false, true] {
        let mut img = ColorImage::filled([9, 9], Color32::BLACK);
        let mut ids = [usize::MAX; 81];
        let mut items = [
            cloud.splat(0, pos2(4., 4.), 1., Color32::RED, 1.),
            cloud.splat(1, pos2(4., 4.), 2., Color32::BLUE, 1.),
        ];
        if reverse {
            items.reverse();
        }
        composite(&mut items, &mut img, &mut ids);
        assert_eq!(ids[40], 0);
        assert!(img.pixels[40].r() > 220 && img.pixels[40].b() < 20);
        assert!(img.pixels[41].r() < img.pixels[40].r());
        assert_eq!(img.pixels[0], Color32::BLACK);
    }
}
