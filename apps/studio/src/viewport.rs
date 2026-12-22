//! CPU depth buffer for inspecting native left-camera coordinates.
use super::splats::{self, Sample, Survey};
use depthlab_stereo::Point;
use eframe::egui::*;
use std::path::Path;
#[derive(Clone, Copy, PartialEq)]
enum RangeView {
    Station,
    Registered,
}
pub struct Scene {
    rgb: crate::tint::Review,
    survey: Option<Survey>,
    range: Option<RangeView>,
    pub points: Vec<Point>,
    pub normals: Vec<Vec3d>,
    pub faces: Vec<[usize; 3]>,
    pub(super) center: Vec3d,
    live: Option<super::live_surface::Layer>,
    review: Option<Box<super::workbench::Bench>>,
    pub(super) span: f32,
    yaw: f32,
    pitch: f32,
    zoom: f32,
    pan: Vec2,
    mode: usize,
    has_support: bool,
    pub evidence: bool,
    open: Vec<[bool; 3]>,
    size: usize,
    clip: f32,
    clip_limit: f32,
    pub room_points: bool,
    camera: Option<depthlab_stereo::View>,
    up: Option<Vec3d>,
    follow: bool,
    perspective: bool,
    nominal: f64,
    step: Option<depthlab_stereo::metrology::Step>,
    picks: Vec<usize>,
    ids: Vec<usize>,
    image: Option<TextureHandle>,
    dirty: bool,
    moving: bool,
    dpi: f32,
    message: String,
}
type Vec3d = [f32; 3];
fn quantiles(points: &[Point], k: usize) -> [f32; 3] {
    let mut v: Vec<_> = points.iter().map(|p| p.xyz[k]).collect();
    v.sort_unstable_by(f32::total_cmp);
    [2, 50, 98].map(|q| v[q * v.len() / 100])
}
impl Scene {
    pub fn survey(points: Vec<Point>, samples: Vec<Sample>) -> Self {
        assert_eq!(points.len(), samples.len());
        let focus: Vec<_> = points
            .iter()
            .zip(&samples)
            .filter_map(|(&p, s)| (s.class > 0).then_some(p))
            .collect();
        let mut scene = Self::new(points);
        if !focus.is_empty() {
            let q = [0, 1, 2].map(|k| quantiles(&focus, k));
            scene.center = q.map(|v| (v[0] + v[2]) * 0.5);
            scene.span = (q[0][2] - q[0][0])
                .max((q[1][2] - q[1][0]) * 1.45)
                .max(q[2][2] - q[2][0])
                .max(10.);
        }
        scene.survey = Some(Survey::new(samples, &scene.points));
        scene.mode = 5;
        scene.size = 1;
        scene
    }
    pub fn overview(&mut self) {
        self.follow = false;
        self.yaw = -1.1;
        self.pitch = -0.48;
        self.zoom = 0.86;
        self.pan = Vec2::ZERO;
        self.dirty = true;
    }
    pub fn checked_splats(&mut self) {
        if let Some(s) = &mut self.survey {
            s.set = splats::Set::Checked;
            self.dirty = true;
        }
    }
    pub fn is_station(&self) -> bool {
        self.range == Some(RangeView::Station)
    }
    pub fn station(points: Vec<Point>) -> Self {
        let mut scene = Self::point_cloud(points);
        scene.range = Some(RangeView::Station);
        scene.fit_range();
        scene.size = 2;
        scene
    }
    fn fit_range(&mut self) {
        self.yaw = -1.04;
        self.pitch = -0.28;
        let (s, c) = self.yaw.sin_cos();
        let (a, b) = self.pitch.sin_cos();
        let mut bounds = Rect::NOTHING;
        for p in &self.points {
            let [x, y, z] = [0, 1, 2].map(|k| p.xyz[k] - self.center[k]);
            bounds.extend_with(pos2(c * x + s * z, b * y - a * (c * z - s * x)));
        }
        let mid = bounds.center();
        self.center[0] += c * mid.x + s * a * mid.y;
        self.center[1] += b * mid.y;
        self.center[2] += s * mid.x - c * a * mid.y;
        self.span = (bounds.width() * 0.78).max(bounds.height() * 1.25).max(10.);
    }
    pub fn registered(points: Vec<Point>) -> Self {
        let mut scene = Self::station(points);
        scene.range = Some(RangeView::Registered);
        scene
    }
    pub fn point_cloud(points: Vec<Point>) -> Self {
        let mut scene = Self::new(points);
        let mut low = [f32::INFINITY; 3];
        let mut high = [f32::NEG_INFINITY; 3];
        for p in &scene.points {
            for k in 0..3 {
                low[k] = low[k].min(p.xyz[k]);
                high[k] = high[k].max(p.xyz[k]);
            }
        }
        scene.frame_region(low, high);
        scene.span = scene.span.max(high[2] - low[2]).max(10.);
        scene.yaw = -0.82;
        scene.pitch = -0.4;
        scene.size = 1;
        scene
    }
    pub fn new(points: Vec<Point>) -> Self {
        let q = [0, 1, 2].map(|k| quantiles(&points, k));
        let clip_limit = points
            .iter()
            .map(|p| p.xyz[2])
            .fold(1000_f32, f32::max)
            .ceil();
        let span = (q[0][2] - q[0][0]).max((q[1][2] - q[1][0]) * 1.45).max(10.);
        Self {
            survey: None,
            range: None,
            rgb: Default::default(),
            points,
            faces: vec![],
            normals: vec![],
            live: None,
            review: None,
            center: q.map(|x| x[1]),
            span,
            yaw: 0.,
            pitch: 0.,
            zoom: 1.,
            pan: Vec2::ZERO,
            mode: 0,
            has_support: false,
            evidence: false,
            open: vec![],
            size: 2,
            clip: clip_limit,
            room_points: false,
            clip_limit,
            camera: None,
            up: None,
            follow: true,
            perspective: false,
            nominal: 0.,
            step: None,
            picks: vec![],
            ids: vec![],
            image: None,
            dirty: true,
            moving: false,
            dpi: 1.,
            message: String::new(),
        }
    }
    pub fn selection(&self) -> Option<[Vec3d; 2]> {
        if let Some(b) = &self.review {
            return b.span_picks();
        }
        let [a, b] = self.picks[..] else { return None };
        Some([self.points[a].xyz, self.points[b].xyz])
    }
    pub fn frame_region(&mut self, min: Vec3d, max: Vec3d) {
        self.center = std::array::from_fn(|k| (min[k] + max[k]) * 0.5);
        self.span = (max[0] - min[0]).max((max[1] - min[1]) * 1.45);
        self.dirty = true;
    }
    pub fn set_up(&mut self, up: Option<Vec3d>) {
        self.dirty |= self.up != up;
        self.up = up;
    }
    fn eye(&self) -> Option<depthlab_stereo::View> {
        let eye = self.camera.filter(|_| self.follow)?;
        Some(self.up.map_or(eye, |u| eye.leveled(u)))
    }
    fn basis(&self) -> nalgebra::Rotation3<f32> {
        self.up.map_or_else(nalgebra::Rotation3::identity, |u| {
            crate::room::level::basis(u.into())
        })
    }
    pub fn scanner_view(&mut self, camera: depthlab_stereo::View) {
        self.dirty |= self.follow && self.camera != Some(camera);
        self.camera = Some(camera);
    }
    pub fn prepare_preview(&mut self) {
        self.live = Some(super::live_surface::Layer::from_scene(self));
    }
    pub fn refresh_surface(&mut self, mut scene: Self) {
        self.copy_view(&mut scene);
        *self = scene;
    }
    /// Keep framing across meshes of the same take. Picks stay with their own vertex IDs.
    pub fn copy_view(&self, scene: &mut Self) {
        scene.follow = self.follow;
        scene.camera = self.camera;
        scene.up = self.up;
        scene.pan = self.pan;
        scene.zoom = self.zoom;
        scene.yaw = self.yaw;
        scene.pitch = self.pitch;
        scene.perspective = self.perspective;
        scene.clip_limit = scene.clip_limit.max(self.clip_limit);
        scene.clip = if self.clip == self.clip_limit {
            scene.clip_limit
        } else {
            self.clip
        };
        scene.center = self.center;
        scene.span = self.span;
        if let Some(b) = &self.review
            && !scene.faces.is_empty()
        {
            if scene.review.is_none() {
                scene.review = Some(Box::new(super::workbench::Bench::new(scene)));
            }
            scene.review.as_mut().unwrap().view = b.view.clone();
        }
        if matches!(self.mode, 0 | 3) {
            scene.mode = self.mode;
        }
        scene.dirty = true;
    }
    pub fn show_bright_rgb(&mut self, on: bool) {
        if let Some(colors) = &self.rgb.colors
            && self.rgb.lifted.is_some() != on
        {
            self.rgb.lifted = on.then(|| crate::tint::brighten(colors));
            self.dirty = true;
        }
    }
    pub fn instant_rgb(&mut self, colors: crate::tint::Colors, view: depthlab_stereo::View) {
        self.rgb.colors = Some(colors);
        self.rgb.active = true;
        self.scanner_view(view);
        self.dirty = true;
    }
    pub fn replace(&mut self, points: Vec<Point>) {
        self.rgb = Default::default();
        self.picks.clear();
        self.survey = None;
        self.range = None;
        // A nearby first frame must not clip later distant RGB or depth samples.
        let next = points
            .iter()
            .map(|p| p.xyz[2])
            .fold(self.clip_limit, f32::max)
            .ceil();
        if self.clip == self.clip_limit {
            self.clip = next;
        }
        self.clip_limit = next;
        self.points = points;
        self.dirty = true;
        self.message.clear();
    }
    pub fn set_support(&mut self, q: &[f32]) {
        for (p, w) in self.points.iter_mut().zip(q) {
            p.confidence = 0.72 + 0.28 * w.clamp(0., 1.);
        }
        let mut counts = std::collections::HashMap::new();
        let edges = |[a, b, c]: [usize; 3]| {
            [[b, c], [c, a], [a, b]].map(|mut edge| {
                edge.sort();
                edge
            })
        };
        for &face in &self.faces {
            for e in edges(face) {
                *counts.entry(e).or_insert(0usize) += 1;
            }
        }
        self.open = self
            .faces
            .iter()
            .map(|&f| edges(f).map(|e| counts[&e] != 2))
            .collect();
        self.has_support = true;
        self.mode = 1;
    }
    pub fn show_open(&mut self) {
        self.mode = 2;
    }
    pub fn reset_mode(&mut self) {
        self.mode = 0;
    }
    pub fn surface_mode(&mut self) {
        self.mode = 3;
        self.dirty = true;
    }
    fn color(&self, p: Point) -> Color32 {
        if self.evidence && self.mode == 4 {
            let t = ((p.confidence - 0.2) / 0.55).clamp(0., 1.);
            let t = t * t * (3. - 2. * t);
            return Color32::from_rgb(
                (250. - 210. * t) as u8,
                (126. + 94. * t) as u8,
                (42. + 155. * t) as u8,
            );
        }
        if self.mode == 3 {
            return Color32::from_rgb(132, 194, 222);
        }
        if self.mode == 2 && self.has_support {
            return Color32::from_rgb(69, 150, 192);
        }
        if self.mode == 2 {
            return Color32::from_gray(p.intensity.saturating_mul(6));
        }
        let t = if self.survey.is_some() && self.mode == 1 {
            p.confidence
        } else if self.survey.is_some() && self.mode == 0 {
            1. - p.xyz[2] / self.clip.min(8000.)
        } else if self.mode == 0 {
            // Fixed inverse-depth ramp keeps the foreground distinct as the background moves.
            if self.room_points || self.clip_limit > 1000. {
                1. - p.xyz[2] / self.clip_limit
            } else if self.camera.is_some() {
                (1. / p.xyz[2].max(1.) - 1. / 750.) / (1. / 180. - 1. / 750.)
            } else {
                0.5 + (self.center[2] - p.xyz[2]) / (self.span * 0.45)
            }
        } else {
            (p.confidence - 0.72) / 0.28
        };
        let stops = [
            [53., 74., 175.],
            [35., 163., 217.],
            [46., 222., 180.],
            [243., 221., 112.],
            [251., 133., 77.],
        ];
        let f = t.clamp(0., 0.9999) * 4.;
        let i = f as usize;
        let shade = if self.has_support || self.survey.is_some() || self.range.is_some() {
            1.
        } else {
            0.69 + 0.31 * ((p.confidence - 0.72) / 0.28)
        };
        let c = [0, 1, 2]
            .map(|k| ((stops[i][k] + (stops[i + 1][k] - stops[i][k]) * f.fract()) * shade) as u8);
        Color32::from_rgb(c[0], c[1], c[2])
    }
    pub fn render(&mut self, w: usize, h: usize) -> ColorImage {
        let mut img = ColorImage::filled([w, h], Color32::from_rgb(9, 16, 24));
        self.ids = vec![usize::MAX; w * h];
        let mut zbuf = vec![f32::INFINITY; w * h];
        let (s, c) = self.yaw.sin_cos();
        let (a, b) = self.pitch.sin_cos();
        let scale = (w as f32).min(h as f32 * 1.45) * self.zoom * 0.72 / self.span;
        let eye = self.eye();
        let basis = self.basis();
        let rotate = |p: Vec3d| -> Vec3d { (basis * nalgebra::Vector3::from(p)).into() };
        let lighting = |n: Vec3d| {
            let [x, y, z] = if let Some(view) = eye {
                view.direction(n)
            } else {
                let [x, y, z] = rotate(n);
                let v = c * z - s * x;
                [c * x + s * z, b * y - a * v, a * y + b * v]
            };
            0.30 + 0.70 * (0.84 * z - 0.32 * x + 0.42 * y).abs().min(1.)
        };
        let mut screen = vec![];
        if !self.faces.is_empty() {
            screen.resize(self.points.len(), None);
        }
        let camera_depth = self.camera.is_some() && self.follow;
        let mut splats = vec![];
        let mut count = 0;
        let ratio = (w as f32 / 768.).min(h as f32 / 632.) * self.zoom;
        let colors = self.rgb.selected().filter(|c| c.len() == self.points.len());
        for (i, &p) in self.points.iter().enumerate() {
            if p.xyz[2] > self.clip || self.survey.as_ref().is_some_and(|s| !s.includes(i, p)) {
                continue;
            }
            count += 1;
            let mut pitch = ratio;
            let (pixel, depth) = if let Some(survey) = self.survey.as_ref().filter(|_| self.follow)
            {
                let [x, y, z] = survey.camera[i];
                let pivot = (self.span * 0.2).clamp(500., 3000.);
                let u = c * x + s * (z - pivot);
                let v = c * (z - pivot) - s * x;
                let d = a * y + b * v + pivot;
                if d <= 1. {
                    continue;
                }
                pitch = ratio * z / d;
                (
                    pos2(w as f32 * 0.5, h as f32 * 0.5)
                        - vec2(0.5 + 660. * u / d, 0.5 + 660. * (b * y - a * v) / d) * ratio
                        + self.pan * self.dpi,
                    d,
                )
            } else if let Some(view) = eye {
                let Some([x, y, z]) = view.project(p.xyz) else {
                    continue;
                };
                (
                    pos2(w as f32 * 0.5, h as f32 * 0.5)
                        + vec2(x - 383.5, y - 315.5) * ratio
                        + self.pan * self.dpi,
                    z,
                )
            } else {
                let [x, y, z] = rotate([0, 1, 2].map(|k| p.xyz[k] - self.center[k]));
                let u = c * x + s * z;
                let v = c * z - s * x;
                let depth = a * y + b * v;
                let f = if self.perspective {
                    scale / (1. + depth / (self.span * 2.)).max(0.25)
                } else {
                    scale
                };
                pitch = p.xyz[2] * f / 660.;
                (
                    pos2(
                        w as f32 * 0.5 - u * f + self.pan.x * self.dpi,
                        h as f32 * 0.5 - (b * y - a * v) * f + self.pan.y * self.dpi,
                    ),
                    depth,
                )
            };
            if !screen.is_empty() {
                screen[i] = Some((pixel, depth));
                continue;
            }
            let px = pixel.x.round() as i32;
            let py = pixel.y.round() as i32;
            let size = if self.moving && self.survey.is_some() {
                2
            } else {
                self.size
            };
            if px < 0 || py < 0 || px as usize + size > w || py as usize + size > h {
                continue;
            }
            let color = self
                .survey
                .as_ref()
                .and_then(|s| s.tint(i, self.mode))
                .or_else(|| colors.as_ref().map(|c| crate::tint::pixel(c[i])))
                .unwrap_or_else(|| {
                    let mut sample = p;
                    if self.room_points && eye.is_some() && self.mode == 0 {
                        // In a room the camera can turn all the way around.
                        // Depth is relative to the current view, not world Z.
                        sample.xyz[2] = depth * self.clip_limit / 3400.;
                    }
                    self.color(sample)
                });
            if let Some(s) = self.survey.as_ref().filter(|s| s.gaussian && !self.moving) {
                splats.push(s.splat(i, pixel, depth, color, pitch));
                continue;
            }
            for j in 0..size {
                for k in 0..size {
                    let pos = (py as usize + j) * w + px as usize + k;
                    if depth < zbuf[pos] {
                        zbuf[pos] = depth;
                        self.ids[pos] = i;
                        img.pixels[pos] = color;
                    }
                }
            }
        }
        if let Some(s) = &mut self.survey {
            s.count = count;
            splats::composite(&mut splats, &mut img, &mut self.ids);
        }
        let shades: Vec<_> = self.normals.iter().copied().map(lighting).collect();
        for (fi, &face) in self.faces.iter().enumerate() {
            let [Some((p, z)), Some((q, zq)), Some((r, zr))] = face.map(|i| screen[i]) else {
                continue;
            };
            let cross = |u: Vec2, v: Vec2| u.x * v.y - u.y * v.x;
            let area = cross(q - p, r - p);
            if area.abs() < 0.001 {
                continue;
            }
            let lo = p.min(q).min(r);
            let hi = p.max(q).max(r);
            let [s0, s1, s2] = face.map(|i| shades[i]);
            let base = self.color(self.points[face[0]]);
            let edge = if self.mode == 2 && self.has_support {
                let flags = self.open[fi];
                let lengths = [(q - r).length(), (r - p).length(), (p - q).length()];
                Some(std::array::from_fn::<_, 3, _>(|k| {
                    if flags[k] {
                        lengths[k] / area.abs()
                    } else {
                        0.
                    }
                }))
            } else {
                None
            };
            for y in lo.y as usize..(hi.y.ceil() as usize).min(h) {
                for x in lo.x as usize..(hi.x.ceil() as usize).min(w) {
                    let d = pos2(x as f32 + 0.5, y as f32 + 0.5) - p;
                    let u = cross(d, r - p) / area;
                    let v = cross(q - p, d) / area;
                    if u < 0. || v < 0. || u + v > 1. {
                        continue;
                    }
                    // Camera projection needs reciprocal Z; the orthographic
                    // inspection camera interpolates eye depth linearly.
                    let depth = if camera_depth {
                        1. / ((1. - u - v) / z + u / zq + v / zr)
                    } else if self.perspective {
                        let inv = |d: f32| 1. / (1. + d / (self.span * 2.)).max(0.25);
                        let [i, j, l] = [(1. - u - v) * inv(z), u * inv(zq), v * inv(zr)];
                        (i * z + j * zq + l * zr) / (i + j + l)
                    } else {
                        z + u * (zq - z) + v * (zr - z)
                    };
                    let k = y * w + x;
                    if depth < zbuf[k] {
                        zbuf[k] = depth;
                        self.ids[k] = face[if u > v && u > 1. - u - v {
                            1
                        } else if v > 1. - u - v {
                            2
                        } else {
                            0
                        }];
                        if let Some([a, b, c]) = edge
                            && (1. - u - v < a || u < b || v < c)
                        {
                            img.pixels[k] = Color32::from_rgb(255, 136, 58);
                            continue;
                        }
                        if let Some(colors) = &colors {
                            let [a, b, c] = face.map(|i| colors[i]);
                            let [r, g, b] = [0, 1, 2].map(|k| {
                                ((1. - u - v) * a[k] as f32 + u * b[k] as f32 + v * c[k] as f32)
                                    .round() as u8
                            });
                            img.pixels[k] = Color32::from_rgb(r, g, b);
                            continue;
                        }
                        let shade = s0 + (s1 - s0) * u + (s2 - s0) * v;
                        img.pixels[k] = Color32::from_rgb(
                            (base.r() as f32 * shade) as u8,
                            (base.g() as f32 * shade) as u8,
                            (base.b() as f32 * shade) as u8,
                        );
                    }
                }
            }
        }
        img
    }
    pub fn edited(&self) -> bool {
        self.review.as_ref().is_some_and(|b| b.edited())
    }
    pub fn inspect(&mut self, ui: &mut Ui, path: &Path) {
        match super::mesh_gpu::Device::get(ui.ctx()) {
            Ok(device) if !self.faces.is_empty() => {
                if self.review.is_none() {
                    self.review = Some(Box::new(super::workbench::Bench::new(self)));
                }
                self.review.as_mut().unwrap().ui(ui, path, device);
                return;
            }
            Err(e) => {
                ui.colored_label(Color32::YELLOW, format!("CPU viewer / {e}"));
            }
            _ => {}
        }
        if !self.faces.is_empty() {
            let was = self.rgb.selected();
            let points = &self.points;
            self.rgb.toolbar(ui, path, || {
                std::sync::Arc::new(crate::workbench::Geometry {
                    vertices: points
                        .iter()
                        .map(|p| {
                            let [x, y, z] = p.xyz;
                            [x, y, z, 0., 0., 0., 1.]
                        })
                        .collect(),
                    faces: vec![],
                })
            });
            self.dirty |= was.as_ref().map(std::sync::Arc::as_ptr)
                != self.rgb.selected().as_ref().map(std::sync::Arc::as_ptr);
        }
        self.ui(ui, path);
    }
    pub fn ui(&mut self, ui: &mut Ui, base: &Path) {
        self.display(ui, base, false, None)
    }
    pub fn preview(&mut self, ui: &mut Ui, base: &Path, fine: Option<&super::live_surface::Layer>) {
        self.display(ui, base, true, fine)
    }
    fn display(
        &mut self,
        ui: &mut Ui,
        base: &Path,
        preview: bool,
        fine: Option<&super::live_surface::Layer>,
    ) {
        let gpu = if preview && self.live.is_some() {
            super::mesh_gpu::Device::get(ui.ctx()).ok()
        } else {
            None
        };
        if !preview {
            if let Some(view) = self.range {
                ui.colored_label(super::MINT,if view==RangeView::Station {"One stationary view   /   Click to estimate distance from the left camera. Click a second point to measure between them."}
                    else {"Aligned map   /   Nearby surface and repeated distant points. Click two points to estimate distance."});
                ui.small("20 m trial. Errors can exceed a metre. Points up to 21 m deep are retained to show uncertainty near the limit.");
            }
            if let Some(s) = &mut self.survey
                && s.ui(ui, &mut self.mode)
            {
                self.picks.clear();
                self.dirty = true;
            }
            ui.horizontal_wrapped(|ui| {
                if !self.faces.is_empty() {
                    self.dirty |= ui.selectable_value(&mut self.mode, 3, "Surface").changed();
                    if self.evidence {
                        self.dirty |= ui
                            .selectable_value(&mut self.mode, 4, "Confidence")
                            .changed();
                        if self.mode == 4 {
                            ui.small("Orange  Weak   /   Teal  Strong");
                        }
                    }
                }
                for (i, label) in ["Depth", "Match score", "Intensity"].iter().enumerate() {
                    if self.range == Some(RangeView::Registered) && i > 0 {
                        break;
                    }
                    if !self.faces.is_empty() && i > 2 * usize::from(self.has_support) {
                        break;
                    }
                    self.dirty |= ui
                        .selectable_value(
                            &mut self.mode,
                            i,
                            if self.has_support && i == 2 {
                                "Open edges"
                            } else if self.has_support && i == 1 {
                                "Surface support"
                            } else {
                                *label
                            },
                        )
                        .changed();
                }
                if self.survey.is_some() {
                    if ui.button("Scanner view").clicked() {
                        self.follow = true;
                        self.yaw = 0.;
                        self.pitch = 0.;
                        self.zoom = 1.;
                        self.pan = Vec2::ZERO;
                        self.dirty = true;
                    }
                    if ui.button("3D overview").clicked() {
                        self.overview();
                    }
                } else if self.camera.is_some() {
                    self.dirty |= ui.checkbox(&mut self.follow, "Scanner view").changed();
                }
                if (self.camera.is_none() && self.survey.is_none()) || !self.follow {
                    self.dirty |= ui.checkbox(&mut self.perspective, "Perspective").changed();
                }
                if ui.button("Reset").clicked() {
                    self.follow = true;
                    self.yaw = 0.;
                    self.pitch = 0.;
                    self.zoom = 1.;
                    self.pan = Vec2::ZERO;
                    self.clip = self.clip_limit;
                    if self.range.is_some() {
                        self.fit_range();
                    }
                    if self.survey.is_some() {
                        self.size = 1;
                        self.perspective = false;
                    }
                    if let Some(s) = &mut self.survey {
                        s.reset();
                        self.mode = 5;
                    }
                    self.picks.clear();
                    self.dirty = true;
                }
                if let Some(s) = &self.survey {
                    ui.colored_label(
                        super::MINT,
                        format!("{} / {} points", s.count, self.points.len()),
                    );
                } else if self.faces.is_empty()
                    && !base.is_file()
                    && ui.button("Export full PLY").clicked()
                {
                    self.message = match depthlab_stereo::export(base, &self.points) {
                        Ok(()) => format!("Saved {}", base.display()),
                        Err(e) => e.to_string(),
                    };
                }
            });
            ui.horizontal_wrapped(|ui| {
                if !self.faces.is_empty() {
                    ui.label(format!("{} triangles", self.faces.len()));
                } else if self.survey.as_ref().is_none_or(|s| !s.gaussian) {
                    self.dirty |= ui
                        .add(Slider::new(&mut self.size, 1..=5).text("Point size"))
                        .changed();
                }
                if ui
                    .add(Slider::new(&mut self.clip, 150.0..=self.clip_limit).text("Far clip (mm)"))
                    .changed()
                {
                    self.dirty = true;
                    if self.survey.is_some() {
                        self.picks.clear();
                    }
                }
                if self.survey.is_none() {
                    ui.colored_label(super::MINT, format!("{} points", self.points.len()));
                } else if self.mode == 6 {
                    ui.small("Teal  Checked   /   Orange  Unverified");
                } else if self.mode == 5 {
                    ui.small("Brightened camera color   /   Gray where unavailable");
                }
            });
        } else {
            ui.horizontal(|ui| {
                if self.camera.is_some() {
                    self.dirty |= ui.checkbox(&mut self.follow, "Follow scanner").changed();
                }
                if let Some(fine)=fine && gpu.is_some(){
                    ui.colored_label(super::MINT,format!("Teal · refined surface   {:.0}k triangles",fine.triangles() as f32/1000.))
                        .on_hover_text("Gray shows initial coverage. Teal appears where multiple depth frames agree. The finished mesh checks alignment across the scan.");
                }else{
                    ui.colored_label(super::MUTED,"Live preview");
                }
                ui.small("Measure on the finished mesh.");
            });
        }
        let (rect, response) = ui.allocate_exact_size(
            vec2(
                ui.available_width(),
                (ui.available_height() - if preview { 0. } else { 86. }).max(100.),
            ),
            Sense::click_and_drag(),
        );
        let delta = response.drag_delta();
        if response.dragged_by(PointerButton::Primary) {
            if self.survey.is_none() {
                self.follow = false;
            }
            self.yaw += delta.x * 0.008;
            self.pitch = (self.pitch - delta.y * 0.008).clamp(-1.56, 1.56);
            self.dirty = true;
        }
        if response.dragged_by(PointerButton::Secondary) {
            self.pan += delta;
            self.dirty = true;
        }
        let mut moving = response.dragged();
        if response.hovered() {
            let scroll = ui.input(|i| i.smooth_scroll_delta.y);
            if scroll != 0. {
                moving = true;
                let prev = self.zoom;
                self.zoom = (self.zoom * (scroll * 0.002).exp()).clamp(0.2, 40.);
                if let Some(pointer) = response.hover_pos() {
                    let offset = pointer - rect.center();
                    self.pan = offset - (offset - self.pan) * (self.zoom / prev);
                }
                self.dirty = true;
            }
        }
        if let (Some(layer), Some(device)) = (&self.live, gpu)
            && rect.width() > 0.
            && rect.height() > 0.
        {
            use super::live_surface::Camera;
            let size = [rect.width(), rect.height()];
            let pan = [self.pan.x, self.pan.y];
            let camera = if let Some(v) = self.eye() {
                Camera::follow(v.camera_matrix(), size, pan, self.zoom)
            } else {
                let scale = rect.width().min(rect.height() * 1.45) * self.zoom * 0.72 / self.span;
                Camera::orbit(
                    self.center,
                    size,
                    pan,
                    scale,
                    [self.yaw, self.pitch],
                    self.basis(),
                )
            };
            device.paint_layers(
                ui,
                rect,
                camera.draw(layer, true),
                fine.map(|f| camera.draw(f, false)),
            );
            return;
        }
        moving &= self.faces.len() > 600_000 || self.survey.as_ref().is_some_and(|s| s.gaussian);
        self.dirty |= self.moving != moving;
        self.moving = moving;
        if moving {
            ui.ctx().request_repaint();
        }
        self.dpi = if moving {
            0.65
        } else if self.faces.is_empty() {
            1.
        } else {
            ui.ctx().pixels_per_point()
        }
        .min(4096. / rect.width().max(rect.height()).max(1.));
        let [w, h] = [rect.width(), rect.height()].map(|v| (v * self.dpi).max(1.) as usize);
        if self.dirty || self.image.as_ref().is_none_or(|t| t.size() != [w, h]) {
            let img = self.render(w, h);
            if self.survey.is_some() {
                ui.ctx().request_repaint();
            }
            self.image = Some(ui.ctx().load_texture("depth", img, TextureOptions::NEAREST));
            self.dirty = false;
        }
        ui.painter().image(
            self.image.as_ref().unwrap().id(),
            rect,
            Rect::from_min_max(Pos2::ZERO, pos2(1., 1.)),
            Color32::WHITE,
        );
        if preview {
            return;
        }
        if response.clicked()
            && let Some(pos) = response.interact_pointer_pos()
        {
            let xy = (pos - rect.min) / rect.size();
            let idx = (xy.y * h as f32) as usize * w + (xy.x * w as f32) as usize;
            if let Some(&i) = self.ids.get(idx)
                && i != usize::MAX
            {
                if self.picks.len() == 2 || self.survey.is_some() {
                    self.picks.clear()
                }
                self.picks.push(i);
                self.step = self
                    .selection()
                    .and_then(|[a, b]| depthlab_stereo::metrology::step(&self.points, a, b, 5.));
            }
        }
        let mut marks = vec![];
        for &pick in &self.picks {
            if let Some(idx) = self.ids.iter().position(|x| *x == pick) {
                let pos = rect.min
                    + rect.size() * vec2((idx % w) as f32 / w as f32, (idx / w) as f32 / h as f32);
                ui.painter().circle_stroke(pos, 6., (2., Color32::WHITE));
                marks.push(pos);
            }
        }
        if let [a, b] = marks[..] {
            ui.painter().line_segment([a, b], (1., Color32::WHITE));
        }
        if let Some(s) = &self.survey {
            ui.small("Drag to orbit    /    Right-drag to pan    /    Wheel to zoom    /    Click to inspect one estimate");
            if let [i] = self.picks[..] {
                let p = self.points[i];
                let m = s.samples[i];
                ui.label(format!(
                    "Camera Z {:.0} mm    /    Correlation {:.2}    /    {}    /    {}",
                    p.xyz[2],
                    p.confidence,
                    if m.class == 0 {
                        "Unverified"
                    } else {
                        "Checked"
                    },
                    if m.valid {
                        "Camera RGB"
                    } else {
                        "No color sample"
                    }
                ));
            }
            return;
        }
        if let Some(view) = self.range {
            match self.picks[..] {
                [i] if view == RangeView::Station => {
                    let [x, y, z] = self.points[i].xyz;
                    ui.label(format!(
                        "Approx. {:.1} m from camera   /   Z {:.1} m",
                        x.hypot(y).hypot(z) / 1000.,
                        z / 1000.
                    ));
                }
                [i, j] => {
                    let d = [0, 1, 2]
                        .map(|k| (self.points[i].xyz[k] - self.points[j].xyz[k]).powi(2))
                        .iter()
                        .sum::<f32>()
                        .sqrt();
                    ui.label(format!("Approx. {:.1} m between points", d / 1000.));
                }
                _ => {
                    ui.small("Drag to orbit    /    Right-drag to pan    /    Wheel to zoom");
                }
            }
            return;
        }
        ui.small("Drag to orbit    /    Right-drag to pan    /    Wheel to zoom    /    Click two points to measure");
        if let [i] = self.picks[..]
            && self.faces.is_empty()
        {
            let p = self.points[i];
            ui.small(format!(
                "Camera Z  {:.0} mm    /    Match score  {:.2}",
                p.xyz[2], p.confidence
            ));
        }
        if let [a, b] = self.picks[..] {
            let d = [0, 1, 2]
                .map(|k| (self.points[a].xyz[k] - self.points[b].xyz[k]).powi(2))
                .iter()
                .sum::<f32>()
                .sqrt();
            ui.horizontal_wrapped(|ui|{
            ui.colored_label(super::MINT, format!("Point distance {d:.3}"));
            if let Some(s)=self.step{
                ui.label(format!("Step {:.3} · RMS {:.3} · {:.2}°",s.height,s.rms,s.angle_deg)).on_hover_text(format!("Two 5 mm radius patches, at least {} points each. Difference between normal projections {:.3} mm. Assumes native millimeters.",s.count,s.spread));
                ui.label("Reference");
                ui.add(DragValue::new(&mut self.nominal).speed(0.01).range(0.0..=10000.).suffix(" mm"));
                if self.nominal>0. {ui.label(format!("Error {:+.3} mm",s.height-self.nominal));}
            }else{ui.small("For step height, pick two broad parallel flats at least 10 mm apart.");}
            });
        } else {
            ui.label(format!("View center Z {:.1} native units", self.center[2]));
        }
        ui.small(&self.message);
    }
}

#[test]
fn aligned_range_points_are_visible_without_a_correlation_score() {
    let p = Point {
        xyz: [0., 0., 20000.],
        confidence: 0.,
        intensity: 0,
    };
    let mut s = Scene::registered(vec![
        p,
        Point {
            xyz: [0., 0., 2300.],
            ..p
        },
    ]);
    let frame = s.render(540, 300);
    for i in 0..2 {
        let pixel = s.ids.iter().position(|j| *j == i).unwrap();
        assert!(frame.pixels[pixel].b() > 45);
    }
}
#[test]
fn far_live_replacement_keeps_a_manual_clip() {
    let mut p = Point {
        xyz: [0., 0., 500.],
        confidence: 0.9,
        intensity: 15,
    };
    let mut s = Scene::new(vec![p]);
    p.xyz[2] = 20025.;
    s.replace(vec![p]);
    assert_eq!(s.clip, 20025.);
    s.clip = 1500.;
    p.xyz[2] = 20700.;
    s.replace(vec![p]);
    assert_eq!((s.clip, s.clip_limit), (1500., 20700.));
}
#[test]
fn comparison_preserves_view_and_keeps_surface_during_motion() {
    let mut a = Scene::new(vec![
        Point {
            xyz: [-4., -4., 100.],
            confidence: 1.,
            intensity: 1,
        },
        Point {
            xyz: [4., -4., 100.],
            confidence: 1.,
            intensity: 1,
        },
        Point {
            xyz: [0., 4., 100.],
            confidence: 1.,
            intensity: 1,
        },
    ]);
    a.zoom = 1.5;
    a.pan = vec2(2., 3.);
    a.mode = 3;
    a.picks.push(2);
    let mut b = Scene::new(a.points.clone());
    b.faces = vec![[0, 1, 2]];
    b.normals = vec![[0., 0., 1.]; 3];
    a.copy_view(&mut b);
    assert_eq!(a.pan, b.pan);
    assert_eq!(a.zoom, b.zoom);
    assert_eq!(b.mode, 3);
    assert!(b.picks.is_empty());
    b.moving = true;
    b.render(128, 128);
    assert_ne!(b.ids[64 * 128 + 64], usize::MAX);
    b.moving = false;
    b.render(128, 128);
    assert_ne!(b.ids[64 * 128 + 64], usize::MAX);
}

#[test]
fn occlusion_survives_motion_and_face_order() {
    let mut pts = Vec::new();
    for z in [290., 310.] {
        for [x, y] in [[-20., -20.], [20., -20.], [0., 20.]] {
            pts.push(Point {
                xyz: [x, y, z],
                confidence: 1.,
                intensity: 1,
            });
        }
    }
    let mut s = Scene::new(pts);
    s.center = [0., 0., 300.];
    s.normals = vec![[0., 0., 1.]; 6];
    s.faces = vec![[0, 1, 2], [3, 4, 5]];
    for moving in [false, true] {
        s.moving = moving;
        for angle in [0., std::f32::consts::PI] {
            s.yaw = angle;
            for _ in 0..2 {
                s.faces.reverse();
                s.render(128, 128);
                assert_eq!(s.ids[64 * 128 + 64] / 3, usize::from(angle != 0.));
            }
        }
    }
}
