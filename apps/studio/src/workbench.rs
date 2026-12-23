//! Review tools share one camera matrix, geometry and edit history per surface.
use super::{
    MINT, MUTED,
    geometry_tools::{self as t, Measure, REMOVED, SELECTED, V},
    mesh_gpu::{Buffers, Device, Draw},
    viewport::Scene,
};
use eframe::egui::*;
use nalgebra::{Matrix4, Rotation3};
use std::{path::Path, sync::Arc};

pub struct Geometry {
    pub vertices: Vec<[f32; 7]>,
    pub faces: Vec<[u32; 3]>,
}
impl Geometry {
    pub fn at(&self, i: u32) -> V {
        V::from_column_slice(&self.vertices[i as usize][..3])
    }
    #[cfg(test)]
    pub fn fixture() -> Self {
        let mut vertices = Vec::new();
        for z in [-0.5, 0.5] {
            for [x, y] in [[-0.8, -0.8], [0.8, -0.8], [0., 0.8]] {
                vertices.push([x, y, z, 0., 0., 1., 1.]);
            }
        }
        Self {
            vertices,
            faces: vec![[0, 1, 2], [3, 4, 5]],
        }
    }
}
#[derive(Clone)]
pub struct View {
    basis: Rotation3<f32>,
    center: V,
    span: f32,
    pan: Vec2,
    zoom: f32,
    pitch: f32,
    yaw: f32,
}
impl View {
    fn camera(&self, r: Rect, depth: f32) -> (Matrix4<f32>, Rotation3<f32>) {
        let rot = self.rotation();
        let k = 1.75 * self.zoom * r.width().min(r.height() * 1.45) / self.span;
        let mut m =
            Matrix4::new_nonuniform_scaling(&V::new(-k / r.width(), k / r.height(), 1. / depth))
                * rot.to_homogeneous()
                * Matrix4::new_translation(&-self.center);
        m[(0, 3)] += self.pan.x * 2. / r.width();
        m[(1, 3)] -= self.pan.y * 2. / r.height();
        (m, rot)
    }
    fn rotation(&self) -> Rotation3<f32> {
        self.orbit_rotation() * self.basis
    }
    fn orbit_rotation(&self) -> Rotation3<f32> {
        Rotation3::from_axis_angle(&V::x_axis(), self.pitch)
            * Rotation3::from_axis_angle(&V::y_axis(), self.yaw)
    }
    fn fit(&mut self, lo: V, hi: V) {
        self.center = (lo + hi) * 0.5;
        let extent = self.rotation().matrix().abs() * (hi - lo);
        self.span = extent.x.max(extent.y * 1.45).max(0.01);
        self.pan = Vec2::ZERO;
        self.zoom = 1.;
    }
    fn orientation(&self) -> &'static str {
        let direction = self.orbit_rotation().inverse() * (-V::z());
        if direction.y.abs() > 0.9999 {
            return if direction.y > 0. {
                "Top view"
            } else {
                "Bottom view"
            };
        }
        if direction.x.abs() > 0.9999 {
            return if direction.x > 0. {
                "Left view"
            } else {
                "Right view"
            };
        }
        if direction.iter().all(|v| (v.abs() - 0.57735).abs() < 0.001) {
            return "Isometric";
        }
        if direction.z > 0.98 {
            "Back view"
        } else if direction.z < -0.98 {
            "Front view"
        } else {
            "Orbit view"
        }
    }
    fn orbit(&mut self, delta: Vec2) {
        self.yaw += delta.x * 0.008;
        self.pitch = (self.pitch - delta.y * 0.008)
            .clamp(-std::f32::consts::FRAC_PI_2, std::f32::consts::FRAC_PI_2);
    }
    fn wheel(&mut self, offset: Vec2, delta: f32) {
        let scale = (self.zoom * (delta * 0.0025).exp()).clamp(0.05, 200.);
        self.pan = offset + (self.pan - offset) * (scale / self.zoom);
        self.zoom = scale;
    }
}
#[derive(PartialEq, Eq, Clone, Copy)]
enum Tool {
    Orbit,
    Select,
    Measure,
    Section,
}
pub struct Bench {
    leveled: Option<bool>,
    room: crate::room::plan::Review,
    rgb: crate::tint::Review,
    pub view: View,
    g: Arc<Geometry>,
    buf: Arc<Buffers>,
    history: t::History,
    min: V,
    max: V,
    tool: Tool,
    material: i32,
    evidence: bool,
    confidence: bool,
    light: f32,
    wire: bool,
    drag: super::mesh_input::Gesture,
    picks: Vec<V>,
    step: Option<depthlab_stereo::metrology::Step>,
    nominal: f64,
    measure: Measure,
    export: super::mesh_export::Export,
    axis: usize,
    level: f32,
    lines: Arc<Vec<[V; 2]>>,
    slice: Option<(usize, f32)>,
    notice: String,
}
impl Bench {
    pub fn new(scene: &Scene) -> Self {
        let mut min = V::repeat(f32::MAX);
        let mut max = V::repeat(f32::MIN);
        let vertices = scene
            .points
            .iter()
            .enumerate()
            .map(|(i, p)| {
                let [x, y, z] = p.xyz;
                let point = V::from(p.xyz);
                min = min.inf(&point);
                max = max.sup(&point);
                let [a, b, c] = scene.normals.get(i).copied().unwrap_or([0., 0., 1.]);
                [x, y, z, a, b, c, p.confidence]
            })
            .collect();
        let g = Arc::new(Geometry {
            vertices,
            faces: scene.faces.iter().map(|f| f.map(|k| k as u32)).collect(),
        });
        let home = View {
            basis: Rotation3::identity(),
            center: (min + max) * 0.5,
            span: (max.x - min.x).max((max.y - min.y) * 1.45).max(0.01),
            pan: Vec2::ZERO,
            zoom: 1.,
            pitch: 0.,
            yaw: 0.,
        };
        let buf = Arc::new(Buffers {
            ordinary: g.faces.clone(),
            selected: Vec::new(),
        });
        Self {
            // The live cloud uses percentiles to suppress outliers. Finished
            // geometry must open with all of its extremities visible.
            leveled: None,
            level: home.center.z,
            view: home,
            history: t::History::new(g.faces.len()),
            g,
            buf,
            min,
            max,
            tool: Tool::Orbit,
            material: 0,
            room: Default::default(),
            rgb: Default::default(),
            evidence: scene.evidence,
            confidence: false,
            light: 125.,
            wire: false,
            drag: Default::default(),
            picks: vec![],
            step: None,
            nominal: 0.,
            measure: Measure::Distance,
            export: Default::default(),
            axis: 2,
            lines: Default::default(),
            slice: None,
            notice: String::new(),
        }
    }
    pub fn span_picks(&self) -> Option<[[f32; 3]; 2]> {
        if self.measure != Measure::Distance {
            return None;
        }
        let [a, b] = self.picks.as_slice() else {
            return None;
        };
        Some([(*a).into(), (*b).into()])
    }
    fn changed(&mut self) {
        self.export.changed(&self.history.states);
        let mut ids = Buffers::default();
        for (&f, &s) in self.g.faces.iter().zip(self.history.states.iter()) {
            match s {
                SELECTED => ids.selected.push(f),
                REMOVED => (),
                _ => ids.ordinary.push(f),
            }
        }
        self.buf = Arc::new(ids);
        self.slice = None;
        self.picks.clear();
        self.step = None;
        self.notice.clear();
    }
    fn flat_step(&self) -> Option<depthlab_stereo::metrology::Step> {
        let [a, b] = self.span_picks()?;
        // Restrict the fit to vertices still incident on retained triangles.
        let mut visible = vec![false; self.g.vertices.len()];
        for f in self.buf.ordinary.iter().chain(&self.buf.selected) {
            for &i in f {
                visible[i as usize] = true;
            }
        }
        let pts: Vec<_> = visible
            .into_iter()
            .enumerate()
            .filter_map(|(i, ok)| {
                let p = self.g.at(i as u32);
                (ok && (p - V::from(a))
                    .norm_squared()
                    .min((p - V::from(b)).norm_squared())
                    < 25.01)
                    .then(|| depthlab_stereo::Point {
                        xyz: p.into(),
                        intensity: 0,
                        confidence: 1.,
                    })
            })
            .collect();
        depthlab_stereo::metrology::step(&pts, a, b, 5.)
    }
    pub fn edited(&self) -> bool {
        self.export.unsaved_trim()
    }
    fn edit(&mut self, ui: &mut Ui) {
        let keys = ui.memory(|m| m.focused().is_none());
        let n = self.buf.selected.len();
        let rest = self.buf.ordinary.len();
        let mut changed = false;
        ui.horizontal_wrapped(|ui| {
            ui.colored_label(MINT, format!("{n} selected"));
            if ui
                .add_enabled(n > 0, Button::new("Frame selection"))
                .on_hover_text("Zoom to the selected triangles without removing anything")
                .clicked()
            {
                let mut lo = V::repeat(f32::INFINITY);
                let mut hi = V::repeat(f32::NEG_INFINITY);
                for f in &self.buf.selected {
                    for &i in f {
                        let v = self.g.at(i);
                        lo = lo.inf(&v);
                        hi = hi.sup(&v);
                    }
                }
                self.view.fit(lo, hi);
            }
            if ui.button("Invert").clicked() {
                changed = self.history.apply(|_, s| 1 - s);
            }
            if ui.add_enabled(n > 0, Button::new("Clear")).clicked() {
                changed = self.history.apply(|_, _| 0);
            }
            let delete = ui
                .add_enabled(n > 0 && rest > 0, Button::new("Remove selected"))
                .clicked()
                || (keys && ui.input(|i| i.key_pressed(Key::Delete)));
            if n > 0 && rest > 0 && delete {
                changed = self
                    .history
                    .apply(|_, s| if s == SELECTED { REMOVED } else { 0 });
            }
            if ui
                .add_enabled(n > 0 && rest > 0, Button::new("Keep only"))
                .clicked()
            {
                changed = self
                    .history
                    .apply(|_, s| if s == SELECTED { 0 } else { REMOVED });
            }
            for (redo, enabled, title) in [
                (false, self.history.undoable(), "Undo"),
                (true, self.history.redoable(), "Redo"),
            ] {
                if ui.add_enabled(enabled, Button::new(title)).clicked()
                    || ui.input(|i| {
                        keys && i.modifiers.command
                            && i.key_pressed(if redo { Key::Y } else { Key::Z })
                    })
                {
                    changed |= self.history.step(redo);
                }
            }
        });
        if changed {
            self.changed();
        }
        ui.colored_label(MUTED,"Left drag selects through layers. Click a piece. Shift adds, Ctrl subtracts. Right drag orbits. Middle drag pans.");
    }
    fn toolbar(&mut self, ui: &mut Ui, path: &Path) {
        ui.horizontal_wrapped(|ui| {
            for (tool, title) in [
                (Tool::Orbit, "Orbit"),
                (Tool::Select, "Trim"),
                (Tool::Measure, "Measure"),
                (Tool::Section, "Section"),
            ] {
                if ui.selectable_value(&mut self.tool, tool, title).clicked() {
                    self.room.open=false;
                    self.drag = Default::default();
                    self.notice.clear();
                }
            }
            ui.separator();
            if ui
                .button("Front")
                .on_hover_text("Return to the upright front and fit the scene (F)")
                .clicked()
                || (ui.memory(|m| m.focused().is_none())
                    && ui.input(|i| i.key_pressed(Key::F) && i.modifiers.is_none()))
            {
                self.room.open=false;
                self.view.yaw = 0.;
                self.view.pitch = 0.;
                self.view.fit(self.min, self.max);
            }
            if let Some(up)=self.room.up(path,&self.g){
                let mut enabled=self.leveled.unwrap_or(true);
                let changed=ui.checkbox(&mut enabled,"Gravity").on_hover_text("Keep the room upright using the recorded IMU. Measurements and XYZ sections stay in scanner coordinates.").changed();
                if self.leveled.is_none() || changed{
                    self.leveled=Some(enabled);
                    self.view.basis=if enabled{crate::room::level::basis(up)}else{Rotation3::identity()};
                    self.view.fit(self.min,self.max);
                }
            }
            self.room.buttons(ui,path,&self.g,self.history.states.contains(&REMOVED));
            if self.room.open {
                if ui.button("Back to 3D").clicked(){self.room.open=false;}
                return;
            }
            if self.room.coverage{self.rgb.active=false;}
            self.rgb.toolbar(ui,path,||self.g.clone());
            if self.rgb.active{self.room.coverage=false;}
            if self.rgb.active {self.confidence=false;}
            if self.evidence {
                let hint="Color by repeated depth support and consistency. Strong areas can still have systematic error.";
                ui.toggle_value(&mut self.confidence,"Confidence").on_hover_text(hint);
                if self.confidence {
                    self.rgb.active=false;
                    ui.colored_label(Color32::from_rgb(250,126,42),"Weak");
                    ui.colored_label(Color32::from_rgb(40,220,197),"Strong");
                }
            }
            ui.menu_button("Appearance", |ui| {
                ui.set_min_width(218.);
                ui.strong("Surface");
                for (i, v) in ["Ice", "Clay", "Metal", "Depth", "Normals"]
                    .into_iter()
                    .enumerate()
                {
                    if ui.selectable_value(&mut self.material, i as i32, v).clicked(){self.room.coverage=false;self.confidence=false;self.rgb.active=false;}
                }
                ui.separator();
                ui.checkbox(&mut self.wire, "Wireframe");
                if self.material < 3 {
                    ui.add(
                        Slider::new(&mut self.light, 0.0..=360.)
                            .text("Light angle")
                            .show_value(false),
                    );
                }
            });
            ui.separator();
            self.export.ui(
                ui,
                path,
                &self.g,
                &self.history.states,
                &self.lines,
                self.tool == Tool::Section,
            );
        });
        if self.room.open {
            return;
        }
        match self.tool {
            Tool::Select => self.edit(ui),
            Tool::Measure => {
                ui.horizontal_wrapped(|ui| {
                    for m in [
                        Measure::Distance,
                        Measure::Diameter,
                        Measure::Plane,
                        Measure::Angle,
                    ] {
                        if ui
                            .selectable_value(&mut self.measure, m, m.title())
                            .changed()
                        {
                            self.picks.clear();self.step=None;
                        }
                    }
                    if ui.button("Reset picks").clicked() {
                        self.picks.clear();self.step=None;
                    }
                    if let Some(v) = self.measure.value(&self.picks) {
                        ui.colored_label(
                            MINT,
                            format!(
                                "{v:.3} {}",
                                if self.measure == Measure::Angle {
                                    "deg"
                                } else {
                                    "mm"
                                }
                            ),
                        );
                        if let Some(s)=&self.step{
                            ui.label(format!("Step {:.3} mm   RMS {:.3}",s.height,s.rms)).on_hover_text(format!("5 mm patches, {} or more vertices, {:.2} deg apart. Normal spread {:.3} mm.",s.count,s.angle_deg,s.spread));
                            ui.label("Reference");
                            ui.add(DragValue::new(&mut self.nominal).speed(0.01).range(0.0..=10000.).suffix(" mm"));
                            if self.nominal>0.{ui.label(format!("Error {:+.3} mm",s.height-self.nominal));}
                        }
                    } else if self.picks.len() == self.measure.count() {
                        ui.colored_label(Color32::YELLOW, "Degenerate picks");
                    } else {
                        ui.small(self.measure.hint());
                    }
                });
            }
            Tool::Section => {
                ui.horizontal_wrapped(|ui| {
                    for (i, name) in ["X", "Y", "Z"].iter().enumerate() {
                        if ui.selectable_value(&mut self.axis, i, *name).changed() {
                            self.level = self.view.center[i];
                        }
                    }
                    let k = self.axis;
                    ui.add(
                        Slider::new(&mut self.level, self.min[k]..=self.max[k])
                            .suffix(" mm")
                            .max_decimals(3),
                    );
                    if self.slice != Some((k, self.level)) {
                        self.lines =
                            Arc::new(t::section(&self.g, &self.history.states, k, self.level));
                        self.slice = Some((k, self.level));
                    }
                    ui.small(format!("{} segments", self.lines.len()));
                });
            }
            Tool::Orbit => {
                ui.horizontal_wrapped(|ui| {
                    if ui.button("Fit view").clicked() {
                        self.view.fit(self.min, self.max);
                    }
                    for (label, p, y) in [
                        ("Rear", 0., std::f32::consts::PI),
                        ("Left", 0., std::f32::consts::FRAC_PI_2),
                        ("Right", 0., -std::f32::consts::FRAC_PI_2),
                        ("Top", -std::f32::consts::FRAC_PI_2, 0.),
                        ("Bottom", std::f32::consts::FRAC_PI_2, 0.),
                    ] {
                        if ui.button(label).clicked() {
                            self.view.pitch = p;
                            self.view.yaw = y;
                            self.view.fit(self.min, self.max);
                        }
                    }
                    ui.colored_label(MUTED, "Drag to orbit    Right drag to pan    Wheel to zoom");
                });
            }
        }
    }
    fn mark(&mut self, ui: &Ui, m: &Matrix4<f32>, r: Rect, a: Pos2, b: Pos2) {
        let mods = ui.input(|i| i.modifiers);
        let g = &self.g;
        let mask = if a.distance(b) < 4. {
            let Some((id, _)) = t::pick(g, &self.history.states, m, r, b, [0.; 4]) else {
                self.notice = "Click a surface to select an island".into();
                return;
            };
            Some(t::component(g, &self.history.states, id))
        } else {
            None
        };
        let rect = Rect::from_two_pos(a, b);
        if self.history.apply(|i, old| {
            let inside = mask.as_ref().map_or_else(
                || {
                    let [u, v, w] = g.faces[i];
                    rect.contains(t::project(m, (g.at(u) + g.at(v) + g.at(w)) / 3., r))
                },
                |mask| mask[i],
            );
            if inside {
                u8::from(!mods.command)
            } else if mods.shift || mods.command {
                old
            } else {
                0
            }
        }) {
            self.changed();
        }
    }
    pub fn landmarks(&mut self, ui: &mut Ui, device: Device, preview: bool) {
        self.tool = if preview { Tool::Orbit } else { Tool::Measure };
        self.canvas(ui, device, !preview);
    }
    pub fn highlight_from(&mut self, face: usize) {
        let all = &self.g.faces;
        self.buf = Arc::new(Buffers {
            ordinary: all[..face].to_vec(),
            selected: all[face..].to_vec(),
        });
    }
    pub fn geometry(&self) -> Arc<Geometry> {
        self.g.clone()
    }
    pub fn marks(&mut self) -> &mut Vec<V> {
        &mut self.picks
    }
    pub fn ui(&mut self, ui: &mut Ui, path: &Path, device: Device) {
        self.toolbar(ui, path);
        if self.room.open {
            if let Some(surface) = self
                .room
                .show(ui, path, &self.g, self.leveled.unwrap_or(true))
            {
                // These overlays have no selection, measurement or export path.
                self.tool = Tool::Orbit;
                if !surface.inferred {
                    ui.horizontal_wrapped(|ui| self.rgb.toolbar(ui, path, || self.g.clone()));
                }
                self.draw_layer(ui, device, false, Some(surface));
            }
        } else {
            self.canvas(ui, device, false);
        }
    }
    fn canvas(&mut self, ui: &mut Ui, device: Device, landmarks: bool) {
        self.draw_layer(ui, device, landmarks, None);
    }
    fn draw_layer(
        &mut self,
        ui: &mut Ui,
        device: Device,
        landmarks: bool,
        layer: Option<crate::room::layers::Surface>,
    ) {
        let (r, response) = ui.allocate_exact_size(
            ui.available_size().max(vec2(32., 60.)),
            Sense::click_and_drag(),
        );
        let painter = ui.painter_at(r);
        painter.rect_filled(r, 4., Color32::from_rgb(11, 18, 25));
        let mouse = response
            .interact_pointer_pos()
            .or(response.hover_pos())
            .unwrap_or(r.center());
        if response.hovered() {
            self.view
                .wheel(mouse - r.center(), ui.input(|i| i.smooth_scroll_delta.y));
        }
        let trim = self.tool == Tool::Select;
        let motion = self.drag.read(ui, r, trim);
        self.view.pan += motion.pan;
        self.view.orbit(motion.orbit);
        let (m, rotation) = self
            .view
            .camera(r, (self.max - self.min).norm().max(1.) * 1.2);
        let mut cut = [0.; 4];
        if self.tool == Tool::Section {
            cut[self.axis] = 1.;
            cut[3] = self.level;
        }
        if trim && let Some((a, b)) = motion.selection {
            self.mark(ui, &m, r, a, b);
        } else if response.clicked() && !super::view_cube::area(r).contains(mouse) {
            self.notice.clear();
            if self.tool == Tool::Select {
                self.mark(ui, &m, r, mouse, mouse);
            }
            if self.tool == Tool::Measure {
                if let Some((_, p)) = t::pick(&self.g, &self.history.states, &m, r, mouse, cut) {
                    if !landmarks && self.picks.len() == self.measure.count() {
                        self.picks.clear();
                        self.step = None;
                    }
                    self.picks.push(p);
                    if !landmarks {
                        self.step = self.flat_step();
                    }
                } else {
                    self.notice = "No surface here".into();
                }
            }
        }
        let (model, faces, inferred) = if let Some(v) = layer {
            (v.g, v.buf, v.inferred)
        } else {
            (self.g.clone(), self.buf.clone(), false)
        };
        let n = faces.selected.len() + faces.ordinary.len();
        device.paint(
            ui,
            r,
            Draw {
                model,
                colors: if inferred {
                    None
                } else {
                    self.room.layer().or_else(|| self.rgb.selected())
                },
                faces,
                matrix: m,
                rotation: rotation.into_inner(),
                material: if inferred {
                    1
                } else if self.confidence && !self.room.open {
                    7
                } else {
                    self.material
                },
                light: self.light.to_radians(),
                wire: self.wire,
                cut,
            },
        );
        if let Some((pitch, yaw)) = super::view_cube::draw(ui, r, self.view.orbit_rotation()) {
            self.drag = Default::default();
            self.view.pitch = pitch;
            self.view.yaw = yaw;
            self.view.fit(self.min, self.max);
            ui.ctx().request_repaint();
        }
        if r.width() > 280. && r.height() > 300. {
            // Native left-camera basis, rotated with the mesh.
            let o = r.right_bottom() - vec2(52., 52.);
            let mut axes = [
                (V::x(), "X", Color32::from_rgb(255, 131, 118)),
                (V::y(), "Y", MINT),
                (V::z(), "Z", Color32::LIGHT_BLUE),
            ];
            axes.sort_by(|a, b| (rotation * b.0).z.total_cmp(&(rotation * a.0).z));
            painter.circle_filled(o, 43., Color32::from_black_alpha(135));
            for (axis, name, col) in axes {
                let v = rotation * axis;
                let dir = vec2(-v.x, -v.y);
                painter.line_segment([o, o + dir * 26.], (1.7, col));
                let label = if dir.length() < 0.23 {
                    format!("{name}{}", if v.z > 0. { " in" } else { " out" })
                } else {
                    name.to_owned()
                };
                painter.text(
                    o + dir * 34.,
                    Align2::CENTER_CENTER,
                    label,
                    FontId::monospace(12.),
                    col,
                );
            }
        }
        if let Some(a) = self.drag.pending() {
            painter.rect(
                Rect::from_two_pos(a, mouse),
                0.,
                MINT.gamma_multiply(0.14),
                Stroke::new(1., MINT),
                StrokeKind::Inside,
            );
        }
        let project = |&p: &V| t::project(&m, p, r);
        if self.tool == Tool::Section {
            for line in self
                .lines
                .iter()
                .step_by(self.lines.len().div_ceil(60000).max(1))
            {
                painter.line_segment([project(&line[0]), project(&line[1])], (1.6, MINT));
            }
        }
        if self.tool == Tool::Measure {
            for pair in self.picks.windows(2) {
                painter.line_segment([project(&pair[0]), project(&pair[1])], (2., MINT));
            }
            for (i, point) in self.picks.iter().enumerate() {
                let p = project(point);
                painter.circle_filled(p, 8., MINT);
                painter.text(
                    p,
                    Align2::CENTER_CENTER,
                    i + 1,
                    FontId::proportional(12.),
                    Color32::BLACK,
                );
            }
        }

        let label = format!(
            "{n} triangles   /   {:.0}%   /   {}   {}",
            self.view.zoom * 100.,
            self.view.orientation(),
            self.notice
        );
        let pos = r.left_bottom() + vec2(12., -12.);
        let font = FontId::monospace(12.);
        let tint = if self.view.orientation() == "Back view" {
            Color32::from_rgb(255, 188, 94)
        } else {
            MINT
        };
        let bounds = painter.layout_no_wrap(label, font, tint);
        let corner = pos - vec2(0., bounds.size().y);
        painter.rect_filled(
            Rect::from_min_size(corner, bounds.size()).expand(5.),
            4.,
            Color32::from_black_alpha(188),
        );
        painter.galley(corner, bounds, tint);
    }
}
#[test]
fn orbit_and_zoom_keep_picks_under_the_cursor() {
    let rect = Rect::from_min_size(pos2(19., 5.), vec2(900., 500.));
    let mut view = View {
        basis: Rotation3::identity(),
        center: V::zeros(),
        span: 4.,
        pan: vec2(9., -4.),
        zoom: 1.,
        pitch: 0.21,
        yaw: 0.3,
    };
    let p = V::new(0., 0., -0.5);
    let xy = t::project(&view.camera(rect, 8.).0, p, rect);
    view.wheel(xy - rect.center(), 180.);
    let m = view.camera(rect, 8.).0;
    assert!(xy.distance(t::project(&m, p, rect)) < 0.001);
    let hit = t::pick(&Geometry::fixture(), &[0, 0], &m, rect, xy, [0.; 4]).unwrap();
    assert!((hit.1 - p).norm() < 0.0001);
}

#[test]
fn native_orientation_and_orbit_follow_the_pointer() {
    let r = Rect::from_min_size(Pos2::ZERO, vec2(800., 600.));
    let mut view = View {
        basis: Rotation3::identity(),
        center: V::zeros(),
        span: 4.,
        pan: Vec2::ZERO,
        zoom: 1.,
        yaw: 0.,
        pitch: 0.,
    };
    let front = V::new(0., 0., -1.);
    let m = view.camera(r, 4.).0;
    let left_top = t::project(&m, V::new(0.5, 0.25, 0.), r);
    assert!(left_top.x < 400. && left_top.y < 300.);
    assert_eq!(view.orientation(), "Front view");
    view.orbit(vec2(14., 17.));
    let moved = t::project(&view.camera(r, 4.).0, front, r);
    assert!(moved.x > 400. && moved.y > 300.);
    view.yaw = std::f32::consts::PI;
    assert_eq!(view.orientation(), "Back view");
}

#[test]
fn fit_keeps_top_and_side_extents_visible() {
    let mut view = View {
        basis: Rotation3::identity(),
        center: V::zeros(),
        span: 1.,
        pan: Vec2::ZERO,
        zoom: 3.,
        yaw: 0.,
        pitch: 0.,
    };
    let rect = Rect::from_min_size(Pos2::ZERO, vec2(960., 540.));
    let min = V::new(-210., -100., 190.);
    let max = V::new(340., 170., 960.);
    for (p, y) in [
        (-std::f32::consts::FRAC_PI_2, 0.),
        (0., -std::f32::consts::FRAC_PI_2),
        (0.34, 0.76),
    ] {
        view.pitch = p;
        view.yaw = y;
        view.fit(min, max);
        let m = view.camera(rect, 1000.).0;
        for i in 0..8 {
            let v = V::from_fn(|k, _| if i & (1 << k) == 0 { min[k] } else { max[k] });
            assert!(rect.contains(t::project(&m, v, rect)));
        }
    }
}

#[test]
fn opening_a_mesh_frames_sparse_extremities_even_with_a_dense_center() {
    let mut vertices = vec![V::zeros(); 997];
    vertices.extend([
        V::new(150., -22., 0.),
        V::new(-80., 200., 0.),
        V::new(1., -107., 0.),
    ]);
    let scene = super::scan::render(depthlab_stereo::tracking::Mesh {
        vertices,
        faces: vec![[997, 998, 999]],
    });
    let bench = Bench::new(&scene);
    for size in [vec2(1210., 650.), vec2(480., 640.)] {
        let rect = Rect::from_min_size(Pos2::ZERO, size);
        let mat = bench.view.camera(rect, 1000.).0;
        for id in 997..=999 {
            assert!(rect.contains(t::project(&mat, bench.g.at(id), rect)));
        }
    }
}
