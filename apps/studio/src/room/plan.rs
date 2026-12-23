//! Gravity referenced section and editable measured runs. Edits live only in
//! this draft. Export an SVG at native millimeter scale to keep them.
use super::{
    finish::metadata::Data,
    planes::{Survey, V},
};
use crate::{MINT, MUTED, workbench::Geometry};
use eframe::egui::*;
use std::{
    fs::File,
    io::{self, Write},
    path::{Path, PathBuf},
    sync::Arc,
};
type Line = [Pos2; 2];

#[derive(Default)]
pub struct Review {
    data: Option<Data>,
    plan: Option<Plan>,
    ranges: bool,
    aligned: bool,
    measured: bool,
    range_view: Option<Box<crate::viewport::Scene>>,
    range_available: Option<bool>,
    colors: Option<crate::tint::Colors>,
    pub coverage: bool,
    pub open: bool,
    bad: bool,
}
impl Review {
    pub fn up(&mut self, path: &Path, g: &Geometry) -> Option<V> {
        if self.data.is_none() && !self.bad && path.with_extension("room").is_file() {
            self.data = Data::read(path, g.vertices.len());
            self.bad = self.data.is_none();
        }
        self.data.as_ref()?.up
    }
    pub fn buttons(&mut self, ui: &mut Ui, path: &Path, g: &Geometry, trimmed: bool) {
        if !path.with_extension("room").is_file() {
            return;
        }
        if self.bad {
            ui.label("Room data unavailable");
            return;
        }
        let a = ui
            .selectable_label(self.coverage, "Coverage")
            .on_hover_text("Color the mesh by agreement with sampled depth frames")
            .clicked();
        let b = ui
            .add_enabled(
                !trimmed,
                Button::selectable(self.open && !self.ranges, "Floor plan"),
            )
            .on_hover_text("Slice the gravity-aligned room, edit wall runs and export SVG")
            .on_disabled_hover_text("Undo trim to use the original room survey")
            .clicked();
        let extended = *self.range_available.get_or_insert_with(|| {
            use std::io::Read;
            let mut tag = [0; 8];
            File::open(path.with_extension("room"))
                .and_then(|mut f| f.read_exact(&mut tag))
                .is_ok()
                && matches!(&tag, b"DLROOM2 " | b"DLROOM3 ")
        });
        let range = extended && ui.add_enabled(!trimmed,Button::selectable(self.open && self.ranges, "Room points"))
            .on_hover_text("Inspect recovered stereo returns, aligned measurements or the best stationary view")
            .on_disabled_hover_text("Undo trim to inspect original measurements").clicked();
        if (a || b || range) && self.data.is_none() {
            self.data = Data::read(path, g.vertices.len());
            self.bad = self.data.is_none();
        }
        let Some(d) = &self.data else {
            return;
        };
        if a {
            self.open = false;
            self.coverage = !self.coverage;
            self.colors.get_or_insert_with(|| {
                Arc::new(
                    d.support
                        .iter()
                        .map(|&n| match n {
                            0 | 1 => [244, 128, 65, 255],
                            2..=4 => [244, 205, 100, 255],
                            _ => [48, 192, 177, 255],
                        })
                        .collect(),
                )
            });
        }
        if range {
            self.open = !self.open || !self.ranges;
            self.ranges = true;
            self.measured = !d.recovered.is_empty();
            self.range_view = None;
            self.coverage = false;
        }
        if b {
            self.open = !self.open || self.ranges;
            self.ranges = false;
            self.coverage = false;
            if let Some(up) = d.up {
                self.plan.get_or_insert_with(|| Plan::new(d, g, up));
            }
        }
        if self.coverage {
            ui.colored_label(Color32::from_rgb(244, 128, 65), "0-1");
            ui.colored_label(Color32::from_rgb(244, 205, 100), "2-4");
            ui.colored_label(MINT, "5+ sampled frames");
        }
    }
    pub fn layer(&self) -> Option<crate::tint::Colors> {
        self.colors.as_ref().filter(|_| self.coverage).cloned()
    }
    pub fn show(&mut self, ui: &mut Ui, path: &Path, g: &Geometry) {
        if self.ranges {
            let Some(data) = self.data.as_ref() else {
                return;
            };
            let single = data.station.as_deref().unwrap_or_default();
            if single.is_empty() && data.far.is_empty() && data.recovered.is_empty() {
                ui.label("No repeatable distant points. Hold still for a second on a well-lit, textured wall or doorway.");
                return;
            }
            if single.is_empty() {
                self.aligned = true;
            }
            ui.horizontal_wrapped(|ui| {
                let old=(self.aligned,self.measured);
                if !data.recovered.is_empty() && ui.selectable_label(self.measured,"Recovered points")
                .on_hover_text("Measured stereo returns in at least three separated frames, including areas without triangles").clicked(){self.measured=true;}

                ui.add_enabled_ui(!single.is_empty(), |ui| {
                    if ui.selectable_label(!self.measured && !self.aligned, "Best stationary view").clicked(){self.measured=false;self.aligned=false;}
                });
                ui.add_enabled_ui(!data.far.is_empty(), |ui| {
                    if ui.selectable_label(!self.measured && self.aligned,"Aligned map").clicked(){self.measured=false;self.aligned=true;}
                });
                if old != (self.aligned,self.measured) {
                    self.range_view = None;
                }
                if self.measured {
                    ui.label(format!("{} repeated cells   /   No gap filling", data.recovered.len()));
                }else{ui.label(format!("{} repeated distant cells in map", data.far.len()));}
            });
            self.range_view
                .get_or_insert_with(|| {
                    if self.measured {
                        let points = data
                            .recovered
                            .iter()
                            .map(|&v| depthlab_stereo::Point {
                                xyz: v.into(),
                                confidence: 0.,
                                intensity: 0,
                            })
                            .collect();
                        return Box::new(crate::viewport::Scene::registered(points));
                    }
                    if !self.aligned {
                        return Box::new(crate::viewport::Scene::station(single.to_vec()));
                    }
                    let stride = g.vertices.len().div_ceil(150000).max(1);
                    let near = (0..g.vertices.len())
                        .step_by(stride)
                        .filter(|&i| data.support[i] >= 2)
                        .map(|i| g.at(i as u32));
                    let pts = near
                        .chain(data.far.iter().copied())
                        .map(|p| depthlab_stereo::Point {
                            xyz: p.into(),
                            confidence: 0.,
                            intensity: 0,
                        })
                        .collect();
                    Box::new(crate::viewport::Scene::registered(pts))
                })
                .ui(ui, path);
        } else if let Some(plan) = &mut self.plan {
            plan.show(ui, path, g);
        } else {
            ui.label("Insufficient quiet motion samples to level this scan. Hold still for a second during the next pass.");
        }
    }
}

struct Plan {
    survey: Survey,
    points: Vec<V>,
    projected: Vec<V>,
    far: Vec<Pos2>,
    show_far: bool,
    show_context: bool,
    low: f32,
    high: f32,
    z: f32,
    section: Vec<Line>,
    auto: Vec<Line>,
    walls: Vec<Line>,
    summary: String,
    status: String,
    drag: Option<(usize, usize)>,
    start: Option<Pos2>,
    add: bool,
    undo: Vec<Vec<Line>>,
    bounds: Rect,
}
impl Plan {
    fn new(data: &Data, g: &Geometry, up: V) -> Self {
        let mut points = Vec::new();
        let mut bounds = Rect::NOTHING;
        let mut low = f32::INFINITY;
        let mut high = f32::NEG_INFINITY;
        for (i, &n) in data.support.iter().enumerate() {
            if n >= 2 {
                points.push(g.at(i as u32));
            }
        }
        let survey = Survey::measured(&points, &data.recovered, up);
        points.extend_from_slice(&data.recovered);
        let projected = g
            .vertices
            .iter()
            .map(|p| {
                let v = V::from_column_slice(&p[..3]);
                let [x, y] = survey.flat(v);
                let z = v.dot(&up);
                low = low.min(z);
                high = high.max(z);
                bounds.extend_with(pos2(x, y));
                V::new(x, y, z)
            })
            .collect();
        let far = data
            .far
            .iter()
            .map(|&p| Pos2::from(survey.flat(p)))
            .collect();
        for p in &data.recovered {
            bounds.extend_with(Pos2::from(survey.flat(*p)));
            low = low.min(p.dot(&up));
            high = high.max(p.dot(&up));
        }
        let z = survey.level.map_or(0., |f| f + 1000.).clamp(low, high);
        let mut plan = Self {
            survey,
            points,
            projected,
            far,
            show_far: false,
            show_context: true,
            low,
            high,
            z,
            section: vec![],
            auto: vec![],
            walls: vec![],
            summary: data.summary.clone(),
            status: String::new(),
            drag: None,
            start: None,
            add: false,
            undo: vec![],
            bounds,
        };
        plan.cut(g);
        plan
    }
    fn cut(&mut self, g: &Geometry) {
        self.section.clear();
        for face in &g.faces {
            let v = face.map(|i| self.projected[i as usize]);
            let mut pair = [Pos2::ZERO; 2];
            let mut n = 0;
            for k in 0..3 {
                let (a, b) = (v[k], v[(k + 1) % 3]);
                if (a.z < self.z) != (b.z < self.z) {
                    let p = a + (b - a) * ((self.z - a.z) / (b.z - a.z));
                    pair[n] = pos2(p.x, p.y);
                    n += 1;
                }
            }
            if n == 2 {
                self.section.push(pair);
            }
        }
        self.auto = self
            .survey
            .walls(self.z, &self.points)
            .into_iter()
            .map(|l| l.map(Pos2::from))
            .collect();
        self.walls.clone_from(&self.auto);
        self.drag = None;
        self.undo.clear();
        self.start = None;
        self.status.clear();
    }
    fn extent(&self) -> Rect {
        let mut r = self.bounds;
        if self.show_far {
            for &p in &self.far {
                r.extend_with(p);
            }
        }
        r
    }
    fn export(&self, path: &Path) -> io::Result<PathBuf> {
        let mut bounds = self.extent();
        for &p in self.walls.iter().flatten() {
            bounds.extend_with(p);
        }
        let bounds = bounds.expand(100.);
        let mut dest = path.with_extension("plan.svg");
        for i in 1..1000 {
            if !dest.exists() {
                break;
            }
            dest = path.with_extension(format!("plan-{i}.svg"));
        }
        let mut f = io::BufWriter::new(File::create_new(&dest)?);
        writeln!(
            f,
            r#"<svg xmlns="http://www.w3.org/2000/svg" width="{}mm" height="{}mm" viewBox="{} {} {} {}">"#,
            bounds.width(),
            bounds.height(),
            bounds.min.x,
            bounds.min.y,
            bounds.width(),
            bounds.height()
        )?;
        writeln!(
            f,
            "<title>DepthLab room section at {:.1} mm from scanner origin, provisional</title>",
            self.z
        )?;
        for (name, color, w, lines) in [
            ("measured-section", "#8295aa", 5, &self.section),
            ("wall-draft", "#00766d", 12, &self.walls),
        ] {
            writeln!(f, r#"<g id="{name}" stroke="{color}" stroke-width="{w}">"#)?;
            for [a, b] in lines {
                writeln!(
                    f,
                    r#"<line x1="{:.2}" y1="{:.2}" x2="{:.2}" y2="{:.2}"/>"#,
                    a.x, a.y, b.x, b.y
                )?;
            }
            writeln!(f, "</g>")?;
        }
        writeln!(f, "</svg>")?;
        f.flush()?;
        Ok(dest)
    }
    fn remember(&mut self) {
        if self.undo.len() >= 50 {
            self.undo.remove(0);
        }
        self.undo.push(self.walls.clone());
        self.status.clear();
    }
    fn show(&mut self, ui: &mut Ui, path: &Path, g: &Geometry) {
        ui.horizontal_wrapped(|ui| {
            let base = self.survey.level.unwrap_or(0.);
            let mut h = self.z - base;
            ui.label(if self.survey.level.is_some() {
                "Above floor candidate"
            } else {
                "From scanner origin"
            });
            let modified = self.auto != self.walls;
            if ui
                .add_enabled(
                    !modified,
                    Slider::new(&mut h, self.low - base..=self.high - base)
                        .suffix(" mm")
                        .fixed_decimals(0),
                )
                .on_disabled_hover_text("Export and reset the draft to change height")
                .changed()
            {
                self.z = h + base;
                self.cut(g);
            }
            if ui.toggle_value(&mut self.add, "Draw wall").changed() {
                self.start = None;
            }
            if ui
                .add_enabled(!self.undo.is_empty(), Button::new("Undo"))
                .clicked()
            {
                self.walls = self.undo.pop().unwrap();
                self.start = None;
            }
            if ui.button("Reset draft").clicked() {
                self.remember();
                self.walls.clone_from(&self.auto);
                self.start = None;
            }
            ui.checkbox(&mut self.show_context, "All heights")
                .on_hover_text("Faint background shows surfaces above and below this cut");
            if !self.far.is_empty() {
                ui.checkbox(&mut self.show_far, "Distant context")
                    .on_hover_text("Repeated far points, excluded from measurements");
            }
            if ui
                .add_enabled(
                    !self.walls.is_empty() || !self.section.is_empty(),
                    Button::new("Export SVG"),
                )
                .clicked()
            {
                self.status = match self.export(path) {
                    Ok(p) => format!("Saved {}", p.display()),
                    Err(e) => e.to_string(),
                };
            }
        });
        ui.horizontal_wrapped(|ui| {
            ui.label(&self.summary).on_hover_text("Agreement between observed depth patches. Absolute accuracy requires measured references.");
            let walls = self.survey.planes.iter().filter(|p| !p.horizontal).count();
            ui.label(format!(
                "{walls} vertical candidates   /   {} draft runs",
                self.walls.len()
            ))
            .on_hover_text("Furniture can resemble walls. Verify all dimensions.");
            if let Some(p)=&self.survey.local_floor {
                ui.label(format!("Local floor estimate   /   {:.2} m\u{b2} sampled   /   {:.0} mm spread",p.tiles as f32*0.04,p.spread))
                .on_hover_text("Approximate slice reference. Spread is the central 80% of tile heights. No surface or pose was moved.");
            }else if let (Some(lo), Some(hi)) = (self.survey.level, self.survey.ceiling) {
                ui.label(format!("Possible height {:.0} mm", hi - lo));
            }
            for d in &self.survey.spans {
                ui.label(format!("Opposing planes {d:.0} mm"));
            }
        });
        if !self.status.is_empty() {
            ui.label(&self.status);
        }
        ui.colored_label(MUTED,if self.add{"Click two endpoints. Turn off Draw wall to cancel."}else{"Gray shows the measured slice. Drag teal endpoints or right-click a handle to remove a run. Export to keep edits."});
        let (r, response) = ui.allocate_exact_size(
            ui.available_size().max(vec2(30., 50.)),
            Sense::click_and_drag(),
        );
        let painter = ui.painter_at(r);
        painter.rect_filled(r, 6., Color32::from_rgb(11, 18, 25));
        let bounds = self.extent();
        let scale =
            0.87 * (r.width() / bounds.width().max(1.)).min(r.height() / bounds.height().max(1.));
        let screen = |p: Pos2| r.center() + (p - bounds.center()) * scale;
        let world = |p: Pos2| bounds.center() + (p - r.center()) / scale;
        let mouse = response.interact_pointer_pos().or(response.hover_pos());
        let nearest = |pos: Pos2| {
            self.walls
                .iter()
                .enumerate()
                .flat_map(|(i, l)| [(i, 0, l[0]), (i, 1, l[1])])
                .map(|(i, j, p)| (i, j, screen(p).distance(pos)))
                .filter(|v| v.2 <= 13.)
                .min_by(|a, b| a.2.total_cmp(&b.2))
                .map(|(i, j, _)| (i, j))
        };
        if self.add {
            if response.clicked()
                && let Some(pos) = mouse
            {
                let v = world(pos);
                if let Some(start) = self.start.take() {
                    if start.distance(v) > 1. {
                        self.remember();
                        self.walls.push([start, v]);
                    }
                } else {
                    self.start = Some(v);
                }
            }
            if let (Some(a), Some(b)) = (self.start, mouse) {
                painter.line_segment([screen(a), b], (1., MINT));
            }
        } else if response.secondary_clicked()
            && let Some((i, _)) = mouse.and_then(nearest)
        {
            self.remember();
            self.walls.remove(i);
        } else {
            if response.drag_started() {
                self.drag = ui.input(|i| i.pointer.press_origin()).and_then(nearest);
                if self.drag.is_some() {
                    self.remember();
                }
            }
            if let (Some((i, j)), Some(p)) = (self.drag, mouse)
                && i < self.walls.len()
                && response.dragged()
            {
                self.walls[i][j] = world(r.shrink(6.).clamp(p));
            }
            if response.drag_stopped() {
                self.drag = None;
            }
        }
        if self.show_context {
            for p in self
                .projected
                .iter()
                .step_by(self.projected.len().div_ceil(26000).max(1))
            {
                let at = screen(pos2(p.x, p.y));
                painter.rect_filled(
                    Rect::from_center_size(at, Vec2::splat((scale * 12.).clamp(1.5, 4.))),
                    0.,
                    Color32::from_rgb(31, 49, 62),
                );
            }
        }
        for l in &self.section {
            painter.line_segment(l.map(screen), (2., MUTED));
        }
        if self.show_far {
            for &p in &self.far {
                painter.circle_filled(screen(p), 1.3, Color32::from_rgb(200, 151, 83));
            }
        }
        for l in &self.walls {
            let [a, b] = l.map(screen);
            painter.line_segment([a, b], (3., MINT));
            for p in [a, b] {
                painter.circle_filled(p, 5., MINT);
            }
            painter.text(
                a.lerp(b, 0.5) + vec2(0., -14.),
                Align2::CENTER_CENTER,
                format!("{:.0} mm", l[0].distance(l[1])),
                FontId::monospace(13.),
                Color32::WHITE,
            );
        }
        let bar = [1000., 500., 200., 100., 50.]
            .into_iter()
            .find(|&v| v * scale < 0.22 * r.width())
            .unwrap_or(10.);
        let start = r.left_bottom() + vec2(20., -16.);
        painter.line_segment([start, start + vec2(bar * scale, 0.)], (2., Color32::WHITE));
        painter.text(
            start - vec2(0., 5.),
            Align2::LEFT_BOTTOM,
            format!("{bar} mm"),
            FontId::monospace(12.),
            Color32::WHITE,
        );
    }
}

#[test]
#[ignore = "Inspect a private room rebuild with its matching sidecar"]
fn room_draft_review() {
    let path = PathBuf::from(std::env::var_os("DEPTHLAB_ROOM_OUTPUT").unwrap());
    let m = crate::fair::read_viewer(&path).unwrap();
    let g = Geometry {
        vertices: m
            .vertices
            .iter()
            .map(|v| [v.x, v.y, v.z, 0., 0., 1., 1.])
            .collect(),
        faces: m.faces.iter().map(|f| f.map(|i| i as u32)).collect(),
    };
    let d = Data::read(&path, g.vertices.len()).unwrap();
    let plan = Plan::new(&d, &g, d.up.unwrap());
    println!(
        "{} height {:?}..{:?} spans {:?} points {}..{} cut {} section {} runs {:?}",
        plan.summary,
        plan.survey.level,
        plan.survey.ceiling,
        plan.survey.spans,
        plan.low,
        plan.high,
        plan.z,
        plan.section.len(),
        plan.walls
    );
    for p in &plan.survey.planes {
        println!("{p:?}");
    }
    assert!(!plan.section.is_empty());
    assert!(!plan.walls.is_empty());
    if std::env::var_os("DEPTHLAB_EXPORT_DRAFT").is_some() {
        println!("Export {:?}", plan.export(&path).unwrap());
    }
}
