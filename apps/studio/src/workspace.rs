//! Desktop shell. Capture controls and scanner ownership always stay with the active run.
use super::{
    MINT, MUTED, PANEL, Studio,
    catalog::{self, Action},
    library, live,
    project::Project,
};
use eframe::egui::*;
use std::time::Duration;

impl Studio {
    pub(super) fn switch(&mut self, tab: usize) {
        self.home.visible = tab == 4;
        if self.home.visible {
            self.home.enter(&self.library);
        } else {
            self.home.leave();
        }
        self.ready = false;
        self.play = None;
        self.tools = tab == 3;
        self.meshes.visible = tab == 1;
        self.browsing = tab == 2;
        if self.meshes.visible {
            self.meshes.refresh(&self.library);
        }
        if self.browsing {
            self.catalog.refresh(&self.library);
        }
    }
    fn header(&mut self, ui: &mut Ui) {
        let status = self.live.as_ref().map_or_else(
            || {
                if self.recording {
                    "Recording"
                } else if self.building.is_some() {
                    "Processing"
                } else if self.job.is_some() {
                    "Loading"
                } else {
                    "Idle"
                }
            },
            live::Live::state,
        );
        let safe = !self.home.locked()
            && self.job.is_none()
            && self.building.is_none()
            && self.live.as_ref().is_none_or(live::Live::can_browse);
        let tab = if self.home.visible {
            4
        } else if self.browsing {
            2
        } else if self.meshes.visible {
            1
        } else if self.tools {
            3
        } else {
            0
        };
        ui.horizontal(|ui| {
            ui.set_height(37.);
            let (r, _) = ui.allocate_exact_size(vec2(29., 30.), Sense::hover());
            let c = r.center();
            for i in -1..=1 {
                let v = c + vec2(0., i as f32 * 6.);
                ui.painter().add(Shape::closed_line(
                    vec![
                        v - vec2(12., 0.),
                        v - vec2(0., 6.),
                        v + vec2(12., 0.),
                        v + vec2(0., 6.),
                    ],
                    Stroke::new(1.6, MINT),
                ));
            }
            ui.strong(RichText::new("DepthLab").size(19.));
            let end = ui.colored_label(MUTED, "Studio").rect;
            let home = ui
                .interact(r.union(end), Id::unique("studio-home"), Sense::click())
                .on_hover_text(if safe {
                    "Home"
                } else {
                    "Finish the current operation to return Home"
                });
            if safe && home.hovered() {
                ui.ctx().set_cursor_icon(CursorIcon::PointingHand);
            }
            if home.clicked() && safe {
                self.switch(4);
                self.home.show_root();
            }
            if tab == 4 {
                ui.painter().hline(
                    r.left()..=end.right(),
                    r.bottom() + 2.,
                    Stroke::new(2., MINT),
                );
            }
            ui.add_space(16.);
            for (i, title) in ["Scan", "Meshes", "Library", "Diagnostics"]
                .iter()
                .enumerate()
            {
                if ui
                    .add_enabled(
                        safe && (i != 3 || self.live.is_none()),
                        Button::selectable(tab == i, RichText::new(*title).size(14.))
                            .min_size(vec2(68., 29.)),
                    )
                    .clicked()
                {
                    self.switch(i);
                }
            }
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                if tab != 2
                    && tab != 4
                    && (self.live.is_none() || tab == 1)
                    && ui
                        .button(if self.collapsed {
                            "Show panel"
                        } else {
                            "Hide panel"
                        })
                        .clicked()
                {
                    self.collapsed = !self.collapsed;
                }
                if ui
                    .button(RichText::new(status).strong().color(
                        if matches!(status, "Check log" | "Cancelled") {
                            Color32::YELLOW
                        } else {
                            MINT
                        },
                    ))
                    .on_hover_text("Scan workspace and current job")
                    .clicked()
                    && safe
                    && self.live.is_some()
                {
                    self.switch(0);
                }
                ui.colored_label(
                    MUTED,
                    self.live
                        .as_ref()
                        .map_or("EINSTAR 2", live::Live::source_label),
                );
            });
        });
        ui.separator();
    }
    pub(super) fn handle_library(&mut self, action: catalog::Action) {
        match action {
            Action::Mesh(p) => {
                self.switch(1);
                self.meshes.open(p);
            }
            Action::Folder(d) => {
                self.home.set_root(&d);
                self.library = d;
                self.catalog.refresh(&self.library);
                self.files = library(&self.library);
                self.project = Project::default();
                self.take = None;
                self.scene = None;
                self.texture = None;
                self.message.clear();
                self.ready = false;
            }
            Action::Open(p) => {
                self.switch(0);
                self.start(p.takes.last().cloned());
                self.project = p;
            }
            Action::Build(p) => {
                self.switch(0);
                self.project = p;
                self.rebuild();
            }
            Action::Replay(p) => {
                self.switch(0);
                self.live = Some(live::Live::start_in(
                    self.root.clone(),
                    live::Source::Replay(p),
                    false,
                    Project::default(),
                    live::Options {
                        dir: self.library.clone(),
                        playback_only: true,
                        key: false,
                        feedback: false,
                        lead: false,
                        detail: false,
                        timer: 0,
                    },
                ));
            }
        }
    }
    pub(super) fn rebuild(&mut self) {
        let Some(last) = self.project.takes.last() else {
            return;
        };
        self.ready = false;
        self.play = None;
        self.live = Some(live::Live::start_in(
            self.root.clone(),
            live::Source::Replay(last.clone()),
            false,
            self.project.clone(),
            live::Options {
                playback_only: false,
                dir: self.library.clone(),
                key: false,
                feedback: false,
                lead: false,
                timer: 0,
                detail: self.detail_finish
                    && self.project.takes.len() == 1
                    && !self.project.hybrid
                    && !self.project.auto,
            },
        ));
    }
    pub(super) fn workspace(&mut self, ui: &mut Ui) {
        if let Some(run) = &mut self.live {
            let active = run.running();
            run.poll();
            if active && !run.running() && self.home.visible {
                self.home.refresh();
            }
            if active && !run.running() && self.browsing {
                self.catalog.refresh(&self.library);
            }
            if run.running() && (self.home.visible || self.browsing || self.meshes.visible) {
                ui.ctx().request_repaint_after(Duration::from_millis(200));
                if ui.input(|i| i.viewport().close_requested()) {
                    ui.ctx().send_viewport_cmd(ViewportCommand::CancelClose);
                    self.switch(0);
                }
            }
        }
        self.header(ui);
        if super::mesh_export::busy() {
            if ui.input(|i| i.viewport().close_requested()) {
                ui.ctx().send_viewport_cmd(ViewportCommand::CancelClose);
            }
            ui.ctx().request_repaint_after(Duration::from_millis(150));
            ui.small("Export running. Please keep Studio open.");
        }
        if self.home.visible {
            let idle =
                self.live.as_ref().is_none_or(|l| !l.running()) && !super::mesh_export::busy();
            let active = self
                .live
                .as_ref()
                .filter(|l| l.running())
                .map(|l| l.destination());
            let action = self.home.ui(ui, &self.root, &self.library, idle, active);
            if let Some(a) = action {
                self.home_action(a);
            }
            return;
        }
        if self.browsing {
            if let Some(act) = self.catalog.ui(ui, &self.library, self.live.is_none()) {
                self.handle_library(act);
            }
            return;
        }
        ui.horizontal_top(|ui| {
            if !self.collapsed && (self.live.is_none() || self.meshes.visible) {
                Frame::NONE
                    .fill(PANEL)
                    .inner_margin(14.)
                    .corner_radius(6.)
                    .show(ui, |ui| {
                        ui.set_min_height((ui.available_height() - 3.).max(20.));
                        ui.vertical(|ui| {
                            ui.set_width(228.);
                            ScrollArea::vertical()
                                .id_salt(("sidebar", self.tools, self.meshes.visible))
                                .show(ui, |ui| {
                                    ui.add_enabled_ui(
                                        self.job.is_none()
                                            && self.building.is_none()
                                            && (self.live.is_none() || self.meshes.visible),
                                        |ui| self.sidebar(ui),
                                    );
                                });
                        });
                    });
            }
            ui.vertical(|ui| self.viewer(ui));
        });
    }
    pub(super) fn empty(&mut self, ui: &mut Ui) {
        if self.job.is_some() || !self.message.is_empty() {
            ui.vertical_centered(|ui| {
                ui.add_space(46.);
                if self.job.is_some() {
                    ui.spinner();
                }
                ui.label(&self.message);
            });
            return;
        }
        let last = self.files.iter().find_map(|f| {
            [
                f.with_extension("detail").join("scene.ply"),
                f.with_extension("ply"),
            ]
            .into_iter()
            .find(|p| p.is_file())
        });
        let (rect, _) = ui.allocate_exact_size(
            vec2(
                ui.available_width(),
                (ui.available_height() * 0.46).clamp(115., 335.),
            ),
            Sense::hover(),
        );
        // Illustrative point lattice, never shown in place of an acquired scene.
        let painter = ui.painter_at(rect);
        let radius = (rect.height() / 3.).min(rect.width() / 5.);
        for y in -25..=25 {
            for x in -32..=32 {
                let (a, b) = (x as f32 / 27., y as f32 / 27.);
                let h = 0.52 * (-4. * ((a + 0.42).powi(2) + (b - 0.1).powi(2))).exp()
                    + 0.34 * (3. * a - 1.5 * b).sin() * (b * 2.).cos();
                let pos = rect.center() + radius * vec2((a - b) * 0.98, (a + b) * 0.37 - h + 0.23);
                let col = Color32::from_rgb(90, (183. + h * 86.) as u8, 211)
                    .gamma_multiply(0.32 + (b + 1.) * 0.30);
                painter.circle_filled(pos, (radius * 0.012).clamp(0.7, 1.5), col);
            }
        }
        ui.vertical_centered(|ui| {
            ui.label(
                RichText::new(if self.tools {
                    "Camera diagnostics"
                } else if self.project.takes.is_empty() {
                    "Start a scan"
                } else {
                    "Continue your project"
                })
                .strong()
                .size(24.),
            );
            ui.colored_label(
                MUTED,
                if self.tools {
                    "Choose a recording or a camera check in the panel."
                } else {
                    "Prepare the scanner in the panel or review a saved reconstruction."
                },
            );
            ui.add_space(8.);
            if let Some(p) = last
                && ui
                    .add(
                        Button::new(
                            RichText::new("View latest mesh")
                                .strong()
                                .color(Color32::BLACK),
                        )
                        .fill(MINT)
                        .min_size(vec2(175., 34.)),
                    )
                    .on_hover_text(p.display().to_string())
                    .clicked()
            {
                self.switch(1);
                self.meshes.open(p);
            }
            if ui.button("Open library").clicked() {
                self.switch(2);
            }
            ui.add_space(12.);
            ui.small("Drop a DepthLab PLY here to inspect it");
        });
    }
}
