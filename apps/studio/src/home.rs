//! Project-first landing screen. All device access requires an explicit action.
use super::{
    MINT, MUTED, PANEL, Studio,
    alignment::Pair,
    anchors, layers,
    project::Project,
    retention::{self, Review},
    shelf::{self, Shelf},
    station,
    workspace::{Offline, Setup},
};
use eframe::egui::*;
use std::{
    path::{Path, PathBuf},
    thread::{self, JoinHandle},
    time::Duration,
};

pub enum Action {
    Folder(PathBuf),
    Scan,
    Continue(PathBuf),
    Delete(PathBuf),
    Markers(PathBuf),
    LastPass(PathBuf),
    Build(PathBuf),
    Recover(PathBuf),
    Replay(PathBuf),
    Mesh(PathBuf),
}
#[derive(Default, PartialEq, Eq, Clone, Copy)]
enum Page {
    #[default]
    List,
    Create,
    Link,
    Guide,
    Import,
    Align,
    Markers,
    Location,
    Storage,
    Delete,
    Deleted,
    ExportMarkers,
}
enum ResultItem {
    Picked(Option<String>),
    Link(super::connection::Link),
    Report(String),
    Review(Review),
    Deletion(Box<super::trash::Plan>),
    Retired(String),
    Imported(PathBuf),
}
#[derive(Default)]
pub struct Home {
    pub visible: bool,
    root: PathBuf,
    folder: Option<PathBuf>,
    page: Page,
    shelf: Shelf,
    query: String,
    message: String,
    name: String,
    import: String,
    laser: bool,
    paths: Vec<PathBuf>,
    selection: [usize; 2],
    pair: Option<Pair>,
    task: Option<JoinHandle<Result<ResultItem, String>>>,
    doing: String,
    pub connection: Option<super::connection::Link>,
    network: super::connection::Settings,
    confirmed: bool,
    white: bool,
    earlier: bool,
    plan: Option<Review>,
    deletion: Option<Box<super::trash::Plan>>,
    erase: String,
    marker_export: Option<anchors::Export>,
    marker_preview: Option<(PathBuf, Result<anchors::Layout, String>)>,
}
pub fn primary(ui: &mut Ui, text: &str, enable: bool) -> bool {
    ui.add_enabled(
        enable,
        Button::new(
            RichText::new(text)
                .strong()
                .size(14.)
                .color(Color32::from_rgb(8, 35, 33)),
        )
        .fill(MINT)
        .min_size(vec2(104., 34.)),
    )
    .clicked()
}
fn size(n: u64) -> String {
    if n < 1_000 {
        format!("{n} bytes")
    } else if n < 1_000_000 {
        format!("{:.1} KB", n as f64 / 1e3)
    } else if n < 1_000_000_000 {
        format!("{:.1} MB", n as f64 / 1e6)
    } else {
        format!("{:.2} GB", n as f64 / 1e9)
    }
}
impl Studio {
    pub(super) fn home_action(&mut self, action: Action) {
        match action {
            Action::Mesh(file) => self.open_mesh(file),
            Action::Continue(path) => {
                let Some(dir) = self.home.project_dir() else {
                    return;
                };
                match Setup::resume(dir, path) {
                    Ok(setup) => {
                        self.live = None;
                        self.meshes = Default::default();
                        self.setup = setup;
                        self.ready = false;
                        self.home.visible = false;
                    }
                    Err(e) => {
                        self.live = None;
                        self.meshes = Default::default();
                        self.home.visible = true;
                        self.home.back();
                        self.home.message = e.to_string();
                    }
                }
            }
            Action::Delete(path) => self.home.review_delete(vec![path]),
            Action::Markers(path) => self.home.export_markers(&path),
            Action::LastPass(path) => match Project::load(&path) {
                Ok(mut p) if p.takes.len() > 1 => {
                    p.takes = p.takes.split_off(p.takes.len() - 1);
                    p.prefixes.retain(|take, _| p.takes.contains(take));
                    self.offline(Offline::Build(p))
                }
                _ => self.home.message = "Cannot find a saved additional pass.".into(),
            },
            Action::Recover(path) => self.offline(Offline::Recover(path)),
            Action::Build(path) => match Project::load(&path) {
                Ok(project) => self.offline(Offline::Build(project)),
                Err(e) => self.home.message = e.to_string(),
            },
            Action::Replay(file) => match Project::load(&file) {
                Ok(p) if p.prefixes.is_empty() && p.takes.len() == 1 => {
                    self.offline(Offline::Recorded(p))
                }
                _ => self.home.message = "Open a single scan to replay it.".into(),
            },
            Action::Folder(dir) => self.home.enter(&dir),
            Action::Scan => {
                if let Some(dir) = self.home.project_dir() {
                    self.setup = Setup::new(dir);
                    self.ready = false;
                    self.home.visible = false;
                }
            }
        }
    }
}
impl Home {
    #[cfg(test)]
    pub fn wait_for_index(&mut self) {
        self.shelf.wait_for_index()
    }
    pub fn new(root: &Path, visible: bool) -> Self {
        let mut h = Self {
            visible,
            ..Default::default()
        };
        h.set_root(root);
        if visible {
            h.refresh()
        }
        h
    }
    pub fn set_root(&mut self, p: &Path) {
        self.root = if p.join(".dlspace").is_file() {
            p.parent().unwrap_or(p)
        } else {
            p
        }
        .to_owned();
        self.folder = p.join(".dlspace").is_file().then(|| p.to_owned());
    }
    pub fn project_dir(&self) -> Option<&Path> {
        self.folder.as_deref()
    }
    fn dir(&self) -> &Path {
        self.folder.as_deref().unwrap_or(&self.root)
    }
    pub fn refresh(&mut self) {
        let dir = self.dir().to_owned();
        self.shelf.refresh(&dir, self.folder.is_none());
    }
    fn reset(&mut self, page: Page) {
        self.page = page;
        self.import.clear();
        self.name.clear();
        self.message.clear();
        self.plan = None;
        self.deletion = None;
        self.marker_export = None;
        self.marker_preview = None;
        self.erase.clear();
        self.confirmed = false;
        self.white = false;
        self.pair = None;
    }
    pub fn back(&mut self) {
        self.reset(Page::List);
        self.query.clear();
        self.shelf = Shelf::default();
        self.refresh();
    }
    pub fn enter(&mut self, active: &Path) {
        self.folder = Some(active.to_owned());
        self.earlier = false;
        self.back();
    }
    pub fn show_root(&mut self) {
        self.folder = None;
        self.earlier = false;
        self.back();
    }
    pub fn locked(&self) -> bool {
        self.task.is_some() || self.pair.as_ref().is_some_and(Pair::busy)
    }
    fn run<F>(&mut self, title: &str, f: F)
    where
        F: FnOnce() -> depthlab_usb::Result<ResultItem> + Send + 'static,
    {
        self.message.clear();
        self.doing = title.into();
        self.task = Some(thread::spawn(move || f().map_err(|e| e.to_string())));
    }
    fn poll(&mut self, ui: &mut Ui) {
        if self.task.as_ref().is_some_and(|j| j.is_finished()) {
            match self
                .task
                .take()
                .unwrap()
                .join()
                .unwrap_or_else(|_| Err("Operation stopped".into()))
            {
                Ok(ResultItem::Picked(file)) => {
                    if let Some(p) = file {
                        self.import = p;
                    }
                }
                Ok(ResultItem::Link(s)) => self.connection = Some(s),
                Ok(ResultItem::Report(m)) => {
                    self.message = m;
                }
                Ok(ResultItem::Review(r)) => self.plan = Some(r),
                Ok(ResultItem::Deletion(plan)) => self.deletion = Some(plan),
                Ok(ResultItem::Imported(path)) => {
                    self.reset(Page::List);
                    self.refresh();
                    self.message = format!("Added {}", layers::title(&path));
                    self.import.clear();
                }
                Ok(ResultItem::Retired(m)) => {
                    self.reset(Page::List);
                    self.refresh();
                    self.message = m;
                }
                Err(e) => {
                    self.plan = None;
                    if self.page == Page::Delete {
                        self.deletion = None;
                        self.refresh();
                    }
                    self.message = e;
                    self.erase.clear();
                }
            }
        }
        if self.locked() {
            ui.ctx().request_repaint_after(Duration::from_millis(120));
            if ui.input(|i| i.viewport().close_requested()) {
                ui.ctx().send_viewport_cmd(ViewportCommand::CancelClose);
            }
        }
    }
    pub fn ui(&mut self, ui: &mut Ui, root: &Path, idle: bool) -> Option<Action> {
        self.poll(ui);
        let loading = self.shelf.poll(ui);
        let folder_path = self.dir().to_owned();
        if let Some(pair) = self.pair.as_mut() {
            if pair.ui(ui, &folder_path) {
                self.reset(Page::List);
                self.refresh();
            }
            return None;
        }
        let mut action = None;
        Frame::NONE
            .inner_margin(14.)
            .show(ui, |ui| self.page_ui(ui, root, idle, loading, &mut action));
        action
    }
    fn page_ui(
        &mut self,
        ui: &mut Ui,
        root: &Path,
        idle: bool,
        loading: bool,
        result: &mut Option<Action>,
    ) {
        let mut action = None;
        if self.task.is_some() {
            ui.horizontal(|ui| {
                ui.spinner();
                ui.heading(&self.doing);
            });
            if self.page == Page::Guide {
                ui.label("Use Stop USB or Esc in the calibration window. Close the guide after USB is idle.");
            }
            return;
        }
        if self.page != Page::List {
            if ui
                .button(if self.folder.is_some() {
                    "Back to project"
                } else {
                    "All projects"
                })
                .clicked()
            {
                self.reset(Page::List);
                return;
            }
            ui.add_space(12.);
            ScrollArea::vertical().show(ui, |ui| {
                *result = self.subpage(ui, root, idle);
                if !self.message.is_empty() {
                    ui.colored_label(Color32::YELLOW, &self.message);
                }
            });
            return;
        }
        let width = ui.available_width();
        let rail = if width >= 1010. { 278. } else { 222. };
        let left = width - rail - 24.;
        ui.horizontal_top(|ui| {
            ui.vertical(|ui| action = self.list(ui, left, idle, loading));
            ui.add_space(6.);
            ui.vertical(|ui| {
                ScrollArea::vertical()
                    .id_salt("rail")
                    .show(ui, |ui| self.rail(ui, rail, idle));
            });
        });
        *result = action;
    }
    fn list(&mut self, ui: &mut Ui, left: f32, idle: bool, loading: bool) -> Option<Action> {
        let folder = self.folder.is_some();
        let mut action = None;
        ui.set_width(left);
        ui.horizontal(|ui| {
            let title = self.folder.as_deref().map(shelf::label).unwrap_or_else(|| {
                if self.earlier {
                    "Earlier scans".into()
                } else {
                    "Projects".into()
                }
            });
            ui.allocate_ui_with_layout(
                vec2(left - 155., 38.),
                Layout::left_to_right(Align::Center),
                |ui| {
                    ui.add(Label::new(RichText::new(title).strong().size(26.)).truncate());
                },
            );
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                if primary(
                    ui,
                    if folder {
                        "+  New scan"
                    } else {
                        "+  New project"
                    },
                    idle,
                ) {
                    if folder {
                        action = Some(Action::Scan);
                    } else {
                        self.reset(Page::Create);
                    }
                }
            });
        });
        ui.colored_label(
            MUTED,
            if folder {
                "Only scans and assemblies in this project are shown."
            } else if self.earlier {
                "Standalone scans from earlier sessions. Open a mesh or replay a recording."
            } else {
                "Open a project or create one to start scanning."
            },
        );
        ui.add_space(6.);
        ui.horizontal_wrapped(|ui| {
            let extra = if folder || !self.shelf.entries.iter().any(|e| !e.folder) {
                96.
            } else {
                273.
            };
            ui.add(
                TextEdit::singleline(&mut self.query)
                    .hint_text(if folder || self.earlier {
                        "Find a scan"
                    } else {
                        "Search projects"
                    })
                    .desired_width((left - extra).max(112.))
                    .margin(Margin::symmetric(10, 7)),
            );
            if ui.button("Refresh").clicked() {
                self.refresh();
            }
            if !folder {
                let n = self.shelf.entries.iter().filter(|e| !e.folder).count();
                if (self.earlier || n > 0)
                    && ui
                        .button(if self.earlier {
                            "All projects".into()
                        } else {
                            format!("Earlier scans ({n})")
                        })
                        .clicked()
                {
                    self.earlier = !self.earlier;
                    self.query.clear();
                }
            }
        });
        if !self.message.is_empty() {
            ui.colored_label(MINT, &self.message);
        }
        if !self.shelf.error.is_empty() {
            ui.colored_label(Color32::YELLOW, &self.shelf.error);
        }
        if loading {
            ui.spinner();
            return action;
        }
        let query = self.query.to_lowercase();
        let count = self
            .shelf
            .entries
            .iter()
            .filter(|e| {
                (folder || e.folder != self.earlier) && e.display.to_lowercase().contains(&query)
            })
            .count();
        if count == 0 {
            ui.add_space(10.);
            if !query.is_empty() {
                ui.strong("No matches");
                ui.colored_label(MUTED, "Try a different search.");
            } else if self.earlier {
                ui.strong("No earlier scans here");
            } else {
                empty(ui, folder, left);
            }
            return action;
        }
        ui.horizontal(|ui| {
            let what = if folder {
                "Scans and assemblies"
            } else {
                "Recently updated"
            };
            ui.strong(what);
            ui.colored_label(MUTED, count.to_string());
        });
        let mut review = None;
        ScrollArea::vertical()
            .id_salt(("project-rows", folder))
            .auto_shrink([false, false])
            .show(ui, |ui| {
                for e in &mut self.shelf.entries {
                    if (!folder && e.folder == self.earlier)
                        || !e.display.to_lowercase().contains(&query)
                    {
                        continue;
                    }
                    Self::row(ui, e, left, idle, folder, &mut action, &mut review);
                }
            });
        if let Some(path) = review {
            self.reset(Page::Storage);
            self.run(
                "Checking saved meshes and recording dependencies",
                move || Ok(ResultItem::Review(retention::review(&path)?)),
            );
        }

        action
    }
    fn row(
        ui: &mut Ui,
        e: &mut shelf::Item,
        left: f32,
        idle: bool,
        folder: bool,
        action: &mut Option<Action>,
        review: &mut Option<PathBuf>,
    ) {
        ui.push_id(e.path.clone(), |ui| {
            Frame::NONE
                .fill(PANEL)
                .inner_margin(11.)
                .corner_radius(7.)
                .show(ui, |ui| {
                    ui.set_width(left - 34.);
                    ui.horizontal(|ui| {
                        e.thumbnail(ui);
                        ui.add_space(3.);
                        let buttons = if left < 600. { 116. } else { 138. };
                        let text_w = ui.available_width() - buttons - 15.;
                        ui.vertical(|ui| {
                            ui.set_width(text_w);
                            let title = ui
                                .add(
                                    Label::new(RichText::new(&e.display).size(17.).strong())
                                        .truncate()
                                        .sense(Sense::click()),
                                )
                                .on_hover_text(e.path.display().to_string());
                            if idle && (e.folder || e.mesh.is_some()) {
                                if title.hovered() {
                                    ui.ctx().set_cursor_icon(CursorIcon::PointingHand);
                                }
                                if title.clicked() {
                                    *action = if e.folder {
                                        Some(Action::Folder(e.path.clone()))
                                    } else {
                                        e.mesh.clone().map(Action::Mesh)
                                    };
                                }
                            }
                            ui.add(Label::new(RichText::new(&e.note).color(MUTED)).truncate())
                                .on_hover_text(&e.note);
                            ui.horizontal_wrapped(|ui| {
                                let status = e.status;
                                ui.colored_label(
                                    if matches!(
                                        status,
                                        "Cancelled"
                                            | "Interrupted"
                                            | "Recovery available"
                                            | "Missing raw"
                                            | "Check log"
                                            | "Check recipe"
                                            | "Needs attention"
                                    ) {
                                        Color32::from_rgb(250, 184, 104)
                                    } else {
                                        MINT
                                    },
                                    match status {
                                        "Check log" | "Check recipe" => "Needs attention",
                                        "Missing raw" => "Missing recording",
                                        "Standard" => "Mesh ready",
                                        _ => status,
                                    },
                                );
                                if e.bytes > 0 {
                                    ui.small(format!("{} raw", size(e.bytes)));
                                }
                                if let Ok(d) = e.time.elapsed() {
                                    let age = match d.as_secs() {
                                        0..=59 => "Just now".to_string(),
                                        n @ 60..=3599 => format!("{} min ago", n / 60),
                                        n @ 3600..=86399 => format!("{} h ago", n / 3600),
                                        n => format!("{} d ago", n / 86400),
                                    };
                                    ui.small(age);
                                }
                            });
                        });
                        ui.vertical(|ui| {
                            ui.set_width(buttons);
                            ui.add_space(5.);
                            if e.folder {
                                if ui.add_enabled(idle, Button::new("Open project")).clicked() {
                                    *action = Some(Action::Folder(e.path.clone()));
                                }
                            } else if e.status == "Interrupted" {
                                if primary(ui, "Recover scan", idle) {
                                    *action = Some(Action::Recover(e.path.clone()));
                                }
                            } else {
                                if let Some(mesh) = &e.mesh {
                                    if ui.add_enabled(idle, Button::new("View mesh")).clicked() {
                                        *action = Some(Action::Mesh(mesh.clone()));
                                    }
                                } else if e.recipe
                                    && ui.add_enabled(idle, Button::new("Build mesh")).clicked()
                                {
                                    *action = Some(Action::Build(e.path.clone()));
                                }
                                if folder
                                    && e.recipe
                                    && ui
                                        .add_enabled(idle, Button::new("Continue scan"))
                                        .on_hover_text(
                                            "Record another pass and combine it with this scan.",
                                        )
                                        .clicked()
                                {
                                    *action = Some(Action::Continue(e.path.clone()));
                                }
                                if (e.recipe || folder) && idle {
                                    ui.menu_button("Actions", |ui| {
                                        if e.recipe
                                            && e.raw.len() == 1
                                            && e.raw[0].extension().is_some_and(|v| v == "dlfr")
                                            && ui.button("Play recording").clicked()
                                        {
                                            *action = Some(Action::Replay(e.path.clone()));
                                            ui.close();
                                        }
                                        if e.recipe
                                            && e.mesh.is_some()
                                            && ui.button("Rebuild as copy").clicked()
                                        {
                                            *action = Some(Action::Build(e.path.clone()));
                                            ui.close();
                                        }
                                        if e.recipe
                                            && e.raw.len() > 1
                                            && ui.button("Build last pass separately").clicked()
                                        {
                                            *action = Some(Action::LastPass(e.path.clone()));
                                            ui.close();
                                        }
                                        if folder
                                            && e.markers
                                            && ui.button("Export markers…").clicked()
                                        {
                                            *action = Some(Action::Markers(e.path.clone()));
                                            ui.close();
                                        }
                                        if e.recipe
                                            && e.raw.len() == 1
                                            && e.raw[0].extension().is_some_and(|v| v == "dlfr")
                                            && e.mesh.is_some()
                                            && ui.button("Review storage").clicked()
                                        {
                                            *review = Some(e.raw[0].clone());
                                            ui.close();
                                        }
                                        if folder {
                                            ui.separator();
                                            if ui
                                                .button(
                                                    RichText::new("Delete scan…")
                                                        .color(Color32::LIGHT_RED),
                                                )
                                                .clicked()
                                            {
                                                *action = Some(Action::Delete(e.path.clone()));
                                                ui.close();
                                            }
                                        }
                                    });
                                }
                            }
                        });
                    });
                });
        });
    }
    fn rail(&mut self, ui: &mut Ui, rail: f32, idle: bool) {
        let folder = self.folder.is_some();
        ui.set_width(rail);
        Frame::NONE
            .fill(PANEL)
            .inner_margin(16.)
            .corner_radius(9.)
            .show(ui, |ui| {
                ui.set_width(rail - 32.);
                ui.label(RichText::new("EINSTAR 2").strong().size(18.));
                if let Some(link) = &self.connection {
                    link.status(ui)
                } else {
                    ui.colored_label(MUTED, "USB or Wi-Fi");
                }
                ui.add_space(6.);
                if ui
                    .add_enabled(
                        idle,
                        Button::new("Scanner connection").min_size(vec2(rail - 32., 35.)),
                    )
                    .clicked()
                {
                    self.reset(Page::Link);
                }
                if ui
                    .add_enabled(
                        idle,
                        Button::new("Calibration").min_size(vec2(rail - 32., 35.)),
                    )
                    .clicked()
                {
                    self.reset(Page::Guide);
                }
            });
        ui.add_space(8.);
        if folder {
            ui.strong("Project tools");
            if ui
                .add_enabled(idle, Button::new("Import scan").min_size(vec2(rail, 32.)))
                .clicked()
            {
                self.reset(Page::Import);
                self.laser = true;
            }
            if ui
                .add_enabled(
                    idle,
                    Button::new("Align surfaces").min_size(vec2(rail, 32.)),
                )
                .clicked()
            {
                self.reset(Page::Align);
                self.paths = layers::choices(self.dir());
                self.selection = [0, 1];
            }
            if ui
                .add_enabled(idle, Button::new("Marker setup").min_size(vec2(rail, 32.)))
                .clicked()
            {
                self.reset(Page::Markers);
            }
            ui.colored_label(
                MUTED,
                if self.dir().join(anchors::FILE).exists() {
                    "Fixed marker setup saved"
                } else {
                    "Add surveyed markers for a shared origin."
                },
            );
            ui.add_space(10.);
            if ui
                .add_enabled(idle, Button::new("Deleted scans").min_size(vec2(rail, 32.)))
                .clicked()
            {
                self.reset(Page::Deleted);
                self.paths = super::trash::list(self.dir());
            }
        } else {
            ui.strong("Projects folder");
            ui.add(
                Label::new(RichText::new(self.root.display().to_string()).color(MUTED)).truncate(),
            )
            .on_hover_text(self.root.display().to_string());
            if ui.add_enabled(idle, Button::new("Change folder")).clicked() {
                self.reset(Page::Location);
            }
        }
        ui.add_space(10.);
        if let Some(free) = self.shelf.free {
            ui.colored_label(MUTED, format!("{} available", size(free)));
        }
    }
    fn pick(&mut self, ui: &mut Ui, root: &Path, kind: &'static str) {
        if let Some(p) = ui.input(|i| i.raw.dropped_files.first().map(|f| f.path().to_path_buf())) {
            self.import = p.display().to_string();
        }
        ui.horizontal(|ui| {
            ui.add(
                TextEdit::singleline(&mut self.import)
                    .desired_width(526.)
                    .margin(Margin::symmetric(8, 7))
                    .hint_text("Drop here or paste the full path"),
            );
            if ui.button("Browse...").clicked() {
                let root = root.to_owned();
                self.run("Choose a file or folder", move || {
                    Ok(ResultItem::Picked(station::choose(&root, kind)?))
                });
            }
        });
    }
    fn export_markers(&mut self, path: &Path) {
        match anchors::Export::load(path) {
            Err(e) => self.message = e.to_string(),
            Ok(map) => {
                self.reset(Page::ExportMarkers);
                self.name = if path.file_name().is_some_and(|n| n == anchors::FILE) {
                    "Project setup".to_owned()
                } else {
                    layers::title(path)
                };
                self.import = self.dir().display().to_string();
                self.marker_export = Some(map);
            }
        }
    }
    fn marker_save_ui(&mut self, ui: &mut Ui, root: &Path, idle: bool) {
        ui.heading("Export markers");
        ui.strong(&self.name);
        ui.label("Choose a folder for a new CSV file. Existing files stay unchanged.");
        self.pick(ui, root, "Folder");
        let Some(export) = self.marker_export.as_ref() else {
            return;
        };
        ui.colored_label(
            MINT,
            format!("{} markers in millimeters", export.layout.len()),
        );
        ui.label(if export.measured {"Estimated centers in this scan’s coordinate system. Check the positions and spacing before using them as a fixed setup."}else{"Fixed positions and IDs from the saved layout."});
        if primary(ui, "Export CSV", idle) {
            match export.write(Path::new(self.import.trim().trim_matches('"'))) {
                Ok(path) => {
                    self.back();
                    self.message = format!("Markers saved to {}", path.display());
                    return;
                }
                Err(e) => self.message = e.to_string(),
            }
        }
        ui.monospace(anchors::HEADER);
        export.layout.preview(ui);
    }
    fn review_delete(&mut self, paths: Vec<PathBuf>) {
        self.reset(Page::Delete);
        let dir = self.dir().to_owned();
        self.run("Checking scan files and shared recordings", move || {
            Ok(ResultItem::Deletion(Box::new(super::trash::Plan::review(
                &dir, &paths,
            )?)))
        });
    }
    fn confirm_delete(&mut self, ui: &mut Ui, idle: bool) {
        let Some(plan) = &self.deletion else {
            ui.heading("Could not finish deletion");
            return;
        };
        let count = plan.sources().len();
        let label = if count == 1 {
            "1 scan".to_string()
        } else {
            format!("{count} scans")
        };
        ui.heading(format!("Permanently delete {label}?"));
        ui.label(format!("Project   /   {}", shelf::label(self.dir())));
        ui.add_space(6.);
        for path in plan.sources() {
            ui.horizontal_wrapped(|ui| {
                ui.strong(layers::title(path));
                ui.small(layers::name(path));
            });
        }
        ui.separator();
        let total = plan.bytes();
        let raw = plan.raw_bytes();
        ui.strong(format!(
            "Estimated space to free    {}    ({} files)",
            size(total),
            plan.file_count()
        ));
        ui.label(format!(
            "Meshes, processing files and scan data    {}",
            size(total - raw)
        ));
        if raw > 0 {
            ui.label(format!("Original recordings    {}", size(raw)));
        }
        if plan.shared > 0 {
            ui.colored_label(
                MINT,
                format!(
                    "Keeping {} shared by other scans in this project.",
                    size(plan.shared_bytes)
                ),
            );
        }
        ui.label("Separate scans, saved copies and exports stay in place.");
        ui.add_space(8.);
        ui.colored_label(
            Color32::LIGHT_RED,
            "This bypasses the Recycle Bin. You cannot undo this.",
        );
        if count > 1 {
            ui.checkbox(
                &mut self.confirmed,
                format!("Delete all {count} listed scans and their files"),
            );
        }
        let mut remove = false;
        ui.horizontal(|ui| {
            if ui.button("Cancel").clicked() {
                self.back()
            } else {
                remove = ui
                    .add_enabled(
                        idle && (count == 1 || self.confirmed),
                        Button::new(RichText::new("Permanently delete").color(Color32::LIGHT_RED)),
                    )
                    .clicked();
            }
        });
        if remove && let Some(plan) = self.deletion.take() {
            self.run("Removing scan files", move || {
                plan.execute()?;
                Ok(ResultItem::Retired(format!(
                    "Deleted {label}. Removed {} of files.",
                    size(total)
                )))
            });
        }
    }
    fn subpage(&mut self, ui: &mut Ui, root: &Path, idle: bool) -> Option<Action> {
        ui.set_max_width(ui.available_width().min(775.));
        match self.page {
            Page::Create => {
                ui.heading("New project");
                ui.label("Keep independent IR scans and imported laser surfaces together.");
                let field = ui.add(
                    TextEdit::singleline(&mut self.name)
                        .hint_text("Project name")
                        .desired_width(345.),
                );
                ui.colored_label(MUTED, self.root.display().to_string());
                if primary(ui, "Create project", idle && !self.name.trim().is_empty())
                    || idle && field.lost_focus() && ui.input(|i| i.key_pressed(Key::Enter))
                {
                    match layers::new_folder(&self.root, &self.name) {
                        Ok(p) => {
                            self.name.clear();
                            return Some(Action::Folder(p));
                        }
                        Err(e) => self.message = e.to_string(),
                    }
                }
            }
            Page::Link => {
                ui.heading("Scanner connection");
                ui.label("Close EXStar first. Listen for a chirp and watch the connection light. Cameras stay off until you start a scan.");
                if let Some(link) = &self.connection {
                    link.status(ui);
                    if ui.add_enabled(idle, Button::new(if link.ready() {"Disconnect scanner"} else {"Choose another connection"}))
                        .on_hover_text("Release Studio control. The LED returns to waiting after the scanner timeout.")
                        .clicked(){
                        link.disconnect();
                        self.message = if link.route.is_some_and(|r|r.direct()){
                            "Scanner released. To leave the scanner network choose Connect via USB, or switch networks in Windows.".into()
                        }else{String::new()};
                        self.connection = None;
                    }
                } else if let Some(result) = self.network.choose(ui, idle) {
                    match result {
                        Err(e) => self.message = e.to_string(),
                        Ok(route) => {
                            let root = root.to_owned();
                            self.run("Connecting scanner", move || {
                                Ok(ResultItem::Link(super::connection::Connection::open(
                                    &root, route,
                                )?))
                            });
                        }
                    }
                }
            }
            Page::Guide => {
                ui.heading("Camera calibration");
                ui.label("Keep all 40 dots on the factory board visible. Follow the rings for three distances at each of five angles.");
                ui.label(
                    "The guide saves a local candidate. It leaves factory calibration unchanged.",
                );
                ui.checkbox(&mut self.white, "Use white fill for the entire guide");
                ui.checkbox(
                    &mut self.confirmed,
                    "EXStar closed, board centered, light path clear. I am monitoring the scanner.",
                );
                if self.connection.is_some() {
                    ui.label("Disconnect in Scanner connection before starting USB calibration.");
                }
                if primary(
                    ui,
                    "Launch guide",
                    idle && self.confirmed && self.connection.is_none(),
                ) {
                    let white = self.white;
                    let root = root.to_owned();
                    self.confirmed = false;
                    self.run("Calibration guide", move || {
                        Ok(ResultItem::Report(station::guide(&root, white)?))
                    });
                }
            }
            Page::Import => {
                ui.heading("Import scan");
                ui.label("Choose a binary STL, DepthLab PLY or ASCII XYZ + RGB triangle PLY in millimeters. Studio keeps a separate copy.");
                ui.horizontal(|ui| {
                    ui.selectable_value(&mut self.laser, true, "Laser line");
                    ui.selectable_value(&mut self.laser, false, "IR");
                });
                ui.colored_label(MUTED,"Direct laser acquisition is unavailable. Import an exported laser surface here.");
                self.pick(ui, root, "Mesh files|*.stl;*.ply");
                if primary(ui, "Import mesh", idle && !self.import.is_empty()) {
                    let input = PathBuf::from(self.import.trim().trim_matches('"'));
                    let dir = self.dir().to_owned();
                    let laser = self.laser;
                    self.run("Validating and importing triangles", move || {
                        Ok(ResultItem::Imported(layers::import(&input, &dir, laser)?))
                    });
                }
            }
            Page::Location => {
                ui.heading("Projects folder");
                ui.label("Choose a directory that contains your projects, or a single project folder. Your files stay where they are.");
                self.pick(ui, root, "Folder");
                if primary(ui, "Open folder", idle && !self.import.is_empty()) {
                    let dir = PathBuf::from(self.import.trim().trim_matches('"'));
                    if dir.is_absolute() && dir.is_dir() {
                        self.set_root(&dir);
                        self.earlier = false;
                        self.back();
                    } else {
                        self.message = "Choose an existing folder.".into();
                    }
                }
            }
            Page::Delete => self.confirm_delete(ui, idle),
            Page::Deleted => {
                ui.heading("Deleted scans");
                if self.paths.is_empty() {
                    ui.label("No deleted scans in this project.");
                } else {
                    ui.label("These scans were hidden by an earlier version of Studio and still use disk space. Restore them or review the files for permanent deletion.");
                    if ui
                        .add_enabled(idle, Button::new("Empty deleted scans\u{2026}"))
                        .clicked()
                    {
                        self.review_delete(self.paths.clone());
                        return None;
                    }
                    ui.separator();
                }
                let mut restore = None;
                let mut remove = None;
                for path in &self.paths {
                    ui.push_id(path, |ui| {
                        ui.horizontal(|ui| {
                            if ui.add_enabled(idle, Button::new("Restore")).clicked() {
                                restore = Some(path.clone())
                            }
                            if ui
                                .add_enabled(
                                    idle,
                                    Button::new(
                                        RichText::new("Delete permanently\u{2026}")
                                            .color(Color32::LIGHT_RED),
                                    ),
                                )
                                .clicked()
                            {
                                remove = Some(path.clone())
                            }
                            ui.strong(layers::title(path));
                            ui.small(layers::name(path));
                        })
                    });
                }
                if let Some(path) = remove {
                    self.review_delete(vec![path]);
                } else if let Some(path) = restore {
                    match super::trash::restore(self.dir(), &path) {
                        Ok(()) => {
                            self.back();
                            self.message = format!("Restored {}", layers::title(&path));
                        }
                        Err(e) => self.message = e.to_string(),
                    }
                }
            }
            Page::ExportMarkers => self.marker_save_ui(ui, root, idle),
            Page::Markers => {
                ui.heading("Fixed marker setup");
                ui.label("Import five or more irregularly spaced centers in millimeters. Keep at least five recognizable markers visible. New scans share the same origin.");
                let saved = self.dir().join(anchors::FILE);
                let exists = saved.exists();
                if !exists {
                    ui.label("CSV header");
                    ui.monospace(anchors::HEADER);
                    self.pick(ui, root, "Marker setup|*.csv");
                    if self.import.is_empty() {
                        return None;
                    }
                }
                let input = if exists {
                    saved
                } else {
                    PathBuf::from(self.import.trim().trim_matches('"'))
                };
                if self
                    .marker_preview
                    .as_ref()
                    .is_none_or(|(p, _)| p != &input)
                {
                    self.marker_preview = Some((
                        input.clone(),
                        anchors::Layout::read(&input).map_err(|e| e.to_string()),
                    ));
                }
                if ui.small_button("Reload CSV").clicked() {
                    self.marker_preview = None;
                    return None;
                }
                match &self.marker_preview.as_ref().unwrap().1 {
                    Ok(map) => {
                        ui.colored_label(MINT, format!("{} marker centers   /   mm", map.len()));
                        if exists {
                            ui.label("Saved for this project. Use a new project if the physical layout changes.");
                            if primary(ui, "Export markers…", idle) {
                                return Some(Action::Markers(input));
                            }
                        } else if primary(ui, "Save marker setup", idle) {
                            match map.import(self.dir()) {
                                Ok(()) => {
                                    self.back();
                                    self.message="Marker setup saved. New scans will default to fixed markers.".into();
                                    return None;
                                }
                                Err(e) => self.message = e.to_string(),
                            }
                        }
                        ui.monospace(anchors::HEADER);
                        map.preview(ui);
                    }
                    Err(e) => {
                        ui.colored_label(Color32::YELLOW, e.to_string());
                    }
                }
            }
            Page::Align => {
                ui.heading("Align surfaces");
                ui.label("Choose a saved reference and a different scan with shared features. Standard and full detail are alternative versions of one scan.");
                if self.paths.len() < 2 {
                    ui.label("Add a second surface to this project.");
                    return None;
                }
                for (k, title) in ["Fixed reference", "Move into place"].iter().enumerate() {
                    ui.label(*title);
                    ComboBox::from_id_salt(k)
                        .width(390.)
                        .selected_text(surface_label(&self.paths[self.selection[k]]))
                        .show_ui(ui, |ui| {
                            for (i, p) in self.paths.iter().enumerate() {
                                ui.selectable_value(&mut self.selection[k], i, surface_label(p));
                            }
                        });
                }
                let files = self.selection.map(|i| self.paths[i].clone());
                let key = |p: &Path| {
                    if p.file_name().is_some_and(|x| x == "scene.ply") {
                        p.parent().unwrap().with_extension("ply")
                    } else {
                        p.to_path_buf()
                    }
                };
                let different = key(&files[0]) != key(&files[1]);
                if !different {
                    ui.colored_label(Color32::YELLOW, "Choose two different scans.");
                }
                if primary(ui, "Pick landmarks", different && idle) {
                    self.pair = Some(Pair::new(files));
                }
            }
            Page::Storage => {
                ui.heading("Raw recording storage");
                if let Some(plan) = &self.plan {
                    ui.strong(format!(
                        "{}   /   {} reclaimable",
                        shelf::label(&plan.path),
                        size(plan.bytes)
                    ));
                    ui.label(plan.path.display().to_string());
                    ui.label("Verified surfaces retained for viewing, measuring and aligning future scans");
                    for p in &plan.outputs {
                        ui.colored_label(MINT, p.display().to_string());
                    }
                    ui.colored_label(Color32::from_rgb(255,184,95),"Removing this raw file permanently disables replay, re-tracking and rebuilding from its frames. Other work outside this folder cannot be checked.");
                    ui.label("Back up the recording if needed. Type REMOVE to permanently delete just this recording.");
                    ui.text_edit_singleline(&mut self.erase);
                    if ui
                        .add_enabled(
                            idle && self.erase == "REMOVE",
                            Button::new("Permanently remove recording")
                                .fill(Color32::from_rgb(143, 53, 46)),
                        )
                        .clicked()
                    {
                        let plan = plan.clone();
                        self.run("Checking dependencies again", move || {
                            plan.retire()?;
                            Ok(ResultItem::Retired(format!(
                                "Removed {} of raw data. Meshes retained.",
                                size(plan.bytes)
                            )))
                        });
                    }
                }
            }
            Page::List => {}
        }
        None
    }
}

fn surface_label(p: &Path) -> String {
    let title = layers::title(p);
    if p.file_name().is_some_and(|s| s == "scene.ply") {
        format!(
            "{title} / {}",
            super::detail::Info::load(p.parent().unwrap()).caption()
        )
    } else {
        title
    }
}
fn empty(ui: &mut Ui, folder: bool, width: f32) {
    let height = ui.available_height().clamp(200., 342.);
    let (r, _) = ui.allocate_exact_size(vec2(width - 6., height), Sense::hover());
    let painter = ui.painter();
    painter.rect_filled(r, 10., Color32::from_rgb(19, 30, 41));
    let c = r.center_top() + vec2(0., height * 0.36);
    let scale = (height * 0.24).min(width * 0.21);
    // Isometric sample grid with a cutaway across the top.
    let project = |x: f32, y: f32, z: f32| c + scale * vec2(x - y, (x + y) * 0.41 - z);
    for u in -20..=20 {
        for v in -20..=20 {
            let (x, y) = (u as f32 / 31., v as f32 / 31.);
            let d = (x * x + y * y).sqrt();
            let h = (5. * d).sin() * 0.29 + 0.07 * (6. * x).cos();
            let col = if u == 1 || v == 1 {
                MINT
            } else {
                Color32::from_rgb(73, 157, 190).gamma_multiply((1. - d * 0.68).max(0.3))
            };
            painter.circle_filled(project(x, y, h), 1.25, col);
        }
    }
    painter.text(
        r.center_bottom() - vec2(0., 65.),
        Align2::CENTER_CENTER,
        if folder {
            "Ready for your first scan"
        } else {
            "Create your first project"
        },
        FontId::proportional(20.),
        Color32::WHITE,
    );
    painter.text(
        r.center_bottom() - vec2(0., 36.),
        Align2::CENTER_CENTER,
        if folder {
            "Choose New scan or import an existing mesh."
        } else {
            "Choose New project to keep your scans and meshes together."
        },
        FontId::proportional(14.),
        MUTED,
    );
}
