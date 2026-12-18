//! Project-first landing screen. All device access requires an explicit action.
use super::{
    MINT, MUTED, PANEL, Studio,
    alignment::Pair,
    catalog::Action as LibraryAction,
    layers,
    project::Project,
    retention::{self, Review},
    shelf::{self, Shelf},
    station,
};
use eframe::egui::*;
use std::{
    path::{Path, PathBuf},
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};

pub enum Action {
    Reset,
    Folder(PathBuf),
    Scan(PathBuf),
    Open(PathBuf),
    Mesh(PathBuf),
    Library,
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
    Storage,
}
enum ResultItem {
    Link(String),
    Report(String),
    Review(Review),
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
    connection: Option<(Instant, String)>,
    confirmed: bool,
    white: bool,
    retired: bool,
    plan: Option<Review>,
    erase: String,
}
fn primary(ui: &mut Ui, text: &str, enable: bool) -> bool {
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
    if n < 1_000_000_000 {
        format!("{:.1} MB", n as f64 / 1e6)
    } else {
        format!("{:.2} GB", n as f64 / 1e9)
    }
}
impl Studio {
    pub(super) fn home_action(&mut self, action: Action) {
        match action {
            Action::Reset => self.reset_project(self.library.clone()),
            Action::Library => self.switch(2),
            Action::Mesh(path) => self.handle_library(LibraryAction::Mesh(path)),
            Action::Open(path) => match Project::load(&path) {
                Ok(p) => {
                    self.reset_project(path.parent().unwrap().to_owned());
                    self.handle_library(LibraryAction::Open(p));
                }
                Err(e) => self.home.message = e.to_string(),
            },
            Action::Folder(dir) => {
                if self.library != dir {
                    self.reset_project(dir);
                }
                self.home.enter(&self.library);
            }
            Action::Scan(dir) => {
                self.reset_project(dir);
                self.switch(0);
                self.collapsed = false;
            }
        }
    }
    fn reset_project(&mut self, dir: PathBuf) {
        self.live = None;
        self.project = Project::default();
        self.library = dir;
        self.files = super::library(&self.library);
        self.ready = false;
        self.scene = None;
        self.take = None;
        self.play = None;
        self.texture = None;
        self.message.clear();
        self.meshes.refresh(&self.library);
    }
}
impl Home {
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
        self.folder = None;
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
        self.message.clear();
        self.plan = None;
        self.erase.clear();
        self.confirmed = false;
        self.white = false;
        self.pair = None;
    }
    pub fn leave(&mut self) {
        self.reset(Page::List);
    }
    pub fn enter(&mut self, active: &Path) {
        self.reset(Page::List);
        self.query.clear();
        self.folder = active.join(".dlspace").is_file().then(|| active.to_owned());
        self.shelf = Shelf::default();
        self.refresh()
    }
    pub fn show_root(&mut self) {
        if self.folder.take().is_some() {
            self.shelf = Shelf::default();
            self.refresh()
        }
        self.reset(Page::List);
        self.query.clear();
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
                Ok(ResultItem::Link(s)) => self.connection = Some((Instant::now(), s)),
                Ok(ResultItem::Report(m)) => {
                    self.message = m;
                    self.connection = None;
                }
                Ok(ResultItem::Review(r)) => self.plan = Some(r),
                Ok(ResultItem::Imported(path)) => {
                    self.reset(Page::List);
                    self.refresh();
                    self.message = format!("Added {}", shelf::label(&path));
                    self.import.clear();
                }
                Ok(ResultItem::Retired(m)) => {
                    self.retired = true;
                    self.reset(Page::List);
                    self.refresh();
                    self.message = m;
                }
                Err(e) => {
                    self.plan = None;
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
    pub fn ui(
        &mut self,
        ui: &mut Ui,
        root: &Path,
        active: &Path,
        idle: bool,
        job: Option<&Path>,
    ) -> Option<Action> {
        self.poll(ui);
        if std::mem::take(&mut self.retired) {
            return Some(Action::Reset);
        }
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
        Frame::NONE.inner_margin(14.).show(ui, |ui| {
            self.page_ui(ui, root, active, idle, job, loading, &mut action)
        });
        action
    }
    #[allow(clippy::too_many_arguments)]
    fn page_ui(
        &mut self,
        ui: &mut Ui,
        root: &Path,
        active: &Path,
        idle: bool,
        job: Option<&Path>,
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
            if ui.button("Back to projects").clicked() {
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
        let folder = self.folder.is_some();
        if folder {
            ui.horizontal(|ui| {
                if ui.link("All projects").clicked() {
                    self.show_root();
                }
                ui.label(" / ");
                ui.label("Project");
            });
        }
        if folder != self.folder.is_some() {
            return;
        }
        let width = ui.available_width();
        let rail = if width >= 1010. { 278. } else { 222. };
        let left = width - rail - 24.;
        ui.horizontal_top(|ui| {
            ui.vertical(|ui| action = self.list(ui, left, idle, job, loading));
            ui.add_space(6.);
            ui.vertical(|ui| {
                if let Some(a) = self.rail(ui, rail, active, idle) {
                    action = Some(a)
                }
            });
        });
        *result = action;
    }
    fn list(
        &mut self,
        ui: &mut Ui,
        left: f32,
        idle: bool,
        job: Option<&Path>,
        loading: bool,
    ) -> Option<Action> {
        let folder = self.folder.is_some();
        let mut action = None;
        ui.set_width(left);
        ui.horizontal(|ui| {
            let title = self
                .folder
                .as_deref()
                .map(shelf::label)
                .unwrap_or_else(|| "Projects".into());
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
                        "+  New IR scan"
                    } else {
                        "+  New project"
                    },
                    idle,
                ) {
                    if folder {
                        action = Some(Action::Scan(self.dir().to_owned()));
                    } else {
                        self.reset(Page::Create);
                    }
                }
            });
        });
        ui.add(Label::new(RichText::new(self.dir().display().to_string()).color(MUTED)).truncate());
        ui.add_space(6.);
        ui.horizontal_wrapped(|ui| {
            ui.add(
                TextEdit::singleline(&mut self.query)
                    .hint_text(if folder {
                        "Find a scan"
                    } else {
                        "Search projects"
                    })
                    .desired_width((left - 205.).max(120.))
                    .margin(Margin::symmetric(10, 7)),
            );
            if ui.button("Refresh").clicked() {
                self.refresh();
            }
            if ui
                .button("Library")
                .on_hover_text("Browse recordings, switch folders or rebuild")
                .clicked()
            {
                action = Some(Action::Library);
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
            .filter(|e| e.display.to_lowercase().contains(&query))
            .count();
        if count == 0 {
            ui.add_space(28.);
            ui.strong(if !query.is_empty() {
                "No matches"
            } else if folder {
                "Ready for the first scan"
            } else {
                "Create your first project"
            });
            ui.label(if folder {
                "Start with IR or import a processed surface."
            } else {
                "Use Library to open an existing folder."
            });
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
                    if !e.display.to_lowercase().contains(&query) {
                        continue;
                    }
                    let running = job.is_some_and(|p| {
                        p.with_extension("dlproj") == e.path || p.parent() == Some(e.path.as_path())
                    });
                    Self::row(ui, e, left, running, idle, &mut action, &mut review);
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
        running: bool,
        idle: bool,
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
                            ui.add(
                                Label::new(RichText::new(&e.display).size(16.).strong()).truncate(),
                            )
                            .on_hover_text(e.path.display().to_string());
                            ui.add(Label::new(RichText::new(&e.note).color(MUTED)).truncate());
                            ui.horizontal_wrapped(|ui| {
                                let status = if running { "Processing" } else { e.status };
                                ui.colored_label(
                                    if matches!(
                                        status,
                                        "Cancelled" | "Missing raw" | "Check log" | "Check recipe"
                                    ) {
                                        Color32::from_rgb(250, 184, 104)
                                    } else {
                                        MINT
                                    },
                                    status,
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
                            if e.folder {
                                ui.add_space(12.);
                                if ui.add_enabled(idle, Button::new("Open project")).clicked() {
                                    *action = Some(Action::Folder(e.path.clone()));
                                }
                            } else if let Some(mesh) = &e.mesh {
                                if ui.add_enabled(!running, Button::new("View mesh")).clicked() {
                                    *action = Some(Action::Mesh(mesh.clone()));
                                }
                            } else if ui
                                .add_enabled(idle && e.recipe, Button::new("Open scan"))
                                .clicked()
                            {
                                *action = Some(Action::Open(e.path.clone()));
                            }
                            ui.horizontal(|ui| {
                                if !e.folder
                                    && e.recipe
                                    && e.mesh.is_some()
                                    && ui
                                        .add_enabled(idle, Button::new("Open").small())
                                        .on_hover_text("Open the raw project to resume or rebuild")
                                        .clicked()
                                {
                                    *action = Some(Action::Open(e.path.clone()));
                                }
                                if !e.folder
                                    && e.recipe
                                    && e.raw.len() == 1
                                    && e.mesh.is_some()
                                    && ui
                                        .add_enabled(idle, Button::new("Storage").small())
                                        .on_hover_text(
                                            "Review saving space by retiring this raw take",
                                        )
                                        .clicked()
                                {
                                    *review = Some(e.raw[0].clone());
                                }
                            });
                        });
                    });
                });
        });
    }
    fn rail(&mut self, ui: &mut Ui, rail: f32, active: &Path, idle: bool) -> Option<Action> {
        let folder = self.folder.is_some();
        let mut action = None;
        ui.set_width(rail);
        Frame::NONE
            .fill(PANEL)
            .inner_margin(16.)
            .corner_radius(9.)
            .show(ui, |ui| {
                ui.set_width(rail - 32.);
                ui.label(RichText::new("EINSTAR 2").strong().size(18.));
                let link = self
                    .connection
                    .as_ref()
                    .map_or("USB not checked".to_string(), |(t, s)| {
                        format!("{s}\nChecked {} s ago", t.elapsed().as_secs())
                    });
                ui.colored_label(MUTED, link);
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
            ui.colored_label(
                MUTED,
                "Capture IR directly or import a laser line mesh in mm.",
            );
        } else if active != self.root && active.join(".dlspace").is_file() {
            ui.strong("Current project");
            if ui
                .add_enabled(idle, Button::new(shelf::label(active)))
                .clicked()
            {
                action = Some(Action::Folder(active.to_owned()));
            }
        }
        ui.add_space(10.);
        if let Some(free) = self.shelf.free {
            ui.strong(format!("{} available", size(free)));
        }
        ui.colored_label(
            MUTED,
            "Use Storage beside a completed scan to review its raw recording.",
        );
        if !idle {
            ui.colored_label(MINT, "Return to Scan for the active job.");
        }
        action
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
                ui.label("EINSTAR 2   /   USB");
                ui.label("Close EXStar and leave the scanner powered on. The connection check reads link speed, idle status and health. Cameras stay off.");
                if primary(ui, "Connect via USB", idle) {
                    let root = root.to_owned();
                    self.connection = None;
                    self.run("Checking USB", move || {
                        Ok(ResultItem::Link(station::check(&root)?))
                    });
                }
                if let Some((t, s)) = &self.connection {
                    ui.colored_label(MINT, s);
                    ui.label(format!("Checked {} seconds ago. The handle is released between operations. Scan checks the device again.",t.elapsed().as_secs()));
                }
                ui.colored_label(MUTED,"Studio capture currently requires SuperSpeed USB. Wireless diagnostics remain separate.");
            }
            Page::Guide => {
                ui.heading("Camera calibration");
                ui.label("Use the factory dot board. Sweep three distances across five orientations. Each saved pose needs 40 marks in all three cameras.");
                ui.label(
                    "The guide saves a local candidate. It leaves factory calibration unchanged.",
                );
                ui.checkbox(&mut self.white, "Use white fill for the entire guide");
                ui.checkbox(
                    &mut self.confirmed,
                    "EXStar closed, board centered, light path clear. I am monitoring the scanner.",
                );
                if primary(ui, "Launch guide", idle && self.confirmed) {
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
                ui.label("Use a binary STL in millimeters or a DepthLab PLY. Studio saves a separate copy. You can align it after import.");
                ui.horizontal(|ui| {
                    ui.selectable_value(&mut self.laser, true, "Laser line");
                    ui.selectable_value(&mut self.laser, false, "IR");
                });
                ui.colored_label(MUTED,"Direct laser acquisition is unavailable. Import an exported laser surface here.");
                if let Some(p) =
                    ui.input(|i| i.raw.dropped_files.first().map(|f| f.path().to_path_buf()))
                {
                    self.import = p.display().to_string();
                }
                ui.add(
                    TextEdit::singleline(&mut self.import)
                        .desired_width(640.)
                        .hint_text("Drop a mesh or paste its full path"),
                );
                if primary(ui, "Import mesh", idle && !self.import.is_empty()) {
                    let input = PathBuf::from(self.import.trim().trim_matches('"'));
                    let dir = self.dir().to_owned();
                    let laser = self.laser;
                    self.run("Validating and importing triangles", move || {
                        Ok(ResultItem::Imported(layers::import(&input, &dir, laser)?))
                    });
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
                        .selected_text(layers::name(&self.paths[self.selection[k]]))
                        .show_ui(ui, |ui| {
                            for (i, p) in self.paths.iter().enumerate() {
                                ui.selectable_value(&mut self.selection[k], i, layers::name(p));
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
