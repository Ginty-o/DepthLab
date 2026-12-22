//! A single visible context. Home > project > capture or one surface.
use super::{MINT, MUTED, PANEL, Studio, anchors, layers, live, project::Project};
use eframe::egui::*;
use std::{path::PathBuf, time::Duration};

pub enum Offline {
    Build(Project),
    Recover(PathBuf),
    Replay(PathBuf),
    Recorded(Project),
}
#[derive(Clone, Copy)]
pub enum Leave {
    Home,
    Project,
    Close,
}
#[derive(Default)]
pub struct Setup {
    name: String,
    mode: usize,
    extended: bool,
    layout: Option<anchors::Layout>,
    error: String,
    continuation: Option<(PathBuf, Project)>,
}
impl Setup {
    fn heading(&self) -> &'static str {
        if self.continuation.is_some() {
            "Continue scan"
        } else {
            "New scan"
        }
    }
    pub fn new(folder: &std::path::Path) -> Self {
        let mut setup = Self::default();
        let file = folder.join(anchors::FILE);
        if file.exists() {
            match anchors::Layout::read(&file) {
                Ok(layout) => {
                    setup.layout = Some(layout);
                    setup.mode = 2;
                }
                Err(e) => {
                    setup.error = format!(
                        "Cannot load fixed markers. {e} Choose another tracking mode or check markers.csv."
                    );
                    setup.mode = 2;
                }
            }
        }
        setup.name = layers::next_name(folder);
        setup
    }
    pub fn resume(folder: &std::path::Path, path: PathBuf) -> depthlab_usb::Result<Self> {
        let p = Project::continuation(folder, &path)?;
        let title = layers::title(&path);
        let base = title
            .rsplit_once(" / Pass ")
            .filter(|(_, n)| n.parse::<usize>().is_ok())
            .map_or(title.as_str(), |(base, _)| base);
        Ok(Self {
            name: format!(
                "{} / Pass {}",
                base.chars().take(49).collect::<String>(),
                p.takes.len() + 1
            ),
            extended: p.extended(),
            mode: if p.room {
                3
            } else if p.layout.is_some() {
                2
            } else if p.hybrid {
                1
            } else {
                0
            },
            continuation: Some((path, p)),
            ..Default::default()
        })
    }
    fn checked_project(&self, dir: &std::path::Path) -> depthlab_usb::Result<Project> {
        let Some((path, expected)) = &self.continuation else {
            return self
                .project()
                .ok_or_else(|| "Choose a valid tracking mode.".into());
        };
        let p = Project::continuation(dir, path)?;
        if p.takes != expected.takes
            || p.prefixes != expected.prefixes
            || p.layout != expected.layout
            || p.hybrid != expected.hybrid
            || p.room != expected.room
            || p.auto != expected.auto
            || p.recovery != expected.recovery
            || p.gyro != expected.gyro
            || p.far != expected.far
            || p.voxel != expected.voxel
        {
            return Err("Scan changed. Reopen it from the project.".into());
        }
        Ok(p)
    }
    fn project(&self) -> Option<Project> {
        let mut p = Project {
            dense_preview: true,
            ..Default::default()
        };
        match self.mode {
            0 => p.recovery = depthlab_stereo::tracking::Recovery::Guarded,
            1 => p.hybrid = true,
            2 => p.layout = Some(self.layout.clone()?),
            3 => {
                p = Project::room();
                if self.extended {
                    p.far = super::room::EXTENDED;
                }
            }
            _ => return None,
        }
        Some(p)
    }
}
impl Studio {
    pub fn offline(&mut self, action: Offline) {
        let recovering = matches!(action, Offline::Recover(_));
        let (file, p, playback_only) = match action {
            Offline::Recover(path) => (path, Project::default(), false),
            Offline::Build(p) => (p.takes.last().unwrap().clone(), p, false),
            Offline::Recorded(p) => (p.takes[0].clone(), p, true),
            Offline::Replay(path) => (path, Project::default(), true),
        };
        self.ready = false;
        self.home.visible = false;
        self.setup.continuation = None;
        self.setup.name = layers::title(&file);
        if playback_only {
            self.setup.name.push_str(" / Replay");
        }
        if recovering {
            self.setup.name = format!("Recovered / {}", self.setup.name);
        } else if !playback_only {
            self.setup.name.push_str(" / Rebuild");
        }
        let dir = file.parent().unwrap().to_owned();
        // Recovery obtains its actual recipe after the checked prefix replay.
        let detail = !playback_only && (recovering || p.stereo_detail());
        self.live = Some(live::Live::start_in(
            self.root.clone(),
            live::Source::Replay(file),
            p,
            live::Options {
                connection: None,
                quality: self.quality,
                disk_first: self.disk_first,
                name: self.setup.name.clone(),
                dir,
                detail,
                feedback: false,
                key: false,
                playback_only,
            },
        ));
    }
    pub fn open_mesh(&mut self, path: PathBuf) {
        self.home.visible = false;
        self.ready = false;
        self.meshes = Default::default();
        self.meshes.open(path)
    }
    fn edited(&self) -> bool {
        self.meshes.edited() || self.live.as_ref().is_some_and(live::Live::edited)
    }
    fn navigate(&mut self, to: Leave, ctx: &Context) {
        if self.edited() {
            self.leaving = Some(to)
        } else {
            self.leave(to, ctx)
        }
    }
    fn leave(&mut self, to: Leave, ctx: &Context) {
        self.ready = false;
        self.live = None;
        self.meshes = Default::default();
        self.setup = Default::default();
        self.leaving = None;
        self.home.visible = true;
        match to {
            Leave::Home => self.home.show_root(),
            Leave::Project => self.home.back(),
            Leave::Close => ctx.send_viewport_cmd(ViewportCommand::Close),
        }
    }
    fn header(&mut self, ui: &mut Ui, busy: bool) {
        let project = self.home.project_dir().map(super::shelf::label);
        let title = if self.home.visible {
            String::new()
        } else if self.meshes.visible {
            self.meshes.name()
        } else if self.live.is_some() {
            self.setup.name.clone()
        } else {
            self.setup.heading().into()
        };
        ui.horizontal(|ui| {
            ui.set_height(39.);
            let (r, _) = ui.allocate_exact_size(vec2(31., 31.), Sense::hover());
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
            let end = ui.strong(RichText::new("DepthLab").size(20.)).rect;
            let home = ui
                .interact(r.union(end), Id::unique("home"), Sense::click())
                .on_hover_text(if busy {
                    "Finish the current operation first"
                } else {
                    "All projects"
                });
            if home.hovered() && !busy {
                ui.ctx().set_cursor_icon(CursorIcon::PointingHand)
            }
            if home.clicked() && !busy {
                self.navigate(Leave::Home, ui.ctx());
            }
            ui.add_space(12.);
            if ui
                .add_enabled(!busy, Button::new("Projects").frame(false))
                .clicked()
            {
                self.navigate(Leave::Home, ui.ctx());
            }
            if let Some(name) = project {
                ui.colored_label(MUTED, "/");
                if ui
                    .scope(|ui| {
                        ui.set_max_width((ui.available_width() - 555.).clamp(64., 196.));
                        ui.add_enabled(
                            !busy,
                            Button::new(RichText::new(&name).strong().color(MINT))
                                .truncate()
                                .frame(false),
                        )
                        .on_hover_text(&name)
                        .clicked()
                    })
                    .inner
                {
                    self.navigate(Leave::Project, ui.ctx())
                }
            }
            if !title.is_empty() {
                ui.colored_label(MUTED, "/");
                ui.allocate_ui_with_layout(
                    vec2((ui.available_width() - 500.).clamp(70., 350.), 30.),
                    Layout::left_to_right(Align::Center),
                    |ui| {
                        ui.add(Label::new(RichText::new(title).strong()).truncate());
                    },
                );
            }
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                if let Some(run) = &self.live {
                    let status = run.state();
                    ui.colored_label(
                        if status == "Check log" {
                            Color32::YELLOW
                        } else {
                            MINT
                        },
                        if status == "Check log" {
                            "Needs attention"
                        } else {
                            status
                        },
                    );
                } else if self.edited() {
                    ui.colored_label(MINT, "Edited copy");
                } else if !self.home.visible
                    && ui
                        .add_enabled(
                            !busy,
                            Button::new(if self.home.project_dir().is_some() {
                                "Back to project"
                            } else {
                                "All projects"
                            }),
                        )
                        .clicked()
                {
                    self.navigate(Leave::Project, ui.ctx())
                }
                if !self.home.visible {
                    self.reprocess(ui, busy);
                }
            });
        });
        ui.separator();
    }
    fn reprocess(&mut self, ui: &mut Ui, busy: bool) {
        let path = if self.meshes.visible {
            self.meshes.recipe()
        } else {
            self.live.as_ref().and_then(live::Live::recipe)
        };
        let Some(path) = path else { return };
        if !path.is_file() {
            return;
        }
        let changed = self.edited();
        // Recipes contain complete surveys. Avoid validating the survey on
        // every redraw while the user orbits the mesh. Reload on action.
        let key = Id::unique("studio-scan-recipe");
        let stamp = path.metadata().ok().and_then(|m| m.modified().ok());
        type SourceCache = (PathBuf, Option<std::time::SystemTime>, Vec<PathBuf>, bool);
        let cached = ui.data(|data| data.get_temp::<SourceCache>(key));
        let (takes, stereo) = match cached {
            Some((p, t, takes, stereo)) if p == path && t == stamp => (takes, stereo),
            _ => {
                let (stereo, takes) = Project::load(&path)
                    .map(|p| (p.stereo_detail() && p.prefixes.is_empty(), p.takes))
                    .unwrap_or_default();
                ui.data_mut(|data| {
                    data.insert_temp(key, (path.clone(), stamp, takes.clone(), stereo))
                });
                (takes, stereo)
            }
        };
        let available = !takes.is_empty() && takes.iter().all(|t| t.is_file());
        let resume = super::checkpoint::available(&path)
            && (!stereo || self.quality != crate::quality::Quality::Fast);
        let hint = if changed {
            "Save or undo your trims before reprocessing."
        } else if !available {
            "Original recording unavailable."
        } else if resume {
            "Verify saved stages and resume in a new version. Invalid stages are rebuilt."
        } else {
            "Rebuild from the original recording. Keep this version."
        };
        if stereo && available && !busy {
            self.quality.picker(ui);
        }
        let response = ui
            .add_enabled(
                !changed && !busy && available,
                Button::new(if resume { "Resume build" } else { "Reprocess" }),
            )
            .on_hover_text(hint);
        if self
            .home
            .project_dir()
            .is_some_and(|dir| path.parent() == Some(dir))
            && ui
                .add_enabled(!changed && !busy && available, Button::new("Continue scan"))
                .on_hover_text(if changed {
                    "Save or undo your edits first."
                } else if !available {
                    "Restore the original recordings first."
                } else {
                    "Record an overlapping pass. The current version stays available."
                })
                .clicked()
        {
            self.home_action(super::home::Action::Continue(path.clone()));
            return;
        }
        if response.clicked()
            && let Ok(p) = Project::load(&path)
        {
            self.meshes = Default::default();
            self.offline(Offline::Build(p));
        }
    }
    pub fn workspace(&mut self, ui: &mut Ui) {
        if let Some(run) = &mut self.live {
            run.poll();
        }
        let busy = self.home.locked()
            || self.live.as_ref().is_some_and(live::Live::running)
            || super::mesh_export::busy();
        if ui.input(|i| i.viewport().close_requested()) && (busy || self.edited()) {
            ui.ctx().send_viewport_cmd(ViewportCommand::CancelClose);
            if !busy {
                self.leaving = Some(Leave::Close);
            }
        }
        self.header(ui, busy);
        if super::mesh_export::busy() {
            ui.ctx().request_repaint_after(Duration::from_millis(150));
        }
        if self.home.visible {
            if let Some(a) = self.home.ui(ui, &self.root, !busy) {
                self.home_action(a)
            }
        } else if self.meshes.visible {
            self.meshes.ui(ui);
        } else if let Some(run) = &mut self.live {
            if let Some((_, p)) = &self.setup.continuation
                && run.running()
            {
                ui.colored_label(MUTED,format!("Pass {}   /   Preview shows this pass only. Studio combines all passes after Stop.",p.takes.len()+1));
            }
            if run.ui(ui, &self.root) && !busy {
                self.navigate(Leave::Project, ui.ctx())
            }
        } else if self.home.project_dir().is_some() {
            self.prepare(ui);
        } else {
            self.leave(Leave::Home, ui.ctx());
        }
        if let Some(target) = self.leaving {
            Modal::new(Id::unique("unsaved")).show(ui, |ui|{
                ui.set_width(378.);
                ui.heading("Leave this mesh?");
                ui.label("Your original is safe. Save or export a copy before leaving to keep your trims. Leaving closes both mesh versions.");
                ui.horizontal(|ui|{
                    if super::home::primary(ui,"Keep editing",true) || ui.input(|i| i.key_pressed(Key::Escape)){self.leaving=None;}
                    if ui.button("Leave without saving").clicked(){self.leave(target,ui.ctx())}
                });
            });
        }
    }
    fn prepare(&mut self, ui: &mut Ui) {
        let dir = self.home.project_dir().unwrap().to_owned();
        let continuing = self.setup.continuation.is_some();
        let width = ui.available_width().min(982.);
        let margin = ((ui.available_width() - width) / 2.).max(0.) as i8;
        Frame::NONE.inner_margin(Margin::symmetric(margin,18)).show(ui,|ui|{
            ScrollArea::vertical().show(ui,|ui|{
                ui.label(RichText::new(self.setup.heading()).strong().size(26.));
                if let Some(link)=&self.home.connection{
                    link.status(ui);
                    if link.route.is_some(){ui.label("20 fps wireless scan. Power off the scanner if the link fails and lights stay on.");}
                }else{
                    ui.colored_label(MUTED,"USB   /   Infrared depth and white fill   /   Continuous capture");
                    ui.small("For Wi-Fi, choose Scanner connection on Home before starting.");
                }
                ui.add_space(10.);
                let w=ui.available_width().min(width);
                ui.horizontal_top(|ui|{
                    ui.vertical(|ui|{
                        ui.set_width(w*0.53);
                        ui.strong(if continuing {"Combined scan name"}else{"Scan name"});
                        ui.add(TextEdit::singleline(&mut self.setup.name).char_limit(60).desired_width(w*0.48).margin(Margin::symmetric(9,7)));
                        ui.add_space(10.);
                        if let Some((path,p))=&self.setup.continuation {
                            ui.strong(format!("Adding pass {} to {}",p.takes.len()+1,layers::title(path)));
                            ui.colored_label(MINT,if p.extended() {"Room 20 m".into()} else if p.room {"Room".into()} else if let Some(layout)=&p.layout {format!("{} fixed markers",layout.len())} else if p.hybrid {"Marker assist".into()} else {"Markerless".into()});
                            ui.label(if p.layout.is_some() {"Leave the fixed markers in place. Keep five or more visible."}else if p.hybrid{"Keep the stickers fixed. Begin with five or more previously seen markers."}else{"Begin at the end of the previous pass. Hold a familiar view before moving into new areas."});
                            ui.label("The preview shows the new pass. After Stop, Studio aligns the recordings and builds a combined surface. The previous version stays in the project.");
                        } else {
                        ui.horizontal(|ui| {
                            ui.strong("Scan type");
                            let room = self.setup.mode == 3;
                            if ui.selectable_label(!room, "Object").clicked() && room {
                                self.setup.mode = if self.setup.layout.is_some(){2}else{0};
                                self.ready = false;
                            }
                            if ui.selectable_label(room, "Room").clicked() && !room {
                                self.setup.mode = 3;
                                self.ready = false;
                            }
                        });
                        ui.add_space(8.);
                        if self.setup.mode == 3 {
                            Frame::NONE.inner_margin(15.).corner_radius(9.).fill(PANEL).show(ui, |ui|{
                                ui.set_width(w*0.53-34.);
                                ui.colored_label(MINT, RichText::new("Room mapping").strong().size(18.));
                                ui.horizontal_wrapped(|ui| {
                                    let standard = ui.selectable_value(&mut self.setup.extended,false,"Standard 3.4 m").changed();
                                    let trial = ui.selectable_value(&mut self.setup.extended,true,"20 m trial").changed();
                                    if standard || trial {
                                        self.ready = false;
                                    }
                                });
                                if self.setup.extended {
                                    ui.label("Start about 1 m from a textured corner. Hold still until tracking begins, then aim farther and pause at each view.");
                                    ui.label("After processing, open Range points to measure distant features.");
                                    ui.colored_label(MUTED,"Rough distances only. The mesh still ends at 3.4 m. Without a map, only one stationary view can be saved.");
                                } else {
                                ui.add_space(6.);
                                ui.label("For walls, openings and furniture. Start near a corner where you can see both walls and the floor.");
                                ui.label("Sweep slowly with overlapping views. Pause briefly at each new view for a denser surface.");
                                ui.colored_label(MUTED, "Experimental. Distant surfaces can have gaps. Fixed markers are unused in this mode.");
                                }
                            });
                        }else{
                        ui.label(RichText::new("Tracking").strong().size(17.));
                        let names=[("Markerless","Follow the shape of the scene. No stickers needed."),("Marker assist","Add five or more dots to help track smooth surfaces."),("Fixed markers","Keep the scan in your imported coordinate system.")];
                        for (i,(name,note)) in names.into_iter().enumerate(){
                            if i==2 && self.setup.layout.is_none(){continue}
                            let selected=i==self.setup.mode;
                            let row=Frame::NONE.inner_margin(12.).corner_radius(7.).fill(if selected{Color32::from_rgb(24,61,62)}else{PANEL})
                                .stroke(Stroke::new(1.,if selected{MINT}else{PANEL})).show(ui,|ui|{
                                ui.set_width(w*0.53-30.);
                                let clicked=ui.radio(selected,RichText::new(name).strong().size(15.)).clicked();
                                ui.colored_label(MUTED,note);
                                clicked
                            });
                            if row.inner || row.response.interact(Sense::click()).on_hover_cursor(CursorIcon::PointingHand).clicked(){
                                self.setup.mode=i; self.ready=false;
                            }
                        }
                        if let Some(layout)=&self.setup.layout{
                            if self.setup.mode==2 {ui.colored_label(MINT,format!("{} fixed markers. Keep at least five in view.",layout.len()));}
                            else{ui.colored_label(Color32::YELLOW,"This scan will use its own origin.");}
                        }else if self.setup.error.is_empty(){
                            ui.colored_label(MUTED,"Have surveyed markers? Import a marker setup from the project first.");
                        }
                        if !self.setup.error.is_empty(){ui.colored_label(Color32::YELLOW,&self.setup.error);}
                        }
                        }
                        if !self.setup.error.is_empty() && continuing {ui.colored_label(Color32::YELLOW,&self.setup.error);}
                        ui.add_space(6.);
                        if !continuing && self.setup.mode == 0 {self.quality.setup(ui);}
                        ui.add_space(6.);
                        ui.horizontal(|ui|{
                            ui.strong("Recording");
                            ui.selectable_value(&mut self.disk_first,false,"RAM first");
                            ui.selectable_value(&mut self.disk_first,true,"Disk");
                        });
                        if self.disk_first {
                            ui.small("Write to disk as you scan for better crash recovery.");
                        } else {
                            ui.small("Compress in memory. Save on Stop or spill to disk when memory runs low. A crash can lose unsaved data.");
                        }
                        ui.checkbox(&mut self.sounds,"Scanner sound alerts").on_hover_text("The scanner chirps on lock and plays a lower tone on loss.");
                    });
                    ui.add_space(12.);
                    ui.vertical(|ui|{Frame::NONE.inner_margin(19.).corner_radius(9.).fill(PANEL).show(ui,|ui|{
                        ui.set_width(w*0.47-76.);
                        ui.label(RichText::new("Using the scanner").size(17.).strong());
                        for (key,tip) in [("1","Prepare here, then wait for Ready."),("2","Press Scan to start. Use + and \u{2212} for exposure."),("3","Press Scan again to stop and build your mesh.") ]{
                            ui.horizontal_top(|ui|{ui.colored_label(MINT,RichText::new(key).strong());ui.add(Label::new(tip).wrap());});
                        }
                        ui.separator();
                        ui.label(if self.setup.mode==3 && self.setup.extended {"For distance only, aim at a textured target in good light. Keep still and stop after a few seconds. For a map, include nearby surfaces."}else if self.setup.mode==3 {"Start about 1 m away. Keep a doorway or furniture in view to prevent sideways drift on blank walls. Use RGB to see the camera colors."}else if continuing {"Combined scans use the standard mesh. Existing detail layers stay available."}else if self.setup.mode==0 && self.quality==crate::quality::Quality::Fast {"Studio saves the base mesh. Choose Reprocess later for more detail."}else if self.setup.mode==0{"A standard mesh is saved first. Studio then checks whether it can recover finer detail."}else{"Marker tracking builds a standard mesh automatically."});
                        ui.add_space(6.);
                        ui.checkbox(&mut self.ready,"EXStar is closed. I am behind the scanner with a clear light path and open vents.");
                        let name=self.setup.name.trim();
                        let valid=!name.is_empty() && !name.chars().any(char::is_control);
                        if !valid{ui.colored_label(Color32::YELLOW,"Enter a scan name.");}
                        let can_start=continuing || self.setup.mode!=2 || self.setup.layout.is_some();
                        ui.add_space(4.);
                        if super::home::primary(ui,"Prepare scanner",self.ready && valid && can_start && self.home.connection.as_ref().is_none_or(|link|link.ready())){
                            self.ready=false;
                            let p=match self.setup.checked_project(&dir) {
                                Ok(p)=>p,
                                Err(e)=>{self.setup.error=e.to_string();return}
                            };
                            let detail=!continuing && self.setup.mode==0;
                            let run=live::Live::start_in(self.root.clone(),live::Source::Usb(depthlab_usb::sdk::DepthMode::RapidFill(depthlab_usb::sdk::ScanLimit::UntilStop)),p,
                                live::Options{connection:self.home.connection.clone(),dir,quality:self.quality,disk_first:self.disk_first,name:name.to_owned(),detail,key:true,feedback:self.sounds,playback_only:false});
                            self.live=Some(run);
                        }
                        ui.colored_label(MUTED,"Lights stay off until you press Scan.");
                    });
                    });
                });
            });
        });
    }
}
#[test]
fn fixed_tracking_never_falls_back_to_relative() {
    let mut setup = Setup::default();
    assert!(!setup.project().unwrap().hybrid);
    setup.mode = 1;
    assert!(setup.project().unwrap().hybrid);
    setup.mode = 2;
    assert!(setup.project().is_none());
    setup.mode = 3;
    let p = setup.project().unwrap();
    assert!(p.room && p.far == 3400. && !p.hybrid && p.layout.is_none());
    setup.extended = true;
    assert!(setup.project().unwrap().extended());
    setup.mode = 0;
    assert_eq!(setup.project().unwrap().far, 550.);
}

#[test]
fn project_boundary_clears_the_active_file_and_arming_state() {
    let root = std::env::temp_dir().join(format!(
        "dl-navigation-{}-{}",
        std::process::id(),
        layers::stamp()
    ));
    std::fs::create_dir(&root).unwrap();
    let a = layers::new_folder(&root, "First").unwrap();
    let b = layers::new_folder(&root, "Second").unwrap();
    let ctx = Context::default();
    let mut app = Studio {
        home: super::home::Home::new(&root, false),
        ..Default::default()
    };
    app.home.enter(&a);
    app.home.wait_for_index();
    app.home_action(super::home::Action::Scan);
    app.ready = true;
    app.setup.mode = 1;
    app.meshes.visible = true;
    app.leave(Leave::Home, &ctx);
    app.home.wait_for_index();
    assert!(!app.meshes.visible && !app.ready && app.home.project_dir().is_none());
    app.home.enter(&b);
    app.home_action(super::home::Action::Scan);
    assert_eq!(app.home.project_dir(), Some(b.as_path()));
    assert_eq!(app.setup.mode, 0);
    assert!(!app.ready && !app.meshes.visible && app.live.is_none());
    // Let the read-only indexer release its directory handle before cleanup.
    app.home.wait_for_index();
    for d in [a, b] {
        std::fs::remove_file(d.join(".dlspace")).unwrap();
        std::fs::remove_dir(d).unwrap();
    }
    std::fs::remove_dir(root).unwrap();
}

#[test]
fn continue_preserves_tracking_settings_and_keeps_original_project() {
    use std::fs;
    let dir = std::env::temp_dir().join(format!(
        "continue-{}-{}",
        std::process::id(),
        layers::stamp()
    ));
    fs::create_dir(&dir).unwrap();
    fs::write(dir.join(".dlspace"), "").unwrap();
    let path = dir.join("scan.dlproj");
    let mut p = Project {
        hybrid: true,
        voxel: 0.8,
        far: 425.,
        gyro: false,
        ..Default::default()
    };
    let raw = dir.join("a.dlfr");
    p.add(&raw).unwrap();
    p.save(&path).unwrap();
    assert!(Setup::resume(&dir, path.clone()).is_err());
    fs::write(&raw, b"immutable").unwrap();
    let setup = Setup::resume(&dir, path.clone()).unwrap();
    assert_eq!(setup.mode, 1);
    assert_eq!(setup.name, "scan / Pass 2");
    let mut combined = setup.checked_project(&dir).unwrap();
    assert!(combined.hybrid && !combined.gyro && combined.dense_preview);
    assert_eq!((combined.voxel, combined.far), (0.8, 425.));
    combined.add(&dir.join("b.dlfr")).unwrap();
    let joint = dir.join("two.dlproj");
    combined.save(&joint).unwrap();
    assert_eq!(Project::load(&joint).unwrap().takes.len(), 2);
    assert_eq!(Project::load(&path).unwrap().takes, vec![raw.clone()]);
    assert_eq!(fs::read(&raw).unwrap(), b"immutable");
    crate::trash::mark_legacy(&dir, &path).unwrap();
    assert!(setup.checked_project(&dir).is_err());
    crate::trash::restore(&dir, &path).unwrap();
    for f in [joint, path, raw, dir.join(".dlspace")] {
        fs::remove_file(f).unwrap()
    }
    fs::remove_dir(dir).unwrap();
}

#[test]
fn scan_map_only_for_new_markerless_scans() {
    let mut s = Setup::default();
    assert_eq!(
        s.project().unwrap().recovery,
        depthlab_stereo::tracking::Recovery::Guarded
    );
    s.mode = 1;
    let assisted = s.project().unwrap();
    assert!(assisted.hybrid && !assisted.recovery.enabled());
    s.mode = 2;
    assert!(s.project().is_none());
}
