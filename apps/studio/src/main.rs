mod archive;
mod capture;
mod closure;
mod depth;
mod detail;
mod evidence;
mod fair;
mod fine;
mod fine_panel;
mod fusion;
mod hybrid;
mod live;
mod marker_track;
mod meshes;
mod navigation;
mod observations;
mod optimize;
mod photo;
mod photo_stack;
mod project;
mod rays;
mod recover;
mod review;
mod revisit;
mod samples;
mod scan;
mod trajectory;
mod viewport;
mod zero;
use eframe::egui::*;
use review::Take;
use std::{
    path::PathBuf,
    thread,
    time::{Duration, Instant},
};
// Presets change the initial selection only. They cannot arm a capture.
fn continuous_preset(
    mut args: impl Iterator<Item = std::ffi::OsString>,
) -> Result<Option<u64>, &'static str> {
    let Some(mode) = args.next() else {
        return Ok(None);
    };
    let usage = "Use [--library ABSOLUTE_DIRECTORY] [--continuous [SECONDS]], 4 seconds minimum";
    if mode != "--continuous" {
        return Err(usage);
    }
    let Some(value) = args.next() else {
        return Ok(Some(0));
    };
    let n = value
        .to_str()
        .and_then(|v| v.parse::<u32>().ok())
        .filter(|n| *n >= 4)
        .ok_or(usage)?;
    if args.next().is_some() {
        return Err(usage);
    }
    Ok(Some(u64::from(n)))
}

#[test]
fn presets_are_explicit() {
    let parse = |a: &[&str]| continuous_preset(a.iter().map(std::ffi::OsString::from));
    assert_eq!(parse(&[]), Ok(None));
    assert_eq!(parse(&["--continuous"]), Ok(Some(0)));
    assert_eq!(parse(&["--continuous", "120"]), Ok(Some(120)));
    for bad in ["0", "3", "-1", "forever", "4294967296"] {
        assert!(parse(&["--continuous", bad]).is_err());
    }
    assert!(parse(&["--continuous", "4", "5"]).is_err());
}
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .ancestors()
        .nth(2)
        .unwrap()
        .to_owned();
    let mut args = std::env::args_os().skip(1).peekable();
    let mut local = root.join("local");
    if args.peek().is_some_and(|arg| arg == "--audit") {
        args.next();
        if let Some(dir) = args.next() {
            local = dir.into();
        }
        if args.next().is_some() || !local.is_dir() {
            return Err("Use --audit [EXISTING_DIRECTORY]".into());
        }
        for path in library(&local) {
            let t = Take::open(&path)?;
            println!(
                "{} {} {:?} IMU {} CPU {:?} timing {} tail {}",
                path.display(),
                t.source,
                t.counts,
                t.imu,
                t.cpu,
                t.timing,
                t.tail
            )
        }
        return Ok(());
    }
    let mesh = if args.peek().is_some_and(|arg| arg == "--view") {
        args.next();
        Some(PathBuf::from(args.next().ok_or("Use --view MESH.ply")?))
    } else {
        None
    };
    if args.peek().is_some_and(|arg| arg == "--library") {
        args.next();
        local = args
            .next()
            .ok_or("Use --library ABSOLUTE_DIRECTORY")?
            .into();
        if !local.is_absolute() {
            return Err("Use --library ABSOLUTE_DIRECTORY".into());
        }
    } else if args.peek().is_some_and(|arg| arg != "--continuous") {
        return depth::cli(&root, &std::env::args().skip(1).collect::<Vec<_>>());
    }
    let timer = continuous_preset(args)?;
    std::fs::create_dir_all(&local)?;
    let options = eframe::NativeOptions {
        viewport: ViewportBuilder::default()
            .with_inner_size([1130., 765.])
            .with_min_inner_size([870., 620.]),
        ..Default::default()
    };
    eframe::run_native(
        "DepthLab Studio · IR Rapid",
        options,
        Box::new(move |cc| {
            cc.egui_ctx.set_visuals(Visuals::dark());
            let mut app = Studio {
                detail_finish: true,
                root,
                files: library(&local),
                library: local,
                timer_enabled: timer.is_some_and(|n| n > 0),
                timer_secs: timer.filter(|&n| n > 0).unwrap_or(120),
                seconds: 3,
                contrast: true,
                limit: if timer.is_some() {
                    depthlab_usb::sdk::ScanLimit::UntilStop
                } else {
                    Default::default()
                },
                key_start: true,
                lead: false,
                sounds: true,
                short_ir: true,
                ..Default::default()
            };
            if let Some(p) = mesh {
                app.meshes.refresh(&app.library);
                app.meshes.open(p);
            }
            Ok(Box::new(app))
        }),
    )?;
    Ok(())
}
fn library(local: &std::path::Path) -> Vec<PathBuf> {
    let mut list: Vec<_> = std::fs::read_dir(local)
        .into_iter()
        .flatten()
        .flatten()
        .map(|e| e.path())
        .filter(|p| p.extension().is_some_and(|e| e == "dlfr"))
        .collect();
    list.sort();
    list.reverse();
    list
}

type Job = thread::JoinHandle<Result<(PathBuf, Take), String>>;
#[derive(Default)]
struct Studio {
    meshes: meshes::Viewer,
    live: Option<live::Live>,
    project: project::Project,
    limit: depthlab_usb::sdk::ScanLimit,
    timer_enabled: bool,
    timer_secs: u64,
    library: PathBuf,
    key_start: bool,
    lead: bool,
    sounds: bool,
    tools: bool,

    mode: depthlab_usb::sdk::DepthMode,
    root: PathBuf,
    files: Vec<PathBuf>,
    path: PathBuf,
    take: Option<Take>,
    job: Option<Job>,
    message: String,
    seconds: u64,
    ready: bool,
    channel: usize,
    index: usize,
    contrast: bool,
    play: Option<Instant>,
    texture: Option<TextureHandle>,
    recording: bool,
    ir: bool,
    rapid: bool,
    short_ir: bool,
    sweep: bool,
    continuous_guide: bool,
    detail_guide: live::DetailGuide,
    detail_finish: bool,
    scene: Option<viewport::Scene>,
    building: Option<thread::JoinHandle<Result<Vec<depthlab_stereo::Point>, String>>>,
}
const MINT: Color32 = Color32::from_rgb(97, 225, 191);
const MUTED: Color32 = Color32::from_rgb(159, 179, 197);
const PANEL: Color32 = Color32::from_rgb(26, 35, 46);
impl Studio {
    fn start(&mut self, path: Option<PathBuf>) {
        if self.job.is_some() {
            return;
        }
        self.scene = None;
        self.recording = path.is_none();
        let ir = self.ir;
        self.ir = false;
        self.rapid = false;
        self.message = if self.recording {
            "Checking USB, recording and verifying shutdown…"
        } else {
            "Checking recording and decoding frames…"
        }
        .into();
        self.take = None;
        self.texture = None;
        self.play = None;
        self.index = 0;
        self.ready = false;
        let root = self.root.clone();
        let seconds = self.seconds;
        let library = self.library.clone();
        self.job = Some(thread::spawn(move || {
            let file = match path {
                Some(p) => p,
                None => capture::usb(&root, &library, seconds, ir).map_err(|e| e.to_string())?,
            };
            let take = Take::open(&file).map_err(|e| e.to_string())?;
            Ok((file, take))
        }));
    }
    fn poll(&mut self, ctx: &Context) {
        if let Some(task) = &self.building {
            ctx.request_repaint_after(Duration::from_millis(30));
            if task.is_finished() {
                match self
                    .building
                    .take()
                    .unwrap()
                    .join()
                    .unwrap_or_else(|_| Err("Stereo worker failed".into()))
                {
                    Ok(p) => {
                        self.scene = Some(viewport::Scene::new(p));
                        self.message.clear();
                    }
                    Err(e) => self.message = e,
                }
            }
        }
        if self.job.is_none() {
            return;
        }
        if self.recording && ctx.input(|i| i.viewport().close_requested()) {
            ctx.send_viewport_cmd(ViewportCommand::CancelClose);
        }
        ctx.request_repaint_after(Duration::from_millis(50));
        if !self.job.as_ref().unwrap().is_finished() {
            return;
        }
        match self
            .job
            .take()
            .unwrap()
            .join()
            .unwrap_or_else(|_| Err("Worker stopped unexpectedly".into()))
        {
            Ok((p, t)) => {
                self.files = library(&self.library);
                if p.file_stem()
                    .is_some_and(|s| s.to_string_lossy().starts_with("IR-"))
                {
                    self.index = t.cameras[0]
                        .iter()
                        .enumerate()
                        .max_by_key(|(_, v)| {
                            v.pixels
                                .windows(2)
                                .map(|p| u64::from(p[0].abs_diff(p[1])))
                                .sum::<u64>()
                        })
                        .map_or(0, |x| x.0);
                }
                self.path = p;
                self.take = Some(t);
                self.message.clear();
            }
            Err(e) => {
                self.message = if self.recording {
                    format!("USB capture failed. Check scanner state before retrying. {e}")
                } else {
                    e
                };
            }
        }
        self.recording = false;
    }
    fn scan_panel(&mut self, ui: &mut Ui) {
        let count = self.project.takes.len();
        ui.horizontal(|ui| {
            ui.label(
                RichText::new(format!("PROJECT   /   {count} takes"))
                    .strong()
                    .color(MINT),
            );
            if ui.small_button("New").clicked() {
                self.project = project::Project::default();
                self.ready = false;
            }
        });
        ui.small("IR + white   /   40 fps");
        ui.label("Capture duration");
        use depthlab_usb::sdk::ScanLimit::*;
        ui.horizontal(|ui| {
            for limit in [Check, Short, Extended] {
                if ui
                    .selectable_value(&mut self.limit, limit, format!("{} s", limit as u64))
                    .changed()
                {
                    self.ready = false;
                }
            }
        });
        if ui
            .selectable_value(&mut self.limit, UntilStop, "Continuous")
            .changed()
        {
            self.ready = false;
        }
        let continuous = self.limit == UntilStop;
        if continuous {
            self.lead = false;
            self.key_start = true;
            if ui
                .checkbox(&mut self.timer_enabled, "Auto-stop timer")
                .changed()
            {
                self.ready = false;
            }
            if self.timer_enabled {
                if ui
                    .add(
                        DragValue::new(&mut self.timer_secs)
                            .range(4..=u32::MAX as u64)
                            .suffix(" seconds"),
                    )
                    .changed()
                {
                    self.ready = false;
                }
                ui.small(format!(
                    "About {:.1} GB raw",
                    (self.timer_secs + 2) as f64 * 0.16
                ));
            }
            ui.small("Scan or Space stops and saves. About 9.6 GB/min.");
            ui.checkbox(&mut self.continuous_guide, "Alternate Shift and Arc cues");
            if self.continuous_guide {
                ui.small("New movement every 30 s. Recording stays active.");
            }
        } else {
            ui.small(format!(
                "~{:.1} GB per take · Space stops",
                (self.limit as u64 + 2) as f32 * 0.16
            ));
        }
        ui.add(
            Label::new(RichText::new(format!("Save in {}", self.library.display())).small())
                .truncate(),
        )
        .on_hover_text(self.library.display().to_string());
        if self.limit != Check {
            ui.colored_label(
                Color32::YELLOW,
                "Experimental · verify the shorter run first.",
            );
        }
        ui.horizontal(|ui| {
            ui.label("Standard (mm)");
            for v in [0.75, 1., 1.5] {
                ui.selectable_value(&mut self.project.voxel, v, format!("{v}"));
            }
        });
        ui.add(Slider::new(&mut self.project.far, 150.0..=1000.).text("Far limit"));
        ui.checkbox(&mut self.project.gyro, "Gyro hints on rebuild");
        ui.label("IR tracking");
        let previous = (self.project.hybrid, self.project.auto);
        let mut mode = previous;
        ui.horizontal_wrapped(|ui| {
            ui.selectable_value(&mut mode, (false, false), "Markerless");
            ui.selectable_value(&mut mode, (true, true), "Auto");
            ui.selectable_value(&mut mode, (true, false), "Marker assist");
        });
        if previous != mode {
            (self.project.hybrid, self.project.auto) = mode;
            self.project.preview = None;
            self.ready = false;
        }
        if self.project.auto {
            ui.small(
                "Starts markerless. Consistent dots enable assistance. Single take recommended.",
            );
        } else if self.project.hybrid {
            ui.small("Optional · keep five or more irregularly spaced dots visible. Marker refinement on Finish is single-take only.");
        } else {
            if ui
                .checkbox(&mut self.project.recovery, "Experimental sparse recovery")
                .changed()
            {
                self.project.preview = None;
                self.ready = false;
            }
            ui.small("No dots needed. Keep corners and surfaces at different depths in view.");
        }
        if !continuous {
            if ui
                .checkbox(&mut self.lead, "Live preview before mapping")
                .changed()
            {
                self.ready = false;
            }
            if self.lead {
                ui.small("Starts lights and saves raw data. Tap Scan to map within the timer.");
            } else {
                ui.checkbox(&mut self.key_start, "Prepare before Scan tap");
            }
        }
        ui.add_enabled(
            self.project.preview.is_none(),
            eframe::egui::Checkbox::new(
                &mut self.project.dense_preview,
                "Detailed live mesh · 1.5 mm",
            ),
        );
        let eligible = !self.project.hybrid && !self.project.auto;
        ui.add_enabled(eligible && count<=1,Checkbox::new(&mut self.detail_finish,"Full detail / 0.38 mm"))
            .on_hover_text("One markerless take with color and IMU, up to 7,200 pose rows. Requires Python and several GB of scratch space. Standard mesh is retained.");
        ui.small(if !eligible || count > 1 {
            "Full detail requires one markerless take."
        } else if !self.detail_finish {
            "Stop to save. Use Finish to rebuild."
        } else if count == 1 {
            "Finish rebuilds full detail. Appending switches to standard."
        } else {
            "Auto-build after stop. Up to 7,200 pairs. Allow several GB of scratch space."
        });
        ui.checkbox(&mut self.sounds, "Tracking sound alerts");
        ui.small(
            "Scan starts when ready. Tap again to stop. + / \u{2212} adjusts stereo exposure.",
        );
        let guided = !self.lead && self.limit as u64 == 30;
        if guided {
            use live::DetailGuide::*;
            ui.horizontal(|ui| {
                ui.selectable_value(&mut self.detail_guide, Standard, "Standard");
                ui.selectable_value(&mut self.detail_guide, Shift, "Shift");
                ui.selectable_value(&mut self.detail_guide, Arc, "Arc");
            });
            if self.detail_guide == Standard {
                ui.checkbox(&mut self.sweep, "Guide 30 s validation sweep");
            }
        }
        ui.small("Experimental dual light. Matte target, clear path. Stay behind scanner.");
        ui.checkbox(
            &mut self.ready,
            "EXStar closed, vents clear, fan audible. I’m monitoring.",
        );
        let title = match (self.key_start, count) {
            _ if self.lead => "Start lit preview",
            (true, 0) => "Prepare scanner",
            (true, _) => "Prepare to resume",
            (false, 0) => "Start scan",
            _ => "Resume scan",
        };
        if ui
            .add_enabled(
                self.ready && count < 16,
                Button::new(RichText::new(title).strong().color(Color32::BLACK))
                    .fill(MINT)
                    .min_size(vec2(204., 36.)),
            )
            .clicked()
        {
            self.ready = false;
            self.play = None;
            let mut run = live::Live::start_in(
                self.root.clone(),
                live::Source::Usb(depthlab_usb::sdk::DepthMode::RapidFill(self.limit)),
                (continuous && self.continuous_guide)
                    || (guided && (self.sweep || self.detail_guide != live::DetailGuide::Standard)),
                self.project.clone(),
                live::Options {
                    detail: self.detail_finish && eligible && count == 0,
                    key: self.key_start && !self.lead,
                    feedback: self.sounds,
                    lead: self.lead,
                    timer: if continuous && self.timer_enabled {
                        self.timer_secs
                    } else {
                        0
                    },
                    dir: self.library.clone(),
                },
            );
            run.detail_guide = self.detail_guide;
            self.live = Some(run);
        }
        if let Some(last) = self.project.takes.last() {
            let single =
                self.project.takes.len() == 1 && !self.project.hybrid && !self.project.auto;
            if ui.button("Finish · Rebuild mesh").clicked() {
                self.ready = false;
                self.play = None;
                self.live = Some(live::Live::start_in(
                    self.root.clone(),
                    live::Source::Replay(last.clone()),
                    false,
                    self.project.clone(),
                    live::Options {
                        dir: last
                            .parent()
                            .map(std::path::Path::to_owned)
                            .unwrap_or_else(|| self.library.clone()),
                        key: false,
                        feedback: false,
                        lead: false,
                        timer: 0,
                        detail: single && self.detail_finish,
                    },
                ));
            }
            ui.small(if self.project.preview.is_some() {
                "Previous view retained · resume near it. Finish rebuilds all takes."
            } else {
                "Resume near the previous view. Finish aligns the saved takes."
            });
        }
    }
    fn sidebar(&mut self, ui: &mut Ui) {
        ui.set_width(214.);
        ui.horizontal(|ui| {
            if ui
                .selectable_label(!self.tools && !self.meshes.visible, "Scan")
                .clicked()
            {
                self.tools = false;
                self.meshes.visible = false;
                self.ready = false;
            }
            if ui.selectable_label(self.meshes.visible, "Meshes").clicked() {
                self.meshes.visible = true;
                self.meshes.refresh(&self.library);
                self.ready = false;
                self.play = None;
            }
            if ui
                .selectable_label(self.tools && !self.meshes.visible, "Diagnostics")
                .clicked()
            {
                self.tools = true;
                self.meshes.visible = false;
                self.ready = false;
            }
        });
        ui.separator();
        if self.meshes.visible {
            self.meshes.side(ui, &self.library);
            return;
        }
        ui.label(RichText::new("RECORDINGS").strong().color(MUTED));
        ui.add_space(6.);
        let mut chosen = None;
        ScrollArea::vertical()
            .max_height((ui.available_height() - 510.).max(75.))
            .show(ui, |ui| {
                for file in &self.files {
                    let label = file.file_stem().unwrap().to_string_lossy();
                    if ui
                        .add_sized(
                            [205., 31.],
                            Button::selectable(
                                self.take.is_some() && self.path == *file,
                                label.as_ref(),
                            ),
                        )
                        .clicked()
                    {
                        chosen = Some(file.clone());
                    }
                }
            });
        if let Some(file) = chosen {
            self.ready = false;
            self.start(Some(file))
        }
        if !self.tools {
            let mut choice = None;
            ComboBox::from_id_salt("projects")
                .selected_text("Open project…")
                .show_ui(ui, |ui| {
                    let mut paths: Vec<_> = std::fs::read_dir(&self.library)
                        .into_iter()
                        .flatten()
                        .flatten()
                        .map(|d| d.path())
                        .filter(|p| p.extension().is_some_and(|x| x == "dlproj"))
                        .collect();
                    paths.sort();
                    for path in paths.into_iter().rev() {
                        if ui
                            .selectable_label(false, path.file_stem().unwrap().to_string_lossy())
                            .clicked()
                        {
                            choice = Some(path);
                        }
                    }
                });
            if let Some(file) = choice {
                match project::Project::load(&file) {
                    Ok(p) => {
                        self.start(p.takes.last().cloned());
                        self.project = p;
                    }
                    Err(e) => {
                        self.message = e.to_string();
                        self.take = None;
                    }
                }
            }
            ui.separator();
            self.scan_panel(ui);
            return;
        }
        if ui.small_button("Refresh library").clicked() {
            self.files = library(&self.library);
        }
        ui.add_space(6.);
        ui.separator();
        ui.add_space(4.);
        ui.label(RichText::new("USB CAPTURE").strong().color(MUTED));
        if ui
            .checkbox(&mut self.ir, "IR snapshot · brief dot pattern")
            .changed()
        {
            self.ready = false;
            self.seconds = 3;
            self.rapid = false;
            self.short_ir = false;
            self.sweep = false;
        }
        if self.ir {
            if ui
                .checkbox(&mut self.rapid, "Record + mesh · 40 fps · 4 s IR")
                .changed()
            {
                self.ready = false;
            }
            if self.rapid
                && ui
                    .checkbox(&mut self.short_ir, "Short exposure · 650")
                    .changed()
            {
                self.ready = false;
            }
            if self.rapid
                && ui
                    .checkbox(&mut self.sweep, "Guide a slow depth sweep")
                    .changed()
            {
                self.ready = false;
            }
            ui.label("Matte target. Clear light path. Stay behind scanner.");
        } else {
            ui.label("Ambient light  /  IMU on");
            ui.horizontal(|ui| {
                for s in [3, 5] {
                    ui.selectable_value(&mut self.seconds, s, format!("{s} seconds"));
                }
            });
            ui.add_space(6.);
            ui.label(format!(
                "Allow about {} MB. Stops automatically.",
                self.seconds * 150
            ));
        }
        use depthlab_usb::sdk::DepthMode::*;
        if !self.ir {
            ui.label("Live only · mono exposure");
            ui.horizontal(|ui| {
                for (mode, label) in [
                    (AmbientShort, "650"),
                    (Ambient, "2000"),
                    (AmbientLong, "4000"),
                ] {
                    if ui.selectable_value(&mut self.mode, mode, label).changed() {
                        self.ready = false;
                    }
                }
            });
        }
        ui.checkbox(
            &mut self.ready,
            "EXStar closed, vents clear, fan audible. I’m monitoring.",
        );
        ui.add_space(6.);
        if ui
            .add_enabled(
                self.ready,
                Button::new(
                    RichText::new(if self.ir {
                        "Capture IR burst"
                    } else {
                        "Record USB take"
                    })
                    .strong()
                    .color(Color32::BLACK),
                )
                .fill(MINT)
                .min_size(vec2(205., 36.)),
            )
            .clicked()
        {
            self.start(None);
        }
        if ui
            .add_enabled(
                self.ready,
                Button::new(if self.ir {
                    if self.rapid {
                        "Scan + mesh · 4 s IR at 40 fps"
                    } else {
                        "Live 3D · one IR pulse"
                    }
                } else {
                    "Live 3D · 15 s ambient"
                }),
            )
            .clicked()
        {
            self.play = None;
            self.ready = false;
            let mode = if self.ir && self.rapid {
                if self.short_ir {
                    RapidShort
                } else {
                    RapidInfrared
                }
            } else if self.ir {
                Infrared
            } else {
                self.mode
            };
            self.rapid = false;
            self.ir = false;
            self.live = Some(live::Live::start_in(
                self.root.clone(),
                live::Source::Usb(mode),
                self.sweep && matches!(mode, RapidShort | RapidInfrared),
                self.project.clone(),
                live::Options {
                    detail: false,
                    dir: self.library.clone(),
                    key: false,
                    feedback: false,
                    lead: false,
                    timer: 0,
                },
            ));
        }
        ui.small("Rapid records stereo + IMU (~1 GB) and builds a mesh.");
    }
    fn viewer(&mut self, ui: &mut Ui) {
        if self.live.is_none() && self.meshes.visible {
            self.meshes.ui(ui);
            return;
        }
        if let Some(live) = &mut self.live {
            if live.ui(ui, &self.root) {
                if let Some(project) = live.project() {
                    self.project = project;
                }
                self.files = library(&self.library);
                self.ready = false;
                self.live = None;
            }
            return;
        }
        let Some(t) = &self.take else {
            ui.add_space(40.);
            ui.vertical_centered(|ui| {
                if self.job.is_some() {
                    ui.spinner();
                }
                ui.label(if self.message.is_empty() {
                    "Select a recording to review, or prepare the scanner for a new project."
                } else {
                    &self.message
                });
            });
            return;
        };
        if let Some(scene) = &mut self.scene {
            let back = ui
                .horizontal(|ui| {
                    let b = ui.button("Camera review").clicked();
                    ui.heading(format!(
                        "Stereo cloud    /    Pair {}",
                        t.cameras[self.channel][self.index].ordinal + 1
                    ));
                    b
                })
                .inner;
            scene.ui(
                ui,
                &self.path.with_extension(format!(
                    "pair-{}.ply",
                    t.cameras[self.channel][self.index].ordinal + 1
                )),
            );
            if back {
                self.scene = None;
            }
            return;
        }
        if self.building.is_some() {
            ui.spinner();
            ui.label("Rectifying stereo and checking matches…");
            return;
        }
        if !self.message.is_empty() {
            ui.colored_label(Color32::LIGHT_RED, &self.message);
        }
        ui.horizontal(|ui| {
            ui.heading(self.path.file_stem().unwrap().to_string_lossy().as_ref());
            ui.colored_label(MINT, format!("  {}   /   Camera review", t.source));
            if t.source != "Wi-Fi"
                && self.channel < 2
                && ui.button("Build 3D from stereo pair").clicked()
            {
                self.play = None;
                self.message.clear();
                let path = self.path.clone();
                let root = self.root.clone();
                let index = t.cameras[self.channel]
                    [self.index.min(t.cameras[self.channel].len() - 1)]
                .ordinal;
                self.building = Some(thread::spawn(move || {
                    depth::cloud(&root, &path, index).map_err(|e| e.to_string())
                }));
            }
        });
        ui.add_space(8.);
        ui.horizontal(|ui| {
            for (i, name) in ["Left", "Right", "Texture"].iter().enumerate() {
                if ui.selectable_value(&mut self.channel, i, *name).changed() {
                    self.texture = None;
                }
            }
            ui.separator();
            if ui.checkbox(&mut self.contrast, "Auto contrast").changed() {
                self.texture = None;
            }
            if matches!(t.source.as_str(), "USB legacy" | "USB Rapid")
                && ui.button("Track + mesh · GPU").clicked()
            {
                self.play = None;
                self.ready = false;
                let mut project = self.project.clone();
                project.takes.clear();
                self.live = Some(live::Live::start_with_guide(
                    self.root.clone(),
                    live::Source::Replay(self.path.clone()),
                    false,
                    project,
                    false,
                    false,
                    false,
                ));
            }
        });
        let views = &t.cameras[self.channel];
        let end = views.len() - 1;
        if t.stride[self.channel] > 1 {
            ui.small(format!(
                "Previewing every {} frames · reconstruction uses original recording",
                t.stride[self.channel]
            ));
        }
        self.index = self.index.min(end);
        if let Some(at) = self.play {
            ui.ctx().request_repaint_after(Duration::from_millis(15));
            let delay = views
                .get(self.index + 1)
                .map_or(500, |v| v.tick.wrapping_sub(views[self.index].tick));
            if at.elapsed() >= Duration::from_micros(100 * u64::from(delay.clamp(10, 10000))) {
                self.index = (self.index + 1) % views.len();
                self.play = Some(Instant::now());
                self.texture = None;
            }
        }
        let v = &views[self.index];
        let tex = self.texture.get_or_insert_with(|| {
            let mut pixels = v.pixels.clone();
            if self.contrast {
                let mut hist = [0usize; 256];
                for &x in &pixels {
                    hist[x as usize] += 1;
                }
                let mut n = 0;
                let white = hist
                    .iter()
                    .position(|x| {
                        n += x;
                        n * 100 >= pixels.len() * 99
                    })
                    .unwrap_or(255)
                    .max(5);
                for x in &mut pixels {
                    *x = (*x as usize * 235 / white).min(255) as u8;
                }
            }
            ui.ctx().load_texture(
                "camera",
                ColorImage::from_gray(v.size, &pixels),
                TextureOptions::LINEAR,
            )
        });
        ui.add_space(8.);
        let area = ui.available_size();
        let (rect, _) =
            ui.allocate_exact_size(vec2(area.x, (area.y - 138.).max(100.)), Sense::hover());
        let size = tex.size_vec2();
        let ratio = (rect.width() / size.x).min(rect.height() / size.y);
        ui.painter()
            .rect_filled(rect, 6., Color32::from_rgb(9, 14, 20));
        ui.painter().image(
            tex.id(),
            Rect::from_center_size(rect.center(), size * ratio),
            Rect::from_min_max(Pos2::ZERO, pos2(1., 1.)),
            Color32::WHITE,
        );
        ui.add_space(6.);
        ui.horizontal(|ui| {
            if ui
                .button(if self.play.is_some() { "Pause" } else { "Play" })
                .clicked()
            {
                self.play = if self.play.is_some() {
                    None
                } else {
                    Some(Instant::now())
                };
            }
            ui.spacing_mut().slider_width = (ui.available_width() - 160.).max(60.);
            if ui
                .add(Slider::new(&mut self.index, 0..=end).show_value(false))
                .changed()
            {
                self.play = None;
                self.texture = None;
            }
            ui.monospace(format!("{} / {}", v.ordinal + 1, t.counts[self.channel]));
        });
        ui.colored_label(
            MUTED,
            format!(
                "Frame {}    /    tick {}    /    {} timing outliers",
                v.id, v.tick, t.timing
            ),
        );
        ui.separator();
        ui.horizontal_wrapped(|ui| {
            ui.label(format!(
                "Frames   {} L   /   {} R   /   {} T",
                t.counts[0], t.counts[1], t.counts[2]
            ));
            if let (Some(cpu), Some(fan)) = (t.cpu, t.fan) {
                ui.label(format!(
                    "    {} IMU samples     ·     Final CPU {} °C     ·     Fan target {}",
                    t.imu, cpu, fan
                ));
            }
        });
        ui.small(format!("Partial tail {} bytes.", t.tail));
    }
}
impl eframe::App for Studio {
    fn ui(&mut self, ui: &mut Ui, _: &mut eframe::Frame) {
        self.poll(ui.ctx());
        if self.live.is_none()
            && self.job.is_none()
            && self.building.is_none()
            && let Some(p) =
                ui.input(|i| i.raw.dropped_files.first().map(|f| f.path().to_path_buf()))
            && p.extension().is_some_and(|e| e.eq_ignore_ascii_case("ply"))
        {
            self.ready = false;
            self.play = None;
            self.meshes.refresh(&self.library);
            self.meshes.open(p);
        }
        *ui.visuals_mut() = Visuals::dark();
        ui.visuals_mut().override_text_color = Some(Color32::from_rgb(230, 238, 246));
        ui.spacing_mut().item_spacing = vec2(9., 8.);
        ui.visuals_mut().selection.bg_fill = Color32::from_rgb(24, 97, 89);
        Frame::NONE
            .fill(Color32::from_rgb(16, 23, 32))
            .inner_margin(18.)
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.label(RichText::new("DEPTHLAB").size(22.).strong().color(MINT));
                    ui.label(RichText::new("Studio").size(22.));
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        ui.colored_label(MUTED, "EINSTAR 2    /    Volumetric scanning    ·    04");
                    });
                });
                ui.add_space(8.);
                ui.horizontal_top(|ui| {
                    Frame::NONE
                        .fill(PANEL)
                        .inner_margin(14.)
                        .corner_radius(8.)
                        .show(ui, |ui| {
                            ui.set_min_height(ui.available_height() - 4.);
                            ui.vertical(|ui| {
                                ui.set_width(214.);
                                ScrollArea::vertical().id_salt("sidebar").show(ui, |ui| {
                                    ui.add_enabled_ui(
                                        self.job.is_none()
                                            && self.building.is_none()
                                            && self.live.is_none(),
                                        |ui| self.sidebar(ui),
                                    );
                                });
                            });
                        });
                    ui.add_space(5.);
                    ui.vertical(|ui| self.viewer(ui));
                });
            });
    }
}
