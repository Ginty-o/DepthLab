//! File-backed project history. Indexing never opens recordings or starts a device.
use super::{MINT, MUTED, PANEL, project::Project};
use eframe::egui::*;
use std::{
    fs,
    io::{BufReader, Read},
    path::{Path, PathBuf},
    thread,
    time::{Duration, SystemTime},
};

pub enum Action {
    Folder(PathBuf),
    Mesh(PathBuf),
    Open(Project),
    Build(Project),
    Replay(PathBuf),
}
struct Entry {
    path: PathBuf,
    detail: PathBuf,
    standard: PathBuf,
    title: String,
    summary: String,
    history: String,
    time: SystemTime,
    thumbnail: Option<ColorImage>,
    texture: Option<TextureHandle>,
    ready: bool,
}
#[derive(Default)]
struct Index {
    entries: Vec<Entry>,
    raw: u64,
    derived: u64,
    scratch: u64,
    free: Option<u64>,
    error: String,
}
#[derive(Default)]
pub struct Library {
    dir: String,
    filter: String,
    index: Index,
    job: Option<thread::JoinHandle<Index>>,
    error: String,
}
fn note(path: &Path) -> String {
    let mut s = String::new();
    if let Ok(f) = fs::File::open(path) {
        let _ = f.take(8192).read_to_string(&mut s);
    }
    s.trim().to_owned()
}
pub(super) fn thumbnail(path: &Path) -> Option<ColorImage> {
    let mut reader = png::Decoder::new(BufReader::new(fs::File::open(path).ok()?))
        .read_info()
        .ok()?;
    let size = reader.output_buffer_size()?;
    if size > 16 << 20 {
        return None;
    }
    let mut buf = vec![0; size];
    let info = reader.next_frame(&mut buf).ok()?;
    if info.color_type != png::ColorType::Rgb || info.bit_depth != png::BitDepth::Eight {
        return None;
    }
    let (w, h) = (info.width as usize, info.height as usize);
    let mut preview = Vec::with_capacity(144 * 104 * 3);
    for y in 0..104 {
        for x in 0..144 {
            let p = ((y * h / 104) * w + x * w / 144) * 3;
            preview.extend_from_slice(&buf[p..p + 3]);
        }
    }
    Some(ColorImage::from_rgb([144, 104], &preview))
}
fn scratch(dir: &Path, depth: usize) -> u64 {
    if depth > 5 {
        return 0;
    }
    fs::read_dir(dir)
        .into_iter()
        .flatten()
        .flatten()
        .map(|d| {
            let Ok(kind) = d.file_type() else {
                return 0;
            };
            if kind.is_dir() {
                scratch(&d.path(), depth + 1)
            } else if kind.is_file() && d.file_name() != "scene.ply" {
                d.metadata().map_or(0, |m| m.len())
            } else {
                0
            }
        })
        .sum()
}
fn index(dir: &Path) -> Index {
    let mut result = Index {
        free: depthlab_usb::session::free_space(dir).ok(),
        ..Default::default()
    };
    let list = match fs::read_dir(dir) {
        Ok(d) => d,
        Err(e) => {
            result.error = e.to_string();
            return result;
        }
    };
    for entry in list.flatten() {
        let Ok(kind) = entry.file_type() else {
            continue;
        };
        let path = entry.path();
        let ext = path
            .extension()
            .and_then(|s| s.to_str())
            .unwrap_or_default();
        if kind.is_dir() && ext == "detail" {
            result.scratch += scratch(&path, 0);
            result.derived += path.join("scene.ply").metadata().map_or(0, |m| m.len());
        }
        if !kind.is_file() {
            continue;
        }
        let bytes = entry.metadata().map_or(0, |m| m.len());
        match ext {
            "dlfr" => result.raw += bytes,
            "ply" | "png" | "dlproj" | "csv" => result.derived += bytes,
            _ => {}
        }
        if ext != "dlproj" {
            continue;
        }
        let standard = path.with_extension("ply");
        let detail = path.with_extension("detail").join("scene.ply");
        let title = path
            .file_stem()
            .unwrap_or_default()
            .to_string_lossy()
            .to_string();
        let time = entry
            .metadata()
            .and_then(|m| m.modified())
            .unwrap_or(SystemTime::UNIX_EPOCH);
        let (summary, ready) = match Project::load(&path) {
            Ok(p) => {
                let ok = p.takes.iter().all(|x| x.is_file());
                let mode = if p.auto {
                    "Auto"
                } else if p.hybrid {
                    "Markers"
                } else {
                    "Markerless"
                };
                (
                    format!(
                        "{mode}   /   {} take(s)   /   {} mm standard{}",
                        p.takes.len(),
                        p.voxel,
                        if ok {
                            ""
                        } else if p
                            .takes
                            .iter()
                            .all(|t| t.is_file() || super::retention::marker(t).is_file())
                        {
                            "   /   Mesh only"
                        } else {
                            "   /   Missing recording"
                        }
                    ),
                    ok,
                )
            }
            Err(e) => (e.to_string(), false),
        };
        let history = [
            note(&path.with_extension("history.txt")),
            note(&path.with_extension("timing.txt")),
            note(&path.with_extension("detail").join("stage.txt")),
        ]
        .into_iter()
        .filter(|s| !s.is_empty())
        .collect::<Vec<_>>()
        .join("\n");
        result.entries.push(Entry {
            path,
            detail,
            standard,
            title,
            summary,
            history,
            ready,
            time,
            thumbnail: None,
            texture: None,
        });
    }
    result.entries.sort_by_key(|x| std::cmp::Reverse(x.time));
    for e in result.entries.iter_mut().take(64) {
        e.thumbnail = thumbnail(&e.path.with_extension("png"));
    }
    result
}
impl Library {
    pub fn refresh(&mut self, dir: &Path) {
        if self.job.is_some() {
            return;
        }
        self.dir = dir.display().to_string();
        let d = dir.to_owned();
        self.job = Some(thread::spawn(move || index(&d)));
    }
    pub fn ui(&mut self, ui: &mut Ui, dir: &Path, can_open: bool) -> Option<Action> {
        if self.job.as_ref().is_some_and(|j| j.is_finished()) {
            self.index = self.job.take().unwrap().join().unwrap_or_else(|_| Index {
                error: "Could not index library".into(),
                ..Default::default()
            });
        }
        let mut action = None;
        ui.horizontal_wrapped(|ui| {
            ui.heading("Project library");
            ui.add(
                TextEdit::singleline(&mut self.filter)
                    .hint_text("Find a project")
                    .desired_width(200.),
            );
            if self.job.is_some() {
                ui.spinner();
                ui.ctx().request_repaint_after(Duration::from_millis(100));
            } else if ui.button("Refresh").clicked() {
                self.refresh(dir);
            }
        });
        ui.horizontal_wrapped(|ui|{
            ui.add(TextEdit::singleline(&mut self.dir).desired_width(ui.available_width().min(510.)));
            if ui.add_enabled(can_open&&self.job.is_none(),Button::new("Switch folder")).on_hover_text("Use an existing directory for new captures. Leaves all files in place and resets the active project.").clicked(){
                let d=PathBuf::from(self.dir.trim().trim_matches('"'));
                if d.is_absolute()&&d.is_dir(){self.error.clear();action=Some(Action::Folder(d));}
                else{self.error="Choose an existing absolute directory".into();}
            }
            if ui.button("Copy path").clicked(){ui.ctx().copy_text(dir.display().to_string());}
        });
        let data = &mut self.index;
        if !data.error.is_empty() {
            ui.colored_label(Color32::YELLOW, &data.error);
        }
        if !self.error.is_empty() {
            ui.colored_label(Color32::YELLOW, &self.error);
        }
        ui.horizontal_wrapped(|ui| {
            let gb = |n: u64| format!("{:.2} GB", n as f64 / 1e9);
            if let Some(free) = data.free {
                ui.colored_label(MINT, format!("{} free", gb(free)));
            }
            ui.label(format!(
                "Recordings {}     Outputs {}     Detail work files {}",
                gb(data.raw),
                gb(data.derived),
                gb(data.scratch)
            ));
        });
        ui.separator();
        if !can_open {
            ui.small(
                "Review saved meshes while processing. Return to Scan to manage the current job.",
            );
        }
        let query = self.filter.to_lowercase();
        ScrollArea::vertical().id_salt("library").show(ui, |ui| {
            let mut found = false;
            for e in &mut data.entries {
                if !e.title.to_lowercase().contains(&query) {
                    continue;
                }
                found = true;
                ui.push_id(&e.path, |ui| {
                    Frame::NONE
                        .fill(PANEL)
                        .inner_margin(12.)
                        .corner_radius(6.)
                        .show(ui, |ui| {
                            ui.set_width(ui.available_width());
                            ui.horizontal_top(|ui| {
                                if let Some(im) = e.thumbnail.take() {
                                    e.texture = Some(ui.ctx().load_texture(
                                        "Project",
                                        im,
                                        TextureOptions::LINEAR,
                                    ));
                                }
                                if let Some(t) = &e.texture {
                                    ui.image((t.id(), vec2(144., 104.)))
                                        .on_hover_text("Standard reconstruction");
                                } else {
                                    let (r, _) =
                                        ui.allocate_exact_size(vec2(144., 104.), Sense::hover());
                                    ui.painter()
                                        .rect_filled(r, 4., Color32::from_rgb(16, 23, 32));
                                    ui.painter().text(
                                        r.center(),
                                        Align2::CENTER_CENTER,
                                        "DL",
                                        FontId::proportional(23.),
                                        MUTED,
                                    );
                                }
                                ui.vertical(|ui| {
                                    ui.strong(&e.title);
                                    ui.colored_label(MUTED, &e.summary);
                                    ui.horizontal_wrapped(|ui| {
                                        for (file, title) in
                                            [(&e.detail, "Full detail"), (&e.standard, "Standard")]
                                        {
                                            if file.is_file() && ui.button(title).clicked() {
                                                action = Some(Action::Mesh(file.clone()));
                                            }
                                        }
                                        for (k, title) in ["Open project", "Rebuild", "Replay last"]
                                            .iter()
                                            .enumerate()
                                        {
                                            if ui
                                                .add_enabled(
                                                    can_open && e.ready,
                                                    Button::new(*title),
                                                )
                                                .clicked()
                                            {
                                                match Project::load(&e.path) {
                                                    Ok(p) => {
                                                        action = Some(match k {
                                                            0 => Action::Open(p),
                                                            1 => Action::Build(p),
                                                            _ => Action::Replay(
                                                                p.takes.last().unwrap().clone(),
                                                            ),
                                                        });
                                                    }
                                                    Err(err) => self.error = err.to_string(),
                                                }
                                            }
                                        }
                                    });
                                    ui.collapsing("Processing history", |ui| {
                                        ui.label(e.path.display().to_string());
                                        if e.history.is_empty() {
                                            ui.small("No processing log for this project.");
                                        } else {
                                            ui.label(&e.history);
                                        }
                                        if let Ok(p) = Project::load(&e.path) {
                                            for path in p.takes {
                                                ui.small(path.display().to_string());
                                            }
                                        }
                                    });
                                });
                            });
                        });
                });
            }
            if !found && self.job.is_none() {
                ui.label("No matching projects. Scan to create one, or open a PLY in Meshes.");
            }
        });
        action
    }
}
#[test]
fn storage_counts_shared_takes_once() {
    let dir = std::env::temp_dir().join(format!("dl-catalog-{}", std::process::id()));
    fs::create_dir(&dir).unwrap();
    let take = dir.join("shared.dlfr");
    fs::write(&take, b"abc").unwrap();
    let mut p = Project::default();
    p.add(&take).unwrap();
    for name in ["one", "two"] {
        p.save(&dir.join(name).with_extension("dlproj")).unwrap();
    }
    let data = index(&dir);
    assert_eq!(data.raw, 3);
    assert_eq!(data.entries.len(), 2);
    assert!(data.entries.iter().all(|e| e.ready));
    for f in ["one.dlproj", "two.dlproj", "shared.dlfr"] {
        fs::remove_file(dir.join(f)).unwrap();
    }
    fs::remove_dir(dir).unwrap();
}
