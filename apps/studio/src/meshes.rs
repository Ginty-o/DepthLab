//! Open a saved reconstruction independently of the capture pipeline.
use super::viewport::Scene;
use eframe::egui::*;
use std::{
    path::{Path, PathBuf},
    thread,
    time::Duration,
};

#[derive(Default)]
pub struct Viewer {
    pub visible: bool,
    entry: String,
    loaded: Option<(PathBuf, Scene)>,
    paired: Option<(PathBuf, Scene)>,
    counterpart: Option<PathBuf>,
    error: String,
    job: Option<thread::JoinHandle<Result<(PathBuf, Scene), String>>>,
    files: Vec<PathBuf>,
}
fn companion(path: &Path) -> Option<PathBuf> {
    if path.file_name()? == "scene.ply" && path.parent()?.extension().is_some_and(|x| x == "detail")
    {
        Some(path.parent()?.with_extension("ply"))
    } else {
        Some(path.with_extension("detail").join("scene.ply"))
    }
}

fn catalog(dir: &Path) -> Vec<PathBuf> {
    let mut files = Vec::new();
    for item in std::fs::read_dir(dir).into_iter().flatten().flatten() {
        let p = item.path();
        if p.extension().is_some_and(|x| x == "detail") && p.join("scene.ply").is_file() {
            files.push(p.join("scene.ply"));
        } else if p.extension().is_some_and(|x| x == "ply") && p.is_file() {
            files.push(p);
        }
    }
    files.sort_unstable_by(|a, b| b.cmp(a));
    files
}
impl Viewer {
    pub fn open(&mut self, p: PathBuf) {
        if self.job.is_some() {
            return;
        }
        self.visible = true;
        self.error.clear();
        self.entry = p.display().to_string();
        if self.paired.as_ref().is_some_and(|(file, _)| *file == p) {
            let (p, scene) = self.paired.take().unwrap();
            self.install(p, scene);
            return;
        }
        self.job = Some(thread::spawn(move || {
            if !p.is_file() || !p.extension().is_some_and(|x| x.eq_ignore_ascii_case("ply")) {
                return Err("Select an existing DepthLab PLY mesh.".into());
            }
            let mesh = super::fair::read_viewer(&p).map_err(|e| e.to_string())?;
            Ok((p, super::scan::render(mesh)))
        }));
    }
    fn install(&mut self, p: PathBuf, mut scene: Scene) {
        self.counterpart = companion(&p).filter(|q| q.is_file());
        self.paired = self
            .loaded
            .take()
            .filter(|(old, _)| Some(old) == self.counterpart.as_ref());
        if let Some((_, prev)) = &self.paired {
            prev.copy_view(&mut scene);
        }
        self.loaded = Some((p, scene));
    }
    pub fn refresh(&mut self, dir: &Path) {
        self.files = catalog(dir);
    }
    pub fn side(&mut self, ui: &mut Ui, dir: &Path) {
        ui.label(RichText::new("SAVED MESHES").strong().color(super::MINT));
        ui.small("Drop a DepthLab mesh here or paste its PLY path.");
        let input = ui.add(
            TextEdit::singleline(&mut self.entry)
                .desired_width(200.)
                .hint_text("Path to .ply"),
        );
        let enter = input.lost_focus() && ui.input(|i| i.key_pressed(Key::Enter));
        ui.horizontal(|ui| {
            if ui
                .add_enabled(
                    self.job.is_none() && !self.entry.is_empty(),
                    Button::new("Open mesh"),
                )
                .clicked()
                || enter
            {
                self.open(self.entry.trim().trim_matches('"').into());
            }
            if ui.button("Refresh").clicked() {
                self.refresh(dir);
            }
        });
        ui.separator();
        let mut next = None;
        for p in &self.files {
            let mut label = p.file_name().unwrap().to_string_lossy().to_string();
            if label == "scene.ply" {
                label = format!(
                    "Full / {}",
                    p.parent()
                        .unwrap()
                        .file_stem()
                        .unwrap_or_default()
                        .to_string_lossy()
                );
            }
            if ui
                .selectable_label(self.loaded.as_ref().is_some_and(|(a, _)| a == p), label)
                .on_hover_text(p.display().to_string())
                .clicked()
            {
                next = Some(p.clone());
            }
        }
        if let Some(p) = next {
            self.open(p);
        }
    }
    pub fn ui(&mut self, ui: &mut Ui) {
        if self.job.as_ref().is_some_and(|j| j.is_finished()) {
            match self.job.take().unwrap().join() {
                Ok(Ok((p, scene))) => self.install(p, scene),
                Ok(Err(e)) => self.error = e,
                Err(_) => self.error = "Mesh reader stopped".into(),
            }
        }
        if self.job.is_some() {
            ui.horizontal(|ui| {
                ui.spinner();
                ui.strong("Reading triangles and preparing surface normals");
            });
            ui.ctx().request_repaint_after(Duration::from_millis(50));
        }
        if !self.error.is_empty() {
            ui.colored_label(Color32::YELLOW, &self.error);
        }
        if let Some(next) = self.counterpart.clone() {
            let detail = next.file_name().is_some_and(|f| f == "scene.ply");
            let old = !detail;
            let mut show = old;
            ui.add_enabled_ui(self.job.is_none(), |ui| {
                ui.horizontal(|ui| {
                    ui.selectable_value(&mut show, false, "Standard");
                    ui.selectable_value(&mut show, true, "Full detail");
                    ui.small("Same viewpoint");
                })
            });
            if old != show {
                self.open(next);
            }
        }
        if let Some((path, scene)) = &mut self.loaded {
            ui.horizontal_wrapped(|ui| {
                ui.heading(path.file_name().unwrap().to_string_lossy())
                    .on_hover_text(path.display().to_string());
                if ui.small_button("Copy path").clicked() {
                    ui.ctx().copy_text(path.display().to_string());
                }
            });
            scene.inspect(ui, path);
        } else if self.job.is_none() {
            ui.add_space(70.);
            ui.vertical_centered(|ui| {
                ui.heading("Inspect a reconstruction");
                ui.label("Open a standard, full-detail or local DepthLab triangle mesh.");
                ui.small("The original recording is optional.");
            });
        }
    }
}
#[test]
fn saved_local_mesh_keeps_triangles_and_rejects_bad_indices() {
    let path = std::env::temp_dir().join(format!("depthlab-view-{}.ply", std::process::id()));
    let header = "ply\nformat ascii 1.0\ncomment DepthLab D38 local mm\nelement vertex 3\nproperty float x\nproperty float y\nproperty float z\nelement face 1\nproperty list uchar int vertex_indices\nend_header\n0 0 0\n1 0 0\n0 1 0\n";
    std::fs::write(&path, format!("{header}3 0 1 2\n")).unwrap();
    let mesh = super::fair::read_viewer(&path).unwrap();
    assert_eq!(mesh.faces, vec![[0, 1, 2]]);
    assert!(super::fair::read(&path).is_err());
    std::fs::write(&path, format!("{header}3 0 1 3\n")).unwrap();
    assert!(super::fair::read_viewer(&path).is_err());
    std::fs::remove_file(path).unwrap();
}

#[test]
fn comparison_uses_only_matching_stems() {
    let standard = Path::new("take-12.ply");
    let full = Path::new("take-12.detail").join("scene.ply");
    assert_eq!(companion(standard), Some(full.clone()));
    assert_eq!(companion(&full).as_deref(), Some(standard));
    assert_ne!(companion(Path::new("different.ply")), Some(full));
}
