//! Home index. A named project contains independent scan recipes and processed layers.
//! Loose recipes from earlier versions still appear without migration.
use super::{catalog, layers, project::Project, retention};
use eframe::egui::*;
use std::{
    collections::HashSet,
    fs,
    path::{Path, PathBuf},
    thread::{self, JoinHandle},
    time::{Duration, SystemTime},
};
pub struct Item {
    pub path: PathBuf,
    pub display: String,
    pub status: &'static str,
    pub note: String,
    pub mesh: Option<PathBuf>,
    pub folder: bool,
    pub recipe: bool,
    pub markers: bool,
    pub raw: Vec<PathBuf>,
    pub bytes: u64,
    pub time: SystemTime,
    thumb: Option<PathBuf>,
    image: Option<ColorImage>,
    tex: Option<TextureHandle>,
}
pub fn label(p: &Path) -> String {
    p.file_name()
        .unwrap_or_default()
        .to_string_lossy()
        .into_owned()
}
fn modified(p: &Path) -> SystemTime {
    fs::metadata(p)
        .and_then(|m| m.modified())
        .unwrap_or(SystemTime::UNIX_EPOCH)
}
fn size(p: &Path) -> u64 {
    p.metadata().map_or(0, |m| m.len())
}
impl Item {
    fn new(path: PathBuf) -> Self {
        Self {
            display: label(&path),
            time: modified(&path),
            path,
            status: "Empty",
            note: String::new(),
            mesh: None,
            folder: false,
            recipe: false,
            markers: false,
            raw: vec![],
            bytes: 0,
            thumb: None,
            image: None,
            tex: None,
        }
    }
    pub fn thumbnail(&mut self, ui: &mut Ui) {
        if let Some(image) = self.image.take() {
            self.tex = Some(
                ui.ctx()
                    .load_texture("Project preview", image, TextureOptions::LINEAR),
            )
        }
        if let Some(tex) = &self.tex {
            ui.image((tex.id(), vec2(86., 62.)));
        } else {
            let (r, _) = ui.allocate_exact_size(vec2(86., 62.), Sense::hover());
            let p = ui.painter();
            p.rect_filled(r, 5., Color32::from_rgb(12, 20, 29));
            let c = r.center();
            for k in -1..=1 {
                let a = c + vec2(0., k as f32 * 8.);
                p.add(Shape::closed_line(
                    vec![
                        a + vec2(-17., 0.),
                        a - vec2(0., 8.),
                        a + vec2(17., 0.),
                        a + vec2(0., 8.),
                    ],
                    Stroke::new(1.25, super::MUTED),
                ));
            }
        }
    }
}
fn recipe(p: PathBuf) -> Item {
    let mut e = Item::new(p);
    let p = &e.path;
    e.recipe = true;
    e.display = layers::title(p);
    let detail = p.with_extension("detail").join("scene.ply");
    let std = p.with_extension("ply");
    let h = p.with_extension("history.txt");
    let log = fs::read_to_string(&h).unwrap_or_default();
    e.time = e
        .time
        .max(modified(&h))
        .max(modified(&std))
        .max(modified(&detail));
    e.thumb = Some(p.with_extension("png"));
    e.mesh = [detail.clone(), std.clone()]
        .into_iter()
        .find(|x| x.is_file());
    e.status = if log.starts_with("Cancelled") {
        "Cancelled"
    } else if log.starts_with("Check log") {
        "Check log"
    } else if detail.is_file() {
        super::detail::Info::load(&p.with_extension("detail")).label()
    } else if std.is_file() {
        "Standard"
    } else if log.starts_with("Paused") {
        "Paused"
    } else {
        "Recorded"
    };
    if let Ok(s) = Project::load(p) {
        e.markers = s.layout.is_some()
            || p.with_extension("poses.landmarks.csv")
                .metadata()
                .is_ok_and(|f| f.is_file() && f.len() > 10);
        e.note = format!(
            "IR   /   {}   /   {} take{}",
            if s.layout.is_some() {
                "Fixed markers"
            } else if s.auto {
                "Auto"
            } else if s.hybrid {
                "Marker assist"
            } else {
                "Markerless"
            },
            s.takes.len(),
            if s.takes.len() == 1 { "" } else { "s" }
        );
        if s.takes.len() > 1 && log.contains("could not lock to the map") {
            e.note = "Pass did not align. Use Actions to build the last pass separately.".into();
        }
        if s.takes.iter().any(|x| !x.is_file()) {
            e.recipe = false;
            e.status = if e.mesh.is_some()
                && s.takes
                    .iter()
                    .all(|x| x.is_file() || retention::marker(x).is_file())
            {
                "Mesh only"
            } else {
                "Missing raw"
            };
        }
        if e.status == "Check log"
            && std.is_file()
            && !detail.is_file()
            && let Some((_, why)) = log.split_once("Standard mesh retained. ")
        {
            let reason = why.split(" See ").next().unwrap_or(why).trim();
            // E154-E157 saved only a generic error in the history.
            let reason = if reason == "detail checks failed."
                && fs::read_to_string(p.with_extension("detail").join("build.log"))
                    .is_ok_and(|s| s.contains("ValueError: too little color support"))
            {
                "Too few color views matched for detail."
            } else {
                reason
            };
            e.note = format!("Standard mesh saved. {reason}");
        }
        e.raw = s.takes.into_iter().filter(|p| p.is_file()).collect();
        e.bytes = e.raw.iter().map(|p| size(p)).sum();
    } else {
        e.recipe = false;
        e.status = "Check recipe";
    }
    e
}
fn folder(path: PathBuf) -> Item {
    let mut e = Item::new(path);
    e.folder = true;
    let entries = scan(&e.path, false);
    let mut types = HashSet::new();
    for x in &entries {
        if x.note.starts_with("Laser") {
            types.insert("Laser");
        } else if x.status == "Edited" {
            types.insert("Edits");
        } else if x.status == "Aligned" {
            types.insert("Assembly");
        } else {
            types.insert("IR");
        }
    }
    let mut kinds = types.into_iter().collect::<Vec<_>>();
    kinds.sort();
    e.note = if entries.is_empty() {
        "Add a scan or import a mesh".into()
    } else {
        format!(
            "{}   /   {} layer{}",
            kinds.join(" + "),
            entries.len(),
            if entries.len() == 1 { "" } else { "s" }
        )
    };
    e.raw = entries
        .iter()
        .flat_map(|v| v.raw.iter().cloned())
        .collect::<HashSet<_>>()
        .into_iter()
        .collect();
    e.bytes = e.raw.iter().map(|p| size(p)).sum();
    if let Some(latest) = entries.first() {
        e.status = if entries
            .iter()
            .any(|v| matches!(v.status, "Missing raw" | "Check log" | "Check recipe"))
        {
            "Needs attention"
        } else if entries.iter().any(|v| v.mesh.is_some()) {
            "Mesh ready"
        } else {
            latest.status
        };
        e.time = e.time.max(latest.time);
    }
    e.mesh = entries.iter().find_map(|x| x.mesh.clone());
    e.thumb = entries
        .iter()
        .filter_map(|v| v.thumb.as_ref())
        .find(|x| x.is_file())
        .cloned();
    e
}
fn scan(dir: &Path, root: bool) -> Vec<Item> {
    let mut entries = vec![];
    for entry in fs::read_dir(dir).into_iter().flatten().flatten() {
        let Ok(kind) = entry.file_type() else {
            continue;
        };
        let p = entry.path();
        if kind.is_dir() && root && p.join(".dlspace").is_file() {
            entries.push(folder(p));
            continue;
        }
        if !kind.is_file() {
            continue;
        }
        if !root
            && matches!(
                p.extension().and_then(|s| s.to_str()),
                Some("dlproj" | "ply")
            )
            && super::trash::deleted(&p)
        {
            continue;
        }
        if p.extension().is_some_and(|s| s == "dlproj") {
            entries.push(recipe(p))
        } else if !root
            && p.extension().is_some_and(|s| s == "ply")
            && !p.with_extension("dlproj").exists()
            && layers::surface(&p)
        {
            let mut item = Item::new(p);
            item.display = layers::name(&item.path);
            item.status = if item.display.starts_with("Edit-") {
                "Edited"
            } else if item.display.starts_with("Assembly-") {
                "Aligned"
            } else {
                "Mesh only"
            };
            item.note = if item.display.starts_with("Laser-") {
                "Laser line   /   Imported"
            } else if item.display.starts_with("IR-") {
                "IR   /   Imported"
            } else if item.status == "Edited" {
                "Saved copy"
            } else if item.status == "Aligned" {
                "Registered surfaces"
            } else {
                "Saved surface"
            }
            .into();
            item.display = layers::title(&item.path);
            item.mesh = Some(item.path.clone());
            item.thumb = Some(item.path.with_extension("png"));
            entries.push(item)
        }
    }
    entries.sort_by_key(|x| std::cmp::Reverse(x.time));
    entries
}
#[derive(Default)]
pub struct Shelf {
    pub entries: Vec<Item>,
    pub free: Option<u64>,
    pub error: String,
    task: Option<JoinHandle<Self>>,
    again: Option<(PathBuf, bool)>,
}
impl Shelf {
    #[cfg(test)]
    pub fn wait_for_index(&mut self) {
        *self = self.task.take().unwrap().join().unwrap();
    }
    pub fn refresh(&mut self, dir: &Path, root: bool) {
        let dir = dir.to_owned();
        if self.task.is_some() {
            self.again = Some((dir, root));
            return;
        }
        self.task = Some(thread::spawn(move || {
            let mut entries = scan(&dir, root);
            for x in entries.iter_mut().take(64) {
                x.image = x.thumb.as_deref().and_then(catalog::thumbnail)
            }
            Self {
                entries,
                free: depthlab_usb::session::free_space(&dir).ok(),
                error: fs::read_dir(&dir)
                    .err()
                    .map(|e| e.to_string())
                    .unwrap_or_default(),
                ..Default::default()
            }
        }));
    }
    pub fn poll(&mut self, ui: &mut Ui) -> bool {
        if self.task.as_ref().is_some_and(|j| j.is_finished()) {
            let next = self.again.take();
            *self = self.task.take().unwrap().join().unwrap_or_else(|_| Self {
                error: "Project index unavailable".into(),
                ..Default::default()
            });
            if let Some((dir, root)) = next {
                self.entries.clear();
                self.refresh(&dir, root)
            }
        }
        if self.task.is_some() {
            ui.ctx().request_repaint_after(Duration::from_millis(80));
            true
        } else {
            false
        }
    }
}
#[test]
fn mixed_project_lists_layers_and_retired_state() {
    let root = std::env::temp_dir().join(format!("dl-shelf-{}", layers::stamp()));
    fs::create_dir(&root).unwrap();
    let d = layers::new_folder(&root, "Sample").unwrap();
    let raw = d.join("preview-1.dlfr");
    let mut p = Project::default();
    p.add(&raw).unwrap();
    let recipe = raw.with_extension("dlproj");
    p.save(&recipe).unwrap();
    let ir = raw.with_extension("ply");
    let laser = d.join("Laser-1.ply");
    for x in [&ir, &laser, &raw] {
        fs::write(x, "test").unwrap()
    }
    let e = scan(&root, true);
    assert_eq!(e.len(), 1);
    assert!(e[0].note.contains("IR + Laser"));
    assert_eq!(e[0].bytes, 4);
    let detail = recipe.with_extension("detail");
    fs::create_dir(&detail).unwrap();
    let history = recipe.with_extension("history.txt");
    fs::write(
        &history,
        "Check log / Standard mesh retained. detail checks failed. See path",
    )
    .unwrap();
    fs::write(
        detail.join("build.log"),
        "ValueError: too little color support",
    )
    .unwrap();
    let find = || {
        scan(&d, false)
            .into_iter()
            .find(|item| item.path == recipe)
            .unwrap()
    };
    assert!(find().note.contains("Too few color views"));
    fs::write(&history, "Complete / offline").unwrap();
    fs::write(detail.join("scene.ply"), "test").unwrap();
    fs::write(detail.join("partial.txt"), "Limited coverage").unwrap();
    fs::write(detail.join("pitch.txt"), "0.480").unwrap();
    assert_eq!(find().status, "Partial detail");
    assert_eq!(super::detail::Info::load(&detail).pitch, Some(0.48));
    for name in ["build.log", "scene.ply", "partial.txt", "pitch.txt"] {
        fs::remove_file(detail.join(name)).unwrap();
    }
    fs::remove_file(history).unwrap();
    fs::remove_dir(detail).unwrap();
    fs::remove_file(&raw).unwrap();
    fs::write(retention::marker(&raw), "test").unwrap();
    assert!(
        scan(&d, false)
            .iter()
            .any(|x| x.path == recipe && !x.recipe && x.status == "Mesh only")
    );
    for x in [
        ir,
        laser,
        recipe,
        retention::marker(&raw),
        d.join(".dlspace"),
    ] {
        fs::remove_file(x).unwrap()
    }
    fs::remove_dir(d).unwrap();
    fs::remove_dir(root).unwrap()
}
