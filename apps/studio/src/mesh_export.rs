//! Explicit new-file exports. Compact indices without resampling or filling holes.
use super::{
    geometry_tools::{REMOVED, V},
    workbench::Geometry,
};
use eframe::egui::*;
use std::{
    fs::File,
    io::{self, BufWriter, Write},
    path::{Path, PathBuf},
    sync::Arc,
    thread,
};

use std::sync::atomic::{AtomicUsize, Ordering};
static ACTIVE: AtomicUsize = AtomicUsize::new(0);
pub fn busy() -> bool {
    ACTIVE.load(Ordering::Acquire) > 0
}
struct Active;
impl Drop for Active {
    fn drop(&mut self) {
        ACTIVE.fetch_sub(1, Ordering::AcqRel);
    }
}

#[derive(Default)]
pub struct Export {
    worker: Option<thread::JoinHandle<io::Result<PathBuf>>>,
    message: String,
    pending: Option<(Arc<Vec<u8>>, bool)>,
    exported: Option<Arc<Vec<u8>>>,
    in_project: Option<Arc<Vec<u8>>>,
    trimmed: bool,
    project_matches: bool,
    export_matches: bool,
    folder: String,
}
impl Export {
    // Check masks only after edits and saves. Highlighting changes selection
    // bits without changing the triangles written by either save destination.
    pub fn changed(&mut self, states: &Arc<Vec<u8>>) {
        self.trimmed = states.contains(&REMOVED);
        let matches = |old: &Arc<Vec<u8>>| {
            Arc::ptr_eq(old, states)
                || (old.len() == states.len()
                    && old
                        .iter()
                        .zip(states.iter())
                        .all(|(&a, &b)| (a == REMOVED) == (b == REMOVED)))
        };
        self.project_matches = self.in_project.as_ref().is_some_and(matches);
        self.export_matches = self.exported.as_ref().is_some_and(matches);
    }
    pub fn unsaved_trim(&self) -> bool {
        self.trimmed && !self.project_matches && !self.export_matches
    }
    fn can_save_layer(&self) -> bool {
        self.trimmed && !self.project_matches
    }
    fn start(
        &mut self,
        base: PathBuf,
        ext: &'static str,
        g: &Arc<Geometry>,
        states: &Arc<Vec<u8>>,
        lines: &Arc<Vec<[V; 2]>>,
    ) {
        let (g, s, lines) = (g.clone(), states.clone(), lines.clone());
        self.pending = (ext != "csv").then(|| (states.clone(), ext == "project"));
        ACTIVE.fetch_add(1, Ordering::AcqRel);
        let active = Active;
        self.worker = Some(thread::spawn(move || {
            let _active = active;
            if ext == "project" {
                save_layer(&base, &g, &s)
            } else {
                save(&base, ext, &g, &s, &lines)
            }
        }));
        self.message.clear();
    }

    pub fn ui(
        &mut self,
        ui: &mut Ui,
        path: &Path,
        g: &Arc<Geometry>,
        states: &Arc<Vec<u8>>,
        lines: &Arc<Vec<[V; 2]>>,
        section: bool,
    ) {
        if self.worker.as_ref().is_some_and(|j| j.is_finished()) {
            self.message = match self.worker.take().unwrap().join() {
                Ok(Ok(p)) => {
                    if let Some((done, project)) = self.pending.take() {
                        if project {
                            self.in_project = Some(done);
                        } else {
                            self.exported = Some(done);
                        }
                        self.changed(states);
                    }
                    format!("Saved {}", p.display())
                }
                Ok(Err(e)) => format!("Export failed: {e}"),
                Err(_) => "Export failed".into(),
            };
        }
        if self.worker.is_some() {
            ui.spinner();
            ui.label("Exporting copy");
            ui.ctx()
                .request_repaint_after(std::time::Duration::from_millis(200));
            return;
        }
        if project_folder(path).is_some()
            && ui
                .add_enabled(self.can_save_layer(), Button::new("Save to project"))
                .on_hover_text(
                    "Use Trim to remove faces, then save a new mesh here. The original stays unchanged.",
                )
                .clicked()
        {
            self.start(path.to_owned(), "project", g, states, lines);
            ui.ctx().request_repaint();
            return;
        }
        ui.menu_button("Export", |ui| {
            ui.set_width(256.);
            ui.strong("Save a new copy");
            if ui.button("Copy source path").clicked() {
                ui.ctx().copy_text(path.display().to_string());
                ui.close();
            }
            ui.small(
                "All retained faces in mm. Selection and section clipping affect the display only.",
            );
            let field =
                TextEdit::singleline(&mut self.folder).hint_text("Folder (default: beside source)");
            ui.add(field);
            for (ext, title) in [
                ("ply", "DepthLab PLY"),
                ("obj", "Wavefront OBJ"),
                ("stl", "Binary STL"),
                ("csv", "Section segments CSV"),
            ] {
                let enabled = ext != "csv" || (section && !lines.is_empty());
                if ui.add_enabled(enabled, Button::new(title)).clicked() {
                    let base = if self.folder.trim().is_empty() {
                        path.to_owned()
                    } else {
                        let dir = PathBuf::from(self.folder.trim().trim_matches('"'));
                        if !dir.is_absolute() || !dir.is_dir() {
                            self.message = "Choose an existing absolute folder".into();
                            ui.close();
                            return;
                        }
                        dir.join(path.file_name().unwrap_or_default())
                    };
                    self.start(base, ext, g, states, lines);
                    ui.close();
                    ui.ctx().request_repaint();
                }
            }
        });
        if !self.message.is_empty() {
            ui.add(Label::new(RichText::new(&self.message).small()).truncate())
                .on_hover_text(&self.message);
            if ui.small_button("OK").clicked() {
                self.message.clear();
            }
        }
    }
}
fn project_folder(path: &Path) -> Option<&Path> {
    let dir = path.parent()?;
    let folder =
        if path.file_name()? == "scene.ply" && dir.extension().is_some_and(|e| e == "detail") {
            dir.parent()?
        } else {
            dir
        };
    folder.join(".dlspace").is_file().then_some(folder)
}
fn save_layer(path: &Path, g: &Geometry, states: &[u8]) -> io::Result<PathBuf> {
    let folder = project_folder(path)
        .ok_or_else(|| io::Error::other("Return to the project and reopen the source mesh."))?;
    let stamp = super::layers::stamp();
    let dest = folder.join(format!("Edit-{stamp}.ply"));
    let temp = dest.with_extension("ply.partial");
    let file = File::create_new(&temp)?;
    let result = (|| {
        let mut w = BufWriter::new(file);
        write(&mut w, "ply", g, states, &[])?;
        w.flush()?;
        w.get_ref().sync_all()?;
        drop(w);
        std::fs::hard_link(&temp, &dest)?;
        Ok::<_, io::Error>(())
    })();
    let _ = std::fs::remove_file(temp);
    result?;
    let version = if path.file_name().is_some_and(|s| s == "scene.ply") {
        "detail"
    } else {
        "mesh"
    };
    super::layers::save_title(
        &dest,
        &format!(
            "{} / {} copy {}",
            super::layers::title(path),
            version,
            stamp % 10000
        ),
    );
    if let Ok(mesh) = super::fair::read_viewer(&dest) {
        super::layers::thumbnail(mesh, &dest);
    }
    Ok(dest)
}
fn save(
    base: &Path,
    ext: &str,
    g: &Geometry,
    states: &[u8],
    lines: &[[V; 2]],
) -> io::Result<PathBuf> {
    for n in 1..10000 {
        let p = base.with_file_name(format!(
            "{}-export-{n:03}.{ext}",
            base.file_stem().unwrap_or_default().to_string_lossy()
        ));
        let f = match File::create_new(&p) {
            Err(e) if e.kind() == io::ErrorKind::AlreadyExists => continue,
            x => x?,
        };
        let mut w = BufWriter::new(f);
        let result = write(&mut w, ext, g, states, lines).and_then(|_| w.flush());
        drop(w);
        if let Err(e) = result {
            let _ = std::fs::remove_file(&p);
            return Err(e);
        }
        return Ok(p);
    }
    Err(io::Error::other("Choose another directory"))
}
fn write(
    w: &mut impl Write,
    ext: &str,
    g: &Geometry,
    states: &[u8],
    lines: &[[V; 2]],
) -> io::Result<()> {
    if ext == "csv" {
        writeln!(w, "x1_mm,y1_mm,z1_mm,x2_mm,y2_mm,z2_mm")?;
        for [a, b] in lines {
            writeln!(w, "{},{},{},{},{},{}", a.x, a.y, a.z, b.x, b.y, b.z)?;
        }
        return Ok(());
    }
    let faces = || {
        g.faces
            .iter()
            .zip(states)
            .filter_map(|(f, &s)| (s != REMOVED).then_some(*f))
    };
    let nf = faces().count();
    if ext == "stl" {
        w.write_all(&[0; 80])?;
        w.write_all(&(nf as u32).to_le_bytes())?;
        for f in faces() {
            let [a, b, c] = f.map(|i| g.at(i));
            let n = (b - a)
                .cross(&(c - a))
                .try_normalize(1e-8)
                .unwrap_or_default();
            for v in [n, a, b, c] {
                for x in v.iter() {
                    w.write_all(&x.to_le_bytes())?;
                }
            }
            w.write_all(&[0; 2])?;
        }
        return Ok(());
    }
    let mut ids = vec![0u32; g.vertices.len()];
    for f in faces() {
        for k in f {
            ids[k as usize] = 1;
        }
    }
    let nv = ids.iter().filter(|&&x| x != 0).count();
    let obj = ext == "obj";
    if obj {
        writeln!(w, "# DepthLab mm")?;
    } else {
        writeln!(
            w,
            "ply\nformat ascii 1.0\ncomment DepthLab native left camera units\nelement vertex {nv}\nproperty float x\nproperty float y\nproperty float z\nelement face {nf}\nproperty list uchar int vertex_indices\nend_header"
        )?;
    }
    let mut next = u32::from(obj);
    for (v, id) in g.vertices.iter().zip(&mut ids) {
        if *id == 0 {
            continue;
        }
        *id = next;
        next += 1;
        writeln!(
            w,
            "{}{} {} {}",
            if obj { "v " } else { "" },
            v[0],
            v[1],
            v[2]
        )?;
    }
    for f in faces() {
        let [a, b, c] = f.map(|i| ids[i as usize]);
        writeln!(w, "{} {a} {b} {c}", if obj { "f" } else { "3" })?;
    }
    Ok(())
}
#[test]
fn compact_exports_never_overwrite() {
    let g = Geometry::fixture();
    let base = std::env::temp_dir().join(format!("review-{}.ply", std::process::id()));
    let mut paths = Vec::new();
    for ext in ["ply", "ply", "obj", "stl", "csv"] {
        let p = save(&base, ext, &g, &[REMOVED, 1], &[[V::zeros(), V::x()]]).unwrap();
        assert!(!paths.contains(&p));
        match ext {
            "ply" => {
                let m = super::fair::read_viewer(&p).unwrap();
                assert_eq!(m.faces, [[0, 1, 2]]);
                assert_eq!(m.vertices.len(), 3);
            }
            "stl" => assert_eq!(p.metadata().unwrap().len(), 134),
            "obj" => assert!(std::fs::read_to_string(&p).unwrap().contains("f 1 2 3")),
            _ => assert_eq!(std::fs::read_to_string(&p).unwrap().lines().count(), 2),
        }
        paths.push(p);
    }
    for p in paths {
        std::fs::remove_file(p).unwrap();
    }
}

#[test]
fn trimmed_detail_appears_only_in_its_project() {
    let dir = std::env::temp_dir().join(format!(
        "dl-edit-{}-{}",
        std::process::id(),
        super::layers::stamp()
    ));
    std::fs::create_dir(&dir).unwrap();
    let d = super::layers::new_folder(&dir, "Fixture").unwrap();
    let detail = d.join("test.detail");
    std::fs::create_dir(&detail).unwrap();
    let source = detail.join("scene.ply");
    let dest = save_layer(&source, &Geometry::fixture(), &[REMOVED, 1]).unwrap();
    assert_eq!(dest.parent(), Some(d.as_path()));
    assert_eq!(super::fair::read_viewer(&dest).unwrap().faces.len(), 1);
    assert!(project_folder(&dir.join("loose.ply")).is_none());
    assert!(super::layers::title(&dest).starts_with("test / detail copy"));
    for file in [
        dest.with_extension("title.txt"),
        dest.with_extension("png"),
        dest,
        d.join(".dlspace"),
    ] {
        std::fs::remove_file(file).unwrap();
    }
    for folder in [detail, d, dir] {
        std::fs::remove_dir(folder).unwrap();
    }
}

#[test]
fn selection_does_not_dirty_saved_faces_and_exports_do_not_block_project_saves() {
    let mut out = Export::default();
    out.changed(&Arc::new(vec![1, 0, 0]));
    assert!(!out.can_save_layer());
    let cut = Arc::new(vec![REMOVED, 0, 0]);
    out.changed(&cut);
    assert!(out.unsaved_trim());
    out.exported = Some(cut.clone());
    let reselected = Arc::new(vec![REMOVED, 1, 0]);
    out.changed(&reselected);
    assert!(!out.unsaved_trim() && out.can_save_layer());
    out.in_project = Some(cut);
    out.changed(&reselected);
    assert!(!out.unsaved_trim() && !out.can_save_layer());
    out.changed(&Arc::new(vec![0, REMOVED, 1]));
    assert!(out.unsaved_trim() && out.can_save_layer());
}
