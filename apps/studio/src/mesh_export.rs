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
    folder: String,
}
impl Export {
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
                Ok(Ok(p)) => format!("Saved {}", p.display()),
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
        ui.menu_button("Export", |ui| {
            ui.set_width(256.);
            ui.strong("Save a new copy");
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
                    let (g, s, lines) = (g.clone(), states.clone(), lines.clone());
                    ACTIVE.fetch_add(1, Ordering::AcqRel);
                    let active = Active;
                    self.worker = Some(thread::spawn(move || {
                        let _active = active;
                        save(&base, ext, &g, &s, &lines)
                    }));
                    self.message.clear();
                    ui.close();
                    ui.ctx().request_repaint();
                }
            }
        });
        if !self.message.is_empty() {
            ui.label(RichText::new(&self.message).small());
            if ui.small_button("OK").clicked() {
                self.message.clear();
            }
        }
    }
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
