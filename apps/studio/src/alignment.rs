//! Register independently reconstructed surfaces. The output is a new assembly,
//! preserving both sets of triangles and the rigid transform for audit.
use super::{
    layers,
    mesh_gpu::Device,
    registration::{self, Fit},
    workbench::{Bench, Geometry},
};
use depthlab_stereo::tracking::Mesh;
use eframe::egui::*;
use std::{
    io::Write,
    path::{Path, PathBuf},
    sync::Arc,
    thread::{self, JoinHandle},
};

fn load(p: &Path) -> Result<Bench, String> {
    let mesh = super::fair::read_viewer(p).map_err(|e| e.to_string())?;
    Ok(Bench::new(&super::scan::render(mesh)))
}
fn combine(a: &Geometry, b: &Geometry, fit: &Fit) -> Result<Bench, String> {
    if !super::fair::fits(
        a.vertices.len() + b.vertices.len(),
        a.faces.len() + b.faces.len(),
    ) {
        return Err(
            "Too large for a single assembly. Trim a copy or choose a standard layer.".into(),
        );
    }
    let offset = a.vertices.len();
    let vertices = (0..offset)
        .map(|i| a.at(i as u32))
        .chain((0..b.vertices.len()).map(|i| fit.pose.map(b.at(i as u32))))
        .collect();
    let faces = a
        .faces
        .iter()
        .map(|f| f.map(|i| i as usize))
        .chain(b.faces.iter().map(|f| f.map(|i| i as usize + offset)))
        .collect();
    let mut view = Bench::new(&super::scan::render(Mesh { vertices, faces }));
    view.highlight_from(a.faces.len());
    Ok(view)
}
fn save(out: &Path, g: &Geometry, info: &str) -> depthlab_usb::Result<()> {
    let m = Mesh {
        vertices: (0..g.vertices.len()).map(|i| g.at(i as u32)).collect(),
        faces: g.faces.iter().map(|f| f.map(|i| i as usize)).collect(),
    };
    let report = out.with_extension("alignment.txt");
    let mut f = std::fs::File::create_new(report)?;
    f.write_all(info.as_bytes())?;
    f.sync_all()?;
    layers::write(&m, out)?;
    layers::thumbnail(m, out);
    Ok(())
}
struct Preview {
    view: Bench,
    partial: bool,
    summary: String,
    info: String,
}
enum Update {
    Loaded(Box<[Bench; 2]>),
    Preview(Box<Preview>),
    Saved(PathBuf),
}
pub struct Pair {
    files: [PathBuf; 2],
    views: Option<Box<[Bench; 2]>>,
    active: usize,
    result: Option<Box<Preview>>,
    refine: bool,
    job: Option<JoinHandle<Result<Update, String>>>,
    error: String,
}
impl Pair {
    pub fn new(files: [PathBuf; 2]) -> Self {
        let paths = files.clone();
        Self {
            files,
            views: None,
            active: 0,
            result: None,
            refine: true,
            error: String::new(),
            job: Some(thread::spawn(move || {
                Ok(Update::Loaded(Box::new([
                    load(&paths[0])?,
                    load(&paths[1])?,
                ])))
            })),
        }
    }
    pub fn busy(&self) -> bool {
        self.job.is_some()
    }
    pub fn ui(&mut self, ui: &mut Ui, dir: &Path) -> bool {
        if self.job.as_ref().is_some_and(|j| j.is_finished()) {
            match self
                .job
                .take()
                .unwrap()
                .join()
                .unwrap_or_else(|_| Err("Alignment worker stopped".into()))
            {
                Ok(Update::Loaded(v)) => self.views = Some(v),
                Ok(Update::Preview(p)) => self.result = Some(p),
                Ok(Update::Saved(p)) => {
                    self.error = format!("Saved {}", p.display());
                    return true;
                }
                Err(e) => self.error = e,
            }
        }
        if self.job.is_some() {
            ui.horizontal(|ui| {
                ui.spinner();
                ui.label("Processing surfaces");
            });
            ui.ctx()
                .request_repaint_after(std::time::Duration::from_millis(100));
            return false;
        }
        if ui.button("Back to project").clicked() {
            return true;
        }
        if !self.error.is_empty() {
            ui.colored_label(Color32::YELLOW, &self.error);
        }
        let Some(v) = self.views.as_mut() else {
            return false;
        };
        let Ok(device) = Device::get(ui.ctx()) else {
            ui.label("Alignment requires GPU review.");
            return false;
        };
        if let Some(p) = &mut self.result {
            ui.heading("Alignment preview");
            ui.label(&p.summary);
            if p.partial {
                ui.colored_label(Color32::YELLOW,"Limited overlap. Check for reversed features or accidental alignment on a flat region.");
            }
            ui.label("Blue is the reference. Orange is the new surface. Inspect the overlap before saving.");
            let mut again = false;
            ui.horizontal(|ui| {
                again = ui.button("Edit landmarks").clicked();
                if ui.button("Save aligned copy").clicked() {
                    let path = dir.join(format!("Assembly-{}.ply", layers::stamp()));
                    let data = p.view.geometry();
                    let info = p.info.clone();
                    self.error.clear();
                    self.job = Some(thread::spawn(move || {
                        save(&path, &data, &info).map_err(|e| e.to_string())?;
                        Ok(Update::Saved(path))
                    }));
                }
            });
            if again {
                self.result = None;
            } else {
                p.view.landmarks(ui, device, true);
            }
            return false;
        }
        ui.heading("Align surfaces");
        ui.label("Click at least three widely spaced features in the same order on each scan. Drag to orbit. Right drag to pan.");
        let counts = [v[0].marks().len(), v[1].marks().len()];
        ui.horizontal_wrapped(|ui| {
            for (i, role) in ["Reference", "New scan"].iter().enumerate() {
                ui.selectable_value(
                    &mut self.active,
                    i,
                    format!(
                        "{role}   /   {}   ({})",
                        layers::name(&self.files[i]),
                        counts[i]
                    ),
                );
            }
        });
        ui.horizontal_wrapped(|ui| {
            if ui.button("Undo pick").clicked() {
                v[self.active].marks().pop();
            }
            if ui.button("Clear this side").clicked() {
                v[self.active].marks().clear();
            }
            ui.checkbox(&mut self.refine, "Refine overlap");
            if ui
                .add_enabled(
                    counts[0] >= 3 && counts[0] == counts[1],
                    Button::new("Preview alignment"),
                )
                .clicked()
            {
                let [base, add] = v.as_mut();
                let marks: Vec<_> = add
                    .marks()
                    .iter()
                    .copied()
                    .zip(base.marks().iter().copied())
                    .collect();
                let (a, b) = (base.geometry(), add.geometry());
                let refine = self.refine;
                let names = self.files.each_ref().map(|p| layers::name(p));
                self.error.clear();
                self.job = Some(thread::spawn(move || preview(a, b, marks, refine, names)));
            }
        });
        v[self.active].landmarks(ui, device, false);
        false
    }
}
fn preview(
    a: Arc<Geometry>,
    b: Arc<Geometry>,
    marks: Vec<(super::geometry_tools::V, super::geometry_tools::V)>,
    refine: bool,
    names: [String; 2],
) -> Result<Update, String> {
    let f = registration::fit(&a, &b, &marks, refine)?;
    let summary = format!(
        "Landmark RMS {:.3} mm    /    {} of {} samples within 2 mm    /    Match RMS {:.3} mm    /    {} iterations",
        f.landmarks, f.matched, f.sample, f.residual, f.iterations
    );
    let info = format!(
        "Reference {}\nNew scan {}\n{}\nNew to reference in mm, R times p plus t\nR {}\nt {}\nLandmarks (new, reference) {:?}\n",
        names[0], names[1], summary, f.pose.r, f.pose.t, marks
    );
    Ok(Update::Preview(Box::new(Preview {
        view: combine(&a, &b, &f)?,
        partial: f.matched * 2 < f.sample,
        summary,
        info,
    })))
}

#[test]
#[ignore = "private millimeter mesh pair and matching points"]
fn paired_surfaces() {
    let dir = PathBuf::from(std::env::var_os("DL_PAIR_OUT").unwrap());
    let base = PathBuf::from(std::env::var_os("DL_REFERENCE").unwrap());
    let moving = PathBuf::from(std::env::var_os("DL_MOVING").unwrap());
    let pairs = std::fs::read_to_string(std::env::var_os("DL_LANDMARKS").unwrap()).unwrap();
    let points: Vec<_> = pairs
        .lines()
        .map(|l| {
            let v: Vec<f32> = l.split_whitespace().map(|x| x.parse().unwrap()).collect();
            assert_eq!(v.len(), 6);
            (
                super::geometry_tools::V::from_column_slice(&v[..3]),
                super::geometry_tools::V::from_column_slice(&v[3..]),
            )
        })
        .collect();
    let copy = layers::import(&moving, &dir, false).unwrap();
    let (a, b) = (
        load(&base).unwrap().geometry(),
        load(&copy).unwrap().geometry(),
    );
    let n = a.faces.len() + b.faces.len();
    let Update::Preview(p) = preview(
        a,
        b,
        points,
        true,
        [layers::name(&base), layers::name(&copy)],
    )
    .unwrap() else {
        panic!()
    };
    println!("{}", p.summary);
    let out = dir.join(format!("Assembly-{}.ply", layers::stamp()));
    save(&out, &p.view.geometry(), &p.info).unwrap();
    assert_eq!(super::fair::read_viewer(&out).unwrap().faces.len(), n);
}
