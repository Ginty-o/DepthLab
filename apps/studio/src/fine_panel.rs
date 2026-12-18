//! Offline only. Leave the tracked surface and recording untouched.
use super::viewport::Scene;
use depthlab_stereo::native::Region;
use eframe::egui::*;
use std::{
    path::{Path, PathBuf},
    sync::{
        Arc,
        atomic::{AtomicUsize, Ordering},
    },
    thread,
};
type Job = thread::JoinHandle<Result<Scene, String>>;
pub struct Panel {
    take: PathBuf,
    poses: PathBuf,
    region: Region,
    progress: Arc<AtomicUsize>,
    job: Option<Job>,
    scene: Option<Scene>,
    out: PathBuf,
    error: String,
    optimize: bool,
    model: bool,
    colors: Vec<u32>,
    color_id: u32,
    dual: bool,
    hq: bool,
    relief: bool,
    stride: usize,
    summary: String,
}
fn bounds([a, b]: [[f32; 3]; 2]) -> Region {
    let pad = [2., 2., 15.];
    Region {
        min: std::array::from_fn(|k| a[k].min(b[k]) - pad[k]),
        max: std::array::from_fn(|k| a[k].max(b[k]) + pad[k]),
        pitch: 0.25,
        budget_mib: 512,
        adaptive: false,
    }
}
impl Panel {
    pub fn busy(&self) -> bool {
        self.job.is_some()
    }
    pub fn new(take: PathBuf, poses: PathBuf, picks: [[f32; 3]; 2]) -> Self {
        let colors = std::fs::read_to_string(&poses)
            .map(|text| super::fine::texture_ids(&text))
            .unwrap_or_default();
        Self {
            colors,
            take,
            poses,
            region: bounds(picks),
            progress: Default::default(),
            job: None,
            scene: None,
            out: Default::default(),
            error: String::new(),
            optimize: false,
            model: false,
            color_id: 0,
            dual: false,
            hq: false,
            relief: false,
            stride: 1,
            summary: String::new(),
        }
    }
    pub fn ui(&mut self, ui: &mut Ui, root: &Path) -> bool {
        ui.heading("Fine crop   /   Offline stereo");
        if self.job.as_ref().is_some_and(|j| j.is_finished()) {
            match self.job.take().unwrap().join() {
                Ok(Ok(scene)) => {
                    self.summary.clear();
                    for ext in ["poses.graph.txt", "fine.txt"] {
                        if let Ok(text) = std::fs::read_to_string(self.out.with_extension(ext)) {
                            for line in text.lines().filter(|s| {
                                s.contains("geometric edges")
                                    || s.contains("near-surface voxels")
                                    || s.contains("color pins")
                                    || s.contains("sparse nodes")
                            }) {
                                self.summary.push_str(line);
                                self.summary.push('\n');
                            }
                        }
                    }
                    self.scene = Some(scene);
                }
                Ok(Err(e)) => self.error = e,
                Err(_) => self.error = "GPU worker stopped unexpectedly".into(),
            }
        }
        if self.job.is_some() {
            if ui.input(|i| i.viewport().close_requested()) {
                ui.ctx().send_viewport_cmd(ViewportCommand::CancelClose);
            }
            ui.spinner();
            if self.optimize && self.progress.load(Ordering::Relaxed) == 0 {
                ui.label("Checking trajectory and loop constraints…");
            }
            ui.label(format!(
                "Rebuilding from native stereo · {} views integrated",
                self.progress.load(Ordering::Relaxed)
            ));
            ui.ctx()
                .request_repaint_after(std::time::Duration::from_millis(160));
            return false;
        }
        if ui.button("Back to full mesh").clicked() {
            return true;
        }
        if let Some(s) = &mut self.scene {
            ui.small(format!("Saved {}", self.out.display()));
            if !self.summary.is_empty() {
                ui.small(self.summary.trim());
            }
            s.ui(ui, &self.out.with_extension("selection.ply"));
            return false;
        }
        ui.label("Bounds in first-view coordinates · adjust depth to include curved surfaces.");
        Grid::new("crop").show(ui, |ui| {
            ui.label("Axis");
            ui.label("Min");
            ui.label("Max");
            ui.end_row();
            for (k, axis) in ["X", "Y", "Z"].iter().enumerate() {
                ui.label(*axis);
                ui.add(DragValue::new(&mut self.region.min[k]).speed(0.1));
                ui.add(DragValue::new(&mut self.region.max[k]).speed(0.1));
                ui.end_row();
            }
        });
        ui.horizontal(|ui| {
            ui.label("Voxel pitch");
            for v in [0.05, 0.1, 0.15, 0.2, 0.25, 0.5, 1.] {
                ui.selectable_value(&mut self.region.pitch, v, format!("{v}"));
            }
        });
        if self.region.pitch < 0.1 {
            ui.colored_label(
                Color32::YELLOW,
                "Experimental 50 µm grid · IR detail may be coarser.",
            );
        }
        ui.checkbox(&mut self.hq, "Experimental HQ · multi-scale stereo");
        ui.checkbox(&mut self.optimize, "Optimize trajectory and check loops");
        if self.optimize && !self.poses.to_string_lossy().ends_with(".recovered.csv") {
            ui.checkbox(&mut self.model, "Refine against earlier surfaces")
                .on_hover_text(
                    "Experimental for markerless takes. Checks held-out depth before loop closure.",
                );
        }
        if self.hq {
            ui.checkbox(&mut self.dual, "Sparse dual contouring");
        }
        let dual = self.hq && self.dual;
        if dual {
            self.relief = false;
            ui.small("Blue indicates weak support. Open edges highlights boundaries and overused edges in orange.");
        } else {
            ui.checkbox(
                &mut self.relief,
                "Shallow relief · one surface per XY column",
            );
        }
        if self.hq {
            self.region.adaptive = true;
            ui.small("Includes subpixel fusion. Saves measured and smoothed copies.");
            ui.horizontal(|ui| {
                ui.label("Texture ID");
                ComboBox::from_id_salt("hq-color")
                    .selected_text(if self.color_id == 0 {
                        "Off".to_string()
                    } else {
                        self.color_id.to_string()
                    })
                    .show_ui(ui, |ui| {
                        ui.selectable_value(&mut self.color_id, 0, "Off");
                        for &id in &self.colors {
                            ui.selectable_value(&mut self.color_id, id, id.to_string());
                        }
                    });
            });
            ui.small("Optional. Choose a view that includes the crop to protect image edges.");
        }
        if self.relief {
            self.region.adaptive = true;
            ui.small("Use for a front-facing board. Hidden layers and undercuts are discarded.");
        } else if !self.hq {
            ui.checkbox(&mut self.region.adaptive, "Subpixel fusion · experimental");
        }
        ui.add(Slider::new(&mut self.stride, 1..=12).text("Use every Nth accepted view"));
        ui.small("Smaller voxels cost memory. Pitch does not guarantee accuracy.");
        ui.add(Slider::new(&mut self.region.budget_mib, 64..=1024).text("Volume limit (MiB)"));
        match self.region.dimensions(!dual) {
            Err(e) => {
                ui.colored_label(Color32::YELLOW, e.to_string());
            }
            Ok(dims) => {
                let mib = (dims.map(u64::from).iter().product::<u64>()
                    * self.region.bytes_per_voxel())
                .div_ceil(1048576);
                if dual {
                    ui.label(format!("{dims:?} · sparse node budget plus extraction"));
                } else {
                    ui.label(format!(
                        "{dims:?} · {mib} MiB plus stereo buffers and extraction"
                    ));
                }
                if ui.button("Rebuild and save PLY").clicked() {
                    let time = std::time::SystemTime::now()
                        .duration_since(std::time::UNIX_EPOCH)
                        .unwrap_or_default()
                        .as_millis();
                    self.out = self.take.with_file_name(format!("detail-{time}.ply"));
                    self.error.clear();
                    self.progress.store(0, Ordering::Relaxed);
                    let (take, poses, out, region, progress, root) = (
                        self.take.clone(),
                        self.poses.clone(),
                        self.out.clone(),
                        self.region,
                        self.progress.clone(),
                        root.to_owned(),
                    );

                    let optimize = self.optimize;
                    let model = self.model && !poses.to_string_lossy().ends_with(".recovered.csv");
                    let settings = super::fine::Settings {
                        dual: dual.then_some(true),
                        hq: self.hq,
                        stride: self.stride,
                        plane: None,
                        relief: self.relief,
                        photo: (self.hq && self.color_id > 0).then_some(self.color_id),
                    };
                    self.job = Some(thread::spawn(move || {
                        let poses = if optimize {
                            let dst = out.with_extension("poses.csv");
                            super::optimize::run(
                                &root,
                                &take,
                                &poses,
                                &dst,
                                poses.to_string_lossy().ends_with(".recovered.csv"),
                                model,
                            )
                            .map_err(|e| e.to_string())?;
                            dst
                        } else {
                            poses
                        };
                        super::fine::build(&root, &take, &poses, &out, region, settings, &progress)
                            .map_err(|e| e.to_string())
                    }));
                    ui.ctx().request_repaint();
                }
            }
        }
        if !self.error.is_empty() {
            ui.colored_label(Color32::YELLOW, &self.error);
        }
        false
    }
}
#[test]
fn either_pick_order() {
    let [a, b] = [[3., -5., 250.], [-9., 4., 250.]];
    let r = bounds([a, b]);
    assert_eq!(r.min, [-11., -7., 235.]);
    assert_eq!(r.max, bounds([b, a]).max);
    assert!(r.shape().is_ok());
}
