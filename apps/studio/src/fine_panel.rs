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
}
fn bounds([a, b]: [[f32; 3]; 2]) -> Region {
    let pad = [2., 2., 15.];
    Region {
        min: std::array::from_fn(|k| a[k].min(b[k]) - pad[k]),
        max: std::array::from_fn(|k| a[k].max(b[k]) + pad[k]),
        pitch: 0.25,
        budget_mib: 512,
    }
}
impl Panel {
    pub fn new(take: PathBuf, poses: PathBuf, picks: [[f32; 3]; 2]) -> Self {
        Self {
            take,
            poses,
            region: bounds(picks),
            progress: Default::default(),
            job: None,
            scene: None,
            out: Default::default(),
            error: String::new(),
        }
    }
    pub fn ui(&mut self, ui: &mut Ui, root: &Path) -> bool {
        ui.heading("Fine crop   /   Offline stereo");
        if self.job.as_ref().is_some_and(|j| j.is_finished()) {
            match self.job.take().unwrap().join() {
                Ok(Ok(scene)) => self.scene = Some(scene),
                Ok(Err(e)) => self.error = e,
                Err(_) => self.error = "GPU worker stopped unexpectedly".into(),
            }
        }
        if self.job.is_some() {
            if ui.input(|i| i.viewport().close_requested()) {
                ui.ctx().send_viewport_cmd(ViewportCommand::CancelClose);
            }
            ui.spinner();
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
            for v in [0.05, 0.1, 0.2, 0.25, 0.5, 1.] {
                ui.selectable_value(&mut self.region.pitch, v, format!("{v}"));
            }
        });
        if self.region.pitch < 0.1 {
            ui.colored_label(
                Color32::YELLOW,
                "Experimental 50 µm grid · IR detail may be coarser.",
            );
        }
        ui.small("Smaller voxels cost memory. Pitch does not guarantee accuracy.");
        ui.add(Slider::new(&mut self.region.budget_mib, 64..=1024).text("Volume limit (MiB)"));
        match self.region.shape() {
            Err(e) => {
                ui.colored_label(Color32::YELLOW, e.to_string());
            }
            Ok(dims) => {
                let mib = (dims.map(u64::from).iter().product::<u64>() * 8).div_ceil(1048576);
                ui.label(format!(
                    "{dims:?} · {mib} MiB plus stereo buffers and extraction"
                ));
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
                    self.job = Some(thread::spawn(move || {
                        super::fine::build(&root, &take, &poses, &out, region, 1, &progress)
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
