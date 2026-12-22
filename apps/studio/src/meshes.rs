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
    loaded: Option<(PathBuf, Scene)>,
    paired: Option<(PathBuf, Scene)>,
    counterpart: Option<PathBuf>,
    error: String,
    title: String,
    info: super::detail::Info,
    job: Option<thread::JoinHandle<Result<(PathBuf, Scene), String>>>,
}
fn companion(path: &Path) -> Option<PathBuf> {
    if path.file_name()? == "scene.ply" && path.parent()?.extension().is_some_and(|x| x == "detail")
    {
        Some(path.parent()?.with_extension("ply"))
    } else {
        Some(path.with_extension("detail").join("scene.ply"))
    }
}

impl Viewer {
    pub fn open(&mut self, p: PathBuf) {
        if self.job.is_some() {
            return;
        }
        self.visible = true;
        self.error.clear();

        if self.paired.as_ref().is_some_and(|(file, _)| *file == p) {
            let (p, scene) = self.paired.take().unwrap();
            self.install(p, scene);
            return;
        }
        self.job = Some(thread::spawn(move || {
            if !p.is_file() || !p.extension().is_some_and(|x| x.eq_ignore_ascii_case("ply")) {
                return Err("Select an existing DepthLab PLY mesh or point cloud.".into());
            }
            if let Some(scene) = cloud(&p).map_err(|e| e.to_string())? {
                return Ok((p, scene));
            }
            let mesh = super::fair::read_viewer(&p).map_err(|e| e.to_string())?;
            let mut scene = super::scan::render(mesh);
            super::support::apply(&p, &mut scene);
            Ok((p, scene))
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
        let dir = if p.file_name().is_some_and(|v| v == "scene.ply") {
            p.parent().unwrap_or(Path::new("")).to_owned()
        } else {
            p.with_extension("detail")
        };
        self.info = super::detail::Info::load(&dir);
        self.title = super::layers::title(&p);
        self.loaded = Some((p, scene));
    }
    pub fn recipe(&self) -> Option<PathBuf> {
        if self.job.is_some() {
            return None;
        }
        let path = &self.loaded.as_ref()?.0;
        let stem = if path.file_name()? == "scene.ply" && path.parent()?.extension()?.eq("detail") {
            path.parent()?
        } else {
            path.as_path()
        };
        Some(stem.with_extension("dlproj"))
    }
    pub fn edited(&self) -> bool {
        self.loaded
            .iter()
            .chain(&self.paired)
            .any(|(_, s)| s.edited())
    }
    pub fn name(&self) -> String {
        if self.title.is_empty() {
            "Mesh".into()
        } else {
            self.title.clone()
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
                ui.strong("Loading 3D data");
            });
            ui.ctx().request_repaint_after(Duration::from_millis(50));
        }
        if !self.error.is_empty() {
            ui.colored_label(Color32::YELLOW, &self.error);
        }
        if let Some((short, note)) = self.info.summary() {
            ui.colored_label(super::MUTED, short).on_hover_text(note);
        }
        if let Some(note) = &self.info.partial {
            ui.colored_label(Color32::YELLOW, note);
        }
        if let Some(next) = self.counterpart.clone() {
            let detail = next.file_name().is_some_and(|f| f == "scene.ply");
            let old = !detail;
            let mut show = old;
            ui.add_enabled_ui(self.job.is_none(), |ui| {
                ui.horizontal(|ui| {
                    ui.selectable_value(&mut show, false, "Standard");
                    ui.selectable_value(&mut show, true, self.info.caption());
                    ui.small("Same viewpoint. Each version has its own edits.");
                })
            });
            if old != show {
                self.open(next);
            }
        }
        if let Some((path, scene)) = &mut self.loaded {
            scene.inspect(ui, path);
        } else if self.job.is_none() {
            ui.add_space(70.);
            ui.vertical_centered(|ui| {
                ui.heading("Mesh unavailable");
                ui.label("Return to the project and choose a different surface or rebuild this recording.");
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

#[test]
#[ignore = "explicit private mesh paths required"]
fn check_saved_surfaces() -> depthlab_usb::Result<()> {
    for path in std::env::split_paths(&std::env::var_os("DEPTHLAB_SURFACES").unwrap()) {
        let mut viewer = Viewer::default();
        viewer.open(path);
        let (file, scene) = viewer.job.take().unwrap().join().unwrap()?;
        println!("{} triangles", scene.faces.len());
        assert!(!scene.faces.is_empty());
        viewer.install(file, scene);
        let recipe = viewer.recipe().unwrap();
        let project = super::project::Project::continuation(recipe.parent().unwrap(), &recipe)?;
        assert!(!project.takes.is_empty());
        if viewer.info.stereo.is_some() {
            assert_eq!(viewer.info.label(), "Stereo detail");
        }
    }
    Ok(())
}

/// Recognize the exact unmeshed DepthLab stereo export. Keep the existing
/// mesh reader and its allocation guards independent of point-cloud review.
pub(crate) fn cloud(path: &Path) -> depthlab_usb::Result<Option<Scene>> {
    use std::io::BufRead;
    let mut lines = std::io::BufReader::new(std::fs::File::open(path)?).lines();
    for tag in [
        "ply",
        "format ascii 1.0",
        "comment DepthLab left camera native units",
    ] {
        if lines.next().transpose()?.as_deref() != Some(tag) {
            return Ok(None);
        }
    }
    let n = lines
        .next()
        .ok_or("Missing point count")??
        .strip_prefix("element vertex ")
        .ok_or("Expected vertex count")?
        .parse::<usize>()?;
    if !(1..=8_000_000).contains(&n) {
        return Err("Empty cloud or above the point viewer limit".into());
    }
    for tag in [
        "property float x",
        "property float y",
        "property float z",
        "property float confidence",
        "property uchar intensity",
    ] {
        if lines.next().transpose()?.as_deref() != Some(tag) {
            return Err("Unexpected point header".into());
        }
    }
    let mut samples = Vec::new();
    let mut seen = Vec::new();
    let tag = lines.next().ok_or("Missing end of point header")??;
    if tag == super::burst::FIELDS[0] {
        if n > depthlab_stereo::W * depthlab_stereo::H {
            return Err("More points than rays".into());
        }
        for expected in super::burst::FIELDS
            .into_iter()
            .skip(1)
            .chain(["end_header"])
        {
            if lines.next().transpose()?.as_deref() != Some(expected) {
                return Err("Unexpected RGB point header".into());
            }
        }
        seen.resize(depthlab_stereo::W * depthlab_stereo::H, false);
    } else if tag != "end_header" {
        return Err("Unexpected point header".into());
    }
    let mut points = Vec::new();
    for row in lines {
        let row = row?;
        let mut fields = row.split_ascii_whitespace();
        let mut next = || fields.next().ok_or("Incomplete point");
        let point = depthlab_stereo::Point {
            xyz: [next()?.parse()?, next()?.parse()?, next()?.parse()?],
            confidence: next()?.parse()?,
            intensity: next()?.parse()?,
        };
        if !seen.is_empty() {
            let rgb = [next()?.parse()?, next()?.parse()?, next()?.parse()?];
            let valid = match next()? {
                "0" => false,
                "1" => true,
                _ => return Err("Invalid RGB flag".into()),
            };
            let class: u8 = next()?.parse()?;
            let ray: u32 = next()?.parse()?;
            if class > 2
                || point.xyz[2] <= 1.
                || ray as usize >= seen.len()
                || std::mem::replace(&mut seen[ray as usize], true)
            {
                return Err("Invalid or repeated survey ray".into());
            }
            samples.push(super::splats::Sample {
                rgb,
                valid,
                class,
                ray,
            });
        }
        if points.len() >= n
            || fields.next().is_some()
            || !point.xyz.iter().all(|v| v.is_finite() && v.abs() < 1e7)
            || !(0. ..=1.).contains(&point.confidence)
        {
            return Err("Invalid point data".into());
        }
        points.push(point);
    }
    if points.len() != n {
        return Err("Truncated cloud".into());
    }
    Ok(Some(if samples.is_empty() {
        if path
            .with_extension("health.txt")
            .metadata()
            .is_ok_and(|m| m.len() < 512)
            && std::fs::read_to_string(path.with_extension("health.txt"))
                .is_ok_and(|s| s.starts_with("Single stationary view only /"))
        {
            Scene::station(points)
        } else {
            Scene::point_cloud(points)
        }
    } else {
        Scene::survey(points, samples)
    }))
}

#[test]
fn room_cloud_roundtrip() {
    let file = std::env::temp_dir().join(format!("room-cloud-{}.ply", std::process::id()));
    let pts = [1200., 3000., 6500.].map(|z| depthlab_stereo::Point {
        xyz: [0., 0., z],
        confidence: 0.9,
        intensity: 3,
    });
    depthlab_stereo::export(&file, &pts).unwrap();
    let mut scene = cloud(&file).unwrap().unwrap();
    assert_eq!(scene.points.len(), 3);
    assert!(scene.faces.is_empty());
    let img = scene.render(480, 320);
    assert!(img.pixels.iter().filter(|p| **p != img.pixels[0]).count() > 2);
    let malformed = std::fs::read_to_string(&file)
        .unwrap()
        .replace("6500.0000", "NaN");
    std::fs::write(&file, malformed).unwrap();
    assert!(cloud(&file).is_err());
    std::fs::remove_file(file).unwrap();
}

#[test]
fn color_burst_review_keeps_the_two_point_sets_separate() {
    use std::fs;
    let file = std::env::temp_dir().join(format!("survey-{}.ply", std::process::id()));
    let points = [0., 2.].map(|x| depthlab_stereo::Point {
        xyz: [x, 0., 1000.],
        confidence: 0.9,
        intensity: 10,
    });
    depthlab_stereo::export(&file, &points).unwrap();
    let base = fs::read_to_string(&file).unwrap();
    let text = format!(
        "{}{}\nend_header\n0 0 1000 0.95 1 255 0 0 1 1 243072\n2 0 1000 0.31 1 0 255 0 1 0 243112\n",
        base.split_once("end_header").unwrap().0,
        super::burst::FIELDS.join("\n")
    );
    fs::write(&file, &text).unwrap();
    let mut scene = cloud(&file).unwrap().unwrap();
    let all = scene.render(768, 632);
    assert!(all.pixels.iter().any(|p| p.g() > 90));
    scene.checked_splats();
    let good = scene.render(768, 632);
    assert!(good.pixels.iter().any(|p| p.r() > 150));
    assert!(!good.pixels.iter().any(|p| p.g() > 90));
    for bad in [
        "1 0 243072",
        "1 0 485376",
        "1 3 243112",
        "2 0 243112",
        "1 0 243112 0",
    ] {
        fs::write(&file, text.replace("1 0 243112", bad)).unwrap();
        assert!(cloud(&file).is_err());
    }
    fs::remove_file(file).unwrap();
}
