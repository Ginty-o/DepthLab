//! Optional, cancellable RGB review. Never hold up capture or mesh publication.
use super::*;
use crate::{interrupted, project::Project, workbench::Geometry};
use depthlab_usb::{
    Result,
    recording::{self, Frame},
    session::{self, Event},
};
use eframe::egui::Ui;
use std::{
    fs::{self, File},
    io::{Read, Seek, Write},
    path::{Path, PathBuf},
    sync::atomic::{AtomicBool, AtomicUsize, Ordering::Relaxed},
    thread,
};

fn base(path: &Path) -> &Path {
    if path.file_name().is_some_and(|f| f == "scene.ply")
        && let Some(dir) = path
            .parent()
            .filter(|p| p.extension().is_some_and(|e| e == "detail"))
    {
        dir
    } else {
        path
    }
}
fn trace(path: &Path) -> PathBuf {
    let stem = base(path);
    let corrected = stem.join("corrected.csv");
    let recovered = stem.with_extension("recovered.csv");
    if stem != path && corrected.is_file() {
        corrected
    } else if recovered.is_file() {
        recovered
    } else {
        stem.with_extension("poses.csv")
    }
}
struct Stamp {
    id: u32,
    tick: u32,
    pose: Pose,
}
fn stamps(csv: &str, takes: usize) -> Result<Vec<Vec<Stamp>>> {
    let mut list: Vec<Vec<Stamp>> = (0..takes).map(|_| Vec::new()).collect();
    for line in csv.lines().skip(1) {
        let mut fields = line.split(',');
        let id = fields.next().ok_or("Missing ID")?.parse()?;
        let tick = fields.next().ok_or("Missing tick")?.parse()?;
        if fields.nth(1) != Some("ok") {
            continue;
        }
        let take: usize = fields.nth(11).ok_or("Missing pass")?.parse()?;
        if take == 0 || take > takes {
            return Err("Unexpected pass in trajectory".into());
        }
        let rows = &mut list[take - 1];
        if let Some(pose) = crate::fine::row_for_take(line, id, tick, take)? {
            rows.push(Stamp { id, tick, pose });
        }
    }
    Ok(list)
}
#[derive(Default)]
struct Progress {
    stop: AtomicBool,
    percent: AtomicUsize,
}
impl Progress {
    fn check(&self) -> Result<()> {
        if self.stop.load(Relaxed) {
            return Err("RGB cancelled".into());
        }
        Ok(())
    }
}

/// One synchronized color view per time bin. Stream raw takes one at a time.
/// Advance on verified left-camera identities, even for repeated clocks across takes.
struct Sampler<'a> {
    stamps: &'a [Stamp],
    cursor: usize,
    bins: usize,
    next_bin: usize,
    views: usize,
}
impl<'a> Sampler<'a> {
    fn new(stamps: &'a [Stamp], bins: usize) -> Self {
        Self {
            stamps,
            cursor: 0,
            bins,
            next_bin: 0,
            views: 0,
        }
    }
    fn sample(&mut self, f: &Frame<'_>) -> Option<Pose> {
        if f.channel == 0 {
            if self
                .stamps
                .get(self.cursor)
                .is_some_and(|v| v.tick == f.ticks && v.id == f.id)
            {
                self.cursor += 1
            }
            return None;
        }
        if f.channel != 2 || self.next_bin >= self.bins {
            return None;
        }
        // USB color packets can complete on either side of the paired depth packet.
        let range = self.cursor.saturating_sub(4)..(self.cursor + 4).min(self.stamps.len());
        let i = range
            .filter(|&i| delta(self.stamps[i].tick, f.ticks) < MAX_DT)
            .min_by_key(|&i| delta(self.stamps[i].tick, f.ticks))?;
        let bin = i * self.bins / self.stamps.len();
        if bin < self.next_bin || data(f.packet).is_none() {
            return None;
        }
        self.next_bin = bin + 1;
        self.views += 1;
        Some(self.stamps[i].pose)
    }
}

fn build(
    project: &Project,
    csv: &str,
    n: usize,
    at: impl Fn(usize) -> [f32; 3],
    progress: &Progress,
) -> Result<Vec<[u8; 4]>> {
    let model = crate::depth::model(
        Path::new(env!("CARGO_MANIFEST_DIR"))
            .ancestors()
            .nth(2)
            .unwrap(),
    )?;
    let stamps = stamps(csv, project.takes.len())?;
    let mut paint = Paint::new(n);
    if project.room {
        paint.blend = vec![0; n];
    }
    let budget = (48_000_000 / n.max(1)).clamp(4, 24);
    let mut views = 0;
    for (part, (path, rows)) in project.takes.iter().zip(stamps.iter()).enumerate() {
        if rows.is_empty() {
            continue;
        }
        let limit = project.prefixes.get(path).copied();
        let mut file = interrupted::open_take(path, limit)?;
        let mut magic = [0; 8];
        file.read_exact(&mut magic)?;
        file.rewind()?;
        let mut sample = Sampler::new(rows, budget.div_ceil(stamps.len()));
        let mut accept = |f: Frame<'_>| -> Result<()> {
            progress.check()?;
            if let Some(p) = sample.sample(&f) {
                paint.add(&model, &model.view(p), data(f.packet).unwrap(), &at);
            }
            let pct = (part * 100 + sample.cursor * 100 / rows.len()) / stamps.len();
            progress.percent.store(pct.min(99), Relaxed);
            Ok(())
        };
        match &magic {
            b"DLFR0001" if limit.is_none() => {
                let r = recording::replay(file, accept)?;
                if r.missing != [0; 3] || r.repeats_or_resets != [0; 3] || r.queue_drops != [0; 3] {
                    return Err("Incomplete RGB recording".into());
                }
            }
            b"DLFR0002" => {
                let audit = session::parallel_take(
                    file,
                    limit,
                    |_, ev| {
                        if let Event::Usb(f) = ev {
                            accept(f)?
                        }
                        Ok(())
                    },
                    |_| Ok(()),
                )?;
                interrupted::verify_take(&audit, limit)?;
            }
            _ => return Err("RGB requires a supported camera recording".into()),
        }
        if sample.cursor != rows.len() {
            return Err("RGB poses do not match the recording".into());
        }
        views += sample.views;
    }
    if views == 0 || paint.colors.iter().all(|c| c[3] == 0) {
        return Err("No synchronized RGB coverage".into());
    }
    crate::console::report!("RGB review: {views} synchronized camera views");
    if project.room {
        crate::console::report!(
            "Blended {} vertices",
            paint.blend.iter().filter(|&&w| w > 6000).count()
        );
    }
    Ok(paint.colors)
}

fn cache(path: &Path, n: usize, key: &str) -> Option<Vec<[u8; 4]>> {
    let src = path.with_extension("rgb");
    let len = n.checked_mul(4)?;
    if src.symlink_metadata().ok()?.len() > len as u64 + 120 {
        return None;
    }
    let bytes = fs::read(src).ok()?;
    let split = bytes.iter().position(|&b| b == b'\n')?;
    let rgba = &bytes[split + 1..];
    if rgba.len() != len
        || bytes[..split] != *format!("DLRGB1 {key} {}", crc32fast::hash(rgba)).as_bytes()
    {
        return None;
    }
    Some(bytemuck::cast_slice(rgba).to_vec())
}
pub fn imported(path: &Path, colors: &[[u8; 4]]) -> Result<()> {
    let key = crate::checkpoint::digest(path, || Ok(()))?;
    save(path, &key, colors)
}
fn save(path: &Path, key: &str, colors: &[[u8; 4]]) -> Result<()> {
    let temp = path.with_extension("rgb.partial");
    let mut file = File::create_new(&temp)?;
    let publish = (|| -> Result<()> {
        let bytes = bytemuck::cast_slice(colors);
        writeln!(file, "DLRGB1 {key} {}", crc32fast::hash(bytes))?;
        file.write_all(bytes)?;
        file.sync_all()?;
        drop(file);
        fs::hard_link(&temp, path.with_extension("rgb"))?;
        Ok(())
    })();
    let _ = fs::remove_file(temp);
    publish
}
fn load(
    path: &Path,
    n: usize,
    at: impl Fn(usize) -> [f32; 3],
    progress: &Progress,
) -> Result<Colors> {
    let key = crate::checkpoint::digest(path, || progress.check())?;
    if let Some(colors) = cache(path, n, &key) {
        return Ok(Arc::new(colors));
    }
    let project = Project::load(&base(path).with_extension("dlproj"))?;
    let colors = build(&project, &fs::read_to_string(trace(path))?, n, at, progress)?;
    if crate::checkpoint::digest(path, || progress.check())? != key {
        return Err("Mesh changed during RGB review".into());
    }
    if let Err(e) = save(path, &key, &colors) {
        crate::console::report!("RGB is available in memory only: {e}");
    }
    Ok(Arc::new(colors))
}

#[derive(Default)]
pub struct Review {
    pub colors: Option<Colors>,
    pub active: bool,
    pub lifted: Option<Colors>,
    message: String,
    job: Option<thread::JoinHandle<std::result::Result<Colors, String>>>,
    progress: Arc<Progress>,
}
impl Drop for Review {
    fn drop(&mut self) {
        self.progress.stop.store(true, Relaxed);
    }
}
impl Review {
    pub fn selected(&self) -> Option<Colors> {
        self.lifted
            .as_ref()
            .or(self.colors.as_ref())
            .filter(|_| self.active)
            .cloned()
    }
    pub fn toolbar(&mut self, ui: &mut Ui, path: &Path, geometry: impl FnOnce() -> Arc<Geometry>) {
        if self.job.as_ref().is_some_and(|j| j.is_finished()) {
            match self
                .job
                .take()
                .unwrap()
                .join()
                .unwrap_or_else(|_| Err("RGB worker stopped".into()))
            {
                Ok(colors) => {
                    let count = colors.iter().filter(|c| c[3] > 0).count();
                    self.message = format!(
                        "{:.0}% colored",
                        count as f32 * 100. / colors.len().max(1) as f32
                    );
                    self.lifted = Some(brighten(&colors));
                    self.colors = Some(colors);
                }
                Err(e) => {
                    self.message = e;
                    self.active = false;
                }
            }
        }
        if self.job.is_some() {
            ui.ctx()
                .request_repaint_after(std::time::Duration::from_millis(120));
            if ui
                .button(format!("RGB {}%  ×", self.progress.percent.load(Relaxed)))
                .on_hover_text("Cancel coloring")
                .clicked()
            {
                self.progress.stop.store(true, Relaxed);
                self.active = false;
            }
            return;
        }
        let available = self.colors.is_some()
            || path.with_extension("rgb").is_file()
            || (base(path).with_extension("dlproj").is_file() && trace(path).is_file());
        let hint = "Show recorded camera colors. Gray means no matching view. First use reads the recording and saves a separate color layer.";
        if ui
            .add_enabled(
                available,
                eframe::egui::Button::selectable(self.active, "RGB"),
            )
            .on_hover_text(hint)
            .on_disabled_hover_text("No recorded color or saved RGB layer for this mesh.")
            .clicked()
        {
            self.active = !self.active;
            if self.active && self.colors.is_none() {
                self.message.clear();
                let g = geometry();
                let path = path.to_owned();
                self.progress = Arc::default();
                let progress = self.progress.clone();
                self.job = Some(thread::spawn(move || {
                    load(
                        &path,
                        g.vertices.len(),
                        |i| g.at(i as u32).into(),
                        &progress,
                    )
                    .map_err(|e| e.to_string())
                }));
            }
        }
        if self.active
            && let Some(colors) = &self.colors
        {
            let mut on = self.lifted.is_some();
            if ui
                .checkbox(&mut on, "Auto brightness")
                .on_hover_text("Brighten the display without changing the recorded colors.")
                .changed()
            {
                self.lifted = on.then(|| brighten(colors));
            }
        }
        if !self.message.is_empty() && (self.active || self.colors.is_none()) {
            ui.small(&self.message).on_hover_text(hint);
        }
    }
}

#[test]
#[ignore = "Private mesh with cached RGB. Read only."]
fn verify_auto_brightness() -> Result<()> {
    let path = PathBuf::from(std::env::var_os("DEPTHLAB_ROOM_OUTPUT").unwrap());
    let key = crate::checkpoint::digest(&path, || Ok(()))?;
    let raw = Arc::new(
        cache(&path, crate::fair::read_viewer(&path)?.vertices.len(), &key)
            .ok_or("no RGB cache")?,
    );
    let display = brighten(&raw);
    let median = |colors: &Colors| {
        let mut y = colors
            .iter()
            .filter(|c| c[3] > 0)
            .map(|c| (77 * c[0] as usize + 150 * c[1] as usize + 29 * c[2] as usize + 128) >> 8)
            .collect::<Vec<_>>();
        let k = y.len() / 2;
        *y.select_nth_unstable(k).1
    };
    println!("Vertex luma {} -> {}", median(&raw), median(&display));
    assert!(median(&display) >= median(&raw));
    if let Some(folder) = std::env::var_os("DEPTHLAB_ROOM_COMPARISON") {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let model = crate::depth::model(&root)?;
        let up = crate::room::finish::metadata::Data::read(&path, raw.len())
            .and_then(|data| data.up)
            .ok_or("missing gravity")?;
        let mut scene = crate::scan::render(crate::fair::read_viewer(&path)?);
        scene.instant_rgb(raw.clone(), model.view(Pose::identity()));
        scene.set_up(Some(up.into()));
        for (name, auto) in [("original.png", false), ("adjusted.png", true)] {
            scene.show_bright_rgb(auto);
            crate::depth::save_image(&mut scene, &Path::new(&folder).join(name))?;
        }
    }
    assert!(
        raw.iter()
            .zip(display.iter())
            .all(|(a, b)| a[3] == b[3] && (a[3] != 0 || a == b))
    );
    Ok(())
}

/// Same review operation for offline checks without starting a viewer.
pub fn review(path: &Path) -> Result<()> {
    let mesh = crate::fair::read_viewer(path)?;
    let colors = load(
        path,
        mesh.vertices.len(),
        |i| mesh.vertices[i].into(),
        &Progress::default(),
    )?;
    let valid = colors.iter().filter(|c| c[3] != 0).count();
    crate::console::report!("RGB coverage {valid}/{} vertices", colors.len());
    Ok(())
}

#[cfg(test)]
pub fn verify_room(project: &Project, mesh: &Path, pts: &[Point]) -> Result<()> {
    let colors = build(
        project,
        &fs::read_to_string(trace(mesh))?,
        pts.len(),
        |i| pts[i].xyz,
        &Progress::default(),
    )?;
    let count = colors.iter().filter(|c| c[3] != 0).count();
    println!("Rebuilt Room RGB {count}/{}", pts.len());
    imported(mesh, &colors)?;
    let reopened = load(mesh, pts.len(), |_| unreachable!(), &Progress::default())?;
    assert_eq!(&colors, reopened.as_ref());
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn accepted_poses_stay_in_their_own_pass() {
        let csv = "header\n1,40,0,lost\n2,200,10,ok,8,1,1,0,0,0,0,0,1,,,1,,\n2,200,10,ok,8,1,2,0,0,0,0,0,1,,,2,,\n";
        assert!(stamps(csv, 1).is_err());
        let poses = stamps(csv, 2).unwrap();
        for (i, list) in poses.iter().enumerate() {
            assert_eq!(list.len(), 1);
            assert_eq!(list[0].pose.translation.x, (i + 1) as f32);
        }
        assert!(stamps(&csv.replace(",1,1,0,", ",1,NaN,0,"), 2).is_err());
    }
    #[test]
    fn check_frame_identity_wrap_and_timing() {
        let rows = [Stamp {
            id: 2,
            tick: u32::MAX - 10,
            pose: Pose::identity(),
        }];
        let mut s = Sampler::new(&rows, 8);
        let packet = vec![128; 64 + W * H * 3 / 2];
        let f = |channel, id, ticks| Frame {
            channel,
            id,
            ticks,
            packet: &packet,
        };
        assert!(s.sample(&f(2, 99, 114)).is_none());
        assert!(s.sample(&f(2, 99, 24)).is_some());
        assert!(s.sample(&f(2, 99, 24)).is_none());
        s.sample(&f(0, 3, rows[0].tick));
        assert_eq!(s.cursor, 0);
        s.sample(&f(0, 2, rows[0].tick));
        assert_eq!(s.cursor, 1);
    }
    #[test]
    fn import_preserves_laser_and_ir_rgb_without_recordings() -> Result<()> {
        let dir = std::env::temp_dir().join(format!(
            "dl-rgb-import-{}-{}",
            std::process::id(),
            crate::layers::stamp()
        ));
        fs::create_dir(&dir)?;
        let source = dir.join("test.ply");
        let text = "ply\nformat ascii 1.0\ncomment millimeters\nelement vertex 3\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nelement face 1\nproperty list uchar int vertex_indices\nend_header\n0 0 50 255 0 0\n10 0 50 0 255 0\n0 10 50 0 0 255\n3 0 1 2\n";
        fs::write(&source, text)?;
        for laser in [true, false] {
            let file = crate::layers::import(&source, &dir, laser)?;
            let mesh = crate::fair::read_viewer(&file)?;
            let rgb = load(
                &file,
                mesh.vertices.len(),
                |_| unreachable!(),
                &Progress::default(),
            )?;
            assert_eq!(
                rgb.as_slice(),
                [[255, 0, 0, 255], [0, 255, 0, 255], [0, 0, 255, 255]]
            );
            for ext in ["rgb", "ply", "png", "title.txt"] {
                let _ = fs::remove_file(file.with_extension(ext));
            }
        }
        fs::write(&source, text.replace("255 0 0", "256 0 0"))?;
        assert!(crate::layers::import(&source, &dir, true).is_err());
        fs::remove_file(source)?;
        fs::remove_dir(dir)?;
        Ok(())
    }
    #[test]
    fn cache_binds_exact_surface_and_colors() -> Result<()> {
        let file = std::env::temp_dir().join(format!(
            "e178-{}-{}.ply",
            std::process::id(),
            crate::layers::stamp()
        ));
        let colors = [[2, 3, 4, 255], UNKNOWN];
        save(&file, "test", &colors)?;
        assert_eq!(cache(&file, 2, "test").unwrap(), colors);
        assert!(cache(&file, 1, "test").is_none() && cache(&file, 2, "different").is_none());
        let path = file.with_extension("rgb");
        let mut bytes = fs::read(&path)?;
        *bytes.last_mut().unwrap() ^= 1;
        fs::write(&path, bytes)?;
        assert!(cache(&file, 2, "test").is_none());
        fs::remove_file(path)?;
        Ok(())
    }

    #[test]
    #[ignore = "Explicit offline read-only verification of an existing scan"]
    fn project_rgb() -> Result<()> {
        let path = PathBuf::from(std::env::var_os("DEPTHLAB_RGB_TARGET").unwrap());
        let project = Project::load(&base(&path).with_extension("dlproj"))?;
        let mesh = crate::fair::read_viewer(&path)?;
        let n = mesh.vertices.len();
        let colors = build(
            &project,
            &fs::read_to_string(trace(&path))?,
            n,
            |i| mesh.vertices[i].into(),
            &Progress::default(),
        )?;
        let valid = colors.iter().filter(|c| c[3] != 0).count();
        let chromatic = colors.iter().filter(|c| c[0].abs_diff(c[2]) > 15).count();
        println!("Coverage {valid}/{n}, chromatic {chromatic}");
        assert!(valid > 0 && chromatic > 0);
        Ok(())
    }
}
