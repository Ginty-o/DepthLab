//! Real-time native USB and paced replay share the same bounded processing path.
use depthlab_stereo::{Point, gpu::Preview};
use depthlab_usb::{
    Result,
    recording::{self, Frame},
    sdk::{DepthControl, DepthMode},
};
use std::{
    path::{Path, PathBuf},
    sync::{
        Arc, Mutex,
        mpsc::{self, TrySendError},
    },
    thread,
    time::{Duration, Instant},
};

pub enum Source {
    Replay(PathBuf),
    Usb(DepthMode),
}
#[derive(Default)]
pub(crate) struct Pairer {
    sides: [Option<Plane>; 2],
    count: usize,
    unpaired: usize,
    drops: usize,
    gaps: usize,
    rapid: bool,
    texture: usize,
    first_tick: Option<u32>,
    previous: Option<(u32, u32)>,
}
pub(crate) struct Plane {
    pub id: u32,
    pub tick: u32,
    pub data: Vec<u8>,
}
pub(crate) struct Pair {
    pub left: Plane,
    pub right: Plane,
    at: Instant,
}
impl Pairer {
    fn enqueue(&mut self, tx: &mpsc::SyncSender<Pair>, pair: Pair) -> Result<()> {
        match tx.try_send(pair) {
            Ok(()) => Ok(()),
            Err(TrySendError::Full(_)) => {
                self.drops += 1;
                Ok(())
            }
            Err(TrySendError::Disconnected(_)) => Err("GPU worker stopped".into()),
        }
    }
    pub fn accept(&mut self, f: Frame<'_>) -> Result<Option<Pair>> {
        if f.channel >= 2 {
            self.texture += 1;
            return Ok(None);
        }
        let p = Plane {
            id: f.id,
            tick: f.ticks,
            data: f
                .packet
                .get(1536..1536 * 1264)
                .ok_or("short mono frame")?
                .to_vec(),
        };
        let side = f.channel;
        if self.sides[side].replace(p).is_some() {
            self.unpaired += 1;
        }
        if let [Some(l), Some(r)] = &self.sides {
            if (l.id, l.tick) != (r.id, r.tick) {
                self.unpaired += 1;
                self.sides[1 - side] = None;
                return Ok(None);
            }
            if let Some((id, t)) = self.previous
                && (l.id != id.wrapping_add(1)
                    || l.tick
                        .wrapping_sub(t)
                        .abs_diff(if self.rapid { 250 } else { 500 })
                        > 1)
            {
                self.gaps += 1;
            }
            self.first_tick.get_or_insert(l.tick);
            self.previous = Some((l.id, l.tick));
            self.count += 1;
            return Ok(Some(Pair {
                left: self.sides[0].take().unwrap(),
                right: self.sides[1].take().unwrap(),
                at: Instant::now(),
            }));
        }
        Ok(None)
    }
}
#[derive(Default)]
struct Stats {
    project: Option<super::project::Project>,
    far: f32,
    rapid: bool,
    feedback: bool,

    building: bool,
    surface: Option<super::viewport::Scene>,
    tracking: String,
    name: String,
    frames: usize,
    good: usize,
    last_ms: f32,
    peak_ms: f32,
    times: Vec<f32>,
    trace: Vec<(u32, u32, usize, f32)>,
    fps: f32,
    latest: Option<Vec<Point>>,
    id: u32,
    median: f32,
    held: bool,
}
impl Stats {
    fn label(&self) -> String {
        format!(
            "{}   ·   {:.1} fps   ·   {:.1} ms   ·   {} / {} usable",
            self.name, self.fps, self.last_ms, self.good, self.frames
        )
    }
}
type Shared = Arc<Mutex<Stats>>;
fn process(
    root: &Path,
    rx: mpsc::Receiver<Pair>,
    stats: Shared,
    ready: mpsc::Sender<()>,
    control: Arc<DepthControl>,
    slopes: bool,
    track: bool,
) -> Result<()> {
    let prep = Instant::now();
    let m = Arc::new(super::depth::model(root)?);
    let mut gpu = Preview::with_slopes(slopes)?;
    stats.lock().unwrap().name = gpu.name.clone();
    let blank = vec![0; 1536 * 1263];
    gpu.compute(&m, &blank, &blank)?;
    println!("GPU and model ready_ms={}", prep.elapsed().as_millis());
    // Overlap CPU rectification of the next pair with current GPU readback.
    let model = m.clone();
    let (tx, prepared) = mpsc::sync_channel(1);
    let cpu = thread::spawn(move || -> std::result::Result<(), String> {
        for pair in rx {
            let planes = model
                .prepare(&pair.left.data, &pair.right.data)
                .map_err(|e| e.to_string())?;
            if tx
                .send((pair.at, pair.left.id, pair.left.tick, planes))
                .is_err()
            {
                break;
            }
        }
        Ok(())
    });
    ready.send(())?;
    let mut tracker = depthlab_stereo::tracking::Tracker::default();
    let mut coverage = depthlab_stereo::tracking::Coverage::default();
    let far = stats.lock().unwrap().far;
    let rapid = stats.lock().unwrap().rapid;
    let mut previous = None;
    let mut first = None;
    let mut stable = 0;
    for (at, id, tick, planes) in prepared {
        let pts = gpu.prepared(&m, planes)?;
        control.processed();
        // The first packet can precede exposure settling. Never use it for view fit.
        let median = if first.is_some() && pts.len() >= 200 {
            let mut z: Vec<_> = pts.iter().map(|p| p.xyz[2]).collect();
            *z.select_nth_unstable_by(pts.len() / 2, f32::total_cmp).1
        } else {
            0.
        };
        let mut accumulated = None;
        let mut status = String::new();
        let lit = !rapid
            || control.active_ir.load(std::sync::atomic::Ordering::Acquire)
            || (control.stage.load(std::sync::atomic::Ordering::Acquire) == 0
                && (35..195).contains(&stats.lock().unwrap().frames));
        if track && lit && pts.len() >= 4000 && median > 0. {
            let cloud = depthlab_stereo::tracking::rectified(&m, &pts);
            let hint = previous.map_or([0.; 3], |t| {
                super::scan::gyro_step(&control.recent_motion(), t, tick)
            });
            previous = Some(tick);
            status = match tracker.guided(&cloud, None, hint) {
                Some(f) => {
                    stable += 1;
                    if let Some(start) = control.scan_start.get() {
                        control
                            .first_cloud_ms
                            .get_or_init(|| start.elapsed().as_millis());
                    }
                    if far > 0. && (tracker.accepted == 1 || tracker.accepted.is_multiple_of(3)) {
                        let preview = coverage.observe(&m, f.pose, &cloud, far);
                        if !preview.is_empty() {
                            accumulated = Some(preview);
                        }
                    }
                    format!(
                        "Tracking · {} frames · residual {:.2} · travel {:.1}",
                        tracker.accepted,
                        f.rms,
                        f.pose.translation.vector.norm()
                    )
                }
                None => {
                    stable = 0;
                    if tracker.accepted == 0 {
                        "Finding initial alignment · hold steady".into()
                    } else if tracker.failures < 3 {
                        "Checking alignment · slow down".into()
                    } else {
                        "Tracking lost · return to the previous view".into()
                    }
                }
            };
        }
        if lit && track && median > 0. && far > 0. && accumulated.is_none() && tracker.accepted == 0
        {
            accumulated = Some(pts.clone());
            status = "Finding initial alignment · hold steady".into();
        }
        if lit && track && far > 0. && median > far && status.starts_with("Tracking ·") {
            status.push_str(" · beyond far limit");
        }
        let ms = at.elapsed().as_secs_f32() * 1000.;
        let mut s = stats.lock().unwrap();
        if !status.is_empty() {
            if s.feedback
                && (tracker.failures == 3
                    || (stable == 1 && s.tracking.starts_with("Tracking lost")))
            {
                #[cfg(windows)]
                {
                    #[link(name = "user32")]
                    unsafe extern "system" {
                        fn MessageBeep(sound: u32) -> i32;
                    }
                    // Standard asynchronous system cue, no volume or device changes.
                    unsafe {
                        MessageBeep(if tracker.failures > 0 { 48 } else { 64 });
                    }
                }
            }
            s.tracking = status;
        }
        s.frames += 1;
        s.times.push(ms);
        s.trace.push((id, tick, pts.len(), median));
        s.last_ms = ms;
        s.peak_ms = s.peak_ms.max(ms);
        let t = first.get_or_insert_with(Instant::now);
        if s.frames > 1 {
            s.fps = (s.frames - 1) as f32 / t.elapsed().as_secs_f32();
        }
        s.held = median == 0.;
        if !s.held {
            println!("frame {} points {} median Z {:.2}", id, pts.len(), median);
            s.good += 1;
            s.id = id;
            s.median = median;
            if far == 0. {
                s.latest = Some(pts)
            } else if accumulated.is_some() {
                s.latest = accumulated
            }
        }
    }
    cpu.join().map_err(|_| "rectification worker panic")??;
    Ok(())
}
fn run(
    root: PathBuf,
    source: Source,
    c: Arc<DepthControl>,
    stats: Shared,
    record: Option<&Path>,
) -> Result<String> {
    let session = if let Source::Replay(path) = &source {
        use std::io::Read;
        let mut header = [0; 9];
        std::fs::File::open(path)?.read_exact(&mut header)?;
        (&header[..8] == b"DLFR0002").then_some(header[8])
    } else {
        None
    };
    if matches!(session, Some(3..=5)) {
        stats.lock().unwrap().rapid = true;
    }
    let (tx, rx) = mpsc::sync_channel(3);
    let (ready, wait) = mpsc::channel();
    let control = c.clone();
    let worker_stats = stats.clone();
    let base = root.clone();
    let worker = thread::spawn(move || {
        process(&base, rx, worker_stats, ready, control, true, true).map_err(|e| e.to_string())
    });
    let mut p = Pairer {
        rapid: matches!(
            source,
            Source::Usb(DepthMode::RapidInfrared | DepthMode::RapidShort | DepthMode::RapidFill)
        ) || matches!(session, Some(3..=5)),
        ..Default::default()
    };
    let mut start = None;
    let paced = matches!(source, Source::Replay(_));
    let mut submit = |f: Frame<'_>| -> Result<()> {
        if let Some(mut pair) = p.accept(f)? {
            if paced {
                let deadline = *start.get_or_insert_with(Instant::now)
                    + Duration::from_millis((p.count - 1) as u64 * if p.rapid { 25 } else { 50 });
                thread::sleep(deadline.saturating_duration_since(Instant::now()));
                pair.at = Instant::now();
            }
            p.enqueue(&tx, pair)?;
        }
        Ok(())
    };
    let acquired = (|| -> Result<()> {
        #[cfg(windows)]
        if !paced {
            c.stage.store(1, std::sync::atomic::Ordering::Release);
            super::capture::guard(&root)?;
        }
        if wait.recv().is_err() || c.stopped() {
            return Ok(());
        }
        match source {
            Source::Replay(path) => {
                let mut accept = |f: Frame<'_>| {
                    if c.stopped() {
                        return Err("replay stopped".into());
                    }
                    submit(f)
                };
                let file = std::fs::File::open(path)?;
                let r = if session.is_some() {
                    use depthlab_usb::session::{self, Event};
                    session::replay(file, |_, e| match e {
                        Event::Usb(f) => accept(f),
                        Event::Motion(m) => {
                            c.push_motion(m.ticks, [m.axes[3], m.axes[4], m.axes[5]]);
                            Ok(())
                        }
                        Event::Jpeg { .. } => Err("native USB only".into()),
                        _ => Ok(()),
                    })
                    .and_then(|r| r.verify())
                } else {
                    recording::replay(file, accept).map(|_| ())
                };
                if !c.stopped() {
                    r?;
                }
            }
            Source::Usb(mode) => {
                #[cfg(windows)]
                {
                    c.stage.store(2, std::sync::atomic::Ordering::Release);
                    if let Some(path) = record {
                        let tmp = path.with_extension("partial");
                        let report = depthlab_usb::sdk::record_rapid(mode, &c, &tmp, submit)?;
                        println!("{report:?}");
                        report.verify()?;
                        std::fs::hard_link(&tmp, path)?;
                        std::fs::remove_file(tmp)?;
                    } else {
                        depthlab_usb::sdk::depth_preview(mode, &c, submit)?;
                    }
                }
                #[cfg(not(windows))]
                return Err(format!("{mode:?} requires Windows").into());
            }
        }
        Ok(())
    })();
    drop(tx);
    let processed = worker.join();
    acquired?;
    processed.map_err(|_| "GPU worker panic")??;
    let s = stats.lock().unwrap();
    let state = if paced {
        "Replay"
    } else if p.count == 0 && c.stopped() {
        "Cancelled"
    } else {
        "USB idle"
    };
    let dt = p
        .previous
        .map_or(0, |(_, t)| t.wrapping_sub(p.first_tick.unwrap_or(t)));
    let hz = if dt > 0 {
        10000. * (p.count - 1) as f64 / dt as f64
    } else {
        0.
    };
    let timing = c
        .first_cloud_ms
        .get()
        .map_or(String::new(), |ms| format!(" · trigger to pose {ms} ms"));
    let label = format!(
        "{state}{timing} · {hz:.2} Hz · {} pairs · {} color · {} queue drops · {} gaps · {} unmatched · peak {:.1} ms",
        p.count,
        p.texture,
        p.drops,
        p.gaps,
        p.unpaired + p.sides.iter().flatten().count(),
        s.peak_ms
    );
    println!("{} / {}", s.label(), label);
    Ok(label)
}
/// Reuse seven real lit pairs in RAM. No scanner calls or simulated geometry.
pub fn rate_test(root: &Path, path: &Path, start: usize) -> Result<()> {
    let frames = (start..start.checked_add(7).ok_or("index overflow")?)
        .map(|i| super::depth::planes(path, i))
        .collect::<Result<Vec<_>>>()?;
    for (hz, slopes) in [
        (40usize, true),
        (60, true),
        (75, true),
        (90, true),
        (120, true),
        (90, false),
    ] {
        let (tx, rx) = mpsc::sync_channel(3);
        let (ready, wait) = mpsc::channel();
        let stats = Shared::default();
        let s = stats.clone();
        let base = root.to_owned();
        let worker = thread::spawn(move || {
            process(&base, rx, s, ready, Arc::default(), slopes, hz == 40)
                .map_err(|e| e.to_string())
        });
        wait.recv()?;
        let mut p = Pairer::default();
        let t = Instant::now();
        for i in 0..hz * 3 {
            let deadline = t + Duration::from_secs_f64(i as f64 / hz as f64);
            thread::sleep(deadline.saturating_duration_since(Instant::now()));
            let plane = |data: &Vec<u8>| Plane {
                id: i as u32,
                tick: 0,
                data: data.clone(),
            };
            let (l, r) = &frames[i % frames.len()];
            p.enqueue(
                &tx,
                Pair {
                    at: Instant::now(),
                    left: plane(l),
                    right: plane(r),
                },
            )?;
        }
        drop(tx);
        worker.join().map_err(|_| "worker panic")??;
        let mut s = stats.lock().unwrap();
        s.times.sort_by(f32::total_cmp);
        if s.frames + p.drops != hz * 3 || s.good == 0 {
            return Err("rate test failed".into());
        }
        println!(
            "input {hz} Hz slopes={slopes}, processed {} dropped {} rate {:.2} median/p95 {:.2}/{:.2} ms",
            s.frames,
            p.drops,
            s.fps,
            s.times[s.frames / 2],
            s.times[s.frames * 95 / 100]
        );
    }
    Ok(())
}
pub fn audit(root: &Path, path: &Path) -> Result<()> {
    let stats = Shared::default();
    stats.lock().unwrap().far = 400.;
    run(
        root.to_owned(),
        Source::Replay(path.to_owned()),
        Arc::default(),
        stats.clone(),
        None,
    )?;
    let s = stats.lock().unwrap();
    if s.good == 0 {
        return Err("No usable depth".into());
    }
    println!(
        "last frame {} points {} Z {:.3}",
        s.id,
        s.latest.as_ref().unwrap().len(),
        s.median
    );
    Ok(())
}
fn write_trace(stats: &Stats, path: &Path) -> Result<()> {
    use std::io::Write;
    let mut out = std::io::BufWriter::new(std::fs::File::create_new(path)?);
    writeln!(out, "id,tick,points,median_z,processing_ms")?;
    for (&(id, tick, n, z), ms) in stats.trace.iter().zip(&stats.times) {
        writeln!(out, "{id},{tick},{n},{z:.4},{ms:.3}")?;
    }
    out.flush()?;
    Ok(())
}
pub struct Live {
    sweep: bool,
    control: Arc<DepthControl>,
    stats: Shared,
    job: Option<thread::JoinHandle<std::result::Result<String, String>>>,
    scene: Option<super::viewport::Scene>,
    status: String,
    source: String,
    dest: PathBuf,
}
impl Live {
    pub fn project(&self) -> Option<super::project::Project> {
        self.stats.lock().unwrap().project.clone()
    }
    pub fn start_with_guide(
        root: PathBuf,
        source: Source,
        sweep: bool,
        mut project: super::project::Project,
        key: bool,
        feedback: bool,
    ) -> Self {
        let stats = Shared::default();
        let control = Arc::<DepthControl>::default();
        let (c, s) = (control.clone(), stats.clone());
        let title = match &source {
            Source::Replay(_) => "Depth replay".to_owned(),
            Source::Usb(DepthMode::RapidFill) => "USB · IR + white".into(),
            Source::Usb(DepthMode::RapidShort) => "USB · 40 fps IR · 650".into(),
            Source::Usb(DepthMode::RapidInfrared) => "USB · 40 fps IR".into(),
            Source::Usb(m) => format!("USB · {m:?}"),
        };
        let dest = root.join("local").join(format!(
            "preview-{}",
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap_or_default()
                .as_millis()
        ));
        let rapid = matches!(
            source,
            Source::Usb(DepthMode::RapidShort | DepthMode::RapidInfrared | DepthMode::RapidFill)
        );
        {
            let mut s = stats.lock().unwrap();
            if rapid || matches!(source, Source::Replay(_)) {
                s.far = project.far;
            }
            s.rapid = rapid;
            control
                .key_start
                .store(key && rapid, std::sync::atomic::Ordering::Release);
            s.feedback = feedback && rapid;
        }
        let log = dest.with_extension("csv");
        let dest_mesh = dest.with_extension("ply");
        let path = match &source {
            Source::Replay(p) => p.clone(),
            _ => dest.with_extension("dlfr"),
        };
        let replay = matches!(source, Source::Replay(_));
        let job = thread::spawn(move || {
            let mut result = run(
                root.clone(),
                source,
                c.clone(),
                s.clone(),
                rapid.then_some(path.as_path()),
            )
            .map_err(|e| e.to_string())?;
            if rapid && let Err(e) = write_trace(&s.lock().unwrap(), &log) {
                result.push_str(&format!(" · CSV failed: {e}"));
            }
            if (rapid || replay) && !c.stopped() && path.exists() {
                s.lock().unwrap().building = true;
                if !project.takes.contains(&path) {
                    project.add(&path).map_err(|e| e.to_string())?;
                }
                let recipe = dest_mesh.with_extension("dlproj");
                project.save(&recipe).map_err(|e| e.to_string())?;
                s.lock().unwrap().project = Some(project.clone());
                match super::scan::build_project(&root, &project, &dest_mesh) {
                    Ok((msg, pts)) => {
                        result.push_str(&format!(" / {msg}"));
                        s.lock().unwrap().surface = Some(pts);
                    }
                    Err(e) => result.push_str(&format!(" / mesh error {e}")),
                }
            }
            Ok(result)
        });
        Self {
            sweep,
            control,
            stats,
            job: Some(job),
            scene: None,
            status: String::new(),
            source: title,
            dest,
        }
    }
    pub fn ui(&mut self, ui: &mut eframe::egui::Ui) -> bool {
        use eframe::egui::*;
        if self.job.as_ref().is_some_and(|j| j.is_finished()) {
            self.status = match self.job.take().unwrap().join() {
                Ok(Ok(v)) => v,
                Ok(Err(e)) => format!("Preview failed · {e}"),
                Err(_) => "Preview failed · check device before retry".into(),
            };
        }
        self.control.heartbeat();
        let active = self.job.is_some();
        let closing = ui.input(|i| i.viewport().close_requested());
        if active && closing {
            ui.ctx().send_viewport_cmd(ViewportCommand::CancelClose);
        }
        let mut back = false;
        ui.horizontal(|ui| {
            ui.heading(&self.source);
            let building = self.stats.lock().unwrap().building;
            if active && building {
                ui.label("Offline · Building mesh…");
            }
            if active {
                ui.ctx().request_repaint_after(Duration::from_millis(15));
                if !building
                    && (ui.button("Stop  ·  Esc").clicked()
                        || closing
                        || ui.input(|i| i.key_pressed(Key::Escape)))
                {
                    self.control.stop();
                }
                if self.control.stopped() {
                    ui.label("Stopping…");
                }
            } else {
                back = ui.button("Back to project").clicked();
            }
            if let Some((cpu, fan)) = self.control.cooling() {
                ui.label(format!(
                    "CPU {cpu} °C · peak {} °C   Fan target {fan}",
                    self.control.peak_cpu()
                ));
                let ms = self
                    .control
                    .ir_ack_ms
                    .load(std::sync::atomic::Ordering::Relaxed);
                if ms > 0 {
                    ui.label(format!("IR off ACK · {ms} ms"));
                }
            }
        });
        let (label, pts, id, z, held) = {
            let mut s = self.stats.lock().unwrap();
            (s.label(), s.latest.take(), s.id, s.median, s.held)
        };
        let stage = self
            .control
            .stage
            .load(std::sync::atomic::Ordering::Acquire);
        let preparing = active
            && self.source.starts_with("USB")
            && self.stats.lock().unwrap().rapid
            && stage < 4;
        let settling = active && stage == 5;
        if active
            && self
                .control
                .armed
                .load(std::sync::atomic::Ordering::Acquire)
        {
            ui.colored_label(super::MINT, "Ready · Tap Scan within 30 seconds");
        } else if preparing {
            ui.label(match stage {
                1 => "Preparing GPU and checking USB ownership…",
                2 => "Preparing scanner · lights off…",
                3 => "Measuring ambient baseline…",
                _ => "Preparing…",
            });
        } else if active && stage == 4 {
            let fill = self
                .control
                .fill_ack
                .load(std::sync::atomic::Ordering::Acquire);
            ui.colored_label(
                super::MINT,
                if self
                    .control
                    .optical_response
                    .load(std::sync::atomic::Ordering::Acquire)
                {
                    "IR + white · brightness rise on all three cameras"
                } else if fill {
                    "IR + white · commands acknowledged"
                } else {
                    "IR · command acknowledged"
                },
            );
        } else if settling {
            ui.label("Capture complete · checking shutdown and building surface…");
        }
        if active
            && self
                .control
                .active_ir
                .load(std::sync::atomic::Ordering::Acquire)
            && !self.control.paused()
            && (ui.button("Pause and save sweep · Space / Scan").clicked()
                || ui.input(|i| i.key_pressed(Key::Space)))
        {
            self.control.pause();
        }
        if self.control.paused() {
            ui.label("Pause requested · Wait for shutdown. Resume from the project panel.");
        }
        if self.sweep && active && !self.stats.lock().unwrap().building {
            let n = self.stats.lock().unwrap().frames;
            let cue = match n {
                0..=41 => "Hold still",
                42..=104 => "Slowly pull back 1–2 inches",
                105..=171 => "Return to start",
                _ => "Hold still until USB idle",
            };
            ui.label(RichText::new(cue).size(22.).strong().color(super::MINT));
        }
        ui.label(label);
        let tracking = self.stats.lock().unwrap().tracking.clone();
        if active
            && !preparing
            && !settling
            && !tracking.is_empty()
            && !self.stats.lock().unwrap().building
        {
            ui.label(tracking);
        }
        if !self.status.is_empty() {
            ui.label(&self.status);
        }
        if let Some(pts) = pts {
            if let Some(scene) = &mut self.scene
                && !(scene.points.len() < 10000 && pts.len() > 30000)
            {
                scene.replace(pts)
            } else {
                self.scene = Some(super::viewport::Scene::new(pts));
            }
        }
        if let Some(surface) = self.stats.lock().unwrap().surface.take() {
            self.scene = Some(surface);
        }
        if let Some(scene) = &mut self.scene {
            if scene.faces.is_empty() && !settling && !preparing {
                ui.colored_label(
                    if held { Color32::YELLOW } else { super::MINT },
                    format!(
                        "{}Frame {id}   /   median Z {z:.1} native units",
                        if held {
                            "Low texture · holding last cloud · "
                        } else {
                            ""
                        }
                    ),
                );
            }
            scene.ui(ui, &self.dest.with_extension(format!("{id}.ply")));
        } else if preparing || settling {
            ui.spinner();
        } else if held || !active {
            ui.label(if active {
                "Acquiring initial geometry · keep the target centered"
            } else {
                "No reliable depth. Check texture, lighting and distance."
            });
        } else {
            ui.spinner();
            ui.label("Preparing GPU and waiting for synchronized frames…");
        }
        back
    }
}
impl Drop for Live {
    fn drop(&mut self) {
        self.control.stop();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn slow_consumer_drops_without_blocking() {
        let (tx, rx) = mpsc::sync_channel(1);
        let side = || Plane {
            id: 0,
            tick: 0,
            data: vec![],
        };
        let pair = || Pair {
            left: side(),
            right: side(),
            at: Instant::now(),
        };
        let mut p = Pairer::default();
        p.enqueue(&tx, pair()).unwrap();
        p.enqueue(&tx, pair()).unwrap();
        assert_eq!(p.drops, 1);
        drop(rx);
        assert!(p.enqueue(&tx, pair()).is_err());
    }
    #[test]
    fn pairing_requires_id_and_tick() {
        let packet = vec![0; 1536 * 1264];
        let frame = |channel, id, ticks| Frame {
            channel,
            id,
            ticks,
            packet: &packet,
        };
        let mut p = Pairer::default();
        assert!(p.accept(frame(0, 7, 10)).unwrap().is_none());
        assert!(p.accept(frame(1, 7, 11)).unwrap().is_none());
        assert!(p.accept(frame(0, 8, 11)).unwrap().is_none());
        assert!(p.accept(frame(1, 8, 11)).unwrap().is_some());
        assert_eq!(p.unpaired, 2);
        p.accept(frame(0, 10, 1011)).unwrap();
        assert!(p.accept(frame(1, 10, 1011)).unwrap().is_some());
        assert_eq!(p.gaps, 1);
        assert!(
            p.accept(Frame {
                channel: 0,
                id: 11,
                ticks: 1511,
                packet: &[]
            })
            .is_err()
        );
    }
    #[test]
    fn cancel_before_any_device_access() {
        let c = DepthControl::default();
        assert_eq!(c.cooling(), None);
        c.stop();
        assert!(c.stopped());
        #[cfg(windows)]
        depthlab_usb::sdk::depth_preview(DepthMode::Infrared, &c, |_| panic!()).unwrap();
    }
}
