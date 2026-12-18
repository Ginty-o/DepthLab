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

#[path = "pressure.rs"]
pub mod pressure;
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
    ordinal: usize,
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
                ordinal: self.count - 1,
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
    stages: Vec<[Duration; 9]>,
    mirror: Option<std::fs::File>,
    burst: bool,
    recorded: bool,
    arrivals: Vec<(u32, Duration, bool)>,
    ui_time: Duration,
    ui_calls: usize,
    monitor: super::revisit::Monitor,
    detail_retry: bool,
    complete_replay: bool,
    recovery_experiment: bool,
    blackout: Option<std::ops::Range<usize>>,
    fusion: super::fusion::Feed,
    view: Option<depthlab_stereo::View>,
    trajectory: super::navigation::Track,
    hybrid: bool,
    auto: bool,
    quality: String,
    sampled: usize,
    markers: usize,
    corrected: usize,
    conflicts: usize,
    camera: Option<eframe::egui::ColorImage>,
    sensor_frames: [Option<super::sensors::Sample>; 3],
    show_sensors: bool,
    preview: Option<Arc<super::project::PreviewState>>,
    dense_preview: bool,
    keep_preview: bool,
    timed_seconds: Option<u32>,
    replay_start: usize,
    replay_end: usize,
    tracked: usize,
    lost: usize,
    returns: usize,
    project: Option<super::project::Project>,
    far: f32,
    rapid: bool,
    feedback: bool,
    cue_lost: bool,

    building: bool,
    started: Option<Instant>,
    started_detail: Option<Instant>,
    standard_progress: Option<(usize, usize, usize)>,
    mesh_failed: bool,
    detail_building: bool,
    detail_surface: Option<super::viewport::Scene>,
    detail_requested: bool,
    surface: Option<super::viewport::Scene>,
    tracking: String,
    name: String,
    frames: usize,
    good: usize,
    last_ms: f32,
    peak_ms: f32,
    times: Vec<f32>,
    trace: Vec<(u32, u32, usize, f32)>,
    live_trace: Vec<LiveSample>,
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
// Device IDs retain their slot across an isolated USB or worker drop.
// Direct timed takes may finish processing buffered pairs after lights-off.
fn timed_pair(first: u32, id: u32, seconds: u32, c: &DepthControl) -> bool {
    use std::sync::atomic::Ordering::Acquire;
    let slot = id.wrapping_sub(first);
    if !(35..35 + 40 * seconds).contains(&slot) || c.stopped() {
        return false;
    }
    c.active_ir.load(Acquire)
        || (c.stage.load(Acquire) == 5
            && !c.paused()
            && c.light_start.get().is_some()
            && c.optical_response.load(Acquire))
}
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
    let mut detail = stats
        .lock()
        .unwrap()
        .detail_retry
        .then(Preview::detailed)
        .transpose()?;
    let mut rescued = 0usize;
    stats.lock().unwrap().name = gpu.name.clone();
    let blank = vec![0; 1536 * 1263];
    gpu.compute(&m, &blank, &blank)?;
    println!("GPU and model ready_ms={}", prep.elapsed().as_millis());
    // Overlap CPU rectification of the next pair with current GPU readback.
    let model = m.clone();
    let (tx, prepared) = mpsc::sync_channel(1);
    let auto = stats.lock().unwrap().auto;
    let hybrid = stats.lock().unwrap().hybrid && track;
    let cpu = thread::spawn(move || -> std::result::Result<(), String> {
        let mut rectifier = depthlab_stereo::gpu::Rectifier::default();
        for pair in rx {
            let started = Instant::now();
            let dots = hybrid.then(|| {
                depthlab_stereo::markers::rapid(&model, &pair.left.data, &pair.right.data)
            });
            let secondary = dots.as_ref().map(|_| {
                depthlab_stereo::markers::oblique(&model, &pair.left.data, &pair.right.data)
            });
            let planes = rectifier
                .prepare(&model, &pair.left.data, &pair.right.data)
                .map_err(|e| e.to_string())?;
            if tx
                .send((
                    started,
                    Instant::now(),
                    pair.ordinal,
                    pair.at,
                    pair.left.id,
                    pair.left.tick,
                    planes,
                    dots,
                    secondary,
                ))
                .is_err()
            {
                break;
            }
        }
        Ok(())
    });
    let cached = stats.lock().unwrap().preview.take();
    let super::project::PreviewState {
        map,
        mut trajectory,
        mut tracker,
        mut coverage,
        far: old_far,
    } = cached.as_deref().cloned().unwrap_or_default();
    tracker.new_take();
    tracker.recovery_experiment = stats.lock().unwrap().recovery_experiment;
    if old_far != stats.lock().unwrap().far {
        coverage = Default::default();
    }
    trajectory.push(None);
    let far = stats.lock().unwrap().far;
    let rapid = stats.lock().unwrap().rapid;
    let monitor = stats.lock().unwrap().monitor.clone();
    let timed = stats.lock().unwrap().timed_seconds;
    let mut origin = None;
    let feed = stats.lock().unwrap().fusion.clone();
    let mut worker = (track && far > 0.).then(|| {
        super::fusion::Worker::start(
            m.clone(),
            feed.clone(),
            if old_far == far { map } else { None },
            stats.lock().unwrap().dense_preview,
        )
    });
    ready.send(())?;
    let blackout = stats.lock().unwrap().blackout.clone();
    let mut zero = super::zero::Zero::default();
    let mut previous = None;
    let mut first = None;
    let mut stable = 0;
    let mut misses = 0usize;
    let mut nav = depthlab_stereo::hybrid::navigate::Navigator::default();
    // The disposable display cache needs native intensity and confidence.
    // Keep one pending update and publish only the latest snapshot.
    let (show, display) = mpsc::sync_channel::<(_, Vec<_>)>(1);
    let snapshot = Arc::new(Mutex::new(None));
    let latest = snapshot.clone();
    let model = m.clone();
    let display_worker = thread::spawn(move || {
        let mut elapsed = Duration::ZERO;
        let mut count = 0;
        for (pose, cloud) in display {
            let start = Instant::now();
            let preview = coverage.observe(&model, pose, &cloud, far);
            if !preview.is_empty() {
                *latest.lock().unwrap() = Some(preview);
            }
            elapsed += start.elapsed();
            count += 1;
        }
        (coverage, count, elapsed)
    });
    let mut display_skipped = 0;
    let mut accepted = tracker.accepted;
    let mut lost = tracker.lost;

    // One in-flight result. GPU map waits no longer serialize the previous pose.
    // Only the pose worker advances the hardware progress watchdog.
    let model = m.clone();
    let (send, computed) = mpsc::sync_channel(1);
    let stereo = thread::spawn(move || -> std::result::Result<usize, String> {
        for (started, prepared_at, ordinal, at, id, tick, planes, dots, secondary) in prepared {
            let submitted = Instant::now();
            let mut transfer = Duration::ZERO;
            let mut pts = if blackout.as_ref().is_some_and(|r| r.contains(&ordinal)) {
                Vec::new()
            } else {
                gpu.borrowed(&model, &planes).map_err(|e| e.to_string())?
            };
            if (2500..4000).contains(&pts.len())
                && let Some(second) = detail.as_mut()
            {
                let more = second
                    .borrowed(&model, &planes)
                    .map_err(|e| e.to_string())?;
                transfer += second.transfer_and_compute;
                if super::scan::agrees(&model, &pts, &more) {
                    rescued += 1;
                    pts = more;
                }
            }
            let readback = Instant::now();

            if !blackout.as_ref().is_some_and(|r| r.contains(&ordinal)) {
                transfer += gpu.transfer_and_compute;
            }
            if send
                .send((
                    started,
                    prepared_at,
                    submitted,
                    readback,
                    transfer,
                    ordinal,
                    at,
                    id,
                    tick,
                    planes,
                    dots,
                    secondary,
                    pts,
                ))
                .is_err()
            {
                break;
            }
        }
        Ok(rescued)
    });
    for (
        started,
        prepared_at,
        submitted,
        readback,
        transfer,
        ordinal,
        at,
        id,
        tick,
        planes,
        dots,
        secondary,
        pts,
    ) in computed
    {
        let received = Instant::now();
        if rapid && (!hybrid || auto) && matches!(ordinal, 0 | 8 | 16 | 24 | 32) {
            zero.observe(ordinal, tick, &control.recent_motion());
        }
        let mut estimate = depthlab_stereo::hybrid::Estimate::default();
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
        let lit = if let Some(seconds) = timed {
            timed_pair(*origin.get_or_insert(id), id, seconds, &control)
        } else {
            !rapid
                || control.active_ir.load(std::sync::atomic::Ordering::Acquire)
                || (control.stage.load(std::sync::atomic::Ordering::Acquire) == 0 && {
                    let s = stats.lock().unwrap();
                    (s.replay_start..s.replay_end).contains(&ordinal)
                })
        };
        let preview = lit
            && control
                .preview_only
                .load(std::sync::atomic::Ordering::Acquire);
        if preview && median > 0. {
            accumulated = Some(pts.clone());
            status = "Live depth · tap Scan to start mapping".into();
        }
        let lit = lit && !preview;
        // Defer display work under load. Never skip pose estimation or change recording.
        let backlogged = at.elapsed() > Duration::from_millis(75);
        let mut solved = received;
        let mut pose = None;
        if track && lit && pts.len() >= 4000 && median > 0. {
            let cloud = depthlab_stereo::tracking::rectified(&m, &pts);
            let gyro = control.recent_motion();
            let from = previous.replace(tick);
            let mut fix = if hybrid && (!auto || nav.assist.locked()) {
                let hint = from.map_or([0.; 3], |t| {
                    if nav.assist.map().is_empty() {
                        super::scan::gyro_step(&gyro, t, tick)
                    } else {
                        depthlab_stereo::hybrid::rotation(&gyro, t, tick)
                            .map(Into::into)
                            .unwrap_or_default()
                    }
                });
                tracker.guided(&cloud, None, hint)
            } else {
                let spin = from.and_then(|t| zero.step(&gyro, t, tick));
                estimate.used_gyro = spin.is_some();
                tracker.natural(&cloud, &planes, m.baseline as f32, spin)
            };
            if hybrid {
                let sample = depthlab_stereo::hybrid::bridge::Sample {
                    tick,
                    geo: fix.as_ref().map(|f| (f.pose, f.rms)),
                    anchor: None,
                    dots: dots.clone().unwrap_or_default(),
                    extra: secondary.unwrap_or_default(),
                };
                (fix, estimate) = nav.step(
                    &mut tracker,
                    &cloud,
                    sample,
                    &gyro,
                    fix,
                    (&planes, m.baseline as f32),
                );
            }
            solved = Instant::now();
            status = match fix {
                Some(f) => {
                    stable += 1;
                    accepted += 1;
                    pose = Some(f.pose);
                    monitor.depth(tick, f.pose, &pts, tracker.constraint().0);
                    if (stable == 1 || accepted.is_multiple_of(if backlogged { 12 } else { 4 }))
                        && let Some(w) = worker.as_mut()
                    {
                        w.offer(f.pose, &pts, far);
                    }

                    if let Some(start) = control.scan_start.get() {
                        control
                            .first_cloud_ms
                            .get_or_init(|| start.elapsed().as_millis());
                    }
                    if far > 0.
                        && (stable == 1 || accepted.is_multiple_of(if backlogged { 12 } else { 3 }))
                        && show.try_send((f.pose, pts.clone())).is_err()
                    {
                        display_skipped += 1;
                    }
                    accumulated = snapshot.lock().unwrap().take();
                    format!(
                        "Tracking · {} frames · residual {:.2} · travel {:.1}",
                        accepted,
                        f.rms,
                        f.pose.translation.vector.norm()
                    )
                }
                None => {
                    lost += 1;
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
        if lit && track && tracker.accepted > 0 && (pts.len() < 4000 || median <= 0.) {
            if !hybrid || auto {
                let spin = previous.and_then(|t| zero.step(&control.recent_motion(), t, tick));
                if tracker.recovery_experiment && !hybrid && pts.len() >= 2500 && median > 0. {
                    tracker.sparse_hint(&depthlab_stereo::tracking::rectified(&m, &pts), spin)
                } else {
                    tracker.missing(spin);
                }
            } else {
                tracker.update(&[]);
            }
            lost += 1;
            if hybrid {
                estimate = nav
                    .assist
                    .update(tick, &[], None, &control.recent_motion(), 0.);
            }
            stable = 0;
            previous = (!hybrid || auto).then_some(tick);
            status = if tracker.failures >= 3 {
                "Tracking lost · return to the previous view"
            } else {
                "Depth weak · hold steady"
            }
            .into();
        }
        if lit
            && track
            && median > 0.
            && far > 0.
            && accumulated.is_none()
            && (tracker.accepted == 0 || tracker.failures >= 3)
        {
            accumulated = Some(pts.clone());
            status = if tracker.accepted == 0 {
                "Finding initial alignment · hold steady"
            } else {
                "Tracking lost · raw depth only · return to previous view"
            }
            .into();
        }
        if lit && track && far > 0. && median > far && status.starts_with("Tracking ·") {
            status.push_str(" · beyond far limit");
        }
        let mut camera = None;
        if lit && track {
            trajectory.push(pose);
            if !hybrid && id.is_multiple_of(if backlogged { 12 } else { 3 }) {
                camera = Some(super::navigation::camera(&m, &pts));
            }
        }
        if estimate.blocked {
            status = "Tracking lost · fusion paused · show more dots".into();
        } else if estimate.prediction.is_some() {
            status = "IMU prediction only · fusion paused".into();
        }
        if let Some(d) = dots.as_ref()
            && (lit || preview)
        {
            let mut img = super::navigation::camera(&m, &pts);
            let fill = super::navigation::annotate(&mut img, d, estimate.conflict);
            camera = Some(img);
            let mut s = stats.lock().unwrap();
            s.sampled += 1;
            s.markers += d.len();
            s.corrected += usize::from(estimate.obs.is_some());
            s.conflicts += usize::from(estimate.conflict);
            let (strength, axis) = tracker.constraint();
            let quality = if estimate.blocked {
                "paused · uncertain".to_owned()
            } else if estimate.measured.is_some() && estimate.obs.is_none() && estimate.count >= 3 {
                format!("{} mapped · short recovery", estimate.count)
            } else if estimate.count == 2 && pose.is_some() {
                "Depth + gyro · 2 corroborating markers".into()
            } else if estimate.count >= 3 && estimate.recovered && pose.is_some() {
                format!("{} mapped · recovery", estimate.count)
            } else if estimate.conflict {
                format!("{} matched · pose conflict", estimate.count)
            } else if estimate.count >= 5 {
                format!("{} matched · {:.2} mm RMS", estimate.count, estimate.rms)
            } else if preview {
                "preview".into()
            } else if pose.is_some() {
                "geometry".into()
            } else {
                "no lock".into()
            };
            let warning = if strength < 0.035 && !preview {
                format!(" · weak {}", ["X", "Y", "Z"][axis])
            } else {
                String::new()
            };
            s.quality = format!("{} dots · {quality}{warning} · fill {fill}%", d.len());
        }
        if lit && track {
            if pose.is_some() {
                misses = 0;
            } else if accepted > 0 {
                misses += 1;
            }
            if !hybrid && pose.is_some() && tracker.constraint().0 < 0.035 {
                status.push_str(&format!(
                    " · weak {} axis",
                    ["X", "Y", "Z"][tracker.constraint().1]
                ));
            }
        }
        let ms = at.elapsed().as_secs_f32() * 1000.;
        let mut s = stats.lock().unwrap();
        // Hold the last accepted camera on loss instead of jumping back to the origin.
        if pose.is_some() || preview || !track || (lit && s.view.is_none()) {
            s.view = Some(m.view(pose.unwrap_or_else(depthlab_stereo::tracking::Pose::identity)));
        }
        if lit && track {
            s.trajectory = trajectory.clone();
        }
        if camera.is_some() {
            s.camera = camera;
        }
        if stable == 1 && s.tracking.starts_with("Tracking lost") {
            s.returns += 1;
        }
        s.tracked = accepted;
        if misses == 1 {
            println!("miss start {id}");
        }
        if misses == 0 && lost > 0 && stable == 1 {
            println!("return {id}");
        }
        s.lost = lost;
        if !status.is_empty() {
            if misses >= 3 {
                s.cue_lost = true;
            }
            if s.feedback && (misses == 3 || (stable == 1 && s.cue_lost)) {
                #[cfg(windows)]
                {
                    #[link(name = "user32")]
                    unsafe extern "system" {
                        fn MessageBeep(sound: u32) -> i32;
                    }
                    // Standard asynchronous system cue, no volume or device changes.
                    unsafe {
                        MessageBeep(if misses > 0 { 48 } else { 64 });
                    }
                }
            }
            if stable == 1 {
                s.cue_lost = false;
            }
            s.tracking = status;
        }
        s.frames += 1;
        let end = Instant::now();
        s.stages.push([
            started - at,
            prepared_at - started,
            submitted - prepared_at,
            readback - submitted,
            transfer,
            received - readback,
            solved - received,
            end - solved,
            end - at,
        ]);
        s.times.push(ms);
        s.trace.push((id, tick, pts.len(), median));
        s.live_trace.push(LiveSample {
            active: lit && track,
            pose,
            matches: estimate.count,
            conflict: estimate.conflict,
            short: estimate.recovered && (2..5).contains(&estimate.count) && pose.is_some(),
            gyro: estimate.used_gyro,
            visual: estimate.visual,
        });
        s.last_ms = ms;
        s.peak_ms = s.peak_ms.max(ms);
        let t = first.get_or_insert_with(Instant::now);
        if s.frames > 1 {
            s.fps = (s.frames - 1) as f32 / t.elapsed().as_secs_f32();
        }
        s.held = median == 0.;
        if !s.held {
            if s.frames.is_multiple_of(40) {
                println!("frame {} points {} median Z {:.2}", id, pts.len(), median);
            }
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
    drop(show);
    let (coverage, displayed, elapsed) =
        display_worker.join().map_err(|_| "display worker panic")?;
    println!("coverage {displayed} skipped {display_skipped} time {elapsed:?}");
    let rescued = stereo.join().map_err(|_| "stereo worker panic")??;
    println!("weak pairs replaced by checked detailed stereo {rescued}");
    println!(
        "natural keys/features/flow/recoveries {:?}",
        tracker.visual_stats()
    );
    cpu.join().map_err(|_| "rectification worker panic")??;
    let map = worker.and_then(|w| {
        let skipped = w.skipped;
        let map = w.finish();
        let f = feed.lock().unwrap();
        println!(
            "live TSDF integrated {} skipped {} revisions {} triangles {} error {:?} withheld {}",
            f.frames, skipped, f.revisions, f.triangles, f.error, f.withheld
        );
        map
    });
    let mut s = stats.lock().unwrap();
    println!(
        "preview coarse/detail {:?} accepted {} lost {} returns {}",
        coverage.sizes(),
        s.tracked,
        s.lost,
        s.returns
    );
    if hybrid {
        println!(
            "hybrid sampled {} dots {} locks {} conflicts {} · {}",
            s.sampled, s.markers, s.corrected, s.conflicts, s.quality
        );
    }
    if stable > 0
        && let Some(last) = snapshot.lock().unwrap().take()
    {
        s.latest = Some(last);
    }
    if s.keep_preview && tracker.accepted > 0 && !control.stopped() {
        s.preview = Some(Arc::new(super::project::PreviewState {
            map,
            trajectory,
            tracker,
            coverage,
            far,
        }));
    }
    Ok(())
}
fn run(
    root: PathBuf,
    source: Source,
    c: Arc<DepthControl>,
    stats: Shared,
    record: Option<&Path>,
) -> Result<String> {
    let preparation = Instant::now();
    let session = if let Source::Replay(path) = &source {
        use std::io::Read;
        let mut header = [0; 9];
        std::fs::File::open(path)?.read_exact(&mut header)?;
        (&header[..8] == b"DLFR0002").then_some(header[8])
    } else {
        None
    };
    if matches!(session, Some(3..=5))
        && let Source::Replay(path) = &source
    {
        let report = depthlab_usb::session::replay(std::fs::File::open(path)?, |_, _| Ok(()))?;
        report.verify()?;
        let mut s = stats.lock().unwrap();
        s.rapid = true;
        s.replay_start = report.mapping_start() as usize;
        s.replay_end = report.mapping_end() as usize;
    }
    // Permit transient scheduling bursts. USB still uses nonblocking enqueue.
    let complete = matches!(source, Source::Replay(_)) && stats.lock().unwrap().complete_replay;
    let (tx, rx) = mpsc::sync_channel(if complete { 2 } else { 32 });
    let (ready, wait) = mpsc::channel();
    let control = c.clone();
    let (monitor, job) = if stats.lock().unwrap().rapid {
        let state = stats.lock().unwrap();
        let (watch, job) = super::revisit::Monitor::start(
            Arc::new(super::depth::model(&root)?),
            state.fusion.clone(),
            state.far,
        );
        drop(state);
        stats.lock().unwrap().monitor = watch.clone();
        (watch, Some(job))
    } else {
        (Default::default(), None)
    };
    let worker_stats = stats.clone();
    let base = root.clone();
    let worker = thread::spawn(move || {
        process(&base, rx, worker_stats, ready, control, true, true).map_err(|e| e.to_string())
    });
    let mut p = Pairer {
        rapid: matches!(
            source,
            Source::Usb(DepthMode::RapidInfrared | DepthMode::RapidShort | DepthMode::RapidFill(_))
        ) || matches!(session, Some(3..=5)),
        ..Default::default()
    };
    let mut start = None;
    let paced = matches!(source, Source::Replay(_));
    let mut arrivals = Vec::new();
    let mut arrival_start = None;
    let recorded = paced && stats.lock().unwrap().recorded;
    let burst = paced && stats.lock().unwrap().burst;
    let show_sensors = stats.lock().unwrap().show_sensors;
    let mut submit = |f: Frame<'_>| -> Result<()> {
        if f.channel == 2 {
            monitor.color(f.ticks, f.packet);
            if show_sensors && let Some(luma) = f.packet.get(64..64 + 1920 * 1200) {
                let data = super::sensors::Sample::from_plane(luma, 1920);
                if let Ok(mut s) = stats.try_lock() {
                    s.sensor_frames[2] = data;
                }
            }
        }
        if let Some(mut pair) = p.accept(f)? {
            if show_sensors && pair.ordinal.is_multiple_of(8) {
                let [l, r] = [&pair.left, &pair.right]
                    .map(|p| super::sensors::Sample::from_plane(&p.data, 1536));
                if let Ok(mut s) = stats.try_lock() {
                    s.sensor_frames[0] = l;
                    s.sensor_frames[1] = r;
                }
            }
            if !paced && c.active_ir.load(std::sync::atomic::Ordering::Acquire) {
                c.exposure
                    .observe(&pair.left.data, &pair.right.data, p.count as u64);
            }
            if let Some(trigger) = c.scan_start.get() {
                c.first_pair_ms
                    .get_or_init(|| trigger.elapsed().as_millis());
            }
            if complete {
                pair.at = Instant::now();
                return tx.send(pair).map_err(|_| "GPU worker stopped".into());
            }
            if paced && !recorded {
                let deadline = *start.get_or_insert_with(Instant::now)
                    + Duration::from_millis(
                        (if burst {
                            (p.count - 1) / 8 * 8
                        } else {
                            p.count - 1
                        }) as u64
                            * if p.rapid { 25 } else { 50 },
                    );
                thread::sleep(deadline.saturating_duration_since(Instant::now()));
                pair.at = Instant::now();
            }
            let id = pair.left.id;
            let dt = pair
                .at
                .duration_since(*arrival_start.get_or_insert(pair.at));
            let drops = p.drops;
            p.enqueue(&tx, pair)?;
            arrivals.push((id, dt, p.drops != drops));
        }
        Ok(())
    };
    let acquired = (|| -> Result<()> {
        #[cfg(windows)]
        if !paced {
            c.stage.store(1, std::sync::atomic::Ordering::Release);
            if let Source::Usb(mode) = source {
                super::capture::guard_output(
                    &root,
                    if mode.session_seconds() == 0 {
                        // Budget the requested mapping time plus controls and shutdown.
                        c.stop_after_secs
                            .load(std::sync::atomic::Ordering::Acquire)
                            .saturating_add(2)
                            .max(32)
                    } else {
                        mode.session_seconds()
                    },
                    record.and_then(Path::parent).unwrap_or(&root),
                )?;
            }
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
                    let mut io = pressure::Mirror {
                        input: file,
                        scratch: stats.lock().unwrap().mirror.take(),
                        bytes: 0,
                        write_time: Duration::ZERO,
                    };
                    let mut clock = None;
                    let report = session::replay(&mut io, |us, e| {
                        if recorded {
                            let (start, base) = *clock.get_or_insert((Instant::now(), us));
                            let target = Duration::from_micros(us.saturating_sub(base));
                            let delay = target.saturating_sub(start.elapsed());
                            if delay > Duration::from_secs(2) {
                                return Err("unexpected capture pause".into());
                            }
                            thread::sleep(delay);
                        }
                        match e {
                            Event::Usb(f) => accept(f),
                            Event::Motion(m) => {
                                c.push_motion(m.ticks, [m.axes[3], m.axes[4], m.axes[5]]);
                                Ok(())
                            }
                            Event::Jpeg { .. } => Err("native USB only".into()),
                            _ => Ok(()),
                        }
                    })
                    .and_then(|r| r.verify());
                    if let Some(f) = io.scratch {
                        f.sync_all()?;
                        println!("mirrored {} bytes writes {:?}", io.bytes, io.write_time);
                    }
                    report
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
    stats.lock().unwrap().arrivals = arrivals;
    let processed = worker.join();
    drop(monitor);
    stats.lock().unwrap().monitor = Default::default();
    if let Some(job) = job {
        job.join().map_err(|_| "revisit worker panic")?;
    }
    acquired?;
    processed.map_err(|_| "GPU worker panic")??;
    let s = stats.lock().unwrap();
    let state = if complete {
        "Unpaced full replay"
    } else if paced {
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
    let mut timing = String::new();
    if let Some(ready) = c.ready_at.get() {
        timing.push_str(&format!(
            " · prepared {} ms",
            ready.duration_since(preparation).as_millis()
        ));
    }
    if let Some(first) = c.first_pair_ms.get() {
        timing.push_str(&format!(" · trigger to pair {first} ms"));
    }
    if let (Some(light), Some(trigger)) = (c.light_start.get(), c.scan_start.get()) {
        timing.push_str(&format!(
            " · lights {} ms",
            light.duration_since(*trigger).as_millis()
        ));
    }
    timing += &c
        .first_cloud_ms
        .get()
        .map_or(String::new(), |ms| format!(" · trigger to pose {ms} ms"));
    if let (Some(mapping), Some(trigger), Some(first)) = (
        c.mapping_at.get(),
        c.scan_start.get(),
        c.first_cloud_ms.get(),
    ) {
        timing.push_str(&format!(
            " · map to pose {} ms",
            first.saturating_sub(mapping.duration_since(*trigger).as_millis())
        ));
    }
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
    if let Some(path) = record
        && let Ok(mut log) = std::fs::File::create_new(path.with_extension("timing.txt"))
    {
        use std::io::Write;
        if let Err(e) = pressure::write(&s, path) {
            eprintln!("performance log: {e}");
        }
        let _ = writeln!(
            log,
            "{label} · tracked {} · lost {} · returns {}",
            s.tracked, s.lost, s.returns
        );
    }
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
                    ordinal: 0,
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
/// Exercise the same paced worker as live capture, without hardware or storage writes.
/// Bounce over lit frames, blank three consecutive frames at 5, 15 and 25 seconds.
pub fn stress(root: &Path, path: &Path, dense: bool) -> Result<()> {
    use depthlab_usb::session::{self, Event};
    let mut pairs = Pairer {
        rapid: true,
        ..Default::default()
    };
    let mut frames = Vec::new();
    let report = session::replay(std::fs::File::open(path)?, |_, ev| {
        if let Event::Usb(f) = ev
            && let Some(pair) = pairs.accept(f)?
            && (48..=175).contains(&pairs.count)
        {
            frames.push(pair);
        }
        Ok(())
    })?;
    report.verify()?;
    if !report.link.is_some_and(session::Link::rapid)
        || report.mapping_end() < 180
        || frames.len() != 128
    {
        return Err("need four seconds of Rapid stereo".into());
    }
    let stats = Shared::default();
    stats.lock().unwrap().far = 550.;
    stats.lock().unwrap().dense_preview = dense;
    let (tx, rx) = mpsc::sync_channel(3);
    let (ready, wait) = mpsc::channel();
    let s = stats.clone();
    let base = root.to_owned();
    let worker = thread::spawn(move || {
        process(&base, rx, s, ready, Arc::default(), true, true).map_err(|e| e.to_string())
    });
    wait.recv()?;
    let start = Instant::now();
    for i in 0..1200u32 {
        let n = i as usize % 254;
        let f = &frames[n.min(254 - n)];
        let plane = |p: &Plane| Plane {
            id: i,
            tick: i * 250,
            data: if (200..203).contains(&(i % 400)) {
                vec![0; p.data.len()]
            } else {
                p.data.clone()
            },
        };
        let (left, right) = (plane(&f.left), plane(&f.right));
        thread::sleep(
            (start + Duration::from_millis(i as u64 * 25))
                .saturating_duration_since(Instant::now()),
        );
        pairs.enqueue(
            &tx,
            Pair {
                ordinal: i as usize,
                left,
                right,
                at: Instant::now(),
            },
        )?;
    }
    drop(tx);
    worker.join().map_err(|_| "worker panic")??;
    let mut s = stats.lock().unwrap();
    s.times.sort_by(f32::total_cmp);
    println!(
        "30s real-pair stress · {} processed · {} dropped · {} tracked · {} lost · {} recoveries · p95 {:.2} ms",
        s.frames,
        pairs.drops,
        s.tracked,
        s.lost,
        s.returns,
        s.times[s.frames * 95 / 100]
    );
    if s.frames != 1200 || s.returns != 3 || s.lost != 9 || s.tracked != 1190 {
        return Err("stress criteria missed".into());
    }
    Ok(())
}
pub fn audit(root: &Path, path: &Path, hybrid: bool, output: Option<&Path>) -> Result<()> {
    audit_range(
        root,
        path,
        hybrid,
        output,
        None,
        false,
        (false, false, false),
    )
}
pub fn audit_range(
    root: &Path,
    path: &Path,
    hybrid: bool,
    output: Option<&Path>,
    gap: Option<std::ops::Range<usize>>,
    auto: bool,
    (complete, recovery, detail): (bool, bool, bool),
) -> Result<()> {
    if gap.as_ref().is_some_and(|r| r.is_empty()) {
        return Err("empty blackout".into());
    }
    let stats = Shared::default();
    stats.lock().unwrap().complete_replay = complete;
    stats.lock().unwrap().detail_retry = detail;
    stats.lock().unwrap().recovery_experiment = recovery;
    stats.lock().unwrap().blackout = gap;
    stats.lock().unwrap().auto = auto;
    stats.lock().unwrap().hybrid = hybrid;
    stats.lock().unwrap().far = 550.;
    run(
        root.to_owned(),
        Source::Replay(path.to_owned()),
        Arc::default(),
        stats.clone(),
        None,
    )?;
    let s = stats.lock().unwrap();
    if let Some(path) = output {
        write_trace(&s, path)?;
        if let Some(scene) = s.fusion.lock().unwrap().corrected.as_ref() {
            let mesh = depthlab_stereo::tracking::Mesh {
                vertices: scene.points.iter().map(|p| p.xyz.into()).collect(),
                faces: scene.faces.clone(),
            };
            mesh.save(&path.with_extension("snapshot.ply"))?;
        }
    }
    if let Some(mut scene) = s.fusion.lock().unwrap().surface.take()
        && let Some(view) = s.view
    {
        if let Some(path) = output {
            let mesh = depthlab_stereo::tracking::Mesh {
                vertices: scene.points.iter().map(|p| p.xyz.into()).collect(),
                faces: scene.faces.clone(),
            };
            mesh.save(&path.with_extension("preview.ply"))?;
        }
        scene.scanner_view(view);
        let mut times = Vec::new();
        for _ in 0..30 {
            let start = Instant::now();
            std::hint::black_box(scene.render(960, 540));
            times.push(start.elapsed().as_secs_f32() * 1000.);
        }
        times.sort_by(f32::total_cmp);
        println!(
            "CPU raster 960x540 median {:.2} p95 {:.2} ms",
            times[15], times[28]
        );
    }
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
struct LiveSample {
    active: bool,
    pose: Option<depthlab_stereo::tracking::Pose>,
    matches: usize,
    conflict: bool,
    short: bool,
    gyro: bool,
    visual: bool,
}
fn write_trace(stats: &Stats, path: &Path) -> Result<()> {
    use std::io::Write;
    let mut out = std::io::BufWriter::new(std::fs::File::create_new(path)?);
    writeln!(
        out,
        "id,tick,points,median_z,processing_ms,active,matches,conflict,short,gyro,tx,ty,tz,qx,qy,qz,qw,visual"
    )?;
    for ((&(id, tick, n, z), ms), f) in stats.trace.iter().zip(&stats.times).zip(&stats.live_trace)
    {
        write!(
            out,
            "{id},{tick},{n},{z:.4},{ms:.3},{},{},{},{},{},",
            f.active, f.matches, f.conflict, f.short, f.gyro
        )?;
        if let Some(p) = f.pose {
            let t = p.translation.vector;
            let q = p.rotation.quaternion();
            writeln!(
                out,
                "{},{},{},{},{},{},{},{}",
                t.x, t.y, t.z, q.i, q.j, q.k, q.w, f.visual
            )?;
        } else {
            writeln!(out, ",,,,,,,false")?;
        }
    }
    out.flush()?;
    Ok(())
}
#[derive(Default, PartialEq, Clone, Copy)]
pub enum DetailGuide {
    #[default]
    Standard,
    Shift,
    Arc,
}
impl DetailGuide {
    fn cue(self, second: u32) -> Option<&'static str> {
        use DetailGuide::*;
        Some(match (self, second) {
            (Standard, _) => return None,
            (_, 0..=4) => "Hold still · keep all four corners in view",
            (Shift, 5..=9) => "Slide RIGHT slowly · 12 mm (½ inch)",
            (Shift, 10..=14) => "Slide LEFT back to center",
            (Shift, 15..=19) => "Slide UP slowly · 12 mm (½ inch)",
            (Shift, 20..=24) => "Slide DOWN back to center",
            (Arc, 5..=12) => "Small slow circle · 1 inch across",
            (Arc, 13..=18) => "Arc left 1 inch · aim at center",
            (Arc, 19..=24) => "Arc right past center 1 inch",
            _ => "Return to start and hold",
        })
    }
}
// Cues are display-only. Never stop the tracker or restart the optical session.
fn continuous_cue(second: u64, deadline: u64) -> &'static str {
    if deadline > 0 && deadline.saturating_sub(second) <= 5 {
        return "Return to start and hold";
    }
    let guide = if second % 60 < 30 {
        DetailGuide::Shift
    } else {
        DetailGuide::Arc
    };
    guide.cue((second % 30) as u32).unwrap()
}
#[test]
fn continuous_cues_do_not_end_at_thirty_seconds() {
    for at in [5, 65, 3605] {
        assert!(continuous_cue(at, 0).contains("RIGHT"));
        assert!(continuous_cue(at + 30, 0).contains("circle"));
    }
    assert!(continuous_cue(35, 39).contains("Return"));
    assert!(continuous_cue(119, 120).contains("Return"));
}
#[test]
fn detail_guides_are_bounded() {
    use DetailGuide::*;
    for guide in [Arc, Shift] {
        assert!(guide.cue(4).unwrap().starts_with("Hold"));
        assert!(guide.cue(25).unwrap().starts_with("Return"));
        assert_ne!(guide.cue(5), guide.cue(15));
    }
    assert!(Standard.cue(5).is_none());
}
pub struct Options {
    pub detail: bool,
    pub playback_only: bool,
    pub dir: PathBuf,
    pub key: bool,
    pub feedback: bool,
    pub lead: bool,
    pub timer: u64,
}
pub struct Live {
    pub detail_guide: DetailGuide,
    crop: Option<super::fine_panel::Panel>,
    fused: Option<super::viewport::Scene>,
    inset: Option<eframe::egui::TextureHandle>,
    sensors: super::sensors::Panel,
    use_fused: bool,
    corrected: Option<super::viewport::Scene>,
    show_corrected: bool,
    isolation: String,
    limit: u64,
    sweep: bool,
    control: Arc<DepthControl>,
    stats: Shared,
    job: Option<thread::JoinHandle<std::result::Result<String, String>>>,
    scene: Option<super::viewport::Scene>,
    status: String,
    source: String,
    dest: PathBuf,
    progress: Option<super::processing::Progress>,
    requests: super::processing::Requests,
    since: Instant,
    failed: bool,
    offline: bool,
    other_mesh: Option<super::viewport::Scene>,
    showing_detail: bool,
}
fn phase(
    control: &DepthControl,
    stats: &Stats,
    requests: &super::processing::Requests,
    running: bool,
    offline: bool,
    failed: bool,
) -> &'static str {
    use std::sync::atomic::Ordering::Acquire;
    if !running {
        if requests.cancelled() && failed {
            return "Cancelled";
        }
        if failed {
            return "Check log";
        }
        if control.stopped() {
            return "Cancelled";
        }
        if control.paused() && stats.project.is_some() && !stats.building {
            return "Paused";
        }
        return "Complete";
    }
    if stats.building {
        return if requests.cancelled() {
            "Cancelling"
        } else {
            "Processing"
        };
    }
    if offline {
        return "Replay";
    }
    if control.stage.load(Acquire) == 5 || control.paused() || control.stopped() {
        return "Stopping";
    }
    if control.armed.load(Acquire) {
        return "Ready";
    }
    if control.active_ir.load(Acquire) && !control.preview_only.load(Acquire) {
        return "Scanning";
    }
    if control.stage.load(Acquire) == 4 {
        return "Preview";
    }
    "Preparing"
}
impl Live {
    pub fn destination(&self) -> &std::path::Path {
        &self.dest
    }
    pub fn source_label(&self) -> &str {
        &self.source
    }
    pub fn running(&self) -> bool {
        self.job.is_some()
    }
    pub fn can_browse(&self) -> bool {
        !self.running() || self.stats.lock().unwrap().building
    }
    pub fn poll(&mut self) {
        if self.job.as_ref().is_some_and(|j| j.is_finished()) {
            let result = self.job.take().unwrap().join();
            self.failed = !matches!(result, Ok(Ok(_))) || self.stats.lock().unwrap().mesh_failed;
            self.status = match result {
                Ok(Ok(v)) => v,
                Ok(Err(e)) => format!("{} failed / {e}", self.source),
                Err(_) => "Worker stopped unexpectedly. Check device before retry.".into(),
            };
            if self.dest.with_extension("dlproj").is_file() {
                use std::io::Write;
                if let Ok(mut f) =
                    std::fs::File::create_new(self.dest.with_extension("history.txt"))
                {
                    let _ = writeln!(
                        f,
                        "{} / {} / {} s\n{}",
                        self.state(),
                        self.source,
                        self.since.elapsed().as_secs(),
                        self.status
                    );
                }
            }
        }
    }
    pub fn state(&self) -> &'static str {
        let state = self.stats.lock().unwrap();
        phase(
            &self.control,
            &state,
            &self.requests,
            self.running(),
            self.offline,
            self.failed,
        )
    }
    pub fn project(&self) -> Option<super::project::Project> {
        self.stats.lock().unwrap().project.clone()
    }
    pub fn start_with_guide(
        root: PathBuf,
        source: Source,
        sweep: bool,
        project: super::project::Project,
        key: bool,
        feedback: bool,
        lead: bool,
    ) -> Self {
        let dir = match &source {
            Source::Replay(p) => p.parent().map(Path::to_owned),
            _ => None,
        }
        .unwrap_or_else(|| root.join("local"));
        Self::start_in(
            root,
            source,
            sweep,
            project,
            Options {
                playback_only: false,
                detail: false,
                key,
                feedback,
                lead,
                dir,
                timer: 0,
            },
        )
    }
    pub fn start_in(
        root: PathBuf,
        source: Source,
        sweep: bool,
        mut project: super::project::Project,
        Options {
            playback_only,
            detail,
            key,
            feedback,
            lead,
            dir,
            timer,
        }: Options,
    ) -> Self {
        let stats = Shared::default();
        let control = Arc::<DepthControl>::default();
        control
            .stop_after_secs
            .store(timer, std::sync::atomic::Ordering::Release);
        control
            .preview_only
            .store(lead, std::sync::atomic::Ordering::Release);
        let (c, s) = (control.clone(), stats.clone());
        let limit = match &source {
            Source::Usb(m) => m.session_seconds().saturating_sub(2),
            _ => 0,
        };
        let title = match &source {
            Source::Replay(p) if project.takes.contains(p) => "Offline rebuild".into(),
            Source::Replay(_) => "Depth replay".to_owned(),
            Source::Usb(DepthMode::RapidFill(_)) => "USB · IR + white".into(),
            Source::Usb(DepthMode::RapidShort) => "USB · 40 fps IR · 650".into(),
            Source::Usb(DepthMode::RapidInfrared) => "USB · 40 fps IR".into(),
            Source::Usb(m) => format!("USB · {m:?}"),
        };
        let dest = dir.join(format!(
            "preview-{}",
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap_or_default()
                .as_millis()
        ));
        let rapid = matches!(
            source,
            Source::Usb(DepthMode::RapidShort | DepthMode::RapidInfrared | DepthMode::RapidFill(_))
        );
        {
            let mut s = stats.lock().unwrap();
            s.detail_requested = detail;
            s.show_sensors = true;
            s.hybrid = project.hybrid;
            s.recovery_experiment = project.recovery && !project.hybrid;
            s.auto = project.auto;
            s.dense_preview = project.dense_preview;
            if rapid || matches!(source, Source::Replay(_)) {
                s.far = project.far;
            }
            if matches!(source, Source::Usb(DepthMode::RapidFill(_))) {
                control.exposure.enable();
                s.preview = project.preview.take();
                s.keep_preview = true;
                s.timed_seconds = (!lead && limit > 0).then_some(limit as u32);
            }
            s.rapid = rapid;
            s.detail_retry = (rapid || matches!(source, Source::Replay(_))) && !s.hybrid;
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
        let requests = super::processing::Requests::default();
        let r = requests.clone();
        let job = thread::spawn(move || {
            let finish_only = replay && project.takes.contains(&path);
            let mut result = if finish_only {
                "Offline rebuild".to_owned()
            } else {
                run(
                    root.clone(),
                    source,
                    c.clone(),
                    s.clone(),
                    rapid.then_some(path.as_path()),
                )
                .map_err(|e| e.to_string())?
            };
            if rapid
                && c.exposure.status().is_some()
                && let Err(e) =
                    std::fs::write(path.with_extension("exposure.csv"), c.exposure.log())
            {
                result.push_str(&format!(" / Exposure log unavailable {e}"));
            }
            if rapid && let Err(e) = write_trace(&s.lock().unwrap(), &log) {
                result.push_str(&format!(" · CSV failed: {e}"));
            }
            if lead && c.preview_only.load(std::sync::atomic::Ordering::Acquire) && !c.stopped() {
                return Ok(format!("{result} · preview saved, no mapping requested"));
            }
            if replay && playback_only {
                return Ok(result);
            }
            if (rapid || replay) && !c.stopped() && path.exists() {
                let full = detail
                    && !r.pause.load(std::sync::atomic::Ordering::Acquire)
                    && (rapid || finish_only)
                    && !project.hybrid
                    && !project.auto
                    && !c.disk_stop.load(std::sync::atomic::Ordering::Acquire)
                    && (project.takes.is_empty() || (finish_only && project.takes.len() == 1));
                {
                    let mut state = s.lock().unwrap();
                    state.building = !c.paused() || full;
                    state.started = Some(Instant::now());
                    state.detail_requested = full;
                }
                if !project.takes.contains(&path) {
                    project.add(&path).map_err(|e| e.to_string())?;
                    project.preview = s.lock().unwrap().preview.take();
                }
                let recipe = dest_mesh.with_extension("dlproj");
                project.save(&recipe).map_err(|e| e.to_string())?;
                s.lock().unwrap().project = Some(project.clone());
                if c.paused() && !full {
                    return Ok(format!(
                        "{result} · Saved. Resume near this view or Finish to mesh.{}",
                        if c.disk_stop.load(std::sync::atomic::Ordering::Acquire) {
                            " Low disk space or space query failed."
                        } else {
                            ""
                        }
                    ));
                }
                match super::scan::build_project(&root, &project, &dest_mesh, |take, n, total| {
                    s.lock().unwrap().standard_progress = Some((take, n, total));
                    r.checkpoint()
                }) {
                    Ok((msg, pts)) => {
                        result.push_str(&format!(" / {msg}"));
                        s.lock().unwrap().surface = Some(pts);
                        if full {
                            {
                                let mut state = s.lock().unwrap();
                                state.detail_building = true;
                                state.started_detail = Some(Instant::now());
                            }
                            let out = dest_mesh.with_extension("detail");
                            match super::detail::controlled(
                                &root,
                                &path,
                                &dest_mesh.with_extension("poses.csv"),
                                &out,
                                0.38,
                                &r.cancel,
                            ) {
                                Ok(mesh) => {
                                    let mut scene = super::scan::render(mesh);
                                    if let Ok(model) = super::depth::model(&root) {
                                        scene.scanner_view(
                                            model.view(depthlab_stereo::tracking::Pose::identity()),
                                        );
                                    }
                                    {
                                        let mut state = s.lock().unwrap();
                                        state.detail_surface = Some(scene);
                                    }
                                    result.push_str(&format!(
                                        " / Detail saved {}",
                                        out.join("scene.ply").display()
                                    ));
                                }
                                Err(e) => {
                                    s.lock().unwrap().mesh_failed = true;
                                    result.push_str(&format!(" / Standard mesh retained. {e}"))
                                }
                            }
                        }
                    }
                    Err(e) => {
                        s.lock().unwrap().mesh_failed = true;
                        result.push_str(&format!(" / mesh error {e}"));
                    }
                }
            }
            Ok(result)
        });
        Self {
            use_fused: true,
            corrected: None,
            show_corrected: false,
            isolation: String::new(),
            crop: None,
            fused: None,
            inset: None,
            sensors: Default::default(),
            limit,
            sweep,
            progress: None,
            requests,
            since: Instant::now(),
            failed: false,
            offline: replay,
            other_mesh: None,
            showing_detail: false,
            detail_guide: DetailGuide::Standard,
            control,
            stats,
            job: Some(job),
            scene: None,
            status: String::new(),
            source: title,
            dest,
        }
    }
    pub fn ui(&mut self, ui: &mut eframe::egui::Ui, root: &std::path::Path) -> bool {
        if let Some(panel) = &mut self.crop {
            if panel.ui(ui, root) {
                self.crop = None;
            }
            return false;
        }
        use eframe::egui::*;
        self.poll();
        self.control.heartbeat();
        let active = self.job.is_some();
        let closing = ui.input(|i| i.viewport().close_requested());
        if active && closing {
            ui.ctx().send_viewport_cmd(ViewportCommand::CancelClose);
        }
        let mut back = false;
        let (building, requested, detail, dense) = {
            let s = self.stats.lock().unwrap();
            (
                s.building,
                s.detail_requested,
                s.detail_building,
                s.dense_preview,
            )
        };
        if active && building {
            let (standard, start, started_detail) = {
                let s = self.stats.lock().unwrap();
                (s.standard_progress, s.started, s.started_detail)
            };
            let progress = self.progress.get_or_insert_with(Default::default);
            progress.set_times(start, started_detail);
            progress.ui(ui, &self.dest, &self.requests, detail, requested, standard);
        }
        ui.horizontal_wrapped(|ui| {
            if !building || !active {
                ui.heading(&self.source);
            }
            if active {
                ui.ctx().request_repaint_after(Duration::from_millis(15));
                if !building
                    && self
                        .control
                        .stage
                        .load(std::sync::atomic::Ordering::Acquire)
                        != 5
                    && (ui
                        .button(if self.offline {
                            "End replay / Esc"
                        } else {
                            "Cancel take / Esc"
                        })
                        .clicked()
                        || closing
                        || ui.input(|i| i.key_pressed(Key::Escape)))
                {
                    self.control.stop();
                }
                if self.control.stopped() {
                    ui.label("Stopping…");
                }
            } else {
                back = ui
                    .button(if self.control.paused() && self.project().is_some() {
                        "Back to resume or finish"
                    } else {
                        "Back to project"
                    })
                    .clicked();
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
                    ui.label(format!("Lights off ACK · {ms} ms"));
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
        let settling = active && !building && stage == 5;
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
            if let Some(start) = self.control.light_start.get() {
                let t = start.elapsed().as_secs_f32();
                if self.sweep && self.limit == 30 {
                    let cue = self
                        .detail_guide
                        .cue(t as u32)
                        .unwrap_or_else(|| match t as u32 {
                            0..=2 => "Hold still",
                            3..=9 => "Slide sideways 4–6 inches",
                            10..=16 => "Slowly arc around the object",
                            17..=22 => "Move closer, then back",
                            23..=27
                                if {
                                    let s = self.stats.lock().unwrap();
                                    s.hybrid && !s.auto
                                } =>
                            {
                                "Pan to hide a few dots, then return"
                            }
                            23..=27 => "Pan slightly, keep a corner in view, then return",
                            _ => "Return to start and hold",
                        });
                    ui.label(RichText::new(cue).size(22.).strong().color(super::MINT));
                }
                if self.limit == 0 {
                    use std::sync::atomic::Ordering::Acquire;
                    let deadline = self.control.stop_after_secs.load(Acquire);
                    if self.sweep {
                        let cue = continuous_cue(t as u64, deadline);
                        ui.label(RichText::new(cue).size(22.).strong().color(super::MINT));
                    }
                    let end = if deadline > 0 {
                        format!(" / {:02}:{:02}", deadline / 60, deadline % 60)
                    } else {
                        String::new()
                    };
                    let free = self.control.free_bytes.load(Acquire) as f64 / 1e9;
                    ui.label(
                        RichText::new(format!(
                            "{:02}:{:02}{end}   ·   {free:.1} GB free   ·   Scan or Space to save",
                            t as u64 / 60,
                            t as u64 % 60
                        ))
                        .size(20.)
                        .color(super::MINT),
                    );
                } else {
                    ui.add(
                        eframe::egui::ProgressBar::new(t / self.limit as f32).text(format!(
                            "{t:.1} / {} s   ·   illuminated window",
                            self.limit
                        )),
                    );
                }
            }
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
            if self
                .control
                .ir_ack_ms
                .load(std::sync::atomic::Ordering::Acquire)
                > 0
            {
                ui.label("Lights off · checking shutdown and verifying the recording…");
            } else {
                ui.label("Checking scanner shutdown…");
            }
        }
        let preview = self
            .control
            .preview_only
            .load(std::sync::atomic::Ordering::Acquire);
        if active
            && stage == 4
            && preview
            && (ui.button("Start mapping · Scan / Space").clicked()
                || ui.input(|i| i.key_pressed(Key::Space)))
        {
            self.control
                .start_mapping
                .store(true, std::sync::atomic::Ordering::Release);
        }
        ui.horizontal_wrapped(|ui|{
        if active && !preview && !building && !settling && !self.control.paused()
            && self.control.active_ir.load(std::sync::atomic::Ordering::Acquire)
            && ui.button("Pause for another take").on_hover_text("Stop lights and save now. Resume or finish from the project. Multiple takes use standard reconstruction.").clicked(){
                self.requests.pause.store(true,std::sync::atomic::Ordering::Release);
                self.control.pause();
        }
        if active
            && !preview
            && self
                .control
                .active_ir
                .load(std::sync::atomic::Ordering::Acquire)
            && !self.control.paused()
            && (ui
                .button(if self.limit == 0 || requested {
                    "Stop and save · Space / Scan"
                } else {
                    "Pause and save sweep · Space / Scan"
                })
                .clicked()
                || ui.input(|i| i.key_pressed(Key::Space)))
        {
            self.control.pause();
        }
        });
        if active
            && !building
            && !settling
            && !self.control.paused()
            && let Some((ack, request, mut auto)) = self.control.exposure.status()
        {
            ui.horizontal_wrapped(|ui| {
                ui.label("Stereo exposure");
                if ui.button("\u{2212}").clicked() {
                    self.control.exposure.step(false);
                }
                ui.strong(format!("{request} raw"));
                if ui.button("+").clicked() {
                    self.control.exposure.step(true);
                }
                if ui.checkbox(&mut auto, "Auto (experimental)").changed() {
                    self.control.exposure.automatic(auto);
                }
                if request != ack {
                    ui.label(format!("Pending / last setting {ack}"));
                } else {
                    ui.small("Scanner + / \u{2212} overrides Auto");
                }
            });
        }
        if active && self.control.paused() && !building && !settling {
            ui.label("Stopping and saving · Wait for shutdown and recording verification.");
        }
        if self.sweep
            && !matches!(self.limit, 0 | 30)
            && active
            && !self.stats.lock().unwrap().building
        {
            let n = self.stats.lock().unwrap().frames;
            let cue = match n {
                0..=41 => "Hold still",
                42..=104 => "Slowly pull back 1–2 inches",
                105..=171 => "Return to start",
                _ => "Hold still until USB idle",
            };
            ui.label(RichText::new(cue).size(22.).strong().color(super::MINT));
        }
        if !building {
            ui.label(label);
        }
        let tracking = self.stats.lock().unwrap().tracking.clone();
        if active
            && !preparing
            && !settling
            && !tracking.is_empty()
            && !self.stats.lock().unwrap().building
        {
            ui.label(tracking);
        }
        if !self.status.is_empty() && self.requests.cancelled() && self.failed {
            ui.colored_label(
                Color32::YELLOW,
                if self.dest.with_extension("ply").is_file() {
                    "Rebuild cancelled. Standard mesh retained."
                } else {
                    "Rebuild cancelled. Recording and project retained."
                },
            );
        } else if !self.status.is_empty() {
            if self.scene.as_ref().is_some_and(|s| !s.faces.is_empty()) {
                if self.status.contains("Standard mesh retained") {
                    ui.colored_label(
                        Color32::YELLOW,
                        "Detail checks failed. Standard mesh retained.",
                    );
                } else if self.other_mesh.is_some() {
                    ui.colored_label(super::MINT, "Reconstruction complete");
                }
                ui.collapsing("Processing log", |ui| {
                    ui.label(&self.status);
                });
            } else {
                ui.label(&self.status);
            }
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
        if let Some(mut surface) = self.stats.lock().unwrap().detail_surface.take() {
            if let Some(standard) = self.scene.take() {
                standard.copy_view(&mut surface);
                self.other_mesh = Some(standard);
            }
            self.scene = Some(surface);
            self.showing_detail = true;
        }
        let (feed, track, camera, building, view) = {
            let mut s = self.stats.lock().unwrap();
            (
                s.fusion.clone(),
                s.trajectory.clone(),
                s.camera.take(),
                s.building,
                s.view,
            )
        };
        if let Some(img) = camera {
            self.inset = Some(
                ui.ctx()
                    .load_texture("instant depth", img, TextureOptions::NEAREST),
            );
        }
        let (scene, count, revisions, err, (hits, total), withheld) = {
            let mut f = feed.lock().unwrap();
            if let Some(snapshot) = f.corrected.take() {
                self.corrected = Some(snapshot);
            }
            (
                f.surface.take(),
                f.frames,
                f.revisions,
                f.error.clone(),
                f.overlap,
                f.withheld,
            )
        };
        if let Some(surface) = scene {
            if let Some(old) = &mut self.fused {
                old.refresh_surface(surface)
            } else {
                self.fused = Some(surface);
            }
        }
        let final_mesh = self.scene.as_ref().is_some_and(|s| !s.faces.is_empty());
        if final_mesh {
            ui.horizontal_wrapped(|ui| {
                if let (Some(other), Some(shown)) = (&mut self.other_mesh, &mut self.scene) {
                    let old = self.showing_detail;
                    ui.selectable_value(&mut self.showing_detail, false, "Standard");
                    ui.selectable_value(&mut self.showing_detail, true, "Full detail");
                    if old != self.showing_detail {
                        shown.copy_view(other);
                        std::mem::swap(shown, other);
                        self.isolation.clear();
                    }
                }
                let (name, file) = if self.showing_detail {
                    (
                        "Full detail  /  0.38 mm voxels".into(),
                        self.dest.with_extension("detail").join("scene.ply"),
                    )
                } else {
                    (
                        format!(
                            "Standard  /  {} mm voxels",
                            self.project().map_or(1., |p| p.voxel)
                        ),
                        self.dest.with_extension("ply"),
                    )
                };
                ui.colored_label(super::MINT, name);
                if ui.small_button("Copy mesh path").clicked() {
                    ui.ctx().copy_text(file.display().to_string());
                }
            });
        } else if self.use_fused
            && self.fused.is_some()
            && (track.valid || building)
            && !self.show_corrected
        {
            ui.small(if dense {
                "Live preview  /  1.5 mm voxels"
            } else {
                "Live preview  /  2.5 mm voxels"
            });
        }
        ui.horizontal_top(|ui| {
        if !final_mesh && (track.locked > 0 || self.inset.is_some() || (active&&!building&&!preparing&&!settling)) {
            ui.vertical(|ui|{
            ui.set_width(216.);
            ScrollArea::vertical().id_salt("instruments").show(ui,|ui|{
            ui.set_width(208.);
            ui.spacing_mut().item_spacing=vec2(6.,5.);
            if active&&!building{
            let (samples, far) = {
                let mut s = self.stats.lock().unwrap();
                (std::mem::take(&mut s.sensor_frames), s.far)
            };
            self.sensors.update(ui.ctx(), samples);
            self.sensors.ui(ui, z, far);
            ui.separator();}
            if track.locked>0||self.inset.is_some(){
                ui.vertical(|ui| {
                    ui.strong(if track.valid {
                        "Last accepted pose"
                    } else {
                        "Tracking interrupted"
                    });
                    let revisit = self
                        .stats
                        .lock()
                        .unwrap()
                        .monitor
                        .status
                        .lock()
                        .unwrap()
                        .clone();
                    if !revisit.is_empty() && track.valid {
                        ui.colored_label(
                            if revisit.starts_with("Drift") {
                                Color32::LIGHT_RED
                            } else {
                                Color32::LIGHT_BLUE
                            },
                            revisit,
                        );
                    }
                    let summary = self.stats.lock().unwrap().quality.clone();
                    if summary.is_empty() {
                        ui.small("Depth and camera path");
                    } else {
                        let color = if summary.contains("paused") || summary.contains("no lock") {
                            Color32::LIGHT_RED
                        } else if summary.contains("weak") || summary.contains("conflict") {
                            Color32::YELLOW
                        } else {
                            Color32::LIGHT_GREEN
                        };
                        ui.colored_label(color, summary);
                    }
                    ui.label(format!(
                        "{} poses · {} fused views · {revisions} updates",
                        track.locked, count
                    ));
                    if !final_mesh && count > 0 {
                        let score = hits as f32 / total.max(1) as f32;
                        let (color, label) = if total < 160 {
                            (Color32::GRAY, "Limited overlap".to_owned())
                        } else {
                            (
                                if score < 0.67 {
                                    Color32::YELLOW
                                } else {
                                    Color32::LIGHT_GREEN
                                },
                                format!("Map agreement {:.0}% of {total} samples", 100. * score),
                            )
                        };
                        ui.small(label);
                        ui.add(ProgressBar::new(if total<160{0.}else{score}).desired_height(4.).fill(color));
                        ui.small(format!("{withheld} views withheld"));
                    }
                    if !final_mesh && self.fused.is_some() {
                        ui.checkbox(&mut self.use_fused, "Live fused mesh");
                        if self.corrected.is_some() && self.use_fused {
                            ui.checkbox(
                                &mut self.show_corrected,
                                "Experimental · last corrected snapshot",
                            );
                        }
                    }
                    if let Some(e) = err {
                        ui.colored_label(Color32::YELLOW, e);
                    }
                    if let Some(tex)=&self.inset{ui.image((tex.id(),vec2(192.,158.)));}
                    track.draw(ui);
                });
            }
            });});
            ui.separator();
        }
        ui.vertical(|ui|{
        if !active
            && final_mesh
            && let Some(project) = self.project()
            && !self.showing_detail
            && let [take] = project.takes.as_slice()
        {
            ui.horizontal(|ui| {
                let picks = self.scene.as_ref().and_then(|s| s.selection());
                if ui
                    .add_enabled(picks.is_some(), Button::new("Fine crop…"))
                    .clicked()
                {
                    self.crop = Some(super::fine_panel::Panel::new(
                        take.clone(),
                        if self.dest.with_extension("recovered.csv").exists(){self.dest.with_extension("recovered.csv")}else{self.dest.with_extension("poses.csv")},
                        picks.unwrap(),
                    ));
                }
                if ui.button("Export tabletop object").on_hover_text("Upright scenes only. Keep the nearest supported cluster. Original mesh stays intact.").clicked() && let Some(scene)=&self.scene{
 let mesh=depthlab_stereo::tracking::Mesh{vertices:scene.points.iter().map(|p|p.xyz.into()).collect(),faces:scene.faces.clone()};
 self.isolation=match mesh.tabletop(){
 Some((object,_,_))=>{let dst=self.dest.with_extension("object.ply");match object.save(&dst){Ok(())=>format!("Saved {} triangles to {}",object.faces.len(),dst.display()),Err(e)=>e.to_string()}},
 None=>"No reliable table or object found".into()
 };
 }
 ui.small("Pick two corners for crop.");
            });
        }
        if !active
            && final_mesh
            && let Some(project) = self.project()
            && ui
                .button("Export smooth copy")
                .on_hover_text(
                    "Reduce fine ripple without filling holes. Use the original for measurements.",
                )
                .clicked()
            && let Some(scene) = &self.scene
        {
            let mesh = depthlab_stereo::tracking::Mesh {
                vertices: scene.points.iter().map(|p| p.xyz.into()).collect(),
                faces: scene.faces.clone(),
            };
            self.isolation = super::fair::export(
                root,
                mesh,
                if self.showing_detail {
                    0.38
                } else {
                    project.voxel
                },
                &self.dest.with_extension(if self.showing_detail {
                    "detail.smooth.ply"
                } else {
                    "smooth.ply"
                }),
            )
            .unwrap_or_else(|e| e.to_string());
        }
        if !self.isolation.is_empty() {
            ui.small(&self.isolation);
        }
        let show_mesh =
            self.use_fused && self.fused.is_some() && !final_mesh && (track.valid || building);
        if let Some(scene) = if show_mesh && self.show_corrected && self.corrected.is_some() {
            &mut self.corrected
        } else if show_mesh {
            &mut self.fused
        } else {
            &mut self.scene
        } {
            if !final_mesh && let Some(v) = view {
                scene.scanner_view(v);
            }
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
            let start = Instant::now();
            if final_mesh {
                let path = if self.showing_detail {
                    self.dest.with_extension("detail").join("scene.ply")
                } else {
                    self.dest.with_extension("ply")
                };
                scene.inspect(ui, &path);
            } else {
                scene.ui(ui, &self.dest.with_extension(format!("{id}.ply")));
            }
            let elapsed = start.elapsed();
            if active && let Ok(mut s) = self.stats.try_lock() {
                s.ui_time += elapsed;
                s.ui_calls += 1;
            }
        } else if building && active {
            ui.add_space(26.);
            ui.heading("Rebuilding from the recording");
            ui.label("You can review saved surfaces in Meshes or Library while this runs.");
            ui.small("Return to Scan for progress and cancellation.");
        } else if preparing || settling {
            ui.spinner();
        } else if held || !active {
            ui.label(if active {
                "Acquiring initial geometry · keep the target centered"
            } else {
                if self.stats.lock().unwrap().good > 0 {
                    "Depth received · no aligned surface available"
                } else {
                    "No reliable depth. Check texture, lighting and distance."
                }
            });
        } else {
            ui.spinner();
            ui.label("Preparing GPU and waiting for synchronized frames…");
        }
        });
        });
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
    fn phases_do_not_report_ready_during_stop_or_processing() {
        use std::sync::atomic::Ordering::Release;
        let c = DepthControl::default();
        let mut s = Stats::default();
        let r = super::super::processing::Requests::default();
        let state = |stats: &Stats, running| phase(&c, stats, &r, running, false, false);
        assert_eq!(state(&s, true), "Preparing");
        c.armed.store(true, Release);
        assert_eq!(state(&s, true), "Ready");
        c.armed.store(false, Release);
        c.stage.store(4, Release);
        c.active_ir.store(true, Release);
        c.preview_only.store(true, Release);
        assert_eq!(state(&s, true), "Preview");
        c.preview_only.store(false, Release);
        assert_eq!(state(&s, true), "Scanning");
        c.pause();
        assert_eq!(state(&s, true), "Stopping");
        s.project = Some(Default::default());
        assert_eq!(state(&s, false), "Paused");
        s.building = true;
        assert_eq!(state(&s, true), "Processing");
        assert_eq!(state(&s, false), "Complete");
        r.cancel.store(true, Release);
        assert_eq!(state(&s, true), "Cancelling");
        assert_eq!(phase(&c, &s, &r, false, false, true), "Cancelled");
    }
    #[test]
    fn timed_tail_retains_buffered_depth() {
        use std::sync::atomic::Ordering::Release;
        let c = DepthControl::default();
        let first = u32::MAX - 20;
        let slot = |n| timed_pair(first, first.wrapping_add(n), 30, &c);
        assert!(!slot(35));
        c.active_ir.store(true, Release);
        assert!(!slot(34) && slot(35));
        c.active_ir.store(false, Release);
        c.stage.store(5, Release);
        assert!(!slot(1233));
        c.light_start.set(Instant::now()).unwrap();
        c.optical_response.store(true, Release);
        assert!(slot(1233) && slot(1234) && !slot(1235));
        c.pause();
        assert!(!slot(1234));
        c.stop();
        assert!(!slot(1234));
    }
    #[test]
    fn slow_consumer_drops_without_blocking() {
        let (tx, rx) = mpsc::sync_channel(1);
        let side = || Plane {
            id: 0,
            tick: 0,
            data: vec![],
        };
        let pair = || Pair {
            ordinal: 0,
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
        assert_eq!(p.accept(frame(1, 8, 11)).unwrap().unwrap().ordinal, 0);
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
