//! USB, decoded Wi-Fi and paced replay share the same bounded processing path.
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

#[path = "capture_failure.rs"]
mod capture_failure;
#[cfg(test)]
#[path = "guarded_bench.rs"]
mod guarded_bench;
#[path = "pressure.rs"]
pub mod pressure;
pub enum Source {
    Replay(PathBuf),
    Usb(DepthMode),
}
#[derive(Default)]
pub(crate) struct Pairer {
    pub(crate) use_color: bool,
    pub(crate) sync_room: bool,
    pub(crate) pending: Option<Pair>,
    color: Option<(u32, Vec<u8>)>,
    sides: [Option<Plane>; 2],
    count: usize,
    unpaired: usize,
    drops: usize,
    gaps: usize,
    pub(crate) rate: depthlab_usb::wifi::Rate,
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
    pub color: Option<(u32, Vec<u8>)>,
    ordinal: usize,
    pub left: Plane,
    pub right: Plane,
    at: Instant,
}
#[cfg(test)]
impl Pair {
    pub fn fixture() -> Self {
        let plane = || Plane {
            id: 1,
            tick: 2,
            data: vec![2; 64],
        };
        Self {
            ordinal: 0,
            color: None,
            left: plane(),
            right: plane(),
            at: Instant::now(),
        }
    }
}

// Observed mid-exposure offsets are 0.7 to 4 ms. The shortest supported
// wireless Room frame interval is 40 ms.
fn same_exposure(stereo: u32, color: u32) -> bool {
    (color.wrapping_sub(stereo) as i32).unsigned_abs() <= 60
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
            if self.use_color && f.channel == 2 {
                self.color = f
                    .packet
                    .get(64..64 + 1920 * 1200)
                    .map(|y| (f.ticks, y.to_vec()));
            }
            // Wireless sends separate JPEGs, typically stereo first. Align by
            // sensor time, never by arrival order. Hold at most one stereo pair.
            if self.sync_room
                && let (Some(pair), Some((tick, _))) = (&self.pending, &self.color)
                && same_exposure(pair.left.tick, *tick)
            {
                let mut current = self.pending.take().unwrap();
                current.color = self.color.take();
                return Ok(Some(current));
            }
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
                && (l.id != id.wrapping_add(1) || !self.rate.matches(l.tick.wrapping_sub(t)))
            {
                self.gaps += 1;
            }
            self.first_tick.get_or_insert(l.tick);
            self.previous = Some((l.id, l.tick));
            self.count += 1;
            let tick = l.tick;
            let pair = Pair {
                color: self
                    .color
                    .take()
                    .filter(|(t, _)| !self.sync_room || same_exposure(tick, *t)),
                ordinal: self.count - 1,
                left: self.sides[0].take().unwrap(),
                right: self.sides[1].take().unwrap(),
                at: Instant::now(),
            };
            if self.sync_room && (pair.color.is_none() || self.pending.is_some()) {
                return Ok(self.pending.replace(pair));
            }
            return Ok(Some(pair));
        }
        Ok(None)
    }
}
#[derive(Default)]
struct Stats {
    ir_advice: Option<&'static str>,
    wifi_rate: Option<depthlab_usb::wifi::Rate>,
    connection: Option<super::connection::Link>,
    rgb: crate::tint::Stream,
    warm_enabled: bool,
    standard_pitch: Option<f32>,
    integrated: Option<super::warm_standard::Prepared>,
    live_detail: bool,
    warm: super::precompute::Cache,
    layout: Option<super::anchors::Layout>,
    stages: Vec<[Duration; 9]>,
    mirror: Option<std::fs::File>,
    burst: bool,
    recorded: bool,
    arrivals: Vec<(u32, Duration, bool)>,
    received: usize,
    input_gaps: usize,
    preview_drops: usize,
    interrupted: String,
    checking: bool,
    ui_time: Duration,
    ui_calls: usize,
    monitor: super::revisit::Monitor,
    detail_retry: bool,
    complete_replay: bool,
    recovery: depthlab_stereo::tracking::Recovery,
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
    room: bool,
    room_up: Option<[f32; 3]>,
    range_hint: Option<(Instant, usize, Option<f32>)>,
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
    alerts: Alerts,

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
    let room = stats.lock().unwrap().room;
    let extended = room && stats.lock().unwrap().far == super::room::EXTENDED;
    let mut probe = extended.then(Preview::extended_room).transpose()?;
    let mut registration = room.then(|| depthlab_stereo::tracking::room::Registration::new(&m));
    let mut gpu = if room {
        Preview::room()?
    } else {
        Preview::with_slopes(slopes)?
    };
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
    crate::console::report!("GPU and model ready_ms={}", prep.elapsed().as_millis());
    // Overlap CPU rectification of the next pair with current GPU readback.
    let model = m.clone();
    let (tx, prepared) = mpsc::sync_channel(1);
    let auto = stats.lock().unwrap().auto;
    let hybrid = stats.lock().unwrap().hybrid && track;
    let layout = stats.lock().unwrap().layout.clone();
    let fixed = layout.is_some();
    let warm_enabled = stats.lock().unwrap().warm_enabled;
    let mut warm = if warm_enabled || stats.lock().unwrap().live_detail {
        let s = stats.lock().unwrap();
        super::precompute::Worker::start(m.clone(), s.fusion.clone(), s.far, warm_enabled)
    } else {
        None
    };
    let mut prefix = {
        let state = stats.lock().unwrap();
        state
            .standard_pitch
            .and_then(|pitch| super::warm_standard::Worker::start(m.clone(), state.far, pitch))
    };
    let prepare = warm.is_some();
    let crop = room && stats.lock().unwrap().wifi_rate == Some(depthlab_usb::wifi::Rate::Hz25);
    let meter = stats.clone();
    let cpu = thread::spawn(move || -> std::result::Result<(), String> {
        let mut rectifier = depthlab_stereo::gpu::Rectifier::default();
        let mask = crop.then(|| depthlab_stereo::crop::CropMask::new(&model));
        for mut pair in rx {
            let started = Instant::now();
            if room && pair.ordinal.is_multiple_of(10) {
                let hint = super::room::meter::advise([&pair.left.data, &pair.right.data], crop);
                if let Ok(mut s) = meter.try_lock() {
                    s.ir_advice = hint;
                }
            }
            let dots = (hybrid || fixed).then(|| {
                depthlab_stereo::markers::rapid(&model, &pair.left.data, &pair.right.data)
            });
            let secondary = hybrid.then(|| {
                depthlab_stereo::markers::oblique(&model, &pair.left.data, &pair.right.data)
            });
            let mut planes = rectifier
                .prepare(&model, &pair.left.data, &pair.right.data)
                .map_err(|e| e.to_string())?;
            if let Some(mask) = &mask {
                mask.apply(&mut planes);
            }
            if tx
                .send((
                    started,
                    Instant::now(),
                    pair.ordinal,
                    pair.at,
                    pair.left.id,
                    pair.left.tick,
                    pair.color.take(),
                    prepare.then_some(pair),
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
    tracker.recovery = stats.lock().unwrap().recovery;
    // Keep live coverage and fusion on the same near range as replay.
    let far = if room {
        super::room::FAR
    } else {
        stats.lock().unwrap().far
    };
    if old_far != far {
        coverage = Default::default();
    }
    trajectory.push(None);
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
            room,
        )
    });
    let room_wifi = room && stats.lock().unwrap().wifi_rate.is_some();
    let mut rows = room_wifi.then(super::room::rows::Rows::prepare);
    ready.send(())?;
    let blackout = stats.lock().unwrap().blackout.clone();
    let mut zero = super::zero::Zero::default();
    zero.wifi_rate = stats.lock().unwrap().wifi_rate;
    tracker.set_wireless_rate(zero.wifi_rate.map(|r| r.hz()));
    let mut gravity = super::room::level::Level::default();
    let mut tilt = super::room::level::Tilt::default();
    #[cfg(test)]
    let mut probes = std::env::var_os("DEPTHLAB_ROOM_PROBES")
        .map(|path| std::fs::File::create_new(path).map(std::io::BufWriter::new))
        .transpose()?;
    let mut previous = None;
    let mut first = None;
    let mut temporal = depthlab_stereo::tracking::room::temporal::Temporal::default();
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
            let preview = if room {
                depthlab_stereo::tracking::room::observe(&mut coverage, &model, pose, &cloud, far)
            } else {
                coverage.observe(&model, pose, &cloud, far)
            };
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
        for (started, prepared_at, ordinal, at, id, tick, color, raw, planes, dots, secondary) in
            prepared
        {
            let submitted = Instant::now();
            let mut transfer = Duration::ZERO;
            let mut pts = if blackout.as_ref().is_some_and(|r| r.contains(&ordinal)) {
                Vec::new()
            } else {
                gpu.borrowed(&model, &planes).map_err(|e| e.to_string())?
            };
            if let Some(rows) = &mut rows {
                transfer += rows.sample(&model, &planes, &mut pts);
            }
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
            // Independently sample a wide search without changing tracker inputs.
            let wide = if let Some(gpu) = &mut probe
                && ordinal.is_multiple_of(5)
                && !blackout.as_ref().is_some_and(|r| r.contains(&ordinal))
            {
                let result = gpu.borrowed(&model, &planes).map_err(|e| e.to_string())?;
                transfer += gpu.transfer_and_compute;
                Some(result)
            } else {
                None
            };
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
                    color,
                    raw,
                    planes,
                    dots,
                    secondary,
                    wide,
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
        color,
        raw,
        planes,
        dots,
        secondary,
        wide,
        mut pts,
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
                || (control.active_ir.load(std::sync::atomic::Ordering::Acquire)
                    && (ordinal as u64)
                        >= control
                            .mapping_floor
                            .load(std::sync::atomic::Ordering::Acquire))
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
        let mut matched = 0;
        let mut assessment = None;
        if track && lit && control.exposure.changed_at(ordinal) {
            tracker.exposure_change();
            temporal.reset();
        }
        let enough = depthlab_stereo::tracking::room::enough_rays(
            pts.len(),
            room_wifi,
            tracker.accepted > 0,
            crop,
        );
        if track && lit && enough && median > 0. {
            let cloud = depthlab_stereo::tracking::rectified(&m, &pts);
            #[cfg(test)]
            if let Some(buf) = probes.as_mut()
                && ordinal % 10 == 5
            {
                use std::io::Write;
                let eye = m.view(depthlab_stereo::tracking::Pose::identity());
                buf.write_all(&(ordinal as u32).to_le_bytes())?;
                buf.write_all(&(pts.len() as u32).to_le_bytes())?;
                for (q, p) in pts.iter().zip(&cloud) {
                    let [x, y, _] = m.texture_pixel(&eye, q.xyz).unwrap_or_default();
                    for v in [x, y, p.x, p.y, p.z] {
                        buf.write_all(&v.to_le_bytes())?;
                    }
                }
            }
            let gyro = control.recent_motion();
            let from = previous.replace(tick);
            let mut fix = if let Some(map) = &layout {
                map.solve(dots.as_deref().unwrap_or_default(), &mut tracker)
            } else if hybrid && (!auto || nav.assist.locked()) {
                let hint = from.map_or([0.; 3], |t| {
                    if nav.assist.map().is_empty() {
                        super::scan::gyro_step(&gyro, t, tick, zero.rate())
                    } else {
                        depthlab_stereo::hybrid::rotation(&gyro, t, tick)
                            .map(Into::into)
                            .unwrap_or_default()
                    }
                });
                tracker.guided(&cloud, None, hint)
            } else {
                let spin = from.and_then(|t| zero.step(&gyro, t, tick));
                let spin = if room_wifi {
                    tilt.correct(tick, spin, &control.recent_imu())
                } else {
                    spin
                };
                estimate.used_gyro = spin.is_some();
                if tracker.recovery == depthlab_stereo::tracking::Recovery::Guarded {
                    let observation = depthlab_stereo::tracking::Observation {
                        tick,
                        model: &m,
                        points: &pts,
                        cloud: &cloud,
                        images: &planes,
                        spin,
                        color: color.as_ref().map(|(t, y)| (*t, y.as_slice())),
                    };
                    let admitted = if let Some(registration) = &mut registration {
                        registration.up = tilt.gravity;
                        registration.register(&mut tracker, observation)
                    } else {
                        tracker.verified(observation)
                    };
                    assessment = Some(tracker.assessment());
                    admitted
                } else {
                    tracker.natural(&cloud, &planes, m.baseline as f32, spin)
                }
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
                    matched = f.support;
                    monitor.depth(tick, f.pose, &pts, tracker.constraint().0);
                    if (stable == 1
                        || (room && (!backlogged || accepted.is_multiple_of(3)))
                        || (!backlogged && accepted <= 12)
                        || accepted.is_multiple_of(if backlogged { 12 } else { 3 }))
                        && let Some(w) = worker.as_mut()
                    {
                        w.offer(f.pose, &pts, far);
                    }
                    if room_wifi && !crop && !backlogged {
                        let weak = temporal.update(&m, id, f.pose, &planes);
                        if !weak.is_empty() {
                            depthlab_stereo::tracking::room::supplement(&m, &mut pts, weak);
                        }
                    }

                    if let Some(start) = control.scan_start.get() {
                        control
                            .first_cloud_ms
                            .get_or_init(|| start.elapsed().as_millis());
                    }
                    if far > 0.
                        && (stable == 1
                            || accepted.is_multiple_of(if room {
                                if backlogged { 3 } else { 1 }
                            } else if backlogged {
                                12
                            } else {
                                3
                            }))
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
                    } else if assessment.is_some_and(|a| a.held) && tracker.failures == 0 {
                        "Fusion paused · show a distinctive part of the scan".into()
                    } else if tracker.failures < 3 {
                        "Checking alignment · slow down".into()
                    } else {
                        "Tracking lost · return to the previous view".into()
                    }
                }
            };
        }
        if lit && track && tracker.accepted > 0 && (!enough || median <= 0.) {
            if fixed {
                tracker.failures += 1;
            } else if !hybrid || auto {
                let spin = previous.and_then(|t| zero.step(&control.recent_motion(), t, tick));
                if !room
                    && tracker.recovery.enabled()
                    && !hybrid
                    && pts.len() >= 2500
                    && median > 0.
                {
                    tracker.sparse_hint(&depthlab_stereo::tracking::rectified(&m, &pts), spin)
                } else if let Some(r) = &mut registration {
                    r.missing(&mut tracker, tick, spin);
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
            && (tracker.accepted == 0 || (!room && tracker.failures >= 3))
        {
            accumulated = Some(pts.clone());
            status = if tracker.accepted == 0 {
                "Finding initial alignment · hold steady"
            } else {
                "Tracking lost · raw depth only · return to previous view"
            }
            .into();
        }
        if tracker.recovery.uses_map() && status.starts_with("Tracking lost") {
            status = if pts.len() < 4000 || median <= 0. {
                "Tracking lost · show more surface detail"
            } else {
                "Tracking lost · slow down over any scanned area"
            }
            .into();
        }
        if lit && track && far > 0. && median > far && status.starts_with("Tracking ·") {
            status.push_str(" · beyond far limit");
        }
        if room && lit && track && pose.is_none() {
            status = if extended && tracker.accepted == 0 {
                "Hold still for a range view. Include a nearby corner to map."
            } else if tracker.accepted > 0 && misses < 3 {
                "Checking alignment. Hold steady."
            } else if tracker.accepted > 0 {
                "Tracking lost · return to a nearby corner or doorway"
            } else {
                "Room · include a nearby corner and floor, then hold still"
            }
            .into();
        }
        let mut camera = None;
        if lit && track {
            trajectory.push(pose);
            if !fixed
                && !hybrid
                && id.is_multiple_of(if room && !backlogged {
                    2
                } else if backlogged {
                    12
                } else {
                    3
                })
            {
                camera = Some(super::navigation::depth_camera(&m, &pts, room));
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
            let quality = if fixed {
                if pose.is_some() {
                    format!("{matched} fixed markers matched")
                } else {
                    "Show 5 or more markers".into()
                }
            } else if estimate.blocked {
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
            let warning = if !fixed && strength < 0.035 && !preview {
                format!(" · weak {}", ["X", "Y", "Z"][axis])
            } else {
                String::new()
            };
            s.quality = if fixed {
                quality
            } else {
                format!("{} dots · {quality}{warning} · fill {fill}%", d.len())
            };
        }
        if lit && track {
            if pose.is_some() {
                misses = 0;
            } else if accepted > 0 {
                misses += 1;
            }
            if fixed && pose.is_none() {
                status = "Waiting for a unique marker match. Keep at least 5 in view.".into();
            }
            if !fixed && !hybrid && pose.is_some() && tracker.constraint().0 < 0.035 {
                status.push_str(&format!(
                    " · weak {} axis",
                    ["X", "Y", "Z"][tracker.constraint().1]
                ));
            }
        }
        if lit
            && let Some(pose) = pose
            && let (Some(w), Some(pair)) = (&mut warm, raw)
        {
            w.offer(
                pair,
                m.rectified_rows(pose),
                backlogged || at.elapsed() > Duration::from_millis(50),
            );
        }
        if lit
            && let Some(pose) = pose
            && let Some(w) = &mut prefix
        {
            w.offer(
                id,
                tick,
                pose,
                planes,
                backlogged || at.elapsed() > Duration::from_millis(50),
            );
        }
        if room_wifi {
            tilt.observe(tick, pose);
        }
        if room && !gravity.locked() {
            gravity.observe(tick, pose, &control.recent_imu());
        }
        let hint = wide.as_ref().map(|points| super::room::aiming(&m, points));
        let ms = at.elapsed().as_secs_f32() * 1000.;
        let mut s = stats.lock().unwrap();
        s.room_up = gravity.world(&m);
        let eye_up = gravity.eye(&m, pose);
        // Hold the last accepted camera on loss instead of jumping back to the origin.
        if pose.is_some() || preview || !track || (lit && s.view.is_none()) {
            s.view = Some(m.view(pose.unwrap_or_else(depthlab_stereo::tracking::Pose::identity)));
        }
        if lit || preview {
            if let Some((points, (count, center))) = wide.zip(hint) {
                s.range_hint = Some((at, count, center));
                // A synchronized frame already waiting for depth must not
                // starve when the pipeline is consistently over 75 ms.
                if !backlogged || s.rgb.pending_image(tick) {
                    s.rgb.depth(
                        tick,
                        if points.is_empty() { &pts } else { &points },
                        &m,
                        eye_up,
                    );
                }
                if !points.is_empty() && (preview || tracker.accepted == 0) {
                    s.latest = Some(points);
                }
            } else if median > 0.
                && ((!extended && !backlogged) || (room && s.rgb.pending_image(tick)))
            {
                s.rgb.depth(tick, &pts, &m, eye_up);
            }
        }
        if lit && track {
            s.trajectory = trajectory.clone();
        }
        if camera.is_some() {
            s.camera = camera;
        }
        if stable == 1
            && (s.tracking.starts_with("Tracking lost")
                || (room && s.tracking.starts_with("Checking alignment."))
                || s.tracking.starts_with("Waiting for a unique")
                || s.tracking.starts_with("Fusion paused"))
        {
            s.returns += 1;
        }
        s.tracked = accepted;
        if misses == 1 {
            crate::console::report!("miss start {id}");
        }
        if misses == 0 && lost > 0 && stable == 1 {
            crate::console::report!("return {id}");
        }
        s.lost = lost;
        if !status.is_empty() {
            if s.feedback
                && lit
                && track
                && control.active_ir.load(std::sync::atomic::Ordering::Acquire)
                && let Some(locked) =
                    s.alerts
                        .transition(stable, misses, monitor.warning().is_some())
            {
                control.tracking_alert(locked);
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
            assessment,
        });
        s.last_ms = ms;
        s.peak_ms = s.peak_ms.max(ms);
        let t = first.get_or_insert_with(Instant::now);
        if s.frames > 1 {
            s.fps = (s.frames - 1) as f32 / t.elapsed().as_secs_f32();
        }
        s.held = median == 0.
            && !(extended
                && s.range_hint.is_some_and(|(ts, n, _)| {
                    n >= 32 && ts.elapsed() < Duration::from_millis(500)
                }));
        if !s.held {
            if s.frames.is_multiple_of(40) {
                crate::console::report!("frame {} points {} median Z {:.2}", id, pts.len(), median);
            }
            s.good += 1;
            s.id = id;
            s.median = median;
            if far == 0. {
                s.latest = Some(pts)
            } else if accumulated.is_some() && !(extended && (preview || tracker.accepted == 0)) {
                s.latest = accumulated
            }
        }
    }
    drop(show);
    let (coverage, displayed, elapsed) =
        display_worker.join().map_err(|_| "display worker panic")?;
    crate::console::report!("coverage {displayed} skipped {display_skipped} time {elapsed:?}");
    let rescued = stereo.join().map_err(|_| "stereo worker panic")??;
    crate::console::report!("weak pairs replaced by checked detailed stereo {rescued}");
    crate::console::report!(
        "natural keys/features/flow/recoveries {:?}",
        tracker.visual_stats()
    );
    cpu.join().map_err(|_| "rectification worker panic")??;
    let map = worker.and_then(|w| {
        let skipped = w.skipped;
        let map = w.finish();
        let f = feed.lock().unwrap();
        crate::console::report!(
            "live TSDF integrated {} skipped {} revisions {} triangles {} error {:?} withheld {}",
            f.frames,
            skipped,
            f.revisions,
            f.triangles,
            f.error,
            f.withheld
        );
        map
    });
    if let Some(r) = &mut registration {
        #[cfg(test)]
        if let Some(path) = std::env::var_os("DEPTHLAB_ROOM_TRACE") {
            use std::io::Write;
            let mut file = std::io::BufWriter::new(std::fs::File::create_new(
                Path::new(&path).with_extension("links.csv"),
            )?);
            let mut row = |i: u32,
                           j: u32,
                           n: usize,
                           p: depthlab_stereo::tracking::Pose|
             -> std::io::Result<()> {
                let v = p.translation.vector;
                let q = p.rotation.quaternion();
                writeln!(
                    file,
                    "{i},{j},{n},{},{},{},{},{},{},{}",
                    v.x, v.y, v.z, q.i, q.j, q.k, q.w
                )
            };
            let c = r.constraints();
            for t in c.ties {
                row(t.earlier, t.later, t.links, t.relative)?;
            }
            for (tick, p) in c.applied {
                row(tick, tick, 0, p)?;
            }
        }
        crate::console::report!(
            "Room tilt updates {} (wall, visual, distant, recovered) {:?}",
            tilt.updates,
            r.corrections()
        );
        crate::console::report!(
            "Room insufficient relief {} synchronized RGB {} motion votes {} independent bridges {}",
            r.flat,
            r.visual_frames,
            r.visual_votes,
            r.visual_bridges
        );
    }
    let integrated = prefix.and_then(super::warm_standard::Worker::finish);
    let cache = warm
        .map(super::precompute::Worker::finish)
        .unwrap_or_default();
    let mut s = stats.lock().unwrap();
    s.warm = cache;
    s.integrated = integrated;
    crate::console::report!(
        "preview coarse/detail {:?} accepted {} lost {} returns {}",
        coverage.sizes(),
        s.tracked,
        s.lost,
        s.returns
    );
    if hybrid {
        crate::console::report!(
            "hybrid sampled {} dots {} locks {} conflicts {} · {}",
            s.sampled,
            s.markers,
            s.corrected,
            s.conflicts,
            s.quality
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
    use depthlab_usb::wifi::{ColorClock, Profile, Rate};
    let mut profile = Profile::Full;
    let session = if let Source::Replay(path) = &source {
        use std::io::Read;
        let mut header = [0; 9];
        std::fs::File::open(path)?.read_exact(&mut header)?;
        (&header[..8] == b"DLFR0002").then_some(header[8])
    } else {
        None
    };
    let limit = match &source {
        Source::Replay(path) if super::interrupted::partial_name(path) => {
            let project = super::project::Project::load(&path.with_extension("dlproj"))?;
            Some(
                *project
                    .prefixes
                    .get(path)
                    .ok_or("Missing checked Room recovery bounds")?,
            )
        }
        _ => None,
    };
    if matches!(session, Some(3..=6))
        && let Source::Replay(path) = &source
    {
        let report = depthlab_usb::session::survey(
            super::interrupted::open_take(path, limit)?,
            limit,
            |_, _| Ok(()),
        )?;
        super::interrupted::verify_take(&report, limit)?;
        let mut s = stats.lock().unwrap();
        s.rapid = true;
        profile = report.wifi_profile;
        s.replay_start = report.mapping_start() as usize;
        s.replay_end = report.mapping_end() as usize;
        c.exposure.replay_history(report.exposure_changes);
    }
    // Permit transient scheduling bursts. USB still uses nonblocking enqueue.
    let complete = matches!(source, Source::Replay(_)) && stats.lock().unwrap().complete_replay;
    let (tx, rx) = mpsc::sync_channel(if complete { 2 } else { 32 });
    let (ready, wait) = mpsc::channel();
    let control = c.clone();
    let monitor_relative = {
        let s = stats.lock().unwrap();
        s.rapid && s.layout.is_none()
    };
    let (monitor, job) = if monitor_relative {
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
    let connection = stats.lock().unwrap().connection.clone();
    let live_wifi =
        matches!(source, Source::Usb(_)) && connection.as_ref().is_some_and(|l| l.route.is_some());
    let wireless = live_wifi || session == Some(6);
    if live_wifi {
        profile = connection
            .as_ref()
            .unwrap()
            .profile(stats.lock().unwrap().room);
    }
    let mut color_clock = ColorClock::default();
    let mut color_received = 0usize;
    stats.lock().unwrap().wifi_rate = wireless.then_some(profile.rate());
    let worker_stats = stats.clone();
    let base = root.clone();
    let worker = thread::spawn(move || {
        process(&base, rx, worker_stats, ready, control, true, true).map_err(|e| e.to_string())
    });
    let sync_room = wireless && stats.lock().unwrap().room;
    let mut p = Pairer {
        sync_room,
        use_color: sync_room
            || stats.lock().unwrap().recovery == depthlab_stereo::tracking::Recovery::Guarded,
        rate: if !wireless
            && matches!(
                source,
                Source::Usb(
                    DepthMode::RapidInfrared | DepthMode::RapidShort | DepthMode::RapidFill(_)
                )
            )
            || matches!(session, Some(3..=5))
        {
            Rate::Hz40
        } else {
            profile.rate()
        },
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
            color_received += 1;
            if wireless && profile.cropped() && !color_clock.due(f.ticks) {
                if !sync_room {
                    return Ok(());
                }
            } else {
                monitor.color(f.ticks, f.packet);
                if let Ok(mut s) = stats.try_lock() {
                    s.rgb.camera(f.ticks, f.packet);
                }
                if show_sensors {
                    let data = super::sensors::Sample::texture(f.packet);
                    if let Ok(mut s) = stats.try_lock() {
                        s.sensor_frames[2] = data;
                    }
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
                c.exposure.observe_profile(
                    &pair.left.data,
                    &pair.right.data,
                    p.count as u64,
                    profile,
                );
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
                    + Duration::from_micros(
                        (if burst {
                            (p.count - 1) / 8 * 8
                        } else {
                            p.count - 1
                        }) as u64
                            * 1_000_000
                            / u64::from(p.rate.hz()),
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
            if let Ok(mut s) = stats.try_lock() {
                s.received = p.count;
                s.input_gaps = p.gaps;
                s.preview_drops = p.drops;
            }
        }
        Ok(())
    };
    let acquired = (|| -> Result<()> {
        #[cfg(windows)]
        if !paced {
            c.stage.store(1, std::sync::atomic::Ordering::Release);
            if wireless {
                super::connection::guard(&root)?;
            } else if let Source::Usb(mode) = source {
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
                    let mut visit = |us: u64, e: Event<'_>| {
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
                                c.push_imu(m.ticks, m.axes);
                                Ok(())
                            }
                            Event::Jpeg { .. } => Err("native USB only".into()),
                            _ => Ok(()),
                        }
                    };
                    let report = if limit.is_some() {
                        session::parallel_take(&mut io, limit, &mut visit, |_| Ok(()))
                    } else {
                        session::replay(&mut io, &mut visit)
                    }
                    .and_then(|r| super::interrupted::verify_take(&r, limit));
                    if let Some(f) = io.scratch {
                        f.sync_all()?;
                        crate::console::report!(
                            "mirrored {} bytes writes {:?}",
                            io.bytes,
                            io.write_time
                        );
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
                        let mut owner = connection.as_ref().map(|l| l.device.lock().unwrap());
                        if let Some(l) = &connection
                            && !l.ready()
                        {
                            return Err("Reconnect the scanner from Home".into());
                        }
                        let report = if wireless {
                            let scanner = owner
                                .as_mut()
                                .and_then(|s| s.as_mut())
                                .ok_or("Wi-Fi session closed. Reconnect from Home.")?;
                            match scanner.record_with(profile, &c, &tmp, submit) {
                                Ok(report) => report,
                                Err(e) => {
                                    if let Some(l) = &connection {
                                        l.fail(e.to_string());
                                    }
                                    if let Some(s) = owner.as_mut() {
                                        s.take();
                                    }
                                    return Err(e);
                                }
                            }
                        } else {
                            if connection.is_some() {
                                depthlab_usb::initialization::idle()?;
                            }
                            c.connected_cue
                                .store(connection.is_none(), std::sync::atomic::Ordering::Release);
                            depthlab_usb::sdk::record_rapid(mode, &c, &tmp, submit)?
                        };
                        crate::console::report!("{report:?}");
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
    let tail: Result<()> = if let Some(pair) = p.pending.take() {
        if complete {
            tx.send(pair).map_err(|_| "GPU worker stopped".into())
        } else {
            p.enqueue(&tx, pair)
        }
    } else {
        Ok(())
    };
    drop(tx);
    {
        let mut state = stats.lock().unwrap();
        state.arrivals = arrivals;
        state.received = p.count;
        state.input_gaps = p.gaps;
        state.preview_drops = p.drops;
    }
    let processed = worker.join();
    drop(monitor);
    stats.lock().unwrap().monitor.close();
    if let Some(job) = job {
        job.join().map_err(|_| "revisit worker panic")?;
    }
    acquired?;
    tail?;
    processed.map_err(|_| "GPU worker panic")??;
    let s = stats.lock().unwrap();
    let state = if complete {
        "Unpaced full replay"
    } else if paced {
        "Replay"
    } else if p.count == 0 && c.stopped() {
        "Cancelled"
    } else {
        if wireless { "Wi-Fi idle" } else { "USB idle" }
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
    let color = if color_received == p.texture {
        format!("{} color", p.texture)
    } else {
        format!("{color_received} color received / {} previewed", p.texture)
    };
    let label = format!(
        "{state}{timing} · {hz:.2} Hz · {} pairs · {color} · {} queue drops · {} gaps · {} unmatched · peak {:.1} ms",
        p.count,
        p.drops,
        p.gaps,
        p.unpaired + p.sides.iter().flatten().count(),
        s.peak_ms
    );
    crate::console::report!("{} / {}", s.label(), label);
    if let Some(path) = record
        && let Ok(mut log) = std::fs::File::create_new(path.with_extension("timing.txt"))
    {
        use std::io::Write;
        if let Err(e) = pressure::write(&s, path) {
            crate::console::line(
                std::io::stderr().lock(),
                format_args!("performance log: {e}"),
            );
        }
        let _ = writeln!(
            log,
            "{label} · tracked {} · lost {} · returns {}",
            s.tracked, s.lost, s.returns
        );
        if let Some(w) = s.monitor.warning() {
            let _ = writeln!(
                log,
                "Alignment warning at tick {} · first {:.1} mm · peak {:.1} mm",
                w.tick, w.first_mm, w.peak_mm
            );
        }
    }
    Ok(label)
}
#[test]
#[ignore = "Requires an imported room pulse and a GPU. Offline only."]
fn room_preview_replay() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let take = PathBuf::from(std::env::var_os("DEPTHLAB_ROOM_TAKE").unwrap());
    let stats = Shared::default();
    {
        let mut s = stats.lock().unwrap();
        s.room = true;
        s.rgb.enable(true);
        s.show_sensors = true;
        s.recovery = depthlab_stereo::tracking::Recovery::Guarded;
        s.far = if std::env::var_os("DEPTHLAB_TRIAL_20M").is_some() {
            super::room::EXTENDED
        } else {
            super::room::FAR
        };
        s.complete_replay = std::env::var_os("DEPTHLAB_ROOM_PACED").is_none();
    }
    run(
        root,
        Source::Replay(take),
        Arc::default(),
        stats.clone(),
        None,
    )
    .unwrap();
    let mut s = stats.lock().unwrap();
    if let Some(p) = std::env::var_os("DEPTHLAB_ROOM_TRACE") {
        write_trace(&s, Path::new(&p)).unwrap();
    }
    if s.far == super::room::EXTENDED {
        let (_, n, z) = s.range_hint.expect("live range sample");
        println!("Most recent preview {n} distant points, center {z:?}");
    }
    let (points, colors, _, _) = s.rgb.take().expect("paired view")();
    let seen = colors.iter().filter(|c| c[3] != 0).count();
    println!("Room live RGB {seen}/{}", points.len());
    assert!(seen > 0);
    let f = s.fusion.lock().unwrap();
    println!(
        "room preview {} tracked / {} lost / {} triangles",
        s.tracked, s.lost, f.triangles
    );
    assert!(s.tracked >= 7 && f.triangles > 0 && f.error.is_none());
    if std::env::var_os("DEPTHLAB_ROOM_MOVING").is_some() {
        assert!(s.returns > 0 && s.tracked * 10 > 9 * (s.tracked + s.lost));
    }
}
#[test]
#[ignore = "Requires a local markerless scan with known drift and a GPU"]
fn replay_known_drift() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let take = PathBuf::from(std::env::var_os("DEPTHLAB_DRIFT_TAKE").unwrap());
    let stats = Shared::default();
    {
        let mut s = stats.lock().unwrap();
        s.recovery = depthlab_stereo::tracking::Recovery::Map;
        s.dense_preview = true;
        s.far = 550.;
        s.detail_retry = true;
    }
    run(
        root,
        Source::Replay(take),
        Arc::default(),
        stats.clone(),
        None,
    )
    .unwrap();
    let s = stats.lock().unwrap();
    println!(
        "tracked {} lost {} warning {:?}",
        s.tracked,
        s.lost,
        s.monitor.warning()
    );
    assert!(s.monitor.warning().is_some());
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
                    color: None,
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
        crate::console::report!(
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
        rate: depthlab_usb::wifi::Rate::Hz40,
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
                color: None,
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
    crate::console::report!(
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
    stats.lock().unwrap().recovery = if recovery {
        depthlab_stereo::tracking::Recovery::Sparse
    } else {
        Default::default()
    };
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
        crate::console::report!(
            "CPU raster 960x540 median {:.2} p95 {:.2} ms",
            times[15],
            times[28]
        );
    }
    if s.good == 0 {
        return Err("No usable depth".into());
    }
    crate::console::report!(
        "last frame {} points {} Z {:.3}",
        s.id,
        s.latest.as_ref().unwrap().len(),
        s.median
    );
    Ok(())
}
struct LiveSample {
    assessment: Option<depthlab_stereo::tracking::Assessment>,
    active: bool,
    pose: Option<depthlab_stereo::tracking::Pose>,
    matches: usize,
    conflict: bool,
    short: bool,
    gyro: bool,
    visual: bool,
}
pub(crate) const TRACE_COLUMNS: &str = "id,tick,points,median_z,processing_ms,active,matches,conflict,short,gyro,tx,ty,tz,qx,qy,qz,qw,visual";
pub(crate) const EVIDENCE_COLUMNS: &str = "info_x,info_y,info_z,info_rx,info_ry,info_rz,condition_ratio,ir_matches,color_links,gyro_error_rad,withheld,ambiguous,rejoined";

fn write_trace(stats: &Stats, path: &Path) -> Result<()> {
    let out = std::io::BufWriter::new(std::fs::File::create_new(path)?);
    trace_rows(stats, out)
}
fn trace_rows(stats: &Stats, mut out: impl std::io::Write) -> Result<()> {
    let guarded = stats.recovery == depthlab_stereo::tracking::Recovery::Guarded;
    if guarded {
        writeln!(out, "{TRACE_COLUMNS},{EVIDENCE_COLUMNS}")?;
    } else {
        writeln!(out, "{TRACE_COLUMNS}")?;
    }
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
            write!(
                out,
                "{},{},{},{},{},{},{},{}",
                t.x, t.y, t.z, q.i, q.j, q.k, q.w, f.visual
            )?;
        } else {
            write!(out, ",,,,,,,false")?;
        }
        if !guarded {
            writeln!(out)?;
        } else if let Some(a) = f.assessment {
            for v in a.axes {
                write!(out, ",{v}")?;
            }
            writeln!(
                out,
                ",{},{},{},{},{},{},{}",
                a.ratio,
                a.ir,
                a.color_links,
                a.gyro_error.unwrap_or(f32::NAN),
                a.held,
                a.ambiguous,
                a.recovered
            )?;
        } else {
            writeln!(out, ",,,,,,,,,,,,,")?;
        }
    }
    out.flush()?;
    Ok(())
}
#[derive(Default)]
struct Alerts {
    locked: Option<bool>,
    warned: bool,
}
impl Alerts {
    fn transition(&mut self, stable: usize, misses: usize, drift: bool) -> Option<bool> {
        // A local lock cannot clear a contradiction already recorded in the map.
        if drift && !self.warned {
            self.warned = true;
            self.locked = Some(false);
            return Some(false);
        }
        let next = if stable >= 4 {
            true
        } else if misses >= 4 && self.locked.is_some() {
            false
        } else {
            return None;
        };
        if self.locked == Some(next) {
            return None;
        }
        self.locked = Some(next);
        (!next || !self.warned).then_some(next)
    }
}
#[test]
fn scanner_feedback_debounces_and_skips_startup_loss() {
    let mut alerts = Alerts::default();
    for (stable, misses, want) in [
        (0, 8, None),
        (1, 0, None),
        (4, 0, Some(true)),
        (20, 0, None),
        (0, 2, None),
        (0, 5, Some(false)),
        (0, 8, None),
        (4, 0, Some(true)),
    ] {
        assert_eq!(alerts.transition(stable, misses, false), want)
    }
}
#[test]
fn drift_warns_once_without_sounding_a_false_return() {
    let mut a = Alerts::default();
    assert_eq!(a.transition(5, 0, false), Some(true));
    assert_eq!(a.transition(90, 0, true), Some(false));
    assert_eq!(a.transition(91, 0, true), None);
    assert_eq!(a.transition(100, 0, true), None);
    assert_eq!(a.transition(0, 4, true), Some(false));
    assert_eq!(a.transition(8, 0, true), None);
}
pub struct Options {
    pub connection: Option<super::connection::Link>,
    pub quality: super::quality::Quality,
    pub disk_first: bool,
    pub detail: bool,
    pub playback_only: bool,
    pub name: String,
    pub dir: PathBuf,
    pub key: bool,
    pub feedback: bool,
}
pub struct Live {
    connection: Option<super::connection::Link>,
    rgb: bool,
    lift: bool,
    leveled: bool,
    rgb_up: Option<[f32; 3]>,
    rgb_cloud: Option<super::viewport::Scene>,
    rgb_last: Option<Instant>,

    crop: Option<super::fine_panel::Panel>,
    fused: Option<super::viewport::Scene>,
    inset: Option<eframe::egui::TextureHandle>,
    sensors: super::sensors::Panel,
    use_fused: bool,
    isolation: String,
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
    detail_info: super::detail::Info,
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
        if !stats.interrupted.is_empty() {
            return "Recovered";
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
fn worker_failure(stats: &Stats, offline: bool, reason: &str) -> String {
    if stats.detail_building {
        return format!("Standard mesh retained. Detail processing stopped. {reason}");
    }
    if stats.building {
        let stage = match stats.standard_progress {
            Some((0, 0, 0)) => "extracting the standard mesh".into(),
            Some((0, n, total)) => format!("fusing room surfaces ({n} of {total} poses)"),
            Some((take, _, 0)) => format!("checking take {take}"),
            Some((take, n, total)) => format!("rebuilding take {take} ({n} of {total} pairs)"),
            None => "preparing the rebuild".into(),
        };
        return format!("Processing stopped while {stage}. {reason}");
    }
    if offline {
        format!("Offline worker stopped. {reason}")
    } else {
        format!("Capture stopped unexpectedly. Check the scanner before retrying. {reason}")
    }
}

impl Live {
    pub fn edited(&self) -> bool {
        self.scene
            .iter()
            .chain(&self.other_mesh)
            .any(|s| s.edited())
    }
    pub fn recipe(&self) -> Option<PathBuf> {
        (!self.running() && self.dest.with_extension("dlproj").is_file())
            .then(|| self.dest.with_extension("dlproj"))
    }
    pub fn running(&self) -> bool {
        self.job.is_some()
            || self
                .crop
                .as_ref()
                .is_some_and(super::fine_panel::Panel::busy)
    }
    pub fn poll(&mut self) {
        if self.job.as_ref().is_some_and(|j| j.is_finished()) {
            let result = self.job.take().unwrap().join();
            if result.is_err() {
                // The job has exited. Keep its last progress available to the UI and history.
                self.stats.clear_poison();
            }
            self.failed = !matches!(result, Ok(Ok(_))) || self.stats.lock().unwrap().mesh_failed;
            self.status = match result {
                Ok(Ok(v)) => v,
                Ok(Err(e)) => format!("{} failed / {e}", self.source),
                Err(p) => worker_failure(
                    &self.stats.lock().unwrap(),
                    self.offline,
                    super::rebuild::panic_reason(&*p),
                ),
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
    pub fn start_in(
        root: PathBuf,
        source: Source,
        mut project: super::project::Project,
        Options {
            connection,
            quality,
            disk_first,
            name,
            playback_only,
            detail,
            key,
            feedback,
            dir,
        }: Options,
    ) -> Self {
        let detail = detail
            && (quality != super::quality::Quality::Fast
                || !project.prefixes.is_empty()
                || matches!(source, Source::Replay(_)) && project.takes.is_empty());
        let stats = Shared::default();
        let control = Arc::<DepthControl>::default();
        let (c, s) = (control.clone(), stats.clone());
        let limit = match &source {
            Source::Usb(m) => m.session_seconds().saturating_sub(2),
            _ => 0,
        };
        let recovering =
            matches!(source, Source::Replay(_)) && !playback_only && project.takes.is_empty();
        let title = match &source {
            Source::Usb(_) if connection.as_ref().is_some_and(|l| l.route.is_some()) => format!(
                "{}Wi-Fi / {} fps / IR + white",
                if project.room { "Room / " } else { "" },
                connection
                    .as_ref()
                    .unwrap()
                    .profile(project.room)
                    .rate()
                    .hz()
            ),
            Source::Replay(_) if recovering => "Recover scan".to_owned(),
            Source::Replay(p) if project.takes.contains(p) => "Offline rebuild".into(),
            Source::Replay(_) => "Depth replay".to_owned(),
            Source::Usb(DepthMode::RapidFill(_)) if project.room => {
                "Room · USB · IR + white".into()
            }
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
            s.connection = connection.clone();
            s.detail_requested = detail;
            s.room = project.room;
            s.live_detail = rapid
                && !project.room
                && project.dense_preview
                && project.far > 0.
                && std::env::var("DEPTHLAB_PRECOMPUTE").as_deref() != Ok("0")
                && super::fair::free_ram() > 6 << 30;
            s.warm_enabled = s.live_detail
                && detail
                && !project.hybrid
                && !project.auto
                && project.layout.is_none()
                && project.takes.is_empty();
            s.standard_pitch =
                (s.warm_enabled && super::fair::free_ram() > 10 << 30).then_some(project.voxel);
            s.show_sensors = true;
            s.layout = project.layout.clone();
            s.hybrid = project.hybrid;
            s.recovery = project.recovery;
            s.auto = project.auto;
            s.dense_preview = project.dense_preview || playback_only;
            if rapid || matches!(source, Source::Replay(_)) {
                s.far = project.far;
            }
            if matches!(source, Source::Usb(DepthMode::RapidFill(_))) {
                control.buffer.enabled.store(
                    !disk_first
                        && matches!(
                            source,
                            Source::Usb(DepthMode::RapidFill(
                                depthlab_usb::sdk::ScanLimit::UntilStop
                            ))
                        ),
                    std::sync::atomic::Ordering::Release,
                );
                control.exposure.enable();
                if project.room {
                    control
                        .room_response
                        .store(true, std::sync::atomic::Ordering::Release);
                    // Request the validated mid exposure once the firmware
                    // session has confirmed the normal optical response.
                    control.exposure.step(true);
                }
                s.preview = project.preview.take();
                s.keep_preview = true;
                s.timed_seconds = (limit > 0).then_some(limit as u32);
            }
            s.rapid = rapid;
            s.detail_retry =
                !project.room && (rapid || matches!(source, Source::Replay(_))) && !s.hybrid;
            control
                .key_start
                .store(key && rapid, std::sync::atomic::Ordering::Release);
            s.feedback = feedback && rapid;
        }
        let log = dest.with_extension("csv");
        let dest_mesh = dest.with_extension("ply");
        let mut path = match &source {
            Source::Replay(p) => p.clone(),
            _ => dest.with_extension("dlfr"),
        };
        let replay = matches!(source, Source::Replay(_));
        let requests = super::processing::Requests::default();
        let r = requests.clone();
        let job = thread::spawn(move || {
            let finish_only = replay && !playback_only && project.takes.contains(&path);
            let manual = matches!(source, Source::Usb(DepthMode::RapidFill(_))) && limit == 0;
            let mut recover = recovering;
            let mut result = if recovering {
                String::new()
            } else if finish_only {
                "Offline rebuild".to_owned()
            } else {
                if manual {
                    super::interrupted::intent(&project, &path)
                        .map_err(|e| format!("Unable to save scan setup. {e}"))?;
                }
                let trial = run(
                    root.clone(),
                    source,
                    c.clone(),
                    s.clone(),
                    rapid.then_some(path.as_path()),
                );
                if manual && !path.exists() && !path.with_extension("partial").exists() {
                    super::interrupted::published(&path);
                }
                match trial {
                    Ok(result) => result,
                    Err(e) if !rapid => return Err(e.to_string()),
                    Err(e) => {
                        let note = capture_failure::preserve(&path, &c, &s, &e.to_string());
                        if !manual {
                            return Err(note);
                        }
                        if !path.is_file() {
                            path = path.with_extension("partial");
                        }
                        s.lock().unwrap_or_else(|e| e.into_inner()).interrupted = note.clone();
                        if !super::interrupted::candidate(&path) {
                            return Err(note);
                        }
                        recover = true;
                        note
                    }
                }
            };
            if recover {
                {
                    let mut state = s.lock().unwrap();
                    state.checking = true;
                    state.building = true;
                    state.detail_requested = false;
                    state.started = Some(Instant::now());
                }
                let checked = super::interrupted::restore(&path);
                s.lock().unwrap().checking = false;
                let (saved, why) =
                    checked.map_err(|e| format!("{result} / Recovery unavailable. {e}"))?;
                project = saved;
                result.push_str(&format!("\nRecovered recording / {why}"));
            }
            let (warm, integrated) = {
                let mut state = s.lock().unwrap();
                (std::mem::take(&mut state.warm), state.integrated.take())
            };
            if rapid
                && !recover
                && c.exposure.status().is_some()
                && let Err(e) = capture_failure::save_text(
                    &path.with_extension("exposure.csv"),
                    &c.exposure.log(),
                )
            {
                result.push_str(&format!(" / Exposure log unavailable {e}"));
            }
            if rapid
                && !recover
                && let Err(e) = write_trace(&s.lock().unwrap(), &log)
            {
                result.push_str(&format!(" · CSV failed: {e}"));
            }
            if replay && playback_only {
                return Ok(result);
            }
            if (rapid || replay) && (recover || !c.stopped()) && path.exists() {
                let save_only = c.disk_stop.load(std::sync::atomic::Ordering::Acquire);
                if !project.takes.contains(&path) {
                    project.add(&path).map_err(|e| e.to_string())?;
                    project.preview = s.lock().unwrap().preview.take();
                }
                let full = detail
                    && !save_only
                    && (rapid || finish_only || recover)
                    && project.stereo_detail();
                {
                    let mut state = s.lock().unwrap();
                    state.building = !save_only;
                    state.started = Some(Instant::now());
                    state.detail_requested = full;
                }
                let recipe = dest_mesh.with_extension("dlproj");
                project.save(&recipe).map_err(|e| e.to_string())?;
                if manual || recovering {
                    super::interrupted::published(&path);
                }
                super::layers::save_title(&recipe, &name);
                s.lock().unwrap().project = Some(project.clone());
                if save_only {
                    return Ok("Low disk space or free space unavailable. Recording saved. Free space and rebuild from the project.".into());
                }
                match super::scan::build_prepared(
                    &root,
                    &project,
                    &dest_mesh,
                    integrated,
                    |take, n, total| {
                        s.lock().unwrap().standard_progress = Some((take, n, total));
                        r.checkpoint()
                    },
                ) {
                    Ok((msg, pts, actual_pitch)) => {
                        if let Some(p) = &mut s.lock().unwrap().project {
                            p.voxel = actual_pitch;
                        }
                        result.push_str(&format!(" / {msg}"));
                        s.lock().unwrap().surface = Some(pts);
                        if full {
                            {
                                let mut state = s.lock().unwrap();
                                state.detail_building = true;
                                state.started_detail = Some(Instant::now());
                            }
                            let out = dest_mesh.with_extension("detail");
                            let detail_result =
                                std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                                    super::detail::controlled(
                                        &root,
                                        &path,
                                        &dest_mesh.with_extension("poses.csv"),
                                        &out,
                                        super::detail::Job {
                                            limit: project.prefixes.get(&path).copied(),
                                            source: project.source_recipe.as_deref(),
                                            standard_pitch: actual_pitch,
                                            quality,
                                        },
                                        &r.cancel,
                                        warm,
                                    )
                                }))
                                .unwrap_or_else(|p| {
                                    Err(format!(
                                        "Detail worker stopped. {}",
                                        super::rebuild::panic_reason(&*p)
                                    )
                                    .into())
                                });
                            match detail_result {
                                Ok(mesh) => {
                                    let mut scene = super::scan::render(mesh);
                                    super::support::apply(&out.join("scene.ply"), &mut scene);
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
                                    // The standard surface already committed. Report an unavailable
                                    // enhancement independently of a cancelled or failed core job.
                                    s.lock().unwrap().mesh_failed = r.cancelled();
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
        let use_fused = !stats.lock().unwrap().room;
        Self {
            use_fused,
            rgb: false,
            lift: true,
            leveled: true,
            rgb_up: None,
            rgb_cloud: None,
            rgb_last: None,

            isolation: String::new(),
            crop: None,
            fused: None,
            inset: None,
            sensors: Default::default(),
            progress: None,
            requests,
            since: Instant::now(),
            failed: false,
            offline: replay,
            other_mesh: None,
            showing_detail: false,
            detail_info: Default::default(),
            control,
            stats,
            job: Some(job),
            scene: None,
            status: String::new(),
            connection,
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
        let (building, requested, detail) = {
            let s = self.stats.lock().unwrap();
            (s.building, s.detail_requested, s.detail_building)
        };
        {
            let state = self.stats.lock().unwrap();
            if !state.interrupted.is_empty() {
                ui.colored_label(Color32::YELLOW,"Capture interrupted. Check that both lights are off before reconnecting. If still lit, power off the scanner.");
                if state.room
                    && state
                        .interrupted
                        .contains("Sustained camera brightness response lost")
                {
                    ui.label("The cameras could no longer confirm illumination during the sweep. Restart near a textured surface and keep part of it in view as you turn.");
                } else if state.room && state.interrupted.contains("brightness") {
                    ui.label("Light response too weak. Start about 1 m from a textured corner or door frame. Hold still until tracking begins, then aim farther.");
                }
                ui.collapsing("Capture fault", |ui| {
                    ui.label(&state.interrupted);
                });
            }
            if state.checking {
                ui.horizontal(|ui|{ui.spinner(); ui.label("Checking interrupted recording and locating the last complete stereo pair…");});
            }
        }
        if active && building && !self.stats.lock().unwrap().checking {
            let (standard, start, started_detail) = {
                let s = self.stats.lock().unwrap();
                (s.standard_progress, s.started, s.started_detail)
            };
            let progress = self.progress.get_or_insert_with(Default::default);
            progress.set_times(start, started_detail);
            progress.ui(ui, &self.dest, &self.requests, detail, requested, standard);
        }
        use std::sync::atomic::Ordering::Acquire;
        let (pts, id, z, held, tracking, warning) = {
            let mut s = self.stats.lock().unwrap();
            (
                s.latest.take(),
                s.id,
                s.median,
                s.held,
                s.tracking.clone(),
                s.monitor.warning(),
            )
        };
        let stage = self.control.stage.load(Acquire);
        #[cfg(windows)]
        if !self.offline
            && let Some(link) = &self.connection
            && link.route.is_some()
        {
            let target = self.stats.lock().unwrap().wifi_rate;
            let net = &self.control.network;
            if net.shutdown_fault.load(Acquire) {
                ui.colored_label(
                    Color32::LIGHT_RED,
                    RichText::new("Power off the scanner now. Wireless shutdown is unconfirmed.")
                        .strong()
                        .size(18.),
                );
            }
            let missing = net.stereo_lost.load(Acquire);
            let rgb = net.rgb_lost.load(Acquire);
            let late = net.delayed.load(Acquire);
            ui.horizontal_wrapped(|ui|{
                if !link.ready(){link.status(ui);}
                else if active && !building{
                    link.radio(ui);
                    let fps=net.fps.load(Acquire);
                    let delay=net.roundtrip.load(Acquire);
                    if stage==4 && (delay>150 || (fps>0 && target.is_some_and(|rate|rate.slow(fps)))){
                        ui.colored_label(Color32::YELLOW,format!("Slow delivery  {fps} fps / {delay} ms status"));
                    }else if fps>0 && let Some(rate)=target {ui.small(format!("{fps} / {} fps stereo   {delay} ms status",rate.hz()));}
                }
                if late>0{ui.colored_label(Color32::YELLOW,format!("{late} late stereo deliveries"));}
                if missing+rgb>0{
                    ui.colored_label(Color32::YELLOW,format!("Missing frames   {missing} stereo / {rgb} color")).on_hover_text("Check wireless range and network traffic. Frame ID gaps can also originate on the scanner.");
                }
            });
        }
        let preparing = active && !self.offline && !building && stage < 4;
        let settling = active && !building && stage == 5;
        let scanning = active
            && !self.offline
            && !building
            && !settling
            && self.control.active_ir.load(Acquire);
        if active {
            ui.ctx().request_repaint_after(Duration::from_millis(15));
        }
        if let Some(w) = warning {
            ui.colored_label(
                Color32::LIGHT_RED,
                RichText::new(format!(
                    "Alignment warning · {:.1} mm peak mismatch",
                    w.peak_mm
                ))
                .strong()
                .size(17.),
            );
            ui.label(if scanning {
                "Stop and inspect for duplicate surfaces. The recording is still running."
            } else {
                "Check for duplicate surfaces before measuring or continuing this scan."
            });
        }
        if active && !building {
            let escape = closing || ui.input(|i| i.key_pressed(Key::Escape));
            ui.horizontal_wrapped(|ui| {
                if self.control.paused() || self.control.stopped() || settling {
                    ui.spinner();
                    ui.label(if self.control.ir_ack_ms.load(Acquire) > 0 {
                        "Lights off. Checking the recording..."
                    } else {
                        "Stopping the scanner..."
                    });
                } else if scanning {
                    if ui
                        .add(
                            Button::new(
                                RichText::new("Stop and build mesh")
                                    .strong()
                                    .color(Color32::BLACK),
                            )
                            .fill(super::MINT)
                            .min_size(vec2(184., 36.)),
                        )
                        .clicked()
                        || escape
                        || ui.input(|i| i.key_pressed(Key::Space))
                    {
                        self.control.pause();
                    }
                    if let Some(start) = self.control.light_start.get() {
                        let t = start.elapsed().as_secs();
                        ui.strong(format!("{:02}:{:02}", t / 60, t % 60));
                    }
                    ui.colored_label(super::MUTED, "Scan or Space to stop");
                    if self.control.room_response.load(Acquire)
                        && self.control.optical_response.load(Acquire)
                        && self.control.room_weak.load(Acquire)
                    {
                        ui.colored_label(
                            Color32::YELLOW,
                            "Weak light return. Move closer or aim at a corner.",
                        );
                    } else if let Some(msg) = self.stats.lock().unwrap().ir_advice {
                        ui.colored_label(Color32::YELLOW, msg);
                    }
                    if let Some((ack, request, _)) = self.control.exposure.status() {
                        ui.separator();
                        ui.label("Exposure");
                        if ui
                            .add_enabled(request > 650, Button::new("\u{2212}"))
                            .clicked()
                        {
                            self.control.exposure.step(false);
                        }
                        ui.label(if ack != request {
                            "Adjusting..."
                        } else {
                            match ack {
                                650 => "Low",
                                2000 => "Medium",
                                _ => "High",
                            }
                        });
                        if ui.add_enabled(request < 4000, Button::new("+")).clicked() {
                            self.control.exposure.step(true);
                        }
                    }
                    let free = self.control.free_bytes.load(Acquire) as f64 / 1e9;
                    if free > 0. {
                        ui.colored_label(super::MUTED, format!("{free:.1} GB free"));
                    }
                } else {
                    if ui
                        .button(if self.offline {
                            "End replay"
                        } else {
                            "Cancel preparation"
                        })
                        .clicked()
                        || escape
                    {
                        self.control.stop();
                    }
                    if self.control.armed.load(Acquire) {
                        ui.label(
                            RichText::new(
                                "Ready   /   Press Scan on the scanner within 30 seconds",
                            )
                            .color(super::MINT)
                            .strong()
                            .size(18.),
                        );
                    } else if !self.offline {
                        ui.spinner();
                        ui.label(match stage {
                            1 => "Checking scanner connection...",
                            2 => "Preparing cameras...",
                            3 => "Checking room light...",
                            _ => "Preparing scanner...",
                        });
                    }
                }
            });
            let buffer = &self.control.buffer;
            if buffer.enabled.load(Acquire) && (scanning || settling) {
                let pending = buffer.pending.load(Acquire) as f64 / 1e9;
                let resident = buffer.resident.load(Acquire) as f64 / 1e9;
                let saved = buffer.written.load(Acquire) as f64 / 1e9;
                ui.small(if settling {
                    format!("Saving recording   {pending:.2} GB remaining")
                } else if buffer.spilling.load(Acquire) {
                    format!("Switched to disk   {saved:.2} GB written   /   {pending:.2} GB queued")
                } else {
                    format!("RAM   {resident:.2} GB packed   /   {pending:.2} GB to save on Stop")
                });
            }
            if scanning {
                let s = self.stats.lock().unwrap();
                ui.horizontal_wrapped(|ui| {
                    ui.small(format!(
                        "Recording   {} pairs   /   {} gaps",
                        s.received, s.input_gaps
                    ));
                    ui.separator();
                    ui.small(format!("Preview   {} skipped", s.preview_drops));
                    ui.separator();
                    ui.small(format!(
                        "Tracking   {} accepted   /   {} lost",
                        s.tracked, s.lost
                    ));
                });
            }
            if (scanning || self.offline)
                && !tracking.is_empty()
                && (warning.is_none() || !tracking.starts_with("Tracking ·"))
            {
                let tracking = if tracking.starts_with("Tracking \u{b7}") {
                    if tracking.contains("beyond far limit") {
                        "Move closer to the object"
                    } else {
                        "Tracking"
                    }
                } else {
                    tracking.as_str()
                };
                ui.colored_label(
                    if tracking == "Tracking" {
                        super::MINT
                    } else {
                        Color32::YELLOW
                    },
                    RichText::new(tracking).strong().size(17.),
                );
            }
        } else if !active {
            back = ui.button("Back to project").clicked();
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
            if self.failed
                || self.status.contains("Standard mesh retained.")
                || self.control.disk_stop.load(Acquire)
            {
                let warning = if self.status.contains("Standard mesh retained") {
                    "Standard mesh saved. Detail could not finish."
                } else if self.status.contains("Arm cancelled") {
                    "Preparation cancelled or timed out. Return to your project to try again."
                } else if self.status.contains("mesh error") {
                    "Recording saved. Mesh reconstruction failed. Check the details before retrying."
                } else if self.control.disk_stop.load(Acquire) {
                    "Recording stopped for low disk space. Free space before rebuilding."
                } else {
                    self.status
                        .lines()
                        .next()
                        .unwrap_or("The scan stopped. Check the scanner before restarting.")
                };
                ui.colored_label(Color32::YELLOW, warning);
                if let Some((_, why)) = self.status.split_once("Standard mesh retained. ") {
                    ui.label(why.split(" See ").next().unwrap_or(why));
                }
                ui.collapsing("Details", |ui| {
                    ui.label(&self.status);
                });
            } else if self.dest.with_extension("ply").is_file() {
                ui.colored_label(
                    super::MINT,
                    if self.status.contains("Single stationary view only") {
                        "Single view saved. No aligned mesh."
                    } else {
                        "Mesh saved to project"
                    },
                );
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
            self.detail_info = super::detail::Info::load(&self.dest.with_extension("detail"));
            self.showing_detail = true;
        }
        let (feed, track, camera, building, view, up, room_view) = {
            let mut s = self.stats.lock().unwrap();
            (
                s.fusion.clone(),
                s.trajectory.clone(),
                s.camera.take(),
                s.building,
                s.view,
                s.room_up,
                s.room,
            )
        };
        if let Some(img) = camera {
            self.inset = Some(
                ui.ctx()
                    .load_texture("instant depth", img, TextureOptions::NEAREST),
            );
        }
        let (scene, err, fine, cached) = {
            let mut f = feed.lock().unwrap();
            f.room_mesh_visible = self.use_fused && !self.rgb;
            (f.surface.take(), f.error.clone(), f.fine.clone(), f.cached)
        };
        if let Some(surface) = scene {
            if let Some(old) = &mut self.fused {
                old.refresh_surface(surface)
            } else {
                self.fused = Some(surface);
            }
        }
        let stationary = self.scene.as_ref().is_some_and(|s| s.is_station());
        let final_mesh = self.scene.as_ref().is_some_and(|s| !s.faces.is_empty()) || stationary;
        if self.rgb && (final_mesh || building) {
            self.rgb = false;
            self.stats.lock().unwrap().rgb.enable(false);
            self.rgb_cloud = None;
        }
        if final_mesh {
            if self.fused.take().is_some() || fine.is_some() {
                feed.lock().unwrap().fine = None;
            }
            if let Some((short, note)) = self.detail_info.summary() {
                ui.colored_label(super::MUTED, short).on_hover_text(note);
            }
            if let Some(note) = &self.detail_info.partial {
                ui.colored_label(Color32::YELLOW, note);
            }
            ui.horizontal_wrapped(|ui| {
                if let (Some(other), Some(shown)) = (&mut self.other_mesh, &mut self.scene) {
                    let old = self.showing_detail;
                    ui.selectable_value(&mut self.showing_detail, false, "Standard");
                    ui.selectable_value(&mut self.showing_detail, true, self.detail_info.label());
                    if old != self.showing_detail {
                        shown.copy_view(other);
                        std::mem::swap(shown, other);
                        self.isolation.clear();
                    }
                }
                let (name, file) = if self.showing_detail {
                    (
                        self.detail_info.caption(),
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
                ui.colored_label(
                    super::MINT,
                    if stationary {
                        "Stationary points only".to_owned()
                    } else {
                        name
                    },
                );
                if ui
                    .small_button(if stationary {
                        "Copy cloud path"
                    } else {
                        "Copy mesh path"
                    })
                    .clicked()
                {
                    ui.ctx().copy_text(file.display().to_string());
                }
            });
        }
        ui.horizontal_top(|ui| {
        if !final_mesh && (track.locked > 0 || self.inset.is_some() || (active&&!building&&!preparing&&!settling)) {
            ui.vertical(|ui|{
            ui.set_width(216.);
            ScrollArea::vertical().id_salt("instruments").show(ui,|ui|{
            ui.set_width(208.);
            ui.spacing_mut().item_spacing=vec2(6.,5.);
            if !building && (active || self.rgb_cloud.is_some()){
                ui.horizontal(|ui|{
                    let old=self.rgb;
                    if room_view {
                        if ui.selectable_label(!self.rgb && !self.use_fused,"Points").on_hover_text("Live depth points over accumulated room coverage").clicked(){
                            self.use_fused=false;
                            self.rgb=false;
                        }
                        if ui.selectable_label(!self.rgb && self.use_fused,"Mesh").on_hover_text("Show the fused surface as it updates").clicked(){
                            self.use_fused=true;
                            self.rgb=false;
                        }
                    } else {
                        ui.selectable_value(&mut self.rgb,false,"Map").on_hover_text("Accumulated surface and tracking");
                    }
                    ui.selectable_value(&mut self.rgb,true,if room_view{"RGB"}else{"RGB depth"}).on_hover_text("Current depth points with synchronized camera colors. Mapping continues in the background.");
                    if self.rgb!=old{
                        self.stats.lock().unwrap().rgb.enable(self.rgb);
                        self.rgb_last=None;
                        self.rgb_cloud=None;
                    }
                });
                ui.checkbox(&mut self.lift,"Auto brightness").on_hover_text("Brighten the color camera and RGB depth for display. Histograms show original values.");
                if self.rgb{
                    if self.rgb_last.is_none(){ui.small("Waiting for matching RGB and depth. Showing map.");}
                    else if self.rgb_last.is_some_and(|t|t.elapsed()>Duration::from_millis(1000)){ui.colored_label(Color32::YELLOW,"Last RGB frame held");}
                    else {ui.small("Current frame only. Gray outside camera coverage.");}
                }
                let (room,far,hint) = {let s=self.stats.lock().unwrap(); (s.room,s.far,s.range_hint)};
                if room {
                    if !self.rgb {
                        if self.use_fused && self.fused.is_none() {
                            ui.small("Showing points until the first mesh is ready.");
                        } else if !self.use_fused {
                            ui.small("Live points over the room map. Warm colors are closer.");
                        }
                    }
                    ui.add_enabled(up.is_some(),Checkbox::new(&mut self.leveled,"Gravity")).on_hover_text("Level the map and RGB depth using the scanner IMU.").on_disabled_hover_text("Hold steady briefly while tracking to establish vertical.");
                }
                if room && far==super::room::EXTENDED {
                    ui.colored_label(super::MINT,"Room  /  20 m trial");
                    if let Some((_,n,center))=hint.filter(|(at,_,_)|at.elapsed()<Duration::from_secs(1)) {
                        ui.label(center.map_or_else(||"Center uncertain".into(),|z|format!("Center ~{:.1} m",z/1000.)));
                        ui.small(format!("{n} preview points beyond 3.4 m"));
                    }else{ui.small("Waiting for range sample");}
                    ui.small("Mesh to 3.4 m. Repeated distant points appear in Room layers. Pause for a range view.");
                } else if room{
                    ui.colored_label(super::MINT,"Room  /  3.4 m limit");
                    ui.small(if track.valid {"Pause at corners for more detail."}else{"Show the floor and a nearby edge."});
                }
            }
            if active&&!building{
            let (samples, far) = {
                let mut s = self.stats.lock().unwrap();
                (std::mem::take(&mut s.sensor_frames), s.far)
            };
            self.sensors.update(ui.ctx(), samples, self.lift);
            self.sensors.ui(ui, z, far);
            ui.separator();}
            if track.locked>0||self.inset.is_some(){
                ui.vertical(|ui| {
                    ui.strong(if track.valid {
                        "Scanner view"
                    } else if room_view && track.locked>0 && !self.rgb && !building && !final_mesh {
                        "Map held / live depth below"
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
                    if !revisit.is_empty() && track.valid && warning.is_none() {
                        ui.colored_label(
                            if revisit.starts_with("Drift") {
                                Color32::LIGHT_RED
                            } else {
                                Color32::LIGHT_BLUE
                            },
                            revisit,
                        );
                    }
                    let summary=self.stats.lock().unwrap().quality.clone();
                    if !summary.is_empty(){ui.colored_label(super::MUTED,summary);}
                    if !room_view && !self.rgb && self.fused.is_some(){ui.checkbox(&mut self.use_fused,"Show live surface");}
                    if active && !building && cached>0 {
                        ui.small(format!("{cached} depth maps prepared")).on_hover_text("Finish rechecks each pair and its calibration before using this work.");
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
        if !active && final_mesh && !stationary && !self.edited(){
        ui.collapsing("Additional processing",|ui|{
        ui.small("These operations use the original mesh.");
        if !active
            && final_mesh
            && let Some(project) = self.project()
            && project.layout.is_none()
            && !project.room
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
                    self.detail_info.pitch.unwrap_or(0.38)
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
        });}
        if self.rgb{
            let pair=self.stats.lock().unwrap().rgb.take();
            if let Some(sample)=pair{
                let (points,colors,eye,local_up)=sample();
                self.rgb_up=local_up;
                if let Some(cloud)=&mut self.rgb_cloud{cloud.replace(points)}
                else{self.rgb_cloud=Some(super::viewport::Scene::new(points));}
                self.rgb_cloud.as_mut().unwrap().instant_rgb(colors,eye);
                self.rgb_last=Some(Instant::now());
            }
        }
        let instant=self.rgb && self.rgb_cloud.is_some() && !final_mesh;
        let show_mesh =
            !instant && self.use_fused && self.fused.is_some() && !final_mesh && (track.valid || building || room_view);
        if let Some(scene) = if instant { &mut self.rgb_cloud } else if show_mesh {
            &mut self.fused
        } else {
            &mut self.scene
        } {
            if instant {scene.show_bright_rgb(self.lift);}
            scene.room_points = room_view && !instant && !show_mesh && !final_mesh;
            if !final_mesh{
                scene.set_up(if !self.leveled{None}else if instant{self.rgb_up}else{up});
            }
            if !final_mesh && !instant && let Some(v) = view {
                scene.scanner_view(v);
            }
            if held && active && !settling && !preparing && !building {ui.colored_label(Color32::YELLOW,"Low texture. Holding the last view.");}
            let start = Instant::now();
            if final_mesh {
                let path = if self.showing_detail {
                    self.dest.with_extension("detail").join("scene.ply")
                } else {
                    self.dest.with_extension("ply")
                };
                scene.inspect(ui, &path);
            } else {
                scene.preview(ui, &self.dest.with_extension(format!("{id}.ply")),fine.as_ref().filter(|_|show_mesh));
            }
            let elapsed = start.elapsed();
            if active && let Ok(mut s) = self.stats.try_lock() {
                s.ui_time += elapsed;
                s.ui_calls += 1;
            }
        } else if building && active {
            ui.add_space(26.);
            ui.heading("Rebuilding from the recording");
            ui.label("Your mesh will open automatically when it is ready.");

        } else if preparing || settling {
            ui.add_space(10.);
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
            ui.label("Waiting for the first view...");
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
    fn offline_failure_keeps_the_cause_and_last_stage_without_device_advice() {
        let err = String::from("failed printing to stdout");
        let mut stats = Stats {
            building: true,
            standard_progress: Some((1, 5850, 5850)),
            ..Default::default()
        };
        let cause = crate::rebuild::panic_reason(&err);
        let message = worker_failure(&stats, true, cause);
        assert!(message.contains(&err));
        assert!(message.contains("5850 of 5850"));
        assert!(!message.contains("scanner"));
        stats.standard_progress = Some((0, 0, 0));
        assert!(worker_failure(&stats, true, cause).contains("extracting"));
        stats.detail_building = true;
        let detail = worker_failure(&stats, true, crate::rebuild::panic_reason(&"read error"));
        assert!(detail.starts_with("Standard mesh retained. "));
        assert!(detail.contains("read error"));
        assert!(worker_failure(&Stats::default(), false, cause).contains("Check the scanner"));
    }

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
        s.interrupted = "brightness".into();
        assert_eq!(state(&s, false), "Recovered");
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
            color: None,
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
    fn profile_aware_gaps_at_wrap() {
        use depthlab_usb::wifi::Rate;
        let plane = vec![0; 1536 * 1264];
        for rate in [Rate::Hz20, Rate::Hz25, Rate::Hz30, Rate::Hz40] {
            let mut p = Pairer {
                rate,
                ..Default::default()
            };
            for (i, n) in [0u32, 1, 2, 4, 5].into_iter().enumerate() {
                let id = (u32::MAX - 1).wrapping_add(n);
                let ticks = (u32::MAX - 400).wrapping_add(n * 10000 / rate.hz());
                for channel in 0..2 {
                    let pair = p
                        .accept(Frame {
                            channel,
                            id,
                            ticks,
                            packet: &plane,
                        })
                        .unwrap();
                    assert_eq!(pair.is_some(), channel == 1);
                }
                assert_eq!(p.gaps, usize::from(i >= 3));
            }
        }
    }
    #[test]
    fn room_sync_handles_reordering_rollover_and_missing_color() {
        let packet = vec![0; 64 + 1920 * 1200];
        let mut p = Pairer {
            sync_room: true,
            use_color: true,
            ..Default::default()
        };
        let mut push = |channel, id, ticks| {
            p.accept(Frame {
                channel,
                id,
                ticks,
                packet: &packet,
            })
            .unwrap()
        };
        let t = u32::MAX - 10;
        assert!(push(0, 1, t).is_none() && push(1, 1, t).is_none());
        let first = push(2, 55, 29).unwrap();
        assert_eq!(first.color.unwrap().0, 29);
        assert!(push(2, 56, 509).is_none());
        assert!(push(0, 2, 489).is_none());
        assert_eq!(push(1, 2, 489).unwrap().color.unwrap().0, 509);
        assert!(push(0, 3, 989).is_none() && push(1, 3, 989).is_none());
        assert!(push(0, 4, 1489).is_none());
        let expired = push(1, 4, 1489).unwrap();
        assert!(expired.color.is_none());
        assert_eq!(expired.left.id, 3);
        assert!(push(2, 57, 1029).is_none());
        assert_eq!(push(2, 58, 1529).unwrap().left.id, 4);
        assert!(p.pending.is_none());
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

#[cfg(test)]
#[path = "live_bench.rs"]
mod live_bench;

#[cfg(windows)]
#[test]
#[ignore = "Attended Wi-Fi room scan. Physical key, IR + white, 4 or 8 seconds"]
fn wireless_studio_trial() -> Result<()> {
    use std::sync::atomic::Ordering::{Acquire, Release};
    let permission = if std::env::var("DL_FAST").as_deref() == Ok("25-moving") {
        "wifi-8s"
    } else {
        "wifi-4s"
    };
    if std::env::var("DEPTHLAB_ATTENDED").as_deref() != Ok(permission) {
        return Err("Operator required".into());
    }
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let fast = std::env::var("DL_FAST").unwrap_or_default();
    let (profile, seconds) = match fast.as_str() {
        "" => (depthlab_usb::wifi::Profile::Full, 4),
        "25" => (depthlab_usb::wifi::Profile::Motion, 4),
        "25-moving" => (depthlab_usb::wifi::Profile::Motion, 8),
        _ => return Err("unsupported supervised trial".into()),
    };
    let output = root.join(if fast.is_empty() {
        "local/E186"
    } else {
        "local/E187"
    });
    let path = output.join(format!("trial-{}.dlfr", std::process::id()));
    let stats = Shared::default();
    let c = Arc::<DepthControl>::default();
    c.key_start.store(true, Release);
    c.stop_after_secs.store(seconds, Release);
    c.room_response.store(true, Release);
    c.exposure.enable();
    c.exposure.step(true);
    {
        let mut s = stats.lock().unwrap();
        s.connection = Some(super::connection::Connection::open(
            &root,
            Some(depthlab_usb::wifi::Route::DIRECT),
        )?);
        s.connection.as_ref().unwrap().set_profile(true, profile);
        s.room = true;
        s.rapid = true;
        s.rgb.enable(true);
        s.far = super::room::FAR;
        s.show_sensors = true;
        s.recovery = depthlab_stereo::tracking::Recovery::Guarded;
    }
    let beat = Arc::downgrade(&c);
    thread::spawn(move || {
        let mut shown = false;
        while let Some(c) = beat.upgrade() {
            c.heartbeat();
            if c.armed.load(Acquire) && !shown {
                println!("ARMED - tap Scan once");
                shown = true;
            }
            drop(c);
            thread::sleep(Duration::from_millis(20));
        }
    });
    println!("Saving to {}", path.display());
    let result = run(
        root,
        Source::Usb(DepthMode::RapidFill(
            depthlab_usb::sdk::ScanLimit::UntilStop,
        )),
        c.clone(),
        stats.clone(),
        Some(&path),
    );
    let s = stats.lock().unwrap();
    println!(
        "Tracking {} lost {}, frames {} preview skipped {}. Delivery {} fps, lost {} stereo {} RGB, {} delayed",
        s.tracked,
        s.lost,
        s.received,
        s.preview_drops,
        c.network.fps.load(Acquire),
        c.network.stereo_lost.load(Acquire),
        c.network.rgb_lost.load(Acquire),
        c.network.delayed.load(Acquire)
    );
    println!("{}", result?);
    Ok(())
}

#[cfg(test)]
#[path = "wireless_bench.rs"]
mod wireless_bench;
