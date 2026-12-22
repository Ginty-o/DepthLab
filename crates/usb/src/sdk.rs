//! Typed control surface. A future relay can implement these traits without a local USB handle.
use crate::{
    Result,
    health::Health,
    recording::{Frame, Report},
};
use std::time::Duration;
#[derive(Debug, PartialEq, Eq)]
pub struct Link {
    pub channel: u8,
    pub state: u8,
    pub round_trip: Duration,
}
#[derive(Debug)]
pub struct CameraRanges {
    pub selector: u8,
    pub gain: std::ops::RangeInclusive<u16>,
    pub exposure: std::ops::RangeInclusive<u16>,
    pub usb_period: std::ops::RangeInclusive<u16>,
    pub wifi_period: std::ops::RangeInclusive<u16>,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cue {
    Calibration,
    Failure,
}
impl std::str::FromStr for Cue {
    type Err = &'static str;
    fn from_str(s: &str) -> std::result::Result<Self, Self::Err> {
        match s {
            "calibration" => Ok(Self::Calibration),
            "failure" => Ok(Self::Failure),
            _ => Err("Expected calibration or failure"),
        }
    }
}
pub trait Controls {
    fn cue(&mut self, cue: Cue) -> Result<()>;
    fn modes(&mut self) -> Result<(u8, u8)>;
    fn white_balance(&mut self) -> Result<[u8; 3]>;
    fn calibration_info(&mut self) -> Result<(String, [Vec<u8>; 3])>;
    fn camera_ranges(&mut self) -> Result<Vec<CameraRanges>>;
    fn camera_limits(&mut self) -> Result<[(u16, u16); 2]>;
    fn gestures(&mut self) -> Result<crate::keys::Keys> {
        Ok(self.keys()?.into())
    }

    fn link(&mut self) -> Result<Link>;
    fn health(&mut self) -> Result<Health>;
    fn keys(&mut self) -> Result<[u8; 3]>;
    fn fan(&mut self) -> Result<(u8, u8)>;
    fn saved_white_balance(&mut self) -> Result<[f32; 4]>;
}
pub trait Acquisition {
    fn ambient(
        &mut self,
        seconds: u64,
        sink: &mut dyn FnMut(Frame<'_>) -> Result<()>,
    ) -> Result<usize>;
}
#[cfg(windows)]
pub struct Usb;
#[cfg(windows)]
impl Controls for Usb {
    fn cue(&mut self, cue: Cue) -> Result<()> {
        crate::status::StatusClient::open()?.cue(match cue {
            Cue::Calibration => "calibration",
            Cue::Failure => "failure",
        })
    }
    fn modes(&mut self) -> Result<(u8, u8)> {
        let mut c = crate::status::StatusClient::open()?;
        Ok((c.camera_mode()?, c.imu_switch()?))
    }
    fn white_balance(&mut self) -> Result<[u8; 3]> {
        crate::status::StatusClient::open()?.white_balance()
    }
    fn calibration_info(&mut self) -> Result<(String, [Vec<u8>; 3])> {
        crate::status::StatusClient::open()?.calibration_info()
    }
    fn camera_ranges(&mut self) -> Result<Vec<CameraRanges>> {
        crate::status::StatusClient::open()?.camera_ranges()
    }
    fn camera_limits(&mut self) -> Result<[(u16, u16); 2]> {
        crate::status::StatusClient::open()?.camera_limits()
    }

    fn link(&mut self) -> Result<Link> {
        let (s, round_trip) = crate::status::StatusClient::open()?.connection()?;
        Ok(Link {
            channel: s.channel,
            state: s.state,
            round_trip,
        })
    }
    fn health(&mut self) -> Result<Health> {
        crate::status::StatusClient::open()?.health()
    }
    fn keys(&mut self) -> Result<[u8; 3]> {
        crate::status::StatusClient::open()?.keys()
    }
    fn fan(&mut self) -> Result<(u8, u8)> {
        crate::status::StatusClient::open()?.fan()
    }
    fn saved_white_balance(&mut self) -> Result<[f32; 4]> {
        crate::status::StatusClient::open()?.saved_white_balance()
    }
}
#[cfg(windows)]
impl Acquisition for Usb {
    fn ambient(
        &mut self,
        seconds: u64,
        sink: &mut dyn FnMut(Frame<'_>) -> Result<()>,
    ) -> Result<usize> {
        use crate::{button::open_hid, camera::cooling, initialization, recording::Decoder};
        if !(1..=300).contains(&seconds) {
            return Err("Expected 1 through 300 seconds".into());
        }
        initialization::idle()?;
        cooling(&open_hid()?, "before")?;
        initialization::idle()?;
        let mut decoder = Decoder::default();
        let result = crate::live::record(seconds, &mut |bytes| decoder.push(bytes, &mut *sink));
        initialization::shutdown()
            .map_err(|e| format!("{e}, acquisition={:?}", result.as_ref().err()))?;
        cooling(&open_hid()?, "after")?;
        initialization::idle()?;
        result?;
        Ok(decoder.pending())
    }
}
pub fn record(
    device: &mut dyn Acquisition,
    seconds: u64,
    path: &std::path::Path,
) -> Result<Report> {
    if !(1..=300).contains(&seconds) {
        return Err("Expected 1 through 300 seconds".into());
    }
    let mut recorder = crate::recording::Recorder::create(path)?;
    let tail = device.ambient(seconds, &mut |f| recorder.submit(f))?;
    recorder.finish(tail)
}

#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub enum GuideLight {
    #[default]
    Ambient,
    WhiteCheck,
    SteadyWhite,
}
/// Shared only between the guide and the USB owner. All HID commands remain serialized.
#[derive(Default)]
pub struct GuideControl {
    pub stop: std::sync::atomic::AtomicBool,
    pub cues: std::sync::atomic::AtomicUsize,
    pub board_visible: std::sync::atomic::AtomicBool,
    pub light: GuideLight,
    pub ui_tick: std::sync::atomic::AtomicUsize,
}
/// The callback must never wait for display or disk.
#[cfg(windows)]
pub fn board_preview(
    seconds: Option<u64>,
    control: &GuideControl,
    mut sink: impl FnMut(Frame<'_>) -> Result<()>,
) -> Result<()> {
    use crate::{initialization, recording::Decoder};
    if seconds.is_some_and(|s| !(3..=120).contains(&s)) {
        return Err("preview duration outside 3–120 seconds".into());
    }
    let init = std::time::Instant::now();
    println!("guide_idle_ms={}", initialization::idle()?);
    if control.stop.load(std::sync::atomic::Ordering::Relaxed) {
        return Ok(());
    }
    let mut decoder = Decoder::default();
    let mut first = true;
    let result = crate::live::preview(seconds, control, &mut |b| {
        if first && !b.is_empty() {
            println!("first_usb_data_ms={}", init.elapsed().as_millis());
            first = false;
        }
        decoder.push(b, &mut sink)
    });
    initialization::shutdown().map_err(|e| format!("shutdown {e}, preview={result:?}"))?;
    println!("guide_idle_verified_ms={}", init.elapsed().as_millis());
    result
}

/// Untimed dual-light operation is exclusive to explicitly armed recordings.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum DepthMode {
    AmbientShort,
    #[default]
    Ambient,
    AmbientLong,
    Infrared,
    RapidInfrared,
    RapidShort,
    RapidFill(ScanLimit),
}
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ScanLimit {
    /// Explicitly armed recording, closed with a measured stop marker and dark tail.
    UntilStop = 0,
    #[default]
    Check = 4,
    Short = 12,
    Extended = 30,
}
impl DepthMode {
    pub fn session_seconds(self) -> u64 {
        if self == Self::RapidFill(ScanLimit::UntilStop) {
            0
        } else if let Self::RapidFill(limit) = self {
            limit as u64 + 2
        } else {
            6
        }
    }
}
#[cfg(all(test, windows))]
#[test]
fn live_motion_keeps_acceleration_and_gyro_in_session_order() {
    let c = DepthControl::default();
    let mut packet = [0_u8; 228];
    packet[..3].copy_from_slice(&[61, 64, 6]);
    packet[11] = 164;
    packet[56..68].copy_from_slice(&[254, 1, 254, 1, 254, 1, 254, 1, 4, 61, 160, 0]);
    packet[68..72].copy_from_slice(&[2, 1, 4, 3]);
    for (v, p) in [-110i16, 20, -16384, 106, 7, -34]
        .into_iter()
        .zip(packet[72..84].chunks_exact_mut(2))
    {
        p.copy_from_slice(&v.to_le_bytes());
    }
    c.motion_block(&packet);
    assert_eq!(
        c.recent_imu()[0],
        (0x01020304, [-110, 20, -16384, 106, 7, -34])
    );
    assert_eq!(c.recent_motion()[0], (0x01020304, [106, 7, -34]));
}
type ImuSample = (u32, [i16; 6]);
// 1.6 s at 800 Hz covers the 32-pair queue plus preroll. A reader copying
// history must never prevent a concurrent USB callback from enqueueing.
const MOTION_HISTORY: usize = 1280;
struct MotionBuffer {
    send: std::sync::mpsc::SyncSender<ImuSample>,
    state: std::sync::Mutex<(
        std::sync::mpsc::Receiver<ImuSample>,
        std::collections::VecDeque<ImuSample>,
    )>,
    dropped: std::sync::atomic::AtomicBool,
}
impl Default for MotionBuffer {
    fn default() -> Self {
        let (send, recv) = std::sync::mpsc::sync_channel(MOTION_HISTORY);
        Self {
            send,
            state: std::sync::Mutex::new((
                recv,
                std::collections::VecDeque::with_capacity(MOTION_HISTORY),
            )),
            dropped: Default::default(),
        }
    }
}
#[test]
fn gyro_history_survives_lag_and_rejects_overflow() {
    let c = DepthControl::default();
    let g = c.gyro.state.lock().unwrap();
    for i in 0..900 {
        c.push_motion(i, [0; 3]);
    }
    drop(g);
    assert_eq!(c.recent_motion().len(), 900);
    for i in 900..1700 {
        c.push_motion(i, [0; 3]);
    }
    let v = c.recent_motion();
    assert_eq!(v.len(), MOTION_HISTORY);
    assert_eq!(v[0].0, 420);
    for i in 0..=MOTION_HISTORY {
        c.push_motion(i as u32, [0; 3]);
    }
    assert!(c.recent_motion().is_empty());
    c.push_imu(4100, [1, 2, 3, 4, 5, 6]);
    assert_eq!(c.recent_motion(), vec![(4100, [4, 5, 6])]);
    assert_eq!(c.recent_imu(), vec![(4100, [1, 2, 3, 4, 5, 6])]);
}
#[derive(Default)]
pub struct DepthControl {
    #[cfg(windows)]
    pub network: crate::wifi::Metrics,
    /// Earliest received pair eligible for mapping. Zero keeps the USB policy.
    pub mapping_floor: std::sync::atomic::AtomicU64,
    pub connected_cue: std::sync::atomic::AtomicBool,
    // One pending edge per capture. Only the USB owner sends reports.
    tracking_cue: std::sync::atomic::AtomicU8,
    pub exposure: crate::exposure::Controls,
    /// Optional operator deadline for an UntilStop take. Zero means manual stop.
    pub stop_after_secs: std::sync::atomic::AtomicU64,
    pub disk_stop: std::sync::atomic::AtomicBool,
    pub buffer: std::sync::Arc<crate::session::BufferStatus>,
    pub free_bytes: std::sync::atomic::AtomicU64,
    pub preview_only: std::sync::atomic::AtomicBool,
    pub start_mapping: std::sync::atomic::AtomicBool,
    pub mapping_at: std::sync::OnceLock<std::time::Instant>,
    pub ready_at: std::sync::OnceLock<std::time::Instant>,
    pub first_pair_ms: std::sync::OnceLock<u128>,
    pub light_start: std::sync::OnceLock<std::time::Instant>,
    pub scan_start: std::sync::OnceLock<std::time::Instant>,
    pub first_cloud_ms: std::sync::OnceLock<u128>,
    pub key_start: std::sync::atomic::AtomicBool,
    pub armed: std::sync::atomic::AtomicBool,
    pub stage: std::sync::atomic::AtomicU8,
    /// Opt in before starting a continuous Room session. Other modes keep the standard check.
    pub room_weak: std::sync::atomic::AtomicBool,
    pub room_response: std::sync::atomic::AtomicBool,
    pub optical_response: std::sync::atomic::AtomicBool,
    pub fill_ack: std::sync::atomic::AtomicBool,
    gyro: MotionBuffer,
    pause: std::sync::atomic::AtomicBool,
    pub active_ir: std::sync::atomic::AtomicBool,
    stop: std::sync::atomic::AtomicBool,
    cooling: std::sync::atomic::AtomicU16,
    peak: std::sync::atomic::AtomicI8,
    pub ir_ack_ms: std::sync::atomic::AtomicU32,
    heartbeat: std::sync::atomic::AtomicUsize,
    progress: std::sync::atomic::AtomicUsize,
}
impl DepthControl {
    pub fn tracking_alert(&self, locked: bool) {
        self.tracking_cue.store(
            if locked { 2 } else { 1 },
            std::sync::atomic::Ordering::Release,
        );
    }
    #[cfg(any(test, windows))]
    pub(crate) fn take_tracking_alert(&self) -> Option<bool> {
        match self
            .tracking_cue
            .swap(0, std::sync::atomic::Ordering::AcqRel)
        {
            1 => Some(false),
            2 => Some(true),
            _ => None,
        }
    }
    #[cfg(windows)]
    pub(crate) fn continuous_stop(&self, free: u64, elapsed: Option<std::time::Duration>) {
        use std::sync::atomic::Ordering::{Acquire, Release};
        self.free_bytes.store(free, Release);
        if free < crate::session::RESERVE {
            self.disk_stop.store(true, Release);
            self.pause();
        }
        let seconds = self.stop_after_secs.load(Acquire);
        if seconds > 0 && elapsed.is_some_and(|time| time.as_secs() >= seconds) {
            self.pause();
        }
    }
    pub fn push_motion(&self, tick: u32, axes: [i16; 3]) {
        self.push_imu(tick, [0, 0, 0, axes[0], axes[1], axes[2]]);
    }
    pub fn push_imu(&self, tick: u32, axes: [i16; 6]) {
        if self.gyro.send.try_send((tick, axes)).is_err() {
            self.gyro
                .dropped
                .store(true, std::sync::atomic::Ordering::Release);
        }
    }
    pub fn recent_motion(&self) -> Vec<(u32, [i16; 3])> {
        self.motion_history(|(t, a)| (t, [a[3], a[4], a[5]]))
    }
    pub fn recent_imu(&self) -> Vec<(u32, [i16; 6])> {
        self.motion_history(std::convert::identity)
    }
    fn motion_history<T>(&self, select: impl Fn(ImuSample) -> T) -> Vec<T> {
        let mut g = self.gyro.state.lock().unwrap();
        let (recv, history) = &mut *g;
        for sample in recv.try_iter().take(MOTION_HISTORY) {
            if history.len() >= MOTION_HISTORY {
                history.pop_front();
            }
            history.push_back(sample);
        }
        if self
            .gyro
            .dropped
            .swap(false, std::sync::atomic::Ordering::AcqRel)
        {
            history.clear();
        }
        history.iter().copied().map(select).collect()
    }
    #[cfg(windows)]
    pub(crate) fn motion_block(&self, b: &[u8]) {
        if b.len() != 228
            || b[64..68] != [4, 61, 160, 0]
            || crate::trace::Header::parse(&b[..64])
                .is_none_or(|h| (h.kind, h.sensor, h.declared) != (6, 0, 164))
        {
            return;
        }
        for s in b[68..].chunks_exact(16) {
            let tick = u32::from_be_bytes([s[1], s[0], s[3], s[2]]);
            self.push_imu(
                tick,
                std::array::from_fn(|i| i16::from_le_bytes([s[4 + 2 * i], s[5 + 2 * i]])),
            );
        }
    }
    pub fn pause(&self) {
        self.pause.store(true, std::sync::atomic::Ordering::Release)
    }
    pub fn paused(&self) -> bool {
        self.pause.load(std::sync::atomic::Ordering::Acquire)
    }
    #[cfg(windows)]
    pub(crate) fn await_scan(&self, h: &hidapi::HidDevice) -> Result<()> {
        use std::sync::atomic::Ordering::{Acquire, Release};
        if !self.key_start.load(Acquire) {
            return Ok(());
        }
        self.armed.store(true, Release);
        let start = std::time::Instant::now();
        let mut edges = crate::exposure::Edges::default();
        let mut tick = self.ticks().0;
        let mut seen = start;
        let mut led = start;
        let result = (|| {
            while !self.stopped() && start.elapsed() < Duration::from_secs(30) {
                let now = self.ticks().0;
                if now != tick {
                    tick = now;
                    seen = std::time::Instant::now();
                }
                if seen.elapsed() > Duration::from_millis(600) {
                    return Err("UI stalled while armed".into());
                }
                if led.elapsed() >= Duration::from_secs(1) {
                    crate::control::send(h, crate::indicator::GREEN)?;
                    led = std::time::Instant::now();
                }
                let keys = crate::status::read_keys(h)?;
                if edges.scan(keys, &self.exposure) {
                    return Ok(());
                }
                std::thread::sleep(Duration::from_millis(40));
            }
            Err("Arm cancelled or timed out".into())
        })();
        self.armed.store(false, Release);
        result
    }
    pub fn heartbeat(&self) {
        self.heartbeat
            .fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    }
    pub fn processed(&self) {
        self.progress
            .fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    }
    #[cfg(windows)]
    pub(crate) fn ticks(&self) -> (usize, usize) {
        use std::sync::atomic::Ordering::Relaxed;
        (self.heartbeat.load(Relaxed), self.progress.load(Relaxed))
    }
    pub fn stop(&self) {
        self.stop.store(true, std::sync::atomic::Ordering::Release)
    }
    pub fn stopped(&self) -> bool {
        self.stop.load(std::sync::atomic::Ordering::Acquire)
    }
    pub fn peak_cpu(&self) -> i8 {
        self.peak.load(std::sync::atomic::Ordering::Relaxed)
    }
    pub fn cooling(&self) -> Option<(i8, u8)> {
        let [t, f] = self
            .cooling
            .load(std::sync::atomic::Ordering::Relaxed)
            .to_le_bytes();
        (f != 0).then_some((t as i8, f))
    }
    #[cfg(windows)]
    pub(crate) fn sample(&self, cpu: i8, fan: u8) {
        self.peak
            .fetch_max(cpu, std::sync::atomic::Ordering::Relaxed);
        self.cooling.store(
            u16::from_le_bytes([cpu as u8, fan]),
            std::sync::atomic::Ordering::Relaxed,
        );
    }
}
/// Supervised only. Sink must never wait for rendering or storage.
#[cfg(windows)]
pub fn depth_preview(
    mode: DepthMode,
    c: &DepthControl,
    sink: impl FnMut(Frame<'_>) -> Result<()>,
) -> Result<()> {
    if matches!(mode, DepthMode::RapidFill(_)) {
        return Err("dual illumination requires monitored recording".into());
    }
    depth_inner(mode, c, None, sink)
}
#[cfg(windows)]
pub fn record_rapid(
    mode: DepthMode,
    c: &DepthControl,
    path: &std::path::Path,
    sink: impl FnMut(Frame<'_>) -> Result<()>,
) -> Result<crate::session::Report> {
    use crate::session::{Link, write_buffered};
    let link = match mode {
        DepthMode::RapidInfrared => Link::Rapid,
        DepthMode::RapidShort => Link::RapidShort,
        DepthMode::RapidFill(_) => Link::RapidFill,
        _ => return Err("rapid mode required".into()),
    };
    if mode.session_seconds() == 0 {
        use std::sync::atomic::Ordering::Acquire;
        if !c.key_start.load(Acquire)
            || c.preview_only.load(Acquire)
            || matches!(c.stop_after_secs.load(Acquire), 1..=3)
        {
            return Err("Continuous recording needs an attended Scan tap, direct mapping and a timer of at least four seconds or manual stop".into());
        }
    }
    write_buffered(link, mode.session_seconds(), path, c.buffer.clone(), |w| {
        let result = depth_inner(mode, c, Some(w), sink);
        if crate::status::StatusClient::open()?.imu_switch()? != 0 {
            return Err("IMU off unconfirmed".into());
        }
        result?;
        if c.stopped() {
            return Err("recording stopped".into());
        }
        Ok(())
    })
}
#[cfg(windows)]
fn depth_inner(
    mode: DepthMode,
    c: &DepthControl,
    writer: Option<&crate::session::Writer>,
    mut sink: impl FnMut(Frame<'_>) -> Result<()>,
) -> Result<()> {
    use crate::{button::open_hid, camera::cooling, initialization, live};
    if c.stopped() {
        return Ok(());
    }
    if writer.is_none() {
        initialization::idle()?;
        cooling(&open_hid()?, "before")?;
        initialization::idle()?;
    }
    if c.stopped() {
        return Ok(());
    }
    let mut dec = crate::recording::Decoder::default();
    let result = live::depth(c, mode, writer, &mut |bytes| dec.push(bytes, &mut sink));
    c.active_ir
        .store(false, std::sync::atomic::Ordering::Release);
    c.fill_ack
        .store(false, std::sync::atomic::Ordering::Release);
    c.stage.store(5, std::sync::atomic::Ordering::Release);
    initialization::shutdown()?;
    cooling(&open_hid()?, "after")?;
    initialization::idle()?;
    let burst = result?;
    if mode == DepthMode::Infrared && !c.stopped() {
        crate::optics::verify(live::Light::Infrared, None, burst)?;
    }
    Ok(())
}

#[cfg(all(test, windows))]
#[test]
fn until_stop_respects_timer_disk_and_explicit_operator_pause() {
    use std::{
        sync::atomic::Ordering::{Acquire, Release},
        time::Duration,
    };
    let mode = DepthMode::RapidFill(ScanLimit::UntilStop);
    assert_eq!(mode.session_seconds(), 0);
    let c = DepthControl::default();
    c.continuous_stop(u64::MAX, Some(Duration::from_secs(14400)));
    assert!(!c.paused());
    c.pause();
    assert!(c.paused() && !c.stopped());
    let timed = DepthControl::default();
    timed.stop_after_secs.store(120, Release);
    for t in [None, Some(Duration::from_millis(119999))] {
        timed.continuous_stop(crate::session::RESERVE, t);
        assert!(!timed.paused());
    }
    timed.continuous_stop(u64::MAX, Some(Duration::from_secs(120)));
    assert!(timed.paused() && !timed.disk_stop.load(Acquire));
    let disk = DepthControl::default();
    disk.continuous_stop(crate::session::RESERVE - 1, None);
    assert!(disk.paused() && disk.disk_stop.load(Acquire));
}

#[test]
fn tracking_cues_are_session_local_and_coalesced() {
    let c = DepthControl::default();
    assert_eq!(c.take_tracking_alert(), None);
    c.tracking_alert(false);
    assert_eq!(c.take_tracking_alert(), Some(false));
    c.tracking_alert(false);
    c.tracking_alert(true);
    assert_eq!(DepthControl::default().take_tracking_alert(), None);
    assert_eq!(c.take_tracking_alert(), Some(true));
    assert_eq!(c.take_tracking_alert(), None);
}
