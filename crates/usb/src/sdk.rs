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

/// Depth preview runs in the USB owner thread. No unbounded optical mode.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum DepthMode {
    AmbientShort,
    #[default]
    Ambient,
    AmbientLong,
    Infrared,
    RapidInfrared,
    RapidShort,
}
#[derive(Default)]
pub struct DepthControl {
    stop: std::sync::atomic::AtomicBool,
    cooling: std::sync::atomic::AtomicU16,
    peak: std::sync::atomic::AtomicI8,
    pub ir_ack_ms: std::sync::atomic::AtomicU32,
    heartbeat: std::sync::atomic::AtomicUsize,
    progress: std::sync::atomic::AtomicUsize,
}
impl DepthControl {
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
    depth_inner(mode, c, None, sink)
}
#[cfg(windows)]
pub fn record_rapid(
    mode: DepthMode,
    c: &DepthControl,
    path: &std::path::Path,
    sink: impl FnMut(Frame<'_>) -> Result<()>,
) -> Result<crate::session::Report> {
    use crate::session::{Link, write_session};
    let link = match mode {
        DepthMode::RapidInfrared => Link::Rapid,
        DepthMode::RapidShort => Link::RapidShort,
        _ => return Err("rapid mode required".into()),
    };
    write_session(link, 6, path, |w| {
        if crate::status::StatusClient::open()?.imu_switch()? != 0 {
            return Err("IMU busy".into());
        }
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
    initialization::idle()?;
    cooling(&open_hid()?, "before")?;
    initialization::idle()?;
    if c.stopped() {
        return Ok(());
    }
    let mut dec = crate::recording::Decoder::default();
    let result = live::depth(c, mode, writer, &mut |bytes| dec.push(bytes, &mut sink));
    initialization::shutdown()?;
    cooling(&open_hid()?, "after")?;
    initialization::idle()?;
    let burst = result?;
    if mode == DepthMode::Infrared && !c.stopped() {
        crate::optics::verify(live::Light::Infrared, None, burst)?;
    }
    Ok(())
}
