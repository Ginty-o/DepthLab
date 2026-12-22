//! Bounded camera experiment from the E09 TX2 trace.
mod key_stream;
mod lighting;
mod pulse;
use crate::control::send;
use crate::{Result, trace::Header};
use hidapi::HidDevice;
use nusb::{
    MaybeFuture,
    transfer::{Bulk, In},
};
pub use pulse::Light;
use std::{
    fs::File,
    io::Write,
    path::Path,
    time::{Duration, Instant},
};

const STOP: &[u8] = &[0x30, 3, 16, 26, 7, 0, 0, 52];
const START: &[u8] = &[0x30, 3, 16, 26, 7, 1, 1, 54];
const DARK: [&[u8]; 4] = [
    &[0x30, 3, 16, 29, 6, 0, 54],
    &[0x30, 3, 16, 32, 7, 8, 0, 66],
    &[0x30, 3, 16, 32, 7, 16, 0, 74],
    &[0x30, 3, 16, 34, 6, 0, 59],
];
struct CameraPipe(nusb::Endpoint<Bulk, nusb::transfer::Out>, bool);
impl CameraPipe {
    fn set(&mut self, open: bool) -> Result<()> {
        let opcode = if open { 1 } else { 2 };
        let bytes = vec![0xa5, 0, opcode, 0, 0, 0, 1, 0, 0xa6 + opcode, 0x49];
        self.1 |= open;
        let c = self
            .0
            .transfer_blocking(bytes.into(), Duration::from_millis(500));
        c.status?;
        if c.actual_len != 10 {
            return Err("Short camera pipe write".into());
        }
        self.1 = open;
        Ok(())
    }
}
impl Drop for CameraPipe {
    fn drop(&mut self) {
        if self.1 && self.set(false).is_err() {
            eprintln!("Camera pipe close failed")
        }
    }
}
struct RestorePeriod<'a>(&'a HidDevice, bool);
const PERIOD50: &[u8] = &[48, 3, 16, 17, 10, 8, 0, 0, 195, 80, 73];
impl RestorePeriod<'_> {
    fn finish(&mut self) -> Result<()> {
        if self.1 {
            send(self.0, PERIOD50)?;
            self.1 = false;
        }
        Ok(())
    }
}
impl Drop for RestorePeriod<'_> {
    fn drop(&mut self) {
        if self.finish().is_err() {
            eprintln!("Camera period restoration unconfirmed");
        }
    }
}
struct Stop<'a>(&'a HidDevice, bool);
impl Stop<'_> {
    fn finish(&mut self) -> Result<()> {
        send(self.0, STOP)?;
        self.1 = false;
        Ok(())
    }
}
impl Drop for Stop<'_> {
    fn drop(&mut self) {
        if self.1 && send(self.0, STOP).is_err() {
            eprintln!("Stop unconfirmed. Power off scanner.")
        }
    }
}
// Bound stale data on both sides of a capture. Drain only the observed image endpoint.
fn drain(ep: &mut nusb::Endpoint<Bulk, In>) -> Result<usize> {
    let start = Instant::now();
    let mut total = 0;
    loop {
        if ep.pending() == 0 {
            ep.submit(ep.allocate(256 * 1024));
        }
        if let Some(c) = ep.wait_next_complete(Duration::from_millis(200)) {
            c.status?;
            total += c.actual_len;
        } else {
            ep.cancel_all();
            while ep.pending() > 0 {
                let c = ep
                    .wait_next_complete(Duration::from_secs(1))
                    .ok_or("Drain cancellation timed out")?;
                match c.status {
                    Ok(()) | Err(nusb::transfer::TransferError::Cancelled) => total += c.actual_len,
                    Err(e) => return Err(e.into()),
                }
            }
            return Ok(total);
        }
        if total > 128 * 1024 * 1024 || start.elapsed() > Duration::from_secs(2) {
            return Err("Camera stream did not settle".into());
        }
    }
}
pub fn capture(dir: &Path, light: Light) -> Result<Vec<String>> {
    Ok(run(
        Some(dir),
        light,
        false,
        Default::default(),
        None,
        None,
        None,
    )?
    .out)
}
pub(crate) struct Burst {
    pub data: [Vec<u8>; 2],
    pub before: usize,
    pub after: usize,
    out: Vec<String>,
}
pub(crate) fn probe(interrupt: bool) -> Result<Burst> {
    run(
        None,
        Light::Ambient,
        interrupt,
        Default::default(),
        None,
        None,
        None,
    )
}
pub(crate) fn camera_probe(p: crate::camera::Profile, load: Option<u64>) -> Result<Burst> {
    run(
        None,
        Light::Ambient,
        false,
        p,
        Some(load.unwrap_or(0)),
        None,
        None,
    )
}
pub(crate) fn optical_probe(light: Light, profile: crate::camera::Profile) -> Result<Burst> {
    run(None, light, false, profile, Some(3), None, None)
}
pub(crate) fn timing_probe(control: &crate::sdk::DepthControl, sink: Raw<'_>) -> Result<()> {
    run(
        None,
        Light::Infrared,
        false,
        Default::default(),
        Some(6),
        Some(crate::steps::Plan::RapidTiming),
        Some(Tap::Depth(sink, control, None, false)),
    )
    .map(|_| ())
}
pub(crate) fn steps(plan: crate::steps::Plan) -> Result<Burst> {
    run(
        None,
        Light::Ambient,
        false,
        Default::default(),
        Some(if plan == crate::steps::Plan::Fast {
            2
        } else {
            5
        }),
        Some(plan),
        None,
    )
}
type Raw<'a> = &'a mut dyn FnMut(&[u8]) -> Result<()>;
pub(crate) fn record(seconds: u64, sink: Raw<'_>) -> Result<()> {
    run(
        None,
        Light::Ambient,
        false,
        Default::default(),
        Some(seconds),
        None,
        Some(Tap::Raw(sink)),
    )
    .map(|_| ())
}
pub(crate) fn depth(
    control: &crate::sdk::DepthControl,
    mode: crate::sdk::DepthMode,
    writer: Option<&crate::session::Writer>,
    sink: Raw<'_>,
) -> Result<Burst> {
    use crate::camera::Profile;
    use crate::sdk::DepthMode::*;
    let (light, profile, seconds) = match mode {
        Infrared => (Light::Infrared, Profile::Reference, 3),
        RapidShort | RapidFill(_) => (Light::Infrared, Profile::ShortMono, mode.session_seconds()),
        RapidInfrared => (Light::Infrared, Profile::Reference, 6),
        Ambient => (Light::Ambient, Profile::Reference, 15),
        AmbientShort => (Light::Ambient, Profile::ShortMono, 15),
        AmbientLong => (Light::Ambient, Profile::LongMono, 15),
    };
    run(
        None,
        light,
        false,
        profile,
        Some(seconds),
        None,
        Some(Tap::Depth(
            sink,
            control,
            writer,
            matches!(mode, RapidFill(_)),
        )),
    )
}
enum Tap<'a> {
    Depth(
        Raw<'a>,
        &'a crate::sdk::DepthControl,
        Option<&'a crate::session::Writer>,
        bool,
    ),
    Raw(Raw<'a>),
    Sensors(&'a crate::session::Writer),
    Guide(Raw<'a>, &'a crate::sdk::GuideControl),
}
pub(crate) fn preview(
    seconds: Option<u64>,
    stop: &crate::sdk::GuideControl,
    sink: Raw<'_>,
) -> Result<()> {
    run(
        None,
        Light::Ambient,
        false,
        Default::default(),
        Some(seconds.unwrap_or(0)),
        Some(crate::steps::Plan::MotionChart),
        Some(Tap::Guide(sink, stop)),
    )
    .map(|_| ())
}
pub(crate) fn sensors(seconds: u64, w: &crate::session::Writer) -> Result<()> {
    run(
        None,
        Light::Ambient,
        false,
        Default::default(),
        Some(seconds),
        None,
        Some(Tap::Sensors(w)),
    )
    .map(|_| ())
}
fn run(
    dir: Option<&Path>,
    light: Light,
    interrupt: bool,
    profile: crate::camera::Profile,
    monitor: Option<u64>,
    plan: Option<crate::steps::Plan>,
    mut tap: Option<Tap<'_>>,
) -> Result<Burst> {
    let recording = matches!(tap, Some(Tap::Depth(_, _, Some(_), _)));
    let fill = matches!(tap, Some(Tap::Depth(_, _, Some(_), true)));
    let mut client = crate::status::StatusClient::open()?;
    let state = client.connection()?.0;
    if state.channel != 0 || state.state != 0 {
        return Err("Scanner is not idle".into());
    }
    if recording && client.imu_switch()? != 0 {
        return Err("IMU busy".into());
    }
    let (dev, h) = client.into_parts();
    let iface = dev.claim_interface(2).wait()?;
    let mut eps = [
        iface.endpoint::<Bulk, In>(0x83)?,
        iface.endpoint::<Bulk, In>(0x84)?,
    ];

    if eps[0].max_packet_size() != 1024 {
        return Err("Full-frame capture requires the tested SuperSpeed link".into());
    }
    if let Some(dir) = dir {
        std::fs::create_dir(dir)?;
    }
    let guide = match &tap {
        Some(Tap::Guide(_, g)) => Some(*g),
        _ => None,
    };
    if guide.is_some() || recording {
        // A health query changes connection state. Only sample after ownership
        // is verified and before sending any camera or illumination command.
        let t = Instant::now();
        crate::camera::cooling(&h, "before")?;
        println!("health_ms={}", t.elapsed().as_millis());
    }
    let timeline = Instant::now();
    let stage = |name| {
        if guide.is_some() {
            println!("stage={name} elapsed_ms={}", timeline.elapsed().as_millis());
        }
        if plan == Some(crate::steps::Plan::WbStages) {
            crate::status::wb_stage(&h, name)
        } else {
            Ok(())
        }
    };
    send(&h, crate::control::WIRED)?;
    stage("wired")?;
    send(&h, STOP)?;
    send(&h, &[48, 3, 16, 20, 6, 0, 45])?;
    stage("mode")?;

    const PERIOD25: &[u8] = &[48, 3, 16, 17, 10, 8, 0, 0, 97, 168, 63];
    let rapid = matches!(tap, Some(Tap::Depth(..)))
        && (matches!(monitor, Some(6 | 14 | 32)) || (fill && monitor == Some(0)))
        && light == Light::Infrared;
    let fast = rapid || plan == Some(crate::steps::Plan::Fast);
    let mut restore = RestorePeriod(&h, fast);
    send(&h, if fast { PERIOD25 } else { PERIOD50 })?;
    for msg in DARK {
        send(&h, msg)?
    }
    stage("period_dark")?;
    let mut pipe = CameraPipe(iface.endpoint(2)?, false);
    pipe.set(false)?;
    std::thread::sleep(Duration::from_millis(100));
    let before = drain(&mut eps[0])?;
    pipe.set(true)?;
    stage("pipe")?;
    const BLOCK: usize = 256 * 1024;
    const CAP: usize = 384 * BLOCK;
    let seconds = monitor.unwrap_or(0);
    // Only recorded dual-light sessions may use a manual optical stop. Still
    // enforce both heartbeats, illumination response, cooling and drain checks.
    let manual = rapid && fill && monitor == Some(0);
    let continuous = manual
        || (matches!(tap, Some(Tap::Guide(..))) && monitor == Some(0) && light == Light::Ambient);
    let stop_file = if seconds >= 15 || tap.is_some() {
        std::env::var_os("DEPTHLAB_STOP_FILE").map(std::path::PathBuf::from)
    } else {
        None
    };
    let mut cancelled = false;
    let mut requested = false;
    let depth = match &tap {
        Some(Tap::Depth(_, c, _, _)) => Some(*c),
        _ => None,
    };
    // Keep the optical trial's bounded raw buffer for the onset and return checks.
    let mut stream = if rapid {
        Some(if manual {
            let mut s = crate::stream::Stream::continuous_fill();
            if depth.is_some_and(|c| c.room_response.load(std::sync::atomic::Ordering::Acquire)) {
                s.enable_room_response();
            }
            s
        } else if fill {
            crate::stream::Stream::rapid_fill()
        } else {
            crate::stream::Stream::rapid()
        })
    } else if tap.is_some() && !(depth.is_some() && light == Light::Infrared) {
        Some(crate::stream::Stream::recording())
    } else {
        (seconds >= 15).then(crate::stream::Stream::default)
    };
    let cap = if stream.is_some() {
        BLOCK
    } else if fast {
        640 * 1024 * 1024
    } else if seconds > 0 {
        seconds as usize * 160 * 1024 * 1024
    } else {
        CAP
    };
    let mut data = [
        Vec::with_capacity(cap),
        Vec::with_capacity(if stream.is_some() { 0 } else { CAP }),
    ];
    let writer = match &tap {
        Some(Tap::Sensors(w) | Tap::Depth(_, _, Some(w), _)) => Some(*w),
        _ => None,
    };
    let block = |i: usize| {
        if i == 1 && writer.is_some() {
            1024
        } else {
            BLOCK
        }
    };
    for (i, ep) in eps.iter_mut().enumerate() {
        if i == 1 && writer.is_some() {
            for _ in 0..384 {
                ep.submit(ep.allocate(1024));
            }
            continue;
        }
        // Provide headroom while the same thread polls HID during longer trials.
        for _ in 0..if stream.is_some() || fast {
            64
        } else if seconds > 0 {
            32
        } else {
            4
        } {
            ep.submit(ep.allocate(BLOCK));
        }
    }
    let mut imu = crate::motion::Reset(&h, writer.is_some());
    if writer.is_some() && !recording {
        send(&h, crate::motion::ON)?;
    }
    let mut stop = Stop(&h, true);
    // E09 full-frame path. Laser preview leaves the firmware in a different packet mode.
    send(&h, &[48, 3, 16, 36, 6, 0, 61])?;
    send(&h, &[48, 3, 16, 31, 6, 1, 57])?;
    send(&h, &[48, 3, 16, 30, 8, 1, 0, 0, 58])?;
    stage("pretrigger")?;
    if recording {
        let c = depth.unwrap();
        let _ = c.ready_at.set(Instant::now());
        c.await_scan(&h)?;
        if c.stopped() {
            return Err("Cancelled while preparing".into());
        }
        let _ = c.scan_start.set(Instant::now());
        crate::camera::cooling(&h, "armed")?;
        c.stage.store(3, std::sync::atomic::Ordering::Release);
        send(&h, crate::motion::ON)?;
    }
    use crate::steps::Plan;
    let steady = guide.is_some_and(|g| g.light == crate::sdk::GuideLight::SteadyWhite);
    let mut settings = plan.map_or(Some(profile.settings()), |p| p.initial());
    if steady && let Some(values) = settings.as_mut() {
        values.2 = 1000;
    }
    let split = matches!(
        plan,
        Some(Plan::Split | Plan::SplitReset | Plan::BrightGain | Plan::MotionChart)
    );
    let pre = plan == Some(Plan::Pre) || split;
    if depth.is_some_and(|c| c.stopped()) {
        return Err("Cancelled before camera start".into());
    }
    if !pre {
        send(&h, START)?;
    }
    if let Some((mono, gain, color)) = settings {
        if !split {
            send(&h, &crate::camera::report(18, 16, color))?;
        }
        send(&h, &crate::camera::report(18, 8, mono))?;
        send(&h, &crate::camera::report(19, 8, gain))?;
    }
    if pre {
        send(&h, START)?;
    }
    if split && let Some((_, _, color)) = settings {
        send(&h, &crate::camera::report(18, 16, color))?;
    }
    if guide.is_some() {
        stage("triggered")?;
    }
    let mut ae = crate::steps::AutoExposure(&h, 0);
    let mut change = 0;
    let mut reads = 0;
    let restart = plan == Some(Plan::WbRestart);
    let mut restart_step = 0;
    let mut wb = crate::white::Trial::new(&h);
    let optical = rapid || (monitor == Some(3) && light != Light::Ambient);
    let duration = if manual {
        Duration::MAX
    } else if rapid {
        Duration::from_secs(seconds - 2)
    } else {
        Duration::from_millis(400)
    };
    if steady
        && guide
            .unwrap()
            .stop
            .load(std::sync::atomic::Ordering::Relaxed)
    {
        return Err("Cancelled before white light".into());
    }
    let mode = if steady {
        Light::Texture
    } else if optical {
        Light::Ambient
    } else {
        light
    };
    let mut pulse = pulse::Pulse::begin(&h, mode)?;
    let mut white = pulse::Pulse::begin(&h, Light::Ambient)?;
    if steady {
        println!("steady_white_on_ack exposure=1000");
    }
    let mut beat = depth.map(|d| d.ticks()).unwrap_or_default();
    let mut seen = [Instant::now(); 2];
    let mut ui_tick = 0;
    let mut ui_seen = Instant::now();
    let mut onset: Option<Duration> = None;
    let mut bracket = crate::optics::Bracket::default();
    let mut ended = false;
    let mut t = Instant::now();
    let mut lighting = match profile {
        crate::camera::Profile::Lighting => Some(lighting::Trial::default()),
        crate::camera::Profile::LightRepeat => Some(lighting::Trial::repeat()),
        _ => None,
    };
    let mut edges = crate::exposure::Edges::default();
    let mut paused_at = None;
    let mut drain_until = None;
    let mut ambient = 0.;
    let mut response_at = Duration::ZERO;
    let mut responding_texture = 0;
    let mut next_key = Duration::ZERO;
    let mut next_alert = Duration::ZERO;
    let mut last_alert = None;
    let mut key_poll =
        matches!(profile, crate::camera::Profile::KeyStream).then(key_stream::Poll::default);
    let mut next_sample = Duration::from_millis(100);
    let mut sizes = [vec![], vec![]];
    let mut played = 0;
    let mut assist_started = None;
    let mut assist_done = false;
    let mut next_progress = Duration::from_secs(1);
    let mut last_pairs = 0;
    while (continuous
        || t.elapsed()
            < Duration::from_millis(if seconds > 0 {
                seconds * 1000
            } else if light == Light::Ambient {
                2600
            } else {
                450
            }))
        && (!interrupt || data[0].is_empty())
        && data[0].len() <= cap - BLOCK
        && data[1].len() <= CAP - BLOCK
    {
        if drain_until.is_some_and(|until| t.elapsed() >= until) {
            break;
        }
        if depth.is_some_and(|c| c.stopped()) {
            requested = true;
            break;
        }
        if let Some(Tap::Guide(_, flag)) = &tap
            && flag.stop.load(std::sync::atomic::Ordering::Relaxed)
        {
            requested = true;
            break;
        }
        if let Some(g) = guide {
            use std::sync::atomic::Ordering::Relaxed;
            if let Some(at) = assist_started {
                if t.elapsed() >= at + Duration::from_millis(400) || !g.board_visible.load(Relaxed)
                {
                    pulse.end()?;
                    println!("white_off_ms={}", t.elapsed().as_millis());
                    assist_started = None;
                }
            } else if g.light == crate::sdk::GuideLight::WhiteCheck
                && !assist_done
                && t.elapsed() >= Duration::from_millis(850)
                && t.elapsed() < Duration::from_secs(5)
                && g.board_visible.load(Relaxed)
                && stream.as_ref().is_some_and(|s| s.pairs() >= 12)
            {
                assist_done = true;
                assist_started = Some(t.elapsed());
                pulse = pulse::Pulse::begin(&h, Light::Texture)?;
                println!("white_on_ms={}", t.elapsed().as_millis());
            } else if played < g.cues.load(Relaxed).min(5) {
                send(&h, crate::status::CALIBRATION_CUE)?;
                played += 1;
                println!("cue_ack={played}");
            }
        }
        if plan == Some(Plan::AutoExposure) {
            ae.advance(t.elapsed().as_millis(), data[0].len())?;
        }
        if let Some(p) = plan {
            p.advance(&h, t.elapsed().as_millis(), data[0].len(), &mut change)?;
        }
        if restart
            && !data[0].is_empty()
            && let Some(&when) = [700, 1400, 2100, 2400, 2700, 3450, 3850, 4450].get(restart_step)
            && t.elapsed().as_millis() >= when
        {
            println!("restart_step={restart_step} ms={}", t.elapsed().as_millis());
            match restart_step {
                0..=2 => wb.step(restart_step as u128)?,
                3 | 4 => {
                    // STOP and START block for seconds. Budget sample time separately.
                    let start = Instant::now();
                    send(&h, if restart_step == 3 { STOP } else { START })?;
                    let latency = start.elapsed();
                    t += latency;
                    println!("trigger_latency_ms={}", latency.as_millis());
                    crate::camera::cooling(&h, "trigger_ack")?;
                }
                5 => wb.after_restart()?,
                6 => wb.step(3)?,
                7 => wb.step(4)?,
                _ => unreachable!(),
            }
            restart_step += 1;
        }
        if matches!(
            plan,
            Some(Plan::WhiteBalance | Plan::WbStages | Plan::WbTrial)
        ) && reads < 5
            && t.elapsed().as_millis() >= 750 + 800 * reads
            && !data[0].is_empty()
        {
            if plan == Some(Plan::WbTrial) {
                println!(
                    "wb_step={reads} ms={} offset={}",
                    t.elapsed().as_millis(),
                    data[0].len()
                );
                wb.step(reads)?;
            } else {
                let [r, g, b] = crate::status::read_white_balance(&h)?;
                println!("texture_rgb_raw={r},{g},{b} ms={}", t.elapsed().as_millis());
            }
            reads += 1;
        }
        if rapid && !ended {
            let ticks = depth.unwrap().ticks();
            for (k, changed) in [ticks.0 != beat.0, ticks.1 != beat.1]
                .into_iter()
                .enumerate()
            {
                if changed {
                    seen[k] = Instant::now();
                }
                if seen[k].elapsed() > Duration::from_millis(600) {
                    return Err("Live UI or depth worker stalled".into());
                }
            }
            beat = ticks;
        }
        if fill
            && !ended
            && let Some(start) = onset
        {
            let c = depth.unwrap();
            let current = stream.as_mut().unwrap();
            let texture = current.texture_stats().0;
            let fault = if texture != responding_texture && current.light_response(ambient) {
                responding_texture = texture;
                response_at = t.elapsed();
                c.optical_response
                    .store(true, std::sync::atomic::Ordering::Release);
                None
            } else if response_at != Duration::ZERO
                && t.elapsed().saturating_sub(response_at) > Duration::from_millis(1500)
            {
                Some("Sustained camera brightness response lost.")
            } else if t.elapsed() >= start + Duration::from_millis(1050)
                && !c
                    .optical_response
                    .load(std::sync::atomic::Ordering::Acquire)
            {
                Some("No verified brightness increase on all cameras.")
            } else {
                None
            };
            if let Some(reason) = fault {
                // Always attempt both shutdowns before formatting diagnostics.
                // A failed end() keeps the corresponding Drop retry armed.
                let ir = pulse.end();
                let fill = white.end();
                return Err(format!(
                    "{reason} Off commands IR={ir:?} white={fill:?}. {}",
                    current.response_details(ambient)
                )
                .into());
            }
        }
        if manual && !ended {
            if onset.is_none() && t.elapsed() >= Duration::from_millis(950) {
                return Err("Missed continuous optical start window".into());
            }
            depth.unwrap().continuous_stop(
                writer.unwrap().remaining(),
                onset.map(|start| t.elapsed().saturating_sub(start)),
            );
        }
        if optical && !ended {
            if let Some(start) = onset {
                if (!manual && t.elapsed().saturating_sub(start) >= duration)
                    || (rapid && depth.is_some_and(|d| d.paused()))
                {
                    let off = pulse.end();
                    let dark = white.end();
                    off?;
                    dark?;
                    if let Some(c) = depth {
                        c.stage.store(5, std::sync::atomic::Ordering::Release);
                        c.fill_ack
                            .store(false, std::sync::atomic::Ordering::Release);
                        c.active_ir
                            .store(false, std::sync::atomic::Ordering::Release);
                        if fill
                            && !c
                                .optical_response
                                .load(std::sync::atomic::Ordering::Acquire)
                        {
                            return Err("Stopped before confirming both light responses".into());
                        }
                        // Both emitters have acknowledged OFF. Restore the same
                        // shutter as the pre-light baseline *before* collecting
                        // the dark tail, and keep the original strict limits.
                        if fill && let Some(value) = c.exposure.restore_value() {
                            let pairs = stream.as_ref().ok_or("Expected rapid stream")?.pairs();
                            send(&h, &crate::camera::report(18, 8, value))?;
                            c.exposure.ack(pairs, value);
                            println!(
                                "post-light stereo restore pairs={pairs} command_ack_raw={value}"
                            );
                        }
                        if rapid && c.paused() {
                            let pairs = stream.as_ref().unwrap().pairs();
                            paused_at = Some(pairs as usize);
                            if fill {
                                drain_until = Some(t.elapsed() + Duration::from_millis(1100));
                            }
                            if let Some(w) = writer {
                                w.push(4, &pairs.to_le_bytes())?;
                            }
                        }
                        c.ir_ack_ms.store(
                            (t.elapsed() - start).as_millis() as u32,
                            std::sync::atomic::Ordering::Relaxed,
                        );
                    }
                    ended = true;
                    println!(
                        "pulse_start_ms={} off_ack_ms={}",
                        start.as_millis(),
                        t.elapsed().as_millis()
                    );
                }
            } else if t.elapsed() >= Duration::from_millis(850)
                && t.elapsed() < Duration::from_millis(950)
                && if rapid {
                    stream.as_ref().is_some_and(|s| s.pairs() >= 25) && beat.1 >= 15
                } else {
                    data[0].len() > 80_000_000
                }
            {
                if depth.is_some_and(|d| d.paused()) {
                    return Err("Paused before IR".into());
                }
                let begin = t.elapsed();
                onset = Some(begin);
                if fill {
                    let (n, y) = stream.as_ref().unwrap().texture_stats();
                    if n < 2 || y <= 0. {
                        return Err("Missing pre-light texture baseline".into());
                    }
                    ambient = y;
                    responding_texture = n;
                    stream.as_mut().unwrap().mark_onset();
                    white = pulse::Pulse::begin(&h, Light::Texture)?;
                    let c = depth.unwrap();
                    c.fill_ack.store(true, std::sync::atomic::Ordering::Release);
                    if c.stopped() || c.paused() || t.elapsed() - begin > Duration::from_millis(200)
                    {
                        return Err("Fill start interrupted".into());
                    }
                }
                pulse = pulse::Pulse::begin(&h, light)?;
                if rapid {
                    depth
                        .unwrap()
                        .stage
                        .store(4, std::sync::atomic::Ordering::Release);
                }
                if let Some(c) = depth {
                    let _ = c.light_start.set(Instant::now());
                    c.active_ir
                        .store(true, std::sync::atomic::Ordering::Release);
                }
            }
        }
        if plan == Some(Plan::RapidTiming)
            && !ended
            && let Some(start) = onset
        {
            let n = stream.as_ref().ok_or("Expected rapid stream")?.pairs();
            if let Some(value) = bracket.next(n, t.elapsed().saturating_sub(start))? {
                let request = t.elapsed();
                send(&h, &crate::camera::report(18, 8, value))?;
                println!(
                    "bracket pairs={n} request_us={} ack_us={} value={value}",
                    request.as_micros(),
                    t.elapsed().as_micros()
                );
            }
        }
        if let Some(trial) = &mut lighting {
            trial.advance(&mut ae, t.elapsed().as_millis())?;
        }
        if rapid && !ended && onset.is_some() && t.elapsed() >= next_key {
            let keys = crate::status::read_keys(&h)?;
            let c = depth.unwrap();
            if edges.scan(keys, &c.exposure) {
                if c.preview_only.load(std::sync::atomic::Ordering::Acquire) {
                    c.start_mapping
                        .store(true, std::sync::atomic::Ordering::Release);
                } else {
                    c.pause();
                }
            }
            if fill
                && plan.is_none()
                && !c.paused()
                && !c.stopped()
                && c.optical_response
                    .load(std::sync::atomic::Ordering::Acquire)
            {
                let n = stream.as_ref().ok_or("Expected rapid stream")?.pairs();
                if let Some(value) = c.exposure.next(n) {
                    send(&h, &crate::camera::report(18, 8, value))?;
                    c.exposure.ack(n, value);
                    // Keep the same bounded history as the human-readable log.
                    if let Some(w) = writer
                        && c.exposure.changed_at(n as usize)
                    {
                        let mut event = [0; 10];
                        event[..8].copy_from_slice(&n.to_le_bytes());
                        event[8..].copy_from_slice(&value.to_le_bytes());
                        w.push(6, &event)?;
                    }
                    println!("stereo exposure pairs={n} command_ack_raw={value}");
                } else if t.elapsed() >= next_alert
                    && let Some(locked) = c.take_tracking_alert()
                    && last_alert != Some(locked)
                {
                    let packet = if locked {
                        crate::status::CALIBRATION_CUE
                    } else {
                        crate::status::FAILURE_CUE
                    };
                    send(&h, packet)?;
                    last_alert = Some(locked);
                    next_alert = t.elapsed() + Duration::from_millis(800);
                }
            }
            next_key = t.elapsed() + Duration::from_millis(50);
        }
        if fill && !ended && onset.is_some() {
            use std::sync::atomic::Ordering::{Acquire, Release};
            let c = depth.unwrap();
            if c.preview_only.load(Acquire)
                && c.start_mapping.load(Acquire)
                && c.optical_response.load(Acquire)
            {
                let pair = stream.as_ref().unwrap().pairs();
                writer.unwrap().push(5, &pair.to_le_bytes())?;
                let _ = c.mapping_at.set(Instant::now());
                c.preview_only.store(false, Release);
            }
        }
        if let Some(poll) = &mut key_poll {
            poll.advance(&h, t.elapsed().as_millis())?;
        }
        if dir.is_none() && !interrupt && monitor.is_some() && t.elapsed() >= next_sample {
            let (cpu, target) = crate::camera::cooling_to(
                &h,
                &format!("active_ms={}", t.elapsed().as_millis()),
                writer,
            )?;
            if let Some(c) = depth {
                c.sample(cpu, target);
            }
            next_sample += Duration::from_millis(250);
            if steady {
                let tick = guide
                    .unwrap()
                    .ui_tick
                    .load(std::sync::atomic::Ordering::Relaxed);
                if ui_tick != tick {
                    ui_tick = tick;
                    ui_seen = Instant::now();
                }
                if ui_seen.elapsed() > Duration::from_secs(3) {
                    return Err("Guide UI stopped responding".into());
                }
            }
            if let Some(path) = &stop_file
                && path.try_exists()?
            {
                cancelled = true;
                break;
            }
            if let Some(s) = &stream
                && t.elapsed() >= next_progress
            {
                println!("progress_ms={} {}", t.elapsed().as_millis(), s.summary());
                if s.pairs() == last_pairs {
                    return Err("Stream stalled".into());
                }
                last_pairs = s.pairs();
                next_progress += Duration::from_secs(1);
            }
        }
        for (i, ep) in eps.iter_mut().enumerate() {
            let timeout = if (continuous || seconds > 0) && i == 1 {
                Duration::ZERO
            } else {
                Duration::from_millis(1)
            };
            if let Some(c) = ep.wait_next_complete(timeout) {
                c.status?;
                if sizes[i].len() < 12 {
                    sizes[i].push(c.actual_len)
                }
                if let Some(Tap::Depth(sink, _, _, _)) = tap.as_mut()
                    && (i == 0 || writer.is_none())
                    && c.actual_len > 0
                {
                    if i != 0 {
                        return Err("Unexpected secondary depth input".into());
                    }
                    sink(&c.buffer[..c.actual_len])?;
                }
                if let Some(s) = &mut stream {
                    if let Some(w) = writer
                        && c.actual_len > 0
                    {
                        w.push(1 + i as u8, &c.buffer[..c.actual_len])?;
                        if i == 1 {
                            if let Some(ctrl) = depth {
                                ctrl.motion_block(&c.buffer[..c.actual_len]);
                            }
                            ep.submit(ep.allocate(block(i)));
                            continue;
                        }
                    }
                    if i == 1 && c.actual_len != 0 {
                        return Err("Unexpected secondary input".into());
                    }
                    let bytes = &c.buffer[..c.actual_len];
                    if let Some(Tap::Raw(sink) | Tap::Guide(sink, _)) = tap.as_mut() {
                        sink(bytes)?;
                    }
                    s.push(bytes)?;
                    if let Some(trial) = &mut lighting {
                        trial.observe(t.elapsed().as_millis(), s.texture_stats());
                    }
                } else {
                    data[i].extend_from_slice(&c.buffer[..c.actual_len]);
                }
                ep.submit(ep.allocate(block(i)));
            }
        }
    }
    if plan == Some(Plan::TextureGain) && change != 5 {
        send(&h, &crate::camera::report(19, 16, 200))?;
        return Err("Incomplete texture gain trial".into());
    }
    if plan == Some(Plan::AutoExposure) && ae.1 != 4 {
        return Err("Missed AE window".into());
    }
    if let Some(trial) = lighting {
        trial.check()?;
    }
    ae.finish()?;
    drop(ae);
    drop(wb);

    let elapsed = t.elapsed();
    if let Some(poll) = key_poll {
        poll.report();
    }
    let off = pulse.end();
    let dark = white.end();
    off?;
    dark?;
    if steady {
        println!("steady_white_off_ack ms={}", t.elapsed().as_millis());
    }
    stop.finish()?;
    if let Some(g) = guide
        && played < g.cues.load(std::sync::atomic::Ordering::Relaxed).min(5)
    {
        send(&h, crate::status::CALIBRATION_CUE)?;
        println!("cue_ack={}", played + 1);
    }
    if let Some(w) = writer {
        send(&h, crate::motion::OFF)?;
        imu.1 = false;
        while eps[1].pending() > 0 {
            let Some(c) = eps[1].wait_next_complete(Duration::from_millis(40)) else {
                break;
            };
            c.status?;
            if c.actual_len > 0 {
                w.push(2, &c.buffer[..c.actual_len])?;
            }
        }
    }
    stage("stopped")?;
    pipe.set(false)?;
    let after = drain(&mut eps[0])?;
    stage("closed")?;
    restore.finish()?;
    if continuous || seconds > 0 {
        crate::camera::cooling_to(&h, "stopped", writer)?;
        if requested {
            if let Some(s) = &stream {
                println!(
                    "guide stopped after {} ms {}",
                    elapsed.as_millis(),
                    s.summary()
                );
            }
            return Ok(Burst {
                data,
                before,
                after,
                out: vec![],
            });
        }
        if cancelled {
            return Err("Stream cancelled by stop file".into());
        }
        if restart && restart_step != 8 {
            return Err("Incomplete restart sequence".into());
        }
        if let Some(s) = stream {
            println!("stream_ms={} {}", elapsed.as_millis(), s.summary());
            if let Some(at) = paused_at {
                s.finish_paused(at)?;
            } else {
                s.finish(seconds)?;
            }
        }
        if let Some(p) = plan {
            p.advance(&h, t.elapsed().as_millis(), data[0].len(), &mut change)?;
        }
        if matches!(
            plan,
            Some(Plan::WhiteBalance | Plan::WbStages | Plan::WbTrial)
        ) && reads != 5
        {
            return Err("Incomplete white balance reads".into());
        }
        if optical && !ended {
            return Err("Missed optical window".into());
        }
        if plan == Some(Plan::RapidTiming) && !bracket.complete() {
            return Err("Incomplete exposure schedule".into());
        }
        if (manual && drain_until.is_none_or(|until| elapsed < until))
            || !crate::stream::window_complete(elapsed, seconds, drain_until)
        {
            return Err("Early buffer limit".into());
        }
    }
    let mut out = vec![format!(
        "Camera trigger and stop acknowledged, read window {elapsed:?}, drained before/after {before}/{after} bytes"
    )];
    for (i, ep) in eps.iter_mut().enumerate() {
        ep.cancel_all();
        let Some(dir) = dir else { continue };
        let d = &data[i];
        let name = format!("ep{:02x}.bin", ep.endpoint_address());
        File::create_new(dir.join(&name))?.write_all(d)?;
        out.push(format!(
            "{name}: {} bytes, first transfers {:?}",
            d.len(),
            sizes[i]
        ));
        for (off, h) in d
            .windows(64)
            .enumerate()
            .filter_map(|(i, b)| Some((i, Header::parse(b)?)))
            .take(10)
        {
            out.push(format!("{off}: {h:?}"));
        }
    }
    Ok(Burst {
        data,
        before,
        after,
        out,
    })
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn fixed_reports() {
        use crate::control::ack;
        for m in DARK.into_iter().chain([STOP, START, crate::control::WIRED]) {
            assert_eq!(m.len(), m[4] as usize + 1);
            assert_eq!(
                m[1..m.len() - 1]
                    .iter()
                    .fold(0u8, |a, b| a.wrapping_add(*b)),
                m[m.len() - 1]
            );
        }
        assert!(ack(26, &[3, 16, 26, 6, 0, 51]));
        assert!(!ack(26, &[3, 16, 26, 6, 1, 52]));
        assert!(!ack(26, &[3, 16, 26, 6, 0]));
    }
}
