//! Attended IR + fill over the scanner's JPEG/IMU data connection.
//! Keep the control socket independent, including during a blocking STOP.
use super::{Profile, Rate, Scanner, Session};
#[cfg(test)]
#[path = "ambient_rate.rs"]
mod ambient_rate;
use crate::{
    Result,
    recording::Frame,
    sdk::DepthControl,
    session::{self, Event, Link, Writer, timeline::State},
};
use std::{
    io::{ErrorKind, Read},
    net::TcpStream,
    path::Path,
    sync::{
        atomic::{
            AtomicU64,
            Ordering::{Acquire, Release},
        },
        mpsc::{Receiver, RecvTimeoutError, sync_channel},
    },
    time::{Duration, Instant},
};
const MS: fn(u64) -> Duration = Duration::from_millis;
#[derive(Default)]
pub struct Metrics {
    pub stereo_lost: AtomicU64,
    pub rgb_lost: AtomicU64,
    pub delayed: AtomicU64,
    pub roundtrip: AtomicU64,
    pub fps: AtomicU64,
    pub shutdown_fault: std::sync::atomic::AtomicBool,
}
impl Metrics {
    /// Use socket arrival times. A STOP acknowledgement can take two seconds
    /// while the data thread drains. That final drain is outside the scan.
    fn arrival(
        &self,
        window: &mut (Instant, u64),
        previous: Instant,
        at: Instant,
        backlog: Duration,
        pairs: u64,
        cadence: Rate,
    ) {
        if window.1 == 0 {
            *window = (at, pairs);
            return;
        }
        if at.saturating_duration_since(previous)
            > Duration::from_micros(3 * u64::from(cadence.period_us()))
            || backlog > Duration::from_micros(4 * u64::from(cadence.period_us()))
        {
            self.delayed.fetch_add(1, Release);
        }
        let span = at.saturating_duration_since(window.0);
        if span >= MS(1000) {
            let fps = (pairs - window.1) as f64 / span.as_secs_f64();
            self.fps.store(fps.round() as u64, Release);
            *window = (at, pairs);
        }
    }
}
// Color can start one delayed interval late. The stereo clock and individual
// drops remain in the recording even when this short baseline passes.
fn settled(report: &session::Report) -> bool {
    report.timing_outliers[..2] == [0, 0]
        && report.timing_outliers[2] <= 1
        && report.missing[1] * 5 <= report.frames[1]
        && report.frames[2] * 5 >= report.frames[1] * 4
}

struct Sample {
    at: Instant,
    bytes: Vec<u8>,
}
fn read(
    mut data: TcpStream,
    tx: std::sync::mpsc::SyncSender<Sample>,
    stop: &std::sync::atomic::AtomicBool,
) {
    let mut buf = vec![0; 131072];
    while !stop.load(Acquire) {
        match data.read(&mut buf) {
            Ok(0) => break,
            Ok(n) => {
                if tx
                    .try_send(Sample {
                        at: Instant::now(),
                        bytes: buf[..n].to_vec(),
                    })
                    .is_err()
                {
                    break;
                }
            }
            Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) => continue,
            Err(_) => break,
        }
    }
}

struct Stream<'a, F> {
    rx: Receiver<Sample>,
    sink: F,
    c: &'a DepthControl,
    w: &'a Writer,
    state: State,
    light: [f64; 3],
    last: [Instant; 2],
    rate: (Instant, u64),
}
impl<F: FnMut(Frame<'_>) -> Result<()>> Stream<'_, F> {
    fn n(&self) -> u64 {
        self.state.report().frames[1]
    }
    fn read(&mut self) -> Result<bool> {
        let sample = match self.rx.recv_timeout(MS(10)) {
            Ok(s) => s,
            Err(RecvTimeoutError::Timeout) => return Ok(false),
            Err(_) => return Err("Wireless image socket closed or input queue overflow".into()),
        };
        let old = self.state.report().frames;
        self.w.push(1, &sample.bytes)?;
        self.state
            .feed(Link::WirelessScan, 1, &sample.bytes, 0, &mut |_, e| {
                match e {
                    Event::Motion(m) => self.c.push_imu(m.ticks, m.axes),
                    Event::Usb(f) => {
                        let a = if f.channel == 2 {
                            &f.packet[64..64 + 1920 * 1200]
                        } else {
                            &f.packet[1536..1536 * 1264]
                        };
                        let mut sum = 0u64;
                        let mut n = 0u64;
                        for &v in a.iter().step_by(127) {
                            sum += u64::from(v);
                            n += 1;
                        }
                        self.light[f.channel] = sum as f64 / n as f64;
                        (self.sink)(f)?;
                    }
                    _ => return Err("unexpected Wi-Fi event".into()),
                }
                Ok(())
            })?;
        self.state.drain_index(&mut |_| Ok(()), false)?;
        let report = self.state.report();
        let metrics = &self.c.network;
        metrics.stereo_lost.store(report.missing[1], Release);
        metrics.rgb_lost.store(report.missing[2], Release);
        if report.frames[1] > old[1] {
            if self.c.stage.load(Acquire) < 5 {
                metrics.arrival(
                    &mut self.rate,
                    self.last[0],
                    sample.at,
                    sample.at.elapsed(),
                    report.frames[1],
                    report.wifi_profile.rate(),
                );
            }
            self.last[0] = sample.at;
        }
        if report.frames[2] > old[2] {
            self.last[1] = sample.at;
        }
        Ok(true)
    }
    fn health(&self, s: &mut Session) -> Result<[u8; 3]> {
        let t = s.telemetry()?;
        t.validate()?;
        self.c.sample(t.health.cpu_temp, t.fan_target);
        self.c
            .network
            .roundtrip
            .store(t.elapsed.as_millis() as u64, Release);
        self.w.cooling(t.fan_target, t.feedback_raw, &t.health)?;
        Ok(t.keys)
    }
    fn watch(
        &mut self,
        s: &mut Session,
        edges: &mut crate::exposure::Edges,
    ) -> Result<(u64, [f64; 3])> {
        let c = self.c;
        let start = Instant::now();
        let mut last_key = start;
        let mut last_health = start;
        let mut led = start;
        let mut beat = c.ticks();
        let mut alive = [start; 2];
        let mut onset = None;
        let mut base = [0.; 3];
        let mut good = [0_u64; 3];
        let mut seen = [0; 3];
        let mut last_good = start;
        let mut alert = start;
        loop {
            if c.stopped() {
                return Err("Capture cancelled".into());
            }
            c.continuous_stop(self.w.remaining(), onset.map(|t: Instant| t.elapsed()));
            if c.paused() {
                if !c.optical_response.load(Acquire) || self.n() <= c.mapping_floor.load(Acquire) {
                    return Err("Stopped before a verified Wi-Fi mapping interval".into());
                }
                return Ok((self.n(), base));
            }
            let ticks = c.ticks();
            if ticks.0 != beat.0 {
                alive[0] = Instant::now();
            }
            if ticks.1 != beat.1 {
                alive[1] = Instant::now();
            }
            beat = ticks;
            if alive[0].elapsed() > MS(650) || (onset.is_some() && alive[1].elapsed() > MS(750)) {
                return Err("Live UI or depth worker stalled".into());
            }
            if onset.is_some() && self.last.iter().any(|t| t.elapsed() > MS(1200)) {
                return Err("Wi-Fi camera stream stalled".into());
            }
            if last_key.elapsed() >= MS(45) {
                let keys = if last_health.elapsed() >= MS(225) {
                    last_health = Instant::now();
                    self.health(s)?
                } else {
                    s.read::<3>(7)?
                };
                last_key = Instant::now();
                if edges.scan(keys, &c.exposure) {
                    c.pause();
                    continue;
                }
            }
            if led.elapsed() >= MS(1000) {
                s.green()?;
                led = Instant::now();
            }
            if let Some(t) = onset {
                let counts = self.state.report().frames;
                for i in 0..3 {
                    if counts[i] != seen[i] {
                        let threshold = if i == 2 {
                            base[i] * 1.08 + 1.
                        } else if c.room_response.load(Acquire) {
                            base[i] + 0.20
                        } else {
                            base[i] * 1.5 + 1.
                        };
                        if self.light[i] > threshold {
                            good[i] += 1;
                        }
                        seen[i] = counts[i];
                    }
                }
                if good.iter().all(|n| *n >= 2) {
                    c.optical_response.store(true, Release);
                    good = [0; 3];
                    last_good = Instant::now();
                    c.room_weak.store(false, Release);
                }
                if !c.optical_response.load(Acquire) && t.elapsed() > MS(1250) {
                    return Err("Wi-Fi startup could not verify both illuminated cameras and color. Start closer to a textured surface.".into());
                }
                if last_good.elapsed() > MS(1500) {
                    if !c.room_response.load(Acquire) {
                        return Err("Sustained camera brightness response lost.".into());
                    }
                    c.room_weak.store(true, Release);
                }
                if c.optical_response.load(Acquire) {
                    if let Some(raw) = c.exposure.next(self.n()) {
                        let [a, b] = raw.to_be_bytes();
                        s.set(18, &[8, a, b])?;
                        c.exposure.ack(self.n(), raw);
                        let mut data = self.n().to_le_bytes().to_vec();
                        data.extend(raw.to_le_bytes());
                        self.w.push(6, &data)?;
                    } else if alert.elapsed() >= MS(800)
                        && let Some(locked) = c.take_tracking_alert()
                    {
                        s.set(50, if locked { b"ca.pcm" } else { b"fail.pcm" })?;
                        alert = Instant::now();
                    }
                }
            } else if self.n() >= 35 && self.state.report().frames[2] >= 2 && ticks.1 >= 12 {
                if self.last.iter().any(|t| t.elapsed() > MS(300)) || self.light[2] <= 0. {
                    return Err("Unsettled Wi-Fi camera baseline".into());
                }
                let report = self.state.report();
                if report.wifi_profile.cropped() && !settled(report) {
                    return Err("Unstable Wi-Fi camera cadence. Choose Full view or move closer to the access point.".into());
                }
                // Keep all potentially useful pairs after the ambient baseline.
                // The independent light-response test still gates publication.
                let mapping_start = self.n();
                self.w.push(5, &mapping_start.to_le_bytes())?;
                c.mapping_floor.store(mapping_start, Release);
                base = self.light;
                let now = Instant::now();
                seen = self.state.report().frames;
                s.set(33, &[16, 11, 184])?;
                s.set(32, &[16, 1])?;
                c.fill_ack.store(true, Release);
                if c.stopped() || c.paused() || now.elapsed() > MS(200) {
                    return Err("Wireless fill interrupted".into());
                }
                s.set(36, &[0])?;
                s.set(34, &[1])?;
                s.set(35, &[1, 44])?;
                onset = Some(now);
                last_good = now;
                c.ir_ack_ms.store(now.elapsed().as_millis() as u32, Release);
                let _ = c.light_start.set(now);
                c.stage.store(4, Release);
                c.active_ir.store(true, Release);
            } else if start.elapsed() > MS(4700) {
                return Err("No usable Wi-Fi camera baseline".into());
            }
            self.read()?;
        }
    }
}

// Attempt every stop even if another acknowledgement fails. On unwind the
// drop guard retries once. No reconnect, resumption or automatic relighting.
struct Shutdown<'a> {
    s: &'a mut Session,
    done: bool,
}
impl Shutdown<'_> {
    fn lights(&mut self) -> Result<()> {
        let ir = self.s.set(34, &[0]);
        let white = self.s.set(32, &[16, 0]);
        if ir.is_err() || white.is_err() {
            return Err(format!(
                "Light off unconfirmed. Power off scanner now. IR={ir:?}, white={white:?}"
            )
            .into());
        }
        Ok(())
    }
    fn stop(&mut self) -> Result<()> {
        self.s.ctrl.set_read_timeout(Some(MS(5000)))?;
        let camera = self.s.set(26, &[0, 0]);
        let imu = self.s.set(51, &[0]);
        camera?;
        imu?;
        if self.s.read::<1>(51)? != [0] {
            return Err("Wireless IMU off unconfirmed".into());
        }
        Ok(())
    }
}
impl Drop for Shutdown<'_> {
    fn drop(&mut self) {
        if !self.done {
            let _ = self.s.ctrl.set_read_timeout(Some(MS(500)));
            let _ = self.lights();
            let _ = self.stop();
        }
    }
}
fn arm(s: &mut Session, c: &DepthControl, edges: &mut crate::exposure::Edges) -> Result<()> {
    let _ = c.ready_at.set(Instant::now());
    c.armed.store(true, Release);
    let t = Instant::now();
    let mut led = t;
    let mut heartbeat = (t, c.ticks().0);
    while !c.stopped() && !c.paused() && t.elapsed() < MS(30000) {
        if c.ticks().0 != heartbeat.1 {
            heartbeat = (Instant::now(), c.ticks().0);
        }
        if heartbeat.0.elapsed() > MS(650) {
            return Err("Studio stalled while armed".into());
        }
        if led.elapsed() >= MS(1000) {
            s.green()?;
            led = Instant::now();
        }
        if edges.scan(s.read(7)?, &c.exposure) {
            let _ = c.scan_start.set(Instant::now());
            return Ok(());
        }
        std::thread::sleep(MS(35));
    }
    Err("Arm cancelled or timed out".into())
}
impl Scanner {
    pub fn record(
        &mut self,
        c: &DepthControl,
        path: &Path,
        sink: impl FnMut(Frame<'_>) -> Result<()>,
    ) -> Result<session::Report> {
        self.record_with(Profile::Full, c, path, sink)
    }
    pub fn record_with(
        &mut self,
        profile: Profile,
        c: &DepthControl,
        path: &Path,
        sink: impl FnMut(Frame<'_>) -> Result<()>,
    ) -> Result<session::Report> {
        if !c.key_start.load(Acquire) || c.preview_only.load(Acquire) || c.stopped() {
            return Err("Wireless capture requires operator start".into());
        }
        session::write_buffered(Link::WirelessScan, 0, path, c.buffer.clone(), |writer| {
            if profile.cropped() {
                writer.push(7, &profile.marker())?;
            }
            let mut scoped = Timing {
                session: &mut self.0,
                changed: profile.cropped(),
            };
            let result = acquire(scoped.session, c, writer, sink, profile);
            c.armed.store(false, Release);
            c.active_ir.store(false, Release);
            c.fill_ack.store(false, Release);
            c.stage.store(5, Release);
            if let Err(e) = scoped.reset() {
                return Err(format!(
                    "Could not restore default camera timing ({e}). Capture result {result:?}"
                )
                .into());
            }
            result
        })
    }
}
// Restore after the light/camera stop guard, including cancellation while armed.
struct Timing<'a> {
    session: &'a mut Session,
    changed: bool,
}
impl Timing<'_> {
    fn reset(&mut self) -> Result<()> {
        if self.changed {
            let period = self.session.set(17, &Rate::Hz20.command());
            let mode = self.session.set(20, &[0]);
            period?;
            mode?;
            self.changed = false;
        }
        Ok(())
    }
}
impl Drop for Timing<'_> {
    fn drop(&mut self) {
        let _ = self.reset();
    }
}
fn acquire(
    s: &mut Session,
    c: &DepthControl,
    w: &Writer,
    sink: impl FnMut(Frame<'_>) -> Result<()>,
    profile: Profile,
) -> Result<()> {
    c.mapping_floor.store(u64::MAX, Release);
    let mut edges = crate::exposure::Edges::default();
    s.snapshot_to(Some(w))?;
    if s.read::<1>(51)? != [0] {
        return Err("Wireless motion sensor busy".into());
    }
    s.ctrl.set_read_timeout(Some(MS(5000)))?;
    s.set(26, &[0, 0])?;
    s.set(20, &[u8::from(profile.cropped())])?;
    s.set(17, &profile.rate().command())?;
    s.dark()?;
    s.set(36, &[0])?;
    s.set(31, &[1])?;
    s.set(30, &[1, 0, 0])?;
    let data = s
        .data
        .as_ref()
        .ok_or("missing wireless data socket")?
        .try_clone()?;
    data.set_read_timeout(Some(MS(50)))?;
    s.ctrl.set_read_timeout(Some(MS(500)))?;
    arm(s, c, &mut edges)?;
    c.armed.store(false, Release);
    c.stage.store(3, Release);
    let stop = std::sync::atomic::AtomicBool::new(false);
    let (tx, rx) = sync_channel(192);
    std::thread::scope(|scope| {
        scope.spawn(|| read(data, tx, &stop));
        struct End<'a>(&'a std::sync::atomic::AtomicBool);
        impl Drop for End<'_> {
            fn drop(&mut self) {
                self.0.store(true, Release);
            }
        }
        let _stop_reader = End(&stop);
        let now = Instant::now();
        let mut input = Stream {
            rx,
            sink,
            c,
            w,
            state: State::default(),
            light: [0.; 3],
            last: [now; 2],
            rate: (now, 0),
        };
        if profile.cropped() {
            input
                .state
                .feed(Link::WirelessScan, 7, &profile.marker(), 0, &mut |_, _| {
                    Ok(())
                })?;
        }
        let mut guard = Shutdown { s, done: false };
        let trial = (|| {
            input.health(guard.s)?;
            guard.s.set(51, &[1])?;
            if guard.s.read::<1>(51)? != [1] {
                return Err("Wi-Fi IMU on unconfirmed".into());
            }
            guard.s.ctrl.set_read_timeout(Some(MS(5000)))?;
            guard.s.set(26, &[1, 1])?;
            guard.s.ctrl.set_read_timeout(Some(MS(500)))?;
            guard.s.set(18, &[16, 11, 184])?;
            guard.s.set(18, &[8, 2, 138])?;
            guard.s.set(19, &[8, 1, 144])?;
            input.watch(guard.s, &mut edges)
        })();
        let lights = guard.lights();
        if lights.is_err() {
            c.network.shutdown_fault.store(true, Release);
        }
        c.active_ir.store(false, Release);
        c.fill_ack.store(false, Release);
        c.stage.store(5, Release);
        if lights.is_ok() {
            println!("Wi-Fi IR and white off acknowledged");
        }
        let tail = (|| -> Result<()> {
            if let Ok((n, base)) = &trial
                && lights.is_ok()
            {
                w.push(4, &n.to_le_bytes())?;
                let start = Instant::now();
                let mut dark = 0;
                while start.elapsed() < MS(1500) && (input.n() < n + 11 || dark < 5) {
                    let before = input.n();
                    input.read()?;
                    if input.n() > before {
                        if (0..2).all(|i| input.light[i] <= base[i] * 1.25 + 1.) {
                            dark += 1;
                        } else {
                            dark = 0;
                        }
                    }
                }
                if dark < 5 {
                    return Err("Dark stereo tail not verified. Check both lights.".into());
                }
            }
            Ok(())
        })();
        let shutdown = guard.stop();
        if shutdown.is_err() {
            c.network.shutdown_fault.store(true, Release);
        }
        guard.done = lights.is_ok() && shutdown.is_ok();
        let outcome = (|| -> Result<()> {
            lights?;
            shutdown.map_err(|e| format!("Wi-Fi STOP unconfirmed. Power off scanner now. {e}"))?;
            trial?;
            tail?;
            let start = Instant::now();
            let mut quiet = Instant::now();
            while quiet.elapsed() < MS(350) {
                if input.read()? {
                    quiet = Instant::now();
                }
                if start.elapsed() > MS(3000) {
                    return Err("Wi-Fi data did not settle after stop".into());
                }
            }
            input.health(guard.s)?;
            Ok(())
        })();
        guard.s.ctrl.set_read_timeout(Some(MS(1500))).ok();
        outcome
    })
}

#[test]
fn delivery_measures_both_link_and_decoder_lag_without_inventing_missing_frames() {
    let net = Metrics::default();
    let t = Instant::now();
    let mut window = (t, 0);
    let mut last = t;
    for i in 0..=20 {
        let at = t + MS(1450 + 50 * i);
        net.arrival(&mut window, last, at, MS(12), 1 + i, Rate::Hz20);
        last = at;
    }
    assert_eq!(net.fps.load(Acquire), 20);
    assert_eq!(net.delayed.load(Acquire), 0);
    net.arrival(&mut window, last, last + MS(290), MS(10), 22, Rate::Hz20);
    net.arrival(
        &mut window,
        last + MS(290),
        last + MS(340),
        MS(230),
        23,
        Rate::Hz20,
    );
    assert_eq!(net.delayed.load(Acquire), 2);
    assert_eq!(net.stereo_lost.load(Acquire), 0);
}

#[test]
fn faster_baseline_checks_delivery_before_lighting() {
    let mut r = session::Report {
        frames: [35; 3],
        timing_outliers: [0, 0, 1],
        ..Default::default()
    };
    assert!(settled(&r));
    r.missing[1] = 34;
    assert!(!settled(&r));
    r.missing[1] = 0;
    r.frames[2] = 5;
    assert!(!settled(&r));
    r.frames[2] = 35;
    r.timing_outliers[1] = 1;
    assert!(!settled(&r));
    let net = Metrics::default();
    let start = Instant::now();
    let mut window = (start, 1);
    net.arrival(&mut window, start, start + MS(125), MS(1), 2, Rate::Hz25);
    assert_eq!(net.delayed.load(Acquire), 1);
}
