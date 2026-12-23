//! Explicit scanner endpoints. No discovery or changes to system routing.
mod capture;
pub mod decode;
pub mod laser;
#[cfg(windows)]
mod scan;
pub(crate) use capture::sensors;
#[cfg(windows)]
pub use scan::Metrics;
pub mod images;
mod rate;
pub use rate::{ColorClock, Profile, Rate};
pub mod relay;
mod wire;
use crate::{Result, health::Health};
use std::{
    io::Write,
    net::{SocketAddr, TcpStream},
    thread,
    time::{Duration, Instant},
};
/// Explicit private endpoints support a client bridge, routed LAN or a
/// port-mapped gateway. Direct AP mode keeps the original subnet guard.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Route {
    host: std::net::Ipv4Addr,
    control: u16,
    images: u16,
    direct: bool,
}
impl Route {
    pub const DIRECT: Self = Self {
        host: std::net::Ipv4Addr::new(192, 168, 42, 3),
        control: 9999,
        images: 10000,
        direct: true,
    };
    pub fn routed(host: &str, control: u16, images: u16) -> Result<Self> {
        let host: std::net::Ipv4Addr = host
            .trim()
            .parse()
            .map_err(|_| "Enter the scanner or router IPv4 address")?;
        if !host.is_private() || control == 0 || images == 0 || control == images {
            return Err("Use a private LAN IPv4 address and two distinct TCP ports".into());
        }
        Ok(Self {
            host,
            control,
            images,
            direct: false,
        })
    }
    pub fn direct(self) -> bool {
        self.direct
    }
}
fn connect(route: Route, port: u16) -> Result<TcpStream> {
    let t = Duration::from_millis(1500);
    let s = TcpStream::connect_timeout(&SocketAddr::from((route.host, port)), t)?;
    if route.direct && !s.local_addr()?.ip().to_string().starts_with("192.168.42.") {
        return Err("wrong local subnet".into());
    }
    s.set_nodelay(true)?;
    s.set_read_timeout(Some(t))?;
    s.set_write_timeout(Some(t))?;
    Ok(s)
}
/// One verified control and data connection. Never reconnect in a scan.
pub struct Scanner(Session);
#[derive(Debug)]
pub struct Telemetry {
    pub mode: u8,
    pub health: Health,
    pub keys: [u8; 3],
    pub fan_target: u8,
    pub feedback_raw: u8,
    pub elapsed: Duration,
}
impl Telemetry {
    fn validate(&self) -> Result<()> {
        let h = &self.health;
        if h.cpu_temp > 45
            || h.girder_temp > 40
            || h.mono_temp.iter().any(|t| *t > 45)
            || self.fan_target == 0
            || self.feedback_raw == 0
            || h.fan_blocked != 0
            || h.mipi_error != 0
        {
            return Err("Wireless cooling check failed".into());
        }
        Ok(())
    }
}
impl Scanner {
    /// Only with vendor applications closed, USB absent and the saved scanner AP selected.
    pub fn open() -> Result<Self> {
        Ok(Self(Session::open(true)?))
    }
    pub fn at(route: Route) -> Result<Self> {
        let mut s = Session::open_at(true, route)?;
        s.snapshot()?;
        Ok(Self(s))
    }
    pub fn connected(&mut self, chirp: bool) -> Result<Telemetry> {
        let t = self.0.telemetry()?;
        t.validate()?;
        if chirp {
            self.0.set(50, b"ca.pcm")?;
        }
        self.0.green()?;
        Ok(t)
    }
    /// One group of read operations. Consume the session on error.
    pub fn poll(mut self) -> Result<(Self, Telemetry)> {
        let sample = self.0.telemetry()?;
        Ok((self, sample))
    }
}
struct Session {
    ctrl: TcpStream,
    data: Option<TcpStream>,
    seq: u32,
}
impl Session {
    fn exchange(&mut self, q: &[u8]) -> Result<Vec<u8>> {
        self.ctrl.write_all(q)?;
        wire::response(&mut self.ctrl, q)
    }
    fn legacy(&mut self, id: u8) -> Result<Vec<u8>> {
        self.exchange(&wire::message(None, 3, id, &[]))
    }
    fn read<const N: usize>(&mut self, id: u8) -> Result<[u8; N]> {
        self.seq += 1;
        let b = self.exchange(&wire::message(Some(self.seq), 3, id, &[]))?;
        b.try_into()
            .map_err(|v: Vec<u8>| format!("read {id} length {} expected {N}", v.len()).into())
    }
    fn green(&mut self) -> Result<()> {
        self.set(48, &[1, 0, 255, 1, 0, 0, 1, 0, 0])
    }
    fn open(active: bool) -> Result<Self> {
        Self::open_at(active, Route::DIRECT)
    }
    fn open_at(active: bool, route: Route) -> Result<Self> {
        let mut s = Self {
            ctrl: connect(route, route.control)?,
            data: None,
            seq: 0,
        };
        let st = s.legacy(5)?;
        println!("initial state/channel={st:?}");
        if !matches!(st.as_slice(), [0, 0 | 1]) {
            return Err("expected idle scanner".into());
        }
        if !active && st[1] == 0 {
            return Ok(s);
        }
        if !route.direct {
            // A routed address is user supplied. Prove scanner identity before selection.
            let fw = s.legacy(0)?;
            if !fw.starts_with(b"TX2_LITE_") || !fw.windows(5).any(|b| b == b"V1.71") {
                return Err("Expected EINSTAR 2 firmware 1.71".into());
            }
        }
        if active {
            if !s.exchange(&wire::message(None, 16, 5, &[1, 0]))?.is_empty() {
                return Err("selection ACK".into());
            }
            s.data = Some(connect(route, route.images)?);
        }
        let fw = s.legacy(0)?;
        if !fw.starts_with(b"TX2_LITE_") || !fw.windows(5).any(|b| b == b"V1.71") {
            return Err("unexpected device or revision".into());
        }
        println!("verified TX2 Lite firmware 1.71");
        Ok(s)
    }
    fn telemetry(&mut self) -> Result<Telemetry> {
        let t = Instant::now();
        let mode = self.read::<1>(20)?;
        let h = Health::from(self.read::<25>(4)?);
        let keys = self.read::<3>(7)?;
        let [target] = self.read::<1>(80)?;
        let [actual] = self.read::<1>(81)?;
        Ok(Telemetry {
            mode: mode[0],
            health: h,
            keys,
            fan_target: target,
            feedback_raw: actual,
            elapsed: t.elapsed(),
        })
    }
    fn snapshot(&mut self) -> Result<()> {
        self.snapshot_to(None)
    }
    fn snapshot_to(&mut self, w: Option<&crate::session::Writer>) -> Result<()> {
        let sample = self.telemetry()?;
        sample.validate()?;
        let Telemetry {
            mode,
            health: h,
            keys,
            fan_target: target,
            feedback_raw: actual,
            elapsed,
        } = sample;
        if let Some(w) = w {
            w.cooling(target, actual, &h)?;
        }
        writeln!(
            std::io::stdout().lock(),
            "mode={mode:?} keys={keys:?} target={target} raw={actual} blocked={} mipi={} cpu={} girder={} mono={:?} power={} read_ms={}",
            h.fan_blocked,
            h.mipi_error,
            h.cpu_temp,
            h.girder_temp,
            h.mono_temp,
            h.power_size,
            elapsed.as_millis()
        )?;
        Ok(())
    }
}
pub use capture::{ambient, combined, infrared, white};
pub fn run(test: &str) -> Result<()> {
    if test == "laser-status" {
        return laser::status();
    }
    if test == "led" {
        return checks::indicator();
    }
    if test == "cues" {
        return checks::cues();
    }
    if !matches!(test, "identity" | "check" | "idle" | "poll") {
        return Err("unknown wireless test".into());
    }
    let mut s = Session::open(test != "identity")?;
    if test == "identity" {
        return Ok(());
    }
    s.snapshot()?;
    if test == "idle" {
        let t = Instant::now();
        let mut b = [0; 1];
        s.ctrl.set_read_timeout(Some(Duration::from_secs(30)))?;
        match s.ctrl.peek(&mut b) {
            Ok(0) => {
                println!("idle peer closed ms={}", t.elapsed().as_millis());
                return Ok(());
            }
            Ok(_) => return Err("Unexpected asynchronous control data".into()),
            Err(e)
                if matches!(
                    e.kind(),
                    std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                ) => {}
            Err(e) => return Err(e.into()),
        }
        s.ctrl.set_read_timeout(Some(Duration::from_millis(1500)))?;
        return s.snapshot();
    }
    let start = Instant::now();
    let steps = match test {
        "poll" => 30,
        _ => 0,
    };
    for i in 1..=steps {
        thread::sleep(Duration::from_secs(30 * i / steps).saturating_sub(start.elapsed()));
        print!("ms={} ", start.elapsed().as_millis());
        s.snapshot()?;
    }
    println!("wireless read sequence complete");
    Ok(())
}
pub mod checks;

#[test]
fn private_routing_preserves_ports_and_cannot_masquerade_as_the_scanner_ap() {
    let r = Route::routed(" 10.0.0.42 ", 14999, 15000).unwrap();
    assert!(!r.direct());
    assert_eq!(
        (r.host.octets(), r.control, r.images),
        ([10, 0, 0, 42], 14999, 15000)
    );
    assert_ne!(r, Route::DIRECT);
    for addr in [
        "127.0.0.1",
        "198.51.100.5",
        "224.0.0.1",
        "0.0.0.0",
        "router",
        "10.0.0.1:99",
        "10.0.0.1/24",
    ] {
        assert!(Route::routed(addr, 9999, 10000).is_err());
    }
    for (c, d) in [(0, 9999), (9999, 0), (9999, 9999)] {
        assert!(Route::routed("192.168.42.3", c, d).is_err());
    }
}
