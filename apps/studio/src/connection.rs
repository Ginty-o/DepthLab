//! The selected link belongs to Home, across project navigation. One owner
//! serializes status indication and capture. No background reconnect.
use depthlab_usb::{
    Result,
    wifi::{Profile, Route, Scanner},
};
use eframe::egui::*;
use std::{
    path::Path,
    sync::{
        Arc, Mutex,
        atomic::{
            AtomicBool, AtomicU8,
            Ordering::{Acquire, Release},
        },
    },
    thread,
    time::{Duration, Instant},
};
const SECOND: Duration = Duration::from_secs(1);
pub struct Connection {
    pub route: Option<Route>,
    pub device: Mutex<Option<Scanner>>,
    summary: Mutex<String>,
    failed: AtomicBool,
    camera: CameraChoices,
    signal: AtomicU8,
}
pub type Link = Arc<Connection>;
fn script(root: &Path, body: &str) -> Result<String> {
    let out = super::station::shell(root)
        .args(["-Command", body])
        .output()?;
    if !out.status.success() {
        return Err(String::from_utf8_lossy(&out.stderr)
            .lines()
            .next()
            .unwrap_or("Scanner connection failed")
            .to_owned()
            .into());
    }
    Ok(String::from_utf8_lossy(&out.stdout).trim().to_owned())
}
pub fn guard(root: &Path) -> Result<()> {
    script(
        root,
        r#"$ErrorActionPreference='Stop'
$rx='shining3d|shining 3d|einscan|einstar|exstar|scanhub|scanservice|SnSyncService|Sn3DprocessManager'
if(Get-CimInstance Win32_Process | Where-Object { $_.Name -match $rx -or $_.ExecutablePath -match $rx }){throw 'Close EXStar before connecting'}
if(Get-CimInstance Win32_Service | Where-Object { $_.State -eq 'Running' -and ($_.Name -match $rx -or $_.DisplayName -match $rx -or $_.PathName -match $rx) }){throw 'Scanner service is active'}
if(@(Get-Process depthlab-studio* -ErrorAction SilentlyContinue).Count -gt 1 -or (Get-Process depthlab,depthlab-guide -ErrorAction SilentlyContinue)){throw 'Close other scanner clients'}"#,
    )?;
    Ok(())
}
fn join(root: &Path) -> Result<()> {
    script(
        root,
        r#"$ErrorActionPreference='Stop'
function Test-ScannerNetwork {
  return [bool]((netsh wlan show interfaces) -match '^\s+SSID\s+:\s*Einstar2_\w+\s*$')
}
if(!(Test-ScannerNetwork)){
 $p=@(netsh wlan show profiles | ForEach-Object {if($_ -match ':\s*(Einstar2_\w+)\s*$'){$Matches[1]}})
 if($p.Count -ne 1){throw 'Select the scanner Wi-Fi in Windows first, then reconnect here'}
 netsh wlan connect name="$($p[0])" | Out-Null
}
for($i=0;$i -lt 20;$i++){
 if((Test-ScannerNetwork) -and (Get-NetIPAddress -AddressFamily IPv4|Where-Object {$_.IPAddress -like '192.168.42.*' -and $_.AddressState -eq 'Preferred'})){exit 0}
 Start-Sleep -Milliseconds 450
}
throw 'Scanner network unavailable. Check power and saved Wi-Fi profile.'"#,
    )?;
    Ok(())
}
fn signal(root: &Path) -> u8 {
    script(
        root,
        r#"$ok=$false
foreach($line in netsh wlan show interfaces){
 if($line -match '^\s+SSID\s+:'){$ok=$line -match ':\s*Einstar2_\w+\s*$'}
 if($ok -and $line -match '^\s+Signal\s+:\s*(\d+)%'){$Matches[1];break}
}"#,
    )
    .ok()
    .and_then(|s| s.parse::<u8>().ok())
    .filter(|v| *v <= 100)
    .unwrap_or(255)
}
#[cfg(windows)]
fn usb_connect(root: &Path) -> Result<String> {
    use depthlab_usb::{initialization, status::StatusClient};
    let start = Instant::now();
    let mut disconnected = false;
    loop {
        let state = StatusClient::open()?.connection()?.0;
        if state.state == 0 {
            if state.channel == 1 {
                if !disconnected {
                    // Disconnect only the saved scanner AP during an explicit return.
                    script(
                        root,
                        r#"$ErrorActionPreference='Stop'
if(Get-NetTCPConnection -RemoteAddress '192.168.42.3' -State Established -ErrorAction SilentlyContinue){throw 'Close wireless scanner connection first'}
$name=$null
foreach($line in netsh wlan show interfaces){
 if($line -match '^\s+Name\s+:\s*(.+?)\s*$'){$name=$Matches[1]}
 if($name -and $line -match '^\s+SSID\s+:\s*Einstar2_\w+\s*$'){netsh wlan disconnect interface="$name" | Out-Null}
}
if((netsh wlan show interfaces) -match '^\s+SSID\s+:\s*Einstar2_\w+\s*$'){throw 'Disconnect scanner Wi-Fi before switching to USB'}"#,
                    )?;
                    disconnected = true;
                    continue;
                }
                initialization::select_usb()?;
            }
            return super::station::check(root);
        }
        if state.state != 1 || start.elapsed() > SECOND * 10 {
            return Err("Scanner busy. Wait for the blue waiting light.".into());
        }
        thread::sleep(Duration::from_millis(200));
    }
}
// A Room pass must not silently inherit the last Object crop, or vice versa.
struct CameraChoices {
    object: AtomicBool,
    room: AtomicBool,
}
impl Default for CameraChoices {
    fn default() -> Self {
        Self {
            object: AtomicBool::new(false),
            room: AtomicBool::new(false),
        }
    }
}
impl CameraChoices {
    fn cropped(&self, room: bool) -> &AtomicBool {
        if room { &self.room } else { &self.object }
    }
}
impl Connection {
    pub fn profile(&self, room: bool) -> Profile {
        if self.route.is_some()
            && self
                .camera
                .cropped(room)
                .load(std::sync::atomic::Ordering::Acquire)
        {
            Profile::Motion
        } else {
            Profile::Full
        }
    }
    pub fn set_profile(&self, room: bool, profile: Profile) {
        self.camera.cropped(room).store(
            profile == Profile::Motion,
            std::sync::atomic::Ordering::Release,
        );
    }
    pub fn scan_settings(&self, ui: &mut Ui, room: bool) -> bool {
        let current = self.profile(room);
        let mut selected = current;
        ui.horizontal_wrapped(|ui| {
            ui.label("Wi-Fi camera");
            ui.selectable_value(&mut selected, Profile::Full, "Full view  20 fps");
            ui.selectable_value(&mut selected, Profile::Motion, "Center crop  25 fps");
        });
        if current != selected {
            self.set_profile(room, selected);
        }
        if selected.cropped() {
            if room {
                ui.small("Narrower view. Keep a corner or furniture in view as you move. Live color updates at 10 fps.");
            } else {
                ui.small("Keep the subject centered. Live color updates at 10 fps.");
            }
        } else {
            ui.small("Widest stereo view. Color updates at 20 fps.");
        }
        ui.small("Power off the scanner if the link fails and lights stay on.");
        current != selected
    }

    #[cfg(windows)]
    pub fn open(root: &Path, route: Option<Route>) -> Result<Link> {
        guard(root)?;
        let (device, text) = if let Some(r) = route {
            if r.direct() {
                join(root)?;
            }
            let mut scanner = Scanner::at(r)?;
            let t = scanner.connected(true)?;
            (Some(scanner), format!("{}% battery", t.health.power_size))
        } else {
            let status = usb_connect(root)?;
            depthlab_usb::status::StatusClient::open()?.connected(true)?;
            (None, status)
        };
        let link = Arc::new(Self {
            route,
            device: Mutex::new(device),
            summary: Mutex::new(text),
            failed: AtomicBool::new(false),
            camera: CameraChoices::default(),
            signal: AtomicU8::new(255),
        });
        let weak = Arc::downgrade(&link);
        thread::spawn(move || {
            loop {
                thread::sleep(SECOND);
                let Some(link) = weak.upgrade() else { break };
                if !link.ready() {
                    break;
                }
                if let Ok(mut owner) = link.device.try_lock() {
                    if !link.ready() {
                        break;
                    }
                    let result = (|| -> Result<()> {
                        if let Some(s) = owner.as_mut() {
                            let t = s.connected(false)?;
                            *link.summary.lock().unwrap() = format!(
                                "{}% battery   /   {} ms status",
                                t.health.power_size,
                                t.elapsed.as_millis()
                            );
                        } else {
                            depthlab_usb::status::StatusClient::open()?.connected(false)?;
                        }
                        Ok(())
                    })();
                    if let Err(e) = result {
                        owner.take();
                        link.fail(e.to_string());
                        break;
                    }
                }
            }
        });
        if route.is_some_and(Route::direct) {
            let weak = Arc::downgrade(&link);
            let path = root.to_owned();
            thread::spawn(move || {
                while let Some(link) = weak.upgrade() {
                    if !link.ready() {
                        break;
                    }
                    link.signal.store(signal(&path), Release);
                    drop(link);
                    thread::sleep(SECOND * 2);
                }
            });
        }
        Ok(link)
    }
    #[cfg(not(windows))]
    pub fn open(_: &Path, _: Option<Route>) -> Result<Link> {
        Err("Requires Windows".into())
    }
    pub fn disconnect(&self) {
        self.failed.store(true, Release);
        if let Ok(mut device) = self.device.try_lock() {
            device.take();
        }
    }
    pub fn ready(&self) -> bool {
        !self.failed.load(Acquire)
    }
    pub fn fail(&self, reason: String) {
        *self.summary.lock().unwrap() = format!("Disconnected. {reason}");
        self.failed.store(true, Release);
    }
    pub fn name(&self) -> &'static str {
        match self.route {
            None => "USB",
            Some(r) if r.direct() => "Direct Wi-Fi",
            Some(_) => "Routed Wi-Fi",
        }
    }
    pub fn strength(&self) -> Option<u8> {
        Some(self.signal.load(Acquire)).filter(|v| *v <= 100)
    }
    pub fn status(&self, ui: &mut Ui) {
        ui.ctx().request_repaint_after(SECOND);
        let message = self.summary.lock().unwrap().clone();
        if self.ready() {
            ui.colored_label(super::MINT, format!("{} connected", self.name()));
            ui.small(message);
            if self.route.is_some() {
                self.radio(ui);
            }
        } else {
            ui.colored_label(Color32::YELLOW, message);
        }
    }
    pub fn radio(&self, ui: &mut Ui) {
        match self.strength() {
            Some(n) if n < 55 => {
                ui.colored_label(Color32::YELLOW, format!("Weak Wi-Fi {n}% · Move closer"));
            }
            Some(n) => {
                ui.label(format!("Wi-Fi signal {n}%"));
            }
            None => {
                ui.small(if self.route.is_some_and(Route::direct) {
                    "Signal unavailable"
                } else {
                    "Routed link · radio signal unknown"
                });
            }
        }
    }
}
#[derive(Default)]
pub struct Settings {
    mode: usize,
    host: String,
    ports: Option<[u16; 2]>,
}
impl Settings {
    pub fn choose(&mut self, ui: &mut Ui, idle: bool) -> Option<Result<Option<Route>>> {
        ui.horizontal_wrapped(|ui| {
            for (i, label) in ["USB", "Direct Wi-Fi", "Router"].iter().enumerate() {
                ui.selectable_value(&mut self.mode, i, *label);
            }
        });
        let ports = self.ports.get_or_insert([9999, 10000]);
        let label = match self.mode {
            0 => {
                ui.label("Use a SuperSpeed port. Returning from direct Wi-Fi releases the scanner network.");
                "Connect via USB"
            }
            1 => {
                ui.label("Join the saved EINSTAR 2 Wi-Fi profile on this PC. This can change the current Wi-Fi connection. USB may remain attached.");
                "Join scanner Wi-Fi"
            }
            _ => {
                ui.label("Enter the scanner address reachable through your private router, or a gateway forwarding both TCP ports to the scanner.");
                ui.horizontal_wrapped(|ui| {
                    ui.label("IPv4");
                    ui.add(
                        TextEdit::singleline(&mut self.host)
                            .hint_text("192.168.42.3")
                            .desired_width(135.),
                    );
                    for (port, name) in ports.iter_mut().zip(["Control", "Images"]) {
                        ui.label(name);
                        ui.add(DragValue::new(port).range(1..=65535));
                    }
                });
                ui.small("Private LAN only. The router must already have a path to scanner Wi-Fi. No changes to Windows routes or router settings.");
                "Connect through router"
            }
        };
        if self.mode != 0 {
            ui.label("Experimental · 20 or 25 fps JPEG · keep the scanner within reach to power off if the connection fails.");
        }
        super::home::primary(ui, label, idle).then(|| match self.mode {
            0 => Ok(None),
            1 => Ok(Some(Route::DIRECT)),
            _ => Route::routed(&self.host, ports[0], ports[1]).map(Some),
        })
    }
}

#[test]
fn camera_profile_is_connection_local_and_wireless_only() {
    let link = |route| Connection {
        route,
        device: Mutex::new(None),
        summary: Mutex::new(String::new()),
        failed: AtomicBool::new(false),
        camera: CameraChoices::default(),
        signal: AtomicU8::new(255),
    };
    let wifi = link(Some(Route::DIRECT));
    assert_eq!(wifi.profile(false), Profile::Full);
    assert_eq!(wifi.profile(true).rate().hz(), 20);
    wifi.set_profile(true, Profile::Motion);
    assert_eq!(wifi.profile(true).rate().hz(), 25);
    wifi.set_profile(true, Profile::Full);
    wifi.set_profile(false, Profile::Motion);
    assert_eq!(wifi.profile(true), Profile::Full);
    assert_eq!(wifi.profile(false), Profile::Motion);
    let usb = link(None);
    assert_eq!(usb.profile(true), Profile::Full);
    for room in [true, false] {
        usb.set_profile(room, Profile::Motion);
        assert_eq!(usb.profile(room), Profile::Full);
    }
    let fresh = link(Some(Route::DIRECT));
    assert_eq!(fresh.profile(false), Profile::Full);
    assert_eq!(fresh.profile(true), Profile::Full);
}
