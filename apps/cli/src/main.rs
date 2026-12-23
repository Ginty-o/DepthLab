mod board;
mod inspect;
#[cfg(windows)]
mod monitor;
mod sensors;
use depthlab_exstar::Recording;
#[cfg(windows)]
use depthlab_usb::sdk::{Controls, Usb};
use std::{env, path::Path};
type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

fn main() -> Result<()> {
    let a: Vec<_> = env::args_os().collect();
    match (a.get(1).and_then(|x| x.to_str()), a.len()) {
        (Some(mode @ ("board" | "annuli")), 4) => {
            board::run(Path::new(&a[2]), Path::new(&a[3]), mode == "annuli")?
        }
        (Some("record-sensors"), 6) if a[4] == "--monitor-fan" => {
            use depthlab_usb::session::{Link, record};
            let link = match a[2].to_str() {
                Some("usb") => Link::Usb,
                Some("wifi") => Link::Wifi,
                _ => return Err("expected usb or wifi".into()),
            };
            let r = record(
                link,
                a[3].to_str().ok_or("seconds")?.parse()?,
                Path::new(&a[5]),
            )?;
            println!("{r:?}");
            r.verify()?;
        }
        (Some("sensor-replay"), 3 | 4) => {
            sensors::replay(Path::new(&a[2]), a.get(3).map(Path::new), false)?
        }
        (Some("sensor-export"), 4) => {
            sensors::replay(Path::new(&a[2]), Some(Path::new(&a[3])), true)?
        }
        (Some("wireless-loopback"), 3) => println!(
            "{:?}",
            depthlab_usb::wifi::relay::loopback(std::fs::File::open(&a[2])?)?
        ),
        (Some("wireless-replay"), 3) => println!(
            "{:?}",
            depthlab_usb::wifi::images::replay(std::fs::File::open(&a[2])?, |_| Ok(()))?
        ),
        (Some("wireless"), 5) if a[2] == "laser-wall" && a[3] == "--monitor-fan" => {
            depthlab_usb::wifi::laser::line_trial(Path::new(&a[4]))?
        }
        (Some("wireless"), 5) if a[2] == "laser-dark" && a[3] == "--monitor-fan" => {
            depthlab_usb::wifi::laser::dark_trial(Path::new(&a[4]))?
        }
        (Some("wireless"), 5) if a[2] == "white" && a[3] == "--monitor-fan" => {
            depthlab_usb::wifi::white(Path::new(&a[4]))?
        }
        (Some("wireless"), 5) if a[2] == "infrared" && a[3] == "--monitor-fan" => {
            depthlab_usb::wifi::infrared(Path::new(&a[4]))?
        }
        (Some("wireless"), 5) if a[2] == "combined" && a[3] == "--monitor-fan" => {
            depthlab_usb::wifi::combined(Path::new(&a[4]))?
        }
        (Some("wireless"), 5) if a[2] == "ambient" && a[3] == "--monitor-fan" => {
            depthlab_usb::wifi::ambient(Path::new(&a[4]))?
        }
        (Some("wireless"), 4) if a[2] == "compare" => {
            depthlab_usb::wifi::checks::compare(Path::new(&a[3]))?
        }
        (Some("wireless"), 4) if a[2] == "motion" => {
            depthlab_usb::wifi::checks::motion(Path::new(&a[3]))?
        }
        (Some("wireless"), 3) => depthlab_usb::wifi::run(a[2].to_str().unwrap_or(""))?,
        (Some("import-raw"), 4) => println!(
            "{:?}",
            depthlab_usb::recording::import(std::fs::File::open(&a[2])?, Path::new(&a[3]))?
        ),
        (Some("play"), 3 | 4) => {
            let mut out = if let Some(p) = a.get(3) {
                Some(std::fs::File::create_new(p)?)
            } else {
                None
            };
            let report = depthlab_usb::recording::replay(std::fs::File::open(&a[2])?, |f| {
                if let Some(w) = &mut out {
                    std::io::Write::write_all(w, f.packet)?;
                }
                Ok(())
            })?;
            println!("{report:?}");
        }
        #[cfg(windows)]
        (Some("usb"), 6) if a[2] == "--record-ambient" && a[4] == "--monitor-fan" => {
            let seconds = a[3].to_str().ok_or("Invalid duration")?.parse()?;
            let report = depthlab_usb::sdk::record(&mut Usb, seconds, Path::new(&a[5]))?;
            println!("idle=true quiet=true {report:?}");
        }
        (Some("board-info"), 4) => {
            let values = depthlab_usb::metadata::board(
                &std::fs::read(&a[2])?,
                &std::fs::read_to_string(&a[3])?,
            )?;
            println!("board_matches=true native_fields={values:?}");
        }
        (Some("ccf"), 3) => {
            let path = Path::new(&a[2]);
            let mut centers = vec![];
            let mut reference = None;
            for name in ["Left", "Right", "Tex", "TexCCFSample"] {
                let file = if name == "TexCCFSample" {
                    "TexCCFSample_bin.txt".to_owned()
                } else {
                    format!("{name}CCF_bin.txt")
                };
                let c =
                    depthlab_exstar::calibration::Camera::parse(&std::fs::read(path.join(file))?)?;
                println!("{name} focal={:?} residual_field={}", c.focal, c.error);
                centers.push(c.center());
                let (origin, rotation) = c.relative_to(reference.get_or_insert(c.clone()));
                println!(
                    "principal={:?} alpha={} distortion={:?} origin_in_left={origin:.6?} left_to_camera_rotation={rotation:.8?}",
                    c.principal, c.skew, c.distortion
                );
            }
            let d = (0..3)
                .map(|i| (centers[0][i] - centers[1][i]).powi(2))
                .sum::<f64>()
                .sqrt();
            println!("baseline_native={d:.8}");
        }
        #[cfg(windows)]
        (Some("usb"), 6) if a[2] == "--chart" && a[4] == "--monitor-fan" => {
            depthlab_usb::steps::capture(a[3].to_str().unwrap_or(""), Some(Path::new(&a[5])))?
        }
        #[cfg(windows)]
        (Some("usb"), 5) if a[2] == "--camera-steps" && a[4] == "--monitor-fan" => {
            depthlab_usb::steps::trial(a[3].to_str().unwrap_or(""))?
        }
        #[cfg(windows)]
        (Some("usb"), 6) if a[2] == "--white-pulse-chart" && a[4] == "--monitor-fan" => {
            depthlab_usb::optics::white_at(Path::new(&a[5]), a[3].to_str().unwrap_or(""))?
        }
        #[cfg(windows)]
        (Some("usb"), 5) if a[2] == "--ir-timing" && a[3] == "--monitor-fan" => {
            depthlab_usb::optics::timing(Path::new(&a[4]))?
        }
        #[cfg(windows)]
        (Some("usb"), 5) if a[2] == "--ir-pulse-plane" && a[3] == "--monitor-fan" => {
            depthlab_usb::optics::ir_pair_burst(Path::new(&a[4]))?
        }
        #[cfg(windows)]
        (Some("usb"), 6) if a[2] == "--ir-pulse-plane" && a[4] == "--monitor-fan" => {
            depthlab_usb::optics::ir_at(Path::new(&a[5]), a[3].to_str().ok_or("Invalid exposure")?)?
        }
        #[cfg(windows)]
        (Some("usb"), 5) if a[2] == "--white-pulse-chart" && a[3] == "--monitor-fan" => {
            depthlab_usb::optics::white_chart(Path::new(&a[4]))?
        }
        #[cfg(windows)]
        (Some("usb"), 5) if a[2] == "--optics-test" && a[4] == "--monitor-fan" => {
            depthlab_usb::optics::trial(a[3].to_str().unwrap_or(""))?
        }
        #[cfg(windows)]
        (Some("usb"), 5) if a[2] == "--camera-test" && a[4] == "--monitor-fan" => {
            depthlab_usb::camera::trial(a[3].to_str().unwrap_or(""))?
        }
        #[cfg(windows)]
        (Some("usb"), 3) if a[2] == "--fan-pulse" => depthlab_usb::status::fan::pulse()?,
        #[cfg(windows)]
        (Some("usb"), 4) if a[2] == "--audible-cue" => {
            Usb.cue(a[3].to_str().unwrap_or("").parse()?)?;
            println!("sound_request_acknowledged=true");
        }
        #[cfg(windows)]
        (Some("usb"), 4) if a[2] == "--calibration-info" => {
            let dir = Path::new(&a[3]);
            std::fs::create_dir(dir)?;
            let (fw, fields) = Usb.calibration_info()?;
            for (name, data) in ["calibration", "time", "board"].into_iter().zip(fields) {
                use std::io::Write;
                std::fs::File::create_new(dir.join(name))?.write_all(&data)?;
            }
            println!("firmware={fw} matched_twice=true");
        }
        #[cfg(windows)]
        (Some("usb"), 3) if a[2] == "--saved-white-balance" => {
            let gains = Usb.saved_white_balance()?;
            println!("saved_white_balance={gains:?}");
        }
        #[cfg(windows)]
        (Some("usb"), 3) if a[2] == "--white-balance" => {
            let [r, g, b] = Usb.white_balance()?;
            println!("texture_rgb_raw={r},{g},{b}");
        }
        #[cfg(windows)]
        (Some("usb"), 3) if a[2] == "--fan" => {
            let (target, actual) = Usb.fan()?;
            println!("Fan raw target={target} actual={actual}");
        }
        #[cfg(windows)]
        (Some("usb"), 3) if a[2] == "--select-usb" => depthlab_usb::initialization::select_usb()?,
        #[cfg(windows)]
        (Some("usb"), 3) if a[2] == "--init-check" || a[2] == "--early-stop" => println!(
            "{}",
            depthlab_usb::initialization::check(a[2] == "--early-stop")?
        ),
        (Some("verify-burst"), 3) => println!(
            "{}",
            depthlab_usb::readiness::verify(&std::fs::read(&a[2])?)?
        ),
        #[cfg(windows)]
        (Some("usb"), 4) if a[2] == "--imu-test" || a[2] == "--imu-motion" => {
            println!(
                "{}",
                depthlab_usb::motion::sample(Path::new(&a[3]), a[2] == "--imu-motion")?
            )
        }
        #[cfg(windows)]
        (Some("usb"), 4)
            if a[2] == "--ambient" || a[2] == "--ir-test" || a[2] == "--texture-light-test" =>
        {
            use depthlab_usb::live::Light;
            let mode = if a[2] == "--ir-test" {
                Light::Infrared
            } else if a[2] == "--texture-light-test" {
                Light::Texture
            } else {
                Light::Ambient
            };
            for line in depthlab_usb::live::capture(Path::new(&a[3]), mode)? {
                println!("{line}");
            }
        }
        #[cfg(windows)]
        (Some("usb"), 3) if a[2] == "--monitor" => monitor::monitor()?,
        #[cfg(windows)]
        (Some("usb"), 3) if a[2] == "--indicator-test" => depthlab_usb::indicator::check()?,
        #[cfg(windows)]
        (Some("usb"), 3) if a[2] == "--modes" => {
            let (camera, imu) = Usb.modes()?;
            println!("Camera mode {}, IMU switch {}", camera, imu);
        }
        #[cfg(windows)]
        (Some("usb"), 3) if a[2] == "--ranges" => {
            for r in Usb.camera_ranges()? {
                println!("{r:?} (raw units)")
            }
        }
        #[cfg(windows)]
        (Some("usb"), 3) if a[2] == "--health" => println!(
            "Raw telemetry (units and enums provisional) {:#?}",
            Usb.health()?
        ),
        #[cfg(windows)]
        (Some("usb"), 3) if a[2] == "--watch-keys" => {
            let mut c = depthlab_usb::status::StatusClient::open()?;
            let t = std::time::Instant::now();
            let mut prev = None;
            let mut samples = 0;
            while t.elapsed().as_secs() < 60 {
                let k = c.keys().map_err(|e| {
 let elapsed=t.elapsed().as_millis();
 format!("Button polling stopped after {samples} samples at {elapsed} ms. Discard previous button states. {e}")
 })?;
                samples += 1;
                if prev.as_ref() != Some(&k) {
                    println!(
                        "{} ms {k:?} {:?}",
                        t.elapsed().as_millis(),
                        depthlab_usb::keys::Keys::from(k)
                    );
                    prev = Some(k);
                }
                std::thread::sleep(std::time::Duration::from_millis(50));
            }
            println!("{samples} samples");
        }
        #[cfg(windows)]
        (Some("usb"), 3) if a[2] == "--keys" => {
            let k = Usb.keys()?;
            println!("{k:?} {:?}", depthlab_usb::keys::Keys::from(k))
        }
        #[cfg(windows)]
        (Some("usb"), 3) if a[2] == "--status" => {
            let state = Usb.link()?;
            println!(
                "Channel {}, connection state {}, validated response in {:?}",
                state.channel, state.state, state.round_trip
            );
        }
        #[cfg(windows)]
        (Some("usb"), 3) if a[2] == "--camera-limits" => {
            for (i, (w, h)) in Usb.camera_limits()?.into_iter().enumerate() {
                println!("Camera {i} max {w}x{h}")
            }
        }
        #[cfg(windows)]
        (Some("usb"), 3) if a[2] == "--check-button" => {
            println!("{}", depthlab_usb::check_button()?)
        }
        (Some("usb"), 4) if a[2] == "--listen" => {
            let seconds = a[3].to_str().ok_or("Invalid duration")?.parse()?;
            for line in depthlab_usb::listen(seconds)? {
                println!("{line}");
            }
        }
        (Some("usb"), 3) if a[2] == "--check-claim" => {
            depthlab_usb::check_claim()?;
            println!("Claimed and released EINSTAR 2 interface 2.");
        }
        (Some("usb"), 2) => {
            for line in depthlab_usb::inspect()? {
                println!("{line}")
            }
        }
        (Some("stack"), 4) => {
            use depthlab_usb::texture::{HEIGHT, WIDTH, luma_frames};
            let d = std::fs::read(&a[2])?;
            let frames = luma_frames(&d);
            let tail = frames.get(frames.len().saturating_sub(6)..).unwrap();
            if tail.len() != 6
                || tail
                    .windows(2)
                    .any(|w| w[0].0.checked_add(1) != Some(w[1].0))
            {
                return Err("Need six consecutive final textures".into());
            }
            let y = depthlab_render::average_six(std::array::from_fn(|i| tail[i].1))?;
            let hi = depthlab_render::save_luma(&y, WIDTH as u32, HEIGHT as u32, Path::new(&a[3]))?;
            println!(
                "Frames {}..{}, mean luma stretched from 0..{hi}",
                tail[0].0, tail[5].0
            );
        }
        (Some("texture"), 4) => {
            use depthlab_usb::texture::{HEIGHT, WIDTH, luma_frames};
            let d = std::fs::read(&a[2])?;
            let (id, y) = luma_frames(&d)
                .pop()
                .ok_or("No complete TX2 texture with following header")?;
            let hi = depthlab_render::save_luma(y, WIDTH as u32, HEIGHT as u32, Path::new(&a[3]))?;
            println!("Texture {id}, grayscale 0..{hi} stretched to 0..255");
        }
        (Some("color-frame"), 5 | 6) => {
            let index = a[3].to_str().ok_or("Invalid index")?.parse::<usize>()?;
            let white = if let Some(w) = a.get(5) {
                let parts = w
                    .to_str()
                    .ok_or("Expected R,G,B")?
                    .split(',')
                    .map(str::parse::<u8>)
                    .collect::<std::result::Result<Vec<_>, _>>()?;
                Some(
                    parts
                        .try_into()
                        .map_err(|_| "Expected three white reference channels")?,
                )
            } else {
                None
            };
            let bytes = std::fs::read(&a[2])?;
            let frames = depthlab_usb::planes::planes(&bytes);
            let frame = frames
                .iter()
                .filter(|f| f.chroma.is_some())
                .nth(index)
                .ok_or("Texture index out of range")?;
            depthlab_render::color::save_preview(
                frame.pixels,
                frame.chroma.ok_or("Missing chroma")?,
                frame.width,
                frame.height,
                false,
                white,
                Path::new(&a[4]),
            )?;
            println!("texture_index={index} id={} white={white:?}", frame.id);
        }
        (Some("inspect"), 3 | 4) => inspect::inspect(Path::new(&a[2]), a.get(3).map(Path::new))?,
        (Some("verify-imu"), 3) => {
            let samples = depthlab_usb::inertial::decode(&std::fs::read(&a[2])?)?;
            depthlab_usb::inertial::check_cadence(&samples)?;
            println!("samples={} cadence=12_or_13", samples.len());
        }
        (Some("imu-csv"), 3) => {
            let samples = depthlab_usb::inertial::decode(&std::fs::read(&a[2])?)?;
            println!("packet_us,word0,word1,ax,ay,az,gx,gy,gz");
            for s in samples {
                let [x, y, z, a, b, c] = s.axes;
                println!(
                    "{},{},{},{x},{y},{z},{a},{b},{c}",
                    s.packet_us, s.word0, s.word1
                )
            }
        }
        (Some("trace"), 3) => {
            for line in depthlab_usb::trace::audit(Path::new(&a[2]))? {
                println!("{line}");
            }
        }
        (Some("audit"), 3) => {
            let r = Recording::open(Path::new(&a[2]))?.audit()?;
            println!(
                "{} frames, {} chunks, {}x{}, {} positive finite samples, {} empty frames",
                r.frames, r.chunks, r.width, r.height, r.positive, r.empty
            );
        }
        (Some("frame"), 5) => {
            let idx = a[3].to_str().ok_or("Invalid index")?.parse()?;
            let frame = Recording::open(Path::new(&a[2]))?.frame(idx)?;
            let (lo, hi) = depthlab_render::save_png(&frame, Path::new(&a[4]))?;
            println!("Frame {idx}, positive depth p01..p99 {lo:.2}..{hi:.2} (native units)");
        }
        _ => {
            return Err(
                "Usage: depthlab board-info BOARD_FIELD BOARD.txt | annuli USB_SESSION NEW.csv | board EP83_OR_USB_SESSION NEW.csv | record-sensors usb|wifi SECONDS --monitor-fan NEW.dlfr | sensor-replay SESSION.dlfr [NEW.csv] | sensor-export SESSION.dlfr NEW_DIR | wireless-replay WIFI.bin | import-raw EP83 NEW.dlfr | play FILE.dlfr [NEW.bin] | usb [--record-ambient SECONDS --monitor-fan NEW.dlfr | --chart PLAN --monitor-fan NEW_DIR | --camera-steps PLAN --monitor-fan | --white-pulse-chart [1000|2000|3000] --monitor-fan NEW_DIR | --ir-timing --monitor-fan NEW_DIR | --ir-pulse-plane [650|2000|4000] --monitor-fan NEW_DIR | --optics-test texture|ir --monitor-fan | --camera-test PROFILE --monitor-fan | --audible-cue calibration|failure | --calibration-info NEW_DIR | --saved-white-balance | --white-balance | --fan | --fan-pulse | --select-usb | --init-check | --early-stop | --check-claim | --listen SECONDS | --check-button | --status | --health | --monitor | --ranges | --modes | --indicator-test | --keys | --watch-keys | --camera-limits | --ambient NEW_DIR | --ir-test NEW_DIR | --texture-light-test NEW_DIR | --imu-test NEW.bin | --imu-motion NEW.bin] | ccf PROFILE_DIR | stack EP83.bin NEW.png | texture EP83.bin NEW.png | verify-burst EP83.bin | color-frame EP83.bin INDEX NEW.png [R,G,B] | inspect EP83.bin [NEW_DIR] | verify-imu CAPTURE.bin | imu-csv CAPTURE.bin | trace LOG | audit PROJECT | frame PROJECT INDEX NEW.png"
                    .into(),
            );
        }
    }
    Ok(())
}
