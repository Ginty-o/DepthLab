use depthlab_exstar::Recording;
use std::{env, path::Path};
type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

fn main() -> Result<()> {
    let a: Vec<_> = env::args_os().collect();
    match (a.get(1).and_then(|x| x.to_str()), a.len()) {
        #[cfg(windows)]
        (Some("usb"), 3) if a[2] == "--status" => {
            let (state, rtt) = depthlab_usb::status::StatusClient::open()?.connection()?;
            println!(
                "Channel {}, connection state {}, validated response in {:?}",
                state.channel, state.state, rtt
            );
        }
        #[cfg(windows)]
        (Some("usb"), 3) if a[2] == "--camera-limits" => {
            for (i, (w, h)) in depthlab_usb::status::StatusClient::open()?
                .camera_limits()?
                .into_iter()
                .enumerate()
            {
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
                "Usage: depthlab usb [--check-claim | --listen SECONDS | --check-button | --status | --camera-limits] | trace LOG | audit PROJECT | frame PROJECT INDEX NEW.png"
                    .into(),
            );
        }
    }
    Ok(())
}
