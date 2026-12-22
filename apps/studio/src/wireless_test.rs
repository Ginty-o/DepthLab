use super::*;
use depthlab_usb::{
    Result,
    session::{self, Event},
};
#[test]
#[ignore = "Offline calibrated Wi-Fi fixture and GPU"]
fn wireless_stereo_order() -> Result<()> {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let m = depth::model(&root)?;
    let mut gpu = depthlab_stereo::gpu::Preview::room()?;
    let mut pairer = live::Pairer::default();
    let mut n = 0u64;
    let mut colors = 0;
    let mut votes = [0usize; 4];
    let mut feed = |f: depthlab_usb::recording::Frame<'_>| -> Result<()> {
        if f.channel == 2 {
            colors += 1;
            assert!(tint::data(f.packet).is_some());
        }
        if let Some(pair) = pairer.accept(f)? {
            n += 1;
            if (22..=37).contains(&n) {
                let mut l = pair.left.data;
                let mut r = pair.right.data;
                let mut counts = [0; 4];
                for k in 0..4 {
                    if k == 2 {
                        l.reverse();
                        r.reverse();
                    }
                    let pts = if k % 2 == 0 {
                        gpu.compute(&m, &l, &r)?
                    } else {
                        gpu.compute(&m, &r, &l)?
                    };
                    counts[k] = pts.len();
                    votes[k] += pts.len();
                }
                println!("pair {n} valid depths {counts:?}");
            }
        }
        Ok(())
    };
    let path = std::path::PathBuf::from(std::env::var_os("DL_WIFI_SAMPLE").unwrap());
    let file = std::fs::File::open(&path)?;
    if path.extension().is_some_and(|s| s == "bin") {
        let r = depthlab_usb::wifi::images::replay(file, |im| {
            depthlab_usb::wifi::decode::frames(im.stereo, im.id, im.ticks, im.jpeg, &mut feed)
        })?;
        assert_eq!(r.stereo, n);
        println!("orders {votes:?}");
        return Ok(());
    }
    let report = session::replay(file, |_, e| match e {
        Event::Jpeg {
            stereo,
            id,
            ticks,
            jpeg,
        } => depthlab_usb::wifi::decode::frames(stereo, id, ticks, jpeg, &mut feed),
        Event::Usb(f) => feed(f),
        _ => Ok(()),
    })?;
    report.verify()?;
    println!("stereo {n} color {colors} votes {votes:?}");
    assert_eq!(report.frames[1], n);
    assert_eq!(report.frames[2], colors);
    Ok(())
}

#[cfg(windows)]
#[test]
#[ignore = "Attended connection sound and LED, no imaging"]
fn scanner_indicators() -> Result<()> {
    use depthlab_usb::wifi::Route;
    let route = match std::env::var("DEPTHLAB_INDICATOR").as_deref() {
        Ok("USB") => None,
        Ok("direct") => Some(Route::DIRECT),
        Ok("address") => Some(Route::routed("192.168.42.3", 9999, 10000)?),
        _ => return Err("Select an indicator test".into()),
    };
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let link = connection::Connection::open(&root, route)?;
    for _ in 0..6 {
        std::thread::sleep(std::time::Duration::from_secs(1));
        println!(
            "{} ready={} signal={:?}",
            link.name(),
            link.ready(),
            link.strength()
        );
        assert!(link.ready());
    }
    Ok(())
}

#[test]
#[ignore = "Offline Room project, local GPU and calibration"]
fn room_project_rebuild() -> Result<()> {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let src = std::path::PathBuf::from(std::env::var_os("DEPTHLAB_ROOM_PROJECT").unwrap());
    let project = project::Project::load(&src)?;
    assert!(project.room);
    let dir = root
        .join("local")
        .join(format!("offline-room-{}", layers::stamp()));
    std::fs::create_dir(&dir)?;
    let out = dir.join("room.ply");
    let (msg, scene, _) = scan::build_project(&root, &project, &out, |_, _, _| Ok(()))?;
    println!("{msg}");
    assert!(out.is_file() && !scene.faces.is_empty());
    Ok(())
}

#[test]
#[ignore = "Local Wi-Fi scan, GPU and calibration, offline"]
fn wireless_room_build() -> Result<()> {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let input = std::path::PathBuf::from(std::env::var_os("DEPTHLAB_ROOM_TAKE").unwrap());
    let report = session::replay(std::fs::File::open(&input)?, |_, _| Ok(()))?;
    assert_eq!(report.link, Some(session::Link::WirelessScan));
    report.verify()?;
    let dir = root
        .join("local/E186")
        .join(format!("room-{}", layers::stamp()));
    std::fs::create_dir(&dir)?;
    let out = dir.join("wireless.ply");
    let mut project = project::Project::room();
    project.add(&input)?;
    let (msg, scene, _) = scan::build_project(&root, &project, &out, |_, _, _| Ok(()))?;
    println!(
        "{msg} / {} points / {} faces",
        scene.points.len(),
        scene.faces.len()
    );
    assert!(out.is_file() && !scene.faces.is_empty());
    tint::verify_room(&project, &out, &scene.points)?;
    let take = review::Take::open(&input)?;
    assert_eq!(take.counts.map(|n| n as u64), report.frames);
    assert_eq!(take.source, "Wi-Fi scan");
    Ok(())
}
