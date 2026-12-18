//! Optional offline job. Keep the normal mesh even if the detail checks fail.
use depthlab_stereo::tracking::Mesh;
use depthlab_usb::Result;
use std::sync::atomic::{AtomicBool, Ordering};
use std::{
    env,
    fs::{self, File},
    path::Path,
    process::Command,
};
pub fn finish(root: &Path, take: &Path, trace: &Path, out: &Path, pitch: f32) -> Result<Mesh> {
    controlled(root, take, trace, out, pitch, &AtomicBool::new(false))
}
pub fn controlled(
    root: &Path,
    take: &Path,
    trace: &Path,
    out: &Path,
    pitch: f32,
    cancel: &AtomicBool,
) -> Result<Mesh> {
    let check = || -> Result<()> {
        if cancel.load(Ordering::Acquire) {
            Err("Detail cancelled".into())
        } else {
            Ok(())
        }
    };
    check()?;
    if !(0.18..=1.).contains(&pitch) || !take.is_file() || !trace.is_file() {
        return Err("need an existing take, trace and 0.18 to 1 mm pitch".into());
    }
    let abs = |p: &Path| std::path::absolute(p);
    let root = abs(root)?;
    let dest = abs(out)?;
    fs::create_dir(&dest)?;
    let log_path = dest.join("build.log");
    let log = File::create_new(&log_path)?;
    let mut cmd = Command::new("python");
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        cmd.creation_flags(0x08000000);
    }
    let mut child = cmd
        .current_dir(&root)
        .env(
            "PYTHONPATH",
            env::join_paths(["local/d30lib", "local/d16lib", "scripts"].map(|dir| root.join(dir)))?,
        )
        .env("OPENBLAS_NUM_THREADS", "1")
        .env("OMP_NUM_THREADS", "1")
        .arg("-u")
        .arg(root.join("scripts/pipeline40.py"))
        .arg(abs(take)?)
        .arg(abs(trace)?)
        .arg(&dest)
        .arg(env::current_exe()?)
        .stdout(log.try_clone()?)
        .stderr(log)
        .spawn()?;
    let mut notified = false;
    let status = loop {
        if let Some(status) = child.try_wait()? {
            break status;
        }
        if cancel.load(Ordering::Acquire) && !notified {
            notified = fs::write(dest.join("cancel.request"), b"cancel").is_ok();
        }
        std::thread::sleep(std::time::Duration::from_millis(150));
    };
    check()?;
    if !status.success() {
        return Err(format!("detail checks failed. See {}", log_path.display()).into());
    }
    fs::write(dest.join("stage.txt"), "10 Reconstructing the full surface")?;
    let mesh = depthlab_stereo::volume::detail::reconstruct(
        &mut File::open(dest.join("depth.vol"))?,
        pitch,
    )?;
    check()?;
    fs::write(dest.join("stage.txt"), "11 Saving full detail")?;
    let part = dest.join("scene.partial");
    mesh.save(&part)?;
    fs::rename(part, dest.join("scene.ply"))?;
    let _ = fs::write(dest.join("stage.txt"), "12 Preparing the viewer");
    Ok(mesh)
}
