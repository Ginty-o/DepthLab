//! Reuse only complete, source-bound stages of an unfinished single-take job.
//! CRCs detect stale files and accidental damage. These are local caches.
use crate::{depth, fair, scan, viewport::Scene};
use depthlab_usb::Result;
use std::{
    fs::{self, File},
    io::{Read, Write},
    path::{Path, PathBuf},
};

pub fn available(recipe: &Path) -> bool {
    let dir = recipe.with_extension("detail");
    dir.join("standard.ready").is_file() && !dir.join("scene.ply").exists()
}
pub fn digest(path: &Path, mut check: impl FnMut() -> Result<()>) -> Result<String> {
    if !path.symlink_metadata()?.is_file() {
        return Err("Expected regular input".into());
    }
    let mut f = File::open(path)?;
    let size = f.metadata()?.len();
    let mut crc = crc32fast::Hasher::new();
    let mut buf = vec![0; 1024 * 1024];
    let mut count = 0u64;
    loop {
        check()?;
        let n = f.read(&mut buf)?;
        if n == 0 {
            break;
        }
        count += n as u64;
        crc.update(&buf[..n]);
    }
    if count != size {
        return Err("Input size changed during verification".into());
    }
    Ok(format!("{size}-{:08x}", crc.finalize()))
}
fn key(
    recipe: &Path,
    take: &Path,
    cal: u64,
    pitch: f32,
    mut check: impl FnMut() -> Result<()>,
) -> Result<String> {
    let mut k = format!("DLBUILD169 {pitch} {cal}");
    for p in [
        recipe.to_owned(),
        take.to_owned(),
        recipe.with_extension("poses.csv"),
        recipe.with_extension("ply"),
    ] {
        k.push(' ');
        k.push_str(&digest(&p, &mut check)?);
    }
    Ok(k)
}
fn seal(path: &Path, body: &str) -> Result<()> {
    let tmp = path.with_added_extension("writing");
    let mut f = File::create_new(&tmp)?;
    f.write_all(body.as_bytes())?;
    f.sync_all()?;
    drop(f);
    fs::rename(tmp, path)?;
    Ok(())
}
fn small(path: &Path) -> Option<String> {
    let m = path.symlink_metadata().ok()?;
    (m.is_file() && m.len() <= 8192)
        .then(|| fs::read_to_string(path).ok())
        .flatten()
}
pub fn save(
    root: &Path,
    dir: &Path,
    take: &Path,
    pitch: f32,
    check: impl Fn() -> Result<()>,
) -> Result<String> {
    let cal = depthlab_stereo::dense::calibration_key(&depth::model(root)?);
    let k = key(&dir.with_extension("dlproj"), take, cal, pitch, check)?;
    seal(&dir.join("standard.ready"), &k)?;
    Ok(k)
}
pub fn restore(
    root: &Path,
    recipe: &Path,
    out: &Path,
    take: &Path,
    mut check: impl FnMut() -> Result<()>,
) -> Result<Option<(Scene, f32)>> {
    let Some(saved) = small(&recipe.with_extension("detail").join("standard.ready")) else {
        return Ok(None);
    };
    let Some(pitch) = saved
        .split_whitespace()
        .nth(1)
        .and_then(|v| v.parse::<f32>().ok())
        .filter(|p| (0.5..=4.).contains(p))
    else {
        return Ok(None);
    };
    let model = depth::model(root)?;
    let cal = depthlab_stereo::dense::calibration_key(&model);
    if fs::read(recipe)? != fs::read(out.with_extension("dlproj"))?
        || key(recipe, take, cal, pitch, &mut check).ok().as_ref() != Some(&saved)
    {
        check()?;
        return Ok(None);
    }
    check()?;
    let Ok(mesh) = fair::read_viewer(&recipe.with_extension("ply")) else {
        return Ok(None);
    };
    if mesh.faces.is_empty() {
        return Ok(None);
    }
    let mut scene = scan::render(mesh);
    scene.scanner_view(model.view(depthlab_stereo::tracking::Pose::identity()));
    super::standard::stage(out, |staged| {
        for ext in [
            "poses.csv",
            "ply",
            "health.txt",
            "png",
            "largest.png",
            "largest.ply",
        ] {
            check()?;
            let from = recipe.with_extension(ext);
            if matches!(ext, "poses.csv" | "ply") || from.is_file() {
                fs::copy(from, staged.with_extension(ext))?;
            }
        }
        Ok(())
    })?;
    Ok(Some((scene, pitch)))
}
pub fn keep_volume(
    path: &Path,
    k: &str,
    note: Option<&str>,
    check: impl Fn() -> Result<()>,
) -> Result<()> {
    let sum = digest(path, check)?;
    let mut memo = format!("{k}\n{sum}\n{}\n", note.unwrap_or_default());
    if let Some(s) = small(&path.with_file_name("partial.txt")) {
        memo.push_str(&s)
    }
    seal(&path.with_added_extension("ready"), &memo)
}
pub struct Saved {
    pub path: PathBuf,
    pub note: Option<String>,
    pub partial: String,
}
pub fn volume(recipe: &Path, k: &str, check: impl Fn() -> Result<()>) -> Option<Saved> {
    if !available(recipe) {
        return None;
    }
    for name in ["stereo.vol", "checked.vol", "depth.vol"] {
        let path = recipe.with_extension("detail").join(name);
        let Some(text) = small(&path.with_added_extension("ready")) else {
            continue;
        };
        let mut lines = text.splitn(4, '\n');
        if lines.next() != Some(k) || !path.is_file() {
            continue;
        }
        let sum = lines.next()?;
        if sum != digest(&path, &check).ok()? {
            continue;
        }
        let note = lines.next()?;
        return Some(Saved {
            path,
            note: (!note.is_empty()).then(|| note.to_owned()),
            partial: lines.next()?.to_owned(),
        });
    }
    None
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn invalidate_damage_changed_pose_calibration_recording_and_completed_job() -> Result<()> {
        let dir = std::env::temp_dir().join(format!(
            "resume-test-{}-{}.detail",
            std::process::id(),
            crate::layers::stamp()
        ));
        fs::create_dir(&dir)?;
        let p = dir.join("test.dlproj");
        let d = p.with_extension("detail");
        fs::create_dir(&d)?;
        let take = p.with_extension("dlfr");
        for ext in ["dlproj", "dlfr", "ply", "poses.csv"] {
            fs::write(p.with_extension(ext), b"original")?;
        }
        let make = |c| key(&p, &take, c, 1., || Ok(()));
        let saved = make(13)?;
        assert_ne!(make(14)?, saved);
        for ext in ["dlproj", "dlfr", "ply", "poses.csv"] {
            let f = p.with_extension(ext);
            fs::write(&f, b"modified")?;
            assert_ne!(make(13)?, saved);
            fs::write(f, b"original")?;
        }
        let v = d.join("stereo.vol");
        fs::write(&v, b"complete")?;
        seal(&d.join("standard.ready"), &saved)?;
        let get = || volume(&p, &saved, || Ok(()));
        assert!(get().is_none());
        keep_volume(&v, &saved, Some("measured"), || Ok(()))?;
        assert_eq!(get().unwrap().note.as_deref(), Some("measured"));
        assert!(volume(&p, &saved, || Err("cancelled".into())).is_none());
        fs::write(&v, b"corrupt!")?;
        assert!(get().is_none());
        fs::write(&v, b"complete")?;
        fs::write(d.join("scene.ply"), b"done")?;
        assert!(get().is_none());
        fs::remove_dir_all(dir)?;
        Ok(())
    }
}

#[test]
#[ignore = "needs private replay in a disposable project with calibration and GPU"]
fn resume_standard_replay() -> Result<()> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .canonicalize()?;
    let recipe = PathBuf::from(std::env::var_os("DEPTHLAB_CHECKPOINT").ok_or("missing recipe")?);
    let p = crate::project::Project::load(&recipe)?;
    assert!(p.stereo_detail());
    let out = recipe.with_extension("ply");
    let (_, scene, pitch) = scan::build_project(&root, &p, &out, |_, _, _| Ok(()))?;
    let expected = scene.faces.len();
    drop(scene);
    let d = recipe.with_extension("detail");
    fs::create_dir(&d)?;
    save(&root, &d, &p.takes[0], pitch, || Ok(()))?;
    let next = recipe.with_file_name("resumed.dlproj");
    p.save(&next)?;
    let (msg, scene, spacing) =
        scan::build_project(&root, &p, &next.with_extension("ply"), |_, _, _| Ok(()))?;
    eprintln!("{msg}, {expected} triangles");
    assert!(msg.starts_with("Resumed") && expected > 0);
    assert_eq!(scene.faces.len(), expected);
    assert_eq!(pitch, spacing);
    for ext in ["ply", "poses.csv"] {
        assert_eq!(
            digest(&out.with_extension(ext), || Ok(()))?,
            digest(&next.with_extension(ext), || Ok(()))?
        );
    }
    Ok(())
}
