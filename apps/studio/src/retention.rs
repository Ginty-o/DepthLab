//! Explicit, single-recording retirement. Verify every local reference twice.
//! Never infer ownership from a path supplied by a project alone.
use super::{fair, project::Project};
use depthlab_usb::Result;
use std::{
    fs::{self, File},
    io::{Read, Write},
    path::{Path, PathBuf},
    time::SystemTime,
};

#[derive(Debug, Clone, PartialEq)]
struct Fingerprint(PathBuf, u64, SystemTime);
fn fingerprint(path: &Path, root: &Path) -> Result<Fingerprint> {
    let meta = path.symlink_metadata()?;
    if !meta.is_file() || !path.canonicalize()?.starts_with(root) {
        return Err("Expected a regular file inside this project.".into());
    }
    Ok(Fingerprint(path.to_owned(), meta.len(), meta.modified()?))
}
#[derive(Clone, Debug, PartialEq)]
pub struct Review {
    pub path: PathBuf,
    pub bytes: u64,
    pub outputs: Vec<PathBuf>,
    stamps: Vec<Fingerprint>,
    root: PathBuf,
}
pub fn marker(raw: &Path) -> PathBuf {
    raw.with_extension("retired.txt")
}
pub fn review(path: &Path) -> Result<Review> {
    let dir = path.parent().ok_or("No project folder")?;
    let root = dir.canonicalize()?;
    let id = path
        .file_stem()
        .and_then(|s| s.to_str())
        .and_then(|s| s.strip_prefix("preview-"))
        .ok_or("Only Studio captures are eligible.")?;
    if id.is_empty()
        || !id.bytes().all(|b| b.is_ascii_digit())
        || path.extension().is_none_or(|e| e != "dlfr")
        || marker(path).exists()
    {
        return Err("Expected an original Studio recording.".into());
    }
    let raw = fingerprint(path, &root)?;
    if raw.0.canonicalize()?.parent() != Some(root.as_path()) {
        return Err("Recording is outside the selected folder.".into());
    }
    let bytes = raw.1;
    let mut magic = [0; 8];
    File::open(path)?.read_exact(&mut magic)?;
    if &magic != b"DLFR0002" || bytes <= 8 {
        return Err("Recording header is missing or unsupported.".into());
    }
    let mut stamps = vec![raw];
    let mut outputs = vec![];
    let mut recipes = Vec::new();
    for entry in fs::read_dir(dir)? {
        let p = entry?.path();
        if p.extension()
            .is_some_and(|e| e.eq_ignore_ascii_case("dlproj") || e.eq_ignore_ascii_case("pending"))
        {
            recipes.push(p)
        }
    }
    recipes.sort();
    for recipe in recipes {
        let stamp = fingerprint(&recipe, &root)?;
        let project = Project::load(&recipe).map_err(
            |_| "Cannot check all project dependencies. Resolve unreadable recipes first.",
        )?;
        if !project.takes.iter().any(|p| {
            p.file_name()
                .is_some_and(|s| s.eq_ignore_ascii_case(path.file_name().unwrap()))
        }) {
            continue;
        }
        if project.takes.len() != 1 {
            return Err("Raw data is needed by a multi-take project. Keep this recording.".into());
        }
        let history = recipe.with_extension("history.txt");
        stamps.push(stamp);
        if history.try_exists()? {
            stamps.push(fingerprint(&history, &root)?);
            if !fs::read_to_string(&history)?.starts_with("Complete / ") {
                return Err("A dependent scan is unfinished, paused, cancelled or failed.".into());
            }
        } else {
            // Pre-E155 single-take captures have no history. Only accept the
            // original recipe with a clean shutdown and completed derivatives.
            let timing = recipe.with_extension("timing.txt");
            if recipe.with_extension("dlfr") != path
                || !fs::read_to_string(&timing).is_ok_and(|s| s.starts_with("USB idle"))
            {
                return Err("A dependent scan lacks a completion log or verified legacy outputs. Keep the raw file.".into());
            }
            for file in [
                timing,
                recipe.with_extension("poses.csv"),
                recipe.with_extension("png"),
            ] {
                let fp = fingerprint(&file, &root)?;
                if fp.1 == 0 {
                    return Err("Incomplete legacy recording. Keep the raw file.".into());
                }
                stamps.push(fp);
            }
        }
        let standard = recipe.with_extension("ply");
        let detail = recipe.with_extension("detail");
        let mut files = vec![standard];
        if detail.try_exists()? {
            if !detail.symlink_metadata()?.is_dir() {
                return Err("Invalid detail folder.".into());
            }
            let stage = detail.join("stage.txt");
            if detail.join("cancel.request").try_exists()?
                || !fs::read_to_string(&stage).is_ok_and(|s| s.starts_with("12 "))
            {
                return Err("Detail processing has not completed.".into());
            }
            stamps.push(fingerprint(&stage, &root)?);
            files.push(detail.join("scene.ply"));
        }
        for p in files {
            let before = fingerprint(&p, &root)?;
            let m = fair::read_viewer(&p)?;
            if !m.faces.iter().any(|&f| {
                let [a, b, c] = f.map(|k| m.vertices[k]);
                (b - a).cross(&(c - a)).norm_squared() > 1e-14
            }) || before != fingerprint(&p, &root)?
            {
                return Err("A saved surface changed or has no usable faces.".into());
            }
            stamps.push(before);
            outputs.push(p);
        }
    }
    if outputs.is_empty() {
        return Err("No completed project references this take.".into());
    }
    Ok(Review {
        path: path.to_owned(),
        bytes,
        outputs,
        stamps,
        root,
    })
}
impl Review {
    pub fn retire(&self) -> Result<()> {
        if &review(&self.path)? != self {
            return Err("The project changed. Review it again.".into());
        }
        let note = marker(&self.path);
        let mut file = File::create_new(&note)?;
        let result = (|| -> Result<()> {
            writeln!(
                file,
                "DepthLab retired recording, {} bytes. Surfaces retained:",
                self.bytes
            )?;
            for p in &self.outputs {
                writeln!(
                    file,
                    "{}",
                    p.strip_prefix(self.path.parent().unwrap())?.display()
                )?;
            }
            file.sync_all()?;
            for fp in &self.stamps {
                if &fingerprint(&fp.0, &self.root)? != fp {
                    return Err("Files changed. Review again.".into());
                }
            }
            fs::remove_file(&self.path)?;
            Ok(())
        })();
        drop(file);
        if result.is_err() {
            let _ = fs::remove_file(note);
        }
        result
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn refuses_missing_changed_shared_and_cancelled_outputs() {
        let d = std::env::temp_dir().join(format!("dl-retire-{}", super::super::layers::stamp()));
        fs::create_dir(&d).unwrap();
        let raw = d.join("preview-124.dlfr");
        fs::write(&raw, b"DLFR0002test-only").unwrap();
        let recipe = raw.with_extension("dlproj");
        let history = raw.with_extension("history.txt");
        let mesh = raw.with_extension("ply");
        let mut p = Project::default();
        p.add(&raw).unwrap();
        p.save(&recipe).unwrap();
        assert!(review(&raw).is_err());
        fs::write(&history, "Complete / USB").unwrap();
        fs::write(&mesh, "truncated").unwrap();
        assert!(review(&raw).is_err());
        let xyz = "ply\nformat ascii 1.0\ncomment DepthLab native left camera units\nelement vertex 3\nproperty float x\nproperty float y\nproperty float z\nelement face 1\nproperty list uchar int vertex_indices\nend_header\n0 0 0\n1 0 0\n0 1 0\n3 0 1 2\n";
        fs::write(&mesh, xyz).unwrap();
        let plan = review(&raw).unwrap();
        fs::write(&history, "Cancelled / USB").unwrap();
        assert!(plan.retire().is_err());
        fs::write(&history, "Complete / USB / 60").unwrap();
        assert!(plan.retire().is_err());
        let other = d.join("second.dlproj");
        p.add(&d.join("other.dlfr")).unwrap();
        p.save(&other).unwrap();
        assert!(review(&raw).is_err());
        assert!(raw.is_file());
        fs::remove_file(other).unwrap();
        review(&raw).unwrap().retire().unwrap();
        assert!(!raw.exists());
        assert_eq!(fs::read_to_string(&mesh).unwrap(), xyz);
        assert!(plan.retire().is_err());
        for f in [recipe, mesh, history, marker(&raw)] {
            fs::remove_file(f).unwrap();
        }
        fs::remove_dir(d).unwrap();
    }
}

#[test]
#[ignore = "read-only review of a private completed recording"]
fn check_completed_take() {
    let path = PathBuf::from(std::env::var_os("DL_REVIEW_RAW").unwrap());
    let plan = review(&path).unwrap();
    println!(
        "Verified {} surfaces, {} raw bytes",
        plan.outputs.len(),
        plan.bytes
    );
    assert!(path.is_file());
}
