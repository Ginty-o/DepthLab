//! Studio interrupted scans. Save capture intent before opening USB. Recovery
//! only reads a closed recording and never issues a scanner command.
use super::project::Project;
use depthlab_usb::{
    Result,
    session::{self, Prefix},
};
use std::{
    fs::{self, File},
    io::Read,
    path::Path,
};

fn studio_name(p: &Path) -> bool {
    p.file_stem()
        .and_then(|x| x.to_str())
        .and_then(|s| s.strip_prefix("preview-"))
        .is_some_and(|s| !s.is_empty() && s.bytes().all(|b| b.is_ascii_digit()))
}
pub fn partial_name(p: &Path) -> bool {
    studio_name(p) && p.extension().is_some_and(|e| e == "partial")
}
fn closed(path: &Path) -> Result<File> {
    if !path.symlink_metadata()?.is_file() {
        return Err("Expected a local recording file".into());
    }
    let mut options = File::options();
    options.read(true);
    #[cfg(windows)]
    {
        use std::os::windows::fs::OpenOptionsExt;
        options.share_mode(1); // FILE_SHARE_READ. A writer or deleter keeps the file busy.
    }
    Ok(options.open(path)?)
}
/// Only an explicitly bounded recovery may lack a finalized session report.
/// parallel_take must have validated the pinned block count and fingerprint.
pub fn verify_take(audit: &session::Report, limit: Option<Prefix>) -> Result<()> {
    if limit.is_some() {
        if !audit.interrupted || audit.mapping_end() <= audit.mapping_start() {
            return Err("Invalid interrupted mapping interval".into());
        }
        Ok(())
    } else {
        audit.verify()
    }
}
pub fn open_take(path: &Path, limit: Option<Prefix>) -> Result<File> {
    if let Some(s) = limit {
        s.check()?;
        let file = closed(path)?;
        if !partial_name(path) || file.metadata()?.len().saturating_sub(8) < s.bytes {
            return Err("Incomplete recovery source. Restore the original file.".into());
        }
        Ok(file)
    } else if path.extension().is_some_and(|e| e == "dlfr") {
        Ok(File::open(path)?)
    } else {
        Err("Interrupted take needs checked recovery bounds".into())
    }
}
pub fn intent(project: &Project, path: &Path) -> Result<()> {
    let mut desired = project.clone();
    desired.add(path)?;
    desired.save(&path.with_extension("pending"))
}
pub fn candidate(path: &Path) -> bool {
    if !studio_name(path) || path.with_extension("dlproj").exists() {
        return false;
    }
    if partial_name(path) {
        if path.with_extension("dlfr").exists() {
            return false;
        }
    } else if path.extension().is_none_or(|e| e != "dlfr")
        || !path.with_extension("pending").is_file()
    {
        return false;
    }
    let mut buf = [0; 10];
    closed(path).is_ok_and(|mut f| {
        // 35 pre-roll pairs and at least one complete native mapping pair.
        f.metadata()
            .is_ok_and(|m| m.len() >= 8 + 36 * (1_941_504 + 1_941_505))
            && f.read_exact(&mut buf).is_ok()
            && &buf[..8] == b"DLFR0002"
            && buf[8] == session::Link::RapidFill as u8
    })
}
pub fn restore(path: &Path) -> Result<(Project, String)> {
    if !candidate(path) {
        return Err("Recording busy, already saved or unavailable. Refresh the project.".into());
    }
    let intent = path.with_extension("pending");
    let mut project = if intent.try_exists()? {
        if !intent.symlink_metadata()?.is_file() {
            return Err("Invalid pending scan".into());
        }
        let mut p = Project::load(&intent)?;
        if p.takes.pop().as_ref() != Some(&path.with_extension("dlfr")) {
            return Err("Pending scan does not match recording".into());
        }
        p
    } else {
        // E163 and E165 predate capture intent. Never infer marker identities.
        Project {
            recovery: depthlab_stereo::tracking::Recovery::Map,
            ..Default::default()
        }
    };
    if project
        .takes
        .iter()
        .any(|p| !p.symlink_metadata().is_ok_and(|m| m.is_file()))
    {
        return Err("Restore previous passes before recovering this continuation.".into());
    }
    let mut file = closed(path)?;
    let why = if partial_name(path) {
        let (s, reason) = session::inspect(&mut file)?;
        project.prefixes.insert(path.to_owned(), s);
        project.takes.push(path.to_owned());
        format!(
            "{} complete pairs, {} missing. {reason}. Original retained.",
            s.pairs, s.missing
        )
    } else {
        session::parallel(file, |_, _| Ok(()), |_| Ok(()))?.verify()?;
        project.add(path)?;
        "Complete recording verified after interruption.".to_owned()
    };
    Ok((project, why))
}

// Only the small intent owned by this capture can be removed. Never discard
// the input on a failed verification or when a process exits during a rebuild.
pub fn published(raw: &Path) {
    let pending = raw.with_extension("pending");
    if pending.symlink_metadata().is_ok_and(|m| m.is_file())
        && Project::load(&pending)
            .is_ok_and(|p| p.takes.last() == Some(&raw.with_extension("dlfr")))
    {
        let _ = fs::remove_file(pending);
    }
}

#[test]
#[ignore = "requires private RapidFill input, GPU and 1.5 GB of scratch space"]
fn continue_across_two_interruptions() -> Result<()> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let input = std::env::var_os("DEPTHLAB_GAP_PREFIX").ok_or("private fixture required")?;
    let temp = std::env::temp_dir().join(format!(
        "depthlab-continue-{}-{}",
        std::process::id(),
        crate::layers::stamp()
    ));
    fs::create_dir(&temp)?;
    File::create_new(temp.join(".dlspace"))?;
    let mut project = Project {
        recovery: depthlab_stereo::tracking::Recovery::Map,
        ..Default::default()
    };
    for (i, bytes) in [575_000_000, 730_000_000].into_iter().enumerate() {
        let path = temp.join(format!("preview-{i}.partial"));
        intent(&project, &path.with_extension("dlfr"))?;
        let mut src = File::open(&input)?.take(bytes);
        assert_eq!(
            std::io::copy(&mut src, &mut File::create_new(&path)?)?,
            bytes
        );
        let (ready, info) = restore(&path)?;
        println!("{info}");
        let recipe = path.with_extension("dlproj");
        ready.save(&recipe)?;
        published(&path);
        project = Project::continuation(&temp, &recipe)?;
    }
    let out = temp.join("joined.ply");
    let (msg, scene) = crate::scan::reconstruct(&root, &project, &out, false)?;
    println!("{msg}");
    assert!(!scene.faces.is_empty());
    let poses = fs::read_to_string(out.with_extension("poses.csv"))?;
    for take in ["1", "2"] {
        let used = poses
            .lines()
            .filter(|r| r.split(',').nth(15) == Some(take) && r.split(',').nth(3) == Some("ok"))
            .count();
        println!("Take {take} has {used} tracked poses");
        assert!(used >= 50);
    }
    let mut first = std::collections::HashMap::new();
    let mut delta = vec![];
    for line in poses.lines().skip(1) {
        let c: Vec<_> = line.split(',').collect();
        if c[3] != "ok" {
            continue;
        }
        let pose = nalgebra::Vector3::new(c[6].parse::<f32>()?, c[7].parse()?, c[8].parse()?);
        if c[15] == "1" {
            first.insert(c[1], pose);
        } else if let Some(origin) = first.get(c[1]) {
            delta.push((origin - pose).norm());
        }
    }
    delta.sort_by(f32::total_cmp);
    assert!(delta.len() >= 45);
    println!(
        "{} matched ticks, median translation difference {:.3} mm",
        delta.len(),
        delta[delta.len() / 2]
    );
    assert!(delta[delta.len() / 2] < 5.);
    for ext in [
        "ply",
        "largest.ply",
        "largest.png",
        "health.txt",
        "png",
        "poses.csv",
    ] {
        fs::remove_file(out.with_extension(ext))?;
    }
    for raw in project.takes {
        fs::remove_file(raw.with_extension("dlproj"))?;
        fs::remove_file(raw)?;
    }
    fs::remove_file(temp.join(".dlspace"))?;
    fs::remove_dir(temp)?;
    Ok(())
}
