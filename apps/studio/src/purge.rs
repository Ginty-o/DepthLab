//! Review exact scan-owned files before permanent deletion. A recording can be
//! referenced by a differently named rebuild, continuation or legacy hidden scan.
use crate::project::Project;
use depthlab_usb::Result;
use std::{
    collections::BTreeSet,
    fs::{self, File, Metadata},
    io::{ErrorKind, Read},
    path::{Path, PathBuf},
    time::SystemTime,
};

const OUTPUTS: &[&str] = &[
    "ply",
    "ply.partial",
    "history.txt",
    "health.txt",
    "rgb",
    "rgb.partial",
    "poses.csv",
    "poses.tracking.csv",
    "poses.landmarks.csv",
    "geometry.csv",
    "consistent.ply",
    "consistent.png",
    "largest.ply",
    "largest.png",
    "room",
    "smooth.ply",
    "smooth.png",
    "object.ply",
    "object.png",
    "recovered.csv",
    "recovered.audit.csv",
];
const CAPTURE: &[&str] = &[
    "csv",
    "arrival.csv",
    "stages.csv",
    "workers.txt",
    "timing.txt",
    "exposure.csv",
    "failure.txt",
];
const DETAIL: &[&str] = &[
    "build.log",
    "capture.rays",
    "capture.tmp",
    "color.npz",
    "corrected.csv",
    "corrected.npz",
    "depth.vol",
    "gates.npz",
    "matched.bin",
    "matched.ready",
    "standard.ready",
    "standard.ready.writing",
    "checked.vol",
    "checked.vol.ready",
    "checked.vol.ready.writing",
    "stereo.vol.ready",
    "stereo.vol.ready.writing",
    "depth.vol.ready",
    "depth.vol.ready.writing",
    "scene.rgb",
    "scene.rgb.partial",
    "scene.support",
    "stereo.vol",
    "stereo.rays",
    "stereo.bin",
    "stereo.txt",
    "partial.txt",
    "pitch.txt",
    "scene.partial",
    "scene.ply",
    "stage.txt",
    "window.csv",
    "cancel.request",
    "error.txt",
    "release-validation.log",
];

#[derive(Debug, PartialEq, Eq, PartialOrd, Ord, Clone, Copy)]
enum Kind {
    Output,
    Recording,
    Retirement,
    Source,
    LegacyFlag,
}
#[derive(Debug, PartialEq, Eq, PartialOrd, Ord)]
struct Entry {
    kind: Kind,
    path: PathBuf,
    bytes: u64,
    modified: SystemTime,
}

#[derive(Debug, PartialEq, Eq)]
pub struct Plan {
    dir: PathBuf,
    root: PathBuf,
    sources: Vec<PathBuf>,
    files: Vec<Entry>,
    dirs: Vec<PathBuf>,
    pub shared: usize,
    pub shared_bytes: u64,
}

fn metadata(path: &Path) -> Result<Option<Metadata>> {
    let m = match path.symlink_metadata() {
        Ok(m) => m,
        Err(e) if e.kind() == ErrorKind::NotFound => return Ok(None),
        Err(e) => return Err(e.into()),
    };
    #[cfg(windows)]
    let linked = {
        use std::os::windows::fs::MetadataExt;
        m.file_attributes() & 0x400 != 0 // Includes directory junctions.
    };
    #[cfg(not(windows))]
    let linked = m.is_symlink();
    if linked {
        return Err("Unexpected link in scan files. Review the project folder first.".into());
    }
    Ok(Some(m))
}

fn check_dir(path: &Path, root: &Path) -> Result<bool> {
    let Some(m) = metadata(path)? else {
        return Ok(false);
    };
    if !m.is_dir() || !path.canonicalize()?.starts_with(root) {
        return Err("Unexpected scan folder. Review the project folder first.".into());
    }
    Ok(true)
}

fn entry(path: &Path, root: &Path, kind: Kind) -> Result<Option<Entry>> {
    let Some(m) = metadata(path)? else {
        return Ok(None);
    };
    if !m.is_file() || !path.canonicalize()?.starts_with(root) || m.permissions().readonly() {
        return Err(format!(
            "Cannot safely remove {}. Check file permissions and location.",
            path.display()
        )
        .into());
    }
    Ok(Some(Entry {
        kind,
        path: path.to_owned(),
        bytes: m.len(),
        modified: m.modified()?,
    }))
}

fn frame(path: &Path, extensions: &[&str]) -> bool {
    path.file_stem()
        .and_then(|s| s.to_str())
        .is_some_and(|s| !s.is_empty() && s.bytes().all(|b| b.is_ascii_digit()))
        && path
            .extension()
            .and_then(|s| s.to_str())
            .is_some_and(|s| extensions.contains(&s))
}

impl Plan {
    pub fn review(dir: &Path, sources: &[PathBuf]) -> Result<Self> {
        let root = dir.canonicalize()?;
        if sources.is_empty()
            || !check_dir(dir, &root)?
            || !metadata(&dir.join(".dlspace"))?.is_some_and(|m| m.is_file())
        {
            return Err("Select a scan in this project first.".into());
        }
        let mut plan = Self {
            dir: dir.to_owned(),
            root,
            sources: sources.to_vec(),
            files: vec![],
            dirs: vec![],
            shared: 0,
            shared_bytes: 0,
        };
        plan.sources.sort_unstable();
        plan.sources.dedup();
        let mut recipes = BTreeSet::new();
        for path in sources {
            let note = super::check(dir, path)?;
            if metadata(&note)?.is_some() {
                if !super::deleted(path) {
                    return Err("Unrecognized deletion record. Check the project folder.".into());
                }
                plan.add(&note, Kind::LegacyFlag)?;
            } else if sources.len() > 1 {
                return Err("Only previously deleted scans can be removed together.".into());
            }
            plan.add(path, Kind::Source)?;
            for ext in ["title.txt", "png"] {
                plan.add(&path.with_extension(ext), Kind::Output)?;
            }
            if path.extension().is_some_and(|e| e == "ply") {
                plan.add(&path.with_extension("alignment.txt"), Kind::Output)?;
                plan.add(&path.with_extension("rgb"), Kind::Output)?;
                plan.add(&path.with_extension("rgb.partial"), Kind::Output)?;
                continue;
            }
            recipes.insert(path.canonicalize()?);
            for ext in OUTPUTS {
                let output = path.with_extension(ext);
                if ext.ends_with(".ply") && output.with_extension("dlproj").try_exists()? {
                    return Err(
                        "Another scan uses the same output name. Check the project folder.".into(),
                    );
                }
                plan.add(&output, Kind::Output)?;
            }
            if path
                .file_stem()
                .and_then(|s| s.to_str())
                .and_then(|s| s.strip_prefix("preview-"))
                .is_some_and(|id| !id.is_empty() && id.bytes().all(|b| b.is_ascii_digit()))
            {
                for ext in CAPTURE {
                    plan.add(&path.with_extension(ext), Kind::Output)?;
                }
            }
            plan.detail(&path.with_extension("detail"))?;
        }
        if !recipes.is_empty() {
            plan.recordings(recipes)?;
        }
        plan.files.sort_unstable();
        plan.files.dedup();
        plan.dirs.sort_unstable_by(|a, b| b.cmp(a));
        plan.dirs.dedup();
        Ok(plan)
    }

    fn add(&mut self, path: &Path, kind: Kind) -> Result<()> {
        if let Some(item) = entry(path, &self.root, kind)? {
            self.files.push(item);
        } else if kind != Kind::Output {
            return Err("A scan file disappeared. Review the scan again.".into());
        }
        Ok(())
    }

    fn detail(&mut self, dir: &Path) -> Result<()> {
        if !check_dir(dir, &self.root)? {
            return Ok(());
        }
        self.dirs.push(dir.to_owned());
        for name in DETAIL {
            self.add(&dir.join(name), Kind::Output)?;
        }
        // Exports may sit beside scene.ply. Never recursively delete the tree.
        for (name, meta, frames) in [
            (
                "color",
                &["frames.csv", "motion.csv"][..],
                &["nv12", "xyz"][..],
            ),
            ("capture-ir", &["links.npz"][..], &["npy"][..]),
        ] {
            let sub = dir.join(name);
            if !check_dir(&sub, &self.root)? {
                continue;
            }
            for item in fs::read_dir(&sub)? {
                let path = item?.path();
                if path
                    .file_name()
                    .and_then(|s| s.to_str())
                    .is_some_and(|s| meta.contains(&s))
                    || frame(&path, frames)
                {
                    self.add(&path, Kind::Output)?;
                }
            }
            self.dirs.push(sub);
        }
        Ok(())
    }

    fn recordings(&mut self, mut selected: BTreeSet<PathBuf>) -> Result<()> {
        let mut owned = BTreeSet::new();
        let mut retained = BTreeSet::new();
        for file in fs::read_dir(&self.dir)? {
            let recipe = file?.path();
            if !recipe.extension().is_some_and(|e| {
                e.eq_ignore_ascii_case("dlproj") || e.eq_ignore_ascii_case("pending")
            }) {
                continue;
            }
            if !metadata(&recipe)?.is_some_and(|m| m.is_file()) {
                return Err("Could not verify all the project's recordings.".into());
            }
            let project = Project::load(&recipe)
                .map_err(|_| "Cannot verify shared recordings. Check for damaged scan recipes.")?;
            let group = if selected.remove(&recipe.canonicalize()?) {
                &mut owned
            } else {
                &mut retained
            };
            for take in project.takes {
                // The retirement note belongs to the take. All surviving
                // recipes need it to distinguish intentional retirement from loss.
                let file = if metadata(&take)?.is_some() {
                    take
                } else {
                    crate::retention::marker(&take)
                };
                let Some(m) = metadata(&file)? else { continue };
                let path = file.canonicalize()?;
                if !m.is_file() || path.parent() != Some(&self.root) {
                    return Err("Unexpected recording path in this project.".into());
                }
                group.insert(path);
            }
        }
        if !selected.is_empty() {
            return Err("Scan list changed. Review the scan again.".into());
        }
        for path in owned {
            if path
                .extension()
                .is_some_and(|s| s.eq_ignore_ascii_case("txt"))
            {
                if !retained.contains(&path) {
                    self.add(&path, Kind::Retirement)?;
                }
                continue;
            }
            if retained.contains(&path) {
                self.shared += 1;
                self.shared_bytes += path.metadata()?.len();
                continue;
            }
            let mut magic = [0; 8];
            File::open(&path)?.read_exact(&mut magic)?;
            if !matches!(&magic, b"DLFR0001" | b"DLFR0002") {
                return Err("Unexpected recording header. Check the project folder.".into());
            }
            self.add(&path, Kind::Recording)?;
        }
        Ok(())
    }

    pub fn sources(&self) -> &[PathBuf] {
        &self.sources
    }
    pub fn bytes(&self) -> u64 {
        self.files.iter().map(|f| f.bytes).sum()
    }
    pub fn file_count(&self) -> usize {
        self.files.len()
    }
    pub fn raw_bytes(&self) -> u64 {
        self.files
            .iter()
            .filter(|f| f.kind == Kind::Recording)
            .map(|f| f.bytes)
            .sum()
    }

    pub fn execute(self) -> Result<()> {
        if Self::review(&self.dir, &self.sources)? != self {
            return Err(
                "Scan files or recording dependencies changed. Review again before deleting."
                    .into(),
            );
        }
        // Detect an incompatible Windows sharing mode before removing even
        // the first thumbnail. Opening with DELETE access never unlinks a file.
        #[cfg(windows)]
        for item in &self.files {
            use std::os::windows::fs::OpenOptionsExt;
            const DELETE: u32 = 0x0001_0000;
            File::options()
                .access_mode(DELETE)
                .open(&item.path)
                .map_err(|e| {
                    format!(
                        "Cannot remove {} ({e}). Close open files and check permissions. Nothing was deleted.",
                        item.path.display()
                    )
                })?;
        }
        // Keep the recipes until their outputs and unshared recordings are gone.
        for (index, item) in self.files.iter().enumerate() {
            // A big detail cache can take a while to clear. Check all references
            // again immediately before removing the first raw recording.
            if item.kind == Kind::Recording
                && index > 0
                && self.files[index - 1].kind == Kind::Output
                && Self::review(&self.dir, &self.sources)?.files != self.files[index..]
            {
                return Err("Project changed while removing generated files. Recordings kept. Review again.".into());
            }
            if entry(&item.path, &self.root, item.kind)?.as_ref() != Some(item) {
                return Err(
                    "A file changed during deletion. Refresh and review the remaining files."
                        .into(),
                );
            }
            fs::remove_file(&item.path).map_err(|e| {
                format!(
                    "Deletion stopped at {} ({e}). Close any open files and review what remains.",
                    item.path.display()
                )
            })?;
        }
        for dir in &self.dirs {
            if check_dir(dir, &self.root)? {
                match fs::remove_dir(dir) {
                    Err(e) if e.kind() != ErrorKind::DirectoryNotEmpty => return Err(e.into()),
                    _ => {}
                }
            }
        }
        Ok(())
    }
}

#[cfg(test)]
#[path = "purge_tests.rs"]
mod tests;
