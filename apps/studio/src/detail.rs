//! Optional offline job. Keep the normal mesh even if the detail checks fail.
mod attempts;
mod inputs;
mod native;
use crate::quality::Quality;
use depthlab_stereo::tracking::Mesh;
use depthlab_usb::{Result, session::Prefix};
#[cfg(test)]
use std::env;
use std::sync::atomic::{AtomicBool, Ordering};
use std::{
    fs::{self, File},
    path::Path,
};
pub fn finish(
    root: &Path,
    take: &Path,
    trace: &Path,
    out: &Path,
    pitch: f32,
    scale: f32,
) -> Result<Mesh> {
    if !(pitch..=(pitch * 2.5).min(1.)).contains(&scale) {
        return Err("Depth scale must be between pitch and min(2.5 pitches, 1 mm)".into());
    }
    process(
        root,
        take,
        trace,
        out,
        Mode::Fixed(pitch, scale),
        &AtomicBool::new(false),
        Default::default(),
    )
}
pub struct Job<'a> {
    pub limit: Option<Prefix>,
    pub source: Option<&'a Path>,
    pub quality: Quality,
    pub standard_pitch: f32,
}
pub fn controlled(
    root: &Path,
    take: &Path,
    trace: &Path,
    out: &Path,
    job: Job<'_>,
    cancel: &AtomicBool,
    warm: super::precompute::Cache,
) -> Result<Mesh> {
    process(root, take, trace, out, Mode::Auto(job), cancel, warm)
}
enum Mode<'a> {
    Auto(Job<'a>),
    Fixed(f32, f32),
}
fn process(
    root: &Path,
    take: &Path,
    trace: &Path,
    out: &Path,
    mode: Mode<'_>,
    cancel: &AtomicBool,
    warm: super::precompute::Cache,
) -> Result<Mesh> {
    let quality = match &mode {
        Mode::Auto(job) if job.limit.is_none() => job.quality,
        _ => Quality::Standard,
    };
    let (pitch, fixed_scale, limit) = match &mode {
        Mode::Fixed(p, s) => (*p, Some(*s), None),
        // A conservative first spacing for recovered stereo detail. The finer
        // grid amplified residual disagreement on the interrupted replay.
        Mode::Auto(Job {
            limit: Some(limit), ..
        }) => (0.48, None, Some(*limit)),
        Mode::Auto(_) => (0.38, None, None),
    };
    let adapt = fixed_scale.is_none();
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
    let mut key = None;
    if let Mode::Auto(job) = mode {
        let _ = fs::write(
            dest.join("stage.txt"),
            "2 Verifying the standard mesh and recording",
        );
        if dest.with_extension("dlproj").is_file() {
            key = crate::checkpoint::save(&root, &dest, take, job.standard_pitch, check).ok();
        }
        check()?;
        if let (Some(k), Some(recipe)) = (&key, job.source)
            && let Some(saved) = crate::checkpoint::volume(recipe, k, check)
        {
            check()?;
            let _ = fs::write(
                dest.join("stage.txt"),
                "9 Resuming verified depth measurements",
            );
            if let Ok((mesh, support, spacing)) =
                extract(&dest, &saved.path, pitch, fixed_scale, quality, check)
            {
                fs::write(
                    dest.join("build.log"),
                    "Resumed verified depth measurements\n",
                )?;
                if !saved.partial.is_empty() {
                    fs::write(dest.join("partial.txt"), saved.partial)?;
                }
                return publish(&dest, mesh, support, spacing, saved.note, check);
            }
        }
        check()?;
    }
    // Never mix unfinalized precomputation or whole-file readers with a pinned prefix.
    let warm = if limit.is_none() {
        warm
    } else {
        Default::default()
    };
    let log_path = dest.join("build.log");
    let log = File::create_new(&log_path)?;
    if adapt && key.is_none() && dest.with_extension("dlproj").is_file() {
        use std::io::Write;
        let _ = writeln!(
            &log,
            "Standard checkpoint unavailable. Continuing full reconstruction."
        );
    }
    let primary = if limit.is_some() {
        use std::io::Write;
        writeln!(
            &log,
            "Recovered take. Rechecking complete stereo pairs inside the saved boundary."
        )?;
        Ok(false)
    } else {
        std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            native::run(&root, take, trace, &dest, cancel, &log, warm).map(|()| true)
        }))
        .unwrap_or_else(|p| {
            Err(format!(
                "Native alignment stopped. {}",
                crate::rebuild::panic_reason(&*p)
            )
            .into())
        })
    };
    drop(log);
    use attempts::Source;
    use std::io::Write;
    let mut log = fs::OpenOptions::new().append(true).open(&log_path)?;
    let cached = limit.is_none() && dest.join("matched.ready").is_file();
    let result = attempts::finish(
        primary,
        adapt,
        cached,
        check,
        |src| {
            let note = match src {
                Source::Color => None,
                Source::Cached | Source::Native => Some(super::stereo_finish::build(
                    &root,
                    take,
                    trace,
                    &dest,
                    limit,
                    src == Source::Cached,
                    check,
                )?),
            };
            let volume = dest.join(src.volume());
            if let Some(k) = &key
                && let Err(e) = crate::checkpoint::keep_volume(&volume, k, note.as_deref(), check)
                && let Ok(mut file) = fs::OpenOptions::new().append(true).open(&log_path)
            {
                let _ = writeln!(&mut file, "Depth checkpoint unavailable. {e}");
            }
            let (mesh, support, spacing) =
                extract(&dest, &volume, pitch, fixed_scale, quality, check)?;
            Ok((mesh, support, spacing, note))
        },
        |s| {
            let _ = writeln!(log, "{s}");
        },
    );
    // These are generated intermediates in a directory created for this attempt.
    // No cache file, volume or mesh from an earlier run is touched.
    for name in ["matched.bin", "matched.ready", "stereo.bin", "stereo.rays"] {
        let _ = fs::remove_file(dest.join(name));
    }
    let (mesh, support, spacing, note) =
        result.map_err(|e| format!("{e}. See {}", log_path.display()))?;
    if let Some(n) = &note {
        let _ = writeln!(log, "{n}");
    }
    let mesh = publish(&dest, mesh, support, spacing, note, check)?;
    if adapt {
        cleanup_inputs(&dest);
    }
    for name in ["stereo.vol", "checked.vol", "depth.vol"] {
        let path = dest.join(name);
        let _ = fs::remove_file(path.with_added_extension("ready"));
        let _ = fs::remove_file(path);
    }
    Ok(mesh)
}
// Only called for the new private build directory, after publishing a
// verified mesh. Keep the original take, trajectory and diagnostic tables.
fn cleanup_inputs(dest: &Path) {
    let _ = fs::remove_file(dest.join("capture.rays"));
    let dir = dest.join("color");
    if !dir.symlink_metadata().is_ok_and(|m| m.is_dir()) {
        return;
    }
    if let Ok(files) = fs::read_dir(dir) {
        for file in files.flatten() {
            let path = file.path();
            if matches!(
                path.extension().and_then(|s| s.to_str()),
                Some("xyz" | "nv12")
            ) && path
                .file_stem()
                .and_then(|s| s.to_str())
                .is_some_and(|s| s.parse::<u32>().is_ok())
                && file.file_type().is_ok_and(|t| t.is_file())
            {
                let _ = fs::remove_file(path);
            }
        }
    }
}
#[test]
fn cleanup_only_discards_generated_intermediates() -> Result<()> {
    let dir = std::env::temp_dir().join(format!(
        "depthlab-clean-{}-{}",
        std::process::id(),
        crate::layers::stamp()
    ));
    fs::create_dir(&dir)?;
    fs::create_dir(dir.join("color"))?;
    let discard = ["capture.rays", "color/7.nv12", "color/7.xyz"];
    let keep = [
        "scene.ply",
        "color/frames.csv",
        "color/motion.csv",
        "color/custom.xyz",
        "color/7.png",
    ];
    for name in discard.into_iter().chain(keep) {
        fs::write(dir.join(name), b"example")?;
    }
    cleanup_inputs(&dir);
    for name in discard {
        assert!(!dir.join(name).exists());
    }
    for name in keep {
        fs::remove_file(dir.join(name))?;
    }
    fs::remove_dir(dir.join("color"))?;
    fs::remove_dir(dir)?;
    Ok(())
}
fn publish(
    dest: &Path,
    mesh: Mesh,
    support: Vec<u8>,
    spacing: f32,
    note: Option<String>,
    check: impl Fn() -> Result<()>,
) -> Result<Mesh> {
    if let Some(note) = note {
        fs::write(dest.join("stereo.txt"), note)?;
    }
    fs::write(dest.join("pitch.txt"), format!("{spacing:.3}"))?;
    check()?;
    fs::write(dest.join("stage.txt"), "11 Saving the detail mesh")?;
    let part = dest.join("scene.partial");
    mesh.save(&part)?;
    File::options().write(true).open(&part)?.sync_all()?;
    if let Err(e) = crate::support::save(&part, &support) {
        use std::io::Write;
        if let Ok(mut log) = fs::OpenOptions::new()
            .append(true)
            .open(dest.join("build.log"))
        {
            let _ = writeln!(log, "Confidence map unavailable. {e}");
        }
    }
    check()?;
    fs::rename(part, dest.join("scene.ply"))?;
    let _ = fs::write(dest.join("stage.txt"), "12 Preparing the viewer");
    Ok(mesh)
}

fn extract(
    dest: &Path,
    volume: &Path,
    pitch: f32,
    fixed_scale: Option<f32>,
    quality: Quality,
    check: impl Fn() -> Result<()> + Copy,
) -> Result<(Mesh, Vec<u8>, f32)> {
    let adapt = fixed_scale.is_none();
    if quality.refined() {
        use depthlab_stereo::volume::detail::{Refinement, reconstruct_refined};
        check()?;
        fs::write(
            dest.join("stage.txt"),
            "10 Checking nearby views and fusing at 0.20 mm",
        )?;
        let mut file = File::open(volume)?;
        let plan = Refinement {
            available: super::fair::detail_memory(),
            gpu: true,
            adaptive: quality == Quality::Adaptive,
        };
        let fine = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            reconstruct_refined(&mut file, 0.20, plan, check)
        }))
        .unwrap_or_else(|p| Err(crate::rebuild::panic_reason(&*p).into()));
        check()?;
        let reason = match fine {
            Ok((mesh, support))
                if super::fair::fits_generated(mesh.vertices.len(), mesh.faces.len()) =>
            {
                fs::write(dest.join("depth-scale.txt"), "0.480")?;
                fs::write(dest.join("quality.txt"), format!("{quality:?}"))?;
                return Ok((mesh, support, 0.20));
            }
            Ok(_) => "insufficient viewer memory".to_string(),
            Err(e) => e.to_string(),
        };
        fs::write(
            dest.join("quality.txt"),
            format!("{quality:?} fallback / {reason}"),
        )?;
    }
    let mut spacing = pitch;
    let mesh = loop {
        check()?;
        fs::write(
            dest.join("stage.txt"),
            format!("10 Reconstructing the surface at {spacing:.2} mm"),
        )?;
        let mut file = File::open(volume)?;
        let result = if let Some(scale) = fixed_scale {
            fs::write(dest.join("depth-scale.txt"), format!("{scale:.3}"))?;
            depthlab_stereo::volume::detail::reconstruct_tiled(
                &mut file,
                spacing,
                scale,
                super::fair::detail_memory(),
                check,
            )
        } else {
            depthlab_stereo::volume::detail::reconstruct_supported(&mut file, spacing, check)
        };
        let reason = match result {
            Ok((m, s)) if !adapt || super::fair::fits(m.vertices.len(), m.faces.len()) => {
                break (m, s);
            }
            Ok(_) => "detail exceeds the viewer limit".to_string(),
            Err(e) => e.to_string(),
        };
        let Some(next) = next_pitch(spacing, &reason).filter(|_| adapt) else {
            return Err(reason.into());
        };
        use std::io::Write;
        if let Ok(mut log) = fs::OpenOptions::new()
            .append(true)
            .open(dest.join("build.log"))
        {
            let _ = writeln!(log, "Surface retry {spacing:.2} to {next:.2} mm / {reason}");
        }
        spacing = next;
    };
    Ok((mesh.0, mesh.1, spacing))
}

fn next_pitch(pitch: f32, reason: &str) -> Option<f32> {
    if !matches!(
        reason,
        "detail exceeds the viewer limit"
            | "detail edge memory budget exceeded, increase pitch"
            | "detail tile budget exceeded, increase pitch"
            | "detail extraction exceeds six million edges, increase pitch"
            | "excessive sparse volume footprint"
    ) {
        return None;
    }
    [0.48, 0.60, 0.75, 0.90].into_iter().find(|&p| p > pitch)
}

#[derive(Default, Clone)]
pub struct Info {
    pub fallback: bool,
    pub partial: Option<String>,
    pub stereo: Option<String>,
    pub pitch: Option<f32>,
}
impl Info {
    pub fn load(dir: &Path) -> Self {
        Self {
            fallback: fs::read_to_string(dir.join("quality.txt"))
                .is_ok_and(|q| q.contains("fallback /")),
            stereo: fs::read_to_string(dir.join("stereo.txt")).ok(),
            partial: fs::read_to_string(dir.join("partial.txt"))
                .ok()
                .filter(|s| !s.is_empty()),
            pitch: fs::read_to_string(dir.join("pitch.txt"))
                .ok()
                .and_then(|s| s.trim().parse::<f32>().ok())
                .filter(|x| (0.18..=1.).contains(x)),
        }
    }
    pub fn summary(&self) -> Option<(&str, &str)> {
        self.stereo.as_deref().map(|note| {
            let short = note
                .split_once(", ")
                .filter(|(s, _)| s.ends_with("depth views"))
                .map_or(note, |(s, _)| s);
            (short, note)
        })
    }
    pub fn label(&self) -> &'static str {
        if self.stereo.is_some() {
            "Stereo detail"
        } else if self.partial.is_some() {
            "Partial detail"
        } else {
            "Full detail"
        }
    }
    pub fn caption(&self) -> String {
        self.pitch.map_or_else(
            || self.label().to_string(),
            |p| {
                format!(
                    "{}  /  {p:.2} mm voxels{}",
                    self.label(),
                    if self.fallback { " (fallback)" } else { "" }
                )
            },
        )
    }
}
#[test]
fn only_resource_limits_can_trigger_an_adaptive_rebuild() {
    let why = "detail extraction exceeds six million edges, increase pitch";
    assert_eq!(next_pitch(0.38, why), Some(0.48));
    assert_eq!(next_pitch(0.48, why), Some(0.60));
    assert_eq!(next_pitch(0.60, why), Some(0.75));
    assert_eq!(next_pitch(0.75, why), Some(0.90));
    assert_eq!(next_pitch(0.90, why), None);
    assert_eq!(next_pitch(0.38, "no supported surface"), None);
    assert_eq!(next_pitch(0.38, "Detail cancelled"), None);
}

#[test]
#[ignore = "needs a private recovered single-take recipe, its trace, GPU and a fresh output directory"]
fn recovered_stereo_finish() -> Result<()> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .canonicalize()?;
    let recipe =
        std::path::PathBuf::from(env::var_os("DEPTHLAB_RECOVERED_RECIPE").ok_or("missing recipe")?);
    let dest = std::path::PathBuf::from(
        env::var_os("DEPTHLAB_RECOVERED_DETAIL").ok_or("missing destination")?,
    );
    let p = super::project::Project::load(&recipe)?;
    assert!(p.stereo_detail() && p.prefixes.len() == 1);
    let take = &p.takes[0];
    let trace = recipe.with_extension("poses.csv");
    let m = controlled(
        &root,
        take,
        &trace,
        &dest,
        Job {
            limit: Some(p.prefixes[take]),
            source: None,
            quality: Default::default(),
            standard_pitch: p.voxel,
        },
        &AtomicBool::new(false),
        Default::default(),
    )?;
    let path = dest.join("scene.ply");
    let expected = (m.vertices.len(), m.faces.len());
    assert!(expected.1 > 0);
    drop(m);
    let check = super::fair::read_viewer(&path)?;
    assert_eq!((check.vertices.len(), check.faces.len()), expected);
    let info = Info::load(&dest);
    assert!(info.stereo.is_some());
    eprintln!("{} {:?} {:?}", info.caption(), expected, info.stereo);
    Ok(())
}

#[test]
#[ignore = "needs two disposable copies of a private replay recipe, its verified mesh, GPU and poses"]
fn resume_volume_replay() -> Result<()> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .canonicalize()?;
    let recipe =
        std::path::PathBuf::from(env::var_os("DEPTHLAB_CHECKPOINT").ok_or("missing recipe")?);
    let dest =
        std::path::PathBuf::from(env::var_os("DEPTHLAB_RECOVERED_DETAIL").ok_or("missing dest")?);
    let p = crate::project::Project::load(&recipe)?;
    let take = &p.takes[0];
    let trace = recipe.with_extension("poses.csv");
    let d = recipe.with_extension("detail");
    let limit = p.prefixes.get(take).copied();
    let check = || Ok(());
    let k = fs::read_to_string(d.join("standard.ready"))?;
    let note = crate::stereo_finish::build(&root, take, &trace, &d, limit, false, check)?;
    eprintln!("{note}");
    crate::checkpoint::keep_volume(&d.join("stereo.vol"), &k, Some(&note), check)?;
    let out = dest.with_extension("dlproj");
    p.save(&out)?;
    let (msg, scene, spacing) =
        crate::scan::build_project(&root, &p, &dest.with_extension("ply"), |_, _, _| Ok(()))?;
    assert!(msg.starts_with("Resumed"));
    drop(scene);
    let m = controlled(
        &root,
        take,
        &out.with_extension("poses.csv"),
        &dest,
        Job {
            limit,
            source: Some(&recipe),
            quality: Default::default(),
            standard_pitch: spacing,
        },
        &AtomicBool::new(false),
        Default::default(),
    )?;
    let path = dest.join("scene.ply");
    assert!(fs::read_to_string(dest.join("build.log"))?.contains("Resumed verified depth"));
    let mut scene = crate::scan::render(crate::fair::read_viewer(&path)?);
    crate::support::apply(&path, &mut scene);
    assert!(scene.evidence);
    assert_eq!(scene.faces.len(), m.faces.len());
    assert!(m.faces.len() > 1000);
    eprintln!("{} resumed triangles", m.faces.len());
    Ok(())
}

#[test]
#[ignore = "offline volume, fresh destination and explicit pitch"]
fn inspect_reconstruction() -> Result<()> {
    let path = std::path::PathBuf::from(env::var_os("DEPTHLAB_VOLUME").ok_or("missing volume")?);
    let dest =
        std::path::PathBuf::from(env::var_os("DEPTHLAB_RECOVERED_DETAIL").ok_or("missing dest")?);
    fs::create_dir(&dest)?;
    let pitch = env::var("DEPTHLAB_PITCH")?.parse()?;
    let (mesh, s, p) = extract(&dest, &path, pitch, Some(pitch), Quality::Standard, || {
        Ok(())
    })?;
    eprintln!("{} faces", mesh.faces.len());
    publish(&dest, mesh, s, p, None, || Ok(()))?;
    Ok(())
}
