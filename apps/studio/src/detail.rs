//! Optional offline job. Keep the normal mesh even if the detail checks fail.
mod attempts;
use depthlab_stereo::tracking::Mesh;
use depthlab_usb::{Result, session::Prefix};
use std::sync::atomic::{AtomicBool, Ordering};
use std::{
    env,
    fs::{self, File},
    path::Path,
    process::Command,
};
pub fn finish(root: &Path, take: &Path, trace: &Path, out: &Path, pitch: f32) -> Result<Mesh> {
    process(
        root,
        take,
        trace,
        out,
        Mode::Fixed(pitch),
        &AtomicBool::new(false),
        Default::default(),
    )
}
pub struct Job<'a> {
    pub limit: Option<Prefix>,
    pub source: Option<&'a Path>,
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
    Fixed(f32),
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
    let (pitch, adapt, limit) = match &mode {
        Mode::Fixed(p) => (*p, false, None),
        // A conservative first spacing for recovered stereo detail. The finer
        // grid amplified residual disagreement on the interrupted replay.
        Mode::Auto(Job {
            limit: Some(limit), ..
        }) => (0.48, true, Some(*limit)),
        Mode::Auto(_) => (0.38, true, None),
    };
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
            if let Ok((mesh, support, spacing)) = extract(&dest, &saved.path, pitch, adapt, check) {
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
    let scratch = limit.is_none().then(|| warm.publish(&dest));
    let log_path = dest.join("build.log");
    let log = File::create_new(&log_path)?;
    if adapt && key.is_none() && dest.with_extension("dlproj").is_file() {
        use std::io::Write;
        let _ = writeln!(
            &log,
            "Standard checkpoint unavailable. Continuing full reconstruction."
        );
    }
    let mut cmd = Command::new("python");
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        cmd.creation_flags(0x08000000);
    }
    let primary = (|| -> Result<bool> {
        if limit.is_some() {
            use std::io::Write;
            writeln!(
                &log,
                "Recovered take. Rechecking complete stereo pairs inside the saved boundary."
            )?;
            return Ok(false);
        }
        let mut child = cmd
            .current_dir(&root)
            .env(
                "PYTHONPATH",
                env::join_paths(
                    ["local/d30lib", "local/d16lib", "scripts"].map(|dir| root.join(dir)),
                )?,
            )
            .env("OPENBLAS_NUM_THREADS", "1")
            .env("OMP_NUM_THREADS", "1")
            .arg("-u")
            .arg(root.join("scripts/pipeline40.py"))
            .arg(abs(take)?)
            .arg(abs(trace)?)
            .arg(&dest)
            .arg(env::current_exe()?)
            // A GUI launched from Explorer detaches its private console. Its
            // inherited input handle may be invalid, even with CREATE_NO_WINDOW.
            .stdin(std::process::Stdio::null())
            .stdout(log.try_clone()?)
            .stderr(log)
            .spawn()
            .map_err(|e| {
                let reason = format!("Could not start the Python detail worker. {e}");
                let _ = fs::write(&log_path, format!("{reason}\n"));
                reason
            })?;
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
        if !status.success() {
            return Err(fs::read_to_string(dest.join("error.txt"))
                .unwrap_or_else(|_| "Detail worker stopped. Check the build log.".into())
                .into());
        }
        Ok(true)
    })();
    drop(scratch);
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
            let (mesh, support, spacing) = extract(&dest, &volume, pitch, adapt, check)?;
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
    for name in ["stereo.vol", "checked.vol", "depth.vol"] {
        let path = dest.join(name);
        let _ = fs::remove_file(path.with_added_extension("ready"));
        let _ = fs::remove_file(path);
    }
    Ok(mesh)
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
    adapt: bool,
    check: impl Fn() -> Result<()> + Copy,
) -> Result<(Mesh, Vec<u8>, f32)> {
    let mut spacing = pitch;
    let mesh = loop {
        check()?;
        fs::write(
            dest.join("stage.txt"),
            format!("10 Reconstructing the surface at {spacing:.2} mm"),
        )?;
        let result = depthlab_stereo::volume::detail::reconstruct_supported(
            &mut File::open(volume)?,
            spacing,
            check,
        );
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
    pub partial: Option<String>,
    pub stereo: Option<String>,
    pub pitch: Option<f32>,
}
impl Info {
    pub fn load(dir: &Path) -> Self {
        Self {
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
            |p| format!("{}  /  {p:.2} mm voxels", self.label()),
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
    let (mesh, s, p) = extract(
        &dest,
        &path,
        env::var("DEPTHLAB_PITCH")?.parse()?,
        false,
        || Ok(()),
    )?;
    eprintln!("{} faces", mesh.faces.len());
    publish(&dest, mesh, s, p, None, || Ok(()))?;
    Ok(())
}
