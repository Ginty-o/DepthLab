//! Capacity retries always start with an empty volume and a fresh tracker.
use depthlab_usb::Result;
use std::{fs, path::Path};

const LIMIT: &str = "volume block limit reached, use coarser resolution";
pub fn attempt<T>(start: f32, mut run: impl FnMut(f32) -> Result<T>) -> Result<(T, f32)> {
    let mut p = start;
    loop {
        match run(p) {
            Ok(value) => return Ok((value, p)),
            Err(e)
                if matches!(
                    e.to_string().as_str(),
                    LIMIT | "standard edge budget exceeded" | "standard exceeds the viewer limit"
                ) =>
            {
                let steps: &[f32] = if super::room::PITCHES.contains(&start) {
                    super::room::PITCHES
                } else {
                    &[0.75, 1., 1.25, 1.5, 2., 3., 4.]
                };
                let Some(next) = steps.iter().copied().find(|n| *n > p) else {
                    return Err(e);
                };
                p = next;
            }
            Err(e) => return Err(e),
        }
    }
}
// Hybrid replay can hit the cap after writing poses. Isolate the outputs
// and publish the main surface last, without overwriting any previous file.
pub fn stage<T>(out: &Path, run: impl FnOnce(&Path) -> Result<T>) -> Result<T> {
    let dir = out.with_added_extension("building");
    fs::create_dir(&dir)?;
    let staged = dir.join(out.file_name().ok_or("Missing mesh filename")?);
    let result = run(&staged);
    let mut entries = fs::read_dir(&dir)?
        .map(|e| e.map(|v| v.path()))
        .collect::<std::io::Result<Vec<_>>>()?;
    entries.sort_by_key(|p| p == &staged);
    if entries.iter().any(|p| {
        !p.symlink_metadata().is_ok_and(|m| m.is_file())
            || !p
                .file_name()
                .unwrap()
                .as_encoded_bytes()
                .starts_with(out.file_stem().unwrap().as_encoded_bytes())
    }) {
        return Err("Unexpected contents in build directory".into());
    }
    if result.is_ok() {
        if !staged.is_file() {
            return Err("Missing staged mesh".into());
        }
        if entries
            .iter()
            .any(|p| out.with_file_name(p.file_name().unwrap()).exists())
        {
            return Err("Select a fresh output stem".into());
        }
        for file in &entries {
            fs::hard_link(file, out.with_file_name(file.file_name().unwrap()))?;
        }
    }
    for file in entries {
        fs::remove_file(file)?;
    }
    fs::remove_dir(dir)?;
    result
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn retry_only_capacity_and_keep_prior_files() -> Result<()> {
        let dir = std::env::temp_dir().join(format!(
            "standard-{}-{}",
            std::process::id(),
            crate::layers::stamp()
        ));
        fs::create_dir(&dir)?;
        let out = dir.join("test.ply");
        let mut tried = vec![];
        let (_, pitch) = attempt(1., |p| {
            stage(&out, |path| {
                tried.push(p);
                let poses = path.with_extension("poses.csv");
                assert!(!poses.exists());
                fs::write(poses, p.to_string())?;
                if p < 1.5 {
                    return Err(LIMIT.into());
                }
                fs::write(path, "surface")?;
                Ok(())
            })
        })?;
        assert_eq!(tried, [1., 1.25, 1.5]);
        assert_eq!(pitch, 1.5);
        assert_eq!(fs::read_to_string(out.with_extension("poses.csv"))?, "1.5");
        for message in [
            "cancelled",
            "invalid recording",
            "disk full",
            "tracker lost",
            LIMIT,
        ] {
            let mut n = 0;
            let r: Result<((), _)> = attempt(1., |_| {
                n += 1;
                Err(message.into())
            });
            assert!(r.is_err());
            assert_eq!(n, if message == LIMIT { 6 } else { 1 });
        }
        fs::remove_dir_all(dir)?;
        Ok(())
    }
}
