//! Local, non-destructive project recipes. Source captures stay immutable.
use depthlab_usb::Result;
use std::{
    io::Write,
    path::{Path, PathBuf},
};
#[derive(Clone, Default)]
pub struct PreviewState {
    pub map: Option<std::sync::Arc<depthlab_stereo::volume::Volume>>,
    pub trajectory: super::navigation::Track,
    pub tracker: depthlab_stereo::tracking::Tracker,
    pub coverage: depthlab_stereo::tracking::Coverage,
    pub far: f32,
}
#[derive(Clone)]
pub struct Project {
    pub layout: Option<super::anchors::Layout>,
    pub dense_preview: bool,
    pub recovery: bool,
    pub preview: Option<std::sync::Arc<PreviewState>>,
    pub takes: Vec<PathBuf>,
    pub voxel: f32,
    pub far: f32,
    pub gyro: bool,
    pub hybrid: bool,
    pub auto: bool,
}
impl Default for Project {
    fn default() -> Self {
        Self {
            layout: None,
            dense_preview: false,
            recovery: false,
            takes: vec![],
            preview: None,
            voxel: 1.,
            far: 550.,
            gyro: true,
            hybrid: false,
            auto: false,
        }
    }
}
impl Project {
    pub fn add(&mut self, path: &Path) -> Result<()> {
        if self.takes.len() >= 16
            || self.takes.iter().any(|p| p == path)
            || path.extension().is_none_or(|x| x != "dlfr")
        {
            return Err("expected a new DLFR take, maximum 16".into());
        }
        self.preview = None;
        self.takes.push(path.to_owned());
        Ok(())
    }
    pub fn save(&self, path: &Path) -> Result<()> {
        let mut text = if let Some(map) = &self.layout {
            if self.hybrid || self.auto || self.recovery {
                return Err("Cannot combine a surveyed layout with relative tracking.".into());
            }
            format!(
                "DLPROJECT5 {} {} {} fixed {}\n{}",
                self.voxel,
                self.far,
                self.gyro,
                map.len(),
                map.rows()
            )
        } else if self.recovery && !self.hybrid && !self.auto {
            format!(
                "DLPROJECT4 {} {} {} recovery\n",
                self.voxel, self.far, self.gyro
            )
        } else if self.auto {
            format!(
                "DLPROJECT3 {} {} {} true true\n",
                self.voxel, self.far, self.gyro
            )
        } else {
            format!(
                "DLPROJECT2 {} {} {} {}\n",
                self.voxel, self.far, self.gyro, self.hybrid
            )
        };
        for p in &self.takes {
            if p.parent() != path.parent() {
                return Err("project and takes must share a directory".into());
            }
            let name = p
                .file_name()
                .and_then(|n| n.to_str())
                .ok_or("invalid recording name")?;
            text.push_str(name);
            text.push('\n');
        }
        let mut f = std::fs::File::create_new(path)?;
        f.write_all(text.as_bytes())?;
        f.sync_all()?;
        Ok(())
    }
    pub fn load(path: &Path) -> Result<Self> {
        let text = std::fs::read_to_string(path)?;
        let mut lines = text.lines();
        let parts: Vec<_> = lines
            .next()
            .ok_or("empty project")?
            .split_whitespace()
            .collect();
        let (size, far, gyro, hybrid, auto) = match parts[..] {
            ["DLPROJECT5", s, f, g, "fixed", _]
            | ["DLPROJECT4", s, f, g, "recovery"]
            | ["DLPROJECT1", s, f, g] => (s, f, g, false, false),
            ["DLPROJECT2", s, f, g, h] => (s, f, g, h.parse()?, false),
            ["DLPROJECT3", s, f, g, h, a] => (s, f, g, h.parse()?, a.parse()?),
            _ => return Err("unknown project".into()),
        };
        let mut p = Self {
            layout: None,
            dense_preview: false,
            recovery: parts[0] == "DLPROJECT4",
            takes: vec![],
            preview: None,
            voxel: size.parse()?,
            far: far.parse()?,
            gyro: gyro.parse()?,
            hybrid,
            auto,
        };
        if (auto && !hybrid) || !(0.5..=4.).contains(&p.voxel) || !(150. ..=1000.).contains(&p.far)
        {
            return Err("invalid project settings".into());
        }
        if parts[0] == "DLPROJECT5" {
            let n = parts[5].parse::<usize>()?;
            if !(5..=16).contains(&n) {
                return Err("Invalid marker count".into());
            }
            p.layout = Some(super::anchors::Layout::parse(lines.by_ref().take(n))?);
        }
        for name in lines {
            if Path::new(name).file_name().and_then(|x| x.to_str()) != Some(name) {
                return Err("expected local take name".into());
            }
            p.add(&path.with_file_name(name))?;
        }
        if p.takes.is_empty() {
            return Err("project has no takes".into());
        }
        Ok(p)
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn recipe_roundtrip() {
        let path = std::env::temp_dir().join(format!("depthlab-{}.dlproj", std::process::id()));
        let mut p = Project {
            hybrid: true,
            auto: true,
            ..Default::default()
        };
        p.add(&path.with_file_name("take one.dlfr")).unwrap();
        assert!(p.add(&p.takes[0].clone()).is_err());
        p.save(&path).unwrap();
        let q = Project::load(&path).unwrap();
        assert_eq!(p.takes, q.takes);
        assert!(q.hybrid && q.auto);
        assert!(p.save(&path).is_err());
        std::fs::write(&path, "DLPROJECT1 1 550 true\ntake one.dlfr\n").unwrap();
        assert!(!Project::load(&path).unwrap().hybrid);
        std::fs::write(&path, "DLPROJECT2 1 550 true true\ntake one.dlfr\n").unwrap();
        let old = Project::load(&path).unwrap();
        assert!(old.hybrid && !old.auto);
        std::fs::write(&path, "DLPROJECT3 1 550 true false true\ntake one.dlfr\n").unwrap();
        assert!(Project::load(&path).is_err());
        std::fs::remove_file(&path).unwrap();
        p.hybrid = false;
        p.auto = false;
        p.recovery = true;
        p.save(&path).unwrap();
        let r = Project::load(&path).unwrap();
        assert!(r.recovery && !r.hybrid && !r.auto && !old.recovery);
        std::fs::remove_file(path).unwrap();
    }
}
