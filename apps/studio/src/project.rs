//! Local, non-destructive project recipes. Source captures stay immutable.
use depthlab_stereo::tracking::Recovery;
use depthlab_usb::{Result, session::Prefix};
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
    pub source_recipe: Option<PathBuf>,
    pub layout: Option<super::anchors::Layout>,
    pub dense_preview: bool,
    pub room: bool,
    pub recovery: Recovery,
    pub preview: Option<std::sync::Arc<PreviewState>>,
    pub takes: Vec<PathBuf>,
    pub prefixes: std::collections::HashMap<PathBuf, Prefix>,
    pub voxel: f32,
    pub far: f32,
    pub gyro: bool,
    pub hybrid: bool,
    pub auto: bool,
}
impl Default for Project {
    fn default() -> Self {
        Self {
            source_recipe: None,
            layout: None,
            dense_preview: false,
            room: false,
            recovery: Recovery::Standard,
            takes: vec![],
            prefixes: Default::default(),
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
    pub fn room() -> Self {
        Self {
            room: true,
            voxel: super::room::PITCH,
            far: super::room::FAR,
            recovery: Recovery::Guarded,
            ..Default::default()
        }
    }
    pub fn extended(&self) -> bool {
        self.room && self.far == super::room::EXTENDED
    }
    fn valid_room(&self) -> bool {
        (self.far == super::room::FAR || self.extended())
            && super::room::PITCHES.contains(&self.voxel)
            && self.recovery == Recovery::Guarded
            && !self.hybrid
            && !self.auto
            && self.layout.is_none()
    }
    /// Final eligibility is checked again after recovery has restored the recipe.
    pub fn stereo_detail(&self) -> bool {
        !self.room && self.takes.len() == 1 && self.layout.is_none() && !self.auto && !self.hybrid
    }
    pub fn continuation(folder: &Path, recipe: &Path) -> Result<Self> {
        if !folder.join(".dlspace").is_file()
            || recipe.parent() != Some(folder)
            || recipe.extension().is_none_or(|s| s != "dlproj")
            || !recipe.symlink_metadata()?.is_file()
            || super::trash::deleted(recipe)
        {
            return Err("Select a recorded scan in this project.".into());
        }
        let mut p = Self::load(recipe)?;
        if p.takes.len() >= 16 {
            return Err(
                "This scan already has 16 passes. Start a new scan and use Align surfaces.".into(),
            );
        }
        if p.takes
            .iter()
            .any(|t| !t.symlink_metadata().is_ok_and(|m| m.is_file()))
        {
            return Err("Restore all original recordings before continuing.".into());
        }
        p.dense_preview = true;
        Ok(p)
    }
    pub fn add(&mut self, path: &Path) -> Result<()> {
        if self.takes.len() >= 16
            || self.takes.iter().any(|p| p == path)
            || path.extension().is_none_or(|x| x != "dlfr")
        {
            return Err("expected a new DLFR take, maximum 16".into());
        }
        self.preview = None;
        self.source_recipe = None;
        self.takes.push(path.to_owned());
        Ok(())
    }
    pub fn save(&self, path: &Path) -> Result<()> {
        let mut text = if self.room {
            if !self.valid_room() {
                return Err("Invalid room settings".into());
            }
            format!(
                "DLPROJECT9 {} {} {} room\n",
                self.voxel, self.far, self.gyro
            )
        } else if let Some(map) = &self.layout {
            if self.hybrid || self.auto || self.recovery.enabled() {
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
        } else if self.recovery == Recovery::Guarded && !self.hybrid && !self.auto {
            format!(
                "DLPROJECT8 {} {} {} guarded\n",
                self.voxel, self.far, self.gyro
            )
        } else if self.recovery == Recovery::Map && !self.hybrid && !self.auto {
            format!("DLPROJECT7 {} {} {} map\n", self.voxel, self.far, self.gyro)
        } else if self.recovery == Recovery::Adaptive && !self.hybrid && !self.auto {
            format!(
                "DLPROJECT6 {} {} {} adaptive\n",
                self.voxel, self.far, self.gyro
            )
        } else if self.recovery == Recovery::Sparse && !self.hybrid && !self.auto {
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
        if !self.prefixes.is_empty() {
            text.insert_str(0, "DLRECOVERY1\n");
        }
        for p in &self.takes {
            if p.parent() != path.parent() {
                return Err("project and takes must share a directory".into());
            }
            let name = p
                .file_name()
                .and_then(|n| n.to_str())
                .ok_or("invalid recording name")?;
            if let Some(s) = self.prefixes.get(p) {
                s.check()?;
                if !super::interrupted::partial_name(p) {
                    return Err("Invalid recovery source".into());
                }
                text.push_str(&format!(
                    "prefix {} {} {} {} {} {} ",
                    s.blocks, s.bytes, s.fingerprint, s.pairs, s.missing, s.end
                ));
            } else if p.extension().is_none_or(|e| e != "dlfr") {
                return Err("Missing recovery bounds".into());
            }
            text.push_str(name);
            text.push('\n');
        }
        // Never publish a broken recipe that hides an otherwise recoverable take.
        let tmp = path.with_added_extension("writing");
        let mut f = std::fs::File::create_new(&tmp)?;
        let result = (|| -> Result<()> {
            f.write_all(text.as_bytes())?;
            f.sync_all()?;
            drop(f);
            std::fs::hard_link(&tmp, path)?;
            Ok(())
        })();
        let _ = std::fs::remove_file(tmp);
        result
    }
    pub fn load(path: &Path) -> Result<Self> {
        let text = std::fs::read_to_string(path)?;
        let recovered = text.starts_with("DLRECOVERY1\n") || text.starts_with("DLRECOVERY1\r\n");
        let mut lines = text.lines();
        if recovered {
            lines.next();
        }
        let parts: Vec<_> = lines
            .next()
            .ok_or("empty project")?
            .split_whitespace()
            .collect();
        let (size, far, gyro, hybrid, auto) = match parts[..] {
            ["DLPROJECT9", s, f, g, "room"]
            | ["DLPROJECT8", s, f, g, "guarded"]
            | ["DLPROJECT7", s, f, g, "map"]
            | ["DLPROJECT6", s, f, g, "adaptive"]
            | ["DLPROJECT5", s, f, g, "fixed", _]
            | ["DLPROJECT4", s, f, g, "recovery"]
            | ["DLPROJECT1", s, f, g] => (s, f, g, false, false),
            ["DLPROJECT2", s, f, g, h] => (s, f, g, h.parse()?, false),
            ["DLPROJECT3", s, f, g, h, a] => (s, f, g, h.parse()?, a.parse()?),
            _ => return Err("unknown project".into()),
        };
        let mut p = Self {
            source_recipe: Some(path.to_owned()),
            layout: None,
            dense_preview: false,
            room: parts[0] == "DLPROJECT9",
            recovery: match parts[0] {
                "DLPROJECT4" => Recovery::Sparse,
                "DLPROJECT6" => Recovery::Adaptive,
                "DLPROJECT7" => Recovery::Map,
                "DLPROJECT8" | "DLPROJECT9" => Recovery::Guarded,
                _ => Recovery::Standard,
            },
            takes: vec![],
            prefixes: Default::default(),
            preview: None,
            voxel: size.parse()?,
            far: far.parse()?,
            gyro: gyro.parse()?,
            hybrid,
            auto,
        };
        let invalid = if p.room {
            !p.valid_room()
        } else {
            (auto && !hybrid) || !(0.5..=4.).contains(&p.voxel) || !(150. ..=1000.).contains(&p.far)
        };
        if invalid {
            return Err("invalid project settings".into());
        }
        if parts[0] == "DLPROJECT5" {
            let n = parts[5].parse::<usize>()?;
            if n < 5 {
                return Err("Invalid marker count".into());
            }
            let layout = super::anchors::Layout::parse(lines.by_ref().take(n))?;
            if layout.len() != n {
                return Err("Incomplete marker setup".into());
            }
            p.layout = Some(layout);
        }
        for name in lines {
            if recovered && name.ends_with(".partial") {
                let mut fields = name.split_whitespace();
                if fields.next() != Some("prefix") {
                    return Err("Expected recovery bounds".into());
                }
                let mut number =
                    || -> Result<u64> { Ok(fields.next().ok_or("Missing prefix field")?.parse()?) };
                let s = Prefix {
                    blocks: number()?,
                    bytes: number()?,
                    fingerprint: number()?,
                    pairs: number()?,
                    missing: number()?,
                    end: number()?,
                };
                s.check()?;
                let name = fields.next().ok_or("Missing recording name")?;
                if Path::new(name).file_name().and_then(|n| n.to_str()) != Some(name)
                    || fields.next().is_some()
                {
                    return Err("Expected local recovery source".into());
                }
                let take = path.with_file_name(name);
                if !super::interrupted::partial_name(&take)
                    || p.takes.len() >= 16
                    || p.prefixes.insert(take.clone(), s).is_some()
                {
                    return Err("Invalid interrupted take".into());
                }
                p.takes.push(take);
                continue;
            }
            if Path::new(name).file_name().and_then(|x| x.to_str()) != Some(name) {
                return Err("expected local take name".into());
            }
            p.add(&path.with_file_name(name))?;
        }
        if recovered && p.prefixes.is_empty() {
            return Err("Recovery bounds missing".into());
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
    fn recovered_single_markerless_take_can_finish_independently() {
        let mut p = Project::default();
        assert!(!p.stereo_detail());
        let src = PathBuf::from("preview-4.partial");
        p.takes.push(src.clone());
        p.prefixes.insert(
            src,
            Prefix {
                blocks: 100,
                bytes: 5000,
                fingerprint: 1,
                pairs: 40,
                missing: 0,
                end: 40,
            },
        );
        assert!(p.stereo_detail());
        p.hybrid = true;
        assert!(!p.stereo_detail());
        p.hybrid = false;
        p.auto = true;
        assert!(!p.stereo_detail());
        p.auto = false;
        p.takes.push("take.dlfr".into());
        assert!(!p.stereo_detail());
    }
    #[test]
    fn room_roundtrip_is_separate_from_object_recipes() {
        let file =
            std::env::temp_dir().join(format!("depthlab-room-{}.dlproj", std::process::id()));
        let mut p = Project::room();
        p.add(&file.with_file_name("room take.dlfr")).unwrap();
        for &pitch in super::super::room::PITCHES {
            p.voxel = pitch;
            p.save(&file).unwrap();
            let q = Project::load(&file).unwrap();
            assert!(q.room && !q.stereo_detail() && q.recovery == Recovery::Guarded);
            assert_eq!((q.far, q.voxel), (3400., pitch));
            std::fs::remove_file(&file).unwrap();
        }
        p.far = super::super::room::EXTENDED;
        p.save(&file).unwrap();
        assert!(Project::load(&file).unwrap().extended());
        std::fs::remove_file(&file).unwrap();
        p.hybrid = true;
        assert!(p.save(&file).is_err());
        for text in [
            "DLPROJECT9 1 550 true room",
            "DLPROJECT8 15 3400 true guarded",
            "DLPROJECT9 15 550 true room",
            "DLPROJECT9 15 21000 true room",
            "DLPROJECT8 1 20000 true guarded",
        ] {
            std::fs::write(&file, format!("{text}\nroom take.dlfr\n")).unwrap();
            assert!(Project::load(&file).is_err());
            std::fs::remove_file(&file).unwrap();
        }
    }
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
        p.recovery = Recovery::Sparse;
        p.save(&path).unwrap();
        let r = Project::load(&path).unwrap();
        assert!(r.recovery == Recovery::Sparse && !r.hybrid && !r.auto && !old.recovery.enabled());
        std::fs::remove_file(&path).unwrap();
        p.recovery = Recovery::Adaptive;
        p.save(&path).unwrap();
        assert_eq!(Project::load(&path).unwrap().recovery, Recovery::Adaptive);
        std::fs::remove_file(&path).unwrap();
        p.recovery = Recovery::Map;
        p.save(&path).unwrap();
        assert_eq!(Project::load(&path).unwrap().recovery, Recovery::Map);
        std::fs::remove_file(&path).unwrap();
        p.recovery = Recovery::Guarded;
        p.save(&path).unwrap();
        assert_eq!(Project::load(&path).unwrap().recovery, Recovery::Guarded);
        std::fs::remove_file(path).unwrap();
    }
}
