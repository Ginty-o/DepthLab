//! Surveyed marker frames. Scanner dots carry no individual optical ID.
//! Relocalize independently on every pair. Never move a surveyed location.
use depthlab_stereo::{
    markers,
    tracking::{Fix, Tracker},
};
use depthlab_usb::Result;
use nalgebra::Vector3;
use std::{fs, io::Write, path::Path};

type V = Vector3<f32>;
#[derive(Clone, Debug, PartialEq)]
pub struct Layout {
    ids: Vec<String>,
    xyz: Vec<V>,
}
pub const HEADER: &str = "id,x_mm,y_mm,z_mm";
pub const FILE: &str = "markers.csv";
impl Layout {
    pub fn read(path: &Path) -> Result<Self> {
        if !path.is_file() || path.metadata()?.len() > 8192 {
            return Err("Choose a marker CSV smaller than 8 KB.".into());
        }
        let text = fs::read_to_string(path)?;
        let mut lines = text.trim_start_matches('\u{feff}').lines();
        if lines.next().map(str::trim) != Some(HEADER) {
            return Err(format!("Expected a CSV header of {HEADER}").into());
        }
        Self::parse(lines)
    }
    pub fn parse<'a>(rows: impl Iterator<Item = &'a str>) -> Result<Self> {
        let mut ids = vec![];
        let mut xyz: Vec<V> = vec![];
        for row in rows {
            let fields: Vec<_> = row.split(',').map(str::trim).collect();
            let &[id, x, y, z] = fields.as_slice() else {
                return Err("Expected four fields for each marker.".into());
            };
            if id.is_empty()
                || id.len() > 48
                || !id
                    .chars()
                    .all(|c| c.is_ascii_alphanumeric() || "_-.".contains(c))
                || ids.iter().any(|s| s == id)
            {
                return Err(
                    "Use unique, short marker IDs with letters, digits, dashes or dots.".into(),
                );
            }
            let p = V::new(x.parse()?, y.parse()?, z.parse()?);
            if !p.iter().all(|n| n.is_finite() && n.abs() <= 10000.)
                || xyz.iter().any(|v| (p - v).norm() < 6.)
            {
                return Err(
                    "Use distinct marker centers at least 6 mm apart, within 10 m of the origin."
                        .into(),
                );
            }
            if ids.len() == 16 {
                return Err("Use 5 to 16 surveyed markers.".into());
            }
            ids.push(id.to_owned());
            xyz.push(p);
        }
        if !(5..=16).contains(&xyz.len()) {
            return Err("Use 5 to 16 surveyed markers.".into());
        }
        let a = xyz[0];
        if !xyz
            .iter()
            .any(|p| xyz.iter().any(|q| (p - a).cross(&(q - a)).norm() > 100.))
            || markers::relocate(&xyz, &xyz).is_none()
        {
            return Err("Use an irregular layout. These centers are too close to a line or allow multiple orientations.".into());
        }
        Ok(Self { ids, xyz })
    }
    pub fn len(&self) -> usize {
        self.xyz.len()
    }
    pub fn rows(&self) -> String {
        self.ids
            .iter()
            .zip(&self.xyz)
            .map(|(id, v)| format!("{id},{},{},{}\n", v.x, v.y, v.z))
            .collect()
    }
    pub fn import(&self, dir: &Path) -> Result<()> {
        if !dir.join(".dlspace").is_file() {
            return Err("Open a project first.".into());
        }
        let mut out = fs::File::create_new(dir.join(FILE))?;
        writeln!(out, "{HEADER}\n{}", self.rows().trim_end())?;
        out.sync_all()?;
        Ok(())
    }
    pub fn solve(&self, dots: &[V], tracker: &mut Tracker) -> Option<Fix> {
        if let Some((pose, support, rms)) = markers::relocate(&self.xyz, dots) {
            tracker.accepted += 1;
            tracker.failures = 0;
            Some(Fix { pose, support, rms })
        } else {
            tracker.lost += 1;
            tracker.failures += 1;
            None
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use nalgebra::Isometry3;
    const SAMPLE: &str = "a,0,0,0\nb,42,3,0\nc,16,37,0\nd,-7,76,0\ne,73,66,10\nf,86,-30,0";
    #[test]
    fn surveyed_pose_survives_loss_permutation_and_motion() {
        let layout = Layout::parse(SAMPLE.lines()).unwrap();
        let mut tracker = Tracker::default();
        for offset in [-35., 89.] {
            let truth = Isometry3::new(V::new(offset, 26., -304.), V::new(0.02, -0.15, 0.48));
            let mut dots: Vec<_> = layout
                .xyz
                .iter()
                .rev()
                .map(|p| truth.rotation.inverse() * (p - truth.translation.vector))
                .collect();
            assert!(layout.solve(&dots[..4], &mut tracker).is_none());
            dots[3].x += 0.08;
            let lock = layout.solve(&dots[1..], &mut tracker).unwrap();
            let err = truth.inverse() * lock.pose;
            assert!(err.rotation.angle() < 0.003 && err.translation.vector.norm() < 0.6);
        }
        assert_eq!((tracker.lost, tracker.accepted), (2, 2));
    }
    #[test]
    fn invalid_or_symmetric_layout_fails_closed() {
        for input in [
            SAMPLE.replace("b,", "a,"),
            SAMPLE.replace("42", "NaN"),
            SAMPLE.replace("42,3", "0,0"),
            "a,0,0,0\nb,10,0,0\nc,20,0,0\nd,0,10,0\ne,10,10,0\nf,20,10,0".into(),
        ] {
            assert!(Layout::parse(input.lines()).is_err());
        }
    }
    #[test]
    fn recipe_is_independent_of_project_setup() {
        use crate::project::Project;
        let dir = std::env::temp_dir().join(format!(
            "dl-layout-{}-{}",
            std::process::id(),
            crate::layers::stamp()
        ));
        fs::create_dir(&dir).unwrap();
        fs::File::create_new(dir.join(".dlspace")).unwrap();
        let layout = Layout::parse(SAMPLE.lines()).unwrap();
        layout.import(&dir).unwrap();
        assert!(layout.import(&dir).is_err());
        let project = Project {
            layout: Some(Layout::read(&dir.join(FILE)).unwrap()),
            takes: vec![dir.join("test.dlfr")],
            ..Default::default()
        };
        let path = dir.join("test.dlproj");
        project.save(&path).unwrap();
        fs::remove_file(dir.join(FILE)).unwrap();
        assert_eq!(Project::load(&path).unwrap().layout, Some(layout));
        fs::remove_file(path).unwrap();
        fs::remove_file(dir.join(".dlspace")).unwrap();
        fs::remove_dir(dir).unwrap();
    }
}
