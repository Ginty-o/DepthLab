//! Surveyed marker frames. Scanner dots carry no individual optical ID.
//! Relocalize independently on every pair. Never move a surveyed location.
use depthlab_stereo::{
    markers,
    tracking::{Fix, Tracker},
};
use depthlab_usb::Result;
use nalgebra::Vector3;
use std::{
    collections::{HashMap, HashSet},
    fs,
    io::Write,
    path::Path,
};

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
        if !path.is_file() {
            return Err("Choose a marker CSV file.".into());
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
        let mut labels = HashSet::new();
        let mut cells: HashMap<[i32; 3], Vec<V>> = HashMap::new();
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
                || !labels.insert(id)
            {
                return Err(
                    "Use unique, short marker IDs with letters, digits, dashes or dots.".into(),
                );
            }
            let p = V::new(x.parse()?, y.parse()?, z.parse()?);
            let [a, b, c]: [i32; 3] = p.map(|x| (x / 6.).floor() as i32).into();
            if !p.iter().all(|n| n.is_finite() && n.abs() <= 10000.) {
                return Err(
                    "Marker coordinates must be finite and within 10 m of the origin.".into(),
                );
            }
            for i in a - 1..=a + 1 {
                for j in b - 1..=b + 1 {
                    for k in c - 1..=c + 1 {
                        if cells
                            .get(&[i, j, k])
                            .is_some_and(|near| near.iter().any(|v| (p - v).norm_squared() < 36.))
                        {
                            return Err("Space marker centers at least 6 mm apart.".into());
                        }
                    }
                }
            }
            cells.entry([a, b, c]).or_default().push(p);
            ids.push(id.to_owned());
            xyz.push(p);
        }
        if xyz.len() < 5 {
            return Err("Use at least five surveyed markers.".into());
        }
        let a = xyz[0];
        let b = xyz
            .iter()
            .max_by(|p, q| {
                (**p - a)
                    .norm_squared()
                    .total_cmp(&(**q - a).norm_squared())
            })
            .unwrap();
        if !xyz.iter().any(|p| (p - a).cross(&(b - a)).norm() > 100.)
            || markers::relocate(&xyz, &xyz).is_none()
        {
            return Err("Use an irregular layout. These centers are too close to a line or allow multiple orientations.".into());
        }
        Ok(Self { ids, xyz })
    }
    pub fn len(&self) -> usize {
        self.xyz.len()
    }
    pub fn preview(&self, ui: &mut eframe::egui::Ui) {
        eframe::egui::ScrollArea::vertical()
            .max_height(260.)
            .id_salt("marker-rows")
            .show_rows(ui, 18., self.len(), |ui, range| {
                for i in range {
                    let v = self.xyz[i];
                    ui.monospace(format!("{},{},{},{}", self.ids[i], v.x, v.y, v.z));
                }
            });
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
/// Both sources export a common millimeter CSV. Measured landmarks are
/// unmodified observations and can still fail a future survey validation.
pub struct Export {
    pub layout: Layout,
    pub measured: bool,
}
impl Export {
    pub fn load(source: &Path) -> Result<Self> {
        let layout = if source.file_name().is_some_and(|n| n == FILE) {
            Some(Layout::read(source)?)
        } else {
            crate::project::Project::load(source)?.layout
        };
        if let Some(layout) = layout {
            return Ok(Self {
                layout,
                measured: false,
            });
        }
        let text = fs::read_to_string(source.with_extension("poses.landmarks.csv"))?;
        let mut rows = text.lines();
        if rows.next() != Some("id,x,y,z") {
            return Err("Unrecognized marker table.".into());
        }
        let mut ids = Vec::new();
        let mut xyz = Vec::new();
        for row in rows {
            let fields: Vec<_> = row.split(',').collect();
            let [id, x, y, z] = fields.as_slice() else {
                return Err("Incomplete marker table.".into());
            };
            if id.parse::<usize>()? != ids.len() {
                return Err("Invalid landmark ID.".into());
            }
            let v = V::new(x.parse()?, y.parse()?, z.parse()?);
            if !v.iter().all(|n| n.is_finite()) {
                return Err("Invalid marker coordinates.".into());
            }
            ids.push(id.to_string());
            xyz.push(v)
        }
        if xyz.is_empty() {
            return Err("This scan didn't establish any marker positions.".into());
        }
        Ok(Self {
            layout: Layout { ids, xyz },
            measured: true,
        })
    }
    pub fn write(&self, dir: &Path) -> Result<std::path::PathBuf> {
        if !dir.is_absolute() || !dir.is_dir() {
            return Err("Choose an existing folder.".into());
        }
        let dest = dir.join(format!("Markers-{}.csv", crate::layers::stamp()));
        let mut f = fs::File::create_new(&dest)?;
        writeln!(f, "{HEADER}")?;
        f.write_all(self.layout.rows().as_bytes())?;
        f.sync_all()?;
        Ok(dest)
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
    fn large_surveys_and_assist_exports_round_trip_without_losing_ids() {
        use crate::project::Project;
        let dir = std::env::temp_dir().join(format!(
            "layout-{}-{}",
            std::process::id(),
            crate::layers::stamp()
        ));
        fs::create_dir(&dir).unwrap();
        fs::write(dir.join(".dlspace"), "").unwrap();
        let rows = (0usize..600)
            .map(|i| format!("{i},{},{},{}\n", i * 8, i * i % 103, i * i * 71 % 173))
            .collect::<String>();
        assert!(rows.len() > 8192);
        let layout = Layout::parse(rows.lines()).unwrap();
        layout.import(&dir).unwrap();
        let recipe = dir.join("fixed.dlproj");
        let assist = dir.join("assist.dlproj");
        let mut p = Project {
            layout: Some(layout.clone()),
            takes: vec![dir.join("a.dlfr")],
            ..Default::default()
        };
        p.save(&recipe).unwrap();
        p.layout = None;
        p.hybrid = true;
        p.save(&assist).unwrap();
        let map = assist.with_extension("poses.landmarks.csv");
        fs::write(&map, format!("id,x,y,z\n{rows}")).unwrap();
        for file in [&recipe, &assist, &dir.join(FILE)] {
            let export = Export::load(file).unwrap();
            assert_eq!(export.measured, file == &assist);
            let path = export.write(&dir).unwrap();
            assert_eq!(Layout::read(&path).unwrap(), layout);
            fs::remove_file(path).unwrap()
        }
        for path in [dir.join(".dlspace"), dir.join(FILE), recipe, assist, map] {
            fs::remove_file(path).unwrap()
        }
        fs::remove_dir(dir).unwrap();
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
