//! E83. Board coordinates are centered and flipped to match the native USB views.
//! Distances stay in pitch-based native units. Left is the fixed reference.
pub mod fit;
pub mod guide;
pub mod synthetic;
use nalgebra::{Matrix3, Rotation3, Vector3};
use serde::{Deserialize, Serialize};
use std::{fs::File, io::Write, path::Path};
pub type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;
pub type Point = [f64; 2];
pub type Views = [Vec<Point>; 3];
/// XYZ Euler radians followed by the transformed board center in left axes.
pub type Pose = [f64; 6];
pub const PITCH: f64 = 32.;
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Rig {
    /// fx, fy, cx, cy, k1, k2, p1, p2, k3 per camera.
    pub lenses: [[f64; 9]; 3],
    /// left-to-right and left-to-texture transforms, using t rather than camera centers.
    pub extrinsics: [Pose; 2],
}
pub fn rotation(p: Pose) -> Rotation3<f64> {
    Rotation3::from_euler_angles(p[0], p[1], p[2])
}
pub fn translation(p: Pose) -> Vector3<f64> {
    Vector3::new(p[3], p[4], p[5])
}
pub fn sites() -> Vec<Vector3<f64>> {
    depthlab_core::board::grid()
        .into_iter()
        .map(|[x, y]| Vector3::new((3. - x) * PITCH, (2. - y) * PITCH, 0.))
        .collect()
}
fn project(l: [f64; 9], p: Vector3<f64>) -> Point {
    if p.z <= 1. {
        return [f64::NAN; 2];
    }
    let [fx, fy, cx, cy, k1, k2, p1, p2, k3] = l;
    let (x, y) = (p.x / p.z, p.y / p.z);
    let r = x * x + y * y;
    let scale = 1. + r * (k1 + r * (k2 + r * k3));
    [
        fx * (x * scale + 2. * p1 * x * y + p2 * (r + 2. * x * x)) + cx,
        fy * (y * scale + p1 * (r + 2. * y * y) + 2. * p2 * x * y) + cy,
    ]
}
impl Rig {
    pub fn from_ccf(folder: &Path) -> Result<Self> {
        use depthlab_exstar::calibration::Camera;
        let read = |s: &str| Camera::parse(&std::fs::read(folder.join(format!("{s}CCF_bin.txt")))?);
        let cameras = [read("Left")?, read("Right")?, read("Tex")?];
        let lenses = std::array::from_fn(|i| {
            let c = &cameras[i];
            let [a, b, d, e, f] = c.distortion;
            [
                c.focal[0],
                c.focal[1],
                c.principal[0],
                c.principal[1],
                a,
                b,
                d,
                e,
                f,
            ]
        });
        let extrinsics = std::array::from_fn(|i| {
            let (center, r) = cameras[i + 1].relative_to(&cameras[0]);
            let rot = Rotation3::from_matrix_unchecked(Matrix3::from_fn(|i, j| r[i][j]));
            let (a, b, c) = rot.euler_angles();
            let t = -(rot * Vector3::from(center));
            [a, b, c, t.x, t.y, t.z]
        });
        let rig = Self { lenses, extrinsics };
        rig.validate()?;
        Ok(rig)
    }
    pub fn validate(&self) -> Result<()> {
        if !self
            .lenses
            .iter()
            .flatten()
            .chain(self.extrinsics.iter().flatten())
            .all(|x| x.is_finite())
            || self.lenses.iter().any(|l| {
                !(600.0..2500.).contains(&l[0])
                    || !(600.0..2500.).contains(&l[1])
                    || l[4..].iter().any(|x| x.abs() > 5.)
            })
            || self
                .extrinsics
                .iter()
                .any(|&p| !(30.0..150.).contains(&translation(p).norm()))
        {
            return Err("implausible rig".into());
        }
        Ok(())
    }
    pub fn predict(&self, pose: Pose) -> Views {
        let r = rotation(pose);
        let t = translation(pose);
        let pts: Vec<_> = sites().into_iter().map(|p| r * p + t).collect();
        std::array::from_fn(|i| {
            let transform = if i == 0 {
                [0.; 6]
            } else {
                self.extrinsics[i - 1]
            };
            let r = rotation(transform);
            let t = translation(transform);
            pts.iter()
                .map(|p| project(self.lenses[i], r * p + t))
                .collect()
        })
    }
    pub fn seed_pose(&self, v: &Views) -> Pose {
        let l = self.lenses[0];
        if [0, 6, 19].iter().any(|&i| v[0][i][0].is_nan()) {
            return [0., -5f64.to_radians(), 0., 20., 0., 375.];
        }
        let a = v[0][0];
        let b = v[0][6];
        let z = 6. * PITCH * l[0] / (a[0] - b[0]).hypot(a[1] - b[1]);
        let [x, y] = v[0][19];
        [
            0.,
            0.,
            (a[1] - b[1]).atan2(a[0] - b[0]),
            (x - l[2]) * z / l[0],
            (y - l[3]) * z / l[1],
            z,
        ]
    }
}
pub fn load(path: &Path) -> Result<Views> {
    let text = std::fs::read_to_string(path)?;
    let mut lines = text.lines();
    if lines.next() != Some("channel,id,grid_x,grid_y,u,v") {
        return Err("unexpected board schema".into());
    }
    let mut v: Views = Default::default();
    for (k, view) in v.iter_mut().enumerate() {
        for (id, [x, y]) in depthlab_core::board::grid().into_iter().enumerate() {
            let line = lines.next().ok_or("incomplete board")?;
            if line == format!("{k},{id},{x},{y},,") {
                view.push([f64::NAN; 2]);
                continue;
            }
            let row = line
                .split(',')
                .map(str::parse::<f64>)
                .collect::<std::result::Result<Vec<_>, _>>()?;
            let (w, h) = if k == 2 {
                (1920., 1200.)
            } else {
                (1536., 1264.)
            };
            if row.len() != 6
                || row[..4] != [k as f64, id as f64, x, y]
                || !(0.0..w).contains(&row[4])
                || !(0.0..h).contains(&row[5])
            {
                return Err("invalid marker identity or pixel".into());
            }
            view.push([row[4], row[5]]);
        }
    }
    if lines.next().is_some() {
        return Err("extra marker rows".into());
    }
    fit::check(&v)?;
    Ok(v)
}
pub fn save(path: &Path, v: &Views) -> Result<()> {
    fit::check(v)?;
    let mut csv = String::from("channel,id,grid_x,grid_y,u,v\n");
    for (k, view) in v.iter().enumerate() {
        if view.len() != 40 {
            return Err("incomplete view".into());
        }
        for (i, ([x, y], [u, w])) in depthlab_core::board::grid()
            .into_iter()
            .zip(view)
            .enumerate()
        {
            if u.is_nan() {
                csv.push_str(&format!("{k},{i},{x},{y},,\n"));
                continue;
            }
            csv.push_str(&format!("{k},{i},{x},{y},{u:.6},{w:.6}\n"));
        }
    }
    let mut file = File::create_new(path)?;
    file.write_all(csv.as_bytes())?;
    file.sync_all()?;
    Ok(())
}

pub fn save_candidate(path: &Path, profile: &fit::Profile) -> Result<()> {
    let bytes = serde_json::to_vec_pretty(profile)?;
    let back: fit::Profile = serde_json::from_slice(&bytes)?;
    back.rig.validate()?;
    let mut f = File::create_new(path)?;
    f.write_all(&bytes)?;
    f.sync_all()?;
    Ok(())
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn solve_clean_and_noisy() {
        for noise in [0., 0.15] {
            synthetic::trial(noise).unwrap();
        }
    }
    #[test]
    fn limited_preserves_high_order_distortion() {
        let r = synthetic::reference();
        let profile = fit::solve_with_policy(&r, &synthetic::samples(0.15), true).unwrap();
        for (initial, final_lens) in r.lenses.iter().zip(profile.rig.lenses) {
            for k in [5, 8] {
                assert_eq!(initial[k], final_lens[k]);
            }
        }
    }
    #[test]
    fn masked_board_roundtrip_and_weight() {
        let rig = synthetic::reference();
        let pose = synthetic::poses()[1];
        let mut v = rig.predict(pose);
        for i in [0, 6, 19, 39] {
            v[0][i] = [f64::NAN; 2];
        }
        let path = std::env::temp_dir().join(format!(
            "depthlab-mask-{}-{}.csv",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        save(&path, &v).unwrap();
        let back = load(&path).unwrap();
        std::fs::remove_file(path).unwrap();
        assert!(back[0][6][0].is_nan());
        let p = fit::locate(&rig, &back).unwrap();
        assert!((translation(pose) - translation(p)).norm() < 0.001);
        v[0][1][0] += 6.;
        assert!((fit::rms(&rig, pose, &v)[0] - 1.).abs() < 1e-8);
        v[0][0][0] = 1.;
        assert!(fit::check(&v).is_err());
    }
    #[test]
    fn reject_poor_masks() {
        let mut v = synthetic::samples(0.).remove(0);
        for i in [11, 25] {
            v[2][i] = [f64::NAN; 2];
        }
        assert!(fit::check(&v).is_err());
        let mut v = synthetic::samples(0.).remove(0);
        for (k, c) in v.iter_mut().enumerate() {
            c[k * 8..k * 8 + 8].fill([f64::NAN; 2]);
        }
        assert!(fit::check(&v).is_err());
        let mut v = synthetic::samples(0.).remove(0);
        for i in [0, 1, 2, 7, 8, 9, 10] {
            v[1][i] = [f64::NAN; 2];
        }
        assert!(fit::check(&v).is_err());
    }
    #[test]
    fn truncated_ids_cannot_be_calibration_input() {
        let r = synthetic::reference();
        let p = synthetic::poses()[4];
        let mut views = r.predict(p);
        let mut hints = [depthlab_core::board::Hint::default(); 3];
        for k in 0..3 {
            views[k].truncate(32);
            for (i, &[x, y]) in views[k].iter().enumerate() {
                hints[k].measured[i] = Some([x, y - f64::from(k != 2)]);
            }
        }
        let tracked = fit::preview_pose(&r, &hints).unwrap();
        assert!((translation(p) - translation(tracked)).norm() < 0.01);
        assert!(fit::locate(&r, &views).is_err());
        assert!(fit::preview_pose(&r, &[Default::default(); 3]).is_none());
    }
    #[test]
    fn flat_and_missing_rejected() {
        let r = synthetic::reference();
        let mut v = synthetic::samples(0.);
        let same = vec![v[0].clone(); 15];
        assert!(fit::solve(&r, &same).is_err());
        v[4][2].remove(0);
        assert!(fit::solve(&r, &v).is_err());
        assert!(fit::solve(&r, &v[..3]).is_err());
    }
    #[test]
    fn flexible_rings() {
        let mut g = guide::Progress::default();
        for (z, x, y) in [
            (367.7_f64, 1.0_f64, 4.4_f64),
            (429.3, -2.2, -7.7),
            (332., 0., 0.),
        ] {
            let p = [x.to_radians(), (y - 5.).to_radians(), 0., 0., 0., z];
            assert_eq!(g.hint(p), None);
            g.saved.push(p);
            assert!(g.hint(p).is_some());
        }
        assert_eq!(g.remaining(0).count(), 0);
        assert!(g.hint([0., 0., 0., 0., 0., 375.]).is_some());
    }
    #[test]
    fn loose_pose_coverage() {
        let mut g = guide::Progress::default();
        let r = synthetic::reference();
        let mut views = vec![];
        for pass in 0..5 {
            for j in [1, 2, 0] {
                let mut p = synthetic::poses()[pass * 3 + j];
                p[2] = 0.;
                p[0] *= 0.8;
                p[1] = p[1] * 0.8 - 5f64.to_radians();
                p[5] += [7., -18., 16.][j];
                assert_eq!(g.hint(p), None);
                g.saved.push(p);
                views.push(r.predict(p));
            }
        }
        fit::solve(&synthetic::seed(), &views).unwrap();
    }
}
