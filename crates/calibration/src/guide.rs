use super::*;
// Positive rotation about native X brings the lower physical edge nearer.
// Positive rotation about native Y brings the left edge nearer.
pub const PASSES: [&str; 5] = [
    "Flat",
    "Top closer",
    "Bottom closer",
    "Left closer",
    "Right closer",
];
pub const DEPTH: [f64; 3] = [375., 430., 325.];
pub fn angles(pass: usize) -> [f64; 2] {
    [[0., 0.], [-8., 0.], [8., 0.], [0., 8.], [0., -8.]][pass]
}
pub fn tilt(p: Pose) -> [f64; 2] {
    let n = rotation(p) * Vector3::z();
    [(-n.y).atan2(n.z).to_degrees(), n.x.atan2(n.z).to_degrees()]
}

/// Reference the approximate bisector of the two monochrome optical axes.
pub fn relative_tilt(p: Pose) -> [f64; 2] {
    let [x, y] = tilt(p);
    [x, y + 5.]
}
pub const BAND: f64 = 22.;
#[derive(Default)]
pub struct Progress {
    pub saved: Vec<Pose>,
}
impl Progress {
    pub fn remaining(&self) -> impl Iterator<Item = usize> + '_ {
        let start = self.saved.len() / 3 * 3;
        (0..3).filter(move |&i| {
            !self.saved[start..]
                .iter()
                .any(|p| (p[5] - DEPTH[i]).abs() <= BAND)
        })
    }
    pub fn nearest(&self, z: f64) -> usize {
        self.remaining()
            .min_by(|&i, &j| (z - DEPTH[i]).abs().total_cmp(&(z - DEPTH[j]).abs()))
            .unwrap()
    }
    pub fn reference(&self) -> [f64; 2] {
        if self.saved.len() < 3 {
            return [0.; 2];
        }
        std::array::from_fn(|k| {
            let mut values = [0, 1, 2].map(|i| relative_tilt(self.saved[i])[k]);
            values.sort_by(f64::total_cmp);
            values[1]
        })
    }
    pub fn hint(&self, p: Pose) -> Option<String> {
        if self.saved.len() >= 15 {
            return Some("Complete".into());
        }
        let pass = self.saved.len() / 3;
        let [a, b] = angles(pass);
        let [x, y] = relative_tilt(p);
        let [u, v] = self.reference();
        if pass == 0 {
            if x.abs().max(y.abs()) > 12. {
                return Some("Face the board toward the scanner".into());
            }
        } else {
            let (along, cross) = if a != 0. {
                ((x - u) * a.signum(), y - v)
            } else {
                ((y - v) * b.signum(), x - u)
            };
            if along < 6. {
                return Some(if along < -3. {
                    "Reverse the tilt".into()
                } else {
                    "Tilt a little more".into()
                });
            }
            if along > 16. {
                return Some("Ease the tilt back slightly".into());
            }
            if cross.abs() > 8. {
                let edge = match (a != 0., cross > 0.) {
                    (true, true) => "right",
                    (true, false) => "left",
                    (false, true) => "top",
                    _ => "bottom",
                };
                return Some(format!("Bring the {edge} edge a little closer"));
            }
        }
        let dz = p[5] - DEPTH[self.nearest(p[5])];
        if dz.abs() > BAND {
            return Some(
                if dz > 0. {
                    "Move closer to a teal ring"
                } else {
                    "Move farther away to a teal ring"
                }
                .into(),
            );
        }
        if self.saved.iter().any(|q| {
            (q[5] - p[5]).abs() < 5. && (rotation(*q).inverse() * rotation(p)).angle() < 0.05
        }) {
            return Some("Change the tilt slightly for a distinct view".into());
        }
        None
    }
}
