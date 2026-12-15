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
pub const BANDS: [(f64, f64); 3] = [(347., 408.), (408., 500.), (285., 347.)];
fn band(z: f64) -> usize {
    if z < 347. {
        2
    } else if z < 408. {
        0
    } else {
        1
    }
}
#[derive(Default)]
pub struct Progress {
    pub saved: Vec<Pose>,
}
impl Progress {
    pub fn bands(k: usize) -> [(f64, f64); 3] {
        if k == 0 {
            BANDS
        } else {
            [(333., 423.), (390., 500.), (285., 365.)]
        }
    }
    fn choose(k: usize, z: f64, used: [bool; 3]) -> Option<usize> {
        let ranges = Self::bands(k);
        (0..3)
            .filter(|&i| {
                !used[i]
                    && if k == 0 {
                        band(z) == i
                    } else {
                        z >= ranges[i].0 && z <= ranges[i].1
                    }
            })
            .min_by(|&i, &j| (DEPTH[i] - z).abs().total_cmp(&(DEPTH[j] - z).abs()))
    }
    pub fn filled(&self, k: usize) -> [bool; 3] {
        let mut used = [false; 3];
        for (i, &p) in self.saved.iter().enumerate() {
            let sector = if i < 3 { 0 } else { self.sector(p) };
            if sector == k
                && let Some(b) = Self::choose(k, p[5], used)
            {
                used[b] = true;
            }
        }
        used
    }
    pub fn remaining(&self, k: usize) -> impl Iterator<Item = usize> {
        let used = self.filled(k);
        (0..3).filter(move |&i| !used[i])
    }
    pub fn reference(&self) -> [f64; 2] {
        if self.saved.len() < 3 {
            return [0.; 2];
        }
        std::array::from_fn(|k| {
            let mut a = [0, 1, 2].map(|i| relative_tilt(self.saved[i])[k]);
            a.sort_by(f64::total_cmp);
            a[1]
        })
    }
    pub fn offset(&self, p: Pose) -> [f64; 2] {
        let [u, v] = self.reference();
        let [x, y] = relative_tilt(p);
        [x - u, y - v]
    }
    pub fn sector(&self, p: Pose) -> usize {
        let [x, y] = self.offset(p);
        if x.abs().max(y.abs()) < 6. {
            0
        } else if x.abs() >= y.abs() {
            if x < 0. { 1 } else { 2 }
        } else if y > 0. {
            3
        } else {
            4
        }
    }
    pub fn counts(&self) -> [usize; 5] {
        let mut c = [0; 5];
        c[0] = self.saved.len().min(3);
        for &p in self.saved.iter().skip(3) {
            c[self.sector(p)] += 1;
        }
        c
    }
    pub fn next(&self) -> usize {
        let counts = self.counts();
        [0, 1, 3, 2, 4]
            .into_iter()
            .find(|&k| counts[k] < 3)
            .unwrap_or(0)
    }
    pub fn hint(&self, p: Pose) -> Option<String> {
        if self.saved.len() >= 15 {
            return Some("Complete".into());
        }
        if p.iter().any(|v| !v.is_finite()) {
            return Some("Center the board".into());
        }
        if p[5] < 285. {
            return Some("Move farther away".into());
        }
        if p[5] > 500. {
            return Some("Move closer".into());
        }
        let [x, y] = self.offset(p);
        if self.saved.len() < 3 {
            if x.abs().max(y.abs()) > 14. {
                return Some("Start nearly square to the board".into());
            }
        } else {
            if x.abs().max(y.abs()) > 28. {
                return Some("Ease the tilt back".into());
            }
            let k = self.sector(p);
            if self.counts()[k] >= 3 {
                return Some(format!(
                    "Tilt toward any teal arm   ·   try {}",
                    PASSES[self.next()]
                ));
            }
        }
        let k = if self.saved.len() < 3 {
            0
        } else {
            self.sector(p)
        };
        let close = self.saved.iter().enumerate().any(|(i, &q)| {
            let sector = if i < 3 { 0 } else { self.sector(q) };
            sector == k && (p[5] - q[5]).abs() < if k == 0 { 12. } else { 20. }
        });
        if close || Self::choose(k, p[5], self.filled(k)).is_none() {
            let z = DEPTH[self
                .remaining(k)
                .min_by(|&i, &j| (DEPTH[i] - p[5]).abs().total_cmp(&(DEPTH[j] - p[5]).abs()))
                .unwrap()];
            return Some(
                if z > p[5] {
                    "Back away slowly"
                } else {
                    "Move slowly closer"
                }
                .into(),
            );
        }
        None
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn independent_quadrant_rings() {
        let mut g = Progress::default();
        for z in [330., 375., 420.] {
            g.saved.push([0., -5f64.to_radians(), 0., 0., 0., z]);
        }
        for k in [4, 2, 1, 3] {
            let [x, y] = angles(k);
            for z in [405., 376., 342.] {
                let factor = 1.55;
                let p = [
                    (x * factor).to_radians(),
                    (y * factor - 5.).to_radians(),
                    0.,
                    0.,
                    0.,
                    z,
                ];
                assert_eq!(g.hint(p), None);
                g.saved.push(p);
                assert!(g.hint(p).is_some());
            }
        }
        assert_eq!(g.counts(), [3; 5]);
        let r = synthetic::reference();
        let v: Vec<_> = g.saved.iter().map(|&p| r.predict(p)).collect();
        fit::solve_with_policy(&r, &v, true).unwrap();
    }
}
