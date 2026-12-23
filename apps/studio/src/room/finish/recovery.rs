//! Recover measured returns independently of TSDF surface extraction.
//! A cell can receive only one vote per temporal sample. Empty space,
//! single-frame scatter and thin streaks never become planes by filling.
use super::{Finish, V};
use depthlab_stereo::{Model, tracking::Pose};
use std::collections::HashMap;

type Key = [i32; 3];
#[derive(Default)]
struct Cell {
    sum: V,
    count: usize,
    last: Option<usize>,
}
impl Cell {
    fn add(&mut self, p: V, time: usize) {
        if self.last.is_some_and(|k| time.saturating_sub(k) < 4) {
            return;
        }
        self.last = Some(time);
        self.count += 1;
        self.sum += p;
    }
    fn mean(&self) -> Option<V> {
        (self.count >= 3).then(|| self.sum / self.count as f32)
    }
}
const CAP: usize = 1_200_000;
#[derive(Default)]
struct Grid(HashMap<Key, Cell>);
impl Grid {
    fn observe(&mut self, p: V, frame: usize, pitch: f32) {
        let k: Key = p.map(|x| (x / pitch).floor() as i32).into();
        self.0.entry(k).or_default().add(p, frame);
    }
    fn points(&self, pitch: f32) -> Vec<V> {
        let mut out = vec![];
        for (&[x, y, z], cell) in &self.0 {
            let Some(c) = cell.mean() else { continue };
            let mut a = V::zeros();
            let mut area = false;
            let mut count = 0;
            for i in x - 1..=x + 1 {
                for j in y - 1..=y + 1 {
                    for k in z - 1..=z + 1 {
                        if [i, j, k] == [x, y, z] {
                            continue;
                        }
                        let Some(p) = self.0.get(&[i, j, k]).and_then(Cell::mean) else {
                            continue;
                        };
                        let d = (p - c) / pitch;
                        if d.norm_squared() > 5. {
                            continue;
                        }
                        if a.norm_squared() < 0.36 {
                            a = d;
                        } else if a.cross(&d).norm_squared() > 0.20 {
                            area = true;
                        }
                        count += 1;
                    }
                }
            }
            if count >= 3 && area {
                out.push(c);
            }
        }
        // Hash order must not affect plane fitting or export.
        out.sort_unstable_by(|a, b| {
            a.x.total_cmp(&b.x)
                .then(a.y.total_cmp(&b.y))
                .then(a.z.total_cmp(&b.z))
        });
        out
    }
}
// Preserve the fine observations. Supplement only holes with independently
// repeated samples on a wider grid. No interpolation or plane snapping.
fn supplement(points: &mut Vec<V>, coarse: Vec<V>, pitch: f32) {
    let key = |p: &V| -> Key { p.map(|x| (x / pitch).floor() as i32).into() };
    let fine: std::collections::HashSet<Key> = points.iter().map(key).collect();
    for p in coarse {
        if points.len() >= CAP {
            break;
        }
        if !fine.contains(&key(&p)) {
            points.push(p);
        }
    }
}
impl Finish {
    pub(super) fn recover(&self, m: &Model) -> Vec<V> {
        if self.streamed > 0 || self.frames.len() < 9 {
            return vec![];
        }
        #[cfg(test)]
        if std::env::var_os("DEPTHLAB_COMPARE_IR").is_some() {
            let plain = self.repeated(m, false);
            crate::console::report!(
                "Room control before temporal IR {} repeated cells",
                plain.len()
            );
        }
        self.repeated(m, true)
    }
    fn repeated(&self, m: &Model, temporal: bool) -> Vec<V> {
        let stride = self.frames.len().div_ceil(4200);
        'retry: for pitch in [18., 30., 50.] {
            let mut grid = Grid::default();
            for (ordinal, f) in self.frames.iter().enumerate().step_by(stride) {
                let pose = f.fix.pose;
                for &p in f
                    .cloud
                    .iter()
                    .chain(if temporal { &f.weak[..] } else { &[] })
                {
                    let xyz = pose * p + pose.translation.vector;
                    if xyz.iter().all(|x| x.is_finite() && x.abs() < 100_000.) {
                        grid.observe(xyz, ordinal, pitch);
                        if grid.0.len() > CAP {
                            continue 'retry;
                        }
                    }
                }
            }
            let mut points = grid.points(pitch);
            crate::console::report!(
                "Room recovery {} cells at {} mm, {} repeated with spatial support",
                grid.0.len(),
                pitch,
                points.len()
            );
            drop(grid);
            if pitch < 40. && points.len() < CAP {
                let mut coarse = Grid::default();
                'outer: for (ordinal, f) in self.frames.iter().enumerate().step_by(stride) {
                    let pose = f.fix.pose;
                    for &p in f
                        .cloud
                        .iter()
                        .chain(if temporal { &f.weak[..] } else { &[] })
                    {
                        let xyz = pose * p + pose.translation.vector;
                        if xyz.iter().all(|x| x.is_finite() && x.abs() < 100_000.) {
                            coarse.observe(xyz, ordinal, 45.);
                            if coarse.0.len() > CAP {
                                coarse.0.clear();
                                break 'outer;
                            }
                        }
                    }
                }
                let n = points.len();
                supplement(&mut points, coarse.points(45.), 45.);
                crate::console::report!(
                    "Room sparse recovery {} additional repeated cells at 45 mm",
                    points.len() - n
                );
            }
            for p in &mut points {
                *p = V::from(m.native_eye(Pose::translation(p.x, p.y, p.z)));
            }
            return points;
        }
        vec![]
    }
}
#[test]
fn duplicate_views_streaks_and_voids_do_not_fill_a_floor() {
    let mut g = Grid::default();
    for time in [0, 1, 2, 4, 8] {
        for x in 0..12 {
            for z in 0..12 {
                if !(4..8).contains(&x) {
                    g.observe(V::new(x as f32, 0., z as f32), time, 1.);
                }
            }
            g.observe(V::new(x as f32, 6., 0.), time, 1.);
            for _ in 0..4 {
                g.observe(V::new(x as f32, 4., 0.), 0, 1.);
            }
        }
        if time < 8 {
            assert!(g.points(1.).is_empty())
        }
    }
    let p = g.points(1.);
    assert_eq!(p.len(), 96);
    assert!(p.iter().all(|v| v.y == 0. && (v.x < 4. || v.x >= 8.)));
}

#[test]
fn coarse_recovery_preserves_fine_points() {
    let mut fine = vec![V::x(), V::y()];
    supplement(
        &mut fine,
        vec![V::new(2., 2., 0.), V::new(100., 1., 1.)],
        45.,
    );
    assert_eq!(fine, vec![V::x(), V::y(), V::new(100., 1., 1.)]);
}
