//! Short-lived stereo templates, independent of the depth solver and ellipse detector.
use super::*;
use crate::{H, W, gpu::Rectified};
#[derive(Default)]
pub(super) struct Bank(Vec<(u32, usize, [Patch; 2])>);

// Independently track corners in each camera. Re-triangulate only epipolar-consistent pairs.
pub(crate) struct StereoFlow(V, Patch, Patch);
impl StereoFlow {
    pub(crate) fn new(point: V, images: &Rectified, b: f32) -> Option<Self> {
        Some(Self(
            point,
            Patch::new(&images.0, project(point, 0.))?,
            Patch::new(&images.1, project(point, b))?,
        ))
    }
    pub(crate) fn follow(&self, images: &Rectified, b: f32, seed: Pose) -> Option<(V, V)> {
        let predicted = transform(seed.inverse(), self.0);
        let [x, y] = self.1.locate(&images.0, project(predicted, 0.))?;
        let [u, v] = self.2.locate(&images.1, project(predicted, b))?;
        let z = 660. * b / (x - u);
        if (y - v).abs() > 0.9 || !(120.0..900.).contains(&z) {
            return None;
        }
        let q = V::new(x - 384., (y + v) * 0.5 - 316., 660.) * (z / 660.);
        ((q - predicted).norm() < 9.).then_some((q, self.0))
    }
}
struct Patch {
    center: [f32; 2],
    data: [f32; 49],
}
fn project(p: V, b: f32) -> [f32; 2] {
    [384. + 660. * (p.x - b) / p.z, 316. + 660. * p.y / p.z]
}
fn valid([x, y]: [f32; 2]) -> bool {
    (24.0..W as f32 - 24.).contains(&x) && (24.0..H as f32 - 24.).contains(&y)
}
fn sample(a: &[f32], x: usize, y: usize) -> [f32; 49] {
    std::array::from_fn(|i| a[(y + 2 * (i / 7) - 6) * W + x + 2 * (i % 7) - 6])
}
impl Patch {
    fn new(a: &[f32], center: [f32; 2]) -> Option<Self> {
        if !valid(center) {
            return None;
        }
        let data = sample(a, center[0].round() as usize, center[1].round() as usize);
        let mean = data.iter().sum::<f32>() / 49.;
        (data.iter().map(|v| (v - mean).powi(2)).sum::<f32>() > 49. * 400.)
            .then_some(Self { center, data })
    }
    fn locate(&self, a: &[f32], xy: [f32; 2]) -> Option<[f32; 2]> {
        if !valid(xy) {
            return None;
        }
        let (u, v) = (xy[0].round() as usize, xy[1].round() as usize);
        let cost = |x, y| {
            sample(a, x, y)
                .iter()
                .zip(&self.data)
                .map(|(a, b)| (a - b).abs())
                .sum::<f32>()
        };
        let mut best = (f32::INFINITY, u, v);
        let mut grid = Vec::with_capacity(225);
        for y in (v - 14..=v + 14).step_by(2) {
            for x in (u - 14..=u + 14).step_by(2) {
                let e = cost(x, y);
                if e < best.0 {
                    best = (e, x, y)
                }
                grid.push((e, x, y));
            }
        }
        let (_, x, y) = best;
        for j in y - 1..=y + 1 {
            for i in x - 1..=x + 1 {
                let e = cost(i, j);
                if e < best.0 {
                    best = (e, i, j)
                }
            }
        }
        let (e, x, y) = best;
        if e > 49. * 30.
            || grid
                .iter()
                .any(|&(f, i, j)| f <= e * 1.5 + 50. && (i.abs_diff(x) > 4 || j.abs_diff(y) > 4))
        {
            return None;
        }
        let sub = |l: f32, r: f32| (0.5 * (l - r) / (l + r - 2. * e).max(1.)).clamp(-0.5, 0.5);
        let peak = [
            x as f32 + sub(cost(x - 1, y), cost(x + 1, y)),
            y as f32 + sub(cost(x, y - 1), cost(x, y + 1)),
        ];
        Some(std::array::from_fn(|i| {
            peak[i] + self.center[i] - self.center[i].round()
        }))
    }
}
impl Bank {
    pub fn remember(&mut self, t: u32, o: &Observation, images: &Rectified, b: f32, visual: bool) {
        self.0.retain(|(when, _, _)| t.wrapping_sub(*when) <= 1500);
        for &(i, d) in &o.matches {
            if let (Some(l), Some(r)) = (
                Patch::new(&images.0, project(d, 0.)),
                Patch::new(&images.1, project(d, b)),
            ) {
                // Keep up to three keyframes per identity. A patch-derived
                // observation cannot prolong its own lifetime.
                let when = if visual {
                    let Some((when, _, _)) = self.0.iter().rev().find(|(_, j, _)| *j == i) else {
                        continue;
                    };
                    *when
                } else {
                    t
                };
                if self.0.iter().filter(|(_, j, _)| *j == i).count() >= 3
                    && let Some(pos) = self.0.iter().position(|(_, j, _)| *j == i)
                {
                    self.0.remove(pos);
                }
                self.0.push((when, i, [l, r]));
            }
        }
    }
    pub fn measure(&self, t: u32, map: &[V], seed: Pose, images: &Rectified, b: f32) -> Vec<V> {
        self.0
            .iter()
            .filter_map(|(last, i, [l, r])| {
                if t.wrapping_sub(*last) > 1500 {
                    return None;
                }
                let d = transform(seed.inverse(), map[*i]);
                let [x, y] = l.locate(&images.0, project(d, 0.))?;
                let [u, v] = r.locate(&images.1, project(d, b))?;
                let z = 660. * b / (x - u);
                if (y - v).abs() > 0.9 || !(120.0..900.).contains(&z) {
                    return None;
                }
                let p = V::new(x - 384., (y + v) * 0.5 - 316., 660.) * (z / 660.);
                ((p - d).norm() < 9.).then_some(p)
            })
            .collect()
    }
}

// Triangulation uncertainty is mostly axial. Check reprojection in both
// cameras instead of letting a noisy disparity move an accepted ICP pose.
pub(super) fn validate(map: &[V], dots: &[V], pose: Pose, b: f32) -> Option<Vec<(usize, V)>> {
    let mut pairs = vec![];
    for &d in dots {
        let mut ids = map.iter().enumerate().filter(|(_, v)| {
            let x = transform(pose.inverse(), **v);
            if (x.z - d.z).abs() > 2.5 {
                return false;
            }
            [0., b].into_iter().all(|eye| {
                let [u, v] = project(x, eye);
                let [r, s] = project(d, eye);
                (u - r).powi(2) + (v - s).powi(2) < 2.25
            })
        });
        if let Some((i, _)) = ids.next()
            && ids.next().is_none()
            && !pairs.iter().any(|&(k, _)| k == i)
        {
            pairs.push((i, d))
        }
    }
    if pairs.len() < 3 || rms(map, &pairs, pose) > 1.3 {
        return None;
    }
    let p = joint(map, &pairs, None)?;
    if (p.inverse() * pose).rotation.angle() > 0.035 {
        return None;
    }
    Some(pairs)
}

#[test]
fn patch_motion_and_ambiguity() {
    let mut img = vec![0.; W * H];
    let draw = |a: &mut [f32], x: usize| {
        for i in 0..49 {
            a[(94 + 2 * (i / 7)) * W + x + 2 * (i % 7) - 6] = ((i * 47) % 233) as f32
        }
    };
    assert!(Patch::new(&img, [100., 100.]).is_none());
    draw(&mut img, 100);
    let p = Patch::new(&img, [100., 100.]).unwrap();
    img.fill(0.);
    draw(&mut img, 106);
    let [x, y] = p.locate(&img, [100., 100.]).unwrap();
    assert!((x - 106.).abs() < 0.1 && (y - 100.).abs() < 0.1);
    draw(&mut img, 90);
    assert!(p.locate(&img, [100., 100.]).is_none());
}
