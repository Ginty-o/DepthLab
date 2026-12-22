//! Frame-to-keyframe registration in rectified left-camera coordinates.
use super::{F, H, Model, Point, W};
use nalgebra::{Isometry3, SMatrix, SVector, Vector3};
pub mod closure;
pub mod graph;
pub mod landmarks;
mod lighting;
#[cfg(test)]
mod markerless_tests;
/// Preserved by Studio recipes. Legacy replays keep their original solver.
#[derive(Default, Clone, Copy, PartialEq, Eq, Debug)]
pub enum Recovery {
    #[default]
    Standard,
    Sparse,
    Adaptive,
    Map,
    Guarded,
}
impl Recovery {
    fn adaptive(self) -> bool {
        matches!(self, Self::Adaptive | Self::Map | Self::Guarded)
    }
    pub fn uses_map(self) -> bool {
        matches!(self, Self::Map | Self::Guarded)
    }
    pub fn enabled(self) -> bool {
        self != Self::Standard
    }
}
mod model;
mod natural;
pub mod room;
pub use natural::evidence::{Assessment, Observation};
type V = Vector3<f32>;
pub type Pose = Isometry3<f32>;
const N: usize = W * H / 2;
fn project(p: V) -> Option<usize> {
    if p.z <= 0. {
        return None;
    }
    let x = (F as f32 * p.x / p.z + 384.).round() as i32;
    let y = (F as f32 * p.y / p.z * 0.5 + 158.).round() as i32;
    ((0..W as i32).contains(&x) && (0..H as i32 / 2).contains(&y))
        .then(|| y as usize * W + x as usize)
}
// A translation proposal only. Occlusion can move the center even when the
// camera stays fixed, so verify against an independent sample after ICP.
fn center(points: &[V]) -> V {
    points.iter().copied().sum::<V>() / points.len().max(1) as f32
}
// Eigenvalue ratio of the point-to-plane translation block. Axis is camera-local.
fn constraint(normals: &[V]) -> (f32, usize) {
    let mut h = nalgebra::Matrix3::<f32>::zeros();
    for n in normals.iter().step_by(7) {
        h += n * n.transpose();
    }
    if h.trace() < 30. {
        return (0., 0);
    }
    let eig = h.symmetric_eigen();
    let i = eig.eigenvalues.imin();
    (
        eig.eigenvalues[i].max(0.) / eig.eigenvalues.max(),
        eig.eigenvectors.column(i).iamax(),
    )
}
#[derive(Clone, Copy, PartialEq)]
enum FitWindow {
    Standard,
    RoomRetry,
    RoomSparse,
    RoomMotion,
    RoomVisual,
}
// The extra Room attempt uses a larger independent sample for sparse clouds.
fn held_out_ray(window: FitWindow, index: usize) -> bool {
    if window == FitWindow::RoomSparse {
        index % 4 == 2
    } else {
        index % 17 == 8
    }
}

#[derive(Clone)]
struct Reference {
    center: V,
    constraint: (f32, usize),
    grid: Vec<V>,
    normals: Vec<V>,
    world: Pose,
}
impl Reference {
    fn new(points: &[V], world: Pose) -> Self {
        Self::build(points, world, false)
    }
    fn build(points: &[V], world: Pose, dense: bool) -> Self {
        let mut grid = vec![V::zeros(); N];
        let mut normals = grid.clone();
        for &p in points {
            if let Some(i) = project(p) {
                grid[i] = p
            }
        }
        for i in 2 * W..N - 2 * W {
            let p = grid[i];
            if p.z == 0. || i % W < 4 || i % W >= W - 4 {
                continue;
            }
            let [a, b, c, d] =
                if dense && (7..W - 7).contains(&(i % W)) && (4 * W..N - 4 * W).contains(&i) {
                    // Vary the normal baseline within a connected depth layer. Do not fill missing centers.
                    [-1, 1, -(W as isize), W as isize].map(|step| {
                        let offsets = if step.abs() == 1 {
                            [5, 4, 6, 3, 2]
                        } else {
                            [3, 2, 4, 1, 1]
                        };
                        offsets
                            .into_iter()
                            .map(|k| grid[i.wrapping_add_signed(k * step)])
                            .find(|q| (q - p).norm_squared() < (p.z * 0.018).powi(2))
                            .unwrap_or_default()
                    })
                } else {
                    [grid[i - 4], grid[i + 4], grid[i - W * 2], grid[i + W * 2]]
                };
            if [a, b, c, d]
                .iter()
                .all(|q| (q - p).norm_squared() < (p.z * 0.018).powi(2))
            {
                normals[i] = (b - a)
                    .cross(&(d - c))
                    .try_normalize(0.001)
                    .unwrap_or_default();
            }
        }
        Self {
            center: center(points),
            constraint: constraint(&normals),
            grid,
            normals,
            world,
        }
    }
    fn recover_offset(&self, points: &[V], mean: V) -> Option<(Pose, usize, f32)> {
        let shift = self.center - mean;
        if !(6.0..=45.0).contains(&shift.norm()) {
            return None;
        }
        let (p, n, e) = self.align(points, Pose::new(shift, V::zeros()))?;
        if e > 0.48
            || n * 17 * 2 < points.len()
            || p.rotation.angle() > 0.08
            || p.translation.vector.norm() > 45.
            || (p.translation.vector - shift).norm() > 8.
        {
            return None;
        }
        self.validate(points, p, n, e)
    }
    // Revisit a viewpoint after the recent local window has moved on.
    // Rank coarse rotated depth images on a sparse subset before one ICP solve.
    fn revisit(&self, points: &[V], mean: V) -> Option<(Pose, usize, f32)> {
        if (self.center - mean).norm() > 100. {
            return None;
        }
        let mut best = (0, Pose::identity());
        for x in [-0.16, 0., 0.16] {
            for y in [-0.16, 0., 0.16] {
                for z in [-0.16, 0., 0.16] {
                    let mut p = Pose::new(V::zeros(), V::new(x, y, z));
                    p.translation.vector = self.center - p * mean;
                    let score = points
                        .iter()
                        .step_by(173)
                        .filter(|&&s| {
                            let q = p * s + p.translation.vector;
                            project(q).is_some_and(|i| (self.grid[i].z - q.z).abs() < 3.)
                        })
                        .count();
                    if score > best.0 {
                        best = (score, p);
                    }
                }
            }
        }
        if best.0 * 173 * 3 < points.len() {
            return None;
        }
        let (p, n, e) = self.align(points, best.1)?;
        if n * 17 * 3 < points.len()
            || e > 0.65
            || p.translation.vector.norm() > 130.
            || p.rotation.angle() > 0.34
        {
            return None;
        }
        self.validate(points, p, n, e)
    }
    fn validate(&self, points: &[V], p: Pose, n: usize, e: f32) -> Option<(Pose, usize, f32)> {
        // Keep every validation ray separate from the 17-stride fit.
        let mut tested = 0;
        let mut good = 0;
        let mut occupied = 0u16;
        for &s in points.iter().skip(8).step_by(17) {
            tested += 1;
            let q = p * s + p.translation.vector;
            if let Some(i) = project(q)
                && self.grid[i].z > 0.
                && (q.z - self.grid[i].z).abs() < 1.5
            {
                good += 1;
                occupied |= 1 << ((i % W) * 4 / W + (i / W) * 4 / (H / 2) * 4);
            }
        }
        (good * 5 >= tested * 3 && occupied.count_ones() >= 4).then_some((self.world * p, n, e))
    }
    // Validate against rays outside the normal-equation subsample.
    // Count occlusions separately from missing pixels in the reference.
    fn agrees(&self, src: &[V], pose: Pose) -> bool {
        self.held_out(src, pose, 40, 50, 3)
    }
    // When distant surfaces raise the fit residual, require stronger independent
    // depth agreement and a close inertial prediction before using the pose.
    fn corroborates(&self, src: &[V], pose: Pose) -> bool {
        self.held_out(src, pose, 80, 70, 5)
    }
    fn held_out(
        &self,
        src: &[V],
        pose: Pose,
        minimum: usize,
        percent: usize,
        regions: u32,
    ) -> bool {
        let mut compared = 0;
        let mut consistent = 0;
        let mut tiles = 0u16;
        for &v in src
            .iter()
            .skip(8)
            .step_by(if src.len() < 22000 { 17 } else { 34 })
        {
            let q = pose * v + pose.translation.vector;
            let Some(i) = project(q) else { continue };
            let depth = self.grid[i].z;
            if depth <= 0. {
                continue;
            }
            compared += 1;
            if (depth - q.z).abs() < 2. {
                consistent += 1;
                tiles |= 1 << ((i % W) * 4 / W + (i / W) * 4 / (H / 2) * 4);
            }
        }
        consistent >= minimum
            && consistent * 100 >= compared * percent
            && tiles.count_ones() >= regions
    }
    fn align(&self, src: &[V], pose: Pose) -> Option<(Pose, usize, f32)> {
        self.align_prior(src, pose, false, false)
    }
    fn align_prior(
        &self,
        src: &[V],
        pose: Pose,
        inertial: bool,
        neighbors: bool,
    ) -> Option<(Pose, usize, f32)> {
        self.fit(src, pose, inertial, neighbors, false)
    }
    fn fit(
        &self,
        src: &[V],
        pose: Pose,
        inertial: bool,
        neighbors: bool,
        robust: bool,
    ) -> Option<(Pose, usize, f32)> {
        self.fit_window(src, pose, inertial, neighbors, robust, FitWindow::Standard)
    }
    fn fit_window(
        &self,
        src: &[V],
        mut pose: Pose,
        inertial: bool,
        neighbors: bool,
        robust: bool,
        window: FitWindow,
    ) -> Option<(Pose, usize, f32)> {
        let mut quality = None;
        let seed = pose;
        // Left/right depth silhouettes constrain sliding along planar faces.
        // Keep normal-only conditioning for rejecting featureless planes.
        let mut edges = Vec::new();
        for (idx, pair) in src.windows(2).enumerate() {
            if (pair[1].x / pair[1].z - pair[0].x / pair[0].z) * 660. > 12. {
                for (p, dir) in [(pair[0], 1isize), (pair[1], -1)] {
                    // A validation ray must not be a silhouette constraint either.
                    if robust && held_out_ray(window, idx + usize::from(dir < 0)) {
                        continue;
                    }
                    if p.z < 420. && project(p).is_some_and(|j| (24..W - 24).contains(&(j % W))) {
                        edges.push((p, dir));
                    }
                }
            }
        }
        for iter in 0..10 {
            let mut h = SMatrix::<f64, 6, 6>::zeros();
            let mut rhs = SVector::<f64, 6>::zeros();
            let mut error = 0.;
            let mut count = 0;
            let gate = if iter < 4 {
                10.
            } else if iter >= 7 && matches!(window, FitWindow::RoomRetry | FitWindow::RoomSparse) {
                2.1
            } else {
                3.
            };
            // For sparse views retain the same disjoint validation rays (8 mod 17).
            let stride = if window == FitWindow::RoomSparse || (inertial && src.len() < 9000) {
                1
            } else if inertial && src.len() < 22000 {
                3
            } else if robust && inertial {
                7
            } else {
                17
            };
            for (k, &s) in src.iter().step_by(stride).enumerate() {
                if stride != 17 && held_out_ray(window, k * stride) {
                    continue;
                }
                let p = pose * s + pose.translation.vector;
                let Some(i) = project(p) else { continue };
                let i = if neighbors
                    && inertial
                    && (src.len() < 22000 || robust)
                    && self.normals[i].norm_squared() < 0.9
                    && i > W
                    && i < N - W
                    && (1..W - 1).contains(&(i % W))
                {
                    // Nearest tangent on the same depth layer. Held-out tests still require the exact ray.
                    [i - 1, i + 1, i - W, i + W]
                        .into_iter()
                        .filter(|&j| {
                            self.normals[j].norm_squared() > 0.9
                                && (self.grid[j].z - p.z).abs() < 1.5
                        })
                        .min_by(|&a, &b| {
                            (self.grid[a] - p)
                                .norm_squared()
                                .total_cmp(&(self.grid[b] - p).norm_squared())
                        })
                        .unwrap_or(i)
                } else {
                    i
                };
                let n = self.normals[i];
                if n.norm_squared() < 0.9 {
                    continue;
                }
                let d = p - self.grid[i];
                if d.norm_squared() > gate * gate {
                    continue;
                }
                let r = d.dot(&n);
                let a = p.cross(&n) / 300.;
                let j = SVector::<f32, 6>::new(a.x, a.y, a.z, n.x, n.y, n.z).cast::<f64>();
                // Bound inverse-variance weighting so distant geometry still constrains pose.
                let w =
                    (300. / p.z as f64).clamp(0.5, 1.5).powi(4) / (1. + (r as f64 / 0.6).powi(2));
                h += j * j.transpose() * w;
                rhs -= j * (r as f64 * w);
                count += 1;
                error += r * r;
            }
            if count < 100 || count * stride * 10 < src.len() {
                return None;
            }
            let rms = (error / count as f32).sqrt();
            if iter == 9 {
                let vals = h.symmetric_eigen().eigenvalues;
                // The Room retry checks every held-out ray against its
                // disparity uncertainty in room_fit before returning a pose.
                if rms > 1.1
                    || vals.min() < vals.max() * 0.00001
                    || (matches!(
                        window,
                        FitWindow::Standard | FitWindow::RoomMotion | FitWindow::RoomVisual
                    ) && !self.agrees(src, pose))
                {
                    return None;
                }
                quality = Some((pose, count, rms));
                break;
            }
            for &(s, dir) in edges.iter().step_by(2).take(600) {
                let p = pose * s + pose.translation.vector;
                let Some(i) = project(p) else { continue };
                if !(26..W - 26).contains(&(i % W)) {
                    continue;
                }
                let near = |j: usize| (self.grid[j].z - p.z).abs() < 5.;
                let Some(j) = (0..=16isize)
                    .flat_map(|d| [i.wrapping_add_signed(d), i.wrapping_add_signed(-d)])
                    .find(|&j| {
                        near(j)
                            && near(j.wrapping_add_signed(-dir * 4))
                            && [1, 2, 4, 8]
                                .iter()
                                .all(|k| !near(j.wrapping_add_signed(dir * k)))
                    })
                else {
                    continue;
                };
                let q = self.grid[j];
                let n = V::new(1., 0., -q.x / q.z);
                let a = p.cross(&n) / 300.;
                let residual = (p - q).dot(&n) as f64;
                let j = SVector::<f32, 6>::new(a.x, a.y, a.z, n.x, n.y, n.z).cast::<f64>();
                let w = 0.04 / (1. + (residual / 1.5).powi(2));
                h += j * j.transpose() * w;
                rhs -= j * (w * residual);
            }
            let prior = seed * pose.inverse();
            let a = prior.rotation.scaled_axis() * 300.;
            let t = prior.translation.vector;
            let pull = SVector::<f32, 6>::new(a.x, a.y, a.z, t.x, t.y, t.z).cast::<f64>();
            if inertial {
                for i in 0..3 {
                    let w = count as f64
                        * if window == FitWindow::RoomVisual {
                            0.55
                        } else if matches!(window, FitWindow::RoomMotion | FitWindow::RoomSparse) {
                            0.12
                        } else {
                            0.004
                        };
                    h[(i, i)] += w;
                    rhs[i] += w * pull[i];
                }
            }
            let weight = count as f64
                * if window == FitWindow::RoomVisual {
                    0.035
                } else if matches!(window, FitWindow::RoomMotion | FitWindow::RoomSparse) {
                    0.002
                } else {
                    0.00015
                };
            rhs += pull * weight;
            h += SMatrix::identity() * weight;
            let x = h.cholesky()?.solve(&rhs).cast::<f32>();
            let rot = V::new(x[0], x[1], x[2]) / 300.;
            let t = V::new(x[3], x[4], x[5]);
            if !x.iter().all(|v| v.is_finite()) || rot.norm() > 0.08 || t.norm() > 20. {
                return None;
            }
            pose = Pose::new(t, rot) * pose;
            pose.rotation.renormalize();
        }
        quality
    }
}
#[derive(Default, Clone)]
pub struct Tracker {
    room_baseline: Option<f32>,
    room_motion: Option<Pose>,
    room_consensus: bool,
    atlas: natural::Atlas,
    evidence: natural::evidence::Guard,
    restarting: bool,
    recent: Vec<V>,
    pub recovery: Recovery,
    light: lighting::Lighting,
    tentative: Option<(Pose, Pose)>,
    reference: Option<Reference>,
    origin: Option<std::sync::Arc<Reference>>,
    last: Pose,
    step: Option<Pose>,
    pub bridged: usize,
    pub reverse_matches: usize,
    bank: std::collections::VecDeque<Reference>,
    pub relocalizations: usize,
    pub offset_recoveries: usize,
    pub predictions: usize,
    pub model_updates: usize,
    pub failures: usize,

    pub accepted: usize,
    pub lost: usize,
}
pub struct Fix {
    pub pose: Pose,
    pub support: usize,
    pub rms: f32,
}
mod coverage;
pub use coverage::Coverage;
pub fn rectified(m: &Model, points: &[Point]) -> Vec<V> {
    let a = m.axes.transpose().cast::<f32>();
    points.iter().map(|p| a * V::from(p.xyz)).collect()
}
impl Tracker {
    /// Return relative translation support and the closest camera axis to its weakest direction.
    pub fn constraint(&self) -> (f32, usize) {
        self.reference.as_ref().map_or((0., 0), |r| r.constraint)
    }
    /// Retain spatial references but never coast across an operator pause.
    pub fn new_take(&mut self) {
        self.light = Default::default();
        self.atlas.reset_heading();
        self.evidence.break_chain();
        self.restarting = self.accepted > 0;
        self.step = None;
        self.tentative = None;
        self.recent.clear();
        self.failures = 0;
    }
    pub fn update(&mut self, points: &[V]) -> Option<Fix> {
        self.guided(points, None, [0.; 3])
    }
    /// Apply the measured marker correction to the same frame as the geometry solve.
    pub fn anchor(
        &mut self,
        cloud: &[V],
        fix: Option<Fix>,
        estimate: &crate::hybrid::Estimate,
    ) -> Option<Fix> {
        let Some(obs) = estimate.obs.as_ref().filter(|_| cloud.len() >= 4000) else {
            return fix;
        };
        let p = obs.pose;
        if let Some(mut f) = fix {
            if let Some(r) = self.reference.as_mut()
                && r.world == f.pose
            {
                r.world = p;
            }
            self.step = self.step.map(|s| s * f.pose.inverse() * p);
            self.recent.clear();
            self.last = p;
            f.pose = p;
            return Some(f);
        }
        if self.failures == 0 {
            return None;
        }
        if self.accepted == 0 {
            if estimate.count < 6
                || p.translation.vector.norm() > 0.001
                || p.rotation.angle() > 0.001
            {
                return None;
            }
            self.origin = Some(std::sync::Arc::new(Reference::new(cloud, p)));
        }
        if let Some(old) = self.reference.replace(Reference::new(cloud, p)) {
            if self.bank.len() == 6 {
                self.bank.pop_front();
            }
            self.bank.push_back(old);
        }
        self.step = None;
        self.recent.clear();
        self.last = p;
        self.accepted += 1;
        self.lost -= 1;
        self.failures = 0;
        self.relocalizations += 1;
        Some(Fix {
            pose: p,
            support: estimate.count,
            rms: estimate.rms,
        })
    }
    pub fn markerless(
        &mut self,
        points: &[V],
        model: Option<&crate::volume::Volume>,
        gyro: Option<[f32; 3]>,
    ) -> Option<Fix> {
        self.advance(points, model, gyro.unwrap_or_default(), gyro.is_some())
    }
    pub fn guided(
        &mut self,
        points: &[V],
        model: Option<&crate::volume::Volume>,
        rotation: [f32; 3],
    ) -> Option<Fix> {
        self.advance(points, model, rotation, false)
    }
    fn advance(
        &mut self,
        points: &[V],
        model: Option<&crate::volume::Volume>,
        rotation: [f32; 3],
        inertial: bool,
    ) -> Option<Fix> {
        self.tentative = None;
        let fix = if points.len() < 4000 {
            if inertial && self.room_baseline.is_some() && self.evidence.clock.wireless() {
                self.sparse_room_step(points, rotation)
            } else {
                None
            }
        } else {
            self.solve(points, model, rotation, inertial)
        };
        self.recent.clear();
        if inertial && fix.is_some() {
            self.recent.extend_from_slice(points);
        }
        if let Some(f) = &fix {
            self.step = if !self.restarting && self.accepted > 0 && self.failures == 0 {
                Some(self.last.inverse() * f.pose)
            } else {
                None
            };
            self.last = f.pose;
            self.restarting = false;
            self.accepted += 1;
            self.failures = 0
        } else {
            self.lost += 1;
            self.failures += 1
        }
        fix
    }
    fn solve(
        &mut self,
        points: &[V],
        model: Option<&crate::volume::Volume>,
        rotation: [f32; 3],
        inertial: bool,
    ) -> Option<Fix> {
        let Some(r) = &self.reference else {
            let adaptive = self.recovery.adaptive();
            // Keep the original bootstrap when it has enough support. Only
            // retry with variable normal baselines on a sparse initial view.
            // Neither solve may borrow rotational conditioning from the gyro.
            let mut r = Reference::new(points, Pose::identity());
            let (_, support, rms) = r.align(points, Pose::identity()).or_else(|| {
                if !adaptive {
                    return None;
                }
                r = Reference::build(points, Pose::identity(), true);
                r.fit(points, Pose::identity(), false, false, true)
            })?;
            self.origin = Some(std::sync::Arc::new(r.clone()));
            self.reference = Some(r);
            return Some(Fix {
                pose: Pose::identity(),
                support,
                rms,
            });
        };
        let seed = r.world.inverse() * self.last;
        let prior = V::from(rotation);
        let adaptive = self.recovery.adaptive();
        let gyro_ok =
            inertial && self.failures == 0 && prior.norm() < if adaptive { 0.14 } else { 0.08 };
        let predict = gyro_ok || (prior.norm() < 0.035 && prior.norm() > 0. && self.failures == 0);
        let guess = if predict {
            self.predictions += 1;
            // Keep the motion seed through the full accepted step range.
            // The geometric gates below still bound the measured displacement.
            let prediction_limit = if self.recovery.uses_map() { 14. } else { 10. };
            let shift = self
                .step
                .filter(|m| gyro_ok && m.translation.vector.norm() < prediction_limit)
                .map_or(V::zeros(), |m| m.translation.vector * 0.85);
            seed * self.room_motion.unwrap_or_else(|| Pose::new(shift, prior))
        } else {
            seed
        };
        let motion = gyro_ok && self.room_baseline.is_some() && self.evidence.clock.wireless();
        let bounded = |(p, _, _): &(Pose, usize, f32)| {
            let change = seed.inverse() * p;
            (!motion || (change.rotation.scaled_axis() - prior).norm() < 0.014)
                && change.translation.vector.norm() <= 14.
                && (change.rotation.angle() <= 0.06
                    || (adaptive
                        && gyro_ok
                        && (change.rotation.scaled_axis() - prior).norm() < 0.015))
        };
        let fit = r
            .fit_window(
                points,
                guess,
                gyro_ok,
                self.recovery.enabled(),
                adaptive && points.len() < 22000,
                if motion && self.room_motion.is_some() {
                    FitWindow::RoomVisual
                } else if motion {
                    FitWindow::RoomMotion
                } else {
                    FitWindow::Standard
                },
            )
            .filter(bounded)
            .or_else(|| {
                if adaptive && gyro_ok && points.len() >= 22000 {
                    return r
                        .fit(points, guess, true, true, true)
                        .filter(bounded)
                        .filter(|(p, _, rms)| {
                            let d = guess.inverse() * p;
                            *rms < 0.9
                                && d.rotation.angle() < 0.018
                                && d.translation.vector.norm() < 6.
                        });
                }
                None
            })
            .or_else(|| {
                if !gyro_ok {
                    return None;
                }
                r.align(points, seed).filter(bounded)
            });
        // Room depth scatter grows with distance. For a failed local fit,
        // tighten the last three iterations and require independent depth
        // support and a small correction to the inertial motion seed.
        let fit = fit.or_else(|| {
            if !gyro_ok || !adaptive {
                return None;
            }
            r.room_fit(points, guess, self.room_baseline?)
                .filter(bounded)
        });
        // If the keyframe no longer overlaps, validate against the most recent measured view.
        if fit.is_none() && gyro_ok && !self.recent.is_empty() {
            let last = Reference::build(&self.recent, self.last, true);
            let init = seed.inverse() * guess;
            if let Some(baseline) = self.room_baseline
                && self.evidence.clock.wireless()
                && let Some((delta, support, rms)) = last.sparse_room_fit(points, init, baseline)
                && delta.translation.vector.norm() < 14.
            {
                let pose = self.last * delta;
                self.reference = Some(Reference::build(points, pose, true));
                self.bridged += 1;
                return Some(Fix { pose, support, rms });
            }
            if let Some((delta, support, rms)) =
                last.fit(points, init, true, self.recovery.enabled(), adaptive)
            {
                let diff = init.inverse() * delta;
                if diff.translation.vector.norm() < 6.
                    && diff.rotation.angle() < 0.018
                    && (rms < 0.9
                        || (adaptive
                            && diff.rotation.angle() < 0.01
                            && diff.translation.vector.norm() < 3.
                            && last.corroborates(points, delta)))
                    && delta.translation.vector.norm() < 14.
                {
                    let pose = self.last * delta;
                    self.reference = Some(Reference::build(points, pose, true));
                    self.bridged += 1;
                    return Some(Fix { pose, support, rms });
                }
            }
        }
        // Immediately after a gain change a large new region may appear.
        // Instead of fitting the many new samples into holes in the old
        // reference, project the previous supported surface into this frame.
        if adaptive && gyro_ok && fit.is_none() && self.recent.len() >= 4000 {
            let mut current = Reference::build(points, Pose::identity(), true);
            let predicted = seed.inverse() * guess;
            if let Some((reverse, support, rms)) =
                current.fit(&self.recent, predicted.inverse(), true, true, true)
            {
                let delta = reverse.inverse();
                let correction = predicted.inverse() * delta;
                if correction.translation.vector.norm() < 5.
                    && correction.rotation.angle() < 0.015
                    && delta.translation.vector.norm() < 14.
                    && (rms < 0.95
                        || (correction.rotation.angle() < 0.01
                            && correction.translation.vector.norm() < 3.
                            && current.corroborates(&self.recent, reverse)))
                {
                    let pose = self.last * delta;
                    current.world = pose;
                    self.reference = Some(current);
                    self.reverse_matches += 1;
                    return Some(Fix { pose, support, rms });
                }
            }
        }
        // Bridge only short gaps with a measured, uninterrupted heading.
        // The integrated gyro supplies a seed, never a published pose.
        let fit = fit.or_else(|| {
            if !adaptive || !(1..=6).contains(&self.failures) || !inertial {
                return None;
            }
            let heading = self.atlas.heading?;
            let rot = self.last.rotation.inverse() * heading;
            if rot.angle() > 0.25 {
                return None;
            }
            let shift = self.step.map_or(V::zeros(), |s| {
                s.translation.vector * (self.failures + 1) as f32 * 0.72
            });
            if shift.norm() > 32. {
                return None;
            }
            let guess = seed * Pose::new(shift, rot.scaled_axis());
            let (p, n, e) = r.fit(points, guess, true, true, true).or_else(|| {
                if self.evidence.clock.wireless() {
                    r.sparse_room_fit(points, guess, self.room_baseline?)
                } else {
                    None
                }
            })?;
            let correction = guess.inverse() * p;
            if correction.rotation.angle() > 0.025
                || correction.translation.vector.norm() > 8.
                || e > 0.85
            {
                return None;
            }
            self.bridged += 1;
            Some((p, n, e))
        });
        // Extrapolate only to initialize ICP. Never integrate a prediction alone.
        let fit = fit.or_else(|| {
            if !(1..=5).contains(&self.failures) {
                return None;
            }
            let step = self.step?;
            // Dampen the last velocity over a gap. Abrupt motion often slows
            // before the subject becomes visible again.
            let step = Pose::new(
                step.translation.vector * 0.75,
                step.rotation.scaled_axis() * 0.75,
            );
            let mut extrapolated = seed;
            for _ in 0..=self.failures {
                extrapolated *= step;
            }
            let change = seed.inverse() * extrapolated;
            if change.translation.vector.norm() > 32. || change.rotation.angle() > 0.12 {
                return None;
            }
            let (pose, n, e) = r.align(points, extrapolated)?;
            let correction = extrapolated.inverse() * pose;
            if e > 1.0
                || n * 17 * 7 < points.len()
                || correction.translation.vector.norm() > 9.
                || correction.rotation.angle() > 0.04
            {
                return None;
            }
            self.bridged += 1;
            Some((pose, n, e))
        });
        let (mut pose, support, rms, refresh) = if let Some((local, n, e)) = fit {
            (
                r.world * local,
                n,
                e,
                local.translation.vector.norm() > if gyro_ok { 9. } else { 12. }
                    || local.rotation.angle() > if gyro_ok { 0.045 } else { 0.065 },
            )
        } else {
            // Local recovery only. Require substantial overlap and low residual.
            if !self.failures.is_multiple_of(3) {
                return None;
            }
            let best = self
                .bank
                .iter()
                .rev()
                .chain([r])
                .filter_map(|k| {
                    let (p, n, e) = k.align(points, Pose::identity())?;
                    (n * 17 * 3 > points.len()
                        && e < 0.55
                        && p.translation.vector.norm() < 12.
                        && p.rotation.angle() < 0.06)
                        .then_some((k.world * p, n, e))
                })
                .min_by(|a, b| a.2.total_cmp(&b.2));
            let best = if let Some(best) = best {
                best
            } else {
                let mean = center(points);
                // Limit fallback cost. Try the current view and one rotating anchor.
                let alternate = self.bank.get((self.failures / 3) % self.bank.len().max(1));
                let fix = r
                    .recover_offset(points, mean)
                    .or_else(|| alternate?.recover_offset(points, mean))
                    .or_else(|| {
                        if self.failures < 3 {
                            return None;
                        }
                        let candidate = match (self.failures / 3) % 3 {
                            1 => self.origin.as_deref()?,
                            2 => r,
                            _ => alternate?,
                        };
                        candidate.revisit(points, mean)
                    })?;
                self.offset_recoveries += 1;
                fix
            };
            self.relocalizations += 1;
            (best.0, best.1, best.2, true)
        };
        if self.heading_conflict(pose) {
            return None;
        }
        pose.rotation.renormalize();
        if refresh {
            let mut next = Reference::build(points, pose, inertial);
            if let Some(m) = model {
                let projected = m.predict(pose, points);
                if projected.len() * 2 >= points.len() {
                    let predicted = Reference::new(&projected, pose);
                    if let Some((delta, _, err)) = predicted.align(points, Pose::identity())
                        && delta.translation.vector.norm() < 1.5
                        && delta.rotation.angle() < 0.006
                        && err < 0.7
                    {
                        pose *= delta;
                        pose.rotation.renormalize();
                        next = Reference::new(points, pose);
                        self.model_updates += 1;
                    }
                }
            }
            if self.bank.len() == 6 {
                self.bank.pop_front();
            }
            self.bank.push_back(self.reference.replace(next)?);
        }
        Some(Fix { pose, support, rms })
    }
}
/// Fuse one visible surface per ray of the initial view. No extrapolation.
pub struct Surface {
    depth: Vec<f32>,
    weight: Vec<u32>,
    seen: Vec<usize>,
    frame: usize,
}
impl Default for Surface {
    fn default() -> Self {
        Self {
            depth: vec![0.; N],
            weight: vec![0; N],
            seen: vec![0; N],
            frame: 0,
        }
    }
}
impl Surface {
    pub fn add(&mut self, pose: Pose, points: &[V]) {
        self.frame += 1;
        for &v in points {
            let p = pose * v + pose.translation.vector;
            let Some(i) = project(p) else { continue };
            if self.seen[i] == self.frame {
                continue;
            }
            let z = &mut self.depth[i];
            let w = &mut self.weight[i];
            if *w > 0 && (*z - p.z).abs() > 2.5 {
                continue;
            }
            self.seen[i] = self.frame;
            *w += 1;
            *z += (p.z - *z) / (*w as f32);
        }
    }
    pub fn mesh(&self, m: &Model) -> Mesh {
        let mut index = vec![usize::MAX; N];
        let mut vertices = vec![];
        let mut faces = vec![];
        for (i, &z) in self.depth.iter().enumerate() {
            if self.weight[i] < (self.frame as u32).clamp(1, 3) {
                continue;
            }
            index[i] = vertices.len();
            let p =
                V::new((i % W) as f32 - 384., (i / W * 2) as f32 - 316., F as f32) * (z / F as f32);
            vertices.push(m.axes.cast::<f32>() * p);
        }
        for i in 0..N - W {
            if i % W == W - 1 {
                continue;
            }
            for tri in [[i, i + W, i + 1], [i + 1, i + W, i + W + 1]] {
                let ids = tri.map(|j| index[j]);
                if ids.contains(&usize::MAX) {
                    continue;
                }
                let [a, b, c] = ids.map(|j| vertices[j]);
                let limit = (self.depth[i + W] * 0.006).clamp(0.9, 3.);
                if (a - b).norm().max((a - c).norm()).max((b - c).norm()) < limit {
                    faces.push(ids)
                }
            }
        }
        Mesh { vertices, faces }.compact()
    }
}
pub struct Mesh {
    pub vertices: Vec<V>,
    pub faces: Vec<[usize; 3]>,
}
impl Mesh {
    pub(crate) fn compact(self) -> Self {
        self.compact_with(|_| {})
    }
    fn compact_with(mut self, mut keep: impl FnMut(usize)) -> Self {
        let mut remap = vec![usize::MAX; self.vertices.len()];
        let mut v = Vec::new();
        for i in self.faces.iter_mut().flatten() {
            if remap[*i] == usize::MAX {
                remap[*i] = v.len();
                keep(*i);
                v.push(self.vertices[*i])
            }
            *i = remap[*i];
        }
        self.vertices = v;
        self
    }
    /// Neighbouring cells can land on the same point after a long fusion.
    /// Check exactly the five-decimal PLY grid before counting components.
    /// Never smooth, displace or weld the remaining measurements.
    pub fn without_collapsed_faces(mut self) -> Self {
        let before = self.faces.len();
        self.discard_collapsed();
        if self.faces.len() == before {
            self
        } else {
            self.compact()
        }
    }
    fn discard_collapsed(&mut self) {
        self.faces.retain(|face| {
            let [a, b, c] =
                face.map(|i| self.vertices[i].map(|v| (f64::from(v) * 100_000.).round_ties_even()));
            (b - a).cross(&(c - a)).norm_squared() > 0.
        });
    }
    /// Filter once after joining slabs so components crossing a cut count as one.
    pub(crate) fn clean_supported(mut self, evidence: &[u8], minimum: usize) -> (Self, Vec<u8>) {
        self.discard_collapsed();
        let keep = self.component_filter(Some(minimum));
        self.faces.retain(keep);
        let mut support = Vec::with_capacity(evidence.len());
        let mesh = self.compact_with(|i| support.push(evidence[i]));
        (mesh, support)
    }
    /// Largest surface by triangle count. Keep the full scan separately.
    pub fn largest(&self) -> Self {
        self.components(None)
    }
    pub fn components(&self, minimum: Option<usize>) -> Self {
        let faces = self
            .faces
            .iter()
            .copied()
            .filter(self.component_filter(minimum))
            .collect();
        Self {
            vertices: self.vertices.clone(),
            faces,
        }
        .compact()
    }
    fn component_filter(&self, minimum: Option<usize>) -> impl FnMut(&[usize; 3]) -> bool + use<> {
        fn root(p: &mut [usize], mut i: usize) -> usize {
            while p[i] != i {
                p[i] = p[p[i]];
                i = p[i];
            }
            i
        }
        let mut parents: Vec<_> = (0..self.vertices.len()).collect();
        for &[a, b, c] in &self.faces {
            let k = root(&mut parents, a);
            for j in [b, c] {
                let q = root(&mut parents, j);
                parents[q] = k;
            }
        }
        let mut counts = vec![0usize; parents.len()];
        for t in &self.faces {
            counts[root(&mut parents, t[0])] += 1
        }
        let keep = counts
            .iter()
            .enumerate()
            .max_by_key(|(_, n)| *n)
            .map(|(i, _)| i);
        move |t| {
            let i = root(&mut parents, t[0]);
            minimum.map_or(Some(i) == keep, |n| counts[i] >= n)
        }
    }

    pub fn save(&self, path: &std::path::Path) -> super::Result<()> {
        use std::io::{BufWriter, Write};
        if self.faces.is_empty() {
            return Err("no connected surface".into());
        }
        let mut f = BufWriter::new(std::fs::File::create_new(path)?);
        writeln!(
            f,
            "ply\nformat ascii 1.0\ncomment DepthLab native left camera units\nelement vertex {}\nproperty float x\nproperty float y\nproperty float z\nelement face {}\nproperty list uchar int vertex_indices\nend_header",
            self.vertices.len(),
            self.faces.len()
        )?;
        for p in &self.vertices {
            writeln!(f, "{:.5} {:.5} {:.5}", p.x, p.y, p.z)?
        }
        for [a, b, c] in &self.faces {
            writeln!(f, "3 {a} {b} {c}")?
        }
        f.flush()?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn retain_thin_geometry_but_drop_faces_that_collapse_on_export() {
        let thin = V::new(0., 0.00001, 0.);
        let mesh = Mesh {
            vertices: vec![
                V::zeros(),
                V::x(),
                V::x() * 2.,
                V::zeros(),
                V::y() * 0.000004,
                thin,
            ],
            faces: vec![[0, 1, 2], [0, 1, 3], [0, 1, 4], [0, 1, 5]],
        }
        .without_collapsed_faces();
        assert_eq!(mesh.vertices, [V::zeros(), V::x(), thin]);
        assert_eq!(mesh.faces, [[0, 1, 2]]);
    }
    #[test]
    fn largest_surface_keeps_valid_indices() {
        let mesh = Mesh {
            vertices: vec![V::zeros(); 10],
            faces: vec![[8, 7, 6], [4, 2, 3], [2, 4, 5]],
        };
        let big = mesh.largest();
        assert_eq!(big.vertices.len(), 4);
        assert_eq!(big.faces, vec![[0, 1, 2], [1, 0, 3]]);
    }
    #[test]
    fn known_motion_loss_and_return() {
        let mut t = Tracker::default();
        let points: Vec<_> = (0..N)
            .filter(|i| (250..530).contains(&(i % W)) && (85..230).contains(&(i / W)))
            .map(|i| {
                let x = (i % W) as f32 - 384.;
                let y = (i / W * 2) as f32 - 316.;
                let z = 300. + 11. * (x / 42.).sin() + 9. * (y / 36.).cos();
                V::new(x, y, 660.) * (z / 660.)
            })
            .collect();
        let reference = Reference::new(&points, Pose::identity());
        assert!(reference.agrees(&points, Pose::identity()));
        // A locally perfect normal fit can disagree on every held-out ray.
        let mut impostor = points.clone();
        for v in impostor.iter_mut().skip(8).step_by(34) {
            *v *= 1.05;
        }
        assert!(!reference.agrees(&impostor, Pose::identity()));
        assert!(reference.align(&impostor, Pose::identity()).is_none());
        let mut revisit = Tracker::default();
        revisit.update(&points).unwrap();
        let yaw = Pose::new(V::new(5., 0., 3.), V::new(0., 0.16, 0.));
        let rotated: Vec<_> = points
            .iter()
            .map(|p| yaw.inverse() * (p - yaw.translation.vector))
            .collect();
        for _ in 0..3 {
            revisit.update(&[]);
        }
        let recovered = revisit.update(&rotated).unwrap();
        let delta = yaw.inverse() * recovered.pose;
        assert!(delta.rotation.angle() < 0.002 && delta.translation.vector.norm() < 0.4);
        let mut moving = Tracker::default();
        let along = |z: f32| {
            points
                .iter()
                .map(|p| p - V::new(0., 0., z))
                .collect::<Vec<_>>()
        };
        moving.update(&points).unwrap();
        moving.update(&along(6.)).unwrap();
        for _ in 0..3 {
            assert!(moving.update(&[]).is_none());
        }
        let moved = moving.update(&along(25.)).unwrap();
        assert_eq!(moving.bridged, 1);
        assert!((moved.pose.translation.vector.z - 25.).abs() < 0.25);
        moving.new_take();
        assert!(moving.step.is_none());
        let mut gap = Tracker::default();
        gap.update(&points).unwrap();
        for _ in 0..3 {
            assert!(gap.update(&[]).is_none());
        }
        let offset = V::new(14., -6., 23.);
        let moved: Vec<_> = points.iter().map(|p| p - offset).collect();
        let after = gap.update(&moved).unwrap();
        assert_eq!(gap.offset_recoveries, 1);
        assert!((after.pose.translation.vector - offset).norm() < 0.2);
        let mut unrelated = moved.clone();
        for (i, p) in unrelated.iter_mut().enumerate() {
            p.z += if i % 2 == 0 { 25. } else { -25. };
        }
        assert!(gap.update(&unrelated).is_none());
        let flat: Vec<_> = points.iter().map(|p| p * (300. / p.z)).collect();
        assert!(t.update(&flat).is_none());
        t.update(&points).unwrap();
        let truth = Pose::new(V::new(2., -1., 3.), V::new(0.006, -0.003, 0.009));
        let input: Vec<_> = points
            .iter()
            .map(|p| truth.inverse() * (p - truth.translation.vector))
            .collect();
        let fix = t.update(&input).unwrap();
        let err = truth.inverse() * fix.pose;
        assert!(
            err.translation.vector.norm() < 0.2 && err.rotation.angle() < 0.001,
            "{err:?}"
        );
        assert!(t.update(&[]).is_none());
        let shifted: Vec<_> = points.iter().map(|p| p + V::new(0., 0., 150.)).collect();
        assert!(t.update(&shifted).is_none());
        assert!(t.update(&points).unwrap().pose.translation.vector.norm() < 0.1);
        // Return to an older keyframe when the active reference has no overlap.
        t.bank.push_back(t.reference.take().unwrap());
        t.reference = Some(Reference::new(&shifted, Pose::identity()));
        let recovered = t.update(&points).unwrap();
        assert_eq!(t.relocalizations, 1);
        assert!(recovered.pose.translation.vector.norm() < 0.1);
    }
}

#[test]
fn constraint_reports_vertical_slip() {
    let mut normals = vec![V::z(); 1200];
    normals.extend(vec![V::x(); 600]);
    let (ratio, axis) = constraint(&normals);
    assert_eq!(axis, 1);
    assert!(ratio < 0.001);
    normals.extend(vec![V::y(); 400]);
    assert!(constraint(&normals).0 > 0.25);
}
