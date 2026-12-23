//! Scale only the object-sized registration and display caches. Poses, raw
//! measurements, integration, project spacing and exported surfaces stay in mm.
use super::{Coverage, Fix, Model, Observation, Point, Pose, Tracker, V};
use nalgebra::Matrix3;

const SCALE: f32 = 8.;
pub const PITCHES: &[f32] = &[15., 20., 30.];

/// Admission to the Room solver only. The initial lock still needs 4k rays.
/// Local conditioning, gravity and map checks make the actual decision.
pub fn enough_rays(n: usize, wifi: bool, locked: bool, crop: bool) -> bool {
    n >= 4000 || (wifi && locked && n >= if crop { 200 } else { 850 })
}

pub mod graph;
mod overlap;
mod places;
pub mod structure;
pub mod temporal;
pub mod trajectory;
mod visual;
mod walls;
struct Anchor {
    at: u32,
    last: u32,
    pose: Pose,
    frame: visual::Frame,
    rotation: nalgebra::UnitQuaternion<f32>,
}

pub struct Registration {
    model: Model,
    seed: Option<(Box<Tracker>, u32, usize)>,
    history: overlap::History,
    pub flat: usize,
    anchor: Option<Anchor>,
    reserve: Option<Anchor>,
    pub up: Option<V>,
    walls: walls::Walls,
    places: places::Atlas,
    predicted: Option<(u32, u32, Pose)>,
    pub visual_frames: usize,
    pub visual_votes: usize,
    pub visual_bridges: usize,
}
impl Registration {
    pub fn new(m: &Model) -> Self {
        let mut texture = m.texture;
        texture.2 /= f64::from(SCALE);
        Self {
            model: Model {
                maps: Default::default(),
                axes: m.axes,
                right: m.right,
                lens: m.lens,
                texture,
                baseline: m.baseline / f64::from(SCALE),
            },
            seed: None,
            history: Default::default(),
            flat: 0,
            anchor: None,
            reserve: None,
            up: None,
            walls: Default::default(),
            places: Default::default(),
            predicted: None,
            visual_frames: 0,
            visual_votes: 0,
            visual_bridges: 0,
        }
    }
    pub fn constraints(&mut self) -> trajectory::Constraints {
        std::mem::take(&mut self.places.constraints)
    }
    pub fn corrections(&self) -> (usize, usize, usize, usize) {
        (
            self.walls.updates,
            self.places.returns,
            self.places.distant,
            self.places.recovered,
        )
    }
    /// Preserve inertial continuity, but never accept a view without depth.
    pub fn missing(&mut self, tracker: &mut Tracker, tick: u32, spin: Option<[f32; 3]>) {
        self.anchor = None;
        self.reserve = None;
        self.history.step(tick, spin, tracker.evidence.clock);
        self.history.failed();
        self.seed = None;
        tracker.missing(spin);
    }
    pub fn register(&mut self, tracker: &mut Tracker, o: Observation<'_>) -> Option<Fix> {
        self.places.tick = o.tick;
        let clock = tracker.evidence.clock;
        self.places.cropped = clock.cropped_room();
        self.walls.partial = self.places.cropped;
        self.history.step(o.tick, o.spin, clock);
        // The inertial prediction is a search center only. It cannot
        // publish a pose, author a landmark, or bridge missing measurements.
        self.predicted = self.predicted.and_then(|(start, last, mut pose)| {
            if !clock.consecutive(o.tick, last)
                || o.tick.wrapping_sub(start) > 60000
                || tracker.restarting
            {
                return None;
            }
            pose.rotation *= nalgebra::UnitQuaternion::from_scaled_axis(V::from(o.spin?));
            Some((start, o.tick, pose))
        });
        let frame = o
            .color
            .filter(|(t, _)| {
                clock.wireless() && (t.wrapping_sub(o.tick) as i32).unsigned_abs() <= 60
            })
            .and_then(|(_, y)| visual::Frame::new(o.model, y, o.cloud));
        self.visual_frames += usize::from(frame.is_some());
        if self.anchor.as_ref().is_some_and(|a| {
            tracker.restarting
                || !clock.consecutive(o.tick, a.last)
                || o.tick.wrapping_sub(a.at) > 10000
                || o.spin.is_none()
        }) {
            self.anchor = None;
        }
        let vote = if let (Some(anchor), Some(spin)) = (&mut self.anchor, o.spin) {
            anchor.rotation *= nalgebra::UnitQuaternion::from_scaled_axis(V::from(spin));
            let velocity = tracker
                .step
                .filter(|_| anchor.at == anchor.last)
                .map_or(V::zeros(), |s| s.translation.vector * SCALE * 0.75);
            anchor.last = o.tick;
            frame
                .as_ref()
                .and_then(|f| {
                    anchor
                        .frame
                        .track(o.model, f, anchor.rotation, velocity, o.cloud)
                        .or_else(|| {
                            anchor
                                .frame
                                .wide(o.model, f, anchor.rotation, velocity, o.cloud)
                        })
                })
                .map(|mut v| {
                    v.delta.translation.vector /= SCALE;
                    (anchor.pose * v.delta, v)
                })
        } else {
            None
        };
        // A different baseline can disambiguate a sparse or occluded pair.
        // Use only a recent confirmed anchor, with uninterrupted inertial coverage.
        let from_primary = vote.is_some();
        let vote = if let (Some(a), Some(s)) = (&mut self.reserve, o.spin)
            && !tracker.restarting
            && clock.consecutive(o.tick, a.last)
            && o.tick.wrapping_sub(a.at) <= 3200
        {
            a.last = o.tick;
            a.rotation *= nalgebra::UnitQuaternion::from_scaled_axis(V::from(s));
            vote.or_else(|| {
                let now = frame.as_ref()?;
                let mut v = a
                    .frame
                    .wide(o.model, now, a.rotation, V::zeros(), o.cloud)?;
                if v.links < 24 || v.support < 50 {
                    return None;
                }
                v.delta.translation.vector /= SCALE;
                Some((a.pose * v.delta, v))
            })
        } else {
            self.reserve = None;
            vote
        };
        self.visual_votes += usize::from(vote.is_some());
        let relief = has_relief(o.cloud);
        if !relief && vote.is_none() {
            self.flat += 1;
            self.history.failed();
            self.seed = None;
            tracker.evidence.report = super::Assessment {
                held: true,
                ..Default::default()
            };
            if tracker.accepted > 0 {
                tracker.missing(o.spin);
            }
            return None;
        }
        let points = scaled(o.points);
        let cloud: Vec<_> = o.cloud.iter().map(|p| p / SCALE).collect();
        let observe = |t: &mut Tracker| {
            t.evidence.clock = clock;
            if !relief {
                t.evidence.report = Default::default();
                t.missing(o.spin);
                return None;
            }
            t.room_baseline = Some(self.model.baseline as f32);
            t.room_motion = vote
                .as_ref()
                .filter(|_| t.failures == 0)
                // A held geometric pose advances local odometry, but the
                // visual anchor stays on the last *published* pose. Convert
                // its cumulative target back to a single local step.
                .map(|(world, v)| {
                    if from_primary
                        && self
                            .anchor
                            .as_ref()
                            .is_some_and(|a| clock.consecutive(o.tick, a.at))
                    {
                        // Avoid a world-scale round trip and cancellation on the common path.
                        v.delta
                    } else {
                        t.last.inverse() * t.evidence.offset.inverse() * world
                    }
                });
            t.room_consensus = vote
                .as_ref()
                .is_some_and(|(_, v)| v.links >= 16 && v.support >= 150);
            let result = t.verified(Observation {
                // The object archive uses a different time and distance model.
                color: if clock.wireless() { None } else { o.color },
                model: &self.model,
                points: &points,
                cloud: &cloud,
                ..o
            });
            t.room_baseline = None;
            t.room_motion = None;
            t.room_consensus = false;
            result
        };
        // The first illuminated pair can contain only a fraction of the scene.
        // Keep its entire tracking state provisional. A second compatible frame
        // must register before any pose, surface or history reaches the map.
        let mut rejoined = false;
        let mut fix = if tracker.accepted == 0 {
            let confirm = self.seed.take().and_then(|(mut seed, tick, n)| {
                if !clock.consecutive(o.tick, tick) || n.max(points.len()) > 2 * n.min(points.len())
                {
                    return None;
                }
                let fix = observe(&mut seed)?;
                *tracker = *seed;
                Some(fix)
            });
            if let Some(fix) = confirm {
                fix
            } else {
                let mut seed = Box::new(Tracker {
                    recovery: tracker.recovery,
                    ..Default::default()
                });
                if observe(&mut seed).is_some() {
                    self.seed = Some((seed, o.tick, points.len()));
                }
                return None;
            }
        } else if let Some(fix) = observe(tracker) {
            fix
        } else if let Some((pose, v)) = &vote
            && tracker.failures > 0
            && !tracker.evidence.report.ambiguous
        {
            self.visual_bridges += 1;
            tracker.visual_lock(&cloud, *pose, v)
        } else {
            if self
                .history
                .verify(o.tick, tracker.evidence.gap_pose(o.tick), &cloud)
            {
                tracker.evidence.resume_room();
            }
            if tracker.failures < 2 {
                return None;
            }
            let frame = frame.as_ref()?;
            let up = self.up?;
            let local = if !tracker.evidence.report.ambiguous
                && let Some((_, _, guess)) = self.predicted
            {
                self.places
                    .locate(frame, o.model, o.cloud, guess, up, true)
                    .map(|hit| (hit.correction * guess, hit))
            } else {
                None
            };
            let (mut target, delta) = local.or_else(|| {
                if !clock.wireless()
                    || clock.cropped_room()
                    || tracker.failures < 4
                    || !tracker.failures.is_multiple_of(3)
                {
                    return None;
                }
                self.places.rescue(frame, o.model, o.cloud)
            })?;
            target.translation.vector /= SCALE;
            rejoined = true;
            tracker.relocalizations += 1;
            tracker.visual_lock(
                &cloud,
                target,
                &visual::Motion {
                    delta: Pose::identity(),
                    links: delta.hits,
                    rms: delta.rms,
                    support: delta.support,
                },
            )
        };
        if let Some((_, v)) = &vote {
            tracker.evidence.report.color_links = v.links;
        }
        if clock.wireless()
            && !rejoined
            && let Some(up) = self.up
        {
            let mut full = fix.pose;
            full.translation.vector *= SCALE;
            let visual = frame
                .as_ref()
                .and_then(|f| self.places.locate(f, o.model, o.cloud, full, up, false));
            if let Some(mut adjustment) = visual
                .map(|v| v.correction)
                .or_else(|| self.walls.correct(o.cloud, full, up))
            {
                adjustment.translation.vector /= SCALE;
                tracker.evidence.offset = adjustment * tracker.evidence.offset;
                tracker.evidence.offset.rotation.renormalize();
                fix.pose = adjustment * fix.pose;
            }
        }
        // Preserve rigid rotations across visual locks, which bypass ICP.
        fix.pose.rotation.renormalize();
        if clock.cropped_room() {
            self.reserve = if rejoined { None } else { self.anchor.take() };
        }
        self.anchor = frame.map(|frame| Anchor {
            at: o.tick,
            last: o.tick,
            pose: fix.pose,
            frame,
            rotation: nalgebra::UnitQuaternion::identity(),
        });
        self.history.record(o.tick, fix.pose, &cloud);
        fix.pose.translation.vector *= SCALE;
        self.predicted = clock.wireless().then_some((o.tick, o.tick, fix.pose));
        // Track the camera through one-patch observations, but keep
        // localized noise out of the live cache and the offline volume.
        if clock.wireless()
            && (if clock.cropped_room() {
                !relief
            } else {
                points.len() < 2500
            })
            && !can_fuse(o.cloud)
        {
            tracker.evidence.report.held = true;
            return None;
        }
        fix.rms *= SCALE;
        Some(fix)
    }
}
impl Tracker {
    fn visual_lock(&mut self, cloud: &[V], pose: Pose, motion: &visual::Motion) -> Fix {
        let recovering = self.failures > 1;
        // A previous take may already have a global correction. Keep
        // references local and apply that correction exactly once.
        let local = self.evidence.offset.inverse() * pose;
        self.step = (!recovering).then_some(self.last.inverse() * local);
        self.reference = Some(super::Reference::build(cloud, local, true));
        self.last = local;
        self.recent.clear();
        self.recent.extend_from_slice(cloud);
        self.tentative = None;
        self.failures = 0;
        self.lost = self.lost.saturating_sub(1);
        self.accepted += 1;
        self.bridged += 1;
        self.evidence.break_chain();
        self.evidence.report.recovered = recovering;
        self.evidence.report.color_links = motion.links;
        Fix {
            pose,
            support: motion.support,
            rms: motion.rms / SCALE,
        }
    }
    // A thin crop is never a bootstrap or a blind return. Only continue from
    // the previous measured view with fresh gyro and an independent test.
    pub(super) fn sparse_room_step(&mut self, points: &[V], rotation: [f32; 3]) -> Option<Fix> {
        if self.failures != 0
            || self.restarting
            || self.recent.is_empty()
            || V::from(rotation).norm() > 0.065
        {
            return None;
        }
        let seed = Pose::new(self.step?.translation.vector * 0.85, rotation.into());
        let r = super::Reference::build(&self.recent, self.last, true);
        let (delta, support, rms) = r.sparse_room_fit(points, seed, self.room_baseline?)?;
        if delta.translation.vector.norm() > 9. {
            return None;
        }
        let pose = self.last * delta;
        self.bridged += 1;
        Some(Fix { pose, support, rms })
    }
}
impl super::Reference {
    pub(super) fn room_fit(
        &self,
        points: &[V],
        seed: Pose,
        baseline: f32,
    ) -> Option<(Pose, usize, f32)> {
        if points.len() < 12000 {
            return None;
        }
        self.checked_room_fit(points, seed, baseline, super::FitWindow::RoomRetry, 8, 17)
    }
    pub(super) fn sparse_room_fit(
        &self,
        points: &[V],
        seed: Pose,
        baseline: f32,
    ) -> Option<(Pose, usize, f32)> {
        if points.len() < 1000 {
            return None;
        }
        self.checked_room_fit(points, seed, baseline, super::FitWindow::RoomSparse, 2, 4)
    }
    fn checked_room_fit(
        &self,
        points: &[V],
        seed: Pose,
        baseline: f32,
        window: super::FitWindow,
        skip: usize,
        stride: usize,
    ) -> Option<(Pose, usize, f32)> {
        let (pose, count, rms) = self.fit_window(points, seed, true, true, true, window)?;
        let d = seed.inverse() * pose;
        if d.rotation.angle() >= 0.010 || d.translation.vector.norm() >= 2.5 {
            return None;
        }
        // Test exact depth rays excluded from both the normal and edge solves.
        // Compare two noisy stereo views in disparity space. The 0.45 px
        // allowance is about sqrt(2) times the single-view estimate, bounded
        // to 16-36 mm. The ICP residual and gyro limits remain independent.
        let mut compared = 0;
        let mut consistent = 0;
        let mut tiles = 0u16;
        for &v in points.iter().skip(skip).step_by(stride) {
            let p = pose * v + pose.translation.vector;
            let Some(i) = super::project(p) else { continue };
            let z = self.grid[i].z;
            if z <= 0. {
                continue;
            }
            compared += 1;
            let tolerance = (0.45 * z * z / (super::F as f32 * baseline)).clamp(2., 4.5);
            if (p.z - z).abs() < tolerance {
                consistent += 1;
                tiles |=
                    1 << ((i % super::W) * 4 / super::W + (i / super::W) * 4 / (super::H / 2) * 4);
            }
        }
        (consistent >= 200 && consistent * 100 >= compared * 65 && tiles.count_ones() >= 6)
            .then_some((pose, count, rms))
    }
}

/// The tracking grid is half-height. On weak frames, keep the regular
/// samples and fill only empty cells from independently checked odd rows.
/// Do not double the support of a patch by counting the same cell twice.
pub fn supplement(model: &Model, points: &mut Vec<Point>, extra: Vec<Point>) {
    let mut occupied = vec![false; super::N];
    let axes = model.axes.transpose().cast::<f32>();
    let mut novel = |p: &Point| {
        let ray = axes * V::from(p.xyz);
        super::project(ray).is_some_and(|j| !std::mem::replace(&mut occupied[j], true))
    };
    for p in points.iter() {
        novel(p);
    }
    points.extend(extra.into_iter().filter(&mut novel));
}

fn scaled(pts: &[Point]) -> Vec<Point> {
    pts.iter()
        .map(|p| Point {
            xyz: p.xyz.map(|v| v / SCALE),
            ..*p
        })
        .collect()
}
pub fn observe(
    cache: &mut Coverage,
    model: &Model,
    mut pose: Pose,
    points: &[Point],
    far: f32,
) -> Vec<Point> {
    let world = pose;
    pose.translation.vector /= SCALE;
    let mut preview = cache.observe(model, pose, &scaled(points), far / SCALE);
    for p in &mut preview {
        p.xyz = p.xyz.map(|x| x * SCALE);
    }
    // Transient layer in the exact same world frame. Discard it on every
    // refresh. It never votes in the cache or enters the exported volume.
    let axes = model.axes.cast::<f32>();
    let rot = axes * world.rotation.to_rotation_matrix().into_inner();
    let offset = axes * world.translation.vector;
    let stride = points.len().div_ceil(36000).max(1);
    preview.extend(points.iter().step_by(stride).filter_map(|p| {
        let q = axes.transpose() * V::from(p.xyz);
        (q.z > 0. && q.z <= far && (0.72..=1.).contains(&p.confidence)).then(|| Point {
            xyz: (rot * q + offset).into(),
            ..*p
        })
    }));
    preview
}

fn can_fuse(cloud: &[V]) -> bool {
    let mut tiles = [0u16; 120];
    let mut count = 0;
    for &p in cloud {
        if let Some(i) = super::project(p) {
            let tile = &mut tiles[(i / super::W) * 10 / (super::H / 2) * 12 + i % super::W / 64];
            *tile = tile.saturating_add(1);
            if *tile == 8 {
                count += 1;
            }
            if count >= 3 {
                return true;
            }
        }
    }
    false
}
#[test]
fn a_single_cluster_does_not_author_geometry() {
    let mut v = vec![V::new(1., 0., 1400.); 500];
    assert!(!can_fuse(&v));
    v.extend([V::new(300., 230., 1400.); 10]);
    v.extend([V::new(-240., -320., 1400.); 10]);
    assert!(can_fuse(&v));
}
// Refuse a single plane even if disparity noise makes local normals look diverse.
// Fit a plane to tile centers, using one median range per tile so a short-range
// foreground patch cannot outweigh the rest of the image by point count alone.
pub fn has_relief(cloud: &[V]) -> bool {
    let mut bins: [Vec<V>; 12 * 10] = std::array::from_fn(|_| Vec::new());
    for &p in cloud.iter().step_by(4) {
        if let Some(i) = super::project(p) {
            bins[(i / super::W) * 10 / (super::H / 2) * 12 + (i % super::W) / 64].push(p);
        }
    }
    let samples: Vec<_> = bins
        .iter_mut()
        .filter(|v| v.len() >= 5)
        .map(|v| {
            let k = v.len() / 2;
            *v.select_nth_unstable_by(k, |a, b| a.z.total_cmp(&b.z)).1
        })
        .collect();
    if samples.len() < 10 {
        return false;
    }
    let center = super::center(&samples);
    let cov = samples.iter().fold(Matrix3::zeros(), |c, p| {
        let d = p - center;
        c + d * d.transpose()
    });
    let eig = cov.symmetric_eigen();
    let normal = eig.eigenvectors.column(eig.eigenvalues.imin());
    let mut off = 0;
    for p in &samples {
        if (p - center).dot(&normal).abs() > (p.z * 0.018).max(25.) {
            off += 1;
        }
    }
    off >= 3 && off * 10 >= samples.len()
}

#[cfg(test)]
mod tests {
    #[test]
    fn sparse_rays_only_continue_a_wireless_track() {
        for n in [849, 850, 1100, 2499, 3999] {
            assert!(!super::enough_rays(n, true, false, false));
            assert!(!super::enough_rays(n, false, true, false));
            assert_eq!(super::enough_rays(n, true, true, false), n >= 850);
        }
        assert!(super::enough_rays(4000, false, false, false));
        assert!(super::enough_rays(200, true, true, true));
        assert!(!super::enough_rays(199, true, true, true));
    }
    use super::*;
    #[test]
    fn fresh_points_follow_pose_and_do_not_persist_unconfirmed() {
        let m = Model::new(&depthlab_calibration::synthetic::reference()).unwrap();
        let mut cache = Coverage::default();
        let p = m.point(300 * crate::W + 310, 42., 0.95, 1.);
        let pose = Pose::new(V::new(120., 0., -80.), V::new(0., 0.4, 0.));
        for _ in 0..5 {
            assert!(observe(&mut cache, &m, pose, &[], 3400.).is_empty());
        }
        let view = observe(&mut cache, &m, pose, &[p], 3400.);
        assert_eq!(view.len(), 1);
        let q = super::super::rectified(&m, &view)[0];
        let actual = pose * super::super::rectified(&m, &[p])[0] + pose.translation.vector;
        assert!((q - actual).norm() < 0.001);
        assert!(observe(&mut cache, &m, pose, &[], 3400.).is_empty());
    }
    #[test]
    fn complementary_samples_fill_only_empty_tracking_cells() {
        let m = Model::new(&depthlab_calibration::synthetic::reference()).unwrap();
        let point = |x: usize, y: usize| m.point(y * crate::W + x, 42., 0.95, 1.);
        let mut cloud = vec![point(211, 300)];
        let original = cloud[0].xyz;
        let novel = point(214, 301);
        supplement(&m, &mut cloud, vec![point(211, 300), novel, novel]);
        assert_eq!(cloud.len(), 2);
        assert_eq!(cloud[0].xyz, original);
        assert_eq!(cloud[1].xyz, novel.xyz);
    }
    #[test]
    fn wall_noise_is_not_a_corner() {
        let mut wall = Vec::new();
        let mut corner = Vec::new();
        for x in -110..110 {
            for y in -80..80 {
                let ray = V::new(x as f32 / 200., y as f32 / 200., 1.);
                let z = 3000. / (1. + ray.x * 0.23) + ((x * 7 + y * 13) % 17) as f32;
                wall.push(ray * z);
                corner.push(ray * z.min(1150. / ray.x.max(0.1)).min(680. / ray.y.max(0.1)));
            }
        }
        assert!(!has_relief(&wall));
        assert!(has_relief(&corner));
    }
    #[test]
    fn moving_room_corner_retains_metric_translation_and_mesh() {
        use crate::gpu::Rectified;
        let m = Model::new(&depthlab_calibration::synthetic::reference()).unwrap();
        let mut registration = Registration::new(&m);
        let mut tracker = Tracker {
            recovery: super::super::Recovery::Guarded,
            ..Default::default()
        };
        let count = crate::W * crate::H;
        let images = Rectified(vec![1.; count], vec![1.; count]);
        let mut volume = crate::volume::Volume::new(PITCHES[0]).unwrap();
        // Simulate a weak first IR pair before exposure settles.
        for step in 0..7 {
            let dx = (step as f32 - 1.).max(0.) * 4.;
            let mut points = vec![];
            for y in (40..590).step_by(2) {
                for x in (50..720).step_by(2) {
                    let zx = (880. - dx) / ((x as f32 - 384.) / 660.).max(0.001);
                    let zy = 620. / ((y as f32 - 316.) / 660.).max(0.001);
                    let z = zx.min(zy).min(2980.);
                    points.push(m.point(y * crate::W + x, 660. * m.baseline as f32 / z, 0.95, 2.));
                }
            }
            if step == 0 {
                points.retain(|p| m.ray_index(p).unwrap() % crate::W < 320);
            }
            let cloud = super::super::rectified(&m, &points);
            if step == 1 {
                // Vary only the independent test rays. The optimizer still
                // sees the same perfect corner in all three cases.
                let mut c: Vec<_> = cloud.iter().map(|v| v / SCALE).collect();
                let r = super::super::Reference::build(&c, Pose::identity(), true);
                let baseline = registration.model.baseline as f32;
                assert!(r.room_fit(&c, Pose::identity(), baseline).is_some());
                assert!(
                    r.room_fit(&c[..11999], Pose::identity(), baseline)
                        .is_none()
                );
                // A quarter of the samples are reserved from the sparse solve.
                // Keep the fitted points fixed and corrupt only the checking set.
                let mut sparse: Vec<_> = c.iter().step_by(30).copied().collect();
                assert!((2500..4000).contains(&sparse.len()));
                assert!(
                    r.sparse_room_fit(&sparse, Pose::identity(), baseline)
                        .is_some()
                );
                for v in sparse.iter_mut().skip(2).step_by(4) {
                    *v *= 1. + 6. / v.z;
                }
                assert!(
                    r.sparse_room_fit(&sparse, Pose::identity(), baseline)
                        .is_none()
                );
                let mut noisy = c.clone();
                for (i, v) in noisy.iter_mut().skip(8).step_by(17).enumerate() {
                    // Room-scale disparity scatter exceeds the object gate
                    // on the back wall. Leave nearby discontinuities alone.
                    if v.z * SCALE > 2700. {
                        *v *= 1. + (if i % 2 == 0 { 3.25 } else { -3.25 }) / v.z;
                    }
                }
                assert!(!r.agrees(&noisy, Pose::identity()));
                assert!(r.room_fit(&noisy, Pose::identity(), baseline).is_some());
                for v in c.iter_mut().skip(8).step_by(17) {
                    *v *= 1. + 5. / v.z;
                }
                assert!(r.room_fit(&c, Pose::identity(), baseline).is_none());
            }
            let f = registration.register(
                &mut tracker,
                Observation {
                    tick: step * 250,
                    model: &m,
                    points: &points,
                    cloud: &cloud,
                    images: &images,
                    spin: Some([0.; 3]),
                    color: None,
                },
            );
            if step <= 1 {
                assert!(f.is_none() && tracker.accepted == 0);
                continue;
            }
            let f = f.unwrap();
            assert!(
                (f.pose.translation.vector - V::x() * dx).norm() < 1.,
                "step {step}, {:?}",
                f.pose
            );
            volume.integrate(f.pose, &cloud).unwrap();
        }
        let mesh = volume.mesh(&m);
        assert!(mesh.faces.len() > 2000);
        assert!(mesh.vertices.iter().any(|v| (v.z - 2980.).abs() < 20.));
    }
    #[test]
    fn scaling_keeps_pixels_and_stereo_parallax() {
        let m = Model::new(&depthlab_calibration::synthetic::reference()).unwrap();
        let reduced = Registration::new(&m).model;
        let p = [150., -420., 2950.];
        let a = m.texture_pixel(&m.view(Pose::identity()), p).unwrap();
        let b = reduced
            .texture_pixel(&reduced.view(Pose::identity()), p.map(|v| v / SCALE))
            .unwrap();
        assert_eq!(&a[..2], &b[..2]);
        assert_eq!(a[2], b[2] * SCALE);
        assert_eq!(reduced.baseline * f64::from(SCALE), m.baseline);
    }
}
