//! Scale only the object-sized registration and display caches. Poses, raw
//! measurements, integration, project spacing and exported surfaces stay in mm.
use super::{Coverage, Fix, Model, Observation, Point, Pose, Tracker, V};
use nalgebra::Matrix3;

const SCALE: f32 = 8.;
pub const PITCHES: &[f32] = &[15., 20., 30.];

pub mod graph;
mod overlap;

pub struct Registration {
    model: Model,
    seed: Option<(Box<Tracker>, u32, usize)>,
    history: overlap::History,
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
        }
    }
    pub fn register(&mut self, tracker: &mut Tracker, o: Observation<'_>) -> Option<Fix> {
        self.history.step(o.tick, o.spin);
        if !has_relief(o.cloud) {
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
            t.verified(Observation {
                model: &self.model,
                points: &points,
                cloud: &cloud,
                ..o
            })
        };
        // The first illuminated pair can contain only a fraction of the scene.
        // Keep its entire tracking state provisional. A second compatible frame
        // must register before any pose, surface or history reaches the map.
        let mut fix = if tracker.accepted == 0 {
            let confirm = self.seed.take().and_then(|(mut seed, tick, n)| {
                let dt = o.tick.wrapping_sub(tick);
                if !(1..=500).contains(&dt) || n.max(points.len()) > 2 * n.min(points.len()) {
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
        } else {
            if self
                .history
                .verify(o.tick, tracker.evidence.gap_pose(o.tick), &cloud)
            {
                tracker.evidence.resume_room();
            }
            return None;
        };
        self.history.record(o.tick, fix.pose, &cloud);
        fix.pose.translation.vector *= SCALE;
        fix.rms *= SCALE;
        Some(fix)
    }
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
    pose.translation.vector /= SCALE;
    let mut preview = cache.observe(model, pose, &scaled(points), far / SCALE);
    for p in &mut preview {
        p.xyz = p.xyz.map(|x| x * SCALE);
    }
    preview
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
    use super::*;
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
