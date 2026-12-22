//! Supplemental long-range evidence. No votes in registration or TSDF.
use super::{Model, Point, Preview, Rectified, tracking};
use depthlab_stereo::gpu::EXTENDED_LIMIT;
use nalgebra::Vector3;
type V = Vector3<f32>;
#[derive(Default)]
pub struct Far {
    gpu: Option<Preview>,
    pub extended: bool,
    pub best: Station,
    failed: bool,
    halves: Option<(Rectified, Rectified)>,
    pub windows: usize,
}
impl Far {
    pub fn prepare(&mut self, frames: &[Rectified]) {
        if !self.failed && (self.extended || self.windows < 96) {
            self.halves = Rectified::stationary_mean(&frames[..3])
                .ok()
                .zip(Rectified::stationary_mean(&frames[3..]).ok());
        }
    }
    pub fn take(&mut self, m: &Model) -> Vec<V> {
        let Some((a, b)) = self.halves.take() else {
            return vec![];
        };
        let run = || -> depthlab_usb::Result<Vec<V>> {
            if self.gpu.is_none() {
                self.gpu = Some(if self.extended {
                    Preview::extended_room()?
                } else {
                    Preview::hallway()?
                });
            }
            let gpu = self.gpu.as_mut().unwrap();
            let mut first = vec![(0., 0.); depthlab_stereo::W * depthlab_stereo::H];
            let left = gpu.prepared(m, a)?;
            for (s, p) in left.iter().zip(tracking::rectified(m, &left)) {
                if let Some(i) = m.ray_index(s) {
                    first[i] = (p.z, s.confidence);
                }
            }
            let right = gpu.prepared(m, b)?;
            let mut extra = Vec::new();
            let mut view = vec![];
            for (s, p) in right.iter().zip(tracking::rectified(m, &right)) {
                let Some(i) = m.ray_index(s) else { continue };
                let (z, score) = first[i];
                if self.extended {
                    if let Some(v) = checked(p, z) {
                        if v.z > super::FAR {
                            extra.push(v);
                        }
                        view.push(Point {
                            xyz: (V::from(s.xyz) * (v.z / p.z)).into(),
                            confidence: s.confidence.min(score).clamp(0., 1.),
                            intensity: s.intensity,
                        });
                    }
                } else if let Some(x) = combine(p, z) {
                    extra.push(x);
                }
            }
            self.best.consider(Station {
                distant: extra.len(),
                points: view,
            });
            // Bound map storage, but let a late stop win the station view.
            if self.windows >= 96 {
                return Ok(vec![]);
            }
            if !self.extended || !extra.is_empty() {
                self.windows += 1;
            }
            Ok(extra)
        };
        run().unwrap_or_else(|e| {
            self.failed = true;
            crate::console::report!("Far returns unavailable {e}");
            vec![]
        })
    }
}
/// Keep the best single stop separate from the registered map. Never
/// concatenate coordinates from different unregistered camera positions.
#[derive(Default)]
pub struct Station {
    pub points: Vec<Point>,
    pub distant: usize,
}
impl Station {
    pub fn consider(&mut self, next: Self) {
        if next.distant >= 32 && next.distant > self.distant {
            *self = next;
        }
    }
    pub fn publish(
        self,
        out: &std::path::Path,
    ) -> depthlab_usb::Result<(String, crate::viewport::Scene)> {
        let msg = format!(
            "Single stationary view only / {} distant points / no aligned mesh",
            self.distant
        );
        depthlab_stereo::export(out, &self.points)?;
        if let Ok(mut f) = std::fs::File::create_new(out.with_extension("health.txt")) {
            use std::io::Write;
            let _ = writeln!(f, "{msg}");
        }
        Ok((msg, crate::viewport::Scene::station(self.points)))
    }
}
// Match the same ray across disjoint three- and four-frame means. Keep
// the same relative agreement threshold as the original context layer.
fn checked(p: V, z: f32) -> Option<V> {
    if !(1. ..=EXTENDED_LIMIT).contains(&z)
        || !(1. ..=EXTENDED_LIMIT).contains(&p.z)
        || (p.z - z).abs() > p.z.min(z) * 0.012
    {
        return None;
    }
    Some(p * (2. * z / (z + p.z)))
}
#[test]
fn range_excludes_unstable_and_unbounded_rays() {
    let p = V::new(2000., 500., 20_000.);
    for z in [f32::NAN, 0., 199., 19700., 20300., 22000.] {
        assert!(checked(p, z).is_none());
        assert!(checked(V::z() * z, p.z).is_none());
    }
    let mid = checked(p, 20_100.).unwrap();
    assert!(mid.z > 20_000. && mid.z < 20_100.);
    assert!((mid.x / mid.z - 0.1).abs() < 1e-6);
    assert!(checked(V::z() * 22_000., 22_000.).is_none());
}
fn combine(p: V, z: f32) -> Option<V> {
    if !(3400.0..=8000.).contains(&z)
        || !(3400.0..=8000.).contains(&p.z)
        || (p.z - z).abs() > p.z * 0.012
    {
        return None;
    }
    Some(p * (2. * z / (z + p.z)))
}
#[test]
fn far_requires_two_independent_ranges() {
    for z in [0., 3400., 5900., 6100., 9000.] {
        assert!(combine(V::z() * 6000., z).is_none());
    }
    assert!((combine(V::z() * 6000., 6050.).unwrap().z - 6025.).abs() < 0.2);
}

#[test]
#[ignore = "Replay a saved stationary IR hallway burst"]
fn room_hallway_halves() -> depthlab_usb::Result<()> {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let path = std::path::PathBuf::from(std::env::var_os("DEPTHLAB_HALLWAY").unwrap());
    let m = crate::depth::model(&root)?;
    let pairs = super::load_stack(&m, &path, 19)?;
    let mut far = Far::default();
    far.prepare(&pairs);
    let v = far.take(&m);
    let six = v.iter().filter(|p| p.z >= 6000.).count();
    println!("Range beyond 3.4m {} beyond 6m {six}", v.len());
    assert!(six > 0 && v.iter().all(|p| p.z >= 3400. && p.z <= 8000.));
    Ok(())
}
