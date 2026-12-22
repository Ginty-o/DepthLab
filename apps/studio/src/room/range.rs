//! Supplemental long-range evidence. No votes in registration or TSDF.
use super::{Model, Preview, Rectified, tracking};
use nalgebra::Vector3;
type V = Vector3<f32>;
#[derive(Default)]
pub struct Far {
    gpu: Option<Preview>,
    failed: bool,
    halves: Option<(Rectified, Rectified)>,
    pub windows: usize,
}
impl Far {
    pub fn prepare(&mut self, frames: &[Rectified]) {
        if !self.failed && self.windows < 96 {
            self.halves = Rectified::stationary_mean(&frames[..3])
                .ok()
                .zip(Rectified::stationary_mean(&frames[3..]).ok());
        }
    }
    pub fn take(&mut self, m: &Model) -> Vec<V> {
        let Some((a, b)) = self.halves.take() else {
            return vec![];
        };
        self.windows += 1;
        let run = || -> depthlab_usb::Result<Vec<V>> {
            if self.gpu.is_none() {
                self.gpu = Some(Preview::hallway()?);
            }
            let gpu = self.gpu.as_mut().unwrap();
            let mut first = vec![0.; depthlab_stereo::W * depthlab_stereo::H];
            let left = gpu.prepared(m, a)?;
            for (s, p) in left.iter().zip(tracking::rectified(m, &left)) {
                if let Some(i) = m.ray_index(s) {
                    first[i] = p.z;
                }
            }
            let right = gpu.prepared(m, b)?;
            let mut extra = Vec::new();
            for (s, p) in right.iter().zip(tracking::rectified(m, &right)) {
                if let Some(i) = m.ray_index(s)
                    && let Some(x) = combine(p, first[i])
                {
                    extra.push(x);
                }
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
