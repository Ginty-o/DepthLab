//! Speculative standard fusion for an uninterrupted, single markerless pass.
//! This is separate from both display volumes. Only the replay can authorize
//! reuse, by reproducing the complete ordered sequence of inputs.
use depthlab_stereo::{
    Model,
    dense::calibration_key,
    gpu::{Preview, Rectified},
    tracking::{Pose, rectified},
    volume::Volume,
};
use std::{
    sync::{Arc, mpsc},
    thread,
};
pub const MISMATCH: &str = "Live integration inputs changed during replay";
#[derive(PartialEq)]
struct Receipt {
    id: u32,
    tick: u32,
    pose: [u32; 7],
    planes: u64,
}
impl Receipt {
    fn new(id: u32, tick: u32, pose: Pose, planes: &Rectified) -> Self {
        let p = pose.translation.vector;
        let q = pose.rotation.quaternion();
        Self {
            id,
            tick,
            pose: [p.x, p.y, p.z, q.i, q.j, q.k, q.w].map(f32::to_bits),
            planes: planes.sample_key(),
        }
    }
}
pub struct Prepared {
    volume: Volume,
    model: u64,
    far: f32,
    rows: Vec<Receipt>,
}
impl Prepared {
    pub fn len(&self) -> usize {
        self.rows.len()
    }
    pub fn begin(self, m: &Model, far: f32, map: &mut Volume) -> Option<Gate> {
        if self.model != calibration_key(m) || self.far != far || !map.resume_standard(self.volume)
        {
            return None;
        }
        Some(Gate(self.rows.into_iter()))
    }
}
pub struct Gate(std::vec::IntoIter<Receipt>);
impl Gate {
    pub fn reuse(
        &mut self,
        id: u32,
        tick: u32,
        pose: Pose,
        planes: &Rectified,
    ) -> depthlab_usb::Result<bool> {
        self.match_next(|| Receipt::new(id, tick, pose, planes))
    }
    fn match_next(&mut self, read: impl FnOnce() -> Receipt) -> depthlab_usb::Result<bool> {
        let Some(key) = self.0.next() else {
            return Ok(false);
        };
        if key != read() {
            return Err(MISMATCH.into());
        }
        Ok(true)
    }
    pub fn complete(&self) -> depthlab_usb::Result<()> {
        if self.0.len() > 0 {
            return Err(MISMATCH.into());
        }
        Ok(())
    }
}
type Sample = (u32, u32, Pose, Rectified);
pub struct Worker {
    input: Option<mpsc::SyncSender<Sample>>,
    job: thread::JoinHandle<Option<Prepared>>,
}
impl Worker {
    pub fn start(model: Arc<Model>, far: f32, pitch: f32) -> Option<Self> {
        let (input, rx) = mpsc::sync_channel::<Sample>(6);
        let job = thread::Builder::new()
            .name("prepare standard".into())
            .spawn(move || {
                let mut volume = Volume::new(pitch).ok()?;
                let mut rows = vec![];
                let mut gpu = Preview::detailed().ok()?;
                for (id, tick, pose, planes) in rx {
                    if crate::fair::free_ram() < 5 << 30 {
                        return None;
                    }
                    let pts = gpu.borrowed(&model, &planes).ok()?;
                    let mut cloud = rectified(&model, &pts);
                    cloud.retain(|v| v.z <= far);
                    volume.integrate(pose, &cloud).ok()?;
                    rows.push(Receipt::new(id, tick, pose, &planes));
                    if volume.block_count() >= 36_000 || rows.len() >= 4800 {
                        break;
                    }
                }
                (rows.len() >= 24).then(|| Prepared {
                    volume,
                    model: calibration_key(&model),
                    far,
                    rows,
                })
            })
            .ok()?;
        Some(Self {
            input: Some(input),
            job,
        })
    }
    pub fn offer(&mut self, id: u32, tick: u32, pose: Pose, planes: Rectified, busy: bool) {
        // A gap ends this prefix. Never wait, omit a view or bridge the gap.
        if busy
            || self
                .input
                .as_ref()
                .is_some_and(|tx| tx.try_send((id, tick, pose, planes)).is_err())
        {
            self.input = None;
        }
    }
    pub fn finish(self) -> Option<Prepared> {
        drop(self.input);
        self.job.join().ok().flatten()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn rejects_changed_or_missing_pose_and_extra_work_stays_cold() {
        let key = || Receipt {
            id: 1,
            tick: 2,
            pose: [1; 7],
            planes: 3,
        };
        let mut gate = Gate(vec![key()].into_iter());
        assert!(gate.complete().is_err());
        assert!(gate.match_next(key).unwrap());
        assert!(gate.complete().is_ok());
        assert!(!gate.match_next(|| panic!("prefix ended")).unwrap());
        for field in 0..4 {
            let mut gate = Gate(vec![key()].into_iter());
            let mut changed = key();
            match field {
                0 => changed.pose[4] = 2,
                1 => changed.id += 1,
                2 => changed.tick += 1,
                _ => changed.planes += 1,
            }
            assert_eq!(
                gate.match_next(|| changed).unwrap_err().to_string(),
                MISMATCH
            );
        }
        let mut target = Volume::new(1.).unwrap();
        assert!(!target.resume_standard(Volume::new(0.75).unwrap()));
        assert!(target.resume_standard(Volume::new(1.).unwrap()));
    }
}
