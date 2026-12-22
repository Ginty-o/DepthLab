//! Offline standard mesh. Overlap pose estimation, dense stereo and volume
//! integration, keeping one writer and the original observation order.
use crate::depth;
use depthlab_stereo::{
    gpu::{Preview, Rectified},
    tracking::{Pose, rectified},
    volume::Volume,
};
use depthlab_usb::Result;
use std::{
    path::Path,
    sync::mpsc::{SyncSender, sync_channel},
    thread::{self, JoinHandle},
};
type Finished = std::result::Result<Volume, String>;

pub(crate) fn panic_reason(payload: &(dyn std::any::Any + Send)) -> &str {
    if let Some(reason) = payload.downcast_ref::<String>() {
        reason
    } else {
        payload
            .downcast_ref::<&str>()
            .copied()
            .unwrap_or("worker panic without a text message")
    }
}

pub struct Worker {
    tx: Option<SyncSender<(Pose, Rectified)>>,
    job: Option<JoinHandle<Finished>>,
}
impl Worker {
    pub fn start(root: &Path, volume: Volume, far: f32) -> Self {
        let root = root.to_owned();
        let (tx, rx) = sync_channel::<(Pose, Rectified)>(2);
        let job = thread::spawn(move || {
            let solve = || -> Result<Volume> {
                let model = depth::model(&root)?;
                let mut gpu = Preview::detailed()?;
                let (clouds, input) = sync_channel::<(Pose, Vec<nalgebra::Vector3<f32>>)>(2);
                let writer = thread::spawn(move || -> Finished {
                    let mut volume = volume;
                    for (pose, points) in input {
                        volume.integrate(pose, &points).map_err(|e| e.to_string())?;
                    }
                    Ok(volume)
                });
                let mut error = None;
                for (pose, planes) in rx {
                    let pts = match gpu.borrowed(&model, &planes) {
                        Ok(pts) => pts,
                        Err(e) => {
                            error = Some(e);
                            break;
                        }
                    };
                    let mut pts = rectified(&model, &pts);
                    pts.retain(|v| v.z <= far);
                    if clouds.send((pose, pts)).is_err() {
                        break;
                    }
                }
                drop(clouds);
                let map = writer
                    .join()
                    .map_err(|p| format!("Volume integration failed. {}", panic_reason(&*p)))??;
                if let Some(e) = error {
                    return Err(e);
                }
                Ok(map)
            };
            solve().map_err(|e| e.to_string())
        });
        Self {
            tx: Some(tx),
            job: Some(job),
        }
    }
    pub fn send(&mut self, pose: Pose, planes: Rectified) -> Result<()> {
        if self
            .tx
            .as_ref()
            .ok_or("Worker closed")?
            .send((pose, planes))
            .is_err()
        {
            self.finish()?;
            return Err("Stereo worker stopped".into());
        }
        Ok(())
    }
    pub fn finish(&mut self) -> Result<Volume> {
        self.tx.take();
        Ok(self
            .job
            .take()
            .ok_or("Worker closed")?
            .join()
            .map_err(|p| format!("Stereo matching failed. {}", panic_reason(&*p)))??)
    }
}
impl Drop for Worker {
    fn drop(&mut self) {
        self.tx.take();
        if let Some(job) = self.job.take() {
            let _ = job.join();
        }
    }
}

/// Prepare upcoming pose clouds independently of tracker state. One bounded
/// feed, one tracker consumer, no frame dropping even under backpressure.
pub type Prepared = (Rectified, Vec<depthlab_stereo::Point>);
pub fn decode(
    file: std::fs::File,
    limit: Option<depthlab_usb::session::Prefix>,
    model: &depthlab_stereo::Model,
    window: std::ops::Range<usize>,
    color: bool,
    mut visit: impl FnMut(crate::live::Pair, Option<Prepared>) -> Result<()>,
    index: impl FnMut(depthlab_usb::session::Index) -> Result<()> + Send,
) -> Result<depthlab_usb::session::Report> {
    use depthlab_usb::session::{self, Event};
    let (send, rx) = sync_channel(2);
    thread::scope(|scope| {
        let producer = scope.spawn(move || {
            let job = || -> Result<_> {
                let mut pairs = crate::live::Pairer::default();
                pairs.use_color = color;
                let mut gpu = Preview::with_slopes(true)?;
                let mut rect = depthlab_stereo::gpu::Rectifier::default();
                let mut row = 0;
                session::parallel_take(
                    file,
                    limit,
                    |_, event| {
                        match event {
                            Event::Usb(f) => {
                                if let Some(p) = pairs.accept(f)? {
                                    let prepared = if window.contains(&row) {
                                        let planes =
                                            rect.prepare(model, &p.left.data, &p.right.data)?;
                                        let points = gpu.borrowed(model, &planes)?;
                                        Some((planes, points))
                                    } else {
                                        None
                                    };
                                    row += 1;
                                    send.send((p, prepared)).map_err(|_| "replay cancelled")?;
                                }
                            }
                            Event::Jpeg { .. } => return Err("native USB required".into()),
                            _ => (),
                        }
                        Ok(())
                    },
                    index,
                )
            };
            job().map_err(|e| e.to_string())
        });
        let result = rx.into_iter().try_for_each(|(p, f)| visit(p, f));
        let report = producer
            .join()
            .map_err(|p| format!("Pose reader failed. {}", panic_reason(&*p)))?;
        result?;
        Ok(report?)
    })
}
