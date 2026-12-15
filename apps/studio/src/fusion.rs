//! Bounded, independent preview. Only accepted poses reach this worker.
use super::viewport::Scene;
use depthlab_stereo::{
    Model, Point,
    tracking::{Pose, rectified},
    volume::Volume,
};
use std::{
    sync::{
        Arc, Mutex,
        mpsc::{self, SyncSender},
    },
    thread,
};
#[derive(Default)]
pub struct Output {
    pub surface: Option<Scene>,
    pub frames: usize,
    pub revisions: usize,
    pub triangles: usize,
    pub error: Option<String>,
}
pub type Feed = Arc<Mutex<Output>>;
pub struct Worker {
    tx: SyncSender<(Pose, Vec<Point>)>,
    task: thread::JoinHandle<Option<Arc<Volume>>>,
    pub skipped: usize,
}
impl Worker {
    pub fn start(m: Arc<Model>, feed: Feed, cache: Option<Arc<Volume>>) -> Self {
        let (tx, rx) = mpsc::sync_channel::<(Pose, Vec<Point>)>(2);
        let task = thread::spawn(move || {
            let mut map = cache.unwrap_or_else(|| Arc::new(Volume::preview(2.5).unwrap()));
            let mut count = 0;
            let publish = |v: &Volume| {
                let mesh = v.mesh(&m);
                if mesh.faces.is_empty() {
                    return;
                }
                let scene = super::scan::render(mesh);
                let mut state = feed.lock().unwrap();
                state.triangles = scene.faces.len();
                state.surface = Some(scene);
                state.revisions += 1;
            };
            for (pose, pts) in rx {
                if let Err(e) = Arc::make_mut(&mut map).integrate(pose, &rectified(&m, &pts)) {
                    feed.lock().unwrap().error = Some(e.to_string());
                    return None;
                }
                count += 1;
                feed.lock().unwrap().frames = count;
                if count % 2 == 0 {
                    publish(&map);
                }
            }
            if count > 2 && count % 2 != 0 {
                publish(&map);
            }
            Some(map)
        });
        Self {
            tx,
            task,
            skipped: 0,
        }
    }
    pub fn offer(&mut self, pose: Pose, points: &[Point], far: f32) {
        let pts: Vec<_> = points
            .iter()
            .step_by(3)
            .filter(|p| p.xyz[2] <= far && p.confidence >= 0.84)
            .copied()
            .collect();
        if pts.len() >= 500 && self.tx.try_send((pose, pts)).is_err() {
            self.skipped += 1;
        }
    }
    pub fn finish(self) -> Option<Arc<Volume>> {
        drop(self.tx);
        self.task.join().ok().flatten()
    }
}
