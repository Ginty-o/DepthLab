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
    pub fine: Option<super::live_surface::Layer>,
    pub refinements: usize,
    pub cached: usize,
    pub matched: usize,
    pub matching: std::time::Duration,
    pub refine: std::time::Duration,
    pub compute: std::time::Duration,
    pub publish: std::time::Duration,
    pub surface: Option<Scene>,
    pub corrected: Option<Scene>,
    pub frames: usize,
    pub revisions: usize,
    pub triangles: usize,
    pub room_mesh_visible: bool,
    pub overlap: (usize, usize),
    pub withheld: usize,
    pub error: Option<String>,
}
pub type Feed = Arc<Mutex<Output>>;
pub struct Worker {
    tx: SyncSender<(Pose, Vec<Point>)>,
    task: thread::JoinHandle<Option<Arc<Volume>>>,
    pub skipped: usize,
    dense: bool,
}
fn conflicts(hits: usize, total: usize) -> bool {
    total >= 160 && hits * 3 < total
}
#[test]
fn no_overlap_is_not_a_conflict() {
    assert!(!conflicts(0, 0) && !conflicts(2, 100));
    assert!(conflicts(42, 180) && !conflicts(132, 180));
}
impl Worker {
    pub fn start(
        m: Arc<Model>,
        feed: Feed,
        cache: Option<Arc<Volume>>,
        dense: bool,
        room: bool,
    ) -> Self {
        let (tx, rx) = mpsc::sync_channel::<(Pose, Vec<Point>)>(2);
        let task = thread::spawn(move || {
            let mut map = cache.unwrap_or_else(|| {
                Arc::new(
                    Volume::preview(if room {
                        super::room::PITCH
                    } else if dense {
                        1.5
                    } else {
                        2.5
                    })
                    .unwrap(),
                )
            });
            let mut count: usize = 0;
            let cadence = if dense { 4 } else { 2 };
            let mut next_publish = None;
            let mut published = 0;
            let mut visible = false;
            let publish = |v: &Volume| {
                let start = std::time::Instant::now();
                let mesh = v.mesh(&m);
                if mesh.faces.is_empty() {
                    return;
                }
                let mut scene = super::scan::render(mesh);
                scene.prepare_preview();
                let mut state = feed.lock().unwrap();
                state.triangles = scene.faces.len();
                state.surface = Some(scene);
                state.revisions += 1;
                state.publish += start.elapsed();
            };
            for (pose, pts) in rx {
                let start = std::time::Instant::now();
                let cloud = rectified(&m, &pts);
                let (hits, total) = map.agreement(pose, &cloud);
                {
                    let mut state = feed.lock().unwrap();
                    state.overlap = (hits, total);
                    if conflicts(hits, total) {
                        state.withheld += 1;
                        continue;
                    }
                }
                if let Err(e) = Arc::make_mut(&mut map).integrate(pose, &cloud) {
                    feed.lock().unwrap().error = Some(e.to_string());
                    return None;
                }
                feed.lock().unwrap().compute += start.elapsed();
                count += 1;
                feed.lock().unwrap().frames = count;
                let due = if room {
                    let was_visible = visible;
                    visible = feed.lock().unwrap().room_mesh_visible;
                    count == 1
                        || (visible && !was_visible)
                        || next_publish.is_none_or(|t| std::time::Instant::now() >= t)
                } else {
                    count.is_multiple_of(cadence) || count == 6
                };
                if due {
                    let start = std::time::Instant::now();
                    publish(&map);
                    // Reserve processing time for integrating measurements as
                    // the map grows. The last revision is always flushed below.
                    next_publish = Some(
                        start
                            + std::time::Duration::from_millis(if room && !visible {
                                1000
                            } else {
                                70
                            })
                            .max(start.elapsed() * 2),
                    );
                    published = count;
                }
            }
            if count > published {
                publish(&map);
            }
            Some(map)
        });
        Self {
            tx,
            task,
            skipped: 0,
            dense: dense || room,
        }
    }
    pub fn offer(&mut self, pose: Pose, points: &[Point], far: f32) {
        let pts: Vec<_> = points
            .iter()
            .step_by(if self.dense { 1 } else { 3 })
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
