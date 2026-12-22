//! Asynchronous loop measurements, advisory only. Never change the acquiring tracker.
mod drift;
use depthlab_stereo::{
    Model, Point,
    tracking::{Pose, landmarks::View, rectified},
};
use std::{
    collections::VecDeque,
    sync::{
        Arc, Mutex,
        atomic::{AtomicU32, Ordering},
        mpsc,
    },
    thread,
};
enum Sample {
    Color(u32, Vec<u8>),
    Depth(u32, Pose, Vec<Point>, f32),
}
#[derive(Clone, Copy, Debug)]
pub struct Warning {
    pub tick: u32,
    pub first_mm: f32,
    pub peak_mm: f32,
}

#[derive(Clone, Default)]
pub struct Monitor {
    tx: Option<mpsc::SyncSender<Sample>>,
    pub status: Arc<Mutex<String>>,
    warning: Arc<std::sync::OnceLock<(u32, f32)>>,
    peak_mm: Arc<AtomicU32>,
}
impl Monitor {
    pub fn warning(&self) -> Option<Warning> {
        let &(tick, first_mm) = self.warning.get()?;
        Some(Warning {
            tick,
            first_mm,
            peak_mm: f32::from_bits(self.peak_mm.load(Ordering::Relaxed)),
        })
    }

    pub fn close(&mut self) {
        self.tx = None;
    }

    pub fn start(
        model: Arc<Model>,
        feed: super::fusion::Feed,
        far: f32,
    ) -> (Self, thread::JoinHandle<()>) {
        let (tx, rx) = mpsc::sync_channel(10);
        let status = Arc::new(Mutex::new(String::new()));
        let label = status.clone();
        let warning = Arc::new(std::sync::OnceLock::new());
        let signal = warning.clone();
        let peak_mm = Arc::new(AtomicU32::new(0));
        let maximum = peak_mm.clone();
        let job = thread::spawn(move || {
            let mut color = VecDeque::new();
            let mut depth = VecDeque::new();
            let mut archive: VecDeque<(u32, Pose, View)> = VecDeque::new();
            let mut edges = Vec::<depthlab_stereo::tracking::closure::Edge>::new();
            let mut history = VecDeque::new();
            let mut revisions = 0;
            let mut paired = 0usize;
            let mut guard = drift::Guard::default();
            let mut peak = 0.0_f32;
            let mut loops = 0;
            let mut alerts = 0;
            let eye = model.view(Pose::identity());
            for msg in rx {
                match msg {
                    Sample::Color(t, y) => {
                        color.push_back((t, y));
                        if color.len() > 2 {
                            color.pop_front();
                        }
                    }
                    Sample::Depth(t, p, v, c) => {
                        depth.push_back((t, p, v, c));
                        if depth.len() > 6 {
                            depth.pop_front();
                        }
                    }
                }
                let Some((k, h)) = color.iter().enumerate().find_map(|(k, (tick, _))| {
                    depth
                        .iter()
                        .position(|d| (d.0.wrapping_sub(*tick) as i32).unsigned_abs() <= 25)
                        .map(|i| (k, i))
                }) else {
                    continue;
                };
                let (t, p, pts, strength) = depth.remove(h).unwrap();
                let (_, y) = color.remove(k).unwrap();
                let rays = pts
                    .iter()
                    .zip(rectified(&model, &pts))
                    .filter_map(|(q, v)| {
                        let [x, y, _] = model.texture_pixel(&eye, q.xyz)?;
                        Some([x, y, v.x, v.y, v.z, q.confidence])
                    });
                let Some(next) = View::extract(&y, rays) else {
                    continue;
                };
                paired += 1;
                let mut errors = vec![];
                for (old, base, view) in &archive {
                    if t > *old
                        && let Some(link) = next.register(view)
                    {
                        let shifts: Vec<_> = link
                            .pairs
                            .iter()
                            .map(|&(a, b)| {
                                (*base * b + base.translation.vector)
                                    - (p * a + p.translation.vector)
                            })
                            .collect();
                        if let Some(mm) = guard.observe(*old, t, &shifts)
                            && mm > peak
                        {
                            peak = mm;
                            maximum.store(mm.to_bits(), Ordering::Relaxed);
                            let _ = signal.set((t, mm));
                            crate::console::report!(
                                "Alignment warning tick {t}, earlier {old}, {mm:.1} mm across {} features",
                                shifts.len()
                            );
                        }
                        let mut e: Vec<_> = shifts.iter().map(|v| v.norm()).collect();
                        e.sort_unstable_by(f32::total_cmp);
                        if e[e.len() / 2] < 30. && link.pairs.len() >= 10 {
                            edges.push(depthlab_stereo::tracking::closure::Edge {
                                old: *old,
                                new: t,
                                pairs: link
                                    .pairs
                                    .iter()
                                    .map(|&(a, b)| {
                                        (
                                            *base * b + base.translation.vector,
                                            p * a + p.translation.vector,
                                        )
                                    })
                                    .collect(),
                            });
                        }
                        if t - *old > 30000 {
                            errors.push(e[e.len() / 2]);
                        }
                    }
                }
                if far > 0. {
                    let points: Vec<_> = pts
                        .iter()
                        .filter(|q| q.confidence >= 0.84 && q.xyz[2] <= far)
                        .step_by(2)
                        .take(30000)
                        .copied()
                        .collect();
                    if points.len() >= 500 {
                        history.push_back((t, p, rectified(&model, &points)));
                    }
                    if history.len() > 48 {
                        history.pop_front();
                    }
                    let start = history.front().map_or(t, |h| h.0);
                    edges.retain(|e| e.old >= start && t.saturating_sub(e.old) <= 320000);
                    if edges.len() > 1200 {
                        edges.drain(..edges.len() - 1200);
                    }
                    if errors.len() >= 2
                        && paired.is_multiple_of(3)
                        && let Some(sol) = depthlab_stereo::tracking::closure::solve(&edges)
                        && let Ok(mut volume) = depthlab_stereo::volume::Volume::preview(2.5)
                    {
                        let mut used = 0;
                        for (tick, pose, v) in &history {
                            if !sol.knots.contains_key(tick) {
                                continue;
                            }
                            let q = sol.at(*tick) * pose;
                            let (hits, total) = volume.agreement(q, v);
                            if total >= 160 && hits * 3 < total || volume.integrate(q, v).is_err() {
                                used = 0;
                                break;
                            }
                            used += 1;
                        }
                        if used >= 4 {
                            let mesh = volume.mesh(&model);
                            if !mesh.faces.is_empty() {
                                revisions += 1;
                                let scene = super::scan::render(mesh);
                                feed.lock().unwrap().corrected = Some(scene);
                            }
                        }
                    }
                } else {
                    edges.clear();
                }
                errors.sort_unstable_by(f32::total_cmp);
                let label_text = if errors.len() >= 2 {
                    loops += 1;
                    let d = errors[errors.len() / 2];
                    if d > 3. {
                        alerts += 1;
                        format!("Drift warning · {d:.1} mm · revisit earlier detail")
                    } else {
                        format!("Revisit · {d:.2} mm · {} checks", errors.len())
                    }
                } else if next.coverage < 4 || strength < 0.012 {
                    "Weak geometry · include more corners".to_owned()
                } else {
                    "Looking for a repeat view".to_owned()
                };
                *label.lock().unwrap() = label_text;
                if next.len() >= 24
                    && next.coverage >= 4
                    && archive.back().is_none_or(|&(last, base, _)| {
                        let delta = base.inverse() * p;
                        t.wrapping_sub(last) > 15000
                            || delta.translation.vector.norm() > 5.
                            || delta.rotation.angle() > 0.025
                    })
                {
                    if archive.len() >= 32 {
                        archive.remove(1);
                    }
                    archive.push_back((t, p, next));
                }
            }
            println!(
                "RGB-D paired {paired}, corrected snapshots {revisions}, retained {}, verified revisits {loops}, drift alerts {alerts}",
                archive.len()
            );
        });
        (
            Self {
                tx: Some(tx),
                warning,
                peak_mm,
                status,
            },
            job,
        )
    }
    pub fn color(&self, t: u32, packet: &[u8]) {
        if let Some(tx) = &self.tx
            && let Some(y) = packet.get(64..64 + 1920 * 1200)
        {
            let _ = tx.try_send(Sample::Color(t, y.to_vec()));
        }
    }
    pub fn depth(&self, t: u32, p: Pose, v: &[Point], strength: f32) {
        if let Some(tx) = &self.tx {
            let _ = tx.try_send(Sample::Depth(t, p, v.to_vec(), strength));
        }
    }
}
