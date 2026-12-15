//! Real-time native USB and paced replay share the same bounded processing path.
use depthlab_stereo::{Point, gpu::Preview};
use depthlab_usb::{
    Result,
    recording::{self, Frame},
    sdk::{DepthControl, DepthMode},
};
use std::{
    path::{Path, PathBuf},
    sync::{
        Arc, Mutex,
        mpsc::{self, TrySendError},
    },
    thread,
    time::{Duration, Instant},
};

pub enum Source {
    Replay(PathBuf),
    Usb(DepthMode),
}
#[derive(Default)]
struct Pairer {
    sides: [Option<Plane>; 2],
    count: usize,
    unpaired: usize,
    drops: usize,
    gaps: usize,
    previous: Option<(u32, u32)>,
}
struct Plane {
    id: u32,
    tick: u32,
    data: Vec<u8>,
}
struct Pair {
    left: Plane,
    right: Plane,
    at: Instant,
}
impl Pairer {
    fn enqueue(&mut self, tx: &mpsc::SyncSender<Pair>, pair: Pair) -> Result<()> {
        match tx.try_send(pair) {
            Ok(()) => Ok(()),
            Err(TrySendError::Full(_)) => {
                self.drops += 1;
                Ok(())
            }
            Err(TrySendError::Disconnected(_)) => Err("GPU worker stopped".into()),
        }
    }
    fn accept(&mut self, f: Frame<'_>) -> Result<Option<Pair>> {
        if f.channel >= 2 {
            return Ok(None);
        }
        let p = Plane {
            id: f.id,
            tick: f.ticks,
            data: f
                .packet
                .get(1536..1536 * 1264)
                .ok_or("short mono frame")?
                .to_vec(),
        };
        let side = f.channel;
        if self.sides[side].replace(p).is_some() {
            self.unpaired += 1;
        }
        if let [Some(l), Some(r)] = &self.sides {
            if (l.id, l.tick) != (r.id, r.tick) {
                self.unpaired += 1;
                self.sides[1 - side] = None;
                return Ok(None);
            }
            if let Some((id, t)) = self.previous
                && (l.id != id.wrapping_add(1) || !(499..=501).contains(&l.tick.wrapping_sub(t)))
            {
                self.gaps += 1;
            }
            self.previous = Some((l.id, l.tick));
            self.count += 1;
            return Ok(Some(Pair {
                left: self.sides[0].take().unwrap(),
                right: self.sides[1].take().unwrap(),
                at: Instant::now(),
            }));
        }
        Ok(None)
    }
}
#[derive(Default)]
struct Stats {
    name: String,
    frames: usize,
    good: usize,
    last_ms: f32,
    peak_ms: f32,
    fps: f32,
    latest: Option<Vec<Point>>,
    id: u32,
    median: f32,
    held: bool,
}
impl Stats {
    fn label(&self) -> String {
        format!(
            "{}   ·   {:.1} fps   ·   {:.1} ms   ·   {} / {} usable",
            self.name, self.fps, self.last_ms, self.good, self.frames
        )
    }
}
type Shared = Arc<Mutex<Stats>>;
fn process(
    root: &Path,
    rx: mpsc::Receiver<Pair>,
    stats: Shared,
    ready: mpsc::Sender<()>,
) -> Result<()> {
    let m = super::depth::model(root)?;
    let mut gpu = Preview::new()?;
    stats.lock().unwrap().name = gpu.name.clone();
    ready.send(())?;
    let mut first = None;
    for pair in rx {
        let pts = gpu.compute(&m, &pair.left.data, &pair.right.data)?;
        // The first packet can precede exposure settling. Never use it for view fit.
        let median = if first.is_some() && pts.len() >= 200 {
            let mut z: Vec<_> = pts.iter().map(|p| p.xyz[2]).collect();
            *z.select_nth_unstable_by(pts.len() / 2, f32::total_cmp).1
        } else {
            0.
        };
        let ms = pair.at.elapsed().as_secs_f32() * 1000.;
        let mut s = stats.lock().unwrap();
        s.frames += 1;
        s.last_ms = ms;
        s.peak_ms = s.peak_ms.max(ms);
        let t = first.get_or_insert_with(Instant::now);
        if s.frames > 1 {
            s.fps = (s.frames - 1) as f32 / t.elapsed().as_secs_f32();
        }
        s.held = median == 0.;
        if !s.held {
            println!(
                "frame {} points {} median Z {:.2}",
                pair.left.id,
                pts.len(),
                median
            );
            s.good += 1;
            s.id = pair.left.id;
            s.median = median;
            s.latest = Some(pts);
        }
    }
    Ok(())
}
fn run(root: PathBuf, source: Source, c: Arc<DepthControl>, stats: Shared) -> Result<String> {
    let (tx, rx) = mpsc::sync_channel(1);
    let (ready, wait) = mpsc::channel();
    let worker_stats = stats.clone();
    let base = root.clone();
    let worker =
        thread::spawn(move || process(&base, rx, worker_stats, ready).map_err(|e| e.to_string()));
    let mut p = Pairer::default();
    let mut start = None;
    let paced = matches!(source, Source::Replay(_));
    let mut submit = |f: Frame<'_>| -> Result<()> {
        if let Some(mut pair) = p.accept(f)? {
            if paced {
                let deadline = *start.get_or_insert_with(Instant::now)
                    + Duration::from_millis((p.count - 1) as u64 * 50);
                thread::sleep(deadline.saturating_duration_since(Instant::now()));
                pair.at = Instant::now();
            }
            p.enqueue(&tx, pair)?;
        }
        Ok(())
    };
    let acquired = (|| -> Result<()> {
        if wait.recv().is_err() || c.stopped() {
            return Ok(());
        }
        match source {
            Source::Replay(path) => {
                let r = recording::replay(std::fs::File::open(path)?, |f| {
                    if c.stopped() {
                        return Err("replay stopped".into());
                    }
                    submit(f)
                });
                if !c.stopped() {
                    r?;
                }
            }
            Source::Usb(mode) => {
                #[cfg(windows)]
                {
                    super::capture::guard(&root)?;
                    depthlab_usb::sdk::depth_preview(mode, &c, submit)?;
                }
                #[cfg(not(windows))]
                return Err(format!("{mode:?} requires Windows").into());
            }
        }
        Ok(())
    })();
    drop(tx);
    let processed = worker.join();
    acquired?;
    processed.map_err(|_| "GPU worker panic")??;
    let s = stats.lock().unwrap();
    let state = if paced {
        "Replay"
    } else if p.count == 0 && c.stopped() {
        "Cancelled"
    } else {
        "USB idle"
    };
    let label = format!(
        "{state} · {} pairs · {} queue drops · {} gaps · {} unmatched · peak {:.1} ms",
        p.count,
        p.drops,
        p.gaps,
        p.unpaired + p.sides.iter().flatten().count(),
        s.peak_ms
    );
    println!("{} / {}", s.label(), label);
    Ok(label)
}
pub fn audit(root: &Path, path: &Path) -> Result<()> {
    let stats = Shared::default();
    run(
        root.to_owned(),
        Source::Replay(path.to_owned()),
        Arc::default(),
        stats.clone(),
    )?;
    let s = stats.lock().unwrap();
    if s.good == 0 {
        return Err("No usable depth".into());
    }
    println!(
        "last frame {} points {} Z {:.3}",
        s.id,
        s.latest.as_ref().unwrap().len(),
        s.median
    );
    Ok(())
}
pub struct Live {
    control: Arc<DepthControl>,
    stats: Shared,
    job: Option<thread::JoinHandle<std::result::Result<String, String>>>,
    scene: Option<super::viewport::Scene>,
    status: String,
    source: String,
    dest: PathBuf,
}
impl Live {
    pub fn start(root: PathBuf, source: Source) -> Self {
        let stats = Shared::default();
        let control = Arc::<DepthControl>::default();
        let (c, s) = (control.clone(), stats.clone());
        let title = match &source {
            Source::Replay(_) => "Depth replay".to_owned(),
            Source::Usb(m) => format!("USB · {m:?}"),
        };
        let dest = root.join("local").join(format!(
            "preview-{}",
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap_or_default()
                .as_millis()
        ));
        let job = thread::spawn(move || run(root, source, c, s).map_err(|e| e.to_string()));
        Self {
            control,
            stats,
            job: Some(job),
            scene: None,
            status: String::new(),
            source: title,
            dest,
        }
    }
    pub fn ui(&mut self, ui: &mut eframe::egui::Ui) -> bool {
        use eframe::egui::*;
        if self.job.as_ref().is_some_and(|j| j.is_finished()) {
            self.status = match self.job.take().unwrap().join() {
                Ok(Ok(v)) => v,
                Ok(Err(e)) => format!("Preview failed · {e}"),
                Err(_) => "Preview failed · check device before retry".into(),
            };
        }
        let active = self.job.is_some();
        let closing = ui.input(|i| i.viewport().close_requested());
        if active && closing {
            ui.ctx().send_viewport_cmd(ViewportCommand::CancelClose);
        }
        let mut back = false;
        ui.horizontal(|ui| {
            ui.heading(&self.source);
            if active {
                ui.ctx().request_repaint_after(Duration::from_millis(15));
                if ui.button("Stop  ·  Esc").clicked()
                    || closing
                    || ui.input(|i| i.key_pressed(Key::Escape))
                {
                    self.control.stop();
                }
                if self.control.stopped() {
                    ui.label("Stopping…");
                }
            } else {
                back = ui.button("Back to review").clicked();
            }
            if let Some((cpu, fan)) = self.control.cooling() {
                ui.label(format!("CPU {cpu} °C   Fan target {fan}"));
            }
        });
        let (label, pts, id, z, held) = {
            let mut s = self.stats.lock().unwrap();
            (s.label(), s.latest.take(), s.id, s.median, s.held)
        };
        ui.label(label);
        if !self.status.is_empty() {
            ui.label(&self.status);
        }
        if let Some(pts) = pts {
            if let Some(scene) = &mut self.scene {
                scene.replace(pts)
            } else {
                self.scene = Some(super::viewport::Scene::new(pts));
            }
        }
        if let Some(scene) = &mut self.scene {
            ui.colored_label(
                if held { Color32::YELLOW } else { super::MINT },
                format!(
                    "{}Frame {id}   /   median Z {z:.1} native units",
                    if held {
                        "Low texture · holding last cloud · "
                    } else {
                        ""
                    }
                ),
            );
            scene.ui(ui, &self.dest.with_extension(format!("{id}.ply")));
        } else if held || !active {
            ui.label("No reliable depth. Check texture, lighting and distance.");
        } else {
            ui.spinner();
            ui.label("Preparing GPU and waiting for synchronized frames…");
        }
        back
    }
}
impl Drop for Live {
    fn drop(&mut self) {
        self.control.stop();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn slow_consumer_drops_without_blocking() {
        let (tx, rx) = mpsc::sync_channel(1);
        let side = || Plane {
            id: 0,
            tick: 0,
            data: vec![],
        };
        let pair = || Pair {
            left: side(),
            right: side(),
            at: Instant::now(),
        };
        let mut p = Pairer::default();
        p.enqueue(&tx, pair()).unwrap();
        p.enqueue(&tx, pair()).unwrap();
        assert_eq!(p.drops, 1);
        drop(rx);
        assert!(p.enqueue(&tx, pair()).is_err());
    }
    #[test]
    fn pairing_requires_id_and_tick() {
        let packet = vec![0; 1536 * 1264];
        let frame = |channel, id, ticks| Frame {
            channel,
            id,
            ticks,
            packet: &packet,
        };
        let mut p = Pairer::default();
        assert!(p.accept(frame(0, 7, 10)).unwrap().is_none());
        assert!(p.accept(frame(1, 7, 11)).unwrap().is_none());
        assert!(p.accept(frame(0, 8, 11)).unwrap().is_none());
        assert!(p.accept(frame(1, 8, 11)).unwrap().is_some());
        assert_eq!(p.unpaired, 2);
        p.accept(frame(0, 10, 1011)).unwrap();
        assert!(p.accept(frame(1, 10, 1011)).unwrap().is_some());
        assert_eq!(p.gaps, 1);
        assert!(
            p.accept(Frame {
                channel: 0,
                id: 11,
                ticks: 1511,
                packet: &[]
            })
            .is_err()
        );
    }
    #[test]
    fn cancel_before_any_device_access() {
        let c = DepthControl::default();
        assert_eq!(c.cooling(), None);
        c.stop();
        assert!(c.stopped());
        #[cfg(windows)]
        depthlab_usb::sdk::depth_preview(DepthMode::Infrared, &c, |_| panic!()).unwrap();
    }
}
