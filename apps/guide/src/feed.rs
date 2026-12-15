//! Never block the USB thread on fitting or the UI.
use depthlab_calibration::{fit, *};
use depthlab_usb::recording::{Decoder, Frame};
use std::{
    collections::VecDeque,
    io::Read,
    path::Path,
    sync::{
        Arc, Mutex,
        atomic::Ordering,
        mpsc::{self, SyncSender},
    },
    thread,
    time::Instant,
};
pub type Image = Arc<Mutex<Option<Vec<u8>>>>;
pub struct Reading {
    pub at: Instant,
    pub luma: f64,
    pub views: Views,
    pub hints: [depthlab_core::board::Hint; 3],
    pub pose: Option<Pose>,
    pub display: Option<Pose>,
    pub errors: [f64; 3],
}
type Stereo = (u32, Arc<Vec<u8>>, Arc<Vec<u8>>);
type Planes = [Arc<Vec<u8>>; 3];
type Window = VecDeque<Planes>;
pub struct Feed {
    pub control: Arc<depthlab_usb::sdk::GuideControl>,
    pub image: Image,
    pub rx: mpsc::Receiver<Reading>,
    pub task: Option<thread::JoinHandle<std::result::Result<(), String>>>,
}
impl Drop for Feed {
    fn drop(&mut self) {
        self.control.stop.store(true, Ordering::Relaxed);
        if let Some(t) = self.task.take() {
            let _ = t.join();
        }
    }
}
// Normalize changing room light and shadows only after native thresholds fail.
// Local background comes from sparse samples around each 48-pixel tile.
fn normalize(image: &[u8], w: usize) -> Vec<u8> {
    let h = image.len() / w;
    let mut out = vec![0; image.len()];
    for y in (0..h).step_by(48) {
        for x in (0..w).step_by(48) {
            let mut hist = [0usize; 256];
            let mut n = 0;
            for j in (y.saturating_sub(40)..(y + 88).min(h)).step_by(4) {
                for i in (x.saturating_sub(40)..(x + 88).min(w)).step_by(4) {
                    hist[image[j * w + i] as usize] += 1;
                    n += 1;
                }
            }
            let mut sum = 0;
            let bg = hist
                .iter()
                .position(|v| {
                    sum += v;
                    sum * 5 >= n * 4
                })
                .unwrap_or(255)
                .max(4);
            let gain = 46080 / bg;
            for j in y..(y + 48).min(h) {
                for i in x..(x + 48).min(w) {
                    out[j * w + i] = ((usize::from(image[j * w + i]) * gain) >> 8).min(255) as u8;
                }
            }
        }
    }
    out
}
pub(super) fn inspect(r: &Rig, q: &Window, at: Instant) -> Reading {
    tracked_inspect(r, q, at, None)
}
fn tracked_inspect(r: &Rig, q: &Window, at: Instant, prior: Option<Pose>) -> Reading {
    let expected = prior.map(|p| r.predict(p));
    let detect = |k: usize| {
        let mut hint = depthlab_core::board::Hint::default();
        let mut sum = vec![0u16; q[0][k].len()];
        for triple in q {
            for (s, p) in sum.iter_mut().zip(triple[k].iter()) {
                *s += *p as u16
            }
        }
        let n = q.len() as u16;
        let avg = sum
            .iter()
            .map(|&s| ((s + n / 2) / n) as u8)
            .collect::<Vec<_>>();
        let scaled;
        let (width, levels): (usize, &[u8]) = if k == 2 && {
            let mut hist = [0usize; 256];
            for &x in avg.iter().step_by(127) {
                hist[x as usize] += 1;
            }
            let mut n = 0;
            let bg = hist
                .iter()
                .position(|v| {
                    n += v;
                    n * 127 * 5 >= avg.len() * 4
                })
                .unwrap_or(255);
            scaled = [21, 28, 35, 42, 49, 56].map(|p| (bg * p / 100) as u8);
            bg >= 110
        } {
            (1920, &scaled)
        } else if k == 2 {
            (1920, &[16, 20, 24, 28, 32, 36, 40])
        } else {
            (1536, &[4, 5, 6, 7, 8])
        };
        let mut v = depthlab_core::board::observe(&avg, width, levels, &mut hint)
            .or_else(|| {
                if k == 2 || hint.count < 24 {
                    return None;
                }
                depthlab_core::board::dim_retry(&sum, n, width, &mut hint)
            })
            .or_else(|| {
                let mut alt = Default::default();
                let points = depthlab_core::board::observe(
                    &normalize(&avg, width),
                    width,
                    &[58, 78, 98, 118, 138],
                    &mut alt,
                );
                if points.is_some() || alt.count > hint.count {
                    hint = alt
                }
                points
            })
            .unwrap_or_default();
        let mut recovered = false;
        if v.is_empty()
            && hint.count < 28
            && let Some(ref predictions) = expected
        {
            let prior: Vec<_> = predictions[k]
                .iter()
                .map(|&[x, y]| [x, y - f64::from(k != 2)])
                .collect();
            if let Some(h) = depthlab_core::board::follow(&avg, width, levels, &prior) {
                recovered = true;
                hint = h;
            }
        }
        if v.is_empty() && ((24..40).contains(&hint.count) || recovered) {
            v = hint
                .measured
                .iter()
                .map(|p| p.unwrap_or([f64::NAN; 2]))
                .collect();
        }
        if k != 2 {
            for p in &mut v {
                p[1] += 1.
            }
        }
        (v, hint)
    };
    let results = thread::scope(|scope| {
        let left = scope.spawn(|| detect(0));
        let right = scope.spawn(|| detect(1));
        let texture = detect(2);
        [left.join().unwrap(), right.join().unwrap(), texture]
    });
    let hints = std::array::from_fn(|i| results[i].1);
    let views = results.map(|x| x.0);
    let pose = fit::locate(r, &views)
        .ok()
        .filter(|&p| fit::peak_error(r, p, &views) <= 6.);
    let luma = q.back().unwrap()[2]
        .iter()
        .step_by(67)
        .map(|&x| x as usize)
        .sum::<usize>() as f64
        / (1920. * 1200. / 67.);
    let errors = pose.map_or([f64::INFINITY; 3], |p| fit::rms(r, p, &views));
    Reading {
        views,
        luma,
        hints,
        pose,
        display: pose.or_else(|| fit::preview_pose(r, &hints)),
        errors,
        at,
    }
}
#[derive(Default)]
struct Assemble {
    left: Option<(u32, u32, Arc<Vec<u8>>)>,
    pair: Option<Stereo>,
    steady: bool,
    window: Window,
}
impl Assemble {
    fn push(
        &mut self,
        f: Frame<'_>,
        image: Option<&Image>,
        out: Option<&SyncSender<(Instant, Window)>>,
    ) -> Result<()> {
        let mono = || Arc::new(f.packet[1536..1536 * 1264].to_vec());
        match f.channel {
            0 => {
                self.left = Some((f.id, f.ticks, mono()));
            }
            1 => {
                let (id, tick, l) = self.left.take().ok_or("missing left")?;
                if id != f.id || tick != f.ticks {
                    return Err("stereo mismatch".into());
                }
                self.pair = Some((tick, l, mono()));
            }
            2 => {
                let Some((tick, l, r)) = self.pair.take() else {
                    return Ok(());
                };
                let y = &f.packet[64..64 + 1920 * 1200];
                if let Some(img) = image
                    && let Ok(mut slot) = img.try_lock()
                {
                    *slot = Some(
                        y.chunks_exact(3840)
                            .rev()
                            .flat_map(|row| {
                                row[..1920]
                                    .iter()
                                    .rev()
                                    .step_by(2)
                                    .map(|x| if self.steady { *x } else { x.saturating_mul(2) })
                            })
                            .collect(),
                    );
                }
                if f.ticks.wrapping_sub(tick) > 150 {
                    self.window.clear();
                    return Ok(());
                }
                if self.window.len() == 8 {
                    self.window.pop_front();
                }
                self.window.push_back([l, r, Arc::new(y.to_vec())]);
                if self.window.len() == 8
                    && let Some(tx) = out
                    && let Err(mpsc::TrySendError::Disconnected(_)) =
                        tx.try_send((Instant::now(), self.window.clone()))
                {
                    return Err("detector stopped".into());
                }
            }
            _ => return Err("unknown camera".into()),
        }
        Ok(())
    }
}
pub fn replay(path: &Path, rig: &Rig, image: Option<&Image>) -> Result<Reading> {
    let mut input = std::fs::File::open(path)?;
    let mut b = vec![0; 262144];
    let mut dec = Decoder::default();
    let mut state = Assemble::default();
    loop {
        let n = input.read(&mut b)?;
        if n == 0 {
            break;
        }
        dec.push(&b[..n], |f| state.push(f, image, None))?;
    }
    if state.window.len() != 8 {
        return Err("short recording".into());
    }
    state.window.drain(..6);
    Ok(inspect(rig, &state.window, Instant::now()))
}
#[cfg(windows)]
pub fn start(
    rig: Rig,
    seconds: Option<u64>,
    light: depthlab_usb::sdk::GuideLight,
    folder: std::path::PathBuf,
) -> Feed {
    let stop = Arc::new(depthlab_usb::sdk::GuideControl {
        light,
        ..Default::default()
    });
    let flag = stop.clone();
    let image = Image::default();
    let sink = image.clone();
    let (tx, rx) = mpsc::sync_channel(2);
    let task = thread::spawn(move || {
        let (send, receive) = mpsc::sync_channel::<(Instant, Window)>(0);
        let fit = thread::spawn(move || {
            let mut prior: Option<(Instant, Pose)> = None;
            let mut samples = super::samples::Sampler::new(folder);
            for (at, q) in receive {
                let mut q = q;
                q.drain(..q.len() - 2);
                let recent = prior
                    .filter(|(t, _)| at.duration_since(*t).as_millis() < 350)
                    .map(|x| x.1);
                let reading = tracked_inspect(&rig, &q, at, recent);
                if let Some(p) = reading.pose
                    && reading.errors.iter().all(|x| *x <= 1.8)
                {
                    prior = Some((at, p));
                }
                if light == depthlab_usb::sdk::GuideLight::SteadyWhite {
                    samples.offer(&reading, &q);
                }
                let _ = tx.try_send(reading);
            }
        });
        let mut state = Assemble {
            steady: light == depthlab_usb::sdk::GuideLight::SteadyWhite,
            ..Default::default()
        };
        let result = depthlab_usb::sdk::board_preview(seconds, &flag, |f| {
            state.push(f, Some(&sink), Some(&send))
        })
        .map_err(|e| e.to_string());
        drop(send);
        let fit_result = fit.join();
        result?;
        fit_result.map_err(|_| "fit thread failed".to_string())
    });
    Feed {
        control: stop,
        image,
        rx,
        task: Some(task),
    }
}

impl Reading {
    pub fn range(&self, rig: &Rig) -> Option<f64> {
        if let Some(p) = self.display {
            return Some(p[5]);
        }
        let mut estimates: Vec<_> = self
            .hints
            .iter()
            .enumerate()
            .filter(|(_, h)| h.count >= 24)
            .map(|(i, h)| PITCH * rig.lenses[i][0] / h.pitch)
            .filter(|z| (120.0..900.).contains(z))
            .collect();
        estimates.sort_by(f64::total_cmp);
        estimates.get(estimates.len() / 2).copied()
    }
    pub fn framing(&self) -> String {
        for (i, h) in self.hints.iter().enumerate() {
            if h.count < 24 {
                continue;
            }
            let [x, y, u, v] = h.limits;
            let (w, t) = if i == 2 {
                (1920., 1200.)
            } else {
                (1536., 1263.)
            };
            let margin = h.pitch * 0.17;
            for (room, dir) in [(x, "left"), (y, "up"), (w - u, "right"), (t - v, "down")] {
                if room < margin {
                    return format!("Move board {dir} in the preview");
                }
            }
        }
        "Center the board and hold still".into()
    }
}
