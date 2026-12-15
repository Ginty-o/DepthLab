mod feed;
mod overlay;
mod simulation;
use depthlab_calibration::{guide::*, *};
use eframe::egui::*;
use std::{
    path::{Path, PathBuf},
    sync::atomic::Ordering,
    time::{Duration, Instant},
};
struct App {
    rig: Rig,
    folder: PathBuf,
    index: usize,
    seconds: Option<u64>,
    feed: Option<feed::Feed>,
    texture: Option<TextureHandle>,
    last: Option<feed::Reading>,
    message: String,
    start: Instant,
    coverage: Progress,
    paused: bool,
    ending: bool,
    failed: bool,
    replay: bool,
}
impl App {
    fn begin(&mut self) {
        self.start = Instant::now();
        self.message = "Checking USB and cooling…".into();
        self.ending = false;
        self.last = None;
        self.texture = None;
        self.paused = false;
        self.feed = Some(feed::start(self.rig.clone(), self.seconds));
    }
    fn stop(&mut self) {
        if let Some(f) = &self.feed {
            f.stop.store(true, Ordering::Relaxed);
            self.ending = true;
            self.message = "Stopping cameras and checking USB…".into()
        }
    }
    fn update_feed(&mut self, ctx: &Context) {
        let Some(f) = &mut self.feed else { return };
        if let Ok(mut slot) = f.image.try_lock()
            && let Some(bytes) = slot.take()
        {
            let img = ColorImage::from_gray([960, 600], &bytes);
            if let Some(t) = &mut self.texture {
                t.set(img, TextureOptions::LINEAR)
            } else {
                self.texture = Some(ctx.load_texture("texture luma", img, TextureOptions::LINEAR));
            }
        }
        if f.task.as_ref().is_some_and(|t| t.is_finished()) {
            let result = f.task.take().unwrap().join();
            self.message = match result {
                Ok(Ok(())) if self.failed => {
                    "Save failed · USB idle · Check output directory".into()
                }
                Ok(Ok(())) => {
                    if self.index == 15 {
                        "15 poses saved · USB idle".into()
                    } else {
                        "USB idle · Start USB to continue".into()
                    }
                }
                Ok(Err(e)) => {
                    self.failed = true;
                    format!("Check scanner · {e}")
                }
                Err(_) => {
                    self.failed = true;
                    "Worker stopped unexpectedly. Check scanner.".into()
                }
            };
            self.feed = None;
            self.ending = false;
            self.last = None;
            self.texture = None;
            return;
        }
        if self.ending {
            return;
        }
        let Some(reading) = f.rx.try_iter().last() else {
            if self
                .last
                .as_ref()
                .is_some_and(|r| r.at.elapsed().as_secs_f32() > 1.0)
            {
                self.last = None;

                self.message = "Waiting for fresh frames…".into();
            }
            return;
        };
        if reading.at.elapsed().as_secs_f32() > 0.8 {
            return;
        }
        let counts = reading.hints.map(|h| h.count);
        if self.last.is_none()
            || self.last.as_ref().is_some_and(|r| {
                r.at.duration_since(self.start).as_secs()
                    != reading.at.duration_since(self.start).as_secs()
            })
        {
            println!(
                "target={} counts={counts:?} xyz_tilt={:.1?} rms={:.2?} latency_ms={}",
                self.index + 1,
                reading.pose.map(|p| ([p[3], p[4], p[5]], relative_tilt(p))),
                reading.errors,
                reading.at.elapsed().as_millis()
            );
        }
        let hint = if self.paused {
            Some("Paused · Continue when ready".into())
        } else if let Some(p) = reading.pose {
            if reading.errors.iter().any(|&x| !x.is_finite() || x > 1.8) {
                Some("Hold still · Check board alignment".into())
            } else {
                self.coverage.hint(p)
            }
        } else {
            Some(format!(
                "{} · L {}   R {}   Color {}",
                reading.framing(),
                counts[0],
                counts[1],
                counts[2]
            ))
        };
        if let Some(s) = hint {
            self.message = format!("{}  ·  {s}", PASSES[self.index / 3]);
        } else {
            let file = self.folder.join(format!("pose-{:02}.csv", self.index + 1));
            match save(&file, &reading.views) {
                Ok(()) => {
                    if let Some(p) = reading.pose {
                        self.coverage.saved.push(p);
                    }
                    self.index += 1;
                    println!("saved={} rms={:.3?}", self.index, reading.errors);
                    self.message = "Position saved".into();
                    if self.index == 15 {
                        self.stop()
                    }
                }
                Err(e) => {
                    eprintln!("Save failed {e}");
                    self.failed = true;
                    self.stop()
                }
            }
        }
        self.last = Some(reading);
    }
}
impl eframe::App for App {
    fn ui(&mut self, ui: &mut Ui, _frame: &mut eframe::Frame) {
        self.update_feed(ui.ctx());
        let running = self.feed.is_some();
        if running {
            ui.ctx().request_repaint_after(Duration::from_millis(30));
        }
        if self.replay {
            ui.ctx().request_repaint_after(Duration::from_millis(150));
            if self.start.elapsed().as_secs() > 24 || ui.input(|i| i.key_pressed(Key::Escape)) {
                ui.ctx().send_viewport_cmd(ViewportCommand::Close);
            }
        }
        if ui.input(|i| i.key_pressed(Key::Escape)) {
            self.stop()
        }
        ui.visuals_mut().override_text_color = Some(Color32::WHITE);
        ui.visuals_mut().widgets.inactive.weak_bg_fill = Color32::from_rgb(39, 73, 86);
        ui.visuals_mut().widgets.hovered.weak_bg_fill = Color32::from_rgb(41, 95, 112);
        ui.horizontal(|ui| {
            ui.heading(RichText::new("DepthLab   /   Calibration").color(Color32::WHITE));
            ui.separator();
            ui.colored_label(overlay::ACTIVE, format!("{} / 15 saved", self.index));
            if running {
                if ui
                    .add_enabled(
                        !self.ending,
                        Button::new(if self.paused {
                            "Continue"
                        } else {
                            "Pause capture"
                        }),
                    )
                    .clicked()
                {
                    self.paused = !self.paused;
                }
                if self.seconds.is_none() {
                    ui.colored_label(overlay::ACTIVE, "Until complete");
                }
                if ui.button("Stop USB   Esc").clicked() {
                    self.stop()
                }
            } else if !self.replay
                && self.index < 15
                && !self.failed
                && ui.button("Start USB").clicked()
            {
                self.begin()
            }
        });
        ui.add_space(6.);
        ui.horizontal(|ui| {
            for (k, label) in PASSES.iter().enumerate() {
                let color = if k < self.index / 3 {
                    Color32::LIGHT_GREEN
                } else if k == self.index / 3 {
                    overlay::ACTIVE
                } else {
                    Color32::GRAY
                };
                ui.colored_label(
                    color,
                    RichText::new(format!("{}  {label}   ", k + 1)).size(17.),
                );
            }
        });
        ui.add_space(6.);
        ui.label(
            RichText::new(&self.message)
                .size(22.)
                .strong()
                .color(if self.failed {
                    Color32::LIGHT_RED
                } else {
                    Color32::WHITE
                }),
        );
        ui.add_space(6.);
        overlay::paint(ui, self);
    }
}
fn restore(folder: &Path, rig: &Rig) -> Result<Progress> {
    let mut coverage = Progress::default();
    let mut paths = std::fs::read_dir(folder)?
        .map(|entry| entry.map(|x| x.path()))
        .collect::<std::io::Result<Vec<_>>>()?;
    paths.sort();
    if !(1..15).contains(&paths.len()) {
        return Err("expected 1–14 saved positions".into());
    }
    for (i, path) in paths.iter().enumerate() {
        if path != &folder.join(format!("pose-{:02}.csv", i + 1)) {
            return Err("unexpected file or missing position".into());
        }
        let v = load(path)?;
        let p = fit::locate(rig, &v)?;
        if fit::rms(rig, p, &v)
            .iter()
            .any(|x| !x.is_finite() || *x > 1.8)
            || coverage.hint(p).is_some()
        {
            return Err(format!("incompatible position {}", i + 1).into());
        }
        coverage.saved.push(p);
    }
    Ok(coverage)
}
fn main() -> Result<()> {
    let a: Vec<_> = std::env::args_os().collect();
    if a.len() == 2 && a[1] == "simulate" {
        return simulation::run();
    }
    if a.len() < 4 {
        return Err("check FAST EP83... | live FAST NEW_DIRECTORY SECONDS --monitor-fan".into());
    }
    let rig = Rig::from_ccf(Path::new(&a[2]))?;
    if a[1] == "check" {
        for p in &a[3..] {
            let now = Instant::now();
            let r = feed::replay(Path::new(p), &rig, None)?;
            println!("range={:.1?} framing={}", r.range(&rig), r.framing());
            println!(
                "channels={:?} pose={:.3?} rms={:.3?} total_ms={}",
                r.hints.map(|h| h.count),
                r.pose,
                r.errors,
                now.elapsed().as_millis()
            );
        }
        return Ok(());
    }
    if a[1] == "validate-session" && a.len() == 4 {
        let progress = restore(Path::new(&a[3]), &rig)?;
        println!(
            "saved={} next={}",
            progress.saved.len(),
            PASSES[progress.saved.len() / 3]
        );
        return Ok(());
    }
    let resume = a[1] == "resume";
    let review = a[1] == "review" && a.len() == 4;
    if !review && ((!resume && a[1] != "live") || a.len() != 6 || a[5] != "--monitor-fan") {
        return Err("live FAST NEW_DIRECTORY SECONDS --monitor-fan".into());
    }
    let seconds = if review || a[4] == "until-done" {
        None
    } else {
        Some(a[4].to_str().ok_or("seconds")?.parse()?)
    };
    if seconds.is_some_and(|s| !(3..=120).contains(&s)) {
        return Err("3..120 seconds".into());
    }
    let folder = PathBuf::from(&a[3]);
    let coverage = if resume {
        restore(&folder, &rig)?
    } else {
        Progress::default()
    };
    let example = if review {
        let image = feed::Image::default();
        let read = feed::replay(&folder, &rig, Some(&image))?;
        let pixels = image.lock().unwrap().take().ok_or("no image")?;
        Some((read, pixels))
    } else {
        if !resume {
            std::fs::create_dir(&folder)?;
        }
        None
    };
    let options = eframe::NativeOptions {
        viewport: ViewportBuilder::default()
            .with_inner_size([1100., 850.])
            .with_min_inner_size([740., 610.]),
        ..Default::default()
    };
    eframe::run_native(
        "DepthLab · Board guide",
        options,
        Box::new(move |cc| {
            cc.egui_ctx.set_visuals(Visuals::dark());
            let mut app = App {
                rig,
                folder,
                index: coverage.saved.len(),
                seconds,
                feed: None,
                texture: None,
                last: None,
                start: Instant::now(),
                message: String::new(),
                coverage,
                paused: false,
                ending: false,
                failed: false,
                replay: review,
            };
            if let Some((reading, pixels)) = example {
                app.message = "Recorded pose   /   Offline review".into();
                app.last = Some(reading);
                app.texture = Some(cc.egui_ctx.load_texture(
                    "review",
                    ColorImage::from_gray([960, 600], &pixels),
                    TextureOptions::LINEAR,
                ));
            } else {
                app.begin();
            }
            Ok(Box::new(app))
        }),
    )?;
    Ok(())
}
