//! State for the single reconstruction worker. No camera commands here.
use eframe::egui::*;
use std::{
    path::Path,
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    },
    time::Instant,
};
#[derive(Clone, Default)]
pub struct Requests {
    pub cancel: Arc<AtomicBool>,
    pub pause: Arc<AtomicBool>,
}
impl Requests {
    pub fn cancelled(&self) -> bool {
        self.cancel.load(Ordering::Acquire)
    }
    pub fn checkpoint(&self) -> depthlab_usb::Result<()> {
        if self.cancelled() {
            return Err("Reconstruction cancelled".into());
        }
        Ok(())
    }
}
pub struct Progress {
    since: Instant,
    poll: Instant,
    stage: usize,
    label: String,
    // Start time of detail and observed seconds for the first complete stage.
    detail: Option<Instant>,
    start_pair: Option<(usize, usize, Instant)>,
}
impl Default for Progress {
    fn default() -> Self {
        let now = Instant::now();
        Self {
            since: now,
            poll: now,
            stage: 1,
            label: "Building standard mesh".into(),
            detail: None,
            start_pair: None,
        }
    }
}
fn estimate(elapsed: f32, done: usize, total: usize) -> Option<u64> {
    (elapsed >= 1. && done > 0 && total > done && total < usize::MAX)
        .then(|| (elapsed * (total - done) as f32 / done as f32).ceil() as u64)
}
impl Progress {
    pub fn set_times(&mut self, standard: Option<Instant>, detail: Option<Instant>) {
        if let Some(t) = standard {
            self.since = t;
        }
        if detail.is_some() {
            self.detail = detail;
        }
    }
    pub fn ui(
        &mut self,
        ui: &mut Ui,
        dest: &Path,
        req: &Requests,
        detail: bool,
        requested: bool,
        standard: Option<(usize, usize, usize)>,
    ) {
        let now = Instant::now();
        let mut remaining = None;
        let mut ratio = 0.;
        if !detail && let Some((take, n, total)) = standard {
            self.label = match (take, total) {
                (0, _) => "Extracting and saving standard mesh".into(),
                (_, 0) => format!("Checking take {take}"),
                _ => format!("Standard mesh  /  take {take}  /  {n} of {total} pairs"),
            };
            if total > 0 {
                if self.start_pair.is_none_or(|(t, _, _)| t != take) {
                    self.start_pair = Some((take, n, now));
                }
                let (_, start, time) = self.start_pair.unwrap();
                remaining = estimate(
                    time.elapsed().as_secs_f32(),
                    n.saturating_sub(start),
                    total.saturating_sub(start),
                );
                ratio = n as f32 / total as f32;
            }
        }
        if detail {
            let d = self.detail.get_or_insert(now);
            if self.stage == 1 {
                self.stage = 2;
                self.label = "Checking recording".into();
            }
            if now >= self.poll {
                self.poll = now + std::time::Duration::from_millis(400);
                if let Ok(text) =
                    std::fs::read_to_string(dest.with_extension("detail").join("stage.txt"))
                    && let Some((n, label)) = text.split_once(' ')
                    && let Ok(n @ 2..=12) = n.parse::<usize>()
                {
                    self.stage = n;
                    self.label = label.trim().to_owned();
                }
            }
            // Relative stage weights from the E154 single-take replay. Fusion is
            // considerably longer than the verification and linking steps.
            let percent = [0, 1, 13, 17, 30, 43, 45, 47, 90, 95, 99][self.stage - 2];
            ratio = percent as f32 / 100.;
            if percent >= 13 {
                remaining = estimate(d.elapsed().as_secs_f32(), percent, 100);
            }
        }
        ui.horizontal_wrapped(|ui| {
            if req.cancelled(){
                ui.colored_label(Color32::YELLOW,"Stopping at the next checkpoint");
            }else if self.stage<11 && ui.button("Cancel build").on_hover_text("The current step can take time. Recordings and completed meshes stay on disk.").clicked(){
                req.cancel.store(true,Ordering::Release);
            }
            ui.spinner();
            ui.strong(&self.label);
            if requested{ui.small(format!("Step {} / 12",self.stage));}
            let secs=self.since.elapsed().as_secs();
            ui.monospace(format!("{}:{:02}",secs/60,secs%60));
            if let Some(left)=remaining && !req.cancelled(){
                ui.colored_label(super::MUTED,format!("~{}m {:02}s left in {}",left/60,left%60,if detail{"detail"}else{"this take"}));
            }
        });
        ui.add(
            ProgressBar::new(ratio.clamp(0., 1.))
                .fill(super::MINT)
                .desired_height(4.),
        );
    }
}
#[test]
fn checkpoint_and_estimate() {
    assert_eq!(estimate(5., 25, 100), Some(15));
    assert_eq!(estimate(0., 0, 0), None);
    let r = Requests::default();
    let j = r.clone();
    r.pause.store(true, Ordering::Release);
    assert!(j.checkpoint().is_ok());
    r.cancel.store(true, Ordering::Release);
    assert!(j.checkpoint().is_err());
}
