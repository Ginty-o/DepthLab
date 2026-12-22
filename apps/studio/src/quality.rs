//! Per-build choice. A rebuild may use a different setting on the same recording.
use eframe::egui::{ComboBox, Ui};

#[derive(Default, Debug, Copy, Clone, PartialEq, Eq)]
pub enum Quality {
    Fast,
    #[default]
    Standard,
    Adaptive,
    High,
}

impl Quality {
    pub fn refined(self) -> bool {
        matches!(self, Self::Adaptive | Self::High)
    }
    fn label(self) -> &'static str {
        match self {
            Self::Fast => "Fast",
            Self::Standard => "Standard",
            Self::Adaptive => "Adaptive / 0.20 mm",
            Self::High => "High / 0.20 mm",
        }
    }
    fn hint(self) -> &'static str {
        match self {
            Self::Fast => "Build the base mesh only. Reprocess later for finer detail.",
            Self::Standard => "Build stereo detail at 0.38 mm where memory permits.",
            Self::Adaptive => {
                "Check neighboring views. Sample flat areas more sparsely and use a 0.20 mm output grid."
            }
            Self::High => {
                "Check neighboring views and sample every 0.20 mm grid node. Uses more time and memory."
            }
        }
    }
    pub fn picker(&mut self, ui: &mut Ui) {
        ComboBox::from_id_salt("mesh-quality")
            .selected_text(self.label())
            .width(155.)
            .show_ui(ui, |ui| {
                for q in [Self::Fast, Self::Standard, Self::Adaptive, Self::High] {
                    ui.selectable_value(self, q, q.label())
                        .on_hover_text(q.hint());
                }
            })
            .response
            .on_hover_text(self.hint());
    }
    pub fn setup(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            ui.strong("Mesh quality");
            self.picker(ui);
        });
        ui.small(self.hint());
        if self.refined() {
            ui.small(
                "Grid spacing describes sampling. If memory runs low, Studio tries a coarser mesh.",
            );
        }
    }
}
