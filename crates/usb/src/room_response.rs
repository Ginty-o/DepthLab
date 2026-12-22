//! Extra evidence for continuous Room captures at a dim, fixed startup exposure.
//! Compare the same patches in each eye over time. This is an illumination
//! check, not feature matching, range estimation or proof of depth quality.
#[path = "room_color.rs"]
mod color;

const COLS: usize = 12;
const TILES: usize = 9 * COLS;
const WIDTH: usize = 1536;
// On a four pixel grid, keep both ends of each finite difference inside its tile.
const GROUPS: f64 = (31 * 31) as f64;
const MIN_TILES: usize = 24;
const MIN_RISE: f64 = 0.20;
const RISE_SIGMA: f64 = 8.;

#[derive(Default, Clone, Copy)]
struct Tile {
    mean: f64,
    contrast: f64,
    local_variation: f64,
}

fn sample(p: &[u8], tile: usize) -> Tile {
    // Adjacent rows (columns) should agree on a horizontal (vertical)
    // intensity change. Independent noise has zero expected cross product.
    let origin = (48 + 128 * (tile / COLS)) * WIDTH + 128 * (tile % COLS);
    let mut sum = 0;
    let mut gradients = 0;
    let mut variation = 0;
    for y in (0..124).step_by(4) {
        for x in (0..124).step_by(4) {
            let i = origin + y * WIDTH + x;
            let at = |offset: usize| i32::from(p[i + offset]);
            let (a, b, c) = (at(0), at(1), at(WIDTH));
            sum += a + b + c + at(WIDTH + 1);
            variation += (a - b).pow(2) + (a - c).pow(2);
            gradients +=
                (a - at(4)) * (c - at(WIDTH + 4)) + (a - at(4 * WIDTH)) * (b - at(4 * WIDTH + 1));
        }
    }
    Tile {
        mean: sum as f64 / (4. * GROUPS),
        contrast: gradients as f64 / (2. * GROUPS),
        local_variation: variation as f64 / (2. * GROUPS),
    }
}

// For a dim camera, measure the change against its own pre-light
// variation. A percentage of the dark offset is a poor noise estimate.
#[derive(Default, Clone, Copy)]
struct Reference {
    mean: f64,
    contrast: f64,
    mean_sq: f64,
    contrast_sq: f64,
}

impl Reference {
    fn accumulate(&mut self, tile: Tile) {
        self.mean += tile.mean / 15.;
        self.contrast += tile.contrast / 15.;
        self.mean_sq += tile.mean.powi(2) / 15.;
        self.contrast_sq += tile.contrast.powi(2) / 15.;
    }

    fn responds(&self, v: Tile) -> bool {
        let rise = v.mean - self.mean;
        // Require a real step above both quantization and ambient flicker.
        if rise <= MIN_RISE
            || rise.powi(2) <= RISE_SIGMA.powi(2) * (self.mean_sq - self.mean.powi(2))
        {
            return false;
        }
        // Subtract contrast expected from gain alone. Require the excess to
        // exceed both the pre-light variation and the current local noise.
        let gain = v.mean / self.mean.max(0.1);
        let excess = v.contrast - self.contrast.max(0.) * gain.powi(2);
        excess > 0.01
            && excess > 0.05 * v.local_variation
            && excess.powi(2) > 4. * (self.contrast_sq - self.contrast.powi(2))
    }
}

#[derive(Default)]
pub(super) struct Room {
    pub(super) verified: bool,
    pub(super) color: color::Color,
    ambient: Vec<[Reference; 2]>,
    required: [f64; 2],
    peak: usize,
    pub(super) onset: Option<u64>,
    blocked: Option<&'static str>,
    timely: bool,
    pub(super) evidence: Vec<bool>,
    residual: [u16; 2],
    common: usize,
}

impl Room {
    // Called only for a complete, synchronized pair. Keep evidence aligned
    // with the bounded brightness history even after rollover.
    pub(super) fn observe(&mut self, levels: &[[f64; 2]], pixels: [&[u8]; 2]) {
        let index = levels.len() - 1;
        debug_assert_eq!(self.evidence.len(), index);
        self.evidence.push(false);
        if self.blocked.is_some() || index < 10 {
            return;
        }
        if index < 25 {
            if index == 10 {
                self.ambient.resize(TILES, [Reference::default(); 2]);
            }
            for (t, baseline) in self.ambient.iter_mut().enumerate() {
                for k in 0..2 {
                    baseline[k].accumulate(sample(pixels[k], t));
                }
            }
            return;
        }
        let base = super::baseline(levels);
        if index == 25 {
            if (0..2).any(|k| {
                !(0.2..=4.).contains(&base[k])
                    || levels[10..25]
                        .iter()
                        .any(|p| (p[k] - base[k]).abs() > MIN_RISE)
            }) {
                self.blocked = Some("bright or unstable baseline");
                return;
            }
            self.required = [0, 1].map(|k| {
                let variance = levels[10..25]
                    .iter()
                    .map(|p| (p[k] - base[k]).powi(2))
                    .sum::<f64>()
                    / 15.;
                base[k] + MIN_RISE.max(RISE_SIGMA * variance.sqrt())
            });
        }
        let Some(onset) = self.onset else {
            // A transition before issuing the light commands cannot qualify.
            if (0..2).any(|k| (levels[index][k] - base[k]).abs() > MIN_RISE) {
                self.blocked = Some("change before command");
            }
            return;
        };
        // Six of eight by pair 13 requires the first hit within eight pairs
        // of the command. A single flash cannot arm a much later change.
        if !self.timely && index as u64 >= onset + 13 {
            self.blocked = Some("no sustained spatial response at onset");
            return;
        }
        let brighter = [0, 1].map(|k| levels[index][k] > self.required[k]);
        let mut hits = [0; 2];
        let (mut rows, mut cols) = (0u16, 0u16);
        self.common = 0;
        if brighter[0] || brighter[1] {
            for (t, baseline) in self.ambient.iter().enumerate() {
                let both = [0, 1].map(|k| {
                    let ok = brighter[k] && baseline[k].responds(sample(pixels[k], t));
                    hits[k] += usize::from(ok);
                    ok
                });
                if both == [true, true] {
                    self.common += 1;
                    rows |= 1 << (t / COLS);
                    cols |= 1 << (t % COLS);
                }
            }
        }
        for (mask, n) in self.residual.iter_mut().zip(hits) {
            *mask = (*mask << 1) | u16::from(n >= MIN_TILES);
        }
        self.peak = self.peak.max(self.common);
        if self.common >= MIN_TILES && rows.count_ones() >= 4 && cols.count_ones() >= 6 {
            self.evidence[index] = true;
            self.timely |= self.recent();
        }
    }

    pub(super) fn diagnostics(&self) -> String {
        format!(
            "room min means={:.3?} last joint tiles={}/{} peak={} recent={} status={}",
            self.required,
            self.common,
            TILES,
            self.peak,
            self.recent(),
            self.blocked.unwrap_or(if self.timely {
                "onset confirmed"
            } else {
                "pending"
            })
        )
    }

    pub(super) fn recent(&self) -> bool {
        self.evidence.iter().rev().take(8).filter(|&&v| v).count() >= 6
    }

    pub(super) fn residual(&self) -> bool {
        self.timely
            && self
                .residual
                .iter()
                .any(|bits| (bits & 0xfff).count_ones() >= 6)
    }
}

#[cfg(test)]
#[path = "room_response_tests.rs"]
mod tests;
