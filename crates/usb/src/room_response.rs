//! Extra evidence for continuous Room captures at a dim, fixed startup exposure.
//! Compare the same patches in each eye over time. This is an illumination
//! check, not feature matching, range estimation or proof of depth quality.
const COLS: usize = 12;
const TILES: usize = 9 * COLS;
const WIDTH: usize = 1536;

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
    for y in (0..128).step_by(8) {
        for x in (0..128).step_by(8) {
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
        mean: sum as f64 / 1024.,
        contrast: gradients as f64 / 512.,
        local_variation: variation as f64 / 512.,
    }
}

impl Tile {
    fn responds(self, base: Self) -> bool {
        // A gain change alone scales the gradient product quadratically.
        let gain = self.mean / base.mean.max(0.1);
        self.mean > 1.5 * base.mean + 0.1
            && self.contrast > base.contrast.max(0.) * gain * gain + 0.04
            // Reject isolated positive cross products in high-noise tiles.
            && self.contrast > 0.1 * self.local_variation
    }
}

#[derive(Default)]
pub(super) struct Room {
    ambient: Vec<[Tile; 2]>,
    pub(super) onset: Option<u64>,
    blocked: bool,
    timely: bool,
    pub(super) evidence: Vec<bool>,
    residual: [u16; 2],
    pub(super) common: usize,
}

impl Room {
    // Called only for a complete, synchronized pair. Keep evidence aligned
    // with the bounded brightness history even after rollover.
    pub(super) fn observe(&mut self, levels: &[[f64; 2]], pixels: [&[u8]; 2]) {
        self.evidence.push(false);
        let index = levels.len() - 1;
        if self.blocked || index < 10 {
            return;
        }
        if index < 25 {
            if index == 10 {
                self.ambient.resize(TILES, [Tile::default(); 2]);
            }
            for (t, baseline) in self.ambient.iter_mut().enumerate() {
                for k in 0..2 {
                    let v = sample(pixels[k], t);
                    baseline[k].mean += v.mean / 15.;
                    baseline[k].contrast += v.contrast / 15.;
                }
            }
            return;
        }
        let base = super::baseline(levels);
        if index == 25 {
            self.blocked = (0..2).any(|k| {
                !(0.2..=4.).contains(&base[k])
                    || levels[10..25].iter().any(|p| (p[k] - base[k]).abs() > 0.2)
            });
        }
        let Some(onset) = self.onset else {
            // A transition before issuing the light commands cannot qualify.
            self.blocked |= (0..2).any(|k| (levels[index][k] - base[k]).abs() > 0.2);
            return;
        };
        // Six of eight by pair 13 requires the first hit within eight pairs
        // of the command. A single flash cannot arm a much later change.
        if self.blocked || (!self.timely && index as u64 >= onset + 13) {
            self.blocked = true;
            return;
        }
        let brighter =
            [0, 1].map(|k| levels[index][k] > 1.5 * base[k] && levels[index][k] >= base[k] + 0.5);
        let mut hits = [0; 2];
        let (mut rows, mut cols) = (0u16, 0u16);
        self.common = 0;
        if brighter[0] || brighter[1] {
            for (t, baseline) in self.ambient.iter().enumerate() {
                let both = [0, 1].map(|k| {
                    let ok = brighter[k] && sample(pixels[k], t).responds(baseline[k]);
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
            *mask = (*mask << 1) | u16::from(n >= 24);
        }
        if self.common >= 24 && rows.count_ones() >= 4 && cols.count_ones() >= 6 {
            self.evidence[index] = true;
            self.timely |= self.recent();
        }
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
