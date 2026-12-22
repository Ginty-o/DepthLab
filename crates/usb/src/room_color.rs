//! Evidence for a moving Room view after the ordinary white-light check.
//! A dark area can enter the image while previously illuminated surfaces
//! remain bright. Compare only identifiable overlapping surface patches.
const W: usize = 120;
const H: usize = 75;
const SIDE: usize = 7;
const AREA: usize = SIDE * SIDE;

fn reduce(y: &[u8]) -> Vec<u8> {
    let mut a = vec![0; W * H];
    for (row, src) in y.chunks_exact(W * 16 * 16).enumerate() {
        for x in 0..W {
            let mut sum = 0u32;
            for line in src.chunks_exact(W * 16) {
                sum += line[16 * x..16 * x + 16]
                    .iter()
                    .map(|&v| u32::from(v))
                    .sum::<u32>();
            }
            a[row * W + x] = ((sum + 128) / 256) as u8;
        }
    }
    a
}

#[derive(Default)]
pub(in crate::stream) struct Color {
    anchor: Option<(u64, Vec<u8>)>,
    evaluated: Option<(u64, Overlap)>,
}

impl Color {
    pub(in crate::stream) fn verify(
        &mut self,
        n: u64,
        y: &[u8],
        threshold: f64,
        normal: bool,
        structured: bool,
    ) -> bool {
        if normal {
            // Only the absolute check can establish or replace the anchor.
            if y.len() == 1920 * 1200 && self.anchor.as_ref().is_none_or(|(id, _)| *id != n) {
                self.anchor = Some((n, reduce(y)));
                self.evaluated = None;
            }
            return true;
        }
        let Some((id, anchor)) = &self.anchor else {
            return false;
        };
        if !structured || n <= *id || y.len() != 1920 * 1200 {
            return false;
        }
        if self.evaluated.as_ref().is_none_or(|(t, _)| *t != n) {
            self.evaluated = Some((n, overlap(anchor, &reduce(y))));
        }
        self.evaluated
            .as_ref()
            .is_some_and(|(_, o)| o.accepts(threshold))
    }

    pub(in crate::stream) fn detail(&self) -> String {
        format!(
            "white anchor={:?} overlap={:?}",
            self.anchor.as_ref().map(|(n, _)| *n),
            self.evaluated
        )
    }
}

#[derive(Default, Debug)]
struct Overlap {
    shift: [i32; 2],
    matches: usize,
    candidates: usize,
    regions: u32,
    before: f64,
    after: f64,
}

impl Overlap {
    fn accepts(&self, threshold: f64) -> bool {
        self.shift.iter().any(|v| v.abs() >= 2)
            && self.matches >= 24
            && self.matches * 3 >= self.candidates * 2
            && self.regions >= 6
            && self.before > threshold
            && self.after > threshold
            && self.after >= self.before * 0.94
    }
}

fn patch_mean(img: &[u8], i: usize) -> (f64, f64) {
    let mut sum = 0;
    let mut square = 0;
    for j in 0..SIDE {
        for &x in &img[i + j * W..i + j * W + SIDE] {
            let v = i32::from(x);
            sum += v;
            square += v * v;
        }
    }
    let mean = sum as f64 / AREA as f64;
    (mean, square as f64 / AREA as f64 - mean * mean)
}

// Keep absolute intensity. Normalizing the patches would hide a lost light.
fn locate(old: &[u8], new: &[u8], x: usize, y: usize) -> Option<([i32; 2], f64, f64)> {
    let a = y * W + x;
    let (before, var) = patch_mean(old, a);
    if before < 22. || var < 36. {
        return None;
    }
    let limit = (AREA as f64 * (0.85 * 0.85 * var).min(100.)) as i32;
    let mut best = limit + 1;
    let mut at = 0;
    let mut shortlist = Vec::new();
    for j in y.saturating_sub(10)..=(y + 10).min(H - SIDE) {
        'search: for i in x.saturating_sub(27)..=(x + 27).min(W - SIDE) {
            let b = j * W + i;
            let mut sum = 0;
            for k in 0..SIDE {
                for u in 0..SIDE {
                    let d = i32::from(old[a + W * k + u]) - i32::from(new[b + W * k + u]);
                    sum += d * d;
                }
                if sum * 100 > best * 115 {
                    continue 'search;
                }
            }
            shortlist.push((b, sum));
            if sum < best {
                at = b;
                best = sum;
            }
        }
    }
    if best > limit
        || shortlist.iter().any(|&(b, err)| {
            ((at % W).abs_diff(b % W) > 1 || (at / W).abs_diff(b / W) > 1)
                && err * 100 <= best * 115
        })
    {
        return None;
    }
    let (after, _) = patch_mean(new, at);
    if !(0.85..=1.20).contains(&(after / before)) {
        return None;
    }
    Some((
        [(at % W) as i32 - x as i32, (at / W) as i32 - y as i32],
        before,
        after,
    ))
}

fn overlap(old: &[u8], new: &[u8]) -> Overlap {
    let mut pairs = Vec::new();
    for y in (2..=H - SIDE).step_by(SIDE) {
        for x in (2..=W - SIDE).step_by(SIDE) {
            if let Some((shift, a, b)) = locate(old, new, x, y) {
                pairs.push((shift, a, b, (y * 4 / H) * 4 + (x * 4 / W)));
            }
        }
    }
    let mut result = Overlap {
        candidates: pairs.len(),
        ..Default::default()
    };
    if pairs.is_empty() {
        return result;
    }
    for k in 0..2 {
        let mid = pairs.len() / 2;
        result.shift[k] = pairs.select_nth_unstable_by_key(mid, |p| p.0[k]).1.0[k];
    }
    let mut tiles = 0u16;
    for (d, a, b, i) in pairs {
        if (0..2).all(|k| (d[k] - result.shift[k]).abs() <= 3) {
            result.matches += 1;
            result.before += a;
            result.after += b;
            tiles |= 1 << i;
        }
    }
    result.regions = tiles.count_ones();
    result.before /= result.matches.max(1) as f64;
    result.after /= result.matches.max(1) as f64;
    result
}

#[cfg(test)]
mod tests {
    use super::*;

    fn scene() -> Vec<u8> {
        let mut seed = 1u32;
        (0..W * H)
            .map(|_| {
                seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                25 + (seed >> 26) as u8
            })
            .collect()
    }
    fn pan(y: &[u8], shift: usize, dim: u8) -> Vec<u8> {
        let mut v = vec![0; W * H];
        for row in 0..H {
            for x in shift..W {
                v[row * W + x] = y[row * W + x - shift].saturating_sub(dim);
            }
        }
        v
    }
    fn full(y: &[u8]) -> Vec<u8> {
        (0..1920 * 1200)
            .map(|i| y[i / (1920 * 16) * W + (i % 1920) / 16])
            .collect()
    }
    #[test]
    fn white_continuity_needs_a_bright_anchor_motion_and_both_ir_views() {
        let anchor = scene();
        let shifted = full(&pan(&anchor, 22, 0));
        let mut c = Color::default();
        assert!(!c.verify(2, &shifted, 50., false, true));
        assert!(c.verify(3, &full(&anchor), 50., true, true));
        assert!(!c.verify(4, &shifted, 50., false, false));
        assert!(c.verify(4, &shifted, 50., false, true));
        // Supplemental matches cannot advance the brightness reference.
        assert!(!c.verify(5, &full(&pan(&anchor, 44, 0)), 50., false, true));
        assert_eq!(c.anchor.as_ref().unwrap().0, 3);
        assert!(!c.verify(6, &full(&pan(&anchor, 22, 7)), 50., false, true));
        assert!(!c.verify(7, &full(&anchor), 50., false, true));
    }
    #[test]
    fn reject_repeats_dark_frames_and_isolated_texture() {
        let a = scene();
        let periodic: Vec<_> = (0..W * H)
            .map(|i| if i % 4 == 0 { 90 } else { 20 })
            .collect();
        assert!(!overlap(&periodic, &pan(&periodic, 9, 0)).accepts(40.));
        assert!(!overlap(&a, &vec![0; W * H]).accepts(40.));
        let mut partial = pan(&a, 10, 0);
        partial[W * 10..].fill(0);
        assert!(!overlap(&a, &partial).accepts(40.));
        assert!(!overlap(&a, &pan(&a, 10, 0)).accepts(65.));
    }
}
