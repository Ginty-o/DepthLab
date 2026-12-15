//! Zero-mean normalized cross-correlation with rolling vertical sums.
//! Each worker owns its rows. Cost memory scales with width and disparity count.
use super::{H, W};
const R: usize = 5;
const N: f32 = ((R * 2 + 1) * (R * 2 + 1)) as f32;
type Match = (f32, f32);
#[derive(Clone, Copy, Default)]
struct Sum([f32; 6]);
impl Sum {
    fn add(&mut self, l: f32, r: f32, s: f32) {
        if l < 0. || r < 0. {
            self.0[5] += s;
            return;
        }
        let a = l * s;
        let b = r * s;
        self.0[0] += a;
        self.0[1] += b;
        self.0[2] += a * l;
        self.0[3] += b * r;
        self.0[4] += a * r;
    }
    fn score(self, n: f32) -> f32 {
        let [x, y, a, b, c, bad] = self.0;
        let xx = n * a - x * x;
        let yy = n * b - y * y;
        if bad != 0. || xx < 4. * n * n || yy < 4. * n * n {
            return -1.;
        }
        ((n * c - x * y) / (xx * yy).sqrt()).clamp(-1., 1.)
    }
}
fn stripe<const RY: usize, const RX: usize>(
    left: &[f32],
    right: &[f32],
    lo: usize,
    hi: usize,
    start: usize,
    rows: &mut [Match],
) {
    let n = hi - lo + 1;
    let mut cols = vec![Sum::default(); n * W];
    let mut cost = vec![-1.; n * W];
    for (row, out) in rows.chunks_exact_mut(W).enumerate() {
        let y = row + start;
        if y < RY || y + RY >= H {
            continue;
        }
        let mut best = [(-1., 0usize); W];
        let mut reverse = best;
        for d in lo..=hi {
            let base = (d - lo) * W;
            let col = &mut cols[base..base + W];
            let mut update = |j: usize, s: f32| {
                let l = &left[j * W..(j + 1) * W];
                let r = &right[j * W..(j + 1) * W];
                for x in d..W {
                    col[x].add(l[x], r[x - d], s);
                }
            };
            if RY != R {
                // Slanted patch hypothesis. A change of -1.5 disparity pixels per row.
                col.fill(Sum::default());
                for j in y - RY..=y + RY {
                    let shift = (j as isize - y as isize) as f32 * 1.5;
                    for x in d..W {
                        let u = (x - d) as f32 + shift;
                        let v = if (0.0..(W - 1) as f32).contains(&u) {
                            let p = j * W + u as usize;
                            if right[p] < 0. || right[p + 1] < 0. {
                                -1.
                            } else {
                                right[p] + u.fract() * (right[p + 1] - right[p])
                            }
                        } else {
                            -1.
                        };
                        col[x].add(left[j * W + x], v, 1.);
                    }
                }
            } else if row == 0 || y == RY {
                for j in y - RY..=y + RY {
                    update(j, 1.);
                }
            } else {
                update(y - RY - 1, -1.);
                update(y + RY, 1.);
            }
            let mut sum = Sum::default();
            for x in d..W {
                for k in 0..6 {
                    sum.0[k] += col[x].0[k];
                }
                if x < d + 2 * RX {
                    continue;
                }
                let u = x - RX;
                let c = sum.score(((2 * RX + 1) * (2 * RY + 1)) as f32);
                cost[base + u] = c;
                if c > best[u].0 {
                    best[u] = (c, d);
                }
                if c > reverse[u - d].0 {
                    reverse[u - d] = (c, d);
                }
                for k in 0..6 {
                    sum.0[k] -= col[x - 2 * RX].0[k];
                }
            }
        }
        for (x, &(c, d)) in best.iter().enumerate() {
            if c < 0.72 || d <= lo || d >= hi || reverse[x - d].1.abs_diff(d) > 1 {
                continue;
            }
            let at = |i: usize| cost[(i - lo) * W + x];
            if (lo..=hi).any(|i| i.abs_diff(d) > 2 && at(i) > c - 0.065) {
                continue;
            }
            let (a, b) = (at(d - 1), at(d + 1));
            let delta = if a > -1. && b > -1. && 2. * c > a + b {
                0.5 * (b - a) / (2. * c - a - b)
            } else {
                0.
            };
            out[x] = (d as f32 + delta.clamp(-0.5, 0.5), c);
        }
    }
}
// Fit a linear blend of two neighboring right patches to the left one.
// Centered covariances remove offsets, and the weight ratio removes gain.
fn refine(l: &[f32], r: &[f32], i: usize, d: f32, c: f32) -> Match {
    let base = d.round() as usize;
    let dir = if d >= base as f32 { 1isize } else { -1 };
    if i % W <= base + R || i % W >= W - R - 1 {
        return (d, c);
    }
    let mut sums = [0f64; 9];
    for row in 0..=2 * R {
        let start = i - R * W - R + row * W;
        for j in start..=start + 2 * R {
            let x = l[j] as f64;
            let a = r[j - base] as f64;
            let b = r[(j - base).wrapping_add_signed(-dir)] as f64;
            if b < 0. {
                return (d, c);
            }
            for (v, u) in sums
                .iter_mut()
                .zip([x, a, b, x * x, a * a, b * b, a * b, x * a, x * b])
            {
                *v += u
            }
        }
    }
    let [x, a, b, xx, aa, bb, ab, xa, xb] = sums;
    let n = N as f64;
    let (aa, bb, ab, xa, xb) = (
        aa - a * a / n,
        bb - b * b / n,
        ab - a * b / n,
        xa - x * a / n,
        xb - x * b / n,
    );
    let da = bb * xa - ab * xb;
    let db = aa * xb - ab * xa;
    if da <= 0. || db <= 0. || db > 1.5 * da {
        return (d, c);
    }
    let t = db / (da + db);
    let u = 1. - t;
    let corr =
        (xa * u + xb * t) / ((xx - x * x / n) * (u * u * aa + 2. * u * t * ab + t * t * bb)).sqrt();
    if !corr.is_finite() || corr < c as f64 {
        return (d, c);
    }
    (base as f32 + dir as f32 * t as f32, corr.min(1.) as f32)
}
pub(super) fn estimate(l: &[f32], r: &[f32], lo: usize, hi: usize) -> Vec<Match> {
    let mut full = pass::<R, R>(l, r, lo, hi);
    let thin = pass::<2, 7>(l, r, lo, hi);
    for (a, b) in full.iter_mut().zip(thin) {
        if a.0 == 0. && b.1 >= 0.75 {
            *a = b;
        }
    }
    full
}
fn pass<const RY: usize, const RX: usize>(
    l: &[f32],
    r: &[f32],
    lo: usize,
    hi: usize,
) -> Vec<Match> {
    let mut matches = vec![(0., 0.); W * H];
    let threads = std::thread::available_parallelism()
        .map_or(1, usize::from)
        .min(8);
    let step = H.div_ceil(threads);
    std::thread::scope(|s| {
        for (i, rows) in matches.chunks_mut(step * W).enumerate() {
            s.spawn(move || stripe::<RY, RX>(l, r, lo, hi, i * step, rows));
        }
    });
    let mut out = matches.clone();
    for (i, m) in out.iter_mut().enumerate() {
        if m.0 <= 0. {
            continue;
        }
        let count = [
            i - W - 1,
            i - W,
            i - W + 1,
            i - 1,
            i + 1,
            i + W - 1,
            i + W,
            i + W + 1,
        ]
        .iter()
        .filter(|&&j| {
            matches[j].0 > 0. && (matches[j].0 - m.0).abs() < if RY == R { 1.5 } else { 2.6 }
        })
        .count();
        if count < 5 {
            *m = (0., 0.);
        } else if RY == R {
            *m = refine(l, r, i, m.0, m.1);
        }
    }
    out
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn search_limits_are_rejected() {
        let mut seed = 137u32;
        let l: Vec<_> = (0..W * H)
            .map(|_| {
                seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                (seed >> 24) as f32
            })
            .collect();
        for (lo, hi) in [(65, 70), (495, 500)] {
            let mut r = l.clone();
            for (i, row) in r.chunks_mut(W).enumerate() {
                row.rotate_left([lo, lo + 1, hi - 1, hi][i / (H / 4)]);
            }
            let v = pass::<R, R>(&l, &r, lo, hi);
            for (k, d) in [0, lo + 1, hi - 1, 0].into_iter().enumerate() {
                let j = (k * H / 4 + 80) * W + 650;
                assert!((v[j].0 - d as f32).abs() < 0.1);
            }
        }
    }
    #[test]
    fn near_slanted_patch() {
        let mut seed = 8u32;
        let l: Vec<_> = (0..W * H)
            .map(|_| {
                seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                (seed >> 24) as f32
            })
            .collect();
        let mut r = l.clone();
        for (y, row) in r.chunks_mut(W).enumerate() {
            row.rotate_left(465 - (y % 32) * 3 / 2);
        }
        let v = pass::<2, 7>(&l, &r, 412, 480);
        let i = W * 16 + 600;
        assert!((v[i].0 - 441.).abs() < 0.5);
    }
    #[test]
    fn known_shift_and_blank() {
        let mut seed = 42u32;
        let l: Vec<_> = (0..W * H)
            .map(|_| {
                seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                (seed >> 24) as f32
            })
            .collect();
        let mut r = l.clone();
        for row in r.chunks_mut(W) {
            row.rotate_left(14);
        }
        let m = estimate(&l, &r, 10, 18);
        assert!(m.iter().filter(|p| (p.0 - 14.).abs() < 0.1).count() > W * H * 9 / 10);
        let mut shifted = l.clone();
        for i in 1..shifted.len() {
            shifted[i] = 0.65 * l[i] + 0.35 * l[i - 1];
        }
        let (d, c) = refine(&shifted, &r, 80 * W + 140, 14.2, 0.72);
        assert!((d - 14.35).abs() < 0.001 && c > 0.999);
        let empty = vec![5.; W * H];
        assert!(estimate(&empty, &empty, 10, 18).iter().all(|p| p.0 == 0.));
    }
}
