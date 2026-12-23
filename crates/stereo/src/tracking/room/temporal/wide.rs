//! Weak stationary walls. A 60 pixel window measures one angular sample.
//! No extrapolation to the rest of a patch. A boundary must blank out.
use super::*;
fn highpass(src: &[f32]) -> Vec<f32> {
    let mut tmp = vec![0.; W * H];
    for (row, dst) in src.chunks_exact(W).zip(tmp.chunks_exact_mut(W)) {
        for (k, v) in row.windows(7).enumerate() {
            dst[k + 3] = if v.iter().any(|&x| x < 0.) {
                f32::NAN
            } else {
                v.iter().sum::<f32>()
            };
        }
    }
    let mut out = vec![f32::NAN; W * H];
    for i in 3 * W..W * H - 3 * W {
        out[i] = src[i] - (0..7).map(|j| tmp[i + j * W - 3 * W]).sum::<f32>() / 49.;
    }
    out
}
fn correlate(a: &[f32], b: &[f32], i: usize) -> Option<(f32, f32)> {
    let mut xx = 0.;
    let mut scores = [-1f32; 61];
    let mut peak = 0;
    for (d, s) in scores.iter_mut().enumerate().skip(14) {
        let (mut ab, mut bb, mut aa) = ([0.; 10], [0.; 10], [0.; 10]);
        for row in (0..60).step_by(2) {
            let k = i + row * W - 30 * W - 30;
            let (x, y) = (&a[k..k + 60], &b[k - d..k - d + 60]);
            for j in (0..60).step_by(2) {
                let m = (j / 2) % 10;
                aa[m] += x[j] * x[j];
                ab[m] += x[j] * y[j];
                bb[m] += y[j] * y[j];
            }
        }
        if d == 14 {
            xx = aa.iter().sum::<f32>();
            if !(10. ..=9000.).contains(&xx) {
                return None;
            }
        }
        let yy = bb.iter().sum::<f32>();
        if !(0.35 * xx..=2.85 * xx).contains(&yy) {
            continue;
        }
        *s = ab.iter().sum::<f32>() / (xx * yy).sqrt();
    }
    for i in 14..scores.len() {
        if scores[i] > scores[peak] {
            peak = i;
        }
    }
    let s = scores[peak];
    if s < 0.17
        || !(15..60).contains(&peak)
        || scores
            .iter()
            .enumerate()
            .any(|(i, v)| i.abs_diff(peak) > 2 && *v > s - 0.065)
    {
        return None;
    }
    let (lo, hi) = (scores[peak - 1], scores[peak + 1]);
    let k = 2. * s - lo - hi;
    if lo <= -1. || hi <= -1. || k < 0.035 {
        return None;
    }
    Some((peak as f32 + 0.5 * (hi - lo) / k, s))
}
/// Only for a verified stationary mean. Each output requires a two-dimensional
/// group of neighboring windows and an unambiguous independent stereo peak.
pub fn stationary_wall(m: &Model, mean: &Rectified) -> Vec<Point> {
    let fb = (m.baseline * F) as f32;
    let (a, b) = (highpass(&mean.0), highpass(&mean.1));
    let mut obs = vec![];
    let mut z = vec![0.; NX * NY];
    for y in (48..H - 36).step_by(24) {
        for x in (108..W - 36).step_by(24) {
            let i = y * W + x;
            if let Some((d, c)) = correlate(&a, &b, i) {
                let slot = y / 24 * NX + x / 24;
                let mm = fb / d;
                if !(1150. ..=3400.).contains(&mm) {
                    continue;
                }
                z[slot] = mm;
                obs.push((slot, i, d, c));
            }
        }
    }
    obs.into_iter()
        .filter_map(|(slot, i, d, c)| {
            let (n, area) = neighbors(&z, slot, d, fb);
            (n >= 5 && area).then(|| m.point(i, d, c, mean.0[i]))
        })
        .collect()
}
