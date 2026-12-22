//! Scale-space corners and 4x4x8 gradient histograms for calibrated surface views.
//! Work one octave at a time. All scratch space belongs to the calling worker.
use nalgebra::{Matrix3, Vector3};
use std::f32::consts::{PI, TAU};

pub struct Key {
    pub uv: [f32; 2],
    pub light: f32,
    pub hist: [f32; 128],
    response: f32,
}
struct Peak {
    x: usize,
    y: usize,
    u: f32,
    v: f32,
    layer: usize,
    sigma: f32,
    response: f32,
}

fn blur(src: &[f32], w: usize, sigma: f32) -> Vec<f32> {
    let h = src.len() / w;
    let r = ((sigma * 3.5).round() as usize).max(1);
    let mut k: Vec<_> = (0..=r)
        .map(|i| (-0.5 * (i as f32 / sigma).powi(2)).exp())
        .collect();
    let sum = 2. * k.iter().sum::<f32>() - 1.;
    for a in &mut k {
        *a /= sum;
    }
    let mut tmp = vec![0.; src.len()];
    let mut out = tmp.clone();
    // Fixed-offset slices keep both passes vectorizable.
    let filter = |d: &mut [f32], s: &[f32], stride: usize| {
        for (o, &a) in d.iter_mut().zip(s) {
            *o = a * k[0];
        }
        for (i, &weight) in k.iter().enumerate().skip(1) {
            let j = i * stride;
            let end = s.len() - j;
            let right = &s[2 * j..];
            let left = &s[..s.len() - 2 * j];
            for ((o, &a), &b) in d[j..end].iter_mut().zip(left).zip(right) {
                *o += (a + b) * weight;
            }
            for l in 0..j {
                d[l] += (s[l % stride] + s[l + j]) * weight;
                d[end + l] += (s[end + l - j] + s[s.len() - stride + l % stride]) * weight;
            }
        }
    };
    for (d, s) in tmp.chunks_exact_mut(w).zip(src.chunks_exact(w)) {
        filter(d, s, 1);
    }
    debug_assert!(h > 2 * r && w > 2 * r);
    filter(&mut out, &tmp, w);
    out
}

fn refine(
    d: &[Vec<f32>],
    w: usize,
    mut x: usize,
    mut y: usize,
    mut s: usize,
    base: f32,
    threshold: f32,
) -> Option<Peak> {
    let h = d[0].len() / w;
    for _ in 0..5 {
        if s == 0 || s > 3 || x < 5 || x + 5 >= w || y < 5 || y + 5 >= h {
            return None;
        }
        let j = y * w + x;
        let (a, b, c) = (&d[s - 1], &d[s], &d[s + 1]);
        let v = b[j];
        let grad = Vector3::new(b[j + 1] - b[j - 1], b[j + w] - b[j - w], c[j] - a[j]) * 0.5;
        let xx = b[j + 1] + b[j - 1] - 2. * v;
        let yy = b[j + w] + b[j - w] - 2. * v;
        let ss = a[j] + c[j] - 2. * v;
        let xy = (b[j + w + 1] - b[j + w - 1] - b[j - w + 1] + b[j - w - 1]) * 0.25;
        let xs = (c[j + 1] - c[j - 1] - a[j + 1] + a[j - 1]) * 0.25;
        let ys = (c[j + w] - c[j - w] - a[j + w] + a[j - w]) * 0.25;
        let delta = Matrix3::new(xx, xy, xs, xy, yy, ys, xs, ys, ss).try_inverse()? * -grad;
        if !delta.iter().all(|v| v.is_finite() && v.abs() < 8.) {
            return None;
        }
        if delta.amax() < 0.5 {
            let response = (v + 0.5 * grad.dot(&delta)).abs();
            if response < threshold || (xx + yy).powi(2) >= 12.1 * (xx * yy - xy * xy) {
                return None;
            }
            return Some(Peak {
                x,
                y,
                u: x as f32 + delta.x,
                v: y as f32 + delta.y,
                layer: s,
                sigma: base * 2f32.powf((s as f32 + delta.z) / 3.),
                response,
            });
        }
        x = x.checked_add_signed(delta.x.round() as isize)?;
        y = y.checked_add_signed(delta.y.round() as isize)?;
        s = s.checked_add_signed(delta.z.round() as isize)?;
    }
    None
}

fn peaks(g: &[Vec<f32>], w: usize, base: f32, threshold: f32) -> Vec<Peak> {
    let h = g[0].len() / w;
    let d: Vec<Vec<f32>> = g
        .windows(2)
        .map(|q| q[1].iter().zip(&q[0]).map(|(a, b)| a - b).collect())
        .collect();
    let mut out = Vec::new();
    for s in 1..=3 {
        for y in 5..h - 5 {
            'pixel: for x in 5..w - 5 {
                let j = y * w + x;
                let v = d[s][j];
                if v.abs() < threshold * 0.5 {
                    continue;
                }
                if (v - d[s][j - 1]) * v <= 0. || (v - d[s][j + 1]) * v < 0. {
                    continue;
                }
                for m in &d[s - 1..=s + 1] {
                    for q in [j - w, j, j + w] {
                        if m[q - 1] * v > v * v || m[q] * v > v * v || m[q + 1] * v > v * v {
                            continue 'pixel;
                        }
                    }
                }
                if let Some(p) = refine(&d, w, x, y, s, base, threshold) {
                    out.push(p);
                }
            }
        }
    }
    out.sort_unstable_by_key(|p| (p.layer, p.x, p.y));
    out.dedup_by_key(|p| (p.layer, p.x, p.y));
    out.sort_by(|a, b| b.response.total_cmp(&a.response));
    out
}

fn gradients(p: &Peak, g: &[f32], w: usize, r: f32, mut f: impl FnMut(f32, f32, f32, f32)) {
    let h = g.len() / w;
    let rad = r.round() as usize;
    for y in p.y.saturating_sub(rad).max(1)..=(p.y + rad).min(h - 2) {
        for x in p.x.saturating_sub(rad).max(1)..=(p.x + rad).min(w - 2) {
            let j = y * w + x;
            let dx = g[j + 1] - g[j - 1];
            let dy = g[j + w] - g[j - w];
            let m = dx * dx + dy * dy;
            if m > 1e-8 {
                f(
                    x as f32 - p.x as f32,
                    y as f32 - p.y as f32,
                    dy.atan2(dx),
                    m.sqrt(),
                );
            }
        }
    }
}
fn describe(p: &Peak, g: &[f32], w: usize, scale: f32, light: f32, out: &mut Vec<Key>) {
    let mut h = [0f32; 36];
    gradients(p, g, w, 4.5 * p.sigma, |x, y, a, m| {
        let j = ((a * 36. / TAU).round() as i32).rem_euclid(36) as usize;
        h[j] += m * ((x * x + y * y) / (-4.5 * p.sigma * p.sigma)).exp();
    });
    let s: [f32; 36] = std::array::from_fn(|i| {
        h[(i + 34) % 36]
            + 4. * h[(i + 35) % 36]
            + 6. * h[i]
            + 4. * h[(i + 1) % 36]
            + h[(i + 2) % 36]
    });
    let limit = s.iter().copied().fold(0., f32::max) * 0.8;
    for i in 0..36 {
        let (l, v, r) = (s[(i + 35) % 36], s[i], s[(i + 1) % 36]);
        if v < limit || v <= l || v <= r {
            continue;
        }
        let a = (i as f32 + 0.5 * (l - r) / (l + r - 2. * v)) * TAU / 36.;
        let (sn, cs) = a.sin_cos();
        let step = p.sigma * 3.;
        let mut hist = [0f32; 128];
        gradients(p, g, w, step * 3.535_534, |x, y, b, m| {
            let u = (cs * x + sn * y) / step;
            let v = (cs * y - sn * x) / step;
            if u.abs() >= 2.5 || v.abs() >= 2.5 {
                return;
            }
            let weight = m * (-(u * u + v * v) * 0.125).exp();
            let (x, y, z) = (u + 1.5, v + 1.5, (b - a) * 4. / PI);
            let (ix, iy, iz) = (x.floor(), y.floor(), z.floor());
            let (fu, fv, fa) = (x - ix, y - iy, z - iz);
            for (j, t) in [(iy as i32, 1. - fv), (iy as i32 + 1, fv)] {
                for (i, s) in [(ix as i32, 1. - fu), (ix as i32 + 1, fu)] {
                    if (0..4).contains(&i) && (0..4).contains(&j) {
                        let k = ((j * 4 + i) * 8) as usize;
                        let b = (iz as i32).rem_euclid(8) as usize;
                        hist[k + b] += s * t * weight * (1. - fa);
                        hist[k + (b + 1) % 8] += s * t * weight * fa;
                    }
                }
            }
        });
        let norm = |h: &[f32]| h.iter().map(|a| a * a).sum::<f32>().sqrt();
        let clamp = norm(&hist) * 0.2;
        if clamp <= 1e-6 {
            continue;
        }
        for x in &mut hist {
            *x = x.min(clamp);
        }
        let mul = 512. / norm(&hist);
        for x in &mut hist {
            *x = (*x * mul).round().min(255.);
        }
        out.push(Key {
            uv: [p.u * scale, p.v * scale],
            light,
            hist,
            response: p.response,
        });
    }
}

pub fn detect(image: &[u8], width: usize, infrared: bool) -> Vec<Key> {
    let (base, threshold, limit) = if infrared {
        (1.2, 0.008 * 85., 1600)
    } else {
        (0.9, 0.020 * 85., 2600)
    };
    let mut w = width;
    let mut input: Vec<_> = image
        .iter()
        .map(|&p| {
            if infrared {
                ((p as f32).ln_1p() * 48.).min(255.).floor()
            } else {
                p as f32
            }
        })
        .collect();
    if infrared {
        input = blur(&input, w, 2.2);
    }
    let mut plane = blur(&input, w, (base * base - 0.25f32).sqrt());
    let mut out: Vec<Key> = Vec::new();
    let mut scale = 1.;
    while w.min(plane.len() / w) >= 48 {
        let mut g = vec![plane];
        for i in 0..5 {
            let sigma = base * 2f32.powf(i as f32 / 3.) * (2f32.powf(2. / 3.) - 1.).sqrt();
            g.push(blur(&g[i], w, sigma));
        }
        for p in peaks(&g, w, base, threshold).into_iter().take(limit) {
            if out.len() >= limit && p.response < out[limit - 1].response {
                break;
            }
            let x = ((p.u * scale).round() as usize).min(width - 1);
            let y = ((p.v * scale).round() as usize).min(input.len() / width - 1);
            describe(&p, &g[p.layer], w, scale, input[y * width + x], &mut out);
        }
        out.sort_by(|a, b| b.response.total_cmp(&a.response));
        out.truncate(limit);
        let h = g[3].len() / w;
        plane = g[3]
            .chunks_exact(w)
            .step_by(2)
            .take(h / 2)
            .flat_map(|r| r.iter().step_by(2).take(w / 2))
            .copied()
            .collect();
        w /= 2;
        scale *= 2.;
    }
    out
}
