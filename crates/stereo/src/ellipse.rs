//! Bright apertures on dark rings under structured IR. All offsets are native pixels.
const W: usize = 1536;
type Hit = ([f64; 2], f64, usize);
pub fn find(raw: &[u8]) -> Vec<Hit> {
    search(raw, false)
}
pub fn oblique(raw: &[u8]) -> Vec<Hit> {
    search(raw, true)
}
fn search(raw: &[u8], wide: bool) -> Vec<Hit> {
    if raw.len() != W * 1263 {
        return vec![];
    }
    let mut peaks = Vec::new();
    let mut small = vec![0u16; 384 * 315];
    for (y, rows) in raw.chunks_exact(W * 4).enumerate() {
        for (x, val) in small[y * 384..(y + 1) * 384].iter_mut().enumerate() {
            for dy in 0..4 {
                let k = dy * W + x * 4;
                *val += rows[k..k + 4].iter().map(|b| *b as u16).sum::<u16>();
            }
        }
    }
    for y in 10..305 {
        for x in 10..374 {
            let i = y * 384 + x;
            let c = small[i] as i32;
            if c < 16 * 42 {
                continue;
            }
            let avg = |dx, dy| {
                [1, 384]
                    .iter()
                    .zip([dx, dy])
                    .map(|(a, b)| (small[i + a * b] + small[i - a * b]) as i32)
                    .sum::<i32>()
                    / 4
            };
            let center = avg(1usize, 1);
            if center < 16 * 37 {
                continue;
            }
            let mut rim = avg(4, 4).min(avg(4, 3)).min(avg(5, 4));
            if wide {
                rim = rim
                    .min(avg(3, 4))
                    .min(avg(3, 3))
                    .min(avg(5, 3))
                    .min(avg(3, 5));
            }
            if center > rim * 2 && rim < 16 * if wide { 96 } else { 55 } {
                peaks.push((center * 100 / (rim + 100), x * 4 + 2, y * 4 + 2));
            }
        }
    }
    peaks.sort_unstable_by(|a, b| b.cmp(a));
    let mut used: Vec<(usize, usize)> = vec![];
    let mut out = vec![];
    for (_, x, y) in peaks {
        if used
            .iter()
            .any(|&(a, b)| x.abs_diff(a) < 20 && y.abs_diff(b) < 20)
        {
            continue;
        }
        used.push((x, y));
        if let Some(hit) = ellipse(raw, x, y, wide) {
            out.push(hit)
        }
    }
    out
}
fn ellipse(raw: &[u8], x: usize, y: usize, wide: bool) -> Option<Hit> {
    const D: usize = 61;
    let mut sums = [0i32; D * D];
    for j in 1..D {
        let mut row = 0;
        for i in 1..D {
            row += raw[(y + j - 31) * W + x + i - 31] as i32;
            sums[j * D + i] = sums[(j - 1) * D + i] + row;
        }
    }
    let avg = |i: usize, j: usize, r: usize| {
        let a = (j - r) * D + i - r;
        let s = 2 * r + 1;
        (sums[a] + sums[a + s * D + s] - sums[a + s] - sums[a + s * D]) as f64 / (s * s) as f64
    };
    let core = avg(30, 30, 5);
    let mut cx = 30.;
    let mut cy = 30.;
    let mut xx = 0.;
    let mut yy = 0.;
    let mut xy = 0.;
    // Iterate around a bounded disk to avoid absorbing nearby bright surfaces.
    for pass in 0..3 {
        let mut n = 0.;
        let mut sx = 0.;
        let mut sy = 0.;
        xx = 0.;
        yy = 0.;
        xy = 0.;
        let threshold = if wide && core > 165. {
            core * 0.68
        } else {
            (core * 0.41).clamp(30., 80.)
        };
        for j in 6..55 {
            for i in 6..55 {
                let dx = i as f64 - cx;
                let dy = j as f64 - cy;
                if dx * dx + dy * dy
                    > if wide && core > 165. {
                        289.
                    } else if pass == 0 {
                        225.
                    } else {
                        196.
                    }
                {
                    continue;
                }
                let v = avg(i, j, 2);
                let w = ((v - threshold) / (threshold * 0.55) + 0.5).clamp(0., 1.);
                n += w;
                sx += w * dx;
                sy += w * dy;
                xx += w * dx * dx;
                yy += w * dy * dy;
                xy += w * dx * dy;
            }
        }
        if n < if wide { 78. } else { 105. } || n > if wide && core > 165. { 850. } else { 600. } {
            return None;
        }
        cx += sx / n;
        cy += sy / n;
        xx = 4. * (xx / n - (sx / n).powi(2));
        yy = 4. * (yy / n - (sy / n).powi(2));
        xy = 4. * (xy / n - sx * sy / n / n);
    }
    let delta = ((xx - yy).powi(2) + 4. * xy * xy).sqrt();
    let a = ((xx + yy + delta) * 0.5).sqrt();
    let b = ((xx + yy - delta) * 0.5).sqrt();
    if !(7.5..=if wide { 17.5 } else { 15. }).contains(&a)
        || b < a * if wide { 0.32 } else { 0.43 }
        || !b.is_finite()
    {
        return None;
    }
    let (sn, cs) = (0.5 * (2. * xy).atan2(xx - yy)).sin_cos();
    let mut ok = 0;
    let mut dark = 0.;
    for k in 0..24 {
        let (v, u) = (k as f64 * std::f64::consts::TAU / 24.).sin_cos();
        let dx = cs * a * u - sn * b * v;
        let dy = sn * a * u + cs * b * v;
        let sample = |scale: f64| {
            avg(
                (cx + scale * dx).round().clamp(2., 57.) as usize,
                (cy + scale * dy).round().clamp(2., 57.) as usize,
                2,
            )
        };
        let rim = sample(1.28).min(sample(1.46));
        dark += rim;
        if sample(0.6) > rim * 1.6 && sample(1.95) > rim * 1.12 {
            ok += 1
        }
    }
    if ok < if wide { 12 } else { 15 } || dark / 24. > core * if wide { 0.64 } else { 0.52 } {
        return None;
    }
    Some((
        [cx + x as f64 - 30., cy + y as f64 - 30.],
        2. * (a * b).sqrt(),
        ok,
    ))
}

#[test]
fn full_field_keeps_more_than_sixty_four_rings() {
    let mut raw = vec![100u8; 1263 * W];
    for i in 0..80 {
        let (x, y) = (90 + i % 10 * 138, 90 + i / 10 * 140);
        for dy in -25..=25i32 {
            for dx in -25..=25i32 {
                let d = dx * dx + dy * dy;
                raw[(y + dy) as usize * W + (x + dx) as usize] = if d <= 144 {
                    245
                } else if d <= 400 {
                    15
                } else {
                    100
                };
            }
        }
    }
    assert_eq!(find(&raw).len(), 80);
}

#[test]
fn saturated_large_ring() {
    let mut raw = vec![100u8; 1263 * W];
    for y in 550..650i32 {
        for x in 750..850i32 {
            let r = (x - 800).pow(2) + (y - 600).pow(2);
            raw[y as usize * W + x as usize] = if r <= 196 {
                255
            } else if r <= 400 {
                25
            } else {
                100
            };
        }
    }
    let hits = oblique(&raw);
    assert_eq!(hits.len(), 1);
    assert!((hits[0].0[0] - 800.).abs() < 0.5);
    assert!(oblique(&vec![255u8; 1263 * W]).is_empty());
}
#[test]
fn rotated_foreshortened_target_and_blank() {
    let mut raw = vec![35u8; 1263 * W];
    assert!(find(&raw).is_empty());
    for dy in -30..=30i32 {
        for dx in -30..=30i32 {
            let x = 0.96 * dx as f64 + 0.28 * dy as f64;
            let y = 0.96 * dy as f64 - 0.28 * dx as f64;
            let d = (x / 12.).powi(2) + (y / 8.).powi(2);
            raw[(600 + dy) as usize * W + (800 + dx) as usize] = if d < 1. {
                if (dx + dy) % 3 == 0 { 230 } else { 95 }
            } else if d < 2.8 {
                9
            } else {
                35
            };
        }
    }
    let hits = find(&raw);
    assert_eq!(hits.len(), 1);
    let ([x, y], _, _) = hits[0];
    assert!((x - 800.).abs() < 0.5 && (y - 600.).abs() < 0.5);
}
