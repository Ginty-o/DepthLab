//! Ambient and IR sticker fast path. Find dark disks on bright backings, then verify
//! the inner aperture at native resolution with the existing annulus detector.
const W: usize = 1536;
pub fn find(raw: &[u8]) -> Vec<([f64; 2], f64, usize)> {
    if raw.len() != W * 1263 {
        return vec![];
    }
    let mut peaks = vec![];
    for r in [12usize, 16, 20, 24] {
        let offsets = |v: usize| {
            let v = v as isize;
            let s = (v * 71 + 50) / 100;
            let w = W as isize;
            [
                v,
                -v,
                v * w,
                -v * w,
                s * (w + 1),
                s * (w - 1),
                -s * (w + 1),
                -s * (w - 1),
            ]
        };
        let inner = offsets(r);
        let outer = offsets(r * 3 / 2);
        for y in (40..1263 - 40).step_by(4) {
            for x in (40..W - 40).step_by(4) {
                let i = x + y * W;
                let mut delta = 0;
                let mut miss = 0;
                for j in 0..8 {
                    let d = raw[i.wrapping_add_signed(outer[j])] as i32
                        - raw[i.wrapping_add_signed(inner[j])] as i32;
                    if d < 2 {
                        miss += 1;
                        if miss > 1 {
                            break;
                        }
                    }
                    delta += d.clamp(-2, 8);
                }
                if miss <= 1 && delta >= 23 {
                    // IR speckle can saturate the entire candidate budget.
                    // Prefer a bright aperture AND backing against the dark band.
                    let mean = |indices: [isize; 8]| {
                        indices
                            .iter()
                            .map(|&d| raw[i.wrapping_add_signed(d)] as i32)
                            .sum::<i32>()
                    };
                    let core = mean(offsets(3));
                    let band = mean(inner);
                    let field = mean(outer);
                    let contrast = core.min(field) - band;
                    let priority = if contrast > 8 {
                        100 * contrast / (core.min(field) + 8)
                    } else {
                        0
                    };
                    // Gain intended for ambient captures clips the dark band under IR.
                    let bright = core > 400 && core > band * 3;
                    peaks.push((
                        delta + priority * 2 + if bright { 120 } else { 0 },
                        x,
                        y,
                        bright,
                    ));
                }
            }
        }
    }
    peaks.sort_unstable_by(|a, b| b.cmp(a));
    let mut heads: Vec<(usize, usize)> = vec![];
    let mut out = vec![];
    let levels = (2..82).step_by(2).collect::<Vec<_>>();
    for (_, x, y, bright) in peaks {
        if heads
            .iter()
            .any(|&(a, b)| x.abs_diff(a) < 22 && y.abs_diff(b) < 22)
        {
            continue;
        }
        if heads.len() >= 64 {
            break;
        }
        heads.push((x, y));
        let mut tile = Vec::with_capacity(80 * 80);
        for k in y - 40..y + 40 {
            tile.extend(
                raw[k * W + x - 40..k * W + x + 40]
                    .iter()
                    .map(|v| if bright { *v } else { v.saturating_mul(8) }),
            );
        }
        for ([a, b], d, n) in depthlab_core::board::annuli(&tile, 80, &levels) {
            if (a - 40.).abs() < 10. && (b - 40.).abs() < 10. {
                out.push(([a + x as f64 - 40., b + y as f64 - 40.], d, n));
            }
        }
    }
    out
}

#[test]
fn bright_distractors_do_not_evict_faint_ring() {
    let mut im = vec![26u8; W * 1263];
    // More high-contrast filled disks than available verification windows.
    for n in 0..108 {
        let x = 200 + n % 12 * 106;
        let y = 100 + n / 12 * 115;
        for a in -20i32..=20 {
            for b in -20i32..=20 {
                if a * a + b * b <= 400 {
                    im[(y + a) as usize * W + (x + b) as usize] = 1;
                }
            }
        }
    }
    for y in 64i32..=176 {
        for x in 44i32..=156 {
            let r = (x - 100).pow(2) + (y - 120).pow(2);
            im[y as usize * W + x as usize] = if (64..=256).contains(&r) { 1 } else { 7 };
        }
    }
    assert!(
        find(&im)
            .iter()
            .any(|([x, y], _, _)| (x - 100.).abs() < 1. && (y - 120.).abs() < 1.)
    );
}

#[test]
fn illuminated_ring_preserves_dark_band() {
    let mut pixels = vec![42u8; W * 1263];
    for x in -22i32..=22 {
        for y in -22i32..=22 {
            let d = x * x + y * y;
            pixels[(500 + y) as usize * W + (500 + x) as usize] = match d {
                0..=144 => {
                    if (x + y) % 4 == 0 {
                        90
                    } else {
                        210
                    }
                }
                145..=400 => 18,
                _ => 42,
            };
        }
    }
    let detected = find(&pixels);
    assert_eq!(detected.len(), 1);
    let ([x, y], _, _) = detected[0];
    assert!((x - 500.).abs() < 0.5 && (y - 500.).abs() < 0.5);
}
