//! Ambient sticker fast path. Find dark disks on bright backings, then verify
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
                    peaks.push((delta, x, y));
                }
            }
        }
    }
    peaks.sort_unstable_by(|a, b| b.cmp(a));
    let mut heads: Vec<(usize, usize)> = vec![];
    let mut out = vec![];
    let levels = (2..82).step_by(2).collect::<Vec<_>>();
    for (_, x, y) in peaks {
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
                    .map(|v| v.saturating_mul(8)),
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
