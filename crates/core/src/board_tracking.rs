//! Recover IDs from the last measured pose only when current ring geometry agrees.
use super::*;

// Opposite chords of an ellipse have collinear midpoints. Fit both
// diameters and intersect them. Discard the narrow, noisy ends.
pub(super) fn center(
    bounds: &[(usize, usize)],
    top: usize,
    left: usize,
    w: usize,
    initial: Point,
) -> Point {
    let mut columns = [(usize::MAX, 0); 150];
    for (j, &(a, b)) in bounds.iter().enumerate() {
        for c in &mut columns[a - left..=b - left] {
            c.0 = c.0.min(j);
            c.1 = j;
        }
    }
    let line = |edges: &[(usize, usize)], span: usize| {
        let (mut n, mut x, mut y, mut xx, mut xy) = (0., 0., 0., 0., 0.);
        for (i, &(a, b)) in edges.iter().enumerate() {
            if a > b || (b - a + 1) * 2 < span {
                continue;
            }
            let (u, v) = (i as f64, (a + b) as f64 * 0.5);
            n += 1.;
            x += u;
            y += v;
            xx += u * u;
            xy += u * v;
        }
        let slope = (n * xy - x * y) / (n * xx - x * x);
        (slope, (y - slope * x) / n)
    };
    let (a, b) = line(bounds, w);
    let (c, d) = line(&columns[..w], bounds.len());
    let x = (a * d + b - left as f64) / (1. - a * c);
    let p = [x + left as f64, c * x + d + top as f64];
    if distance(initial, p) < 0.75 {
        p
    } else {
        initial
    }
}

pub fn follow(img: &[u8], w: usize, levels: &[u8], expected: &[Point]) -> Option<Hint> {
    if expected.len() != 40 || w < 3 || !img.len().is_multiple_of(w) || img.len() / w < 3 {
        return None;
    }
    let pitch = distance(expected[18], expected[19]);
    if !(50.0..300.).contains(&pitch) {
        return None;
    }
    let mut best = Hint::default();
    for &level in levels {
        let q = rings(img, w, level);
        if !(28..=120).contains(&q.len()) {
            continue;
        }
        let mut used = vec![false; q.len()];
        let mut h = Hint {
            pitch,
            ..Default::default()
        };
        for (id, &p) in expected.iter().enumerate() {
            let big = [11, 25, 27, 30].contains(&id);
            let Some((index, r)) = q
                .iter()
                .enumerate()
                .filter(|(j, r)| {
                    let scale = r.d / pitch;
                    !used[*j]
                        && if big {
                            (0.40..0.78).contains(&scale)
                        } else {
                            (0.19..0.40).contains(&scale)
                        }
                })
                .min_by(|(_, a), (_, b)| distance(a.p, p).total_cmp(&distance(b.p, p)))
            else {
                continue;
            };
            if distance(r.p, p) < pitch * 0.22 {
                used[index] = true;
                h.measured[id] = Some(r.p);
                h.count += 1;
            }
        }
        if h.count < 28 || h.count <= best.count {
            continue;
        }
        let sites = grid();
        let pairs: Vec<_> = sites
            .iter()
            .zip(h.measured)
            .filter_map(|(&s, p)| p.map(|p| (s, p)))
            .collect();
        let Some(m) = fit(&pairs) else { continue };
        if pairs
            .iter()
            .any(|&(s, p)| distance(project(m, s), p) > pitch * 0.075)
        {
            continue;
        }
        h.center = project(m, [3., 2.]);
        h.limits = [
            f64::INFINITY,
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::NEG_INFINITY,
        ];
        for s in sites {
            let [x, y] = project(m, s);
            let [a, b, c, d] = h.limits;
            h.limits = [a.min(x), b.min(y), c.max(x), d.max(y)];
        }
        best = h;
    }
    (best.count >= 28).then_some(best)
}
