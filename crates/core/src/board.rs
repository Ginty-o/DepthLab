//! E70 ring board. IDs are local row-major site indices in upright board order.
#[path = "board_tracking.rs"]
mod tracking;
pub use tracking::follow;
type Point = [f64; 2];
pub fn grid() -> Vec<Point> {
    let mut sites = Vec::new();
    for y in 0..5 {
        for x in 0..=12 {
            if x % 2 == 0 || matches!((x, y), (5 | 7, 1) | (3 | 5 | 9, 3)) {
                sites.push([x as f64 / 2., y as f64]);
            }
        }
    }
    sites
}
#[derive(Clone, Copy, Debug)]
struct Ring {
    p: Point,
    d: f64,
}
fn distance(a: Point, b: Point) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}
// Flood dark components. The filled outer silhouette avoids weighting the bright center.
fn rings(img: &[u8], w: usize, level: u8) -> Vec<Ring> {
    let h = img.len() / w;
    let mut seen: Vec<bool> = img.iter().map(|&x| x > level).collect();
    let mut out = vec![];
    let mut todo = vec![];
    for i in 0..img.len() {
        if seen[i] {
            continue;
        }
        seen[i] = true;
        todo.push(i);
        let (mut l, mut r, mut top, mut bot) = (w, 0, h, 0);
        let mut n = 0;
        let mut bounds = [(usize::MAX, 0usize); 150];
        while let Some(j) = todo.pop() {
            let (x, y) = (j % w, j / w);
            l = l.min(x);
            r = r.max(x);
            top = top.min(y);
            bot = bot.max(y);
            n += 1;
            if y - top < 150 {
                let row = &mut bounds[y - top];
                row.0 = row.0.min(x);
                row.1 = row.1.max(x);
            }
            for k in [j.wrapping_sub(w), j + w, j.wrapping_sub(1), j + 1] {
                if k < img.len() && !seen[k] {
                    seen[k] = true;
                    todo.push(k);
                }
            }
        }
        let (dx, dy) = (r - l + 1, bot - top + 1);
        if l == 0
            || top == 0
            || bot + 1 == h
            || r + 1 == w
            || !(12..=145).contains(&dx)
            || !(12..=145).contains(&dy)
            || dx.min(dy) * 10 < dx.max(dy) * 6
        {
            continue;
        }
        let (mut sx, mut sy, mut area) = (0., 0., 0.);
        for (j, &(a, b)) in bounds[..dy].iter().enumerate() {
            let width = (b - a + 1) as f64;
            area += width;
            sx += width * (a + b) as f64 / 2.;
            sy += width * (top + j) as f64;
        }
        if !(0.62..0.90).contains(&(area / (dx * dy) as f64))
            || !(0.28..0.91).contains(&(n as f64 / area))
        {
            continue;
        }
        let p = [sx / area, sy / area];
        if img[p[1].round() as usize * w + p[0].round() as usize] <= level {
            continue;
        }
        let p = tracking::center(&bounds[..dy], top, l, dx, p);
        out.push(Ring {
            p,
            d: (area * 4. / std::f64::consts::PI).sqrt(),
        });
    }
    out
}
fn blur(img: &[u8], w: usize) -> Vec<u8> {
    let mut smooth = img.to_vec();
    for (i, pixel) in smooth
        .iter_mut()
        .enumerate()
        .take(img.len() - w - 1)
        .skip(w + 1)
    {
        if i % w == 0 || i % w == w - 1 {
            continue;
        }
        let sum = |i: usize| img[i - 1] as u16 + 2 * img[i] as u16 + img[i + 1] as u16;
        *pixel = ((sum(i - w) + 2 * sum(i) + sum(i + w) + 8) / 16) as u8;
    }
    smooth
}

/// Loose annuli, without assigning board IDs. Diameter is area-equivalent pixels.
pub fn annuli(img: &[u8], w: usize, levels: &[u8]) -> Vec<([f64; 2], f64, usize)> {
    if w < 3 || !img.len().is_multiple_of(w) || img.len() / w < 3 {
        return vec![];
    }
    let smooth = blur(img, w);
    let mut groups: Vec<Vec<Ring>> = Vec::new();
    for &level in levels {
        for r in rings(&smooth, w, level) {
            if let Some(g) = groups
                .iter_mut()
                .find(|g| distance(g[0].p, r.p) < 3. && (g[0].d - r.d).abs() < 8.)
            {
                g.push(r);
            } else if groups.len() < 500 {
                groups.push(vec![r]);
            }
        }
    }
    groups
        .into_iter()
        .filter(|g| g.len() >= 2)
        .map(|mut g| {
            g.sort_by(|a, b| a.d.total_cmp(&b.d));
            let r = g[g.len() / 2];
            (r.p, r.d, g.len())
        })
        .collect()
}
/// Strict geometric assignment from clustered multi-threshold ring detections.
pub fn clustered_board(img: &[u8], w: usize, levels: &[u8]) -> Option<Vec<Point>> {
    let q = annuli(img, w, levels)
        .into_iter()
        .map(|(p, d, _)| Ring { p, d })
        .collect();
    match_rings(q, &mut Hint::default())
}
fn fit(pairs: &[(Point, Point)]) -> Option<[f64; 8]> {
    // Eight-parameter planar map, fixed bottom-right entry 1.
    let mut m = [[0.; 9]; 8];
    for &([x, y], [u, v]) in pairs {
        for a in [
            [x, y, 1., 0., 0., 0., -x * u, -y * u, u],
            [0., 0., 0., x, y, 1., -x * v, -y * v, v],
        ] {
            for i in 0..8 {
                for j in 0..9 {
                    m[i][j] += a[i] * a[j];
                }
            }
        }
    }
    for i in 0..8 {
        let pivot = (i..8).max_by(|&a, &b| m[a][i].abs().total_cmp(&m[b][i].abs()))?;
        m.swap(i, pivot);
        let d = m[i][i];
        if d.abs() < 1e-9 {
            return None;
        }
        for x in &mut m[i] {
            *x /= d;
        }
        let row = m[i];
        for (k, r) in m.iter_mut().enumerate() {
            if k != i {
                let f = r[i];
                for j in 0..9 {
                    r[j] -= row[j] * f;
                }
            }
        }
    }
    Some(m.map(|r| r[8]))
}
fn project(h: [f64; 8], [x, y]: Point) -> Point {
    let z = h[6] * x + h[7] * y + 1.;
    [
        (h[0] * x + h[1] * y + h[2]) / z,
        (h[3] * x + h[4] * y + h[5]) / z,
    ]
}
#[derive(Clone, Copy, Debug)]
pub struct Hint {
    pub measured: [Option<Point>; 40],
    pub count: usize,
    pub pitch: f64,
    pub center: [f64; 2],
    pub limits: [f64; 4],
}
impl Default for Hint {
    fn default() -> Self {
        Self {
            measured: [None; 40],
            count: 0,
            pitch: 0.,
            center: [0.; 2],
            limits: [0.; 4],
        }
    }
}
#[cfg(test)]
fn assign(q: Vec<Ring>) -> Option<Vec<Point>> {
    match_rings(q, &mut Hint::default())
}
fn match_rings(mut q: Vec<Ring>, hint: &mut Hint) -> Option<Vec<Point>> {
    if !(24..=100).contains(&q.len()) {
        return None;
    }
    q.sort_by(|a, b| a.d.total_cmp(&b.d));
    let size = q[q.len() / 2].d;
    let big: Vec<_> = q
        .iter()
        .filter(|r| r.d > 1.4 * size && r.d < 2.5 * size)
        .map(|r| r.p)
        .collect();
    if !(4..=10).contains(&big.len()) {
        return None;
    }
    let sites = grid();
    let mut solution = None;
    // Longest collinear run has three anchors. Its shorter gap defines +x.
    for &a in &big {
        for &b in &big {
            let pitch = distance(a, b) / 3.;
            if !(2.4..6.).contains(&(pitch / size)) {
                continue;
            }
            let step = [(b[0] - a[0]) / 3., (b[1] - a[1]) / 3.];
            let Some(&mid) = big
                .iter()
                .find(|&&p| distance(p, [a[0] + step[0], a[1] + step[1]]) < pitch * 0.22)
            else {
                continue;
            };
            for &top in big.iter().filter(|&&p| p != a && p != b && p != mid) {
                let down = [
                    (a[0] + b[0] - 2. * top[0]) / 4.,
                    (a[1] + b[1] - 2. * top[1]) / 4.,
                ];
                if step[0] * down[1] - step[1] * down[0] < 0.5 * pitch * pitch {
                    continue;
                }
                let mut h = [
                    step[0],
                    down[0],
                    a[0] - 1.5 * step[0] - 3. * down[0],
                    step[1],
                    down[1],
                    a[1] - 1.5 * step[1] - 3. * down[1],
                    0.,
                    0.,
                ];
                let mut pairs = vec![];
                for limit in [0.44, 0.24, 0.13, 0.09] {
                    pairs.clear();
                    let mut used = vec![false; q.len()];
                    for &s in &sites {
                        let pred = project(h, s);
                        let (i, d) = q
                            .iter()
                            .enumerate()
                            .map(|(i, r)| (i, distance(pred, r.p)))
                            .min_by(|a, b| a.1.total_cmp(&b.1))?;
                        if d < pitch * limit && !used[i] {
                            pairs.push((s, q[i].p));
                            used[i] = true;
                        }
                    }
                    if pairs.len() < 24 {
                        break;
                    }
                    let Some(next) = fit(&pairs) else {
                        pairs.clear();
                        break;
                    };
                    h = next;
                }
                if pairs.len() >= 24
                    && pairs.len() > hint.count
                    && [(11, top), (25, a), (27, mid), (30, b)]
                        .iter()
                        .all(|&(i, p)| pairs.contains(&(sites[i], p)))
                {
                    let center = project(h, [3., 2.]);
                    let pitch = distance(project(h, [2.5, 2.]), project(h, [3.5, 2.]));
                    let mut limits = [
                        f64::INFINITY,
                        f64::INFINITY,
                        f64::NEG_INFINITY,
                        f64::NEG_INFINITY,
                    ];
                    for &s in &sites {
                        let [x, y] = project(h, s);
                        limits = [
                            limits[0].min(x),
                            limits[1].min(y),
                            limits[2].max(x),
                            limits[3].max(y),
                        ];
                    }
                    if pitch.is_finite() && pitch > 1. {
                        *hint = Hint {
                            count: pairs.len(),
                            measured: std::array::from_fn(|i| {
                                pairs
                                    .iter()
                                    .find(|(site, _)| *site == sites[i])
                                    .map(|(_, p)| *p)
                            }),
                            pitch,
                            center,
                            limits,
                        };
                    }
                }
                if pairs.len() == 40
                    && pairs[11].1 == top
                    && pairs[25].1 == a
                    && pairs[27].1 == mid
                    && pairs[30].1 == b
                {
                    let points: Vec<_> = pairs.iter().map(|v| v.1).collect();
                    if solution.as_ref().is_some_and(|prior| prior != &points) {
                        return None;
                    }
                    solution = Some(points);
                }
            }
        }
    }
    solution
}
/// Preserve two fractional bits on a second attempt with dim mono frames.
/// Scaling after rounding the temporal average loses low contrast rings.
pub fn dim_retry(sums: &[u16], frames: u16, width: usize, hint: &mut Hint) -> Option<Vec<Point>> {
    if frames == 0 {
        return None;
    }
    let n = u32::from(frames);
    let fine: Vec<_> = sums
        .iter()
        .map(|&s| ((4 * u32::from(s) + n / 2) / n).min(255) as u8)
        .collect();
    let mut other = Hint::default();
    let points = observe(
        &fine,
        width,
        &[12, 14, 16, 18, 20, 22, 24, 26, 28, 30, 32, 34, 36, 38, 40],
        &mut other,
    );
    if other.count > hint.count || points.is_some() {
        *hint = other;
    }
    points
}
/// Single averaged plane in native pixel order. Reject partial patterns.
pub fn detect(img: &[u8], w: usize, levels: &[u8]) -> Option<Vec<Point>> {
    observe(img, w, levels, &mut Hint::default())
}
/// Partial fits require separate multi-camera validation before use.
pub fn observe(img: &[u8], w: usize, levels: &[u8], hint: &mut Hint) -> Option<Vec<Point>> {
    *hint = Hint::default();
    if w < 3 || img.len() / w < 3 || !img.len().is_multiple_of(w) {
        return None;
    }
    let smooth = blur(img, w);
    let mut solutions = vec![];
    let mut candidates = Vec::new();
    for &level in levels {
        let q = rings(&smooth, w, level);
        candidates.extend_from_slice(&q);
        if let Some(p) = match_rings(q, hint) {
            solutions.push(p);
        }
    }
    if solutions.is_empty() && !levels.is_empty() {
        // Some rings have a different contrast or merge at high thresholds.
        // Keep measured centers from different levels. Never fill a missing site.
        let mut all: Vec<Vec<Ring>> = Vec::new();
        for r in candidates {
            if let Some(cluster) = all
                .iter_mut()
                .find(|g| distance(g[0].p, r.p) < 3. && (g[0].d - r.d).abs() < 7.)
            {
                cluster.push(r);
            } else if all.len() < 400 {
                all.push(vec![r])
            }
        }
        for min in [2, 1] {
            let unique = all
                .iter()
                .filter(|g| g.len() >= min)
                .map(|g| Ring {
                    d: g[g.len() / 2].d,
                    p: std::array::from_fn(|k| {
                        g.iter().map(|r| r.p[k]).sum::<f64>() / g.len() as f64
                    }),
                })
                .collect();
            if let Some(p) = match_rings(unique, hint) {
                solutions.push(p);
                break;
            }
        }
    }
    let first = solutions.first()?;
    if solutions
        .iter()
        .any(|p| p.iter().zip(first).any(|(&a, &b)| distance(a, b) > 4.))
    {
        return None;
    }
    Some(
        (0..40)
            .map(|i| {
                std::array::from_fn(|j| {
                    solutions.iter().map(|p| p[i][j]).sum::<f64>() / solutions.len() as f64
                })
            })
            .collect(),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    fn fixture() -> Vec<Ring> {
        grid()
            .into_iter()
            .map(|[x, y]| {
                let anchor = [[3., 1.], [1.5, 3.], [2.5, 3.], [4.5, 3.]].contains(&[x, y]);
                Ring {
                    p: [90. + 84. * x, 120. + 84. * y],
                    d: if anchor { 42. } else { 24. },
                }
            })
            .collect()
    }
    #[test]
    fn perspective_and_rotation() {
        let mut rings = fixture();
        for r in &mut rings {
            r.p = project([0.1, -0.93, 630., 0.98, 0.06, 20., 0.0001, 0.00008], r.p);
        }
        let expected: Vec<_> = rings.iter().map(|r| r.p).collect();
        rings.push(Ring {
            p: [25., 10.],
            d: 44.,
        });
        rings.reverse();
        assert_eq!(assign(rings).unwrap(), expected);
    }
    #[test]
    fn reject_reflection_and_occlusion() {
        let mut rings = fixture();
        for r in &mut rings {
            r.p[0] = 700. - r.p[0];
        }
        assert!(assign(rings).is_none());
        let mut rings = fixture();
        rings.remove(5);
        rings.push(Ring {
            p: [10., 10.],
            d: 24.,
        });
        assert!(assign(rings).is_none());
        assert!(detect(&[0; 50], usize::MAX, &[3]).is_none());
    }
    #[test]
    fn full_ring_image() {
        let mut img = vec![180; 700 * 600];
        let rings = fixture();
        for r in &rings {
            for dx in -23..=23i32 {
                for dy in -23..=23i32 {
                    let f = (dx as f64).hypot(dy as f64) / r.d;
                    if (0.26..=0.5).contains(&f) {
                        img[(r.p[1] as i32 + dy) as usize * 700 + (r.p[0] as i32 + dx) as usize] =
                            10;
                    }
                }
            }
        }
        assert_eq!(annuli(&img, 700, &[60, 90, 115]).len(), 40);
        assert!(annuli(&[], 700, &[10, 20]).is_empty());
        let p = detect(&img, 700, &[60, 90, 115]).unwrap();
        let mut clipped = img.clone();
        let [u, v] = rings[11].p;
        for row in clipped.chunks_mut(700).skip(v as usize - 22).take(45) {
            row[u as usize - 22..u as usize + 23].fill(180);
        }
        let prior: Vec<_> = rings.iter().map(|r| [r.p[0] + 4., r.p[1] - 6.]).collect();
        let h = follow(&clipped, 700, &[90], &prior).unwrap();
        assert_eq!(h.count, 39);
        assert!(h.measured[11].is_none());
        assert!(follow(&vec![180; 700 * 600], 700, &[90], &prior).is_none());
        assert_eq!(p.len(), 40);
        for (actual, expected) in p.into_iter().zip(rings) {
            assert!(distance(actual, expected.p) < 0.1);
        }
    }
}
