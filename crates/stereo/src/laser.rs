//! Offline stereo of TX2 line coordinates. No device control or range prior.
//! All positions are in full-resolution rectified left coordinates, in mm.
use super::{Model, V};
#[cfg(test)]
mod tests;
use nalgebra::Matrix3;
use std::collections::BTreeMap;
const FOCAL: f64 = 1320.;
const MIN: usize = 300;
#[derive(Clone, Copy, Debug)]
pub struct Sample {
    pub xyz: V,
    pub score: f64,
    /// A tentative row of the saved factory plane table. Never a match input.
    pub table_row: Option<usize>,
}
pub struct Surface {
    /// Normal divided by distance in inverse mm.
    pub equation: V,
    pub peaks: [(f64, usize); 2],
    pub samples: Vec<Sample>,
}
impl Surface {
    pub fn axis_mm(&self) -> f64 {
        1. / self.equation.z
    }
    /// Compare with an independently estimated camera-to-world motion.
    /// One plane only constrains its normal direction and inclination.
    pub fn consistent(
        &self,
        other: &Self,
        world_from_other: nalgebra::Isometry3<f64>,
        tolerance_mm: f64,
    ) -> bool {
        let n = self.equation.normalize();
        let q = world_from_other.rotation * other.equation.normalize();
        let d = other.equation.norm().recip() + n.dot(&world_from_other.translation.vector);
        n.dot(&q) > 0.9995 && (d - self.equation.norm().recip()).abs() <= tolerance_mm
    }
}

/// Candidate plane coefficients observed in a single FAST parallel table.
/// The other bytes and the physical meaning of each index are unverified.
pub struct Table(Vec<(V, f64)>);
impl Table {
    pub fn read(raw: &[u8]) -> Option<Self> {
        if raw.len() != 8896 {
            return None;
        }
        let mut out = vec![];
        for b in raw[4064..4064 + 25 * 32].chunks_exact(32) {
            let [x, y, z, d] =
                [0, 8, 16, 24].map(|k| f64::from_le_bytes(b[k..k + 8].try_into().unwrap()));
            let n = V::new(x, y, z);
            if !(0.9..1.2).contains(&n.norm()) || !(-100. ..0.).contains(&d) {
                return None;
            }
            out.push((n, d));
        }
        Some(Self(out))
    }
    fn label(&self, p: V) -> Option<usize> {
        if p.z <= 0. {
            return None;
        }
        let mut best = (f64::INFINITY, 0);
        let mut next = f64::INFINITY;
        for (i, (n, d)) in self.0.iter().enumerate() {
            let r = (n.dot(&p) + d).abs() * FOCAL / p.z;
            if r < best.0 {
                next = best.0;
                best = (r, i)
            } else {
                next = next.min(r)
            }
        }
        (best.0 < 5. && next - best.0 > 8.).then_some(best.1)
    }
}

struct Link {
    ray: V,
    d: f64,
    left: usize,
    right: usize,
}
fn correspondences(eyes: &[Vec<[f64; 2]>; 2]) -> Option<Vec<Link>> {
    let mut rows = BTreeMap::<i32, Vec<(usize, f64)>>::new();
    let row = |v: f64| v.round_ties_even() as i32;
    let valid = |x: f64, y: f64| (-512. ..2048.).contains(&x) && (-256. ..1520.).contains(&y);
    for (j, &[x, y]) in eyes[1].iter().enumerate() {
        if valid(x, y) {
            rows.entry(row(y)).or_default().push((j, x));
        }
    }
    let mut out = vec![];
    for (i, &[x, y]) in eyes[0].iter().enumerate() {
        if !valid(x, y) {
            continue;
        }
        let Some(available) = rows.get(&row(y)) else {
            continue;
        };
        if available.len() > 128 || out.len() > 500_000 {
            return None;
        }
        for &(j, u) in available {
            let d = x - u;
            if d > 1. && d < 1536. {
                out.push(Link {
                    ray: V::new((x - 768.) / FOCAL, (y - 632.) / FOCAL, 1.),
                    d,
                    left: i,
                    right: j,
                });
            }
        }
    }
    Some(out)
}
fn peaks(links: &[Link]) -> [(f64, usize); 2] {
    let mut bins = vec![0usize; 6145 + 5];
    for p in links {
        bins[(4. * p.d).round_ties_even() as usize + 3] += 1
    }
    let mut counts: Vec<usize> = bins.windows(6).map(|w| w.iter().sum()).collect();
    std::array::from_fn(|_| {
        let i = (0..counts.len())
            .max_by_key(|&i| (counts[i], std::cmp::Reverse(i)))
            .unwrap();
        let n = counts[i];
        let end = (i + 17).min(counts.len());
        counts[i.saturating_sub(16)..end].fill(0);
        (i as f64 / 4., n)
    })
}
fn unique(links: &[Link], size: [usize; 2], plane: V, band: f64) -> Vec<&Link> {
    let mut left = vec![0u32; size[0]];
    let mut right = vec![0u32; size[1]];
    let mut keep = vec![];
    for p in links {
        if (p.ray.dot(&plane) - p.d).abs() < band {
            left[p.left] += 1;
            right[p.right] += 1;
            keep.push(p);
        }
    }
    keep.retain(|p| left[p.left] == 1 && right[p.right] == 1);
    keep
}
type Fit = (Surface, Vec<(usize, usize)>);
fn fit(links: &[Link], size: [usize; 2]) -> Option<Fit> {
    let modes = peaks(links);
    let [(peak, count), (_, runner)] = modes;
    if count < MIN || count * 4 < runner * 5 {
        return None;
    }
    let mut plane = V::new(0., 0., peak);
    for band in [1.5, 0.65, 0.65, 0.65, 0.65] {
        let keep = unique(links, size, plane, band);
        if keep.len() < MIN {
            return None;
        }
        let mut a = Matrix3::zeros();
        let mut b = V::zeros();
        for p in keep {
            a += p.ray * p.ray.transpose();
            b += p.ray * p.d;
        }
        if a.symmetric_eigen().eigenvalues.min() < 1e-5 * a.trace() {
            return None;
        }
        plane = a.cholesky()?.solve(&b);
        if plane.z <= 1. || !plane.iter().all(|x| x.is_finite()) {
            return None;
        }
    }
    let keep = unique(links, size, plane, 0.65);
    let span = |k: usize| {
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        for p in &keep {
            lo = lo.min(p.ray[k]);
            hi = hi.max(p.ray[k]);
        }
        hi - lo
    };
    if keep.len() < MIN || span(0) < 0.08 || span(1) < 0.08 {
        return None;
    }
    let support = 1. - runner as f64 / count as f64;
    let mut ids = vec![];
    let samples = keep
        .into_iter()
        .map(|p| {
            ids.push((p.left, p.right));
            Sample {
                xyz: p.ray / p.d,
                score: support * (1. - (p.ray.dot(&plane) - p.d).abs() / 0.65),
                table_row: None,
            }
        })
        .collect();
    Some((
        Surface {
            equation: plane,
            peaks: modes,
            samples,
        },
        ids,
    ))
}

fn reconstruct(eyes: &[Vec<[f64; 2]>; 2], fb: f64) -> Vec<Surface> {
    let size = eyes.each_ref().map(Vec::len);
    if size.iter().any(|&n| !(MIN..=65536).contains(&n)) {
        return vec![];
    }
    let Some(mut links) = correspondences(eyes) else {
        return vec![];
    };
    let mut result = Vec::new();
    for _ in 0..4 {
        let Some((mut surface, ids)) = fit(&links, size) else {
            // A step can produce two equally supported peaks. Split by shared
            // epipolar row only, so the competing stripes remain in both fits.
            if result.is_empty() && links.len() >= 2 * MIN {
                let (top, bottom): (Vec<_>, Vec<_>) = links.into_iter().partition(|p| p.ray.y < 0.);
                if let (Some((a, _)), Some((b, _))) = (fit(&top, size), fit(&bottom, size))
                    && (a.equation - b.equation).norm() > 4.
                {
                    result = vec![a, b];
                    for s in &mut result {
                        s.equation /= fb;
                        for p in &mut s.samples {
                            p.xyz *= fb;
                        }
                    }
                }
            }
            break;
        };
        // Both endpoints are consumed. A secondary estimate in the same band
        // is an ambiguous extension, not an independently observed plane.
        if result
            .iter()
            .any(|s: &Surface| (s.equation * fb - surface.equation).norm() < 3.)
        {
            break;
        }
        let mut left = vec![false; size[0]];
        let mut right = vec![false; size[1]];
        for (i, j) in ids {
            left[i] = true;
            right[j] = true;
        }
        links.retain(|p| !left[p.left] && !right[p.right]);
        surface.equation /= fb;
        for p in &mut surface.samples {
            p.xyz *= fb;
        }
        result.push(surface);
        if links.len() < MIN {
            break;
        }
    }
    result
}

pub fn surfaces(m: &Model, eyes: &[Vec<[f64; 2]>; 2], table: Option<&Table>) -> Vec<Surface> {
    let rect = std::array::from_fn(|eye| {
        eyes[eye]
            .iter()
            .map(|&p| m.rectify(eye, p).map(|x| x * 2.))
            .collect()
    });
    let mut out = reconstruct(&rect, m.baseline * FOCAL);
    if let Some(t) = table {
        for s in &mut out {
            for p in &mut s.samples {
                p.table_row = t.label(m.axes * p.xyz);
            }
        }
    }
    out
}

/// Discard short fragments using the same projected connectivity as the
/// 5x5 dilated mask in the original offline analysis. Keep measured XYZ.
pub fn supported(cloud: &[Sample]) -> Vec<Sample> {
    let mut at = BTreeMap::<(i32, i32), Vec<usize>>::new();
    for (i, s) in cloud.iter().enumerate() {
        let p = s.xyz * (FOCAL / s.xyz.z);
        if p.x.abs() < 4096. && p.y.abs() < 4096. {
            at.entry((p.x.round_ties_even() as i32, p.y.round_ties_even() as i32))
                .or_default()
                .push(i);
        }
    }
    let mut good = vec![false; cloud.len()];
    while let Some((seed, mut region)) = at.pop_first() {
        let mut stack = vec![seed];
        while let Some((x, y)) = stack.pop() {
            for j in y - 5..=y + 5 {
                for i in x - 5..=x + 5 {
                    if let Some(mut points) = at.remove(&(i, j)) {
                        region.append(&mut points);
                        stack.push((i, j));
                    }
                }
            }
        }
        if region.len() >= 24 {
            for i in region {
                good[i] = true;
            }
        }
    }
    cloud
        .iter()
        .zip(good)
        .filter_map(|(p, ok)| ok.then_some(*p))
        .collect()
}

/// For fixed-camera bursts only. Retain one real observation, with distinct
/// timestamps supplied in order by the checked decoder.
pub fn repeat(m: &Model, frames: &[Vec<Sample>]) -> Vec<Sample> {
    if frames.len() < 3 {
        return vec![];
    }
    let mut obs: Vec<_> = frames
        .iter()
        .enumerate()
        .flat_map(|(i, v)| {
            v.iter().map(move |p| {
                let r = p.xyz * (FOCAL / p.xyz.z);
                ((r.y + 632.).round_ties_even() as i32, r.x, i, *p)
            })
        })
        .collect();
    obs.sort_unstable_by(|a, b| a.0.cmp(&b.0).then(a.1.total_cmp(&b.1)));
    let mut out = vec![];
    let mut start = 0;
    while start < obs.len() {
        let mut end = start + 1;
        while end < obs.len() && obs[end].0 == obs[start].0 && obs[end].1 - obs[start].1 <= 2. {
            end += 1
        }
        let chunk = &mut obs[start..end];
        start = end;
        if chunk.len() <= frames.len() / 2 || chunk.len() > frames.len() {
            continue;
        }
        chunk.sort_unstable_by_key(|a| a.2);
        if chunk.windows(2).any(|w| w[0].2 == w[1].2) {
            continue;
        }
        chunk.sort_unstable_by(|a, b| a.3.xyz.z.total_cmp(&b.3.xyz.z));
        let mut p = chunk[chunk.len() / 2].3;
        let agrees = |a: &&(i32, f64, usize, Sample)| {
            (FOCAL * m.baseline * (a.3.xyz.z.recip() - p.xyz.z.recip())).abs() < 0.85
        };
        if chunk.iter().filter(agrees).count() <= frames.len() / 2 {
            continue;
        }
        if chunk
            .iter()
            .filter(|a| a.3.table_row == p.table_row)
            .count()
            <= frames.len() / 2
        {
            p.table_row = None;
        }
        out.push(p);
    }
    out
}
