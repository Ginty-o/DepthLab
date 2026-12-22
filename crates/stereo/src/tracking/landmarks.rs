//! Color-camera landmarks with metric support from rectified stereo. No pose prior for matching.
use super::{Pose, V};
const W: usize = 960;
const H: usize = 600;
struct Feature {
    xyz: V,
    bits: u128,
}
pub struct View {
    features: Vec<Feature>,
    pub coverage: u32,
}
pub struct Link {
    pub pairs: Vec<(V, V)>,
    pub transform: Pose,
    pub rms: f32,
}
fn best(bits: u128, list: &[Feature]) -> Option<usize> {
    nearest(bits, list, false)
}
fn nearest(bits: u128, list: &[Feature], wide: bool) -> Option<usize> {
    let (mut idx, mut first, mut second) = (0, 129, 129);
    for (i, f) in list.iter().enumerate() {
        let d = (bits ^ f.bits).count_ones();
        if d < first {
            second = first;
            first = d;
            idx = i;
        } else if d < second {
            second = d;
        }
    }
    if wide {
        (first < 42 && first * 10 < 9 * second).then_some(idx)
    } else {
        (first < 34 && 5 * first < 4 * second).then_some(idx)
    }
}
impl View {
    pub fn len(&self) -> usize {
        self.features.len()
    }
    pub fn is_empty(&self) -> bool {
        self.features.is_empty()
    }
    pub fn extract(luma: &[u8], rays: impl Iterator<Item = [f32; 6]>) -> Option<Self> {
        if luma.len() != 4 * W * H {
            return None;
        }
        let mut gray = vec![0i32; W * H];
        for (i, y) in gray.iter_mut().enumerate() {
            let j = (i / W) * 4 * W + 2 * (i % W);
            *y = [j, j + 1, j + 2 * W, j + 2 * W + 1]
                .iter()
                .map(|&k| luma[k] as i32)
                .sum::<i32>()
                / 4;
        }
        let mut z = vec![V::zeros(); W * H];
        for [x, y, a, b, c, q] in rays {
            if !(q >= 0.7
                && (100.0..600.).contains(&c)
                && (0.0..1920.).contains(&x)
                && (0.0..1200.).contains(&y)
                && a.is_finite()
                && b.is_finite())
            {
                continue;
            }
            let p = &mut z[(y as usize / 2) * W + x as usize / 2];
            if p.z == 0. || p.z > c {
                *p = V::new(a, b, c);
            }
        }
        let mut cells = vec![(0., 0); W / 12 * H / 12];
        for y in 18..H - 18 {
            for x in 18..W - 18 {
                let i = y * W + x;
                if (gray[i + 2] - gray[i - 2]).abs() + (gray[i + 2 * W] - gray[i - 2 * W]).abs()
                    < 18
                {
                    continue;
                }
                let (mut a, mut b, mut d) = (0f32, 0f32, 0f32);
                for j in [i, i - 1, i + 1, i - W, i + W] {
                    let u = (gray[j + 1] - gray[j - 1]) as f32;
                    let v = (gray[j + W] - gray[j - W]) as f32;
                    a += u * u;
                    b += u * v;
                    d += v * v;
                }
                let score = (a * d - b * b) / (1. + a + d);
                let slot = &mut cells[(y / 12) * (W / 12) + x / 12];
                if score > 500. && score > slot.0 {
                    *slot = (score, i);
                }
            }
        }
        cells.sort_unstable_by(|a, b| b.0.total_cmp(&a.0));
        let mut features = vec![];
        let mut coverage = 0u32;
        for (_, i) in cells.into_iter().take_while(|v| v.1 != 0) {
            let mut sum = V::zeros();
            let mut w = 0.;
            let mut min = 600f32;
            let mut max = 0f32;
            let mut n = 0;
            for a in -2isize..=2 {
                for b in -2isize..=2 {
                    let v = z[i.wrapping_add_signed(a * W as isize + b)];
                    if v.z > 0. {
                        let weight = 1. / (1. + (a * a + b * b) as f32);
                        sum += weight * v;
                        w += weight;
                        min = min.min(v.z);
                        max = max.max(v.z);
                        n += 1;
                    }
                }
            }
            if n < 4 || max - min > 4. {
                continue;
            }
            let mut seed = 123u32;
            let mut sample = || {
                seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                let j = i.wrapping_add_signed(
                    ((seed >> 16) % 23) as isize - 11 + ((seed % 23) as isize - 11) * W as isize,
                );
                gray[j] + gray[j - 1] + gray[j + 1] + gray[j - W] + gray[j + W]
            };
            let mut bits = 0u128;
            for _ in 0..128 {
                bits = (bits << 1) | u128::from(sample() < sample());
            }
            features.push(Feature { xyz: sum / w, bits });
            coverage |= 1 << ((i / W) * 4 / H * 4 + (i % W) * 4 / W);
            if features.len() == 640 {
                break;
            }
        }
        Some(Self {
            features,
            coverage: coverage.count_ones(),
        })
    }
    // A broader descriptor search is allowed only with the separate spatial
    // depth test in the guarded mapper. Keep the legacy matcher unchanged.
    pub(super) fn retrieve(&self, older: &Self) -> Option<Link> {
        let mut pairs = Vec::new();
        for (i, f) in self.features.iter().enumerate() {
            if let Some(j) = nearest(f.bits, &older.features, true)
                && nearest(older.features[j].bits, &self.features, true) == Some(i)
            {
                pairs.push((f.xyz, older.features[j].xyz));
            }
        }
        consensus(&pairs)
    }
    pub fn register(&self, older: &Self) -> Option<Link> {
        let mut pairs = vec![];
        for (i, f) in self.features.iter().enumerate() {
            if let Some(j) = best(f.bits, &older.features)
                && best(older.features[j].bits, &self.features) == Some(i)
            {
                pairs.push((f.xyz, older.features[j].xyz));
            }
        }
        consensus(&pairs)
    }
}
fn consensus(pairs: &[(V, V)]) -> Option<Link> {
    if pairs.len() < 12 {
        return None;
    }
    let mut seed = 458u32;
    let mut pick = || {
        seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
        pairs[seed as usize % pairs.len()]
    };
    let mut score = 0;
    let mut result = None;
    let error = |p: Pose, (a, b): (V, V)| (p * a + p.translation.vector - b).norm();
    for _ in 0..128 {
        let t = [pick(), pick(), pick()];
        if let Some(p) = crate::markers::fit(&t) {
            let count = pairs.iter().filter(|&&v| error(p, v) < 2.5).count();
            if count > score {
                score = count;
                result = Some(p);
            }
        }
    }
    let mut transform = result?;
    let mut good = vec![];
    for limit in [2.5, 1.8, 1.5] {
        good = pairs
            .iter()
            .copied()
            .filter(|&v| error(transform, v) < limit)
            .collect();
        if good.len() < 10 || good.len() * 3 < pairs.len() {
            return None;
        }
        transform = crate::markers::fit(&good)?;
    }
    let a = good[0].0;
    let b = good
        .iter()
        .map(|v| v.0 - a)
        .max_by(|u, v| u.norm_squared().total_cmp(&v.norm_squared()))?;
    if b.norm() < 30.
        || !good
            .iter()
            .any(|v| (v.0 - a).cross(&b.normalize()).norm() > 12.)
    {
        return None;
    }
    let rms = (good
        .iter()
        .map(|&v| error(transform, v).powi(2))
        .sum::<f32>()
        / good.len() as f32)
        .sqrt();
    (rms < 1.1).then_some(Link {
        pairs: good,
        transform,
        rms,
    })
}
#[test]
fn robust_pose_and_ambiguity() {
    let p = Pose::new(V::new(1., 2., 3.), V::new(0.03, -0.02, 0.01));
    let pairs: Vec<_> = (0..60)
        .map(|i| {
            let a = V::new((i % 10) as f32 * 7., (i / 10) as f32 * 9., 300.);
            (
                a,
                p * a
                    + p.translation.vector
                    + if i % 4 == 0 {
                        V::new(33., 1., 7.)
                    } else {
                        V::zeros()
                    },
            )
        })
        .collect();
    let fit = consensus(&pairs).unwrap();
    assert!(fit.rms < 0.001 && fit.pairs.len() == 45);
    assert!(consensus(&pairs[..10]).is_none());
    assert!(
        best(
            0,
            &[
                Feature {
                    xyz: V::zeros(),
                    bits: 0
                },
                Feature {
                    xyz: V::zeros(),
                    bits: 0
                }
            ]
        )
        .is_none()
    );
}
