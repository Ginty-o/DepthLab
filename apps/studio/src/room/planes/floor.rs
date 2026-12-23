//! A section origin when a single precise horizontal plane does not fit.
//! Use only repeated stereo cells. No camera pose or vertex is moved.
use super::{V, percentile};
use std::collections::BTreeMap;
#[derive(Debug)]
pub struct Patch {
    pub height: f32,
    pub spread: f32,
    pub tiles: usize,
}
pub(super) fn candidate(points: &[V], up: V) -> Option<Patch> {
    let x = up
        .cross(&V::z())
        .try_normalize(0.1)
        .or_else(|| up.cross(&V::x()).try_normalize(0.1))?;
    let y = x.cross(&up);
    let mut tiles = BTreeMap::new();
    let mut heights = Vec::new();
    for p in points {
        let h = p.dot(&up);
        if h < -450. {
            heights.push(h);
            let key = (
                (p.dot(&x) / 200.).floor() as i32,
                (p.dot(&y) / 200.).floor() as i32,
            );
            tiles.entry(key).or_insert_with(Vec::new).push(h);
        }
    }
    if heights.len() < 300 {
        return None;
    }
    let bottom = percentile(&mut heights, 10);
    // One height vote per 20 cm square. Ignore mixed or vertical cells.
    let cells: BTreeMap<_, _> = tiles
        .into_iter()
        .filter_map(|(key, mut v)| {
            if v.len() < 15 || percentile(&mut v, 85) - percentile(&mut v, 15) > 125. {
                return None;
            }
            let z = percentile(&mut v, 50);
            ((z - bottom).abs() < 230.).then_some((key, z))
        })
        .collect();
    let mut candidates = vec![];
    for i in -4..=10 {
        let center = bottom + i as f32 * 15.;
        let mut bank: BTreeMap<_, _> = cells
            .iter()
            .filter_map(|(k, &z)| ((z - center).abs() <= 55.).then_some((*k, z)))
            .collect();
        while let Some(((a, b), h)) = bank.pop_first() {
            let mut patch = vec![(a, b, h)];
            let mut j = 0;
            while j < patch.len() {
                let (a, b, h) = patch[j];
                for u in a - 1..=a + 1 {
                    for v in b - 1..=b + 1 {
                        if let Some(&z) = bank.get(&(u, v))
                            && (z - h).abs() < 55.
                        {
                            patch.push((u, v, z));
                            bank.remove(&(u, v));
                        }
                    }
                }
                j += 1;
            }
            if patch.len() < 18 {
                continue;
            }
            let n = patch.len() as f32;
            let mut z = vec![];
            let mut sum = nalgebra::Vector2::zeros();
            let mut cov = nalgebra::Matrix2::zeros();
            for (a, b, h) in patch {
                let xy = nalgebra::Vector2::new(a as f32, b as f32);
                z.push(h);
                sum += xy;
                cov += xy * xy.transpose();
            }
            if ((cov - sum * sum.transpose() / n) / n)
                .symmetric_eigen()
                .eigenvalues
                .min()
                < 0.85
            {
                continue;
            }
            let spread = percentile(&mut z, 90) - percentile(&mut z, 10);
            if spread <= 90. {
                candidates.push(Patch {
                    height: percentile(&mut z, 50),
                    spread,
                    tiles: z.len(),
                });
            }
        }
    }
    let best = candidates.iter().max_by_key(|p| p.tiles)?;
    if candidates
        .iter()
        .any(|p| p.tiles * 4 >= best.tiles * 3 && (best.height - p.height).abs() > 100.)
    {
        return None;
    }
    candidates.into_iter().max_by_key(|p| p.tiles)
}
#[test]
fn broad_noisy_floor_is_a_reference_but_edges_and_two_levels_are_not() {
    let block = |x0: usize, zlen: usize, h: f32| {
        (0..7)
            .flat_map(move |x| {
                (0..zlen).flat_map(move |z| {
                    (0..24).map(move |i| {
                        V::new(
                            ((x + x0) * 200 + i * 5) as f32,
                            h + ((i * 19 + z * 4 + x * 13) % 80) as f32 - 40.,
                            (z * 200 + i * 4) as f32,
                        )
                    })
                })
            })
            .collect::<Vec<_>>()
    };
    let mut p = block(0, 5, -980.);
    assert!((candidate(&p, V::y()).unwrap().height + 980.).abs() < 10.);
    assert!(candidate(&block(0, 1, -980.), V::y()).is_none());
    p.extend(block(10, 5, -855.));
    assert!(candidate(&p, V::y()).is_none());
}
