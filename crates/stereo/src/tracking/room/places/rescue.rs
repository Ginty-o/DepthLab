//! Global recovery when the local search has no credible position.
//! Each candidate needs two-way RGB descriptors, independent metric geometry
//! and a second view. Never use the extrapolated position as a measurement.
use super::*;
use nalgebra::Matrix3;
fn links(old: &[Feature], now: &[Feature]) -> Vec<Match> {
    let mut pairs = vec![];
    for (i, f) in now.iter().enumerate() {
        let mut best = (129, 0);
        let mut second = 129;
        for (j, g) in old.iter().enumerate() {
            let h = (g.bits ^ f.bits).count_ones();
            if h < best.0 {
                second = best.0;
                best = (h, j)
            } else {
                second = second.min(h)
            }
        }
        let (n, j) = best;
        if n > 36 || n * 5 >= second * 4 {
            continue;
        }
        let a = old[j];
        if now
            .iter()
            .enumerate()
            .any(|(k, g)| k != i && (a.bits ^ g.bits).count_ones() <= n)
        {
            continue;
        }
        pairs.push(Match {
            old: a.p,
            now: f.p,
            tile: f.tile,
        })
    }
    pairs
}
fn basis(a: V, b: V) -> Option<Matrix3<f32>> {
    let x = a.try_normalize(140.)?;
    let z = x.cross(&b).try_normalize(95.)?;
    Some(Matrix3::from_columns(&[x, z.cross(&x), z]))
}
fn solve_metric(matches: &[Match]) -> Option<(Pose, usize)> {
    let n = matches.len();
    if n < 10 {
        return None;
    }
    let mut seed = 123u32;
    let mut pick = || {
        seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
        matches[(seed >> 8) as usize % n]
    };
    let mut best = 0;
    let mut candidate = Pose::identity();
    for _ in 0..128 {
        let (a, b, c) = (pick(), pick(), pick());
        if ((a.old - b.old).norm() - (a.now - b.now).norm()).abs() > 50. {
            continue;
        }
        let Some(u) = basis(b.old - a.old, c.old - a.old) else {
            continue;
        };
        let Some(v) = basis(b.now - a.now, c.now - a.now) else {
            continue;
        };
        let q = UnitQuaternion::from_rotation_matrix(&nalgebra::Rotation3::from_matrix_unchecked(
            u * v.transpose(),
        ));
        let p = Pose::from_parts((a.old - q * a.now).into(), q);
        let score = matches.iter().filter(|&&m| error(m, p) < 40. * 40.).count();
        if score > best {
            candidate = p;
            best = score;
        }
    }
    for threshold in [45., 32., 26.] {
        let good: Vec<_> = matches
            .iter()
            .filter(|&&m| error(m, candidate) < threshold * threshold)
            .collect();
        best = good.len();
        if best < 10
            || best * 5 < n * 3
            || good
                .iter()
                .fold(0u32, |x, m| x | (1 << m.tile))
                .count_ones()
                < 4
        {
            return None;
        }
        let a = good.iter().map(|m| m.old).sum::<V>() / best as f32;
        let b = good.iter().map(|m| m.now).sum::<V>() / best as f32;
        let cov = good
            .iter()
            .map(|m| (m.old - a) * (m.now - b).transpose())
            .sum::<Matrix3<f32>>();
        let svd = cov.svd(true, true);
        if svd.singular_values[1] < best as f32 * 70. * 70. {
            return None;
        }
        let (mut u, v) = (svd.u?, svd.v_t?);
        if (u * v).determinant() < 0. {
            u.column_mut(2).neg_mut();
        }
        let q = UnitQuaternion::from_rotation_matrix(&nalgebra::Rotation3::from_matrix_unchecked(
            u * v,
        ));
        candidate = Pose::from_parts((a - q * b).into(), q);
    }
    Some((candidate, best))
}
impl Atlas {
    pub(in crate::tracking::room) fn rescue(
        &mut self,
        frame: &Frame,
        m: &super::super::Model,
        cloud: &[V],
    ) -> Option<(Pose, Return)> {
        let now = Key {
            tick: self.tick,
            at: self.index,
            features: frame.features(m, cloud),
            pose: Pose::identity(),
            rays: vec![],
        };
        if now.features.len() < 10 {
            return None;
        }
        let mut votes = vec![];
        for key in self.keys.iter().rev().take(160) {
            let Some((delta, hits)) = solve_metric(&links(&key.features, &now.features)) else {
                continue;
            };
            let target = key.pose * delta;
            if let Some((support, rms)) = verify(key, &now, frame, target)
                && rms < 32.
            {
                votes.push(Return {
                    at: key.at,
                    correction: target,
                    hits,
                    support,
                    rms,
                })
            }
        }
        let best = *votes.iter().max_by_key(|v| v.hits)?;
        let consistent = |v: &Return| distance(v.correction, best.correction, V::zeros()) < 65.;
        if !votes
            .iter()
            .any(|v| v.at.abs_diff(best.at) >= 15 && consistent(v))
            || votes
                .iter()
                .any(|v| v.hits * 2 >= best.hits && !consistent(v))
        {
            return None;
        }
        self.pending = None;
        self.follow = None;
        self.recovered += 1;
        Some((best.correction, best))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn free_rotation_with_outliers_but_no_line_or_duplicate_solution() {
        let pose = Pose::new(V::new(1200., 50., -300.), V::new(0.1, 1.5, 0.2));
        let mut old = vec![];
        let mut now = vec![];
        for i in 0..24 {
            let p = V::new(
                (i % 5) as f32 * 144.,
                (i / 5) as f32 * 134.,
                1000. + (i % 2) as f32 * 80.,
            );
            let bits = (i as u128 + 1) * 64748355849201;
            now.push(Feature { p, bits, tile: i });
            old.push(Feature {
                p: pose * p + pose.translation.vector,
                bits,
                tile: i,
            });
        }
        let mut matches = links(&old, &now);
        for x in &mut matches[..4] {
            x.old += V::x() * 300.
        }
        let q = solve_metric(&matches).unwrap().0;
        assert!(distance(q, pose, V::zeros()) < 0.01);
        for (i, x) in matches.iter_mut().enumerate() {
            x.now = V::x() * i as f32 * 100.;
        }
        assert!(solve_metric(&matches).is_none());
        old.extend_from_within(..);
        assert!(links(&old, &now).is_empty());
    }
}
