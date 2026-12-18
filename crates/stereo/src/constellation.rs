//! Global acquisition for large marker maps. Index positions, not all O(n³)
//! triangles. Search every destination for a few well-conditioned view triangles.
use super::{Pose, V, fit, register};
type Match = (Pose, usize, f32);
const TOL: f32 = 0.8;
struct Slabs(Vec<V>);
impl Slabs {
    fn near_x(&self, x: f32, r: f32) -> &[V] {
        let lo = self.0.partition_point(|p| p.x < x - r);
        let hi = self.0.partition_point(|p| p.x <= x + r);
        &self.0[lo..hi]
    }
    fn support(&self, points: &[V], p: Pose, need: usize) -> bool {
        let mut count = 0;
        for (i, &v) in points.iter().enumerate() {
            let q = p * v + p.translation.vector;
            if self
                .near_x(q.x, 3.)
                .iter()
                .any(|x| (q - x).norm_squared() < 9.)
            {
                count += 1;
                if count >= need {
                    return true;
                }
            }
            if count + points.len() - i - 1 < need {
                return false;
            }
        }
        false
    }
}
fn triangle(points: &[V], a: V, skip: usize) -> Option<[V; 3]> {
    let b = *points
        .iter()
        .enumerate()
        .filter(|(i, _)| *i != skip)
        .map(|(_, v)| v)
        .max_by(|p, q| {
            (**p - a)
                .norm_squared()
                .total_cmp(&(**q - a).norm_squared())
        })?;
    let area = |v: V| (b - a).cross(&(v - a)).norm_squared();
    let c = *points
        .iter()
        .enumerate()
        .filter(|(i, _)| *i != skip)
        .map(|(_, v)| v)
        .max_by(|p, q| area(**p).total_cmp(&area(**q)))?;
    (area(c) > 16.).then_some([a, b, c])
}
pub(super) fn locate(reference: &[V], points: &[V]) -> Option<Match> {
    if !reference
        .iter()
        .chain(points)
        .all(|v| v.iter().all(|n| n.is_finite()))
    {
        return None;
    }
    let mut index = Slabs(reference.to_vec());
    index.0.sort_unstable_by(|a, b| a.x.total_cmp(&b.x));
    let mut best: Option<Match> = None;
    let mut ambiguous = false;
    let mut trials = 0;
    let full = reference.len().min(points.len());
    // Only the number of seeds is bounded. All visible dots vote in registration.
    let count = points.len().min(12);
    let centroid = points.iter().copied().sum::<V>() / points.len() as f32;
    let survey = std::ptr::eq(reference, points);
    for s in 0..count {
        let i = s * points.len() / count;
        // Alternate the longest available baseline and a baseline excluding the
        // most distant dot, so a single spurious dot needn't spoil every seed.
        let a = points[i];
        let skip = if s % 2 == 0 {
            usize::MAX
        } else {
            points
                .iter()
                .enumerate()
                .max_by(|(_, p), (_, q)| {
                    (**p - a)
                        .norm_squared()
                        .total_cmp(&(**q - a).norm_squared())
                })?
                .0
        };
        let Some([_, b, c]) = triangle(points, a, skip) else {
            continue;
        };
        let [ab, ac, bc] = [(a - b).norm(), (a - c).norm(), (b - c).norm()];
        let mut ys = Vec::new();
        let mut zs = Vec::new();
        for &x in &index.0 {
            // A symmetry of the complete survey must also preserve its centroid.
            if survey && ((x - centroid).norm() - (a - centroid).norm()).abs() > TOL {
                continue;
            }
            ys.clear();
            zs.clear();
            for &y in index.near_x(x.x, ab.max(ac) + TOL) {
                let d = (x - y).norm();
                if (d - ab).abs() <= TOL {
                    ys.push(y)
                }
                if (d - ac).abs() <= TOL {
                    zs.push(y)
                }
            }
            for &y in &ys {
                for &z in &zs {
                    if ((y - z).norm() - bc).abs() > TOL {
                        continue;
                    }
                    trials += 1;
                    // Highly repetitive scenes cannot provide a unique lock.
                    if trials > 8192 {
                        return None;
                    }
                    let Some(seed) = fit(&[(a, x), (b, y), (c, z)]) else {
                        continue;
                    };
                    let need = best.map_or(5, |m| m.1);
                    if !index.support(points, seed, need) {
                        continue;
                    }
                    let Some(m) = register(reference, points, seed) else {
                        continue;
                    };
                    if let Some(prev) = best {
                        if m.1 < prev.1 {
                            continue;
                        }
                        if m.1 == prev.1 {
                            let delta = prev.0.inverse() * m.0;
                            if delta.rotation.angle() > 0.02 || delta.translation.vector.norm() > 3.
                            {
                                ambiguous = true;
                                if m.1 == full {
                                    return None;
                                }
                            }
                            continue;
                        }
                    }
                    best = Some(m);
                    ambiguous = false;
                }
            }
        }
        // A complete lock cannot be outvoted. Check all competing destinations
        // of this triangle first, including distant, repeated arrangements.
        if best.is_some_and(|m| m.1 == points.len()) {
            break;
        }
    }
    if ambiguous { None } else { best }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn scatter(n: usize) -> Vec<V> {
        (0..n)
            .map(|i| {
                V::new(
                    i as f32 * 8.,
                    (i * i % 103) as f32,
                    (i * i * 71 % 173) as f32,
                )
            })
            .collect()
    }
    #[test]
    fn finds_small_and_large_views_far_from_the_first_ids() {
        let map = scatter(520);
        let p = Pose::new(V::new(3090., 7., -240.), V::new(-0.08, 0.03, 0.22));
        for n in [5, 17, 80] {
            let mut visible: Vec<_> = map[401..401 + n]
                .iter()
                .rev()
                .map(|v| p.inverse() * (v - p.translation.vector))
                .collect();
            visible[2].x += 0.045;
            let (q, count, _) = super::super::relocate(&map, &visible)
                .unwrap_or_else(|| panic!("failed with {n} visible"));
            assert_eq!(count, n);
            assert!((p.inverse() * q).translation.vector.norm() < 1.);
        }
    }
    #[test]
    fn rejects_distant_duplicate_in_partial_view() {
        let mut map = scatter(22);
        let view = map[5..11].to_vec();
        map.extend(view.iter().map(|p| p + V::new(0., 1200., 0.)));
        assert!(super::super::relocate(&map, &view).is_none());
    }
}
