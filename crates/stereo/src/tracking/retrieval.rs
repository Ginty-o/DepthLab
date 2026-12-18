//! Multi-scale occupancy search in scan coordinates. Hash collisions can
//! propose work but never authorize a pose. Verification uses measured rays.
use super::*;
const WORDS: usize = 65536;
const SPACING: [f32; 5] = [16., 8., 4., 2., 1.];
pub(in crate::tracking::natural) struct Pyramid([Vec<u64>; 5]);

fn index(q: V) -> usize {
    let [x, y, z] = [q.x, q.y, q.z].map(|v| v.floor() as i32 as u32);
    (x.wrapping_mul(73856093) ^ y.wrapping_mul(19349663) ^ z.wrapping_mul(83492791)) as usize
        & (WORDS * 64 - 1)
}
impl Pyramid {
    pub(super) fn build(a: &Atlas) -> Self {
        let mut grid = Self(SPACING.map(|_| vec![0; WORDS]));
        for k in &a.keys {
            for &v in k.cloud.iter().step_by(2) {
                let p = transform(k.pose, v);
                for (j, &spacing) in SPACING.iter().enumerate() {
                    let i = index(p * (1. / spacing));
                    grid.0[j][i / 64] |= 1 << (i % 64);
                }
            }
        }
        grid
    }
    pub(super) fn search(&self, t: &Tracker, points: &[V]) -> Vec<(usize, Pose)> {
        let a = &t.atlas;
        let heading = a.heading.filter(|_| t.failures <= 160);
        let mean = center(points);
        let samples: Vec<_> = points
            .iter()
            .enumerate()
            .step_by(points.len().div_ceil(152).max(1))
            .filter(|(i, _)| i % 17 != 8)
            .map(|(_, v)| *v)
            .collect();
        let mut seeds = Vec::new();
        for k in &a.keys {
            let Some(s) = &k.sketch else { continue };
            let mut p = k.pose;
            if let Some(h) = heading {
                if h.angle_to(&p.rotation) > 0.65 {
                    continue;
                }
                p.rotation = h;
            }
            seeds.push(p);
            p.translation.vector = transform(k.pose, s.mean) - p * mean;
            seeds.push(p);
        }
        let mut ranked = vec![];
        let mut beam: Vec<(usize, Pose)> = seeds.iter().step_by(2).map(|&p| (0, p)).collect();
        for (level, &step) in SPACING.iter().enumerate() {
            let table = &self.0[level];
            let mut score = |p: Pose| {
                let r = p.rotation.to_rotation_matrix();
                let shift = p.translation.vector;
                let n = samples
                    .iter()
                    .filter(|&&v| {
                        let i = index((r * v + shift) * (1. / step));
                        (table[i / 64] >> (i % 64)) & 1 != 0
                    })
                    .count();
                ranked.push((n, p));
            };
            for &p in &seeds {
                score(p);
            }
            for &(_, p) in &beam {
                for x in -1..=1 {
                    for y in -1..=1 {
                        for z in -1..=1 {
                            if x == 0 && y == 0 && z == 0 {
                                continue;
                            }
                            let d = V::new(x as f32, y as f32, z as f32);
                            let mut q = p;
                            q.translation.vector += d * step;
                            score(q);
                            if heading.is_none() && level > 0 {
                                let mut q = p * Pose::new(V::zeros(), d * (step / 180.));
                                q.translation.vector += p * mean - q * mean;
                                score(q);
                            }
                        }
                    }
                }
            }
            ranked.sort_by_key(|&(n, _)| std::cmp::Reverse(n));
            beam.clear();
            for (n, p) in ranked.drain(..) {
                if !beam
                    .iter()
                    .any(|&(_, q)| distance(q, p) < step * step * 0.9)
                {
                    beam.push((n, p));
                    if beam.len() == 20 {
                        break;
                    }
                }
            }
            seeds = beam.iter().map(|&(_, p)| p).collect();
        }
        // Rank the finalists with a second, denser sample.
        for (cost, p) in &mut beam {
            let rot = p.rotation.to_rotation_matrix();
            let table = &self.0[4];
            *cost = points
                .iter()
                .enumerate()
                .step_by(points.len().div_ceil(900).max(1))
                .filter(|&(j, &v)| {
                    if j % 17 == 8 {
                        return false;
                    }
                    let i = index(rot * v + p.translation.vector);
                    (table[i / 64] >> (i % 64)) & 1 != 0
                })
                .count();
        }
        beam.sort_by_key(|&(n, _)| std::cmp::Reverse(n));
        beam
    }
}
