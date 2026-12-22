//! Disposable fine tiles in the same native frame and lattice as Finish.
//! Never used to seed a pose, make a measurement or overwrite a saved mesh.
use super::*;
use crate::{
    dense::{DEPTHS, FULL, HALF},
    trajectory::depth::{DepthView, screen},
};
use std::collections::VecDeque;

const PITCH: f32 = 0.38;
const BLOCKS: usize = 14_000;
const PER_VIEW: usize = 8_000;
const MAX_EDGES: usize = 650_000;
pub struct Progressive {
    grid: Grid,
    recent: VecDeque<([f32; 12], Vec<f32>)>,
    ages: Vec<(u64, Key)>,
    clock: u64,
}
impl Default for Progressive {
    fn default() -> Self {
        Self {
            grid: Grid {
                idx: HashMap::new(),
                fine: vec![],
                data: vec![],
                pitch: PITCH,
                vote_pitch: PITCH,
            },
            recent: VecDeque::new(),
            ages: vec![],
            clock: 0,
        }
    }
}
impl Progressive {
    /// Exactly one integration per independent, accepted stereo pair. The copy
    /// used for live visibility screening is deliberately separate from the cache.
    pub fn observe(&mut self, rows: [f32; 12], maps: &[f32], light: &[u8], far: f32) -> Result<()> {
        if maps.len() != DEPTHS
            || light.len() != HALF
            || !far.is_finite()
            || far <= 0.
            || !rows.iter().all(|x| x.is_finite())
            || maps
                .iter()
                .any(|&d| d != 0. && !(100.0..=600.).contains(&d))
        {
            return Err("invalid live detail input".into());
        }
        let r = Matrix3::from_fn(|i, j| rows[i * 4 + j]);
        let v = V::new(rows[3], rows[7], rows[11]);
        if (r.transpose() * r - Matrix3::identity()).norm() > 1e-4
            || r.determinant() < 0.999
            || v.norm() > 5000.
        {
            return Err("invalid live detail pose".into());
        }
        let mut frame = Frame {
            r,
            v,
            scale: 2,
            w: 1536,
            h: 1264,
            depth: maps[HALF..].to_vec(),
            luma: light.to_vec(),
            confidence: vec![],
        };
        debug_assert_eq!(frame.depth.len(), FULL);
        for z in &mut frame.depth {
            if *z > far {
                *z = 0.;
            }
        }
        self.recent.push_back((rows, maps[..HALF].to_vec()));
        if self.recent.len() > 16 {
            self.recent.pop_front();
        }
        let views = self
            .recent
            .iter()
            .map(|(rows, depth)| DepthView { rows: *rows, depth })
            .collect::<Vec<_>>();
        let poses = views.iter().map(|v| v.rows).collect::<Vec<_>>();
        screen(&mut frame.depth, views.len() - 1, &views, &poses)?;
        // Prefer the work area near the optical axis. Keep earlier tiles until
        // space is needed so a small sweep can accumulate additional evidence.
        let mut keys = frame.tiles(PITCH, PITCH).into_keys().collect::<Vec<_>>();
        if keys.len() > PER_VIEW {
            let rank = |k: &Key| {
                let p = r * ((vec(*k) + V::repeat(0.5)) * (8. * PITCH)) + v;
                (((p.x * p.x + p.y * p.y) / p.z.powi(2) * 1e6) as u32, *k)
            };
            keys.select_nth_unstable_by_key(PER_VIEW, rank);
            keys.truncate(PER_VIEW);
        }
        self.reserve(&keys);
        self.grid.integrate(&keys, &frame);
        Ok(())
    }
    fn reserve(&mut self, keys: &[Key]) {
        self.clock += 1;
        let mut add = vec![];
        for &k in keys {
            if let Some(&id) = self.grid.idx.get(&k) {
                self.ages[id].0 = self.clock;
                // Long stationary scans cannot overflow u16 counters. Reduce
                // history together, retaining the mean and the weighted variance.
                for vote in &mut self.grid.data[id] {
                    if vote.hits >= 2048 {
                        vote.hits /= 2;
                        vote.near /= 2;
                        vote.sum *= 0.5;
                    }
                }
            } else {
                add.push(k);
            }
        }
        let mut cold = vec![];
        if self.ages.len() + add.len() > BLOCKS {
            cold.extend((0..self.ages.len()).filter(|&i| self.ages[i].0 != self.clock));
            cold.sort_unstable_by_key(|&i| std::cmp::Reverse(self.ages[i]));
        }
        for k in add {
            let i = if self.ages.len() < BLOCKS {
                self.grid.fine.push(true);
                self.grid.data.push(vec![Vote::default(); 512]);
                self.ages.push((self.clock, k));
                self.ages.len() - 1
            } else {
                let i = cold.pop().unwrap();
                self.grid.idx.remove(&self.ages[i].1);
                self.ages[i] = (self.clock, k);
                self.grid.data[i].fill(Vote::default());
                i
            };
            self.grid.idx.insert(k, i);
        }
    }
    /// Cache neighboring tile indices per block. Directly index the 8^3
    /// cells so a vertex shared by four quads is evaluated and shaded once.
    pub fn mesh(&self) -> Option<Mesh> {
        const NONE: u32 = u32::MAX;
        let mut ids = vec![[NONE; 512]; self.ages.len()];
        let mut vertices = vec![];
        let mut faces = vec![];
        for (id, &(_, tile)) in self.ages.iter().enumerate() {
            let data = &self.grid.data[id];
            let mut neighbors = [usize::MAX; 27];
            let mut index = |x: usize, y: usize, z: usize| {
                // Coordinates are offset by 1, so both halo nodes fit in 0..10.
                let ijk = [x, y, z];
                let [a, b, c] = ijk.map(|i| (i + 7) >> 3);
                let entry = &mut neighbors[a + 3 * b + 9 * c];
                if *entry == usize::MAX {
                    let key = std::array::from_fn(|j| tile[j] + [a, b, c][j] as i32 - 1);
                    *entry = self.grid.idx.get(&key).copied().unwrap_or(self.ages.len());
                }
                let [i, j, k] = ijk.map(|v| (v + 7) & 7);
                (*entry, i + 8 * j + 64 * k)
            };
            for (i, v) in data.iter().enumerate() {
                let Some(d) = v.valid(PITCH) else { continue };
                if d.abs() > 1.9 * PITCH {
                    continue;
                }
                let local = [1 + (i & 7), 1 + ((i >> 3) & 7), 1 + (i >> 6)];
                for axis in 0..3 {
                    let mut n = local;
                    n[axis] += 1;
                    let (block, j) = index(n[0], n[1], n[2]);
                    let Some(other) = self.grid.data.get(block).map(|b| b[j]) else {
                        continue;
                    };
                    if (other.mean < 0.) == (d < 0.)
                        || (d - other.mean).abs() >= PITCH * 2.8
                        || other.valid(PITCH).is_none()
                    {
                        continue;
                    }
                    let mut quad = [0; 4];
                    let mut valid = true;
                    for (dst, offset) in quad.iter_mut().zip([0, 1, 3, 2]) {
                        let mut c = local;
                        c[(axis + 1) % 3] -= offset & 1;
                        c[(axis + 2) % 3] -= offset >> 1;
                        let (b, k) = index(c[0], c[1], c[2]);
                        if b >= ids.len() {
                            valid = false;
                            break;
                        }
                        if ids[b][k] == NONE {
                            let mut samples = [0.; 8];
                            let mut full = true;
                            for (t, out) in samples.iter_mut().enumerate() {
                                let (m, u) =
                                    index(c[0] + (t & 1), c[1] + ((t >> 1) & 1), c[2] + (t >> 2));
                                let Some(depth) =
                                    self.grid.data.get(m).and_then(|a| a[u].valid(PITCH))
                                else {
                                    full = false;
                                    break;
                                };
                                *out = depth;
                            }
                            let cell = std::array::from_fn(|j| 8 * tile[j] + c[j] as i32 - 1);
                            ids[b][k] = if full
                                && let Some(pos) = super::super::crossing(cell, samples, PITCH)
                            {
                                vertices.push(pos);
                                (vertices.len() - 1) as u32
                            } else {
                                NONE - 1
                            };
                        }
                        if ids[b][k] == NONE - 1 {
                            valid = false;
                            break;
                        }
                        *dst = ids[b][k] as usize;
                    }
                    if !valid {
                        continue;
                    }
                    if d >= 0. {
                        quad.reverse();
                    }
                    let [i, j, k, l] = quad;
                    if (vertices[i] - vertices[k]).norm_squared()
                        > (vertices[j] - vertices[l]).norm_squared()
                    {
                        faces.extend([[i, j, l], [j, k, l]]);
                    } else {
                        faces.extend([[i, j, k], [i, k, l]]);
                    }
                    if faces.len() >= MAX_EDGES * 2 {
                        return None;
                    }
                }
            }
        }
        if faces.is_empty() {
            return None;
        }
        Some(Mesh { vertices, faces }.compact().without_collapsed_faces())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn full_depth_steps_require_support_and_match_reference_extraction() {
        let mut g = Progressive::default();
        let mut maps = vec![0.; DEPTHS];
        let mut light = vec![135; HALF];
        let mut seed = 17u32;
        let mut rows = [1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1., 0.];
        assert!(g.observe(rows, &maps[..HALF], &light, 550.).is_err());
        for frame in 0..12 {
            let t = (frame as f32 - 5.5) * 0.092;
            rows[3] = t;
            light.fill(135);
            for y in 496..768 {
                for x in 608..928 {
                    seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                    let u = (x as f32 - 768.) * 270.17 / 1320. - t;
                    let step = if u < -8. {
                        0.
                    } else if u > 8. {
                        2.
                    } else {
                        0.5
                    };
                    let k = x / 2 + (y / 2) * 768;
                    let mut z = 270.17 - step;
                    if frame % 4 == 0 && step > 0. {
                        light[k] = if frame % 8 == 0 { 0 } else { 255 };
                        z += 0.10;
                    }
                    z += 0.08 * ((seed >> 16) as f32 / 65536. - 0.5);
                    maps[k] = z;
                    maps[HALF + x + y * 1536] = if seed.is_multiple_of(13) { 0. } else { z };
                }
            }
            // A disjoint near patch in one frame, and a persistent out-of-range return.
            for y in 488..528 {
                for x in 975..1040 {
                    maps[HALF + x + y * 1536] = if frame == 0 { 210. } else { 490. };
                }
            }
            g.observe(rows, &maps, &light, 400.).unwrap();
            if frame == 1 {
                assert!(g.mesh().is_none());
            }
        }
        let mesh = g.mesh().unwrap();
        assert!(mesh.vertices.iter().all(|v| v.z > 267. && v.z < 271.));
        let levels = [-16., 0., 16.].map(|x| {
            let mut z = mesh
                .vertices
                .iter()
                .filter(|p| (p.x - x).abs() < 4. && p.y.abs() < 10.)
                .map(|p| p.z)
                .collect::<Vec<_>>();
            assert!(z.len() > 300);
            z.sort_unstable_by(f32::total_cmp);
            z[z.len() / 2]
        });
        let steps = [levels[0] - levels[1], levels[0] - levels[2]];
        println!("Live steps {steps:?}");
        assert!((steps[0] - 0.50).abs() < 0.05 && (steps[1] - 2.).abs() < 0.05);
        // Include winding, both diagonals and negative tile boundaries.
        let triangles = |m: Mesh| {
            let mut tris = m
                .faces
                .iter()
                .map(|f| f.map(|i| <[f32; 3]>::from(m.vertices[i]).map(f32::to_bits)))
                .collect::<Vec<_>>();
            tris.sort_unstable();
            tris
        };
        assert!(triangles(mesh) == triangles(g.grid.extract().unwrap()));
    }
}
