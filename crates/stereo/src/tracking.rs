//! Frame-to-keyframe registration in rectified left-camera coordinates.
use super::{F, H, Model, Point, W};
use nalgebra::{Isometry3, SMatrix, SVector, Vector3};
type V = Vector3<f32>;
pub type Pose = Isometry3<f32>;
const N: usize = W * H / 2;
fn project(p: V) -> Option<usize> {
    if p.z <= 0. {
        return None;
    }
    let x = (F as f32 * p.x / p.z + 384.).round() as i32;
    let y = (F as f32 * p.y / p.z * 0.5 + 158.).round() as i32;
    ((0..W as i32).contains(&x) && (0..H as i32 / 2).contains(&y))
        .then(|| y as usize * W + x as usize)
}
struct Reference {
    grid: Vec<V>,
    normals: Vec<V>,
    world: Pose,
}
impl Reference {
    fn new(points: &[V], world: Pose) -> Self {
        let mut grid = vec![V::zeros(); N];
        let mut normals = grid.clone();
        for &p in points {
            if let Some(i) = project(p) {
                grid[i] = p
            }
        }
        for i in 2 * W..N - 2 * W {
            let p = grid[i];
            if p.z == 0. || i % W < 4 || i % W >= W - 4 {
                continue;
            }
            let [a, b, c, d] = [grid[i - 4], grid[i + 4], grid[i - W * 2], grid[i + W * 2]];
            if [a, b, c, d]
                .iter()
                .all(|q| (q - p).norm_squared() < (p.z * 0.018).powi(2))
            {
                normals[i] = (b - a)
                    .cross(&(d - c))
                    .try_normalize(0.001)
                    .unwrap_or_default();
            }
        }
        Self {
            grid,
            normals,
            world,
        }
    }
    fn align(&self, src: &[V], mut pose: Pose) -> Option<(Pose, usize, f32)> {
        let mut quality = None;
        let seed = pose;
        for iter in 0..10 {
            let mut h = SMatrix::<f64, 6, 6>::zeros();
            let mut rhs = SVector::<f64, 6>::zeros();
            let mut error = 0.;
            let mut count = 0;
            let gate = if iter < 4 { 10. } else { 3. };
            for &s in src.iter().step_by(17) {
                let p = pose * s + pose.translation.vector;
                let Some(i) = project(p) else { continue };
                let n = self.normals[i];
                if n.norm_squared() < 0.9 {
                    continue;
                }
                let d = p - self.grid[i];
                if d.norm_squared() > gate * gate {
                    continue;
                }
                let r = d.dot(&n);
                let a = p.cross(&n) / 300.;
                let j = SVector::<f32, 6>::new(a.x, a.y, a.z, n.x, n.y, n.z).cast::<f64>();
                let w = 1. / (1. + (r as f64 / 0.6).powi(2));
                h += j * j.transpose() * w;
                rhs -= j * (r as f64 * w);
                count += 1;
                error += r * r;
            }
            if count < 100 || count * 17 * 10 < src.len() {
                return None;
            }
            let rms = (error / count as f32).sqrt();
            if iter == 9 {
                let vals = h.symmetric_eigen().eigenvalues;
                if rms > 1.1 || vals.min() < vals.max() * 0.00001 {
                    return None;
                }
                quality = Some((pose, count, rms));
                break;
            }
            let prior = seed * pose.inverse();
            let a = prior.rotation.scaled_axis() * 300.;
            let t = prior.translation.vector;
            let pull = SVector::<f32, 6>::new(a.x, a.y, a.z, t.x, t.y, t.z).cast::<f64>();
            let weight = count as f64 * 0.00015;
            rhs += pull * weight;
            h += SMatrix::identity() * weight;
            let x = h.cholesky()?.solve(&rhs).cast::<f32>();
            let rot = V::new(x[0], x[1], x[2]) / 300.;
            let t = V::new(x[3], x[4], x[5]);
            if !x.iter().all(|v| v.is_finite()) || rot.norm() > 0.08 || t.norm() > 20. {
                return None;
            }
            pose = Pose::new(t, rot) * pose;
            pose.rotation.renormalize();
        }
        quality
    }
}
#[derive(Default)]
pub struct Tracker {
    reference: Option<Reference>,
    last: Pose,

    pub accepted: usize,
    pub lost: usize,
}
pub struct Fix {
    pub pose: Pose,
    pub support: usize,
    pub rms: f32,
}
pub fn rectified(m: &Model, points: &[Point]) -> Vec<V> {
    let a = m.axes.transpose().cast::<f32>();
    points.iter().map(|p| a * V::from(p.xyz)).collect()
}
impl Tracker {
    pub fn update(&mut self, points: &[V]) -> Option<Fix> {
        if points.len() < 4000 {
            self.lost += 1;
            return None;
        }
        let fix = if let Some(r) = &self.reference {
            let seed = r.world.inverse() * self.last;
            let Some((local, support, rms)) = r.align(points, seed) else {
                self.lost += 1;
                return None;
            };
            let change = seed.inverse() * local;
            if change.translation.vector.norm() > 14. || change.rotation.angle() > 0.06 {
                self.lost += 1;
                return None;
            }
            let mut pose = r.world * local;
            pose.rotation.renormalize();
            if local.translation.vector.norm() > 12. || local.rotation.angle() > 0.065 {
                self.reference = Some(Reference::new(points, pose))
            }
            Fix { pose, support, rms }
        } else {
            let r = Reference::new(points, Pose::identity());
            let Some((_, support, rms)) = r.align(points, Pose::identity()) else {
                self.lost += 1;
                return None;
            };
            self.reference = Some(r);
            Fix {
                pose: Pose::identity(),
                support,
                rms,
            }
        };

        self.last = fix.pose;
        self.accepted += 1;
        Some(fix)
    }
}
/// Fuse one visible surface per ray of the initial view. No extrapolation.
pub struct Surface {
    depth: Vec<f32>,
    weight: Vec<u32>,
    seen: Vec<usize>,
    frame: usize,
}
impl Default for Surface {
    fn default() -> Self {
        Self {
            depth: vec![0.; N],
            weight: vec![0; N],
            seen: vec![0; N],
            frame: 0,
        }
    }
}
impl Surface {
    pub fn add(&mut self, pose: Pose, points: &[V]) {
        self.frame += 1;
        for &v in points {
            let p = pose * v + pose.translation.vector;
            let Some(i) = project(p) else { continue };
            if self.seen[i] == self.frame {
                continue;
            }
            let z = &mut self.depth[i];
            let w = &mut self.weight[i];
            if *w > 0 && (*z - p.z).abs() > 2.5 {
                continue;
            }
            self.seen[i] = self.frame;
            *w += 1;
            *z += (p.z - *z) / (*w as f32);
        }
    }
    pub fn mesh(&self, m: &Model) -> Mesh {
        let mut index = vec![usize::MAX; N];
        let mut vertices = vec![];
        let mut faces = vec![];
        for (i, &z) in self.depth.iter().enumerate() {
            if self.weight[i] < (self.frame as u32).clamp(1, 3) {
                continue;
            }
            index[i] = vertices.len();
            let p =
                V::new((i % W) as f32 - 384., (i / W * 2) as f32 - 316., F as f32) * (z / F as f32);
            vertices.push(m.axes.cast::<f32>() * p);
        }
        for i in 0..N - W {
            if i % W == W - 1 {
                continue;
            }
            for tri in [[i, i + W, i + 1], [i + 1, i + W, i + W + 1]] {
                let ids = tri.map(|j| index[j]);
                if ids.contains(&usize::MAX) {
                    continue;
                }
                let [a, b, c] = ids.map(|j| vertices[j]);
                let limit = (self.depth[i + W] * 0.006).clamp(0.9, 3.);
                if (a - b).norm().max((a - c).norm()).max((b - c).norm()) < limit {
                    faces.push(ids)
                }
            }
        }
        Mesh { vertices, faces }.compact()
    }
}
pub struct Mesh {
    pub vertices: Vec<V>,
    pub faces: Vec<[usize; 3]>,
}
impl Mesh {
    fn compact(mut self) -> Self {
        let mut remap = vec![usize::MAX; self.vertices.len()];
        let mut v = Vec::new();
        for i in self.faces.iter_mut().flatten() {
            if remap[*i] == usize::MAX {
                remap[*i] = v.len();
                v.push(self.vertices[*i])
            }
            *i = remap[*i];
        }
        self.vertices = v;
        self
    }
    /// Largest surface by triangle count. Keep the full scan separately.
    pub fn largest(&self) -> Self {
        fn root(p: &mut [usize], mut i: usize) -> usize {
            while p[i] != i {
                p[i] = p[p[i]];
                i = p[i];
            }
            i
        }
        let mut parents: Vec<_> = (0..self.vertices.len()).collect();
        for &[a, b, c] in &self.faces {
            let k = root(&mut parents, a);
            for j in [b, c] {
                let q = root(&mut parents, j);
                parents[q] = k;
            }
        }
        let mut counts = vec![0usize; parents.len()];
        for t in &self.faces {
            counts[root(&mut parents, t[0])] += 1
        }
        let keep = counts
            .iter()
            .enumerate()
            .max_by_key(|(_, n)| *n)
            .map(|(i, _)| i);
        let faces = self
            .faces
            .iter()
            .copied()
            .filter(|t| Some(root(&mut parents, t[0])) == keep)
            .collect();
        Self {
            vertices: self.vertices.clone(),
            faces,
        }
        .compact()
    }

    pub fn save(&self, path: &std::path::Path) -> super::Result<()> {
        use std::io::{BufWriter, Write};
        if self.faces.is_empty() {
            return Err("no connected surface".into());
        }
        let mut f = BufWriter::new(std::fs::File::create_new(path)?);
        writeln!(
            f,
            "ply\nformat ascii 1.0\ncomment DepthLab native left camera units\nelement vertex {}\nproperty float x\nproperty float y\nproperty float z\nelement face {}\nproperty list uchar int vertex_indices\nend_header",
            self.vertices.len(),
            self.faces.len()
        )?;
        for p in &self.vertices {
            writeln!(f, "{:.5} {:.5} {:.5}", p.x, p.y, p.z)?
        }
        for [a, b, c] in &self.faces {
            writeln!(f, "3 {a} {b} {c}")?
        }
        f.flush()?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn largest_surface_keeps_valid_indices() {
        let mesh = Mesh {
            vertices: vec![V::zeros(); 10],
            faces: vec![[8, 7, 6], [4, 2, 3], [2, 4, 5]],
        };
        let big = mesh.largest();
        assert_eq!(big.vertices.len(), 4);
        assert_eq!(big.faces, vec![[0, 1, 2], [1, 0, 3]]);
    }
    #[test]
    fn known_motion_loss_and_return() {
        let mut t = Tracker::default();
        let points: Vec<_> = (0..N)
            .filter(|i| (250..530).contains(&(i % W)) && (85..230).contains(&(i / W)))
            .map(|i| {
                let x = (i % W) as f32 - 384.;
                let y = (i / W * 2) as f32 - 316.;
                let z = 300. + 11. * (x / 42.).sin() + 9. * (y / 36.).cos();
                V::new(x, y, 660.) * (z / 660.)
            })
            .collect();
        let flat: Vec<_> = points.iter().map(|p| p * (300. / p.z)).collect();
        assert!(t.update(&flat).is_none());
        t.update(&points).unwrap();
        let truth = Pose::new(V::new(2., -1., 3.), V::new(0.006, -0.003, 0.009));
        let input: Vec<_> = points
            .iter()
            .map(|p| truth.inverse() * (p - truth.translation.vector))
            .collect();
        let fix = t.update(&input).unwrap();
        let err = truth.inverse() * fix.pose;
        assert!(
            err.translation.vector.norm() < 0.2 && err.rotation.angle() < 0.001,
            "{err:?}"
        );
        assert!(t.update(&[]).is_none());
        let shifted: Vec<_> = points.iter().map(|p| p + V::new(0., 0., 150.)).collect();
        assert!(t.update(&shifted).is_none());
        assert!(t.update(&points).unwrap().pose.translation.vector.norm() < 0.1);
    }
}
