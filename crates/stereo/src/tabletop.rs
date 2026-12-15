//! Upright tabletop scenes in native left-camera space. Preserve the source mesh.
use crate::{hybrid::V, tracking::Mesh};
use std::collections::{BTreeMap, BTreeSet};
type Cell = [i32; 3];
fn cell(p: V) -> Cell {
    (p / 5.).map(|x| x.floor() as i32).into()
}
fn plane(points: &[V]) -> Option<(V, f32)> {
    if points.len() < 60 {
        return None;
    }
    let mut seed = 4321u32;
    let mut pick = || {
        seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
        points[(seed as usize) % points.len()]
    };
    let mut best = 0;
    let mut normal = V::y();
    let mut d = 0.;
    for _ in 0..800 {
        let a = pick();
        let b = pick();
        let c = pick();
        let cross = (a - b).cross(&(a - c));
        if cross.norm() < 300. {
            continue;
        }
        let n = cross.normalize() * cross.y.signum();
        if n.y < 0.90 {
            continue;
        }
        let distance = n.dot(&a);
        if distance > 0. {
            continue;
        }
        let support = points
            .iter()
            .filter(|v| (n.dot(v) - distance).abs() < 1.7)
            .count();
        if support > best {
            best = support;
            normal = n;
            d = distance
        }
    }
    if best < 40 || best * 6 < points.len() {
        return None;
    }
    for _ in 0..3 {
        let mut mat = nalgebra::Matrix3::zeros();
        let mut rhs = V::zeros();
        for p in points.iter().filter(|v| (normal.dot(v) - d).abs() < 1.7) {
            let q = V::new(p.x, p.z, 1.);
            mat += q * q.transpose();
            rhs += q * p.y;
        }
        let r = mat.lu().solve(&rhs)?;
        normal = V::new(-r.x, 1., -r.y).normalize();
        d = r.z * normal.y;
    }
    (normal.y > 0.9).then_some((normal, d))
}
impl Mesh {
    pub fn tabletop(&self) -> Option<(Mesh, V, f32)> {
        let mut horizontal = vec![];
        for &[i, j, k] in &self.faces {
            let a = self.vertices[i];
            let n = (self.vertices[j] - a).cross(&(self.vertices[k] - a));
            if n.y.abs() > 0.82 * n.norm() && a.z < 550. && a.y < 5. {
                horizontal.push(a)
            }
        }
        let subset: Vec<_> = horizontal
            .iter()
            .step_by((horizontal.len() / 8000).max(1))
            .copied()
            .collect();
        let (n, d) = plane(&subset)?;
        let mut cells = BTreeMap::<Cell, usize>::new();
        let mut above = vec![];
        for &p in &self.vertices {
            let h = n.dot(&p) - d;
            let keep = (2.5..=280.).contains(&h) && (90.0..=550.).contains(&p.z);
            above.push(keep);
            if keep {
                *cells.entry(cell(p)).or_default() += 1;
            }
        }
        let mut choice = None;
        let mut best = f32::INFINITY;
        while let Some((start, count)) = cells.pop_first() {
            let mut group = BTreeSet::new();
            let mut todo = vec![start];
            let mut mass = count;
            while let Some([x, y, z]) = todo.pop() {
                group.insert([x, y, z]);
                for i in -1..=1 {
                    for j in -1..=1 {
                        for k in -1..=1 {
                            let neighbor = [x + i, y + j, z + k];
                            if let Some(w) = cells.remove(&neighbor) {
                                mass += w;
                                todo.push(neighbor)
                            }
                        }
                    }
                }
            }
            if mass < 150 || group.len() < 15 {
                continue;
            }
            let mut near = f32::INFINITY;
            let mut high = 0f32;
            let mut front = vec![];
            for &key in &group {
                let p = V::from(key.map(|v| 5. * v as f32 + 2.5));
                let h = n.dot(&p) - d;
                near = near.min(h);
                high = high.max(h);
                front.push(p.z + 0.25 * p.x.abs());
            }
            if near > 18. || high < 15. {
                continue;
            }
            front.sort_unstable_by(f32::total_cmp);
            let score = front[front.len() / 5];
            if score < best {
                best = score;
                choice = Some(group)
            }
        }
        let keep = choice?;
        let mask: Vec<_> = self
            .vertices
            .iter()
            .zip(above)
            .map(|(&p, valid)| valid && keep.contains(&cell(p)))
            .collect();
        let faces: Vec<_> = self
            .faces
            .iter()
            .filter(|f| f.iter().all(|&i| mask[i]))
            .copied()
            .collect();
        if faces.len() < 50 {
            return None;
        }
        Some((
            Mesh {
                vertices: self.vertices.clone(),
                faces,
            }
            .compact(),
            n,
            d,
        ))
    }
}
#[test]
fn tilted_table_with_two_objects() {
    let mut mesh = Mesh {
        vertices: vec![],
        faces: vec![],
    };
    for layer in 0..3 {
        let side = if layer == 0 { 80 } else { 22 };
        let base = mesh.vertices.len();
        for j in 0..side {
            for i in 0..side {
                let x = (i as f32 - side as f32 / 2.) * 2.;
                let z = if layer == 0 {
                    190. + 2. * j as f32
                } else {
                    layer as f32 * 160. + 100.
                };
                let h = if layer == 0 { 0. } else { j as f32 * 2. };
                mesh.vertices.push(V::new(x, -50. + x * 0.08 + h, z));
                let k = base + i + j * side;
                if i > 0 && j > 0 {
                    mesh.faces.push([k, k - side, k - 1]);
                }
            }
        }
    }
    let (object, n, _) = mesh.tabletop().unwrap();
    assert!(n.y > 0.99 && object.vertices.iter().all(|p| p.z == 260. && p.y > -51.));
    assert!(object.tabletop().is_none());
}
