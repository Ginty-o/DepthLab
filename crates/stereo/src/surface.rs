//! Optional geometry export only. Keep measured vertices for tracking and picks.
use crate::tracking::Mesh;
use nalgebra::Vector3;
type V = Vector3<f32>;

fn area(v: &[V], [a, b, c]: [usize; 3]) -> V {
    (v[b] - v[a]).cross(&(v[c] - v[a]))
}

impl Mesh {
    /// Normal-only bilateral relaxation on the mesh graph. No new edges or holes filled.
    pub fn fair(&self, pitch: f32) -> Mesh {
        self.fair_protected(pitch, |_| false)
    }

    /// Extra evidence may freeze a vertex, never displace it.
    pub fn fair_protected(&self, pitch: f32, protect: impl Fn(usize) -> bool) -> Mesh {
        let mut vertices = self.vertices.clone();
        let mut edges = vec![Vec::new(); vertices.len()];
        let mut normal = vec![V::zeros(); vertices.len()];
        let mut pin: Vec<_> = (0..vertices.len()).map(protect).collect();
        for &face in &self.faces {
            let n = area(&vertices, face);
            for i in 0..3 {
                let a = face[i];
                normal[a] += n;
                edges[a].push(face[(i + 1) % 3]);
                edges[a].push(face[(i + 2) % 3]);
            }
        }
        for (i, list) in edges.iter_mut().enumerate() {
            normal[i] = normal[i].try_normalize(1e-8).unwrap_or_default();
            list.sort_unstable();
            let mut k = 0;
            while k < list.len() {
                let j = list[k];
                let a = k;
                while k < list.len() && list[k] == j {
                    k += 1;
                }
                if k - a != 2 {
                    pin[i] = true;
                    pin[j] = true;
                }
            }
            list.dedup();
        }
        for &f in &self.faces {
            let n = area(&vertices, f).try_normalize(1e-8).unwrap_or_default();
            if f.iter().any(|&i| n.dot(&normal[i]) < 0.84) {
                for i in f {
                    pin[i] = true;
                }
            }
        }
        // Lock the weights to the measured surface to avoid creeping over ridges.
        let mut limits = vec![pitch * 0.25; vertices.len()];
        let mut weights = vec![Vec::new(); vertices.len()];
        for (i, list) in edges.iter().enumerate() {
            if pin[i] {
                continue;
            }
            // Short edges and constrained neighbors need smaller steps.
            for &j in list {
                let ratio = if pin[j] { 0.09 } else { 0.25 };
                limits[i] = limits[i].min((vertices[j] - vertices[i]).norm() * ratio);
            }
            let mut ring = list.clone();
            for &j in list {
                if !pin[j] {
                    ring.extend_from_slice(&edges[j]);
                }
            }
            ring.sort_unstable();
            ring.dedup();
            for j in ring {
                let d = (vertices[j] - vertices[i]) / pitch;
                let cos = normal[i].dot(&normal[j]);
                let h = normal[i].dot(&d);
                if j != i && cos > 0.72 && h.abs() < 0.75 && d.norm_squared() < 9. {
                    let w = (-0.32 * d.norm_squared() - 6. * h * h - 7. * (1. - cos)).exp();
                    weights[i].push((j, w));
                }
            }
        }
        let mut next = vertices.clone();
        for _ in 0..4 {
            for (i, row) in weights.iter().enumerate() {
                let mut sum = 0.;
                let mut w = 0.;
                for &(j, a) in row {
                    sum += a * normal[i].dot(&(vertices[j] - vertices[i]));
                    w += a;
                }
                if w > 1. && row.len() >= 4 {
                    let shift = normal[i].dot(&(vertices[i] - self.vertices[i])) + 0.64 * sum / w;
                    next[i] = self.vertices[i] + normal[i] * shift.clamp(-limits[i], limits[i]);
                }
            }
            vertices.copy_from_slice(&next);
        }
        // Revert any folded or nearly collapsed face, including affected neighbors.
        loop {
            let mut reverted = false;
            for &face in &self.faces {
                let n = area(&self.vertices, face);
                if n.dot(&area(&vertices, face)) < 0.2 * n.norm_squared() {
                    for i in face {
                        reverted |= vertices[i] != self.vertices[i];
                        vertices[i] = self.vertices[i];
                    }
                }
            }
            if !reverted {
                break;
            }
        }
        Mesh {
            vertices,
            faces: self.faces.clone(),
        }
    }
}

#[test]
fn rough_sheet_retains_crease_rim_and_connectivity() {
    let mut m = Mesh {
        vertices: vec![],
        faces: vec![],
    };
    for y in 0..31 {
        for x in 0..31 {
            let sign = if (x + y) % 2 == 0 { 1. } else { -1. };
            let h = if x == 15 { 0. } else { 0.08 * sign };
            m.vertices
                .push(V::new(x as f32, y as f32, (x as f32 - 15.).abs() + h));
            if x > 0 && y > 0 {
                let i = y * 31 + x;
                m.faces.extend([[i - 32, i - 31, i], [i - 32, i, i - 1]])
            }
        }
    }
    let out = m.fair(1.);
    let protected = m.fair_protected(1., |i| i % 31 == 8);
    for i in (8..m.vertices.len()).step_by(31) {
        assert_eq!(protected.vertices[i], m.vertices[i]);
    }
    assert_eq!(protected.faces, m.faces);
    assert_eq!(out.faces, m.faces);
    for (i, (&p, &q)) in m.vertices.iter().zip(&out.vertices).enumerate() {
        assert!((p - q).norm() < 0.401);
        if i % 31 == 15 || i % 31 == 0 || i < 31 {
            assert_eq!(p, q)
        }
    }
    let p = out.vertices[31 * 12 + 8];
    assert!((p.z - (p.x - 15.).abs()).abs() < 0.04);
    for &f in &out.faces {
        assert!(area(&m.vertices, f).dot(&area(&out.vertices, f)) > 0.);
    }
}
