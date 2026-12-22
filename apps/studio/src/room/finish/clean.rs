//! Remove isolated Room fragments before indexing support or projecting RGB.
//! Relax only the interior of low-curvature surface patches. No hole filling.
use super::V;
use depthlab_stereo::tracking::Mesh;

pub(super) fn clean(mesh: &mut Mesh, pitch: f32) {
    if mesh.faces.len() < 256 || !(15.0..=30.).contains(&pitch) {
        return;
    }
    // Narrow legs and door frames can be separate surfaces. Restrict the
    // component test to tiny chips, and keep the original on sparse data.
    let filtered = mesh.components(Some(36));
    if filtered.faces.len() * 5 >= mesh.faces.len() * 4 {
        *mesh = filtered;
    }
    relax(mesh, pitch);
}

#[derive(Default, Clone)]
struct Ring {
    neighbors: V,
    normal: V,
    first: V,
    count: usize,
    boundary: usize,
    crease: bool,
    shortest: f32,
}

fn relax(mesh: &mut Mesh, pitch: f32) {
    let mut rings = vec![Ring::default(); mesh.vertices.len()];
    for tri in &mesh.faces {
        let [a, b, c] = tri.map(|i| mesh.vertices[i]);
        let Some(n) = (b - a).cross(&(c - a)).try_normalize(0.001) else {
            continue;
        };
        for i in 0..3 {
            let center = mesh.vertices[tri[i]];
            let r = &mut rings[tri[i]];
            let u = tri[(i + 1) % 3];
            let v = tri[(i + 2) % 3];
            if r.count == 0 {
                r.first = n;
                r.shortest = pitch;
            }
            r.crease |= r.first.dot(&n) < 0.87;
            r.normal += n;
            r.count += 1;
            r.boundary ^= u ^ v;
            let edge = mesh.vertices[u] - center;
            r.neighbors += edge;
            r.shortest = r.shortest.min(edge.norm());
        }
    }
    let mut shifts = vec![V::zeros(); mesh.vertices.len()];
    for (s, r) in shifts.iter_mut().zip(rings) {
        if r.boundary != 0 || r.count < 4 || r.crease {
            continue;
        }
        let n = r.normal.normalize();
        let step = 0.65 * n.dot(&r.neighbors) / r.count as f32;
        let limit = (0.14 * r.shortest).min(pitch * 0.10);
        *s = n * step.clamp(-limit, limit);
    }
    // Pin all three vertices if their combined moves would flatten, fold
    // or invert a thin triangle. Bound even the subset left after pinning.
    let mut pinned = vec![false; shifts.len()];
    for tri in &mesh.faces {
        let [a, b, c] = tri.map(|i| mesh.vertices[i]);
        let [x, y, z] = tri.map(|i| shifts[i].norm());
        let ab = (a - b).norm();
        let ac = (a - c).norm();
        let twice_area = (b - a).cross(&(c - a)).norm();
        if (x + y) * ac + (x + z) * ab + (x + y) * (x + z) >= 0.65 * twice_area {
            for &i in tri {
                pinned[i] = true;
            }
        }
    }
    for (i, p) in mesh.vertices.iter_mut().enumerate() {
        if !pinned[i] {
            *p += shifts[i];
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn fan(h: f32) -> Mesh {
        let mut vertices = vec![V::new(0., 0., h)];
        for i in 0..8 {
            let t = i as f32 * std::f32::consts::FRAC_PI_4;
            vertices.push(V::new(15. * t.cos(), 15. * t.sin(), 0.));
        }
        Mesh {
            vertices,
            faces: (0..8).map(|i| [0, i + 1, (i + 1) % 8 + 1]).collect(),
        }
    }
    #[test]
    fn mild_noise_relaxes_edges_and_relief_stay_put() {
        for h in [0., 1., 14.] {
            let mut m = fan(h);
            let original = m.vertices.clone();
            relax(&mut m, 15.);
            assert_eq!(m.vertices[1..], original[1..]);
            if h == 1. {
                assert!(m.vertices[0].z < 0.5 && m.vertices[0].z > 0.)
            } else {
                assert_eq!(m.vertices, original)
            }
        }
    }
}
