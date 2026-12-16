//! Regularized dual contouring. Only edges with two observed endpoints participate.
use super::*;
use nalgebra::Matrix3;
#[derive(Default)]
struct Qef {
    a: Matrix3<f32>,
    b: V,
    center: V,
    normal: V,
    q: f32,
    n: usize,
}
fn add(mut key: Key, axis: usize, d: i32) -> Key {
    key[axis] += d;
    key
}
pub(super) fn extract(field: Field, adaptive: bool) -> Result<Output, &'static str> {
    let mut cells = HashMap::<Key, usize>::new();
    let mut fits = Vec::<Qef>::new();
    let mut keys = field.nodes.keys().copied().collect::<Vec<_>>();
    keys.sort_unstable();
    let mut quads = vec![];
    let mut competing = 0;
    for k in keys {
        let node = &field.nodes[&k];
        competing += usize::from(node.layers[1].count >= 3);
        let Some((a, n, c)) = node.value() else {
            continue;
        };
        for axis in 0..3 {
            let Some((b, m, d)) = field.nodes.get(&add(k, axis, 1)).and_then(Node::value) else {
                continue;
            };
            if (a < 0.) == (b < 0.) || n.dot(&m) < 0.25 {
                continue;
            }
            let normal = (n + m).normalize();
            // A small opposite slope is common at tangential crossings.
            // Sign order fixes winding. Reject only strong reversals.
            if normal[axis] * (b - a).signum() < -0.5 {
                continue;
            }
            let mut pt = V::from(k.map(|v| v as f32));
            pt[axis] += a / (a - b);
            let u = (axis + 1) % 3;
            let v = (axis + 2) % 3;
            let lo = add(add(k, u, -1), v, -1);
            let mut face = [lo, add(lo, u, 1), k, add(lo, v, 1)].map(|key| {
                let j = *cells.entry(key).or_insert_with(|| {
                    fits.push(Qef::default());
                    fits.len() - 1
                });
                let f = &mut fits[j];
                let diff = pt - V::from(key.map(|x| x as f32));
                f.a += normal * normal.transpose();
                f.b += normal * normal.dot(&diff);
                f.center += diff;
                f.normal += normal;
                f.q += c.min(d);
                f.n += 1;
                j
            });
            if a >= 0. {
                face.reverse();
            }
            quads.push((lo, axis, face));
        }
    }
    let mut vertices = vec![V::zeros(); fits.len()];
    let mut confidence = vec![0.; fits.len()];
    for (k, &j) in &cells {
        let f = &fits[j];
        let center = f.center / f.n as f32;
        let x = (f.a + Matrix3::identity() * 0.12)
            .lu()
            .solve(&(f.b + center * 0.12))
            .unwrap_or(center);
        vertices[j] = (V::from(k.map(|v| v as f32)) + x.map(|t| t.clamp(0.02, 0.98))) * field.pitch;
        confidence[j] = f.q / f.n as f32;
    }
    let mut remap: Vec<_> = (0..vertices.len()).collect();
    let mut coarsened = 0;
    if adaptive {
        // Collapse full 2x2 patches only on flat confident interior regions.
        for &(lo, axis, ids) in &quads {
            if lo[(axis + 1) % 3] % 2 != 0 || lo[(axis + 2) % 3] % 2 != 0 {
                continue;
            }
            let n = fits[ids[0]].normal.normalize();
            if n[axis].abs() < 0.95
                || ids.iter().any(|&i| {
                    fits[i].n != 4
                        || confidence[i] < 0.45
                        || remap[i] != i
                        || fits[i].normal.normalize().dot(&n) < 0.975
                        || (vertices[i] - vertices[ids[0]]).dot(&n).abs() > 0.15 * field.pitch
                })
            {
                continue;
            }
            let dst = ids[0];
            vertices[dst] = ids.iter().map(|&i| vertices[i]).sum::<V>() * 0.25;
            confidence[dst] = ids.iter().map(|&i| confidence[i]).fold(1., f32::min);
            for i in ids {
                remap[i] = dst;
            }
            coarsened += 1;
        }
    }
    let mut faces = vec![];
    for (_, _, ids) in quads {
        if ids.iter().any(|&i| fits[i].n < 2) {
            continue;
        }
        let [a, b, c, d] = ids.map(|i| remap[i]);
        for tri in [[a, b, c], [a, c, d]] {
            let [i, j, k] = tri;
            let cross = (vertices[j] - vertices[i]).cross(&(vertices[k] - vertices[i]));
            if cross.norm_squared() > 1e-16 {
                faces.push(tri);
            }
        }
    }
    super::topology::filter(
        &mut faces,
        &confidence,
        &vertices,
        &fits.iter().map(|f| f.normal).collect::<Vec<_>>(),
    );
    if faces.is_empty() {
        return Err("no connected dual surface");
    }
    let mut map = vec![usize::MAX; vertices.len()];
    let mut out = Output {
        vertices: vec![],
        faces,
        confidence: vec![],
        nodes: field.nodes.len(),
        competing,
        coarsened,
    };
    for i in out.faces.iter_mut().flatten() {
        if map[*i] == usize::MAX {
            map[*i] = out.vertices.len();
            out.vertices.push(vertices[*i]);
            out.confidence.push(confidence[*i]);
        }
        *i = map[*i];
    }
    Ok(out)
}
