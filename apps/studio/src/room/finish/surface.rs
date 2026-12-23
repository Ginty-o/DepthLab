//! Add vertices only at measured bends. One shared split per adjacent
//! triangle pair prevents cracks. Away from bends the TSDF stays intact.
use super::{Finish, V};
use depthlab_stereo::{
    H, Model, W,
    tracking::{Mesh, Pose},
};
use std::collections::HashMap;
struct Split {
    a: usize,
    b: usize,
    faces: [usize; 2],
    p: V,
    n: V,
    offsets: Vec<f32>,
}
fn candidates(m: &Mesh) -> Vec<Split> {
    let mut edges = HashMap::new();
    let mut taken = vec![false; m.faces.len()];
    let mut out = vec![];
    for (j, &face) in m.faces.iter().enumerate() {
        let [x, y, z] = face.map(|i| m.vertices[i]);
        let Some(n) = (y - x).cross(&(z - x)).try_normalize(0.01) else {
            continue;
        };
        for k in 0..3 {
            let a = face[k];
            let b = face[(k + 1) % 3];
            let d = m.vertices[a] - m.vertices[b];
            if !(13.0..=30.).contains(&d.norm()) {
                continue;
            }
            let Some((i, other)) = edges.remove(&(b, a)) else {
                edges.insert((a, b), (j, n));
                continue;
            };
            if taken[i] || taken[j] || !(0.65..0.979).contains(&n.dot(&other)) {
                continue;
            }
            let p = (m.vertices[a] + m.vertices[b]) * 0.5;
            if [i, j].iter().any(|&f| {
                m.faces[f].iter().any(|&k| {
                    k != a && k != b && (m.vertices[k] - p).cross(&d).norm() < 6. * d.norm()
                })
            }) {
                continue;
            }
            taken[i] = true;
            taken[j] = true;
            out.push(Split {
                a,
                b,
                faces: [i, j],
                p,
                n: (n + other).normalize(),
                offsets: Vec::new(),
            });
        }
    }
    out
}
fn project(p: V) -> Option<usize> {
    if p.z <= 0. {
        return None;
    }
    let x = (p.x * 660. / p.z + 384.).round() as isize;
    let y = (p.y * 330. / p.z + 158.).round() as isize;
    ((1..W as isize - 1).contains(&x) && (1..H as isize / 2 - 1).contains(&y))
        .then(|| y as usize * W + x as usize)
}
struct Depth {
    z: Vec<f32>,
    pose: Pose,
}
impl Depth {
    fn residual(&self, v: V) -> Option<(V, f32)> {
        let p = self.pose * v + self.pose.translation.vector;
        let k = project(p)?;
        let mut best = None;
        for b in [k - W, k, k + W] {
            for i in [b, b - 1, b + 1] {
                let z = self.z[i];
                if z > 0. {
                    let r = z - p.z;
                    if best.is_none_or(|x: f32| r.abs() < x.abs()) {
                        best = Some(r);
                    }
                }
            }
            if b == k && best.is_some() {
                break;
            }
        }
        best.map(|d| (p, d))
    }
}
impl Finish {
    pub fn detail(&self, m: &mut Mesh, model: &Model, pitch: f32) -> Vec<u8> {
        if self.frames.is_empty() || m.vertices.len() > 2_000_000 || m.faces.len() > 4_000_000 {
            return vec![];
        }
        super::clean::clean(m, pitch);
        let mut splits = if pitch <= 15. && m.faces.len() <= 1_000_000 {
            candidates(m)
        } else {
            vec![]
        };
        let view = model.view(Pose::identity());
        let rect = |p: V| V::from(view.direction(p.into()));
        let verts: Vec<_> = m.vertices.iter().copied().map(rect).collect();
        let mut support = vec![0u8; verts.len()];
        let mut depth = Depth {
            pose: Pose::identity(),
            z: vec![0.; W * H / 2],
        };
        let every = self
            .frames
            .len()
            .div_ceil((48_000_000 / verts.len().max(1)).clamp(12, 224));
        for f in self.frames.iter().step_by(every.max(1)) {
            depth.pose = f.fix.pose.inverse();
            depth.z.fill(0.);
            for &p in &f.cloud {
                if let Some(i) = project(p) {
                    depth.z[i] = p.z;
                }
            }
            for (&p, count) in verts.iter().zip(support.iter_mut()) {
                if let Some((q, r)) = depth.residual(p)
                    && r.abs() < pitch.max(q.z * 0.008)
                {
                    *count += 1;
                }
            }
            for s in &mut splits {
                if let Some((p, r)) = depth.residual(rect(s.p))
                    && p.z < 1550.
                    && r.abs() < pitch
                {
                    let factor = (depth.pose * rect(s.n)).dot(&p) / p.z;
                    if factor.abs() > 0.55 {
                        s.offsets.push(r * factor);
                    }
                }
            }
        }
        let initial = m.vertices.len();
        for mut s in splits {
            let votes = s.offsets.len();
            if votes < 5 {
                continue;
            }
            s.offsets.sort_by(f32::total_cmp);
            let d = s.offsets[votes / 2];
            if s.offsets[votes * 3 / 4] - s.offsets[votes / 4] > 2.5
                || !(0.35..=2.5).contains(&d.abs())
            {
                continue;
            }
            let mid = m.vertices.len();
            m.vertices.push(s.p + s.n * d);
            support.push(votes as u8);
            for idx in s.faces {
                let tri = m.faces[idx];
                let k = (0..3).find(|&k| tri[k] != s.a && tri[k] != s.b).unwrap();
                m.faces[idx] = [tri[k], tri[(k + 1) % 3], mid];
                m.faces.push([tri[k], mid, tri[(k + 2) % 3]]);
            }
        }
        crate::console::report!(
            "Room detail {} measured splits, {} / {} vertices supported in at least 5 sampled frames",
            m.vertices.len() - initial,
            support.iter().filter(|&&v| v >= 5).count(),
            support.len()
        );
        support
    }
}
#[test]
fn split_only_at_a_bend_with_shared_edge() {
    let mut mesh = Mesh {
        vertices: vec![
            V::new(-10., 0., 0.),
            V::new(10., 0., 0.),
            V::new(0., 12., 0.),
            V::new(0., -12., 0.),
        ],
        faces: vec![[0, 1, 2], [1, 0, 3]],
    };
    assert!(candidates(&mesh).is_empty());
    mesh.vertices[3].z = 6.;
    assert_eq!(candidates(&mesh).len(), 1);
}
