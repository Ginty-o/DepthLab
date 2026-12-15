//! One supported surface per oriented XY column. For shallow parts only.
//! Keep the most reliable signed crossing, never connect across a missing layer.
use crate::{fine_volume::Region, tracking::Mesh};
use nalgebra::Vector3;
#[derive(Clone, Copy, Default)]
struct Hit {
    z: f32,
    score: f32,
}
#[derive(Clone, Copy, Default)]
struct Column {
    previous: Hit,
    best: Hit,
}
impl Column {
    fn add(&mut self, z: f32, d: f32, score: f32) {
        let a = self.previous;
        if a.score > 0. && score > 0. && a.z >= 0. && d < 0. && a.z - d > 0.08 {
            let quality = a.score.min(score);
            if quality > self.best.score {
                self.best = Hit {
                    z: z - 1. + a.z / (a.z - d),
                    score: quality,
                };
            }
        }
        self.previous = Hit { z: d, score };
    }
}
pub(crate) struct Relief {
    columns: Vec<Column>,
    w: usize,
    h: usize,
}
impl Relief {
    pub fn new(w: usize, h: usize) -> Self {
        Self {
            columns: vec![Column::default(); w * h],
            w,
            h,
        }
    }
    pub fn push(&mut self, i: usize, z: u32, cell: &[[f32; 2]]) {
        let [sum, w] = cell[0];
        let [sq, mask] = cell[1];
        let d = sum / w.max(0.001);
        let var = (sq / w.max(0.001) - d * d).max(0.);
        let phases = (mask as u32).count_ones();
        let score = if w >= 1.5 && phases >= 2 {
            w / (1. + 0.35 * var)
        } else {
            0.
        };
        self.columns[i].add(z as f32, d, score);
    }
    pub fn mesh(self, r: Region) -> Mesh {
        let Self { w, h, columns } = self;
        let mut vertices = vec![];
        let mut faces = vec![];
        let mut index = vec![usize::MAX; w * h];
        let limit = (r.pitch * 2.5).max(0.18);
        for (i, col) in columns.iter().enumerate() {
            let p = col.best;
            if p.score < 0.8 {
                continue;
            }
            let (x, y) = (i % w, i / w);
            // Local weighted fit suppresses speckle without filling unknown cells.
            let mut sum = 0.;
            let mut weight = 0.;
            let mut count = 0;
            for j in y.saturating_sub(1)..=(y + 1).min(h - 1) {
                for k in x.saturating_sub(1)..=(x + 1).min(w - 1) {
                    let a = columns[k + j * w].best;
                    let diff = (a.z - p.z).abs() * r.pitch;
                    if a.score < 0.8 || diff > limit {
                        continue;
                    }
                    let factor = if k == x && j == y { 4. } else { 1. };
                    let v = factor * a.score.sqrt() / (1. + (diff / (0.5 * limit)).powi(2));
                    weight += v;
                    sum += v * a.z;
                    count += 1;
                }
            }
            if count >= 4 {
                index[i] = vertices.len();
                vertices.push(Vector3::new(x as f32, y as f32, sum / weight) * r.pitch);
            }
        }
        for j in 1..h {
            for i in j * w + 1..(j + 1) * w {
                let [a, b, c, d] = [i - w - 1, i - w, i, i - 1].map(|k| index[k]);
                let gap = |u: usize, v: usize| {
                    if u == usize::MAX || v == usize::MAX {
                        f32::INFINITY
                    } else {
                        (vertices[u].z - vertices[v].z).abs()
                    }
                };
                let tris = if gap(a, c) <= gap(b, d) {
                    [[a, c, b], [a, d, c]]
                } else {
                    [[a, d, b], [b, d, c]]
                };
                for [u, v, k] in tris {
                    if gap(u, v).max(gap(v, k)).max(gap(k, u)) <= limit {
                        faces.push([u, v, k])
                    }
                }
            }
        }
        Mesh { vertices, faces }.compact()
    }
}
#[test]
fn missing_layers_and_sheets() {
    let mut c = Column::default();
    c.add(1., 0.6, 3.);
    c.add(2., 0., 0.);
    c.add(3., -0.4, 3.);
    assert_eq!(c.best.score, 0.);
    for (z, d, w) in [(4., 0.2, 2.), (5., -0.8, 2.), (8., 0.3, 4.), (9., -0.7, 4.)] {
        c.add(z, d, w)
    }
    assert!((c.best.z - 8.3).abs() < 0.001);
}
#[test]
fn relief_rejects_cliffs_and_holes() {
    let mut a = Relief::new(16, 12);
    for (i, c) in a.columns.iter_mut().enumerate() {
        if i % 16 != 10 {
            c.best = Hit {
                z: if i % 16 < 6 { 1. } else { 11. },
                score: 4.,
            };
        }
    }
    let m = a.mesh(Region {
        min: [0.; 3],
        max: [2.; 3],
        pitch: 0.1,
        adaptive: true,
        budget_mib: 4,
    });
    assert!(!m.faces.is_empty());
    for f in &m.faces {
        let [a, b, c] = f.map(|i| m.vertices[i]);
        assert_eq!(a.z, b.z);
        assert_eq!(a.z, c.z);
        assert!((a - b).norm().max((b - c).norm()).max((c - a).norm()) < 0.15)
    }
}
