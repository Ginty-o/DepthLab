//! Native stereo observations in the original left camera's axes, millimetres.
//! A missing normal is explicit. No position, color or confidence is synthesized.
use crate::{Model, Point, tracking::Pose};
use nalgebra::Vector3 as V;
const WIDTH: usize = 1536;
const N: usize = WIDTH * 1264;

#[derive(Clone, Copy, Debug)]
pub struct Observation {
    pub xyz: [f32; 3],
    pub normal: Option<[f32; 3]>,
    pub confidence: f32,
    pub ray: u32,
}

#[derive(Default)]
pub struct Grid {
    cells: Vec<u32>,
}

fn normal(center: V<f32>, neighbors: [V<f32>; 4]) -> Option<V<f32>> {
    // Reject discontinuities, nearly parallel tangents and grazing fits.
    let limit = 3. * center.norm() / 1320.;
    if neighbors.iter().any(|v| (*v - center).norm() > limit) {
        return None;
    }
    let [l, r, t, b] = neighbors;
    let u = (r - l).try_normalize(1e-6)?;
    let v = (b - t).try_normalize(1e-6)?;
    let mut n = u.cross(&v).try_normalize(0.25)?;
    if n.dot(&center) > 0. {
        n = -n;
    }
    (n.dot(&center) < -0.15 * center.norm()).then_some(n)
}

impl Grid {
    pub fn observations(
        &mut self,
        m: &Model,
        pose: Pose,
        cloud: &[Point],
        min: [f32; 3],
        max: [f32; 3],
    ) -> Vec<Observation> {
        let axes = m.axes.cast::<f32>();
        let inv = axes.transpose();
        let rot = axes * pose.rotation.to_rotation_matrix().into_inner() * inv;
        let offset = axes * pose.translation.vector;
        self.cells.resize(N, 0);
        self.cells.fill(0);
        let mut selected = Vec::new();
        for (j, p) in cloud.iter().enumerate() {
            let v = V::from(p.xyz);
            let q = inv * v;
            if q.z <= 0. || !q.iter().all(|x| x.is_finite()) || !p.confidence.is_finite() {
                continue;
            }
            let x = (1320. * q.x / q.z + 768.).round() as isize;
            let y = (1320. * q.y / q.z + 632.).round() as isize;
            if !(0..1536).contains(&x) || !(0..1264).contains(&y) {
                continue;
            }
            let i = y as usize * WIDTH + x as usize;
            self.cells[i] = j as u32 + 1;
            let w = rot * v + offset;
            if (0..3).all(|k| w[k] >= min[k] && w[k] < max[k]) {
                selected.push((i, j, w));
            }
        }
        selected
            .into_iter()
            .map(|(i, j, w)| {
                let p = cloud[j];
                let estimate = || {
                    if !(WIDTH..N - WIDTH).contains(&i)
                        || i.is_multiple_of(WIDTH)
                        || (i + 1).is_multiple_of(WIDTH)
                    {
                        return None;
                    }
                    let ray = |k: usize| {
                        self.cells[k]
                            .checked_sub(1)
                            .map(|index| V::from(cloud[index as usize].xyz))
                    };
                    let n = normal(
                        V::from(p.xyz),
                        [ray(i - 1)?, ray(i + 1)?, ray(i - WIDTH)?, ray(i + WIDTH)?],
                    )?;
                    Some((rot * n).into())
                };
                Observation {
                    xyz: w.into(),
                    normal: estimate(),
                    confidence: p.confidence,
                    ray: i as u32,
                }
            })
            .collect()
    }
}
#[test]
fn plane_edge_and_missing() {
    let m = Model::new(&depthlab_calibration::synthetic::reference()).unwrap();
    let mut grid = Grid::default();
    let mut cloud: Vec<_> = [(0., 0.), (-1., 0.), (1., 0.), (0., -1.), (0., 1.)]
        .into_iter()
        .map(|(x, y)| Point {
            xyz: m
                .xyz(384. + x / 2., 316. + y / 2., m.baseline * 660. / 300.)
                .cast::<f32>()
                .into(),
            confidence: 0.72,
            intensity: 0,
        })
        .collect();
    let mut sample =
        |cloud: &[Point]| grid.observations(&m, Pose::identity(), cloud, [-500.; 3], [500.; 3]);
    let a = sample(&cloud);
    let n = V::from(a[0].normal.unwrap());
    assert!(n.dot(&V::from(a[0].xyz)) < -299.9);
    assert!(a[1].normal.is_none());
    assert_eq!(a[0].confidence, 0.72);
    assert_eq!(a[0].ray, 632 * 1536 + 768);
    cloud[1].xyz = cloud[1].xyz.map(|x| x * 1.1);
    let a = sample(&cloud);
    assert_eq!(a.len(), 5);
    assert!(a[0].normal.is_none());
}
