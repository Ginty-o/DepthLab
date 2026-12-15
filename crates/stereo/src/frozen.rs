//! Immutable, mixed-resolution distance field for mesh extraction only.
//! Each 4^3 tile keeps its exact support mask and either one affine model
//! or all supported samples. Never change signs or extrapolate into holes.
use nalgebra::{Matrix4, Vector4};
#[derive(Clone)]
enum Tile {
    Empty,
    Plane(u64, Vector4<f32>),
    Full(u64, Box<[f32]>),
}
fn coord(i: usize) -> Vector4<f32> {
    Vector4::new((i & 3) as f32, ((i >> 2) & 3) as f32, (i >> 4) as f32, 1.)
}
impl Tile {
    fn fit(a: [Option<f32>; 64]) -> Self {
        let mut mask = 0u64;
        let mut lhs = Matrix4::zeros();
        let mut rhs = Vector4::zeros();
        for (i, v) in a.iter().enumerate() {
            if let Some(d) = v {
                let x = coord(i);
                mask |= 1 << i;
                lhs += x * x.transpose();
                rhs += x * *d;
            }
        }
        if mask == 0 {
            return Self::Empty;
        }
        if mask.count_ones() >= 12
            && let Some(p) = lhs.lu().solve(&rhs)
            && a.iter().enumerate().all(|(i, d)| {
                d.is_none_or(|v| {
                    let q = p.dot(&coord(i));
                    (v - q).abs() <= 0.04
                        && (v < 0.) == (q < 0.)
                        && (v.abs() < 0.1) == (q.abs() < 0.1)
                })
            })
        {
            return Self::Plane(mask, p);
        }
        Self::Full(mask, a.into_iter().flatten().collect())
    }
    fn get(&self, i: usize) -> Option<f32> {
        let bit = 1u64 << i;
        match self {
            Self::Plane(mask, p) if mask & bit != 0 => Some(p.dot(&coord(i))),
            Self::Full(mask, v) if mask & bit != 0 => {
                Some(v[(mask & (bit - 1)).count_ones() as usize])
            }
            _ => None,
        }
    }
}
pub(crate) struct Frozen([Tile; 8]);
fn split(i: usize) -> (usize, usize) {
    (
        ((i >> 2) & 1) | ((i >> 4) & 2) | ((i >> 6) & 4),
        (i & 3) | ((i >> 1) & 12) | ((i >> 2) & 48),
    )
}
impl Frozen {
    pub fn pack(sample: impl Fn(usize) -> Option<f32>, stats: &mut [usize; 3]) -> Self {
        let mut data = [[None; 64]; 8];
        for i in 0..512 {
            let (t, j) = split(i);
            data[t][j] = sample(i)
        }
        Self(data.map(|v| {
            let t = Tile::fit(v);
            stats[match t {
                Tile::Empty => 0,
                Tile::Plane(..) => 1,
                Tile::Full(..) => 2,
            }] += 1;
            t
        }))
    }
    pub fn get(&self, i: usize) -> Option<f32> {
        let (t, j) = split(i);
        self.0[t].get(j)
    }
}
#[test]
fn preserve_sign_holes_and_nonplanar_detail() {
    let sample = |i: usize| {
        (!i.is_multiple_of(13)).then_some(if i == 1 { 6. } else { (i & 7) as f32 - 2.75 })
    };
    let mut stats = [0; 3];
    let b = Frozen::pack(sample, &mut stats);
    assert_eq!(stats, [0, 7, 1]);
    for i in 0..512 {
        let p = b.get(i);
        assert_eq!(p.is_some(), sample(i).is_some());
        if let Some(x) = p {
            assert!((x - sample(i).unwrap()).abs() < 0.0001)
        }
    }
}
