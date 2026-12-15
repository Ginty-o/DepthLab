//! E49 184-byte camera record. No implicit mode or distance-unit conversion.
use crate::Result;

#[derive(Debug)]
pub struct Camera {
    pub focal: [f64; 2],
    pub principal: [f64; 2],
    pub skew: f64,
    pub distortion: [f64; 5],
    pub translation: [f64; 3],
    pub rotation: [[f64; 3]; 3],
    pub error: f64,
}
impl Camera {
    pub fn parse(bytes: &[u8]) -> Result<Self> {
        if bytes.len() != 184 {
            return Err("Expected one 184-byte CCF record".into());
        }
        let mut a = [0.; 23];
        for (x, c) in a.iter_mut().zip(bytes.chunks_exact(8)) {
            *x = f64::from_le_bytes(c.try_into()?);
        }
        if !a.iter().all(|x| x.is_finite()) || a[0] <= 0. || a[1] <= 0. || a[22] < 0. {
            return Err("Invalid camera values".into());
        }
        let r: [[f64; 3]; 3] = [
            a[13..16].try_into()?,
            a[16..19].try_into()?,
            a[19..22].try_into()?,
        ];
        for i in 0..3 {
            for j in 0..3 {
                let dot = (0..3).map(|k| r[i][k] * r[j][k]).sum::<f64>();
                if !dot.is_finite() || (dot - f64::from(i == j)).abs() > 1e-6 {
                    return Err("Nonorthogonal rotation".into());
                }
            }
        }
        let det = (0..3)
            .map(|i| {
                r[0][i]
                    * (r[1][(i + 1) % 3] * r[2][(i + 2) % 3]
                        - r[1][(i + 2) % 3] * r[2][(i + 1) % 3])
            })
            .sum::<f64>();
        if (det - 1.).abs() > 1e-6 {
            return Err("Improper rotation".into());
        }
        Ok(Self {
            focal: a[..2].try_into()?,
            principal: a[2..4].try_into()?,
            skew: a[4],
            distortion: a[5..10].try_into()?,
            translation: a[10..13].try_into()?,
            rotation: r,
            error: a[22],
        })
    }
    pub fn center(&self) -> [f64; 3] {
        std::array::from_fn(|i| {
            -(0..3)
                .map(|j| self.rotation[j][i] * self.translation[j])
                .sum::<f64>()
        })
    }
}
#[test]
fn camera_validation() {
    let mut b = [0; 184];
    for i in [0, 1, 13, 17, 21] {
        b[i * 8..i * 8 + 8].copy_from_slice(&1f64.to_le_bytes());
    }
    b[80..88].copy_from_slice(&3f64.to_le_bytes());
    assert_eq!(Camera::parse(&b).unwrap().center(), [-3., 0., 0.]);
    for n in 0..184 {
        assert!(Camera::parse(&b[..n]).is_err())
    }
    for (i, v) in [(0, 0.), (13, -1.), (14, 0.1), (4, f64::NAN), (22, -1.)] {
        let mut bad = b;
        bad[i * 8..i * 8 + 8].copy_from_slice(&v.to_le_bytes());
        assert!(Camera::parse(&bad).is_err())
    }
}
