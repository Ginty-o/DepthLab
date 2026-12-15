//! Native USB stereo. The rectified camera sits at the left optical center.
mod matching;
use depthlab_calibration::{Result, Rig, rotation, translation};
use nalgebra::{Matrix3, Vector3};
use std::{io::Write, path::Path};
pub const W: usize = 768;
pub const H: usize = 632;
const F: f64 = 660.;
type V = Vector3<f64>;
pub struct Model {
    axes: Matrix3<f64>,
    right: Matrix3<f64>,
    lens: [[f64; 9]; 2],
    pub baseline: f64,
}
#[derive(Clone, Copy, Debug)]
pub struct Point {
    pub xyz: [f32; 3],
    pub confidence: f32,
    pub intensity: u8,
}
fn distort(l: [f64; 9], x: f64, y: f64) -> [f64; 2] {
    let [fx, fy, cx, cy, k1, k2, p1, p2, k3] = l;
    let r = x * x + y * y;
    let s = 1. + r * (k1 + r * (k2 + r * k3));
    [
        cx + fx * (s * x + 2. * p1 * x * y + p2 * (r + 2. * x * x)),
        cy + fy * (s * y + p1 * (r + 2. * y * y) + 2. * p2 * x * y),
    ]
}
impl Model {
    pub fn new(r: &Rig) -> Result<Self> {
        r.validate()?;
        let p = r.extrinsics[0];
        let right = rotation(p).into_inner();
        let b = -(right.transpose() * translation(p));
        let x = b.normalize();
        let y = (V::z() + right.transpose() * V::z())
            .cross(&x)
            .try_normalize(1e-6)
            .ok_or("invalid stereo axes")?;
        let axes = Matrix3::from_columns(&[x, y, x.cross(&y)]);
        Ok(Self {
            axes,
            right,
            baseline: b.norm(),
            lens: [r.lenses[0], r.lenses[1]],
        })
    }
    fn basis(&self, k: usize) -> Matrix3<f64> {
        if k == 0 {
            self.axes
        } else {
            self.right * self.axes
        }
    }
    fn rectify(&self, k: usize, [u, v]: [f64; 2]) -> [f64; 2] {
        let l = self.lens[k];
        let (mut x, mut y) = (0., 0.);
        for _ in 0..16 {
            let [a, b] = distort(l, x, y);
            x += (u - a) / l[0];
            y += (v - b) / l[1];
        }
        let p = self.basis(k).transpose() * V::new(x, y, 1.);
        [F * p.x / p.z + 384., F * p.y / p.z + 316.]
    }
    pub fn board(&self, path: &Path) -> Result<(f64, f64, f64)> {
        let v = depthlab_calibration::load(path)?;
        let mut sum = 0.;
        let mut peak = 0.0f64;
        let mut points = vec![];
        for (&a, &b) in v[0].iter().zip(&v[1]) {
            let [x, y] = self.rectify(0, a);
            let [u, w] = self.rectify(1, b);
            if x <= u {
                return Err("invalid disparity".into());
            }
            sum += (y - w).powi(2);
            peak = peak.max((y - w).abs());
            points.push(self.xyz(x, y, x - u));
        }
        let width = (points[0] - points[6]).norm();
        Ok(((sum / 40.).sqrt(), peak, width))
    }
    fn xyz(&self, x: f64, y: f64, d: f64) -> V {
        self.axes * V::new(x - 384., y - 316., F) * (self.baseline / d)
    }
    fn warp(&self, k: usize, img: &[u8]) -> Vec<f32> {
        // Suppress aliasing before the 2:1 reduction, especially at half-pixel disparities.
        let mut blurred = vec![0f32; img.len()];
        let mut tmp = vec![0f32; img.len()];
        for (row, dest) in img.chunks_exact(1536).zip(tmp.chunks_exact_mut(1536)) {
            for (i, a) in row.windows(5).enumerate() {
                dest[i + 2] = (a[0] as f32
                    + 4. * a[1] as f32
                    + 6. * a[2] as f32
                    + 4. * a[3] as f32
                    + a[4] as f32)
                    / 16.;
            }
        }
        for i in 3072..img.len() - 3072 {
            blurred[i] = (tmp[i - 3072]
                + 4. * tmp[i - 1536]
                + 6. * tmp[i]
                + 4. * tmp[i + 1536]
                + tmp[i + 3072])
                / 16.;
        }
        let m = self.basis(k);
        (0..W * H)
            .map(|i| {
                let p = m * V::new((i % W) as f64 - 384., (i / W) as f64 - 316., F);
                let [u, v] = distort(self.lens[k], p.x / p.z, p.y / p.z);
                if !(2.0..1533.).contains(&u) || !(3.0..1261.).contains(&v) {
                    return -1.;
                }
                let j = (v as usize - 1) * 1536 + u as usize;
                let (a, b) = (u.fract() as f32, v.fract() as f32);
                let row = |i: usize| blurred[i] * (1. - a) + blurred[i + 1] * a;
                row(j) * (1. - b) + row(j + 1536) * b
            })
            .collect()
    }
    pub fn reconstruct(&self, left: &[u8], right: &[u8]) -> Result<Vec<Point>> {
        if left.len() != 1536 * 1263 || right.len() != left.len() {
            return Err("expected two native mono planes".into());
        }
        let l = self.warp(0, left);
        let r = self.warp(1, right);
        let matches = matching::estimate(&l, &r, 65, 396);
        let mut out = vec![];
        for (i, &(d, c)) in matches.iter().enumerate() {
            if d <= 0. {
                continue;
            }
            let p = self.xyz((i % W) as f64, (i / W) as f64, d as f64);
            out.push(Point {
                xyz: p.cast::<f32>().into(),
                confidence: c,
                intensity: l[i].round() as u8,
            })
        }
        if out.len() < 200 {
            return Err(
                "Too few reliable matches. Try a closer textured surface or a different frame."
                    .into(),
            );
        }
        Ok(out)
    }
}
pub fn export(path: &Path, points: &[Point]) -> Result<()> {
    let mut file = std::io::BufWriter::new(std::fs::File::create_new(path)?);
    writeln!(
        file,
        "ply\nformat ascii 1.0\ncomment DepthLab left camera native units\nelement vertex {}\nproperty float x\nproperty float y\nproperty float z\nproperty float confidence\nproperty uchar intensity\nend_header",
        points.len()
    )?;
    for p in points {
        let [x, y, z] = p.xyz;
        writeln!(
            file,
            "{x:.4} {y:.4} {z:.4} {:.4} {}",
            p.confidence, p.intensity
        )?;
    }
    file.flush()?;
    Ok(())
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn geometry_round_trip() {
        let rig = depthlab_calibration::synthetic::reference();
        let m = Model::new(&rig).unwrap();
        for pose in depthlab_calibration::synthetic::poses() {
            let views = rig.predict(pose);
            for (i, p) in depthlab_calibration::sites().into_iter().enumerate() {
                let [x, y] = m.rectify(0, views[0][i]);
                let [u, v] = m.rectify(1, views[1][i]);
                assert!((y - v).abs() < 1e-4);
                assert!(
                    (m.xyz(x, y, x - u) - (rotation(pose) * p + translation(pose))).norm() < 0.001
                );
            }
        }
        assert!(m.reconstruct(&[], &[]).is_err());
    }
}
