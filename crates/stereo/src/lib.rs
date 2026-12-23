//! Native USB stereo. The rectified camera sits at the left optical center.
pub mod crop;
pub mod dense;
pub mod detail_bench;
mod ellipse;
pub mod evidence;
mod fine_volume;
mod frozen;
pub mod gpu;
pub mod hybrid;
pub mod laser;
mod marker_windows;
pub mod markers;
mod matching;
pub mod metrology;
pub mod native;
pub mod oriented;
pub mod pairs;
pub mod patch;
#[cfg(test)]
mod phase_test;
mod quality;
pub mod refinement;
mod relief;
pub mod stripe;
mod surface;
mod tabletop;
pub mod tracking;
pub mod trajectory;
mod visibility;
pub mod volume;
use depthlab_calibration::{Result, Rig, rotation, translation};
use nalgebra::{Matrix3, Vector3};
use std::{io::Write, path::Path};
pub const W: usize = 768;
pub const H: usize = 632;
const F: f64 = 660.;
type V = Vector3<f64>;
type WarpMap = std::sync::OnceLock<Vec<(u32, f32, f32)>>;
#[derive(Clone, Copy, PartialEq)]
pub struct View {
    axes: Matrix3<f32>,
    offset: Vector3<f32>,
}
impl View {
    /// Roll around the current optical axis, preserving the eye center and depth.
    pub fn leveled(mut self, up: [f32; 3]) -> Self {
        let u = self.axes * Vector3::from(up);
        // When looking straight up/down the visible horizon is undefined.
        if u.x.hypot(u.y) > 0.10 {
            let r = nalgebra::Rotation3::from_axis_angle(&Vector3::z_axis(), u.x.atan2(u.y));
            self.axes = r.into_inner() * self.axes;
            self.offset = r * self.offset;
        }
        self
    }
    /// Transform native coordinates into the rectified left camera.
    pub fn camera_matrix(&self) -> nalgebra::Matrix4<f32> {
        let mut m = self.axes.to_homogeneous();
        m.fixed_view_mut::<3, 1>(0, 3).copy_from(&self.offset);
        m
    }
    pub fn direction(&self, normal: [f32; 3]) -> [f32; 3] {
        (self.axes * Vector3::from(normal)).into()
    }
    /// Upright rectified pixels. Sensors are physically installed upside down.
    pub fn project(&self, xyz: [f32; 3]) -> Option<[f32; 3]> {
        let v = self.axes * Vector3::from(xyz) + self.offset;
        (v.z > 1.).then(|| {
            [
                383. - F as f32 * v.x / v.z,
                315. - F as f32 * v.y / v.z,
                v.z,
            ]
        })
    }
}
#[test]
fn leveling_preserves_camera_center_and_screen_depth() {
    let v = View {
        axes: Matrix3::identity(),
        offset: Vector3::new(40., 20., 10.),
    };
    let u = v.leveled([1., 0., 0.]);
    assert!((u.direction([1., 0., 0.])[1] - 1.).abs() < 0.00001);
    let p = u.project([-40., -20., 200.]).unwrap();
    assert!((p[0] - 383.).abs() < 0.001 && (p[1] - 315.).abs() < 0.001 && p[2] == 210.);
    assert!(u.project([-30., -20., 200.]).unwrap()[1] < p[1]);
    assert!(v.leveled([0., 0., 1.]) == v);
}
pub struct Model {
    maps: [WarpMap; 2],
    axes: Matrix3<f64>,
    right: Matrix3<f64>,
    lens: [[f64; 9]; 2],
    texture: ([f64; 9], Matrix3<f64>, V),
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
            maps: Default::default(),
            axes,
            right,
            baseline: b.norm(),
            lens: [r.lenses[0], r.lenses[1]],
            texture: (
                r.lenses[2],
                rotation(r.extrinsics[1]).into_inner(),
                translation(r.extrinsics[1]),
            ),
        })
    }
    /// Color sensor center in the same world coordinates as texture_pixel.
    pub fn texture_eye(&self, view: &View) -> [f32; 3] {
        let (_, r, t) = &self.texture;
        let local = self.axes.transpose() * (-r.transpose() * t);
        (view.axes.transpose() * (local.cast::<f32>() - view.offset)).into()
    }
    /// Native world point to raw color sensor coordinates and optical depth.
    pub fn texture_pixel(&self, view: &View, world: [f32; 3]) -> Option<[f32; 3]> {
        let (lens, r, t) = &self.texture;
        let p =
            r * (self.axes * (view.axes * Vector3::from(world) + view.offset).cast::<f64>()) + t;
        if p.z <= 1. {
            return None;
        }
        let [x, y] = distort(*lens, p.x / p.z, p.y / p.z);
        (x.is_finite() && y.is_finite()).then_some([x as f32, y as f32, p.z as f32])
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
    fn warp_map(&self, k: usize, scale: usize) -> Vec<(u32, f32, f32)> {
        let m = self.basis(k);
        let width = W * scale;
        (0..width * H * scale)
            .map(|i| {
                let p = m * V::new(
                    (i % width) as f64 / scale as f64 - 384.,
                    (i / width) as f64 / scale as f64 - 316.,
                    F,
                );
                let [u, v] = distort(self.lens[k], p.x / p.z, p.y / p.z);
                if !(2.0..1533.).contains(&u) || !(3.0..1261.).contains(&v) {
                    return (0, 0., 0.);
                }
                (
                    (v as u32 - 1) * 1536 + u as u32,
                    u.fract() as f32,
                    v.fract() as f32,
                )
            })
            .collect()
    }
    fn warp(&self, k: usize, img: &[u8], scratch: &mut gpu::Scratch) -> Vec<f32> {
        // Suppress aliasing before the 2:1 reduction, especially at half-pixel disparities.
        let gpu::Scratch(tmp, blurred) = scratch;
        // Every interior element is overwritten. The untouched border stays zero.
        tmp.resize(img.len(), 0.);
        blurred.resize(img.len(), 0.);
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
        self.maps[k]
            .get_or_init(|| self.warp_map(k, 1))
            .iter()
            .map(|&(j, a, b)| {
                if j == 0 {
                    return -1.;
                }
                let j = j as usize;
                let row = |i: usize| blurred[i] * (1. - a) + blurred[i + 1] * a;
                row(j) * (1. - b) + row(j + 1536) * b
            })
            .collect()
    }
    fn rectified(&self, left: &[u8], right: &[u8]) -> Result<(Vec<f32>, Vec<f32>)> {
        self.rectified_reuse(left, right, &mut Default::default())
    }
    fn rectified_reuse(
        &self,
        left: &[u8],
        right: &[u8],
        [l, r]: &mut [gpu::Scratch; 2],
    ) -> Result<(Vec<f32>, Vec<f32>)> {
        if left.len() != 1536 * 1263 || right.len() != left.len() {
            return Err("expected two native mono planes".into());
        }
        std::thread::scope(|s| {
            let left = s.spawn(|| self.warp(0, left, l));
            let r = self.warp(1, right, r);
            Ok((left.join().map_err(|_| "warp failed")?, r))
        })
    }
    /// Native left-camera mesh to the current rectified eye, in native units.
    pub fn view(&self, pose: tracking::Pose) -> View {
        let inv = pose.inverse();
        View {
            axes: inv.rotation.to_rotation_matrix().into_inner()
                * self.axes.transpose().cast::<f32>(),
            offset: inv.translation.vector,
        }
    }
    /// Reproject left-camera coordinates onto the same rays used by the dense solver.
    pub fn ray_index(&self, point: &Point) -> Option<usize> {
        let p = self.axes.transpose() * V::from(point.xyz.map(f64::from));
        if p.z <= 0. {
            return None;
        }
        let x = (F * p.x / p.z + 384.).round();
        let y = (F * p.y / p.z + 316.).round();
        ((0.0..W as f64).contains(&x) && (0.0..H as f64).contains(&y))
            .then(|| y as usize * W + x as usize)
    }
    pub fn grid(&self, left: &[u8], right: &[u8]) -> Result<Vec<Option<Point>>> {
        let (l, r) = self.rectified(left, right)?;
        let matches = matching::estimate(&l, &r, 65, 500);
        Ok(matches
            .iter()
            .enumerate()
            .map(|(i, &(d, c))| (d > 0.).then(|| self.point(i, d, c, l[i])))
            .collect())
    }
    fn point(&self, i: usize, d: f32, c: f32, value: f32) -> Point {
        let p = self.xyz((i % W) as f64, (i / W) as f64, d as f64);
        Point {
            xyz: p.cast::<f32>().into(),
            confidence: c,
            intensity: value.round() as u8,
        }
    }
    pub fn reconstruct(&self, left: &[u8], right: &[u8]) -> Result<Vec<Point>> {
        let out: Vec<_> = self.grid(left, right)?.into_iter().flatten().collect();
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
/// Fixed camera and target only. Keep measured points on their original rays.
pub fn stationary(grids: &[Vec<Option<Point>>]) -> Result<Vec<Point>> {
    if grids.len() != 7 || grids.iter().any(|v| v.len() != W * H) {
        return Err("expected seven aligned grids".into());
    }
    let mut noise = vec![];
    let mut out = vec![];
    for i in 0..W * H {
        let mut samples: Vec<_> = grids.iter().filter_map(|v| v[i]).collect();
        if samples.len() < 5 {
            continue;
        }
        samples.sort_unstable_by(|a, b| a.xyz[2].total_cmp(&b.xyz[2]));
        let p = samples[samples.len() / 2];
        let z = p.xyz[2];
        if samples.len() == 7 {
            let mean = samples.iter().map(|s| s.xyz[2]).sum::<f32>() / 7.;
            noise.push(
                (samples
                    .iter()
                    .map(|s| (s.xyz[2] - mean).powi(2))
                    .sum::<f32>()
                    / 6.)
                    .sqrt(),
            );
        }
        if samples
            .iter()
            .filter(|s| (s.xyz[2] - z).abs() < z * 0.005)
            .count()
            >= 5
        {
            out.push(p)
        }
    }
    if out.len() < 200 {
        return Err("Insufficient stationary agreement".into());
    }
    noise.sort_unstable_by(f32::total_cmp);
    if !noise.is_empty() {
        println!(
            "all-seven rays {} sample Z std dev median {:.5} p90 {:.5}",
            noise.len(),
            noise[noise.len() / 2],
            noise[noise.len() * 9 / 10]
        );
    }
    println!(
        "stationary points {} near {}",
        out.len(),
        out.iter().filter(|p| p.xyz[2] < 220.).count()
    );
    Ok(out)
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn stationary_rejects_sparse_and_inconsistent_rays() {
        let mut grids = vec![vec![None; W * H]; 7];
        let point = |z| {
            Some(Point {
                xyz: [0., 0., z],
                intensity: 40,
                confidence: 0.9,
            })
        };
        for (k, g) in grids.iter_mut().enumerate() {
            g[..200].fill(point(if k < 5 { 300. } else { 500. }));
            g[200] = point(if k < 4 { 300. } else { 500. });
            if k < 4 {
                g[201] = point(300.)
            }
        }
        let points = stationary(&grids).unwrap();
        assert_eq!(points.len(), 200);
        assert!(points.iter().all(|p| p.xyz[2] == 300.));
        assert!(stationary(&grids[..6]).is_err());
    }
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
        for i in [0, 123456, W * H - 1] {
            let point = m.point(i, 200., 1., 20.);
            assert_eq!(m.ray_index(&point), Some(i));
            let pose =
                tracking::Pose::new(Vector3::new(4., -8., 15.), Vector3::new(0.13, 0.04, -0.12));
            let basis = m.axes.cast::<f32>();
            let world = basis
                * (pose * (basis.transpose() * Vector3::from(point.xyz)) + pose.translation.vector);
            let [x, y, _] = m.view(pose).project(world.into()).unwrap();
            assert!((x - (W - 1 - i % W) as f32).abs() < 0.001);
            assert!((y - (H - 1 - i / W) as f32).abs() < 0.001);
        }
    }
}
