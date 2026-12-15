//! Rectified depth support. Sigma is a disparity sensitivity proxy, not measured accuracy.
use crate::{F, H, Model, Point, W, tracking::rectified};
use nalgebra::Vector3 as V;
fn sigma(z: f32, baseline: f32, confidence: f32) -> f32 {
    z * z / (F as f32 * baseline) * (0.12 + 0.9 * (1. - confidence.clamp(0., 1.)))
}
fn pixel(p: V<f32>) -> Option<usize> {
    let x = (p.x * F as f32 / p.z).round() as i32 + (W / 2) as i32;
    let y = (p.y * F as f32 / p.z).round() as i32 + (H / 2) as i32;
    (x >= 1 && x < W as i32 - 1 && y >= 1 && y < H as i32 - 1).then(|| y as usize * W + x as usize)
}
pub(crate) fn filter(m: &Model, points: &[Point], far: f32) -> (Vec<V<f32>>, Vec<f32>) {
    let cloud = rectified(m, points);
    support(&cloud, points, far, m.baseline as f32)
}
fn support(cloud: &[V<f32>], points: &[Point], far: f32, b: f32) -> (Vec<V<f32>>, Vec<f32>) {
    let mut grid = vec![f32::INFINITY; W * H];
    for &p in cloud {
        if p.z > 0.
            && p.z <= far
            && p.iter().all(|x| x.is_finite())
            && let Some(i) = pixel(p)
        {
            grid[i] = grid[i].min(p.z);
        }
    }
    let mut out = Vec::with_capacity(cloud.len());
    let mut weights = Vec::with_capacity(cloud.len());
    for (&p, q) in cloud.iter().zip(points) {
        if !(p.z > 0. && p.z <= far && q.confidence.is_finite() && p.iter().all(|x| x.is_finite()))
        {
            continue;
        }
        let Some(i) = pixel(p) else { continue };
        if grid[i] != p.z {
            continue;
        }
        let s = sigma(p.z, b, q.confidence);
        let scale = (2.5 * s).clamp(1.25, 3.);
        let mut w = 0.;
        let mut dz = 0.;
        let mut count = 0;
        for j in [
            i - W - 1,
            i - W,
            i - W + 1,
            i - 1,
            i + 1,
            i + W - 1,
            i + W,
            i + W + 1,
        ] {
            let d = grid[j] - p.z;
            if d.abs() < scale {
                let a = (1. - (d / scale).powi(2)).powi(2);
                w += a;
                dz += a * d;
                count += 1;
            }
        }
        if count < 1 {
            continue;
        }
        out.push(p * (1. + dz / ((4. + w) * p.z)));
        weights.push(((0.25 + 0.75 * w / 8.) / (1. + (s / 0.45).powi(2))).max(0.04));
    }
    (out, weights)
}
#[test]
fn step_and_isolated_ray() {
    let mut p = vec![];
    for y in -5..=5 {
        for x in -6..=6 {
            let z = if x < 0 { 300. } else { 305. };
            p.push(V::new(x as f32, y as f32, 660.) * (z / 660.));
        }
    }
    p.push(V::new(30., 0., 320.));
    let q = vec![
        Point {
            xyz: [0.; 3],
            confidence: 0.94,
            intensity: 0
        };
        p.len()
    ];
    let (v, w) = support(&p, &q, 400., 80.);
    assert_eq!(v.len(), p.len() - 1);
    assert!(v.iter().zip(p).all(|(a, b)| (a.z - b.z).abs() < 0.001));
    assert!(w[0] < w[30]);
    assert!(sigma(400., 80., 0.8) > sigma(300., 80., 0.95));
}
