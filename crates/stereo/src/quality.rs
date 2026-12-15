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
    support(&cloud, points, far, m.baseline as f32, None)
}
pub(crate) fn adaptive(
    m: &Model,
    points: &[Point],
    far: f32,
    left: &[u8],
    motion: f32,
) -> (Vec<V<f32>>, Vec<f32>) {
    let lookup = m.maps[0].get_or_init(|| m.warp_map(0, 1));
    let exposure = |i: usize| {
        let (j, a, b) = lookup[i];
        let k = j as usize + usize::from(a >= 0.5) + 1536 * usize::from(b >= 0.5);
        if j == 0 { 0 } else { left[k] }
    };
    support(
        &rectified(m, points),
        points,
        far,
        m.baseline as f32,
        Some((&exposure, motion)),
    )
}
type Context<'a> = Option<(&'a dyn Fn(usize) -> u8, f32)>;
fn reliability(intensity: u8, motion: f32) -> f32 {
    let light = match intensity {
        0..=4 | 251..=255 => 0.25,
        5..=14 | 240..=250 => 0.65,
        _ => 1.,
    };
    0.80 + 0.20 * light / (1. + (motion / 6.).powi(2)).min(4.)
}
fn support(
    cloud: &[V<f32>],
    points: &[Point],
    far: f32,
    b: f32,
    context: Context<'_>,
) -> (Vec<V<f32>>, Vec<f32>) {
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
        let mut scale = (2.5 * s).clamp(1.25, 3.);
        if context.is_some() {
            // Protect narrow, connected ridges. An isolated spike is not an edge.
            for d in [1, W] {
                let a = grid[i - d] - p.z;
                let b = grid[i + d] - p.z;
                let along = if d == 1 { W } else { 1 };
                if a.is_finite()
                    && b.is_finite()
                    && a * b > 0.
                    && a.abs().min(b.abs()) > 0.55
                    && (grid[i - along] - p.z).abs() < 0.25
                    && (grid[i + along] - p.z).abs() < 0.25
                {
                    scale = 0.45;
                }
            }
        }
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
        let trust = context.map_or(1., |(read, motion)| reliability(read(i), motion));
        weights.push(trust * ((0.25 + 0.75 * w / 8.) / (1. + (s / 0.45).powi(2))).max(0.04));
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
    let (v, w) = support(&p, &q, 400., 80., None);
    assert_eq!(v.len(), p.len() - 1);
    assert!(v.iter().zip(p).all(|(a, b)| (a.z - b.z).abs() < 0.001));
    assert!(w[0] < w[30]);
    assert!(sigma(400., 80., 0.8) > sigma(300., 80., 0.95));
}

#[test]
fn clipped_rays_and_motion_lose_influence() {
    assert!(reliability(253, 0.) < reliability(80, 0.));
    assert!(reliability(3, 0.) < reliability(80, 0.));
    assert!(reliability(80, 8.) < reliability(80, 1.));
    let mut rays = vec![];
    for y in -4..=4 {
        for x in -4..=4 {
            let z = if x == 0 { 299.2 } else { 300. };
            rays.push(V::new(x as f32, y as f32, 660.) * (z / 660.));
        }
    }
    let q = vec![
        Point {
            xyz: [0.; 3],
            confidence: 0.97,
            intensity: 0
        };
        rays.len()
    ];
    let (raw, _) = support(&rays, &q, 500., 80., None);
    let (protected, _) = support(&rays, &q, 500., 80., Some((&|_| 100, 0.)));
    assert_eq!(protected.len(), rays.len());
    assert!(raw[40].z > 299.25);
    assert!((protected[40].z - 299.2).abs() < 0.001);
}
