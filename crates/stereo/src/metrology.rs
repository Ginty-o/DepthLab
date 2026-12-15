//! Measure parallel lands in native scanner units. Never fit or alter global scale.
use super::Point;
use nalgebra::{Matrix3, Vector3};
type V = Vector3<f64>;
#[derive(Debug, Clone, Copy)]
pub struct Step {
    pub height: f64,
    pub angle_deg: f64,
    pub rms: f64,
    pub spread: f64,
    pub count: usize,
}
fn plane(pts: &[Point], center: V, radius: f64) -> Option<(V, V, f64, usize)> {
    let mut band = pts
        .iter()
        .map(|p| V::from(p.xyz.map(f64::from)))
        .filter(|p| (p - center).norm_squared() < radius * radius)
        .collect::<Vec<_>>();
    let total = band.len();
    for pass in 0..3 {
        if band.len() < 24 || band.len() * 5 < total * 4 {
            return None;
        }
        let c = band.iter().copied().sum::<V>() / band.len() as f64;
        let mut h = Matrix3::zeros();
        for v in &band {
            let u = v - c;
            h += u * u.transpose();
        }
        let e = (h / band.len() as f64).symmetric_eigen();
        let k = e.eigenvalues.imin();
        let n = e.eigenvectors.column(k).into_owned();
        let rms = e.eigenvalues[k].max(0.).sqrt();
        if pass == 2 {
            if rms > 0.18
                || (center - c).dot(&n).abs() > 0.35
                || e.eigenvalues[(k + 1) % 3].min(e.eigenvalues[(k + 2) % 3])
                    < 0.05 * radius * radius
            {
                return None;
            }
            return Some((c, n, rms, band.len()));
        }
        band.retain(|v| (v - c).dot(&n).abs() < if pass == 0 { 0.5 } else { 0.3 });
    }
    None
}
pub fn step(pts: &[Point], a: [f32; 3], b: [f32; 3], radius: f64) -> Option<Step> {
    let a = V::from(a.map(f64::from));
    let b = V::from(b.map(f64::from));
    if !(1.0..=50.).contains(&radius) || (a - b).norm() < 2. * radius {
        return None;
    }
    let (x, n, r, i) = plane(pts, a, radius)?;
    let (y, m, s, j) = plane(pts, b, radius)?;
    let angle_deg = n.dot(&m).abs().min(1.).acos().to_degrees();
    if angle_deg > 1. {
        return None;
    }
    let u = n.dot(&(x - y)).abs();
    let v = m.dot(&(x - y)).abs();
    Some(Step {
        height: (u + v) * 0.5,
        angle_deg,
        rms: r.max(s),
        spread: (u - v).abs(),
        count: i.min(j),
    })
}
#[test]
fn parallel_step_requires_broad_separate_lands() {
    let mut pts = Vec::new();
    for i in -12..=12 {
        for j in -12..=12 {
            for k in [0., 1.] {
                pts.push(Point {
                    xyz: [
                        i as f32 * 0.4 + k * 25.,
                        j as f32 * 0.4,
                        300. + k * 3.04 + (i * j) as f32 * 0.0001,
                    ],
                    confidence: 1.,
                    intensity: 0,
                });
            }
        }
    }
    let a = [0., 0., 300.];
    let b = [25., 0., 303.04];
    let d = step(&pts, a, b, 5.).unwrap();
    assert!((d.height - 3.04).abs() < 0.001);
    assert!(step(&pts, a, a, 5.).is_none() && step(&pts[..10], a, b, 5.).is_none());
    for p in &mut pts {
        if p.xyz[0] > 10. {
            p.xyz[2] += 0.1 * p.xyz[1];
        }
    }
    assert!(step(&pts, a, b, 5.).is_none());
}
