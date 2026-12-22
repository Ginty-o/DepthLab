//! Conditioning of the observed surface alone. No gyro or motion prior.
use super::*;
use nalgebra::{SMatrix, SVector};
type Information = SMatrix<f64, 6, 6>;

pub(super) fn measure(reference: &Reference, points: &[V], pose: Pose) -> ([f32; 6], f32) {
    let mut h = Information::zeros();
    let relative = reference.world.inverse() * pose;
    for &v in points.iter().skip(3).step_by(17) {
        let q = transform(relative, v);
        let Some(j) = project(q) else { continue };
        let n = reference.normals[j];
        if n.norm_squared() < 0.9 || (reference.grid[j] - q).norm_squared() > 9. {
            continue;
        }
        let n = relative.rotation.inverse() * n;
        let a = v.cross(&n) / 300.;
        let row = SVector::<f32, 6>::new(n.x, n.y, n.z, a.x, a.y, a.z).cast::<f64>();
        h += row * row.transpose();
    }
    scores(h)
}
fn scores(h: Information) -> ([f32; 6], f32) {
    let count = h[(0, 0)] + h[(1, 1)] + h[(2, 2)];
    if count < 36. {
        return ([0.; 6], 0.);
    }
    // Conditional information for each axis, allowing the other five to move.
    let eig = (h / count).symmetric_eigen();
    let ratio = (eig.eigenvalues.min().max(0.) / eig.eigenvalues.max()) as f32;
    let axes = std::array::from_fn(|i| {
        let variance = (0..6)
            .map(|j| eig.eigenvectors[(i, j)].powi(2) / eig.eigenvalues[j].max(1e-10))
            .sum::<f64>();
        variance.recip() as f32
    });
    (axes, ratio)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn plane_lacks_tangential_translation_and_twist() {
        let mut h = Information::zeros();
        for i in -6..=6 {
            for j in -6..=6 {
                let row = SVector::<f64, 6>::new(0., 0., 1., i as f64 / 10., j as f64 / 10., 0.);
                h += row * row.transpose();
            }
        }
        let (v, r) = scores(h);
        assert!(r < 1e-8 && v[0] < 1e-8 && v[1] < 1e-8 && v[5] < 1e-8);
        assert!(v[2] > 0.9 && v[3] > 0.1 && v[4] > 0.1);
        let (v, r) = scores(Information::identity() * 90.);
        assert!(r > 0.99 && v.iter().all(|&x| x > 0.3));
    }
}
