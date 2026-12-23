//! Gravity-aligned plane landmarks. A plane supplies one scalar constraint,
//! a crease two and a three-plane corner three. Never use the patch centre
//! as a point landmark: walking parallel to a plane moves the sampled area.
use super::{Pose, V};
use nalgebra::Matrix3;

#[derive(Clone, Copy)]
struct Patch {
    n: V,
    center: V,
    precision: f32,
}
impl Patch {
    fn world(self, p: Pose) -> Self {
        Self {
            n: p.rotation * self.n,
            precision: self.precision,
            center: p * self.center + p.translation.vector,
        }
    }
    fn error(self, b: Self) -> f32 {
        (b.center - self.center).dot(&self.n)
    }
}

fn extract(cloud: &[V], up: V) -> Vec<Patch> {
    let mut src: Vec<_> = cloud
        .iter()
        .step_by(cloud.len().div_ceil(1800).max(1))
        .copied()
        .filter(|p| (420.0..=3400.).contains(&p.z))
        .collect();
    let mut out = vec![];
    let mut seed = 127u32;
    for _ in 0..4 {
        if src.len() < 120 {
            break;
        }
        let mut draw = || {
            seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
            src[seed as usize % src.len()]
        };
        let mut best = 85.max(src.len() / 9);
        let mut candidate = None;
        for k in 0..64 {
            let p = draw();
            let n = if k % 3 == 0 {
                up
            } else {
                let Some(n) = (p - draw()).cross(&up).try_normalize(260.) else {
                    continue;
                };
                n
            };
            let d = n.dot(&p);
            if d.abs() < 360. {
                continue;
            }
            let count = src.iter().filter(|q| (q.dot(&n) - d).abs() < 25.).count();
            if count > best {
                candidate = Some((n * d.signum(), d.abs()));
                best = count;
            }
        }
        let Some((axis, offset)) = candidate else {
            break;
        };
        let mut sum = V::zeros();
        let mut moment = Matrix3::zeros();
        let mut count = 0.;
        src.retain(|&p| {
            let distance = (p.dot(&axis) - offset).abs();
            if distance < 25. {
                count += 1.;
                let r = p - sum;
                sum += r / count;
                moment += r * (p - sum).transpose();
            }
            distance > 45.
        });
        let eig = (moment / count).symmetric_eigen();
        let mut order = [0, 1, 2];
        order.sort_by(|&a, &b| eig.eigenvalues[a].total_cmp(&eig.eigenvalues[b]));
        let mut n = eig.eigenvectors.column(order[0]).into_owned();
        if n.dot(&axis) < 0. {
            n = -n;
        }
        if eig.eigenvalues[order[0]] > 185.
            || eig.eigenvalues[order[1]] < 155. * 155.
            || n.dot(&axis) < 0.999
        {
            continue;
        }
        let n = if axis.dot(&up).abs() > 0.95 {
            axis
        } else {
            (n - up * up.dot(&n)).normalize()
        };
        // A narrow or noisy patch supplies less normal information.
        // Correlated samples saturate. Never amplify a dense wall.
        let extent = (eig.eigenvalues[order[1]].sqrt() / 260.).min(1.);
        let noise = eig.eigenvalues[order[0]].max(0.);
        let precision = extent * (count / 160.).min(1.) / (1. + noise / 144.);
        out.push(Patch {
            n,
            center: sum,
            precision,
        });
    }
    out
}

struct Landmark {
    patch: Patch,
    observations: Vec<(usize, Patch)>,
}
#[derive(Default)]
pub struct Structure {
    marks: Vec<Landmark>,
}
impl Structure {
    pub fn add(&mut self, i: usize, p: Pose, v: &[V], up: V) {
        if !i.is_multiple_of(5) {
            return;
        }
        for local in extract(v, p.rotation.inverse() * up) {
            let patch = local.world(p);
            let mut found = None;
            let mut ambiguous = false;
            for (j, mark) in self.marks.iter().enumerate() {
                let q = mark.patch;
                if patch.n.dot(&q.n) > 0.999
                    && q.error(patch).abs() < 65.
                    && (q.center - patch.center).norm() < 2100.
                {
                    if found.is_some() {
                        ambiguous = true;
                        break;
                    }
                    found = Some(j);
                }
            }
            if ambiguous {
                continue;
            }
            if let Some(j) = found {
                let m = &mut self.marks[j];
                if m.observations.last().is_some_and(|v| v.0 == i) {
                    continue;
                }
                m.observations.push((i, local));
            } else if self.marks.len() < 192 {
                self.marks.push(Landmark {
                    patch,
                    observations: vec![(i, local)],
                });
            }
        }
    }
    /// Alternate updating landmark offsets and camera positions. Withhold
    /// every fifth key from both fits. Anchor frame zero and keep measured
    /// rotations. The smoothness penalty acts on corrections, not motion.
    pub fn refine(&self, poses: &mut [Pose]) -> Option<(usize, usize, f32, f32, bool)> {
        if poses.len() < 80 {
            return None;
        }
        let marks: Vec<_> = self
            .marks
            .iter()
            .filter(|m| {
                m.observations.len() >= 9
                    && m.observations.last().unwrap().0 - m.observations[0].0 >= 65
            })
            .collect();
        let count = marks.len();
        if count == 0 {
            return None;
        }
        let mut deltas = vec![V::zeros(); poses.len()];
        let mut info = vec![Matrix3::<f32>::zeros(); poses.len()];
        let mut target = deltas.clone();
        let held = |i: usize| (i / 5) % 5 == 3;
        let mut before = 0.;
        let mut after = 0.;
        let mut checks = 0;
        for pass in 0..=6 {
            info.fill(Matrix3::zeros());
            target.fill(V::zeros());
            let mut cost = 0.;
            checks = 0;
            for m in &marks {
                let mut offsets: Vec<_> = m
                    .observations
                    .iter()
                    .filter(|(i, _)| !held(*i))
                    .map(|&(i, v)| {
                        let p = v.world(poses[i]);
                        m.patch.error(p) + m.patch.n.dot(&deltas[i])
                    })
                    .collect();
                if offsets.len() < 6 {
                    continue;
                }
                let mid = offsets.len() / 2;
                let bias = *offsets.select_nth_unstable_by(mid, f32::total_cmp).1;
                for &(i, v) in &m.observations {
                    let n = m.patch.n;
                    let d = bias - m.patch.error(v.world(poses[i]));
                    let residual = d - n.dot(&deltas[i]);
                    if held(i) {
                        cost += residual.abs().min(50.);
                        checks += 1;
                        continue;
                    }
                    if residual.abs() > 50. {
                        continue;
                    }
                    let weight =
                        v.precision.min(m.patch.precision) / (1. + (residual / 20.).powi(2));
                    info[i] += weight * n * n.transpose();
                    target[i] += weight * d * n;
                }
            }
            if checks < 8 {
                return None;
            }
            if pass == 0 {
                before = cost / checks as f32;
            }
            if pass == 6 {
                after = cost / checks as f32;
                break;
            }
            let last = deltas.len() - 1;
            let inv: Vec<_> = info
                .iter()
                .enumerate()
                .map(|(i, q)| {
                    (q + Matrix3::identity() * (if i == last { 4.04 } else { 8.04 }))
                        .try_inverse()
                        .unwrap_or_default()
                })
                .collect();
            for _ in 0..16 {
                for i in 1..=last {
                    let edge = deltas[i - 1] + if i < last { deltas[i + 1] } else { V::zeros() };
                    deltas[i] = (inv[i] * (target[i] + edge * 4.)).cap_magnitude(24.);
                }
            }
        }
        let applied = before.is_finite()
            && after.is_finite()
            && after + 0.25 < before * 0.98
            && deltas.windows(2).all(|w| (w[0] - w[1]).norm() < 5.);
        if applied {
            for (p, d) in poses.iter_mut().zip(deltas) {
                p.translation.vector += d
            }
        }
        Some((count, checks, before, after, applied))
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn intersecting_planes_constrain_just_their_normal_span() {
        let mut s = Structure::default();
        let mut poses = vec![];
        for i in 0..250 {
            let d = 16. * (i as f32 / 60.).sin();
            poses.push(Pose::translation(d, -d, i as f32));
        }
        for n in [V::x(), V::y()] {
            let patch = Patch {
                n,
                center: n * 1000.,
                precision: 1.,
            };
            s.marks.push(Landmark {
                patch,
                observations: (0..250).step_by(5).map(|i| (i, patch)).collect(),
            });
        }
        let before = poses.clone();
        assert!(s.refine(&mut poses).unwrap().4);
        assert_eq!(poses[0], before[0]);
        assert!(
            poses
                .iter()
                .zip(&before)
                .all(|(p, b)| p.translation.z == b.translation.z)
        );
        assert!(poses[100].translation.x < before[100].translation.x);
        assert!(poses[100].translation.y > before[100].translation.y);
        let mut repeat = vec![Pose::identity(); 250];
        assert!(!s.refine(&mut repeat).unwrap().4);
        assert!(repeat.iter().all(|p| p == &Pose::identity()));
    }
    #[test]
    fn three_surfaces_and_motion_along_seam() {
        let mut cloud = vec![];
        for i in -12..=12 {
            for j in -12..=12 {
                let (x, y) = (i as f32 * 40., j as f32 * 40.);
                cloud.extend([
                    V::new(x, y, 1850.),
                    V::new(x, -950., 1300. + y),
                    V::new(900., y, 1300. + x),
                ]);
            }
        }
        assert_eq!(extract(&cloud, V::y()).len(), 3);
        let mut bank = Structure::default();
        let mut poses = vec![];
        for i in 0..250 {
            let p = Pose::translation(0., i as f32, 32. * (i as f32 / 70.).sin());
            bank.add(
                i,
                p,
                &cloud.chunks_exact(3).map(|v| v[0]).collect::<Vec<_>>(),
                V::y(),
            );
            poses.push(p);
        }
        let first = poses[0];
        let (_, _, before, after, applied) = bank.refine(&mut poses).unwrap();
        assert!(applied);
        assert!(after < before * 0.8);
        assert_eq!(first, poses[0]);
        assert!(
            poses
                .iter()
                .enumerate()
                .all(|(i, p)| (p.translation.y - i as f32).abs() < 0.01)
        );
        assert!(poses[100].translation.z < 31.);
    }
}
