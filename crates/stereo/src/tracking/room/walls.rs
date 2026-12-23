//! A broad wall constrains yaw and distance, never position along it.
//! All measurements here are in millimeters. No Manhattan-room assumption.
use super::{Pose, V};
use nalgebra::{Matrix3, UnitQuaternion};

#[derive(Clone, Copy)]
struct Patch {
    center: V,
    normal: V,
}

fn measure(points: &[V], pose: Pose, up: V, partial: bool) -> Option<Patch> {
    let local_up = pose.rotation.inverse() * up;
    let pts: Vec<_> = points
        .iter()
        .step_by(points.len().div_ceil(1250).max(1))
        .copied()
        .filter(|v| (420.0..=3400.).contains(&v.z))
        .collect();
    if pts.len() < 300 {
        return None;
    }
    let mut seed = 127u32;
    let mut draw = || {
        seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
        pts[seed as usize % pts.len()]
    };
    let mut best = pts.len() * if partial { 23 } else { 38 } / 100;
    let mut found = None;
    for _ in 0..80 {
        let p = draw();
        let axis = if partial {
            (draw() - p).cross(&local_up).try_normalize(400.)
        } else {
            (draw() - p).cross(&(draw() - p)).try_normalize(40000.)
        };
        let Some(n) = axis else {
            continue;
        };
        if n.dot(&local_up).abs() > 0.16 {
            continue;
        }
        let d = p.dot(&n);
        let count = pts.iter().filter(|v| (v.dot(&n) - d).abs() < 28.).count();
        if count > best {
            best = count;
            found = Some((n, d));
        }
    }
    let (mut n, mut d) = found?;
    let mut center = V::zeros();
    for width in [36., 24.] {
        let mut count = 0.;
        center = V::zeros();
        let mut moment = Matrix3::zeros();
        for &v in &pts {
            if (n.dot(&v) - d).abs() >= width {
                continue;
            }
            count += 1.;
            let diff = v - center;
            center += diff / count;
            moment += diff * (v - center).transpose();
        }
        if count < pts.len() as f32 * if partial { 0.20 } else { 0.35 } {
            return None;
        }
        let eig = (moment / count).symmetric_eigen();
        let mut order = [0, 1, 2];
        order.sort_by(|&a, &b| eig.eigenvalues[a].total_cmp(&eig.eigenvalues[b]));
        if partial && (eig.eigenvalues[order[0]] > 120. || eig.eigenvalues[order[1]] < 225. * 225.)
        {
            return None;
        }
        if eig.eigenvalues[order[1]] < 155. * 155. {
            return None;
        }
        n = eig.eigenvectors.column(order[0]).into_owned();
        d = n.dot(&center);
    }
    if n.dot(&local_up).abs() > 0.105 || d.abs() < 350. {
        return None;
    }
    Some(Patch {
        normal: pose.rotation * (n * d.signum()),
        center: pose * center + pose.translation.vector,
    })
}

#[derive(Default)]
pub(super) struct Walls {
    anchors: std::collections::VecDeque<Patch>,
    pending: Option<(Patch, usize)>,
    pub updates: usize,
    pub partial: bool,
}
impl Walls {
    pub fn correct(&mut self, points: &[V], pose: Pose, up: V) -> Option<Pose> {
        let Some(p) = measure(points, pose, up, false).or_else(|| {
            if self.partial {
                measure(points, pose, up, true)
            } else {
                None
            }
        }) else {
            self.pending = None;
            return None;
        };
        self.align(p, up)
    }
    fn align(&mut self, p: Patch, up: V) -> Option<Pose> {
        let mut choices = Vec::new();
        for a in &self.anchors {
            let delta = p.center - a.center;
            let s = a.normal.dot(&delta);
            let theta = p.normal.cross(&a.normal).dot(&up);
            if delta.norm() > 2350.
                || s.abs() > 95.
                || p.normal.dot(&a.normal) < 0.997
                || (p.normal - a.normal).dot(&up).abs() > 0.035
            {
                continue;
            }
            choices.push((s.abs() + theta.abs() * 900., s, theta, a));
        }
        choices.sort_by(|a, b| a.0.total_cmp(&b.0));
        if let Some(&(score, s, theta, a)) = choices.first() {
            self.pending = None;
            if let Some(&(other, d, y, _)) = choices.get(1)
                && other - score < 25.
                && ((d - s).abs() > 22. || (y - theta).abs() > 0.015)
            {
                return None;
            }
            // Rotate about the measured patch, so correcting the heading
            // does not move a well tracked poster sideways across the wall.
            let rot = UnitQuaternion::from_scaled_axis(up * (theta * 0.10).clamp(-0.002, 0.002));
            let t = p.center - rot * p.center - a.normal * (s * 0.12).clamp(-2.5, 2.5);
            self.updates += 1;
            return Some(Pose::from_parts(t.into(), rot));
        }
        if let Some((a, k)) = &mut self.pending
            && a.normal.dot(&p.normal) > 0.9996
            && (a.center - p.center).dot(&a.normal).abs() < 25.
            && (a.center - p.center).norm() < 550.
        {
            *k += 1;
            a.center += (p.center - a.center) / (*k as f32);
            a.normal = (a.normal + (p.normal - a.normal) / (*k as f32)).normalize();
            if *k >= 6 {
                if self.anchors.len() >= 48 {
                    self.anchors.pop_front();
                }
                self.anchors.push_back(*a);
                self.pending = None;
            }
        } else {
            self.pending = Some((p, 1));
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn wall() -> Vec<V> {
        (-16..=16)
            .flat_map(|i| {
                (-16..=16).map(move |j| {
                    V::new(i as f32 * 38., j as f32 * 38., 1500. + ((i * j) % 7) as f32)
                })
            })
            .collect()
    }
    #[test]
    fn a_wall_alone_never_corrects_along_its_surface() {
        let mut bank = Walls::default();
        let input = wall();
        for _ in 0..6 {
            assert!(bank.correct(&input, Pose::identity(), V::y()).is_none());
        }
        let pose = Pose::translation(210., 50., 30.);
        let d = bank.correct(&input, pose, V::y()).unwrap();
        assert!(d.translation.vector.z < -1.);
        assert!(d.translation.vector.xy().norm() < 0.02);
        assert!(
            bank.correct(&input, Pose::translation(0., 0., 300.), V::y())
                .is_none()
        );
        assert!(bank.correct(&input, pose, V::z()).is_none());
    }
    #[test]
    fn furniture_does_not_hide_a_broad_partial_wall() {
        let mut input: Vec<_> = wall().into_iter().step_by(3).collect();
        let mut state = 613u32;
        let mut noise = || {
            state = state.wrapping_mul(1664525).wrapping_add(1013904223);
            (state >> 8) as f32 / 16777216.
        };
        input.extend((0..800).map(|_| {
            V::new(
                noise() * 1500. - 750.,
                noise() * 1500. - 750.,
                noise() * 800. + 450.,
            )
        }));
        assert!(measure(&input, Pose::identity(), V::y(), false).is_none());
        let p = measure(&input, Pose::identity(), V::y(), true).unwrap();
        assert!((p.center.z - 1500.).abs() < 4.);
        assert!(p.normal.z > 0.998);
    }

    #[test]
    fn yaw_moves_back_toward_the_first_patch() {
        let mut bank = Walls::default();
        let input = wall();
        for _ in 0..6 {
            bank.correct(&input, Pose::identity(), V::y());
        }
        let turn = Pose::rotation(V::y() * 0.03);
        let d = bank.correct(&input, turn, V::y()).unwrap();
        assert!((d * turn).rotation.angle() < turn.rotation.angle());
        assert!(d.rotation.angle() <= 0.00201);
    }
}
