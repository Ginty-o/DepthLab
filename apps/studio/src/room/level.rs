//! View-only Room leveling. Use the same quiet windows and consensus
//! as finalization. Never change a pose, depth sample or stored vertex.
use super::{finish, planes::V};
use depthlab_stereo::{Model, tracking::Pose};
use nalgebra::{Matrix3, Rotation3};
use std::collections::VecDeque;

// Keep the initial viewing direction projected into the horizontal plane.
// X is screen left in the native camera. Keep the frame right handed.
pub fn basis(up: V) -> Rotation3<f32> {
    let Some(y) = up
        .try_normalize(0.5)
        .filter(|v| v.iter().all(|x| x.is_finite()))
    else {
        return Rotation3::identity();
    };
    let x = y
        .cross(&V::z())
        .try_normalize(0.1)
        .unwrap_or_else(|| y.cross(&V::x()).normalize());
    Rotation3::from_matrix_unchecked(Matrix3::from_columns(&[x, y, x.cross(&y)]).transpose())
}
fn native(m: &Model, v: V) -> [f32; 3] {
    m.native_eye(Pose::translation(v.x, v.y, v.z))
}
#[derive(Default)]
pub struct Level {
    pending: VecDeque<(u32, Pose)>,
    candidates: VecDeque<V>,
    locked: Option<V>,
}
impl Level {
    pub fn locked(&self) -> bool {
        self.locked.is_some()
    }
    pub fn observe(&mut self, tick: u32, pose: Option<Pose>, samples: &[(u32, [i16; 6])]) {
        if self.locked() {
            return;
        }
        if let Some(p) = pose {
            self.pending.push_back((tick, p));
        }
        // Wait for the trailing half of the 87.5 ms window. Never use
        // the current accelerometer reading with a delayed image pose.
        while self.pending.len() > 12 {
            self.pending.pop_front();
        }
        while let Some(&(t, p)) = self.pending.front() {
            if samples
                .last()
                .is_none_or(|s| (s.0.wrapping_sub(t) as i32) < 455)
            {
                break;
            }
            self.pending.pop_front();
            if let Some(up) = finish::accel(samples, t) {
                if self.candidates.len() == 16 {
                    self.candidates.pop_front();
                }
                self.candidates.push_back(p * up);
                if let Some(y) = finish::gravity(self.candidates.make_contiguous()) {
                    self.locked = Some(y);
                    self.pending.clear();
                    break;
                }
            }
        }
    }
    pub fn world(&self, m: &Model) -> Option<[f32; 3]> {
        self.locked.map(|y| native(m, y))
    }
    // Instant RGB points use the current eye rather than the fused map.
    pub fn eye(&self, m: &Model, pose: Option<Pose>) -> Option<[f32; 3]> {
        Some(native(m, pose?.rotation.inverse() * self.locked?))
    }
}
#[test]
fn level_is_rigid_even_near_poles() {
    for y in [
        V::x(),
        V::y(),
        V::z(),
        -V::z(),
        V::new(0.992549, 0.037592, 0.115903).normalize(),
    ] {
        let r = basis(y);
        assert!((r * y - V::y()).norm() < 1e-5);
        assert!((r.matrix().determinant() - 1.).abs() < 1e-5);
    }
    assert_eq!(basis(V::zeros()), Rotation3::identity());
}
#[test]
fn waits_for_matching_quiet_imu_and_locks_once() {
    let mut level = Level::default();
    let t = |k: u32| u32::MAX.wrapping_sub(1600).wrapping_add(k * 25 / 2);
    let samples: Vec<_> = (0..800)
        .map(|k| (t(k), [0, -16384, 0, 0, 0, if k < 180 { 4000 } else { 0 }]))
        .collect();
    for i in 2..32 {
        level.observe(
            t(i * 20),
            Some(Pose::identity()),
            &samples[..i as usize * 20],
        );
        if i < 19 {
            assert!(!level.locked());
        }
    }
    assert_eq!(level.locked, Some(V::x()));
    assert!(!Level::default().locked());
}

// One filter per continuous take. Gravity constrains two axes. No attempt
// to derive yaw or position by integrating accelerometer measurements.
#[derive(Default)]
pub struct Tilt {
    prior: Option<(u32, Pose)>,
    pub(crate) gravity: Option<V>,
    initial: Vec<V>,
    bias: V,
    pub updates: usize,
}
impl Tilt {
    pub fn correct(
        &mut self,
        tick: u32,
        spin: Option<[f32; 3]>,
        samples: &[(u32, [i16; 6])],
    ) -> Option<[f32; 3]> {
        // A trailing window needs no future packets. Rotate its midpoint
        // into the current camera frame with its own measured angular rate.
        let mid = tick.wrapping_sub(450);
        let measured = finish::accel(samples, mid).and_then(|a| {
            let k = samples.partition_point(|(t, _)| (t.wrapping_sub(mid) as i32) < 0);
            let s: Vec<_> = samples
                .get(k.checked_sub(1)?..)?
                .iter()
                .take(40)
                .map(|&(t, v)| (t, [v[3], v[4], v[5]]))
                .collect();
            let rot = depthlab_stereo::hybrid::rotation(&s, mid, tick)?;
            Some(nalgebra::UnitQuaternion::from_scaled_axis(-rot) * a)
        });
        Some(self.adjust(tick, spin?.into(), measured).into())
    }
    pub fn observe(&mut self, tick: u32, pose: Option<Pose>) {
        self.prior = pose.map(|p| (tick, p));
    }
    fn adjust(&mut self, tick: u32, spin: V, measured: Option<V>) -> V {
        let Some((previous, pose)) = self.prior else {
            return spin;
        };
        let dt = tick.wrapping_sub(previous);
        if !matches!(dt,399..=401|499..=501) {
            return spin;
        }
        let seconds = dt as f32 / 10000.;
        let predicted = spin - self.bias * seconds;
        let Some(local) = measured else {
            return predicted;
        };
        let q = pose.rotation * nalgebra::UnitQuaternion::from_scaled_axis(predicted);
        if self.gravity.is_none() {
            if self.initial.len() == 16 {
                self.initial.remove(0);
            }
            self.initial.push(q * local);
            self.gravity = finish::gravity(&self.initial);
            return predicted;
        }
        let expected = q.inverse() * self.gravity.unwrap();
        let residual = local.cross(&expected);
        if local.dot(&expected) < 0.97 {
            return predicted;
        }
        // Limit the influence of sustained linear acceleration. Learn bias
        // only from low residuals. Always preserve the measured turn.
        self.updates += 1;
        if residual.norm() < 0.08 {
            self.bias = (self.bias - residual * (seconds * 0.045)).cap_magnitude(0.009);
        }
        predicted + (residual * 0.045).cap_magnitude(seconds * 0.021)
    }
}
#[test]
fn tilt_rejects_missing_frames_and_does_not_correct_yaw() {
    let mut t = Tilt::default();
    let mut p = Pose::identity();
    for i in 1..=600 {
        t.observe((i - 1) * 500, Some(p));
        let spin = t.adjust(i * 500, V::new(0.0003, 0.0002, 0.), Some(V::y()));
        p.rotation *= nalgebra::UnitQuaternion::from_scaled_axis(spin);
    }
    assert!((p.rotation * V::y() - V::y()).norm() < 0.01);
    assert!((p.rotation.scaled_axis().y - 0.12).abs() < 0.002);
    assert_eq!(t.adjust(400000, V::x(), Some(V::z())), V::x());
    assert_eq!(t.correct(300000, None, &[]), None);
}
