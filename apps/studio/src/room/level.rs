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
