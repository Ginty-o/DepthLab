//! Integrate measured gyro trapezoids split at camera timestamps.
use super::*;
type Q = UnitQuaternion<f64>;

#[derive(Clone, Copy)]
pub struct Rate {
    pub tick: u32,
    pub raw: [i16; 3],
}
impl Rate {
    fn omega(self) -> X {
        let [x, y, z] = self.raw.map(f64::from);
        X::new(-y, x, z) * 0.00013335648
    }
}
fn interval(a: u32, b: u32, imu: &[Rate], bias: X) -> Option<Q> {
    if b <= a || b - a > 3500 {
        return None;
    }
    let start = imu.partition_point(|r| r.tick <= a).checked_sub(1)?;
    let mut value = Q::identity();
    for pair in imu[start..].windows(2) {
        let (p, q) = (pair[0], pair[1]);
        if !matches!(q.tick - p.tick, 12 | 13) {
            return None;
        }
        let (l, r) = (a.max(p.tick), b.min(q.tick));
        let t = ((l - p.tick) + (r - p.tick)) as f64 / (2. * (q.tick - p.tick) as f64);
        let w = p.omega() * (1. - t) + q.omega() * t - bias;
        value *= Q::from_scaled_axis(w * ((r - l) as f64 * 0.0001));
        if r == b {
            return Some(value);
        }
    }
    None
}
pub(super) fn motion(cams: &[Camera], poses: &[Pose], imu: &[Rate]) -> Result<Vec<Option<Q>>> {
    if imu.len() < 2
        || imu.windows(2).any(|v| v[0].tick >= v[1].tick)
        || cams[0].tick < imu[0].tick
        || cams.last().unwrap().tick > imu.last().unwrap().tick
    {
        return Err("Unbracketed or unordered gyro".into());
    }
    let visual: Vec<_> = cams
        .iter()
        .zip(poses)
        .map(|(c, p)| p.rotation * c.pose.rotation)
        .collect();
    let n = cams.len() - 1;
    let mut good = 0;
    let mut rates = vec![];
    for (i, c) in cams.windows(2).enumerate() {
        let (a, b) = (c[0].tick, c[1].tick);
        if let Some(q) = interval(a, b, imu, X::zeros()) {
            good += 1;
            let dt = (b - a) as f64 * 0.0001;
            if dt > 0.12 {
                rates.push(-(q.inverse() * visual[i].inverse() * visual[i + 1]).scaled_axis() / dt);
            }
        }
    }
    if rates.len() < 12 || good * 10 < 9 * n {
        return Err("Insufficient continuous gyro support".into());
    }
    let bias = median3(&rates);
    if bias.norm() > 0.018 {
        return Err("Gyro bias outside supported range".into());
    }
    let motion: Vec<_> = cams
        .windows(2)
        .enumerate()
        .map(|(i, c)| {
            interval(c[0].tick, c[1].tick, imu, bias)
                .filter(|q| (q.inverse() * visual[i].inverse() * visual[i + 1]).angle() < 0.012)
        })
        .collect();
    if motion.iter().flatten().count() * 100 < n * 85 {
        return Err("Visual and angular movement disagree".into());
    }
    Ok(motion)
}

#[test]
fn split_at_frame_times_and_reject_missing_measurements() {
    let mut data = vec![
        Rate {
            tick: 0,
            raw: [0, 0, 100],
        },
        Rate {
            tick: 12,
            raw: [0, 0, 200],
        },
        Rate {
            tick: 25,
            raw: [0, 0, 300],
        },
    ];
    let angle = interval(6, 19, &data, X::zeros()).unwrap().angle();
    let expected = (175. * 6. + (200. + 350. / 13.) * 7.) * 0.0001 * 0.00013335648;
    assert!((angle - expected).abs() < 1e-10);
    data.remove(1);
    assert!(interval(6, 19, &data, X::zeros()).is_none());
}
