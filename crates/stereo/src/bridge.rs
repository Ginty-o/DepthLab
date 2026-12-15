//! Offline recovery between two independently accepted marker observations.
use super::*;
#[derive(Clone, Default)]
pub struct Sample {
    pub tick: u32,
    pub geo: Option<(Pose, f32)>,
    pub anchor: Option<Pose>,
    pub dots: Vec<V>,
    pub extra: Vec<V>,
}
#[derive(Clone, Default)]
pub struct Decision {
    pub pose: Option<Pose>,
    pub reason: &'static str,
    pub matches: usize,
    pub extra: usize,
    pub residual: f32,
}
fn association(map: &[V], s: &Sample, p: Pose) -> (Vec<(usize, V)>, usize) {
    let mut pairs = vec![];
    let mut extra = 0;
    for (k, &v) in s.dots.iter().chain(&s.extra).enumerate() {
        let q = transform(p, v);
        let mut candidates = map
            .iter()
            .enumerate()
            .filter(|(_, x)| (**x - q).norm() < 2.);
        if let Some((i, _)) = candidates.next()
            && candidates.next().is_none()
            && !pairs
                .iter()
                .any(|&(j, w): &(usize, V)| j == i || (w - v).norm() < 3.)
        {
            pairs.push((i, v));
            extra += usize::from(k >= s.dots.len());
        }
    }
    (pairs, extra)
}
fn correction(a: Pose, b: Pose, f: f32) -> Pose {
    let mut p = a;
    p.rotation = a.rotation.slerp(&b.rotation, f);
    p.translation.vector += (b.translation.vector - a.translation.vector) * f;
    p
}
fn span(
    window: &[Sample],
    out: &mut [Decision],
    map: &[V],
    gyro: &[(u32, [i16; 3])],
) -> Result<(), &'static str> {
    if window.len() > 34 {
        return Err("long_gap");
    }
    let mut chain = vec![window[0].anchor.unwrap()];
    for w in window.windows(2) {
        let dt = w[1].tick.wrapping_sub(w[0].tick);
        if dt.abs_diff(250) > 1 {
            return Err("sequence_gap");
        }
        let (a, e) = w[0].geo.ok_or("no_geometry")?;
        let (b, h) = w[1].geo.ok_or("no_geometry")?;
        if e.max(h) > 1.2 {
            return Err("geometry_noise");
        }
        let mut step = a.inverse() * b;
        let r = rotation(gyro, w[0].tick, w[1].tick).ok_or("no_gyro")?;
        let rot = Pose::new(V::zeros(), r).rotation;
        if (rot.inverse() * step.rotation).angle() > 0.035 || step.translation.vector.norm() > 16. {
            return Err("motion_conflict");
        }
        // Blend angular increments about the scene, preserving the measured ICP surface displacement.
        let center = V::new(0., 0., 320.);
        let at = transform(step, center);
        step.rotation = step.rotation.slerp(&rot, 0.12);
        step.translation.vector = at - step.rotation * center;
        chain.push(*chain.last().unwrap() * step);
    }
    let end = window.len() - 1;
    let target = window[end].anchor.unwrap();
    let delta = target * chain[end].inverse();
    let error = (transform(target, V::z() * 320.) - transform(chain[end], V::z() * 320.)).norm();
    if delta.rotation.angle() > 0.026
        || error > 3.
        || (target.translation.vector - chain[end].translation.vector).norm() > 8.
    {
        return Err("endpoint_conflict");
    }
    for i in 1..end {
        let p = correction(Pose::identity(), delta, i as f32 / end as f32) * chain[i];
        let (mut pairs, extra) = association(map, &window[i], p);
        pairs.retain(|&(k, v)| (transform(p, v) - map[k]).norm() < 1.25);
        let d = &mut out[i];
        d.matches = pairs.len();
        d.extra = extra;
        if pairs.len() >= 3 {
            // Correct local translation bias without letting a small cluster rotate the camera.
            let offsets: Vec<_> = pairs
                .iter()
                .map(|&(k, v)| map[k] - transform(p, v))
                .collect();
            let shift = V::from_fn(|axis, _| {
                let mut col: Vec<_> = offsets.iter().map(|v| v[axis]).collect();
                col.sort_by(f32::total_cmp);
                (col[col.len() / 2] + col[(col.len() - 1) / 2]) * 0.5
            });
            if shift.norm() > 1.0 {
                d.reason = "translation_conflict";
                continue;
            }
            let mut aligned = p;
            aligned.translation.vector += shift * 0.85;
            pairs.retain(|&(k, v)| (transform(aligned, v) - map[k]).norm() < 0.8);
            d.matches = pairs.len();
            if pairs.len() < 3 {
                d.reason = "outliers";
                continue;
            }
            let p = aligned;
            let Some(j) = joint(map, &pairs, Some((p, 0.25))) else {
                d.reason = "degenerate";
                continue;
            };
            d.residual = rms(map, &pairs, j);
            if d.residual > 0.55 || (j.inverse() * p).rotation.angle() > 0.009 {
                d.reason = "marker_conflict";
                continue;
            }
            d.pose = Some(j);
            d.reason = "mapped";
        } else if end <= 6
            && error < 0.55
            && delta.rotation.angle() < 0.005
            && (pairs.is_empty() || rms(map, &pairs, p) < 0.55)
            && window[i].dots.is_empty()
        {
            d.pose = Some(p);
            d.reason = "short_odometry";
        } else {
            d.reason = "insufficient_matches"
        }
    }
    Ok(())
}
pub fn recover(samples: &[Sample], map: &[V], gyro: &[(u32, [i16; 3])]) -> Vec<Decision> {
    let mut out = vec![
        Decision {
            reason: "unbounded",
            ..Default::default()
        };
        samples.len()
    ];
    let mut last = None;
    for (i, s) in samples.iter().enumerate() {
        if s.anchor.is_none() {
            continue;
        }
        out[i].reason = "anchor";
        if let Some(j) = last
            && i > j + 1
            && let Err(reason) = span(&samples[j..=i], &mut out[j..=i], map, gyro)
        {
            for d in &mut out[j + 1..i] {
                d.reason = reason
            }
        }
        last = Some(i);
    }
    out
}
/// Causal short fallback for preview only. Never add identities from its output.
#[derive(Default)]
pub struct Recent(Option<(u32, Pose, Pose)>);
impl Recent {
    pub fn apply(
        &mut self,
        map: &[V],
        s: &Sample,
        gyro: &[(u32, [i16; 3])],
        estimate: &mut Estimate,
    ) {
        let Some((geo, e)) = s.geo else { return };
        if e > 0.85 {
            return;
        }
        if estimate.obs.is_some() && estimate.count >= 5 && estimate.rms < 0.45 {
            self.0 = estimate.measured.map(|p| (s.tick, p, geo));
            return;
        }
        if estimate.measured.is_some() || !estimate.blocked {
            return;
        }
        let Some((t, p, g)) = self.0 else { return };
        let Some(r) = rotation(gyro, t, s.tick) else {
            return;
        };
        let delta = g.inverse() * geo;
        if delta.translation.vector.norm() > 25.
            || (Pose::new(V::zeros(), r).rotation.inverse() * delta.rotation).angle() > 0.018
        {
            return;
        }
        let prior = p * delta;
        let (mut matches, _) = association(map, s, prior);
        matches.retain(|&(k, v)| (transform(prior, v) - map[k]).norm() < 1.);
        if matches.len() < 3 || rms(map, &matches, prior) > 0.7 {
            return;
        }
        let Some(j) = joint(map, &matches, Some((prior, e))) else {
            return;
        };
        let residual = rms(map, &matches, j);
        if residual > 0.48 {
            return;
        }
        estimate.measured = Some(j);
        estimate.blocked = false;
        estimate.prediction = None;
        estimate.count = matches.len();
        estimate.rms = residual;
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn causal_recovery_is_measured_and_expires() {
        let gyro: Vec<_> = (0..=140).map(|i| (i * 25 / 2, [0; 3])).collect();
        let map = vec![
            V::new(0., 0., 310.),
            V::new(42., 3., 310.),
            V::new(0., 50., 307.),
        ];
        let mut recent = Recent(Some((0, Pose::identity(), Pose::identity())));
        let mut sample = Sample {
            tick: 250,
            geo: Some((Pose::translation(2., 0., 0.), 0.25)),
            ..Default::default()
        };
        let blocked = || Estimate {
            blocked: true,
            ..Default::default()
        };
        let mut e = blocked();
        recent.apply(&map, &sample, &gyro, &mut e);
        assert!(e.blocked);
        sample.dots = map.iter().map(|v| v - 2. * V::x()).collect();
        recent.apply(&map, &sample, &gyro, &mut e);
        assert!(!e.blocked && (e.measured.unwrap().translation.x - 2.).abs() < 0.01);
        sample.tick = 1750;
        let mut e = blocked();
        recent.apply(&map, &sample, &gyro, &mut e);
        assert!(e.blocked);
    }
    #[test]
    fn bracketed_only() {
        let gyro: Vec<_> = (0..=40).map(|i| (i * 25 / 2, [0; 3])).collect();
        let p = Pose::identity();
        let map = [
            V::new(0., 0., 310.),
            V::new(42., 3., 310.),
            V::new(0., 50., 307.),
        ];
        let mut s = vec![
            Sample {
                geo: Some((p, 0.2)),
                anchor: Some(p),
                ..Default::default()
            };
            3
        ];
        s[1].tick = 250;
        s[2].tick = 500;
        s[1].anchor = None;
        s[1].dots = map[..2].to_vec();
        s[1].extra = map.to_vec();
        let d = recover(&s, &map, &gyro);
        assert_eq!(d[1].matches, 3);
        assert_eq!(d[1].extra, 1);
        assert!(d[1].pose.is_some());
        assert!(recover(&s, &map, &[])[1].pose.is_none());
        s[2].anchor = Some(Pose::translation(0., 12., 0.));
        assert!(recover(&s, &map, &gyro)[1].pose.is_none());
        s[2].anchor = None;
        assert!(recover(&s, &map, &gyro)[1].pose.is_none());
    }
}
