//! Check each IR revisit on an independent depth grid and against a
//! trajectory fitted from color observations alone.
use super::*;
fn support(a: Camera, b: Camera, z: &[f32], dst: &[f32], shift: Pose) -> (usize, f64) {
    let t = b.pose.inverse() * shift * a.pose;
    let mut seen = 0;
    let mut good = 0;
    for y in (5..627).step_by(10) {
        for x in (5..763).step_by(10) {
            let i = y * 768 + x;
            let d = z[i];
            if d <= 0.
                || [i - 2, i + 2, i - 1536, i + 1536]
                    .iter()
                    .any(|&j| (z[j] - d).abs() >= 2.)
            {
                continue;
            }
            let q = transform(
                t,
                X::new((x as f64 - 383.75) / 660., (y as f64 - 315.75) / 660., 1.) * d as f64,
            );
            if q.z <= 0. {
                continue;
            }
            let (u, v) = (
                (660. * q.x / q.z + 383.75).round_ties_even() as i32,
                (660. * q.y / q.z + 315.75).round_ties_even() as i32,
            );
            if (0..768).contains(&u) && (0..632).contains(&v) {
                let depth = dst[(u + 768 * v) as usize];
                if depth > 0. {
                    seen += 1;
                    good += usize::from((depth as f64 - q.z).abs() < 1.6);
                }
            }
        }
    }
    (seen, good as f64 / seen.max(1) as f64)
}
pub(super) fn screen(
    cams: &[Camera],
    depth: &[Vec<f32>],
    links: &mut Vec<Link>,
    hint: &[Pose],
    check: &impl Fn() -> Result<()>,
) -> Result<()> {
    if depth.len() != cams.len() || depth.iter().any(|d| d.len() != crate::dense::HALF) {
        return Err("Incomplete depth grid".into());
    }
    let mut stats = vec![];
    let mut votes = vec![vec![]; cams.len()];
    for (k, l) in links.iter().enumerate() {
        if k % 32 == 0 {
            check()?;
        }
        let (i, j) = (l.i, l.j);
        let Some(t) = rigid(&l.points) else {
            stats.push((0., 0., X::zeros()));
            continue;
        };
        let (n, a) = support(cams[i], cams[j], &depth[i], &depth[j], t);
        let (m, b) = support(cams[j], cams[i], &depth[j], &depth[i], t.inverse());
        let fraction = if n.min(m) < 65 { 0. } else { a.min(b) };
        let delta: Vec<_> = l
            .points
            .iter()
            .map(|&(x, y)| transform(hint[i], x) - transform(hint[j], y))
            .collect();
        let d = median3(&delta);
        let error = quantile(delta.iter().map(X::norm).collect(), 0.5);
        if fraction > 0.8 && !l.held() {
            votes[i].push(d);
            votes[j].push(-d);
        }
        stats.push((fraction, error, d));
    }
    let offset: Vec<_> = votes
        .iter()
        .map(|v| {
            if v.len() >= 5 {
                let mid = median3(v);
                if v.iter().filter(|p| (**p - mid).norm() < 1.8).count() * 100 > 65 * v.len() {
                    return mid;
                }
            }
            X::zeros()
        })
        .collect();
    let mut stats = stats.into_iter();
    links.retain(|l| {
        let (fraction, error, d) = stats.next().unwrap();
        fraction >= 0.48
            && (error < 4. || (fraction > 0.8 && (d - offset[l.i] + offset[l.j]).norm() < 2.))
    });
    Ok(())
}
