//! Preserve first captures and select improved observations for the offline fit.
use super::*;
use std::fmt::Write;
#[derive(Default)]
pub struct Selection {
    scores: Vec<f64>,
    upgrades: std::collections::BTreeMap<usize, Views>,
}
fn worst(e: [f64; 3]) -> f64 {
    e.into_iter().fold(0., f64::max)
}
fn score(e: [f64; 3], v: &Views) -> f64 {
    if fit::check(v).is_err() {
        return f64::INFINITY;
    }
    worst(e)
}
impl Selection {
    pub fn record(&mut self, e: [f64; 3], v: &Views) {
        self.scores.push(score(e, v));
    }
    pub fn consider(&mut self, g: &mut Progress, p: Pose, e: [f64; 3], views: &Views) {
        let score = score(e, views);
        if g.saved.len() != self.scores.len() || score > 1.8 {
            return;
        }
        for (i, &old) in g.saved.iter().enumerate() {
            if self.scores[i] - score < 0.08
                || (old[5] - p[5]).abs() > 12.
                || (rotation(old).inverse() * rotation(p)).angle() > 0.09
                || (translation(old) - translation(p)).norm() > 22.
            {
                continue;
            }
            let mut replay = Progress::default();
            for (j, &q) in g.saved.iter().enumerate() {
                let next = if i == j { p } else { q };
                if replay.hint(next).is_some() {
                    break;
                }
                replay.saved.push(next);
            }
            if replay.saved.len() != g.saved.len()
                || (0..5).any(|k| replay.filled(k) != g.filled(k))
            {
                continue;
            }
            println!(
                "upgrade={} previous={:.3} current={score:.3}",
                i + 1,
                self.scores[i]
            );
            self.scores[i] = score;
            self.upgrades.insert(i, views.clone());
            *g = replay;
            break;
        }
    }
}
pub fn finish(folder: &Path, rig: &Rig, selection: &Selection) -> Result<String> {
    let original = (1..=15)
        .map(|i| load(&folder.join(format!("pose-{i:02}.csv"))))
        .collect::<Result<Vec<_>>>()?;
    let mut views = original.clone();
    for (&i, v) in &selection.upgrades {
        views[i] = v.clone();
    }
    let solve = |v: &[Views]| fit::solve_with_policy(rig, v, true);
    let mut candidate = solve(&views);
    let mut improved = !selection.upgrades.is_empty();
    if improved
        && let Ok(base) = solve(&original)
        && !candidate
            .as_ref()
            .is_ok_and(|p| worst(p.training_rms) < worst(base.training_rms))
    {
        candidate = Ok(base);
        views = original;
        improved = false;
    }
    let profile = candidate?;
    let mut report = String::from(
        "# Calibration quality\n\nImage residuals in pixels. Candidate only. No physical accuracy claim.\n\n|Pose|Depth (native)|Pitch °|Yaw °|Left|Right|Color|Retake used|Measured L/R/C|\n|---|---|---|---|---|---|---|---|---|\n",
    );
    let mut peak = (0., 0);
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for (i, (&p, v)) in profile.poses.iter().zip(&views).enumerate() {
        let [x, y] = relative_tilt(p);
        for (k, value) in [p[5], x, y].into_iter().enumerate() {
            lo[k] = lo[k].min(value);
            hi[k] = hi[k].max(value);
        }
        let errors = fit::rms(&profile.rig, p, v);
        if worst(errors) > peak.0 {
            peak = (worst(errors), i + 1);
        }
        let used = improved && selection.upgrades.contains_key(&i);
        if used {
            save(&folder.join(format!("selected-{:02}.csv", i + 1)), v)?;
        }
        writeln!(
            report,
            "|{}|{:.1}|{x:.1}|{y:.1}|{:.3}|{:.3}|{:.3}|{used}|{:?}|",
            i + 1,
            p[5],
            errors[0],
            errors[1],
            errors[2],
            v.each_ref()
                .map(|c| c.iter().filter(|p| p[0].is_finite()).count())
        )?;
    }
    let [l, r, c] = profile.training_rms;
    let summary = format!(
        "RMS {l:.2} / {r:.2} / {c:.2} px    ·    Worst view {:02} ({:.2} px)",
        peak.1, peak.0
    );
    writeln!(
        report,
        "\n{summary}\n\nDepth span {:.1} native units. Pitch span {:.1}°, yaw span {:.1}°.\n\n{}",
        hi[0] - lo[0],
        hi[1] - lo[1],
        hi[2] - lo[2],
        if peak.0 > 1.3 {
            format!(
                "Review pose {} for blur or clipping before using this fit.",
                peak.1
            )
        } else {
            "No view exceeded the provisional 1.3 px review threshold.".into()
        }
    )?;
    save_candidate(&folder.join("candidate.json"), &profile)?;
    std::io::Write::write_all(
        &mut std::fs::File::create_new(folder.join("quality.md"))?,
        report.as_bytes(),
    )?;
    println!("{summary}");
    Ok(summary)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn retakes_keep_coverage() {
        let mut s = Selection::default();
        let mut p = [0., -5_f64.to_radians(), 0., 0., 0., 350.];
        let mut g = Progress { saved: vec![p] };
        let r = synthetic::reference();
        s.record([1.; 3], &r.predict(p));
        p[5] = 346.;
        s.consider(&mut g, p, [0.5; 3], &r.predict(p));
        assert!(s.upgrades.is_empty());
        p[5] = 352.;
        s.consider(&mut g, p, [0.94; 3], &r.predict(p));
        assert!(s.upgrades.is_empty());
        let mut clipped = r.predict(p);
        clipped[2][0] = [f64::NAN; 2];
        s.consider(&mut g, p, [0.1; 3], &clipped);
        assert!(s.upgrades.is_empty());
        s.consider(&mut g, p, [0.83; 3], &r.predict(p));
        assert_eq!(s.upgrades.len(), 1);
        assert_eq!(g.saved, [p]);
    }
}
