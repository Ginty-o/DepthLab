//! Rasterized targets exercise the real detector and all guidance stages without opening USB.
use super::*;
use std::sync::Arc;
pub fn run() -> Result<()> {
    let r = synthetic::reference();
    let mut views = vec![];
    let mut coverage = Progress::default();
    for (i, mut p) in synthetic::poses().into_iter().enumerate() {
        p[1] -= 5f64.to_radians();
        let points = r.predict(p);
        let planes = std::array::from_fn(|k| {
            let (w, h, gain) = if k == 2 {
                (1920, 1200, 5)
            } else {
                (1536, 1263, 1)
            };
            let mut img = vec![19 * gain; w * h];
            for (id, &[u, v]) in points[k].iter().enumerate() {
                let v = v - f64::from(k != 2);
                let radius = if [11, 25, 27, 30].contains(&id) {
                    8.6
                } else {
                    4.8
                } * r.lenses[k][0]
                    / p[5];
                for y in ((v - radius - 1.) as usize)..((v + radius + 2.) as usize).min(h) {
                    for x in ((u - radius - 1.) as usize)..((u + radius + 2.) as usize).min(w) {
                        let d = (x as f64 - u).hypot(y as f64 - v) / radius;
                        if d <= 1. {
                            img[y * w + x] = if d < 0.59 { 10 * gain } else { 2 * gain };
                        }
                    }
                }
            }
            Arc::new(img)
        });
        let reading = feed::inspect(
            &r,
            &std::iter::repeat_n(planes, 8).collect(),
            Instant::now(),
        );
        let Some(pose) = reading.pose else {
            return Err(format!(
                "stage {i} missing sites {:?}",
                reading.hints.map(|h| h.count)
            )
            .into());
        };

        if let Some(reason) = coverage.hint(pose) {
            return Err(reason.into());
        }
        if reading.errors.iter().any(|x| *x > 1.8) {
            return Err("unacceptable synthetic pixels".into());
        }
        coverage.saved.push(pose);
        views.push(reading.views);
    }
    let candidate = fit::solve(&synthetic::seed(), &views)?;
    println!(
        "raster poses={} fit={:?}",
        views.len(),
        candidate.training_rms
    );
    Ok(())
}
