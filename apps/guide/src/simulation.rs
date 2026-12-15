//! Rasterized targets exercise the real detector and all guidance stages without opening USB.
use super::*;
use std::sync::Arc;
pub fn run() -> Result<()> {
    raster(false, false)?;
    raster(true, false)?;
    raster(true, true)
}
fn raster(shadow: bool, partial: bool) -> Result<()> {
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
                if partial && [0, 6, 19, 33, 39, 2, 36].contains(&id) && id % 3 != k {
                    continue;
                }
                let v = v - f64::from(k != 2);
                let radius = if [11, 25, 27, 30].contains(&id) {
                    8.6
                } else {
                    4.8
                } * r.lenses[k][0]
                    / p[5];
                for y in ((v - radius - 1.) as usize)..((v + radius + 2.) as usize).min(h) {
                    for x in ((u - radius - 1.) as usize)..((u + radius + 2.) as usize).min(w) {
                        let d = (x as f64 - u)
                            .hypot((y as f64 - v) * if partial { 1.25 } else { 1. })
                            / radius;
                        if d <= 1. {
                            img[y * w + x] = if d < 0.59 { 10 * gain } else { 2 * gain };
                        }
                    }
                }
            }
            if shadow {
                // A two-stop lighting difference and high black level defeat
                // the fixed detector thresholds over part of the target.
                for row in img.chunks_mut(w) {
                    for (x, v) in row.iter_mut().enumerate() {
                        let light = 0.25 + 0.75 * x as f64 / w as f64;
                        *v = ((f64::from(*v) / f64::from(19 * gain) * 200. + 28.) * light) as u8;
                    }
                }
            }
            Arc::new(img)
        });
        let reading = feed::inspect(
            &r,
            &std::iter::repeat_n(planes, 2).collect(),
            Instant::now(),
        );
        if partial {
            if reading.pose.is_some() || reading.display.is_none() {
                return Err(format!("partial stage {i} must be preview-only").into());
            }
            continue;
        }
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
    if partial {
        println!("15 partial views tracked for display, zero accepted");
        return Ok(());
    }
    let candidate = fit::solve(&synthetic::seed(), &views)?;
    println!(
        "raster shadow={shadow} partial={partial} poses={} fit={:?}",
        views.len(),
        candidate.training_rms
    );
    Ok(())
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn moving_board_masks_and_replacement() {
        let rig = synthetic::reference();
        let mut g = Progress::default();
        let mut selection = quality::Selection::default();
        let mut frames = 0;
        for k in [0, 3, 1, 4, 2] {
            let [x, y] = angles(k);
            for step in 0usize..=25 {
                frames += 1;
                let z = if k % 2 == 0 {
                    310. + step as f64 * 5.
                } else {
                    435. - step as f64 * 5.
                };
                let p = [x.to_radians(), (y - 5.).to_radians(), 0., 15., 0., z];
                let mut v = rig.predict(p);
                for (c, points) in v.iter_mut().enumerate() {
                    for (id, point) in points.iter_mut().enumerate() {
                        if (id + step + c).is_multiple_of(8) && ![11, 25, 27, 30].contains(&id) {
                            *point = [f64::NAN; 2];
                        }
                    }
                }
                assert!(fit::locate(&rig, &v).is_err());
                let v = rig.predict(p);
                let fitted = fit::locate(&rig, &v).unwrap();
                let e = fit::rms(&rig, fitted, &v);
                assert!(e.iter().all(|&x| x < 0.001));
                if g.hint(fitted).is_none() {
                    g.saved.push(fitted);
                    selection.record(e, &v);
                } else {
                    selection.consider(&mut g, fitted, e, &v);
                }
            }
        }
        assert_eq!(frames, 130);
        assert_eq!(g.counts(), [3; 5]);
    }
}
