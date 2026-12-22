//! Native post-scan matching. Publish only verified, time-aligned depth.
use super::*;
use depthlab_stereo::{
    dense::{FULL, HALF},
    refinement::{self as r, Graph, Rate},
};
use std::{
    io::{BufWriter, Read, Seek, SeekFrom, Write},
    time::Instant,
};

fn window(csv: &str) -> Result<(String, Option<String>)> {
    let valid = inputs::poses(csv)?;
    let ids = valid.keys().copied().collect::<Vec<_>>();
    let group = ids
        .chunk_by(|a, b| b - a <= 160)
        .max_by_key(|g| (g.len(), std::cmp::Reverse(g[0])))
        .ok_or("No tracked views")?;
    if group.len() < 72 || group.len() * 10 < 6 * ids.len() {
        return Err("Too few connected tracked views".into());
    }
    if group.len() == ids.len() {
        return Ok((csv.to_owned(), None));
    }
    let (first, last) = (group[0], group[group.len() - 1]);
    let mut lines = csv.lines();
    let mut new = String::from(lines.next().ok_or("Empty pose file")?);
    new.push('\n');
    for row in lines {
        let mut v = row.split(',').collect::<Vec<_>>();
        let id = v[0].parse::<u32>()?;
        if id < first || id > last {
            v[3] = "control";
        }
        new.push_str(&v.join(","));
        new.push('\n');
    }
    Ok((
        new,
        Some(format!(
            "Partial detail from {} of {} tracked pairs (frames {first} to {last}). Standard includes the other tracked views.",
            group.len(),
            ids.len()
        )),
    ))
}

pub(super) fn rates(file: &Path) -> Result<Vec<Rate>> {
    fs::read_to_string(file)?
        .lines()
        .skip(1)
        .map(|r| {
            let v: Vec<_> = r.split(',').collect();
            if v.len() != 7 {
                return Err("Invalid gyro sample".into());
            }
            Ok(Rate {
                tick: v[0].parse()?,
                raw: [v[4].parse()?, v[5].parse()?, v[6].parse()?],
            })
        })
        .collect()
}

fn trace_corrections(
    dir: &Path,
    csv: &str,
    poses: &inputs::Poses,
    solution: &r::Solution,
) -> Result<()> {
    let mut out = BufWriter::new(File::create_new(dir.join("corrected.csv"))?);
    let mut rows = csv.lines();
    writeln!(out, "{}", rows.next().ok_or("Empty pose trace")?)?;
    for row in rows {
        let mut cols = row.split(',').collect::<Vec<_>>();
        let id = cols[0].parse::<u32>()?;
        if let Some(c) = poses.get(&id) {
            let pose = solution.apply(*c);
            let t = pose.translation.vector;
            let q = pose.rotation.quaternion();
            let fields = [t.x, t.y, t.z, q.i, q.j, q.k, q.w].map(|x| x.to_string());
            for (dest, src) in cols[6..13].iter_mut().zip(&fields) {
                *dest = src;
            }
            writeln!(out, "{}", cols.join(","))?;
        } else {
            writeln!(out, "{row}")?;
        }
    }
    out.flush()?;
    Ok(())
}

fn archive(
    dir: &Path,
    model: &depthlab_stereo::Model,
    solution: &r::Solution,
    check: &impl Fn() -> Result<()>,
) -> Result<()> {
    let poses = &solution.corrected;
    let mut maps = File::open(dir.join("matched.bin"))?;
    let mut rays = File::open(dir.join("capture.rays"))?;
    let mut out = BufWriter::new(File::create_new(dir.join("depth.vol"))?);
    let n = poses.len().min(400);
    out.write_all(b"DLVOL041")?;
    out.write_all(&(n as u32).to_le_bytes())?;
    out.write_all(&2u32.to_le_bytes())?;
    let mut frame = vec![0f32; FULL];
    let mut left = vec![0u8; HALF];
    for i in 0..n {
        check()?;
        let k = (i as f64 * (poses.len() - 1) as f64 / (n - 1) as f64).round_ties_even() as usize;
        maps.seek(SeekFrom::Start(
            16 + inputs::STRIDE * k as u64 + 8 + 4 * HALF as u64,
        ))?;
        maps.read_exact(bytemuck::cast_slice_mut(&mut frame))?;
        if frame.iter().any(|v| !(0.0..=700.).contains(v)) {
            return Err("Invalid depth measurement".into());
        }
        rays.seek(SeekFrom::Start(12 + (56 + HALF as u64) * k as u64 + 56))?;
        rays.read_exact(&mut left)?;
        out.write_all(bytemuck::cast_slice(&model.rectified_rows(poses[k].cast())))?;
        out.write_all(bytemuck::cast_slice(&frame))?;
        out.write_all(&left)?;
    }
    out.flush()?;
    Ok(())
}

pub(super) fn run(
    root: &Path,
    take: &Path,
    trace: &Path,
    dir: &Path,
    cancel: &AtomicBool,
    mut log: &File,
    warm: crate::precompute::Cache,
) -> Result<()> {
    let start = Instant::now();
    let check = || -> Result<()> {
        if cancel.load(Ordering::Acquire) {
            return Err("Detail cancelled".into());
        }
        Ok(())
    };
    let stage = |s: &str| -> Result<()> {
        check()?;
        writeln!(&*log, "{:.2}s   {s}", start.elapsed().as_secs_f64())?;
        fs::write(dir.join("stage.txt"), s)?;
        Ok(())
    };
    stage("2 Checking tracking and disk space")?;
    let csv = fs::read_to_string(trace)?;
    let count = csv.lines().skip(1).count();
    if count > 7200 {
        return Err("Long recording. Using bounded stereo reconstruction.".into());
    }
    let (csv, note) = window(&csv)?;
    let needed = (2u64 << 30) + count as u64 * 2_300_000;
    if depthlab_usb::session::free_space(dir)? < needed {
        return Err(format!("Color alignment needs {:.1} GB free", needed as f64 / 1e9).into());
    }
    let poses = inputs::poses(&csv)?;
    let path = dir.join("window.csv");
    File::create_new(&path)?.write_all(csv.as_bytes())?;
    if let Some(text) = note {
        fs::write(dir.join("partial.txt"), text)?;
    }
    stage("3 Matching calibrated stereo on the GPU")?;
    crate::observations::detail_inputs(
        root,
        take,
        &path,
        &dir.join("color"),
        &dir.join("capture.rays"),
        Some((&dir.join("matched.bin"), warm)),
        cancel,
    )?;
    stage("4 Matching color features across views")?;
    let (color, features) = inputs::color(dir, &poses, cancel)?;
    let links = r::associate(&features, false, &check)?;
    drop(features);
    let report = |name: &str, total: usize, links: &[r::Link]| -> Result<()> {
        let seen = r::coverage(total, links);
        let need = (total * 68).div_ceil(100);
        writeln!(
            &*log,
            "{name} support {seen}/{total}, need {need}. {} links, {} landmarks",
            links.len(),
            links.iter().map(|l| l.points.len()).sum::<usize>()
        )?;
        if seen < need {
            return Err(format!("Only {seen} of {total} {name} views linked. Need {need}.").into());
        }
        Ok(())
    };
    report("Color", color.len(), &links)?;
    let rgb = Graph {
        cameras: &color,
        links,
    };
    stage("5 Locating infrared surface features")?;
    let model = crate::depth::model(root)?;
    let data = inputs::infrared(&model, dir, &poses, cancel)?;
    stage("6 Linking overlapping infrared views")?;
    let links = r::associate(&data.features, true, &check)?;
    stage("7 Verifying depth and independent revisits")?;
    drop(data.features);
    report("Infrared", data.cameras.len(), &links)?;
    let ir = Graph {
        cameras: &data.cameras,
        links,
    };
    let first = ir.cameras[0].id.min(color[0].id);
    let last = ir.cameras.last().unwrap().id.max(color.last().unwrap().id);
    if first - poses.first_key_value().unwrap().0 > 160
        || poses.last_key_value().unwrap().0 - last > 160
    {
        return Err("Unsupported trajectory endpoint".into());
    }
    let imu = rates(&dir.join("color/motion.csv"))?;
    let mut aligning = false;
    let result = r::align(rgb, ir, &data.depth, &imu, &check, &mut |note| {
        let _ = writeln!(&*log, "{note}");
        if !aligning {
            let _ = stage("8 Aligning views with camera and gyro measurements");
            aligning = true;
        }
    })?;
    drop(data.depth);
    stage("9 Combining verified surface measurements")?;
    archive(dir, &model, &result, &check)?;
    if let Err(e) = trace_corrections(dir, &csv, &poses, &result) {
        writeln!(log, "Could not write alignment diagnostics. {e}")?;
    }
    writeln!(
        log,
        "Held-out median and p90 before/after (mm), color {:.4?}, IR {:.4?}",
        result.color_metrics, result.ir_metrics
    )?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    fn csv(groups: &[(u32, u32)]) -> String {
        let mut rows = String::from(
            "id,tick,points,status,support,rms,tx,ty,tz,qx,qy,qz,qw,imu_before,imu_after,take\n",
        );
        for &(start, count) in groups {
            for i in start..start + count {
                rows.push_str(&format!(
                    "{i},{},12000,ok,20,1,0,0,0,0,0,0,1,,,1\n",
                    250 * i
                ));
            }
        }
        rows
    }
    #[test]
    fn native_window_preserves_clock_and_tracked_selection() {
        let a = csv(&[(1, 72)]);
        assert_eq!(window(&a).unwrap(), (a, None));
        let (selected, note) = window(&csv(&[(1, 21), (300, 72)])).unwrap();
        assert!(note.unwrap().contains("72 of 93"));
        let poses = inputs::poses(&selected).unwrap();
        assert_eq!(poses.len(), 72);
        assert_eq!(poses[&300].tick, 75000);
        assert_eq!(selected.lines().count(), 94);
        for bad in [
            csv(&[]),
            csv(&[(10, 71)]),
            csv(&[(1, 78), (500, 78)]),
            csv(&[(10, 72), (52, 15)]),
        ] {
            assert!(window(&bad).is_err());
        }
    }
}
