//! Offline per-view measurements. No mesh, CAD model or exposure changes.
use depthlab_stereo::native::{Native, Region, basis};
use depthlab_usb::{
    Result,
    session::{self, Event},
};
use std::{
    fs::File,
    io::{BufWriter, Write},
    path::Path,
};

pub fn run(root: &Path, args: &[String]) -> Result<()> {
    let [take, poses, out, step, method, plane @ ..] = args else {
        return Err("expected TAKE POSES NEW.bin STRIDE METHOD CX CY CZ NX NY NZ".into());
    };
    let plane: [f32; 6] = plane
        .iter()
        .map(|a| a.parse())
        .collect::<std::result::Result<Vec<_>, _>>()?
        .try_into()
        .map_err(|_| "expected plane")?;
    let roi = basis(plane)?;
    let stride: usize = step.parse()?;
    if stride == 0 || !matches!(method.as_str(), "base" | "local") {
        return Err("expected positive stride and base or local".into());
    }
    let m = super::depth::model(root)?;
    let mut native = Native::new(
        &m,
        Region {
            min: [0.; 3],
            max: [4.; 3],
            pitch: 1.,
            budget_mib: 1,
            adaptive: false,
        },
    )?;
    if method == "local" {
        native.use_local()?;
    }
    let mut dst = BufWriter::new(File::create_new(out)?);
    dst.write_all(b"DLPOINT1")?;
    dst.write_all(&m.baseline.to_le_bytes())?;
    let text = std::fs::read_to_string(poses)?;
    let mut rows = text.lines().skip(1);
    let mut pairs = super::live::Pairer::default();
    let mut n = 0usize;
    session::replay(File::open(take)?, |_, e| {
        if let Event::Usb(f) = e
            && let Some(p) = pairs.accept(f)?
        {
            let line = rows.next().ok_or("missing pose")?;
            if let Some(pose) = super::fine::row(line, p.left.id, p.left.tick)? {
                n += 1;
                if !(n - 1usize).is_multiple_of(stride) {
                    return Ok(());
                }
                native.add(&m, &p.left.data, &p.right.data, pose)?;
                let (cloud, sigma) = native.inspect(&m)?;
                let points = m.local_samples(pose, roi, &cloud);
                let depth = m
                    .view(pose)
                    .project(roi.translation.vector.into())
                    .ok_or("ROI behind camera")?[2];
                for x in [p.left.id, p.left.tick, points.len() as u32] {
                    dst.write_all(&x.to_le_bytes())?
                }
                for x in [depth, sigma[1]] {
                    dst.write_all(&x.to_le_bytes())?
                }
                for point in points {
                    for x in point {
                        dst.write_all(&x.to_le_bytes())?
                    }
                }
            }
        }
        Ok(())
    })?
    .verify()?;
    if rows.next().is_some() || n == 0 {
        return Err("unmatched poses".into());
    }
    dst.flush()?;
    println!("{} views, baseline {} mm", native.frames, m.baseline);
    Ok(())
}

pub fn audit(root: &Path, take: &Path, poses: &Path, src: &Path, dst: &Path) -> Result<()> {
    if dst.exists()
        || dst.with_extension("csv").exists()
        || dst.with_extension("png").exists()
        || dst.extension().is_none_or(|x| x != "ply")
    {
        return Err("fresh PLY required".into());
    }
    let mut mesh = super::fair::read(src)?;
    let m = super::depth::model(root)?;
    let mut audit = depthlab_stereo::evidence::Audit::new(&mesh);
    let mut gpu = depthlab_stereo::gpu::Preview::detailed()?;
    let text = std::fs::read_to_string(poses)?;
    let mut rows = text.lines().skip(1);
    let mut pairs = super::live::Pairer::default();
    let mut n = 0usize;
    session::replay(File::open(take)?, |_, e| {
        if let Event::Usb(f) = e
            && let Some(p) = pairs.accept(f)?
        {
            let line = rows.next().ok_or("missing pose")?;
            if let Some(pose) = super::fine::row(line, p.left.id, p.left.tick)? {
                n += 1;
                if (n - 1).is_multiple_of(5) && audit.views() < 240 && audit.distinct(pose) {
                    audit.observe(
                        &m,
                        &mesh,
                        pose,
                        &gpu.compute(&m, &p.left.data, &p.right.data)?,
                    );
                }
            }
        }
        Ok(())
    })?
    .verify()?;
    if rows.next().is_some() || audit.views() < 3 {
        return Err("need matching poses and separated views".into());
    }
    let mut csv = BufWriter::new(File::create_new(dst.with_extension("csv"))?);
    writeln!(csv, "agree,free,hidden,ambiguous,conflict")?;
    for v in &audit.votes {
        writeln!(
            csv,
            "{},{},{},{},{}",
            v.agree,
            v.free,
            v.hidden,
            v.ambiguous,
            u8::from(v.conflict())
        )?
    }
    csv.flush()?;
    let total = mesh.faces.len();
    mesh.faces
        .retain(|face| face.iter().all(|&i| !audit.votes[i].conflict()));
    let mesh = mesh.components(Some(32));
    println!(
        "{} distinct views, {} conflicts, {}/{} faces",
        audit.views(),
        audit.votes.iter().filter(|v| v.conflict()).count(),
        mesh.faces.len(),
        total
    );
    mesh.save(dst)?;
    let mut scene = super::scan::render(mesh);
    scene.scanner_view(m.view(Default::default()));
    super::depth::save_image(&mut scene, &dst.with_extension("png"))?;
    Ok(())
}

pub fn repeat(root: &Path, src: &Path, first: usize) -> Result<()> {
    let m = super::depth::model(root)?;
    let mut pairs = vec![];
    for i in first..first.checked_add(7).ok_or("bad start")? {
        pairs.push(super::depth::planes(src, i)?)
    }
    let mut common = vec![true; 1536 * 1264];
    let mut results = vec![];
    for local in [false, true] {
        let mut n = Native::new(
            &m,
            Region {
                min: [0.; 3],
                max: [4.; 3],
                pitch: 1.,
                budget_mib: 1,
                adaptive: false,
            },
        )?;
        if local {
            n.use_local()?;
        }
        let mut sums = vec![(0u8, 0f64, 0f64, 0f32); common.len()];
        for (l, r) in &pairs {
            n.add(&m, l, r, Default::default())?;
            for (i, z, c) in n.rays(&m)? {
                let a = &mut sums[i];
                a.0 += 1;
                a.1 += f64::from(z);
                a.2 += f64::from(z).powi(2);
                a.3 += c;
            }
        }
        for (keep, s) in common.iter_mut().zip(&sums) {
            *keep &= s.0 == 7;
        }
        println!(
            "local {local}, complete rays {}",
            sums.iter().filter(|s| s.0 == 7).count()
        );
        results.push(sums)
    }
    for (solver, r) in results.iter().enumerate() {
        for (lo, hi) in [(0., 2.), (0., 0.65), (0.65, 0.85), (0.85, 2.)] {
            let mut e: Vec<_> = r
                .iter()
                .enumerate()
                .filter(|(i, _)| common[*i] && (lo..hi).contains(&(results[0][*i].3 / 7.)))
                .map(|(_, s)| ((s.2 - s.1 * s.1 / 7.).max(0.) / 6.).sqrt())
                .collect();
            e.sort_by(f64::total_cmp);
            let l = e.len();
            if l > 0 {
                println!(
                    "solver {solver} confidence {lo}..{hi} n {l} temporal SD median {:.5} p95 {:.5} under .05 {:.2}%",
                    e[l / 2],
                    e[95 * l / 100],
                    100. * e.partition_point(|v| *v <= 0.05) as f64 / l as f64
                );
            } else if lo == 0. && hi == 2. {
                return Err("no shared rays".into());
            }
        }
    }
    Ok(())
}

/// Replay the markerless, no-backlog preview cadence and retain distinct frame IDs.
/// The stream is complete only after a verified take and a zero-count terminator.
pub fn coverage(root: &Path, take: &Path, poses: &Path, out: &Path, far: f32) -> Result<()> {
    use depthlab_stereo::{
        gpu::Preview,
        tracking::{Coverage, rectified},
    };
    if !far.is_finite() || far <= 0. {
        return Err("expected positive far distance".into());
    }
    let model = super::depth::model(root)?;
    let mut gpu = Preview::with_slopes(true)?;
    let mut pairs = super::live::Pairer::default();
    let csv = std::fs::read_to_string(poses)?;
    let mut rows = csv.lines().skip(1);
    let mut dst = BufWriter::new(File::create_new(out)?);
    dst.write_all(b"DLCOVER1")?;
    let (mut accepted, mut views, mut count) = (0usize, 0usize, 0usize);
    let audit = session::replay(File::open(take)?, |_, e| {
        if let Event::Usb(f) = e
            && let Some(p) = pairs.accept(f)?
        {
            let line = rows.next().ok_or("missing row")?;
            if let Some(pose) = super::fine::row(line, p.left.id, p.left.tick)? {
                accepted += 1;
                if accepted != 1 && !accepted.is_multiple_of(3) {
                    return Ok(());
                }
                let planes = model.prepare(&p.left.data, &p.right.data)?;
                let points = gpu.borrowed(&model, &planes)?;
                let cloud = rectified(&model, &points);
                let v: Vec<_> = Coverage::samples(&model, pose, &cloud, far).collect();
                if !v.is_empty() {
                    for x in [p.left.id, p.left.tick, v.len() as u32] {
                        dst.write_all(&x.to_le_bytes())?;
                    }
                    views += 1;
                    count += v.len();
                    for x in v.into_iter().flatten() {
                        dst.write_all(&x.to_le_bytes())?;
                    }
                }
            }
        }
        Ok(())
    })?;
    audit.verify()?;
    if rows.next().is_some() || views == 0 || !audit.link.is_some_and(session::Link::rapid) {
        return Err("expected matching markerless Rapid recording".into());
    }
    dst.write_all(&[0; 12])?;
    dst.flush()?;
    println!("{views} views, {count} point observations");
    Ok(())
}

/// Exercise the live display worker on an immutable single-take trajectory.
pub fn points(root: &Path, take: &Path, poses: &Path, out: &Path, far: f32) -> Result<()> {
    use depthlab_stereo::{gpu::Preview, tracking::Coverage};
    if out.exists() || out.extension().is_none_or(|s| s != "ply") || !far.is_finite() || far <= 0. {
        return Err("expected new PLY and positive far distance".into());
    }
    let m = super::depth::model(root)?;
    let mut gpu = Preview::with_slopes(true)?;
    let mut pairs = super::live::Pairer::default();
    let csv = std::fs::read_to_string(poses)?;
    let mut rows = csv.lines().skip(1);
    let mut coverage = Coverage::default();
    let mut frame = 0usize;
    let mut points = Vec::new();
    let mut times = Vec::new();
    let audit = session::replay(File::open(take)?, |_, e| {
        if let Event::Usb(f) = e
            && let Some(p) = pairs.accept(f)?
        {
            let line = rows.next().ok_or("missing row")?;
            if let Some(pose) = super::fine::row(line, p.left.id, p.left.tick)? {
                frame += 1;
                if frame != 1 && !frame.is_multiple_of(3) {
                    return Ok(());
                }
                let planes = m.prepare(&p.left.data, &p.right.data)?;
                let pts = gpu.borrowed(&m, &planes)?;
                let start = std::time::Instant::now();
                points = coverage.observe(&m, pose, &pts, far);
                times.push(start.elapsed().as_micros());
            }
        }
        Ok(())
    })?;
    audit.verify()?;
    if rows.next().is_some() || points.is_empty() || !audit.link.is_some_and(session::Link::rapid) {
        return Err("need Rapid poses and usable samples".into());
    }
    times.sort_unstable();
    println!(
        "{} updates, {} points, slots {:?}, p50/p95/max us {}/{}/{}",
        times.len(),
        points.len(),
        coverage.sizes(),
        times[times.len() / 2],
        times[times.len() * 95 / 100],
        times[times.len() - 1]
    );
    depthlab_stereo::export(out, &points)?;
    Ok(())
}
