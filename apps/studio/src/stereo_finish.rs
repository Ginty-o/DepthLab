//! Stereo-only finish. Start from the measured trajectory and a connected
//! set of mutually supported views. Correct small errors only after validation.
use crate::{dense, fine, live::Pairer};
use depthlab_stereo::{
    dense::{FULL, HALF},
    tracking::Pose,
    trajectory::depth::{DepthView, align, revisit_links, screen},
};
use depthlab_usb::{
    Result,
    session::{self, Event},
};
use nalgebra::{Matrix3, Vector3 as Vec3};
use std::{
    fs::{self, File},
    io::{BufWriter, Read, Seek, SeekFrom, Write},
    path::Path,
    sync::mpsc::sync_channel,
};

const STRIDE: u64 = 8 + 4 * (FULL + HALF) as u64;

struct View {
    rows: [f32; 12],
    rot: Matrix3<f32>,
    offset: Vec3<f32>,
    depth: Vec<f32>,
}
impl View {
    fn new(a: [f32; 12], depth: Vec<f32>) -> Result<Self> {
        let rot = Matrix3::from_row_slice(&[a[0], a[1], a[2], a[4], a[5], a[6], a[8], a[9], a[10]]);
        let offset = Vec3::new(a[3], a[7], a[11]);
        if !a.iter().all(|x| x.is_finite())
            || offset.norm() > 5000.
            || (rot.transpose() * rot - Matrix3::identity()).norm() > 1e-4
            || rot.determinant() < 0.999
            || depth.len() != HALF
            || depth
                .iter()
                .any(|&z| z != 0. && !(100.0..=700.0).contains(&z))
        {
            return Err("Invalid stereo view".into());
        }
        Ok(Self {
            rows: a,
            rot,
            offset,
            depth,
        })
    }
    fn supports(&self, other: &Self) -> bool {
        let mut seen = 0;
        let mut good = 0;
        let r = other.rot * self.rot.transpose();
        let t = other.offset - r * self.offset;
        // Same rectified half-pixel convention as the stereo tile census.
        for y in (5..627).step_by(8) {
            for x in (5..763).step_by(8) {
                let i = y * 768 + x;
                let z = self.depth[i];
                if z == 0.
                    || [i - 2, i + 2, i - 1536, i + 1536]
                        .iter()
                        .any(|&k| (self.depth[k] - z).abs() >= 2.)
                {
                    continue;
                }
                let q = r * Vec3::new(
                    (x as f32 - 383.75) * z / 660.,
                    (y as f32 - 315.75) * z / 660.,
                    z,
                ) + t;
                if q.z <= 0. {
                    continue;
                }
                let u = (q.x * 660. / q.z + 383.75).round() as i32;
                let v = (q.y * 660. / q.z + 315.75).round() as i32;
                if (0..768).contains(&u) && (0..632).contains(&v) {
                    let d = other.depth[(u + v * 768) as usize];
                    if d > 0. {
                        seen += 1;
                        good += usize::from((q.z - d).abs() < 1.6);
                    }
                }
            }
        }
        seen >= 65 && good * 100 >= seen * 55
    }
}

// A jump cannot be crossed just because two views are close in time. Test
// several local baselines and keep only one connected component.
fn connected(views: &[View], check: &impl Fn() -> Result<()>) -> Result<Vec<usize>> {
    let mut labels = (0..views.len()).collect::<Vec<_>>();
    let mut degree = vec![0; views.len()];
    for (i, v) in views.iter().enumerate() {
        for delta in [1, 2, 4, 10] {
            let Some(j) = i.checked_sub(delta) else {
                continue;
            };
            if v.supports(&views[j]) && views[j].supports(v) {
                degree[i] += 1;
                degree[j] += 1;
                let (a, b) = (labels[i], labels[j]);
                if a != b {
                    for label in &mut labels {
                        if *label == a {
                            *label = b;
                        }
                    }
                }
            }
        }
    }
    // Recover separated visits only with two independent, reciprocal links.
    if labels.windows(2).any(|pair| pair[0] != pair[1]) {
        let refs = views
            .iter()
            .map(|v| DepthView {
                rows: v.rows,
                depth: &v.depth,
            })
            .collect::<Vec<_>>();
        let mut witnesses = std::collections::BTreeMap::new();
        for (i, j) in revisit_links(&refs, check)? {
            if degree[i] < 2 || degree[j] < 2 || labels[i] == labels[j] {
                continue;
            }
            let (a, b) = if labels[i] < labels[j] {
                (i, j)
            } else {
                (j, i)
            };
            let (x, y) = *witnesses.entry((labels[a], labels[b])).or_insert((a, b));
            if x.abs_diff(a) >= 2 && y.abs_diff(b) >= 2 {
                let (to, from) = (labels[a], labels[b]);
                for label in &mut labels {
                    if *label == from {
                        *label = to;
                    }
                }
            }
        }
    }
    let mut groups = vec![vec![]; views.len()];
    for (i, &label) in labels.iter().enumerate() {
        if degree[i] >= 2 {
            groups[label].push(i);
        }
    }
    let group = groups.into_iter().max_by_key(Vec::len).unwrap_or_default();
    if group.len() < 6 {
        return Err("No connected group of six mutually supported depth views".into());
    }
    Ok(group)
}

// If the optional worker could not run, read just the optical pairs in Rust.
// Bound even a long take to 400 maps, sampling across accepted poses.
fn regenerate(
    model: &depthlab_stereo::Model,
    take: &Path,
    trace: &Path,
    dir: &Path,
    limit: Option<session::Prefix>,
    check: &impl Fn() -> Result<()>,
) -> Result<()> {
    let csv = fs::read_to_string(trace)?;
    let mut rows = csv.lines().skip(1);
    let count = rows
        .clone()
        .filter(|r| r.split(',').nth(3) == Some("ok"))
        .count();
    if count < 6 {
        return Err("Not enough accepted stereo observations".into());
    }
    let step = count.div_ceil(400).max((count / 6).min(12));
    let mut pairs = Pairer::default();
    let mut n = 0usize;
    let (tx, rx) = sync_channel(3);
    std::thread::scope(|scope| -> Result<()> {
        let worker = scope.spawn(move || {
            dense::stream(
                model,
                rx,
                &dir.join("stereo.rays"),
                &dir.join("stereo.bin"),
                Default::default(),
            )
            .map_err(|e| e.to_string())
        });
        let report = session::parallel_take(
            crate::interrupted::open_take(take, limit)?,
            limit,
            |_, ev| {
                if let Event::Usb(f) = ev
                    && let Some(pair) = pairs.accept(f)?
                {
                    check()?;
                    let Some(pose) = fine::row(
                        rows.next().ok_or("Missing pose")?,
                        pair.left.id,
                        pair.left.tick,
                    )?
                    else {
                        return Ok(());
                    };
                    if n.is_multiple_of(step) {
                        tx.send((pair, pose)).map_err(|_| "Stereo worker stopped")?;
                    }
                    n += 1;
                }
                Ok(())
            },
            |_| Ok(()),
        );
        drop(tx);
        worker.join().map_err(|_| "Stereo worker stopped")??;
        let r = report?;
        crate::interrupted::verify_take(&r, limit)?;
        if !r.link.is_some_and(session::Link::rapid) || rows.next().is_some() {
            return Err("Mismatched rapid recording".into());
        }
        Ok(())
    })
}
pub fn build(
    root: &Path,
    take: &Path,
    trace: &Path,
    dir: &Path,
    limit: Option<session::Prefix>,
    cached: bool,
    check: impl Fn() -> Result<()>,
) -> Result<String> {
    check()?;
    let model = crate::depth::model(root)?;
    if cached && (limit.is_some() || !dir.join("matched.ready").is_file()) {
        return Err("Expected a validated cache for a complete recording".into());
    }
    if !cached {
        fs::write(
            dir.join("stage.txt"),
            "3 Reading verified stereo pairs and matching depth",
        )?;
        regenerate(&model, take, trace, dir, limit, &check)?;
    }
    fs::write(
        dir.join("stage.txt"),
        "7 Checking infrared depth against tracked views",
    )?;
    let mut rays = File::open(dir.join(if cached {
        "capture.rays"
    } else {
        "stereo.rays"
    }))?;
    let mut maps = File::open(dir.join(if cached { "matched.bin" } else { "stereo.bin" }))?;
    let mut h = [0; 16];
    maps.read_exact(&mut h)?;
    let mut r = [0; 12];
    rays.read_exact(&mut r)?;
    let count = u32::from_le_bytes(h[8..12].try_into()?) as u64;
    if &r[..8] != b"DLPYRA01"
        || &h[..8] != b"DLMATCH1"
        || r[8..] != h[12..]
        || r[8..] != (model.baseline as f32).to_le_bytes()
        || !(6..=600).contains(&count)
        || maps.metadata()?.len() != 16 + STRIDE * count
        || rays.metadata()?.len() != 12 + (56 + HALF as u64) * count
    {
        return Err("Stereo input or calibration mismatch".into());
    }
    let csv = fs::read_to_string(trace)?;
    let mut rows = csv.lines().skip(1);
    let mut views = vec![];
    for i in 0..count {
        check()?;
        let mut a = [0; 8];
        let mut b = [0; 8];
        rays.read_exact(&mut a)?;
        maps.seek(SeekFrom::Start(16 + STRIDE * i))?;
        maps.read_exact(&mut b)?;
        if a != b {
            return Err("Stereo time mismatch".into());
        }
        let id = u32::from_le_bytes(a[..4].try_into()?);
        let tick = u32::from_le_bytes(a[4..].try_into()?);
        let row = rows
            .find(|r| r.split(',').next().and_then(|x| x.parse().ok()) == Some(id))
            .ok_or("Missing tracked view")?;
        let pose: Pose = fine::row(row, id, tick)?.ok_or("Untracked stereo view")?;
        let mut pose_rows = [0f32; 12];
        rays.read_exact(bytemuck::cast_slice_mut(&mut pose_rows))?;
        if pose_rows
            .iter()
            .zip(model.rectified_rows(pose))
            .any(|(&x, y)| (x - y).abs() > 1e-4)
        {
            return Err("Stereo pose mismatch".into());
        }
        rays.seek_relative(HALF as i64)?;
        let mut depth = vec![0f32; HALF];
        maps.read_exact(bytemuck::cast_slice_mut(&mut depth))?;
        views.push(View::new(pose_rows, depth)?);
    }
    let group = connected(&views, &check)?;
    let n = group.len().min(400);
    fs::write(
        dir.join("stage.txt"),
        "8 Checking agreement across revisited surfaces",
    )?;
    let selected: Vec<_> = (0..n)
        .map(|i| group[i * (group.len() - 1) / (n - 1)])
        .collect();
    let input: Vec<_> = selected
        .iter()
        .map(|&j| DepthView {
            rows: views[j].rows,
            depth: &views[j].depth,
        })
        .collect();
    let aligned = align(&input, &check)?;
    fs::write(
        dir.join("stage.txt"),
        "9 Combining supported infrared views",
    )?;
    let mut dest = BufWriter::new(File::create_new(dir.join(if cached {
        "checked.vol"
    } else {
        "stereo.vol"
    }))?);
    dest.write_all(b"DLVOL041")?;
    let mut luma = vec![0u8; HALF];
    let mut weak = 0usize;
    dest.write_all(&(n as u32).to_le_bytes())?;
    dest.write_all(&2u32.to_le_bytes())?;
    // Bound memory and preserve stream order regardless of worker scheduling.
    let batch = std::thread::available_parallelism().map_or(2, |v| v.get().clamp(1, 8));
    let mut frames = vec![vec![0f32; FULL]; batch.min(n)];
    let mut rejected = 0;
    let mut checked = 0;
    for first in (0..n).step_by(batch) {
        check()?;
        let frames = &mut frames[..batch.min(n - first)];
        for (offset, frame) in frames.iter_mut().enumerate() {
            let j = selected[first + offset];
            maps.seek(SeekFrom::Start(
                16 + STRIDE * j as u64 + 8 + 4 * HALF as u64,
            ))?;
            maps.read_exact(bytemuck::cast_slice_mut(frame))?;
            #[cfg(target_endian = "big")]
            frame
                .iter_mut()
                .for_each(|v| *v = f32::from_bits(v.to_bits().swap_bytes()));
        }
        std::thread::scope(|scope| -> Result<()> {
            let mut jobs = vec![];
            for (offset, frame) in frames.iter_mut().enumerate() {
                let refs = &input;
                let poses = &aligned.rows;
                jobs.push(scope.spawn(move || {
                    screen(frame, first + offset, refs, poses).map_err(|e| e.to_string())
                }));
            }
            for job in jobs {
                let (seen, outliers) =
                    job.join().map_err(|_| "Depth screening worker stopped")??;
                rejected += outliers;
                checked += seen;
            }
            Ok(())
        })?;
        for (offset, frame) in frames.iter_mut().enumerate() {
            dest.write_all(bytemuck::cast_slice(&aligned.rows[first + offset]))?;
            #[cfg(target_endian = "big")]
            frame
                .iter_mut()
                .for_each(|v| *v = f32::from_bits(v.to_bits().swap_bytes()));
            dest.write_all(bytemuck::cast_slice(frame))?;
            let j = selected[first + offset] as u64;
            rays.seek(SeekFrom::Start(12 + (56 + HALF as u64) * j + 56))?;
            rays.read_exact(&mut luma)?;
            weak += luma.iter().filter(|&&v| !(12..=230).contains(&v)).count();
            dest.write_all(&luma)?;
        }
    }
    dest.flush()?;
    let loops = aligned.revisits;
    let weak_pct = 100. * weak as f64 / (n * HALF) as f64;
    Ok(format!(
        "Stereo detail from {n} of {count} depth views, {loops} extra revisit links, {weak_pct:.1}% dark or clipped IR pixels. {}. Held-out agreement {:.3} to {:.3} mm over {} samples (capped mean). Rejected {rejected} of {checked} depth samples by visibility.",
        if aligned.applied {
            "Depth alignment applied"
        } else {
            "Tracked poses retained"
        },
        aligned.before,
        aligned.after,
        aligned.samples
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    fn plane(z: f32, t: f32) -> View {
        View::new(
            [1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1., t],
            vec![z; HALF],
        )
        .unwrap()
    }
    #[test]
    fn stereo_graph_keeps_only_mutually_confirmed_depth() {
        let mut views = vec![];
        for i in 0..8 {
            views.push(plane(300. + i as f32, i as f32));
        }
        views.push(plane(320., 0.));
        views.push(plane(0., 0.));
        assert_eq!(
            connected(&views, &|| Ok(())).unwrap(),
            (0..8).collect::<Vec<_>>()
        );
        assert!(connected(&views[..5], &|| Ok(())).is_err());
        assert!(!views[0].supports(&views[8]));
        assert!(!views[0].supports(&views[9]));
        assert!(View::new([0.; 12], vec![0.; HALF]).is_err());
    }
    #[test]
    fn two_inconsistent_components_do_not_fuse() {
        let views = (0..13)
            .map(|i| plane(if i < 6 { 295. } else { 320. }, 0.))
            .collect::<Vec<_>>();
        assert_eq!(
            connected(&views, &|| Ok(())).unwrap(),
            (6..13).collect::<Vec<_>>()
        );
    }
}
