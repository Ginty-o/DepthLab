//! Offline native loop correction, given a complete measured trace and RGB-D matches.
use depthlab_stereo::{
    hybrid::V,
    tracking::{
        Pose,
        closure::{self, Edge},
    },
};
use depthlab_usb::Result;
use std::{
    collections::BTreeMap,
    fs::{self, File},
    io::{BufWriter, Write},
    path::Path,
};
fn trace_width(header: &str) -> Option<usize> {
    let suffix = header.strip_prefix(crate::live::TRACE_COLUMNS)?;
    match suffix {
        "" => Some(18),
        s if s.strip_prefix(',') == Some(crate::live::EVIDENCE_COLUMNS) => Some(31),
        _ => None,
    }
}

#[test]
fn accept_only_known_trajectory_schemas() {
    use crate::live::{EVIDENCE_COLUMNS, TRACE_COLUMNS};
    let extended = format!("{TRACE_COLUMNS},{EVIDENCE_COLUMNS}");
    for s in [TRACE_COLUMNS, extended.as_str()] {
        assert_eq!(trace_width(s), Some(s.split(',').count()));
    }
    assert_eq!(trace_width(&format!("{TRACE_COLUMNS},extra")), None);
    assert_eq!(trace_width(&extended.replace(",tx,ty,", ",ty,tx,")), None);
}

pub fn run(take: Option<&Path>, src: &Path, links: &Path, out: &Path) -> Result<()> {
    let trace = fs::read_to_string(src)?;
    let mut lines = trace.lines();
    let width = lines
        .next()
        .and_then(trace_width)
        .ok_or("expected replay trace")?;
    let mut poses = BTreeMap::new();
    let mut rows = vec![];
    let mut prev = None;
    for row in lines {
        let v: Vec<_> = row.split(',').collect();
        if v.len() != width
            || !matches!(v[5], "true" | "false")
            || v[10..17].iter().any(|s| s.is_empty() != v[10].is_empty())
        {
            return Err("bad pose record".into());
        }
        let id = v[0].parse::<u32>()?;
        let t = v[1].parse::<u32>()?;
        if prev.is_some_and(|(i, k)| id.checked_sub(1) != Some(i) || t <= k) {
            return Err("complete, monotonic trace required".into());
        }
        prev = Some((id, t));
        if !v[10].is_empty() {
            if v[5] != "true" || v[2].parse::<usize>()? < 4000 {
                return Err("invalid measurement".into());
            }
            let mut p = Pose::identity();
            p.translation.vector = V::new(v[10].parse()?, v[11].parse()?, v[12].parse()?);
            let q = [
                v[13].parse::<f32>()?,
                v[14].parse()?,
                v[15].parse()?,
                v[16].parse()?,
            ];
            if !(0.997..=1.003).contains(&q.iter().map(|x| x * x).sum::<f32>())
                || !p.translation.vector.iter().all(|v| v.is_finite())
            {
                return Err("bad pose".into());
            }
            p.rotation = depthlab_stereo::native::rotation(q);
            poses.insert((id, t), p);
        }
        rows.push((id, t, v[2], v[5]));
    }
    if rows.iter().any(|&(id, t, _, active)| {
        active == "true"
            && !poses.contains_key(&(id, t))
            && poses
                .first_key_value()
                .is_some_and(|((_, start), _)| t > *start)
    }) {
        return Err("interior or trailing tracking loss requires segmented replay".into());
    }
    let mut groups = BTreeMap::new();
    let link_text = fs::read_to_string(links)?;
    let mut links = link_text.lines();
    if links.next() != Some("i,j,ti,tj,px,py,pz,qx,qy,qz,rms") {
        return Err("unexpected link format".into());
    }
    for line in links {
        let v: Vec<_> = line.split(',').collect();
        if v.len() != 11 {
            return Err("bad link".into());
        }
        let (i, j, ti, tj) = (
            v[0].parse::<u32>()?,
            v[1].parse::<u32>()?,
            v[2].parse::<u32>()?,
            v[3].parse::<u32>()?,
        );
        let (Some(a), Some(b)) = (poses.get(&(i, ti)), poses.get(&(j, tj))) else {
            return Err("link and pose mismatch".into());
        };
        let pt = |k: usize| -> Result<V> {
            Ok(V::new(v[k].parse()?, v[k + 1].parse()?, v[k + 2].parse()?))
        };
        let pair = (
            *a * pt(7)? + a.translation.vector,
            *b * pt(4)? + b.translation.vector,
        );
        groups
            .entry((ti, tj))
            .or_insert_with(|| Edge {
                old: ti,
                new: tj,
                pairs: vec![],
            })
            .pairs
            .push(pair);
    }
    let edges: Vec<_> = groups.into_values().collect();
    println!("{} measured, {} links", poses.len(), edges.len());
    let mut increments = BTreeMap::new();
    if let Some(take) = take {
        use depthlab_usb::session::{self, Event};
        let mut gyro = Vec::new();
        let mut observed = Vec::new();
        let report = session::replay(File::open(take)?, |_, ev| {
            if let Event::Usb(f) = &ev
                && f.channel == 0
            {
                observed.push((f.id, f.ticks));
            }
            if let Event::Motion(m) = ev {
                gyro.push((m.ticks, [m.axes[3], m.axes[4], m.axes[5]]));
            }
            Ok(())
        })?;
        report.verify()?;
        if !observed.into_iter().eq(rows.iter().map(|r| (r.0, r.1))) {
            return Err("source capture does not match trace".into());
        }
        if gyro.windows(2).any(|w| w[0].0 >= w[1].0) {
            return Err("nonmonotonic gyro".into());
        }
        let mut zero = super::zero::Zero::default();
        for (k, &(_, t, _, active)) in rows.iter().take(35).enumerate() {
            if active == "true" {
                break;
            }
            zero.observe(k, t, &gyro);
        }
        let keys: std::collections::BTreeSet<_> =
            edges.iter().flat_map(|e| [e.old, e.new]).collect();
        let mut acc = V::zeros();
        let mut last = None;
        for pair in rows.windows(2) {
            let (i, t, _, _) = pair[0];
            let (j, u, _, _) = pair[1];
            if keys.contains(&t) {
                last = Some(t);
                acc = V::zeros();
            }
            let Some(a) = last else { continue };
            let (Some(b), Some(c), Some(spin)) = (
                poses.get(&(i, t)),
                poses.get(&(j, u)),
                zero.step(&gyro, t, u),
            ) else {
                last = None;
                continue;
            };
            acc += b.rotation * (V::from(spin) - (b.rotation.inverse() * c.rotation).scaled_axis());
            if keys.contains(&u) && u - a <= 8100 && acc.norm() < 1f32.to_radians() {
                increments.insert((a, u), acc);
            }
        }
        if increments.is_empty() {
            return Err("no continuous gyro support".into());
        }
        println!("{} supported inertial intervals", increments.len());
    }
    let solution = closure::solve_with_rates(&edges, &increments)
        .ok_or("insufficient validated improvement")?;
    println!(
        "{} revisits, check median {:.4} -> {:.4} mm",
        solution.loops, solution.before, solution.after
    );
    let mut f = BufWriter::new(File::create_new(out)?);
    writeln!(
        f,
        "id,tick,points,status,support,rms,tx,ty,tz,qx,qy,qz,qw,imu_before,imu_after,take"
    )?;
    for (i, t, n, active) in rows {
        let status = if active == "true" { "lost" } else { "control" };
        if let Some(p) = poses.get(&(i, t)) {
            let p = solution.at(t) * p;
            let v = p.translation.vector;
            let q = p.rotation.quaternion();
            writeln!(
                f,
                "{i},{t},{n},ok,,,{},{},{},{},{},{},{},,,1",
                v.x, v.y, v.z, q.i, q.j, q.k, q.w
            )?;
        } else {
            writeln!(f, "{i},{t},{n},{status},,,,,,,,,,,,1")?;
        }
    }
    f.flush()?;
    Ok(())
}
