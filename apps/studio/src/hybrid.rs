//! Offline marker map and pose refinement. Only measured poses enter the pose table.
use depthlab_stereo::{
    hybrid::{Hybrid, adjust},
    markers,
};
use depthlab_usb::{
    Result,
    session::{self, Event},
};
use std::{fs::File, io::Write, path::Path};
pub fn run(
    root: &Path,
    take: &Path,
    source: Option<&Path>,
    out: &Path,
    use_gyro: bool,
    marker_only: bool,
) -> Result<()> {
    let dest = out.with_extension("landmarks.csv");
    let trace = out.with_extension("tracking.csv");
    if out.extension().is_none_or(|e| e != "csv")
        || [out, &dest, &trace].iter().any(|p| p.exists())
        || out == dest
        || out == trace
    {
        return Err("choose fresh CSV stem".into());
    }
    let model = super::depth::model(root)?;
    let mut gyro = vec![];
    let mut frames = vec![];
    let mut pairs = super::live::Pairer::default();
    let csv = source
        .map(std::fs::read_to_string)
        .transpose()?
        .unwrap_or_default();
    let mut lines = csv.lines();
    let header=lines.next().unwrap_or("id,tick,points,status,support,rms,tx,ty,tz,qx,qy,qz,qw,imu_before,imu_after,take,texture_id,texture_dt_ticks");
    if !header.starts_with(
        "id,tick,points,status,support,rms,tx,ty,tz,qx,qy,qz,qw,imu_before,imu_after,take",
    ) {
        return Err("expected poses".into());
    }
    let audit = session::replay(File::open(take)?, |_, e| {
        match e {
            Event::Motion(m) => gyro.push((m.ticks, [m.axes[3], m.axes[4], m.axes[5]])),
            Event::Usb(f) => {
                if let Some(p) = pairs.accept(f)? {
                    let (id, t) = (p.left.id, p.left.tick);
                    let line = if source.is_some() {
                        lines.next().ok_or("missing pose")?.to_string()
                    } else {
                        format!("{id},{t},0,lost,0,,,,,,,,,,,1,,")
                    };
                    let pose = super::fine::row(&line, id, t)?;
                    let c: Vec<_> = line.split(',').map(str::to_owned).collect();
                    let geo = if let Some(pose) = pose {
                        let e = c[5].parse::<f32>()?;
                        if !e.is_finite() || e < 0. {
                            return Err("bad rms".into());
                        }
                        Some((pose, e))
                    } else {
                        None
                    };
                    let dots = if c[3] == "control" {
                        vec![]
                    } else {
                        markers::windowed(&model, &p.left.data, &p.right.data)
                    };
                    frames.push((t, c, geo, dots));
                }
            }
            Event::Jpeg { .. } => return Err("USB only".into()),
            _ => (),
        }
        Ok(())
    })?;
    audit.verify()?;
    if frames.is_empty()
        || lines.next().is_some()
        || audit.link.is_some_and(session::Link::rapid) != source.is_some()
    {
        return Err("Rapid requires its matching geometry CSV, ambient requires -".into());
    }
    if marker_only {
        if source.is_none() {
            return Err("Rapid geometry required".into());
        }
        let window = audit.mapping_start() as usize..audit.mapping_end() as usize;
        for (i, (_, c, geo, _)) in frames.iter_mut().enumerate() {
            *geo = None;
            c[3] = if window.contains(&i) && c[3] != "control" {
                "lost"
            } else {
                "control"
            }
            .into();
            c[4] = "0".into();
            for field in &mut c[5..13] {
                field.clear();
            }
        }
    }
    if !use_gyro {
        gyro.clear();
    }
    let mut state = Hybrid::default();
    let mut assist = depthlab_stereo::hybrid::Assist::default();
    let adaptive = source.is_some() && !marker_only;
    let mut views = vec![];
    let mut indices = vec![];
    let mut blocked = vec![];
    let mut log = String::from(
        "tick,dots,inliers,rms,geometry,gyro,prediction_only,recovered,conflict,px,py,pz,blocked,map_size\n",
    );
    let (mut gaps, mut hints, mut conflicts, mut recovered) = (0, 0, 0, 0);
    for (i, (tick, c, geo, dots)) in frames.iter().enumerate() {
        if c[3] == "control" {
            continue;
        }
        let usable = source.is_none() || c[2].parse::<usize>()? >= 4000;
        let f = if adaptive {
            let strength = c.get(18).and_then(|v| v.parse().ok()).unwrap_or(0.05);
            assist.update(
                *tick,
                if usable { dots } else { &[] },
                *geo,
                &gyro,
                strength,
            )
        } else {
            state.update(
                *tick,
                if usable { dots } else { &[] },
                *geo,
                &gyro,
                source.is_none() || marker_only,
            )
        };
        if f.blocked {
            blocked.push(i);
        }
        gaps += usize::from(f.prediction.is_some());
        hints += usize::from(f.used_gyro);
        conflicts += usize::from(f.conflict);
        recovered += usize::from(f.recovered && f.obs.is_some());
        let rot = f
            .prediction
            .map(|p| p.rotation.scaled_axis())
            .map(|v| format!("{},{},{}", v.x, v.y, v.z))
            .unwrap_or(",,".into());
        log += &format!(
            "{tick},{},{},{},{},{},{},{},{},{rot},{},{}\n",
            dots.len(),
            f.count,
            f.rms,
            geo.is_some(),
            f.used_gyro,
            f.prediction.is_some(),
            f.recovered,
            f.conflict,
            f.blocked,
            if adaptive {
                assist.map().len()
            } else {
                state.map().len()
            }
        );
        if let Some(obs) = f.obs {
            indices.push(i);
            views.push(obs);
        }
    }
    for i in blocked {
        let c = &mut frames[i].1;
        c[3] = "lost".into();
        c[4] = "0".into();
        for v in &mut c[5..13] {
            v.clear()
        }
    }
    let mut map = if adaptive { assist.map() } else { state.map() }.to_vec();
    println!(
        "{} frames, {} marker poses, gyro hints {hints}, prediction-only {gaps}, relocalized {recovered}, conflicts {conflicts}",
        frames.len(),
        views.len()
    );
    if let Some((updated, before, after)) = adjust(&map, &mut views) {
        map = updated;
        println!("landmarks {} fit RMS {before:.6} -> {after:.6}", map.len());
    }
    for (idx, obs) in indices.into_iter().zip(views) {
        let (_, c, geo, dots) = &mut frames[idx];
        if geo.is_none() {
            if source.is_some() && c[2].parse::<usize>()? < 4000 {
                continue;
            }
            if source.is_none() {
                c[2] = dots.len().to_string();
            }
            c[3] = "ok".into();
            c[4] = obs.matches.len().to_string();
            let e = obs
                .matches
                .iter()
                .map(|&(j, x)| (obs.pose * x + obs.pose.translation.vector - map[j]).norm_squared())
                .sum::<f32>();
            c[5] = (e / obs.matches.len() as f32).sqrt().to_string();
        }
        let t = obs.pose.translation.vector;
        let q = obs.pose.rotation.quaternion();
        for (a, x) in c[6..13].iter_mut().zip([t.x, t.y, t.z, q.i, q.j, q.k, q.w]) {
            *a = x.to_string();
        }
    }
    let mut landmarks = String::from("id,x,y,z\n");
    for (i, v) in map.iter().enumerate() {
        landmarks += &format!("{i},{},{},{}\n", v.x, v.y, v.z);
    }
    File::create_new(dest)?.write_all(landmarks.as_bytes())?;
    File::create_new(trace)?.write_all(log.as_bytes())?;
    let mut file = File::create_new(out)?;
    writeln!(file, "{header}")?;
    for (_, c, _, _) in frames {
        writeln!(file, "{}", c.join(","))?;
    }
    Ok(())
}
