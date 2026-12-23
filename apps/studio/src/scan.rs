//! Replay only. Publish geometry after transport verification.
use depthlab_stereo::{
    Point,
    gpu::Preview,
    tracking::{Tracker, rectified},
    volume::Volume,
};
use depthlab_usb::{
    Result,
    recording::{self, Frame},
    session::{self, Event},
};
use std::{
    fs::File,
    io::{Read, Seek, Write},
    path::Path,
};
pub fn agrees(m: &depthlab_stereo::Model, pts: &[Point], more: &[Point]) -> bool {
    if !(2500..4000).contains(&pts.len()) || more.len() < 4000 {
        return false;
    }
    let mut grid = vec![0f32; depthlab_stereo::W * depthlab_stereo::H];
    for p in more {
        if let Some(i) = m.ray_index(p) {
            grid[i] = p.xyz[2];
        }
    }
    let agree = pts
        .iter()
        .filter(|p| {
            m.ray_index(p)
                .is_some_and(|i| (grid[i] - p.xyz[2]).abs() < 1.0)
        })
        .count();
    agree * 4 >= pts.len() * 3
}
pub fn build(root: &Path, path: &Path, out: &Path) -> Result<(String, super::viewport::Scene)> {
    let project = if path.extension().is_some_and(|e| e == "dlproj") {
        super::project::Project::load(path)?
    } else {
        let mut p = super::project::Project::default();
        p.add(path)?;
        p
    };
    reconstruct(root, &project, out, false)
}
#[cfg(test)]
pub fn build_project(
    root: &Path,
    project: &super::project::Project,
    out: &Path,
    progress: impl FnMut(usize, usize, usize) -> Result<()>,
) -> Result<(String, super::viewport::Scene, f32)> {
    build_prepared(root, project, out, None, progress)
}
pub fn build_prepared(
    root: &Path,
    project: &super::project::Project,
    out: &Path,
    mut prepared: Option<super::warm_standard::Prepared>,
    mut progress: impl FnMut(usize, usize, usize) -> Result<()>,
) -> Result<(String, super::viewport::Scene, f32)> {
    if let Some(src) = project.source_recipe.as_deref()
        && project.stereo_detail()
        && super::checkpoint::available(src)
        && let Some((scene, pitch)) =
            super::checkpoint::restore(root, src, out, &project.takes[0], || progress(0, 0, 0))?
    {
        return Ok((
            format!("Resumed verified standard mesh at {pitch} mm"),
            scene,
            pitch,
        ));
    }
    let mut retry = project.clone();
    let ((msg, scene), pitch) = super::standard::attempt(project.voxel, |pitch| {
        progress(1, 0, 0)?;
        retry.voxel = pitch;
        let mut run = |cache| {
            super::standard::stage(out, |staged| {
                replay_with_stages(root, &retry, staged, false, &[], cache, &mut progress)
            })
        };
        let cache = prepared
            .take()
            .filter(|_| retry.prefixes.is_empty() && retry.stereo_detail());
        match run(cache) {
            Err(e) if e.to_string() == super::warm_standard::MISMATCH => {
                crate::console::report!(
                    "Live inputs changed. Recomputing standard from the recording."
                );
                run(None)
            }
            other => other,
        }
    })?;
    let mut msg = msg.replace(
        &out.with_added_extension("building")
            .join(out.file_name().unwrap())
            .display()
            .to_string(),
        &out.display().to_string(),
    );
    if pitch != project.voxel {
        msg.push_str(&format!(
            " / Standard spacing increased to {pitch} mm after reaching the memory budget"
        ));
    }
    Ok((msg, scene, pitch))
}
pub fn reconstruct(
    root: &Path,
    project: &super::project::Project,
    out: &Path,
    include_preview: bool,
) -> Result<(String, super::viewport::Scene)> {
    replay_with_stages(root, project, out, include_preview, &[], None, |_, _, _| {
        Ok(())
    })
}

/// Export cumulative meshes at chosen elapsed times using a single, unchanged
/// markerless tracker and volume. No new sensor access or repeated fusion.
pub fn stages(root: &Path, recipe: &Path, out: &Path, seconds: &[String]) -> Result<()> {
    let project = super::project::Project::load(recipe)?;
    let times: Vec<u32> = seconds
        .iter()
        .map(|s| s.parse())
        .collect::<std::result::Result<_, _>>()?;
    if project.takes.len() != 1
        || project.layout.is_some()
        || project.hybrid
        || project.auto
        || times.is_empty()
        || times[0] == 0
        || times.last().is_some_and(|&t| t > u32::MAX / 10000)
        || times.windows(2).any(|a| a[0] >= a[1])
    {
        return Err(
            "Use a single markerless project and ascending positive checkpoint seconds".into(),
        );
    }
    for t in &times {
        if out.with_extension(format!("{t}s.ply")).exists() {
            return Err("choose a fresh checkpoint output stem".into());
        }
    }
    let (msg, _) = replay_with_stages(root, &project, out, false, &times, None, |_, _, _| Ok(()))?;
    crate::console::report!("{msg}");
    Ok(())
}

fn replay_with_stages(
    root: &Path,
    project: &super::project::Project,
    out: &Path,
    include_preview: bool,
    stages: &[u32],
    mut prepared: Option<super::warm_standard::Prepared>,
    mut progress: impl FnMut(usize, usize, usize) -> Result<()>,
) -> Result<(String, super::viewport::Scene)> {
    if out.extension().is_none_or(|x| x != "ply") {
        return Err("expected new .ply output".into());
    }
    for suffix in [
        "ply",
        "poses.csv",
        "room",
        "geometry.csv",
        "poses.landmarks.csv",
        "poses.tracking.csv",
        "consistent.ply",
        "consistent.png",
        "png",
        "largest.ply",
        "largest.png",
        "recovered.csv",
        "recovered.audit.csv",
    ] {
        if out.with_extension(suffix).exists() {
            return Err("choose a fresh output stem".into());
        }
    }
    let model = super::depth::model(root)?;
    let mut registration = project
        .room
        .then(|| depthlab_stereo::tracking::room::Registration::new(&model));
    let mut gpu = if project.room {
        Preview::room()?
    } else {
        Preview::detailed()?
    };
    let mut dwell_gpu = None;
    let mut skip_odd = false;
    let mut moving = super::room::moving::Moving::default();
    let mut pose_gpu = None;
    let mut tracker = Tracker::default();
    let mut map = Volume::new(project.voxel)?;
    let available = super::fair::free_ram();
    let mut station = super::room::Station::default();
    let mut room_finish = super::room::finish::Finish::new(project.room && stages.is_empty());
    map.reserve_for_extraction(available);
    let mut all = vec![];
    // Single-take assist can run the historical, tick-indexed refinement pass.
    // Across captures ticks can repeat. Fuse the navigator's accepted poses directly.
    let multi_assist = project.hybrid && (project.takes.len() > 1 || !project.prefixes.is_empty());
    let mut received = 0u64;
    let mut missing = 0u64;
    if project.takes.len() > 1 {
        map.continuous_replay();
        map.reserve_for_extraction(available);
    }
    if multi_assist {
        map.require_baseline();
    }
    let mut hybrid = false;
    let mut journal = super::trajectory::Journal::default();
    let mut constraints = std::collections::HashMap::new();
    for (part, path) in project.takes.iter().enumerate() {
        progress(part + 1, 0, 0)?;
        let limit = project.prefixes.get(path).copied();
        let open = || super::interrupted::open_take(path, limit);
        let verify = |audit: &session::Report| super::interrupted::verify_take(audit, limit);
        tracker.new_take();
        tracker.recovery = project.recovery;
        if multi_assist && part > 0 {
            journal.nav.new_take();
        }
        let mut gyro = Vec::new();
        let mut motion = Vec::new();
        let mut tilt = super::room::level::Tilt::default();
        let mut last = None;
        let mut zero = super::zero::Zero::default();
        let mut window = 0..usize::MAX;
        let exposure = depthlab_usb::exposure::Controls::default();
        {
            let mut src = open()?;
            let mut header = [0; 8];
            src.read_exact(&mut header)?;
            src.rewind()?;
            if &header == b"DLFR0002" {
                let audit = session::survey(src, limit, |_, ev| {
                    if let Event::Motion(m) = ev {
                        if project.room {
                            motion.push((m.ticks, m.axes));
                        }
                        gyro.push((m.ticks, [m.axes[3], m.axes[4], m.axes[5]]));
                    }
                    Ok(())
                })?;
                verify(&audit)?;
                zero.wifi_rate = (audit.link == Some(session::Link::WirelessScan))
                    .then_some(audit.wifi_profile.rate());
                tracker.set_wireless_rate(zero.wifi_rate.map(|r| r.hz()));
                received += audit.frames[1];
                missing += audit.missing[0];
                if audit.link.is_some_and(session::Link::rapid) {
                    if audit.seconds == 0 {
                        map.continuous_replay();
                        map.reserve_for_extraction(available);
                    }
                    hybrid = project.hybrid && !multi_assist;
                    let first = if include_preview {
                        35
                    } else {
                        audit.mapping_start()
                    };
                    window = first as usize..audit.mapping_end() as usize;
                }
                exposure.replay_history(audit.exposure_changes);
                if !project.gyro {
                    gyro.clear();
                }
            }
        }

        if let Some(&last) = stages.last()
            && (window.end == usize::MAX
                || window.len() as u64 <= u64::from(last) * u64::from(zero.rate().hz()))
        {
            return Err("Checkpoints must precede the end of a Rapid recording".into());
        }
        let mut first_tick = None;
        let mut next_stage = stages.iter().copied().peekable();
        let mut pairs = super::live::Pairer::default();
        let guarded = project.recovery == depthlab_stereo::tracking::Recovery::Guarded;
        pairs.rate = zero.rate();
        let cropped = zero.wifi_rate == Some(depthlab_usb::wifi::Rate::Hz25);
        let mut color_clock = depthlab_usb::wifi::ColorClock::default();
        let mut supplemental =
            (project.room && zero.wifi_rate.is_some()).then(super::room::rows::Rows::prepare);
        let sync_room = project.room && zero.wifi_rate.is_some();
        let crop_mask =
            (cropped && project.room).then(|| depthlab_stereo::crop::CropMask::new(&model));
        pairs.sync_room = sync_room;
        pairs.use_color = guarded || sync_room;
        let mut file = open()?;
        let mut magic = [0; 8];
        file.read_exact(&mut magic)?;
        file.rewind()?;
        let mut rows = vec![];
        let mut texture = Vec::new();
        let mut times = std::collections::HashMap::new();
        let mut gate = None;
        let mut dwell = super::room::Dwell::default();
        let mut temporal = depthlab_stereo::tracking::room::temporal::Temporal::default();
        let mut unlocked = super::room::Dwell::default();
        dwell.far.extended = project.extended();
        unlocked.far.extended = project.extended();
        let mut parallel = if !project.room
            && project.takes.len() == 1
            && stages.is_empty()
            && !hybrid
            && !multi_assist
            && project.layout.is_none()
            && window.start >= 35
        {
            if let Some(cache) = prepared.take() {
                let count = cache.len();
                gate = cache.begin(&model, project.far, &mut map);
                if gate.is_some() {
                    crate::console::report!("Checking {count} pre-integrated stereo pairs");
                }
            }
            let volume = std::mem::replace(&mut map, Volume::new(project.voxel)?);
            Some(super::rebuild::Worker::start(root, volume, project.far))
        } else {
            None
        };
        let guided = hybrid || multi_assist;
        let piped = parallel.is_some();
        let mut process = |p: super::live::Pair,
                           prepared: Option<super::rebuild::Prepared>|
         -> Result<()> {
            if (!guided || project.auto) && window.start >= 35 {
                zero.observe(rows.len(), p.left.tick, &gyro);
            }
            if rows.len().is_multiple_of(4) {
                progress(
                    part + 1,
                    rows.len().saturating_sub(window.start).min(window.len()),
                    if window.end == usize::MAX {
                        0
                    } else {
                        window.len()
                    },
                )?;
            }
            if !window.contains(&rows.len()) {
                rows.push((p.left.id, p.left.tick, 0, "control,0,,,,,,,,".to_string()));
                return Ok(());
            }
            if let Some(&t) = next_stage.peek() {
                let origin = *first_tick.get_or_insert(p.left.tick);
                if stage_due(origin, p.left.tick, t) {
                    let stage = map.mesh(&model).without_collapsed_faces();
                    let target = out.with_extension(format!("{t}s.ply"));
                    stage.save(&target)?;
                    crate::console::report!(
                        "{}s: {} tracked, {} lost, {} triangles, {}",
                        t,
                        tracker.accepted,
                        tracker.lost,
                        stage.faces.len(),
                        target.display()
                    );
                    next_stage.next();
                }
            }
            let (planes, seed) = if let Some((planes, seed)) = prepared {
                (planes, Some(seed))
            } else {
                let mut images = model.prepare(&p.left.data, &p.right.data)?;
                if let Some(mask) = &crop_mask {
                    mask.apply(&mut images);
                }
                (images, None)
            };
            // Match the live Rapid pose solver. Reserve detailed stereo for fusion.
            let live_depth = !project.room
                && project.layout.is_none()
                && (!guided || project.auto)
                && window.start >= 35;
            let mut pts = if let Some(points) = seed {
                points
            } else if live_depth {
                if pose_gpu.is_none() {
                    pose_gpu = Some(Preview::with_slopes(true)?);
                }
                pose_gpu.as_mut().unwrap().borrowed(&model, &planes)?
            } else {
                gpu.borrowed(&model, &planes)?
            };
            let strong = pts.len() >= 6000;
            if let Some(rows) = &mut supplemental {
                rows.sample(&model, &planes, &mut pts);
            }
            if live_depth && !guided && (2500..4000).contains(&pts.len()) {
                let more = gpu.borrowed(&model, &planes)?;
                if agrees(&model, &pts, &more) {
                    pts = more;
                }
            }
            if exposure.changed_at(rows.len()) {
                tracker.exposure_change();
                temporal.reset();
            }
            let mut row = "weak,0,,,,,,,,".to_string();
            if depthlab_stereo::tracking::room::enough_rays(
                pts.len(),
                supplemental.is_some(),
                tracker.accepted > 0,
                cropped,
            ) {
                let cloud = rectified(&model, &pts);
                let t = p.left.tick;
                let from = last.replace(t);
                let fix = if let Some(layout) = &project.layout {
                    let dots = depthlab_stereo::markers::rapid(&model, &p.left.data, &p.right.data);
                    layout.solve(&dots, &mut tracker)
                } else if guided && (!project.auto || journal.nav.assist.locked()) {
                    let rotation = from.map_or([0.; 3], |start| {
                        if journal.nav.assist.map().is_empty() {
                            gyro_step(&gyro, start, t, zero.rate())
                        } else {
                            depthlab_stereo::hybrid::rotation(&gyro, start, t)
                                .map(Into::into)
                                .unwrap_or_default()
                        }
                    });
                    tracker.guided(&cloud, None, rotation)
                } else {
                    let spin = from.and_then(|start| zero.step(&gyro, start, t));
                    let spin = if sync_room {
                        tilt.correct(t, spin, &motion)
                    } else {
                        spin
                    };
                    if guarded {
                        let observation = depthlab_stereo::tracking::Observation {
                            tick: t,
                            model: &model,
                            points: &pts,
                            cloud: &cloud,
                            images: &planes,
                            spin,
                            color: p.color.as_ref().map(|(t, y)| (*t, y.as_slice())),
                        };
                        if let Some(registration) = &mut registration {
                            registration.up = tilt.gravity;
                            let result = registration.register(&mut tracker, observation);
                            tilt.observe(t, result.as_ref().map(|f| f.pose));
                            result
                        } else {
                            tracker.verified(observation)
                        }
                    } else {
                        tracker.natural(&cloud, &planes, model.baseline as f32, spin)
                    }
                };
                row = fix
                    .as_ref()
                    .map_or_else(|| "lost,0,,,,,,,,".into(), super::trajectory::row);
                let pose = if guided {
                    if hybrid {
                        constraints.insert(t, tracker.constraint().0);
                    }
                    let sample = depthlab_stereo::hybrid::bridge::Sample {
                        tick: t,
                        geo: fix.as_ref().map(|f| (f.pose, f.rms)),
                        anchor: None,
                        dots: depthlab_stereo::markers::rapid(&model, &p.left.data, &p.right.data),
                        extra: depthlab_stereo::markers::oblique(
                            &model,
                            &p.left.data,
                            &p.right.data,
                        ),
                    };
                    let (n, g) = (sample.dots.len(), fix.is_some());
                    let (accepted, e) = journal.nav.step(
                        &mut tracker,
                        &cloud,
                        sample,
                        &gyro,
                        fix,
                        (&planes, model.baseline as f32),
                    );
                    if hybrid {
                        journal.record(t, n, g, e, accepted);
                        None
                    } else {
                        row = accepted
                            .as_ref()
                            .map_or_else(|| "lost,0,,,,,,,,".into(), super::trajectory::row);
                        accepted
                    }
                } else {
                    fix
                };
                if let Some(fix) = pose {
                    if let Some(worker) = &mut parallel {
                        let reused = if let Some(gate) = &mut gate {
                            gate.reuse(p.left.id, p.left.tick, fix.pose, &planes)?
                        } else {
                            false
                        };
                        if !reused {
                            worker.send(fix.pose, planes)?;
                        }
                    } else {
                        let extra = if project.room && project.extended() && room_finish.enabled() {
                            moving.sample(&model, &planes, rows.len())
                        } else {
                            vec![]
                        };
                        // This raster joins reconstruction only. Do not send its
                        // rays to the local, visual or plane optimizers.
                        let added = if let Some(rows) = &mut supplemental
                            && !cropped
                            && strong
                            && room_finish.collect_rows()
                        {
                            let end = pts.len();
                            rows.complete(&model, &planes, &mut pts);
                            rectified(&model, &pts[end..])
                        } else {
                            vec![]
                        };
                        let weak = if sync_room && !cropped && room_finish.enabled() {
                            rectified(
                                &model,
                                &temporal.update(&model, p.left.id, fix.pose, &planes),
                            )
                        } else {
                            vec![]
                        };
                        let cloud = if live_depth {
                            rectified(&model, &gpu.borrowed(&model, &planes)?)
                        } else if project.room
                            && let Some(mean) = dwell.push(p.left.id, fix.pose, planes)?
                        {
                            // A verified stop provides time to sample both row sets.
                            // Feed one cloud to the volume, never an extra pose or vote.
                            let mut burst = rectified(&model, &gpu.borrowed(&model, &mean)?);
                            if !skip_odd {
                                let extra = (|| -> Result<_> {
                                    if dwell_gpu.is_none() {
                                        dwell_gpu = Some(Preview::room_interleaved()?);
                                    }
                                    dwell_gpu.as_mut().unwrap().borrowed(&model, &mean)
                                })();
                                match extra {
                                    Ok(points) => burst.extend(rectified(&model, &points)),
                                    Err(e) => {
                                        skip_odd = true;
                                        crate::console::report!(
                                            "Room supplemental rows unavailable: {e}"
                                        );
                                    }
                                }
                            }
                            if burst.len() > cloud.len() {
                                burst
                            } else {
                                cloud
                            }
                        } else {
                            cloud
                        };
                        let filtered: Vec<_> = cloud
                            .into_iter()
                            .filter(|p| {
                                p.z <= if project.room {
                                    super::room::FAR
                                } else {
                                    project.far
                                }
                            })
                            .collect();
                        if room_finish.enabled() {
                            let up = super::room::finish::accel(&motion, t);
                            room_finish.push(
                                &mut map,
                                (part, rows.len()),
                                fix,
                                filtered,
                                up,
                                super::room::finish::Extra {
                                    far: dwell.far.take(&model),
                                    moving: extra,
                                    weak,
                                    rows: added,
                                },
                            )?;
                        } else {
                            map.integrate(fix.pose, &filtered)?;
                        }
                    }
                } else if project.extended() {
                    unlocked.without_lock(&model, p.left.id, planes)?;
                }
            } else {
                if project.extended() {
                    unlocked.without_lock(&model, p.left.id, planes)?;
                }
                if tracker.accepted > 0 && project.layout.is_none() {
                    row = "lost,0,,,,,,,,".into();
                    if !guided || project.auto {
                        let spin = last.and_then(|t| zero.step(&gyro, t, p.left.tick));
                        if tracker.recovery.enabled() && live_depth && pts.len() >= 2500 {
                            tracker.sparse_hint(&rectified(&model, &pts), spin);
                        } else if let Some(r) = &mut registration {
                            r.missing(&mut tracker, p.left.tick, spin);
                        } else {
                            tracker.missing(spin);
                        }
                        last = Some(p.left.tick);
                    } else {
                        tracker.update(&[]);
                        last = None;
                    }
                }
            }
            rows.push((p.left.id, p.left.tick, pts.len(), row));
            Ok(())
        };
        let mut accept = |f: Frame<'_>| -> Result<()> {
            if !sync_room && cropped && f.channel == 2 && !color_clock.due(f.ticks) {
                return Ok(());
            }
            if let Some(pair) = pairs.accept(f)? {
                process(pair, None)?;
            }
            Ok(())
        };
        match &magic {
            b"DLFR0001" => {
                let r = recording::replay(file, accept)?;
                if r.missing != [0; 3] || r.repeats_or_resets != [0; 3] || r.queue_drops != [0; 3] {
                    return Err("frame sequence incomplete".into());
                }
            }
            b"DLFR0002" => {
                let index = |i: session::Index| {
                    if i.channel == 2 {
                        texture.push((i.id, i.ticks));
                    }
                    if i.channel == 0 {
                        times.insert((i.id, i.ticks), i.bracket);
                    }
                    Ok(())
                };
                let r = if piped {
                    super::rebuild::decode(
                        file,
                        limit,
                        &model,
                        window.clone(),
                        guarded,
                        process,
                        index,
                    )?
                } else {
                    let report = session::parallel_take(
                        file,
                        limit,
                        |_, e| match e {
                            Event::Usb(f) => accept(f),
                            Event::Jpeg { .. } => Err("native USB required".into()),
                            _ => Ok(()),
                        },
                        index,
                    )?;
                    if let Some(pair) = pairs.pending.take() {
                        process(pair, None)?;
                    }
                    report
                };
                crate::console::report!("{r:?}");
                verify(&r)?;
            }
            _ => return Err("expected DLFR".into()),
        }
        if let Some(checked) = gate {
            checked.complete()?;
        }
        if let Some(mut worker) = parallel {
            map = worker.finish()?;
        }
        if next_stage.peek().is_some() {
            return Err("Checkpoint outside accepted time span".into());
        }
        if project.room {
            crate::console::report!("Room dwell stacks {}", dwell.count);
        }
        station.consider(dwell.far.best);
        station.consider(unlocked.far.best);
        if project.room && !rows.iter().any(|(_, _, _, row)| row.starts_with("ok,")) {
            if project.takes.len() == 1 && !station.points.is_empty() && stages.is_empty() {
                return station.publish(out);
            }
            return Err("Room could not lock. Start near a corner with the floor and nearby objects visible. Recording retained.".into());
        }
        if !hybrid && !rows.iter().any(|(_, _, _, row)| row.starts_with("ok,")) {
            return Err(format!("Take {} could not lock to the map. Start with overlap from the previous pass. Your recordings are saved.", part + 1).into());
        }
        if temporal.measured > 0 {
            crate::console::report!(
                "Room temporal IR {} matched, {} corroborated, {} stacks",
                temporal.measured,
                temporal.confirmed,
                temporal.stationary
            );
        }
        all.push((rows, times, texture));
    }
    if all.len() == 1
        && let Some(reg) = registration.as_mut()
    {
        room_finish.adjust_path(|i| all[0].0[i].1, reg);
    }
    room_finish.integrate(
        &mut map,
        |part, i, f| all[part].0[i].3 = super::trajectory::row(f),
        |n, total| progress(0, n, total),
    )?;
    progress(0, 0, 0)?;
    let poses = out.with_extension("poses.csv");
    let raw = if hybrid {
        out.with_extension("geometry.csv")
    } else {
        poses.clone()
    };
    let mut csv = File::create_new(&raw)?;
    writeln!(
        csv,
        "id,tick,points,status,support,rms,tx,ty,tz,qx,qy,qz,qw,imu_before,imu_after,take,texture_id,texture_dt_ticks{}",
        if hybrid { ",constraint" } else { "" }
    )?;
    let mut total = 0;
    for (part, (rows, times, texture)) in all.iter().enumerate() {
        total += rows.len();
        for (id, tick, n, row) in rows {
            let bracket = times
                .get(&(*id, *tick))
                .copied()
                .flatten()
                .map_or(",".into(), |(a, b)| format!("{a},{b}"));
            let color =
                texture_at(texture, *tick).map_or(",".into(), |(id, dt)| format!("{id},{dt}"));
            let extra = if hybrid {
                format!(",{}", constraints.get(tick).unwrap_or(&0.))
            } else {
                String::new()
            };
            writeln!(
                csv,
                "{id},{tick},{n},{row},{bracket},{},{color}{extra}",
                part + 1
            )?;
        }
    }
    drop(csv);
    if multi_assist {
        journal.save_markers(&poses)?;
    }
    if multi_assist || project.recovery == depthlab_stereo::tracking::Recovery::Guarded {
        tracker.accepted = all
            .iter()
            .flat_map(|t| &t.0)
            .filter(|r| r.3.starts_with("ok,"))
            .count();
        tracker.lost = all
            .iter()
            .flat_map(|t| &t.0)
            .filter(|r| r.3.starts_with("lost,") || r.3.starts_with("weak,"))
            .count();
    }
    if hybrid {
        let take = &project.takes[0];
        journal.save(&raw, &poses)?;
        let recovered = out.with_extension("recovered.csv");
        let anchors = std::fs::read_to_string(&poses)?;
        let text = if project.gyro
            && anchors.lines().any(|r| r.split(',').nth(3) == Some("lost"))
            && std::fs::read_to_string(poses.with_extension("landmarks.csv"))?
                .lines()
                .count()
                >= 6
        {
            super::recover::run(root, take, &poses, &recovered)?;
            std::fs::read_to_string(&recovered)?
        } else {
            anchors
        };
        {
            let (rebuilt, accepted) = reintegrate(
                take,
                &text,
                &model,
                &mut gpu,
                project.voxel,
                project.far,
                Mode::Consistent,
            )?;
            map = rebuilt;
            if accepted > total {
                return Err("hybrid pose count mismatch".into());
            }
            tracker.lost = text
                .lines()
                .filter(|r| matches!(r.split(',').nth(3), Some("lost" | "weak")))
                .count();
            tracker.accepted = accepted;
        }
    }
    crate::console::report!(
        "model updates {} gyro seeds {} recoveries {} offset {} bridged {}",
        tracker.model_updates,
        tracker.predictions,
        tracker.relocalizations,
        tracker.offset_recoveries,
        tracker.bridged
    );
    if hybrid || multi_assist {
        let clean = map
            .replay_mesh(Some(&model), super::fair::free_ram())?
            .without_collapsed_faces();
        if !clean.faces.is_empty() {
            clean.save(&out.with_extension("consistent.ply"))?;
            let mut scene = render(clean);
            scene.scanner_view(model.view(depthlab_stereo::tracking::Pose::identity()));
            super::depth::save_image(&mut scene, &out.with_extension("consistent.png"))?;
        }
        map.include_all_views();
    }
    crate::console::report!("final volume blocks {}", map.block_count());
    let mesh = map
        .replay_mesh(
            project.layout.is_none().then_some(&model),
            super::fair::free_ram(),
        )?
        .without_collapsed_faces();
    drop(map);
    if !super::fair::fits(mesh.vertices.len(), mesh.faces.len()) {
        return Err("standard exceeds the viewer limit".into());
    }
    if project.room && mesh.faces.is_empty() {
        if project.takes.len() == 1 && !station.points.is_empty() && stages.is_empty() {
            return station.publish(out);
        }
        return Err("Insufficient repeated room depth. Move closer and hold at a corner. Recording retained.".into());
    }
    if project.layout.is_some() && mesh.faces.is_empty() {
        return Err(
            "No surface supported by fixed markers. Keep at least five markers visible.".into(),
        );
    }
    let mut mesh = mesh;
    let mut support = room_finish.detail(&mut mesh, &model, project.voxel);
    // Large maps can skip the detail pass. No vertex support is claimed
    // then, but the independently measured station is still available.
    if support.is_empty() && project.extended() && stages.is_empty() {
        support.resize(mesh.vertices.len(), 0);
    }
    let mut msg = format!(
        "{} tracked / {} lost / {} excluded · {} triangles · {}",
        tracker.accepted,
        tracker.lost,
        total - tracker.accepted - tracker.lost,
        mesh.faces.len(),
        out.display()
    );

    if !project.prefixes.is_empty() && mesh.faces.is_empty() {
        return Err("No supported surface in the recovered interval. Original kept.".into());
    }
    super::layers::publish(&mesh, out)?;
    if !support.is_empty()
        && let Err(e) = room_finish.save(
            out,
            &model,
            &support,
            project.extended().then_some(station.points),
        )
    {
        msg.push_str(&format!(" / Room overlays unavailable. {e}"));
    }
    drop(room_finish);
    let largest = mesh.largest();
    if let Err(e) = largest
        .save(&out.with_extension("largest.ply"))
        .and_then(|_| {
            super::depth::save_image(&mut render(largest), &out.with_extension("largest.png"))
        })
    {
        msg.push_str(&format!(" / Largest component preview unavailable. {e}"));
    }
    let mut scene = render(mesh);
    if project.layout.is_none() {
        scene.scanner_view(model.view(depthlab_stereo::tracking::Pose::identity()));
    }
    if let Err(e) = super::depth::save_image(&mut scene, &out.with_extension("png")) {
        msg.push_str(&format!(" / Thumbnail unavailable. {e}"));
    }
    if received > 0 {
        let mapped = all
            .iter()
            .flat_map(|t| &t.0)
            .filter(|r| r.3.starts_with("ok,"))
            .count();
        let rejected = all
            .iter()
            .flat_map(|t| &t.0)
            .filter(|r| r.3.starts_with("lost,") || r.3.starts_with("weak,"))
            .count();
        let health = format!(
            "{}   /   {received} pairs   /   {missing} missing   /   {mapped} of {} tracked   /   {} mm standard",
            if project.prefixes.is_empty() {
                "Recording verified"
            } else {
                "Interrupted"
            },
            mapped + rejected,
            project.voxel
        );
        if let Ok(mut f) = File::create_new(out.with_extension("health.txt")) {
            let _ = writeln!(f, "{health}");
        }
    }
    Ok((msg, scene))
}
pub(super) fn render(mesh: depthlab_stereo::tracking::Mesh) -> super::viewport::Scene {
    // Area-weighted normals affect only shading, never exported geometry.
    let mut normals: Vec<_> = mesh.vertices.iter().map(|p| p * 0.).collect();
    for &[i, j, k] in &mesh.faces {
        let n = (mesh.vertices[j] - mesh.vertices[i]).cross(&(mesh.vertices[k] - mesh.vertices[i]));
        for v in [i, j, k] {
            normals[v] += n;
        }
    }
    let mut scene = super::viewport::Scene::new(
        mesh.vertices
            .into_iter()
            .map(|v| Point {
                xyz: v.into(),
                intensity: 180,
                confidence: 1.,
            })
            .collect(),
    );
    scene.normals = normals
        .into_iter()
        .map(|n| n.try_normalize(1e-8).unwrap_or_default().into())
        .collect();
    scene.faces = mesh.faces;
    scene.surface_mode();
    scene
}

/// Camera-frame rotation guess from gyro channels. Reject incomplete intervals.
pub fn gyro_step(
    gyro: &[(u32, [i16; 3])],
    start: u32,
    end: u32,
    rate: depthlab_usb::wifi::Rate,
) -> [f32; 3] {
    let dt = end.wrapping_sub(start);
    if !rate.matches(dt) {
        return [0.; 3];
    }
    let mut n = 0;
    let mut sum = [0.; 3];
    let mut prev = None;
    let first = gyro.partition_point(|(t, _)| (t.wrapping_sub(start) as i32) < 0);
    for &(t, v) in &gyro[first..] {
        if t.wrapping_sub(start) >= dt {
            break;
        }
        if let Some(p) = prev
            && !matches!(t.wrapping_sub(p), 12 | 13)
        {
            return [0.; 3];
        }
        prev = Some(t);
        for i in 0..3 {
            sum[i] += v[i] as f32
        }
        n += 1;
    }
    if u32::abs_diff(n, (dt * 2 + 12) / 25) > 1 {
        return [0.; 3];
    }
    let scale = 0.00013335648 * dt as f32 / 10000. / n as f32;
    [-sum[1] * scale, sum[0] * scale, 0.]
}
#[test]
fn gyro_gap_ignored() {
    let mut g: Vec<_> = (0..20).map(|n| (n * 25 / 2, [1000, -500, 400])).collect();
    let [x, y, z] = gyro_step(&g, 0, 250, depthlab_usb::wifi::Rate::Hz40);
    assert!((y - 0.003334).abs() < 0.00001 && x == y * 0.5 && z == 0.);
    assert_eq!(
        gyro_step(&g, 0, 500, depthlab_usb::wifi::Rate::Hz40),
        [0.; 3]
    );
    let mut slow: Vec<_> = (0..40).map(|n| (n * 25 / 2, [1000, -500, 400])).collect();
    for (rate, dt) in [
        (depthlab_usb::wifi::Rate::Hz25, 400),
        (depthlab_usb::wifi::Rate::Hz30, 333),
    ] {
        assert!((gyro_step(&slow, 0, dt, rate)[1] - y * dt as f32 / 250.).abs() < 0.00001);
        assert_eq!(gyro_step(&slow, 0, 2 * dt, rate), [0.; 3]);
    }
    let [_, half_rate, _] = gyro_step(&slow, 0, 500, depthlab_usb::wifi::Rate::Hz20);
    assert!((half_rate - 2. * y).abs() < 1e-6);
    slow.remove(5);
    assert_eq!(
        gyro_step(&slow, 0, 500, depthlab_usb::wifi::Rate::Hz20),
        [0.; 3]
    );
    g.remove(4);
    assert_eq!(
        gyro_step(&g, 0, 250, depthlab_usb::wifi::Rate::Hz40),
        [0.; 3]
    );
}

// Associate only within half a stereo interval. Never carry stale texture forward.
fn texture_at(frames: &[(u32, u32)], tick: u32) -> Option<(u32, i32)> {
    let i = frames.partition_point(|(_, t)| (t.wrapping_sub(tick) as i32) < 0);
    frames[i.saturating_sub(1)..(i + 1).min(frames.len())]
        .iter()
        .map(|&(id, t)| (id, t.wrapping_sub(tick) as i32))
        .filter(|(_, dt)| dt.unsigned_abs() < 125)
        .min_by_key(|(_, dt)| dt.unsigned_abs())
}
#[test]
fn texture_is_local_and_wrap_safe() {
    assert_eq!(texture_at(&[(1, 10), (2, 50)], u32::MAX), Some((1, 11)));
    assert_eq!(texture_at(&[(1, 10)], 135), None);
    assert_eq!(texture_at(&[(1, 10)], 134), Some((1, -124)));
}

#[derive(Clone, Copy)]
enum Mode {
    Standard,
    Consistent,
    Adaptive,
    Quality(Option<depthlab_stereo::patch::Patch>),
}
fn reintegrate(
    take: &Path,
    text: &str,
    model: &depthlab_stereo::Model,
    gpu: &mut Preview,
    voxel: f32,
    far: f32,
    mode: Mode,
) -> Result<(Volume, usize)> {
    let mut previous: Option<depthlab_stereo::tracking::Pose> = None;
    let mut rows = text.lines().skip(1);
    let mut map = Volume::new(voxel)?;
    // Same on-demand ceiling as continuous Finish, including corrected pose replays.
    if text.lines().count() > 1400 {
        map.continuous_replay();
    }
    map.reserve_for_extraction(super::fair::free_ram());
    if matches!(mode, Mode::Consistent) {
        map.require_baseline()
    }
    let mut pairs = super::live::Pairer::default();

    let mut accepted = 0;
    session::replay(File::open(take)?, |_, e| {
        if let Event::Usb(f) = e
            && let Some(p) = pairs.accept(f)?
        {
            let line = rows.next().ok_or("missing hybrid pose")?;
            if let Some(pose) = super::fine::row(line, p.left.id, p.left.tick)? {
                let points = gpu.compute(model, &p.left.data, &p.right.data)?;
                if matches!(mode, Mode::Adaptive) {
                    let motion = previous.map_or(0., |last| {
                        let step = last.inverse() * pose;
                        step.translation.vector.norm() + 320. * step.rotation.angle()
                    });
                    map.integrate_adaptive(pose, model, &points, far, &p.left.data, motion)?;
                    previous = Some(pose);
                } else if let Mode::Quality(patch) = mode {
                    map.integrate_quality(pose, model, &points, far, patch)?;
                } else {
                    let mut cloud = rectified(model, &points);
                    cloud.retain(|v| v.z <= far);
                    map.integrate(pose, &cloud)?;
                }
                accepted += 1;
            } else {
                previous = None;
            }
        }
        Ok(())
    })?
    .verify()?;

    if rows.next().is_some() || accepted < 1 {
        return Err("empty or unmatched pose file".into());
    }
    Ok((map, accepted))
}
/// Replay a matching single-take pose table or solve independently using only markers.
pub fn pose_mesh(
    root: &Path,
    take: &Path,
    source: &Path,
    out: &Path,
    method: &str,
    params: &[String],
) -> Result<()> {
    let marker_only = method == "--marker-mesh";
    let shadow = method == "--shadow-mesh";
    if !params.is_empty() && method != "--plane-mesh" {
        return Err("unexpected mesh parameters".into());
    }
    let mode = match method {
        "--plane-mesh" => Mode::Quality(Some(depthlab_stereo::patch::Patch::new(
            params
                .iter()
                .map(|x| x.parse())
                .collect::<std::result::Result<Vec<_>, _>>()?
                .try_into()
                .map_err(|_| "expected center, normal, axis and half extents")?,
        )?)),
        "--adaptive-mesh" => Mode::Adaptive,
        "--quality-mesh" => Mode::Quality(None),
        "--consistent-mesh" => Mode::Consistent,
        _ => Mode::Standard,
    };
    if out.with_extension("object.ply").exists()
        || out.with_extension("object.png").exists()
        || out.extension().is_none_or(|v| v != "ply")
        || out.exists()
        || out.with_extension("png").exists()
    {
        return Err("fresh PLY required".into());
    }
    let poses = if marker_only {
        let dst = out.with_extension("poses.csv");
        super::hybrid::run(root, take, Some(source), &dst, true, true)?;
        dst
    } else {
        source.to_path_buf()
    };
    let model = super::depth::model(root)?;
    let mut gpu = if shadow {
        Preview::shadow()?
    } else {
        Preview::detailed()?
    };
    let (map, n) = reintegrate(
        take,
        &std::fs::read_to_string(poses)?,
        &model,
        &mut gpu,
        1.,
        550.,
        mode,
    )?;
    let mesh = if matches!(mode, Mode::Quality(_) | Mode::Adaptive) {
        let (mesh, tiles) = map.frozen_mesh(&model)?;
        crate::console::report!("empty / planar / full tiles {tiles:?}");
        crate::console::report!("before pruning {}", mesh.faces.len());
        mesh.components(Some(256))
    } else {
        map.mesh(&model)
    }
    .without_collapsed_faces();
    crate::console::report!(
        "pose table · {n} integrated frames, {} triangles",
        mesh.faces.len()
    );
    mesh.save(out)?;
    if let Some((object, n, d)) = mesh.tabletop() {
        crate::console::report!(
            "table normal {n:?} distance {d:.2} isolated triangles {}",
            object.faces.len()
        );
        object.save(&out.with_extension("object.ply"))?;
        super::depth::save_image(&mut render(object), &out.with_extension("object.png"))?;
    }
    let mut scene = render(mesh);
    scene.scanner_view(model.view(depthlab_stereo::tracking::Pose::identity()));
    super::depth::save_image(&mut scene, &out.with_extension("png"))?;
    Ok(())
}

// Stereo tick period is 100 us with one tick of rounding uncertainty.
fn stage_due(start: u32, current: u32, seconds: u32) -> bool {
    u64::from(current.wrapping_sub(start)) + 1 >= u64::from(seconds) * 10_000
}
#[test]
fn checkpoint_uses_elapsed_time_across_tick_wrap_and_one_skipped_pair() {
    let start = u32::MAX - 27802;
    for delta in [0, 149750, 149751] {
        assert!(!stage_due(start, start.wrapping_add(delta), 15));
    }
    for delta in [149999, 150000, 150250] {
        assert!(stage_due(start, start.wrapping_add(delta), 15));
    }
}
