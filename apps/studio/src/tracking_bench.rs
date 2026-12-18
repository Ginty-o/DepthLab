//! Read-only regression on the E163 interrupted take. Never used to publish
//! a scan. Require the exact window and camera cadence, even for a partial.
use depthlab_stereo::{
    gpu::{Preview, Rectifier},
    tracking::{Pose, Recovery, Tracker, rectified},
};
use depthlab_usb::{
    Result,
    session::{self, Event},
};
use std::{
    fs::File,
    io::{BufWriter, Write},
    path::Path,
    time::Instant,
};

#[derive(Default)]
struct Score {
    tracker: Tracker,
    times: Vec<u128>,
    start: Option<usize>,
    gap: usize,
    longest: usize,
    losses: usize,
    at_jump: bool,
    errors: Vec<f32>,
    previous: Option<Pose>,
    jumps: usize,
    integrated: Option<nalgebra::UnitQuaternion<f32>>,
    depth_errors: Vec<f32>,
    returns: Vec<(usize, f32)>,
}

impl Score {
    fn summary(&mut self) {
        self.times.sort_unstable();
        self.errors.sort_by(f32::total_cmp);
        self.depth_errors.sort_by(f32::total_cmp);
        let e = &self.depth_errors;
        println!(
            "Adjacent depth comparisons {}, median/p95 {:.3}/{:.3} mm. Gap, integrated gyro disagreement (degrees) {:?}",
            e.len(),
            e[e.len() / 2],
            e[e.len() * 95 / 100],
            self.returns
        );
        let t = &self.tracker;
        println!(
            "{:?}: accepted {}/{} first {:?} transition {} losses {} longest gap {} final gap {} bridges {} reverse {} relocations {} light changes {} consecutive jumps {} rms median/p95 {:.3}/{:.3} pose us median/p95 {}/{}",
            t.recovery,
            t.accepted,
            self.times.len(),
            self.start,
            self.at_jump,
            self.losses,
            self.longest,
            self.gap,
            t.bridged,
            t.reverse_matches,
            t.relocalizations,
            t.light_transitions(),
            self.jumps,
            self.errors[self.errors.len() / 2],
            self.errors[self.errors.len() * 95 / 100],
            self.times[self.times.len() / 2],
            self.times[self.times.len() * 95 / 100]
        );
    }
}

#[test]
#[ignore = "requires private E163 partial, FAST calibration and a compute GPU"]
fn interrupted_markerless_take() -> Result<()> {
    let input = File::open(std::env::var("DEPTHLAB_E163_FIXTURE")?)?;
    assert_eq!(input.metadata()?.len(), 8_795_014_661);
    let mut out = BufWriter::new(File::create_new(std::env::var("DEPTHLAB_E163_TRACE")?)?);
    writeln!(
        out,
        "pair,id,points,mode,tracked,rms,support,x,y,z,rx,ry,rz,pose_us"
    )?;
    let m = crate::depth::model(&Path::new(env!("CARGO_MANIFEST_DIR")).join("../.."))?;
    let mut rect = Rectifier::default();
    let mut gpu = Preview::with_slopes(true)?;
    let mut detail = Preview::detailed()?;
    println!("GPU {}", gpu.name);
    let mut scores = [
        Recovery::Standard,
        Recovery::Sparse,
        Recovery::Adaptive,
        Recovery::Map,
    ]
    .map(|mode| {
        let mut s = Score::default();
        s.tracker.recovery = mode;
        s.tracker.new_take();
        s
    });
    let mut zero = crate::zero::Zero::default();
    let mut gyro = Vec::new();
    let mut left = Vec::new();
    let mut previous = None;
    let mut n = [0; 3];
    let mut stamp = None;
    let mut begin = Instant::now();
    let mut depth_us = Vec::new();
    let mut last_depth = vec![0.; depthlab_stereo::W * depthlab_stereo::H / 2];
    let mut weak = 0;
    let project = |p: nalgebra::Vector3<f32>| {
        let u = (660. * p.x / p.z + 384.).round() as usize;
        let v = (330. * p.y / p.z + 158.).round() as usize;
        (p.z > 0. && u > 0 && v > 0 && u < 768 && v < 316).then(|| v * 768 + u)
    };
    let result = session::indexed(
        input,
        |_, e| {
            match e {
                Event::Motion(f) => gyro.push((f.ticks, [f.axes[3], f.axes[4], f.axes[5]])),
                Event::Usb(f) => {
                    let i = n[f.channel];
                    n[f.channel] += 1;
                    if f.channel == 0 {
                        assert!(stamp.replace((f.id, f.ticks)).is_none());
                        left.clear();
                        left.extend_from_slice(&f.packet[1536..1536 * 1264]);
                    } else if f.channel == 1 {
                        assert_eq!(stamp.take(), Some((f.id, f.ticks)));
                        assert_eq!(f.id, 10046 + i as u32);
                        zero.observe(i, f.ticks, &gyro);
                        if !(35..2150).contains(&i) {
                            return Ok(());
                        }
                        if i == 35 {
                            begin = Instant::now();
                        }
                        if let Some(t) = previous {
                            assert!(f.ticks.wrapping_sub(t).abs_diff(250) <= 1);
                        }
                        let start = Instant::now();
                        let planes = rect.prepare(&m, &left, &f.packet[1536..1536 * 1264])?;
                        let mut pts = gpu.borrowed(&m, &planes)?;
                        if (2500..4000).contains(&pts.len()) {
                            let more = detail.borrowed(&m, &planes)?;
                            if crate::scan::agrees(&m, &pts, &more) {
                                pts = more;
                            }
                        }
                        let cloud = rectified(&m, &pts);
                        let spin = previous.and_then(|t| zero.step(&gyro, t, f.ticks));
                        previous = Some(f.ticks);
                        depth_us.push(start.elapsed().as_micros());
                        weak += usize::from(pts.len() < 4000);
                        for s in &mut scores {
                            s.integrated = s.integrated.zip(spin).map(|(r, w)| {
                                r * nalgebra::UnitQuaternion::from_scaled_axis(w.into())
                            });
                            let start = Instant::now();
                            let t = &mut s.tracker;
                            let fix = if pts.len() >= 4000 {
                                t.natural(&cloud, &planes, m.baseline as f32, spin)
                            } else {
                                if t.accepted > 0 {
                                    if t.recovery.enabled() && pts.len() >= 2500 {
                                        t.sparse_hint(&cloud, spin);
                                    } else {
                                        t.missing(spin);
                                    }
                                }
                                None
                            };
                            let us = start.elapsed().as_micros();
                            s.times.push(us);
                            if i == 518 {
                                s.at_jump = fix.is_some();
                            }
                            write!(out, "{i},{},{},{:?},", f.id, pts.len(), t.recovery)?;
                            if let Some(f) = fix {
                                s.start.get_or_insert(i);
                                s.errors.push(f.rms);
                                if s.gap > 0
                                    && let Some(rotation) = s.integrated
                                {
                                    s.returns.push((
                                        s.gap,
                                        rotation.angle_to(&f.pose.rotation).to_degrees(),
                                    ));
                                }
                                s.integrated = Some(f.pose.rotation);
                                s.gap = 0;
                                if let Some(p) = s.previous.replace(f.pose) {
                                    let d = p.inverse() * f.pose;
                                    // Compare to the previous measured depth image even
                                    // when the tracker aligned to a different keyframe.
                                    for &v in cloud.iter().skip(8).step_by(68) {
                                        let q = d * v + d.translation.vector;
                                        if let Some(j) = project(q)
                                            && last_depth[j] > 0.
                                        {
                                            s.depth_errors.push((q.z - last_depth[j]).abs());
                                        }
                                    }
                                    s.jumps += usize::from(
                                        d.translation.vector.norm() > 14.
                                            || (d.rotation.angle() > 0.06
                                                && spin.is_none_or(|v| {
                                                    (d.rotation.scaled_axis()
                                                        - nalgebra::Vector3::from(v))
                                                    .norm()
                                                        > 0.018
                                                })),
                                    );
                                }
                                let p = f.pose.translation.vector;
                                let r = f.pose.rotation.scaled_axis();
                                writeln!(
                                    out,
                                    "1,{},{},{},{},{},{},{},{},{us}",
                                    f.rms, f.support, p.x, p.y, p.z, r.x, r.y, r.z
                                )?;
                            } else {
                                s.previous = None;
                                if s.start.is_some() {
                                    s.gap += 1;
                                    s.longest = s.longest.max(s.gap);
                                    s.losses += usize::from(s.gap == 4);
                                }
                                writeln!(out, "0,,,,,,,,,{us}")?;
                            }
                        }
                        last_depth.fill(0.);
                        for &v in &cloud {
                            if let Some(j) = project(v) {
                                last_depth[j] = v.z;
                            }
                        }
                    }
                }
                _ => {}
            }
            Ok(())
        },
        |_| Ok(()),
    );
    out.flush()?;
    // The untrusted recording ends before its footer. Reject other read errors.
    let error = result.unwrap_err();
    assert_eq!(
        error.downcast_ref::<std::io::Error>().map(|e| e.kind()),
        Some(std::io::ErrorKind::UnexpectedEof),
        "{error}"
    );
    assert_eq!(n, [2195, 2195, 78]);
    assert_eq!(gyro.len(), 46800);
    assert_eq!(weak, 80);
    assert!(stamp.is_none());
    depth_us.sort_unstable();
    println!(
        "Four trackers + checked read + stereo {:?}, shared stereo us median/p95 {}/{}",
        begin.elapsed(),
        depth_us[depth_us.len() / 2],
        depth_us[depth_us.len() * 95 / 100]
    );
    for s in &mut scores {
        s.summary();
    }
    let [old, sparse, adaptive, current] = scores;
    assert_eq!(adaptive.tracker.accepted, 2000);
    assert_eq!(old.tracker.accepted, 261);
    assert_eq!(sparse.tracker.accepted, 1530);
    assert!(!old.at_jump && current.at_jump && current.gap == 0);
    assert!(
        current.tracker.accepted >= sparse.tracker.accepted && current.longest <= sparse.longest
    );
    assert_eq!(current.jumps, 0);
    assert_eq!(current.start, Some(35));
    assert!(current.tracker.accepted >= 2000 && current.longest <= 115 && current.losses <= 1);
    assert!(current.returns.iter().all(|&(_, degrees)| degrees < 8.));
    assert!(current.depth_errors[current.depth_errors.len() / 2] < 0.55);
    assert!(current.depth_errors[current.depth_errors.len() * 95 / 100] < 3.);
    assert!(current.errors[current.errors.len() * 95 / 100] < 1.);
    Ok(())
}
