//! Bounded, offline, accepted frames only. Fall back to causal integration
//! when a complete graph and its raw measurements cannot be kept in RAM.
use depthlab_stereo::{
    tracking::{
        Fix, Pose,
        room::graph::{Graph, Report},
    },
    volume::Volume,
};
use depthlab_usb::Result;
use nalgebra::Vector3;
type V = Vector3<f32>;
mod clean;
pub mod metadata;
mod recovery;
mod surface;
#[derive(Default)]
pub struct Extra {
    pub far: Vec<V>,
    pub moving: Vec<V>,
    pub weak: Vec<V>,
    pub rows: Vec<V>,
}
struct Frame {
    part: usize,
    row: usize,
    fix: Fix,
    cloud: Vec<V>,
    solver_len: usize,
    up: Option<V>,
    far: Vec<V>,
    moving: Vec<V>,
    weak: Vec<V>,
}
#[derive(Default)]
pub struct Finish {
    frames: Vec<Frame>,
    bytes: usize,
    limit: usize,
    streamed: usize,
    stride: usize,
    added: usize,
    pub visual: Option<depthlab_stereo::tracking::room::trajectory::Audit>,
    pub report: Report,
    pub up: Option<V>,
}
impl Finish {
    pub fn new(enabled: bool) -> Self {
        let free = crate::fair::detail_memory();
        Self {
            limit: if enabled {
                (free / 4).min(6 << 30) as usize
            } else {
                0
            },
            stride: 1,
            ..Default::default()
        }
    }
    pub fn enabled(&self) -> bool {
        self.limit > 0
    }
    pub fn collect_rows(&self) -> bool {
        self.streamed == 0 && self.added < self.limit / 8 && self.bytes < self.limit / 2
    }
    pub fn push(
        &mut self,
        map: &mut Volume,
        at: (usize, usize),
        fix: Fix,
        mut cloud: Vec<V>,
        up: Option<V>,
        extra: Extra,
    ) -> Result<()> {
        let Extra {
            far,
            moving,
            weak,
            rows,
        } = extra;
        let solver_len = cloud.len();
        if !rows.is_empty() {
            self.added += rows.len() * 12;
            cloud.reserve_exact(rows.len());
            cloud.extend(rows);
        }
        self.bytes +=
            12 * (cloud.capacity() + far.capacity() + moving.capacity() + weak.capacity()) + 8192;
        if self.streamed == 0 && (self.bytes > self.limit || self.frames.len() >= 24000) {
            crate::console::report!("Room memory budget reached. Keeping guarded poses.");
            // Flush once, then keep only a time-distributed subset for review.
            for f in &self.frames {
                map.integrate(f.fix.pose, &f.cloud)?;
            }
            self.streamed = self.frames.len();
            self.stride = 1;
        }
        if self.bytes > self.limit || self.streamed > 0 {
            map.integrate(fix.pose, &cloud)?;
            let ordinal = self.streamed;
            self.streamed += 1;
            while self.frames.len() >= 128 || self.stride == 1 {
                self.frames = std::mem::take(&mut self.frames)
                    .into_iter()
                    .step_by(2)
                    .collect();
                self.stride *= 2;
            }
            if !ordinal.is_multiple_of(self.stride) {
                return Ok(());
            }
        }
        self.frames.push(Frame {
            part: at.0,
            row: at.1,
            fix,
            cloud,
            solver_len,
            up,
            far,
            moving,
            weak,
        });
        Ok(())
    }
    pub fn adjust_path(
        &mut self,
        mut tick: impl FnMut(usize) -> u32,
        reg: &mut depthlab_stereo::tracking::room::Registration,
    ) {
        if self.streamed > 0 || self.frames.is_empty() {
            return;
        }
        let Some(up) = reg.up else { return };
        let ticks: Vec<_> = self.frames.iter().map(|f| tick(f.row)).collect();
        let mut poses: Vec<_> = self.frames.iter().map(|f| f.fix.pose).collect();
        let report = reg.constraints().refine(&ticks, &mut poses, up);
        crate::console::report!("Room visual path {:?}, vertical {:?}", report, up);
        if report.applied {
            self.visual = Some(report);
            for (frame, p) in self.frames.iter_mut().zip(poses) {
                frame.fix.pose = p;
            }
        }
    }
    pub fn integrate(
        &mut self,
        map: &mut Volume,
        mut update: impl FnMut(usize, usize, &Fix),
        mut progress: impl FnMut(usize, usize) -> Result<()>,
    ) -> Result<()> {
        if self.frames.is_empty() {
            return Ok(());
        }
        if self.streamed > 0 {
            self.up = gravity(
                &self
                    .frames
                    .iter()
                    .filter_map(|f| f.up.map(|u| f.fix.pose * u))
                    .collect::<Vec<_>>(),
            );
            return Ok(());
        }
        crate::console::report!(
            "Room supplemental raster {} additional rays",
            self.added / 12
        );
        let mut g = Graph::default();
        let mut poses: Vec<Pose> = vec![];
        for (i, f) in self.frames.iter().enumerate() {
            g.add(i, f.fix.pose, &f.cloud[..f.solver_len]);
            poses.push(f.fix.pose);
        }
        self.report = g.solve(&mut poses);
        drop(g);
        let basis: Vec<_> = self
            .frames
            .iter()
            .zip(&poses)
            .filter_map(|(f, p)| f.up.map(|u| *p * u))
            .collect();
        if self
            .frames
            .first()
            .zip(self.frames.last())
            .is_some_and(|(a, b)| a.part == b.part)
            && let Some(up) = gravity(&basis)
        {
            let mut structure = depthlab_stereo::tracking::room::structure::Structure::default();
            for (i, (f, p)) in self.frames.iter().zip(&poses).enumerate() {
                structure.add(i, *p, &f.cloud[..f.solver_len], up);
            }
            let score = structure.refine(&mut poses);
            crate::console::report!("Room structural landmarks, checks and residuals {score:?}");
        }
        crate::console::report!("Room graph {:?}", self.report);
        let mut up = vec![];
        let total = self.frames.len();
        for (i, (f, mut p)) in self.frames.iter_mut().zip(poses).enumerate() {
            if i % 10 == 0 {
                progress(i, total)?;
            }
            p.rotation.renormalize();
            f.fix.pose = p;
            update(f.part, f.row, &f.fix);
            map.integrate(p, &f.cloud)?;
            if let Some(a) = f.up {
                up.push(p * a);
            }
        }
        self.up = gravity(&up);
        crate::console::report!(
            "Room gravity {:?} from {} quiet samples, {} far pairs",
            self.up,
            up.len(),
            self.frames.iter().map(|f| f.far.len()).sum::<usize>()
        );
        Ok(())
    }
}
pub fn accel(samples: &[(u32, [i16; 6])], t: u32) -> Option<V> {
    let k = samples.partition_point(|(tick, _)| (tick.wrapping_sub(t) as i32) < 0);
    let window = samples.get(k.checked_sub(35)?..k + 35)?;
    if (window[0].0.wrapping_sub(t) as i32) < -455
        || window[69].0.wrapping_sub(t) > 455
        || window
            .windows(2)
            .any(|p| !matches!(p[1].0.wrapping_sub(p[0].0), 12 | 13))
    {
        return None;
    }
    let mut sum = V::zeros();
    let mut energy = 0.;
    for &(_, a) in window {
        if a[3..].iter().any(|v| v.unsigned_abs() > 1200) {
            return None;
        }
        let p = V::new(-(a[1] as f32), a[0] as f32, a[2] as f32) / 16384.;
        sum += p;
        energy += p.norm_squared();
    }
    let m = sum / 70.;
    ((0.95..1.05).contains(&m.norm()) && energy / 70. - m.norm_squared() < 0.0009)
        .then(|| m.normalize())
}
pub(super) fn gravity(u: &[V]) -> Option<V> {
    if u.len() < 8 {
        return None;
    }
    let m = u.iter().copied().sum::<V>().try_normalize(1e-6)?;
    let mut sum = V::zeros();
    let mut n = 0;
    for &p in u {
        if p.dot(&m) > 0.998 {
            sum += p;
            n += 1;
        }
    }
    if n * 4 < u.len() * 3 {
        return None;
    }
    sum.try_normalize(1e-6)
}
#[test]
fn streaming_fallback_preserves_every_observation_once() {
    let mut map = Volume::new(15.).unwrap();
    let mut run = Finish {
        limit: 8192 * 2 + 1200,
        stride: 1,
        ..Default::default()
    };
    for i in 0..801 {
        let fix = Fix {
            pose: Pose::identity(),
            support: 1,
            rms: 0.,
        };
        run.push(
            &mut map,
            (0, i),
            fix,
            vec![V::z() * 1400.],
            Some(V::y()),
            Default::default(),
        )
        .unwrap();
    }
    run.integrate(
        &mut map,
        |_, _, _| panic!("already integrated"),
        |_, _| Ok(()),
    )
    .unwrap();
    assert!(run.frames.len() <= 128);
    assert!(run.frames.last().unwrap().row >= 790);
    assert_eq!(run.streamed, 801);
    assert_eq!(run.up, Some(V::y()));
}
#[test]
fn quiet_gravity_rejects_motion_and_disagreement() {
    let mut data: Vec<_> = (0..120u32)
        .map(|i| (i * 25 / 2, [0, -16384, 0, 0, 0, 0]))
        .collect();
    assert_eq!(accel(&data, 750), Some(V::x()));
    data[48].1[4] = 2000;
    assert!(accel(&data, 750).is_none());
    assert!(gravity(&[V::x(), V::y()].repeat(10)).is_none());
    assert_eq!(gravity(&[V::x(); 10]), Some(V::x()));
}
