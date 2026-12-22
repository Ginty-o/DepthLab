//! Offline range check for stationary --ir-pulse-plane recordings.
#[cfg(test)]
mod audit;
pub mod finish;
#[cfg(test)]
mod illumination;
pub mod plan;
mod planes;
mod range;
use depthlab_stereo::{
    Model, Point,
    gpu::{Preview, Rectified},
    tracking,
};
use depthlab_usb::Result;
use std::path::Path;
pub const FAR: f32 = depthlab_stereo::gpu::ROOM_FAR;
pub use depthlab_stereo::tracking::room::PITCHES;
pub const PITCH: f32 = PITCHES[0];
fn report(model: &Model, label: &str, pts: &[Point]) {
    let mut cells = [0usize; 48];
    let mut z = Vec::new();
    let mut axis = Vec::new();
    let mut hist = [0usize; 14];
    for p in tracking::rectified(model, pts) {
        let x = (p.x / p.z * 660. + 384.) as usize;
        let y = (p.y / p.z * 660. + 316.) as usize;
        if (192..576).contains(&x) && (126..506).contains(&y) {
            cells[(y - 126) * 6 / 380 * 8 + (x - 192) / 48] += 1;
            z.push(p.z);
        }
        if p.x.hypot(p.y) < p.z * 0.05 {
            axis.push(p.z);
        }
        hist[(p.z / 250.) as usize] += 1;
    }
    axis.sort_unstable_by(f32::total_cmp);
    let mid = axis.get(axis.len() / 2).copied().unwrap_or(f32::NAN);
    z.sort_unstable_by(f32::total_cmp);
    let q = |percent| {
        z.get(z.len() * percent / 100usize)
            .copied()
            .unwrap_or(f32::NAN)
    };
    println!(
        "{label}: axis={} median={mid:.1} total={} center={}/72960 tiles(20+)={}/48 p10/50/90_mm={:.1}/{:.1}/{:.1} whole_250mm_bins={hist:?}",
        axis.len(),
        pts.len(),
        z.len(),
        cells.iter().filter(|&&n| n >= 20).count(),
        q(10),
        q(50),
        q(90)
    );
}
pub fn probe(root: &Path, input: &Path, out: &Path) -> Result<()> {
    if out.exists() || out.extension().is_none_or(|s| s != "ply") {
        return Err("Choose a fresh .ply path".into());
    }
    let model = super::depth::model(root)?;
    let mut gpu = Preview::room()?;
    println!(
        "Room stereo, {} baseline={:.3} mm",
        gpu.name, model.baseline
    );
    let mut stack = Vec::new();
    let mut registration = tracking::room::Registration::new(&model);
    let mut tracker = tracking::Tracker::default();
    tracker.recovery = tracking::Recovery::Guarded;
    let mut fixes = Vec::new();
    let mut map = depthlab_stereo::volume::Volume::new(PITCH)?;
    let mut dwell = Dwell::default();
    for index in [9, 18, 19, 20, 21, 22, 23, 24, 36] {
        let (l, r) = super::depth::planes(input, index)?;
        let pair = model.prepare(&l, &r)?;
        let pts = gpu.borrowed(&model, &pair)?;
        report(
            &model,
            &format!(
                "pair {index} ({:.1}ms)",
                gpu.transfer_and_compute.as_secs_f64() * 1e3
            ),
            &pts,
        );
        if (18..=24).contains(&index) {
            let cloud = tracking::rectified(&model, &pts);
            if let Some(fix) = registration.register(
                &mut tracker,
                tracking::Observation {
                    tick: index as u32 * 500,
                    model: &model,
                    points: &pts,
                    cloud: &cloud,
                    images: &pair,
                    spin: None,
                    color: None,
                },
            ) {
                fixes.push(fix.pose.translation.vector.norm());
                map.integrate(fix.pose, &cloud)?;
                dwell.push(index as u32, fix.pose, pair.clone())?;
            }
            stack.push(pair);
        }
    }
    println!(
        "single-frame registration {}/7 travel_mm={fixes:.2?} stacks={} triangles={}",
        fixes.len(),
        dwell.count,
        map.mesh(&model).faces.len()
    );
    let pts = gpu.prepared(&model, Rectified::stationary_mean(&stack)?)?;
    report(&model, "mean18-24", &pts);
    depthlab_stereo::export(out, &pts)
}

/// Non-overlapping windows. The averaged measurement can replace only the last
/// observation, never add an extra vote. The raw pose solve is independent.
#[derive(Default)]
pub struct Dwell {
    start: Option<(u32, tracking::Pose)>,
    frames: Vec<Rectified>,
    pub count: usize,
    pub far: range::Far,
}
impl Dwell {
    pub fn push(
        &mut self,
        id: u32,
        pose: tracking::Pose,
        pair: Rectified,
    ) -> Result<Option<Rectified>> {
        if let Some((first, origin)) = self.start {
            let delta = origin.inverse() * pose;
            if id.wrapping_sub(first) != self.frames.len() as u32
                || delta.translation.vector.norm() > PITCH
                || delta.rotation.angle() > 0.012
                || !self.frames[0].stationary_with(&pair)
            {
                self.frames.clear();
                self.start = None;
            }
        }
        self.start.get_or_insert((id, pose));
        self.frames.push(pair);
        if self.frames.len() < 7 {
            return Ok(None);
        }
        let mean = Rectified::stationary_mean(&self.frames)?;
        self.start = None;
        self.far.prepare(&self.frames);
        self.frames.clear();
        self.count += 1;
        Ok(Some(mean))
    }
}

fn load_stack(model: &Model, input: &Path, first: usize) -> Result<Vec<Rectified>> {
    (first..first + 7)
        .map(|i| {
            let (l, r) = super::depth::planes(input, i)?;
            model.prepare(&l, &r)
        })
        .collect()
}
/// Diagnostic only. Use two non-overlapping time windows and compare the
/// illuminated observations with equally long ambient and difference stacks.
pub fn hallway(root: &Path, input: &Path, first: usize, out: &Path) -> Result<()> {
    if !(16..=23).contains(&first) {
        return Err("Expected the first lit stereo index of a plane pulse".into());
    }
    let m = super::depth::model(root)?;
    let mut gpu = Preview::hallway()?;
    let lit = load_stack(&m, input, first)?;
    let off = load_stack(&m, input, first - 10)?;
    let dark = Rectified::stationary_mean(&off)?;
    let avg = Rectified::stationary_mean(&lit)?;
    let points = gpu.borrowed(&m, &avg)?;
    let ambient = gpu.borrowed(&m, &dark)?;
    let projected = gpu.prepared(&m, avg.illuminated_difference(&dark))?;
    let a = gpu.prepared(&m, Rectified::stationary_mean(&lit[..3])?)?;
    let b = gpu.prepared(&m, Rectified::stationary_mean(&lit[3..])?)?;
    let single = gpu.borrowed(&m, &lit[3])?;
    let grid = |pts: &[Point]| {
        let mut result = vec![0.; depthlab_stereo::W * depthlab_stereo::H];
        for (p, xyz) in pts.iter().zip(tracking::rectified(&m, pts)) {
            if let Some(i) = m.ray_index(p) {
                result[i] = 660. * m.baseline as f32 / xyz.z;
            }
        }
        result
    };
    let left = grid(&a);
    let right = grid(&b);
    let difference = grid(&projected);
    let mut repeat = Vec::new();
    let mut active = Vec::new();
    for (p, xyz) in points.iter().zip(tracking::rectified(&m, &points)) {
        let Some(i) = m.ray_index(p) else { continue };
        let d = 660. * m.baseline as f32 / xyz.z;
        if repeatable(d, left[i], right[i]) {
            repeat.push(*p);
            if (d - difference[i]).abs() <= 0.5 {
                active.push(*p);
            }
        }
    }
    std::fs::create_dir(out)?;
    for (label, pts) in [
        ("flash", &points),
        ("repeat", &repeat),
        ("projected-repeat", &active),
        ("difference", &projected),
        ("ambient", &ambient),
        ("single", &single),
    ] {
        let mut bins = [0usize; 12];
        let mut zs = Vec::new();
        for p in tracking::rectified(&m, pts) {
            bins[((p.z / 1000.) as usize).min(11)] += 1;
            zs.push(p.z);
        }
        zs.sort_unstable_by(f32::total_cmp);
        println!(
            "{label} n={} p99_mm={:.0} counts_per_metre={bins:?}",
            pts.len(),
            zs.get(zs.len() * 99 / 100).copied().unwrap_or(0.)
        );
        depthlab_stereo::export(&out.join(format!("{label}.ply")), pts)?;
    }
    Ok(())
}
#[test]
fn range_requires_mutual_agreement() {
    assert!(repeatable(10., 9.9, 10.1));
    assert!(!repeatable(10., 9.6, 10.4));
    assert!(!repeatable(21., 21., 0.));
}
fn repeatable(d: f32, a: f32, b: f32) -> bool {
    (d - a).abs() <= 0.5 && (d - b).abs() <= 0.5 && (a - b).abs() <= 0.5
}

#[test]
#[ignore = "Full offline mapping from a saved Room recipe into a fresh test directory"]
fn build_room_recording() -> Result<()> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let file = std::path::PathBuf::from(std::env::var_os("DEPTHLAB_ROOM_RECIPE").unwrap());
    let path = std::path::PathBuf::from(std::env::var_os("DEPTHLAB_ROOM_OUTPUT").unwrap());
    let p = crate::project::Project::load(&file)?;
    assert!(p.room);
    let (msg, scene, _) = crate::scan::build_project(&root, &p, &path, |_, _, _| Ok(()))?;
    println!("{msg}");
    crate::tint::verify_room(&p, &path, &scene.points)?;
    Ok(())
}
