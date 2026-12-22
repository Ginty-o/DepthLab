//! Bounded frame workers over the calibrated files prepared for this attempt.
use super::*;
use depthlab_stereo::{
    Model,
    dense::{FULL, HALF},
    refinement::{self as r, Camera, Features},
};
use std::{
    collections::BTreeMap,
    io::{Read, Seek, SeekFrom},
};

pub type Poses = BTreeMap<u32, Camera>;
pub const STRIDE: u64 = 8 + 4 * (FULL + HALF) as u64;
fn word(f: &mut File) -> Result<u32> {
    let mut b = [0; 4];
    f.read_exact(&mut b)?;
    Ok(u32::from_le_bytes(b))
}

fn parallel<T: Send>(
    n: usize,
    cap: usize,
    cancel: &AtomicBool,
    work: impl Fn(usize) -> Result<T> + Sync,
) -> Result<Vec<T>> {
    let threads = std::thread::available_parallelism()
        .map_or(2, usize::from)
        .min(cap)
        .min(n);
    std::thread::scope(|scope| {
        let mut jobs = vec![];
        let worker = &work;
        for j in 0..threads {
            jobs.push(scope.spawn(move || {
                let mut rows = vec![];
                for i in (j..n).step_by(threads) {
                    if cancel.load(Ordering::Acquire) {
                        return Err("Detail cancelled".to_string());
                    }
                    rows.push((i, worker(i).map_err(|e| e.to_string())?));
                }
                Ok(rows)
            }));
        }
        let mut sorted = Vec::with_capacity(n);
        for job in jobs {
            sorted.extend(job.join().map_err(|_| "Feature worker stopped")??);
        }
        sorted.sort_unstable_by_key(|(i, _)| *i);
        Ok(sorted.into_iter().map(|(_, t)| t).collect())
    })
}

pub fn poses(csv: &str) -> Result<Poses> {
    let mut map = Poses::new();
    let mut previous = None;
    for row in csv.lines().skip(1) {
        let mut parts = row.split(',');
        let id = parts.next().ok_or("Missing ID")?.parse::<u32>()?;
        let tick = parts.next().ok_or("Missing time")?.parse::<u32>()?;
        if previous.is_some_and(|(i, t)| id <= i || tick <= t) {
            return Err("Expected increasing pose IDs and times".into());
        }
        previous = Some((id, tick));
        if let Some(p) = crate::fine::row(row, id, tick)? {
            map.insert(
                id,
                Camera {
                    id,
                    tick,
                    pose: p.cast(),
                },
            );
        }
    }
    Ok(map)
}

pub fn color(
    dir: &Path,
    poses: &Poses,
    cancel: &AtomicBool,
) -> Result<(Vec<Camera>, Vec<Features>)> {
    let folder = dir.join("color");
    let csv = fs::read_to_string(folder.join("frames.csv"))?;
    let mut frames = vec![];
    for row in csv.lines().skip(1) {
        let v = row.split(',').collect::<Vec<_>>();
        if v.len() != 4 || v[3].parse::<i32>()?.unsigned_abs() > 25 {
            return Err("Invalid exposure synchronization".into());
        }
        let id = v[0].parse::<u32>()?;
        let cam = *poses.get(&id).ok_or("Missing color pose")?;
        if cam.tick != v[1].parse::<u32>()?
            || frames
                .last()
                .is_some_and(|(c, _): &(Camera, u32)| c.id >= id)
        {
            return Err("Unexpected color frame order".into());
        }
        frames.push((cam, v[2].parse::<u32>()?));
    }
    if !(5..=600).contains(&frames.len()) {
        return Err("Too few or too many synchronized color views".into());
    }
    let results = parallel(frames.len(), 12, cancel, |i| {
        let (cam, id) = frames[i];
        let mut image = vec![0; 1920 * 1200];
        File::open(folder.join(format!("{id}.nv12")))?.read_exact(&mut image)?;
        let mut f = File::open(folder.join(format!("{id}.xyz")))?;
        let size = f.metadata()?.len();
        if !size.is_multiple_of(24) || size > 24 * 1920 * 1200 {
            return Err("Invalid color rays".into());
        }
        let mut rays = vec![[0f32; 6]; size as usize / 24];
        f.read_exact(bytemuck::cast_slice_mut(&mut rays))?;
        r::color(cam, &image, &rays)
    })?;
    Ok((frames.into_iter().map(|(c, _)| c).collect(), results))
}

pub struct Ir {
    pub cameras: Vec<Camera>,
    pub depth: Vec<Vec<f32>>,
    pub features: Vec<Features>,
}
pub fn infrared(model: &Model, dir: &Path, poses: &Poses, cancel: &AtomicBool) -> Result<Ir> {
    let path = dir.join("matched.bin");
    let rays = dir.join("capture.rays");
    let mut f = File::open(&path)?;
    let mut a = File::open(&rays)?;
    let mut m = [0; 8];
    let mut r = [0; 8];
    f.read_exact(&mut m)?;
    a.read_exact(&mut r)?;
    let n = word(&mut f)? as usize;
    let b = word(&mut f)?;
    if &m != b"DLMATCH1"
        || &r != b"DLPYRA01"
        || !(5..=600).contains(&n)
        || word(&mut a)? != b
        || b != (model.baseline as f32).to_bits()
        || f.metadata()?.len() != 16 + STRIDE * n as u64
        || a.metadata()?.len() != 12 + (56 + HALF as u64) * n as u64
    {
        return Err("Stereo data and calibration mismatch".into());
    }
    let mut cameras = vec![];
    for _ in 0..n {
        let id = word(&mut a)?;
        let tick = word(&mut a)?;
        let cam = *poses.get(&id).ok_or("Missing IR pose")?;
        if tick != cam.tick || cameras.last().is_some_and(|p: &Camera| p.id >= id) {
            return Err("Invalid IR timeline".into());
        }
        let mut rows = [0f32; 12];
        a.read_exact(bytemuck::cast_slice_mut(&mut rows))?;
        if rows
            .iter()
            .zip(model.rectified_rows(cam.pose.cast()))
            .any(|(x, y)| !x.is_finite() || (x - y).abs() > 1e-4)
        {
            return Err("Mismatched view".into());
        }
        cameras.push(cam);
        a.seek_relative(HALF as i64)?;
    }
    let frames = parallel(n, 12, cancel, |i| {
        let mut image = vec![0; HALF];
        let mut depth = vec![0f32; HALF];
        let mut left = File::open(&rays)?;
        let mut maps = File::open(&path)?;
        left.seek(SeekFrom::Start(12 + (56 + HALF as u64) * i as u64 + 56))?;
        left.read_exact(&mut image)?;
        maps.seek(SeekFrom::Start(16 + STRIDE * i as u64))?;
        if word(&mut maps)? != cameras[i].id || word(&mut maps)? != cameras[i].tick {
            return Err("Stereo timestamp mismatch".into());
        }
        maps.read_exact(bytemuck::cast_slice_mut(&mut depth))?;
        Ok((r::infrared(cameras[i], &image, &depth)?, depth))
    })?;
    let (features, depth) = frames.into_iter().unzip();
    Ok(Ir {
        cameras,
        depth,
        features,
    })
}

#[test]
#[ignore = "Requires private calibrated intermediate files"]
fn benchmark_native_matches() -> Result<()> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let dir = std::path::PathBuf::from(std::env::var_os("DEPTHLAB_VIEWS").unwrap());
    let csv = fs::read_to_string(std::env::var_os("DEPTHLAB_TRACE").unwrap())?;
    let poses = poses(&csv)?;
    let cancel = AtomicBool::new(false);
    let model = crate::depth::model(&root)?;
    let mut last = std::time::Instant::now();
    let check = || Ok(());
    let mut report = |label: &str, cameras: &[Camera], links: &Vec<r::Link>| {
        println!(
            "{label} {:?}, {} views, {} links, {} pairs, training coverage {}",
            last.elapsed(),
            cameras.len(),
            links.len(),
            links.iter().map(|l| l.points.len()).sum::<usize>(),
            r::coverage(cameras.len(), links)
        );
        last = std::time::Instant::now();
    };
    let (cameras, features) = color(&dir, &poses, &cancel)?;
    let links = r::associate(&features, false, &check)?;
    report("Color", &cameras, &links);
    let rgb = r::Graph {
        cameras: &cameras,
        links,
    };
    let ir = infrared(&model, &dir, &poses, &cancel)?;
    let links = r::associate(&ir.features, true, &check)?;
    report("IR", &ir.cameras, &links);
    let graph = r::Graph {
        cameras: &ir.cameras,
        links,
    };
    let imu = super::native::rates(&dir.join("color/motion.csv"))?;
    let result = r::align(rgb, graph, &ir.depth, &imu, &check, &mut |note| {
        println!("{note}")
    })?;
    println!(
        "Held out {:?} {:?}",
        result.color_metrics, result.ir_metrics
    );
    Ok(())
}
