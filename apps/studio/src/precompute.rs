//! Best-effort overlap with capture. Only accept a result for the same
//! calibration and exact raw pair. The offline trace alone selects the poses.
use super::live::Pair;
use depthlab_stereo::{
    Model,
    dense::{DEPTHS, FULL, HALF, Matcher, calibration_key},
};
use std::{
    fs::File,
    hash::{DefaultHasher, Hasher},
    io::{Read, Seek, SeekFrom, Write},
    path::{Path, PathBuf},
    sync::{Arc, mpsc},
    thread,
};
const LIMIT: usize = 64;
const DATA: usize = HALF + 4 * DEPTHS;
const NAME: &str = "capture.tmp";
fn digest(left: &[u8], right: &[u8]) -> u64 {
    let mut h = DefaultHasher::new();
    h.write(left);
    h.write(right);
    h.finish()
}
fn source(pair: &Pair) -> u64 {
    digest(&pair.left.data, &pair.right.data)
}
struct Entry {
    id: u32,
    tick: u32,
    key: u64,
    half: Vec<u8>,
    depth: Vec<f32>,
}
#[derive(Default)]
pub struct Cache(Vec<Arc<Entry>>);
type Packet = (Pair, [f32; 12], bool);
pub struct Worker {
    input: mpsc::SyncSender<Packet>,
    job: thread::JoinHandle<Cache>,
    tracked: usize,
}
impl Worker {
    pub fn start(
        model: Arc<Model>,
        feed: super::fusion::Feed,
        far: f32,
        reuse: bool,
    ) -> Option<Self> {
        let (input, rx) = mpsc::sync_channel::<Packet>(1);
        let job = thread::Builder::new()
            .name("capture detail".into())
            .spawn(move || {
                let mut cache = Cache::default();
                let Ok(mut gpu) = Matcher::calibrated(&model) else {
                    return cache;
                };
                let (show, updates) = mpsc::sync_channel(1);
                let feed2 = feed.clone();
                let render = thread::Builder::new()
                    .name("fine preview".into())
                    .spawn(move || refine(updates, feed2, far))
                    .ok();
                let mut luma = vec![0; FULL];
                let calibration = calibration_key(&model);
                for (pair, rows, save) in rx {
                    if super::fair::free_ram() < 4 << 30 {
                        break;
                    }
                    let mut depth = vec![0.; DEPTHS];
                    let mut half = vec![0; HALF];
                    let started = std::time::Instant::now();
                    if gpu
                        .native(&pair.left.data, &pair.right.data, &mut luma, &mut depth)
                        .is_err()
                    {
                        break;
                    }
                    super::dense::reduce(&luma, &mut half);
                    let keep = reuse && save && cache.0.len() < LIMIT;
                    let entry = Arc::new(Entry {
                        id: pair.left.id,
                        tick: pair.left.tick,
                        key: if keep { source(&pair) ^ calibration } else { 0 },
                        half,
                        depth,
                    });
                    if keep {
                        cache.0.push(entry.clone());
                    }
                    let mut f = feed.lock().unwrap();
                    f.cached = cache.0.len();
                    f.matched += 1;
                    f.matching += started.elapsed();
                    drop(f);
                    let _ = show.try_send((rows, entry));
                }
                drop(show);
                if let Some(t) = render {
                    let _ = t.join();
                }
                cache
            })
            .ok()?;
        Some(Self {
            input,
            job,
            tracked: 0,
        })
    }
    pub fn offer(&mut self, pair: Pair, rows: [f32; 12], backlogged: bool) {
        let n = self.tracked;
        self.tracked += 1;
        // Sample at twice the normal finish cadence. A busy tracker
        // always wins, and a missed keyframe never shifts the sampling phase.
        let save = n.is_multiple_of(12);
        if !backlogged && n.is_multiple_of(6) {
            let _ = self.input.try_send((pair, rows, save));
        }
    }
    pub fn finish(self) -> Cache {
        drop(self.input);
        self.job.join().unwrap_or_default()
    }
}
fn refine(rx: mpsc::Receiver<([f32; 12], Arc<Entry>)>, feed: super::fusion::Feed, far: f32) {
    let mut grid = depthlab_stereo::volume::detail::Progressive::default();
    let mut count = 0usize;
    for (rows, e) in rx {
        let start = std::time::Instant::now();
        if grid.observe(rows, &e.depth, &e.half, far).is_err() {
            continue;
        }
        count += 1;
        if count < 4 || (count > 6 && !count.is_multiple_of(3)) {
            continue;
        }
        if let Some(mesh) = grid.mesh() {
            let layer = super::live_surface::Layer::from_mesh(mesh);
            let mut state = feed.lock().unwrap();
            state.refinements += 1;
            state.fine = Some(layer);
            state.refine += start.elapsed();
        }
    }
}
pub struct Scratch(PathBuf);
impl Drop for Scratch {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.0);
    }
}
impl Cache {
    // Serialize into the new build directory only after capture has stopped.
    pub fn publish(self, dir: &Path) -> Option<Scratch> {
        if self.0.is_empty()
            || depthlab_usb::session::free_space(dir).unwrap_or(0)
                < (4 << 30) + (self.0.len() * DATA) as u64
        {
            return None;
        }
        let path = dir.join(NAME);
        let mut file = File::create_new(&path).ok()?;
        let guard = Scratch(path);
        let write = || -> std::io::Result<()> {
            file.write_all(b"DLWARM01")?;
            for e in self.0 {
                let bytes = bytemuck::cast_slice(&e.depth);
                file.write_all(&e.id.to_le_bytes())?;
                file.write_all(&e.tick.to_le_bytes())?;
                file.write_all(&e.key.to_le_bytes())?;
                file.write_all(&digest(&e.half, bytes).to_le_bytes())?;
                file.write_all(&e.half)?;
                file.write_all(bytes)?;
            }
            file.flush()
        };
        let result = write();
        drop(file);
        result.ok().map(|_| guard)
    }
}
pub struct Reader {
    file: File,
    calibration: u64,
    index: std::collections::HashMap<(u32, u32), (u64, u64, u64)>,
}
impl Reader {
    pub fn open(dir: &Path, model: &Model) -> Option<Self> {
        Self::read(dir, calibration_key(model))
    }
    fn read(dir: &Path, calibration: u64) -> Option<Self> {
        let mut file = File::open(dir.join(NAME)).ok()?;
        let mut magic = [0; 8];
        file.read_exact(&mut magic).ok()?;
        let size = DATA as u64 + 24;
        let len = file.metadata().ok()?.len().checked_sub(8)?;
        if &magic != b"DLWARM01" || !len.is_multiple_of(size) || len > LIMIT as u64 * size {
            return None;
        }
        let mut index = std::collections::HashMap::new();
        for i in 0..len / size {
            let mut h = [0; 24];
            file.seek(SeekFrom::Start(8 + i * size)).ok()?;
            file.read_exact(&mut h).ok()?;
            let id = u32::from_le_bytes(h[..4].try_into().ok()?);
            let tick = u32::from_le_bytes(h[4..8].try_into().ok()?);
            let key = u64::from_le_bytes(h[8..16].try_into().ok()?);
            let crc = u64::from_le_bytes(h[16..].try_into().ok()?);
            index.insert((id, tick), (32 + i * size, key, crc));
        }
        Some(Self {
            file,
            calibration,
            index,
        })
    }
    pub fn copy(&mut self, pair: &Pair, half: &mut [u8], depth: &mut [f32]) -> bool {
        let Some(&(offset, key, crc)) = self.index.get(&(pair.left.id, pair.left.tick)) else {
            return false;
        };
        let raw = bytemuck::cast_slice_mut(depth);
        key == (source(pair) ^ self.calibration)
            && self.file.seek(SeekFrom::Start(offset)).is_ok()
            && self.file.read_exact(half).is_ok()
            && self.file.read_exact(raw).is_ok()
            && digest(half, raw) == crc
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn folder(label: &str) -> PathBuf {
        let path = std::env::temp_dir().join(format!("warm-{label}-{}", std::process::id()));
        std::fs::create_dir(&path).unwrap();
        path
    }
    #[test]
    fn exact_inputs_only_and_owned_cleanup() {
        let dir = folder("corruption");
        let mut pair = Pair::fixture();
        let entry = Entry {
            id: 1,
            tick: 2,
            key: source(&pair) ^ 99,
            half: vec![127; HALF],
            depth: vec![314.; DEPTHS],
        };
        let scratch = Cache(vec![Arc::new(entry)]).publish(&dir).unwrap();
        let read = |pair: &Pair, k| {
            let mut h = vec![0; HALF];
            let mut z = vec![0.; DEPTHS];
            Reader::read(&dir, k).is_some_and(|mut r| r.copy(pair, &mut h, &mut z))
                && h[0] == 127
                && z[DEPTHS - 1] == 314.
        };
        assert!(read(&pair, 99));
        assert!(!read(&pair, 98));
        pair.left.tick += 1;
        assert!(!read(&pair, 99));
        pair.left.tick -= 1;
        pair.right.data[0] ^= 1;
        assert!(!read(&pair, 99));
        pair.right.data[0] ^= 1;
        let mut f = File::options().write(true).open(dir.join(NAME)).unwrap();
        f.seek(SeekFrom::Start(600)).unwrap();
        f.write_all(&[0]).unwrap();
        assert!(!read(&pair, 99));
        f.set_len(200).unwrap();
        assert!(!read(&pair, 99));
        drop(f);
        drop(scratch);
        std::fs::remove_dir(dir).unwrap();
    }
    #[test]
    #[ignore = "private saved recording and GPU. No scanner commands."]
    fn warm_replay() {
        use depthlab_usb::session::{self, Event};
        let root = Path::new(env!("CARGO_MANIFEST_DIR"))
            .ancestors()
            .nth(2)
            .unwrap();
        let model = Arc::new(crate::depth::model(root).unwrap());
        let dir = folder("replay");
        let mut worker = Worker::start(model.clone(), Default::default(), 550., true).unwrap();
        let mut pairs = crate::live::Pairer::default();
        let mut sample = vec![];
        let start = std::time::Instant::now();
        let csv =
            std::fs::read_to_string(std::env::var_os("DEPTHLAB_REPLAY_TRACE").unwrap()).unwrap();
        let mut rows = csv.lines().skip(1);
        let input = File::open(std::env::var_os("DEPTHLAB_REPLAY_TAKE").unwrap()).unwrap();
        session::parallel(
            input,
            |_, e| {
                if sample.len() >= 12 {
                    return Ok(());
                }
                if let Event::Usb(f) = e
                    && let Some(p) = pairs.accept(f)?
                    && crate::fine::row(rows.next().unwrap(), p.left.id, p.left.tick)?.is_some()
                {
                    // Offer every twelfth accepted frame at nominal 40 Hz.
                    let target = std::time::Duration::from_millis(worker.tracked as u64 * 25);
                    thread::sleep(target.saturating_sub(start.elapsed()));
                    let skip = sample.len() == 3;
                    if worker.tracked.is_multiple_of(12) {
                        sample.push((
                            p.left.id,
                            p.left.tick,
                            p.left.data.clone(),
                            p.right.data.clone(),
                            skip,
                        ));
                    }
                    worker.offer(
                        p,
                        model.rectified_rows(depthlab_stereo::tracking::Pose::identity()),
                        skip,
                    );
                }
                Ok(())
            },
            |_| Ok(()),
        )
        .unwrap();
        let cache = worker.finish();
        println!("{} of {} cached during replay", cache.0.len(), sample.len());
        assert!(cache.0.len() >= 2);
        let scratch = cache.publish(&dir).unwrap();
        let mut reader = Reader::open(&dir, &model).unwrap();
        let mut gpu = Matcher::calibrated(&model).unwrap();
        let cpu = depthlab_stereo::native::Rectifier::new(&model);
        let mut hits = 0;
        for (id, tick, l, r, skip) in sample {
            let mut pair = Pair::fixture();
            pair.left.id = id;
            pair.left.tick = tick;
            pair.left.data = l;
            pair.right.data = r;
            let mut h = vec![0; HALF];
            let mut z = vec![0.; DEPTHS];
            if reader.copy(&pair, &mut h, &mut z) {
                assert!(!skip);
                hits += 1;
                let mut y = vec![0; FULL];
                let mut fresh = vec![0.; DEPTHS];
                let mut half = vec![0; HALF];
                gpu.native(&pair.left.data, &pair.right.data, &mut y, &mut fresh)
                    .unwrap();
                crate::dense::reduce(&y, &mut half);
                assert!(z == fresh && half == h);
                // Compare against the original CPU warp + GPU matcher too.
                let pixels = cpu
                    .images(&pair.left.data, &pair.right.data)
                    .unwrap()
                    .into_iter()
                    .flatten()
                    .map(|v| v.round().max(1.) as u8 * u8::from(v >= 0.))
                    .collect::<Vec<_>>();
                assert_eq!(
                    pixels[..FULL]
                        .iter()
                        .zip(&y)
                        .filter(|(a, b)| a != b)
                        .count(),
                    0
                );
                gpu.process(&pixels, &mut fresh).unwrap();
                assert_eq!(z.iter().zip(&fresh).filter(|(a, b)| a != b).count(), 0);
            }
        }
        assert!(hits >= 2);
        drop(reader);
        drop(scratch);
        std::fs::remove_dir(dir).unwrap();
    }
}
