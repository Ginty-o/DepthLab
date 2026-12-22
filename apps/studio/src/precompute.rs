//! Best-effort overlap with capture. Only accept a result for the same
//! calibration and exact raw pair. The offline trace alone selects the poses.
use super::live::Pair;
use depthlab_stereo::{
    Model,
    dense::{DEPTHS, FULL, HALF, Matcher, calibration_key},
};
use std::{
    hash::{DefaultHasher, Hasher},
    sync::{Arc, mpsc},
    thread,
};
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
                    let free = super::fair::detail_memory();
                    cache.trim(free);
                    if free < 5 << 30 {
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
                    let keep = reuse && save && free >= 8 << 30 && cache.0.try_reserve(1).is_ok();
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
impl Cache {
    // These are discardable matches. Cull alternate views first to preserve
    // temporal coverage, then release the remainder before raw capture suffers.
    fn trim(&mut self, free: u64) {
        if free < 5 << 30 {
            self.0.clear();
        } else if free < 8 << 30 && !self.0.is_empty() {
            let mut keep = true;
            self.0.retain(|_| {
                keep = !keep;
                keep
            });
        }
    }
    pub fn copy(
        &mut self,
        pair: &Pair,
        calibration: u64,
        half: &mut [u8],
        depth: &mut [f32],
    ) -> bool {
        let Some(i) = self
            .0
            .iter()
            .position(|e| (e.id, e.tick) == (pair.left.id, pair.left.tick))
        else {
            return false;
        };
        let e = self.0.swap_remove(i);
        if e.key != source(pair) ^ calibration
            || e.half.len() != half.len()
            || e.depth.len() != depth.len()
        {
            return false;
        }
        half.copy_from_slice(&e.half);
        depth.copy_from_slice(&e.depth);
        true
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use std::{fs::File, path::Path};

    #[test]
    fn exact_inputs_only_and_consumed_once() {
        let mut pair = Pair::fixture();
        let entry = Arc::new(Entry {
            id: 1,
            tick: 2,
            key: source(&pair) ^ 99,
            half: vec![127; HALF],
            depth: vec![314.; DEPTHS],
        });
        let read = |p: &Pair, k| {
            let mut h = vec![0; HALF];
            let mut z = vec![0.; DEPTHS];
            let mut cache = Cache(vec![entry.clone()]);
            cache.copy(p, k, &mut h, &mut z)
                && h[0] == 127
                && z[DEPTHS - 1] == 314.
                && !cache.copy(p, k, &mut h, &mut z)
        };
        assert!(read(&pair, 99));
        assert!(!read(&pair, 98));
        pair.left.tick += 1;
        assert!(!read(&pair, 99));
        pair.left.tick -= 1;
        pair.right.data[0] ^= 1;
        assert!(!read(&pair, 99));
        let mut cache = Cache(vec![entry; 10]);
        cache.trim(20 << 30);
        assert_eq!(cache.0.len(), 10);
        cache.trim(7 << 30);
        assert_eq!(cache.0.len(), 5);
        cache.trim(4 << 30);
        assert!(cache.0.is_empty());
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
        let mut reader = cache;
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
            if reader.copy(&pair, calibration_key(&model), &mut h, &mut z) {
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
    }
}
