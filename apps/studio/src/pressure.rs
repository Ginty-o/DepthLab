//! Offline replay with concurrent CPU viewport raster and a temporary sequential write.
use super::{Shared, Source, run, write_trace};
use depthlab_usb::Result;
use std::{
    fs::File,
    io::{Read, Write},
    path::Path,
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    },
    thread,
    time::{Duration, Instant},
};

pub(super) struct Mirror {
    pub input: File,
    pub scratch: Option<File>,
    pub bytes: u64,
    pub write_time: Duration,
}
impl Read for Mirror {
    fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
        let n = self.input.read(buf)?;
        if let Some(f) = self.scratch.as_mut() {
            let now = Instant::now();
            f.write_all(&buf[..n])?;
            self.write_time += now.elapsed();
            self.bytes += n as u64;
        }
        Ok(n)
    }
}

pub fn pressure(root: &Path, take: &Path, out: &Path, mode: &str) -> Result<()> {
    let mut header = [0; 9];
    File::open(take)?.read_exact(&mut header)?;
    if &header[..8] != b"DLFR0002" || !(3..=5).contains(&header[8]) {
        return Err("expected Rapid recording".into());
    }
    let stats = Shared::default();
    let scratch = out.with_extension("scratch");
    if out.exists()
        || ["stages.csv", "arrival.csv", "workers.txt"]
            .iter()
            .any(|ext| out.with_extension(ext).exists())
    {
        return Err("choose a new trace stem".into());
    }
    {
        let mut s = stats.lock().unwrap();
        s.burst = mode == "--pressure-burst";
        s.recorded = mode == "--pressure-recorded";
        s.detail_retry = true;
        s.recovery = depthlab_stereo::tracking::Recovery::Map;
        s.dense_preview = true;
        s.far = 550.;
        s.mirror = Some(File::create_new(&scratch)?);
    }
    let done = Arc::new(AtomicBool::new(false));
    let stop = done.clone();
    let ui = stats.clone();
    let draw = thread::spawn(move || {
        let feed = ui.lock().unwrap().fusion.clone();
        let mut scene = None;
        let mut frames = 0;
        let mut raster = Duration::ZERO;
        while !stop.load(Ordering::Acquire) {
            let now = Instant::now();
            let view = ui.lock().unwrap().view;
            if let Some(next) = feed.lock().unwrap().surface.take() {
                scene = Some(next)
            }
            if let (Some(mesh), Some(v)) = (&mut scene, view) {
                mesh.scanner_view(v);
                let t = Instant::now();
                std::hint::black_box(mesh.render(1280, 720));
                raster += t.elapsed();
                frames += 1;
            }
            thread::sleep(Duration::from_millis(33).saturating_sub(now.elapsed()));
        }
        println!("raster frames {frames} total {raster:?}");
    });
    let result = run(
        root.to_owned(),
        Source::Replay(take.to_owned()),
        Arc::default(),
        stats.clone(),
        None,
    );
    done.store(true, Ordering::Release);
    drop(stats.lock().unwrap().mirror.take());
    std::fs::remove_file(scratch)?;
    draw.join().map_err(|_| "raster panic")?;
    result?;
    let s = stats.lock().unwrap();
    write_trace(&s, out)?;
    write(&s, out)
}

pub(super) fn write(s: &super::Stats, path: &Path) -> Result<()> {
    let mut f = std::io::BufWriter::new(File::create_new(path.with_extension("stages.csv"))?);
    writeln!(
        f,
        "id,queue_us,prepare_us,prepared_wait_us,stereo_us,transfer_compute_us,pose_wait_us,pose_us,publish_us,total_us"
    )?;
    for (row, stages) in s.trace.iter().zip(&s.stages) {
        write!(f, "{}", row.0)?;
        for d in stages {
            write!(f, ",{}", d.as_micros())?;
        }
        writeln!(f)?;
    }
    f.flush()?;
    let mut arrivals =
        std::io::BufWriter::new(File::create_new(path.with_extension("arrival.csv"))?);
    writeln!(arrivals, "id,arrival_us,queue_drop")?;
    for &(id, dt, dropped) in &s.arrivals {
        writeln!(arrivals, "{id},{},{dropped}", dt.as_micros())?;
    }
    arrivals.flush()?;
    let feed = s.fusion.lock().unwrap();
    let mut summary = File::create_new(path.with_extension("workers.txt"))?;
    writeln!(
        summary,
        "viewport_calls={} viewport_us={} fusion_views={} fusion_us={} mesh_updates={} mesh_us={}",
        s.ui_calls,
        s.ui_time.as_micros(),
        feed.frames,
        feed.compute.as_micros(),
        feed.revisions,
        feed.publish.as_micros()
    )?;

    writeln!(
        summary,
        "input_pairs={} input_gaps={} preview_queue_drops={} tracked={} lost={}",
        s.received, s.input_gaps, s.preview_drops, s.tracked, s.lost
    )?;
    println!("fusion {:?} mesh publish {:?}", feed.compute, feed.publish);
    Ok(())
}
