//! Local troubleshooting samples. Two native planes per channel, no USB headers.
use super::*;
use std::{collections::VecDeque, io::Write, sync::Arc};
type Window = VecDeque<[Arc<Vec<u8>>; 3]>;
pub struct Sampler {
    folder: PathBuf,
    seen: [bool; 8],
}
impl Sampler {
    pub fn new(mut folder: PathBuf) -> Self {
        let mut name = folder.into_os_string();
        name.push("-samples");
        folder = name.into();
        Self {
            folder,
            seen: [false; 8],
        }
    }
    // Runs on the fitting worker. The USB producer uses a nonblocking handoff.
    pub fn offer(&mut self, r: &feed::Reading, q: &Window) {
        let n = r.hints.iter().map(|h| h.count).sum::<usize>();
        let slot = if let Some(p) = r.pose.filter(|_| r.errors.iter().all(|x| *x <= 1.8)) {
            if n < 120 {
                5
            } else {
                Progress::default().sector(p)
            }
        } else if n >= 80 {
            6
        } else if n >= 24 {
            7
        } else {
            return;
        };
        if self.seen[slot] {
            return;
        }
        self.seen[slot] = true;
        if let Err(e) = self.write(slot, q) {
            eprintln!("sample {slot} skipped: {e}");
        }
    }
    fn write(&self, slot: usize, q: &Window) -> Result<()> {
        std::fs::create_dir_all(&self.folder)?;
        let mut f = std::fs::File::create_new(self.folder.join(format!("{slot}.planes")))?;
        for b in q.iter().flatten() {
            f.write_all(b)?;
        }
        Ok(())
    }
}
pub fn replay(rig: &Rig, folder: &Path) -> Result<()> {
    let mut read = 0;
    for slot in 0..8 {
        let path = folder.join(format!("{slot}.planes"));
        if !path.try_exists()? {
            continue;
        }
        let sizes = [1536 * 1263, 1536 * 1263, 1920 * 1200];
        let bytes = std::fs::read(path)?;
        if bytes.len() != 2 * sizes.iter().sum::<usize>() {
            return Err("invalid plane file".into());
        }
        let mut data = &bytes[..];
        let q = (0..2)
            .map(|_| sizes.map(|n| Arc::new(data.split_off(..n).unwrap().to_vec())))
            .collect();
        let r = feed::inspect(rig, &q, Instant::now());
        println!(
            "sample={slot} sites={:?} rms={:.3?} tilt={:.1?}",
            r.hints.map(|h| h.count),
            r.errors,
            r.pose.map(relative_tilt)
        );
        read += 1;
    }
    if read == 0 {
        return Err("no samples".into());
    }
    Ok(())
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn two_triples_roundtrip_and_reject_truncation() {
        let base = std::env::temp_dir().join(format!(
            "depthlab-samples-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        let s = Sampler::new(base);
        let q = (0..2)
            .map(|j| [1536 * 1263, 1536 * 1263, 1920 * 1200].map(|n| Arc::new(vec![180 + j; n])))
            .collect();
        s.write(0, &q).unwrap();
        assert!(s.write(0, &q).is_err());
        let rig = synthetic::reference();
        replay(&rig, &s.folder).unwrap();
        let path = s.folder.join("0.planes");
        std::fs::write(&path, [1]).unwrap();
        assert!(replay(&rig, &s.folder).is_err());
        std::fs::remove_file(path).unwrap();
        std::fs::remove_dir(s.folder).unwrap();
    }
}
