//! Offline stereo evidence for a world-space plane sweep.
use super::{depth, fine, live};
use depthlab_usb::{
    Result,
    session::{self, Event},
};
use std::{
    fs::File,
    io::{BufWriter, Write},
    path::Path,
};
pub fn export(root: &Path, take: &str, poses: &str, path: &str, stride: usize) -> Result<()> {
    if stride == 0 {
        return Err("expected positive stride".into());
    }
    let m = depth::model(root)?;
    let csv = std::fs::read_to_string(poses)?;
    let mut rows = csv.lines().skip(1);
    let mut pairs = live::Pairer::default();
    let mut w = Writer::new(&m, Path::new(path))?;
    let mut n = 0usize;
    let mut saved = 0;
    let report = session::replay(File::open(take)?, |_, e| {
        if let Event::Usb(f) = e
            && let Some(pair) = pairs.accept(f)?
        {
            let p = &pair.left;
            let Some(pose) = fine::row(rows.next().ok_or("missing pose")?, p.id, p.tick)? else {
                return Ok(());
            };
            n += 1;
            if !(n - 1).is_multiple_of(stride) {
                return Ok(());
            }
            saved += 1;
            w.add(&m, &pair, pose)?;
        }
        Ok(())
    })?;
    report.verify()?;
    if !report.link.is_some_and(session::Link::rapid) || rows.next().is_some() || saved == 0 {
        return Err("expected matching Rapid recording".into());
    }
    w.finish()?;
    println!("{saved} views of {n} baseline {}", m.baseline);
    Ok(())
}

pub(crate) struct Writer {
    file: BufWriter<File>,
    maps: depthlab_stereo::native::Rectifier,
}
impl Writer {
    pub(crate) fn new(model: &depthlab_stereo::Model, path: &Path) -> Result<Self> {
        let mut file = BufWriter::new(File::create_new(path)?);
        file.write_all(b"DLRAYS01")?;
        file.write_all(&(model.baseline as f32).to_le_bytes())?;
        Ok(Self {
            file,
            maps: depthlab_stereo::native::Rectifier::new(model),
        })
    }
    pub(crate) fn add(
        &mut self,
        model: &depthlab_stereo::Model,
        pair: &live::Pair,
        pose: depthlab_stereo::tracking::Pose,
    ) -> Result<()> {
        self.file.write_all(&pair.left.id.to_le_bytes())?;
        self.file.write_all(&pair.left.tick.to_le_bytes())?;
        for a in model.rectified_rows(pose) {
            self.file.write_all(&a.to_le_bytes())?;
        }
        for data in self.maps.images(&pair.left.data, &pair.right.data)? {
            let pixels = data
                .into_iter()
                .map(|v| v.round().max(1.) as u8 * u8::from(v >= 0.))
                .collect::<Vec<_>>();
            self.file.write_all(&pixels)?;
        }
        Ok(())
    }
    pub(crate) fn finish(mut self) -> Result<()> {
        self.file.flush()?;
        Ok(())
    }
}
