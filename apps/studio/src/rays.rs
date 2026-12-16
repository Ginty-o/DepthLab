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
    let mut w = BufWriter::new(File::create_new(path)?);
    w.write_all(b"DLRAYS01")?;
    w.write_all(&(m.baseline as f32).to_le_bytes())?;
    let maps = depthlab_stereo::native::Rectifier::new(&m);
    let mut n = 0usize;
    let mut saved = 0;
    let report = session::replay(File::open(take)?, |_, e| {
        if let Event::Usb(f) = e
            && let Some(pair) = pairs.accept(f)?
        {
            let p = pair.left;
            let Some(pose) = fine::row(rows.next().ok_or("missing pose")?, p.id, p.tick)? else {
                return Ok(());
            };
            n += 1;
            if !(n - 1).is_multiple_of(stride) {
                return Ok(());
            }
            saved += 1;
            w.write_all(&p.id.to_le_bytes())?;
            w.write_all(&p.tick.to_le_bytes())?;
            for a in m.rectified_rows(pose) {
                w.write_all(&a.to_le_bytes())?;
            }
            for data in maps.images(&p.data, &pair.right.data)? {
                let pixels = data
                    .into_iter()
                    .map(|v| v.round().max(1.) as u8 * u8::from(v >= 0.))
                    .collect::<Vec<_>>();
                w.write_all(&pixels)?;
            }
        }
        Ok(())
    })?;
    report.verify()?;
    if !report.link.is_some_and(session::Link::rapid) || rows.next().is_some() || saved == 0 {
        return Err("expected matching Rapid recording".into());
    }
    w.flush()?;
    println!("{saved} views of {n} baseline {}", m.baseline);
    Ok(())
}
