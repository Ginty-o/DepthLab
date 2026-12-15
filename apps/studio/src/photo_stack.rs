//! Export accepted, close-in-time color exposures and their calibrated plane maps.
//! Analysis only. Never feed the photo warp back into metric geometry.
use crate::{fine, photo::Frame};
use depthlab_usb::{
    Result,
    session::{self, Event},
};
use std::{
    collections::BTreeMap,
    fs::File,
    io::{BufWriter, Write},
    path::Path,
};
pub fn run(root: &Path, args: &[String]) -> Result<()> {
    let [take, csv, out, values @ ..] = args else {
        return Err("expected TAKE POSES NEW_DIR CX CY CZ NX NY NZ".into());
    };
    if values.len() != 6 {
        return Err("expected plane origin and normal".into());
    }
    let mut a = [0.; 6];
    for (v, s) in a.iter_mut().zip(values) {
        *v = s.parse()?;
    }
    let plane = depthlab_stereo::native::basis(a)?;
    let m = super::depth::model(root)?;
    let data = std::fs::read_to_string(csv)?;
    let mut rows = data.lines().skip(1);
    let mut pairs = super::live::Pairer::default();
    let mut frames: BTreeMap<u32, Frame> = BTreeMap::new();
    let report = session::replay(File::open(take)?, |_, event| {
        let Event::Usb(f) = event else { return Ok(()) };
        if f.channel == 2 {
            frames.entry(f.id).or_default().capture(f.ticks, f.packet)?;
        }
        if let Some(p) = pairs.accept(f)? {
            let line = rows.next().ok_or("missing pose row")?;
            if let Some(pose) = fine::row(line, p.left.id, p.left.tick)?
                && let Some(id) = line.split(',').nth(16).filter(|s| !s.is_empty())
            {
                frames
                    .entry(id.parse()?)
                    .or_default()
                    .match_pose(p.left.tick, pose)?;
            }
        }
        if frames.len() > 128 {
            return Err("use a short single Rapid recording".into());
        }
        Ok(())
    })?;
    report.verify()?;
    if rows.next().is_some() || !report.link.is_some_and(session::Link::rapid) {
        return Err("expected one matching Rapid recording".into());
    }
    let dir = Path::new(out);
    std::fs::create_dir(dir)?;
    let mut n = 0;
    let mut eyes = File::create_new(dir.join("eyes.csv"))?;
    writeln!(eyes, "frame,x,y,z")?;
    for (id, frame) in frames {
        let Ok((bytes, pose)) = frame.checked() else {
            continue;
        };
        let view = m.view(pose);
        let eye = plane.inverse_transform_point(&m.texture_eye(&view).into());
        writeln!(eyes, "{id},{},{},{}", eye.x, eye.y, eye.z)?;
        let mut map = BufWriter::new(File::create_new(dir.join(format!("{id}.xy")))?);
        for y in 0..800 {
            for x in 0..820 {
                let p =
                    plane.transform_point(&[41. - x as f32 * 0.1, 40. - y as f32 * 0.1, 0.].into());
                let q = m
                    .texture_pixel(&view, p.coords.into())
                    .ok_or("plane behind camera")?;
                for v in &q[..2] {
                    map.write_all(&v.to_le_bytes())?;
                }
            }
        }
        map.flush()?;
        File::create_new(dir.join(format!("{id}.nv12")))?.write_all(bytes)?;
        n += 1;
    }
    println!("{n} verified color frames, 820x800 plane maps at 0.10 mm");
    if n < 2 {
        return Err("insufficient synchronized views".into());
    }
    Ok(())
}
