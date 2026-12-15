//! Calibrated RGB-D observations for offline feature checks. No pose input to projection.
use depthlab_stereo::{
    gpu::Preview,
    tracking::{Pose, rectified},
};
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
pub fn run(root: &Path, take: &Path, poses: &Path, out: &Path) -> Result<()> {
    let m = super::depth::model(root)?;
    let mut gpu = Preview::detailed()?;
    let csv = std::fs::read_to_string(poses)?;
    let mut rows = csv.lines().skip(1);
    let mut pairs = super::live::Pairer::default();
    let mut frames = BTreeMap::<u32, super::photo::Frame>::new();
    let mut times = BTreeMap::new();
    let mut links = vec![];
    let view = m.view(Pose::identity());
    std::fs::create_dir(out)?;
    let mut meta = BufWriter::new(File::create_new(out.join("frames.csv"))?);
    writeln!(meta, "id,tick,color,dt")?;
    let report = session::replay(File::open(take)?, |_, e| {
        if let Event::Usb(f) = e {
            if f.channel == 2 {
                frames.entry(f.id).or_default().capture(f.ticks, f.packet)?;
                times.insert(f.id, f.ticks);
            }
            if frames.len() > 128 {
                return Err("use a short Rapid recording".into());
            }
            if let Some(p) = pairs.accept(f)? {
                let row = rows.next().ok_or("short poses")?;
                super::fine::row(row, p.left.id, p.left.tick)?;
                if let Some(id) = row.split(',').nth(16).filter(|v| !v.is_empty())
                    && row.split(',').nth(3) != Some("control")
                {
                    let id: u32 = id.parse()?;
                    let t = p.left.tick;
                    frames
                        .entry(id)
                        .or_default()
                        .match_pose(t, Pose::identity())?;
                    let points = gpu.compute(&m, &p.left.data, &p.right.data)?;
                    let mut file = BufWriter::new(File::create_new(out.join(format!("{id}.xyz")))?);
                    for (point, v) in points.iter().zip(rectified(&m, &points)) {
                        if let Some([x, y, _]) = m.texture_pixel(&view, point.xyz) {
                            for a in [x, y, v.x, v.y, v.z, point.confidence] {
                                file.write_all(&a.to_le_bytes())?
                            }
                        }
                    }
                    file.flush()?;
                    links.push((p.left.id, t, id));
                }
            }
        }
        Ok(())
    })?;
    report.verify()?;
    if !report.link.is_some_and(session::Link::rapid) || rows.next().is_some() {
        return Err("require matching Rapid pose table".into());
    }
    for (pair, t, id) in links {
        if let Some(u) = times.get(&id) {
            let dt = u.wrapping_sub(t) as i32;
            if dt.unsigned_abs() <= 25 {
                writeln!(meta, "{pair},{t},{id},{dt}")?;
            }
        }
    }
    meta.flush()?;
    let mut count = 0;
    for (id, f) in frames {
        if let Ok((image, _)) = f.checked() {
            File::create_new(out.join(format!("{id}.nv12")))?.write_all(image)?;
            count += 1;
        }
    }
    println!("{count} synchronized exposures out of {}", times.len());
    Ok(())
}
