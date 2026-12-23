//! Offline only. Apply to one supported stationary burst, including dark lead/trail.
use depthlab_stereo::{
    Model,
    laser::{Table, repeat, supported, surfaces},
};
use depthlab_usb::{Result, wifi::laser::records};
use std::{
    fs::File,
    io::{BufWriter, Write},
};
fn main() -> Result<()> {
    let mut args = std::env::args_os().skip(1);
    let data = File::open(
        args.next()
            .ok_or("expected dump, FAST, plane table (or -), optional output PLY")?,
    )?;
    let m = Model::new(&depthlab_calibration::Rig::from_ccf(
        args.next().ok_or("expected FAST")?.as_ref(),
    )?)?;
    let path = args.next().ok_or("expected plane table or -")?;
    let table = if path == "-" {
        None
    } else {
        Some(Table::read(&std::fs::read(path)?).ok_or("unknown plane table")?)
    };
    let mut frames = vec![];
    let mut leading = 0;
    let mut trailing = 0;
    let n = records::replay(data, |v| {
        let [l, r] = v.eyes.each_ref().map(Vec::len);
        if l + r == 0 {
            if frames.is_empty() {
                leading += 1
            } else {
                trailing += 1
            }
            return Ok(());
        }
        if frames.len() >= 64 || leading < 4 || trailing != 0 {
            return Err("expected one short contiguous burst".into());
        }

        let planes = surfaces(&m, &v.eyes, table.as_ref());
        println!("frame {} rays {l}/{r}, surfaces {}", v.id, planes.len());
        let mut sample = vec![];
        for s in planes {
            println!(
                "  {:?} axis {:.2} mm, {} unique",
                s.peaks,
                s.axis_mm(),
                s.samples.len()
            );
            sample.extend(s.samples);
        }
        frames.push(sample);
        Ok(())
    })?;
    let cloud = repeat(&m, &frames);
    println!(
        "{n} events, {} active, {} repeated",
        frames.len(),
        cloud.len()
    );
    if frames.is_empty() {
        return Ok(());
    }
    if trailing < 4 {
        return Err("missing dark trailer".into());
    }
    let cloud = supported(&cloud);
    println!(
        "{} on supported stripes, empty prefix/suffix {leading}/{trailing}",
        cloud.len()
    );
    if cloud.len() < 300 {
        return Err("insufficient evidence".into());
    }
    let mut rows = [0usize; 25];
    let mut range = [(90f64, -90f64); 2];
    let mut z = vec![];
    for p in &cloud {
        if let Some(i) = p.table_row {
            rows[i] += 1
        }
        for (i, r) in range.iter_mut().enumerate() {
            let angle = p.xyz[i].atan2(p.xyz.z).to_degrees();
            r.0 = r.0.min(angle);
            r.1 = r.1.max(angle);
        }
        z.push(p.xyz.z);
    }
    z.sort_by(f64::total_cmp);
    println!(
        "observed angular envelope {range:.2?} degrees, Z percentiles {:?}",
        [5, 50, 95].map(|i| z[z.len() * i / 100])
    );
    println!("{} tentative labels {rows:?}", rows.iter().sum::<usize>());
    if let Some(path) = args.next() {
        let mut ply = BufWriter::new(File::create_new(path)?);
        writeln!(
            ply,
            "ply\nformat ascii 1.0\ncomment fixed stereo mm, table_row tentative or -1\nelement vertex {}\nproperty float x\nproperty float y\nproperty float z\nproperty float score\nproperty int table_row\nend_header",
            cloud.len()
        )?;
        for p in cloud {
            writeln!(
                ply,
                "{:.4} {:.4} {:.4} {:.5} {}",
                p.xyz.x,
                p.xyz.y,
                p.xyz.z,
                p.score,
                p.table_row.map_or(-1, |i| i as i32)
            )?;
        }
        ply.flush()?;
    }
    Ok(())
}
