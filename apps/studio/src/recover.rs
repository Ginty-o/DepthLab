//! Recover gaps from one completed Rapid Finish. Sources are immutable.
use depthlab_stereo::{
    hybrid::{
        V,
        bridge::{Sample, recover},
    },
    markers,
};
use depthlab_usb::{
    Result,
    session::{self, Event},
};
use std::{
    fs::{self, File},
    io::Write,
    path::Path,
};
pub fn run(root: &Path, take: &Path, src: &Path, out: &Path) -> Result<()> {
    let audit = out.with_extension("audit.csv");
    if out.extension().is_none_or(|x| x != "csv") || out.exists() || audit.exists() {
        return Err("fresh CSV required".into());
    }
    let text = fs::read_to_string(src)?;
    let mut rows = text.lines();
    let header = rows.next().ok_or("header")?;
    let geom = fs::read_to_string(src.with_extension("").with_extension("geometry.csv"))?;
    let mut geo = geom.lines().skip(1);
    if !header.starts_with(
        "id,tick,points,status,support,rms,tx,ty,tz,qx,qy,qz,qw,imu_before,imu_after,take",
    ) || !src.to_string_lossy().ends_with(".poses.csv")
    {
        return Err("expected Finish .poses.csv".into());
    }
    let prefix = src;
    let mut map = vec![];
    for line in fs::read_to_string(prefix.with_extension("landmarks.csv"))?
        .lines()
        .skip(1)
    {
        let c: Vec<_> = line.split(',').collect();
        if c.len() != 4 || c[0].parse::<usize>()? != map.len() {
            return Err("landmark order".into());
        }
        let v = V::new(c[1].parse()?, c[2].parse()?, c[3].parse()?);
        if !v.iter().all(|x| x.is_finite()) {
            return Err("landmark coordinate".into());
        }
        map.push(v);
    }
    if !(5..=256).contains(&map.len()) {
        return Err("no locked constellation".into());
    }
    let model = super::depth::model(root)?;
    let mut pairs = super::live::Pairer::default();
    let mut samples = vec![];
    let mut lines = vec![];
    let mut gyro = vec![];
    let report = session::replay(File::open(take)?, |_, e| {
        match e {
            Event::Motion(m) => gyro.push((m.ticks, [m.axes[3], m.axes[4], m.axes[5]])),
            Event::Usb(f) => {
                if let Some(p) = pairs.accept(f)? {
                    let (id, tick) = (p.left.id, p.left.tick);
                    let raw = geo.next().ok_or("missing geometry")?;
                    let line = rows.next().ok_or("missing pose")?;
                    let mut s = Sample {
                        tick,
                        ..Default::default()
                    };
                    let pose = super::fine::row(line, id, tick)?;
                    let g = super::fine::row(raw, id, tick)?;
                    let c: Vec<_> = line.split(',').map(str::to_owned).collect();
                    if let Some(v) = g {
                        let rms = raw.split(',').nth(5).ok_or("rms")?.parse::<f32>()?;
                        if !rms.is_finite() || rms < 0. {
                            return Err("invalid RMS".into());
                        }
                        s.geo = Some((v, rms));
                    }
                    if c[3] == "lost" && c[2].parse::<usize>()? >= 4000 {
                        s.dots = markers::windowed(&model, &p.left.data, &p.right.data);
                        s.extra = markers::oblique(&model, &p.left.data, &p.right.data);
                    } else if c[3] == "ok" {
                        s.anchor = pose
                    } else {
                        s.geo = None
                    }
                    samples.push(s);
                    lines.push(c);
                }
            }
            _ => (),
        }
        Ok(())
    })?;
    report.verify()?;
    if !report.link.is_some_and(session::Link::rapid)
        || geo.next().is_some()
        || rows.next().is_some()
    {
        return Err("single matching Rapid recording required".into());
    }
    let mut log =
        String::from("tick,original,standard,oblique,reason,matches,additional_candidates,fit\n");
    let mut csv = format!("{header}\n");
    let mut count = 0;
    for ((s, mut c), d) in samples
        .iter()
        .zip(lines)
        .zip(recover(&samples, &map, &gyro))
    {
        log += &format!(
            "{},{},{},{},{},{},{},{}\n",
            s.tick,
            c[3],
            s.dots.len(),
            s.extra.len(),
            d.reason,
            d.matches,
            d.extra,
            d.residual
        );
        if let Some(p) = d.pose {
            if c[3] != "lost" {
                return Err("non-gap".into());
            }
            count += 1;
            c[3] = "ok".into();
            let t = p.translation.vector;
            let q = p.rotation.quaternion();
            for (a, x) in c[6..13].iter_mut().zip([t.x, t.y, t.z, q.i, q.j, q.k, q.w]) {
                *a = x.to_string()
            }
            c[4] = d.matches.to_string();
            c[5] = if d.matches >= 3 {
                d.residual
            } else {
                s.geo.unwrap().1
            }
            .to_string();
        }
        csv += &c.join(",");
        csv.push('\n');
    }
    File::create_new(audit)?.write_all(log.as_bytes())?;
    File::create_new(out)?.write_all(csv.as_bytes())?;
    println!("{count} extra poses");
    Ok(())
}
