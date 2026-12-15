use depthlab_stereo::{
    gpu::Preview,
    tracking::{graph, rectified},
};
use depthlab_usb::{
    Result,
    session::{self, Event},
};
use std::{fs::File, io::Write, path::Path};
pub fn run(
    root: &Path,
    take: &Path,
    csv: &Path,
    out: &Path,
    anchored: bool,
    model: bool,
) -> Result<()> {
    let text = std::fs::read_to_string(csv)?;
    let mut lines = text.lines();
    let header = lines.next().ok_or("missing header")?;
    if !header.starts_with(
        "id,tick,points,status,support,rms,tx,ty,tz,qx,qy,qz,qw,imu_before,imu_after,take",
    ) || out.exists()
        || out.with_extension("graph.txt").exists()
    {
        return Err("expected pose table and new destination".into());
    }
    let rows: Vec<_> = lines.collect();
    let count = rows
        .iter()
        .filter(|l| l.split(',').nth(3) == Some("ok"))
        .count();
    let step = count.div_ceil(46).max(1);
    let mut keys = vec![];
    let mut poses = vec![];
    let mut ids = vec![];
    let m = super::depth::model(root)?;
    let mut gpu = Preview::detailed()?;
    let mut pairs = super::live::Pairer::default();
    let mut k = 0;
    let report = session::replay(File::open(take)?, |_, event| {
        if let Event::Usb(f) = event
            && let Some(pair) = pairs.accept(f)?
        {
            if let Some(p) = super::fine::row(
                rows.get(k).ok_or("short pose file")?,
                pair.left.id,
                pair.left.tick,
            )? {
                let j = poses.len();
                if j.is_multiple_of(step) || j + 1 == count {
                    let pts = gpu.compute(&m, &pair.left.data, &pair.right.data)?;
                    keys.push(graph::Key::new(j, p, rectified(&m, &pts)));
                }
                poses.push(p);
                ids.push(k);
            }
            k += 1;
        }
        Ok(())
    })?;
    report.verify()?;
    if !report.link.is_some_and(session::Link::rapid) || k != rows.len() {
        return Err("expected one complete Rapid trajectory".into());
    }
    let message = if model {
        graph::refine_model(&mut keys, &mut poses)?
    } else {
        graph::refine(&keys, &mut poses, anchored)?
    };
    let mut result: Vec<_> = rows.iter().map(|s| s.to_string()).collect();
    for (i, p) in ids.into_iter().zip(poses) {
        let mut c: Vec<_> = rows[i].split(',').map(str::to_owned).collect();
        let t = p.translation.vector;
        let q = p.rotation.quaternion();
        for (field, x) in c[6..13].iter_mut().zip([t.x, t.y, t.z, q.i, q.j, q.k, q.w]) {
            *field = x.to_string();
        }
        result[i] = c.join(",");
    }
    writeln!(File::create_new(out)?, "{header}\n{}", result.join("\n"))?;
    writeln!(
        File::create_new(out.with_extension("graph.txt"))?,
        "{message}"
    )?;
    println!("{message}");
    Ok(())
}
