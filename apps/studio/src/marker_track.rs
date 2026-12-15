//! Independent pose table from raw USB stereo. Skip unobserved frames, never extrapolate.
use depthlab_stereo::{markers, tracking::Pose};
use depthlab_usb::{
    Result,
    session::{self, Event},
};
use std::{fs::File, io::Write, path::Path};
pub fn run(root: &Path, take: &Path, stride: usize, out: &Path, fast: bool) -> Result<()> {
    if stride == 0 || out.exists() {
        return Err("expected positive stride and fresh output".into());
    }
    let m = super::depth::model(root)?;
    let mut pairs = super::live::Pairer::default();
    let mut csv = String::from(
        "id,tick,points,status,support,rms,tx,ty,tz,qx,qy,qz,qw,imu_before,imu_after,take,texture_id,texture_dt_ticks\n",
    );
    let mut reference: Option<(Vec<_>, Pose)> = None;
    let mut prev = Pose::identity();
    let mut n = 0usize;
    let mut accepted = 0;
    let audit = session::replay(File::open(take)?, |_, e| {
        if let Event::Usb(f) = e
            && let Some(pair) = pairs.accept(f)?
        {
            let mut row = "0,weak,0,,,,,,,,".to_owned();
            if n.is_multiple_of(stride) {
                let detect = if fast {
                    markers::windowed
                } else {
                    markers::triangulate
                };
                let pts = detect(&m, &pair.left.data, &pair.right.data);
                let fix = if let Some((ref cloud, pose)) = reference {
                    markers::register(cloud, &pts, pose.inverse() * prev)
                        .or_else(|| {
                            let recovered = markers::relocate(cloud, &pts);
                            if recovered.is_some() {
                                println!("pair {n} reacquired by geometry");
                            }
                            recovered
                        })
                        .map(|(rel, count, rms)| (pose * rel, count, rms))
                } else {
                    markers::register(&pts, &pts, Pose::identity())
                        .map(|(_, count, _)| (Pose::identity(), count, 0.))
                };
                if let Some((p, count, rms)) = fix {
                    let t = p.translation.vector;
                    let q = p.rotation.quaternion();
                    row = format!(
                        "{},ok,{count},{rms},{},{},{},{},{},{},{}",
                        pts.len(),
                        t.x,
                        t.y,
                        t.z,
                        q.i,
                        q.j,
                        q.k,
                        q.w
                    );
                    println!(
                        "pair {n} matched {count}/{} rms {rms:.4} translation {:.4}",
                        pts.len(),
                        t.norm()
                    );
                    accepted += 1;
                    if reference.as_ref().is_none_or(|(_, base)| {
                        !fast && (base.inverse() * p).translation.vector.norm() > 0.5
                    }) {
                        reference = Some((pts, p));
                    }
                    prev = p;
                } else {
                    row = format!("{},lost,0,,,,,,,,", pts.len());
                    println!("pair {n} rejected {} candidates", pts.len());
                }
            }
            csv += &format!("{},{},{row},,,1,,\n", pair.left.id, pair.left.tick);
            n += 1;
        }
        Ok(())
    })?;
    audit.verify()?;
    if accepted < 2 {
        return Err("insufficient marker locks".into());
    }
    File::create_new(out)?.write_all(csv.as_bytes())?;
    Ok(())
}
