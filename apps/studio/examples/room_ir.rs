//! Inspect a stationary full-frame Wi-Fi image dump, with no device I/O.
use depthlab_stereo::{
    Model,
    tracking::{Pose, rectified, room::temporal::Temporal},
};
use depthlab_usb::{
    Result,
    wifi::{decode, images},
};
fn main() -> Result<()> {
    let mut args = std::env::args_os().skip(1);
    let path = args
        .next()
        .ok_or("expected raw camera file and FAST folder")?;
    let m = Model::new(&depthlab_calibration::Rig::from_ccf(
        args.next().ok_or("missing FAST")?.as_ref(),
    )?)?;
    let mut t = Temporal::default();
    let mut left = vec![];
    let mut group = vec![];
    let mut index = 0;
    let stats = images::replay(std::fs::File::open(path)?, |v| {
        if !v.stereo {
            return Ok(());
        }
        decode::frames(true, v.id, v.ticks, v.jpeg, |fr| {
            if fr.channel == 0 {
                left = fr.packet[1536..].to_vec();
                return Ok(());
            }
            let pair = m.prepare(&left, &fr.packet[1536..])?;
            // E196 operator-supported reference and two equally sized dark controls.
            if (12..19).contains(&index) || (26..33).contains(&index) || (42..49).contains(&index) {
                group.push(pair.clone());
                if group.len() == 7 {
                    let mean = depthlab_stereo::gpu::Rectified::stationary_mean(&group)?;
                    let wall =
                        depthlab_stereo::tracking::room::temporal::stationary_wall(&m, &mean);
                    let mut z: Vec<_> = rectified(&m, &wall)
                        .into_iter()
                        .filter(|p| {
                            let u = 768. + 1320. * p.x / p.z;
                            let v = 632. + 1320. * p.y / p.z;
                            (550. ..980.).contains(&u) && (600. ..1070.).contains(&v)
                        })
                        .map(|p| p.z)
                        .collect();
                    z.sort_by(f32::total_cmp);
                    println!(
                        "group ending {index}, all {} region {} median {:?}",
                        wall.len(),
                        z.len(),
                        z.get(z.len() / 2)
                    );
                    group.clear()
                }
            }
            index += 1;
            let before = t.measured;
            let pts = t.update(&m, v.id, Pose::identity(), &pair);
            let mut z: Vec<_> = rectified(&m, &pts)
                .into_iter()
                .filter(|p| {
                    let u = 768. + 1320. * p.x / p.z;
                    let v = 632. + 1320. * p.y / p.z;
                    (550. ..980.).contains(&u) && (600. ..1070.).contains(&v)
                })
                .map(|p| p.z)
                .collect();
            z.sort_by(f32::total_cmp);
            println!(
                "{} {} {} {} {:.1}",
                v.id,
                t.measured - before,
                pts.len(),
                z.len(),
                z.get(z.len() / 2).unwrap_or(&0.)
            );
            Ok(())
        })
    })?;
    println!("{} pairs, {} stacks", stats.stereo, t.stationary);
    Ok(())
}
