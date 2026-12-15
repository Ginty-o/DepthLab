//! Offline session export. Stage small numeric tables until the entire input verifies.
use crate::Result;
use depthlab_usb::session::{self, Event};
use std::{fs::File, io::Write, path::Path};
pub fn replay(input: &Path, output: Option<&Path>, tables: bool) -> Result<()> {
    let mut frames = b"channel,id,ticks,host_us,imu_before,imu_after\n".to_vec();
    let mut imu = b"host_us,ticks,axis0,axis1,axis2,axis3,axis4,axis5\n".to_vec();
    let mut cooling =
        b"host_us,target,feedback_raw,cpu,girder,mono_a,mono_b,color_raw,blocked,mipi,power\n"
            .to_vec();
    let report = session::indexed(
        File::open(input)?,
        |us, event| {
            if tables {
                match event {
                    Event::Motion(m) => {
                        let [a, b, c, d, e, f] = m.axes;
                        writeln!(imu, "{us},{},{a},{b},{c},{d},{e},{f}", m.ticks)?;
                    }
                    Event::Cooling(
                        [
                            target,
                            raw,
                            cpu,
                            support,
                            left,
                            right,
                            color,
                            blocked,
                            mipi,
                            power,
                        ],
                    ) => {
                        if cooling.len() > 1024 * 1024 {
                            return Err("telemetry export limit".into());
                        }
                        writeln!(
                            cooling,
                            "{us},{target},{raw},{},{},{},{},{},{blocked},{mipi},{power}",
                            cpu as i8, support as i8, left as i8, right as i8, color as i8
                        )?;
                    }
                    _ => (),
                }
            }
            Ok(())
        },
        |i| {
            if let Some((a, b)) = i.bracket {
                writeln!(
                    frames,
                    "{},{},{},{},{a},{b}",
                    i.channel, i.id, i.ticks, i.host_us
                )?;
            }
            Ok(())
        },
    )?;
    println!("{report:?}");
    report.verify()?;
    if let Some(p) = output {
        if tables {
            std::fs::create_dir(p)?;
            for (name, bytes) in [
                ("frames.csv", frames),
                ("motion.csv", imu),
                ("cooling.csv", cooling),
            ] {
                File::create_new(p.join(name))?.write_all(&bytes)?;
            }
        } else {
            File::create_new(p)?.write_all(&frames)?;
        }
    }
    Ok(())
}
