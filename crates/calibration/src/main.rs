use depthlab_calibration::{fit::*, *};
use std::{env, fs::File, io::Write, path::Path};
fn main() -> Result<()> {
    let a = env::args_os().skip(1).collect::<Vec<_>>();
    match a.first().and_then(|x| x.to_str()) {
        Some("synthetic") => {
            synthetic::trial(0.)?;
            synthetic::trial(0.15)?;
        }
        Some("inspect" | "solve" | "solve-limited" | "evaluate") if a.len() >= 3 => {
            let rig = if a[0] == "evaluate" {
                let saved: Profile = serde_json::from_reader(File::open(&a[1])?)?;
                if saved.format != "DepthLab candidate 1" || saved.pitch != PITCH {
                    return Err("profile schema mismatch".into());
                }
                saved.rig.validate()?;
                saved.rig
            } else {
                Rig::from_ccf(Path::new(&a[1]))?
            };
            if a[0] == "solve" || a[0] == "solve-limited" {
                let data = a[3..]
                    .iter()
                    .map(|x| load(Path::new(x)))
                    .collect::<Result<Vec<_>>>()?;
                let profile = solve_with_policy(&rig, &data, a[0] == "solve-limited")?;
                let bytes = serde_json::to_vec_pretty(&profile)?;
                let back: Profile = serde_json::from_slice(&bytes)?;
                back.rig.validate()?;
                File::create_new(&a[2])?.write_all(&bytes)?;
                println!("candidate RMS {:?}", profile.training_rms);
            } else {
                for f in &a[2..] {
                    let v = load(Path::new(f))?;
                    let p = locate(&rig, &v)?;
                    println!(
                        "pose={p:.4?} tilt={:.3?} rms={:.3?}",
                        guide::tilt(p),
                        rms(&rig, p, &v)
                    );
                }
            }
        }
        _ => {
            let usage = "synthetic | evaluate PROFILE CSV... | inspect FAST CSV... | solve[-limited] FAST NEW.json CSV...";
            return Err(usage.into());
        }
    }
    Ok(())
}
