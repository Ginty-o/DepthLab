use super::{Path, Result};
use depthlab_usb::planes::planes;
pub fn inspect(path: &Path, out: Option<&Path>) -> Result<()> {
    let data = std::fs::read(path)?;
    let frames = planes(&data);
    if frames.is_empty() {
        return Err("No complete known image planes".into());
    }
    if let Some(dir) = out {
        std::fs::create_dir(dir)?
    }
    println!("channel,id,counter,mean,p99,peak,nonzero,saturated");
    for (i, f) in frames.iter().enumerate() {
        let mut hist = [0usize; 256];
        for &v in f.pixels {
            hist[v as usize] += 1
        }
        let n = f.pixels.len();
        let mean = hist.iter().enumerate().map(|(v, c)| v * c).sum::<usize>() as f64 / n as f64;
        let peak = hist.iter().rposition(|v| *v != 0).unwrap();
        let mut count = 0;
        let p99 = hist
            .iter()
            .position(|v| {
                count += v;
                count >= n - n / 100
            })
            .unwrap();
        println!(
            "{},{},{},{mean:.4},{p99},{peak},{},{}",
            f.channel,
            f.id,
            f.counter,
            n - hist[0],
            hist[255]
        );
        if let Some(dir) = out
            && !frames[i + 1..].iter().any(|g| g.channel == f.channel)
        {
            if let Some(uv) = f.chroma {
                for (swap, name) in [(false, "uv.png"), (true, "vu.png")] {
                    depthlab_render::color::save_color(
                        f.pixels,
                        uv,
                        f.width,
                        f.height,
                        swap,
                        &dir.join(name),
                    )?;
                }
            }
            depthlab_render::save_luma(
                f.pixels,
                f.width,
                f.height,
                &dir.join(format!("{}.png", f.channel)),
            )?;
        }
    }
    Ok(())
}
