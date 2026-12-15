//! Same gain and sensor crop for dark / active / dark. Offline only.
use depthlab_usb::{
    Result,
    session::{self, Event},
};
use std::{fs::File, path::Path};
pub fn compare(path: &Path, out: &Path) -> Result<()> {
    let mut means: [Vec<f64>; 3] = Default::default();
    let mut color_ticks = Vec::new();
    let mut pixels = vec![0u8; 3 * 384 * 256];
    let report = session::replay(File::open(path)?, |_, e| {
        if let Event::Usb(f) = e {
            let k = f.channel;
            if k == 2 {
                color_ticks.push(f.ticks);
            }
            let src = if k == 2 {
                &f.packet[64..64 + 1920 * 1200]
            } else {
                &f.packet[1536..1536 * 1264]
            };
            let i = means[k].len();
            means[k].push(src.iter().map(|&x| x as u64).sum::<u64>() as f64 / src.len() as f64);
            if k == 0 {
                let c = match i {
                    15 => 0,
                    90 => 1,
                    _ => 2,
                };
                for j in 0..256 {
                    for x in 0..384 {
                        pixels[j * 1152 + c * 384 + x] =
                            src[(759 - j) * 1536 + 959 - x].saturating_mul(6);
                    }
                }
            }
        }
        Ok(())
    })?;
    report.verify()?;
    if !report.link.is_some_and(session::Link::rapid) {
        return Err("Rapid required".into());
    }
    if report.pause_pair.is_some_and(|n| n <= 90) {
        return Err("active crop requires at least 91 pairs before pause".into());
    }
    for (k, s) in means.iter().enumerate() {
        if k == 2 {
            println!(
                "texture {s:.2?} intervals in ticks {:?}",
                color_ticks
                    .windows(2)
                    .map(|p| p[1].wrapping_sub(p[0]))
                    .collect::<Vec<_>>()
            );
            continue;
        }
        let avg = |r: &[f64]| r.iter().sum::<f64>() / r.len() as f64;
        println!(
            "mono {k} base {:.3} active {:.3} return {:.3}",
            avg(&s[10..25]),
            avg(&s[48..report.mapping_end() as usize - 8]),
            avg(&s[s.len() - 15..])
        );
    }
    let mut enc = png::Encoder::new(std::io::BufWriter::new(File::create_new(out)?), 1152, 256);
    enc.set_color(png::ColorType::Grayscale);
    enc.set_depth(png::BitDepth::Eight);
    let mut w = enc.write_header()?;
    w.write_image_data(&pixels)?;
    w.finish()?;
    Ok(())
}
