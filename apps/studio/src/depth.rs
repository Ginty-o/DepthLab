use depthlab_stereo::{Model, Point};
use depthlab_usb::{
    Result,
    recording::{self, Frame},
    session::{self, Event},
};
use std::{
    fs::File,
    io::{Read, Seek},
    path::Path,
};
pub fn model(root: &Path) -> Result<Model> {
    Model::new(&depthlab_calibration::Rig::from_ccf(
        &root.join("local/e49/after/FAST"),
    )?)
}
pub fn cloud(root: &Path, path: &Path, index: usize) -> Result<Vec<Point>> {
    let mut file = File::open(path)?;
    let mut magic = [0; 8];
    file.read_exact(&mut magic)?;
    file.rewind()?;
    let mut n = [0; 2];
    let mut pair = [None, None];
    let mut accept = |f: Frame<'_>| -> Result<()> {
        if f.channel < 2 {
            if n[f.channel] == index {
                pair[f.channel] = Some((f.id, f.ticks, f.packet[1536..1536 * 1264].to_vec()));
            }
            n[f.channel] += 1;
        }
        Ok(())
    };
    match &magic {
        b"DLFR0002" => {
            let r = session::replay(file, |_, e| match e {
                Event::Usb(f) => accept(f),
                Event::Jpeg { .. } => Err("Use native USB stereo".into()),
                _ => Ok(()),
            })?;
            r.verify()?;
        }
        b"DLFR0001" => {
            recording::replay(file, accept)?;
        }
        _ if path.file_name().is_some_and(|x| x == "ep83.bin") => {
            let mut dec = recording::Decoder::default();
            let mut buf = vec![0; 262144];
            loop {
                let size = file.read(&mut buf)?;
                if size == 0 {
                    break;
                }
                dec.push(&buf[..size], &mut accept)?;
            }
        }
        _ => return Err("Unknown input".into()),
    }
    let [Some((i, t, l)), Some((j, u, r))] = pair else {
        return Err("No complete pair at that position".into());
    };
    if (i, t) != (j, u) {
        return Err("Stereo timestamps or IDs differ".into());
    }
    model(root)?.reconstruct(&l, &r)
}
pub fn cli(root: &Path, args: &[String]) -> Result<()> {
    match args {
        [arg, files @ ..] if arg == "--board-check" => {
            let m = model(root)?;
            for p in files {
                let (rms, max, width) = m.board(Path::new(p))?;
                println!("{p} vertical RMS {rms:.3} peak {max:.3} width {width:.3}");
            }
        }
        [arg, path, index, dest] if arg == "--preview" => {
            let mut scene =
                crate::viewport::Scene::new(cloud(root, Path::new(path), index.parse()?)?);
            let image = scene.render(1000, 720);
            let mut encoder =
                png::Encoder::new(std::io::BufWriter::new(File::create_new(dest)?), 1000, 720);
            encoder.set_color(png::ColorType::Rgb);
            encoder.set_depth(png::BitDepth::Eight);
            let mut writer = encoder.write_header()?;
            writer.write_image_data(
                &image
                    .pixels
                    .iter()
                    .flat_map(|c| [c.r(), c.g(), c.b()])
                    .collect::<Vec<_>>(),
            )?;
            writer.finish()?;
        }
        [arg, path, index, dest] if arg == "--cloud" => {
            let mut p = cloud(root, Path::new(path), index.parse()?)?;
            p.sort_by(|a, b| a.xyz[2].total_cmp(&b.xyz[2]));
            println!(
                "{} points depth 10/50/90 {:?}",
                p.len(),
                [1, 5, 9].map(|i| p[i * p.len() / 10].xyz[2])
            );
            depthlab_stereo::export(Path::new(dest), &p)?;
        }
        _ => return Err("Use --cloud FILE INDEX NEW.ply or --board-check CSV...".into()),
    }
    Ok(())
}
