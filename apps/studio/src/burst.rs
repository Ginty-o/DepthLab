//! Stationary flash diagnostic only. Keep the unverified field outside tracking.
use crate::{depth, photo, splats::Sample};
use depthlab_stereo::{
    H, Model, Point, W,
    gpu::{Preview, Rectified},
    tracking::Pose,
};
use depthlab_usb::{Result, recording::Decoder};
use std::{
    fs::File,
    io::{BufWriter, Read, Write},
    path::Path,
};

const WIDTH: usize = 1920;
const HEIGHT: usize = 1200;
const N: usize = WIDTH * HEIGHT;
const FRAMES: usize = 7;

// A stationary flash has a separate texture clock. Check the IDs, both
// stereo clocks and every offset before averaging. Never use for motion.
fn stack(model: &Model, input: &Path, first: usize) -> Result<(Rectified, Vec<u8>)> {
    if !(16..=23).contains(&first) {
        return Err("Expected the first lit index of a supported, stationary plane pulse".into());
    }
    let mut input = File::open(input)?;
    let mut decoder = Decoder::default();
    let mut buf = vec![0; 262144];
    let mut sums = vec![0u16; N * 3 / 2];
    let mut counts = [0usize; 3];
    let mut packets: [Vec<(u32, u32)>; 3] = Default::default();
    let mut eyes: [Vec<Vec<u8>>; 2] = Default::default();
    while counts.iter().any(|&c| c < first + FRAMES) {
        let n = input.read(&mut buf)?;
        if n == 0 {
            return Err("Incomplete stationary burst".into());
        }
        decoder.push(&buf[..n], |f| {
            let c = f.channel;
            let i = counts[c];
            counts[c] += 1;
            if !(first..first + FRAMES).contains(&i) {
                return Ok(());
            }
            if let Some(&(id, t)) = packets[c].last()
                && (f.id != id.wrapping_add(1) || f.ticks.wrapping_sub(t) != 500)
            {
                return Err("Interrupted 20 Hz burst".into());
            }
            packets[c].push((f.id, f.ticks));
            if c == 2 {
                let data = f.packet.get(64..64 + sums.len()).ok_or("Short texture")?;
                for (s, &x) in sums.iter_mut().zip(data) {
                    *s += u16::from(x);
                }
            } else {
                eyes[c].push(f.packet.get(1536..1536 * 1264).ok_or("Short IR")?.to_vec());
            }
            Ok(())
        })?;
    }
    let skew = packets[0]
        .iter()
        .zip(&packets[2])
        .map(|(l, t)| (l.1.wrapping_sub(t.1) as i32).unsigned_abs())
        .max()
        .unwrap_or(u32::MAX);
    if packets[0] != packets[1] || skew > 50 {
        return Err("Stationary RGB and stereo timing mismatch".into());
    }
    let pairs = eyes[0]
        .iter()
        .zip(&eyes[1])
        .map(|(l, r)| model.prepare(l, r))
        .collect::<Result<Vec<_>>>()?;
    let texture: Vec<_> = sums.into_iter().map(|s| ((s + 3) / 7) as u8).collect();
    println!(
        "Stationary RGB maximum offset {skew} ticks, mean luma {:.2}",
        texture[..N].iter().map(|&v| f64::from(v)).sum::<f64>() / N as f64
    );
    Ok((Rectified::stationary_mean(&pairs)?, texture))
}

fn project(model: &Model, data: &[u8], points: &[Point], samples: &mut [Sample]) {
    let view = model.view(Pose::identity());
    let mut front = vec![f32::INFINITY; N];
    let pixels: Vec<_> = points
        .iter()
        .zip(samples.iter())
        .map(|(p, s)| {
            let [x, y, z] = model.texture_pixel(&view, p.xyz)?;
            if !(0.0..WIDTH as f32).contains(&x.round())
                || !(0.0..HEIGHT as f32).contains(&y.round())
            {
                return None;
            }
            let i = y.round() as usize * WIDTH + x.round() as usize;
            // A weak near guess must never strip color off the real background.
            if s.class > 0 {
                front[i] = front[i].min(z);
            }
            Some((i, z))
        })
        .collect();
    let mut luma = data[..N].to_vec();
    let white = (*luma.select_nth_unstable(N * 99 / 100).1 as f32).max(32.);
    let gain = (214. / white).clamp(1., 5.);
    println!("Display gain {gain:.2} and gamma exponent 0.65");
    let lut: [u8; 256] =
        std::array::from_fn(|v| (255. * (gain * v as f32 / 255.).powf(0.65)).round() as u8);
    for (pixel, s) in pixels.into_iter().zip(samples) {
        if let Some((i, z)) = pixel
            && z <= front[i] + (z * 0.015).max(2.)
        {
            // The texture sensor oversamples each IR ray. Average the local
            // footprint before lifting shadows to avoid amplifying chroma noise.
            let mut rgb = [0u16; 3];
            let x = i % WIDTH;
            let y = i / WIDTH;
            let mut count = 0u16;
            for row in y.saturating_sub(1)..=(y + 1).min(HEIGHT - 1) {
                for col in x.saturating_sub(1)..=(x + 1).min(WIDTH - 1) {
                    let j = row * WIDTH + col;
                    if z <= front[j] + (z * 0.015).max(2.) {
                        count += 1;
                        for (v, c) in rgb.iter_mut().zip(photo::color(data, j)) {
                            *v += u16::from(c);
                        }
                    }
                }
            }
            s.rgb = rgb.map(|v| lut[((v + count / 2) / count) as usize]);
            s.valid = true;
        }
    }
}

pub const FIELDS: [&str; 6] = [
    "property uchar red",
    "property uchar green",
    "property uchar blue",
    "property uchar color_valid",
    "property uchar match_class",
    "property uint ray",
];
fn export(dir: &Path, name: &str, pts: &[Point], samples: &[Sample], checked: bool) -> Result<()> {
    let include = |s: &Sample| !checked || s.class > 0;
    let n = samples.iter().filter(|s| include(s)).count();
    if n == 0 {
        return Ok(());
    }
    let mut ply = BufWriter::new(File::create_new(dir.join(format!("{name}.ply")))?);
    let mut splat = BufWriter::new(File::create_new(dir.join(format!("{name}.splat")))?);
    writeln!(
        ply,
        "ply\nformat ascii 1.0\ncomment DepthLab left camera native units\nelement vertex {n}\nproperty float x\nproperty float y\nproperty float z\nproperty float confidence\nproperty uchar intensity"
    )?;
    for f in FIELDS {
        writeln!(ply, "{f}")?;
    }
    writeln!(ply, "end_header")?;
    let mut colored = 0;
    for (p, s) in pts.iter().zip(samples).filter(|(_, s)| include(s)) {
        let [x, y, z] = p.xyz;
        let [r, g, b] = s.rgb;
        colored += usize::from(s.valid);
        writeln!(
            ply,
            "{x:.4} {y:.4} {z:.4} {:.4} {} {r} {g} {b} {} {} {}",
            p.confidence,
            p.intensity,
            u8::from(s.valid),
            s.class,
            s.ray
        )?;
        splat.write_all(&s.record(p))?;
    }
    ply.flush()?;
    splat.flush()?;
    println!("{name} points {n}, projected color {colored}");
    Ok(())
}

pub fn run(root: &Path, input: &Path, first: usize, out: &Path) -> Result<()> {
    let m = depth::model(root)?;
    let (avg, texture) = stack(&m, input, first)?;
    let mut field = vec![None; W * H];
    for (class, gpu) in [
        Preview::hallway_candidates,
        Preview::hallway,
        Preview::hallway_interleaved,
    ]
    .into_iter()
    .enumerate()
    {
        let points = gpu()?.borrowed(&m, &avg)?;
        println!("Class {class} returned {}", points.len());
        for p in points {
            let i = m.ray_index(&p).ok_or("Invalid stereo ray")?;
            field[i] = Some((p, class as u8));
        }
    }
    let (pts, mut samples): (Vec<_>, Vec<_>) = field
        .into_iter()
        .enumerate()
        .filter_map(|(i, f)| {
            let (p, class) = f?;
            Some((
                p,
                Sample {
                    ray: i as u32,
                    rgb: [92, 101, 113],
                    valid: false,
                    class,
                },
            ))
        })
        .unzip();
    if pts.is_empty() {
        return Err("No solvable rays".into());
    }
    project(&m, &texture, &pts, &mut samples);
    std::fs::create_dir(out)?;
    export(out, "all", &pts, &samples, false)?;
    export(out, "checked", &pts, &samples, true)?;
    let mut scene = crate::viewport::Scene::survey(pts, samples);
    depth::save_image(&mut scene, &out.join("all.png"))?;
    scene.checked_splats();
    depth::save_image(&mut scene, &out.join("checked.png"))?;
    scene.overview();
    depth::save_image(&mut scene, &out.join("overview.png"))
}
