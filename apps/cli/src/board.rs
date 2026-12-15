use crate::Result;
use depthlab_usb::{
    recording::{Decoder, Frame},
    session,
};
use std::{
    collections::VecDeque,
    fs::File,
    io::{Read, Seek, Write},
    path::Path,
};
const SIZES: [(usize, usize, usize); 3] =
    [(1536, 1263, 1536), (1536, 1263, 1536), (1920, 1200, 64)];
pub fn run(path: &Path, out: &Path, loose: bool) -> Result<()> {
    let mut input = File::open(path)?;
    let mut magic = [0; 8];
    input.read_exact(&mut magic)?;
    input.rewind()?;
    let mut planes: [VecDeque<Vec<u8>>; 3] = Default::default();
    let mut push = |f: Frame<'_>| -> Result<()> {
        let (w, h, start) = SIZES[f.channel];
        let q = &mut planes[f.channel];
        if q.len() == 20 {
            q.pop_front();
        }
        q.push_back(f.packet[start..start + w * h].to_vec());
        Ok(())
    };
    match &magic {
        b"DLFR0002" => session::replay(input, |_, e| {
            if let session::Event::Usb(f) = e {
                push(f)?
            }
            Ok(())
        })?
        .verify()?,
        b"DLFR0001" => {
            depthlab_usb::recording::replay(input, push)?;
        }
        _ => {
            let mut dec = Decoder::default();
            let mut b = vec![0; 262144];
            loop {
                let n = input.read(&mut b)?;
                if n == 0 {
                    break;
                }
                dec.push(&b[..n], &mut push)?;
            }
        }
    }
    let mut csv = b"channel,id,grid_x,grid_y,u,v\n".to_vec();
    if loose {
        csv = b"channel,u,v,outer_px,levels\n".to_vec();
    }
    let mut incomplete = false;
    for (k, q) in planes.iter().enumerate() {
        if q.len() != 20 {
            return Err("expected 20 complete USB frames per camera".into());
        }
        let (w, h, _) = SIZES[k];
        let mut sums = vec![0u16; w * h];
        for p in q {
            for (s, &v) in sums.iter_mut().zip(p) {
                *s += v as u16
            }
        }
        let scale = if k == 2 { 1 } else { 8 };
        let fine: Vec<_> = sums
            .iter()
            .map(|&v| ((v * scale + 10) / 20).min(255) as u8)
            .collect();
        let thresholds = (2..120).step_by(2).collect::<Vec<_>>();
        if loose {
            let q = depthlab_core::board::annuli(&fine, w, &thresholds);
            println!("camera {k} candidates {}", q.len());
            for ([x, y], diameter, count) in q {
                writeln!(
                    csv,
                    "{k},{x:.4},{:.4},{diameter:.4},{count}",
                    y + f64::from(k != 2)
                )?;
            }
            continue;
        }
        let avg: Vec<u8> = sums.iter().map(|v| ((v + 10) / 20) as u8).collect();
        let levels: &[u8] = if k == 2 {
            &[16, 20, 24, 28, 32, 36, 40, 44]
        } else {
            &[3, 4, 5, 6, 7, 8, 9, 10]
        };
        let Some(points) = depthlab_core::board::detect(&avg, w, levels)
            .or_else(|| {
                if k == 2 {
                    return None;
                }
                depthlab_core::board::dim_retry(&sums, 20, w, &mut Default::default())
            })
            .or_else(|| depthlab_core::board::clustered_board(&fine, w, &thresholds))
        else {
            eprintln!("channel={k} incomplete or ambiguous board");
            incomplete = true;
            continue;
        };
        for (i, ([x, y], [u, v])) in depthlab_core::board::grid()
            .into_iter()
            .zip(points)
            .enumerate()
        {
            let y_native = v + f64::from(k != 2);
            writeln!(csv, "{k},{i},{x},{y},{u:.6},{y_native:.6}")?;
        }
        println!("channel={k} sites=40");
    }
    if incomplete {
        return Err("require 40 sites in all three views".into());
    }
    File::create_new(out)?.write_all(&csv)?;
    Ok(())
}
