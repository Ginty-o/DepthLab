//! Synthetic native stereo and fusion, with no saved poses or device input.
use crate::{
    Model, Result,
    native::{Native, Region},
    tracking::Pose,
};
const Z: f32 = 264.;
const F: f32 = 1320.;
const MICRO: [f32; 5] = [0., 0.05, 0.10, 0.15, 0.20];
const HEIGHTS: [f32; 5] = [0., 0.1, 0.2, 0.5, 1.];
fn height(y: usize, heights: &[f32; 5]) -> f32 {
    if y < 640 {
        return heights[((y - 320) / 64).min(4)];
    }
    let width = [1, 2, 4, 8, 16][((y - 640) / 80).min(4)];
    if ((y - 640) % 80 / width) % 2 == 1 {
        0.6
    } else {
        0.
    }
}
fn pair(seed: u32, offset: f32, blur: bool, heights: &[f32; 5]) -> (Vec<u8>, Vec<u8>) {
    let mut l = vec![0; 1536 * 1263];
    let mut r = l.clone();
    for y in 320..1040 {
        let d = F * 96. / (Z - height(y, heights) - offset);
        let row = (y - 1) * 1536;
        // Same projected texture on both eyes, continuous horizontal
        // interpolation and exact changes of range across rows.
        let mut rand = seed.wrapping_add(y as u32).wrapping_mul(2654435761);
        for x in 620..1300 {
            rand ^= rand << 13;
            rand ^= rand >> 17;
            rand ^= rand << 5;
            l[row + x] = if (730..780).contains(&x) {
                110
            } else {
                30 + (rand % 160) as u8
            };
        }
        if blur {
            let line = l[row..row + 1536].to_vec();
            for x in 620..1300 {
                l[row + x] = ((u16::from(line[x - 1])
                    + 2 * u16::from(line[x])
                    + u16::from(line[x + 1]))
                    / 4) as u8;
            }
        }
        for x in 100..830 {
            let u = x as f32 + d;
            let j = row + u as usize;
            r[row + x] =
                ((1. - u.fract()) * l[j] as f32 + u.fract() * l[j + 1] as f32).round() as u8;
        }
    }
    (l, r)
}
// Independently sample a continuous pattern at the two optical centers.
// The right eye is never formed by interpolating the sampled left image.
fn noisy_pair(seed: u32, offset: f32) -> (Vec<u8>, Vec<u8>) {
    let mut l = vec![0; 1536 * 1263];
    let mut r = l.clone();
    let mut state = seed + 1;
    let mut rnd = || {
        state ^= state << 13;
        state ^= state >> 17;
        state ^= state << 5;
        state as f32 / u32::MAX as f32
    };
    for y in 320..640 {
        let d = F * 96. / (Z - height(y, &MICRO) - offset);
        let k = [0.35 + rnd() * 0.3, 0.75 + rnd() * 0.4, 1.2 + rnd() * 0.35];
        let phase = k.map(|_| 6. * rnd());
        for (image, shift, start) in [(&mut l, 0., 620), (&mut r, d, 100)] {
            for i in start..start + 680 {
                let x = i as f32 + shift;
                let signal = if (730.0..780.0).contains(&x) {
                    0.
                } else {
                    (0..3).map(|j| 26. * (x * k[j] + phase[j]).sin()).sum()
                };
                image[(y - 1) * 1536 + i] = (110. + signal + 6. * (rnd() - 0.5)).round() as u8;
            }
        }
    }
    (l, r)
}
fn median(a: &mut [f32]) -> f32 {
    a.sort_by(f32::total_cmp);
    a.get(a.len() / 2).copied().unwrap_or(f32::NAN)
}
pub fn run() -> Result<()> {
    run_mode(false)
}
pub fn run_mode(local: bool) -> Result<()> {
    exercise(if local { Native::use_local } else { |_| Ok(()) })
}
type Setup = fn(&mut Native) -> Result<()>;
fn exercise(setup: Setup) -> Result<()> {
    println!("Ideal texture / static");
    trial(setup, false, 0.1, false, false)?;
    println!("Horizontal blur / known axial motion");
    trial(setup, true, 0.1, false, false)?;
    for blur in [false, true] {
        println!("50 micron staircase / blur and axial motion {blur}");
        trial(setup, blur, 0.05, false, false)?;
        println!("Adaptive 50 micron staircase / blur and axial motion {blur}");
        trial(setup, blur, 0.05, true, false)?;
    }
    println!("Independent optical sampling / noise / axial motion");
    trial(setup, true, 0.05, true, true)?;
    Ok(())
}
fn trial(setup: Setup, blur: bool, pitch: f32, adaptive: bool, noisy: bool) -> Result<()> {
    let micro = pitch < 0.1;
    let heights = if micro { MICRO } else { HEIGHTS };
    let mut rig = depthlab_calibration::synthetic::reference();
    rig.lenses[..2].fill([1320., 1320., 768., 632., 0., 0., 0., 0., 0.]);
    rig.extrinsics[0] = [0., 0., 0., -96., 0., 0.];
    let m = Model::new(&rig)?;
    let mut solver = Native::new(
        &m,
        Region {
            min: [-5., -64., if micro { 263.3 } else { 262. }],
            max: if micro {
                [10., 1., 264.5]
            } else {
                [15., 82., 265.]
            },
            pitch,
            budget_mib: 192,
            adaptive,
        },
    )?;
    setup(&mut solver)?;
    for seed in 0..8 {
        let offset = if blur { (seed as f32 - 3.5) * 0.18 } else { 0. };
        let (l, r) = if noisy {
            noisy_pair(seed, offset)
        } else {
            pair(seed * 12458 + 6927, offset, blur, &heights)
        };
        let mut pose = Pose::identity();
        pose.translation.vector.z = offset;
        solver.add(&m, &l, &r, pose)?;
    }
    let mesh = solver.finish()?;
    let mut steps: [Vec<f32>; 5] = Default::default();
    let mut bands: [[Vec<f32>; 2]; 5] = Default::default();
    let mut errors = vec![];
    for p in &mesh.vertices {
        let y = (632. + F * p.y / p.z).round() as usize;
        let x = 768. + F * p.x / p.z;
        if (749.0..761.0).contains(&x) {
            return Err("blank strip was filled".into());
        }
        let h = Z - p.z;
        if (320..640).contains(&y) && (10..54).contains(&((y - 320) % 64)) {
            let i = (y - 320) / 64;
            errors.push((h - heights[i]).abs());
            steps[i].push(h);
        }
        if (640..1040).contains(&y) && (8..72).contains(&((y - 640) % 80)) {
            bands[(y - 640) / 80][usize::from(height(y, &heights) > 0.)].push(h);
        }
    }
    let mut medians = [0.; 5];
    for (i, values) in steps.iter_mut().enumerate() {
        let h = median(values);
        medians[i] = h;
        println!(
            "step {:.2} measured {:.4} support {}",
            heights[i],
            h,
            values.len()
        );
        if values.len() < 100 || (h - heights[i]).abs() > 0.03 {
            return Err("synthetic step regression".into());
        }
    }
    errors.sort_by(f32::total_cmp);
    println!(
        "step interior absolute error median {:.4} p95 {:.4}",
        errors[errors.len() / 2],
        errors[errors.len() * 95 / 100]
    );
    if errors[errors.len() * 95 / 100]
        > if noisy {
            0.05
        } else if adaptive {
            0.025
        } else if blur {
            0.12
        } else {
            0.04
        }
    {
        return Err("step error distribution regression".into());
    }
    if micro {
        for pair in medians.windows(2) {
            let rise = pair[1] - pair[0];
            println!("adjacent step {rise:.4}");
            if !rise.is_finite() || (rise - 0.05).abs() > 0.015 {
                return Err("50 micron staircase regression".into());
            }
        }
        return Ok(());
    }
    let required = if blur { 3 } else { 2 };
    for (i, [lo, hi]) in bands.iter_mut().enumerate() {
        if i < required && (lo.is_empty() || hi.is_empty()) {
            println!(
                "stripe width {:.2} insufficient support {}/{}",
                0.2 * (1 << i) as f32,
                lo.len(),
                hi.len()
            );
            continue;
        }
        let amplitude = median(hi) - median(lo);
        println!(
            "stripe width {:.2}, height 0.60 recovered {:.4} support {}/{}",
            0.2 * (1 << i) as f32,
            amplitude,
            lo.len(),
            hi.len()
        );
        if i >= required
            && (lo.len().min(hi.len()) < 100
                || !amplitude.is_finite()
                || (amplitude - 0.6).abs() > 0.15)
        {
            return Err("wide stripe regression".into());
        }
    }
    Ok(())
}
#[test]
#[ignore = "explicit native GPU regression"]
fn native_detail() {
    run().unwrap();
}

#[test]
#[ignore = "explicit compact GPU regression"]
fn compact_detail() {
    exercise(Native::use_detail).unwrap();
}

#[test]
#[ignore = "explicit offline multiscale stereo"]
fn rescue_detail() {
    exercise(Native::use_layers).unwrap();
}
