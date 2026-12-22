use super::*;
use std::collections::HashSet;

pub fn infrared(cam: Camera, image: &[u8], depth: &[f32]) -> Result<Features> {
    if image.len() != crate::dense::HALF
        || depth.len() != image.len()
        || depth.iter().any(|v| !(0.0..=700.).contains(v))
    {
        return Err("invalid IR image or depth".into());
    }
    let keys = sift::detect(image, 768, true);
    let picks = crate::pairs::select_ir(
        depth,
        keys.iter().map(|p| [p.uv[0], p.uv[1], p.light]).collect(),
    );
    let mut f = Features::default();
    for [i, z] in picks {
        let k = &keys[i as usize];
        let [x, y] = k.uv.map(f64::from);
        let v = X::new((x - 383.75) / 660., (y - 315.75) / 660., 1.) * f32::from_bits(z) as f64;
        f.xyz.push(transform(cam.pose, v));
        f.desc.push(k.hist);
    }
    Ok(f)
}

const COLS: usize = 240;
const ROWS: usize = 150;
pub fn color(cam: Camera, luma: &[u8], rays: &[[f32; 6]]) -> Result<Features> {
    if luma.len() != 1920 * 1200 {
        return Err("invalid texture luma".into());
    }
    let mut f = Features::default();
    let mut bins = vec![Vec::new(); COLS * ROWS];
    let mut n = 0;
    for q in rays {
        if q[4] > 115.
            && q[4] < 550.
            && q[5] > 0.73
            && (0.0..1920.).contains(&q[0])
            && (0.0..1200.).contains(&q[1])
            && q.iter().all(|x| x.is_finite())
        {
            bins[q[1] as usize / 8 * COLS + q[0] as usize / 8].push(q);
            n += 1;
        }
    }
    if n < 1800 {
        return Ok(f);
    }
    let keys = sift::detect(luma, 1920, false);
    if keys.len() < 16 {
        return Ok(f);
    }
    let mut used = HashSet::new();
    let mut hits = vec![];
    for k in keys {
        let [u, v] = k.uv;
        let (x, y) = (u as usize / 8, v as usize / 8);
        hits.clear();
        for j in y.saturating_sub(1)..=(y + 1).min(ROWS - 1) {
            for i in x.saturating_sub(1)..=(x + 1).min(COLS - 1) {
                for &q in &bins[j * COLS + i] {
                    let d = (q[0] - u).powi(2) + (q[1] - v).powi(2);
                    if d < 64. {
                        hits.push((d, q));
                    }
                }
            }
        }
        if hits.len() < 12 {
            continue;
        }
        hits.select_nth_unstable_by(11, |a, b| a.0.total_cmp(&b.0));
        let patch = &hits[..12];
        if !patch.iter().any(|p| p.0 < 12.25) {
            continue;
        }
        let mut low = 550f32;
        let mut high = 0f32;
        let mut h = Matrix3::zeros();
        let mut rhs = Matrix3::zeros();
        let data = |q: &[f32; 6]| {
            (
                X::new((q[0] - u) as f64, (q[1] - v) as f64, 1.),
                X::new(q[2] as f64, q[3] as f64, q[4] as f64),
            )
        };
        for &(_, q) in patch {
            let (a, b) = data(q);
            h += a * a.transpose();
            rhs += b * a.transpose();
            low = low.min(q[4]);
            high = high.max(q[4]);
        }
        let Some(inv) = h.try_inverse() else { continue };
        let fit = rhs * inv;
        if high - low >= 6. || fit.fixed_columns::<2>(0).norm() >= 1.5 {
            continue;
        }
        let sse: f64 = patch
            .iter()
            .map(|&(_, q)| {
                let (a, b) = data(q);
                (fit * a - b).norm_squared()
            })
            .sum();
        if sse >= 36. * 0.28 * 0.28
            || !used.insert([
                (u / 5.).round_ties_even() as u32,
                (v / 5.).round_ties_even() as u32,
            ])
        {
            continue;
        }
        f.xyz.push(transform(cam.pose, fit.column(2).into_owned()));
        f.desc.push(k.hist);
        if f.xyz.len() == 480 {
            break;
        }
    }
    if f.xyz.len() < 10 {
        f.xyz.clear();
        f.desc.clear();
    }
    Ok(f)
}
