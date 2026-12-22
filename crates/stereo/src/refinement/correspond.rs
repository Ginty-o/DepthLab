use super::*;
use std::io::Read;

fn gpu(features: &[Features], pairs: &[(usize, usize)]) -> Result<Vec<u8>> {
    let mut buf = vec![];
    let word = |n: usize| (n as u32).to_le_bytes();
    buf.extend(word(features.len()));
    buf.extend(word(pairs.len()));
    for f in features {
        buf.extend(word(f.desc.len()));
        buf.extend_from_slice(bytemuck::cast_slice(&f.desc));
    }
    for &(i, j) in pairs {
        buf.extend(word(i));
        buf.extend(word(j));
    }
    let mut out = vec![];
    crate::pairs::run(buf.as_slice(), &mut out)?;
    Ok(out)
}
fn roots(f: &Features) -> Vec<[f32; 128]> {
    f.desc
        .iter()
        .map(|v| {
            let n = v.iter().sum::<f32>().max(1.);
            v.map(|x| (x / n).sqrt())
        })
        .collect()
}
fn cpu(x: &[[f32; 128]], y: &[[f32; 128]]) -> Vec<[u32; 2]> {
    let mut left = vec![(f32::INFINITY, f32::INFINITY, 0); x.len()];
    let mut right = vec![(f32::INFINITY, f32::INFINITY, 0); y.len()];
    let update = |v: &mut (f32, f32, usize), cost: f32, index: usize| {
        if cost < v.0 {
            *v = (cost, v.0, index);
        } else {
            v.1 = v.1.min(cost);
        }
    };
    for (i, u) in x.iter().enumerate() {
        for (j, v) in y.iter().enumerate() {
            let mut lanes = [0.; 8];
            for k in 0..128 {
                lanes[k % 8] += u[k] * v[k];
            }
            let cost = 1. - lanes.iter().sum::<f32>();
            update(&mut left[i], cost, j);
            update(&mut right[j], cost, i);
        }
    }
    left.into_iter()
        .enumerate()
        .filter_map(|(i, (c, s, j))| {
            (right[j].2 == i && c < 0.16 && c < 0.72 * s.min(right[j].1))
                .then_some([i as u32, j as u32])
        })
        .collect()
}

fn consensus(points: &[(X, X)], mut seed: usize) -> Option<Vec<(X, X)>> {
    if points.len() < 7 {
        return None;
    }
    let mut sample = || {
        seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
        points[(seed >> 8) % points.len()]
    };
    let mut best = Vec::new();
    let select = |p: Pose, limit: f64| {
        points
            .iter()
            .copied()
            .filter(|&(x, y)| (transform(p, x) - y).norm_squared() < limit * limit)
            .collect::<Vec<_>>()
    };
    for _ in 0..96 {
        if let Some(p) = rigid(&[sample(), sample(), sample()]) {
            let v = select(p, 1.6);
            if v.len() > best.len() {
                best = v;
            }
            if best.len() == points.len() {
                break;
            }
        }
    }
    if best.len() < 6 {
        return None;
    }
    best = select(rigid(&best)?, 1.25);
    if best.len() < 6 {
        return None;
    }
    let p = rigid(&best)?;
    best = select(p, 1.);
    if best.len() < 7
        || best.len() * 100 < 38 * points.len()
        || p.rotation.to_rotation_matrix().matrix().trace() < 2.85
    {
        return None;
    }
    let n = best.len() as f64;
    let mean = best.iter().map(|v| v.0).sum::<X>() / n;
    let h = best.iter().fold(Matrix3::zeros(), |s, (v, _)| {
        s + (v - mean) * (v - mean).transpose()
    }) / n;
    let mut ev = h.symmetric_eigen().eigenvalues;
    ev.as_mut_slice().sort_by(f64::total_cmp);
    (ev[1] >= 25. && ev[2] >= 169.).then_some(best)
}

pub fn associate(f: &[Features], ir: bool, check: &impl Fn() -> Result<()>) -> Result<Vec<Link>> {
    if !(5..=600).contains(&f.len()) {
        return Err("expected 5 to 600 views".into());
    }
    // Schedule some non-adjacent revisits by observed overlap as well as
    // time. Geometry can propose a pair but never a winning correspondence.
    let centers: Vec<_> = f
        .iter()
        .map(|v| (!v.xyz.is_empty()).then(|| median3(&v.xyz)))
        .collect();
    let mut pairs = std::collections::BTreeSet::new();
    for j in 0..f.len() {
        let Some(mid) = centers[j] else { continue };
        let mut near = vec![];
        for i in 0..f.len() {
            if i == j || f[i].xyz.len().min(f[j].xyz.len()) < 7 {
                continue;
            }
            let (a, b) = (i.min(j), i.max(j));
            let d = b - a;
            let scheduled = if ir {
                d <= 8 || d % 17 == 0 || a % 31 == 0
            } else {
                d <= 9 || d % 6 == 0 || a % 11 == 0
            };
            if scheduled {
                pairs.insert((a, b));
            } else if let Some(c) = centers[i] {
                let cost = (mid - c).norm_squared();
                if cost < 120f64.powi(2) {
                    near.push((cost, (a, b)));
                }
            }
        }
        near.sort_by(|x, y| x.0.total_cmp(&y.0));
        pairs.extend(near.into_iter().take(12).map(|v| v.1));
    }
    let pairs: Vec<_> = pairs.into_iter().collect();
    check()?;
    let out = std::panic::catch_unwind(|| gpu(f, &pairs))
        .ok()
        .and_then(Result::ok);
    let mut bytes = out.as_deref().unwrap_or_default();
    let mut jobs = Vec::new();
    for (i, j) in pairs {
        let hits = if out.is_some() {
            let mut a = [0; 4];
            bytes.read_exact(&mut a)?;
            match u32::from_le_bytes(a) {
                u32::MAX => None,
                n if n <= 512 => {
                    let mut v = vec![[0u32; 2]; n as usize];
                    bytes.read_exact(bytemuck::cast_slice_mut(&mut v))?;
                    if n < 7 {
                        continue;
                    }
                    Some(v)
                }
                _ => return Err("Invalid GPU match count".into()),
            }
        } else {
            None
        };
        jobs.push((i, j, hits));
    }
    let normalized: Vec<std::sync::OnceLock<Vec<[f32; 128]>>> =
        (0..f.len()).map(|_| Default::default()).collect();
    let verify=|(i,j,hits):&(usize,usize,Option<Vec<[u32;2]>>)|->std::result::Result<Option<Link>,&'static str>{
        let (i,j)=(*i,*j);
        let desc=|k:usize|normalized[k].get_or_init(||roots(&f[k]));
        let cpu_hits;
        let hits=if let Some(v)=hits{v}else{
            cpu_hits=cpu(desc(i),desc(j)); &cpu_hits
        };
        if hits.len()<7{return Ok(None)}
        let points=hits.iter().map(|&[a,b]|Some((*f[i].xyz.get(a as usize)?,*f[j].xyz.get(b as usize)?))).collect::<Option<Vec<_>>>().ok_or("invalid GPU feature index")?;
        Ok(consensus(&points,i*104729+j).map(|points|Link{i,j,points}))
    };
    let mut links = vec![];
    let workers = std::thread::available_parallelism()
        .map_or(2, usize::from)
        .min(12);
    let mut samples = 0;
    for batch in jobs.chunks(512) {
        check()?;
        std::thread::scope(|scope| -> Result<()> {
            let jobs = batch
                .chunks(batch.len().div_ceil(workers))
                .map(|block| {
                    scope.spawn(|| {
                        block
                            .iter()
                            .map(verify)
                            .collect::<std::result::Result<Vec<_>, _>>()
                    })
                })
                .collect::<Vec<_>>();
            for job in jobs {
                for link in job
                    .join()
                    .map_err(|_| "Match verification stopped")??
                    .into_iter()
                    .flatten()
                {
                    samples += link.points.len();
                    if samples > 1_000_000 {
                        return Err("landmark graph exceeds budget".into());
                    }
                    links.push(link);
                }
            }
            Ok(())
        })?;
    }
    Ok(links)
}
