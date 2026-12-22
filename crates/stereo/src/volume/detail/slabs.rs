//! Fixed pitch surface extraction for recordings larger than the single grid budget.
//! Only the global census, per-view schedule and output mesh span the full scene.
use super::*;

#[derive(Clone, Copy)]
pub struct Refinement {
    pub available: u64,
    pub gpu: bool,
    pub adaptive: bool,
}

pub fn reconstruct_refined(
    reader: &mut (impl Read + Seek),
    pitch: f32,
    plan: Refinement,
    check: impl FnMut() -> Result<()>,
) -> Result<(Mesh, Vec<u8>)> {
    if !(0.20..=0.48).contains(&pitch) || plan.available < 10 << 30 {
        return Err("Refinement requires 10 GiB available and 0.20 to 0.48 mm pitch".into());
    }
    // Narrow the slab before trading away detail. Budget the CPU votes,
    // GPU allocation and edge scratch separately from output and camera maps.
    let (tiles, scratch) = match plan.available >> 30 {
        0..=15 => (24_000, 4),
        16..=19 => (42_000, 5),
        _ => (84_000, 6),
    };
    let limits = Limits {
        tiles,
        vote_pitch: 0.48,
        output_bytes: plan.available.saturating_sub(scratch << 30) as usize,
        refine: Some(plan),
        frames: vec![],
    };
    reconstruct_mode(reader, pitch, check, Some(limits))
}
pub(super) struct Limits {
    pub refine: Option<Refinement>,
    pub frames: Vec<Frame>,
    pub tiles: usize,
    pub vote_pitch: f32,
    pub output_bytes: usize,
}

/// Preserve the requested pitch. Budget the census, halo grid and scratch space
/// separately from the global triangles, component labels and remapping.
pub fn reconstruct_tiled(
    reader: &mut (impl Read + Seek),
    pitch: f32,
    vote_pitch: f32,
    free_bytes: u64,
    check: impl FnMut() -> Result<()>,
) -> Result<(Mesh, Vec<u8>)> {
    if !(pitch..=(pitch * 2.5).min(1.)).contains(&vote_pitch) {
        return Err("Depth scale must be between pitch and min(2.5 pitches, 1 mm)".into());
    }
    if free_bytes < 10 << 30 {
        if vote_pitch != pitch {
            return Err("Independent depth scale needs 10 GiB available".into());
        }
        return reconstruct_supported(reader, pitch, check);
    }
    let limits = Limits {
        refine: None,
        frames: vec![],
        tiles: 84_000,
        vote_pitch,
        output_bytes: ((free_bytes - (6 << 30)) / 2) as usize,
    };
    reconstruct_mode(reader, pitch, check, Some(limits))
}

pub(super) fn run(
    reader: &mut (impl Read + Seek),
    pitch: f32,
    (scale, lit): (usize, bool),
    census: HashMap<Key, (u16, u16)>,
    mut schedule: Vec<Vec<Key>>,
    limits: Limits,
    mut check: impl FnMut() -> Result<()>,
) -> Result<(Mesh, Vec<u8>)> {
    let start = std::time::Instant::now();
    let mut keys: Vec<_> = census
        .iter()
        .filter(|(_, v)| v.0 >= 4)
        .map(|(&k, _)| k)
        .collect();
    keys.sort_unstable();
    for active in &mut schedule {
        check()?;
        active.sort_unstable_by_key(|k| k[0]);
    }
    let mut volume = Volume::import_fine(pitch);
    volume.quality = true;
    let mut mesh = Mesh {
        vertices: vec![],
        faces: vec![],
    };
    let mut support = vec![];
    let mut ids = HashMap::new();
    let mut use_gpu = limits.refine.is_some_and(|s| s.gpu);
    if let Some(p) = limits.refine {
        let dense = if p.adaptive {
            keys.iter().filter(|&&k| is_fine(&census, k)).count()
        } else {
            keys.len()
        };
        let _ = writeln!(
            std::io::stdout().lock(),
            "Fine tiles {dense}/{}, requested GPU {use_gpu}",
            keys.len()
        );
    }
    let mut first = 0;
    let _ = writeln!(
        std::io::stdout().lock(),
        "{} tiles, {} camera views at {pitch} mm, depth scale {} mm",
        keys.len(),
        schedule.len(),
        limits.vote_pitch
    );
    while first < keys.len() {
        check()?;
        // Never divide a plane of equal X. The sorted edge order then matches
        // the single grid. One extra block on each side supplies all endpoints
        // for dual cells, coarse node interpolation and confidence sampling.
        let x0 = keys[first][0];
        let mut end = (first + limits.tiles).min(keys.len());
        if end < keys.len() {
            let split = keys[end][0].max(x0 + 1);
            end = keys.partition_point(|k| k[0] < split);
        }
        let x1 = keys[end - 1][0];
        let a = keys.partition_point(|k| k[0] < x0 - 1);
        let b = keys.partition_point(|k| k[0] <= x1 + 1);
        if b - a > 180_000 {
            return Err("detail tile budget exceeded, increase pitch".into());
        }
        let mut grid = Grid {
            idx: HashMap::with_capacity(b - a),
            fine: vec![],
            data: vec![],
            pitch,
            vote_pitch: limits.vote_pitch,
        };
        for &k in &keys[a..b] {
            let fine = limits.refine.is_some_and(|p| !p.adaptive) || is_fine(&census, k);
            grid.idx.insert(k, grid.data.len());
            grid.fine.push(fine);
            grid.data
                .push(vec![Vote::default(); if fine { 512 } else { 64 }]);
        }
        let gpu_ok = use_gpu
            && match integrate_gpu(&mut grid, &schedule, &limits.frames, x0, x1, &mut check) {
                Ok(()) => true,
                Err(e) => {
                    let _ = writeln!(
                        std::io::stdout().lock(),
                        "GPU unavailable, switching to CPU: {e}"
                    );
                    for v in &mut grid.data {
                        v.fill(Vote::default());
                    }
                    use_gpu = false;
                    false
                }
            };
        if !gpu_ok {
            let stride = 48 + 768 * 632 * (scale * scale * 4 + usize::from(lit));
            let mut next = None;
            for (i, active) in schedule.iter().enumerate() {
                check()?;
                let lo = active.partition_point(|k| k[0] < x0 - 1);
                let hi = active.partition_point(|k| k[0] <= x1 + 1);
                if lo == hi {
                    continue;
                }
                if let Some(frame) = limits.frames.get(i) {
                    grid.integrate(&active[lo..hi], frame);
                    continue;
                }
                if next != Some(i) {
                    reader.seek(SeekFrom::Start(16 + (i * stride) as u64))?;
                }
                let frame = Frame::read(reader, scale, lit)?;
                next = Some(i + 1);
                grid.integrate(&active[lo..hi], &frame);
            }
        }
        check()?;
        let edges = grid.edges(&keys[first..end])?;
        // Each edge owns at most two triangles and four new dual cells.
        // Include spare capacity, component labels and temporary vertex remap.
        let estimate = (mesh.vertices.len() + edges.len() * 4) as u64 * 96
            + (mesh.faces.len() + edges.len() * 2) as u64 * 56;
        if estimate > limits.output_bytes as u64 {
            return Err("detail output exceeds available memory".into());
        }
        check()?;
        volume.append_edges(edges, |k| grid.get(k), &mut ids, &mut mesh);
        ids.retain(|k, _| k[0] == x1 * 8 + 7);
        for chunk in mesh.vertices[support.len()..].chunks(16384) {
            check()?;
            support.extend(chunk.iter().map(|p| grid.support(p)));
        }
        let _ = writeln!(
            std::io::stdout().lock(),
            "Fused {end}/{} tiles, {} triangles, {:.1}s",
            keys.len(),
            mesh.faces.len(),
            start.elapsed().as_secs_f32()
        );
        first = end;
    }
    drop((ids, census, schedule, keys, limits.frames));
    check()?;
    let (mesh, support) = mesh.clean_supported(&support, 96);
    if mesh.faces.is_empty() {
        return Err("no supported surface".into());
    }
    Ok((mesh, support))
}

fn integrate_gpu(
    grid: &mut Grid,
    schedule: &[Vec<Key>],
    frames: &[Frame],
    x0: i32,
    x1: i32,
    check: &mut impl FnMut() -> Result<()>,
) -> Result<()> {
    std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| -> Result<()> {
        let gpu = fusion::Integrator::new(grid)?;
        for (active, f) in schedule.iter().zip(frames) {
            check()?;
            let lo = active.partition_point(|k| k[0] < x0 - 1);
            let hi = active.partition_point(|k| k[0] <= x1 + 1);
            if hi > lo {
                gpu.add(grid, &active[lo..hi], f);
            }
        }
        gpu.finish(grid)
    }))
    .map_err(|_| "GPU dispatch failed")??;
    Ok(())
}
