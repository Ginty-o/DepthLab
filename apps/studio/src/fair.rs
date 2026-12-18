//! Separate inspection copy. Never replace measured points or change a project recipe.
use depthlab_stereo::tracking::Mesh;
use depthlab_usb::Result;
use std::{
    fs::File,
    io::{BufRead, BufReader},
    path::Path,
};
pub fn export(root: &Path, mesh: Mesh, pitch: f32, path: &Path) -> Result<String> {
    if path.extension().is_none_or(|s| s != "ply")
        || path.exists()
        || path.with_extension("png").exists()
        || !(0.05..=4.).contains(&pitch)
    {
        return Err("Choose a fresh PLY and pitch 0.05 to 4 mm".into());
    }
    let out = mesh.fair(pitch);
    let mut d: Vec<_> = mesh
        .vertices
        .iter()
        .zip(&out.vertices)
        .map(|(a, b)| (a - b).norm())
        .collect();
    d.sort_unstable_by(f32::total_cmp);
    let m = super::depth::model(root)?;
    out.save(path)?;
    let mut scene = super::scan::render(out);
    scene.scanner_view(m.view(depthlab_stereo::tracking::Pose::identity()));
    super::depth::save_image(&mut scene, &path.with_extension("png"))?;
    Ok(format!(
        "Saved {} triangles · vertex movement p95 {:.3}, max {:.3} mm · {}",
        mesh.faces.len(),
        d[d.len() * 95 / 100],
        d[d.len() - 1],
        path.display()
    ))
}

pub fn run(root: &Path, src: &Path, dest: &Path, pitch: f32) -> Result<()> {
    println!("{}", export(root, read(src)?, pitch, dest)?);
    Ok(())
}
/// Bound allocations for large scans by the memory currently available. A small
/// file cannot request an unlimited allocation through its PLY element counts.
pub fn fits(nv: usize, nf: usize) -> bool {
    if nv > 8_000_000 || nf > 16_000_000 {
        return false;
    }
    if nv <= 4_000_000 && nf <= 8_000_000 {
        return true;
    }
    free_ram() > (2u64 << 30) + nv as u64 * 320 + nf as u64 * 200
}
pub fn free_ram() -> u64 {
    #[cfg(windows)]
    {
        #[repr(C)]
        struct Status {
            length: u32,
            load: u32,
            phys: u64,
            free: u64,
            other: [u64; 5],
        }
        #[link(name = "kernel32")]
        unsafe extern "system" {
            fn GlobalMemoryStatusEx(state: *mut Status) -> i32;
        }
        let mut state = Status {
            length: size_of::<Status>() as u32,
            load: 0,
            phys: 0,
            free: 0,
            other: [0; 5],
        };
        // SAFETY: repr(C) MEMORYSTATUSEX with length set, valid for the call.
        if unsafe { GlobalMemoryStatusEx(&mut state) } != 0 {
            return state.free;
        }
    }
    0
}
pub fn read(src: &Path) -> Result<Mesh> {
    parse(src, false)
}
pub fn read_viewer(src: &Path) -> Result<Mesh> {
    parse(src, true)
}
fn parse(src: &Path, viewer: bool) -> Result<Mesh> {
    let mut lines = BufReader::new(File::open(src)?).lines();
    let mut line = || -> Result<String> { Ok(lines.next().ok_or("truncated mesh")??) };
    let mut counts = [0usize; 2];
    for (i, expected) in [
        "ply",
        "format ascii 1.0",
        "comment DepthLab native left camera units",
        "element vertex ",
        "property float x",
        "property float y",
        "property float z",
        "element face ",
        "property list uchar int vertex_indices",
        "end_header",
    ]
    .iter()
    .enumerate()
    {
        let s = line()?;
        if i == 3 || i == 7 {
            counts[usize::from(i == 7)] = s
                .strip_prefix(expected)
                .ok_or("expected element count")?
                .parse()?;
        } else if &s != expected && !(viewer && i == 2 && s == "comment DepthLab D38 local mm") {
            return Err("Expected DepthLab XYZ triangle mesh".into());
        }
    }
    let [nv, nf] = counts;
    if nv < 3 || nf == 0 || !fits(nv, nf) {
        return Err("mesh size outside inspection limits".into());
    }
    let mut mesh = Mesh {
        vertices: vec![],
        faces: vec![],
    };
    for _ in 0..nv {
        let s = line()?;
        let mut it = s.split_whitespace();
        let mut p = [0f32; 3];
        for v in &mut p {
            *v = it.next().ok_or("missing coordinate")?.parse()?
        }
        if it.next().is_some() || p.iter().any(|v| !v.is_finite() || v.abs() > 1e6) {
            return Err("invalid vertex".into());
        }
        mesh.vertices.push(p.into());
    }
    for _ in 0..nf {
        let s = line()?;
        let mut it = s.split_whitespace();
        let mut p = [0usize; 3];
        if it.next() != Some("3") {
            return Err("expected triangle".into());
        }
        for v in &mut p {
            *v = it.next().ok_or("missing index")?.parse()?
        }
        if it.next().is_some() || p.iter().any(|&v| v >= nv) {
            return Err("invalid index".into());
        }
        mesh.faces.push(p);
    }
    if lines.next().is_some() {
        return Err("unexpected trailing data".into());
    }
    Ok(mesh)
}
