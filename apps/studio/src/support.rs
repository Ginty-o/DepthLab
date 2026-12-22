//! Per-vertex evidence, bound to exact exported PLY bytes and vertex order.
use depthlab_usb::Result;
use std::{
    fs::{self, File},
    io::Write,
    path::Path,
};
pub fn save(mesh: &Path, data: &[u8]) -> Result<()> {
    let mut f = File::create_new(mesh.with_extension("support"))?;
    writeln!(
        f,
        "DLSUPPORT1 {} {}",
        crate::checkpoint::digest(mesh, || Ok(()))?,
        crc32fast::hash(data)
    )?;
    f.write_all(data)?;
    f.sync_all()?;
    Ok(())
}
fn read(path: &Path, n: usize) -> Option<Vec<u8>> {
    let p = path.with_extension("support");
    if p.metadata().ok()?.len() > n as u64 + 96 {
        return None;
    }
    let mut data = fs::read(p).ok()?;
    let split = data.iter().position(|&v| v == b'\n')?;
    if data.len() != split + 1 + n {
        return None;
    }
    let sum = crc32fast::hash(&data[split + 1..]);
    let key = crate::checkpoint::digest(path, || Ok(())).ok()?;
    if data[..split] != *format!("DLSUPPORT1 {key} {sum}").as_bytes() {
        return None;
    }
    data.drain(..=split);
    Some(data)
}
pub fn apply(path: &Path, scene: &mut super::viewport::Scene) {
    if let Some(q) = read(path, scene.points.len()) {
        scene.evidence = true;
        for (p, x) in scene.points.iter_mut().zip(q) {
            p.confidence = x as f32 / 255.;
        }
    }
}
#[test]
fn exact_binding_survives_reload_and_rejects_reordered_mesh_and_corruption() -> Result<()> {
    let path = std::env::temp_dir().join(format!(
        "votes-{}-{}.ply",
        std::process::id(),
        crate::layers::stamp()
    ));
    fs::write(&path, b"ABC")?;
    save(&path, &[32, 127, 211])?;
    assert_eq!(read(&path, 3).unwrap(), [32, 127, 211]);
    assert!(read(&path, 2).is_none());
    fs::write(&path, b"ACB")?;
    assert!(read(&path, 3).is_none());
    fs::write(&path, b"ABC")?;
    let data = path.with_extension("support");
    let mut v = fs::read(&data)?;
    *v.last_mut().unwrap() = 0;
    fs::write(&data, v)?;
    assert!(read(&path, 3).is_none());
    fs::remove_file(path)?;
    fs::remove_file(data)?;
    Ok(())
}
