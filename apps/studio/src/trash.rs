//! A deletion is local to a single project layer. Capture references must
//! remain visible to retention checks even when the layer is in Deleted scans.
use depthlab_usb::Result;
use std::{
    fs,
    io::Write,
    path::{Path, PathBuf},
};

const NOTE: &[u8] = b"DepthLab deleted layer v1\n";

fn check(dir: &Path, source: &Path) -> Result<PathBuf> {
    if !dir.join(".dlspace").is_file()
        || source.parent() != Some(dir)
        || !matches!(
            source.extension().and_then(|e| e.to_str()),
            Some("dlproj" | "ply")
        )
        || !source.symlink_metadata()?.is_file()
        || (source.extension().unwrap() == "ply"
            && (!super::layers::surface(source) || source.with_extension("dlproj").exists()))
    {
        return Err("Select a scan in the current project.".into());
    }
    Ok(source.with_extension("dltrash"))
}
pub fn deleted(source: &Path) -> bool {
    let note = source.with_extension("dltrash");
    note.symlink_metadata()
        .is_ok_and(|m| m.is_file() && m.len() == NOTE.len() as u64)
        && fs::read(note).is_ok_and(|v| v == NOTE)
}
pub fn delete(dir: &Path, source: &Path) -> Result<()> {
    let mut f = fs::File::create_new(check(dir, source)?)?;
    f.write_all(NOTE)?;
    f.sync_all()?;
    Ok(())
}
pub fn restore(dir: &Path, source: &Path) -> Result<()> {
    let path = check(dir, source)?;
    if !deleted(source) {
        return Err("No matching deletion record.".into());
    }
    fs::remove_file(path)?;
    Ok(())
}
pub fn list(dir: &Path) -> Vec<PathBuf> {
    let mut entries = Vec::new();
    for item in fs::read_dir(dir).into_iter().flatten().flatten() {
        let note = item.path();
        if note.extension().is_some_and(|s| s == "dltrash") && deleted(&note) {
            let recipe = note.with_extension("dlproj");
            let source = if recipe.is_file() {
                recipe
            } else {
                note.with_extension("ply")
            };
            if check(dir, &source).is_ok() {
                entries.push(source)
            }
        }
    }
    entries.sort_unstable();
    entries
}

#[test]
fn deleting_a_layer_preserves_shared_takes_and_both_mesh_versions() {
    use crate::{layers, project::Project, shelf::Shelf};
    let dir =
        std::env::temp_dir().join(format!("trash-{}-{}", std::process::id(), layers::stamp()));
    fs::create_dir(&dir).unwrap();
    let recipe = dir.join("a.dlproj");
    let other = dir.join("b.dlproj");
    let raw = dir.join("raw.dlfr");
    let standard = dir.join("a.ply");
    let detail = dir.join("a.detail");
    let scene = detail.join("scene.ply");
    let copy = dir.join("Edit-1.ply");
    fs::create_dir(&detail).unwrap();
    for p in [&standard, &scene, &copy, &raw, &dir.join(".dlspace")] {
        fs::write(p, b"test data").unwrap()
    }
    let mut p = Project::default();
    p.add(&raw).unwrap();
    p.save(&recipe).unwrap();
    p.save(&other).unwrap();
    let count = || {
        let mut shelf = Shelf::default();
        shelf.refresh(&dir, false);
        shelf.wait_for_index();
        shelf.entries.len()
    };
    assert_eq!(count(), 3);
    assert!(delete(&dir, &raw).is_err());
    assert!(delete(&dir, &scene).is_err());
    assert!(delete(&dir, &standard).is_err());
    delete(&dir, &recipe).unwrap();
    assert!(delete(&dir, &recipe).is_err());
    assert!(Project::continuation(&dir, &recipe).is_err());
    assert_eq!(count(), 2);
    assert_eq!(layers::choices(&dir), vec![copy.clone()]);
    assert_eq!(list(&dir), vec![recipe.clone()]);
    assert_eq!(
        Project::continuation(&dir, &other).unwrap().takes,
        vec![raw.clone()]
    );
    delete(&dir, &copy).unwrap();
    assert_eq!(count(), 1);
    restore(&dir, &recipe).unwrap();
    restore(&dir, &copy).unwrap();
    assert_eq!(count(), 3);
    assert_eq!(layers::choices(&dir).len(), 3);
    for p in [&standard, &scene, &copy, &raw, &dir.join(".dlspace")] {
        assert_eq!(fs::read(p).unwrap(), b"test data");
        fs::remove_file(p).unwrap()
    }
    fs::remove_file(recipe).unwrap();
    fs::remove_file(other).unwrap();
    fs::remove_dir(detail).unwrap();
    fs::remove_dir(dir).unwrap();
}
