use super::*;
use crate::trash::{list, mark_legacy, restore};

struct Temp(PathBuf);

impl Temp {
    fn new(label: &str) -> Self {
        let dir = std::env::temp_dir().join(format!(
            "dl-delete-{label}-{}-{}",
            std::process::id(),
            crate::layers::stamp()
        ));
        fs::create_dir(&dir).unwrap();
        let d = Self(dir);
        d.file(".dlspace");
        d
    }
    fn file(&self, name: &str) -> PathBuf {
        let p = self.0.join(name);
        fs::create_dir_all(p.parent().unwrap()).unwrap();
        fs::write(
            &p,
            if name.ends_with(".dlfr") {
                "DLFR0002test"
            } else {
                "data"
            },
        )
        .unwrap();
        p
    }
    fn recipe(&self, name: &str, takes: &[&Path]) -> PathBuf {
        let mut project = Project::default();
        for take in takes {
            project.add(take).unwrap();
        }
        let path = self.0.join(name);
        project.save(&path).unwrap();
        path
    }
    fn plan(&self, source: &Path) -> Plan {
        Plan::review(&self.0, &[source.to_owned()]).unwrap()
    }
}
impl Drop for Temp {
    fn drop(&mut self) {
        let dir = self.0.canonicalize().unwrap();
        assert_eq!(
            dir.parent(),
            Some(std::env::temp_dir().canonicalize().unwrap().as_path())
        );
        assert!(
            dir.file_name()
                .unwrap()
                .to_string_lossy()
                .starts_with("dl-delete-")
        );
        fs::remove_dir_all(dir).unwrap();
    }
}

#[test]
fn removes_complete_scan_including_detail_and_failed_processing_files() {
    let d = Temp::new("complete");
    let raw = d.file("preview-1.dlfr");
    let p = d.recipe("preview-1.dlproj", &[&raw]);
    let mut bytes = p.metadata().unwrap().len() + raw.metadata().unwrap().len();
    let files = [
        "ply",
        "history.txt",
        "title.txt",
        "png",
        "poses.csv",
        "poses.landmarks.csv",
        "arrival.csv",
        "exposure.csv",
        "csv",
        "largest.ply",
        "largest.png",
        "room",
        "recovered.audit.csv",
        "detail/scene.ply",
        "detail/capture.rays",
        "detail/color/0234.nv12",
        "detail/color/motion.csv",
        "detail/capture-ir/1.npy",
        "detail/capture-ir/links.npz",
        "detail/build.log",
        "detail/depth.vol",
        "detail/capture.tmp",
        "detail/matched.bin",
        "detail/scene.partial",
    ];
    for suffix in files {
        bytes += d
            .file(&format!("preview-1.{suffix}"))
            .metadata()
            .unwrap()
            .len();
    }
    let plan = d.plan(&p);
    assert_eq!(plan.bytes(), bytes);
    assert_eq!(plan.file_count(), files.len() + 2);
    assert_eq!(plan.raw_bytes(), 12);
    assert!(raw.exists() && p.exists());
    plan.execute().unwrap();
    assert_eq!(fs::read_dir(&d.0).unwrap().count(), 1);
    assert!(d.0.join(".dlspace").is_file());
}

#[test]
fn preserves_exports_edited_copies_similar_names_and_marker_setup() {
    let d = Temp::new("exports");
    let raw = d.file("preview-2.dlfr");
    let p = d.recipe("preview-2.dlproj", &[&raw]);
    let scene = d.file("preview-2.detail/scene.ply");
    let owned = d.file("preview-2.detail/color/123.xyz");
    let keep = [
        "preview-2.detail/scene-export-001.ply",
        "preview-2.detail/color/my.xyz",
        "preview-2-export-001.ply",
        "preview-22.dlfr",
        "preview-2.notes",
        "Edit-120.ply",
        "Assembly-200.ply",
        "markers.csv",
        "Markers-22.csv",
    ]
    .map(|name| d.file(name));
    d.plan(&p).execute().unwrap();
    assert!(!scene.exists() && !owned.exists() && !raw.exists());
    for path in keep {
        assert!(path.is_file());
    }
}

#[test]
fn continuation_only_loses_exclusive_takes_and_last_owner_reclaims_the_rest() {
    let d = Temp::new("continue");
    let first = d.file("preview-1.dlfr");
    let last = d.file("preview-2.dlfr");
    let both = d.recipe("preview-2.dlproj", &[&first, &last]);
    let copy = d.recipe("rebuild.dlproj", &[&first]);
    mark_legacy(&d.0, &copy).unwrap();
    let plan = d.plan(&both);
    assert_eq!(plan.shared_bytes, 12);
    assert_eq!(plan.raw_bytes(), 12);
    plan.execute().unwrap();
    assert!(first.exists() && !last.exists());
    restore(&d.0, &copy).unwrap();
    assert!(Project::continuation(&d.0, &copy).is_ok());
    d.plan(&copy).execute().unwrap();
    assert!(!first.exists());
}

#[test]
fn bulk_review_counts_once_and_rechecks_restores_and_live_references() {
    let d = Temp::new("bulk");
    let raw = d.file("preview-3.dlfr");
    let live_raw = d.file("preview-4.dlfr");
    let a = d.recipe("preview-3.dlproj", &[&raw]);
    let b = d.recipe("rebuilt.dlproj", &[&raw, &live_raw]);
    let live = d.recipe("live.dlproj", &[&live_raw]);
    assert!(Plan::review(&d.0, &[a.clone(), b.clone()]).is_err());
    for path in [&a, &b] {
        mark_legacy(&d.0, path).unwrap();
    }
    let group = || Plan::review(&d.0, &list(&d.0)).unwrap();
    let stale = group();
    restore(&d.0, &b).unwrap();
    assert!(stale.execute().is_err());
    assert!(a.exists() && b.exists() && raw.exists());
    mark_legacy(&d.0, &b).unwrap();
    let plan = group();
    assert_eq!(plan.file_count(), 5);
    assert_eq!((plan.shared_bytes, plan.raw_bytes()), (12, 12));
    plan.execute().unwrap();
    assert!(list(&d.0).is_empty());
    assert!(!raw.exists() && !a.exists() && !b.exists());
    assert!(live.exists() && live_raw.exists());
}

#[test]
fn standalone_mesh_only_removes_its_local_copy_and_own_sidecars() {
    let d = Temp::new("standalone");
    let copy = d.file("Assembly-1.ply");
    let raw = d.file("Assembly-1.dlfr");
    let report = d.file("Assembly-1.alignment.txt");
    let title = d.file("Assembly-1.title.txt");
    let imported = d.file("IR-22.ply");
    d.plan(&copy).execute().unwrap();
    assert!(!copy.exists() && !report.exists() && !title.exists());
    assert!(raw.exists() && imported.exists());
}

#[test]
fn reject_changed_inputs_and_unprovable_ownership_before_deleting() {
    let d = Temp::new("change");
    let raw = d.file("preview-5.dlfr");
    let p = d.recipe("preview-5.dlproj", &[&raw]);
    let mesh = d.file("preview-5.ply");
    let stale = d.plan(&p);
    fs::write(&mesh, "new data").unwrap();
    assert!(stale.execute().is_err());
    let stale = d.plan(&p);
    let new = d.recipe("new.dlproj", &[&raw]);
    assert!(stale.execute().is_err());
    fs::write(&new, "broken").unwrap();
    assert!(Plan::review(&d.0, std::slice::from_ref(&p)).is_err());
    fs::remove_file(new).unwrap();
    fs::write(&raw, "wrong header").unwrap();
    for path in [&raw, &p, &mesh] {
        assert!(Plan::review(&d.0, &[path.to_owned()]).is_err());
        assert!(path.is_file());
    }
    fs::remove_file(&raw).unwrap();
    d.file("preview-5.retired.txt");
    d.plan(&p).execute().unwrap();
    assert_eq!(fs::read_dir(&d.0).unwrap().count(), 1);
}

#[test]
fn shared_retirement_note_keeps_surviving_mesh_only_status() {
    let d = Temp::new("retired");
    let raw = d.0.join("preview-7.dlfr");
    let note = d.file("preview-7.retired.txt");
    let a = d.recipe("preview-7.dlproj", &[&raw]);
    let b = d.recipe("version-8.dlproj", &[&raw]);
    d.plan(&a).execute().unwrap();
    assert!(note.is_file() && b.is_file());
    d.plan(&b).execute().unwrap();
    assert!(!note.exists());
}

#[test]
fn rejects_foreign_paths_and_directory_in_place_of_cache_file() {
    let d = Temp::new("foreign");
    let other = Temp::new("outside");
    let mesh = other.file("IR-22.ply");
    assert!(Plan::review(&d.0, std::slice::from_ref(&mesh)).is_err());
    let raw = d.file("preview-6.dlfr");
    let p = d.recipe("preview-6.dlproj", &[&raw]);
    let unexpected = d.file("preview-6.detail/depth.vol/data");
    assert!(Plan::review(&d.0, &[p]).is_err());
    assert!(mesh.exists() && unexpected.exists() && raw.exists());
}

#[cfg(windows)]
#[test]
fn locked_recording_blocks_cleanup_before_any_files_are_removed() {
    use std::os::windows::fs::OpenOptionsExt;
    let d = Temp::new("lock");
    let raw = d.file("preview-75.dlfr");
    let p = d.recipe("preview-75.dlproj", &[&raw]);
    let mesh = d.file("preview-75.ply");
    let plan = d.plan(&p);
    let lock = File::options().read(true).share_mode(1).open(&raw).unwrap();
    assert!(
        plan.execute()
            .unwrap_err()
            .to_string()
            .contains("Nothing was deleted")
    );
    assert!(raw.exists() && p.exists() && mesh.exists());
    drop(lock);
    d.plan(&p).execute().unwrap();
    assert!(!raw.exists() && !p.exists() && !mesh.exists());
}

#[cfg(windows)]
#[test]
fn different_case_references_still_keep_the_recording() {
    let d = Temp::new("case");
    let raw = d.file("preview-11.dlfr");
    let p = d.recipe("preview-11.dlproj", &[&raw]);
    let keeper = d.recipe("keep.DLPROJ", &[&d.0.join("PREVIEW-11.dlfr")]);
    let plan = d.plan(&p);
    assert_eq!(plan.raw_bytes(), 0);
    plan.execute().unwrap();
    assert!(raw.exists() && keeper.exists());
}

#[test]
#[ignore = "Read-only review of a project supplied via DEPTHLAB_REVIEW_DELETED"]
fn inventory_only() {
    let dir = PathBuf::from(std::env::var_os("DEPTHLAB_REVIEW_DELETED").unwrap());
    let plan = Plan::review(&dir, &list(&dir)).unwrap();
    println!(
        "{} scans, {} files, {} bytes including {} raw bytes, {} shared bytes",
        plan.sources().len(),
        plan.file_count(),
        plan.bytes(),
        plan.raw_bytes(),
        plan.shared_bytes
    );
}
