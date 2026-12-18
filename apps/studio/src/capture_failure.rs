//! Keep failed acquisitions separate from playable takes. A diagnostic error
//! must not erase the capture error or publish an unverified file.
use super::{DepthControl, Path, Shared, pressure, write_trace};
use std::io::Write;

pub(super) fn save_text(path: &Path, text: &str) -> std::io::Result<()> {
    let mut file = std::fs::File::create_new(path)?;
    file.write_all(text.as_bytes())?;
    file.sync_all()
}

pub(super) fn preserve(path: &Path, control: &DepthControl, stats: &Shared, error: &str) -> String {
    let partial = path.with_extension("partial");
    let (raw, status) = if partial.is_file() {
        (partial, "Unverified recording kept")
    } else if path.is_file() {
        (path.to_owned(), "Recording kept")
    } else {
        return error.to_owned();
    };
    let mut note = format!("{error}\n{status} at {}", raw.display());
    let s = stats.lock().unwrap_or_else(|p| p.into_inner());
    let mut report = format!(
        "{note}\nbytes={} processed={} tracked={} lost={} returns={}\n",
        raw.metadata().map_or(0, |m| m.len()),
        s.frames,
        s.tracked,
        s.lost,
        s.returns
    );
    if control.exposure.status().is_some() {
        let csv = control.exposure.log();
        if let Err(e) = save_text(&path.with_extension("exposure.csv"), &csv) {
            report.push_str(&format!("Exposure log unavailable {e}\n{csv}"));
        }
    }
    if let Err(e) = write_trace(&s, &path.with_extension("csv")) {
        report.push_str(&format!("Pose log unavailable {e}\n"));
    }
    if let Err(e) = pressure::write(&s, path) {
        report.push_str(&format!("Timing log unavailable {e}\n"));
    }
    if let Err(e) = save_text(&path.with_extension("failure.txt"), &report) {
        note.push_str(&format!("\nUnable to save diagnostic report ({e})"));
    }
    note
}

#[test]
fn failed_validation_preserves_bytes_cause_and_logs_without_publication() {
    use std::fs;
    let dir = std::env::temp_dir().join(format!(
        "depthlab-raw-error-{}-{}",
        std::process::id(),
        crate::layers::stamp()
    ));
    fs::create_dir(&dir).unwrap();
    let path = dir.join("sample.dlfr");
    let partial = path.with_extension("partial");
    let control = DepthControl::default();
    control.exposure.enable();
    let stats = Shared::default();
    assert_eq!(preserve(&path, &control, &stats, "busy"), "busy");
    assert!(fs::read_dir(&dir).unwrap().next().is_none());
    fs::write(&partial, b"original bytes").unwrap();
    let cause = "Return to ambient unverified";
    let note = preserve(&path, &control, &stats, cause);
    assert!(note.contains(cause) && note.contains(".partial"));
    let report = fs::read_to_string(path.with_extension("failure.txt")).unwrap();
    assert!(report.contains(cause) && report.contains("bytes=14"));
    assert!(
        fs::read_to_string(path.with_extension("exposure.csv"))
            .unwrap()
            .contains("0,650")
    );
    assert!(preserve(&path, &control, &stats, "second error").contains("second error"));
    assert_eq!(
        report,
        fs::read_to_string(path.with_extension("failure.txt")).unwrap()
    );
    assert_eq!(fs::read(&partial).unwrap(), b"original bytes");
    assert!(!path.exists());
    for ext in [
        "failure.txt",
        "exposure.csv",
        "stages.csv",
        "arrival.csv",
        "workers.txt",
        "csv",
        "partial",
    ] {
        fs::remove_file(path.with_extension(ext)).unwrap();
    }
    fs::remove_dir(dir).unwrap();
}
