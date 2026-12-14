use std::{fs, process::Command};

#[test]
fn replay_without_scanner_or_private_data() {
    let root = std::env::temp_dir().join(format!(
        "depthlab-{}-{}",
        std::process::id(),
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_nanos()
    ));
    fs::create_dir(&root).unwrap();
    fs::create_dir(root.join("frame0")).unwrap();
    fs::write(
        root.join("scan.proj"),
        "<Frames><Path>frame0</Path><Count>1</Count><ScanMode>far</ScanMode></Frames>",
    )
    .unwrap();
    let chunk = root.join("frame0/DepthImg_0.dat");
    let mut data = vec![0u8; 640 * 512 * 4];
    data[..4].copy_from_slice(&12f32.to_le_bytes());
    fs::write(&chunk, &data).unwrap();
    let run = |args: &[&str]| {
        Command::new(env!("CARGO_BIN_EXE_depthlab"))
            .current_dir(&root)
            .args(args)
            .output()
            .unwrap()
    };
    let audit = run(&["audit", "."]);
    assert!(audit.status.success());
    assert!(
        String::from_utf8_lossy(&audit.stdout)
            .contains("1 positive finite samples, 0 empty frames")
    );
    let frame = ["frame", ".", "0", "sample.png"];
    assert!(run(&frame).status.success());
    assert!(
        fs::read(root.join("sample.png"))
            .unwrap()
            .starts_with(b"\x89PNG\r\n\x1a\n")
    );
    assert!(!run(&frame).status.success());
    assert!(!run(&["frame", ".", "1", "other.png"]).status.success());
    fs::write(&chunk, &data[..100]).unwrap();
    assert!(!run(&["audit", "."]).status.success());
    fs::remove_dir_all(root).unwrap();
}
