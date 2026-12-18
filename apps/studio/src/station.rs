//! Explicit USB link check and existing supervised calibration launcher.
use std::{path::Path, process::Command};
fn shell(root: &Path) -> Command {
    let mut c = Command::new("powershell.exe");
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        c.creation_flags(0x08000000);
    }
    c.current_dir(root).args(["-NoProfile", "-NonInteractive"]);
    c
}
pub fn check(root: &Path) -> depthlab_usb::Result<String> {
    let info = depthlab_usb::inspect()?;
    let Some(speed) = info.iter().find_map(|l| l.strip_prefix("USB link speed: ")) else {
        return Err("No EINSTAR 2 USB link detected. Check power and the data cable.".into());
    };
    if !speed.starts_with("Super") {
        return Err(
            format!("USB reports {speed} speed. Connect a SuperSpeed cable and port.").into(),
        );
    }
    let output=shell(root).args(["-Command",r#"$ErrorActionPreference='Stop'
 . ./scripts/Assert-DepthLabLink.ps1
 Assert-DepthLabLink
 if ((@(Get-Process depthlab-studio* -ErrorAction SilentlyContinue).Count -gt 1) -or (Get-Process depthlab,depthlab-guide -ErrorAction SilentlyContinue)){throw 'Close other DepthLab clients'}"#]).output()?;
    if !output.status.success() {
        return Err(String::from_utf8_lossy(&output.stderr)
            .lines()
            .next()
            .unwrap_or("USB check blocked")
            .to_string()
            .into());
    }
    #[cfg(windows)]
    {
        let mut client = depthlab_usb::status::StatusClient::open()?;
        let (c, _) = client.connection()?;
        if c.channel != 0 || c.state != 0 {
            return Err("Scanner busy or using another transport. Return it to idle USB.".into());
        }
        let h = client.health()?;
        if h.fan_blocked != 0 || h.mipi_error != 0 {
            return Err(
                "Scanner reports a fan or camera fault. Stop and check the scanner.".into(),
            );
        }
        Ok(format!(
            "SuperSpeed USB   /   {}% battery   /   CPU {} C",
            h.power_size, h.cpu_temp
        ))
    }
    #[cfg(not(windows))]
    Err("USB status requires Windows".into())
}
pub fn guide(root: &Path, white: bool) -> depthlab_usb::Result<String> {
    check(root)?;
    let label = format!("guide-{}", super::layers::stamp());
    let mut cmd = shell(root);
    cmd.args([
        "-File",
        "./scripts/Start-Calibration.ps1",
        "-Scenario",
        &label,
        "-UntilDone",
    ]);
    if white {
        cmd.arg("-SteadyWhite");
    }
    let output = cmd.output()?;
    if !output.status.success() {
        return Err(format!(
            "Guide stopped. Verify lights off and USB idle. {}",
            String::from_utf8_lossy(&output.stderr)
                .lines()
                .next()
                .unwrap_or("Check the session log.")
        )
        .into());
    }
    let d = root.join("local").join(label);
    Ok(format!(
        "{}   /   {}",
        if d.join("candidate.json").is_file() {
            "Local candidate saved"
        } else {
            "Guide closed without a candidate"
        },
        d.display()
    ))
}

/// Native picker on the UI task worker. Paths are returned as data, never evaluated.
pub fn choose(root: &Path, kind: &'static str) -> depthlab_usb::Result<Option<String>> {
    let out = shell(root)
        .env("DL_PICK", kind)
        .args([
            "-STA",
            "-Command",
            r#"
$ErrorActionPreference='Stop'
[Console]::OutputEncoding=[System.Text.UTF8Encoding]::new($false)
Add-Type -AssemblyName System.Windows.Forms
if ($env:DL_PICK -eq 'Folder') {
    $dialog = New-Object System.Windows.Forms.FolderBrowserDialog
    $dialog.Description='Choose a DepthLab projects folder'
    if ($dialog.ShowDialog() -eq 'OK') { [Console]::Write($dialog.SelectedPath) }
} else {
    $dialog=New-Object System.Windows.Forms.OpenFileDialog
    $dialog.Filter=$env:DL_PICK
    if ($dialog.ShowDialog() -eq 'OK') { [Console]::Write($dialog.FileName) }
}"#,
        ])
        .output()?;
    if !out.status.success() {
        return Err("Could not open the file picker. Drop a file here or paste its path.".into());
    }
    Ok((!out.stdout.is_empty()).then(|| String::from_utf8_lossy(&out.stdout).to_string()))
}
