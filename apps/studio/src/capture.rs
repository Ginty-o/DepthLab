//! Preflight before acquiring a scanner for a continuous scan.
use depthlab_usb::Result;
use std::{path::Path, process::Command};
pub fn guard_output(root: &Path, seconds: u64, output: &Path) -> Result<()> {
    let mut guard = Command::new("powershell.exe");
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        guard.creation_flags(0x08000000);
    }
    let output=guard.env("DEPTHLAB_OUTPUT",output).env("DEPTHLAB_MIN_BYTES",(1024_u64*1024*(1024+seconds*190)).to_string()).current_dir(root).args(["-NoProfile","-NonInteractive","-Command",r#"$ErrorActionPreference='Stop'
 if(@(Get-Process depthlab-studio* -ErrorAction SilentlyContinue).Count -gt 1){throw 'Close other Studio instances'}
 . ./scripts/Assert-DepthLabLink.ps1
 Assert-DepthLabLink
 if(Get-Process depthlab,depthlab-guide -ErrorAction SilentlyContinue){throw 'Close other DepthLab clients'}
 if((Get-Item -LiteralPath $env:DEPTHLAB_OUTPUT).PSDrive.Free -lt [long]$env:DEPTHLAB_MIN_BYTES){throw "Insufficient space for recording and mesh"}"#]).output()?;
    if !output.status.success() {
        return Err(String::from_utf8_lossy(&output.stderr).to_string().into());
    }
    Ok(())
}
