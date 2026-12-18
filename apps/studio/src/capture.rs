//! One supervised ambient take. Reuse SDK cooling, idle and quiet checks.
use depthlab_usb::{Result, session};
use std::{
    path::{Path, PathBuf},
    process::Command,
    time::{SystemTime, UNIX_EPOCH},
};
pub fn usb(root: &Path, library: &Path, seconds: u64, ir: bool) -> Result<PathBuf> {
    if !matches!(seconds, 3 | 5) {
        return Err("Choose 3 or 5 seconds".into());
    }
    guard_output(root, 6, library)?;
    let stamp = SystemTime::now().duration_since(UNIX_EPOCH)?.as_millis();
    if ir {
        #[cfg(windows)]
        {
            let dir = library.join(format!("IR-{stamp}"));
            depthlab_usb::optics::ir_pair_burst(&dir)?;
            let dest = dir.with_extension("dlfr");
            depthlab_usb::recording::import(std::fs::File::open(dir.join("ep83.bin"))?, &dest)?;
            return Ok(dest);
        }
        #[cfg(not(windows))]
        return Err("IR capture requires Windows".into());
    }
    let dest = library.join(format!("take-{stamp}.dlfr"));
    session::record(session::Link::Usb, seconds, &dest)?.verify()?;
    Ok(dest)
}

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
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn unsupported_duration_never_opens_device() {
        assert!(usb(Path::new("."), Path::new("."), 6, false).is_err());
    }
}
