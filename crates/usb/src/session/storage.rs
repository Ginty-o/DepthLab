//! Keep disk queries off the USB owner. Allow room for shutdown and derivatives.
use std::{io, path::Path};
pub(crate) const RESERVE: u64 = 3 << 30;

#[cfg(windows)]
pub(super) fn available(folder: &Path) -> io::Result<u64> {
    use std::{os::windows::ffi::OsStrExt, ptr::null_mut};
    let path: Vec<u16> = folder.as_os_str().encode_wide().chain([0]).collect();
    let mut free = 0;
    // SAFETY: path is NUL terminated and the sole output is writable for the call.
    let ok = unsafe {
        windows_sys::Win32::Storage::FileSystem::GetDiskFreeSpaceExW(
            path.as_ptr(),
            &mut free,
            null_mut(),
            null_mut(),
        )
    };
    if ok == 0 {
        Err(io::Error::last_os_error())
    } else {
        Ok(free)
    }
}

#[cfg(not(windows))]
pub(super) fn available(_: &Path) -> io::Result<u64> {
    Err(io::Error::other("continuous capture requires Windows"))
}
