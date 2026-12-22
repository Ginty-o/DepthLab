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

/// Both physical space and commit count. Leave room for the GPU driver,
/// online tracking, writer backlog and a normal desktop under pressure.
#[cfg(windows)]
pub(super) fn headroom() -> bool {
    #[repr(C)]
    struct Status {
        length: u32,
        load: u32,
        phys: u64,
        free: u64,
        commit: u64,
        avail: u64,
        tail: [u64; 3],
    }
    #[link(name = "kernel32")]
    unsafe extern "system" {
        fn GlobalMemoryStatusEx(s: *mut Status) -> i32;
    }
    let mut s = Status {
        length: size_of::<Status>() as u32,
        load: 0,
        phys: 0,
        free: 0,
        commit: 0,
        avail: 0,
        tail: [0; 3],
    };
    // SAFETY: MEMORYSTATUSEX layout and size, writable for the call.
    let ok = unsafe { GlobalMemoryStatusEx(&mut s) };
    ok != 0 && s.free.min(s.avail) > (s.phys / 10).max(4 << 30)
}
#[cfg(not(windows))]
pub(super) fn headroom() -> bool {
    false
}
