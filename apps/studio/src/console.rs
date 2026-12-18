//! Worker diagnostics are optional. A missing terminal must never abort a scan.
pub(crate) fn line(mut writer: impl std::io::Write, message: std::fmt::Arguments<'_>) {
    let _ = writeln!(writer, "{message}");
}

macro_rules! report {
    ($($arg:tt)*) => {
        $crate::console::line(std::io::stdout().lock(), format_args!($($arg)*))
    };
}
pub(crate) use report;

/// Explorer starts a private console for the console-subsystem binary. FreeConsole
/// closes the console handles but can leave their numbers in the standard slots.
/// Another file can then acquire one of those numbers during a long rebuild.
#[cfg(windows)]
pub(crate) fn detach_own_console() {
    use std::os::windows::io::{AsRawHandle, IntoRawHandle, RawHandle};
    #[link(name = "kernel32")]
    unsafe extern "system" {
        fn GetConsoleProcessList(ids: *mut u32, len: u32) -> u32;
        fn GetStdHandle(slot: u32) -> RawHandle;
        fn GetConsoleMode(handle: RawHandle, mode: *mut u32) -> i32;
        fn SetStdHandle(slot: u32, handle: RawHandle) -> i32;
        fn FreeConsole() -> i32;
    }
    let mut ids = [0u32; 2];
    // SAFETY: kernel32 writes at most two process IDs. Startup is single threaded.
    if unsafe { GetConsoleProcessList(ids.as_mut_ptr(), 2) } != 1 || ids[0] != std::process::id() {
        return;
    }
    for slot in [-10i32, -11, -12] {
        // STD_INPUT, STD_OUTPUT, STD_ERROR
        let mut mode = 0;
        // SAFETY: GetConsoleMode checks the handle and writes into a valid DWORD.
        if unsafe { GetConsoleMode(GetStdHandle(slot as u32), &mut mode) } == 0 {
            continue; // Preserve files and pipes redirected by the caller.
        }
        let Ok(null) = std::fs::OpenOptions::new()
            .read(true)
            .write(true)
            .open("NUL")
        else {
            return;
        };
        // SAFETY: publish an open handle and keep it for the lifetime of this process.
        if unsafe { SetStdHandle(slot as u32, null.as_raw_handle()) } == 0 {
            return;
        }
        let _ = null.into_raw_handle();
    }
    // SAFETY: no standard stream now depends on this unshared console.
    unsafe {
        FreeConsole();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::{self, Write};

    #[test]
    fn worker_logs_survive_closed_and_read_only_handles() {
        struct Failed(io::ErrorKind);
        impl Write for Failed {
            fn write(&mut self, _: &[u8]) -> io::Result<usize> {
                Err(self.0.into())
            }
            fn flush(&mut self) -> io::Result<()> {
                Ok(())
            }
        }
        for err in [
            io::ErrorKind::BrokenPipe,
            io::ErrorKind::PermissionDenied,
            io::ErrorKind::Unsupported,
        ] {
            line(Failed(err), format_args!("end of replay"));
        }
        let mut out = Vec::new();
        line(&mut out, format_args!("pairs {}", 3));
        assert_eq!(out, b"pairs 3\n");
    }
}
