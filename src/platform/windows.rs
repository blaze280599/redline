//! Win32 implementation. Every OS declaration is hand-written in `ffi`.

mod audio;
mod ffi;
mod window;

pub use audio::{AudioStream, open_audio};
pub use window::run_window;

/// Double-clicking the exe in Explorer opens a console just for us; let go of it so it closes.
/// Started from a shell, the console is shared and stays.
pub fn hide_own_console() {
    let mut pids = [0u32; 2];
    // SAFETY: the buffer holds the two entries promised.
    if unsafe { ffi::GetConsoleProcessList(pids.as_mut_ptr(), 2) } != 1 {
        return;
    }
    for id in [ffi::STD_INPUT_HANDLE, ffi::STD_OUTPUT_HANDLE, ffi::STD_ERROR_HANDLE] {
        let mut mode = 0;
        // SAFETY: plain calls on this process's own handles; a null handle makes std discard output,
        // where a stale one could later alias an unrelated file. Redirected handles are left alone.
        unsafe {
            if ffi::GetConsoleMode(ffi::GetStdHandle(id), &mut mode) != 0 {
                ffi::SetStdHandle(id, std::ptr::null_mut());
            }
        }
    }
    ffi::FreeConsole();
}
