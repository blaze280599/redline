//! Systems without a back end yet: `redline render` and the rest of the command line still work.

use super::{AudioCallback, AudioInfo, WindowApp};

pub struct AudioStream {
    _private: (),
}

impl AudioStream {
    pub fn info(&self) -> AudioInfo {
        AudioInfo::default()
    }
}

pub fn open_audio(_callback: AudioCallback) -> Result<AudioStream, String> {
    Err("live sound is only implemented for Windows; render to a WAV file instead".into())
}

pub fn run_window(_title: &str, _w: u32, _h: u32, _app: &mut dyn WindowApp) -> Result<(), String> {
    Err("the window is only implemented for Windows; use the command line instead".into())
}

pub fn hide_own_console() {}
