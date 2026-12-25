//! Operating-system glue: the only place (besides dsp::flush_denormals) with `unsafe`.

use crate::ui::canvas::Canvas;

#[cfg(windows)]
mod windows;
#[cfg(windows)]
pub use windows::{AudioStream, hide_own_console, open_audio, run_window};

#[cfg(not(windows))]
mod other;
#[cfg(not(windows))]
pub use other::{AudioStream, hide_own_console, open_audio, run_window};

/// Physical keys, independent of the keyboard's current modifier state.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Key {
    /// 'A'..='Z', '0'..='9', '+', '-'
    Char(char),
    Up,
    Down,
    Left,
    Right,
    PageUp,
    PageDown,
    Home,
    End,
    Space,
    Enter,
    Tab,
    Escape,
    Shift,
    Ctrl,
    F(u8),
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Event {
    /// `repeat` is true for auto-repeat.
    KeyDown { key: Key, repeat: bool },
    KeyUp { key: Key },
    /// Pixels of the canvas. (-1, -1) when the pointer has left the window.
    MouseMove { x: f32, y: f32 },
    MouseDown { x: f32, y: f32 },
    MouseUp { x: f32, y: f32 },
    /// Positive = away from the user. One notch of an ordinary wheel is 1.0; touchpads send fractions.
    Wheel { x: f32, y: f32, lines: f32 },
    /// Lost focus: release every held key.
    Blur,
    Close,
}

pub trait WindowApp {
    fn event(&mut self, e: Event);
    /// Draw the next frame. The canvas has already been resized to the client area.
    /// `scale` is the monitor's DPI / 96. While minimised this is still called, about 20 times a
    /// second and with the old canvas, so that the app's own clockwork keeps running.
    fn frame(&mut self, canvas: &mut Canvas, scale: f32);
    fn wants_quit(&self) -> bool;
}

/// How the sound is getting out, for the curious and for `--verbose`-style output.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AudioInfo {
    /// "WASAPI" or "waveOut"
    pub api: &'static str,
    /// Frames queued in front of the device when the buffer is full.
    pub buffer_frames: u32,
    /// Buffer plus what the device reports for itself.
    pub latency_ms: f32,
    /// Times the device ran dry because a callback came back too late.
    pub underruns: u32,
    /// Times the device vanished or the default device changed.
    pub reopened: u32,
}

/// Fills interleaved stereo frames at RATE. Runs on a high-priority thread owned by the stream.
pub type AudioCallback = Box<dyn FnMut(&mut [[f32; 2]]) + Send>;
