//! Sound output: WASAPI shared mode, with waveOut as the understudy.

use super::ffi::*;
use crate::RATE;
use crate::platform::{AudioCallback, AudioInfo};
use std::ffi::c_void;
use std::ptr::{null, null_mut};
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering::Relaxed};
use std::sync::mpsc::{Sender, channel};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

/// Requested WASAPI buffer in 100 ns units: 45 ms, so a callback may be about 35 ms late before it is heard.
const BUFFER_HNS: i64 = 450_000;
/// waveOut queue: 4 x 10 ms.
const BLOCKS: usize = 4;
const BLOCK: usize = RATE as usize / 100;
/// A device that asks for nothing this long is dead, ms.
const STALL_MS: u32 = 500;

pub struct AudioStream {
    shared: Arc<Shared>,
    thread: Option<JoinHandle<()>>,
}

#[derive(Default)]
struct Shared {
    stop: AtomicBool,
    underruns: AtomicU32,
    reopened: AtomicU32,
    /// Only touched when a device opens; the counters above are filled in by `info`.
    device: Mutex<AudioInfo>,
}

impl AudioStream {
    pub fn info(&self) -> AudioInfo {
        let device = *self.shared.device.lock().unwrap();
        AudioInfo {
            underruns: self.shared.underruns.load(Relaxed),
            reopened: self.shared.reopened.load(Relaxed),
            ..device
        }
    }
}

impl Drop for AudioStream {
    fn drop(&mut self) {
        self.shared.stop.store(true, Relaxed);
        if let Some(t) = self.thread.take() {
            // An error means the callback panicked, which the panic hook has already reported.
            let _ = t.join();
        }
    }
}

/// Starts calling `callback` from a new real-time thread until the stream is dropped.
pub fn open_audio(callback: AudioCallback) -> Result<AudioStream, String> {
    open(callback, true)
}

fn open(callback: AudioCallback, allow_wasapi: bool) -> Result<AudioStream, String> {
    let shared = Arc::new(Shared::default());
    let (tx, rx) = channel();
    let ours = shared.clone();
    let thread = std::thread::Builder::new()
        .name("audio".into())
        .spawn(move || run(callback, &ours, allow_wasapi, tx))
        .map_err(|e| format!("cannot start the audio thread: {e}"))?;
    let stream = AudioStream { shared, thread: Some(thread) };
    rx.recv().unwrap_or_else(|_| Err("the audio thread died while starting".into()))?;
    Ok(stream)
}

fn run(callback: AudioCallback, shared: &Shared, allow_wasapi: bool, opened: Sender<Result<(), String>>) {
    let _com = ComThread::enter();
    let _priority = ProAudio::enter();
    let devices = if allow_wasapi { Devices::new() } else { Err("skipped".into()) };
    let mut seen = DEFAULT_CHANGES.load(Relaxed);

    let first = devices.as_ref().map_err(String::clone).and_then(|d| Wasapi::open(d, shared));
    let wasapi = first.is_ok();
    let mut output: Box<dyn Output> = match first {
        Ok(w) => Box::new(w),
        Err(why) => match WaveOut::open(shared) {
            Ok(w) => Box::new(w),
            Err(_) if waveOutGetNumDevs() == 0 => {
                let _ = opened.send(Err("no sound output device found".into()));
                return;
            }
            Err(also) => {
                let _ = opened.send(Err(format!("cannot open the sound device: {why}; {also}")));
                return;
            }
        },
    };
    let _ = opened.send(Ok(()));

    let mut render = Render { callback, stop: Stop::No };
    while !shared.stop.load(Relaxed) {
        let moved = wasapi && DEFAULT_CHANGES.load(Relaxed) != seen;
        if !moved && output.pump(&mut render, shared).is_ok() {
            continue;
        }
        drop(output);
        shared.reopened.fetch_add(1, Relaxed);
        // Stay with whichever interface worked before.
        let reopen = || -> Result<Box<dyn Output>, String> {
            match &devices {
                Ok(d) if wasapi => Ok(Box::new(Wasapi::open(d, shared)?)),
                _ => Ok(Box::new(WaveOut::open(shared)?)),
            }
        };
        let Some(next) = wait_for_device(reopen, &mut seen, &mut render, shared) else { return };
        output = next;
    }

    // Ramp down and let the queue play out: cutting a loud engine dead would click.
    render.stop = Stop::Fading;
    let end = Instant::now() + Duration::from_millis(80);
    while Instant::now() < end && output.pump(&mut render, shared).is_ok() {}
}

/// Retries twice a second. Meanwhile the callback still runs in real time, unheard, because the whole
/// simulation is clocked by it and the dials should not freeze over a pulled plug.
fn wait_for_device<T>(
    open: impl Fn() -> Result<T, String>,
    seen: &mut u32,
    render: &mut Render,
    shared: &Shared,
) -> Option<T> {
    let mut unheard = vec![[0.0; 2]; BLOCK];
    let mut next = Instant::now();
    for tick in 0u32.. {
        if shared.stop.load(Relaxed) {
            break;
        }
        if tick.is_multiple_of(50) {
            *seen = DEFAULT_CHANGES.load(Relaxed);
            if let Ok(device) = open() {
                return Some(device);
            }
        }
        render.fill(&mut unheard);
        next = next.max(Instant::now() - Duration::from_millis(20)) + Duration::from_millis(10);
        std::thread::sleep(next.saturating_duration_since(Instant::now()));
    }
    None
}

enum Stop {
    No,
    Fading,
    Silent,
}

struct Render {
    callback: AudioCallback,
    stop: Stop,
}

impl Render {
    fn fill(&mut self, out: &mut [[f32; 2]]) {
        out.fill([0.0; 2]);
        if matches!(self.stop, Stop::Silent) {
            return;
        }
        (self.callback)(out);
        if matches!(self.stop, Stop::Fading) {
            let step = 1.0 / out.len() as f32;
            for (i, frame) in out.iter_mut().enumerate() {
                *frame = frame.map(|x| x * (1.0 - (i + 1) as f32 * step));
            }
            self.stop = Stop::Silent;
        }
    }
}

trait Output {
    /// Sleeps until the device has room, then fills it. An error means the device is gone.
    fn pump(&mut self, render: &mut Render, shared: &Shared) -> Result<(), String>;
}

fn check(hr: i32, what: &str) -> Result<(), String> {
    match hr {
        0.. => Ok(()),
        E_NOT_FOUND => Err("no sound output device found".into()),
        _ => Err(format!("{what} failed (0x{hr:08X})")),
    }
}

fn wave_format(tag: u16, bits: u16) -> WaveFormat {
    let block_align = 2 * bits / 8;
    let bytes_per_second = RATE * block_align as u32;
    WaveFormat { tag, channels: 2, rate: RATE, bytes_per_second, block_align, bits, extra: 0 }
}

/// Keeps COM initialised on this thread.
struct ComThread(bool);

impl ComThread {
    fn enter() -> ComThread {
        // SAFETY: the reserved argument is null as required; balanced in Drop on the same thread.
        ComThread(unsafe { CoInitializeEx(null(), COINIT_MULTITHREADED) } >= 0)
    }
}

impl Drop for ComThread {
    fn drop(&mut self) {
        if self.0 {
            // SAFETY: balances the successful CoInitializeEx; every COM object was dropped before.
            unsafe { CoUninitialize() };
        }
    }
}

/// Multimedia class scheduling: near real-time priority without administrator rights.
struct ProAudio(Handle);

impl ProAudio {
    fn enter() -> ProAudio {
        let mut index = 0;
        // SAFETY: both pointers are valid for the call; null is returned on failure.
        ProAudio(unsafe { AvSetMmThreadCharacteristicsW(wide("Pro Audio").as_ptr(), &mut index) })
    }
}

impl Drop for ProAudio {
    fn drop(&mut self) {
        if !self.0.is_null() {
            // SAFETY: the handle came from AvSetMmThreadCharacteristicsW on this thread.
            unsafe { AvRevertMmThreadCharacteristics(self.0) };
        }
    }
}

/// An auto-reset event.
struct Signal(Handle);

impl Signal {
    fn new() -> Result<Signal, String> {
        // SAFETY: no security attributes and no name.
        let handle = unsafe { CreateEventW(null(), 0, 0, null()) };
        if handle.is_null() { Err("CreateEvent failed".into()) } else { Ok(Signal(handle)) }
    }
    fn wait(&self) -> Result<(), String> {
        match WaitForSingleObject(self.0, STALL_MS) {
            WAIT_OBJECT_0 => Ok(()),
            _ => Err("the sound device stalled".into()),
        }
    }
}

impl Drop for Signal {
    fn drop(&mut self) {
        // SAFETY: the handle is ours and the stream that signalled it is already closed.
        unsafe { CloseHandle(self.0) };
    }
}

// ---------------------------------------------------------------- device notifications

/// Counts changes of the default output device; each stream compares it with the value it last saw.
static DEFAULT_CHANGES: AtomicU32 = AtomicU32::new(0);

/// The COM object Windows calls back. It has no state of its own, so one immortal static serves every
/// stream and reference counting has nothing to do.
#[repr(C)]
struct Notifier(&'static NotificationVtbl);

static NOTIFIER: Notifier = Notifier(&NotificationVtbl {
    base: UnknownVtbl { query, add_ref: static_ref, release: static_ref },
    state_changed: ignore_state,
    added: ignore_device,
    removed: ignore_device,
    default_changed,
    property_changed: ignore_property,
});

unsafe extern "system" fn query(this: *mut c_void, iid: *const Guid, out: *mut *mut c_void) -> i32 {
    // SAFETY: COM passes valid pointers here.
    unsafe {
        let ours = [IID_UNKNOWN, IID_MM_NOTIFICATION_CLIENT].contains(&*iid);
        *out = if ours { this } else { null_mut() };
        if ours { 0 } else { E_NOINTERFACE }
    }
}
extern "system" fn static_ref(_: *mut c_void) -> u32 {
    1
}
extern "system" fn ignore_state(_: *mut c_void, _: *const u16, _: u32) -> i32 {
    0
}
extern "system" fn ignore_device(_: *mut c_void, _: *const u16) -> i32 {
    0
}
extern "system" fn ignore_property(_: *mut c_void, _: *const u16, _: PropertyKey) -> i32 {
    0
}
extern "system" fn default_changed(_: *mut c_void, flow: i32, role: i32, _: *const u16) -> i32 {
    if flow == E_RENDER && role == E_CONSOLE {
        DEFAULT_CHANGES.fetch_add(1, Relaxed);
    }
    0
}

struct Devices(Com<EnumeratorVtbl>);

impl Devices {
    fn new() -> Result<Devices, String> {
        let mut p = null_mut();
        // SAFETY: the ids are statics and `p` receives an owned IMMDeviceEnumerator.
        let enumerator = unsafe {
            let (class, iid) = (&CLSID_MM_DEVICE_ENUMERATOR, &IID_MM_DEVICE_ENUMERATOR);
            check(CoCreateInstance(class, null(), CLSCTX_ALL, iid, &mut p), "IMMDeviceEnumerator")?;
            Com::<EnumeratorVtbl>::from_raw(p).ok_or("no device enumerator")?
        };
        // Without notifications a changed default is merely not followed, so failure is fine.
        // SAFETY: NOTIFIER is 'static and laid out as an IMMNotificationClient.
        unsafe { (enumerator.vtbl().register)(enumerator.this(), (&raw const NOTIFIER).cast()) };
        Ok(Devices(enumerator))
    }
}

impl Drop for Devices {
    fn drop(&mut self) {
        // SAFETY: the same pointer was registered in `new`; unregistering a stranger only returns an error.
        unsafe { (self.0.vtbl().unregister)(self.0.this(), (&raw const NOTIFIER).cast()) };
    }
}

// ---------------------------------------------------------------- WASAPI

struct Wasapi {
    // Field order is drop order: the client must go before the event it signals.
    render: Com<RenderClientVtbl>,
    client: Com<AudioClientVtbl>,
    signal: Signal,
    size: u32,
    primed: bool,
}

impl Wasapi {
    fn open(devices: &Devices, shared: &Shared) -> Result<Wasapi, String> {
        let signal = Signal::new()?;
        let format = wave_format(WAVE_FORMAT_IEEE_FLOAT, 32);
        let flags = AUDCLNT_STREAMFLAGS_EVENTCALLBACK
            | AUDCLNT_STREAMFLAGS_AUTOCONVERTPCM
            | AUDCLNT_STREAMFLAGS_SRC_DEFAULT_QUALITY;
        let (mut p, mut size, mut latency) = (null_mut(), 0, 0);
        // SAFETY: each method is called through its documented signature on a live object with valid
        // out-pointers, and each successful out-pointer is an owned reference of the type it is wrapped in.
        let (client, render) = unsafe {
            let all = &devices.0;
            check((all.vtbl().default_endpoint)(all.this(), E_RENDER, E_CONSOLE, &mut p), "GetDefaultAudioEndpoint")?;
            let device = Com::<DeviceVtbl>::from_raw(p).ok_or("no device")?;

            p = null_mut();
            let activate = device.vtbl().activate;
            check(activate(device.this(), &IID_AUDIO_CLIENT, CLSCTX_ALL, null(), &mut p), "IMMDevice::Activate")?;
            let client = Com::<AudioClientVtbl>::from_raw(p).ok_or("no audio client")?;
            let (this, v) = (client.this(), client.vtbl());
            let init = (v.initialize)(this, AUDCLNT_SHAREMODE_SHARED, flags, BUFFER_HNS, 0, &format, null());
            check(init, "IAudioClient::Initialize")?;
            check((v.set_event)(this, signal.0), "IAudioClient::SetEventHandle")?;
            check((v.buffer_size)(this, &mut size), "IAudioClient::GetBufferSize")?;
            (v.latency)(this, &mut latency);

            p = null_mut();
            check((v.service)(this, &IID_AUDIO_RENDER_CLIENT, &mut p), "IAudioClient::GetService")?;
            let render = Com::<RenderClientVtbl>::from_raw(p).ok_or("no render client")?;
            check((v.start)(this), "IAudioClient::Start")?;
            (client, render)
        };
        *shared.device.lock().unwrap() = AudioInfo {
            api: "WASAPI",
            buffer_frames: size,
            latency_ms: size as f32 * 1e3 / RATE as f32 + latency as f32 * 1e-4,
            ..Default::default()
        };
        Ok(Wasapi { render, client, signal, size, primed: false })
    }
}

impl Output for Wasapi {
    fn pump(&mut self, render: &mut Render, shared: &Shared) -> Result<(), String> {
        self.signal.wait()?;
        let mut queued = 0;
        // SAFETY: live client, valid out-pointer.
        check(unsafe { (self.client.vtbl().padding)(self.client.this(), &mut queued) }, "GetCurrentPadding")?;
        let room = self.size.saturating_sub(queued);
        if room == 0 {
            return Ok(());
        }
        let (this, v) = (self.render.this(), self.render.vtbl());
        let mut data = null_mut();
        // SAFETY: both clients are live; `room` frames are free. On success `data` is ours, 4-aligned, `room` stereo f32 frames
        // long, until the release below.
        unsafe {
            check((v.get)(this, room, &mut data), "IAudioRenderClient::GetBuffer")?;
            if data.is_null() {
                return Err("GetBuffer returned nothing".into());
            }
            render.fill(std::slice::from_raw_parts_mut(data.cast(), room as usize));
            // Nothing left in front of the new frames: they are late.
            (self.client.vtbl().padding)(self.client.this(), &mut queued);
            if queued == 0 && self.primed {
                shared.underruns.fetch_add(1, Relaxed);
            }
            self.primed = true;
            check((v.release)(this, room, 0), "IAudioRenderClient::ReleaseBuffer")
        }
    }
}

impl Drop for Wasapi {
    fn drop(&mut self) {
        // SAFETY: live client; stopping an invalidated one only returns an error.
        unsafe { (self.client.vtbl().stop)(self.client.this()) };
    }
}

// ---------------------------------------------------------------- waveOut

/// The driver keeps pointers to both parts while a block is queued, so blocks are only ever
/// touched through raw pointers.
#[repr(C)]
struct Block {
    header: WaveHeader,
    pcm: [[i16; 2]; BLOCK],
}

struct WaveOut {
    wave: Handle,
    signal: Signal,
    blocks: [*mut Block; BLOCKS],
    mix: Vec<[f32; 2]>,
    primed: bool,
}

const HEADER: u32 = size_of::<WaveHeader>() as u32;

impl WaveOut {
    fn open(shared: &Shared) -> Result<WaveOut, String> {
        let signal = Signal::new()?;
        let format = wave_format(WAVE_FORMAT_PCM, 16);
        let mut wave = null_mut();
        // SAFETY: valid out-pointer and format; the event outlives the device (closed first in Drop).
        let err = unsafe { waveOutOpen(&mut wave, WAVE_MAPPER, &format, signal.0 as usize, 0, CALLBACK_EVENT) };
        if err != 0 {
            return Err(format!("waveOutOpen failed (error {err})"));
        }
        let blocks = std::array::from_fn(|_| {
            // SAFETY: a block is integers and pointers, for which all zeroes is valid.
            let block = Box::into_raw(Box::<Block>::new(unsafe { std::mem::zeroed() }));
            // SAFETY: freshly allocated and not shared yet. A failed prepare shows up in waveOutWrite.
            unsafe {
                (*block).header.data = (&raw mut (*block).pcm).cast();
                (*block).header.len = size_of::<[[i16; 2]; BLOCK]>() as u32;
                waveOutPrepareHeader(wave, &raw mut (*block).header, HEADER);
            }
            block
        });
        let frames = (BLOCK * BLOCKS) as u32;
        *shared.device.lock().unwrap() = AudioInfo {
            api: "waveOut",
            buffer_frames: frames,
            latency_ms: frames as f32 * 1e3 / RATE as f32,
            ..Default::default()
        };
        Ok(WaveOut { wave, signal, blocks, mix: vec![[0.0; 2]; BLOCK], primed: false })
    }
}

impl Output for WaveOut {
    fn pump(&mut self, render: &mut Render, shared: &Shared) -> Result<(), String> {
        self.signal.wait()?;
        // SAFETY: the blocks live until Drop; the driver changes the flags from its own thread, hence volatile.
        let idle = |b: *mut Block| unsafe { (&raw const (*b).header.flags).read_volatile() } & WHDR_INQUEUE == 0;
        for block in self.blocks {
            if !idle(block) {
                continue;
            }
            render.fill(&mut self.mix);
            if self.primed && self.blocks.iter().all(|b| idle(*b)) {
                shared.underruns.fetch_add(1, Relaxed);
            }
            self.primed = true;
            // SAFETY: the block is not queued, so the driver is not reading it; it was prepared in `open`.
            let err = unsafe {
                let pcm = &mut (*block).pcm;
                for (to, from) in pcm.iter_mut().zip(&self.mix) {
                    *to = from.map(to_i16);
                }
                waveOutWrite(self.wave, &raw mut (*block).header, HEADER)
            };
            if err != 0 {
                return Err(format!("waveOutWrite failed (error {err})"));
            }
        }
        Ok(())
    }
}

impl Drop for WaveOut {
    fn drop(&mut self) {
        // SAFETY: the reset takes every block back from the driver, after which each is unprepared
        // and freed exactly once.
        unsafe {
            waveOutReset(self.wave);
            for block in self.blocks {
                waveOutUnprepareHeader(self.wave, &raw mut (*block).header, HEADER);
                drop(Box::from_raw(block));
            }
            waveOutClose(self.wave);
        }
    }
}

fn to_i16(x: f32) -> i16 {
    // `as` saturates and turns NaN into silence.
    (x * 32767.0).round() as i16
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn samples_saturate() {
        assert_eq!([0.0, 1.0, -1.0, 9.0, -9.0, f32::NAN].map(to_i16), [0, 32767, -32767, 32767, -32768, 0]);
    }

    #[test]
    fn stopping_fades_once_and_then_stays_silent() {
        let mut render = Render { callback: Box::new(|out| out.fill([1.0; 2])), stop: Stop::Fading };
        let mut out = [[9.0; 2]; 4];
        render.fill(&mut out);
        assert_eq!(out.map(|f| f[0]), [0.75, 0.5, 0.25, 0.0]);
        render.fill(&mut out);
        assert_eq!(out, [[0.0; 2]; 4]);
    }

    #[test]
    fn missing_device_keeps_the_simulation_running() {
        let shared = Shared::default();
        let calls = Arc::new(AtomicU32::new(0));
        let counter = calls.clone();
        let callback = Box::new(move |_: &mut [[f32; 2]]| {
            counter.fetch_add(1, Relaxed);
        });
        let mut render = Render { callback, stop: Stop::No };
        let tries = AtomicU32::new(0);
        let open = || if tries.fetch_add(1, Relaxed) < 2 { Err(String::new()) } else { Ok(7) };
        assert_eq!(wait_for_device(open, &mut 0, &mut render, &shared), Some(7));
        assert_eq!(calls.load(Relaxed), 100);
    }

    #[test]
    fn notifier_counts_only_the_default_output() {
        let before = DEFAULT_CHANGES.load(Relaxed);
        default_changed(null_mut(), 1, E_CONSOLE, null());
        default_changed(null_mut(), E_RENDER, 2, null());
        assert_eq!(DEFAULT_CHANGES.load(Relaxed), before);
        default_changed(null_mut(), E_RENDER, E_CONSOLE, null());
        assert_ne!(DEFAULT_CHANGES.load(Relaxed), before);
    }
}
