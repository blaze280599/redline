//! The running show: the audio callback owns the rig; the UI talks to it without ever blocking sound.

use crate::autopilot::Autopilot;
use crate::dsp::flush_denormals;
use crate::platform::AudioCallback;
use crate::rig::{Rig, Telemetry};
use crate::spec::EngineSpec;
use crate::types::*;
use crate::wav::WavWriter;
use crate::RATE;
use std::io;
use std::path::PathBuf;
use std::sync::mpsc::{Receiver, Sender, SyncSender, TryRecvError, channel, sync_channel};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::Instant;

/// Samples of recent output kept for the oscilloscope and spectrum.
pub const SCOPE: usize = 8192;
/// Frames between looking at controls, commands and the autopilot (1.3 ms).
const CHUNK: usize = 64;
/// Seconds to fade out the old engine when another is selected.
const FADE: f32 = 0.12;
/// Buffers between the audio thread and the disk, 2.7 s in all, and frames in each.
const SPARES: usize = 256;
const SPARE: usize = 512;

/// UI -> audio thread. One-off events; the pedals go through `Live::set_controls`.
pub enum Command {
    /// +1 / -1
    Shift(i32),
    Neutral,
    ToggleIgnition,
    Autopilot(bool),
    Mic(Mic),
    /// Tyre and wind noise
    Road(bool),
    /// 0..1
    Volume(f32),
}

enum Msg {
    Command(Command),
    Swap(usize, Box<Rig>),
    Record(Option<Recorder>),
}

type Block = Vec<[f32; 2]>;

/// The audio thread's end of a recording. The blocks go round in a circle, so it never allocates.
struct Recorder {
    /// An empty block ends the file.
    full: SyncSender<Block>,
    spare: Receiver<Block>,
}

impl Recorder {
    /// Returns the frames taken, or None if the writer has given up.
    fn take(&self, frames: &[[f32; 2]]) -> Option<usize> {
        let mut taken = 0;
        for part in frames.chunks(SPARE) {
            match self.spare.try_recv() {
                Ok(mut block) => {
                    block.clear();
                    block.extend_from_slice(part);
                    self.full.try_send(block).ok()?;
                    taken += part.len();
                }
                // A stalled disk costs recorded audio, never live audio.
                Err(TryRecvError::Empty) => {}
                Err(TryRecvError::Disconnected) => return None,
            }
        }
        Some(taken)
    }
}

fn write_blocks(mut wav: WavWriter, full: Receiver<Block>, spare: SyncSender<Block>) -> io::Result<()> {
    let written = full.iter().take_while(|b| !b.is_empty()).try_for_each(|block| {
        wav.write(&block)?;
        let _ = spare.try_send(block);
        Ok(())
    });
    // Close the file even after an error, to keep what did fit.
    let closed = wav.finish();
    written.and(closed)
}

/// Audio thread -> UI, a consistent snapshot refreshed on every audio callback.
pub struct Snapshot {
    /// Index into the catalogue of the engine that is sounding.
    pub engine: usize,
    pub telemetry: Telemetry,
    pub cylinders: Vec<CylinderView>,
    /// Most recent output, oldest first, `SCOPE` mono samples.
    pub scope: Vec<f32>,
    /// Cylinder 1 pressure by shaft angle after its firing TDC, one bin per degree, Pa.
    pub pressure: Vec<f32>,
    pub autopilot: bool,
    /// Result of the most recent manual shift and how many there have been.
    pub last_shift: (ShiftResult, u32),
    /// Fraction of real time spent simulating; above 1 the sound would drop out.
    pub cpu: f32,
    pub recording_seconds: Option<f64>,
}

impl Clone for Snapshot {
    fn clone(&self) -> Snapshot {
        Snapshot {
            cylinders: self.cylinders.clone(),
            scope: self.scope.clone(),
            pressure: self.pressure.clone(),
            ..*self
        }
    }
    /// Written out because the derived one would allocate afresh, a hundred times a second on the audio thread.
    fn clone_from(&mut self, from: &Snapshot) {
        let mut cylinders = std::mem::take(&mut self.cylinders);
        let mut scope = std::mem::take(&mut self.scope);
        let mut pressure = std::mem::take(&mut self.pressure);
        cylinders.clone_from(&from.cylinders);
        scope.clone_from(&from.scope);
        pressure.clone_from(&from.pressure);
        *self = Snapshot { cylinders, scope, pressure, ..*from };
    }
}

/// The UI's handle.
pub struct Live {
    controls: Arc<Mutex<Controls>>,
    snapshot: Arc<Mutex<Snapshot>>,
    tx: Sender<Msg>,
    loader: Sender<Load>,
    /// Files still being written.
    writers: Vec<(PathBuf, JoinHandle<io::Result<()>>)>,
}

enum Load {
    Build(usize),
    /// Freeing memory can take a while, so the audio thread hands old rigs back.
    Bury(Box<Rig>),
    Retire(Recorder),
}

impl Live {
    /// Builds engine `first` right away. Give the callback to `platform::open_audio`,
    /// or call it directly to run without a sound card.
    pub fn new(specs: Vec<EngineSpec>, first: usize) -> (Live, AudioCallback) {
        let (tx, rx) = channel();
        let (loader, jobs) = channel();
        let mut rig = Box::new(Rig::new(&specs[first]));
        rig.start();
        let snapshot = Snapshot {
            engine: first,
            telemetry: rig.telemetry(),
            cylinders: Vec::new(),
            scope: vec![0.0; SCOPE],
            pressure: Vec::new(),
            autopilot: false,
            last_shift: (ShiftResult::Ok, 0),
            cpu: 0.0,
            recording_seconds: None,
        };
        let controls = Arc::new(Mutex::new(Controls::default()));
        let shared = Arc::new(Mutex::new(snapshot.clone()));

        let replies = tx.clone();
        std::thread::spawn(move || load_rigs(specs, jobs, replies));

        let mut show = Show {
            pilot: Autopilot::new(&rig.spec),
            rig,
            next: None,
            fade: 1.0,
            controls: Controls::default(),
            mic: Mic::Outside,
            road: false,
            volume: 0.8,
            volume_now: 0.0,
            ring: vec![0.0; SCOPE],
            ring_at: 0,
            last_deg: 0,
            snap: snapshot,
            recorder: None,
            shared_controls: controls.clone(),
            shared: shared.clone(),
            rx,
            bury: loader.clone(),
            started: false,
        };
        (Live { controls, snapshot: shared, tx, loader, writers: Vec::new() }, Box::new(move |out| show.fill(out)))
    }

    pub fn set_controls(&self, c: Controls) {
        *self.controls.lock().unwrap() = c;
    }
    pub fn send(&self, c: Command) {
        let _ = self.tx.send(Msg::Command(c));
    }
    /// Build another engine in the background; it takes over with a short fade and cranks up.
    pub fn select(&self, engine: usize) {
        let _ = self.loader.send(Load::Build(engine));
    }
    /// Copies the latest snapshot into `into`, reusing its buffers.
    pub fn snapshot(&self, into: &mut Snapshot) {
        into.clone_from(&self.snapshot.lock().unwrap());
    }
    pub fn first_snapshot(&self) -> Snapshot {
        self.snapshot.lock().unwrap().clone()
    }
    pub fn start_recording(&mut self, path: PathBuf) -> io::Result<()> {
        let wav = WavWriter::create(&path)?;
        let (full, blocks) = sync_channel(SPARES);
        let (back, spare) = sync_channel(SPARES);
        for _ in 0..SPARES {
            let _ = back.try_send(Vec::with_capacity(SPARE));
        }
        let writer = std::thread::spawn(move || write_blocks(wav, blocks, back));
        self.writers.push((path, writer));
        let _ = self.tx.send(Msg::Record(Some(Recorder { full, spare })));
        Ok(())
    }
    pub fn stop_recording(&self) {
        let _ = self.tx.send(Msg::Record(None));
    }
    /// A recording whose file has been closed since the last call, or that failed.
    pub fn recorded(&mut self) -> Option<(PathBuf, io::Result<()>)> {
        let i = self.writers.iter().position(|(_, w)| w.is_finished())?;
        let (path, writer) = self.writers.remove(i);
        Some((path, writer.join().unwrap_or_else(|_| Err(io::Error::other("the writer crashed")))))
    }
    /// Wait until every file is complete. Drop the audio callback first: that ends a running recording.
    pub fn finish_recordings(&mut self) {
        for (_, writer) in self.writers.drain(..) {
            let _ = writer.join();
        }
    }
}

fn load_rigs(specs: Vec<EngineSpec>, jobs: Receiver<Load>, replies: Sender<Msg>) {
    flush_denormals();
    while let Ok(job) = jobs.recv() {
        // Someone scrolling through the list only wants the last one.
        let mut wanted = None;
        for job in std::iter::once(job).chain(jobs.try_iter()) {
            match job {
                Load::Build(i) => wanted = Some(i),
                Load::Bury(rig) => drop(rig),
                Load::Retire(recorder) => drop(recorder),
            }
        }
        if let Some((i, spec)) = wanted.and_then(|i| Some((i, specs.get(i)?))) {
            let mut rig = Box::new(Rig::new(spec));
            rig.start();
            if replies.send(Msg::Swap(i, rig)).is_err() {
                return;
            }
        }
    }
}

/// Everything the audio thread owns.
struct Show {
    rig: Box<Rig>,
    pilot: Autopilot,
    next: Option<(usize, Box<Rig>)>,
    fade: f32,
    controls: Controls,
    mic: Mic,
    road: bool,
    volume: f32,
    volume_now: f32,
    ring: Vec<f32>,
    ring_at: usize,
    last_deg: usize,
    snap: Snapshot,
    recorder: Option<Recorder>,
    shared_controls: Arc<Mutex<Controls>>,
    shared: Arc<Mutex<Snapshot>>,
    rx: Receiver<Msg>,
    bury: Sender<Load>,
    started: bool,
}

impl Show {
    fn fill(&mut self, out: &mut [[f32; 2]]) {
        if !self.started {
            flush_denormals();
            self.started = true;
        }
        let begin = Instant::now();
        for chunk in out.chunks_mut(CHUNK) {
            self.chunk(chunk);
        }
        if let Some(rec) = &self.recorder {
            match rec.take(out) {
                Some(n) => *self.snap.recording_seconds.get_or_insert(0.0) += n as f64 / RATE as f64,
                None => self.record(None),
            }
        }
        if !out.is_empty() {
            let used = begin.elapsed().as_secs_f32() * RATE as f32 / out.len() as f32;
            self.snap.cpu += (used - self.snap.cpu) * 0.1;
        }
        self.publish();
    }

    fn chunk(&mut self, out: &mut [[f32; 2]]) {
        if let Ok(c) = self.shared_controls.try_lock() {
            self.controls = *c;
        }
        while let Ok(msg) = self.rx.try_recv() {
            self.handle(msg);
        }
        if self.fade <= 0.0 && let Some((i, rig)) = self.next.take() {
            let old = std::mem::replace(&mut self.rig, rig);
            let _ = self.bury.send(Load::Bury(old));
            self.rig.set_mic(self.mic);
            self.rig.set_road(self.road);
            self.pilot = Autopilot::new(&self.rig.spec);
            self.snap.engine = i;
            self.snap.pressure.clear();
            self.last_deg = 0;
            self.fade = 1.0;
        }
        let mut controls = self.controls;
        if self.snap.autopilot {
            let plan = self.pilot.tick(out.len() as f64 / RATE as f64, &self.rig.telemetry());
            controls = plan.controls;
            if plan.toggle_ignition {
                self.rig.toggle_ignition();
            }
            if plan.shift != 0 {
                self.rig.shift(plan.shift);
            }
        }
        let step = if self.next.is_some() { 1.0 / (FADE * RATE as f32) } else { 0.0 };
        for f in out {
            self.fade = (self.fade - step).max(0.0);
            // Squared: about how loud a volume knob feels.
            self.volume_now += (self.volume * self.volume - self.volume_now) * 0.002;
            let g = self.fade * self.volume_now;
            let raw = self.rig.frame(&controls);
            self.ring[self.ring_at] = (raw[0] + raw[1]) * 0.5 * self.fade;
            self.ring_at = (self.ring_at + 1) % SCOPE;
            *f = raw.map(|x| x * g);
            self.trace_pressure();
        }
    }

    fn trace_pressure(&mut self) {
        let Some((deg, pa)) = self.rig.first_cylinder() else { return };
        let bins = self.rig.spec.cycle.degrees() as usize;
        self.snap.pressure.resize(bins, crate::P_ATM as f32);
        let to = (deg as usize).min(bins - 1);
        fill_arc(&mut self.snap.pressure, self.last_deg, to, pa as f32);
        self.last_deg = to;
    }

    fn handle(&mut self, msg: Msg) {
        match msg {
            Msg::Swap(i, rig) => {
                if let Some((_, unheard)) = self.next.replace((i, rig)) {
                    let _ = self.bury.send(Load::Bury(unheard));
                }
            }
            Msg::Record(rec) => self.record(rec),
            Msg::Command(c) => match c {
                Command::Shift(dir) => self.snap.last_shift = (self.rig.shift(dir), self.snap.last_shift.1 + 1),
                Command::Neutral => self.rig.neutral(),
                Command::ToggleIgnition => self.rig.toggle_ignition(),
                Command::Autopilot(on) => {
                    self.snap.autopilot = on;
                    self.pilot = Autopilot::new(&self.rig.spec);
                }
                Command::Road(on) => {
                    self.road = on;
                    self.rig.set_road(on);
                }
                Command::Mic(m) => {
                    self.mic = m;
                    self.rig.set_mic(m);
                }
                Command::Volume(v) => self.volume = v.clamp(0.0, 1.0),
            },
        }
    }

    fn record(&mut self, rec: Option<Recorder>) {
        self.snap.recording_seconds = rec.is_some().then_some(0.0);
        if let Some(old) = std::mem::replace(&mut self.recorder, rec) {
            // The loader may be busy with an engine, so tell the writer now.
            let _ = old.full.try_send(Block::new());
            let _ = self.bury.send(Load::Retire(old));
        }
    }

    fn publish(&mut self) {
        self.snap.telemetry = self.rig.telemetry();
        self.rig.cylinders(&mut self.snap.cylinders);
        let (new, old) = self.ring.split_at(self.ring_at);
        self.snap.scope.clear();
        self.snap.scope.extend_from_slice(old);
        self.snap.scope.extend_from_slice(new);
        if let Ok(mut s) = self.shared.try_lock() {
            s.clone_from(&self.snap);
        }
    }
}

/// Sets the bins the shaft has passed on its way from `from` to `to`.
fn fill_arc(bins: &mut [f32], from: usize, to: usize, value: f32) {
    let n = bins.len();
    // More than half way round is an engine rocking back as it stops, not one going forward.
    let steps = Some((to + n - from) % n).filter(|s| *s <= n / 2).unwrap_or(1);
    for i in 0..steps {
        bins[(to + n - i) % n] = value;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;

    fn pump(callback: &mut AudioCallback, blocks: usize) -> Vec<[f32; 2]> {
        let mut heard = Vec::new();
        for _ in 0..blocks {
            let mut block = [[0.0; 2]; 480];
            callback(&mut block);
            heard.extend_from_slice(&block);
        }
        heard
    }

    /// Poll instead of sleeping a fixed time: loader and writer are real threads.
    fn eventually(mut done: impl FnMut() -> bool) -> bool {
        (0..500).any(|_| {
            std::thread::sleep(Duration::from_millis(10));
            done()
        })
    }

    #[test]
    fn recording_holds_exactly_what_was_played() {
        let (mut live, mut callback) = Live::new(crate::catalog::all(), 0);
        pump(&mut callback, 50);
        let path = std::env::temp_dir().join(format!("redline-test-{}.wav", std::process::id()));
        live.start_recording(path.clone()).unwrap();
        let heard = pump(&mut callback, 100);
        live.stop_recording();
        pump(&mut callback, 1);
        assert!(eventually(|| live.recorded().is_some_and(|(p, result)| p == path && result.is_ok())));
        let frames = crate::wav::read(&path).unwrap().frames;
        let _ = std::fs::remove_file(&path);
        assert_eq!(frames.len(), heard.len());
        let worst = frames.iter().zip(&heard).map(|(a, b)| (a[0] - b[0]).abs()).fold(0.0, f32::max);
        assert!(worst < 3.0 / 32768.0, "off by {worst}");
    }

    #[test]
    fn closing_in_the_middle_of_a_recording_keeps_it() {
        let (mut live, mut callback) = Live::new(crate::catalog::all(), 0);
        let path = std::env::temp_dir().join(format!("redline-close-{}.wav", std::process::id()));
        live.start_recording(path.clone()).unwrap();
        // One long block, as after a late callback.
        callback(&mut [[0.0; 2]; 2160]);
        pump(&mut callback, 3);
        drop(callback);
        live.finish_recordings();
        let frames = crate::wav::read(&path).unwrap().frames.len();
        let _ = std::fs::remove_file(&path);
        assert_eq!(frames, 2160 + 3 * 480);
    }

    #[test]
    fn a_dead_writer_ends_the_recording() {
        let (live, mut callback) = Live::new(crate::catalog::all(), 0);
        let (full, _) = sync_channel(1);
        let (_, spare) = sync_channel(1);
        let _ = live.tx.send(Msg::Record(Some(Recorder { full, spare })));
        pump(&mut callback, 2);
        assert_eq!(live.first_snapshot().recording_seconds, None);
    }

    #[test]
    fn snapshots_reuse_their_buffers() {
        let (live, mut callback) = Live::new(crate::catalog::all(), 0);
        pump(&mut callback, 2);
        let mut snap = live.first_snapshot();
        let was = (snap.scope.as_ptr(), snap.pressure.as_ptr(), snap.cylinders.as_ptr());
        pump(&mut callback, 2);
        live.snapshot(&mut snap);
        assert_eq!(was, (snap.scope.as_ptr(), snap.pressure.as_ptr(), snap.cylinders.as_ptr()));
    }

    #[test]
    fn pressure_trace_survives_an_engine_rocking_back() {
        let mut bins = [0.0; 720];
        fill_arc(&mut bins, 718, 2, 5.0);
        assert_eq!((bins[718], bins[719], bins[0], bins[2], bins[3]), (0.0, 5.0, 5.0, 5.0, 0.0));
        fill_arc(&mut bins, 2, 0, 9.0);
        assert_eq!(bins.iter().filter(|b| **b == 9.0).count(), 1);
        fill_arc(&mut bins, 0, 0, 7.0);
        assert!(!bins.contains(&7.0));
    }

    #[test]
    fn selecting_an_engine_swaps_it_in() {
        let (live, mut callback) = Live::new(crate::catalog::all(), 0);
        live.select(1);
        let mut snap = live.first_snapshot();
        let swapped = eventually(|| {
            pump(&mut callback, 2);
            live.snapshot(&mut snap);
            snap.engine == 1
        });
        assert!(swapped);
        assert!(pump(&mut callback, 20).iter().flatten().all(|x| x.is_finite() && x.abs() <= 1.0));
    }
}
