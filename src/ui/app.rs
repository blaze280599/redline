//! Ties the console to the running engine: keys and mouse in, pedals and commands out.

use super::canvas::Canvas;
use super::dash::{self, Dash, Panel};
use super::layout::Tile;
use crate::RATE;
use crate::live::{Command, Live, Snapshot};
use crate::platform::{self, AudioCallback, Event, Key, WindowApp};
use crate::spec::EngineSpec;
use crate::types::{Controls, Mic, ShiftResult};
use std::path::PathBuf;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

/// Open the window and run until it is closed. `id`: engine to start with.
pub fn run(id: Option<&str>) -> Result<(), String> {
    let specs = crate::catalog::all();
    let first = find(&specs, id)?;
    let (mut live, callback) = Live::new(specs.clone(), first);
    let mut silent = None;
    // Sound plays until this goes out of scope.
    let stream = match platform::open_audio(callback) {
        Ok(s) => Some(s),
        Err(why) => {
            // The device swallowed the callback, so start over and turn the crank from a thread.
            let (again, callback) = Live::new(specs.clone(), first);
            live = again;
            silent = Some((Pump::start(callback), why));
            None
        }
    };
    let mut app = App::new(specs, live, first);
    if let Some((_, why)) = &silent {
        app.panel.silent = true;
        app.say(format!("Running without sound: {why}"), true);
    }
    let shown = platform::run_window("REDLINE", 1280, 800, &mut app);
    // Stop the sound first: that ends a recording that is still running.
    drop((stream, silent));
    app.live.finish_recordings();
    shown
}

/// Render the dashboard for an engine after `seconds` of autopilot, without a window or sound.
pub fn screenshot(id: Option<&str>, w: usize, h: usize, seconds: f64) -> Result<Canvas, String> {
    let specs = crate::catalog::all();
    let first = find(&specs, id)?;
    let (live, mut callback) = Live::new(specs.clone(), first);
    let mut app = App::new(specs, live, first);
    app.set_autopilot(true);
    // Sound blocks and frames both at 100 Hz.
    let mut block = vec![[0.0f32; 2]; RATE as usize / 100];
    for _ in 0..(seconds.max(0.0) * 100.0) as usize + 1 {
        callback(&mut block);
        app.tick(0.01);
    }
    let mut canvas = Canvas::new(w, h);
    app.draw(&mut canvas, if h > 1600 { 2.0 } else { 1.0 });
    Ok(canvas)
}

fn find(specs: &[EngineSpec], id: Option<&str>) -> Result<usize, String> {
    if specs.is_empty() {
        return Err("the catalogue is empty".into());
    }
    let Some(id) = id else { return Ok(0) };
    let wanted = id.to_lowercase();
    specs
        .iter()
        .position(|s| s.id == wanted)
        .or_else(|| specs.iter().position(|s| s.name.to_lowercase() == wanted))
        .ok_or_else(|| format!("no engine called '{id}'; try one of: {}", specs.iter().map(|s| s.id).collect::<Vec<_>>().join(", ")))
}

/// Runs the audio callback in real time when there is no sound device.
struct Pump(Arc<AtomicBool>, Option<JoinHandle<()>>);

impl Pump {
    fn start(mut callback: AudioCallback) -> Pump {
        let run = Arc::new(AtomicBool::new(true));
        let keep = run.clone();
        let thread = std::thread::spawn(move || {
            let mut block = vec![[0.0f32; 2]; RATE as usize / 100];
            let mut due = Instant::now();
            while keep.load(Ordering::Relaxed) {
                callback(&mut block);
                due += Duration::from_millis(10);
                match due.checked_duration_since(Instant::now()) {
                    Some(wait) => std::thread::sleep(wait),
                    // Too slow or just woken from sleep: do not try to catch up.
                    None => due = Instant::now(),
                }
            }
        });
        Pump(run, Some(thread))
    }
}

impl Drop for Pump {
    fn drop(&mut self) {
        self.0.store(false, Ordering::Relaxed);
        if let Some(t) = self.1.take() {
            let _ = t.join();
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Pedal {
    Gas,
    Brake,
    Clutch,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Drag {
    Pedal(Pedal, f64),
    Volume,
}

/// Seconds the Space bar holds the throttle open.
const BLIP: f32 = 0.16;
const VOLUME_STEP: f32 = 0.05;

struct App {
    specs: Vec<EngineSpec>,
    live: Live,
    snap: Snapshot,
    panel: Panel,
    dash: Dash,
    held: Vec<Key>,
    /// Throttle kept by a digit key.
    hold: f64,
    blip: f32,
    drag: Option<Drag>,
    /// Wheel movement not yet turned into whole list steps.
    wheel: f32,
    notice_for: f32,
    /// Tyre and wind noise is audible
    wind: bool,
    recording: bool,
    shifts_seen: u32,
    last_frame: Option<Instant>,
    quit: bool,
}

impl App {
    fn new(specs: Vec<EngineSpec>, live: Live, first: usize) -> App {
        let snap = live.first_snapshot();
        let panel = Panel {
            selected: first,
            automatic: true,
            traction: true,
            autopilot: false,
            mic: Mic::Outside,
            volume: 0.8,
            help: false,
            mouse: (-1.0, -1.0),
            notice: None,
            silent: false,
        };
        live.send(Command::Volume(panel.volume));
        let app = App {
            specs,
            live,
            snap,
            panel,
            dash: Dash::default(),
            held: Vec::new(),
            hold: 0.0,
            blip: 0.0,
            drag: None,
            wheel: 0.0,
            notice_for: 0.0,
            wind: false,
            recording: false,
            shifts_seen: 0,
            last_frame: None,
            quit: false,
        };
        app.live.set_controls(app.controls());
        app
    }

    fn down(&self, keys: [Key; 2]) -> bool {
        keys.iter().any(|k| self.held.contains(k))
    }

    /// Pedals as the keys and the mouse ask for them now.
    fn controls(&self) -> Controls {
        let dragged = |p| match self.drag {
            Some(Drag::Pedal(q, v)) if p == q => v,
            _ => 0.0,
        };
        let pressed = |on: bool, p| if on { 1.0 } else { dragged(p) };
        let gas = pressed(self.down([Key::Char('W'), Key::Up]) || self.blip > 0.0, Pedal::Gas);
        Controls {
            throttle: if gas > 0.0 { gas } else { self.hold },
            brake: pressed(self.down([Key::Char('S'), Key::Down]), Pedal::Brake),
            clutch: pressed(self.down([Key::Char('V'), Key::Char('V')]), Pedal::Clutch),
            automatic: self.panel.automatic,
            traction: self.panel.traction,
        }
    }

    fn say(&mut self, text: String, bad: bool) {
        self.panel.notice = Some((text, bad));
        self.notice_for = if bad { 8.0 } else { 4.0 };
    }

    fn set_autopilot(&mut self, on: bool) {
        if self.panel.autopilot != on {
            self.panel.autopilot = on;
            self.live.send(Command::Autopilot(on));
        }
    }
    fn set_volume(&mut self, v: f32) {
        self.panel.volume = v.clamp(0.0, 1.0);
        self.live.send(Command::Volume(self.panel.volume));
    }
    fn select(&mut self, i: usize) {
        let i = i.min(self.specs.len() - 1);
        if i != self.panel.selected {
            self.panel.selected = i;
            self.live.select(i);
        }
    }
    fn step_engine(&mut self, by: i32) {
        self.select(self.panel.selected.saturating_add_signed(by as isize));
    }

    fn toggle(&mut self, t: Tile) {
        match t {
            Tile::Ignition => self.live.send(Command::ToggleIgnition),
            Tile::Gearbox => self.panel.automatic = !self.panel.automatic,
            Tile::Traction => self.panel.traction = !self.panel.traction,
            Tile::Autopilot => self.set_autopilot(!self.panel.autopilot),
            Tile::Mic => {
                self.panel.mic = self.panel.mic.next();
                self.live.send(Command::Mic(self.panel.mic));
            }
            Tile::Record => self.toggle_recording(),
        }
    }

    fn toggle_recording(&mut self) {
        if self.recording {
            // `tick` reports when the file is complete.
            self.recording = false;
            return self.live.stop_recording();
        }
        let started = next_recording(self.specs[self.panel.selected].id).and_then(|path| {
            self.live.start_recording(path.clone())?;
            Ok(path)
        });
        match started {
            Ok(path) => {
                self.say(format!("Recording to {}", path.display()), false);
                self.recording = true;
            }
            Err(why) => self.say(format!("Cannot record: {why}"), true),
        }
    }

    fn key(&mut self, key: Key, repeat: bool) {
        if !self.held.contains(&key) {
            self.held.push(key);
        }
        // These make sense when held down.
        match key {
            Key::PageUp => return self.step_engine(-1),
            Key::PageDown => return self.step_engine(1),
            Key::Char('+' | '=') => return self.set_volume(self.panel.volume + VOLUME_STEP),
            Key::Char('-') => return self.set_volume(self.panel.volume - VOLUME_STEP),
            _ if repeat => return,
            _ => {}
        }
        match key {
            Key::Char('W' | 'S' | 'V') | Key::Up | Key::Down => {
                self.hold = 0.0;
                self.set_autopilot(false);
            }
            Key::Space => {
                self.blip = BLIP;
                self.set_autopilot(false);
            }
            Key::Char(d @ '0'..='9') => {
                self.hold = (d as u8 - b'0') as f64 / 10.0;
                self.set_autopilot(false);
            }
            Key::Char('X') | Key::Right => self.live.send(Command::Shift(1)),
            Key::Char('Z') | Key::Left => self.live.send(Command::Shift(-1)),
            Key::Char('N') => self.live.send(Command::Neutral),
            Key::Char('E') => self.toggle(Tile::Ignition),
            Key::Char('G') => self.toggle(Tile::Gearbox),
            Key::Char('T') => self.toggle(Tile::Traction),
            Key::Char('B') => {
                self.wind = !self.wind;
                self.live.send(Command::Road(self.wind));
                self.say(format!("Tyre and wind noise {}", if self.wind { "on" } else { "off" }), false);
            }
            Key::Char('A') => self.toggle(Tile::Autopilot),
            Key::Char('C') => self.toggle(Tile::Mic),
            Key::Char('R') => self.toggle(Tile::Record),
            Key::Home => self.select(0),
            Key::End => self.select(usize::MAX),
            Key::Char('H') | Key::F(1) => self.panel.help = !self.panel.help,
            Key::Escape if self.panel.help => self.panel.help = false,
            Key::Escape | Key::Char('Q') => self.quit = true,
            _ => {}
        }
    }

    fn press(&mut self, x: f32, y: f32) {
        if self.panel.help {
            self.panel.help = false;
            return;
        }
        let l = self.dash.layout();
        if let Some(i) = l.tiles.iter().position(|r| r.contains(x, y)) {
            return self.toggle(Tile::ALL[i]);
        }
        if l.volume.contains(x, y) {
            self.drag = Some(Drag::Volume);
        }
        for (r, p) in [(l.gas, Pedal::Gas), (l.brake, Pedal::Brake), (l.clutch, Pedal::Clutch)] {
            if r.contains(x, y) {
                self.drag = Some(Drag::Pedal(p, 0.0));
            }
        }
        if let Some(Drag::Pedal(..)) = self.drag {
            self.hold = 0.0;
            self.set_autopilot(false);
        }
        self.drag_to(x, y);
        if let Some(i) = self.dash.engine_at(&self.specs, x, y) {
            self.select(i);
        }
    }

    fn drag_to(&mut self, x: f32, y: f32) {
        let l = self.dash.layout();
        match &mut self.drag {
            Some(Drag::Volume) => {
                let v = dash::volume_at(l, x);
                self.set_volume(v);
            }
            Some(Drag::Pedal(p, v)) => {
                let r = match p {
                    Pedal::Gas => l.gas,
                    Pedal::Brake => l.brake,
                    Pedal::Clutch => l.clutch,
                };
                *v = dash::pedal_at(l, r, y);
            }
            None => {}
        }
    }

    /// Advance the display by `dt` seconds.
    fn tick(&mut self, dt: f32) {
        self.blip = (self.blip - dt).max(0.0);
        self.notice_for -= dt;
        if self.notice_for <= 0.0 {
            self.panel.notice = None;
        }
        self.live.set_controls(self.controls());
        self.live.snapshot(&mut self.snap);
        match self.live.recorded() {
            Some((path, Ok(()))) => self.say(format!("Saved {}", path.display()), false),
            Some((path, Err(why))) => {
                self.recording = false;
                self.say(format!("Recording to {} stopped: {why}", path.display()), true);
            }
            None => {}
        }
        let (result, count) = self.snap.last_shift;
        if count != self.shifts_seen {
            self.shifts_seen = count;
            if result == ShiftResult::TooFast {
                self.say("No downshift: the revs would pass the redline".into(), true);
                self.notice_for = 2.5;
            }
        }
        self.dash.update(&self.specs, &self.snap, &self.panel, dt);
    }

    fn draw(&mut self, canvas: &mut Canvas, scale: f32) {
        self.dash.draw(canvas, scale, &self.specs, &self.snap, &self.panel);
    }
}

/// First unused `recordings/<id>-<n>.wav`.
fn next_recording(id: &str) -> std::io::Result<PathBuf> {
    let dir = PathBuf::from("recordings");
    std::fs::create_dir_all(&dir)?;
    let mut paths = (1..10_000).map(|n| dir.join(format!("{id}-{n:03}.wav")));
    paths.find(|p| !p.exists()).ok_or_else(|| std::io::Error::other("too many recordings"))
}

impl WindowApp for App {
    fn event(&mut self, e: Event) {
        match e {
            Event::KeyDown { key, repeat } => self.key(key, repeat),
            Event::KeyUp { key } => self.held.retain(|k| *k != key),
            Event::MouseMove { x, y } => {
                self.panel.mouse = (x, y);
                // (-1, -1) means the pointer left; a drag stays where it was.
                if (x, y) != (-1.0, -1.0) {
                    self.drag_to(x, y);
                }
            }
            Event::MouseDown { x, y } => {
                self.panel.mouse = (x, y);
                self.press(x, y);
            }
            Event::MouseUp { .. } => self.drag = None,
            Event::Wheel { x, y, lines } => {
                let l = self.dash.layout();
                if l.volume.contains(x, y) {
                    self.set_volume(self.panel.volume + lines.clamp(-4.0, 4.0) * VOLUME_STEP);
                } else if l.list.contains(x, y) {
                    // Touchpads send fractions of a notch.
                    self.wheel -= lines;
                    let steps = self.wheel.trunc();
                    self.wheel -= steps;
                    self.step_engine(steps as i32);
                }
            }
            Event::Blur => {
                self.held.clear();
                self.drag = None;
            }
            Event::Close => self.quit = true,
        }
        // Do not wait for the next frame: pedals should feel immediate.
        self.live.set_controls(self.controls());
    }

    fn frame(&mut self, canvas: &mut Canvas, scale: f32) {
        let now = Instant::now();
        let dt = self.last_frame.replace(now).map_or(0.016, |t| (now - t).as_secs_f32());
        self.tick(dt.clamp(0.0, 0.1));
        self.draw(canvas, scale);
    }

    fn wants_quit(&self) -> bool {
        self.quit
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn app() -> (App, AudioCallback) {
        let specs = crate::catalog::all();
        let (live, callback) = Live::new(specs.clone(), 0);
        let mut app = App::new(specs, live, 0);
        app.draw(&mut Canvas::new(1280, 800), 1.0);
        (app, callback)
    }
    fn down(app: &mut App, key: Key) {
        app.event(Event::KeyDown { key, repeat: false });
    }
    fn up(app: &mut App, key: Key) {
        app.event(Event::KeyUp { key });
    }

    #[test]
    fn pedals_follow_keys() {
        let (mut a, _cb) = app();
        assert!(a.controls().automatic, "automatic gearbox is the default");
        for (key, other, read) in [
            (Key::Char('W'), Key::Up, (|c: Controls| c.throttle) as fn(Controls) -> f64),
            (Key::Char('S'), Key::Down, |c: Controls| c.brake),
        ] {
            down(&mut a, key);
            assert_eq!(read(a.controls()), 1.0);
            down(&mut a, other);
            up(&mut a, key);
            assert_eq!(read(a.controls()), 1.0, "the other key still holds it");
            up(&mut a, other);
            assert_eq!(read(a.controls()), 0.0);
        }
        down(&mut a, Key::Char('V'));
        assert_eq!(a.controls().clutch, 1.0);
        a.event(Event::Blur);
        assert_eq!(a.controls().clutch, 0.0);
    }

    #[test]
    fn digits_hold_until_the_next_pedal() {
        let (mut a, _cb) = app();
        down(&mut a, Key::Char('4'));
        up(&mut a, Key::Char('4'));
        assert_eq!(a.controls().throttle, 0.4);
        a.event(Event::Blur);
        assert_eq!(a.controls().throttle, 0.4);
        down(&mut a, Key::Char('S'));
        assert_eq!((a.controls().throttle, a.controls().brake), (0.0, 1.0));
    }

    #[test]
    fn blip_is_short() {
        let (mut a, _cb) = app();
        down(&mut a, Key::Space);
        assert_eq!(a.controls().throttle, 1.0);
        a.event(Event::KeyDown { key: Key::Space, repeat: true });
        for _ in 0..20 {
            a.tick(0.01);
        }
        assert_eq!(a.controls().throttle, 0.0);
    }

    #[test]
    fn any_pedal_takes_over_from_the_autopilot() {
        let (mut a, _cb) = app();
        for key in [Key::Char('W'), Key::Down, Key::Char('V'), Key::Space, Key::Char('5')] {
            a.set_autopilot(true);
            down(&mut a, key);
            assert!(!a.panel.autopilot, "{key:?}");
            up(&mut a, key);
        }
        a.set_autopilot(true);
        let gas = a.dash.layout().gas;
        a.event(Event::MouseDown { x: gas.cx(), y: gas.cy() });
        assert!(!a.panel.autopilot);
        // Changing the microphone does not.
        a.set_autopilot(true);
        down(&mut a, Key::Char('C'));
        assert!(a.panel.autopilot);
    }

    #[test]
    fn mouse_works_pedals_volume_and_tiles() {
        let (mut a, _cb) = app();
        let l = a.dash.layout().clone();
        a.event(Event::MouseDown { x: l.gas.cx(), y: l.gas.bottom() - 1.0 });
        assert!(a.controls().throttle < 0.02);
        a.event(Event::MouseMove { x: 5000.0, y: -300.0 });
        assert_eq!(a.controls().throttle, 1.0);
        a.event(Event::MouseMove { x: 0.0, y: l.gas.bottom() + 5.0 });
        a.event(Event::MouseMove { x: -1.0, y: -1.0 });
        assert_eq!(a.controls().throttle, 0.0, "leaving the window is not flooring it");
        a.event(Event::MouseUp { x: 0.0, y: 0.0 });
        assert_eq!(a.controls().throttle, 0.0);

        a.event(Event::MouseDown { x: l.volume.x, y: l.volume.cy() });
        assert_eq!(a.panel.volume, 0.0);
        a.event(Event::MouseMove { x: l.volume.right(), y: 0.0 });
        assert_eq!(a.panel.volume, 1.0);
        a.event(Event::MouseUp { x: 0.0, y: 0.0 });
        a.event(Event::Wheel { x: l.volume.cx(), y: l.volume.cy(), lines: -1.0 });
        assert!((a.panel.volume - 0.95).abs() < 1e-6);

        let gearbox = l.tiles[1];
        a.event(Event::MouseDown { x: gearbox.cx(), y: gearbox.cy() });
        assert!(!a.controls().automatic);
    }

    #[test]
    fn escape_closes_help_first() {
        let (mut a, _cb) = app();
        down(&mut a, Key::F(1));
        assert!(a.panel.help);
        down(&mut a, Key::Escape);
        assert!(!a.panel.help && !a.wants_quit());
        down(&mut a, Key::Escape);
        assert!(a.wants_quit());
    }

    #[test]
    fn choosing_engines_stays_inside_the_list() {
        let (mut a, _cb) = app();
        let last = a.specs.len() - 1;
        down(&mut a, Key::PageUp);
        assert_eq!(a.panel.selected, 0);
        down(&mut a, Key::End);
        down(&mut a, Key::PageDown);
        assert_eq!(a.panel.selected, last);
        let list = a.dash.layout().list;
        for _ in 0..last + 3 {
            a.event(Event::Wheel { x: list.cx(), y: list.cy(), lines: 0.5 });
            a.event(Event::Wheel { x: list.cx(), y: list.cy(), lines: 0.5 });
        }
        assert_eq!(a.panel.selected, 0);
    }

    #[test]
    fn unknown_engines_are_named() {
        let specs = crate::catalog::all();
        assert_eq!(find(&specs, None), Ok(0));
        assert_eq!(find(&specs, Some(specs[0].id)), Ok(0));
        assert!(find(&specs, Some("steam")).unwrap_err().contains(specs[0].id));
    }

    #[test]
    fn draws_at_any_size() {
        for (w, h) in [(0, 0), (1, 1), (320, 200), (900, 560), (1000, 1600)] {
            let (mut a, mut cb) = app();
            let mut block = [[0.0f32; 2]; 480];
            let mut c = Canvas::new(w, h);
            for help in [false, true] {
                a.panel.help = help;
                for _ in 0..3 {
                    cb(&mut block);
                    a.frame(&mut c, 1.0);
                }
            }
        }
    }
}
