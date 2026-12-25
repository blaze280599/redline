//! The whole console: static layer, moving parts, and the smoothing in between.

use super::canvas::{Canvas, Rect, ink, mix};
use super::dial;
use super::font::{self, Type};
use super::layout::{Layout, Tile};
use super::scopes::{self, Scope, Spectrum};
use super::strobe::{self, Strobe};
use super::theme::*;
use crate::P_ATM;
use crate::live::Snapshot;
use crate::spec::{EngineSpec, Family, Induction, Load};
use crate::types::Mic;

/// What the app wants shown besides the snapshot.
#[derive(Clone, Debug)]
pub struct Panel {
    /// Engine asked for; differs from the sounding one while it loads.
    pub selected: usize,
    pub automatic: bool,
    pub traction: bool,
    pub autopilot: bool,
    pub mic: Mic,
    pub volume: f32,
    pub help: bool,
    /// Mouse position.
    pub mouse: (f32, f32),
    /// Shown in place of the key reminders; true = something went wrong.
    pub notice: Option<(String, bool)>,
    /// There is no sound device.
    pub silent: bool,
}

/// Critically damped follower.
#[derive(Default)]
struct Spring {
    x: f32,
    v: f32,
}

impl Spring {
    fn follow(&mut self, to: f32, hz: f32, dt: f32) -> f32 {
        let w = std::f32::consts::TAU * hz;
        // Exact solution, so it is stable for any frame time.
        let (d, e) = (self.x - to, (-w * dt).exp());
        let k = self.v + w * d;
        self.x = to + (d + k * dt) * e;
        self.v = (self.v - w * k * dt) * e;
        self.x
    }
}

/// Numbers that are read rather than watched: smoothed, and changed a few times a second.
#[derive(Default)]
struct Digits {
    smooth: [f32; 6],
    shown: [f32; 6],
    due: f32,
}

const RPM: usize = 0;
const TORQUE: usize = 1;
const POWER: usize = 2;
const BOOST: usize = 3;
const ACCEL: usize = 4;
const CPU: usize = 5;

/// Largest and smallest value on a strip meter.
type Range = (f32, f32);

pub struct Dash {
    layout: Layout,
    base: Canvas,
    /// What the static layer was painted for.
    painted: Option<(usize, usize, f32, usize)>,
    engine: usize,
    rpm: Spring,
    telltale: f32,
    telltale_age: f32,
    digits: Digits,
    pedals: [f32; 3],
    lamps: [f32; 6],
    list: List,
    scope: Scope,
    spectrum: Spectrum,
    strobe: Option<Strobe>,
    time: f32,
}

impl Default for Dash {
    fn default() -> Self {
        Dash {
            layout: Layout::new(1280, 800, 1.0),
            base: Canvas::new(0, 0),
            painted: None,
            engine: usize::MAX,
            rpm: Spring::default(),
            telltale: 0.0,
            telltale_age: 0.0,
            digits: Digits::default(),
            pedals: [0.0; 3],
            lamps: [0.0; 6],
            list: List::default(),
            scope: Scope::default(),
            spectrum: Spectrum::default(),
            strobe: None,
            time: 0.0,
        }
    }
}

impl Dash {
    pub fn layout(&self) -> &Layout {
        &self.layout
    }

    /// Engine under the mouse, if any.
    pub fn engine_at(&self, specs: &[EngineSpec], x: f32, y: f32) -> Option<usize> {
        self.list.hit(&self.layout, specs, x, y)
    }

    /// Advance everything that moves by `dt` seconds.
    pub fn update(&mut self, specs: &[EngineSpec], snap: &Snapshot, panel: &Panel, dt: f32) {
        let spec = &specs[snap.engine];
        let (e, d) = (&snap.telemetry.engine, &snap.telemetry.drive);
        self.time = (self.time + dt) % 3600.0;
        if self.engine != snap.engine {
            self.engine = snap.engine;
            self.strobe = None;
            self.telltale = 0.0;
        }
        let rpm = finite(e.rpm);
        self.rpm.follow(rpm, 14.0, dt);
        self.telltale_age += dt;
        if rpm > self.telltale {
            (self.telltale, self.telltale_age) = (rpm, 0.0);
        } else if self.telltale_age > 5.0 {
            self.telltale += (rpm - self.telltale) * (dt * 1.5).min(1.0);
        }

        let power = finite(e.torque_nm * e.omega) / 1000.0;
        let boost = finite(e.manifold_pa - P_ATM) / 1e5;
        let now = [rpm, finite(e.torque_nm), power, boost, finite(d.accel_g), snap.cpu];
        for (s, n) in self.digits.smooth.iter_mut().zip(now) {
            *s += (n - *s) * (dt * 9.0).min(1.0);
        }
        self.digits.due -= dt;
        if self.digits.due <= 0.0 {
            self.digits.due = 0.09;
            self.digits.shown = self.digits.smooth;
        }

        let geared = d.gears > 0;
        let pedals = [if geared { 1.0 - finite(d.clutch) } else { 0.0 }, finite(d.brake), finite(d.pedal)];
        for (p, want) in self.pedals.iter_mut().zip(pedals) {
            *p += (want.clamp(0.0, 1.0) - *p) * (dt * 30.0).min(1.0);
        }
        // Lamps glow up fast and die slowly, so that a brief event can still be seen.
        let lit = [
            d.launch,
            geared && d.slip.abs() > 0.12,
            d.traction_active,
            geared && d.gear > 0 && d.clutch_slipping,
            e.limiter,
            e.overrun,
        ];
        for (l, on) in self.lamps.iter_mut().zip(lit) {
            *l = if on { 1.0 } else { (*l - dt * 6.0).max(0.0) };
        }

        self.scope.update(spec, snap, dt);
        self.spectrum.update(snap, dt);
        self.strobe.get_or_insert_with(|| Strobe::new(spec)).update(spec, snap, dt);
        self.list.follow(&self.layout, specs, panel.selected, dt);
    }

    pub fn draw(&mut self, c: &mut Canvas, scale: f32, specs: &[EngineSpec], snap: &Snapshot, panel: &Panel) {
        let spec = &specs[snap.engine];
        let key = (c.width(), c.height(), scale, snap.engine);
        if self.painted != Some(key) {
            self.painted = Some(key);
            self.layout = Layout::new(c.width(), c.height(), scale);
            self.list.follow(&self.layout, specs, panel.selected, f32::INFINITY);
            self.base.resize(c.width(), c.height());
            paint_base(&mut self.base, &self.layout, spec);
        }
        c.copy_from(&self.base);
        let l = &self.layout;
        let t = &snap.telemetry;

        let prop = match spec.load {
            Load::Propeller { gear, .. } => self.digits.shown[RPM] * gear as f32,
            Load::Vehicle { .. } => 0.0,
        };
        let reading = dial::Reading {
            rpm: self.rpm.x,
            rpm_text: self.digits.shown[RPM],
            telltale: self.telltale,
            speed_kmh: finite(t.drive.speed) * 3.6,
            prop_rpm: prop,
            time: self.time,
        };
        dial::draw(c, l, spec, t, &reading);
        self.draw_pedals(c, panel);
        self.draw_lamps(c);
        self.draw_meters(c, spec, finite(t.drive.slip));
        self.scope.draw(c, l, spec);
        self.spectrum.draw(c, l, spec, finite(t.engine.rpm));
        if let Some(s) = &self.strobe {
            scopes::draw_pressure(c, l, spec, snap, s);
            strobe::draw(c, l, spec, snap, s);
        }
        self.list.draw(c, l, specs, snap.engine, panel, self.time);
        self.draw_header(c, panel);
        self.draw_tiles(c, snap, panel);
        if panel.help {
            draw_help(c, l);
        }
    }

    fn draw_pedals(&self, c: &mut Canvas, panel: &Panel) {
        let l = &self.layout;
        for (r, v) in [l.clutch, l.brake, l.gas].into_iter().zip(self.pedals) {
            let well = pedal_well(l, r);
            let inner = well.inset(2.5 * l.u, 2.5 * l.u);
            let h = inner.h * v;
            let fill = Rect::new(inner.x, inner.bottom() - h, inner.w, h);
            if h > 0.5 {
                c.rrect_gradient(fill, 1.5 * l.u, IVORY, 0xb8bcaa);
            }
            if r.contains(panel.mouse.0, panel.mouse.1) && well.contains(well.x, panel.mouse.1) {
                c.rect(Rect::new(well.x, panel.mouse.1.round(), well.w, (1.5 * l.u).max(1.0)), SIGNAL);
            }
        }
    }

    fn draw_lamps(&self, c: &mut Canvas) {
        let l = &self.layout;
        for ((x, name), lit) in lamp_places(l).into_iter().zip(self.lamps) {
            let r = 4.6 * l.u;
            let y = l.lamps.cy();
            let color = if name == "LIMITER" { SIGNAL } else { IVORY };
            c.disc(x + r, y, r, mix(0x141c19, color, lit));
            if lit > 0.02 {
                c.glow(x + r, y, r * 3.2, ink(color, 0.4 * lit));
            }
            let t = lamp_type(l);
            c.text(x + 2.0 * r + 5.0 * l.u, middle(y, t), t, mix(WORN, IVORY, lit), name);
        }
    }

    fn draw_meters(&self, c: &mut Canvas, spec: &EngineSpec, slip: f32) {
        let l = &self.layout;
        let d = &self.digits;
        let small = Type::new(l.text(11.0), REGULAR);
        let ranges = meter_ranges(spec);
        let hp = d.shown[POWER] * 1.341;
        let texts = [
            (d.shown[TORQUE], 0, "Nm", String::new()),
            (d.shown[POWER], if ranges[1].1 < 20.0 { 1 } else { 0 }, "kW", format!("{:.0} hp", if hp.abs() < 0.5 { 0.0 } else { hp }).replace('-', "\u{2212}")),
            (d.shown[BOOST], 2, "bar", String::new()),
            (d.shown[ACCEL], 2, "g", if slip.abs() > 0.02 { format!("slip {:.0}%", slip * 100.0).replace('-', "\u{2212}") } else { String::new() }),
        ];
        for (i, (value, decimals, unit, side)) in texts.into_iter().enumerate() {
            let r = l.meters[i];
            let big = Type::new(25.0 * l.u, 2.3);
            let base = r.y + l.text(11.0) * 0.8 + 27.0 * l.u;
            // A readout resting at zero should not flicker between 0 and -0.
            let tiny = 0.5 * 0.1f32.powi(decimals);
            let value = if value.abs() < tiny { 0.0 } else { value };
            let s = format!("{value:.0$}", decimals as usize).replace('-', "\u{2212}");
            let w = c.text(r.x, base, big, IVORY, &s);
            c.text(r.x + w + 4.0 * l.u, base, small, WORN, unit);
            c.text_right(r.right(), r.y + l.text(11.0) * 0.8, small, WORN, &side);

            let track = meter_track(l, r);
            let x = |v: f32| {
                let (lo, hi) = ranges[i];
                track.x + track.w * ((v - lo) / (hi - lo)).clamp(0.0, 1.0)
            };
            let (zero, now) = (x(0.0), x(d.smooth[i + 1]));
            c.rect(Rect::new(zero.min(now), track.y, (now - zero).abs(), track.h), IVORY);
            let mark = 1.6 * l.u.max(0.7);
            c.rect(Rect::new(now - mark, track.y - 2.0 * l.u, 2.0 * mark, track.h + 4.0 * l.u), IVORY);
        }
    }

    fn draw_header(&self, c: &mut Canvas, panel: &Panel) {
        let l = &self.layout;
        let t = Type::new(l.text(12.0), REGULAR);
        let base = l.volume.y + l.text(11.5) * 0.9;
        let level = if panel.volume <= 0.0 { "off".to_string() } else { format!("{:.0}%", panel.volume * 100.0) };
        let (level, color) = if panel.silent { ("no device".to_string(), SIGNAL) } else { (level, IVORY) };
        c.text_right(l.volume.right(), base, t, color, &level);
        let track = slider(l, l.volume);
        let x = track.x + track.w * panel.volume;
        c.rrect(Rect::new(track.x, track.y, x - track.x, track.h), track.h * 0.5, IVORY);
        c.disc(x, track.cy() + 1.5 * l.u, 7.5 * l.u, ink(0, 0.4));
        c.disc(x, track.cy(), 7.0 * l.u, IVORY);
        c.disc(x, track.cy(), 2.2 * l.u, PLATE_BOTTOM);

        let cpu = self.digits.shown[CPU];
        let busy = if cpu > 0.8 { SIGNAL } else { IVORY };
        c.text_right(l.cpu.right(), base, t, busy, &format!("{:.0}%", cpu * 100.0));
        let track = slider(l, l.cpu);
        c.rrect(Rect::new(track.x, track.y, track.w * cpu.clamp(0.0, 1.0), track.h), track.h * 0.5, busy);
    }

    fn draw_tiles(&self, c: &mut Canvas, snap: &Snapshot, panel: &Panel) {
        let l = &self.layout;
        let d = &snap.telemetry.drive;
        for (tile, r) in Tile::ALL.into_iter().zip(l.tiles) {
            let (key, name, on) = match tile {
                Tile::Ignition if snap.telemetry.engine.cranking => ("E", "Cranking".to_string(), true),
                Tile::Ignition => ("E", "Ignition".to_string(), d.ignition),
                Tile::Gearbox if panel.automatic => ("G", "Automatic".to_string(), true),
                Tile::Gearbox => ("G", "Manual".to_string(), false),
                Tile::Traction => ("T", "Traction".to_string(), panel.traction),
                Tile::Autopilot => ("A", "Autopilot".to_string(), panel.autopilot),
                Tile::Mic => ("C", panel.mic.name().to_string(), true),
                Tile::Record => match snap.recording_seconds {
                    Some(s) => ("R", format!("{}:{:02}", s as u32 / 60, s as u32 % 60), true),
                    None => ("R", "Record".to_string(), false),
                },
            };
            let hover = r.contains(panel.mouse.0, panel.mouse.1);
            draw_tile(c, l, r, key, &name, on, hover);
            if tile == Tile::Record && on && self.time.fract() < 0.6 {
                c.disc(r.right() - 24.0 * l.u, r.cy(), 4.0 * l.u, SIGNAL);
            }
        }
        let t = Type::new(l.text(12.5), REGULAR);
        let y = middle(l.hints.cy(), t);
        if let Some((text, bad)) = &panel.notice {
            let color = if *bad { SIGNAL } else { IVORY };
            c.text_right(l.hints.right(), y, t, color, &font::elide(text, t, l.hints.w));
            return;
        }
        draw_hints(c, l, t, y);
    }
}

fn finite(v: f64) -> f32 {
    if v.is_finite() { v as f32 } else { 0.0 }
}

/// Paint all that stays the same from frame to frame.
fn paint_base(c: &mut Canvas, l: &Layout, spec: &EngineSpec) {
    let u = l.u;
    plate(c, u);

    let name = Type::new(31.0 * u, 2.5);
    let blurb = Type::new(l.text(14.0), REGULAR);
    let t = &l.title;
    c.text(t.x, t.y + 24.0 * u, name, IVORY, &font::elide(spec.name, name, t.w));
    c.text(t.x, t.bottom() - 3.0 * u, blurb, WORN, &font::elide(spec.blurb, blurb, t.w));
    groove(c, t.x, t.bottom() + 6.0 * u, l.cpu.right() - t.x);

    let small = legend(l.text(11.5));
    for (r, name) in [(l.volume, "VOLUME"), (l.cpu, "LOAD")] {
        c.text(r.x, r.y + l.text(11.5) * 0.9, small, WORN, name);
        let s = slider(l, r);
        window(c, s, s.h * 0.5, u);
    }

    for (r, key) in [(l.clutch, "V"), (l.brake, "S"), (l.gas, "W")] {
        let well = pedal_well(l, r);
        window(c, well, 3.0 * u, u);
        for i in 1..4 {
            let y = (well.y + well.h * i as f32 / 4.0).round();
            c.rect(Rect::new(well.x, y, well.w, 1.0), 0x26332e);
        }
        let key_type = Type::new(l.text(14.0), 2.4);
        c.text_center(r.cx(), well.y - 7.0 * u, key_type, WORN, key);
    }

    dial::paint_face(c, l, spec);

    let small = legend(l.text(11.0));
    let names = ["TORQUE", "POWER", "MANIFOLD", "ACCEL"];
    for ((r, name), (lo, hi)) in l.meters.iter().zip(names).zip(meter_ranges(spec)) {
        c.text(r.x, r.y + l.text(11.0) * 0.8, small, WORN, name);
        let track = meter_track(l, *r);
        window(c, track, track.h * 0.5, u);
        let zero = track.x + track.w * (0.0 - lo) / (hi - lo);
        c.rect(Rect::new((zero - 0.5 * u).round(), track.y - 5.0 * u, u.max(1.0), 4.0 * u), WORN);
    }

    scopes::paint_screens(c, l, spec);
    strobe::paint_screen(c, l, spec);
}

/// End points of the four strip meters.
fn meter_ranges(spec: &EngineSpec) -> [Range; 4] {
    let torque = spec.torque_nm.max(1.0) as f32;
    let power = torque * spec.redline as f32 * std::f32::consts::PI / 30.0 / 1000.0;
    let boost = match spec.induction {
        Induction::Natural => 0.0,
        Induction::Turbo { boost_bar, .. } | Induction::Roots { boost_bar, .. } => boost_bar as f32 * 1.2,
    };
    let grip = match spec.load {
        Load::Vehicle { grip, .. } => (grip as f32 * 1.3).max(0.5),
        Load::Propeller { .. } => 1.0,
    };
    [(-0.25 * torque, 1.1 * torque), (-0.25 * power, power), (-1.0, boost.max(0.1)), (-grip, grip)]
}

fn meter_track(l: &Layout, r: Rect) -> Rect {
    let h = (4.0 * l.u).max(3.0);
    Rect::new(r.x, r.bottom() - h - 3.0 * l.u, r.w, h).snap()
}

fn slider(l: &Layout, r: Rect) -> Rect {
    let h = (5.0 * l.u).max(3.0);
    Rect::new(r.x, r.bottom() - 12.0 * l.u - h * 0.5, r.w, h).snap()
}

/// Volume for a mouse position.
pub fn volume_at(l: &Layout, x: f32) -> f32 {
    let s = slider(l, l.volume);
    ((x - s.x) / s.w.max(1.0)).clamp(0.0, 1.0)
}

/// The moving part of a pedal gauge; its key letter stands above.
fn pedal_well(l: &Layout, r: Rect) -> Rect {
    let head = l.text(14.0) + 8.0 * l.u;
    Rect::new(r.x, r.y + head, r.w, r.h - head).snap()
}

/// Pedal travel for a mouse position.
pub fn pedal_at(l: &Layout, r: Rect, y: f32) -> f64 {
    let w = pedal_well(l, r);
    ((w.bottom() - y) / w.h.max(1.0)).clamp(0.0, 1.0) as f64
}

const LAMP_NAMES: [&str; 6] = ["LAUNCH", "WHEELSPIN", "TC", "CLUTCH", "LIMITER", "OVERRUN"];

fn lamp_type(l: &Layout) -> Type {
    legend(l.text(10.5)).tracked(0.03)
}

/// Left edge of each lamp, spread evenly between the edges of the strip.
fn lamp_places(l: &Layout) -> [(f32, &'static str); 6] {
    let t = lamp_type(l);
    let wide = LAMP_NAMES.map(|n| 14.2 * l.u + font::width(n, t));
    let gap = (l.lamps.w - wide.iter().sum::<f32>()) / 5.0;
    let mut x = l.lamps.x;
    let mut i = 0;
    LAMP_NAMES.map(|n| {
        let at = x;
        x += wide[i] + gap;
        i += 1;
        (at, n)
    })
}

/// A switch with its key; a lit bar shows that it is on.
fn draw_tile(c: &mut Canvas, l: &Layout, r: Rect, key: &str, name: &str, on: bool, hover: bool) {
    let u = l.u;
    let r = r.snap();
    let radius = 3.0 * u;
    c.rrect(Rect::new(r.x, r.y + 1.5 * u, r.w, r.h), radius, ink(0, 0.4));
    c.rrect_gradient(r, radius, 0x24302b, 0x171f1c);
    if hover {
        c.rrect(r, radius, ink(0xffffff, 0.07));
    }
    let bar = Rect::new(r.x + 7.0 * u, r.y + 7.0 * u, (3.0 * u).max(2.0), r.h - 14.0 * u).snap();
    if on {
        c.rrect(Rect::new(bar.x - 3.0 * u, bar.y - 3.0 * u, bar.w + 6.0 * u, bar.h + 6.0 * u), 4.0 * u, ink(IVORY, 0.12));
    }
    c.rrect(bar, bar.w * 0.5, if on { IVORY } else { 0x0b100e });
    let t = Type::new(l.text(12.0), if on { 2.2 } else { 2.0 });
    let x = bar.right() + 7.0 * u;
    let y = middle(r.cy(), t);
    c.text(x, y, t, if on { IVORY } else { WORN }, name);
    if hover || r.w - (x - r.x) - font::width(name, t) > t.size * 1.6 {
        c.text_right(r.right() - 7.0 * u, y, t, FAINT, key);
    }
}

/// Key reminders in reading order, with the order in which they are given up when space is short.
const HINTS: [(&str, &str, u8); 8] = [
    ("W", "gas", 1),
    ("S", "brake", 2),
    ("Z X", "shift", 3),
    ("V", "clutch", 6),
    ("Space", "blip", 4),
    ("0-9", "hold", 7),
    ("PgUp PgDn", "engine", 5),
    ("H", "help", 0),
];

fn draw_hints(c: &mut Canvas, l: &Layout, t: Type, y: f32) {
    let (bold, gap, between) = (Type { weight: 2.5, ..t }, 5.0 * l.u, 15.0 * l.u);
    let width = |(key, what, _): &(&str, &str, u8)| font::width(key, bold) + gap + font::width(what, t) + between;
    let total = |keep: u8| HINTS.iter().filter(|h| h.2 < keep).map(width).sum::<f32>() - between;
    let keep = (1..=HINTS.len() as u8).rev().find(|k| total(*k) <= l.hints.w).unwrap_or(0);
    let mut x = l.hints.right() - total(keep);
    for h in HINTS.iter().filter(|h| h.2 < keep) {
        let k = c.text(x, y, bold, IVORY, h.0);
        c.text(x + k + gap, y, t, WORN, h.1);
        x += width(h);
    }
}

const KEYS: [(&str, &str); 20] = [
    ("W  \u{2191}", "Gas"),
    ("S  \u{2193}", "Brake"),
    ("X  \u{2192}", "Shift up"),
    ("Z  \u{2190}", "Shift down"),
    ("V", "Clutch"),
    ("N", "Neutral"),
    ("Space", "Blip the throttle"),
    ("1 - 9", "Hold the gas at 10 to 90 %"),
    ("0", "Let go again"),
    ("PgUp PgDn", "Previous, next engine"),
    ("E", "Ignition"),
    ("G", "Automatic or manual gearbox"),
    ("T", "Traction control"),
    ("B", "Tyre and wind noise"),
    ("A", "Autopilot drives"),
    ("C", "Next microphone"),
    ("R", "Record to a WAV file"),
    ("+  \u{2212}", "Volume"),
    ("H  F1", "This help"),
    ("Q  Esc", "Quit"),
];

fn draw_help(c: &mut Canvas, l: &Layout) {
    let u = l.u;
    let (w, h) = (c.width() as f32, c.height() as f32);
    c.rect(Rect::new(0.0, 0.0, w, h), ink(0x0a0f0d, 0.72));
    let t = Type::new(l.text(15.0), REGULAR);
    let row = t.size * 1.85;
    let rows = KEYS.len().div_ceil(2);
    let foot = t.size * 2.6;
    let size = (t.size * 47.0, row * rows as f32 + t.size * 5.0 + foot);
    let r = Rect::new((w - size.0) * 0.5, (h - size.1) * 0.5, size.0, size.1).snap();
    c.rrect(Rect::new(r.x, r.y + 6.0 * u, r.w, r.h), 8.0 * u, ink(0, 0.5));
    c.rrect_gradient(r, 6.0 * u, PLATE_TOP, PLATE_BOTTOM);
    c.rrect_stroke(r.inset(0.5, 0.5), 6.0 * u, 1.0, ink(0xffffff, 0.15));
    let pad = t.size * 2.0;
    let title = Type::new(l.text(24.0), 2.5);
    c.text(r.x + pad, r.y + t.size * 2.9, title, IVORY, "Controls");
    let top = r.y + t.size * 5.2;
    let column = (r.w - pad) * 0.5;
    for (i, (key, what)) in KEYS.iter().enumerate() {
        let (x, y) = (r.x + pad + (i / rows) as f32 * column, top + (i % rows) as f32 * row);
        c.text(x, y, Type { weight: 2.5, ..t }, IVORY, key);
        c.text(x + t.size * 6.1, y, t, 0xcfd3c4, what);
    }
    let tip = "The mouse works too: drag the pedals and the volume, click engines and switches.";
    let small = Type::new(l.text(13.0), REGULAR);
    let y = r.bottom() - t.size * 1.4;
    groove(c, r.x + pad, y - t.size * 1.8, r.w - 2.0 * pad);
    c.text(r.x + pad, y, small, WORN, &font::elide(tip, small, r.w - 2.0 * pad));
}

/// The engine list. It scrolls by itself to keep the selected engine in view.
#[derive(Default)]
struct List {
    scroll: f32,
}

enum Row {
    Heading(&'static str),
    Engine(usize),
}

fn family_name(f: Family) -> &'static str {
    match f {
        Family::Vee => "V ENGINES",
        Family::Inline => "INLINE",
        Family::Bike => "BIKES",
        Family::Oddball => "ODDBALLS",
        Family::Heavy => "HEAVY DUTY",
    }
}

impl List {
    /// Rows from the top of the list: content, y, height.
    fn rows(l: &Layout, specs: &[EngineSpec]) -> Vec<(Row, f32, f32)> {
        let row = (25.0 * l.u).max(l.text(14.0) * 1.6).round();
        let head = (30.0 * l.u).max(l.text(11.5) * 2.3).round();
        let mut rows = Vec::with_capacity(specs.len() + 8);
        let mut y = 0.0;
        let mut family = None;
        for (i, s) in specs.iter().enumerate() {
            if family != Some(s.family) {
                family = Some(s.family);
                // The first heading needs no air above it.
                let h = if i == 0 { head * 0.72 } else { head };
                rows.push((Row::Heading(family_name(s.family)), y, h));
                y += h;
            }
            rows.push((Row::Engine(i), y, row));
            y += row;
        }
        rows
    }

    fn follow(&mut self, l: &Layout, specs: &[EngineSpec], selected: usize, dt: f32) {
        let rows = Self::rows(l, specs);
        let Some((_, y, h)) = rows.last() else { return };
        let most = (y + h - l.list.h).max(0.0);
        let Some((_, y, h)) = rows.iter().find(|(r, ..)| matches!(r, Row::Engine(i) if *i == selected)) else {
            return;
        };
        // Keep it off the edges so that there is always something to click next.
        let margin = l.list.h * 0.25;
        let want = self.scroll.clamp((y + h + margin - l.list.h).min(y - margin), (y - margin).max(y + h + margin - l.list.h));
        let want = want.clamp(0.0, most);
        self.scroll += (want - self.scroll) * (dt * 12.0).min(1.0);
    }

    fn hit(&self, l: &Layout, specs: &[EngineSpec], x: f32, y: f32) -> Option<usize> {
        if !l.list.contains(x, y) {
            return None;
        }
        let at = y - l.list.y + self.scroll;
        Self::rows(l, specs).into_iter().find_map(|(r, top, h)| match r {
            Row::Engine(i) if at >= top && at < top + h => Some(i),
            _ => None,
        })
    }

    fn draw(&self, c: &mut Canvas, l: &Layout, specs: &[EngineSpec], sounding: usize, panel: &Panel, time: f32) {
        let u = l.u;
        let r = l.list;
        let hover = self.hit(l, specs, panel.mouse.0, panel.mouse.1);
        let (name_type, bold) = (Type::new(l.text(14.0), REGULAR), Type::new(l.text(14.0), 2.4));
        let side = Type::new(l.text(12.0), REGULAR);
        let bar_w = 4.0 * u;
        let inner = r.w - bar_w - 8.0 * u;
        let rows = Self::rows(l, specs);
        let total = rows.last().map_or(0.0, |(_, y, h)| y + h);
        c.clip(r);
        for (row, y, h) in rows {
            let y = (r.y + y - self.scroll).round();
            if y + h < r.y || y > r.bottom() {
                continue;
            }
            // Fade towards an edge only if there is more beyond it.
            let above = if self.scroll > 1.0 { (y - r.y) / (h * 1.2) + 0.15 } else { 1.0 };
            let below =
                if total - self.scroll > r.h + 1.0 { (r.bottom() - y - h) / (h * 1.2) + 0.15 } else { 1.0 };
            let show = above.min(below).clamp(0.0, 1.0);
            let line = Rect::new(r.x, y, inner, h);
            match row {
                Row::Heading(name) => {
                    let t = legend(l.text(11.5));
                    let base = y + h - 8.0 * u;
                    let w = c.text(r.x, base, t, ink(WORN, show), name);
                    let x = r.x + w + 8.0 * u;
                    c.rect(Rect::new(x, (base - t.cap() * 0.5).round(), r.x + inner - x, 1.0), ink(WORN, 0.28 * show));
                }
                Row::Engine(i) => {
                    let spec = &specs[i];
                    let chosen = i == panel.selected;
                    if chosen {
                        c.rrect_gradient(line, 3.0 * u, 0xf7f1df, 0xdcd5c0);
                    } else if hover == Some(i) {
                        c.rrect(line, 3.0 * u, ink(0xffffff, 0.08));
                    }
                    let t = if chosen { bold } else { name_type };
                    let pad = 8.0 * u;
                    let base = middle(line.cy(), t);
                    let size = if spec.litres < 0.95 {
                        format!("{:.0} cc", spec.litres * 1000.0)
                    } else {
                        format!("{:.1} L", spec.litres)
                    };
                    let room = inner - 2.0 * pad;
                    let size_w = font::width(&size, side);
                    let color = if chosen { SOOT } else { IVORY };
                    let fits = font::width(spec.name, t) + size_w + 8.0 * u <= room;
                    let name = font::elide(spec.name, t, room);
                    c.text(line.x + pad, base, t, ink(color, if chosen { 1.0 } else { show }), &name);
                    let x = line.right() - pad;
                    if chosen && sounding != i {
                        // Being built: a turning arc.
                        let a = (time * 7.0) % std::f32::consts::TAU;
                        let q = 5.0 * u;
                        c.disc(x - q, line.cy(), q * 2.0, 0xe9e3cf);
                        c.arc((x - q, line.cy()), q, 2.2 * u, (a, a + 4.2), SIGNAL);
                    } else if fits {
                        let color = if chosen { ink(0x6b6a5c, 1.0) } else { ink(WORN, show * 0.85) };
                        c.text_right(x, base, side, color, &size);
                    }
                }
            }
        }
        if total > r.h {
            let track = Rect::new(r.right() - bar_w, r.y, bar_w, r.h);
            c.rrect(track, bar_w * 0.5, ink(0, 0.25));
            let thumb = Rect::new(track.x, r.y + r.h * self.scroll / total, bar_w, r.h * r.h / total);
            c.rrect(thumb, bar_w * 0.5, WORN);
        }
        c.unclip();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lamps_fit_on_their_strip() {
        for (w, h, s) in [(900, 560, 1.0), (1280, 800, 1.0), (1280, 800, 1.25), (1920, 1080, 1.0), (3840, 2160, 2.0)] {
            let l = Layout::new(w, h, s);
            let p = lamp_places(&l);
            for i in 1..6 {
                let end = p[i - 1].0 + 14.2 * l.u + font::width(p[i - 1].1, lamp_type(&l));
                assert!(p[i].0 > end + 4.0 * l.u, "{} runs into {} at {w}x{h}", p[i - 1].1, p[i].1);
            }
        }
    }

    #[test]
    fn list_rows_can_be_hit() {
        let mut spec = crate::catalog::all().remove(0);
        let mut specs = Vec::new();
        for i in 0..30 {
            spec.family = if i < 12 { Family::Vee } else { Family::Heavy };
            specs.push(spec.clone());
        }
        let l = Layout::new(1280, 800, 1.0);
        for selected in [0, 7, 29] {
            let mut list = List::default();
            list.follow(&l, &specs, selected, 10.0);
            let (_, y, h) = List::rows(&l, &specs)
                .into_iter()
                .find(|(r, ..)| matches!(r, Row::Engine(i) if *i == selected))
                .unwrap();
            let screen = l.list.y + y - list.scroll + h * 0.5;
            assert!(l.list.contains(l.list.x + 5.0, screen), "{selected} is scrolled out of view");
            assert_eq!(list.hit(&l, &specs, l.list.x + 5.0, screen), Some(selected));
        }
        assert_eq!(List::default().hit(&l, &specs, l.list.right() + 5.0, l.list.y + 50.0), None);
    }

    #[test]
    fn spring_settles_without_overshoot() {
        for dt in [0.001, 0.016, 0.2] {
            let mut s = Spring::default();
            for _ in 0..(1.0 / dt) as usize {
                assert!(s.follow(1.0, 14.0, dt) <= 1.0 + 1e-4);
            }
            assert!((s.x - 1.0).abs() < 1e-3, "{}", s.x);
        }
    }
}
