//! The engine in slow motion.
//!
//! At 6000 rpm a valve opens and closes between two screen frames, so drawing the instantaneous state
//! only flickers. This works like a stroboscope instead: every snapshot tells what each cylinder is doing
//! at one shaft angle, those sightings are collected into one table per cycle, and the table is played
//! back at a speed the eye can follow.

use super::canvas::{Canvas, Rect, ink, mix};
use super::font::Type;
use super::layout::Layout;
use super::theme::*;
use crate::live::Snapshot;
use crate::spec::{Cycle, EngineSpec};
use std::f32::consts::{PI, TAU};

/// Table entries per cycle.
const BINS: usize = 144;

pub struct Strobe {
    /// Openings and flame by shaft angle after a cylinder's firing TDC, 0..1.
    pub intake: Vec<f32>,
    pub exhaust: Vec<f32>,
    flame: Vec<f32>,
    /// Slow-motion shaft angle, degrees.
    pub phase: f32,
    /// How many times slower than the real engine.
    pub slowdown: f32,
}

impl Strobe {
    /// Starts from the cam card; sightings then replace it.
    pub fn new(spec: &EngineSpec) -> Strobe {
        let cam = &spec.cam;
        let (span, exhaust, intake) = match spec.cycle {
            Cycle::TwoStroke => (360.0, (cam.evo, 360.0 - cam.evo), (cam.ivo, 360.0 - cam.ivo)),
            _ => (720.0, (cam.evo, cam.evc), (cam.ivo, cam.ivc)),
        };
        let lift = |(open, close): (f64, f64)| {
            let at = |i: usize| {
                let u = (i as f64 / BINS as f64 * span - open) / (close - open).max(1.0);
                if (0.0..1.0).contains(&u) { (u as f32 * PI).sin() } else { 0.0 }
            };
            (0..BINS).map(at).collect()
        };
        Strobe { intake: lift(intake), exhaust: lift(exhaust), flame: vec![0.0; BINS], phase: 0.0, slowdown: 1.0 }
    }

    pub fn update(&mut self, spec: &EngineSpec, snap: &Snapshot, dt: f32) {
        let cycle = spec.cycle.degrees() as f32;
        let e = &snap.telemetry.engine;
        let rpm = e.rpm as f32;
        if snap.cylinders.len() == spec.cylinders.len() && rpm > 20.0 {
            for (v, c) in snap.cylinders.iter().zip(&spec.cylinders) {
                let deg = (e.theta as f32 - c.fire_deg as f32).rem_euclid(cycle);
                let i = ((deg / cycle * BINS as f32) as usize).min(BINS - 1);
                for (table, seen) in
                    [(&mut self.intake, v.intake), (&mut self.exhaust, v.exhaust), (&mut self.flame, v.flame)]
                {
                    table[i] += (seen.clamp(0.0, 1.0) - table[i]) * 0.6;
                }
            }
        }
        if !e.running {
            self.flame.iter_mut().for_each(|f| *f *= 1.0 - (dt * 4.0).min(1.0));
        }
        let real = rpm / 60.0 * 360.0;
        let slow = (0.45 + 0.55 * rpm / spec.redline as f32) * 360.0;
        let speed = real.min(slow);
        self.slowdown = if speed > 1.0 { real / speed } else { 1.0 };
        self.phase = (self.phase + speed * dt).rem_euclid(cycle);
    }

    /// Smoothly interpolated table entry, `turn` = 0..1 of the cycle after firing.
    fn sample(table: &[f32], turn: f32) -> f32 {
        let at = turn.rem_euclid(1.0) * BINS as f32;
        let i = at as usize;
        let f = at - i as f32;
        table[i % BINS] * (1.0 - f) + table[(i + 1) % BINS] * f
    }
}

/// The black window for the cylinders; the legend sits above it.
fn screen(l: &Layout) -> Rect {
    let head = l.text(11.5) * 1.55;
    let r = l.cylinders;
    Rect::new(r.x, r.y + head, r.w, r.h - head).snap()
}

pub fn paint_screen(c: &mut Canvas, l: &Layout, spec: &EngineSpec) {
    let s = screen(l);
    window(c, s, 4.0 * l.u, l.u);
    let name = if spec.cycle == Cycle::Rotary { "ROTORS" } else { "CYLINDERS IN FIRING ORDER" };
    c.text(s.x, s.y - l.text(11.5) * 0.45, legend(l.text(11.5)), IVORY, name);
}

/// Cylinder indices by firing angle.
fn firing_order(spec: &EngineSpec) -> Vec<usize> {
    let mut order: Vec<usize> = (0..spec.cylinders.len()).collect();
    order.sort_by(|a, b| spec.cylinders[*a].fire_deg.total_cmp(&spec.cylinders[*b].fire_deg));
    order
}

pub fn draw(c: &mut Canvas, l: &Layout, spec: &EngineSpec, snap: &Snapshot, s: &Strobe) {
    let r = screen(l);
    let u = l.u;
    let t = Type::new(l.text(11.5), REGULAR);
    let speed = if s.slowdown > 1.5 { format!("{:.0}\u{d7} slow motion", s.slowdown) } else { "real speed".into() };
    c.text_right(r.right(), r.y - l.text(11.5) * 0.45, t, WORN, &speed);
    let order = firing_order(spec);
    if order.is_empty() {
        return;
    }
    c.clip(r);
    let track = Rect::new(r.x + 14.0 * u, r.bottom() - 11.0 * u, r.w - 28.0 * u, 2.0 * u);
    let n = order.len() as f32;
    let cycle = spec.cycle.degrees() as f32;
    let at = |deg: f32| track.x + track.w * ((deg / cycle + 0.5 / n).rem_euclid(1.0));

    c.rect(track, 0x2d3b36);
    let area = Rect::new(track.x, r.y + 7.0 * u, track.w, track.y - r.y - 16.0 * u);
    if spec.cycle == Cycle::Rotary {
        for i in &order {
            let x = at(spec.cylinders[*i].fire_deg as f32);
            c.line((x, track.y - 3.0 * u), (x, track.y + 4.0 * u), 2.0 * u, WORN);
        }
        rotors(c, area, spec, s, u);
    } else {
        for (slot, i) in order.iter().enumerate() {
            let fire = spec.cylinders[*i].fire_deg as f32;
            let turn = (s.phase - fire).rem_euclid(cycle) / cycle;
            let cx = area.x + area.w * (slot as f32 + 0.5) / n;
            // A leader from the crankcase to the moment it fires shows uneven firing at a glance.
            let burning = Strobe::sample(&s.flame, turn);
            let tick = mix(FAINT, SIGNAL, burning * 1.6);
            c.polyline(&[(cx, area.bottom() + 1.0 * u), (at(fire), track.y - 2.0 * u), (at(fire), track.y + 4.0 * u)], 1.5 * u, tick);
            let pressure = if snap.pressure.is_empty() {
                1.0
            } else {
                snap.pressure[((turn * snap.pressure.len() as f32) as usize).min(snap.pressure.len() - 1)] / 1e5
            };
            let state = State {
                turn,
                intake: Strobe::sample(&s.intake, turn),
                exhaust: Strobe::sample(&s.exhaust, turn),
                flame: burning,
                squeeze: ((pressure / 1.2).max(1.0).ln() / 4.4).min(1.0),
            };
            cylinder(c, area, cx, area.w / n, spec, &state);
        }
    }
    let x = at(s.phase);
    c.glow(x, track.cy(), 10.0 * u, ink(SIGNAL, 0.5));
    c.disc(x, track.cy(), 3.4 * u, SIGNAL);
    c.unclip();
}

struct State {
    /// 0..1 of the cycle since firing.
    turn: f32,
    intake: f32,
    exhaust: f32,
    flame: f32,
    /// 0 = atmospheric, 1 = very high pressure.
    squeeze: f32,
}

const METAL: u32 = 0xb9c0b2;
const SHADE: u32 = 0x5d6a62;

fn cylinder(c: &mut Canvas, area: Rect, cx: f32, slot: f32, spec: &EngineSpec, s: &State) {
    // Top to bottom in strokes: valve gear 0.42, clearance 0.1, stroke 1, piston 0.5, short rod 0.55, crank 0.7.
    let stroke = (area.h / 3.05).min(slot * 0.92);
    let bore = (stroke * (spec.bore_stroke as f32).clamp(0.72, 1.35)).min(slot * 0.7);
    let radius = stroke * 0.5;
    let rod = stroke * 1.2;
    let tall = stroke * 3.05;
    let top = area.y + (area.h - tall) * 0.5;
    let head = top + stroke * 0.42;
    let tdc = head + stroke * 0.10;
    let crank_y = tdc + stroke * 0.24 + rod + radius;
    let turns = spec.cycle.degrees() as f32 / 360.0;
    let a = s.turn * turns * TAU;
    let pin = (cx + a.sin() * radius, crank_y - a.cos() * radius);
    let wrist = pin.1 - (rod * rod - (pin.0 - cx).powi(2)).max(0.0).sqrt();
    let crown = wrist - stroke * 0.24;
    let (left, right) = (cx - bore * 0.5, cx + bore * 0.5);
    let wall = (stroke * 0.05).min(slot * 0.07).max(1.0);

    // Charge, then fire.
    let chamber = Rect::new(left, head, bore, (crown - head).max(1.0));
    c.rect(chamber, ink(IVORY, 0.05 + 0.22 * s.squeeze));
    if s.flame > 0.02 {
        let hot = s.flame.powf(0.7);
        c.rrect_gradient(chamber, 1.0, ink(0xffc08a, hot), ink(SIGNAL, hot * 0.9));
        c.glow(cx, head + chamber.h * 0.4, bore * 1.25 + chamber.h * 0.3, ink(SIGNAL, 0.55 * hot));
    }

    // Crank and rod behind the piston.
    c.ring(cx, crank_y, radius, wall * 0.8, SHADE);
    c.line((cx, crank_y), pin, wall * 2.0, SHADE);
    c.line((cx, wrist), pin, wall * 1.7, METAL);
    c.disc(pin.0, pin.1, wall * 1.7, METAL);
    c.disc(cx, crank_y, wall * 1.3, SHADE);

    let piston = Rect::new(left + wall * 0.6, crown, bore - wall * 1.2, stroke * 0.46);
    c.rrect_gradient(piston, wall, 0xdadccb, 0x8b958a);
    for k in [0.2, 0.4] {
        c.rect(Rect::new(piston.x, piston.y + piston.h * k, piston.w, (stroke * 0.025).max(1.0)), ink(0, 0.5));
    }

    let bottom = tdc + stroke * 1.28;
    if spec.cycle == Cycle::TwoStroke {
        // Ports in the wall just above bottom dead centre.
        let (port, sill) = (tdc + stroke * 0.68, tdc + stroke * 0.98);
        c.line((left, head), (left, port), wall, METAL);
        c.line((left, sill), (left, bottom), wall, METAL);
        c.line((right, head), (right, port), wall, METAL);
        c.line((right, sill), (right, bottom), wall, METAL);
        c.line((left, head), (right, head), wall, METAL);
        for (x, dir, open) in [(left, -1.0, s.intake), (right, 1.0, s.exhaust)] {
            let shade = mix(SHADE, IVORY, open);
            c.line((x + dir * wall, port), (x + dir * bore * 0.28, port - wall), wall * 0.7, shade);
            c.line((x + dir * wall, sill), (x + dir * bore * 0.28, sill - wall), wall * 0.7, shade);
        }
        c.line((cx, head - stroke * 0.24), (cx, head), wall * 1.6, SHADE);
        return;
    }
    c.line((left, head), (left, bottom), wall, METAL);
    c.line((right, head), (right, bottom), wall, METAL);
    // The head with its two valves: intake left, exhaust right.
    let seat = bore * 0.40;
    c.line((left, head), (left + bore * 0.05, head), wall, METAL);
    c.line((right, head), (right - bore * 0.05, head), wall, METAL);
    c.line((cx - bore * 0.05, head), (cx + bore * 0.05, head), wall, METAL);
    for (x, lift) in [(cx - bore * 0.25, s.intake), (cx + bore * 0.25, s.exhaust)] {
        let y = head + lift * stroke * 0.17;
        let shade = mix(SHADE, IVORY, 0.35 + lift);
        c.line((x, y - stroke * 0.40), (x, y), wall * 0.8, shade);
        c.line((x - seat * 0.5, y), (x + seat * 0.5, y), wall * 1.1, shade);
    }
}

/// Wankel: three faces of one rotor share a housing.
fn rotors(c: &mut Canvas, area: Rect, spec: &EngineSpec, s: &Strobe, u: f32) {
    // One rotor for each distinct phase of the eccentric shaft.
    let mut phases: Vec<f32> = Vec::new();
    for f in spec.cylinders.iter().map(|c| (c.fire_deg as f32).rem_euclid(360.0)) {
        if !phases.iter().any(|p| (p - f).abs() < 0.5) {
            phases.push(f);
        }
    }
    phases.sort_by(f32::total_cmp);
    let slot = area.w / phases.len() as f32;
    // Generating radius; the housing is R + e high and R - e wide.
    let big = (area.h * 0.5 / 1.16).min(slot * 0.5);
    let ecc = big / 7.0;
    let wall = (2.0 * u).max(1.0);
    for (i, first) in phases.iter().enumerate() {
        let (cx, cy) = (area.x + slot * (i as f32 + 0.5), area.cy());
        // The long axis stands upright; the spark plugs are at the waist on the right.
        let place = |x: f32, y: f32| (cx + y, cy - x);
        let housing: Vec<(f32, f32)> = (0..=72)
            .map(|k| {
                let a = k as f32 / 72.0 * TAU;
                place(ecc * (3.0 * a).cos() + (big + wall) * a.cos(), ecc * (3.0 * a).sin() + (big + wall) * a.sin())
            })
            .collect();
        c.polygon(&housing, 0x1a2421);
        let shaft = (s.phase - first + 90.0).to_radians();
        let turn = shaft / 3.0;
        let center = (ecc * shaft.cos(), ecc * shaft.sin());
        let mut outline = Vec::with_capacity(40);
        for k in 0..3 {
            let a = turn + k as f32 * TAU / 3.0;
            let (p, q) = ((a.cos() * big, a.sin() * big), ((a + TAU / 3.0).cos() * big, (a + TAU / 3.0).sin() * big));
            let mid = a + TAU / 6.0;
            // The flank bulges out to 0.69 R.
            let ctrl = (mid.cos() * big * 0.88, mid.sin() * big * 0.88);
            for j in 0..12 {
                let t = j as f32 / 12.0;
                let w = ((1.0 - t) * (1.0 - t), 2.0 * t * (1.0 - t), t * t);
                outline.push(place(
                    center.0 + p.0 * w.0 + ctrl.0 * w.1 + q.0 * w.2,
                    center.1 + p.1 * w.0 + ctrl.1 * w.1 + q.1 * w.2,
                ));
            }
        }
        c.polygon_gradient(&outline, (cy - big, ink(0xdadccb, 1.0)), (cy + big, ink(0x8b958a, 1.0)));
        let hub = place(center.0, center.1);
        c.disc(hub.0, hub.1, big * 0.30, 0x1a2421);
        c.disc(hub.0, hub.1, big * 0.24, METAL);
        c.disc(cx, cy, big * 0.10, SHADE);
        // Burning face: the light sits between the flank and the housing.
        for k in 0..3 {
            let fire = first + 360.0 * ((3 - k) % 3) as f32;
            let flame = Strobe::sample(&s.flame, (s.phase - fire).rem_euclid(1080.0) / 1080.0);
            if flame > 0.01 {
                let a = turn + k as f32 * TAU / 3.0 + TAU / 6.0;
                let p = place(center.0 + a.cos() * big * 0.80, center.1 + a.sin() * big * 0.80);
                c.glow(p.0, p.1, big * 0.62, ink(SIGNAL, flame.sqrt()));
                c.glow(p.0, p.1, big * 0.3, ink(0xffc08a, flame.sqrt()));
            }
        }
        c.polyline(&housing, wall, METAL);
        c.line((cx + big - ecc + wall * 2.0, cy), (cx + big - ecc + wall * 5.0, cy), wall * 1.6, SHADE);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn slow_motion_is_slow_and_wraps() {
        let spec = crate::catalog::all().remove(0);
        let (live, mut audio) = crate::live::Live::new(vec![spec.clone()], 0);
        let mut snap = live.first_snapshot();
        let mut buf = [[0.0f32; 2]; 480];
        let mut s = Strobe::new(&spec);
        for _ in 0..200 {
            audio(&mut buf);
            live.snapshot(&mut snap);
            s.update(&spec, &snap, 0.01);
            assert!((0.0..spec.cycle.degrees() as f32).contains(&s.phase));
        }
        assert!(s.slowdown > 3.0, "{}", s.slowdown);
        assert!(s.intake.iter().all(|v| (0.0..=1.0).contains(v)));
    }
}
