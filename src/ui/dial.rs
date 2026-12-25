//! The tachometer.

use super::canvas::{Canvas, Point, ink, mix};
use super::font::Type;
use super::layout::Layout;
use super::theme::*;
use crate::rig::Telemetry;
use crate::spec::{EngineSpec, Load};

const SWEEP: f32 = 270.0;
const LAMPS: usize = 15;

/// Graduation of the dial for one redline.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Scale {
    pub max: f32,
    /// rpm between numerals
    pub step: f32,
    /// Smallest marks per numeral.
    pub minor: usize,
    /// Numerals are rpm divided by this.
    pub unit: f32,
}

impl Scale {
    pub fn new(redline: f64) -> Scale {
        let top = (redline * 1.1).max(100.0) as f32;
        let step = [100.0, 200.0, 500.0, 1000.0, 2000.0, 5000.0]
            .into_iter()
            .find(|s| top / s <= 12.0)
            .unwrap_or((top / 10.0).ceil());
        let unit = if step >= 1000.0 { 1000.0 } else { 100.0 };
        let minor = if step == 200.0 || step == 2000.0 { 4 } else { 10 };
        Scale { max: (top / step).ceil() * step, step, minor, unit }
    }
    /// Radians clockwise from twelve o'clock.
    pub fn angle(&self, rpm: f32) -> f32 {
        ((rpm / self.max).clamp(0.0, 1.015) - 0.5) * SWEEP.to_radians()
    }
}

struct Geometry {
    x: f32,
    y: f32,
    /// Radius of the glass.
    r: f32,
}

impl Geometry {
    fn new(l: &Layout) -> Geometry {
        Geometry { x: l.dial.cx(), y: l.dial.cy(), r: l.dial.w * 0.5 - 13.0 * l.u }
    }
    fn at(&self, angle: f32, radius: f32) -> Point {
        (self.x + angle.sin() * radius * self.r, self.y - angle.cos() * radius * self.r)
    }
}

/// Everything that only changes with the engine or the window size.
pub fn paint_face(c: &mut Canvas, l: &Layout, spec: &EngineSpec) {
    let g = Geometry::new(l);
    let u = l.u;
    let scale = Scale::new(spec.redline);
    let red = scale.angle(spec.redline as f32);

    // Seat in the plate, turned-metal bezel, then the glass.
    c.disc_gradient(g.x, g.y, g.r + 2.0 * u, ink(0, 0.5), ink(0xffffff, 0.25));
    c.shade_disc(g.x, g.y, g.r, |x, y| {
        let angle = x.atan2(-y);
        // Two highlights, as on lathe-turned metal.
        let sheen = ((angle * 2.0 + 0.9).cos() * 0.5 + 0.5).powi(3) * 0.75 + (-y / g.r) * 0.12 + 0.18;
        mix(0x2a3330, 0xd9dccb, sheen)
    });
    c.disc(g.x, g.y, g.r * 0.962, 0x050807);
    c.shade_disc(g.x, g.y, g.r * 0.95, |x, y| {
        let d = (x * x + y * y).sqrt() / g.r;
        mix(0x1a2320, 0x0a0f0d, d * 1.1)
    });

    c.arc((g.x, g.y), g.r * 0.915, g.r * 0.034, (red, scale.angle(scale.max)), SIGNAL);

    let steps = (scale.max / scale.step).round() as usize;
    let (mut fine, mut bold) = (Vec::new(), Vec::new());
    for i in 0..=steps * scale.minor {
        let a = scale.angle(i as f32 * scale.step / scale.minor as f32);
        let half = i % scale.minor * 2 == scale.minor;
        if i % scale.minor == 0 {
            bold.push((g.at(a, 0.80), g.at(a, 0.892)));
        } else {
            fine.push((g.at(a, if half { 0.835 } else { 0.86 }), g.at(a, 0.892)));
        }
    }
    c.lines(&fine, 1.3 * u, ink(IVORY, 0.7));
    c.lines(&bold, 3.2 * u, IVORY);

    // Two-digit numerals on a crowded scale are set a little smaller.
    let widest = scale.max / scale.unit >= 10.0;
    let numeral = Type::new(g.r * if widest { 0.145 } else { 0.165 }, 2.5);
    for i in 0..=steps {
        let rpm = i as f32 * scale.step;
        let (x, y) = g.at(scale.angle(rpm), 0.675);
        let color = if rpm >= spec.redline as f32 - 1.0 { SIGNAL } else { IVORY };
        c.text_center(x, middle(y, numeral), numeral, color, &format!("{}", (rpm / scale.unit).round()));
    }
    let small = legend(l.text(11.0));
    c.text_center(g.x, g.y + g.r * 0.80, small, FAINT, "REV/MIN");
    c.text_center(g.x, middle(g.y - g.r * 0.545, small), small, FAINT, &format!("\u{d7}{}", scale.unit));

    let boss = g.r * 0.47;
    c.disc_gradient(g.x, g.y + 2.0 * u, boss + 2.0 * u, ink(0, 0.0), ink(0, 0.6));
    c.disc_gradient(g.x, g.y, boss, 0x26312d, 0x121917);
    c.ring_gradient((g.x, g.y), boss, 1.2 * u.max(0.9), ink(IVORY, 0.35), ink(IVORY, 0.06));
    let (top, bottom) = match spec.load {
        Load::Vehicle { .. } => ("GEAR", "KM/H"),
        Load::Propeller { .. } => ("PROPELLER", "REV/MIN"),
    };
    c.text_center(g.x, g.y - boss * 0.66, small, FAINT, top);
    c.text_center(g.x, g.y + boss * 0.83, small, FAINT, bottom);
}

/// What the needle and numbers should show, already smoothed.
pub struct Reading {
    pub rpm: f32,
    /// Slower copy for the digits.
    pub rpm_text: f32,
    pub telltale: f32,
    pub speed_kmh: f32,
    /// Propeller speed, rpm.
    pub prop_rpm: f32,
    /// Seconds since start, for flashing.
    pub time: f32,
}

pub fn draw(c: &mut Canvas, l: &Layout, spec: &EngineSpec, t: &Telemetry, r: &Reading) {
    let g = Geometry::new(l);
    let u = l.u;
    let scale = Scale::new(spec.redline);
    let redline = spec.redline as f32;
    let over = t.engine.limiter || r.rpm >= redline * 0.985;
    let blink = (r.time * 11.0).fract() < 0.55;

    // Shift lamps hug the bezel and close in from both sides.
    let lit = ((r.rpm / redline - 0.80) / 0.17).clamp(0.0, 1.0) * (LAMPS as f32 / 2.0 + 0.5);
    let pitch = 7.2f32.to_radians();
    for i in 0..LAMPS {
        let from_center = i as f32 - (LAMPS - 1) as f32 / 2.0;
        let from_side = (LAMPS - 1) as f32 / 2.0 - from_center.abs();
        let a = from_center * pitch;
        let span = (a - pitch * 0.38, a + pitch * 0.38);
        let on = if over { blink } else { t.engine.running && lit > from_side + 0.5 };
        let radius = g.r + 8.0 * u;
        let color = if !on {
            0x16201c
        } else if over || from_center.abs() < 2.5 {
            SIGNAL
        } else {
            IVORY
        };
        c.arc((g.x, g.y), radius, 6.5 * u, span, color);
        if on {
            let p = (g.x + a.sin() * radius, g.y - a.cos() * radius);
            c.glow(p.0, p.1, 15.0 * u, ink(color, 0.35));
        }
    }
    if over && blink {
        c.arc_glow((g.x, g.y), g.r * 0.93, g.r * 0.035, (-2.4, 2.4), ink(SIGNAL, 0.55));
    }

    // The highest speed so far, as the old racing tachometers kept it.
    let a = scale.angle(r.telltale);
    let (tip, l1, l2) = (g.at(a, 0.875), g.at(a - 0.028, 0.945), g.at(a + 0.028, 0.945));
    c.polygon(&[tip, l1, l2], IVORY);

    needle(c, &g, u, scale.angle(r.rpm));

    let boss = g.r * 0.47;
    let ahead = if over && blink { SIGNAL } else { IVORY };
    match spec.load {
        Load::Vehicle { .. } => {
            let gear = match t.drive.gear {
                0 => "N".to_string(),
                n => n.to_string(),
            };
            let big = Type::new(boss * 0.94, 2.4);
            c.text_center(g.x, middle(g.y - boss * 0.14, big), big, ahead, &gear);
            let speed = Type::new(boss * 0.34, 2.2);
            c.text_center(g.x, g.y + boss * 0.635, speed, IVORY, &format!("{:.0}", r.speed_kmh));
        }
        Load::Propeller { .. } => {
            let big = Type::new(boss * 0.66, 2.4);
            c.text_center(g.x, middle(g.y + boss * 0.04, big), big, ahead, &format!("{:.0}", r.prop_rpm));
        }
    }
    let digits = Type::new(g.r * 0.125, 2.2);
    let shown = (r.rpm_text / 10.0).round() * 10.0;
    c.text_center(g.x, g.y + g.r * 0.715, digits, IVORY, &format!("{shown:.0}"));
}

fn needle(c: &mut Canvas, g: &Geometry, u: f32, angle: f32) {
    let shape = |from: f32, to: f32, base: f32, tip: f32, dx: f32, dy: f32| {
        let side = (angle.cos(), angle.sin());
        let (p, q) = (g.at(angle, from), g.at(angle, to));
        let off = |p: Point, w: f32| (p.0 + side.0 * w + dx, p.1 + side.1 * w + dy);
        [off(p, -base), off(q, -tip), off(q, tip), off(p, base)]
    };
    c.polygon(&shape(0.475, 0.885, 5.2 * u, 2.2 * u, 2.5 * u, 4.0 * u), ink(0, 0.45));
    c.polygon(&shape(0.475, 0.89, 4.4 * u, 1.5 * u, 0.0, 0.0), SIGNAL);
    c.polygon(&shape(0.475, 0.89, 0.9 * u, 0.5 * u, 0.0, 0.0), ink(0xffd9c4, 0.75));
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scale_suits_every_redline() {
        for redline in [900.0, 1050.0, 2100.0, 2500.0, 4600.0, 6500.0, 9000.0, 12000.0, 14500.0, 19000.0] {
            let s = Scale::new(redline);
            let steps = s.max / s.step;
            assert!((5.0..=13.0).contains(&steps), "{redline}: {s:?}");
            assert!(s.max >= redline as f32 * 1.1 && s.max < redline as f32 * 1.4, "{redline}: {s:?}");
            assert!((s.step / s.unit).fract() == 0.0, "{redline}: {s:?}");
        }
        assert_eq!(Scale::new(19000.0).unit, 1000.0);
        assert_eq!(Scale::new(2100.0).unit, 100.0);
    }

    #[test]
    fn unit_legend_fits_between_numerals_and_boss() {
        for (w, h, s) in [(900, 560, 1.0), (1280, 800, 1.0), (1280, 800, 1.25), (3840, 2160, 2.0)] {
            let l = Layout::new(w, h, s);
            let g = Geometry::new(&l);
            let numeral = Type::new(g.r * 0.165, 2.5);
            let room = (0.675 - 0.47) * g.r - numeral.cap() * 0.5;
            assert!(legend(l.text(11.0)).cap() + 2.0 < room, "{room} at {w}x{h}");
        }
    }

    #[test]
    fn needle_runs_clockwise_and_stops() {
        let s = Scale::new(8000.0);
        assert!(s.angle(0.0) < s.angle(1000.0));
        assert!((s.angle(s.max * 0.5)).abs() < 1e-6);
        assert!(s.angle(1e9) < 2.5);
    }
}
