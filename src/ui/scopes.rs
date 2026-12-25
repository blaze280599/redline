//! The three displays: output waveform, spectrum with engine orders, cylinder pressure.

use super::canvas::{Canvas, Rect, ink};
use super::font::{self, Type};
use super::layout::Layout;
use super::strobe::Strobe;
use super::theme::*;
use crate::RATE;
use crate::live::{SCOPE, Snapshot};
use crate::spec::{Cycle, EngineSpec};
use std::f32::consts::TAU;

/// The black part of a display; the legend sits on the plate above it.
pub fn screen(l: &Layout, r: Rect) -> Rect {
    let head = l.text(11.5) * 1.55;
    Rect::new(r.x, r.y + head, r.w, r.h - head).snap()
}

/// Crank revolutions per second and combustion events per revolution.
fn orders(spec: &EngineSpec, rpm: f32) -> (f32, f32) {
    let revs = spec.cycle.degrees() as f32 / 360.0;
    let mut fires: Vec<i64> = spec.cylinders.iter().map(|c| (c.fire_deg * 10.0) as i64).collect();
    fires.sort_unstable();
    // Cylinders that fire together count once.
    fires.dedup();
    (rpm / 60.0, fires.len().max(1) as f32 / revs)
}

const F_LOW: f32 = 25.0;
const F_HIGH: f32 = 16_000.0;
/// Visible range of the spectrum, dB.
const RANGE: f32 = 72.0;
const DIVISIONS: usize = 6;
/// Lowest cylinder pressure shown, bar.
const P_LOW: f32 = 0.15;

fn freq_x(r: Rect, hz: f32) -> f32 {
    r.x + r.w * (hz / F_LOW).ln() / (F_HIGH / F_LOW).ln()
}

pub fn paint_screens(c: &mut Canvas, l: &Layout, spec: &EngineSpec) {
    let u = l.u;
    let t = Type::new(l.text(10.5), REGULAR);
    for (r, name) in l.scopes.iter().zip(["OUTPUT", "SPECTRUM", "CYLINDER PRESSURE"]) {
        let s = screen(l, *r);
        window(c, s, 4.0 * u, u);
        c.text(r.x, s.y - l.text(11.5) * 0.45, legend(l.text(11.5)), IVORY, name);
    }

    let r = screen(l, l.scopes[0]);
    let (mut v, mut h) = (Vec::new(), Vec::new());
    for i in 1..4 {
        let x = r.x + r.w * i as f32 / 4.0;
        v.push(((x, r.y), (x, r.bottom())));
    }
    for i in [1, 3] {
        let y = r.y + r.h * i as f32 / 4.0;
        h.push(((r.x, y), (r.right(), y)));
    }
    c.lines(&v, 1.0, GRID);
    c.lines(&h, 1.0, GRID);
    c.rect(Rect::new(r.x, r.cy().round(), r.w, 1.0), 0x2d3b36);

    let r = spectrum_plot(l);
    for (hz, name) in
        [(50.0, "50"), (100.0, "100"), (200.0, "200"), (500.0, "500"), (1000.0, "1k"), (2000.0, "2k"), (5000.0, "5k"), (10_000.0, "10k")]
    {
        let x = freq_x(r, hz).round();
        c.rect(Rect::new(x, r.y, 1.0, r.h), GRID);
        c.text_center(x, r.bottom() + t.size * 1.0, t, FAINT, name);
    }
    for i in 1..DIVISIONS {
        c.rect(Rect::new(r.x, (r.y + r.h * i as f32 / DIVISIONS as f32).round(), r.w, 1.0), GRID);
    }

    let r = pressure_plot(l);
    let half = pressure_half(spec);
    c.rect(Rect::new(r.x, r.y, 1.0, r.h), GRID);
    for i in 0..=4 {
        let x = (r.x + r.w * i as f32 / 4.0).round();
        if (1..4).contains(&i) {
            c.rect(Rect::new(x, r.y, 1.0, r.h), if i == 2 { 0x2d3b36 } else { GRID });
        }
        let deg = half * (i as f32 / 2.0 - 1.0);
        let y = r.bottom() + t.size * 1.0;
        let pad = 5.0 * u;
        match i {
            0 => c.text(x + pad, y, t, FAINT, &format!("\u{2212}{:.0}\u{b0}", -deg)),
            2 => c.text_center(x, y, t, FAINT, "TDC"),
            4 => c.text_right(x - pad, y, t, FAINT, &format!("{deg:.0}\u{b0}")),
            _ => 0.0,
        };
    }
}

fn spectrum_plot(l: &Layout) -> Rect {
    let r = screen(l, l.scopes[1]);
    Rect::new(r.x, r.y, r.w, r.h - l.text(10.5) * 1.35)
}

/// Leaves a margin on the left for the scale: every engine's trace passes 1 bar somewhere near the edge.
fn pressure_plot(l: &Layout) -> Rect {
    let r = screen(l, l.scopes[2]);
    let margin = (font::width("1 bar", Type::new(l.text(10.5), REGULAR)) + 10.0 * l.u).round();
    Rect::new(r.x + margin, r.y, r.w - margin, r.h - l.text(10.5) * 1.35)
}

/// The pressure plot shows this many degrees either side of firing TDC.
fn pressure_half(spec: &EngineSpec) -> f32 {
    spec.cycle.degrees() as f32 * 0.5
}

fn caption(c: &mut Canvas, l: &Layout, i: usize, s: &str) {
    let r = l.scopes[i];
    let t = Type::new(l.text(11.5), REGULAR);
    let y = screen(l, r).y - l.text(11.5) * 0.45;
    c.text_right(r.right(), y, t, WORN, s);
}

/// Triggered waveform display.
pub struct Scope {
    /// Current sweep and the one before, `SWEEP` points of (low, high).
    sweeps: [Vec<(f32, f32)>; 2],
    /// Peak level the vertical scale is set for.
    level: f32,
    /// Shaft angle at the left edge, degrees shown, and seconds shown.
    pub start_deg: f32,
    pub degrees: f32,
    pub seconds: f32,
    /// Seconds since the last trigger.
    idle: f32,
}

const SWEEP: usize = 960;

impl Default for Scope {
    fn default() -> Self {
        let flat = || vec![(0.0, 0.0); SWEEP];
        Scope { sweeps: [flat(), flat()], level: 0.1, start_deg: 0.0, degrees: 720.0, seconds: 0.02, idle: 0.0 }
    }
}

/// First sample and length of the sweep, and the shaft angle at its left edge. One whole cycle if the
/// buffer holds it, otherwise part of one starting at some cylinder's firing.
fn trigger(spec: &EngineSpec, theta: f32, omega: f32) -> Option<(f32, f32, f32)> {
    let cycle = spec.cycle.degrees() as f32;
    let deg_per_sample = omega.to_degrees() / RATE as f32;
    if deg_per_sample < 0.005 {
        return None;
    }
    let whole = cycle / deg_per_sample;
    let last = (SCOPE - 1) as f32;
    let first = spec.cylinders.first().map_or(0.0, |c| c.fire_deg as f32);
    let len = whole.min(SCOPE as f32 * 0.55);
    // Samples from the newest one back to the moment the shaft passed `deg`.
    let ago = |deg: f32| (theta - deg).rem_euclid(cycle) / deg_per_sample;
    let fits = |deg: f32| {
        let mut back = ago(deg);
        while back < len {
            back += whole;
        }
        (back <= last).then_some((last - back, len, deg))
    };
    fits(first).or_else(|| spec.cylinders.iter().find_map(|c| fits(c.fire_deg as f32)))
}

impl Scope {
    pub fn update(&mut self, spec: &EngineSpec, snap: &Snapshot, dt: f32) {
        let e = &snap.telemetry.engine;
        self.idle += dt;
        if snap.scope.len() < SCOPE {
            return;
        }
        let peak = snap.scope.iter().fold(0.0f32, |m, v| m.max(v.abs()));
        let target = peak.max(0.03);
        // Zoom out at once, back in slowly.
        self.level = if target > self.level { target } else { self.level + (target - self.level) * (dt * 0.8).min(1.0) };
        let (start, len, deg) = match trigger(spec, e.theta as f32, e.omega as f32) {
            Some(t) => t,
            // Like the real thing: hold the last sweep briefly, then run free.
            None if self.idle < 0.25 => return,
            None => (0.0, SCOPE as f32 * 0.55, 0.0),
        };
        self.idle = 0.0;
        self.start_deg = deg;
        self.degrees = len * (e.omega as f32).to_degrees() / RATE as f32;
        self.seconds = len / RATE as f32;
        self.sweeps.swap(0, 1);
        let per = len / SWEEP as f32;
        let sample = |at: f32| {
            let i = (at as usize).min(SCOPE - 2);
            let f = (at - i as f32).clamp(0.0, 1.0);
            snap.scope[i] + (snap.scope[i + 1] - snap.scope[i]) * f
        };
        for (i, out) in self.sweeps[0].iter_mut().enumerate() {
            let (a, b) = (start + i as f32 * per, start + (i + 1) as f32 * per);
            if per < 2.4 {
                let v = sample((a + b) * 0.5);
                *out = (v, v);
                continue;
            }
            let mut lo = sample(a);
            let mut hi = lo;
            for k in a.ceil() as usize..b.ceil() as usize {
                let v = snap.scope[k.min(SCOPE - 1)];
                (lo, hi) = (lo.min(v), hi.max(v));
            }
            *out = (lo, hi);
        }
    }

    pub fn draw(&self, c: &mut Canvas, l: &Layout, spec: &EngineSpec) {
        let r = screen(l, l.scopes[0]);
        let u = l.u;
        let gain = r.h * 0.42 / self.level;
        c.clip(r);
        // One mark per combustion.
        let cycle = spec.cycle.degrees() as f32;
        for cyl in &spec.cylinders {
            let mut d = (cyl.fire_deg as f32 - self.start_deg).rem_euclid(cycle);
            if d < 0.5 {
                d = 0.0;
            }
            if d < self.degrees {
                let x = r.x + r.w * d / self.degrees;
                c.line((x, r.y), (x, r.y + 7.0 * u), 2.0 * u, SIGNAL);
            }
        }
        let points = |sweep: &[(f32, f32)]| {
            let mut pts = Vec::with_capacity(SWEEP * 2);
            for (i, (lo, hi)) in sweep.iter().enumerate() {
                let x = r.x + r.w * (i as f32 + 0.5) / SWEEP as f32;
                let (a, b) = (r.cy() - hi * gain, r.cy() - lo * gain);
                // Join on whichever end is nearer, so steep slopes stay one stroke.
                let down = pts.last().is_none_or(|(_, y): &(f32, f32)| (y - a).abs() < (y - b).abs());
                let (p, q) = if down { (a, b) } else { (b, a) };
                pts.push((x, p));
                if (a - b).abs() > 0.5 {
                    pts.push((x, q));
                }
            }
            pts
        };
        c.polyline(&points(&self.sweeps[1]), 1.4 * u, ink(IVORY, 0.22));
        let now = points(&self.sweeps[0]);
        c.polyline_glow(&now, 6.0 * u, ink(0x9fc8a8, 0.13));
        c.polyline(&now, 1.7 * u, IVORY);
        c.unclip();
        let whole = self.degrees > cycle * 0.98;
        let ms = self.seconds * 1000.0;
        let span = if whole { "one cycle".to_string() } else { format!("{:.0}\u{b0}", self.degrees) };
        caption(c, l, 0, &format!("{span}, {ms:.0} ms"));
    }
}

/// Fourier transform of the scope buffer with a slow release.
pub struct Spectrum {
    window: Vec<f32>,
    twiddle: Vec<(f32, f32)>,
    work: Vec<(f32, f32)>,
    /// dB per bin, smoothed.
    level: Vec<f32>,
    top: f32,
}

impl Default for Spectrum {
    fn default() -> Self {
        let n = SCOPE as f32;
        Spectrum {
            window: (0..SCOPE).map(|i| 0.5 - 0.5 * (TAU * i as f32 / n).cos()).collect(),
            twiddle: (0..SCOPE / 2).map(|i| (TAU * i as f32 / n).sin_cos()).map(|(s, c)| (c, -s)).collect(),
            work: vec![(0.0, 0.0); SCOPE],
            level: vec![-120.0; SCOPE / 2],
            top: -20.0,
        }
    }
}

/// In-place radix-2 transform; `twiddle[k]` = exp(-2 pi i k / n).
fn fft(x: &mut [(f32, f32)], twiddle: &[(f32, f32)]) {
    let n = x.len();
    let bits = n.trailing_zeros();
    for i in 0..n {
        let j = i.reverse_bits() >> (usize::BITS - bits);
        if i < j {
            x.swap(i, j);
        }
    }
    let mut half = 1;
    while half < n {
        let stride = n / (2 * half);
        for block in x.chunks_exact_mut(2 * half) {
            let (lo, hi) = block.split_at_mut(half);
            for ((a, b), w) in lo.iter_mut().zip(hi).zip(twiddle.iter().step_by(stride)) {
                let t = (b.0 * w.0 - b.1 * w.1, b.0 * w.1 + b.1 * w.0);
                *b = (a.0 - t.0, a.1 - t.1);
                *a = (a.0 + t.0, a.1 + t.1);
            }
        }
        half *= 2;
    }
}

impl Spectrum {
    pub fn update(&mut self, snap: &Snapshot, dt: f32) {
        if snap.scope.len() != SCOPE {
            return;
        }
        for ((w, x), k) in self.work.iter_mut().zip(&snap.scope).zip(&self.window) {
            *w = (if x.is_finite() { x * k } else { 0.0 }, 0.0);
        }
        fft(&mut self.work, &self.twiddle);
        let norm = 4.0 / SCOPE as f32;
        let (rise, fall) = ((dt * 30.0).min(1.0), (dt * 7.0).min(1.0));
        let mut loudest = -120.0f32;
        for (l, x) in self.level.iter_mut().zip(&self.work) {
            let db = 10.0 * ((x.0 * x.0 + x.1 * x.1) * norm * norm + 1e-12).log10();
            *l += (db - *l) * if db > *l { rise } else { fall };
            loudest = loudest.max(*l);
        }
        let want = (loudest + 13.0).clamp(-44.0, 13.0);
        self.top += (want - self.top) * (dt * 1.5).min(1.0);
    }

    pub fn draw(&self, c: &mut Canvas, l: &Layout, spec: &EngineSpec, rpm: f32) {
        let r = spectrum_plot(l);
        let u = l.u;
        c.clip(r);
        let bin = RATE as f32 / SCOPE as f32;
        let db = |hz: f32, wide: f32| {
            let (a, b) = ((hz - wide) / bin, (hz + wide) / bin);
            if b - a < 1.5 {
                // Between two bins: a smooth curve through the four nearest.
                let i = (hz / bin) as usize;
                let f = hz / bin - i as f32;
                let at = |k: usize| self.level[k.clamp(1, SCOPE / 2 - 1)];
                let (p, q, s, t) = (at(i.max(1) - 1), at(i), at(i + 1), at(i + 2));
                let m = ((s - p) * 0.5, (t - q) * 0.5);
                let (f2, f3) = (f * f, f * f * f);
                (2.0 * f3 - 3.0 * f2 + 1.0) * q + (f3 - 2.0 * f2 + f) * m.0 + (3.0 * f2 - 2.0 * f3) * s + (f3 - f2) * m.1
            } else {
                let to = (b.ceil() as usize).min(SCOPE / 2);
                self.level[(a as usize).min(to - 1)..to].iter().fold(-200.0, |m, v| f32::max(m, *v))
            }
        };
        let step = (1.5 * u).max(1.0);
        let n = (r.w / step) as usize;
        let growth = (F_HIGH / F_LOW).powf(step / r.w);
        let mut hz = F_LOW;
        let mut pts = Vec::with_capacity(n + 3);
        for i in 0..=n {
            let y = r.y + r.h * ((self.top - db(hz, hz * (growth - 1.0) * 0.5)) / RANGE).clamp(0.0, 1.05);
            pts.push((r.x + i as f32 * step, y));
            hz *= growth;
        }

        let (rev, per_rev) = orders(spec, rpm);
        let running = rpm > 60.0;
        if running {
            // Every half order as a hairline until they run together.
            let mut i = 1;
            while i < 200 {
                let f = rev * 0.5 * i as f32;
                let x = freq_x(r, f);
                if freq_x(r, f + rev * 0.5) - x < 5.0 * u || x > r.right() {
                    break;
                }
                c.line((x, r.bottom() - 6.0 * u), (x, r.bottom()), 1.2 * u, FAINT);
                i += 1;
            }
        }
        let mut area = pts.clone();
        area.push((pts[n].0, r.bottom() + 2.0));
        area.push((r.x, r.bottom() + 2.0));
        c.polygon_gradient(&area, (r.y, ink(IVORY, 0.34)), (r.bottom(), ink(IVORY, 0.05)));
        c.polyline(&pts, 1.5 * u, IVORY);

        if running {
            let t = Type::new(l.text(10.5), 2.2);
            let mut free = r.x + 2.0 * u;
            for k in 1..=6 {
                let order = per_rev * k as f32;
                let x = freq_x(r, rev * order);
                let name = if order.fract() == 0.0 { format!("E{order:.0}") } else { format!("E{order:.1}") };
                let w = font::width(&name, t);
                if x + w * 0.5 > r.right() - 2.0 * u {
                    break;
                }
                if x - w * 0.5 < free {
                    if k == 1 {
                        continue;
                    }
                    break;
                }
                c.text_center(x, r.y + t.size * 1.0, t, SIGNAL, &name);
                c.line((x, r.y + t.size * 1.3), (x, r.y + t.size * 1.3 + 9.0 * u), 1.8 * u, SIGNAL);
                free = x + w * 0.5 + 6.0 * u;
            }
        }
        c.unclip();
        if running {
            caption(c, l, 1, &format!("firing {:.0} Hz", rev * per_rev));
        }
    }
}

/// Cylinder 1 against shaft angle, logarithmic so that the gas exchange is visible too.
pub fn draw_pressure(c: &mut Canvas, l: &Layout, spec: &EngineSpec, snap: &Snapshot, strobe: &Strobe) {
    let r = pressure_plot(l);
    let u = l.u;
    let bins = snap.pressure.len();
    let t = Type::new(l.text(10.5), REGULAR);
    let peak = snap.pressure.iter().fold(0.0f32, |m, p| m.max(*p)) / 1e5;
    let high = [20.0f32, 60.0, 200.0, 600.0].into_iter().find(|h| *h > peak * 1.15).unwrap_or(2000.0);
    let y_of = |bar: f32| r.bottom() - r.h * (bar.max(P_LOW) / P_LOW).ln() / (high / P_LOW).ln();
    for bar in [1.0, 10.0, 100.0] {
        let y = y_of(bar).round();
        if y > r.y + t.size * 0.6 {
            c.rect(Rect::new(r.x, y, r.w, 1.0), GRID);
            let name = if bar == 1.0 { "1 bar".to_string() } else { format!("{bar:.0}") };
            c.text_right(r.x - 5.0 * u, middle(y, t), t, FAINT, &name);
        }
    }
    if bins == 0 {
        return;
    }
    let half = pressure_half(spec);
    let bar_at = |deg: f32| snap.pressure[(deg.rem_euclid(bins as f32) as usize).min(bins - 1)] / 1e5;
    c.clip(r);

    // When the valves (or ports) are open, along the bottom.
    let lane = 4.0 * u;
    for (lift, y) in [(&strobe.exhaust, r.bottom() - 2.4 * lane), (&strobe.intake, r.bottom() - 1.2 * lane)] {
        let n = lift.len();
        for i in 0..n {
            let open = lift[(i + n / 2) % n];
            if open > 0.02 {
                let x = r.x + r.w * i as f32 / n as f32;
                c.rect(Rect::new(x, y, r.w / n as f32 + 0.5, lane * 0.8), ink(WORN, 0.25 + 0.6 * open.min(1.0)));
            }
        }
    }

    let step = (1.5 * u).max(1.0);
    let n = (r.w / step) as usize;
    let deg = |i: usize| (i as f32 / n as f32 * 2.0 - 1.0) * half;
    let mut pts: Vec<(f32, f32)> = (0..=n).map(|i| (r.x + i as f32 * step, y_of(bar_at(deg(i))))).collect();
    c.polyline_glow(&pts, 6.0 * u, ink(0x9fc8a8, 0.12));
    c.polyline(&pts, 1.7 * u, IVORY);
    pts.push((pts[n].0, r.bottom()));
    pts.push((r.x, r.bottom()));
    c.polygon_gradient(&pts, (r.y, ink(IVORY, 0.26)), (r.bottom(), ink(IVORY, 0.02)));

    // Where the slow-motion cylinders below the dial are now.
    let fire = spec.cylinders.first().map_or(0.0, |c| c.fire_deg as f32);
    let now = (strobe.phase - fire + half).rem_euclid(2.0 * half) - half;
    let (x, y) = (r.x + r.w * (now / half + 1.0) * 0.5, y_of(bar_at(now)));
    c.line((x, r.y), (x, r.bottom()), 1.0, ink(SIGNAL, 0.45));
    c.glow(x, y, 14.0 * u, ink(SIGNAL, 0.5));
    c.disc(x, y, 3.6 * u, SIGNAL);
    c.unclip();
    let which = if spec.cycle == Cycle::Rotary { "face 1" } else { "cylinder 1" };
    caption(c, l, 2, &format!("{which}, peak {peak:.0} bar"));
}


#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fft_finds_a_tone() {
        let s = Spectrum::default();
        let mut x: Vec<(f32, f32)> =
            (0..SCOPE).map(|i| ((TAU * 100.0 * i as f32 / SCOPE as f32).cos() * 0.5, 0.0)).collect();
        fft(&mut x, &s.twiddle);
        let mag: Vec<f32> = x[..SCOPE / 2].iter().map(|v| v.0.hypot(v.1) * 2.0 / SCOPE as f32).collect();
        assert!((mag[100] - 0.5).abs() < 1e-3, "{}", mag[100]);
        assert!(mag.iter().enumerate().all(|(i, m)| i == 100 || *m < 1e-3));
    }

    #[test]
    fn sweep_starts_at_a_firing_and_fits() {
        let spec = crate::catalog::all().remove(0);
        for rpm in [150.0f32, 700.0, 1400.0, 3000.0, 6500.0] {
            for theta in [0.0f32, 13.0, 359.0, 700.0] {
                let omega = rpm * std::f32::consts::PI / 30.0;
                let Some((start, len, deg)) = trigger(&spec, theta, omega) else { continue };
                assert!(start >= 0.0 && start + len <= SCOPE as f32, "{rpm} {theta}");
                // Going forward from the trigger must arrive at theta at the newest sample.
                let turned = (SCOPE as f32 - 1.0 - start) * omega.to_degrees() / RATE as f32;
                let miss = (deg + turned - theta + 360.0).rem_euclid(720.0) - 360.0;
                assert!(miss.abs() < 0.1, "{rpm} {theta}: off by {miss}");
                assert!(spec.cylinders.iter().any(|c| c.fire_deg as f32 == deg));
            }
        }
        assert!(trigger(&spec, 10.0, 0.0).is_none());
    }
}
