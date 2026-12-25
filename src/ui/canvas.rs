//! A small anti-aliased software renderer.
//!
//! Every shape first writes its coverage into a mask, keeping the maximum where strokes overlap, and the
//! mask is then painted once. That makes round joins and translucent polylines come out right for free.

use super::font::{self, Type};

/// A rectangle in pixels; edges may fall between pixels.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Rect {
    pub x: f32,
    pub y: f32,
    pub w: f32,
    pub h: f32,
}

impl Rect {
    pub const fn new(x: f32, y: f32, w: f32, h: f32) -> Rect {
        Rect { x, y, w, h }
    }
    pub fn right(&self) -> f32 {
        self.x + self.w
    }
    pub fn bottom(&self) -> f32 {
        self.y + self.h
    }
    pub fn cx(&self) -> f32 {
        self.x + self.w * 0.5
    }
    pub fn cy(&self) -> f32 {
        self.y + self.h * 0.5
    }
    pub fn inset(&self, dx: f32, dy: f32) -> Rect {
        Rect::new(self.x + dx, self.y + dy, (self.w - 2.0 * dx).max(0.0), (self.h - 2.0 * dy).max(0.0))
    }
    pub fn contains(&self, x: f32, y: f32) -> bool {
        x >= self.x && x < self.right() && y >= self.y && y < self.bottom()
    }
    pub fn overlaps(&self, o: &Rect) -> bool {
        self.x < o.right() && o.x < self.right() && self.y < o.bottom() && o.y < self.bottom()
    }
    /// Whole pixels, so that edges are crisp.
    pub fn snap(&self) -> Rect {
        let (x, y) = (self.x.round(), self.y.round());
        Rect::new(x, y, (self.right().round() - x).max(0.0), (self.bottom().round() - y).max(0.0))
    }
}

/// x, y in pixels.
pub type Point = (f32, f32);

/// A colour with opacity.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ink {
    pub rgb: u32,
    pub alpha: f32,
}

impl From<u32> for Ink {
    fn from(rgb: u32) -> Ink {
        Ink { rgb, alpha: 1.0 }
    }
}

/// `rgb` at `alpha` opacity.
pub fn ink(rgb: u32, alpha: f32) -> Ink {
    Ink { rgb, alpha }
}

/// Linear mix, `t` = 0 gives `a`.
pub fn mix(a: u32, b: u32, t: f32) -> u32 {
    blend(a, b, (t.clamp(0.0, 1.0) * 256.0) as u32)
}

/// `a` in 0..=256.
#[inline(always)]
fn blend(dst: u32, src: u32, a: u32) -> u32 {
    let b = 256 - a;
    let rb = ((dst & 0xff00ff) * b + (src & 0xff00ff) * a) >> 8;
    let g = ((dst & 0xff00) * b + (src & 0xff00) * a) >> 8;
    (rb & 0xff00ff) | (g & 0xff00)
}

#[inline(always)]
fn add(dst: u32, src: u32, a: u32) -> u32 {
    let ch = |s: u32| (((dst >> s) & 0xff) + ((((src >> s) & 0xff) * a) >> 8)).min(255) << s;
    ch(16) | ch(8) | ch(0)
}

#[derive(Clone, Copy)]
enum Paint {
    Flat(Ink),
    /// Top y and ink, bottom y and ink.
    Vertical(f32, Ink, f32, Ink),
    /// Adds light instead of covering.
    Light(Ink),
}

/// Whole-pixel bounds: x0, y0, x1, y1 (exclusive).
#[derive(Clone, Copy)]
struct Bounds {
    x0: i32,
    y0: i32,
    x1: i32,
    y1: i32,
}

/// A software frame buffer, 0x00RRGGBB, top row first.
pub struct Canvas {
    w: usize,
    h: usize,
    px: Vec<u32>,
    clip: Bounds,
    mask: Vec<u8>,
    /// First and one-past-last touched column of the mask, per row.
    spans: Vec<(u32, u32)>,
    rows: (usize, usize),
    area: Vec<f32>,
    glyphs: font::Cache,
}

const EMPTY: (u32, u32) = (u32::MAX, 0);
/// Pixels blended at a time.
const BLOCK: usize = 16;

impl Canvas {
    pub fn new(w: usize, h: usize) -> Canvas {
        let mut c = Canvas {
            w: 0,
            h: 0,
            px: Vec::new(),
            clip: Bounds { x0: 0, y0: 0, x1: 0, y1: 0 },
            mask: Vec::new(),
            spans: Vec::new(),
            rows: (usize::MAX, 0),
            area: Vec::new(),
            glyphs: font::Cache::default(),
        };
        c.resize(w, h);
        c
    }
    /// The contents are undefined afterwards if the size changed.
    pub fn resize(&mut self, w: usize, h: usize) {
        if (w, h) != (self.w, self.h) {
            (self.w, self.h) = (w, h);
            self.px.resize(w * h, 0);
            self.mask.clear();
            self.mask.resize(w * h, 0);
            self.spans.clear();
            self.spans.resize(h, EMPTY);
            self.rows = (usize::MAX, 0);
        }
        self.unclip();
    }
    pub fn width(&self) -> usize {
        self.w
    }
    pub fn height(&self) -> usize {
        self.h
    }
    pub fn pixels(&self) -> &[u32] {
        &self.px
    }

    /// Restrict drawing to `r` (and the canvas).
    pub fn clip(&mut self, r: Rect) {
        self.clip = Bounds {
            x0: (r.x.round() as i32).clamp(0, self.w as i32),
            y0: (r.y.round() as i32).clamp(0, self.h as i32),
            x1: (r.right().round() as i32).clamp(0, self.w as i32),
            y1: (r.bottom().round() as i32).clamp(0, self.h as i32),
        };
    }
    pub fn unclip(&mut self) {
        self.clip = Bounds { x0: 0, y0: 0, x1: self.w as i32, y1: self.h as i32 };
    }

    /// Copy a canvas of the same size.
    pub fn copy_from(&mut self, o: &Canvas) {
        if (self.w, self.h) == (o.w, o.h) {
            self.px.copy_from_slice(&o.px);
        }
    }

    /// Pixels within `[x0, x1] x [y0, y1]` that may be drawn on; None if there are none.
    fn bounds(&self, x0: f32, y0: f32, x1: f32, y1: f32) -> Option<Bounds> {
        if !(x0.is_finite() && y0.is_finite() && x1.is_finite() && y1.is_finite()) {
            return None;
        }
        let c = self.clip;
        let b = Bounds {
            x0: (x0.floor() as i32).max(c.x0),
            y0: (y0.floor() as i32).max(c.y0),
            x1: (x1.ceil() as i32).min(c.x1),
            y1: (y1.ceil() as i32).min(c.y1),
        };
        (b.x0 < b.x1 && b.y0 < b.y1).then_some(b)
    }

    /// The mask of row `y` from column `x0` to `x1`, marked as touched.
    fn touch(&mut self, y: i32, x0: i32, x1: i32) -> &mut [u8] {
        let row = y as usize;
        let s = &mut self.spans[row];
        *s = (s.0.min(x0 as u32), s.1.max(x1 as u32));
        self.rows = (self.rows.0.min(row), self.rows.1.max(row + 1));
        &mut self.mask[row * self.w + x0 as usize..row * self.w + x1 as usize]
    }

    /// Paint the mask and wipe it.
    fn flush(&mut self, paint: Paint) {
        for y in self.rows.0..self.rows.1 {
            let (a, b) = std::mem::replace(&mut self.spans[y], EMPTY);
            if a >= b {
                continue;
            }
            let span = y * self.w + a as usize..y * self.w + b as usize;
            let mask = &mut self.mask[span.clone()];
            let px = &mut self.px[span];
            let ink = match paint {
                Paint::Vertical(y0, top, y1, bottom) => {
                    let t = ((y as f32 + 0.5 - y0) / (y1 - y0).max(1e-3)).clamp(0.0, 1.0);
                    Ink { rgb: mix(top.rgb, bottom.rgb, t), alpha: top.alpha + (bottom.alpha - top.alpha) * t }
                }
                Paint::Flat(i) | Paint::Light(i) => i,
            };
            let light = matches!(paint, Paint::Light(_));
            // 257 * 255 >> 8 is 256: full coverage at full opacity replaces the pixel exactly.
            let a = (ink.alpha.clamp(0.0, 1.0) * 257.0) as u32;
            // A trace touches only a few pixels of each row it spans, so skip the empty stretches quickly.
            for (px, mask) in px.chunks_mut(BLOCK).zip(mask.chunks(BLOCK)) {
                if mask.iter().fold(0, |any, m| any | m) == 0 {
                    continue;
                }
                let both = px.iter_mut().zip(mask);
                if light {
                    both.for_each(|(p, m)| *p = add(*p, ink.rgb, (*m as u32 * a) >> 8));
                } else {
                    both.for_each(|(p, m)| *p = blend(*p, ink.rgb, (*m as u32 * a) >> 8));
                }
            }
            mask.fill(0);
        }
        self.rows = (usize::MAX, 0);
    }

    /// Axis-aligned rectangle with fractional edges.
    pub fn rect(&mut self, r: Rect, ink: impl Into<Ink>) {
        self.rrect(r, 0.0, ink);
    }
    /// Rounded rectangle.
    pub fn rrect(&mut self, r: Rect, radius: f32, ink: impl Into<Ink>) {
        self.rrect_mask(r, radius);
        self.flush(Paint::Flat(ink.into()));
    }
    /// Rounded rectangle with a vertical gradient.
    pub fn rrect_gradient(&mut self, r: Rect, radius: f32, top: impl Into<Ink>, bottom: impl Into<Ink>) {
        self.rrect_mask(r, radius);
        self.flush(Paint::Vertical(r.y, top.into(), r.bottom(), bottom.into()));
    }
    fn rrect_mask(&mut self, r: Rect, radius: f32) {
        let Some(b) = self.bounds(r.x, r.y, r.right(), r.bottom()) else { return };
        let rad = radius.min(r.w * 0.5).min(r.h * 0.5).max(0.0);
        for y in b.y0..b.y1 {
            let py = y as f32 + 0.5;
            let cover_y = (r.bottom().min(y as f32 + 1.0) - r.y.max(y as f32)).clamp(0.0, 1.0);
            let dy = (r.y + rad - py).max(py - (r.bottom() - rad)).max(0.0);
            for (x, m) in (b.x0..).zip(self.touch(y, b.x0, b.x1)) {
                let px = x as f32 + 0.5;
                let dx = (r.x + rad - px).max(px - (r.right() - rad)).max(0.0);
                let cover = if dx > 0.0 && dy > 0.0 {
                    (rad + 0.5 - (dx * dx + dy * dy).sqrt()).clamp(0.0, 1.0)
                } else {
                    cover_y * (r.right().min(x as f32 + 1.0) - r.x.max(x as f32)).clamp(0.0, 1.0)
                };
                *m = (*m).max((cover * 255.0) as u8);
            }
        }
    }
    /// Outline of a rounded rectangle, centred on its edge.
    pub fn rrect_stroke(&mut self, r: Rect, radius: f32, width: f32, ink: impl Into<Ink>) {
        let rad = radius.min(r.w * 0.5).min(r.h * 0.5).max(0.0);
        let mut pts = Vec::with_capacity(36);
        let corners = [
            (r.right() - rad, r.y + rad, 0.0),
            (r.right() - rad, r.bottom() - rad, 1.0),
            (r.x + rad, r.bottom() - rad, 2.0),
            (r.x + rad, r.y + rad, 3.0),
        ];
        for (cx, cy, quarter) in corners {
            for i in 0..=8 {
                let a = (quarter + i as f32 / 8.0) * std::f32::consts::FRAC_PI_2;
                pts.push((cx + rad * a.sin(), cy - rad * a.cos()));
            }
        }
        pts.push(pts[0]);
        self.polyline(&pts, width, ink);
    }

    /// Straight line with round ends.
    pub fn line(&mut self, a: Point, b: Point, width: f32, ink: impl Into<Ink>) {
        self.capsule(a, b, width);
        self.flush(Paint::Flat(ink.into()));
    }
    /// Connected lines with round joins and ends.
    pub fn polyline(&mut self, pts: &[Point], width: f32, ink: impl Into<Ink>) {
        self.polyline_mask(pts, width);
        self.flush(Paint::Flat(ink.into()));
    }
    /// Like `polyline`, but adds light.
    pub fn polyline_glow(&mut self, pts: &[Point], width: f32, ink: impl Into<Ink>) {
        self.polyline_mask(pts, width);
        self.flush(Paint::Light(ink.into()));
    }
    /// Separate lines, painted as one shape.
    pub fn lines(&mut self, segments: &[(Point, Point)], width: f32, ink: impl Into<Ink>) {
        for (a, b) in segments {
            self.capsule(*a, *b, width);
        }
        self.flush(Paint::Flat(ink.into()));
    }
    fn polyline_mask(&mut self, pts: &[Point], width: f32) {
        for p in pts.windows(2) {
            self.capsule(p[0], p[1], width);
        }
    }
    fn capsule(&mut self, a: Point, b: Point, width: f32) {
        // Lines thinner than a pixel get fainter instead of thinner.
        let r = (width * 0.5).max(0.5);
        let full = 255.0 * width.clamp(0.0, 1.0);
        let reach = r + 0.5;
        let (x0, x1) = (a.0.min(b.0) - reach, a.0.max(b.0) + reach);
        let Some(bb) = self.bounds(x0, a.1.min(b.1) - reach, x1, a.1.max(b.1) + reach) else { return };
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let len2 = dx * dx + dy * dy;
        let inv = if len2 > 1e-9 { 1.0 / len2 } else { 0.0 };
        let steep = dy.abs() > 1e-3;
        let half = if steep { reach * len2.sqrt() / dy.abs() } else { 0.0 };
        for y in bb.y0..bb.y1 {
            let py = y as f32 + 0.5 - a.1;
            let (mut l, mut h) = (bb.x0, bb.x1);
            if steep {
                let mid = a.0 + py * dx / dy;
                l = l.max((mid - half).floor() as i32);
                h = h.min((mid + half).ceil() as i32);
                if l >= h {
                    continue;
                }
            }
            for (x, m) in (l..).zip(self.touch(y, l, h)) {
                let px = x as f32 + 0.5 - a.0;
                let t = ((px * dx + py * dy) * inv).clamp(0.0, 1.0);
                let (ex, ey) = (px - t * dx, py - t * dy);
                let cover = (reach - (ex * ex + ey * ey).sqrt()).clamp(0.0, 1.0);
                *m = (*m).max((cover * full) as u8);
            }
        }
    }

    pub fn disc(&mut self, cx: f32, cy: f32, r: f32, ink: impl Into<Ink>) {
        self.ring_mask(cx, cy, r * 0.5, r, None);
        self.flush(Paint::Flat(ink.into()));
    }
    pub fn disc_gradient(&mut self, cx: f32, cy: f32, r: f32, top: impl Into<Ink>, bottom: impl Into<Ink>) {
        self.ring_mask(cx, cy, r * 0.5, r, None);
        self.flush(Paint::Vertical(cy - r, top.into(), cy + r, bottom.into()));
    }
    /// Circle outline of radius `r` (to the middle of the stroke).
    pub fn ring(&mut self, cx: f32, cy: f32, r: f32, width: f32, ink: impl Into<Ink>) {
        self.ring_mask(cx, cy, r, width, None);
        self.flush(Paint::Flat(ink.into()));
    }
    /// Circle outline with a vertical gradient, for bezels.
    pub fn ring_gradient(&mut self, c: Point, r: f32, width: f32, top: impl Into<Ink>, bottom: impl Into<Ink>) {
        self.ring_mask(c.0, c.1, r, width, None);
        let edge = r + width * 0.5;
        self.flush(Paint::Vertical(c.1 - edge, top.into(), c.1 + edge, bottom.into()));
    }
    /// Arc with square ends from angle `a0` to `a1`, radians clockwise from twelve o'clock.
    pub fn arc(&mut self, c: Point, r: f32, width: f32, (a0, a1): (f32, f32), ink: impl Into<Ink>) {
        self.ring_mask(c.0, c.1, r, width, Some((a0, a1)));
        self.flush(Paint::Flat(ink.into()));
    }
    pub fn arc_glow(&mut self, c: Point, r: f32, width: f32, (a0, a1): (f32, f32), ink: impl Into<Ink>) {
        self.ring_mask(c.0, c.1, r, width, Some((a0, a1)));
        self.flush(Paint::Light(ink.into()));
    }
    fn ring_mask(&mut self, cx: f32, cy: f32, r: f32, width: f32, arc: Option<(f32, f32)>) {
        let (inner, outer) = (r - width * 0.5, r + width * 0.5);
        if arc.is_some_and(|(a0, a1)| a1 <= a0) {
            return;
        }
        let reach = outer + 1.0;
        let (mut x0, mut y0, mut x1, mut y1) = (cx - reach, cy - reach, cx + reach, cy + reach);
        if let Some((a0, a1)) = arc.filter(|(a0, a1)| a1 - a0 < std::f32::consts::PI) {
            // The ends, and wherever the arc passes a quarter hour, bound it.
            let quarter = std::f32::consts::FRAC_PI_2;
            let inside = (1..4).map(|k| ((a0 / quarter).floor() + k as f32) * quarter).filter(|a| *a < a1);
            let (mut l, mut t, mut r, mut b) = (f32::MAX, f32::MAX, f32::MIN, f32::MIN);
            for a in [a0, a1].into_iter().chain(inside) {
                for rad in [inner.max(0.0), outer] {
                    let (x, y) = (a.sin() * rad, -a.cos() * rad);
                    (l, t, r, b) = (l.min(x), t.min(y), r.max(x), b.max(y));
                }
            }
            (x0, y0, x1, y1) = (cx + l - 1.5, cy + t - 1.5, cx + r + 1.5, cy + b + 1.5);
        }
        let Some(b) = self.bounds(x0, y0, x1, y1) else { return };
        // Distance inside each end of the arc; the ends are combined with "and" below half a turn, "or" above.
        let ends = arc.filter(|(a0, a1)| a1 - a0 < std::f32::consts::TAU).map(|(a0, a1)| {
            ((a0.cos(), a0.sin()), (a1.cos(), a1.sin()), a1 - a0 < std::f32::consts::PI)
        });
        for y in b.y0..b.y1 {
            let dy = y as f32 + 0.5 - cy;
            let half = |rad: f32| (rad * rad - dy * dy).max(0.0).sqrt();
            let wide = half(outer + 1.0);
            let hole = if inner > 1.0 { half(inner - 1.0) } else { 0.0 };
            let left = ((cx - wide).floor() as i32, (cx - hole).ceil() as i32);
            let right = ((cx + hole).floor() as i32, (cx + wide).ceil() as i32);
            for (l, h) in [left, right] {
                let (l, h) = (l.max(b.x0), h.min(b.x1));
                if l >= h {
                    continue;
                }
                for (x, m) in (l..).zip(self.touch(y, l, h)) {
                    let dx = x as f32 + 0.5 - cx;
                    let d = (dx * dx + dy * dy).sqrt();
                    let mut cover = (outer + 0.5 - d).min(d - inner + 0.5).min(width);
                    if let Some((s, e, narrow)) = ends {
                        let after = dx * s.0 + dy * s.1 + 0.5;
                        let before = -(dx * e.0 + dy * e.1) + 0.5;
                        cover = cover.min(if narrow { after.min(before) } else { after.max(before) });
                    }
                    *m = (*m).max((cover.clamp(0.0, 1.0) * 255.0) as u8);
                }
            }
        }
    }

    /// Additive soft light that fades to nothing at radius `r`.
    pub fn glow(&mut self, cx: f32, cy: f32, r: f32, light: impl Into<Ink>) {
        let Some(b) = self.bounds(cx - r, cy - r, cx + r, cy + r) else { return };
        let inv = 1.0 / (r * r);
        for y in b.y0..b.y1 {
            let dy = y as f32 + 0.5 - cy;
            for (x, m) in (b.x0..).zip(self.touch(y, b.x0, b.x1)) {
                let dx = x as f32 + 0.5 - cx;
                let u = (1.0 - (dx * dx + dy * dy) * inv).max(0.0);
                *m = (u * u * 255.0) as u8;
            }
        }
        self.flush(Paint::Light(light.into()));
    }

    /// Filled polygon that does not cross itself.
    pub fn polygon(&mut self, pts: &[Point], ink: impl Into<Ink>) {
        self.polygon_mask(pts);
        self.flush(Paint::Flat(ink.into()));
    }
    /// Filled polygon shaded from `y0` to `y1`.
    pub fn polygon_gradient(&mut self, pts: &[Point], (y0, top): (f32, Ink), (y1, bottom): (f32, Ink)) {
        self.polygon_mask(pts);
        self.flush(Paint::Vertical(y0, top, y1, bottom));
    }
    fn polygon_mask(&mut self, pts: &[Point]) {
        let c = self.clip;
        let clipped = clip_polygon(pts, c);
        if clipped.len() < 3 || clipped.iter().any(|p| !(p.0.is_finite() && p.1.is_finite())) {
            return;
        }
        let far = clipped.iter().fold((f32::MAX, f32::MAX, f32::MIN, f32::MIN), |b, p| {
            (b.0.min(p.0), b.1.min(p.1), b.2.max(p.0), b.3.max(p.1))
        });
        let Some(b) = self.bounds(far.0, far.1, far.2, far.3) else { return };
        // Signed trapezoid areas per pixel; the running sum along a row is the coverage.
        let (w, h) = ((b.x1 - b.x0) as usize + 2, (b.y1 - b.y0) as usize);
        self.area.clear();
        self.area.resize(w * h, 0.0);
        let local = |p: Point| (p.0 - b.x0 as f32, p.1 - b.y0 as f32);
        for (i, p) in clipped.iter().enumerate() {
            add_edge(&mut self.area, w, h, local(*p), local(clipped[(i + 1) % clipped.len()]));
        }
        let area = std::mem::take(&mut self.area);
        for (row, y) in area.chunks_exact(w).zip(b.y0..) {
            let mut sum = 0.0f32;
            for (m, a) in self.touch(y, b.x0, b.x1).iter_mut().zip(row) {
                sum += a;
                *m = (sum.abs().min(1.0) * 255.0) as u8;
            }
        }
        self.area = area;
    }

    /// Colour every pixel of a disc with `shade(dx, dy)`; for static layers only.
    pub fn shade_disc(&mut self, cx: f32, cy: f32, r: f32, shade: impl Fn(f32, f32) -> u32) {
        let Some(b) = self.bounds(cx - r, cy - r, cx + r, cy + r) else { return };
        for y in b.y0..b.y1 {
            for x in b.x0..b.x1 {
                let (dx, dy) = (x as f32 + 0.5 - cx, y as f32 + 0.5 - cy);
                let cover = (r + 0.5 - dx.hypot(dy)).clamp(0.0, 1.0);
                let p = &mut self.px[y as usize * self.w + x as usize];
                *p = blend(*p, shade(dx, dy), (cover * 256.0) as u32);
            }
        }
    }
    /// Recompute every pixel from its position; for static layers only.
    pub fn shade_all(&mut self, shade: impl Fn(usize, usize) -> u32) {
        for (y, row) in self.px.chunks_exact_mut(self.w.max(1)).enumerate() {
            for (x, p) in row.iter_mut().enumerate() {
                *p = shade(x, y);
            }
        }
    }

    /// Text with its left end at `x`, standing on `baseline`. Returns the width.
    pub fn text(&mut self, x: f32, baseline: f32, t: Type, ink: impl Into<Ink>, s: &str) -> f32 {
        let ink = ink.into();
        let base = baseline.round() as i32;
        let mut pen = x;
        if !(x.is_finite() && baseline.is_finite()) {
            return 0.0;
        }
        let mut glyphs = std::mem::take(&mut self.glyphs);
        for ch in s.chars() {
            let quarters = (pen * 4.0).round() as i32;
            let (gx, sub) = (quarters.div_euclid(4), quarters.rem_euclid(4) as u8);
            let g = glyphs.get(ch, t, sub);
            let (left, top) = (gx + g.left, base - g.top);
            for (row, y) in g.cover.chunks_exact(g.width.max(1)).zip(top..) {
                let (l, h) = (left.max(self.clip.x0), (left + g.width as i32).min(self.clip.x1));
                if y < self.clip.y0 || y >= self.clip.y1 || l >= h {
                    continue;
                }
                let src = &row[(l - left) as usize..(h - left) as usize];
                for (m, c) in self.touch(y, l, h).iter_mut().zip(src) {
                    *m = (*m).max(*c);
                }
            }
            pen += font::advance(ch, t);
        }
        self.glyphs = glyphs;
        self.flush(Paint::Flat(ink));
        (pen - x - t.track * t.size).max(0.0)
    }
    /// Text ending at `x`.
    pub fn text_right(&mut self, x: f32, baseline: f32, t: Type, ink: impl Into<Ink>, s: &str) -> f32 {
        let w = font::width(s, t);
        self.text(x - w, baseline, t, ink, s)
    }
    /// Text centred on `x`.
    pub fn text_center(&mut self, x: f32, baseline: f32, t: Type, ink: impl Into<Ink>, s: &str) -> f32 {
        let w = font::width(s, t);
        self.text(x - w * 0.5, baseline, t, ink, s)
    }
}

/// Sutherland-Hodgman against the clip bounds.
fn clip_polygon(pts: &[Point], c: Bounds) -> Vec<Point> {
    let mut out = pts.to_vec();
    // Each side as (a, b, c) with a x + b y + c >= 0 inside.
    let sides =
        [(1.0, 0.0, -c.x0 as f32), (-1.0, 0.0, c.x1 as f32), (0.0, 1.0, -c.y0 as f32), (0.0, -1.0, c.y1 as f32)];
    for (a, b, k) in sides {
        let input = std::mem::take(&mut out);
        for (i, &p) in input.iter().enumerate() {
            let q = input[(i + 1) % input.len()];
            let (dp, dq) = (a * p.0 + b * p.1 + k, a * q.0 + b * q.1 + k);
            if dp >= 0.0 {
                out.push(p);
            }
            if (dp >= 0.0) != (dq >= 0.0) {
                let t = dp / (dp - dq);
                out.push((p.0 + (q.0 - p.0) * t, p.1 + (q.1 - p.1) * t));
            }
        }
    }
    out
}

/// Add the edge `p`..`q` to the area buffer. Both ends lie inside it.
fn add_edge(area: &mut [f32], w: usize, h: usize, p: Point, q: Point) {
    if p.1 == q.1 {
        return;
    }
    let (sign, a, b) = if p.1 < q.1 { (1.0, p, q) } else { (-1.0, q, p) };
    let slope = (b.0 - a.0) / (b.1 - a.1);
    let max_x = (w - 2) as f32;
    let first = a.1.max(0.0) as usize;
    for y in first..(b.1.ceil() as usize).min(h) {
        let (y0, y1) = (a.1.max(y as f32), b.1.min(y as f32 + 1.0));
        if y1 <= y0 {
            continue;
        }
        let dy = (y1 - y0) * sign;
        let xa = (a.0 + (y0 - a.1) * slope).clamp(0.0, max_x);
        let xb = (a.0 + (y1 - a.1) * slope).clamp(0.0, max_x);
        let (l, r) = (xa.min(xb), xa.max(xb));
        let row = &mut area[y * w..(y + 1) * w];
        let (li, ri) = (l as usize, (r.ceil() as usize).max(l as usize + 1));
        if ri == li + 1 {
            let right = (l + r) * 0.5 - li as f32;
            row[li] += dy * (1.0 - right);
            row[li + 1] += dy * right;
        } else {
            // Coverage left behind by the part of the edge in each column.
            let per = dy / (r - l);
            let mut done = 0.0;
            for (i, cell) in row.iter_mut().enumerate().take(ri).skip(li) {
                let (x0, x1) = (l.max(i as f32), r.min(i as f32 + 1.0));
                let part = per * (x1 - x0);
                let inside = part * (i as f32 + 1.0 - (x0 + x1) * 0.5);
                *cell += inside + done;
                done = part - inside;
            }
            row[ri] += done;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sum(c: &Canvas) -> f32 {
        c.pixels().iter().map(|p| (p & 0xff) as f32 / 255.0).sum()
    }

    #[test]
    fn areas_are_right() {
        let mut c = Canvas::new(100, 100);
        c.polygon(&[(10.3, 10.6), (60.8, 20.1), (40.2, 80.9)], 0xffffff);
        let want = ((50.5f32 * 70.3 - 29.9 * 9.5) * 0.5).abs();
        assert!((sum(&c) - want).abs() < want * 0.01, "{} {want}", sum(&c));

        let mut c = Canvas::new(100, 100);
        c.rrect(Rect::new(10.25, 10.0, 50.5, 20.0), 0.0, 0xffffff);
        assert!((sum(&c) - 1010.0).abs() < 8.0, "{}", sum(&c));

        let mut c = Canvas::new(100, 100);
        c.disc(50.0, 50.0, 30.0, 0xffffff);
        assert!((sum(&c) - 2827.0).abs() < 15.0, "{}", sum(&c));

        let mut c = Canvas::new(100, 100);
        c.arc((50.0, 50.0), 30.0, 6.0, (0.0, std::f32::consts::FRAC_PI_2), 0xffffff);
        assert!((sum(&c) - 282.7).abs() < 6.0, "{}", sum(&c));
    }

    #[test]
    fn drawing_outside_is_harmless() {
        let mut c = Canvas::new(64, 48);
        let wild = [-1e9f32, -500.0, -0.5, 20.0, 63.7, 900.0, 1e9, f32::NAN, f32::INFINITY];
        let t = Type::new(18.0, 2.0);
        for &x in &wild {
            for &y in &wild {
                let r = Rect::new(x, y, 40.0, 40.0);
                c.rrect(r, 6.0, 0xffffff);
                c.rrect_gradient(r, 6.0, 0xff, 0xff00);
                c.rrect_stroke(r, 6.0, 2.0, 0xffffff);
                c.line((x, y), (y, x), 3.0, 0xffffff);
                c.polyline_glow(&[(x, y), (0.0, 0.0), (y, y)], 0.4, 0xffffff);
                c.disc(x, y, 10.0, 0xffffff);
                c.arc((x, y), 30.0, 5.0, (-2.0, 2.0), 0xffffff);
                c.glow(x, y, 30.0, 0xffffff);
                c.polygon(&[(x, y), (30.0, 10.0), (y, 40.0)], 0xffffff);
                c.text(x, y, t, 0xffffff, "Ag\u{b0}");
                c.clip(r);
            }
        }
        for (w, h) in [(0, 0), (1, 1), (0, 9)] {
            c.resize(w, h);
            c.disc(0.0, 0.0, 5.0, 0xffffff);
            c.polygon(&[(0.0, 0.0), (9.0, 0.0), (0.0, 9.0)], 0xffffff);
            c.text(0.0, 0.0, t, 0xffffff, "x");
        }
    }

    #[test]
    fn clip_holds() {
        let mut c = Canvas::new(50, 50);
        c.clip(Rect::new(10.0, 10.0, 20.0, 20.0));
        c.rect(Rect::new(0.0, 0.0, 50.0, 50.0), 0xffffff);
        c.polygon(&[(-20.0, -20.0), (80.0, 0.0), (80.0, 80.0), (0.0, 80.0)], 0xffffff);
        c.text(0.0, 30.0, Type::new(40.0, 4.0), 0xffffff, "MMM");
        assert_eq!(c.pixels().iter().filter(|p| **p != 0).count(), 400);
    }
}
