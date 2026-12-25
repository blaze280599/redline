//! The look: a test-cell console in enamelled steel, black instruments let into it, engraved ivory
//! lettering, and one signal colour that always means "this is what the engine is doing right now".

use super::canvas::{Canvas, Rect, ink, mix};
use super::font::Type;

pub const PLATE_TOP: u32 = 0x3b4a45;
pub const PLATE_BOTTOM: u32 = 0x2b3733;
/// Engraved, filled with ivory paint.
pub const IVORY: u32 = 0xf2ebd8;
/// The same paint, worn: legends and units.
pub const WORN: u32 = 0xaab5a8;
pub const GRID: u32 = 0x1f2b27;
/// Lettering inside the instruments that should stay in the background.
pub const FAINT: u32 = 0x7e8b81;
/// Lettering on a lit tile.
pub const SOOT: u32 = 0x18211e;
/// Needle, red zone, firing.
pub const SIGNAL: u32 = 0xff5a1f;

pub const REGULAR: f32 = 2.0;

/// Capitals for instrument legends.
pub fn legend(size: f32) -> Type {
    Type::new(size, 2.1).tracked(0.06)
}

/// The enamel: a soft light from above and a fine hammered grain.
pub fn plate(c: &mut Canvas, u: f32) {
    let (w, h) = (c.width().max(1) as f32, c.height().max(1) as f32);
    c.shade_all(|x, y| {
        let (fx, fy) = (x as f32 / w - 0.5, y as f32 / h);
        let lit = mix(PLATE_TOP, PLATE_BOTTOM, fy * 0.9 + fx * fx * 0.5);
        let (gx, gy) = ((x as f32 / u.max(1.0)) as u32, (y as f32 / u.max(1.0)) as u32);
        let mut n = gx.wrapping_mul(0x9e37_79b1) ^ gy.wrapping_mul(0x85eb_ca77);
        n ^= n >> 15;
        n = n.wrapping_mul(0x2c1b_3c6d);
        let grain = (n >> 24) as f32 / 255.0;
        if grain > 0.5 { mix(lit, 0xffffff, (grain - 0.5) * 0.028) } else { mix(lit, 0, (0.5 - grain) * 0.05) }
    });
}

/// A black window let into the plate.
pub fn window(c: &mut Canvas, r: Rect, radius: f32, u: f32) {
    let lip = u.max(1.0);
    c.rrect_gradient(
        Rect::new(r.x - lip, r.y - lip, r.w + 2.0 * lip, r.h + 2.5 * lip),
        radius + lip,
        ink(0, 0.45),
        ink(0xffffff, 0.20),
    );
    c.rrect_gradient(r, radius, 0x080c0b, 0x0f1513);
}

/// A routed groove.
pub fn groove(c: &mut Canvas, x: f32, y: f32, w: f32) {
    c.rect(Rect::new(x, y.round(), w, 1.0), ink(0, 0.35));
    c.rect(Rect::new(x, y.round() + 1.0, w, 1.0), ink(0xffffff, 0.09));
}

/// Baseline that centres capitals on `y`.
pub fn middle(y: f32, t: Type) -> f32 {
    y + t.cap() * 0.5
}
