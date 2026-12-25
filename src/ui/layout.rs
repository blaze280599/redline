//! Where everything goes, for any window size. Pure arithmetic.

use super::canvas::Rect;

/// Toggle tiles along the bottom edge, in order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tile {
    Ignition,
    Gearbox,
    Traction,
    Autopilot,
    Mic,
    Record,
}

impl Tile {
    pub const ALL: [Tile; 6] =
        [Tile::Ignition, Tile::Gearbox, Tile::Traction, Tile::Autopilot, Tile::Mic, Tile::Record];
}

#[derive(Clone, Debug, PartialEq)]
pub struct Layout {
    /// Pixels per design unit; the design is 1280 x 800.
    pub u: f32,
    /// Smallest em size that is still readable on this monitor, pixels.
    pub min_text: f32,
    pub title: Rect,
    pub volume: Rect,
    pub cpu: Rect,
    pub list: Rect,
    /// Square around the tachometer.
    pub dial: Rect,
    pub clutch: Rect,
    pub brake: Rect,
    pub gas: Rect,
    /// Indicator lamps under the dial.
    pub lamps: Rect,
    /// Torque, power, manifold pressure, acceleration.
    pub meters: [Rect; 4],
    pub cylinders: Rect,
    /// Oscilloscope, spectrum, cylinder pressure, each with its legend on top.
    pub scopes: [Rect; 3],
    pub tiles: [Rect; 6],
    /// Key reminders, or the latest notice.
    pub hints: Rect,
}

impl Layout {
    pub fn new(w: usize, h: usize, scale: f32) -> Layout {
        // Below this the text would no longer fit; the window simply shows part of the panel.
        let (w, h) = ((w as f32).max(720.0), (h as f32).max(460.0));
        let u = (w / 1280.0).min(h / 800.0);
        let min_text = (11.5 * scale.clamp(0.75, 4.0)).min(15.0 * u).max(10.5);
        let pad = 18.0 * u;
        let gap = 22.0 * u;

        let header = Rect::new(pad, 12.0 * u, w - 2.0 * pad, 50.0 * u);
        let footer_h = (32.0 * u).max(min_text * 2.1);
        let footer = Rect::new(pad, h - 12.0 * u - footer_h, w - 2.0 * pad, footer_h);
        let top = header.bottom() + 14.0 * u;
        let body = Rect::new(pad, top, w - 2.0 * pad, footer.y - 14.0 * u - top);

        let cpu = Rect::new(header.right() - 104.0 * u, header.y, 104.0 * u, header.h);
        let volume = Rect::new(cpu.x - gap - 150.0 * u, header.y, 150.0 * u, header.h);
        let title = Rect::new(header.x, header.y, volume.x - gap - header.x, header.h);

        let list_w = (232.0 * u).max(min_text * 14.5);
        let list = Rect::new(body.x, body.y, list_w, body.h);

        let rest = body.w - list_w - 2.0 * gap;
        // A tall window has height to spare, a wide one gives the surplus to the displays.
        let center_w = (548.0 * u).min(rest * 0.6);
        let center = Rect::new(list.right() + gap, body.y, center_w, body.h);
        let flank = 62.0 * u;
        let lamps_h = 20.0 * u;
        let meters_h = 60.0 * u;
        let cylinders_h = (body.h * 0.215).max(110.0 * u);
        let below = lamps_h + meters_h + cylinders_h + (10.0 + 14.0 + 14.0) * u;
        let size = (center.w - 2.0 * flank).min(body.h - below).max(10.0);
        let dial = Rect::new(center.cx() - size * 0.5, center.y, size, size);
        let lamps = Rect::new(center.x, dial.bottom() + 10.0 * u, center.w, lamps_h);
        let meters_y = lamps.bottom() + 14.0 * u;
        let cell = (center.w - 3.0 * 16.0 * u) / 4.0;
        let meters = [0, 1, 2, 3].map(|i| {
            Rect::new(center.x + i as f32 * (cell + 16.0 * u), meters_y, cell, meters_h)
        });
        let cyl_y = meters_y + meters_h + 14.0 * u;
        let cylinders = Rect::new(center.x, cyl_y, center.w, body.bottom() - cyl_y);

        // Pedals as in the car: clutch and brake to the left of the dial, gas to the right.
        let bar = 20.0 * u;
        let bars_y = center.y + size * 0.13;
        let bars_h = size * 0.87;
        let left = dial.x - flank;
        let clutch = Rect::new(left, bars_y, bar, bars_h);
        let brake = Rect::new(left + bar + 10.0 * u, bars_y, bar, bars_h);
        let gas = Rect::new(dial.right() + flank - 34.0 * u, bars_y, 34.0 * u, bars_h);

        let right = Rect::new(center.right() + gap, body.y, body.right() - center.right() - gap, body.h);
        let scope_gap = 14.0 * u;
        let each = (right.h - 2.0 * scope_gap) / 3.0;
        let scopes = [0, 1, 2].map(|i| Rect::new(right.x, right.y + i as f32 * (each + scope_gap), right.w, each));

        let tile_w = (104.0 * u).max(min_text * 7.6);
        let tile_gap = 6.0 * u;
        let tiles =
            [0, 1, 2, 3, 4, 5].map(|i| Rect::new(footer.x + i as f32 * (tile_w + tile_gap), footer.y, tile_w, footer.h));
        let hints_x = tiles[5].right() + gap;
        let hints = Rect::new(hints_x, footer.y, (footer.right() - hints_x).max(0.0), footer.h);

        Layout {
            u,
            min_text,
            title,
            volume,
            cpu,
            list,
            dial,
            clutch,
            brake,
            gas,
            lamps,
            meters,
            cylinders,
            scopes,
            tiles,
            hints,
        }
    }

    /// Every region, with a name, for tests.
    #[cfg(test)]
    fn regions(&self) -> Vec<(&'static str, Rect)> {
        let mut v = vec![
            ("title", self.title),
            ("volume", self.volume),
            ("cpu", self.cpu),
            ("list", self.list),
            ("dial", self.dial),
            ("clutch", self.clutch),
            ("brake", self.brake),
            ("gas", self.gas),
            ("lamps", self.lamps),
            ("cylinders", self.cylinders),
            ("hints", self.hints),
        ];
        v.extend(self.meters.map(|r| ("meter", r)));
        v.extend(self.scopes.map(|r| ("scope", r)));
        v.extend(self.tiles.map(|r| ("tile", r)));
        v
    }

    /// `design` units of em size, but never too small to read.
    pub fn text(&self, design: f32) -> f32 {
        // Whole half-pixels keep the glyph cache small.
        ((design * self.u).max(self.min_text) * 2.0).round() * 0.5
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SIZES: [(usize, usize, f32); 9] = [
        (900, 560, 1.0),
        (1024, 768, 1.0),
        (1280, 800, 1.0),
        (1280, 800, 1.25),
        (1920, 1080, 1.0),
        (1920, 1200, 1.5),
        (3440, 1440, 1.0),
        (3840, 2160, 2.0),
        (1000, 1600, 1.0),
    ];

    #[test]
    fn nothing_overlaps_or_leaves_the_window() {
        for (w, h, scale) in SIZES {
            let l = Layout::new(w, h, scale);
            let all = l.regions();
            let window = Rect::new(-0.01, -0.01, w as f32 + 0.02, h as f32 + 0.02);
            for (i, (name, r)) in all.iter().enumerate() {
                assert!(r.w > 0.0 && r.h > 0.0, "{name} is empty at {w}x{h}: {r:?}");
                assert!(
                    window.contains(r.x, r.y) && r.right() <= window.right() && r.bottom() <= window.bottom(),
                    "{name} leaves {w}x{h}: {r:?}"
                );
                for (other, o) in &all[i + 1..] {
                    assert!(!r.overlaps(o), "{name} {r:?} overlaps {other} {o:?} at {w}x{h}");
                }
            }
        }
    }

    #[test]
    fn the_dial_is_the_largest_instrument() {
        for (w, h, scale) in SIZES {
            let l = Layout::new(w, h, scale);
            assert!(l.dial.w >= 0.4 * (w as f32 * 0.625).min(h as f32), "{} at {w}x{h}", l.dial.w);
            assert!(l.scopes.iter().all(|s| s.h > 100.0 && s.w > 180.0), "{:?} at {w}x{h}", l.scopes);
        }
    }

    #[test]
    fn tiny_windows_do_not_panic() {
        for (w, h) in [(0, 0), (1, 1), (200, 1000), (1000, 10)] {
            Layout::new(w, h, 1.0);
        }
    }
}
