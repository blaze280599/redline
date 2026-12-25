//! A tiny picture buffer with a PNG encoder, and the spectrogram drawn on it.

use super::{FS, RealFft, Track, hann};
use std::io;
use std::path::Path;

// ---------------------------------------------------------------------------------------------
// PNG

/// `pixels` are 0x00RRGGBB, top row first, as in `ui::Canvas`.
pub fn write_png(path: &Path, w: usize, h: usize, pixels: &[u32]) -> io::Result<()> {
    std::fs::write(path, encode_png(w, h, pixels))
}

fn encode_png(w: usize, h: usize, pixels: &[u32]) -> Vec<u8> {
    assert!(w > 0 && h > 0 && pixels.len() >= w * h);
    let mut out = b"\x89PNG\r\n\x1a\n".to_vec();
    let mut head = Vec::from((w as u32).to_be_bytes());
    head.extend((h as u32).to_be_bytes());
    head.extend([8, 2, 0, 0, 0]); // 8 bits, RGB
    chunk(&mut out, b"IHDR", &head);
    let mut raw = Vec::with_capacity(h * (w * 3 + 1));
    let mut above = vec![0u8; w * 3];
    for row in pixels.chunks_exact(w).take(h) {
        let line: Vec<u8> = row.iter().flat_map(|p| p.to_be_bytes().into_iter().skip(1)).collect();
        let sub = |i: usize| line[i].wrapping_sub(if i >= 3 { line[i - 3] } else { 0 });
        let up = |i: usize| line[i].wrapping_sub(above[i]);
        let cost = |f: &dyn Fn(usize) -> u8| (0..line.len()).map(|i| (f(i) as i8).unsigned_abs() as u32).sum::<u32>();
        if cost(&up) <= cost(&sub) {
            raw.push(2);
            raw.extend((0..line.len()).map(up));
        } else {
            raw.push(1);
            raw.extend((0..line.len()).map(sub));
        }
        above = line;
    }
    chunk(&mut out, b"IDAT", &zlib(&raw));
    chunk(&mut out, b"IEND", &[]);
    out
}

fn chunk(out: &mut Vec<u8>, name: &[u8; 4], body: &[u8]) {
    out.extend((body.len() as u32).to_be_bytes());
    let from = out.len();
    out.extend(name);
    out.extend(body);
    let crc = !out[from..].iter().fold(!0u32, |crc, b| {
        (0..8).fold(crc ^ *b as u32, |c, _| if c & 1 == 1 { (c >> 1) ^ 0xEDB8_8320 } else { c >> 1 })
    });
    out.extend(crc.to_be_bytes());
}

struct Bits {
    out: Vec<u8>,
    hold: u64,
    held: u32,
}

impl Bits {
    /// Least significant bit first.
    fn put(&mut self, value: u32, count: u32) {
        self.hold |= (value as u64) << self.held;
        self.held += count;
        while self.held >= 8 {
            self.out.push(self.hold as u8);
            self.hold >>= 8;
            self.held -= 8;
        }
    }
    /// Huffman codes go in most significant bit first.
    fn code(&mut self, code: u32, count: u32) {
        self.put(code.reverse_bits() >> (32 - count), count);
    }
    fn symbol(&mut self, s: u32) {
        match s {
            0..144 => self.code(0x30 + s, 8),
            144..256 => self.code(0x190 + s - 144, 9),
            256..280 => self.code(s - 256, 7),
            _ => self.code(0xC0 + s - 280, 8),
        }
    }
    /// A length or distance: the symbol whose range contains `value`, then the offset into it.
    /// `group` is how many symbols share each number of extra bits (4 for lengths, 2 for distances).
    fn ranged(value: u32, group: u32) -> (u32, u32, u32) {
        let shift = group.trailing_zeros();
        if value < 2 * group {
            return (value, 0, 0);
        }
        let extra = value.ilog2() - shift;
        ((extra << shift) + (value >> extra), value & ((1 << extra) - 1), extra)
    }
}

/// Deflate with the fixed Huffman tables and a greedy search through short hash chains.
fn zlib(data: &[u8]) -> Vec<u8> {
    const WINDOW: usize = 32_768;
    const LONGEST: usize = 258;
    let mut bits = Bits { out: vec![0x78, 0x01], hold: 0, held: 0 };
    bits.put(0b011, 3); // final block, fixed tables
    let mut head = vec![usize::MAX; 1 << 15];
    let mut previous = vec![usize::MAX; WINDOW];
    let hash = |i: usize| {
        let v = u32::from_le_bytes([data[i], data[i + 1], data[i + 2], 0]);
        (v.wrapping_mul(0x9E37_79B1) >> 17) as usize
    };
    let mut i = 0;
    while i < data.len() {
        let (mut length, mut distance) = (0, 0);
        if i + 3 <= data.len() {
            let mut at = head[hash(i)];
            for _ in 0..12 {
                if at == usize::MAX || i - at > WINDOW - 1 {
                    break;
                }
                let most = LONGEST.min(data.len() - i);
                let n = (0..most).take_while(|k| data[at + k] == data[i + k]).count();
                if n > length {
                    (length, distance) = (n, i - at);
                }
                let older = previous[at % WINDOW];
                if older == usize::MAX || older >= at {
                    break;
                }
                at = older;
            }
        }
        let used = if length >= 4 {
            if length == LONGEST {
                bits.symbol(285);
            } else {
                let (s, rest, extra) = Bits::ranged(length as u32 - 3, 4);
                bits.symbol(257 + s);
                bits.put(rest, extra);
            }
            let (s, rest, extra) = Bits::ranged(distance as u32 - 1, 2);
            bits.code(s, 5);
            bits.put(rest, extra);
            length
        } else {
            bits.symbol(data[i] as u32);
            1
        };
        for j in i..i + used {
            if j + 3 <= data.len() {
                let h = hash(j);
                previous[j % WINDOW] = head[h];
                head[h] = j;
            }
        }
        i += used;
    }
    bits.symbol(256);
    bits.put(0, 7); // pad to a whole byte
    let (a, b) = data.iter().fold((1u32, 0u32), |(a, b), d| {
        let a = (a + *d as u32) % 65_521;
        (a, (b + a) % 65_521)
    });
    let mut out = bits.out;
    out.extend(((b << 16) | a).to_be_bytes());
    out
}

// ---------------------------------------------------------------------------------------------
// Drawing

pub struct Image {
    pub w: usize,
    pub h: usize,
    pub px: Vec<u32>,
}

/// 5x7 glyphs, one row per number, for " %()+,-./0-9:=A-Z"; lower case is drawn as upper case.
const GLYPHS: &[(char, [u8; 7])] = &[
    ('%', [24, 25, 2, 4, 8, 19, 3]),
    ('(', [2, 4, 8, 8, 8, 4, 2]),
    (')', [8, 4, 2, 2, 2, 4, 8]),
    ('+', [0, 4, 4, 31, 4, 4, 0]),
    (',', [0, 0, 0, 0, 12, 4, 8]),
    ('-', [0, 0, 0, 31, 0, 0, 0]),
    ('.', [0, 0, 0, 0, 0, 12, 12]),
    ('/', [0, 1, 2, 4, 8, 16, 0]),
    ('0', [14, 17, 19, 21, 25, 17, 14]),
    ('1', [4, 12, 4, 4, 4, 4, 14]),
    ('2', [14, 17, 1, 2, 4, 8, 31]),
    ('3', [31, 2, 4, 2, 1, 17, 14]),
    ('4', [2, 6, 10, 18, 31, 2, 2]),
    ('5', [31, 16, 30, 1, 1, 17, 14]),
    ('6', [6, 8, 16, 30, 17, 17, 14]),
    ('7', [31, 1, 2, 4, 8, 8, 8]),
    ('8', [14, 17, 17, 14, 17, 17, 14]),
    ('9', [14, 17, 17, 15, 1, 2, 12]),
    (':', [0, 12, 12, 0, 12, 12, 0]),
    ('=', [0, 0, 31, 0, 31, 0, 0]),
    ('A', [14, 17, 17, 31, 17, 17, 17]),
    ('B', [30, 17, 17, 30, 17, 17, 30]),
    ('C', [14, 17, 16, 16, 16, 17, 14]),
    ('D', [28, 18, 17, 17, 17, 18, 28]),
    ('E', [31, 16, 16, 30, 16, 16, 31]),
    ('F', [31, 16, 16, 30, 16, 16, 16]),
    ('G', [14, 17, 16, 23, 17, 17, 15]),
    ('H', [17, 17, 17, 31, 17, 17, 17]),
    ('I', [14, 4, 4, 4, 4, 4, 14]),
    ('J', [7, 2, 2, 2, 2, 18, 12]),
    ('K', [17, 18, 20, 24, 20, 18, 17]),
    ('L', [16, 16, 16, 16, 16, 16, 31]),
    ('M', [17, 27, 21, 21, 17, 17, 17]),
    ('N', [17, 17, 25, 21, 19, 17, 17]),
    ('O', [14, 17, 17, 17, 17, 17, 14]),
    ('P', [30, 17, 17, 30, 16, 16, 16]),
    ('Q', [14, 17, 17, 17, 21, 18, 13]),
    ('R', [30, 17, 17, 30, 20, 18, 17]),
    ('S', [15, 16, 16, 14, 1, 1, 30]),
    ('T', [31, 4, 4, 4, 4, 4, 4]),
    ('U', [17, 17, 17, 17, 17, 17, 14]),
    ('V', [17, 17, 17, 17, 17, 10, 4]),
    ('W', [17, 17, 17, 21, 21, 21, 10]),
    ('X', [17, 17, 10, 4, 10, 17, 17]),
    ('Y', [17, 17, 17, 10, 4, 4, 4]),
    ('Z', [31, 1, 2, 4, 8, 16, 31]),
];
/// Advance of one character at twice the glyph size.
const CHAR: usize = 12;

impl Image {
    pub fn new(w: usize, h: usize, colour: u32) -> Image {
        Image { w, h, px: vec![colour; w * h] }
    }
    pub fn save(&self, path: &Path) -> io::Result<()> {
        write_png(path, self.w, self.h, &self.px)
    }
    fn set(&mut self, x: usize, y: usize, colour: u32) {
        if x < self.w && y < self.h {
            self.px[y * self.w + x] = colour;
        }
    }
    fn rect(&mut self, x: usize, y: usize, w: usize, h: usize, colour: u32) {
        for y in y..(y + h).min(self.h) {
            self.px[y * self.w..][x.min(self.w)..(x + w).min(self.w)].fill(colour);
        }
    }
    /// Lighten what is already there, for grid lines over data.
    fn veil(&mut self, x: usize, y: usize) {
        let Some(p) = self.px.get_mut(y * self.w + x) else { return };
        *p = p.to_be_bytes().iter().fold(0, |c, b| (c << 8) | ((*b as u32 * 4 + 255) / 5)) & 0xFF_FFFF;
    }
    fn text(&mut self, x: usize, y: usize, text: &str, colour: u32) {
        for (i, c) in text.chars().enumerate() {
            let Some((_, rows)) = GLYPHS.iter().find(|g| g.0 == c.to_ascii_uppercase()) else { continue };
            for (r, bits) in rows.iter().enumerate() {
                for b in (0..5).filter(|b| bits >> (4 - b) & 1 == 1) {
                    self.rect(x + i * CHAR + b * 2, y + r * 2, 2, 2, colour);
                }
            }
        }
    }
    fn text_right(&mut self, x: usize, y: usize, text: &str, colour: u32) {
        self.text(x.saturating_sub(text.len() * CHAR), y, text, colour);
    }
}

/// Dark to bright, so that lightness alone carries the level.
fn heat(u: f64) -> u32 {
    const STOPS: [[f64; 3]; 7] = [
        [4.0, 4.0, 12.0],
        [40.0, 11.0, 84.0],
        [101.0, 21.0, 110.0],
        [159.0, 42.0, 99.0],
        [212.0, 72.0, 66.0],
        [245.0, 125.0, 21.0],
        [252.0, 235.0, 150.0],
    ];
    let x = u.clamp(0.0, 1.0) * (STOPS.len() - 1) as f64;
    let i = (x as usize).min(STOPS.len() - 2);
    (0..3).fold(0, |c, k| (c << 8) | (STOPS[i][k] + (STOPS[i + 1][k] - STOPS[i][k]) * (x - i as f64)) as u32)
}

const INK: u32 = 0xD8DCE4;
const DIM: u32 = 0x8A93A3;
const PAPER: u32 = 0x14171D;
const RPM: u32 = 0x4FD1FF;

/// Level against time and frequency (log scale, 20 Hz - 20 kHz), with the engine speed and the
/// waveform underneath. `track` adds the speed curve; `firing` (crank order) a dotted line through
/// the spectrogram where the firing frequency should be.
pub fn spectrogram(title: &str, frames: &[[f32; 2]], track: Option<&Track>, firing: Option<f64>) -> Image {
    const W: usize = 1400;
    const LEFT: usize = 84;
    const PLOT: usize = W - LEFT - 96;
    const TOP: usize = 34;
    const TALL: usize = 560;
    const RANGE_DB: f64 = 80.0;
    let track = track.filter(|t| t.rpm.iter().any(|r| *r > 0.0));
    let strips = if track.is_some() { 2 } else { 1 };
    const STRIP: usize = 96;
    const GAP: usize = 14;
    let bottom = TOP + TALL + strips * (STRIP + GAP);
    let mut im = Image::new(W, bottom + 44, PAPER);
    im.text(LEFT, 10, title, INK);
    let count = frames.len().max(1);
    let seconds = count as f64 / FS;

    // A long window separates low orders; a short one keeps up with the detail above.
    let mut low = (RealFft::new(8192), hann(8192));
    let mut high = (RealFft::new(2048), hann(2048));
    let octaves = 1000f64.log2();
    let hz_of = |y: f64| 20.0 * 2f64.powf((1.0 - y / TALL as f64) * octaves);
    let y_of = |hz: f64| (1.0 - (hz / 20.0).log2() / octaves) * TALL as f64;
    let mut level = vec![0f64; PLOT * TALL];
    for x in 0..PLOT {
        let centre = (x as f64 + 0.5) / PLOT as f64 * count as f64;
        let [long, short] = [&mut low, &mut high].map(|(fft, window)| {
            let n = window.len();
            let mut p = vec![0.0; n / 2 + 1];
            let start = centre as isize - n as isize / 2;
            for c in 0..2 {
                let part = (0..n as isize).map(|i| {
                    let f = usize::try_from(start + i).ok().and_then(|i| frames.get(i));
                    f.map_or(0.0, |f| if f[c].is_finite() { f[c] as f64 } else { 0.0 })
                });
                fft.add_power(part, window, &mut p);
            }
            // A full-scale sine reads 0 dB in either.
            let scale = 8.0 / (n as f64).powi(2);
            p.iter_mut().for_each(|p| *p *= scale);
            p
        });
        let read = |p: &[f64], y: usize| {
            let bin = FS / 2.0 / (p.len() - 1) as f64;
            let (lo, hi) = (hz_of(y as f64 + 1.0) / bin, hz_of(y as f64) / bin);
            let inside = lo.ceil() as usize..(hi.floor() as usize + 1).min(p.len());
            let at = |i: usize| p[i.min(p.len() - 1)].max(1e-14).log10() * 10.0;
            if inside.is_empty() {
                let (mid, i) = ((lo + hi) / 2.0, ((lo + hi) / 2.0) as usize);
                at(i) + (at(i + 1) - at(i)) * (mid - i as f64)
            } else {
                inside.map(at).fold(f64::MIN, f64::max)
            }
        };
        for y in 0..TALL {
            let blend = ((hz_of(y as f64) / 400.0).log2() / 1.5 + 0.5).clamp(0.0, 1.0);
            let a = if blend < 1.0 { read(&long, y) } else { 0.0 };
            let b = if blend > 0.0 { read(&short, y) } else { 0.0 };
            level[y * PLOT + x] = a * (1.0 - blend) + b * blend;
        }
    }
    // The loudest thousandth may saturate, so that one bang does not darken everything else.
    let mut sorted = level.clone();
    let rank = sorted.len() * 999 / 1000;
    let top = (*sorted.select_nth_unstable_by(rank, f64::total_cmp).1 / 5.0).ceil() * 5.0;
    let top = top.max(-90.0);
    for (i, l) in level.iter().enumerate() {
        im.set(LEFT + i % PLOT, TOP + i / PLOT, heat((l - top) / RANGE_DB + 1.0));
    }
    for (hz, label) in [
        (20.0, "20"),
        (50.0, "50"),
        (100.0, "100"),
        (200.0, "200"),
        (500.0, "500"),
        (1000.0, "1K"),
        (2000.0, "2K"),
        (5000.0, "5K"),
        (10_000.0, "10K"),
        (20_000.0, "20K"),
    ] {
        let y = TOP + (y_of(hz) as usize).min(TALL - 1);
        (0..PLOT).step_by(2).for_each(|x| im.veil(LEFT + x, y));
        im.text_right(LEFT - 6, y.max(TOP + 7) - 7, label, DIM);
    }
    im.text(8, TOP + TALL - 40, "HZ", DIM);
    for y in 0..TALL {
        im.rect(LEFT + PLOT + 12, TOP + y, 14, 1, heat(1.0 - y as f64 / TALL as f64));
    }
    for i in 0..=4 {
        let y = TOP + (i * (TALL - 14)) / 4;
        im.text(LEFT + PLOT + 32, y, &format!("{:.0}", top - RANGE_DB * i as f64 / 4.0), DIM);
    }
    im.text(LEFT + PLOT + 12, 10, "DB", DIM);

    let sample = |x: usize| ((x as f64 + 0.5) / PLOT as f64 * count as f64) as usize;
    let mut strip = TOP + TALL + GAP;
    if let Some(t) = track {
        let peak = t.rpm.iter().fold(0f32, |m, r| m.max(*r)) as f64;
        im.rect(LEFT, strip, PLOT, STRIP, 0x0B0D11);
        im.text_right(LEFT - 6, strip, &format!("{peak:.0}"), DIM);
        im.text_right(LEFT - 6, strip + STRIP - 14, "0", DIM);
        im.text(LEFT + PLOT + 12, strip + STRIP / 2 - 7, "RPM", RPM);
        let y_rpm = |x: usize| {
            let rpm = t.rpm.get(sample(x)).copied().unwrap_or(0.0) as f64;
            (rpm, strip + ((1.0 - rpm / peak) * (STRIP - 2) as f64) as usize)
        };
        for x in 0..PLOT {
            let ((rpm, y), (_, before)) = (y_rpm(x), y_rpm(x.saturating_sub(1)));
            im.rect(LEFT + x, y.min(before), 1, y.abs_diff(before) + 2, RPM);
            let hz = rpm / 60.0 * firing.unwrap_or(0.0);
            if x % 8 < 3 && hz > 20.0 {
                im.rect(LEFT + x, TOP + y_of(hz) as usize, 1, 2, RPM);
            }
        }
        if let Some(order) = firing {
            im.text_right(LEFT + PLOT, 10, &format!("DOTTED: FIRING ORDER {order}"), RPM);
        }
        strip += STRIP + GAP;
    }

    let peak = frames.iter().flatten().fold(1e-6f32, |m, x| if x.is_finite() { m.max(x.abs()) } else { m });
    im.rect(LEFT, strip, PLOT, STRIP, 0x0B0D11);
    im.text(LEFT + PLOT + 12, strip + STRIP / 2 - 7, "WAVE", INK);
    im.text_right(LEFT - 6, strip, &format!("{peak:.2}"), DIM);
    im.text_right(LEFT - 6, strip + STRIP - 14, &format!("-{peak:.2}"), DIM);
    let y_wave = |v: f32| strip + ((0.5 - 0.5 * v / peak).clamp(0.0, 1.0) * (STRIP - 1) as f32) as usize;
    for x in 0..PLOT {
        let part = &frames[(x * count / PLOT).min(frames.len())..((x + 1) * count / PLOT + 1).min(frames.len())];
        let (lo, hi) = part.iter().map(|f| (f[0] + f[1]) * 0.5).filter(|v| v.is_finite()).fold(
            (f32::MAX, f32::MIN),
            |(lo, hi), v| (lo.min(v), hi.max(v)),
        );
        if lo <= hi {
            im.rect(LEFT + x, y_wave(hi), 1, y_wave(lo) - y_wave(hi) + 1, INK);
        }
    }

    let step = [0.05, 0.1, 0.2, 0.5, 1.0, 2.0, 5.0, 10.0, 20.0, 30.0, 60.0, 120.0, 300.0, 600.0, 1800.0]
        .into_iter()
        .find(|s| seconds / s <= 12.0)
        .unwrap_or(3600.0);
    for i in 0..=(seconds / step) as usize {
        let t = i as f64 * step;
        let x = LEFT + (t / seconds * (PLOT - 1) as f64) as usize;
        for y in (TOP..TOP + TALL).step_by(4) {
            im.veil(x, y);
        }
        im.rect(x, bottom - GAP + 2, 1, 8, DIM);
        let label = if step < 1.0 { format!("{t:.2}") } else { format!("{t:.0}") };
        im.text((x + 1).saturating_sub(label.len() * CHAR / 2), bottom - GAP + 14, &label, DIM);
    }
    im.text(LEFT + PLOT + 24, bottom - GAP + 14, "S", DIM);
    im
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Just enough of a decoder to check the encoder: one fixed-Huffman block.
    fn inflate(z: &[u8]) -> Vec<u8> {
        let mut pos = 16; // bits; skips the zlib header
        let mut bit = || {
            pos += 1;
            (z[(pos - 1) / 8] >> ((pos - 1) % 8) & 1) as usize
        };
        assert_eq!((bit(), bit(), bit()), (1, 1, 0));
        let mut out: Vec<u8> = Vec::new();
        const BASE: [usize; 29] = [
            3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59, 67, 83, 99, 115, 131, 163,
            195, 227, 258,
        ];
        loop {
            let mut code = (0..7).fold(0, |c, _| c << 1 | bit());
            let symbol = if code < 24 {
                256 + code
            } else {
                code = code << 1 | bit();
                match code {
                    0x30..0xC0 => code - 0x30,
                    0xC0..0xC8 => 280 + code - 0xC0,
                    _ => 144 + (code << 1 | bit()) - 0x190,
                }
            };
            match symbol {
                0..256 => out.push(symbol as u8),
                256 => break,
                _ => {
                    let s = symbol - 257;
                    let extra = if !(8..28).contains(&s) { 0 } else { s / 4 - 1 };
                    let length = BASE[s] + (0..extra).map(|i| bit() << i).sum::<usize>();
                    let s = (0..5).fold(0, |c, _| c << 1 | bit());
                    let extra = if s < 4 { 0 } else { s / 2 - 1 };
                    let base = if s < 4 { s + 1 } else { ((2 + s % 2) << extra) + 1 };
                    let distance = base + (0..extra).map(|i| bit() << i).sum::<usize>();
                    for _ in 0..length {
                        out.push(out[out.len() - distance]);
                    }
                }
            }
        }
        out
    }

    #[test]
    fn deflate_round_trips() {
        let mut rng = crate::dsp::Rng::new(5);
        let noise: Vec<u8> = (0..5000).map(|_| rng.next_u64() as u8).collect();
        let runs: Vec<u8> = (0..90_000).map(|i| ((i / 700) * (i % 13)) as u8).collect();
        let pattern: Vec<u8> = (0..50_000).map(|_| (rng.next_u64() % 3) as u8).collect();
        for data in [&[][..], &[7], &[9; 1000], &noise, &runs, &pattern] {
            let z = zlib(data);
            assert!(inflate(&z) == data, "{} bytes", data.len());
        }
        assert!(zlib(&runs).len() < 9000);
        assert_eq!(zlib(b"abc")[zlib(b"abc").len() - 4..], 0x024D_0127u32.to_be_bytes());
    }

    #[test]
    fn png_layout() {
        let png = encode_png(3, 2, &[0xFF0000, 0x00FF00, 0x0000FF, 1, 2, 3]);
        assert_eq!(&png[12..24], b"IHDR\0\0\0\x03\0\0\0\x02");
        // The IEND chunk has a well-known checksum.
        assert_eq!(png[png.len() - 4..], [0xAE, 0x42, 0x60, 0x82]);
    }

    #[test]
    fn spectrogram_survives_odd_input() {
        spectrogram("EMPTY", &[], None, None);
        spectrogram("SHORT", &[[f32::NAN, 0.0]; 10], Some(&Track::constant(1000.0, 10, 720.0)), Some(2.0));
    }
}
