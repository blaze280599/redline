//! REDLINE's own typeface: lettering as a pantograph engraver cuts it into instrument panels.
//!
//! A glyph is a set of centre lines drawn with a round tool, so weight is just the tool's diameter.
//! Each line is a list of `x,y[,r]` points: `r` rounds that corner. `z` closes the line, `|` starts another.
//! Units: capitals and digits are 14 high, lower case 10, descenders reach -4.4, the em is 20.

use std::collections::HashMap;

/// How to set text.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Type {
    /// Em size in pixels; capitals are 0.7 of it (plus the stroke).
    pub size: f32,
    /// Tool diameter in font units: 1.4 light, 2 regular, 2.7 bold.
    pub weight: f32,
    /// Extra letter spacing, em.
    pub track: f32,
}

impl Type {
    pub const fn new(size: f32, weight: f32) -> Type {
        Type { size, weight, track: 0.0 }
    }
    pub const fn tracked(self, track: f32) -> Type {
        Type { track, ..self }
    }
    /// Height of capitals and digits including the stroke, pixels.
    pub fn cap(&self) -> f32 {
        self.size * 0.7 + self.stroke()
    }
    fn stroke(&self) -> f32 {
        (self.weight * self.size / EM).max(0.95)
    }
}

const EM: f32 = 20.0;
const X_HEIGHT: f32 = 10.0;
const CAP: f32 = 14.0;
/// Side bearings: beside a stem, a bowl, a diagonal.
const S: f32 = 1.9;
const O: f32 = 1.5;
const D: f32 = 0.8;

/// (left bearing, width, right bearing, centre lines)
type Glyph = (f32, f32, f32, &'static str);

fn glyph(c: char) -> Glyph {
    match c {
        ' ' => (0.0, 5.6, 0.0, ""),
        'A' => (D, 10.4, D, "0,0 5.2,14 10.4,0|1.7,4.4 8.7,4.4"),
        'B' => (S, 9.0, O, "5,7.5 8.4,7.5,3.3 8.4,14,3.3 0,14 0,0 9,0,3.8 9,7.5,3.8 0,7.5"),
        'C' => (O, 9.0, 1.2, "9,10.4 9,14,4.6 0,14,4.6 0,0,4.6 9,0,4.6 9,3.6"),
        'D' => (S, 9.4, O, "0,0 0,14 9.4,14,5 9.4,0,5 z"),
        'E' => (S, 7.8, 1.2, "7.8,14 0,14 0,0 7.8,0|0,7.3 6.8,7.3"),
        'F' => (S, 7.6, 0.9, "7.6,14 0,14 0,0|0,6.9 6.6,6.9"),
        'G' => (O, 9.2, 1.7, "9,10.6 9,14,4.6 0,14,4.6 0,0,4.6 9.2,0,4.6 9.2,6.6 5.4,6.6"),
        'H' => (S, 9.2, S, "0,0 0,14|9.2,0 9.2,14|0,7.2 9.2,7.2"),
        'I' => (S, 0.0, S, "0,0 0,14"),
        'J' => (1.1, 6.8, S, "6.8,14 6.8,0,3.6 0,0,3.6 0,3.2"),
        'K' => (S, 9.0, 0.7, "0,0 0,14|8.5,14 0,5.1|3.3,8.5 9,0"),
        'L' => (S, 7.2, 0.9, "0,14 0,0 7.2,0"),
        'M' => (S, 11.2, S, "0,0 0,14 5.6,4.2 11.2,14 11.2,0"),
        'N' => (S, 9.4, S, "0,0 0,14 9.4,0 9.4,14"),
        'O' => (O, 9.8, O, "0,0,4.9 0,14,4.9 9.8,14,4.9 9.8,0,4.9 z"),
        'P' => (S, 8.8, 1.1, "0,0 0,14 8.8,14,3.9 8.8,6.2,3.9 0,6.2"),
        'Q' => (O, 9.8, O, "0,0,4.9 0,14,4.9 9.8,14,4.9 9.8,0,4.9 z|5.8,3.6 10,-1.2"),
        'R' => (S, 9.0, 1.0, "0,0 0,14 8.8,14,3.8 8.8,6.4,3.8 0,6.4|4.8,6.4 9,0"),
        'S' => (1.3, 8.8, 1.3, "8.5,11 8.5,14,4.3 0.3,14,4.3 0.3,7.3,3.5 8.8,7.3,3.5 8.8,0,4.4 0,0,4.4 0,3.1"),
        'T' => (D, 9.6, D, "0,14 9.6,14|4.8,14 4.8,0"),
        'U' => (1.8, 9.2, 1.8, "0,14 0,0,4.6 9.2,0,4.6 9.2,14"),
        'V' => (D, 10.2, D, "0,14 5.1,0 10.2,14"),
        'W' => (D, 15.2, D, "0,14 3.7,0 7.6,12.4 11.5,0 15.2,14"),
        'X' => (D, 9.6, D, "0,14 9.6,0|9.6,14 0,0"),
        'Y' => (0.7, 9.8, 0.7, "0,14 4.9,6.4 9.8,14|4.9,6.4 4.9,0"),
        'Z' => (1.2, 8.8, 1.2, "0,14 8.8,14 0,0 8.8,0"),

        'a' => (1.3, 7.4, 1.7, "0.5,7.7 0.5,10,3.4 7.4,10,3.5 7.4,0|7.4,5.9 0,5.9,2.9 0,0,2.9 7.4,0,3.4 7.4,3.4"),
        'b' => (1.7, 7.8, 1.4, "0,14 0,0|0,5 0,10,3.9 7.8,10,3.9 7.8,0,3.9 0,0,3.9 0,5"),
        'c' => (1.4, 7.1, 1.0, "7.1,7.5 7.1,10,3.7 0,10,3.7 0,0,3.7 7.1,0,3.7 7.1,2.5"),
        'd' => (1.4, 7.8, 1.7, "7.8,14 7.8,0|7.8,5 7.8,10,3.9 0,10,3.9 0,0,3.9 7.8,0,3.9 7.8,5"),
        'e' => (1.4, 7.8, 1.2, "0,5.1 7.8,5.1 7.8,10,3.9 0,10,3.9 0,0,3.9 7.5,0,3.9 7.5,2.2"),
        'f' => (0.8, 5.0, 0.6, "5,14 1.8,14,3 1.8,0|0,10 4.7,10"),
        'g' => (1.4, 7.8, 1.7, "7.8,5 7.8,10,3.9 0,10,3.9 0,0,3.9 7.8,0,3.9 7.8,5|7.8,10 7.8,-4.4,3.7 0.6,-4.4,3.7 0.6,-2.9"),
        'h' => (1.7, 7.4, 1.6, "0,14 0,0|0,5.4 0,10,3.7 7.4,10,3.7 7.4,0"),
        'i' => (1.7, 0.0, 1.7, "0,10 0,0|0,13.7 0,14"),
        'j' => (0.9, 2.2, 1.7, "2.2,10 2.2,-4.4,2.6 -0.3,-4.4|2.2,13.7 2.2,14"),
        'k' => (1.7, 7.2, 0.6, "0,14 0,0|6.8,10 0,3.6|2.7,6.2 7.2,0"),
        'l' => (1.7, 2.3, 0.7, "0,14 0,0,2.3 2.3,0"),
        'm' => (1.7, 12.4, 1.6, "0,10 0,0|0,5.8 0,10,3.2 6.2,10,3.2 6.2,0|6.2,5.8 6.2,10,3.2 12.4,10,3.2 12.4,0"),
        'n' => (1.7, 7.4, 1.6, "0,10 0,0|0,5.4 0,10,3.7 7.4,10,3.7 7.4,0"),
        'o' => (1.4, 7.8, 1.4, "0,0,3.9 0,10,3.9 7.8,10,3.9 7.8,0,3.9 z"),
        'p' => (1.7, 7.8, 1.4, "0,10 0,-4.4|0,5 0,10,3.9 7.8,10,3.9 7.8,0,3.9 0,0,3.9 0,5"),
        'q' => (1.4, 7.8, 1.7, "7.8,10 7.8,-4.4|7.8,5 7.8,10,3.9 0,10,3.9 0,0,3.9 7.8,0,3.9 7.8,5"),
        'r' => (1.7, 4.4, 0.7, "0,10 0,0|0,5.4 0,10,3.7 4.4,10"),
        's' => (1.2, 6.8, 1.1, "6.5,8 6.5,10,3 0.2,10,3 0.2,5.2,2.5 6.8,5.2,2.5 6.8,0,3 0,0,3 0,2.1"),
        't' => (0.8, 4.9, 0.8, "1.8,13.2 1.8,0,2.8 4.9,0|0,10 4.7,10"),
        'u' => (1.6, 7.4, 1.7, "0,10 0,0,3.7 7.4,0,3.7 7.4,4.6|7.4,10 7.4,0"),
        'v' => (0.7, 7.8, 0.7, "0,10 3.9,0 7.8,10"),
        'w' => (0.7, 12.4, 0.7, "0,10 3,0 6.2,9 9.4,0 12.4,10"),
        'x' => (0.7, 7.4, 0.7, "0,10 7.4,0|7.4,10 0,0"),
        'y' => (0.7, 7.8, 0.7, "0,10 3.95,0|7.8,10 2.6,-4.4,1.8 0.3,-4.4"),
        'z' => (1.0, 6.8, 1.0, "0,10 6.8,10 0,0 6.8,0"),

        // Digits share one advance (11.8) so that readouts do not jitter.
        '0' => (1.6, 8.6, 1.6, "0,0,4.3 0,14,4.3 8.6,14,4.3 8.6,0,4.3 z"),
        '1' => (1.6, 8.6, 1.6, "1.4,10.8 5,14 5,0"),
        '2' => (1.6, 8.6, 1.6, "0.2,10.7 0.2,14,4.1 8.3,14,4.1 8.3,7.6,3.6 0,0 8.6,0"),
        '3' => (1.6, 8.6, 1.6, "0.3,11.2 0.3,14,4 8.1,14,4 8.1,7.5,3.3 3.4,7.5|5,7.5 8.6,7.5,3.8 8.6,0,4.1 0,0,4.1 0,2.9"),
        '4' => (1.4, 9.0, 1.4, "6.5,0 6.5,14 0,3.8 9,3.8"),
        '5' => (1.6, 8.6, 1.6, "7.9,14 1,14 0.4,8.6 8.6,8.6,4.3 8.6,0,4.3 0,0,4.3 0,2.8"),
        '6' => (1.6, 8.6, 1.6, "8,11.4 8,14,4 0,14,4.4 0,0,4.3 8.6,0,4.3 8.6,8.5,4.1 0,8.5,4.2 0,4.2"),
        '7' => (1.6, 8.6, 1.6, "0,14 8.6,14 3,0"),
        '8' => (1.6, 8.6, 1.6, "0.6,7.5,3.2 0.6,14,3.4 8,14,3.4 8,7.5,3.2 z|0,0,3.8 0,7.5,3.7 8.6,7.5,3.7 8.6,0,3.8 z"),
        '9' => (1.6, 8.6, 1.6, "0.6,2.6 0.6,0,4 8.6,0,4.4 8.6,14,4.3 0,14,4.3 0,5.5,4.1 8.6,5.5,4.2 8.6,9.8"),

        '.' => (1.5, 0.0, 1.5, "0,0 0,0.3"),
        ',' => (1.5, 0.6, 1.4, "0.6,0.3 0,-2.4"),
        ':' => (1.7, 0.0, 1.7, "0,0 0,0.3|0,8 0,8.3"),
        ';' => (1.7, 0.6, 1.5, "0.6,0.3 0,-2.4|0.6,8 0.6,8.3"),
        '!' => (1.8, 0.0, 1.8, "0,14 0,4.6|0,0 0,0.3"),
        '?' => (1.3, 7.8, 1.2, "0,11 0,14,3.9 7.8,14,3.9 7.8,7.4,3.4 3.7,7.4,2.6 3.7,4.4|3.7,0 3.7,0.3"),
        '\'' => (1.5, 0.0, 1.5, "0,14 0,10.6"),
        '"' => (1.5, 3.0, 1.5, "0,14 0,10.6|3,14 3,10.6"),
        '(' => (1.6, 3.2, 0.9, "3.2,16 0,12.4,3.6 0,1.2,3.6 3.2,-2.4"),
        ')' => (0.9, 3.2, 1.6, "0,16 3.2,12.4,3.6 3.2,1.2,3.6 0,-2.4"),
        '[' => (1.8, 3.0, 1.0, "3,16 0,16 0,-2.4 3,-2.4"),
        ']' => (1.0, 3.0, 1.8, "0,16 3,16 3,-2.4 0,-2.4"),
        '{' => (1.0, 4.2, 1.0, "4.2,16 1.8,16,1.8 1.8,6.8,1.6 0,6.8|0,6.8 1.8,6.8,1.6 1.8,-2.4,1.8 4.2,-2.4"),
        '}' => (1.0, 4.2, 1.0, "0,16 2.4,16,1.8 2.4,6.8,1.6 4.2,6.8|4.2,6.8 2.4,6.8,1.6 2.4,-2.4,1.8 0,-2.4"),
        '/' => (0.8, 6.0, 0.8, "0,-1.6 6,15.4"),
        '\\' => (0.8, 6.0, 0.8, "0,15.4 6,-1.6"),
        '|' => (1.8, 0.0, 1.8, "0,16 0,-3"),
        '+' => (1.6, 8.6, 1.6, "0,6.6 8.6,6.6|4.3,10.9 4.3,2.3"),
        '-' => (1.6, 5.4, 1.6, "0,6.2 5.4,6.2"),
        '\u{2212}' => (1.6, 8.6, 1.6, "0.4,6.6 8.2,6.6"),
        '=' => (1.6, 8.6, 1.6, "0,8.7 8.6,8.7|0,4.5 8.6,4.5"),
        '_' => (0.4, 9.0, 0.4, "0,-2.4 9,-2.4"),
        '*' => (1.2, 6.4, 1.2, "3.2,14 3.2,6.8|0,12.2 6.4,8.6|6.4,12.2 0,8.6"),
        '#' => (1.2, 9.4, 1.2, "3.3,14 1.7,0|7.7,14 6.1,0|0.6,9.6 9.4,9.6|0,4.4 8.8,4.4"),
        '%' => (1.3, 13.0, 1.3, "0,8.6,2.3 0,14,2.3 4.7,14,2.3 4.7,8.6,2.3 z|8.3,0,2.3 8.3,5.4,2.3 13,5.4,2.3 13,0,2.3 z|10.6,14 2.4,0"),
        '&' => (1.4, 10.0, 0.9, "10,0 1.4,10.2,1.6 1.4,14,3 7,14,3 7,9,2.6 0,6,2.6 0,0,3.8 8.8,0,4.4 9.4,6"),
        '@' => (1.5, 12.6, 1.5, "9,9.4 9,3.4,1.6 12.6,3.4,2 12.6,14,5.4 0,14,5.4 0,-1.8,5.4 10,-1.8|9,6.4 9,9.4,2.6 3.8,9.4,2.6 3.8,3.4,2.6 9,3.4,2.6 9,6.4"),
        '$' => (1.3, 8.8, 1.3, "8.5,10.6 8.5,13,3.8 0.3,13,3.8 0.3,7.2,3.1 8.8,7.2,3.1 8.8,1,3.9 0,1,3.9 0,3.4|4.4,15.6 4.4,-1.6"),
        '<' => (1.4, 7.4, 1.4, "7.4,11 0,6.6 7.4,2.2"),
        '>' => (1.4, 7.4, 1.4, "0,11 7.4,6.6 0,2.2"),
        '^' => (1.2, 7.0, 1.2, "0,9.4 3.5,14 7,9.4"),
        '`' => (1.4, 2.2, 1.4, "0,14 2.2,11.4"),
        '~' => (1.4, 8.6, 1.4, "0,5.6 0,8.2,2 4.3,8.2,2 4.3,5,2 8.6,5,2 8.6,7.6"),
        '\u{b0}' => (1.2, 4.6, 1.2, "0,9.4,2.3 0,14,2.3 4.6,14,2.3 4.6,9.4,2.3 z"),
        '\u{b7}' => (1.8, 0.0, 1.8, "0,6.4 0,6.7"),
        '\u{d7}' => (1.4, 7.0, 1.4, "0,3.1 7,10.1|7,3.1 0,10.1"),
        '\u{2190}' => (1.4, 11.0, 1.4, "11,6.6 0,6.6|4.4,11 0,6.6 4.4,2.2"),
        '\u{2192}' => (1.4, 11.0, 1.4, "0,6.6 11,6.6|6.6,11 11,6.6 6.6,2.2"),
        '\u{2191}' => (1.4, 8.8, 1.4, "4.4,0 4.4,13.4|0,9 4.4,13.4 8.8,9"),
        '\u{2193}' => (1.4, 8.8, 1.4, "4.4,14 4.4,0.6|0,5 4.4,0.6 8.8,5"),
        _ => (1.6, 7.0, 1.6, "0,0 0,14 7,14 7,0 z"),
    }
}

/// Pen movement for one character, pixels.
pub fn advance(c: char, t: Type) -> f32 {
    let (l, w, r, _) = glyph(c);
    // Heavier strokes need a little more air.
    let fat = if c == ' ' { 0.0 } else { (t.weight - 2.0) * 0.7 };
    // And small sizes are set looser.
    let small = 0.25 + ((18.0 - t.size) * 0.1).clamp(0.0, 0.7);
    (l + w + r + fat + small) * t.size / EM + t.track * t.size
}

/// Width of a line of text, pixels.
pub fn width(s: &str, t: Type) -> f32 {
    (s.chars().map(|c| advance(c, t)).sum::<f32>() - t.track * t.size).max(0.0)
}

/// `s`, or as much of it as fits in `max` pixels followed by dots.
pub fn elide(s: &str, t: Type, max: f32) -> String {
    if width(s, t) <= max {
        return s.to_string();
    }
    let room = max - width("...", t);
    let mut used = 0.0;
    let kept: String = s
        .chars()
        .take_while(|c| {
            used += advance(*c, t);
            used <= room
        })
        .collect();
    format!("{}...", kept.trim_end())
}

/// Coverage bitmap of one glyph.
#[derive(Default)]
pub struct Bitmap {
    pub width: usize,
    /// Column of the bitmap's left edge relative to the pen.
    pub left: i32,
    /// Rows from the bitmap's top to the baseline.
    pub top: i32,
    pub cover: Vec<u8>,
}

/// Rendered glyphs by character, size, weight and quarter-pixel offset.
#[derive(Default)]
pub struct Cache(HashMap<(char, u32, u32, u8), Bitmap>);

impl Cache {
    pub fn get(&mut self, c: char, t: Type, sub: u8) -> &Bitmap {
        // Resizing a window by hand would otherwise collect every size on the way.
        if self.0.len() > 6000 {
            self.0.clear();
        }
        self.0.entry((c, t.size.to_bits(), t.weight.to_bits(), sub)).or_insert_with(|| render(c, t, sub))
    }
}

fn render(c: char, t: Type, sub: u8) -> Bitmap {
    let (bearing, _, _, lines) = glyph(c);
    let scale = t.size / EM;
    let stroke = t.stroke();
    // Small sizes: put the baseline, x-height and cap height on whole pixels, or horizontals turn to mush.
    let fit = |v: f32| if t.size < 40.0 { (v * scale).round() } else { v * scale };
    let (mid, cap) = (fit(X_HEIGHT), fit(CAP));
    let place = |x: f32, y: f32| {
        let y = if y <= 0.0 {
            y * scale
        } else if y <= X_HEIGHT {
            y / X_HEIGHT * mid
        } else {
            mid + (y - X_HEIGHT) / (CAP - X_HEIGHT) * (cap - mid)
        };
        let fat = (t.weight - 2.0) * 0.35;
        ((x + bearing + fat) * scale + sub as f32 * 0.25, y + stroke * 0.5)
    };
    let mut segments = Vec::new();
    for line in lines.split('|').filter(|l| !l.is_empty()) {
        let pts: Vec<(f32, f32)> = flatten(line).into_iter().map(|(x, y)| place(x, y)).collect();
        segments.extend(pts.windows(2).map(|p| (p[0], p[1])));
    }
    if segments.is_empty() {
        return Bitmap::default();
    }
    let reach = stroke * 0.5 + 0.5;
    let mut b = (f32::MAX, f32::MAX, f32::MIN, f32::MIN);
    for p in segments.iter().flat_map(|(p, q)| [p, q]) {
        b = (b.0.min(p.0), b.1.min(p.1), b.2.max(p.0), b.3.max(p.1));
    }
    let (left, right) = ((b.0 - reach).floor() as i32, (b.2 + reach).ceil() as i32);
    let (bottom, top) = ((b.1 - reach).floor() as i32, (b.3 + reach).ceil() as i32);
    let (w, h) = ((right - left) as usize, (top - bottom) as usize);
    let mut near = vec![f32::MAX; w * h];
    for ((ax, ay), (bx, by)) in segments {
        let (dx, dy) = (bx - ax, by - ay);
        let inv = 1.0 / (dx * dx + dy * dy).max(1e-9);
        let span = |lo: f32, hi: f32, from: i32, n: usize| {
            let a = ((lo - reach).floor() as i32 - from).clamp(0, n as i32) as usize;
            let b = ((hi + reach).ceil() as i32 - from).clamp(0, n as i32) as usize;
            a..b
        };
        for row in span(-(ay.max(by)), -(ay.min(by)), -top, h) {
            let y = (top - row as i32) as f32 - 0.5 - ay;
            for col in span(ax.min(bx), ax.max(bx), left, w) {
                let x = (left + col as i32) as f32 + 0.5 - ax;
                let u = ((x * dx + y * dy) * inv).clamp(0.0, 1.0);
                let d = (x - u * dx).hypot(y - u * dy);
                let cell = &mut near[row * w + col];
                *cell = cell.min(d);
            }
        }
    }
    let cover = near.iter().map(|d| ((reach - d).clamp(0.0, 1.0) * 255.0) as u8).collect();
    Bitmap { width: w, left, top, cover }
}

/// Turn one centre line into points, rounding its corners.
fn flatten(line: &str) -> Vec<(f32, f32)> {
    let mut pts: Vec<(f32, f32, f32)> = Vec::new();
    let mut closed = false;
    for word in line.split(' ') {
        if word == "z" {
            closed = true;
            continue;
        }
        let mut n = word.split(',').map(|v| v.parse::<f32>().expect("glyph data"));
        let x = n.next().expect("x");
        let y = n.next().expect("y");
        pts.push((x, y, n.next().unwrap_or(0.0)));
    }
    let n = pts.len();
    let mut out = Vec::new();
    for i in 0..n {
        let (x, y, r) = pts[i];
        if r == 0.0 || (!closed && (i == 0 || i == n - 1)) {
            out.push((x, y));
            continue;
        }
        // Step back from the corner along both sides, at most halfway (or all the way to a free end).
        let toward = |j: usize| {
            let (dx, dy) = (pts[j].0 - x, pts[j].1 - y);
            let len = dx.hypot(dy);
            let shared = closed || (j != 0 && j != n - 1);
            let room = if shared && pts[j].2 > 0.0 { len * r / (r + pts[j].2) } else { len };
            let step = r.min(room) / len;
            (x + dx * step, y + dy * step)
        };
        let (a, b) = (toward((i + n - 1) % n), toward((i + 1) % n));
        // A shade squarer than a circle.
        const K: f32 = 0.59;
        let (c, d) = ((a.0 + (x - a.0) * K, a.1 + (y - a.1) * K), (b.0 + (x - b.0) * K, b.1 + (y - b.1) * K));
        for k in 0..=12 {
            let t = k as f32 / 12.0;
            let u = 1.0 - t;
            let w = (u * u * u, 3.0 * u * u * t, 3.0 * u * t * t, t * t * t);
            out.push((
                a.0 * w.0 + c.0 * w.1 + d.0 * w.2 + b.0 * w.3,
                a.1 * w.0 + c.1 * w.1 + d.1 * w.2 + b.1 * w.3,
            ));
        }
    }
    if closed {
        out.push(out[0]);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_printable_character_has_a_glyph() {
        let missing = glyph('\u{1}').3;
        for c in (32u8..127).map(char::from).chain("\u{b0}\u{b7}\u{d7}\u{2190}\u{2191}\u{2192}\u{2193}".chars()) {
            assert!(glyph(c).3 != missing, "{c:?}");
            for size in [7.0, 13.0, 90.0] {
                let b = render(c, Type::new(size, 2.0), 3);
                assert!(c == ' ' || b.cover.iter().any(|v| *v > 110), "{c:?} at {size} is blank");
            }
        }
    }

    #[test]
    fn digits_are_tabular() {
        let t = Type::new(20.0, 2.0);
        for c in '1'..='9' {
            assert!((advance(c, t) - advance('0', t)).abs() < 1e-4, "{c}");
        }
    }

    #[test]
    fn elide_fits() {
        let t = Type::new(13.0, 2.0);
        for max in [20.0, 60.0, 100.0] {
            assert!(width(&elide("Inline six with a long name", t, max), t) <= max.max(width("...", t)) + 1e-3);
        }
        assert_eq!(elide("Six", t, 100.0), "Six");
    }
}
