//! Microphones, the space around them, and loudness. Sources arrive at `SR`; the microphones mix
//! them there, the mix is decimated to `RATE`, and reverb, levelling and limiting run at `RATE`.

use crate::dsp::{Biquad, OnePole, smooth01};
use crate::spec::{Cycle, EngineSpec, Family, Load};
use crate::types::*;
use crate::{DT, OVERSAMPLE, RATE, SR};
use std::f64::consts::PI;

const OUT: f64 = RATE as f64;
/// Speed of sound, m/s.
const SOUND: f64 = 343.0;
/// Simulation steps per metre of air.
const PER_M: f64 = SR / SOUND;

/// Seconds to fade from one microphone to another.
const MIC_FADE: f64 = 0.07;

/// Hostile input must not get into any filter state: they would ring with it forever.
#[inline]
fn clean(x: f64) -> f64 {
    if x.is_finite() { x.clamp(-64.0, 64.0) } else { 0.0 }
}

/// Delay line with whole-step taps and cubic fractional reads.
struct Line {
    buf: Vec<f32>,
    mask: usize,
    w: usize,
}

impl Line {
    fn new(len: usize) -> Line {
        let n = len.next_power_of_two();
        Line { buf: vec![0.0; n], mask: n - 1, w: 0 }
    }
    #[inline]
    fn push(&mut self, x: f64) {
        self.w = self.w.wrapping_add(1);
        self.buf[self.w & self.mask] = x as f32;
    }
    /// The sample pushed `d` steps ago; 0 is the latest.
    #[inline]
    fn tap(&self, d: usize) -> f64 {
        self.buf[self.w.wrapping_sub(d) & self.mask] as f64
    }
    /// Catmull-Rom between taps, for delays that move. `d` >= 1.
    #[inline]
    fn read(&self, d: f64) -> f64 {
        let d = d.clamp(1.0, (self.mask - 3) as f64);
        let i = d as usize;
        let f = d - i as f64;
        let (a, b, c, e) = (self.tap(i - 1), self.tap(i), self.tap(i + 1), self.tap(i + 2));
        let k1 = 0.5 * (c - a);
        let k2 = a - 2.5 * b + 2.0 * c - 0.5 * e;
        let k3 = 0.5 * (e - a) + 1.5 * (b - c);
        b + f * (k1 + f * (k2 + f * k3))
    }
}

/// The sources of one step, cleaned and grouped by where they are on the car.
#[derive(Clone, Copy, Default)]
struct Sources {
    ex: [f64; 2],
    intake: f64,
    /// Turbo, blower, dump valve
    whine: f64,
    /// Engine clatter and gearbox
    mech: f64,
    prop: f64,
    road: f64,
}

/// Dry left and right, and what the microphone hears of the surroundings.
type Bus = [f64; 3];

/// Histories shared by all microphones. Always written, so switching never replays stale sound.
struct Lines {
    ex: [Line; 2],
    bay: Line,
    /// Long lines for the pass-by: everything at the nose, everything at the tail.
    front: Line,
    rear: Line,
}

impl Lines {
    fn push(&mut self, s: &Sources) {
        self.ex[0].push(s.ex[0]);
        self.ex[1].push(s.ex[1]);
        self.bay.push(s.intake + s.whine + 0.6 * s.mech);
        let both = 0.5 * (s.prop + s.road);
        self.front.push(1.1 * s.intake + 1.2 * s.whine + 0.8 * s.mech + both);
        self.rear.push(std::f64::consts::FRAC_1_SQRT_2 * (s.ex[0] + s.ex[1]) + both);
    }
}

// ---- microphones ----------------------------------------------------------------------------

/// Three metres behind the tips, 1.4 m up, over tarmac.
struct Outside {
    ground: [OnePole; 2],
    walls: [OnePole; 2],
    nose: OnePole,
}

impl Outside {
    fn new() -> Outside {
        Outside {
            ground: [OnePole::new(4500.0), OnePole::new(4500.0)],
            walls: [OnePole::new(2600.0), OnePole::new(2600.0)],
            nose: OnePole::new(6500.0),
        }
    }
    fn mix(&mut self, s: &Sources, l: &Lines) -> Bus {
        // The bounce off the ground travels 0.28 m further; the two tips differ slightly.
        let ground = [self.ground[0].lp(l.ex[0].tap(78)), self.ground[1].lp(l.ex[1].tap(87))];
        // Kerb, wall and parked cars, kept faint: echoes of a note that is rising fast blur it.
        // Each side hears mostly the other bank's.
        let walls = [
            0.038 * l.ex[1].tap(1630) + 0.025 * l.ex[0].tap(3251) + 0.018 * l.ex[1].tap(4993),
            0.035 * l.ex[0].tap(1889) + 0.028 * l.ex[1].tap(2897) + 0.015 * l.ex[0].tap(5449),
        ];
        // Intake, blower and gearbox reach over the car, 4.5 m further away.
        let nose = 0.65 * self.nose.lp(l.bay.tap((4.5 * PER_M) as usize));
        let both = nose + s.prop + 0.8 * s.road;
        let side = |i: usize, w: f64| s.ex[i] + 0.12 * s.ex[1 - i] + 0.42 * ground[i] + w + both;
        let (left, right) = (side(0, self.walls[0].lp(walls[0])), side(1, self.walls[1].lp(walls[1])));
        [left, right, 0.03 * (s.ex[0] + s.ex[1] + nose + s.prop)]
    }
}

/// Under the bonnet, a hand's width from the airbox.
struct EngineBay {
    exhaust: [OnePole; 2],
    box_ring: [Biquad; 2],
    /// A microphone this close to a trumpet hears the edge of the honk that distance rounds off.
    bite: Biquad,
    tyre: OnePole,
}

impl EngineBay {
    fn new() -> EngineBay {
        EngineBay {
            exhaust: [OnePole::new(600.0), OnePole::new(2400.0)],
            box_ring: [Biquad::peak(390.0, 1.1, 2.0, SR), Biquad::peak(450.0, 1.1, 2.0, SR)],
            bite: Biquad::peak(1900.0, 0.5, 8.0, SR),
            tyre: OnePole::new(900.0),
        }
    }
    fn mix(&mut self, s: &Sources, l: &Lines) -> Bus {
        let ex = self.exhaust[0].lp(s.ex[0] + s.ex[1]);
        let ex = 0.42 * self.exhaust[1].lp(ex);
        let far = ex + 0.9 * s.prop + 0.4 * self.tyre.lp(s.road);
        // Bonnet and inner wings, 0.3 to 1.4 m of extra path.
        let intake = self.bite.run(s.intake);
        let left = 1.75 * intake + 1.35 * s.whine + 2.2 * s.mech
            + 0.55 * l.bay.tap(91) + 0.40 * l.bay.tap(263);
        let right = 1.45 * intake + 1.25 * s.whine + 2.8 * s.mech
            + 0.50 * l.bay.tap(151) + 0.36 * l.bay.tap(387);
        let left = self.box_ring[0].run(left) + far;
        let right = self.box_ring[1].run(right) + far;
        [left, right, 0.012 * (left + right)]
    }
}

/// The driver's ears: closed car, helmet, or cockpit, depending on the spec.
struct Cabin {
    exhaust: [Biquad; 2],
    /// Window seals and holes: a little of the exhaust arrives with its rasp intact.
    leak: f64,
    boom: [Biquad; 3],
    boom_gain: f64,
    intake: OnePole,
    whine: OnePole,
    block: OnePole,
    direct_mech: f64,
    prop: OnePole,
    road: OnePole,
    road_gain: f64,
    /// Share of the tyre and wind noise that comes in unfiltered.
    wind: f64,
}

impl Cabin {
    fn new(spec: &EngineSpec) -> Cabin {
        // Corner of the exhaust, boom modes and their level, intake corner, structure path, wind.
        let (ex_hz, modes, boom_gain, in_hz, direct_mech, road_gain, wind) = match spec.load {
            Load::Propeller { .. } => (900.0, [62.0, 104.0, 171.0], 0.5, 1800.0, 0.35, 1.0, 0.2),
            // A helmet: no room modes, just a hollow around 300-700 Hz, and the airbox under the chin.
            Load::Vehicle { .. } if spec.family == Family::Bike => {
                (1900.0, [310.0, 520.0, 780.0], 0.35, 3200.0, 0.6, 1.1, 0.9)
            }
            Load::Vehicle { mass, .. } => {
                // Light means race car: thin skins, no carpet. Heavy means a big, slow cab.
                let bare = smooth01((1500.0 - mass) / 900.0);
                let size = (mass / 1400.0).clamp(0.7, 3.0).powf(0.2);
                let modes = [46.0 / size, 79.0 / size, 128.0 / size];
                let hz = 520.0 + 700.0 * bare;
                (hz, modes, 1.3 - 0.5 * bare, 900.0 + 1500.0 * bare, 0.10 + 0.7 * bare, 1.7, 0.10 + 0.2 * bare)
            }
        };
        Cabin {
            exhaust: [Biquad::lowpass(ex_hz, 0.7, SR), Biquad::lowpass(ex_hz * 0.93, 0.7, SR)],
            leak: 0.10 + 0.12 * direct_mech,
            boom: modes.map(|hz| Biquad::bandpass(hz, 3.5, SR)),
            boom_gain,
            intake: OnePole::new(in_hz),
            whine: OnePole::new(in_hz * 1.8),
            block: OnePole::new(1300.0),
            direct_mech,
            prop: OnePole::new(1100.0),
            road: OnePole::new(420.0),
            road_gain,
            wind,
        }
    }
    fn mix(&mut self, s: &Sources, l: &Lines) -> Bus {
        let sum = s.ex[0] + s.ex[1];
        let [b0, b1, b2] = &mut self.boom;
        let (b0, b1, b2) = (b0.run(sum), b1.run(sum), b2.run(sum));
        // Structure-borne mechanical noise comes through the mounts, gear whine through the tunnel.
        let mech = 1.7 * self.block.lp(s.mech) + self.direct_mech * s.mech;
        let intake = 1.3 * self.intake.lp(s.intake) + 1.1 * self.whine.lp(s.whine);
        let outside = self.road_gain * self.road.lp(s.road) + self.wind * s.road + self.prop.lp(s.prop);
        let middle = mech + outside + self.boom_gain * (b0 + 0.6 * b1);
        // Windscreen and side glass: close, dull, different for each ear.
        let left = self.exhaust[0].run(s.ex[0] + 0.45 * s.ex[1]) + self.leak * s.ex[0]
            + middle + intake + self.boom_gain * 0.35 * b2 + 0.16 * l.ex[1].tap(211) * self.direct_mech;
        let right = self.exhaust[1].run(s.ex[1] + 0.45 * s.ex[0]) + self.leak * s.ex[1]
            + middle + 0.85 * intake - self.boom_gain * 0.35 * b2 + 0.16 * l.ex[0].tap(173) * self.direct_mech;
        [left, right, 0.01 * (left + right)]
    }
}

/// Steps between updates of the pass-by geometry.
const GEO: usize = 16;
/// Closest approach, m.
const KERB: f64 = 6.0;
/// Longest half-lap, m. With `LINE` this keeps the retarded path inside the delay lines.
const HALF_LAP: f64 = 240.0;
const LINE: usize = 1 << 17;

/// delay, ear offset, ground path, front gain, rear gain, left, right, front tone, rear tone, reverb
type Geometry = [f64; 10];

/// One lap: a car somewhere along the road, seen through the shared odometer history.
#[derive(Clone, Copy, Default)]
struct Lap {
    /// Position on the road = odometer + offset, m. 0 is abeam of the microphone.
    offset: f64,
    /// Travel time in steps.
    delay: f64,
    now: Geometry,
    inc: Geometry,
    /// [front, rear] x [left, right]
    air: [[f64; 2]; 2],
}

/// The car laps past a fixed microphone. Sound is heard from where the car *was* when it left, which
/// gives the exact moving-source Doppler shift for any speed profile.
struct Trackside {
    /// Total distance driven at each geometry update, m.
    odo: Vec<f64>,
    at: usize,
    travelled: f64,
    speed: f64,
    laps: [Lap; 2],
    /// 0..1, how far the new lap has faded in over the old one.
    fade: f64,
    parked: f64,
    tick: usize,
}

impl Trackside {
    fn new() -> Trackside {
        let mut t = Trackside {
            odo: vec![0.0; LINE / GEO],
            at: 0,
            travelled: 0.0,
            speed: 0.0,
            laps: [Lap::default(); 2],
            fade: 1.0,
            parked: 0.0,
            tick: 0,
        };
        t.relocate(0.0);
        t.fade = 1.0;
        t
    }

    fn odometer(&self, steps_ago: f64) -> f64 {
        let n = self.odo.len();
        let d = (steps_ago / GEO as f64).clamp(0.0, (n - 2) as f64);
        let i = d as usize;
        let a = self.odo[(self.at + n - i) % n];
        let b = self.odo[(self.at + n - i - 1) % n];
        a + (b - a) * (d - i as f64)
    }

    /// Start a new lap at `x`, crossfading from the current one.
    fn relocate(&mut self, x: f64) {
        self.laps[1] = self.laps[0];
        let mut lap = Lap { offset: x - self.travelled, delay: x.hypot(KERB) * PER_M, ..Default::default() };
        for _ in 0..40 {
            self.travel_time(&mut lap);
        }
        lap.now = self.geometry(&lap);
        self.laps[0] = lap;
        self.fade = 0.0;
    }

    /// One fixed-point step towards delay = distance(when emitted) / c. The error shrinks by the
    /// Mach number each time.
    fn travel_time(&self, lap: &mut Lap) {
        let x = self.odometer(lap.delay) + lap.offset;
        lap.delay = (x.hypot(KERB) * PER_M).min((LINE - 256) as f64);
    }

    fn geometry(&self, lap: &Lap) -> Geometry {
        let x = self.odometer(lap.delay) + lap.offset;
        let r = x.hypot(KERB);
        // -1 coming towards us, +1 going away.
        let c = x / r;
        let pan = 0.25 * PI * (1.0 + 0.8 * c);
        // Humid summer air takes about 7 dB per 100 m at 8 kHz.
        let clear = 19_000.0 / (1.0 + r / 75.0);
        let tone = |hz: f64| crate::dsp::pole(hz);
        [
            lap.delay,
            0.00022 * SR * c,
            // Tips and nose 0.45 m up, microphone at 1.5 m.
            2.0 * 0.45 * 1.5 / r * PER_M,
            KERB / r * (0.66 - 0.34 * c),
            KERB / r * (0.66 + 0.34 * c),
            pan.cos() * std::f64::consts::SQRT_2,
            pan.sin() * std::f64::consts::SQRT_2,
            tone(clear * (0.75 - 0.25 * c)),
            tone(clear * (0.75 + 0.25 * c)),
            // Echoes from the surroundings die away more slowly than the direct sound.
            0.10 * (r / KERB).sqrt(),
        ]
    }

    fn update(&mut self, speed: f64) {
        self.speed += 0.02 * (speed - self.speed);
        self.travelled += self.speed * GEO as f64 * DT;
        self.at = (self.at + 1) % self.odo.len();
        self.odo[self.at] = self.travelled;

        self.fade = (self.fade + GEO as f64 * DT / 0.22).min(1.0);
        if self.fade >= 1.0 {
            let x = self.travelled + self.laps[0].offset;
            // Slow cars get a short lap, or the wait for the next pass would be minutes.
            let half = (3.1 * self.speed + 12.0).clamp(20.0, HALF_LAP);
            self.parked = if self.speed < 1.5 { self.parked + GEO as f64 * DT } else { 0.0 };
            if self.parked > 0.3 && x.abs() > 9.0 {
                self.relocate(-1.0);
            } else if x > half || x < -2.0 * half {
                self.relocate(-half);
            }
        }
        for i in 0..2 {
            if i == 1 && self.fade >= 1.0 {
                continue;
            }
            let mut lap = self.laps[i];
            self.travel_time(&mut lap);
            self.travel_time(&mut lap);
            let target = self.geometry(&lap);
            for ((inc, now), to) in lap.inc.iter_mut().zip(&lap.now).zip(&target) {
                *inc = (to - now) / GEO as f64;
            }
            self.laps[i] = lap;
        }
    }

    /// Runs whichever microphone is live, so the car keeps driving round.
    #[inline]
    fn advance(&mut self, speed: f64) {
        if self.tick == 0 {
            self.tick = GEO;
            self.update(speed);
        }
        self.tick -= 1;
        for lap in &mut self.laps {
            for (now, inc) in lap.now.iter_mut().zip(&lap.inc) {
                *now += inc;
            }
        }
    }

    fn hear(lap: &mut Lap, l: &Lines) -> Bus {
        let [delay, ear, ground, front, rear, left, right, tone_f, tone_r, send] = lap.now;
        let mut ears = [0.0; 2];
        for (i, y) in ears.iter_mut().enumerate() {
            // Coming from the left, the left ear is nearer.
            let d = delay + if i == 0 { ear } else { -ear };
            let f = l.front.read(d) + 0.45 * l.front.read(d + ground);
            let r = l.rear.read(d) + 0.45 * l.rear.read(d + ground);
            let [af, ar] = &mut lap.air;
            af[i] += tone_f * (f - af[i]);
            ar[i] += tone_r * (r - ar[i]);
            *y = front * af[i] + rear * ar[i];
        }
        [ears[0] * left, ears[1] * right, send * (ears[0] + ears[1])]
    }

    fn mix(&mut self, l: &Lines) -> Bus {
        let mut out = Trackside::hear(&mut self.laps[0], l);
        if self.fade < 1.0 {
            let old = Trackside::hear(&mut self.laps[1], l);
            let (s, c) = (0.5 * PI * self.fade).sin_cos();
            for (o, x) in out.iter_mut().zip(old) {
                *o = *o * s + x * c;
            }
        }
        out
    }
}

// ---- decimation -----------------------------------------------------------------------------

const TAPS: usize = 128;

/// Kaiser-windowed low-pass for the 2:1 step: flat to 18.5 kHz, below -80 dB from 23 kHz.
fn decimator_taps() -> [f32; TAPS] {
    let bessel = |x: f64| {
        let (mut sum, mut term) = (1.0, 1.0);
        for k in 1..40 {
            term *= (x / (2.0 * k as f64)).powi(2);
            sum += term;
        }
        sum
    };
    let (beta, cut) = (8.6, 20_700.0 / SR);
    let mid = (TAPS - 1) as f64 / 2.0;
    let raw: [f64; TAPS] = std::array::from_fn(|i| {
        let t = i as f64 - mid;
        let window = bessel(beta * (1.0 - (t / mid).powi(2)).max(0.0).sqrt()) / bessel(beta);
        (2.0 * PI * cut * t).sin() / (PI * t) * window
    });
    let sum: f64 = raw.iter().sum();
    raw.map(|x| (x / sum) as f32)
}

/// History kept twice, so the last `TAPS` samples are always contiguous.
struct Decimator {
    hist: [f32; 2 * TAPS],
    at: usize,
}

impl Decimator {
    fn new() -> Decimator {
        Decimator { hist: [0.0; 2 * TAPS], at: 0 }
    }
    #[inline]
    fn push(&mut self, x: f64) {
        self.hist[self.at] = x as f32;
        self.hist[self.at + TAPS] = x as f32;
        self.at = (self.at + 1) % TAPS;
    }
    /// The filter is symmetric, so running it forwards over the history is the convolution.
    fn out(&self, taps: &[f32; TAPS]) -> f64 {
        let past = &self.hist[self.at..self.at + TAPS];
        let mut acc = [0.0f32; 8];
        for (x, h) in past.as_chunks::<8>().0.iter().zip(taps.as_chunks::<8>().0) {
            for i in 0..8 {
                acc[i] += x[i] * h[i];
            }
        }
        acc.iter().sum::<f32>() as f64
    }
}

// ---- reverb ---------------------------------------------------------------------------------

/// Four-line feedback delay network behind two diffusers: the sound of being somewhere outdoors.
struct Reverb {
    diffuse: [Line; 2],
    lines: [Line; 4],
    damp: [f64; 4],
    gain: [f64; 4],
}

impl Reverb {
    /// Samples at RATE; mutually prime so the echoes never line up.
    const LEN: [usize; 4] = [1123, 1429, 1811, 2221];
    const DIFFUSE: [usize; 2] = [149, 383];
    /// Time to fall by 60 dB, s.
    const RT60: f64 = 0.65;

    fn new() -> Reverb {
        Reverb {
            diffuse: Self::DIFFUSE.map(Line::new),
            lines: Self::LEN.map(Line::new),
            damp: [0.0; 4],
            gain: Self::LEN.map(|n| 10f64.powf(-3.0 * n as f64 / OUT / Self::RT60)),
        }
    }
    fn run(&mut self, x: f64) -> [f64; 2] {
        let mut x = x;
        for (line, n) in self.diffuse.iter_mut().zip(Self::DIFFUSE) {
            let old = line.tap(n - 1);
            let v = x - 0.6 * old;
            line.push(v);
            x = old + 0.6 * v;
        }
        let mut s = [0.0; 4];
        for i in 0..4 {
            let raw = self.lines[i].tap(Self::LEN[i] - 1);
            // Leaves, grass and air eat the top end on every pass.
            self.damp[i] += 0.38 * (raw - self.damp[i]);
            s[i] = self.damp[i] * self.gain[i];
        }
        // Householder reflection: lossless, and every line feeds every other.
        let half = 0.5 * s.iter().sum::<f64>();
        for (i, line) in self.lines.iter_mut().enumerate() {
            line.push(s[i] - half + if i % 2 == 0 { x } else { -x });
        }
        [s[0] + s[1] - 0.4 * s[3], s[2] + s[3] - 0.4 * s[1]]
    }
}

// ---- tone -----------------------------------------------------------------------------------

/// How blunt the exhaust pulses still are when they reach the open air, 0 = shock fronts .. 1 = rounded.
/// A valve that opens slowly makes a slow rise; every metre of pipe steepens it by a share of its travel time.
fn bluntness(spec: &EngineSpec) -> f64 {
    let ex = &spec.exhaust;
    // Shortest way out from every node, by relaxation: the graphs are tiny.
    let mut out = vec![f64::INFINITY; ex.nodes];
    ex.tips.iter().for_each(|t| out[t.node] = 0.0);
    for _ in 0..ex.nodes {
        for p in &ex.pipes {
            out[p.a] = out[p.a].min(out[p.b] + p.len);
            out[p.b] = out[p.b].min(out[p.a] + p.len);
        }
    }
    let way = spec.cylinders.iter().map(|c| out[c.port]).fold(f64::INFINITY, f64::min);
    if !way.is_finite() || spec.cycle != Cycle::FourStroke {
        return 0.0; // nothing to go by, or ports that snap open
    }
    let opening_ms = 0.2 * (spec.cam.evc - spec.cam.evo) / (6.0 * 0.7 * spec.redline) * 1e3;
    let steepened_ms = 0.3 * way / 650.0 * 1e3;
    smooth01((opening_ms - steepened_ms) / 2.2)
}

/// What a recordist does at an exhaust: roll off the bass that only eats headroom, and lift the band
/// where the rasp is, the more so the duller the engine. Without it the firing frequency masks
/// everything else on ordinary speakers.
fn recordist(spec: &EngineSpec) -> [Biquad; 4] {
    [
        Biquad::highpass(32.0, 0.6, OUT),
        Biquad::peak(75.0, 0.55, -5.0, OUT),
        Biquad::peak(2700.0, 0.45, 9.0 + 5.0 * bluntness(spec), OUT),
        Biquad::peak(8500.0, 0.6, 3.5, OUT),
    ]
}

/// Spreads each firing pulse over a few milliseconds without touching the level of any harmonic: a chain of
/// first-order all-passes. A bare pulse train is all peaks, so it either rattles or keeps the limiter busy;
/// on the way through real air, off real ground, the phases never stay lined up like that.
struct Disperser {
    a: f64,
    z: [f64; SPREAD],
}

const SPREAD: usize = 6;

impl Disperser {
    fn new(hz: f64) -> Disperser {
        let t = (std::f64::consts::PI * hz / OUT).tan();
        Disperser { a: (t - 1.0) / (t + 1.0), z: [0.0; SPREAD] }
    }
    fn run(&mut self, x: f64) -> f64 {
        self.z.iter_mut().fold(x, |x, z| {
            let y = self.a * x + *z;
            *z = x - self.a * y;
            y
        })
    }
}

// ---- loudness -------------------------------------------------------------------------------

/// Output loudness when the dry mix is as loud as one full-throttle exhaust, LUFS-like dB.
const TARGET_DB: f64 = -14.5;
/// Pulse height the limiter can take without being heard, about 1 dB of gain reduction.
const TALLEST: f64 = 0.86;
/// Frames between gain updates.
const BLOCK: usize = 32;

/// Gentle level-dependent make-up gain. Slow to rise, and it follows K-weighted power rather than
/// peaks, so individual firing pulses pass through untouched. Where the pulses are so tall that the
/// limiter would have to flatten every one of them, it turns the whole engine down instead.
struct Leveller {
    /// Crude BS.1770 weighting: high-pass, then a treble shelf.
    hp: [Biquad; 2],
    shelf: [f64; 2],
    power: f64,
    fast: f64,
    slow_db: f64,
    /// Usual height of the pulses, following over many of them
    top: f64,
    block_top: f64,
    gain: f64,
    inc: f64,
    n: usize,
}

impl Leveller {
    fn new() -> Leveller {
        let hp = Biquad::highpass(38.0, 0.5, OUT);
        let mut l = Leveller {
            hp: [hp.clone(), hp],
            shelf: [0.0; 2],
            power: 0.0,
            fast: 0.0,
            slow_db: -20.0,
            top: 0.0,
            block_top: 0.0,
            gain: 0.0,
            inc: 0.0,
            n: 0,
        };
        l.gain = l.target();
        l
    }

    /// Linear gain for a dry mix at `db`. 36 dB of real dynamic range becomes 19 dB. Full throttle comes out
    /// about equally loud at any speed, from any engine and microphone; the range is kept for lifting off.
    fn curve(db: f64) -> f64 {
        const FULL: f64 = -7.0;
        const EVEN: f64 = 0.28;
        let out = if db < FULL { EVEN * FULL + 0.6 * (db - FULL) } else { EVEN * db };
        10f64.powf((TARGET_DB + (out - db).min(17.0)) / 20.0)
    }

    fn target(&self) -> f64 {
        Self::curve(self.slow_db).min(TALLEST / self.top.max(1e-6))
    }

    fn run(&mut self, x: [f64; 2]) -> [f64; 2] {
        self.block_top = self.block_top.max(x[0].abs()).max(x[1].abs());
        for i in 0..2 {
            let y = self.hp[i].run(x[i]);
            self.shelf[i] += 0.2 * (y - self.shelf[i]);
            let y = y + 0.58 * (y - self.shelf[i]);
            self.power += y * y;
        }
        self.n += 1;
        if self.n == BLOCK {
            self.n = 0;
            let ease = |tau: f64| 1.0 - (-(BLOCK as f64) / OUT / tau).exp();
            self.fast += ease(0.03) * (self.power / BLOCK as f64 - self.fast);
            self.power = 0.0;
            let db = 10.0 * (self.fast + 1e-9).log10();
            // A stab on the throttle gets a quick hand on the fader, or the limiter would take the blow.
            let above = db - self.slow_db;
            let tau = if above > 0.0 { 0.05 / (1.0 + 0.7 * (above - 3.0).max(0.0)) } else { 1.4 };
            self.slow_db += ease(tau) * above;
            let tau = if self.block_top > self.top { 0.002 } else { 0.6 };
            self.top += ease(tau) * (self.block_top - self.top);
            self.block_top = 0.0;
            self.inc = (self.target() - self.gain) / BLOCK as f64;
        }
        self.gain += self.inc;
        x.map(|v| v * self.gain)
    }
}

/// Frames the limiter looks ahead: 2 ms.
const AHEAD: usize = 96;
/// -1 dBFS.
const CEILING: f64 = 0.891;
/// Below this nothing happens at all, about -3.3 dBFS.
const KNEE: f64 = 0.68;

/// Look-ahead peak limiter. The gain reaches its value before the peak arrives and never exceeds
/// what the peak needs, so the ceiling holds without a clipper.
struct Limiter {
    audio: [[f64; 2]; AHEAD],
    need: [f32; AHEAD],
    held: [f64; AHEAD],
    sum: f64,
    hold: f64,
    at: usize,
    release: f64,
}

impl Limiter {
    fn new() -> Limiter {
        Limiter {
            audio: [[0.0; 2]; AHEAD],
            need: [1.0; AHEAD],
            held: [1.0; AHEAD],
            sum: AHEAD as f64,
            hold: 1.0,
            at: 0,
            release: 1.0 - (-1.0 / (0.07 * OUT)).exp(),
        }
    }
    fn run(&mut self, x: [f64; 2]) -> [f64; 2] {
        let peak = x[0].abs().max(x[1].abs());
        let need = if peak > KNEE {
            let room = CEILING - KNEE;
            (KNEE + room * ((peak - KNEE) / room).tanh()) / peak
        } else {
            1.0
        };
        self.need[self.at] = need as f32;
        let mut low = [1.0f32; 8];
        for c in self.need.as_chunks::<8>().0 {
            for i in 0..8 {
                low[i] = if c[i] < low[i] { c[i] } else { low[i] };
            }
        }
        let low = low.iter().fold(1.0f32, |a, &b| a.min(b)) as f64;
        self.hold = (self.hold + self.release * (1.0 - self.hold)).min(low);
        self.sum += self.hold - self.held[self.at];
        self.held[self.at] = self.hold;
        self.audio[self.at] = x;
        self.at = (self.at + 1) % AHEAD;
        // The oldest frame is the one every held value in the window has already seen.
        let gain = self.sum / AHEAD as f64;
        self.audio[self.at].map(|v| (v * gain).clamp(-CEILING, CEILING))
    }
}

// ---------------------------------------------------------------------------------------------

/// Brings each microphone's full-throttle mix to the same loudness. Order of `Mic::ALL`.
const TRIM: [f64; 4] = [0.90, 0.68, 0.80, 0.93];

pub struct Studio {
    mic: Mic,
    /// Fade position of each microphone, 0..1.
    fade: [f64; 4],
    lines: Lines,
    outside: Outside,
    bay: EngineBay,
    cabin: Cabin,
    track: Trackside,
    taps: Box<[f32; TAPS]>,
    /// Left, right, reverb send
    down: [Decimator; 3],
    send_lp: OnePole,
    reverb: Reverb,
    dc: [Biquad; 2],
    tone: [[Biquad; 4]; 2],
    disperser: [Disperser; 2],
    leveller: Leveller,
    limiter: Limiter,
}

impl Studio {
    pub fn new(spec: &EngineSpec) -> Self {
        let dc = Biquad::highpass(14.0, 0.707, OUT);
        Studio {
            mic: Mic::Outside,
            fade: [1.0, 0.0, 0.0, 0.0],
            lines: Lines {
                ex: [Line::new(8192), Line::new(8192)],
                bay: Line::new(8192),
                front: Line::new(LINE),
                rear: Line::new(LINE),
            },
            outside: Outside::new(),
            bay: EngineBay::new(),
            cabin: Cabin::new(spec),
            track: Trackside::new(),
            taps: Box::new(decimator_taps()),
            down: std::array::from_fn(|_| Decimator::new()),
            send_lp: OnePole::new(4000.0),
            reverb: Reverb::new(),
            dc: [dc.clone(), dc],
            tone: [recordist(spec), recordist(spec)],
            disperser: [(); 2].map(|_| Disperser::new(800.0)),
            leveller: Leveller::new(),
            limiter: Limiter::new(),
        }
    }

    pub fn set_mic(&mut self, mic: Mic) {
        self.mic = mic;
    }

    /// One simulation step (at SR).
    pub fn push(&mut self, o: &EngineOut, v: &VoiceOut, _e: &EngineState, d: &DriveState) {
        let s = Sources {
            ex: o.exhaust.map(clean),
            intake: clean(o.intake),
            whine: clean(v.intake),
            mech: clean(o.mech) + clean(v.mech),
            prop: clean(v.prop),
            road: clean(v.road),
        };
        self.lines.push(&s);
        self.track.advance(if d.speed.is_finite() { d.speed.clamp(0.0, 150.0) } else { 0.0 });

        let mut bus = [0.0; 3];
        for (i, mic) in Mic::ALL.into_iter().enumerate() {
            let rate = if mic == self.mic { DT / MIC_FADE } else { -DT / MIC_FADE };
            self.fade[i] = (self.fade[i] + rate).clamp(0.0, 1.0);
            if self.fade[i] == 0.0 {
                continue;
            }
            let dry = match mic {
                Mic::Outside => self.outside.mix(&s, &self.lines),
                Mic::EngineBay => self.bay.mix(&s, &self.lines),
                Mic::Cabin => self.cabin.mix(&s, &self.lines),
                Mic::Trackside => self.track.mix(&self.lines),
            };
            let w = if self.fade[i] < 1.0 { smooth01(self.fade[i]) } else { 1.0 } * TRIM[i];
            for (b, x) in bus.iter_mut().zip(dry) {
                *b += w * x;
            }
        }
        self.down[0].push(bus[0]);
        self.down[1].push(bus[1]);
        self.down[2].push(self.send_lp.lp(bus[2]));
    }

    /// One output frame (at RATE), after OVERSAMPLE pushes.
    pub fn pull(&mut self) -> [f32; 2] {
        const { assert!(OVERSAMPLE == 2, "the decimator is designed for 2:1") };
        let [left, right, send] = [0, 1, 2].map(|i| self.down[i].out(&self.taps));
        let wet = self.reverb.run(send);
        let mut x = [self.dc[0].run(left + wet[0]), self.dc[1].run(right + wet[1])];
        for (x, tone) in x.iter_mut().zip(&mut self.tone) {
            *x = tone.iter_mut().fold(*x, |x, f| f.run(x));
        }
        for (x, d) in x.iter_mut().zip(&mut self.disperser) {
            *x = d.run(*x);
        }
        let y = self.leveller.run(x);
        self.limiter.run(y).map(|v| v as f32)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsp::Rng;

    fn db(x: f64) -> f64 {
        20.0 * (x + 1e-12).log10()
    }

    struct Rig {
        studio: Studio,
        drive: DriveState,
        voices: VoiceOut,
    }

    impl Rig {
        fn new(mic: Mic) -> Rig {
            let mut studio = Studio::new(&EngineSpec::default());
            studio.set_mic(mic);
            Rig { studio, drive: DriveState::default(), voices: VoiceOut::default() }
        }
        fn run(&mut self, frames: usize, mut source: impl FnMut() -> EngineOut) -> Vec<[f64; 2]> {
            (0..frames)
                .map(|_| {
                    for _ in 0..OVERSAMPLE {
                        self.studio.push(&source(), &self.voices, &EngineState::default(), &self.drive);
                    }
                    self.studio.pull().map(f64::from)
                })
                .collect()
        }
    }

    /// Decaying noisy pulses, near unit RMS in total: an exhaust as far as levels are concerned.
    fn pulses(rate: f64, gain: f64) -> impl FnMut() -> EngineOut {
        let (mut rng, mut t) = (Rng::new(5), 0.0);
        let mut soft = OnePole::new(3000.0);
        let mut block = OnePole::new(40.0);
        move || {
            t += DT;
            if t > 1.0 / rate {
                t -= 1.0 / rate;
            }
            let x = (-t * 600.0).exp() * (1.0 + 0.4 * rng.bi()) * 2.6 * (330.0 / rate).sqrt() * (rate / 330.0);
            let x = gain * block.hp(soft.lp(x));
            EngineOut { exhaust: [0.7 * x; 2], intake: 0.3 * x, mech: 0.1 * x }
        }
    }

    fn loudness(y: &[[f64; 2]]) -> f64 {
        10.0 * (y.iter().map(|v| v[0] * v[0] + v[1] * v[1]).sum::<f64>() / y.len() as f64 + 1e-12).log10()
    }

    #[test]
    fn decimator_is_flat_then_silent() {
        let taps = decimator_taps();
        let response = |hz: f64| {
            let (mut re, mut im) = (0.0, 0.0);
            for (i, h) in taps.iter().enumerate() {
                let (s, c) = (2.0 * PI * hz * i as f64 * DT).sin_cos();
                re += *h as f64 * c;
                im += *h as f64 * s;
            }
            db(re.hypot(im))
        };
        for hz in (0..=18_500).step_by(100) {
            assert!(response(hz as f64).abs() < 0.05, "{hz} Hz: {} dB", response(hz as f64));
        }
        for hz in (23_000..=48_000).step_by(50) {
            assert!(response(hz as f64) < -80.0, "{hz} Hz: {} dB", response(hz as f64));
        }
    }

    #[test]
    fn silence_in_silence_out() {
        for mic in Mic::ALL {
            let mut rig = Rig::new(mic);
            rig.drive.speed = 40.0;
            assert!(rig.run(30_000, EngineOut::default).iter().all(|y| *y == [0.0; 2]));
        }
    }

    #[test]
    fn hostile_input_is_contained_and_forgotten() {
        let bad = [f64::NAN, f64::INFINITY, -1e300, 1e300, f64::NEG_INFINITY, 3.0];
        for mic in Mic::ALL {
            let mut rig = Rig::new(mic);
            let mut i = 0;
            rig.drive.speed = f64::NAN;
            rig.voices = VoiceOut { intake: f64::NAN, mech: f64::INFINITY, prop: 1e300, road: f64::NAN };
            let y = rig.run(9_600, || {
                i += 1;
                let b = |k: usize| bad[(i / 7 + k) % bad.len()];
                EngineOut { exhaust: [b(0), b(1)], intake: b(2), mech: b(3) }
            });
            assert!(y.iter().flatten().all(|v| v.abs() <= CEILING + 1e-6));
            rig.drive.speed = 0.0;
            rig.voices = VoiceOut::default();
            let y = rig.run(5 * 48_000, pulses(330.0, 1.0));
            let level = loudness(&y[4 * 48_000..]);
            assert!((-20.0..-11.0).contains(&level), "{mic:?} recovers to {level} dB");
        }
    }

    /// Same energy, lower peaks: that is the whole point of it.
    #[test]
    fn disperser_flattens_pulses_and_keeps_their_energy() {
        let mut d = Disperser::new(800.0);
        // Shock fronts with a 0.2 ms tail, 300 a second.
        let pulses = (0..48_000).map(|i| (-0.1 * (i % 160) as f64).exp());
        let (mut before, mut after, mut peak) = (0.0, 0.0, 0.0f64);
        for (i, x) in pulses.enumerate() {
            let y = d.run(x);
            if i > 4800 {
                before += x * x;
                after += y * y;
                peak = peak.max(y.abs());
            }
        }
        assert!((after / before - 1.0).abs() < 0.01, "energy {}", after / before);
        assert!(peak < 0.7, "peak {peak}");
    }

    #[test]
    fn limiter_holds_its_ceiling_and_spares_quiet_audio() {
        let (mut limiter, mut rng) = (Limiter::new(), Rng::new(9));
        for i in 0..200_000 {
            let spike = if rng.uni() < 0.01 { 30.0 } else { 1.2 };
            let y = limiter.run([rng.bi() * spike, rng.bi() * spike]);
            assert!(y.iter().all(|v| v.abs() <= CEILING), "frame {i}");
            // Without the safety clamp it must hold as well.
            let gain = limiter.sum / AHEAD as f64;
            let x = limiter.audio[limiter.at];
            assert!(x.iter().all(|v| (v * gain).abs() < CEILING + 1e-4), "frame {i} leaned on the clamp");
        }
        let mut limiter = Limiter::new();
        let x: Vec<f64> = (0..5000).map(|i| 0.67 * (i as f64 * 0.05).sin()).collect();
        for (i, v) in x.iter().enumerate() {
            let y = limiter.run([*v, -*v]);
            if i >= AHEAD {
                assert!((y[0] - x[i + 1 - AHEAD]).abs() < 1e-9);
            }
        }
    }

    #[test]
    fn doppler_matches_theory() {
        let speed = 200.0 / 3.6;
        let mach = speed / SOUND;
        let line = || Line::new(LINE);
        let mut lines = Lines { ex: [line(), line()], bay: line(), front: line(), rear: line() };
        let mut track = Trackside::new();
        let (mut phase, mut last, mut t) = (0.0f64, 0.0, 0.0);
        // Interpolated upward zero crossings: (time of the first, of the last, count).
        let mut heard = [(0.0, 0.0, -1i32); 2];
        for _ in 0..(14.0 * SR) as usize {
            phase = (phase + 1000.0 * DT) % 1.0;
            let x = (2.0 * PI * phase).sin();
            lines.push(&Sources { ex: [x; 2], ..Default::default() });
            track.advance(speed);
            let y = track.mix(&lines)[0];
            t += DT;
            let lap = &track.laps[0];
            let x = track.odometer(lap.delay) + lap.offset;
            // Settled into the second lap, one car heard, and nearly straight up or down the road.
            if t > 6.0 && track.fade >= 1.0 && last < 0.0 && y >= 0.0 {
                let at = t - DT * y / (y - last);
                let slot = if (-150.0..-90.0).contains(&x) { 0 } else if (90.0..150.0).contains(&x) { 1 } else { 9 };
                if let Some(h) = heard.get_mut(slot).filter(|h| h.2 < 800) {
                    if h.2 < 0 {
                        h.0 = at;
                    }
                    h.1 = at;
                    h.2 += 1;
                }
            }
            last = y;
        }
        let hz = heard.map(|(a, b, n)| f64::from(n) / (b - a));
        let (near, away) = (1000.0 / (1.0 - mach), 1000.0 / (1.0 + mach));
        assert!((hz[0] / near - 1.0).abs() < 0.005, "approach {} Hz, theory {near}", hz[0]);
        assert!((hz[1] / away - 1.0).abs() < 0.005, "recede {} Hz, theory {away}", hz[1]);
    }

    #[test]
    fn the_pass_repeats_at_any_speed_and_parks() {
        for kmh in [20.0, 100.0, 300.0, 540.0] {
            let mut rig = Rig::new(Mic::Trackside);
            rig.drive.speed = kmh / 3.6;
            let y = rig.run(30 * 48_000, pulses(200.0, 1.0));
            let blocks: Vec<f64> = y[96_000..].chunks(4_800).map(loudness).collect();
            let top = blocks.iter().copied().fold(-200.0, f64::max);
            let low = blocks.iter().copied().fold(0.0, f64::min);
            // A pass: a crossing upwards through 5 dB below the loudest moment.
            let passes = blocks.windows(2).filter(|w| w[0] < top - 5.0 && w[1] >= top - 5.0).count();
            assert!((2..=16).contains(&passes), "{kmh} km/h: {passes} passes, {low} to {top} dB");
            assert!(low > -60.0 && top - low > 8.0, "{kmh} km/h: {low} to {top} dB");
        }
        let mut rig = Rig::new(Mic::Trackside);
        rig.drive.speed = 30.0;
        rig.run(3 * 48_000, pulses(200.0, 1.0));
        rig.drive.speed = 0.0;
        let y = rig.run(5 * 48_000, pulses(200.0, 1.0));
        let near = loudness(&y[4 * 48_000..]);
        assert!(near > -20.0, "stopped out of earshot: {near} dB");
    }

    #[test]
    fn changing_microphone_does_not_click() {
        // A click is broadband: the third difference of a 150 Hz hum is 1e-5, that of a jump by
        // even 1 % of full scale is 2e-2.
        let rough = |y: &[[f64; 2]]| {
            y.windows(4).map(|w| (w[3][0] - 3.0 * w[2][0] + 3.0 * w[1][0] - w[0][0]).abs()).fold(0.0, f64::max)
        };
        let mut phase = 0.0;
        let mut hum = move || {
            phase = (phase + 150.0 * DT) % 1.0;
            let x = (2.0 * PI * phase).sin();
            EngineOut { exhaust: [0.7 * x, 0.6 * x], intake: 0.4 * x, mech: 0.2 * x }
        };
        let mut rig = Rig::new(Mic::Outside);
        rig.run(48_000, &mut hum);
        for k in 0..60 {
            rig.studio.set_mic(Mic::ALL[(k * 3 + k / 7) % 4]);
            // Sometimes long enough to settle, sometimes mid-fade.
            let y = rig.run([9_600, 1_300, 5_000][k % 3], &mut hum);
            assert!(rough(&y) < 1e-3, "switch {k}: {}", rough(&y));
        }
    }

    #[test]
    fn levels_are_consistent_and_keep_their_dynamics() {
        for mic in Mic::ALL {
            let level = |rate: f64, gain: f64| {
                let y = Rig::new(mic).run(5 * 48_000, pulses(rate, gain));
                let y = &y[3 * 48_000..];
                (loudness(y), db(y.iter().flatten().fold(0.0, |a: f64, v| a.max(v.abs()))))
            };
            let (full, peak) = level(400.0, 1.0);
            let (idle, _) = level(47.0, 0.05);
            assert!((-19.0..-12.0).contains(&full), "{mic:?} full {full} dB");
            assert!((-48.0..-25.0).contains(&idle), "{mic:?} idle {idle} dB");
            assert!(peak < -0.9);
        }
    }
}
