//! Pressure waves in pipes, and the exhaust as a graph of them.
//!
//! Every pipe carries two waves (gauge pressure, Pa), one each way, in delay lines. Where pipes meet
//! the waves scatter so that pressure is common and volume flow is conserved. Big waves steepen:
//! a crest is hotter and moves with the gas, so it arrives early and turns into a shock front.

use crate::dsp::{OnePole, Rng, pole};
use crate::spec::Exhaust;
use crate::{P_ATM, R_GAS, SR};
use std::f64::consts::PI;

/// Ratio of specific heats of exhaust gas at pipe temperatures.
const GAMMA_EX: f64 = 1.34;
/// Relative rise of wave speed per Pa, (gamma + 1) / (2 gamma p0).
const STEEPEN: f64 = (GAMMA_EX + 1.0) / (2.0 * GAMMA_EX * P_ATM);
/// Largest share of the travel time a crest may gain; beyond this the linear pipe is not credible.
const MAX_ADVANCE: f64 = 0.30;
/// Two poles with this coefficient give a shock front its thickness, about 0.08 ms per pipe. Thinner fronts
/// crackle, and thicker ones sound muffled.
const FRONT: f64 = 0.31;
/// Share of the redline from which fronts are that thin. Below it they get thicker.
const FULL_BITE: f64 = 0.95;
/// Waves that rise and fall by less than this share of what makes a shock need no shock solver. Judged over
/// several steps, or the hiss of the valves alone would call for it all the time.
const CALM: f64 = 0.4;
const RISE: usize = 4;
/// Shocks that a pipe keeps apart while they are on their way
const FOLDS: usize = 4;
/// Coldest gas temperature the delay lines have room for, relative to full load.
const COLDEST: f64 = 0.5;
/// Steps between updates of the gas temperature.
pub const HEAT_EVERY: usize = 64;

/// Speed of sound in exhaust gas, m/s.
pub fn sound_speed(kelvin: f64) -> f64 {
    (GAMMA_EX * R_GAS * kelvin).sqrt()
}

/// What a pipe is made of and filled with.
#[derive(Clone, Copy, Debug)]
pub struct PipeSpec {
    /// m
    pub len: f64,
    /// m^2
    pub area: f64,
    /// Speed of sound, m/s
    pub c: f64,
    /// Gas density, kg/m^3
    pub rho: f64,
    pub loss_hz: f64,
    pub gain: f64,
    /// Multiplier on wave steepening, 0 = linear.
    pub steepen: f64,
}

/// One step's launches by the end where they will arrive, a or b, and the running (trapezoidal) total of
/// the outward one. Single precision is 140 dB better than hearing; only the total needs more.
#[derive(Clone, Copy, Debug, Default)]
struct Slot {
    wave: [f32; 2],
    sum: f64,
}

/// How long the trip takes right now. Shared by both directions.
#[derive(Clone, Copy, Debug)]
struct Trip {
    /// Samples
    delay: f64,
    /// Steps ago of the newest of the four launches that make up the wave now arriving, and their weights.
    newest: usize,
    weights: [f32; 4],
    /// Big waves steepen on the way from a to b
    nonlinear: bool,
    /// Pa per sample of advance: a wave this steep turns into a shock just as it arrives. And the inverse.
    stiff: f64,
    advance: f64,
    /// Change over `RISE` steps that is still calm, Pa
    calm: f32,
    /// Average age of an arriving launch, and the youngest and oldest possible, samples
    mean: f64,
    youngest: f64,
    oldest: f64,
}

impl Trip {
    /// `steepen`: relative advance per Pa, or 0 for a linear pipe.
    fn new(delay: f64, steepen: f64) -> Trip {
        let delay = delay.max(1.0);
        let i = delay as usize;
        let f = delay - i as f64;
        let weights = if i < 2 {
            [0.0, 1.0 - f, f, 0.0]
        } else {
            // Catmull-Rom: linear interpolation would dull the pipe by an amount that wobbles with its length.
            let (f2, f3) = (f * f, f * f * f);
            [f2 - 0.5 * (f + f3), 1.0 - 2.5 * f2 + 1.5 * f3, 0.5 * f + 2.0 * f2 - 1.5 * f3, 0.5 * (f3 - f2)]
        };
        let nonlinear = steepen > 0.0;
        // Half a step early, because the arriving wave is an average over the step before.
        let mean = delay - 0.5;
        let youngest = (mean - delay * MAX_ADVANCE).max(1.0);
        Trip {
            delay,
            newest: i - 1,
            weights: weights.map(|w| w as f32),
            nonlinear,
            stiff: if nonlinear { 1.0 / (delay * steepen) } else { f64::MAX },
            advance: delay * steepen,
            calm: if nonlinear { (CALM * RISE as f64 / (delay * steepen)) as f32 } else { f32::MAX },
            mean,
            youngest,
            oldest: mean + delay * MAX_ADVANCE,
        }
    }
}

/// The outward wave of a pipe in which waves steepen.
///
/// A value p launched at step t arrives at t + delay (1 - b p), so crests catch up with troughs. Where
/// several launches would arrive at once a shock has formed. The one that counts is given by the
/// Hopf-Lax formula: with P the running total of the launched wave and k = delay b, the total arrived by
/// step s + delay is max over t of P(t) - (t - s)^2 / 2k. It conserves the wave's area, places every
/// shock correctly and loses exactly the energy a shock loses.
///
/// Launch times are counted backwards from now, as ages, to keep the numbers small.
///
/// While nothing steep is under way there is only one candidate, and following it is far cheaper.
#[derive(Clone, Debug, Default)]
struct Shock {
    /// Coefficient of the filters that give a front its thickness
    keen: f64,
    /// The last two waves to arrive, Pa
    calm: [f64; 2],
    /// Something steep is under way until this step
    rough: usize,
    /// Whether `total` was kept up to date by the previous step
    summed: bool,
    /// How many steps ago the value now arriving was launched
    age: f64,
    /// Running total of what has arrived
    total: f64,
    /// Rises steep enough to break into a shock, newest first: the last step of the launch, and the step at
    /// which its crest would arrive if nothing were in the way
    folds: [[usize; 2]; FOLDS],
    /// No shock can arrive before this step
    wake: usize,
    last: f32,
    /// Front thickness filter states
    front: [f64; 2],
}

/// `f64::max` and `min` cost several instructions each to treat NaN politely; there is none here.
#[inline(always)]
fn at_least(low: f64, x: f64) -> f64 {
    if x > low { x } else { low }
}
#[inline(always)]
fn at_most(high: f64, x: f64) -> f64 {
    if x < high { x } else { high }
}

/// Whole and fractional part of a positive age. Adding this big number rounds to a whole one and leaves it
/// in the lowest bits, which is twice as fast as a checked conversion there and back.
#[inline(always)]
fn split(age: f64) -> (usize, f64) {
    const BIG: f64 = (3u64 << 51) as f64;
    // Rounding down, except that a hair below a whole number counts as that number.
    let whole = age - 0.499_999 + BIG;
    (whole.to_bits() as u32 as usize, age - (whole - BIG))
}

/// The launches of a pipe as seen from step `w`.
#[derive(Clone, Copy)]
struct Past<'a> {
    buf: &'a [Slot],
    w: usize,
}

impl<'a> Past<'a> {
    #[inline(always)]
    fn ago(&self, steps: usize) -> &'a Slot {
        &self.buf[self.w.wrapping_sub(steps) & (self.buf.len() - 1)]
    }

    /// Newer and older launch around an age of at least 1, and how far towards the older.
    #[inline(always)]
    fn around(&self, age: f64) -> (&'a Slot, &'a Slot, f64) {
        let (i, f) = split(age);
        (self.ago(i), self.ago(i + 1), f)
    }

    /// One Newton step towards wave(t) = (t - s) / k.
    #[inline(always)]
    fn newton(&self, age: f64, before: f64, trip: &Trip) -> f64 {
        let (new, old, f) = self.around(age);
        let fall = (old.wave[1] - new.wave[1]) as f64;
        let miss = new.wave[1] as f64 + fall * f - (trip.mean - age) * trip.stiff;
        let next = age - miss / at_least(0.3 * trip.stiff, trip.stiff + fall);
        // A later arrival was never launched earlier: that is causality.
        at_most(at_most(trip.oldest, before + 1.0), at_least(trip.youngest, next))
    }

    /// What Hopf-Lax maximises.
    #[inline(always)]
    fn score(&self, age: f64, trip: &Trip) -> f64 {
        let (new, old, f) = self.around(age);
        let (x, u, d) = (old.wave[1] as f64, 1.0 - f, trip.mean - age);
        old.sum + u * (x + 0.5 * u * (new.wave[1] as f64 - x)) - d * d * 0.5 * trip.stiff
    }
}

impl Shock {
    #[inline(always)]
    fn arrive(&mut self, past: Past, trip: &Trip) -> f64 {
        // An ideal shock lands within one sample, which is a click. Real fronts are smeared by
        // turbulence, bends and the wall to several hundredths of a millisecond.
        let ideal = if past.w < self.rough { self.fold(past, trip) } else { self.glide(past, trip) };
        self.front[0] += self.keen * (ideal - self.front[0]);
        self.front[1] += self.keen * (self.front[0] - self.front[1]);
        self.front[1]
    }

    /// The arriving wave when no two launches can arrive together.
    #[inline(always)]
    fn glide(&mut self, past: Past, trip: &Trip) -> f64 {
        // A launch of p that arrives now has the age mean - p * advance. The last two steps tell p well
        // enough to look it up.
        let guess = 2.0 * self.calm[0] - self.calm[1];
        self.age = at_most(trip.oldest, at_least(trip.youngest, trip.mean - guess * trip.advance));
        self.summed = false;
        // The mean over one step of the straight lines between launches, just as `fold` gets it.
        let (i, f) = split(self.age);
        let [x, y, z] = [0, 1, 2].map(|k| past.ago(i + k).wave[1] as f64);
        let now = y + 0.5 * ((1.0 - f) * (1.0 - f) * (x - y) + f * f * (z - y));
        self.calm = [now, self.calm[0]];
        now
    }

    /// The arriving wave where several launches may compete.
    #[inline(never)]
    fn fold(&mut self, past: Past, trip: &Trip) -> f64 {
        if !self.summed {
            self.total = Past { w: past.w - 1, ..past }.score(self.age, trip);
            self.summed = true;
        }
        // Follow the current branch.
        let mut age = past.newton(at_most(trip.oldest, at_least(trip.youngest, self.age)), self.age, trip);
        let mut total = past.score(age, trip);
        if past.w >= self.wake {
            // What was launched before the wave now arriving has been dealt with.
            let passed = past.w - age as usize;
            self.folds.iter_mut().filter(|f| f[0] < passed).for_each(|f| f[1] = usize::MAX);
            self.wake = self.folds.iter().fold(usize::MAX, |next, f| next.min(f[1]));
            if self.wake <= past.w && age > trip.youngest + 1.0 {
                (age, total) = self.overtaken((age, total), past, trip);
            }
        }
        self.age = age;
        // Averaged over the step, which also keeps a shock from aliasing.
        let ideal = total - self.total;
        self.total = total;
        self.calm = [ideal, self.calm[0]];
        ideal
    }

    /// A steep rise is on its way: does a launch beyond it beat the branch being followed?
    #[inline(never)]
    fn overtaken(&mut self, (age, total): (f64, f64), past: Past, trip: &Trip) -> (f64, f64) {
        let half = 0.5 * trip.stiff;
        let (first, last) = (age.ceil() as usize - 1, trip.youngest.ceil() as usize);
        let stride = first.saturating_sub(last) / 32 + 1;
        let (mut best, mut top, mut before) = (0, f64::MIN, total);
        for i in (last..=first).rev().step_by(stride) {
            let d = trip.mean - i as i32 as f64;
            let y = past.ago(i).sum - d * d * half;
            // Past the near side of the valley between the two branches.
            if y > before.max(top) {
                (best, top) = (i, y);
            }
            before = if top > f64::MIN { f64::MIN } else { y };
        }
        if best == 0 {
            self.wake = past.w + 2;
            return (age, total);
        }
        let step = |age: f64| past.newton(age, self.age, trip);
        let far = step(step(best as f64));
        let lead = past.score(far, trip) - total;
        if lead > 0.0 {
            return (far, total + lead);
        }
        // Its lead grows by the difference of the two wave values per step. That changes slowly.
        let gain = (age - far) * trip.stiff;
        self.wake = past.w + (-lead / (1.5 * gain).max(1.0)).min(8.0) as usize;
        (age, total)
    }

    /// Note a launch at the present step.
    #[inline(always)]
    fn launch(&mut self, x: f32, past: Past, trip: &Trip) {
        let rise = x - self.last;
        self.last = x;
        if (x - past.ago(RISE).wave[1]).abs() > trip.calm {
            self.rough = past.w + trip.oldest as usize + RISE;
            if rise > trip.stiff as f32 {
                self.crease(x, past.w, trip);
            }
        }
    }

    /// Note a launch of `x` at step `w` that would arrive before the one just before it.
    fn crease(&mut self, x: f32, w: usize, trip: &Trip) {
        let due = w + (trip.mean - x as f64 * trip.advance).max(trip.youngest) as usize;
        if w - self.folds[0][0] > 2 {
            // A new one. If there is no room for it, the two oldest go together.
            let oldest = self.folds[FOLDS - 1][1];
            self.folds.rotate_right(1);
            self.folds[FOLDS - 1][1] = self.folds[FOLDS - 1][1].min(oldest);
            self.folds[0] = [w, due];
        } else {
            self.folds[0] = [w, due.min(self.folds[0][1])];
        }
        self.wake = self.wake.min(due);
    }
}

/// A pipe with an `a` end (index 0) and a `b` end (index 1).
#[derive(Clone, Debug)]
pub struct Pipe {
    buf: Box<[Slot]>,
    w: usize,
    trip: Trip,
    shock: Shock,
    /// Wall-loss filter states of the waves arriving at a and at b
    loss: [f32; 2],
    loss_a: f32,
    gain: f32,
    /// Change of travel time per step, and the travel time at full-load temperature; samples.
    drift: f64,
    hot_delay: f64,
    /// Relative advance per Pa.
    steepen: f64,
    /// Acoustic admittance, m^3/(s Pa).
    pub y: f64,
    area: f64,
}

impl Pipe {
    pub fn new(s: &PipeSpec) -> Pipe {
        let delay = (s.len / s.c * SR).max(1.0);
        // Too short a pipe has no room to look ahead in. (It is longest-lasting when cold, so this is final.)
        let steepen = if delay > 3.0 { s.steepen * STEEPEN } else { 0.0 };
        let n = (delay * (1.0 + MAX_ADVANCE) / COLDEST.sqrt() + 8.0) as usize;
        let n = n.next_power_of_two().max(16);
        Pipe {
            buf: vec![Slot::default(); n].into_boxed_slice(),
            w: n,
            trip: Trip::new(delay, steepen),
            shock: Shock { age: delay, folds: [[0, usize::MAX]; FOLDS], wake: usize::MAX, keen: FRONT, ..Default::default() },
            loss: [0.0; 2],
            loss_a: pole(s.loss_hz.min(SR * 0.45)) as f32,
            gain: s.gain as f32,
            drift: 0.0,
            hot_delay: delay,
            steepen,
            y: s.area / (s.rho * s.c),
            area: s.area,
        }
    }

    /// Start writing at a different place from other pipes. The buffers are all powers of two in size, so
    /// otherwise the ends being read and written would all compete for the same few cache sets.
    pub fn stagger(mut self, index: usize) -> Pipe {
        self.w += index * 21;
        self
    }

    /// Still gas at a gauge pressure, Pa. For linear pipes. Returns the waves arriving at both ends.
    pub fn fill(&mut self, gauge: f64) -> [f32; 2] {
        let half = 0.5 * gauge as f32;
        self.buf.fill(Slot { wave: [half; 2], sum: 0.0 });
        self.loss = [half; 2];
        [half * self.gain; 2]
    }

    /// Glide to a gas temperature given relative to full load, over the next `HEAT_EVERY` steps.
    fn set_temperature(&mut self, ratio: f64) {
        let target = self.hot_delay / ratio.max(COLDEST).sqrt();
        self.drift = (target - self.trip.delay) / HEAT_EVERY as f64;
    }

    /// Let `steps` worth of that glide happen.
    fn glide(&mut self, steps: usize) {
        self.trip = Trip::new(self.trip.delay + self.drift * steps as f64, self.steepen);
    }

    /// One step: launch waves from the a and b ends, get the waves arriving at a and at b; Pa.
    #[inline(always)]
    pub fn turn(&mut self, [from_a, from_b]: [f32; 2]) -> [f32; 2] {
        let trip = &self.trip;
        let mut sum = 0.0;
        if trip.nonlinear {
            let past = Past { buf: &self.buf, w: self.w };
            let before = past.ago(1);
            sum = before.sum + 0.5 * (before.wave[1] + from_a) as f64;
            self.shock.launch(from_a, past, trip);
        }
        let mask = self.buf.len() - 1;
        self.buf[self.w & mask] = Slot { wave: [from_b, from_a], sum };
        self.w += 1;

        let past = Past { buf: &self.buf, w: self.w };
        let mut raw = [0.0; 2];
        for (k, weight) in trip.weights.iter().enumerate() {
            let slot = past.ago(trip.newest + k);
            raw = [raw[0] + weight * slot.wave[0], raw[1] + weight * slot.wave[1]];
        }
        // Pipes are laid from the engine outwards. What comes back has lost its punch, and steepening it
        // too would double the cost for nothing audible.
        if trip.nonlinear {
            raw[1] = self.shock.arrive(past, trip) as f32;
        }
        for (loss, raw) in self.loss.iter_mut().zip(raw) {
            *loss += self.loss_a * (raw - *loss);
        }
        self.loss.map(|x| x * self.gain)
    }
}

/// An open pipe end: reflects the lows, lets the highs out.
#[derive(Clone, Debug)]
pub struct Mouth {
    reflect: OnePole,
    /// 1 / (rho c), to turn wave pressure into gas speed
    per_z: f64,
    c: f64,
    /// Turbulence bandwidth
    rumble: OnePole,
    fizz: OnePole,
    hiss: f64,
    /// Share of the loudness this mouth contributes: a radiator's far field grows with its radius.
    level: f64,
}

impl Mouth {
    pub fn new(area: f64, c: f64, rho: f64, hiss: f64) -> Mouth {
        let radius = (area / PI).sqrt();
        Mouth {
            // The pole that gives both the reflection loss near ka = 1 and the 0.6 radius end correction.
            reflect: OnePole::new((0.16 * c / radius).clamp(300.0, 12_000.0)),
            per_z: 1.0 / (rho * c),
            c,
            rumble: OnePole::new(350.0),
            fizz: OnePole::new(4500.0),
            hiss,
            level: radius / 0.03,
        }
    }

    /// `arriving` wave in, `(reflected wave, sound radiated outside)` out.
    #[inline]
    pub fn step(&mut self, arriving: f64, rng: &mut Rng) -> (f64, f64) {
        let low = self.reflect.lp(arriving);
        // A fast jet carries sound away with it, so a loud exhaust rings less than a quiet one.
        let mach = ((arriving + low) * self.per_z / self.c).abs().min(0.9);
        let back = -low * (0.97 - 0.45 * mach);
        let n = self.fizz.lp(rng.bi());
        let n = self.rumble.hp(n);
        // Turbulence tearing at a pipe's lip radiates with the sixth power of its speed: a steady stream
        // only whispers, the peaks of the pulses spit.
        let jet = n * self.hiss * mach * mach * mach * self.c * self.c * 0.04;
        (back, (arriving + back + jet) * self.level)
    }

}

/// A port, a pipe end or a junction where something else than plain scattering goes on.
#[derive(Clone, Debug)]
struct Node {
    /// Range in `Network::ends`.
    first: u32,
    last: u32,
    /// Pa per m^3/s, all pipes in parallel
    z: f64,
    /// Pressure with no source, Pa gauge
    open: f64,
    /// Flow from cylinders and from afterfire, m^3/s
    valves: f64,
    fire: f64,
    /// Index in `Network::tips` or NONE
    tip: u32,
}

const NONE: u32 = u32::MAX;

/// One end of one pipe, as seen from a node.
#[derive(Clone, Copy, Debug)]
struct End {
    /// Twice the pipe's index, plus one for its b end: the index in `Network::at` and `out`.
    wave: u32,
    /// Node pressure per Pa arriving here: 2 y / (sum of all y)
    share: f32,
}

/// Two pipes meeting and nothing else, as the steps of a cone do. Most nodes are like this.
#[derive(Clone, Copy, Debug)]
struct Seam {
    ends: [End; 2],
}

#[derive(Clone, Debug)]
struct TipOut {
    mouth: Mouth,
    left: f64,
    right: f64,
}

/// The exhaust, flattened for speed.
#[derive(Clone, Debug)]
pub struct Network {
    pipes: Vec<Pipe>,
    temps: Vec<f64>,
    nodes: Vec<Node>,
    /// Nodes that need the full treatment; the others are in `seams`.
    busy: Vec<u32>,
    seams: Vec<Seam>,
    ends: Vec<End>,
    tips: Vec<TipOut>,
    /// Waves arriving at, and to launch from, the a and b end of each pipe in turn, Pa
    at: Vec<f32>,
    out: Vec<f32>,
    steps: usize,
    rng: Rng,
}

impl Network {
    /// `sources`: the nodes that cylinders blow into or that afterfire can burn at.
    pub fn new(ex: &Exhaust, sources: &[usize], rasp: f64, hiss: f64) -> Network {
        let pipes: Vec<Pipe> = ex
            .pipes
            .iter()
            .enumerate()
            .map(|(i, p)| {
                Pipe::new(&PipeSpec {
                    len: p.len,
                    area: PI * p.dia * p.dia / 4.0,
                    c: sound_speed(p.temp),
                    rho: P_ATM / (R_GAS * p.temp),
                    loss_hz: p.loss_hz,
                    gain: p.gain,
                    steepen: rasp,
                })
                .stagger(i)
            })
            .collect();
        let mut nodes = Vec::with_capacity(ex.nodes);
        let mut ends = Vec::with_capacity(pipes.len() * 2);
        for n in 0..ex.nodes {
            let first = ends.len();
            for (i, p) in ex.pipes.iter().enumerate() {
                for (side, at) in [p.a, p.b].into_iter().enumerate() {
                    if at == n {
                        ends.push((2 * i + side, pipes[i].y));
                    }
                }
            }
            let y: f64 = ends[first..].iter().map(|e| e.1).sum();
            // A port with no pipe at all still breathes through something.
            let z = 1.0 / y.max(1e-7);
            ends[first..].iter_mut().for_each(|e| e.1 *= 2.0 * z);
            nodes.push(Node { first: first as u32, last: ends.len() as u32, z, open: 0.0, valves: 0.0, fire: 0.0, tip: NONE });
        }
        let ends: Vec<End> = ends.into_iter().map(|(i, share)| End { wave: i as u32, share: share as f32 }).collect();
        let mut tips = Vec::new();
        for t in &ex.tips {
            let node = &mut nodes[t.node];
            if node.first == node.last || node.tip != NONE {
                continue;
            }
            let feed = |e: &End| &ex.pipes[e.wave as usize / 2];
            let at = &ends[node.first as usize..node.last as usize];
            let area = at.iter().map(|e| PI * feed(e).dia.powi(2) / 4.0).sum();
            let temp = at.iter().map(|e| feed(e).temp).sum::<f64>() / at.len() as f64;
            let angle = (t.pan.clamp(-1.0, 1.0) + 1.0) * PI / 4.0;
            node.tip = tips.len() as u32;
            tips.push(TipOut {
                mouth: Mouth::new(area, sound_speed(temp), P_ATM / (R_GAS * temp), hiss),
                left: angle.cos(),
                right: angle.sin(),
            });
        }
        let mut net = Network {
            at: vec![0.0; 2 * pipes.len()],
            out: vec![0.0; 2 * pipes.len()],
            temps: ex.pipes.iter().map(|p| p.temp).collect(),
            pipes,
            nodes,
            busy: Vec::new(),
            seams: Vec::new(),
            ends,
            tips,
            steps: 0,
            rng: Rng::new(0xE4),
        };
        let mut hot: Vec<usize> = sources.iter().map(|&s| net.collector(s)).collect();
        hot.extend(sources);
        for (i, n) in net.nodes.iter().enumerate() {
            match net.ends[n.first as usize..n.last as usize] {
                [a, b] if n.tip == NONE && !hot.contains(&i) => net.seams.push(Seam { ends: [a, b] }),
                _ => net.busy.push(i as u32),
            }
        }
        net
    }

    /// `heat` 0..1: 1 is full-load temperature. Call every `HEAT_EVERY` steps.
    pub fn set_heat(&mut self, heat: f64) {
        for (p, &hot) in self.pipes.iter_mut().zip(&self.temps) {
            let now = 320.0 + (hot - 320.0) * (0.35 + 0.65 * heat);
            p.set_temperature(now / hot);
        }
    }

    /// `speed`: share of the redline. Call as often as `set_heat`.
    pub fn set_speed(&mut self, speed: f64) {
        // Fast firings melt into one note and can be sharp. Slow ones are heard one by one, and there the same
        // sharpness is a string of ticks: static, not an engine. Much below a half it only sounds muffled.
        let sharp = (speed / FULL_BITE).clamp(0.5, 1.0);
        let keen = 1.0 - (1.0 - FRONT).powf(sharp);
        for p in &mut self.pipes {
            p.shock.keen = keen;
        }
    }

    /// Move every wave one step and find the source-free pressure at every node.
    #[inline]
    pub fn arrive(&mut self) {
        // The steps of so slow a glide are far too small to hear.
        const GLIDE: usize = 8;
        if self.steps.is_multiple_of(GLIDE) {
            self.pipes.iter_mut().for_each(|p| p.glide(GLIDE));
        }
        self.steps += 1;
        for ((p, at), out) in self.pipes.iter_mut().zip(self.at.as_chunks_mut().0).zip(self.out.as_chunks().0) {
            *at = p.turn(*out);
        }
        for &n in &self.busy {
            let n = &mut self.nodes[n as usize];
            n.open = self.ends[n.first as usize..n.last as usize].iter().map(|e| (e.share * self.at[e.wave as usize]) as f64).sum();
        }
    }

    /// Gauge pressure at a port if a cylinder whose last flow was `own` stopped flowing, and the
    /// pressure each m^3/s adds to it.
    #[inline]
    pub fn port(&self, node: usize, own: f64) -> (f64, f64) {
        let n = &self.nodes[node];
        (n.open + (n.valves - own + n.fire) * n.z, n.z)
    }

    /// Replace a cylinder's flow into a node, m^3/s.
    #[inline]
    pub fn set_flow(&mut self, node: usize, old: f64, new: f64) {
        self.nodes[node].valves += new - old;
    }

    /// Flow from gas burning in the exhaust itself, m^3/s.
    #[inline]
    pub fn set_fire(&mut self, node: usize, flow: f64) {
        self.nodes[node].fire = flow;
    }

    /// Where unburnt mixture from this port collects: the next junction, unless that is open air.
    pub fn collector(&self, port: usize) -> usize {
        let n = &self.nodes[port];
        let Some(e) = self.ends[n.first as usize..n.last as usize].first() else { return port };
        let other = self.ends.iter().position(|o| o.wave == e.wave ^ 1);
        let node = other.and_then(|i| self.nodes.iter().position(|n| (n.first..n.last).contains(&(i as u32))));
        match node {
            Some(node) if self.nodes[node].tip == NONE => node,
            _ => port,
        }
    }

    /// Cross-section of all pipes at a node, m^2
    pub fn bore_area(&self, node: usize) -> f64 {
        let n = &self.nodes[node];
        let ends = &self.ends[n.first as usize..n.last as usize];
        ends.iter().map(|e| self.pipes[e.wave as usize / 2].area).sum::<f64>().max(1e-6)
    }

    /// Acoustic impedance at a node, Pa s/m^3.
    pub fn impedance(&self, node: usize) -> f64 {
        self.nodes[node].z
    }

    /// Scatter at every node; returns the sound radiated by the tips, left and right.
    #[inline]
    pub fn scatter(&mut self) -> [f64; 2] {
        for Seam { ends: [a, b] } in &self.seams {
            let (i, j) = (a.wave as usize, b.wave as usize);
            let (x, y) = (self.at[i], self.at[j]);
            let p = a.share * x + b.share * y;
            self.out[i] = p - x;
            self.out[j] = p - y;
        }
        let mut sound = [0.0; 2];
        for &n in &self.busy {
            let n = &self.nodes[n as usize];
            let mut p = n.open + (n.valves + n.fire) * n.z;
            if n.tip != NONE {
                let tip = &mut self.tips[n.tip as usize];
                let arriving = 0.5 * p;
                let (back, heard) = tip.mouth.step(arriving, &mut self.rng);
                sound[0] += heard * tip.left;
                sound[1] += heard * tip.right;
                p = arriving + back;
            }
            for e in &self.ends[n.first as usize..n.last as usize] {
                self.out[e.wave as usize] = p as f32 - self.at[e.wave as usize];
            }
        }
        sound
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::spec::Bore;

    fn pipe(steepen: f64) -> Pipe {
        Pipe::new(&PipeSpec { len: 1.0, area: 1e-3, c: 500.0, rho: 0.5, loss_hz: 40_000.0, gain: 1.0, steepen })
    }

    #[test]
    fn a_pulse_arrives_after_its_travel_time() {
        let mut p = pipe(0.0);
        let mut peak = (0, 0.0);
        for n in 0..400 {
            let [_, got] = p.turn([if n == 0 { 1000.0 } else { 0.0 }, 0.0]);
            if got > peak.1 {
                peak = (n, got);
            }
        }
        assert!((191..=194).contains(&peak.0), "arrived at {}", peak.0);
    }

    /// Slow firings are heard one by one, where thin fronts are ticks.
    #[test]
    fn fronts_get_thicker_at_low_speed() {
        let spec = crate::catalog::all().swap_remove(0);
        let keen = |speed: f64| {
            let mut n = Network::new(&spec.exhaust, &[], 1.0, 1.0);
            n.set_speed(speed);
            n.pipes[0].shock.keen
        };
        assert!(keen(0.6) < keen(0.9) && keen(0.9) < keen(1.0));
        assert!((keen(1.0) - FRONT).abs() < 1e-9);
        assert_eq!(keen(0.0), keen(0.3), "it must not go on getting duller for ever");
    }

    /// Rise time of a crest shrinks, its height does not grow.
    #[test]
    fn loud_waves_steepen_and_stay_bounded() {
        let slope = |amp: f64| {
            let mut p = pipe(1.0);
            let (mut last, mut steepest, mut top) = (0.0, 0.0f64, 0.0f64);
            for n in 0..2000 {
                let at = p.turn([(amp * (2.0 * PI * 200.0 * n as f64 / SR).sin()) as f32, 0.0])[1] as f64;
                steepest = steepest.max((at - last) / amp);
                last = at;
                top = top.max(at / amp);
            }
            assert!(top < 1.03, "grew to {top}");
            steepest
        };
        assert!(slope(40_000.0) > 5.0 * slope(100.0));
    }

    /// A shock loses energy but no gas: the area under the wave is the same before and after.
    #[test]
    fn steepening_conserves_the_area_of_a_pulse() {
        let mut p = pipe(1.0);
        let (mut sent, mut got, mut top) = (0.0, 0.0, 0.0f64);
        for n in 0..2000 {
            let x = if n < 100 { 60_000.0 * (PI * n as f64 / 100.0).sin() } else { 0.0 };
            sent += x;
            let at = p.turn([x as f32, 0.0])[1] as f64;
            got += at;
            top = top.max(at);
        }
        assert!((got / sent - 1.0).abs() < 1e-3, "{got} of {sent}");
        assert!(top < 60_000.0 && top > 30_000.0, "{top}");
    }

    #[test]
    fn junctions_never_create_energy() {
        let mut ex = Exhaust::default();
        let a = ex.node();
        let j = ex.run(a, Bore::new(0.5, 0.04, 14_000.0, 1.0, 900.0));
        ex.stub(j, 0.2, 0.05);
        let k = ex.run(j, Bore::new(0.3, 0.12, 14_000.0, 1.0, 900.0));
        ex.join(j, k, Bore::new(0.7, 0.05, 14_000.0, 1.0, 900.0));
        let t = ex.run(k, Bore::new(0.4, 0.05, 14_000.0, 1.0, 900.0));
        ex.tip(t, 0.0);
        let mut net = Network::new(&ex, &[a], 1.0, 0.0);
        let mut late = 0.0f64;
        for n in 0..96_000 {
            net.arrive();
            net.set_flow(a, net.nodes[a].valves, if n < 100 { 0.3 } else { 0.0 });
            let s = net.scatter();
            assert!(s[0].is_finite());
            if n > 90_000 {
                late = late.max(s[0].abs());
            }
        }
        assert!(late < 100.0, "still ringing at {late} Pa");
    }

    /// An open pipe driven at one end resonates at odd quarter waves.
    #[test]
    fn quarter_wave_resonance() {
        let mut ex = Exhaust::default();
        let a = ex.node();
        let b = ex.run(a, Bore::new(1.0, 0.04, 14_000.0, 1.0, 900.0));
        ex.tip(b, 0.0);
        let quarter = sound_speed(900.0) / (4.0 * (1.0 + 0.6 * 0.02));
        let level = |hz: f64| {
            let mut net = Network::new(&ex, &[a], 0.0, 0.0);
            let mut sum = 0.0;
            for n in 0..48_000 {
                net.arrive();
                net.set_flow(a, net.nodes[a].valves, 1e-4 * (2.0 * PI * hz * n as f64 / SR).sin());
                net.scatter();
                sum += net.nodes[a].open.powi(2);
            }
            sum.sqrt()
        };
        assert!(level(quarter) > 5.0 * level(quarter * 2.0));
        assert!(level(quarter * 3.0) > 3.0 * level(quarter * 2.0));
    }
}
