//! Everything that makes noise without being pipe gas dynamics: turbo, blower, gears, starter,
//! propeller, tyres and wind. Slow decisions run every `TICK` steps and are ramped in between.

use crate::DT;
use crate::SR;
use crate::dsp::{OnePole, Rng, smooth01};
use crate::spec::{DumpValve, EngineSpec, Family, Induction, Load};
use crate::types::*;
use std::array::from_fn;
use std::f64::consts::{PI, TAU};

/// Simulation steps per control update.
const TICK: usize = 32;
const TICK_S: f64 = TICK as f64 * DT;

/// Per-tick coefficient of an exponential approach with time constant `tau` seconds.
fn ease(tau: f64) -> f64 {
    1.0 - (-TICK_S / tau).exp()
}

/// Clamp that also survives NaN.
fn fin(x: f64, lo: f64, hi: f64) -> f64 {
    if x.is_nan() { lo.max(0.0) } else { x.clamp(lo, hi) }
}

/// Linear glide to a new target every control tick.
#[derive(Clone, Copy, Default)]
struct Ramp {
    v: f64,
    d: f64,
}

impl Ramp {
    fn aim(&mut self, target: f64) {
        self.d = (target - self.v) / TICK as f64;
    }
    #[inline]
    fn next(&mut self) -> f64 {
        self.v += self.d;
        self.v
    }
}

/// Slow unit-RMS random wander, advanced once per tick.
struct Drift {
    a: f64,
    z: f64,
}

impl Drift {
    fn new(hz: f64) -> Drift {
        Drift { a: ease(1.0 / (TAU * hz)), z: 0.0 }
    }
    fn next(&mut self, rng: &mut Rng) -> f64 {
        self.z += self.a * (rng.gauss() - self.z);
        self.z * ((2.0 - self.a) / self.a).sqrt()
    }
}

/// Harmonics 1..=N of one phase, by complex powers. Partials fade out before 19.5 kHz.
struct Tone<const N: usize> {
    phase: f64,
    amp: [f64; N],
    step: [f64; N],
    /// Fixed phase of each partial, as (sin, cos) weights: aligned partials would be a click train.
    rot: [(f64, f64); N],
    live: bool,
}

impl<const N: usize> Tone<N> {
    fn new() -> Self {
        // Golden-angle spacing spreads the partials' phases without a random table.
        let rot = from_fn(|k| (2.39996 * (k * k) as f64).sin_cos());
        Tone { phase: 0.0, amp: [0.0; N], step: [0.0; N], rot, live: false }
    }
    /// New partial amplitudes, reached one tick from now. `level` gets the harmonic number.
    fn aim(&mut self, hz: f64, level: impl Fn(usize) -> f64) {
        self.live = false;
        for k in 0..N {
            let f = hz.abs() * (k + 1) as f64;
            let target = level(k + 1) * smooth01((19_500.0 - f) / 3_500.0);
            self.step[k] = (target - self.amp[k]) / TICK as f64;
            self.live |= target.abs() > 1e-7 || self.amp[k].abs() > 1e-7;
        }
    }
    /// `pm`: phase modulation in turns.
    #[inline]
    fn run(&mut self, hz: f64, pm: f64) -> f64 {
        self.phase += hz * DT;
        self.phase -= self.phase.floor();
        if !self.live {
            return 0.0;
        }
        let (s, c) = (TAU * (self.phase + pm)).sin_cos();
        let (mut zs, mut zc, mut y) = (s, c, 0.0);
        for k in 0..N {
            self.amp[k] += self.step[k];
            let (rs, rc) = self.rot[k];
            y += self.amp[k] * (zs * rc + zc * rs);
            (zs, zc) = (zs * c + zc * s, zc * c - zs * s);
        }
        y
    }
}

/// White noise in, unit-RMS band of noise out. A state-variable filter, so it can be swept freely.
#[derive(Default)]
struct Band {
    k: f64,
    a: [f64; 3],
    z: [f64; 2],
    norm: f64,
}

impl Band {
    fn new(hz: f64, q: f64) -> Band {
        let mut b = Band::default();
        b.tune(hz, q);
        b
    }
    fn tune(&mut self, hz: f64, q: f64) {
        let g = (PI * hz.clamp(20.0, 20_000.0) / SR).tan();
        self.k = 1.0 / q;
        self.a[0] = 1.0 / (1.0 + g * (g + self.k));
        self.a[1] = g * self.a[0];
        self.a[2] = g * self.a[1];
        // Uniform -1..1 noise has RMS 1/sqrt(3); a band-pass keeps pi/2 * bandwidth of it.
        self.norm = self.k * (3.0 * q * SR / (PI * hz)).sqrt();
    }
    #[inline]
    fn run(&mut self, x: f64) -> f64 {
        let v3 = x - self.z[1];
        let v1 = self.a[0] * self.z[0] + self.a[1] * v3;
        let v2 = self.z[1] + self.a[1] * self.z[0] + self.a[2] * v3;
        self.z = [2.0 * v1 - self.z[0], 2.0 * v2 - self.z[1]];
        v1 * self.norm
    }
}

/// A struck metal part: a few decaying modes hit by a 0.35 ms push.
struct Knock<const N: usize> {
    /// (feedback 1, feedback 2, input gain)
    c: [(f64, f64, f64); N],
    y: [[f64; 2]; N],
    push: f64,
    left: usize,
}

impl<const N: usize> Knock<N> {
    /// Each mode: Hz, decay time constant in s, peak level.
    fn new(modes: [(f64, f64, f64); N]) -> Self {
        let c = modes.map(|(hz, tau, gain)| {
            let (r, w) = ((-DT / tau).exp(), TAU * hz * DT);
            (2.0 * r * w.cos(), -r * r, gain * w.sin() / 33.0)
        });
        Knock { c, y: [[0.0; 2]; N], push: 0.0, left: 0 }
    }
    fn strike(&mut self, force: f64) {
        self.push = self.push.max(force);
        self.left = SR as usize;
    }
    #[inline]
    fn run(&mut self) -> f64 {
        if self.left == 0 {
            return 0.0;
        }
        self.left -= 1;
        if self.left == 0 {
            self.y = [[0.0; 2]; N];
            self.push = 0.0;
        }
        let mut sum = 0.0;
        for (y, c) in self.y.iter_mut().zip(&self.c) {
            let out = c.0 * y[0] + c.1 * y[1] + c.2 * self.push;
            *y = [out, y[0]];
            sum += out;
        }
        self.push *= 0.97;
        sum
    }
}

// ---- turbocharger ---------------------------------------------------------------------------

/// Main blades on the compressor wheel.
const BLADES: usize = 6;

struct Turbo {
    boost_max: f64,
    whistle: f64,
    /// Shaft revolutions per second flat out: 150 000 rpm for an average turbo.
    max_rps: f64,
    /// Vee engines carry one turbo per bank; two shafts never agree exactly, so they beat.
    shafts: [Tone<12>; 2],
    twin: bool,
    whirl: Tone<2>,
    hz: Ramp,
    sway: Drift,
    split: Drift,
    /// Second shaft speed / first.
    detune: f64,
    rush: Band,
    rush_amp: Ramp,
    flow: f64,
    dump: Dump,
}

impl Turbo {
    fn new(boost_bar: f64, spool: f64, whistle: f64, valve: DumpValve, twin: bool) -> Turbo {
        let lag = spool.clamp(0.3, 4.0).sqrt();
        Turbo {
            boost_max: (boost_bar * 1e5).max(1e4),
            whistle,
            max_rps: 2500.0 / lag,
            shafts: [Tone::new(), Tone::new()],
            twin,
            whirl: Tone::new(),
            hz: Ramp::default(),
            sway: Drift::new(3.0),
            split: Drift::new(0.7),
            detune: 1.013,
            rush: Band::new(3000.0, 0.9),
            rush_amp: Ramp::default(),
            flow: 0.0,
            dump: Dump::new(valve, lag),
        }
    }

    fn control(&mut self, e: &EngineState, rng: &mut Rng) {
        let spin = fin(e.turbo, 0.0, 1.1);
        let boost = fin(e.boost_pa / self.boost_max, 0.0, 1.3);
        self.flow += ease(0.03) * (fin(e.load, 0.0, 1.0) - self.flow);
        self.dump.control(boost, fin(e.throttle, 0.0, 1.0), rng);

        let hz = self.max_rps * (0.08 + 0.92 * spin) * (1.0 + 0.0035 * self.sway.next(rng));
        self.hz.aim(hz);
        self.detune = 1.013 + 0.003 * self.split.next(rng);
        // Surge stalls the blades in bursts: the whistle stutters with it.
        let level = 0.08 * self.whistle * spin.powf(1.25) * (0.3 + 0.7 * self.flow)
            * (1.0 + 1.2 * self.dump.surge());
        let share = if self.twin { std::f64::consts::FRAC_1_SQRT_2 } else { 1.0 };
        let partial = |k: usize| {
            level * share
                * match k {
                    1 => 0.55,                              // rotor imbalance
                    2 => 0.16,
                    BLADES => 0.75,                         // blade pass: the whistle that climbs away
                    k if k + 1 == BLADES || k == BLADES + 1 => 0.14, // uneven blades
                    k if k == 2 * BLADES => 0.18,
                    _ => 0.015,
                }
        };
        self.shafts[0].aim(hz, partial);
        if self.twin {
            self.shafts[1].aim(hz, partial);
        }
        // Oil whirl in the bearings, just under half shaft speed.
        self.whirl.aim(hz * 0.46, |k| level * if k == 1 { 0.20 } else { 0.06 });
        self.rush.tune(900.0 + 6500.0 * spin, 0.9);
        self.rush_amp.aim(0.030 * self.whistle * spin.powf(2.2) * (0.2 + 0.8 * self.flow));
    }

    #[inline]
    fn step(&mut self, rng: &mut Rng) -> f64 {
        let hz = self.hz.next();
        let mut y = self.shafts[0].run(hz, 0.0) + self.whirl.run(hz * 0.46, 0.0);
        if self.twin {
            y += self.shafts[1].run(hz * self.detune, 0.0);
        }
        let n = rng.bi();
        y + self.rush.run(n) * self.rush_amp.next() + self.dump.step(rng)
    }
}

/// What happens to the compressed air when the throttle slams shut.
struct Dump {
    valve: DumpValve,
    lag: f64,
    /// Recent peak boost, 0..1: by the time a lift is recognised the plenum has already emptied.
    held: f64,
    was_open: f64,
    armed: bool,
    /// Charge-pipe pressure still to be vented, 0..1.
    charge: f64,
    open: f64,
    /// Surge cycle: phase, this cycle's strength and rate error.
    phase: f64,
    vigour: f64,
    haste: f64,
    chop: f64,
    gust: Drift,
    jet: Band,
    edge: Band,
    thud: Band,
    jet_amp: Ramp,
    edge_amp: Ramp,
    thud_amp: Ramp,
}

impl Dump {
    fn new(valve: DumpValve, lag: f64) -> Dump {
        Dump {
            valve,
            lag,
            held: 0.0,
            was_open: 0.0,
            armed: false,
            charge: 0.0,
            open: 0.0,
            phase: 0.0,
            vigour: 1.0,
            haste: 1.0,
            chop: 0.0,
            gust: Drift::new(35.0),
            jet: Band::new(3000.0, 0.8),
            edge: Band::new(6000.0, 3.0),
            thud: Band::new(240.0, 1.2),
            jet_amp: Ramp::default(),
            edge_amp: Ramp::default(),
            thud_amp: Ramp::default(),
        }
    }

    fn surge(&self) -> f64 {
        self.chop * self.charge
    }

    fn control(&mut self, boost: f64, throttle: f64, rng: &mut Rng) {
        self.held = boost.max(self.held * (1.0 - ease(0.25)));
        let tau = if throttle > self.was_open { 0.04 } else { 0.12 };
        self.was_open += ease(tau) * (throttle - self.was_open);
        self.armed |= throttle > 0.4;
        if self.armed && self.was_open - throttle > 0.22 && throttle < 0.5 && self.held > 0.12 {
            self.armed = false;
            self.charge = self.held.min(1.1);
            self.phase = 0.0;
            self.vigour = 1.0;
            self.haste = 1.0;
        }
        // Back on the throttle: the valve shuts and the engine swallows what is left.
        let shut = throttle > 0.35 || self.charge < 0.02;
        self.open += ease(if shut { 0.02 } else { 0.0025 }) * (if shut { 0.0 } else { 1.0 } - self.open);
        if shut {
            self.charge *= 1.0 - ease(0.03);
        }
        let p = self.charge;
        let gust = (1.0 + 0.22 * self.gust.next(rng)).max(0.2);
        let (jet, edge, thud) = match self.valve {
            DumpValve::BlowOff => {
                self.charge *= 1.0 - ease((0.10 + 0.13 * p) * self.lag);
                self.jet.tune(1500.0 + 3600.0 * p.sqrt(), 0.75);
                self.edge.tune(4200.0 + 3200.0 * p, 3.5);
                let l = p.powf(1.15) * self.open * gust;
                (0.22 * l, 0.08 * l * p, 0.05 * l)
            }
            DumpValve::Flutter => {
                self.charge *= 1.0 - ease(0.34 * self.lag);
                self.phase += (13.0 + 17.0 * p) / self.lag * self.haste * TICK_S;
                if self.phase >= 1.0 {
                    self.phase -= 1.0;
                    self.vigour = 1.0 + 0.22 * rng.bi();
                    self.haste = 1.0 + 0.10 * rng.bi();
                }
                // Flow reverses abruptly, then the wheel picks the air up again.
                self.chop = (-5.5 * self.phase).exp() * (1.0 - (-45.0 * self.phase).exp()) * 1.6;
                self.jet.tune(800.0 + 2600.0 * self.chop * p.sqrt(), 1.1);
                self.edge.tune(3800.0 + 1800.0 * p, 2.5);
                let l = p * self.chop * self.vigour * self.open * gust;
                (0.30 * l, 0.06 * l * p, 0.16 * l)
            }
            // Recirculated or throttle-less: just a breath inside the pipework.
            DumpValve::None => {
                self.charge *= 1.0 - ease(0.16 * self.lag);
                self.jet.tune(700.0 + 1400.0 * p, 0.8);
                let l = p * self.open * gust;
                (0.05 * l, 0.0, 0.02 * l)
            }
        };
        self.jet_amp.aim(jet);
        self.edge_amp.aim(edge);
        self.thud_amp.aim(thud);
    }

    #[inline]
    fn step(&mut self, rng: &mut Rng) -> f64 {
        if self.open < 1e-5 {
            return 0.0;
        }
        let n = rng.bi();
        self.jet.run(n) * self.jet_amp.next()
            + self.edge.run(n) * self.edge_amp.next()
            + self.thud.run(n) * self.thud_amp.next()
    }
}

// ---- Roots blower ---------------------------------------------------------------------------

struct Roots {
    boost_max: f64,
    /// rotor revolutions / crank revolution
    ratio: f64,
    lobes: f64,
    whine: f64,
    omega_max: f64,
    mesh: Tone<14>,
    rotor: Tone<2>,
    jitter: Drift,
    pm: Ramp,
    air: Band,
    air_amp: Ramp,
}

impl Roots {
    fn new(boost_bar: f64, ratio: f64, lobes: f64, whine: f64, omega_max: f64) -> Roots {
        Roots {
            boost_max: (boost_bar * 1e5).max(1e4),
            ratio,
            lobes,
            whine,
            omega_max,
            mesh: Tone::new(),
            rotor: Tone::new(),
            jitter: Drift::new(60.0),
            pm: Ramp::default(),
            air: Band::new(1800.0, 0.6),
            air_amp: Ramp::default(),
        }
    }

    fn control(&mut self, e: &EngineState, rng: &mut Rng) {
        let boost = fin(e.boost_pa / self.boost_max, 0.0, 1.2);
        let revs = fin(e.omega / self.omega_max, 0.0, 1.3);
        // At part throttle the rotors only churn; under boost each pocket opens onto higher
        // pressure and the backflow snaps, which is where the upper harmonics come from.
        let level = 0.17 * self.whine * (0.10 + 0.90 * boost) * revs.powf(0.9);
        let tilt = 1.5 - 0.75 * boost.min(1.0);
        let hz = fin(e.omega, 0.0, 3000.0) / TAU * self.ratio * self.lobes;
        self.mesh.aim(hz, |k| {
            let f = hz * k as f64;
            // The case and scoop ring around 2.2 kHz.
            let ring = 1.0 + 1.1 * (-((f / 2200.0).max(1e-3).log2() / 0.8).powi(2)).exp();
            level * (k as f64).powf(-tilt) * ring
        });
        self.rotor.aim(hz / self.lobes, |k| if k == 1 { 0.13 } else { 0.06 });
        self.pm.aim(0.006 * self.jitter.next(rng));
        self.air_amp.aim(0.22 * level);
    }

    #[inline]
    fn step(&mut self, omega: f64, rng: &mut Rng) -> f64 {
        let rotor_hz = omega / TAU * self.ratio;
        // No rotor pair is perfectly round, so the whine is modulated once per turn.
        let turn = 1.0 + self.rotor.run(rotor_hz, 0.0);
        let mesh = self.mesh.run(rotor_hz * self.lobes, self.pm.next()) * turn;
        let n = rng.bi();
        mesh + self.air.run(n) * self.air_amp.next()
    }
}

// ---- gears, starter, clunks -----------------------------------------------------------------

/// Input-shaft teeth per gear: every ratio sings its own note. Primes keep the hunting tooth.
const TEETH: [f64; 10] = [13.0, 13.0, 17.0, 19.0, 23.0, 25.0, 27.0, 29.0, 31.0, 31.0];

struct Gears {
    whine: f64,
    torque: f64,
    omega_max: f64,
    vehicle: bool,
    mesh: Tone<7>,
    shaft: Tone<3>,
    diff: Tone<4>,
    timing: Tone<4>,
    teeth: OnePole,
    bite: f64,
    push: f64,
    knock: Knock<6>,
}

impl Gears {
    fn new(spec: &EngineSpec, omega_max: f64) -> Gears {
        let (vehicle, mass) = match spec.load {
            Load::Vehicle { mass, .. } => (true, mass),
            Load::Propeller { .. } => (false, 1000.0),
        };
        // A truck's gearbox thumps where a bike's clicks.
        let pitch = (1400.0 / mass.max(100.0)).powf(0.22).clamp(0.55, 1.8);
        let modes = [
            (72.0, 0.045, 0.55),
            (155.0, 0.035, 0.45),
            (390.0, 0.018, 0.30),
            (870.0, 0.010, 0.22),
            (1730.0, 0.006, 0.16),
            (3100.0, 0.004, 0.10),
        ];
        Gears {
            // Helical road gears are never quite silent.
            whine: spec.voice.gear_whine.clamp(0.0, 2.0) + if vehicle { 0.04 } else { 0.0 },
            torque: spec.torque_nm.max(1.0),
            omega_max,
            vehicle,
            mesh: Tone::new(),
            shaft: Tone::new(),
            diff: Tone::new(),
            timing: Tone::new(),
            teeth: OnePole { a: ease(0.006), z: TEETH[0] },
            bite: 0.0,
            push: 1.0,
            knock: Knock::new(modes.map(|(hz, tau, g)| (hz * pitch, tau / pitch, g))),
        }
    }

    fn shaft_omega(&self, e: &EngineState, d: &DriveState) -> f64 {
        fin(if self.vehicle { d.shaft_omega } else { e.omega }, 0.0, 3000.0)
    }

    fn control(&mut self, e: &EngineState, d: &DriveState) {
        let nm = if self.vehicle { d.shaft_nm } else { e.torque_nm } / self.torque;
        let nm = fin(nm, -1.5, 1.5);
        let engaged = if self.vehicle && d.gear == 0 { 0.12 } else { 1.0 };
        self.bite += ease(0.015) * ((0.14 + 0.86 * nm.abs().min(1.2).powf(0.7)) * engaged - self.bite);
        self.push += ease(0.02) * (if nm >= -0.02 { 1.0 } else { 0.0 } - self.push);
        let teeth = self.teeth.lp(TEETH[(d.gear as usize).min(TEETH.len() - 1)]);

        let omega = self.shaft_omega(e, d);
        let hz = omega / TAU;
        let revs = (omega / self.omega_max).min(1.2);
        let level = 0.075 * self.whine * self.bite * revs.powf(0.8);
        // Coast flanks are cut less carefully and run in backlash: thinner, rougher, more sidebands.
        let push = self.push;
        self.mesh.aim(hz * teeth, |k| {
            let drive = [1.0, 0.45, 0.28, 0.12, 0.08, 0.05, 0.03][k - 1];
            let coast = [0.42, 0.50, 0.20, 0.22, 0.10, 0.09, 0.05][k - 1];
            level * (coast + (drive - coast) * push)
        });
        let wobble = 0.55 - 0.40 * push;
        self.shaft.aim(hz, |k| wobble / k as f64);
        let speed = fin(d.speed, 0.0, 200.0);
        let diff = if self.vehicle { 0.045 * self.whine * self.bite * (speed / 45.0).min(1.3) } else { 0.0 };
        self.diff.aim(self.diff_hz(speed), |k| diff / (k * k) as f64);
        // Race engines drive their cams by gears too.
        let revs = fin(e.omega / self.omega_max, 0.0, 1.2);
        let timing = if self.whine > 0.2 { 0.030 * self.whine * revs * revs } else { 0.0 };
        self.timing.aim(fin(e.omega, 0.0, 3000.0) / TAU * 37.0, |k| timing / k as f64);
    }

    /// Crown-wheel mesh: 0.32 m wheels, 41 teeth.
    fn diff_hz(&self, speed: f64) -> f64 {
        speed / (TAU * 0.32) * 41.0
    }

    #[inline]
    fn step(&mut self, omega: f64, e: &EngineState, d: &DriveState) -> f64 {
        if d.clunk > 0.0 {
            self.knock.strike(0.20 * d.clunk.min(1.0));
        }
        let hz = self.shaft_omega(e, d) / TAU;
        let turn = 1.0 + self.shaft.run(hz, 0.0);
        self.mesh.run(hz * self.teeth.z, 0.0) * turn
            + self.diff.run(self.diff_hz(fin(d.speed, 0.0, 200.0)), 0.0)
            + self.timing.run(omega / TAU * 37.0, 0.0)
            + self.knock.run()
    }
}

struct Starter {
    /// Ring-gear teeth passing per crank turn.
    teeth: f64,
    on: bool,
    env: f64,
    /// Pinion speed referred to the crank, rad/s.
    spin: f64,
    mean: f64,
    hz: Ramp,
    whirr: Tone<9>,
    brush: Band,
    brush_amp: Ramp,
    clack: Knock<4>,
}

impl Starter {
    fn new(spec: &EngineSpec) -> Starter {
        let size = (2.5 / spec.litres.max(0.05)).powf(0.15).clamp(0.7, 1.5);
        Starter {
            teeth: 118.0 * size,
            on: false,
            env: 0.0,
            spin: 0.0,
            mean: 20.0,
            hz: Ramp::default(),
            whirr: Tone::new(),
            brush: Band::new(2600.0, 1.0),
            brush_amp: Ramp::default(),
            clack: Knock::new([
                (640.0 * size, 0.012, 0.30),
                (1450.0 * size, 0.009, 0.32),
                (2750.0 * size, 0.006, 0.22),
                (4600.0, 0.003, 0.14),
            ]),
        }
    }

    fn control(&mut self, e: &EngineState) {
        if e.cranking != self.on {
            self.on = e.cranking;
            self.clack.strike(if self.on { 0.30 } else { 0.18 });
        }
        // The one-way clutch lets a firing engine run away from the pinion, which then coasts down.
        let (target, tau) = if self.on { (fin(e.omega, 6.0, 48.0), 0.025) } else { (0.0, 0.16) };
        self.spin += ease(tau) * (target - self.spin);
        self.env += ease(if self.on { 0.015 } else { 0.07 }) * (f64::from(u8::from(self.on)) - self.env);
        self.mean += ease(0.3) * (self.spin.max(8.0) - self.mean);
        // Compression slows the crank and the motor pulls more current: the "rrr-rrr-rrr".
        let strain = (1.0 + 1.6 * (self.mean - self.spin) / self.mean).clamp(0.5, 2.0);
        let level = 0.075 * self.env * strain;
        let hz = self.spin / TAU * self.teeth;
        self.hz.aim(hz);
        self.whirr.aim(hz, |k| level * [1.0, 0.55, 0.40, 0.18, 0.30, 0.10, 0.08, 0.12, 0.06][k - 1]);
        self.brush_amp.aim(0.35 * level);
    }

    #[inline]
    fn step(&mut self, rng: &mut Rng) -> f64 {
        let clack = self.clack.run();
        if self.env < 1e-5 {
            return clack;
        }
        let hz = self.hz.next();
        let n = rng.bi();
        clack + self.whirr.run(hz, 0.0) + self.brush.run(n) * self.brush_amp.next()
    }
}

// ---- propeller ------------------------------------------------------------------------------

struct Prop {
    gear: f64,
    blades: usize,
    level: f64,
    omega_max: f64,
    /// Blade passages.
    phase: f64,
    blade: usize,
    /// No two blades track exactly alike.
    trim: [f64; 8],
    bite: OnePole,
    bite_to: f64,
    /// Ratio between successive harmonics, 0..1.
    r: Ramp,
    thump: Ramp,
    wash: Band,
    rasp: Band,
    wash_amp: Ramp,
    rasp_amp: Ramp,
}

impl Prop {
    fn new(gear: f64, blades: u8, level: f64, omega_max: f64, rng: &mut Rng) -> Prop {
        Prop {
            gear,
            blades: (blades as usize).clamp(1, 8),
            level,
            omega_max,
            phase: 0.0,
            blade: 0,
            trim: from_fn(|_| 1.0 + 0.07 * rng.bi()),
            bite: OnePole { a: crate::dsp::pole(120.0), z: 1.0 },
            bite_to: 1.0,
            r: Ramp { v: 0.3, d: 0.0 },
            thump: Ramp::default(),
            wash: Band::new(420.0, 0.45),
            rasp: Band::new(2800.0, 0.6),
            wash_amp: Ramp::default(),
            rasp_amp: Ramp::default(),
        }
    }

    fn control(&mut self, e: &EngineState) {
        // Fixed-pitch propellers are sized to run their tips at about Mach 0.85 flat out.
        let mach = 0.85 * fin(e.omega / self.omega_max, 0.0, 1.15);
        let rel = mach / 0.85;
        // Harmonics of a rotating load rise as a power of tip Mach number.
        let r = (0.28 + 0.66 * (mach / 0.9).powf(2.6)).min(0.955);
        self.r.aim(r);
        // Unit RMS for the pulse train below, whatever its sharpness.
        self.thump.aim(0.75 * self.level * rel.powf(2.3) * (2.0 * (1.0 - r * r)).sqrt() / r);
        self.wash.tune(260.0 + 420.0 * rel, 0.45);
        self.wash_amp.aim(0.13 * self.level * rel * rel);
        self.rasp_amp.aim(0.09 * self.level * rel.powf(4.5));
    }

    #[inline]
    fn step(&mut self, omega: f64, rng: &mut Rng) -> f64 {
        let before = self.phase;
        self.phase += omega / TAU * self.gear * self.blades as f64 * DT;
        if before < 0.5 && self.phase >= 0.5 {
            // Between two blades: choose how hard the next one bites into the turbulent air.
            self.blade = (self.blade + 1) % self.blades;
            self.bite_to = self.trim[self.blade] * (1.0 + 0.06 * rng.gauss());
        }
        self.phase -= self.phase.floor();
        let bite = self.bite.lp(self.bite_to);
        let r = self.r.next();
        let (s, c) = (TAU * self.phase).sin_cos();
        // Closed form of sum r^k sin(k x): band-limited by construction, one division.
        let near = 1.0 / (1.0 - 2.0 * r * c + r * r);
        let pulse = r * (0.88 * s + 0.47 * (c - r)) * near;
        let gate = 0.45 + 0.55 * ((1.0 - r * r) * near).min(5.0);
        let n = rng.bi();
        pulse * bite * self.thump.next()
            + (self.wash.run(n) * self.wash_amp.next() + self.rasp.run(n) * self.rasp_amp.next()) * gate
    }
}

// ---- tyres and wind -------------------------------------------------------------------------

struct Squeal {
    tone: Tone<7>,
    pitch: f64,
    /// Logistic map, advanced every stick-slip cycle: the pitch never settles.
    chaos: f64,
    waver: Drift,
    hz: f64,
}

impl Squeal {
    fn new(pitch: f64, chaos: f64) -> Squeal {
        Squeal { tone: Tone::new(), pitch, chaos, waver: Drift::new(6.0), hz: pitch }
    }
    fn control(&mut self, level: f64, rub: f64, rng: &mut Rng) {
        let base = self.pitch * (0.86 + 0.30 * rub / (rub + 6.0)) * (1.0 + 0.035 * self.waver.next(rng));
        self.hz += 0.25 * (base * (0.94 + 0.12 * self.chaos) - self.hz);
        self.tone.aim(self.hz, |k| level * [1.0, 0.62, 0.30, 0.22, 0.10, 0.07, 0.04][k - 1]);
    }
    #[inline]
    fn step(&mut self) -> f64 {
        let before = self.tone.phase;
        let y = self.tone.run(self.hz, 0.0);
        if self.tone.phase < before {
            self.chaos = 3.93 * self.chaos * (1.0 - self.chaos);
        }
        y
    }
}

struct Road {
    squeal: f64,
    env: f64,
    tyres: [Squeal; 2],
    grain: Drift,
    gust: Drift,
    hum: Band,
    rumble: Band,
    wind: Band,
    hiss: Band,
    scrub: Band,
    /// hum, rumble, wind, hiss, scrub
    amp: [Ramp; 5],
    moving: bool,
}

impl Road {
    fn new(squeal: f64) -> Road {
        Road {
            squeal,
            env: 0.0,
            tyres: [Squeal::new(930.0, 0.31), Squeal::new(1075.0, 0.62)],
            grain: Drift::new(12.0),
            gust: Drift::new(1.6),
            hum: Band::new(850.0, 0.7),
            rumble: Band::new(95.0, 0.6),
            wind: Band::new(320.0, 0.4),
            hiss: Band::new(3200.0, 0.5),
            scrub: Band::new(1500.0, 0.5),
            amp: [Ramp::default(); 5],
            moving: false,
        }
    }

    fn control(&mut self, d: &DriveState, rng: &mut Rng) {
        let speed = fin(d.speed, 0.0, 160.0);
        let v = speed / 27.8; // 1 at 100 km/h
        let rub = (fin(d.wheel_speed, -200.0, 200.0) - speed).abs();
        // Slip is meaningless at walking pace, so ask for real sliding speed too.
        let over = smooth01((fin(d.slip.abs(), 0.0, 1.0) - 0.10) / 0.22) * smooth01(rub / 2.5);
        self.env += ease(if over > self.env { 0.045 } else { 0.09 }) * (over - self.env);

        let grain = (1.0 + 0.10 * self.grain.next(rng)).max(0.3);
        let gust = (1.0 + 0.16 * self.gust.next(rng)).max(0.4);
        let roll = 0.044 * v.powf(1.3) * grain;
        let wind = 0.019 * v.powf(2.3) * gust;
        // Loose ground spits stones instead of squealing.
        let loose = 1.0 - self.squeal.min(1.0);
        let scrub = self.env * (0.07 + 0.16 * loose) * grain * grain;
        for (a, x) in self.amp.iter_mut().zip([roll, 0.8 * roll, wind, 0.28 * wind, scrub]) {
            a.aim(x);
        }
        // Wider, higher howl as the tread blocks hit faster.
        self.hum.tune(620.0 + 260.0 * v.min(2.5), 0.7);
        let cry = 0.17 * self.squeal * self.env * self.env * grain;
        for t in &mut self.tyres {
            t.control(cry, rub, rng);
        }
        self.moving = speed > 0.0 || self.env > 1e-6 || self.amp.iter().any(|a| a.v.abs() > 1e-8);
    }

    #[inline]
    fn step(&mut self, rng: &mut Rng) -> f64 {
        if !self.moving {
            return 0.0;
        }
        let (n, m) = (rng.bi(), rng.bi());
        let [hum, rumble, wind, hiss, scrub] = &mut self.amp;
        self.hum.run(n) * hum.next()
            + self.rumble.run(n) * rumble.next()
            + self.wind.run(m) * wind.next()
            + self.hiss.run(m) * hiss.next()
            + self.scrub.run(m) * scrub.next()
            + self.tyres[0].step()
            + self.tyres[1].step()
    }
}

// ---------------------------------------------------------------------------------------------

pub struct Voices {
    rng: Rng,
    tick: usize,
    turbo: Option<Turbo>,
    roots: Option<Roots>,
    gears: Gears,
    starter: Starter,
    prop: Option<Prop>,
    road: Option<Road>,
}

impl Voices {
    pub fn new(spec: &EngineSpec) -> Self {
        let mut rng = Rng::new(0x51_4E5);
        let omega_max = spec.redline.max(60.0) * PI / 30.0;
        let (mut turbo, mut roots) = (None, None);
        match spec.induction {
            Induction::Natural => {}
            Induction::Turbo { boost_bar, spool, whistle, valve } => {
                turbo = Some(Turbo::new(boost_bar, spool, whistle, valve, spec.family == Family::Vee));
            }
            Induction::Roots { boost_bar, ratio, lobes, whine } => {
                roots = Some(Roots::new(boost_bar, ratio, lobes.max(1.0), whine, omega_max));
            }
        }
        let (mut prop, mut road) = (None, None);
        match spec.load {
            Load::Vehicle { squeal, .. } => road = Some(Road::new(squeal)),
            Load::Propeller { gear, blades, level } => {
                prop = Some(Prop::new(gear, blades, level, omega_max, &mut rng));
            }
        }
        let (gears, starter) = (Gears::new(spec, omega_max), Starter::new(spec));
        Voices { rng, tick: 0, turbo, roots, gears, starter, prop, road }
    }

    /// One simulation step (at SR).
    pub fn step(&mut self, e: &EngineState, d: &DriveState) -> VoiceOut {
        let rng = &mut self.rng;
        if self.tick == 0 {
            self.tick = TICK;
            if let Some(t) = &mut self.turbo {
                t.control(e, rng);
            }
            if let Some(r) = &mut self.roots {
                r.control(e, rng);
            }
            self.gears.control(e, d);
            self.starter.control(e);
            if let Some(p) = &mut self.prop {
                p.control(e);
            }
            if let Some(r) = &mut self.road {
                r.control(d, rng);
            }
        }
        self.tick -= 1;

        let omega = fin(e.omega, 0.0, 3000.0);
        VoiceOut {
            intake: self.turbo.as_mut().map_or(0.0, |t| t.step(rng))
                + self.roots.as_mut().map_or(0.0, |r| r.step(omega, rng)),
            mech: self.gears.step(omega, e, d) + self.starter.step(rng),
            prop: self.prop.as_mut().map_or(0.0, |p| p.step(omega, rng)),
            road: self.road.as_mut().map_or(0.0, |r| r.step(rng)),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rms(x: &[f64]) -> f64 {
        (x.iter().map(|v| v * v).sum::<f64>() / x.len() as f64).sqrt()
    }

    /// Hann-windowed amplitude of one frequency.
    fn tone_at(x: &[f64], hz: f64) -> f64 {
        let (mut re, mut im) = (0.0, 0.0);
        for (i, v) in x.iter().enumerate() {
            let w = 1.0 - (TAU * i as f64 / x.len() as f64).cos();
            let (s, c) = (TAU * hz * i as f64 * DT).sin_cos();
            re += v * w * c;
            im += v * w * s;
        }
        2.0 * re.hypot(im) / x.len() as f64
    }

    fn engine(rpm: f64, throttle: f64, turbo: f64, boost_pa: f64) -> EngineState {
        let load = throttle * rpm / 7000.0;
        EngineState { rpm, omega: rpm * PI / 30.0, throttle, load, turbo, boost_pa, running: true, ..Default::default() }
    }

    fn turbo_spec(valve: DumpValve) -> EngineSpec {
        EngineSpec {
            induction: Induction::Turbo { boost_bar: 1.0, spool: 1.0, whistle: 1.0, valve },
            ..Default::default()
        }
    }

    /// A second at `spin` and full throttle, then a lift. Returns the intake voice after the lift.
    fn lift(valve: DumpValve, spin: f64) -> (f64, Vec<f64>) {
        let mut v = Voices::new(&turbo_spec(valve));
        let d = DriveState::default();
        let mut out = Vec::new();
        for i in 0..(2.0 * SR) as usize {
            let t = i as f64 * DT - 1.0;
            let throttle = (1.0 - t.max(0.0) * 25.0).max(0.0);
            let spin = spin * (-t.max(0.0) * 1.5).exp();
            out.push(v.step(&engine(5500.0, throttle, spin, 1e5 * spin * spin * throttle), &d).intake);
        }
        let (before, after) = out.split_at(SR as usize);
        (rms(&before[before.len() / 2..]), after.to_vec())
    }

    #[test]
    fn a_dead_car_is_silent() {
        for spec in [EngineSpec::default(), turbo_spec(DumpValve::BlowOff)] {
            let mut v = Voices::new(&spec);
            for _ in 0..20_000 {
                let o = v.step(&EngineState::default(), &DriveState::default());
                assert!(o.intake.abs() < 1e-3 && o.mech == 0.0 && o.prop == 0.0 && o.road == 0.0);
            }
        }
    }

    #[test]
    fn hostile_state_never_escapes() {
        let bad = [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, 1e300, -1e300, 0.0];
        let roots = Induction::Roots { boost_bar: 0.8, ratio: 2.1, lobes: 6.0, whine: 1.0 };
        let prop = Load::Propeller { gear: 0.5, blades: 4, level: 1.0 };
        let specs = [
            turbo_spec(DumpValve::Flutter),
            EngineSpec { induction: roots, load: prop, ..Default::default() },
        ];
        for spec in specs {
            let mut v = Voices::new(&spec);
            for i in 0..60_000 {
                let b = |k: usize| bad[(i / 997 + k) % bad.len()];
                let e = EngineState { omega: b(0), throttle: b(1), boost_pa: b(2), turbo: b(3), load: b(4), torque_nm: b(5), ..Default::default() };
                let d = DriveState { speed: b(1), wheel_speed: b(2), slip: b(3), shaft_omega: b(4), shaft_nm: b(0), clunk: b(5), gear: 200, ..Default::default() };
                let o = v.step(&e, &d);
                assert!([o.intake, o.mech, o.prop, o.road].iter().all(|x| x.abs() < 60.0), "{o:?}");
            }
        }
    }

    #[test]
    fn partials_stop_before_they_can_alias() {
        for hz in [700.0, 2900.0, 7300.0, 15_100.0, 30_000.0] {
            let mut t = Tone::<14>::new();
            let y: Vec<f64> = (0..96_000)
                .map(|i| {
                    if i % TICK == 0 {
                        t.aim(hz, |k| 1.0 / k as f64);
                    }
                    t.run(hz, 0.0)
                })
                .skip(9_600)
                .collect();
            // What a naive bank would fold back or leave above the audible band.
            for k in 1..=14 {
                let f = hz * k as f64;
                let folded = (f - SR * (f / SR).round()).abs();
                if f > 19_500.0 {
                    assert!(tone_at(&y, folded) < 1e-4, "{hz} Hz, partial {k}");
                }
            }
            if hz < 16_000.0 {
                assert!((tone_at(&y, hz) - 1.0).abs() < 0.01);
            } else {
                assert!(rms(&y) < 1e-6);
            }
        }
    }

    #[test]
    fn dump_valve_answers_a_lift_in_proportion_to_boost() {
        let window = (0.12 * SR) as usize;
        let (whistle, full) = lift(DumpValve::BlowOff, 1.0);
        let (_, half) = lift(DumpValve::BlowOff, 0.65);
        let (_, none) = lift(DumpValve::BlowOff, 0.2);
        let (full_l, half_l) = (rms(&full[..window]), rms(&half[..window]));
        assert!(full_l > 2.0 * whistle && full_l < 0.6, "{full_l} against {whistle}");
        assert!(half_l < 0.6 * full_l && half_l > 0.1 * full_l, "{half_l}");
        assert!(rms(&none[..window]) < 0.02);
        assert!(rms(&full[(0.7 * SR) as usize..]) < 0.05 * full_l, "it must end");
    }

    #[test]
    fn surge_flutters_and_slows_down() {
        let (_, y) = lift(DumpValve::Flutter, 1.0);
        let mut env = OnePole::new(60.0);
        let e: Vec<f64> = y.iter().map(|x| env.lp(x.abs())).collect();
        let mut peaks = Vec::new();
        for i in 1000..e.len() - 1000 {
            if e[i] > 0.012 && e[i - 1000..i + 1000].iter().all(|x| *x <= e[i]) {
                peaks.push(i as f64 * DT);
            }
        }
        assert!((6..30).contains(&peaks.len()), "{peaks:?}");
        let rate = 1.0 / (peaks[3] - peaks[0]) * 3.0;
        assert!((15.0..35.0).contains(&rate), "{rate} chops a second");
    }

    #[test]
    fn gear_whine_sits_on_the_tooth_mesh() {
        let mut spec = EngineSpec::default();
        spec.voice.gear_whine = 1.0;
        let mut v = Voices::new(&spec);
        let e = engine(6000.0, 1.0, 0.0, 0.0);
        let mut run = |nm: f64| {
            let d = DriveState { shaft_omega: 600.0, shaft_nm: nm, gear: 3, gears: 6, ..Default::default() };
            (0..60_000).map(|_| v.step(&e, &d).mech).skip(12_000).collect::<Vec<_>>()
        };
        let mesh = 600.0 / TAU * TEETH[3];
        let (pull, coast) = (run(200.0), run(-50.0));
        let (a, b) = (tone_at(&pull, mesh), tone_at(&coast, mesh));
        assert!(a > 0.05 && a > 100.0 * tone_at(&pull, mesh * 1.27), "{a}");
        assert!(b < 0.5 * a, "overrun is quieter: {b}");
        // Sidebands one shaft turn away, relative to the carrier.
        let side = |y: &[f64], carrier: f64| tone_at(y, mesh + 600.0 / TAU) / carrier;
        assert!(side(&coast, b) > 2.0 * side(&pull, a));
    }

    #[test]
    fn clunk_rings_and_stops() {
        let mut v = Voices::new(&EngineSpec::default());
        let mut y = Vec::new();
        for i in 0..SR as usize {
            let d = DriveState { clunk: if i == 100 { 1.0 } else { 0.0 }, ..Default::default() };
            y.push(v.step(&EngineState::default(), &d).mech);
        }
        let peak = y.iter().fold(0.0f64, |a, x| a.max(x.abs()));
        assert!((0.1..0.8).contains(&peak), "{peak}");
        assert!(rms(&y[(0.4 * SR) as usize..]) < 1e-3 * peak);
    }

    #[test]
    fn propeller_beats_at_blade_pass_and_hardens_with_speed() {
        let load = Load::Propeller { gear: 0.5, blades: 3, level: 1.0 };
        let mut v = Voices::new(&EngineSpec { redline: 3000.0, load, ..Default::default() });
        let mut run = |rpm: f64| {
            let e = engine(rpm, 1.0, 0.0, 0.0);
            (0..120_000).map(|_| v.step(&e, &DriveState::default()).prop).skip(24_000).collect::<Vec<_>>()
        };
        let (slow, fast) = (run(1200.0), run(3000.0));
        // Hz of blade passing: rpm / 60 * 0.5 * 3
        let slope = |y: &[f64], f: f64| tone_at(y, 8.0 * f) / tone_at(y, f);
        assert!(tone_at(&fast, 75.0) > 0.3 && tone_at(&slow, 30.0) > 10.0 * tone_at(&slow, 45.0));
        assert!(slope(&fast, 75.0) > 5.0 * slope(&slow, 30.0));
        assert!((0.5..1.1).contains(&rms(&fast)) && rms(&slow) < 0.3 * rms(&fast));
    }

    #[test]
    fn tyres_need_sliding_and_wind_needs_speed() {
        let mut v = Voices::new(&EngineSpec::default());
        let e = EngineState::default();
        let mut run = |speed: f64, wheel_speed: f64, slip: f64| {
            let d = DriveState { speed, wheel_speed, slip, ..Default::default() };
            let y: Vec<f64> = (0..96_000).map(|_| v.step(&e, &d).road).collect();
            rms(&y[48_000..])
        };
        let (town, fast, spin) = (run(14.0, 14.0, 0.02), run(56.0, 56.0, 0.02), run(14.0, 24.0, 0.42));
        assert!(town > 0.005 && town < 0.05, "{town}");
        assert!(fast > 4.0 * town && fast < 0.35, "{fast}");
        assert!(spin > 5.0 * town && spin < 0.5, "{spin}");
        run(0.0, 0.0, 0.0);
        assert!(run(0.0, 0.0, 0.0) < 1e-6);
    }
}
