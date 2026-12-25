//! One combustion chamber: volume, gas state, valves, burn.

use super::control::Control;
use super::gas::{BurnCurves, Side, Timing, choked, choked_at, orifice};
use super::intake::{Intake, K_INTAKE, T_INTAKE};
use crate::dsp::Rng;
use crate::pipes::Network;
use crate::spec::{Cam, Cycle, EngineSpec, Fuel};
use crate::{DT, P_ATM, R_GAS};
use std::f64::consts::PI;

/// Exhaust valve and intake valve effective areas as a share of piston area, at breath 1.
const EXHAUST_AREA: f64 = 0.120;
const INTAKE_AREA: f64 = 0.155;
/// Mean piston speed that a head of breath 1 can feed, m/s. Faster engines get valves to match.
const EASY_SPEED: f64 = 17.0;
/// Heat per kg of stoichiometric mixture, or of air at the smoke limit, J.
fn heat_per_kg(fuel: Fuel) -> f64 {
    match fuel {
        Fuel::Petrol => 2.6e6,
        Fuel::Diesel => 1.85e6,
        Fuel::Nitro => 5.5e6,
    }
}
/// Burn duration fraction at which half the heat is out, for phasing the burn about TDC.
fn half_burn(fuel: Fuel) -> f64 {
    match fuel {
        Fuel::Petrol => 0.487,
        Fuel::Diesel => 0.18,
        Fuel::Nitro => 0.43,
    }
}
/// Gas drawn back in from the exhaust, K
const T_EXHAUST_BACK: f64 = 850.0;
const K_EXHAUST_BACK: f64 = choked_at(T_EXHAUST_BACK);
/// Discharge of an exhaust valve in reverse, relative to forward
const BACKWARDS: f64 = 0.22;
const T_CRANKCASE: f64 = 330.0;
const K_CRANKCASE: f64 = choked_at(T_CRANKCASE);
/// Crankcase compression ratio of a two-stroke.
const CRANKCASE_RATIO: f64 = 1.45;
/// Angle before firing TDC where the charge is measured and the burn is decided, scaled degrees.
const DECIDE: f64 = -75.0;

/// Constants shared by every cylinder.
#[derive(Clone, Debug)]
pub struct Head {
    pub cycle: Cycle,
    pub fuel: Fuel,
    /// Scaled degrees per cycle: 720, or 360 for two-strokes.
    pub span: f64,
    /// Swept and clearance volume of one chamber, m^3
    pub swept: f64,
    clearance: f64,
    pub piston_area: f64,
    crank_r: f64,
    rod: f64,
    wall_area: f64,
    /// Low and high cam
    timing: [Timing; 2],
    /// Effective areas (exhaust, intake) per cam, m^2
    areas: [(f64, f64); 2],
    /// Angles between which the exhaust and the intake can be open at all
    windows: [(f64, f64); 2],
    curves: BurnCurves,
    burn_deg: f64,
    burn_var: f64,
    hiss: f64,
    boosted: bool,
    scavenge_blower: bool,
    /// Heat-release multiplier found by the self-calibration.
    pub heat_scale: f64,
}

impl Head {
    pub fn new(spec: &EngineSpec) -> Head {
        let n = spec.cylinders.len().max(1) as f64;
        // Three faces share a rotor's chamber volume rating.
        let chambers = if spec.cycle == Cycle::Rotary { n / 3.0 } else { n };
        let swept = spec.litres * 1e-3 / chambers;
        let bore = (4.0 * swept * spec.bore_stroke / PI).cbrt();
        let piston_area = PI * bore * bore / 4.0;
        let crank_r = swept / piston_area / 2.0;
        let port = if spec.cycle == Cycle::TwoStroke { (2.2, 1.8) } else { (1.0, 1.0) };
        let needed = 4.0 * crank_r * spec.redline / 60.0 / EASY_SPEED;
        let area = |breath: f64| {
            let breath = breath.max(needed);
            (EXHAUST_AREA * piston_area * breath * port.0, INTAKE_AREA * piston_area * breath * port.1)
        };
        let high = spec.high_cam.map_or(spec.cam, |h| h.1);
        let span = if spec.cycle == Cycle::TwoStroke { 360.0 } else { 720.0 };
        let window = |open: fn(&Cam) -> (f64, f64)| {
            let ((a, b), (c, d)) = (open(&spec.cam), open(&high));
            // An opening that wraps round the end of the cycle just gets no shortcut.
            if b.max(d) > span || spec.cycle == Cycle::TwoStroke { (0.0, span) } else { (a.min(c), b.max(d)) }
        };
        Head {
            cycle: spec.cycle,
            fuel: spec.fuel,
            span,
            windows: [window(|c| (c.evo, c.evc)), window(|c| (c.ivo, c.ivc))],
            swept,
            clearance: swept / (spec.compression - 1.0).max(1.0),
            piston_area,
            crank_r,
            rod: 2.0 * crank_r * spec.rod_ratio.max(1.1),
            wall_area: 2.6 * piston_area,
            timing: [Timing::new(&spec.cam, spec.cycle), Timing::new(&high, spec.cycle)],
            areas: [area(spec.cam.breath), area(high.breath)],
            curves: BurnCurves::new(spec.fuel),
            burn_deg: spec.burn_deg,
            burn_var: spec.burn_var,
            hiss: spec.voice.hiss,
            boosted: spec.induction != crate::spec::Induction::Natural,
            scavenge_blower: matches!(spec.induction, crate::spec::Induction::Roots { .. }),
            heat_scale: 1.0,
        }
    }

    /// Chamber volume at an angle after TDC given by its sine and cosine, m^3
    #[inline]
    fn volume(&self, sin: f64, cos: f64) -> f64 {
        if self.cycle == Cycle::Rotary {
            return self.clearance + self.swept * 0.5 * (1.0 - cos);
        }
        let (r, l) = (self.crank_r, self.rod);
        let s = r * sin;
        self.clearance + self.piston_area * (r + l - r * cos - (l * l - s * s).sqrt())
    }

    /// Effective (exhaust, intake) area at cycle angle `a`, with the cam change-over part-way at `blend`.
    #[inline]
    fn valves(&self, a: f64, blend: f64) -> (f64, f64) {
        let [may_exhale, may_inhale] = self.windows.map(|(from, to)| a > from && a < to);
        if !may_exhale && !may_inhale {
            return (0.0, 0.0);
        }
        let of = |i: usize| {
            let (cam, area) = (&self.timing[i], self.areas[i]);
            let exhaust = if may_exhale { cam.exhaust.at(a) * area.0 } else { 0.0 };
            let intake = if may_inhale { cam.intake.at(a) * area.1 } else { 0.0 };
            (exhaust, intake)
        };
        if blend <= 0.0 {
            return of(0);
        }
        let (lo, hi) = (of(0), of(1));
        (lo.0 + (hi.0 - lo.0) * blend, lo.1 + (hi.1 - lo.1) * blend)
    }

    /// Exhaust gas that valve overlap lets back in per cycle at `omega` with a pumped-down manifold,
    /// as a share of the swept volume at atmospheric density.
    pub fn overlap_fill(&self, omega: f64, stretch: f64) -> f64 {
        if self.cycle == Cycle::TwoStroke {
            return 0.0;
        }
        let open: f64 = (0..720).map(|a| self.valves(a as f64, 0.0)).map(|(e, i)| if e * i > 0.0 { e * i / (e + i) } else { 0.0 }).sum();
        let seconds = open.to_radians() / stretch / omega;
        // Choked flow of 850 K gas from one atmosphere, 140 kg/(s m^2).
        0.5 * 140.0 * seconds / (self.swept * 1.15)
    }

    /// J per kg of mixture, calibrated
    pub fn heat_per_kg(&self) -> f64 {
        heat_per_kg(self.fuel) * self.heat_scale
    }

    /// Mean piston speed, m/s
    pub fn piston_speed(&self, omega: f64) -> f64 {
        4.0 * self.crank_r * omega.abs() / (2.0 * PI)
    }
}

/// Lowest chamber pressure the flow equations will believe, Pa
const LOWEST: f64 = 3000.0;
/// Steps between updates of what changes slowly.
pub const SLOW: usize = 16;

/// What every cylinder needs to know about this instant.
#[derive(Clone, Copy, Debug)]
pub struct Instant {
    /// Scaled cycle angle and its sine and cosine
    pub angle: f64,
    pub sin: f64,
    pub cos: f64,
    /// Crank movement this step, rad, and its inverse (0 at a standstill)
    pub dtheta: f64,
    pub per_dtheta: f64,
    /// Every `SLOW` steps
    pub slow: bool,
    /// Heat-transfer coefficient shared part, from piston speed
    pub stir: f64,
    /// Turbulence for the valve jets, about -1..1
    pub noise: f64,
}

/// What a cylinder did this step.
#[derive(Clone, Copy, Debug, Default)]
pub struct Work {
    /// Nm on the crank
    pub torque: f64,
    /// Pa
    pub dp: f64,
    /// kg/s out of the exhaust valve
    pub exhaust: f64,
    /// Unburnt mixture let into the exhaust, kg
    pub unburnt: f64,
    /// Piston crossing the bore at TDC, Pa of gas pressure behind it
    pub slap: f64,
    /// Valves landing on their seats
    pub seats: u32,
}

#[derive(Clone, Copy, Debug, Default)]
struct Burn {
    on: bool,
    /// Degrees after TDC
    start: f64,
    per_deg: f64,
    /// J
    heat: f64,
    premixed: f64,
    done: f64,
}

#[derive(Clone, Debug)]
pub struct Cylinder {
    pub port: usize,
    pub runner: usize,
    /// Firing angle, scaled degrees
    phase: f64,
    sin: f64,
    cos: f64,
    /// Built-in difference in breathing and mixture from the other cylinders
    trim: f64,
    volume: f64,
    per_volume: f64,
    /// Pa absolute
    pub pressure: f64,
    temp: f64,
    mass: f64,
    /// Of `mass`, what can still burn, kg
    fresh: f64,
    /// Burnt gas waiting in the intake port, and fresh charge waiting in the exhaust port, kg
    burnt_in_port: f64,
    fresh_in_header: f64,
    burn: Burn,
    /// Cross-section of the exhaust pipe at the port, m^2
    port_area: f64,
    /// Last flow into the exhaust, m^3/s, and into the runner, kg/s
    ex_flow: f64,
    in_flow: f64,
    crankcase: f64,
    reed: f64,
    last: f64,
    /// For the display
    open: (f64, f64),
}

/// Valve and pipe entry in series: a wide-open valve cannot pass more than the pipe behind it.
#[inline]
fn throat(valve: f64, pipe: f64) -> f64 {
    let r = valve / pipe;
    valve / (1.0 + r * r).sqrt()
}

/// (v0/v1)^gamma for the tiny volume changes of one step; `r` is (v1 - v0) / v1.
#[inline]
fn squeeze(r: f64, gamma: f64) -> f64 {
    1.0 - gamma * r * (1.0 - 0.5 * (gamma - 1.0) * r * (1.0 - (gamma - 2.0) * (1.0 / 3.0) * r))
}

impl Cylinder {
    pub fn new(head: &Head, fire: f64, port: (usize, f64), runner: usize, rng: &mut Rng) -> Cylinder {
        let phase = fire.rem_euclid(head.span);
        let (sin, cos) = phase.to_radians().sin_cos();
        let volume = head.volume(-sin, cos);
        let temp = 400.0;
        let mass = P_ATM * volume / (R_GAS * temp);
        Cylinder {
            port: port.0,
            port_area: port.1,
            runner,
            phase,
            sin,
            cos,
            trim: 1.0 + 0.012 * rng.bi(),
            volume,
            per_volume: 1.0 / volume,
            pressure: P_ATM,
            temp,
            mass,
            fresh: 0.5 * mass,
            burnt_in_port: 0.0,
            fresh_in_header: 0.0,
            burn: Burn::default(),
            ex_flow: 0.0,
            in_flow: 0.0,
            crankcase: P_ATM,
            reed: 0.0,
            last: (-phase).rem_euclid(head.span),
            open: (0.0, 0.0),
        }
    }

    /// K
    pub fn temperature(&self) -> f64 {
        self.temp
    }

    pub fn view(&self, head: &Head) -> crate::types::CylinderView {
        crate::types::CylinderView {
            pressure: self.pressure as f32,
            piston: ((self.volume - head.clearance) / head.swept).clamp(0.0, 1.0) as f32,
            intake: (self.open.1 / head.areas[0].1).clamp(0.0, 1.0) as f32,
            exhaust: (self.open.0 / head.areas[0].0).clamp(0.0, 1.0) as f32,
            flame: if self.burn.on { self.burn.done as f32 } else { 0.0 },
        }
    }

    #[inline]
    pub fn step(
        &mut self,
        head: &Head,
        now: &Instant,
        ctl: &Control,
        ex: &mut Network,
        intake: &mut Intake,
        rng: &mut Rng,
    ) -> Work {
        let mut a = now.angle - self.phase;
        if a < 0.0 {
            a += head.span;
        }
        let half = head.span * 0.5;
        let tdc = if a > half { a - head.span } else { a };
        let before = if self.last > half { self.last - head.span } else { self.last };
        let mut work = Work::default();
        if now.dtheta > 0.0 && before < 0.0 && tdc > before {
            if before < DECIDE && tdc >= DECIDE {
                work.unburnt = self.decide(head, ctl, rng);
            }
            if (0.0..90.0).contains(&tdc) {
                work.slap = self.pressure - P_ATM;
            }
        }
        if head.cycle == Cycle::FourStroke {
            let t = &head.timing[(ctl.cam > 0.5) as usize];
            let passed = |at: f64| self.last < at && a >= at;
            work.seats = passed(t.evc) as u32 + passed(t.ivc) as u32;
        }
        self.last = a;

        let sin = now.sin * self.cos - now.cos * self.sin;
        let cos = now.cos * self.cos + now.sin * self.sin;
        let volume = head.volume(sin, cos);
        self.compress(head, now, volume, tdc, &mut work);

        let (ex_area, in_area) = head.valves(a, ctl.cam);
        self.open = (ex_area, in_area);
        if ex_area > 1e-9 {
            work.exhaust = self.exhaust(head, now, ex, ex_area);
        } else if self.ex_flow != 0.0 {
            ex.set_flow(self.port, self.ex_flow, 0.0);
            self.ex_flow = 0.0;
        }
        if head.cycle == Cycle::TwoStroke && !head.scavenge_blower {
            self.transfer(head, in_area);
            self.reed(head, intake);
        } else if in_area > 1e-9 {
            self.inhale(head, now, intake, in_area);
        } else if self.in_flow != 0.0 {
            intake.set_flow(self.runner, self.in_flow, 0.0);
            self.in_flow = 0.0;
        }
        work
    }

    /// Piston work, heat release, wall loss and ring leakage.
    #[inline]
    fn compress(&mut self, head: &Head, now: &Instant, volume: f64, tdc: f64, work: &mut Work) {
        let p0 = self.pressure;
        let gamma = (1.39 - 6e-5 * (self.temp - 300.0)).clamp(1.25, 1.39);
        let moved = volume - self.volume;
        let per_volume = 1.0 / volume;
        let mut p = p0 * squeeze(moved * per_volume, gamma);
        let under = if head.cycle == Cycle::TwoStroke && !head.scavenge_blower {
            let room = head.swept * CRANKCASE_RATIO / (CRANKCASE_RATIO - 1.0) + head.clearance;
            self.crankcase *= squeeze(-moved / (room - volume), 1.35);
            self.crankcase
        } else {
            P_ATM
        };
        let mut heat = self.burn_step(head, tdc);
        let film = (110.0 + 1.1e-4 * p) * now.stir;
        heat -= film * head.wall_area * (self.temp - 440.0) * DT;
        p += (gamma - 1.0) * heat * per_volume;
        // Blow-by past the rings, so a stopped engine does not hold compression for ever.
        let leak = (p - P_ATM) * 0.6 * DT;
        p -= leak;
        p = p.max(LOWEST);
        if now.slow {
            self.mass = (self.mass * (1.0 - leak * SLOW as f64 / (gamma * p))).max(1e-9);
        }
        work.torque = (0.5 * (p0 + p) - under) * moved * now.per_dtheta;
        work.dp = p - p0;
        self.volume = volume;
        self.per_volume = per_volume;
        self.pressure = p;
        // What the valves do to it later in this step can wait until the next one.
        self.temp = (p * volume / (self.mass * R_GAS)).clamp(200.0, 4500.0);
    }

    /// Heat released this step, J
    #[inline]
    fn burn_step(&mut self, head: &Head, tdc: f64) -> f64 {
        let b = &mut self.burn;
        if !b.on || tdc < b.start {
            return 0.0;
        }
        let u = (tdc - b.start) * b.per_deg;
        let x = if u >= 1.0 {
            b.on = false;
            1.0
        } else {
            let main = head.curves.main.at(u);
            if b.premixed > 0.0 { main + (head.curves.premixed.at(u) - main) * b.premixed } else { main }
        };
        let released = b.heat * (x - b.done).max(0.0);
        b.done = b.done.max(x);
        released
    }

    /// The charge is trapped: decide how it will burn. Returns the mixture that will leave unburnt.
    fn decide(&mut self, head: &Head, ctl: &Control, rng: &mut Rng) -> f64 {
        self.burn.on = false;
        self.fresh_in_header *= 0.2;
        self.burnt_in_port *= 0.9;
        if !ctl.fuelled {
            return 0.0;
        }
        let fresh = (self.fresh / self.mass).clamp(0.0, 1.0);
        let charge = self.fresh * head.heat_scale * heat_per_kg(head.fuel) * self.trim;
        if head.fuel == Fuel::Diesel {
            let quantity = ctl.fuel * if ctl.fires() { 1.0 } else { 0.0 };
            if quantity <= 0.0 {
                return 0.0;
            }
            let duration = head.burn_deg * 1.15;
            self.burn = Burn {
                on: true,
                start: -5.0 - 7.0 * ctl.speed + 1.2 * rng.gauss() * (1.0 - 0.6 * quantity),
                per_deg: 1.0 / duration,
                heat: charge * quantity * (1.0 + head.burn_var * rng.gauss()),
                premixed: (0.42 - 0.30 * quantity) * (1.0 + 0.25 * rng.bi()),
                done: 0.0,
            };
            self.fresh *= 1.0 - 0.9 * quantity;
            return 0.0;
        }

        // Exhaust gas left behind slows the flame and sometimes puts it out: that is the lumpy idle.
        let dilution = ((1.0 - fresh - 0.14) / 0.56).clamp(0.0, 1.0) * ctl.fragile;
        if ctl.cut > 0.0 && rng.uni() < ctl.cut {
            // Fuel is off. A crackle map keeps firing the odd cylinder far too late instead.
            if rng.uni() < ctl.late_fire {
                return self.light(head, ctl, charge * 0.9, 62.0 + 30.0 * rng.uni(), dilution, rng);
            }
            return self.fresh * ctl.late_fire * 0.6;
        }
        let snuffed = rng.uni() < (dilution - 0.70) * 0.25;
        if snuffed || !ctl.fires() {
            return self.fresh;
        }
        // Boost and low speed bring knock, so the spark is held back.
        let knock = if head.boosted { 7.0 * ctl.pressure_ratio.min(1.6) } else { 0.0 };
        let centre = 8.0 + 5.0 * ctl.pressure_ratio.min(1.0) * (1.0 - ctl.speed) + knock + ctl.retard;
        self.light(head, ctl, charge * (1.0 - 0.25 * dilution), centre, dilution, rng)
    }

    /// Start a flame whose half-way point falls at `centre` degrees after TDC.
    fn light(&mut self, head: &Head, ctl: &Control, heat: f64, centre: f64, dilution: f64, rng: &mut Rng) -> f64 {
        // Small cycles burn unsteadily; a dense, clean charge burns nearly the same every time.
        let dense = 1.0 - 0.6 * ctl.pressure_ratio.min(1.0);
        let spread = head.burn_var * (dense + 1.5 * dilution);
        let duration = head.burn_deg * (1.0 + 0.6 * dilution);
        let wobble = (1.0 + 1.3 * spread * rng.gauss()).max(0.4);
        let start = (centre - half_burn(head.fuel) * duration).max(DECIDE + 5.0);
        self.burn = Burn {
            on: true,
            // A slow burn also starts late: the kernel takes longer to catch.
            start: start + 11.0 * (wobble - 1.0),
            per_deg: 1.0 / (duration * wobble),
            heat: heat * (1.0 + 0.55 * spread * rng.gauss()).max(0.1),
            premixed: 0.0,
            done: 0.0,
        };
        self.fresh *= 0.02;
        0.0
    }

    /// kg/s out through the exhaust valve
    #[inline]
    fn exhaust(&mut self, head: &Head, now: &Instant, ex: &mut Network, area: f64) -> f64 {
        let (gauge, z) = ex.port(self.port, self.ex_flow);
        let port = (P_ATM + gauge).max(0.03 * P_ATM);
        let hot = 0.93 * self.temp;
        let out = self.pressure >= port;
        let t_pipe = if out { hot } else { T_EXHAUST_BACK };
        // Volume flow at mean pressure: that is what the linear pipe's compliance is built on.
        let expand = R_GAS * t_pipe / P_ATM;
        let m = orifice(
            Side { p: self.pressure, k: self.choked(out), z: self.stiffness(if out { self.temp } else { T_EXHAUST_BACK }) },
            Side { p: port, k: K_EXHAUST_BACK, z: z * expand },
            // Backwards past a valve head is the hard way through.
            throat(if out { area } else { BACKWARDS * area }, self.port_area),
        );
        let leaving = m * DT;
        if leaving >= 0.0 {
            let purity = (self.fresh / self.mass).clamp(0.0, 1.0);
            // Two-stroke ports aim the charge away from the exhaust, so burnt gas leaves first.
            let share = if head.cycle == Cycle::TwoStroke { purity * purity } else { purity };
            self.fresh_in_header += leaving * share;
            self.fresh = (self.fresh - leaving * share).max(0.0);
            self.lose(leaving);
        } else {
            let back = (-leaving).min(self.fresh_in_header);
            self.fresh_in_header -= back;
            self.fresh += back;
            self.gain(-leaving, T_EXHAUST_BACK);
        }
        // Gas still burning as it leaves goes on swelling in the port.
        let alight = if head.fuel == Fuel::Nitro && self.burn.on { 1.0 + 0.8 * (1.0 - self.burn.done) } else { 1.0 };
        let flow = m * expand * alight * (1.0 + 0.06 * head.hiss * now.noise);
        ex.set_flow(self.port, self.ex_flow, flow);
        self.ex_flow = flow;
        m
    }

    /// `Side::k` of this gas, which takes a root, or anything if it is not leaving.
    #[inline]
    fn choked(&self, leaving: bool) -> f64 {
        if leaving { choked(self.temp) } else { 0.0 }
    }

    /// Pressure lost per kg/s leaving over one step, for gas at `t`.
    #[inline]
    fn stiffness(&self, t: f64) -> f64 {
        1.35 * R_GAS * t * DT * self.per_volume
    }
    #[inline]
    fn lose(&mut self, kg: f64) {
        let p = self.pressure - 1.35 * R_GAS * self.temp * kg * self.per_volume;
        self.mass = (self.mass - kg).max(self.mass * 0.5);
        self.fresh = self.fresh.min(self.mass);
        self.pressure = p.max(LOWEST);
    }
    #[inline]
    fn gain(&mut self, kg: f64, t: f64) {
        self.pressure += 1.35 * R_GAS * t * kg * self.per_volume;
        self.mass += kg;
    }

    /// Intake valve: runner <-> cylinder.
    #[inline]
    fn inhale(&mut self, _head: &Head, now: &Instant, intake: &mut Intake, area: f64) {
        let (port, z) = intake.port(self.runner, self.in_flow);
        let into = port > self.pressure;
        let m = orifice(
            Side { p: self.pressure, k: self.choked(!into), z: self.stiffness(if into { T_INTAKE } else { self.temp }) },
            Side { p: port, k: K_INTAKE, z },
            throat(area, intake.runner_area),
        );
        self.breathe(m);
        let flow = m * (1.0 + 0.05 * now.noise);
        intake.set_flow(self.runner, self.in_flow, flow);
        self.in_flow = flow;
    }

    /// Move `m` kg/s across the intake port (positive = back out), keeping track of what is burnt.
    #[inline]
    fn breathe(&mut self, m: f64) {
        let kg = m * DT;
        if kg >= 0.0 {
            let purity = (self.fresh / self.mass).clamp(0.0, 1.0);
            self.burnt_in_port += kg * (1.0 - purity);
            self.fresh = (self.fresh - kg * purity).max(0.0);
            self.lose(kg);
        } else {
            let burnt = (-kg).min(self.burnt_in_port);
            self.burnt_in_port -= burnt;
            self.fresh += -kg - burnt;
            self.gain(-kg, T_INTAKE + 250.0 * burnt / -kg);
        }
    }

    /// Two-stroke transfer ports: crankcase <-> cylinder.
    #[inline]
    fn transfer(&mut self, head: &Head, area: f64) {
        if area <= 1e-9 {
            return;
        }
        let room = head.swept * CRANKCASE_RATIO / (CRANKCASE_RATIO - 1.0) + head.clearance - self.volume;
        let z = 1.35 * R_GAS * T_CRANKCASE * DT / room;
        let into = self.crankcase > self.pressure;
        let m = orifice(
            Side { p: self.pressure, k: self.choked(!into), z: self.stiffness(if into { T_CRANKCASE } else { self.temp }) },
            Side { p: self.crankcase, k: K_CRANKCASE, z },
            area,
        );
        self.breathe(m);
        self.crankcase = (self.crankcase + z * m).max(3000.0);
    }

    /// Reed valve: runner -> crankcase, one way, with the inertia of the petals.
    #[inline]
    fn reed(&mut self, head: &Head, intake: &mut Intake) {
        let (port, z) = intake.port(self.runner, self.in_flow);
        let lift = ((port - self.crankcase) / 5000.0).clamp(0.0, 1.0);
        self.reed += (lift - self.reed) * DT / 0.0004;
        let mut flow = 0.0;
        if port > self.crankcase && self.reed > 1e-4 {
            let room = head.swept * CRANKCASE_RATIO / (CRANKCASE_RATIO - 1.0) + head.clearance - self.volume;
            let fill = 1.35 * R_GAS * T_INTAKE * DT / room;
            let m = orifice(
                Side { p: self.crankcase, k: K_CRANKCASE, z: fill },
                Side { p: port, k: K_INTAKE, z },
                head.areas[0].1 * 0.8 * self.reed,
            );
            self.crankcase -= fill * m;
            flow = m;
        }
        intake.set_flow(self.runner, self.in_flow, flow);
        self.in_flow = flow;
    }
}
