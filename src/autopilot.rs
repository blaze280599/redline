//! A driver who shows off an engine: idles, blips, launches, runs through the gears, lifts off,
//! brakes, cruises, stops, and starts over a little differently.
//!
//! Each round is a short list of [`Act`]s. Every act watches the telemetry to decide when it is
//! done and has a time limit, so the show goes on whatever the engine or the user does.

use crate::dsp::Rng;
use crate::rig::Telemetry;
use crate::spec::{EngineSpec, Fuel, Load};
use crate::types::Controls;

/// What the autopilot wants this tick.
#[derive(Clone, Copy, Debug, Default)]
pub struct Plan {
    pub controls: Controls,
    /// -1, 0, +1
    pub shift: i32,
    pub toggle_ignition: bool,
}

/// Rev levels are 0 = idle .. 1 = redline, times are seconds.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Act {
    Idle { secs: f64 },
    Blip { to: f64, gas: f64 },
    /// Bounce off the rev limiter.
    Limiter { secs: f64 },
    /// Hold these revs with the throttle alone.
    Hold { revs: f64, secs: f64 },
    /// Into the pull-away gear.
    Engage,
    /// Stand on both pedals, then let go of the brake.
    Launch { secs: f64 },
    /// Full gas, or the given part of it, up through the gears.
    Pull { gas: f64, top: u8, secs: f64 },
    /// Off the gas, in gear.
    Lift { secs: f64 },
    /// Tickle the gas on the overrun.
    Pops { left: u8 },
    /// Brake to this share of the top speed, changing down on the way.
    Brake { pedal: f64, to: f64 },
    Cruise { secs: f64 },
    /// Brake to a standstill and find neutral.
    Stop { pedal: f64 },
}

struct Car {
    /// m/s
    vmax: f64,
    gears: u8,
    /// Typical ratio between neighbouring gears.
    step: f64,
    sporty: bool,
}

pub struct Autopilot {
    idle: f64,
    redline: f64,
    diesel: bool,
    car: Option<Car>,
    rng: Rng,
    round: u32,
    acts: Vec<Act>,
    at: usize,
    /// Seconds into this round.
    clock: f64,
    /// Seconds into this act, and a second clock for its phases.
    t: f64,
    phase: u8,
    phase_t: f64,
    gas: f64,
    wait: f64,
    /// Where in the rev range the next gear change happens.
    shift_at: f64,
    traction: bool,
    speed: f64,
    revs_were: f64,
    silent: f64,
}

impl Autopilot {
    pub fn new(spec: &EngineSpec) -> Self {
        let diesel = spec.fuel == Fuel::Diesel;
        let car = match spec.load {
            Load::Propeller { .. } => None,
            Load::Vehicle { mass, vmax, gears, spread, .. } => Some(Car {
                vmax: vmax / 3.6,
                gears: gears.max(1),
                step: spread.powf(1.0 / f64::from(gears.max(2) - 1)),
                sporty: !diesel && mass < 3000.0,
            }),
        };
        // Different engines get different shows, but each always the same one.
        let seed = spec.id.bytes().fold(7, |h: u64, b| h.wrapping_mul(131) + u64::from(b));
        Autopilot {
            idle: spec.idle,
            redline: spec.redline,
            diesel,
            car,
            rng: Rng::new(seed),
            round: 0,
            acts: Vec::with_capacity(48),
            at: 0,
            clock: 0.0,
            t: 0.0,
            phase: 0,
            phase_t: 0.0,
            gas: 0.0,
            wait: 0.0,
            shift_at: 0.95,
            traction: true,
            speed: 0.0,
            revs_were: 0.0,
            silent: 0.0,
        }
    }

    pub fn tick(&mut self, dt: f64, t: &Telemetry) -> Plan {
        let mut plan = Plan::default();
        self.wait -= dt;
        if !t.engine.running {
            return self.wake(dt, t, plan);
        }
        self.silent = 0.0;
        if self.at >= self.acts.len() {
            self.compose(t);
        }
        let act = self.acts[self.at];
        self.t += dt;
        self.clock += dt;
        self.phase_t += dt;
        let done = self.play(act, dt, t, &mut plan) || self.t > 30.0;
        plan.controls.traction = self.traction;
        if plan.shift != 0 {
            self.wait = 0.28 + 0.1 * self.rng.uni();
            self.shift_at = if self.diesel { 0.74 } else { 0.945 } + 0.035 * self.rng.uni();
        }
        self.revs_were = self.revs(t);
        if done {
            self.at += 1;
            // Quick cars get through their round quickly: another corner before cruising home.
            if self.clock < 25.0 && matches!(self.acts.get(self.at), Some(Act::Cruise { .. })) {
                let corner = self.acts.iter().position(|a| matches!(a, Act::Brake { .. }));
                self.at = corner.unwrap_or(self.at);
            }
            self.t = 0.0;
            self.next_phase(0);
        }
        plan
    }

    /// Ignition on, then hands off until it runs. A fresh round follows.
    fn wake(&mut self, dt: f64, t: &Telemetry, mut plan: Plan) -> Plan {
        self.acts.clear();
        self.at = 0;
        self.silent += dt;
        let stuck = t.drive.ignition && self.silent > 15.0;
        if (!t.drive.ignition || stuck) && self.wait <= 0.0 {
            plan.toggle_ignition = true;
            self.wait = 0.6;
            self.silent = 0.0;
        }
        plan
    }

    fn revs(&self, t: &Telemetry) -> f64 {
        (t.engine.rpm - self.idle) / (self.redline - self.idle)
    }

    fn next_phase(&mut self, phase: u8) {
        self.phase = phase;
        self.phase_t = 0.0;
    }

    /// Somewhere between `a` and `b`.
    fn some(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * self.rng.uni()
    }

    // ---- the programme --------------------------------------------------------------------------

    fn compose(&mut self, t: &Telemetry) {
        self.acts.clear();
        self.at = 0;
        self.t = 0.0;
        self.clock = 0.0;
        self.next_phase(0);
        self.round += 1;
        self.traction = true;
        self.shift_at = if self.diesel { 0.76 } else { 0.96 };
        match self.car {
            None => self.compose_flight(),
            Some(Car { gears, sporty, .. }) => {
                let moving = t.drive.speed > 3.0;
                if !moving {
                    if t.drive.gear > 0 {
                        self.acts.push(Act::Stop { pedal: 0.5 });
                    }
                    self.warm_up(sporty);
                }
                self.compose_drive(gears, sporty, moving);
            }
        }
    }

    fn warm_up(&mut self, sporty: bool) {
        let first = self.round == 1;
        let secs = if first { self.some(1.4, 1.9) } else { self.some(2.2, 3.6) };
        self.acts.push(Act::Idle { secs });
        let blips = 2 + self.rng.next_u64() % 3;
        for i in 0..blips {
            let to = self.some(0.22, 0.4) + 0.13 * i as f64;
            let gas = self.some(0.4, 0.6) + 0.12 * i as f64;
            self.acts.push(Act::Blip { to, gas });
        }
        if first || self.rng.uni() < 0.5 {
            let secs = self.some(0.5, 0.9);
            self.acts.push(Act::Limiter { secs });
        }
        let secs = self.some(0.7, 1.2);
        self.acts.push(Act::Idle { secs });
        self.acts.push(Act::Engage);
        if sporty {
            self.traction = first || self.rng.uni() < 0.6;
            let secs = self.some(0.9, 1.5);
            self.acts.push(Act::Launch { secs });
        }
    }

    fn compose_drive(&mut self, gears: u8, sporty: bool, moving: bool) {
        let share = |x: f64| ((f64::from(gears) * x).round() as u8).clamp(1, gears);
        let (mid, high) = (share(if gears > 8 { 0.7 } else { 0.6 }), share(0.75));
        let long = if sporty { 13.0 } else { 20.0 };
        self.acts.push(Act::Pull { gas: 1.0, top: high, secs: if moving { 7.0 } else { long } });
        let secs = self.some(1.6, 2.4);
        self.acts.push(Act::Lift { secs });
        // Into a corner and out again, once or twice.
        for _ in 0..1 + self.rng.next_u64() % 2 {
            if sporty && self.rng.uni() < 0.6 {
                self.acts.push(Act::Pops { left: 2 });
            }
            let hard = if sporty { 0.75 } else { 0.5 };
            let (pedal, to) = (self.some(0.6 * hard, hard), self.some(0.18, 0.28));
            self.acts.push(Act::Brake { pedal, to });
            let gas = self.some(0.75, 1.0);
            let secs = self.some(4.0, 6.0);
            self.acts.push(Act::Pull { gas, top: mid, secs });
            let secs = self.some(0.9, 1.6);
            self.acts.push(Act::Lift { secs });
        }
        let secs = self.some(5.0, 7.5);
        self.acts.push(Act::Cruise { secs });
        // Lean on it in the tall gear first, then kick down and go.
        let (gas, secs) = (self.some(0.55, 0.8), self.some(1.5, 2.5));
        self.acts.push(Act::Pull { gas, top: 0, secs });
        let secs = self.some(5.0, 7.0);
        self.acts.push(Act::Pull { gas: 1.0, top: (high + 1).min(gears), secs });
        let secs = self.some(1.2, 2.2);
        self.acts.push(Act::Lift { secs });
        let pedal = if sporty { self.some(0.4, 0.65) } else { self.some(0.3, 0.45) };
        self.acts.push(Act::Stop { pedal });
    }

    fn compose_flight(&mut self) {
        let secs = self.some(1.5, 2.5);
        self.acts.push(Act::Idle { secs });
        let to = self.some(0.25, 0.4);
        self.acts.push(Act::Blip { to, gas: 0.45 });
        let revs = self.some(0.22, 0.32);
        self.acts.push(Act::Hold { revs, secs: 6.0 });
        // Run-up and magneto check.
        let revs = self.some(0.5, 0.6);
        self.acts.push(Act::Hold { revs, secs: 5.5 });
        let secs = self.some(2.0, 3.0);
        self.acts.push(Act::Idle { secs });
        let secs = self.some(11.0, 14.0);
        self.acts.push(Act::Pull { gas: 1.0, top: 0, secs });
        let revs = self.some(0.8, 0.86);
        self.acts.push(Act::Hold { revs, secs: 7.0 });
        let (revs, secs) = (self.some(0.6, 0.7), self.some(8.0, 11.0));
        self.acts.push(Act::Hold { revs, secs });
        let secs = self.some(2.0, 3.0);
        self.acts.push(Act::Lift { secs });
        for _ in 0..1 + self.rng.next_u64() % 2 {
            let (revs, secs) = (self.some(0.3, 0.45), self.some(1.5, 2.5));
            self.acts.push(Act::Hold { revs, secs });
            let secs = self.some(1.2, 2.0);
            self.acts.push(Act::Lift { secs });
        }
    }

    // ---- one act ----------------------------------------------------------------------------------

    /// Fill in the pedals and lever for this instant; true when the act is over.
    fn play(&mut self, act: Act, dt: f64, t: &Telemetry, plan: &mut Plan) -> bool {
        let revs = self.revs(t);
        let rising = ((revs - self.revs_were) / dt.max(1e-4)).max(0.0);
        let drive = &t.drive;
        let free = !drive.shifting && self.wait <= 0.0;
        let c = &mut plan.controls;
        match act {
            Act::Idle { secs } => self.t > secs && (revs < 0.12 || self.t > secs + 1.5),
            Act::Blip { to, gas } => match self.phase {
                0 => {
                    c.throttle = gas;
                    // The foot needs a moment to come off, so go by where the revs are heading.
                    if revs + rising * 0.07 > to || self.phase_t > 0.9 {
                        self.next_phase(1);
                    }
                    false
                }
                _ => revs < 0.10 + 0.2 * to || self.phase_t > 1.6,
            },
            Act::Limiter { secs } => match self.phase {
                0 => {
                    c.throttle = 1.0;
                    if t.engine.limiter || revs > 0.97 || self.phase_t > 3.0 {
                        self.next_phase(1);
                    }
                    false
                }
                1 => {
                    c.throttle = 1.0;
                    if self.phase_t > secs {
                        self.next_phase(2);
                    }
                    false
                }
                _ => revs < 0.3 || self.phase_t > 2.5,
            },
            Act::Hold { revs: to, secs } => {
                if self.t <= dt {
                    self.gas = 0.15 + 0.5 * to * to;
                }
                self.gas = (self.gas + (to - revs) * 0.5 * dt).clamp(0.0, 1.0);
                c.throttle = (self.gas + (to - revs) * 1.2).clamp(0.0, 1.0);
                self.t > secs
            }
            Act::Engage => {
                c.brake = 0.4;
                let gear = self.pull_away_gear();
                if free && drive.gear < gear {
                    plan.shift = 1;
                }
                drive.gear >= gear && free && self.t > 0.4
            }
            Act::Launch { secs } => {
                c.brake = if self.t < secs + 0.35 { 1.0 } else { 0.0 };
                c.throttle = if self.t > 0.35 { 1.0 } else { 0.0 };
                self.t > secs + 0.35
            }
            Act::Pull { gas, top, secs } => {
                // Squeeze the pedal down when already rolling, stamp on it from a launch.
                let press = if drive.speed > 5.0 { 2.2 } else { 8.0 };
                self.gas = if self.t <= dt { 0.25 } else { (self.gas + press * dt).min(gas) };
                c.throttle = self.gas;
                if self.car.is_none() {
                    return self.t > secs;
                }
                // `rising` jumps about with the firing pulses; the limiter is the backstop.
                let ripe = revs > self.shift_at || (t.engine.limiter && revs > 0.85);
                let settled = drive.gear == 0 || !drive.clutch_slipping;
                if free && ripe && settled && drive.gear < top {
                    plan.shift = 1;
                }
                if top > 0 && gas == 1.0 && self.t < 1.2 && revs < 0.45 && drive.speed > 5.0 {
                    plan.shift = self.change_down(t, free);
                }
                (free && drive.gear >= top && ripe && self.t > 0.5) || self.t > secs
            }
            Act::Lift { secs } => self.t > secs || revs < 0.12,
            Act::Pops { left } => {
                let on = 0.13;
                c.throttle = if self.phase_t < on { 0.45 } else { 0.0 };
                if self.phase_t > on + 0.45 {
                    let phase = self.phase + 1;
                    self.next_phase(phase);
                }
                self.phase >= left || revs < 0.2
            }
            Act::Brake { pedal, to } => {
                c.brake = pedal;
                plan.shift = self.change_down(t, free);
                let vmax = self.car.as_ref().map_or(1.0, |c| c.vmax);
                drive.speed < to * vmax && !drive.shifting
            }
            Act::Cruise { secs } => {
                if self.t <= dt {
                    self.speed = drive.speed.max(4.0);
                    self.gas = 0.25;
                }
                let gears = self.car.as_ref().map_or(0, |c| c.gears);
                let high = if self.diesel { 0.66 } else { 0.46 };
                if free && self.phase_t > 0.5 {
                    if revs > high && drive.gear < gears {
                        plan.shift = 1;
                    } else if revs < 0.15 && drive.gear > 1 {
                        plan.shift = -1;
                    }
                    if plan.shift != 0 {
                        self.next_phase(0);
                    }
                }
                let off = (self.speed - drive.speed) / self.speed;
                self.gas = (self.gas + off * 0.6 * dt).clamp(0.05, 0.7);
                c.throttle = (self.gas + 2.5 * off).clamp(0.03, 0.8);
                self.t > secs
            }
            Act::Stop { pedal } => {
                let moving = drive.speed > 0.15;
                // Ease off at the end, as one does, so the car does not nod.
                c.brake = if drive.speed > 2.0 { pedal } else { 0.6 * pedal };
                if moving {
                    plan.shift = self.change_down(t, free);
                } else if free && drive.gear > 0 {
                    plan.shift = -1;
                }
                !moving && drive.gear == 0 && !drive.shifting
            }
        }
    }

    /// Lorries do not need their crawler gears.
    fn pull_away_gear(&self) -> u8 {
        self.car.as_ref().map_or(0, |c| if c.gears > 8 { 3 } else { 1 })
    }

    /// -1 when it is time for a lower gear under braking.
    fn change_down(&self, t: &Telemetry, free: bool) -> i32 {
        let Some(car) = &self.car else { return 0 };
        let rpm = t.drive.shaft_omega * 30.0 / std::f64::consts::PI;
        let after = (rpm * car.step * 1.12 - self.idle) / (self.redline - self.idle);
        let ready = free && t.drive.gear > 1 && after < if self.diesel { 0.72 } else { 0.78 };
        -i32::from(ready)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drivetrain::bench::*;
    use crate::SR;

    #[derive(Debug, Default)]
    struct Seen {
        idle: f64,
        limiter: f64,
        overrun: f64,
        cruise: f64,
        full: f64,
        brake: f64,
        top_gear: u8,
        upshifts: u32,
        downshifts: u32,
        kmh: f64,
        rounds: u32,
        round_secs: Vec<f64>,
        first_roar: f64,
        rejected: u32,
    }

    /// Lets the autopilot drive as `live.rs` does, one tick per 64 output frames.
    fn show(b: &mut Bench, pilot: &mut Autopilot, seconds: f64, spec: &EngineSpec) -> Seen {
        let mut s = Seen { first_roar: f64::MAX, ..Default::default() };
        let (begin, mut round_began) = (b.time, b.time);
        let dt = 128.0 / SR;
        let mut round = pilot.round;
        while b.time - begin < seconds {
            let plan = pilot.tick(dt, &b.telemetry());
            if plan.toggle_ignition {
                let on = b.drive.state().ignition;
                b.drive.set_ignition(!on);
            }
            if plan.shift != 0 && b.shift(plan.shift) != crate::types::ShiftResult::Ok {
                s.rejected += 1;
            }
            b.c = plan.controls;
            let gear = b.gear();
            for _ in 0..128 {
                b.step();
            }
            if pilot.round != round {
                if round > 0 {
                    s.round_secs.push(((b.time - round_began) * 10.0).round() / 10.0);
                }
                round = pilot.round;
                round_began = b.time;
            }
            s.rounds = pilot.round;
            s.upshifts += u32::from(b.gear() > gear);
            s.downshifts += u32::from(b.gear() < gear);
            s.top_gear = s.top_gear.max(b.gear());
            s.kmh = s.kmh.max(b.kmh());
            let (e, d) = (&b.engine.st, b.drive.state());
            let r = e.rpm / spec.redline;
            let count = |hit: bool, x: &mut f64| *x += if hit { dt } else { 0.0 };
            count(d.gear == 0 && d.pedal < 0.01 && e.rpm < spec.idle * 1.3, &mut s.idle);
            count(e.limiter, &mut s.limiter);
            count(d.gear > 0 && d.pedal < 0.01 && r > 0.4 && d.speed > 5.0, &mut s.overrun);
            count(d.gear > 1 && (0.05..0.6).contains(&d.pedal) && d.speed > 5.0, &mut s.cruise);
            count(d.pedal > 0.95, &mut s.full);
            count(d.brake > 0.3 && d.speed > 1.0, &mut s.brake);
            if r > 0.6 {
                s.first_roar = s.first_roar.min(b.time - begin);
            }
        }
        s
    }

    #[test]
    fn shows_everything_and_never_stalls() {
        for spec in cars() {
            let mut b = Bench::new(&spec);
            let mut pilot = Autopilot::new(&spec);
            let s = show(&mut b, &mut pilot, 200.0, &spec);
            println!("{}: {s:.1?}", spec.id);
            assert_eq!(b.stalls, 0, "{}", spec.id);
            assert!(s.idle > 4.0 && s.limiter > 0.5 && s.overrun > 4.0 && s.cruise > 4.0, "{}", spec.id);
            assert!(s.full > 20.0 && s.brake > 5.0 && s.top_gear >= 4, "{}", spec.id);
            assert!(s.upshifts > 8 && s.downshifts > 8 && s.rejected == 0, "{}", spec.id);
            assert!(s.first_roar < 10.0, "{}", spec.id);
            assert!(s.round_secs.len() >= 3);
            assert!(s.round_secs.iter().all(|t| (40.0..80.0).contains(t)), "{} {:?}", spec.id, s.round_secs);
        }
    }

    #[test]
    fn flies_a_propeller() {
        let spec = prop();
        let mut b = Bench::new(&spec);
        let mut pilot = Autopilot::new(&spec);
        let s = show(&mut b, &mut pilot, 150.0, &spec);
        println!("{s:.1?}");
        assert!(b.stalls == 0 && s.idle > 3.0 && s.full > 14.0 && s.upshifts == 0);
        assert!(s.first_roar < 13.0 && s.round_secs.iter().all(|t| (45.0..75.0).contains(t)));
    }

    #[test]
    fn copes_with_any_starting_state() {
        for spec in cars() {
            for case in 0..4 {
                let mut b = Bench::new(&spec);
                match case {
                    0 => b.drive.set_ignition(false), // engine still turning
                    1 => {
                        b.drive.set_ignition(false);
                        b.run(5.0);
                    }
                    2 => {
                        // Flat out, somewhere up the gears.
                        b.c.automatic = true;
                        b.c.throttle = 1.0;
                        b.run(9.0);
                    }
                    _ => {
                        // Standing in a silly gear.
                        for _ in 0..3 {
                            b.shift(1);
                        }
                        b.run(1.0);
                    }
                }
                b.stalls = 0;
                let mut pilot = Autopilot::new(&spec);
                let s = show(&mut b, &mut pilot, 60.0, &spec);
                assert_eq!(b.stalls, 0, "{} case {case}", spec.id);
                assert!(s.full > 3.0 && s.overrun > 0.5, "{} case {case}: {s:?}", spec.id);
                assert!(s.first_roar < if case < 2 { 18.0 } else { 12.0 }, "{} case {case}: {:.1}", spec.id, s.first_roar);
            }
        }
    }

    #[test]
    fn rounds_differ_but_repeat_exactly() {
        let spec = sports();
        let run = |seconds| {
            let mut b = Bench::new(&spec);
            let mut pilot = Autopilot::new(&spec);
            let s = show(&mut b, &mut pilot, seconds, &spec);
            (b.engine.st.omega, s.round_secs)
        };
        let (a, rounds) = run(150.0);
        assert_eq!(a, run(150.0).0);
        assert!(rounds[0] != rounds[1]);
    }
}
