//! Everything an engine-management box (or a governor, or a carburettor and a prayer) does:
//! throttle plate, idle speed, rev limiter, overrun fuel cut, cam change-over, start and stop.

use crate::dsp::Rng;
use crate::spec::{Cycle, EngineSpec, Fuel};
use crate::types::EngineIn;
use crate::{DT, P_ATM};
use std::cell::Cell;

/// rad/s to rpm
pub const RPM: f64 = 30.0 / std::f64::consts::PI;
/// Choked mass flow of outside air through 1 m^2, kg/s
const CHOKED_FLOW: f64 = 232.0;
/// Share of the fuel's heat that becomes work at idle, before friction.
const IDLE_EFFICIENCY: f64 = 0.30;
/// Late burn at idle, which leaves room to add torque within one firing; degrees.
const IDLE_RETARD: f64 = 16.0;
const MAX_RETARD: f64 = 34.0;
/// Pedal position below which the foot counts as off.
const FOOT_OFF: f64 = 0.02;

/// Facts about the engine the controller needs, found when it is built.
#[derive(Clone, Copy, Debug, Default)]
pub struct Plant {
    /// Torque to overcome at idle: friction plus pumping, Nm
    pub idle_drag: f64,
    /// Indicated torque of a diesel at idle speed with the pump at its stop, Nm
    pub full_torque: f64,
    /// J per kg of mixture after calibration
    pub heat_per_kg: f64,
    /// All plates wide open, m^2
    pub throttle_area: f64,
    /// All chambers, m^3
    pub swept_total: f64,
    /// Manifold pressure used up by exhaust gas drawn back through valve overlap at idle, atmospheres
    pub overlap_fill: f64,
}

#[derive(Clone, Debug)]
pub struct Control {
    diesel: bool,
    /// Has an overrun fuel cut
    injected: bool,
    /// rad/s
    idle: f64,
    redline: f64,
    inertia: f64,
    /// Seconds per working cycle at idle
    idle_cycle: f64,
    /// Shaft rad per working cycle
    cycle_angle: f64,
    two_stroke: bool,
    crackle: f64,
    high_cam_at: f64,
    pub plant: Plant,

    /// Plate (or pump lever) position 0..1
    pub plate: f64,
    /// Effective open area of the plates, bypass included, m^2
    pub area: f64,
    /// Diesel fuel quantity, 0..1 of the smoke limit
    pub fuel: f64,
    /// Share of the redline, 0..1
    pub speed: f64,
    /// Manifold / atmosphere
    pub pressure_ratio: f64,
    /// Extra spark retard, degrees
    pub retard: f64,
    /// Share of events whose fuel is cut on the overrun
    pub cut: f64,
    /// Of those, the share fired very late into the exhaust
    pub late_fire: f64,
    /// Fuel and ignition are on
    pub fuelled: bool,
    /// 1 normally, less when about to stall: how much residual gas is allowed to hurt the burn.
    pub fragile: f64,
    /// 0 = low cam, 1 = high cam
    pub cam: f64,
    high_cam: bool,
    skip: f64,
    /// Fraction of a spark cut owed so far
    owed: Cell<f64>,
    pub limiting: bool,
    limit_hold: f64,
    pub overrun: bool,
    overrun_time: f64,
    /// Seconds of cranking still to go before it catches
    catch_in: f64,
    /// 1 as the engine catches, fading: the flare after a start
    flare: f64,
    /// 0..1: how much the idle controller is in charge
    idling: f64,
    /// Manifold pressure at a settled idle, learned, atmospheres
    resting: f64,
    /// Learned idle torque on top of `idle_drag`, Nm
    trim: f64,
    /// Crank speed averaged over about a cycle, rad/s
    average: f64,
    was: f64,
    /// Smoothed, rad/s^2
    accel: f64,
    pub running: bool,
    pub cranking: bool,
}

fn approach(now: f64, to: f64, per_second: f64) -> f64 {
    let step = per_second * DT;
    now + (to - now).clamp(-step, step)
}

impl Control {
    pub fn new(spec: &EngineSpec) -> Control {
        let idle = spec.idle.max(100.0) / RPM;
        Control {
            diesel: spec.fuel == Fuel::Diesel,
            injected: spec.cycle != Cycle::TwoStroke && spec.fuel == Fuel::Petrol,
            idle,
            redline: spec.redline / RPM,
            inertia: spec.inertia,
            idle_cycle: spec.cycle.degrees().to_radians() / idle,
            cycle_angle: spec.cycle.degrees().to_radians(),
            two_stroke: spec.cycle == Cycle::TwoStroke,
            crackle: spec.voice.crackle,
            high_cam_at: spec.high_cam.map_or(f64::MAX, |h| h.0 / RPM),
            plant: Plant::default(),
            plate: 0.0,
            area: 0.0,
            fuel: 0.0,
            speed: 0.0,
            pressure_ratio: 1.0,
            retard: 0.0,
            cut: 0.0,
            late_fire: 0.0,
            fuelled: false,
            fragile: 1.0,
            cam: 0.0,
            high_cam: false,
            skip: 0.0,
            owed: Cell::new(0.0),
            limiting: false,
            limit_hold: 0.0,
            overrun: false,
            overrun_time: 0.0,
            catch_in: 0.55,
            flare: 0.0,
            idling: 0.0,
            resting: 0.0,
            trim: 0.0,
            average: 0.0,
            was: 0.0,
            accel: 0.0,
            running: false,
            cranking: false,
        }
    }

    /// rad/s
    pub fn idle_speed(&self) -> f64 {
        self.idle
    }

    pub fn warm_start(&mut self) {
        self.running = true;
        self.fuelled = true;
        self.catch_in = 0.0;
        self.average = self.idle;
        self.was = self.idle;
        self.idling = 1.0;
        self.resting = self.manifold_for(self.plant.idle_drag);
        self.area = self.idle_area(self.plant.idle_drag, self.idle);
    }

    /// Does this combustion event get its spark (or its injection)?
    ///
    /// Cuts are spread evenly over the firings, as an engine computer rotates them. Picked at random they
    /// turn a steady note into noise.
    pub fn fires(&self) -> bool {
        if self.limiting {
            return false;
        }
        let owed = self.owed.get() + self.skip;
        let cut = owed >= 1.0;
        self.owed.set(if cut { owed - 1.0 } else { owed });
        !cut
    }

    /// Air per second for `torque` at the idle speed, kg/s
    fn idle_flow(&self, torque: f64) -> f64 {
        torque.max(0.0) * self.idle / (IDLE_EFFICIENCY * self.plant.heat_per_kg.max(1e5))
    }

    /// Plate area for `torque` at (or near) idle. The plate is choked there.
    fn idle_area(&self, torque: f64, omega: f64) -> f64 {
        // A choked plate passes the same air at any speed, so a fast idle starves and a slow one gains
        // torque. That is what keeps real engines steady; only a deep sag asks for less.
        let revs = (omega / self.idle).clamp(0.75, 1.0);
        let area = self.idle_flow(torque) * revs / CHOKED_FLOW;
        if self.two_stroke {
            return area;
        }
        // Aim for the manifold pressure that goes with this torque, and overdrive the plate to get there.
        // With flow alone the plenum lags the crank and the idle hunts.
        let usual = (self.plant.idle_drag + self.trim).max(0.05 * self.plant.idle_drag);
        let target = self.resting * (0.2 + 0.8 * (torque / usual).min(4.0));
        // Pressure from exhaust gas in the manifold must never close the plate on a slow engine.
        let least = (2.3 - 1.3 * omega / self.idle).clamp(0.6, 1.0);
        area * (1.0 + 3.0 * (target / self.pressure_ratio.max(0.05) - 1.0)).clamp(least, 2.5)
    }

    /// Manifold pressure, in atmospheres, that traps the charge for `torque`.
    fn manifold_for(&self, torque: f64) -> f64 {
        let per_second = self.plant.swept_total * self.idle / self.cycle_angle * 1.1;
        (0.09 + self.plant.overlap_fill + self.idle_flow(torque) / per_second / 0.75).min(1.0)
    }

    #[inline]
    pub fn step(&mut self, input: &EngineIn, omega: f64, manifold: f64, rng: &mut Rng) {
        self.speed = (omega / self.redline).clamp(0.0, 1.0);
        self.pressure_ratio = manifold / P_ATM;
        let cycle = self.idle_cycle * self.idle / omega.max(self.idle * 0.3);
        self.average += (omega - self.average) * DT / (0.6 * cycle);
        // Traction control holds the spark back first and drops cylinders only when that is not enough.
        let trim = input.spark_cut.clamp(0.0, 1.0);
        self.skip = if trim > 0.95 { 1.0 } else { 0.45 * trim };

        self.start_and_stop(input, omega, rng);
        let demand = if input.ignition { input.throttle.clamp(0.0, 1.0) } else { 0.0 };
        self.plate += (demand - self.plate) * DT / if demand > self.plate { 0.018 } else { 0.026 };

        self.limit(input, omega, rng);
        self.coast(demand, omega);
        self.change_cam(input, omega);
        self.idle(demand, omega, trim);
    }

    fn start_and_stop(&mut self, input: &EngineIn, omega: f64, rng: &mut Rng) {
        let stalled = self.running && omega < 0.3 * self.idle;
        if stalled || (!input.ignition && self.catch_in <= 0.0) {
            self.running = false;
            self.catch_in = 0.35 + 0.45 * rng.uni();
        }
        self.cranking = input.ignition && input.starter && !self.running;
        // A light crank springs off its own compression at 900 rpm for a moment, so only the speed over a
        // whole cycle tells whether the engine turns by itself.
        let turning = omega.min(self.average);
        if input.ignition && self.catch_in > 0.0 {
            if self.cranking && omega > 2.0 {
                self.catch_in -= DT;
            }
            if turning > 0.7 * self.idle || input.hold_rpm.is_some() {
                self.catch_in = 0.0;
            }
        }
        self.fuelled = input.ignition && self.catch_in <= 0.0;
        if self.fuelled && !self.running && turning > 0.6 * self.idle {
            self.running = true;
            self.flare = 1.0;
            self.trim = 0.0;
        }
        self.flare -= self.flare * DT / 0.5;
    }

    fn limit(&mut self, input: &EngineIn, omega: f64, rng: &mut Rng) {
        let limit = input.limit_rpm.map_or(self.redline, |r| (r / RPM).min(self.redline));
        if input.hold_rpm.is_some() {
            self.limiting = false;
        } else if self.diesel {
            // The governor pulls the rack back over the last few percent instead of cutting.
            let room = ((limit * 1.025 - omega) / (limit * 0.05)).clamp(0.0, 1.0);
            self.fuel = room;
            self.limiting = false;
        } else if self.limiting {
            self.limit_hold -= DT;
            self.limiting = self.limit_hold > 0.0 || omega > limit * 0.988;
        } else if omega > limit {
            self.limiting = true;
            self.limit_hold = 0.012 + 0.012 * rng.uni();
        }
        if self.diesel && input.hold_rpm.is_some() {
            self.fuel = 1.0;
        }
    }

    /// Foot off at speed: stop the fuel after a moment, and bring it back gently near idle.
    fn coast(&mut self, demand: f64, omega: f64) {
        let above = self.idle * if self.overrun { 1.6 } else { 2.0 };
        self.overrun = self.running && demand < FOOT_OFF && self.plate < 0.06 && omega > above;
        if self.overrun {
            self.overrun_time += DT;
        } else {
            self.overrun_time = 0.0;
        }
        if !self.injected {
            return;
        }
        let cutting = self.overrun_time > 0.12;
        let rate = match (cutting, demand > FOOT_OFF) {
            (true, _) => 7.0,
            (false, true) => 40.0,
            (false, false) => 9.0,
        };
        self.cut = approach(self.cut, cutting as u8 as f64, rate);
        // A crackle map is busiest just after the lift.
        let mood = 0.10 + 0.45 / (1.0 + 1.5 * self.overrun_time);
        self.late_fire = self.crackle * mood;
    }

    fn change_cam(&mut self, input: &EngineIn, omega: f64) {
        let dyno = input.hold_rpm.is_some();
        self.high_cam = if self.high_cam {
            omega > self.high_cam_at * 0.95 && (self.plate > 0.2 || dyno)
        } else {
            omega > self.high_cam_at && (self.plate > 0.35 || dyno)
        };
        self.cam = approach(self.cam, self.high_cam as u8 as f64, 30.0);
    }

    /// Hold the idle: air (or diesel fuel) learns the slow part, the spark catches the fast part.
    fn idle(&mut self, demand: f64, omega: f64, input_cut: f64) {
        let drag = self.plant.idle_drag;
        let error = self.idle - self.average;
        self.fragile = (omega / self.idle * 3.5 - 2.1).clamp(0.3, 1.0);
        let foot_off = demand < FOOT_OFF && self.plate < 0.04;
        let near = foot_off && self.running && !self.overrun;
        let quick = if self.diesel { 0.5 } else { 0.25 };
        // Bandwidth, rad/s: a cycle or two of delay is all an engine gives.
        let slow = (quick / self.idle_cycle).min(if self.diesel { 5.0 } else { 2.5 });
        let gain = (self.average - self.was) / DT;
        self.was = self.average;
        self.accel += (gain - self.accel) * DT * 24.0;
        // Learn only what the engine is not already correcting by itself, or a long run down to idle
        // would teach the controller to stall it.
        if near && self.flare < 0.1 && self.accel * error.signum() < 0.25 * slow * error.abs() {
            self.trim += self.inertia * slow * slow * 0.6 * error.max(-0.25 * self.idle) * DT;
            self.trim = self.trim.clamp(-0.8 * drag, 6.0 * drag);
        }
        // A slow engine re-breathes its own exhaust and stalls, so a real dip gets much more air at once.
        // Aim at where the speed is heading, not where it is: the charge being drawn now burns next turn.
        let ahead = error - self.accel * (0.6 * self.idle_cycle).min(0.12);
        let dip = (ahead / self.idle - 0.12).max(0.0);
        if self.resting == 0.0 {
            self.resting = self.manifold_for(drag);
        }
        if near && error.abs() < 0.25 * self.idle {
            self.resting += (self.pressure_ratio - self.resting) * DT * 0.8;
        }
        // Too fast is safe to correct briskly; too much air taken away from a slow engine stalls it.
        let brisk = if ahead < 0.0 { 2.0 } else { 1.0 };
        let push = (self.inertia * slow * brisk * ahead).clamp(if self.diesel { -2.0 } else { -0.35 } * drag, 2.0 * drag) + 4.0 * dip * drag;
        let mut torque = drag + self.trim + push + drag * 0.8 * self.flare;
        if !self.running {
            torque = drag * 3.0;
        }
        // The first charges were drawn at a standstill and are full ones: a late spark keeps the engine from
        // racing off when it catches.
        let holding = foot_off && (omega < 1.6 * self.idle || self.flare > 0.2);
        self.idling = if self.flare > 0.95 { 1.0 } else { approach(self.idling, holding as u8 as f64, 12.0) };

        if self.diesel {
            let wanted = (torque / self.plant.full_torque.max(1.0)).clamp(0.0, 0.7);
            self.fuel *= if self.overrun { self.plate } else { self.plate.max(wanted) };
            self.area = self.plant.throttle_area;
            return;
        }
        let fast = (0.85 / self.idle_cycle).min(10.0);
        // Near this spark angle one degree is worth about 1.6 % of the drag torque.
        let advance = self.inertia * fast * ahead / (0.016 * drag.max(0.1));
        let retard = (IDLE_RETARD - advance).clamp(0.0, MAX_RETARD + 22.0 * self.flare);
        let trim = if input_cut > 0.95 { 0.0 } else { 26.0 * input_cut };
        self.retard = self.idling * retard + 20.0 * self.cut.min(1.0 - self.idling) + trim;
        let bypass = if self.fuelled || self.cranking { self.idle_area(torque, omega) } else { 0.0 };
        let closed = self.plate * self.plate.sqrt();
        self.area = (self.plant.throttle_area * closed + bypass).min(self.plant.throttle_area);
    }
}
