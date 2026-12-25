//! The engine: cylinders breathing through an intake and an exhaust, turning a crank.
//! Nothing here plays a sound; the pressure at the tailpipe, the trumpet and the block is the sound.

mod afterfire;
mod block;
mod charger;
mod control;
mod cylinder;
mod gas;
mod intake;

use crate::dsp::{OnePole, Rng};
use crate::pipes::{HEAT_EVERY, Network};
use crate::spec::{Cycle, EngineSpec, Fuel};
use crate::types::*;
use crate::{DT, P_ATM};
use afterfire::Afterfire;
use block::Block;
use charger::Charger;
use control::{Control, Plant, RPM};
use cylinder::{Cylinder, Head, Instant, SLOW};
use intake::Intake;

/// Friction mean effective pressure against share of redline: rings, then bearings, then windage; Pa.
fn fmep(n: f64) -> f64 {
    (0.50 + 0.45 * n + 0.75 * n * n) * 1e5
}

/// A point on the torque curve.
#[derive(Clone, Copy, Default)]
struct Pull {
    omega: f64,
    /// Nm after friction
    torque: f64,
    /// kg/s of exhaust
    flow: f64,
    /// Nm
    drag: f64,
}

#[derive(Clone)]
pub struct Engine {
    head: Head,
    cylinders: Vec<Cylinder>,
    exhaust: Network,
    intake: Intake,
    charger: Charger,
    afterfire: Afterfire,
    block: Block,
    control: Control,
    rng: Rng,
    /// Coloured noise for the valve jets
    jet: OnePole,
    /// Cycle position in scaled degrees: 720 per four-stroke or rotary cycle, 360 per two-stroke
    angle: f64,
    /// Its sine and cosine
    turned: [f64; 2],
    /// Scaled degrees per shaft degree
    stretch: f64,
    /// rad/s, briefly negative as a stopping engine rocks back
    omega: f64,
    inertia: f64,
    redline: f64,
    /// Nm per Pa of mean effective pressure
    displacement: f64,
    friction: f64,
    /// Starter stall torque, Nm, and free speed at the crank, rad/s
    starter: (f64, f64),
    /// Torque after friction this step, Nm, and smoothed twice
    brake: f64,
    torque: [f64; 2],
    /// Exhaust flow now and at full power, kg/s
    flow: f64,
    full_flow: f64,
    /// Exhaust flow weighted by temperature in thousands of K: what drives a turbine
    energy: f64,
    heat: f64,
    /// Removes the pressure of the steady gas stream, which no microphone hears
    dc: [OnePole; 3],
    tick: usize,
    state: EngineState,
}

impl Engine {
    pub fn new(spec: &EngineSpec) -> Engine {
        let mut e = Engine::build(spec);
        e.calibrate(spec);
        e
    }

    fn build(spec: &EngineSpec) -> Engine {
        let mut rng = Rng::new(0x5EED);
        let head = Head::new(spec);
        let stretch = if spec.cycle == Cycle::Rotary { 720.0 / 1080.0 } else { 1.0 };
        let port_nodes: Vec<usize> = spec.cylinders.iter().map(|c| c.port).collect();
        let exhaust = Network::new(&spec.exhaust, &port_nodes, spec.voice.rasp, spec.voice.hiss);
        // Faces of one rotor share an intake port. They fire exactly one shaft turn apart.
        let mut ports: Vec<(i64, usize)> = Vec::new();
        let mut cylinders = Vec::with_capacity(spec.cylinders.len());
        for (i, c) in spec.cylinders.iter().enumerate() {
            let key = if spec.cycle == Cycle::Rotary {
                ((c.fire_deg.rem_euclid(360.0) * 10.0).round() as i64 % 3600, c.port)
            } else {
                (i as i64, c.port)
            };
            let runner = ports.iter().position(|p| *p == key).unwrap_or_else(|| {
                ports.push(key);
                ports.len() - 1
            });
            cylinders.push(Cylinder::new(&head, c.fire_deg * stretch, (c.port, exhaust.bore_area(c.port)), runner, &mut rng));
        }
        let n = spec.cylinders.len().max(1) as f64;
        let swept_total = head.swept * n;
        let intake = Intake::new(spec, ports.len(), head.piston_area, &mut rng);
        let mut control = Control::new(spec);
        let displacement = swept_total / spec.cycle.degrees().to_radians();
        let friction = spec.friction * if spec.fuel == Fuel::Diesel { 1.6 } else { 1.0 };
        let idle_drag = (fmep(spec.idle / spec.redline) * friction + 0.5e5) * displacement;
        control.plant = Plant {
            idle_drag,
            full_torque: spec.torque_nm,
            heat_per_kg: head.heat_per_kg(),
            throttle_area: intake.throttle_area,
            swept_total,
            overlap_fill: head.overlap_fill(spec.idle / RPM, stretch).min(0.45),
        };
        // Enough to push one cylinder over compression from rest, and a free speed that an idle will outrun.
        let squeeze = head.swept * 2.2e5 * (spec.compression / 10.0).powf(0.8);
        let starter = (squeeze + 2.5 * fmep(0.0) * displacement, (0.36 * spec.idle).clamp(210.0, 420.0) / RPM);
        Engine {
            charger: Charger::new(spec, swept_total),
            afterfire: Afterfire::new(&port_nodes, &exhaust, spec.voice.crackle, head.swept),
            block: Block::new(spec),
            head,
            cylinders,
            exhaust,
            intake,
            control,
            rng,
            jet: OnePole::new(9000.0),
            angle: 0.0,
            turned: [0.0, 1.0],
            stretch,
            omega: 0.0,
            inertia: spec.inertia,
            redline: spec.redline / RPM,
            displacement,
            friction,
            starter,
            brake: 0.0,
            torque: [0.0; 2],
            flow: 0.0,
            energy: 0.0,
            full_flow: swept_total * 1.1 * spec.redline / 60.0 * 360.0 / spec.cycle.degrees(),
            heat: 0.25,
            dc: std::array::from_fn(|_| OnePole::new(8.0)),
            tick: 0,
            state: EngineState { manifold_pa: P_ATM, ..Default::default() },
        }
    }

    /// Run on a virtual dyno and scale the heat release until peak torque matches the data sheet.
    /// The gas dynamics land close by themselves; this takes up what a one-number breathing model misses.
    fn calibrate(&mut self, spec: &EngineSpec) {
        if self.cylinders.is_empty() {
            return;
        }
        let mut best = Pull::default();
        // Close enough together not to miss the narrow peak of a two-stroke's tuned pipe.
        for share in [0.5, 0.6, 0.7, 0.8, 0.9] {
            let pull = self.pull(share * self.redline);
            if pull.torque > best.torque {
                best = pull;
            }
        }
        if best.torque > 0.0 {
            // Heat makes indicated torque; friction does not scale with it.
            for _ in 0..2 {
                let ratio = (spec.torque_nm + best.drag) / (best.torque + best.drag).max(1e-3);
                self.head.heat_scale = (self.head.heat_scale * ratio).clamp(0.5, 3.0);
                best = self.pull(best.omega);
            }
        }
        self.full_flow = (best.flow * self.redline / best.omega.max(1.0)).max(1e-6);
        self.control.plant.heat_per_kg = self.head.heat_per_kg();
        // At idle there is no boost to burn the fuel with.
        self.control.plant.full_torque = (best.torque + best.drag) / (1.0 + 0.9 * self.charger.rated_boost());
    }

    /// One steady full-throttle measurement on a copy of the engine.
    fn pull(&self, omega: f64) -> Pull {
        let mut e = self.clone();
        e.control.warm_start();
        e.charger.spin_up(omega / self.redline);
        e.intake.preset(P_ATM + e.charger.boost);
        e.omega = omega;
        e.heat = 0.9;
        let input = EngineIn { throttle: 1.0, ignition: true, hold_rpm: Some(omega * RPM), ..Default::default() };
        let cycle = (self.head.span / self.stretch).to_radians() / omega / DT;
        for _ in 0..(1.6 * cycle + 0.04 / DT) as usize {
            e.step(&input);
        }
        let steps = (cycle.max(0.012 / DT) / cycle).ceil() * cycle;
        let (mut torque, mut flow) = (0.0, 0.0);
        for _ in 0..steps as usize {
            e.step(&input);
            torque += e.brake / steps;
            flow += e.flow / steps;
        }
        Pull { omega, torque, flow, drag: e.drag(omega) }
    }

    /// Friction and blower torque at a speed, Nm
    fn drag(&self, omega: f64) -> f64 {
        (fmep(omega.abs() / self.redline) * self.friction + self.charger.crank_load()) * self.displacement
    }

    /// Skip the starter: already idling, gas and gauges settled near where they will be.
    pub fn warm_start(&mut self) {
        self.control.warm_start();
        self.omega = self.control.idle_speed();
        if self.head.fuel != Fuel::Diesel {
            self.intake.preset(0.42 * P_ATM);
        }
        self.heat = 0.3;
        self.publish();
    }

    pub fn state(&self) -> &EngineState {
        &self.state
    }

    pub fn view(&self, out: &mut Vec<CylinderView>) {
        out.clear();
        out.extend(self.cylinders.iter().map(|c| c.view(&self.head)));
    }

    /// Pressure in cylinder `i`, Pa absolute.
    pub fn pressure(&self, i: usize) -> f64 {
        self.cylinders.get(i).map_or(P_ATM, |c| c.pressure)
    }

    pub fn step(&mut self, input: &EngineIn) -> EngineOut {
        self.control.step(input, self.omega.max(0.0), self.intake.manifold(), &mut self.rng);
        self.charger.step(self.energy, self.control.plate, self.control.speed);
        if self.tick.is_multiple_of(HEAT_EVERY) {
            self.exhaust.set_heat(self.heat);
            self.exhaust.set_speed(self.control.speed);
        }
        self.tick += 1;

        let dtheta = self.omega * DT;
        self.angle += dtheta.to_degrees() * self.stretch;
        if self.angle >= self.head.span {
            self.angle -= self.head.span;
        } else if self.angle < 0.0 {
            self.angle += self.head.span;
        }
        let slow = self.tick.is_multiple_of(SLOW);
        self.turned = if slow {
            let (sin, cos) = self.angle.to_radians().sin_cos();
            [sin, cos]
        } else {
            // Turn the last direction by the small angle since. Exact to 1e-13 over so few steps.
            let (d, [s, c]) = (dtheta * self.stretch, self.turned);
            let (ds, dc) = (d * (1.0 - d * d * (1.0 / 6.0 - d * d / 120.0)), 1.0 - 0.5 * d * d * (1.0 - d * d / 12.0));
            [s * dc + c * ds, c * dc - s * ds]
        };
        let [sin, cos] = self.turned;
        let now = Instant {
            angle: self.angle,
            sin,
            cos,
            dtheta,
            per_dtheta: if dtheta != 0.0 { 1.0 / dtheta } else { 0.0 },
            slow,
            stir: 0.5 + 0.09 * self.head.piston_speed(self.omega),
            noise: self.jet.lp(self.rng.bi()),
        };

        self.exhaust.arrive();
        self.intake.arrive();
        let (mut torque, mut flow, mut energy) = (0.0, 0.0, 0.0);
        let mut hits = self.block.begin();
        for (i, c) in self.cylinders.iter_mut().enumerate() {
            let w = c.step(&self.head, &now, &self.control, &mut self.exhaust, &mut self.intake, &mut self.rng);
            torque += w.torque;
            flow += w.exhaust;
            energy += w.exhaust * c.temperature();
            if w.unburnt > 0.0 {
                self.afterfire.feed(i, w.unburnt);
            }
            self.block.add(&mut hits, i, &w, self.control.speed);
        }
        self.flow += (flow - self.flow) * DT * 20.0;
        self.energy += (energy * 1e-3 - self.energy) * DT * 20.0;
        self.warm();

        let intake = self.intake.finish(self.control.area, self.charger.boost, &mut self.rng);
        self.afterfire.step(self.heat, &mut self.exhaust);
        let exhaust = self.exhaust.scatter();
        let mech = self.block.step(&hits);
        self.turn(torque, input);
        self.publish();
        EngineOut {
            exhaust: [self.dc[0].hp(exhaust[0]), self.dc[1].hp(exhaust[1])],
            intake: self.dc[2].hp(intake),
            mech,
        }
    }

    /// Exhaust temperature follows the load over a second or so.
    #[inline]
    fn warm(&mut self) {
        let load = (self.flow / self.full_flow).clamp(0.0, 1.2);
        let fuelled = if self.control.fuelled { 1.0 - 0.6 * self.control.cut } else { 0.0 };
        // Steep at first: even an idling engine blows gas at several hundred degrees.
        let target = fuelled * (0.12 + 1.25 * load / (0.35 + load)).min(1.0);
        self.heat += (target - self.heat) * DT / if target > self.heat { 0.7 } else { 1.6 };
        self.state.load = load.min(1.0);
    }

    /// Integrate the crank.
    #[inline]
    fn turn(&mut self, gas: f64, input: &EngineIn) {
        let drag = self.drag(self.omega);
        // Dry friction, eased near standstill so that the engine can rock before it stops.
        let brake = gas - drag * (self.omega * 1.5).clamp(-1.0, 1.0);
        self.brake = brake;
        for i in 0..2 {
            let x = if i == 0 { brake } else { self.torque[0] };
            self.torque[i] += (x - self.torque[i]) * DT * 16.0;
        }
        if let Some(rpm) = input.hold_rpm {
            let to = rpm / RPM;
            self.omega += (to - self.omega) * DT * 80.0;
            return;
        }
        let mut total = brake - input.load_nm * (self.omega * 0.5).clamp(-1.0, 1.0);
        if input.starter && input.ignition && !self.control.running {
            total += (self.starter.0 * (1.0 - self.omega / self.starter.1)).max(0.0);
        }
        self.omega += total / self.inertia * DT;
        let resting = self.omega.abs() < 0.4 && !input.starter && gas.abs() < 1.2 * drag;
        if resting {
            self.omega -= self.omega * DT * 40.0;
        }
    }

    fn publish(&mut self) {
        let c = &self.control;
        let omega = self.omega.max(0.0);
        self.state = EngineState {
            omega,
            rpm: omega * RPM,
            theta: self.angle / self.stretch,
            torque_nm: self.torque[1],
            throttle: c.plate,
            manifold_pa: self.intake.manifold(),
            boost_pa: self.charger.boost,
            turbo: self.charger.shaft,
            load: self.state.load,
            heat: self.heat,
            running: c.running,
            limiter: c.limiting,
            overrun: c.overrun,
            cranking: c.cranking,
        };
    }
}
