//! Everything between the driver's feet and the road.
//!
//! engine | friction clutch - lash - torsion spring | gearbox - driven wheels - tyre - car
//!
//! Forces are integrated every step. The "driver" (clutch foot, gear lever, traction control,
//! automatic gearbox) thinks once per millisecond in [`Drivetrain::decide`].

use crate::dsp::{OnePole, smooth01};
use crate::spec::{Cycle, EngineSpec, Fuel, Load};
use crate::types::*;
use crate::{DT, SR};
use std::f64::consts::PI;

const G: f64 = 9.81;
/// Simulation steps between two decisions, and the time that takes.
const THINK: u32 = 96;
const TDT: f64 = THINK as f64 * DT;
/// Slip at which the tyre grips best.
const PEAK_SLIP: f64 = 0.13;
/// Extra drive grip with traction control on. Cutting sparks to stop wheelspin sounds like a constant
/// misfire through first and second gear, so the assist is mostly sticky tyres.
const STICKY: f64 = 1.25;
/// Below this speed slip is measured against a constant, which makes the tyre a plain damper, m/s.
const SLOW: f64 = 1.5;
/// The driven axle carries about this much of the grip under braking, and gets a little more of
/// the brake force, so a stamped pedal locks it.
const BRAKE_GRIP: f64 = 0.36;
const DRIVEN_BRAKE: f64 = 0.40;

/// One gear as the crank sees it.
#[derive(Clone, Copy, Debug, Default)]
struct Gear {
    /// Crank radians per metre of road.
    ratio: f64,
    /// Nm/rad
    k: f64,
    /// Nm s/rad, times the sample rate
    c: f64,
    /// Half the free play, rad
    lash: f64,
}

#[derive(Clone, Copy, Debug)]
struct Shift {
    from: u8,
    to: u8,
    t: f64,
    /// Ignition cut and dogs, clutch stays shut.
    quick: bool,
    swapped: bool,
    closing: bool,
    /// Engine and gearbox agree; gas back on.
    met: bool,
}

/// What the driver wants of throttle and clutch this millisecond.
#[derive(Clone, Copy, Debug)]
struct Feet {
    throttle: f64,
    /// Clutch capacity to head for, Nm, and how fast, Nm/s.
    cap: f64,
    rate: f64,
}

pub struct Drivetrain {
    st: DriveState,
    // car
    gears: Vec<Gear>,
    mass: f64,
    wheel_mass: f64,
    grip_n: f64,
    /// Multiplier on `grip_n` while accelerating
    sticky: f64,
    brake_n: f64,
    roll_n: f64,
    /// N per (m/s)^2
    drag: f64,
    shift_time: f64,
    /// Share of the grip a full-throttle start uses; a touch of wheelspin is quickest.
    feed: f64,
    // engine data
    idle: f64,
    red: f64,
    torque: f64,
    inertia: f64,
    diesel: bool,
    full_cap: f64,
    /// Revs for a full-throttle pull-away and for launch control, rad/s.
    pull_away: f64,
    launch_w: f64,
    /// Load at 97 % of the redline, Nm, and the pitch trim that keeps it honest.
    prop: Option<f64>,
    pitch: f64,
    // state
    throttle: OnePole,
    foot: f64,
    want: f64,
    clutch_pedal: f64,
    cap: f64,
    cap_to: f64,
    cap_rate: f64,
    /// Driveline twist including the free play, and the part that loads the spring, rad.
    twist: f64,
    wound: f64,
    /// Smoothed crank speed and its rate of change.
    w: OnePole,
    w_was: f64,
    alpha: f64,
    shaft_was: f64,
    accel: OnePole,
    count: u32,
    locked: bool,
    shift: Option<Shift>,
    queue: i32,
    spark_cut: f64,
    tc: f64,
    /// Seconds left of easing the power back in after a quick-shift
    refill: f64,
    /// Share of the throttle taken away, 0..1
    tc_cut: f64,
    anti_lock: f64,
    launching: bool,
    /// Seconds of rolling along slowly with no gas.
    dawdle: f64,
    /// Seconds of slipping the clutch with the pedal down.
    slipped: f64,
    /// 0..1: how far the bite point has come down for an engine that will not rev up to it.
    ease: f64,
    starter: bool,
    crank_time: f64,
    caught: f64,
    // automatic gearbox
    was_auto: bool,
    parked: bool,
    auto_wait: f64,
    /// Seconds left without kick-down
    stay: f64,
    demand: f64,
}

impl Drivetrain {
    pub fn new(spec: &EngineSpec) -> Self {
        let rads = PI / 30.0;
        let (idle, red, torque) = (spec.idle * rads, spec.redline * rads, spec.torque_nm.max(1.0));
        // Shares of the rev range. Diesels pull from low down, petrol two-strokes only when singing.
        let (pull_away, launch) = match (spec.fuel, spec.cycle) {
            (Fuel::Diesel, _) => (0.28, 0.42),
            (_, Cycle::TwoStroke) => (0.55, 0.65),
            _ => (0.38, 0.52),
        };
        let mut d = Drivetrain {
            st: DriveState { clutch: 1.0, ..Default::default() },
            gears: vec![Gear::default()],
            mass: 1000.0,
            wheel_mass: 40.0,
            grip_n: 0.0,
            sticky: 1.0,
            brake_n: 0.0,
            roll_n: 0.0,
            drag: 0.0,
            shift_time: 0.2,
            feed: 1.12,
            idle,
            red,
            torque,
            inertia: spec.inertia,
            diesel: spec.fuel == Fuel::Diesel,
            full_cap: 2.2 * torque,
            pull_away: idle + (red - idle) * pull_away,
            launch_w: idle + (red - idle) * launch,
            prop: None,
            pitch: 1.0,
            throttle: OnePole::new(14.0),
            foot: 0.0,
            want: 0.0,
            clutch_pedal: 0.0,
            cap: 0.0,
            cap_to: 0.0,
            cap_rate: 0.0,
            twist: 0.0,
            wound: 0.0,
            w: OnePole::new(40.0),
            w_was: 0.0,
            alpha: 0.0,
            shaft_was: 0.0,
            accel: OnePole::new(4.0),
            count: 0,
            locked: false,
            shift: None,
            queue: 0,
            spark_cut: 0.0,
            tc: 0.0,
            refill: 0.0,
            tc_cut: 0.0,
            anti_lock: 1.0,
            launching: false,
            dawdle: 0.0,
            slipped: 0.0,
            ease: 0.0,
            starter: false,
            crank_time: 0.0,
            caught: 0.0,
            was_auto: false,
            parked: false,
            auto_wait: 0.0,
            stay: 0.0,
            demand: 0.0,
        };
        match spec.load {
            Load::Propeller { .. } => d.prop = Some(0.97 * torque),
            Load::Vehicle { mass, vmax, gears, spread, shift_time, grip, .. } => {
                let gears = gears.max(1);
                let top_speed = vmax.max(5.0) / 3.6;
                let top = red / top_speed;
                d.mass = mass;
                d.wheel_mass = mass * 0.04;
                d.grip_n = mass * G * grip;
                d.brake_n = d.grip_n * 1.1;
                d.roll_n = mass * G * if mass > 8000.0 { 0.007 } else { 0.014 };
                d.shift_time = shift_time.max(0.02);
                d.feed = if mass > 8000.0 { 0.8 } else { 1.12 };
                // Engines make about three quarters of their peak torque at the redline.
                d.drag = ((0.74 * torque * top * 0.95 - d.roll_n) / top_speed.powi(2)).max(0.1);
                // Road cars space the low gears wide and the high ones close; lorries evenly.
                let bend = if gears > 8 { 1.0 } else { 1.15 };
                let reduced = |ratio: f64| {
                    let car = mass / (ratio * ratio);
                    spec.inertia * car / (spec.inertia + car)
                };
                // Peak torque in first winds the half-shafts and mounts up this far at the crank, which
                // makes a car shunt at about 5 Hz, a lorry slower and a chain-driven bike faster.
                let first = top * spread;
                let k1 = torque / 2.8;
                for g in 1..=gears {
                    let u = if gears > 1 { f64::from(gears - g) / f64::from(gears - 1) } else { 0.0 };
                    let ratio = top * spread.powf(u.powf(bend));
                    // The half-shafts feel stiffer through a taller gear, the gearbox itself does not.
                    let k = k1 * (first / ratio).powf(1.2);
                    // Well damped: real shunt is livelier, but it bends the note after every gear change.
                    let c = 2.0 * 0.42 * (k * reduced(ratio)).sqrt();
                    d.gears.push(Gear { ratio, k, c: c * SR, lash: 0.04 * (ratio / top).sqrt() });
                }
                d.st.gears = gears;
            }
        }
        d
    }

    pub fn state(&self) -> &DriveState {
        &self.st
    }

    pub fn set_ignition(&mut self, on: bool) {
        self.st.ignition = on;
        self.starter = false;
        self.crank_time = 0.0;
    }

    /// One gear up or down; presses during a shift are queued.
    pub fn shift(&mut self, dir: i32, _engine: &EngineState) -> ShiftResult {
        if self.prop.is_some() || dir == 0 {
            return ShiftResult::AtEnd;
        }
        let from = self.shift.map_or(self.st.gear, |s| s.to) as i32 + self.queue;
        let to = match (from, dir > 0) {
            (0, false) => return ShiftResult::AtEnd,
            (0, true) => self.gear_for_speed() as i32,
            (g, up) => g + if up { 1 } else { -1 },
        };
        if to > self.st.gears as i32 {
            return ShiftResult::AtEnd;
        }
        if dir < 0 && self.road_revs(to as u8) > self.red * 1.03 {
            return ShiftResult::TooFast;
        }
        self.parked = to == 0;
        // Someone overriding the automatic does not want it undone at once.
        self.auto_wait = 2.5;
        if self.shift.is_some() {
            self.queue += dir.signum();
        } else {
            self.begin(to as u8);
        }
        ShiftResult::Ok
    }

    pub fn neutral(&mut self) {
        self.queue = 0;
        self.parked = true;
        if self.st.gear > 0 || self.shift.is_some() {
            self.begin(0);
        }
    }

    pub fn step(&mut self, c: &Controls, e: &EngineState) -> EngineIn {
        self.st.clunk = 0.0;
        self.pedals(c);
        self.w.lp(e.omega);
        self.count += 1;
        if self.count >= THINK {
            self.count = 0;
            self.decide(c, e);
        }
        let load_nm = match self.prop {
            Some(at_redline) => {
                let u = e.omega / (0.97 * self.red);
                let load = at_redline * self.pitch * u * u;
                self.st.shaft_omega = e.omega;
                self.st.shaft_nm = load;
                load
            }
            None => {
                let load = self.clutch(e.omega);
                self.road(load);
                load
            }
        };
        EngineIn {
            throttle: self.throttle.lp(self.want),
            ignition: self.st.ignition,
            starter: self.starter,
            spark_cut: self.spark_cut,
            load_nm,
            limit_rpm: (self.st.launch || self.launching).then_some(self.launch_w * 30.0 / PI),
            hold_rpm: None,
        }
    }

    // ---- feet ---------------------------------------------------------------------------------

    fn pedals(&mut self, c: &Controls) {
        /// A foot moves at a limited speed and eases into place.
        fn travel(x: &mut f64, to: f64, press: f64, release: f64) {
            let gap = to.clamp(0.0, 1.0) - *x;
            *x = if gap.abs() < 1e-5 { *x + gap } else { *x + (gap * 28.0).clamp(-release, press) * DT };
        }
        travel(&mut self.st.pedal, c.throttle, 7.0, 10.0);
        travel(&mut self.st.brake, c.brake, 5.0, 8.0);
        travel(&mut self.clutch_pedal, c.clutch, 9.0, 6.0);
        let step = self.cap_rate * DT;
        self.cap += (self.cap_to - self.cap).clamp(-2.0 * step, step);
    }

    // ---- forces, every step ---------------------------------------------------------------------

    /// The clutch slips at `cap`; below that it is part of the driveline spring. Solving for how far
    /// the spring winds at exactly `cap` lets it stick and slip without a mode switch or chatter.
    #[inline]
    fn clutch(&mut self, omega: f64) -> f64 {
        let g = self.gears[self.st.gear as usize];
        let shaft = self.st.wheel_speed * g.ratio;
        let cap = self.cap * (1.0 - smooth01(self.clutch_pedal * 1.6 - 0.3));
        self.st.shaft_omega = shaft;
        if self.st.gear == 0 || cap <= 0.0 {
            self.twist = 0.0;
            self.wound = 0.0;
            self.st.shaft_nm = 0.0;
            return 0.0;
        }
        let mut twist = self.twist + (omega - shaft) * DT;
        let mut wound = twist - twist.clamp(-g.lash, g.lash);
        let mut t = g.k * wound + g.c * (wound - self.wound);
        if t * wound <= 0.0 {
            t = 0.0; // gear teeth push, they never pull
        } else if t.abs() > cap {
            t = cap.copysign(t);
            wound = (t + g.c * self.wound) / (g.k + g.c);
            twist = wound + g.lash.copysign(t);
        }
        self.twist = twist;
        self.wound = wound;
        self.st.shaft_nm = t;
        t
    }

    #[inline]
    fn road(&mut self, clutch_nm: f64) {
        let ratio = self.gears[self.st.gear as usize].ratio;
        let (v, wheel) = (self.st.speed, self.st.wheel_speed);
        let drive = clutch_nm * ratio * if clutch_nm > 0.0 { 0.95 } else { 1.05 };
        let slip = (wheel - v) / wheel.max(v).max(SLOW);
        // Rises to 1 at the peak and falls off to about 0.8 for a spinning or locked wheel.
        let x = slip.abs() * (1.0 / PEAK_SLIP);
        let grip = x * (0.75 * x + 0.5) / (x * x + 0.25);
        let tyre = grip * self.grip_n * if slip >= 0.0 { self.sticky } else { -BRAKE_GRIP };
        // Friction can stop a thing but not turn it round, hence the clamps at zero.
        let brake = self.st.brake * self.brake_n;
        let wheel_stop = brake * DRIVEN_BRAKE * self.anti_lock;
        let car_stop = brake * (1.0 - DRIVEN_BRAKE) + self.roll_n;
        self.st.wheel_speed = (wheel + (drive - tyre - wheel_stop) / self.wheel_mass * DT).max(0.0);
        let force = tyre - self.drag * v * v - car_stop;
        self.st.speed = (v + force / self.mass * DT).max(0.0);
        self.st.slip = slip;
        self.st.accel_g = self.accel.lp((self.st.speed - v) * (SR / G));
    }

    // ---- decisions, every millisecond -------------------------------------------------------------

    /// Crank speed that road speed `v` gives in gear `g`, rad/s.
    fn road_revs(&self, g: u8) -> f64 {
        self.st.speed * self.gears[g as usize].ratio
    }

    /// The lowest gear that leaves room to accelerate.
    fn gear_for_speed(&self) -> u8 {
        (1..self.st.gears).find(|&g| self.road_revs(g) < 0.65 * self.red).unwrap_or(self.st.gears)
    }

    fn decide(&mut self, c: &Controls, e: &EngineState) {
        let w = self.w.z;
        self.alpha += ((w - self.w_was) / TDT - self.alpha) * 0.15;
        self.w_was = w;
        self.ignite(e);

        let pedal = self.st.pedal;
        // A small throttle opening already passes a lot of air, so most of the travel is fine control.
        // A diesel pedal meters fuel, which is torque, so there it is linear.
        let curve = if self.diesel { pedal } else { pedal * (0.45 + 0.55 * pedal) };
        if self.prop.is_some() {
            self.want = curve;
            // A constant-speed governor in all but name: at full power the pitch settles where the
            // engine turns 97 %, whatever torque it really makes.
            if pedal > 0.9 && w > 0.75 * self.red {
                let error = w / (0.97 * self.red) - 1.0;
                self.pitch = (self.pitch + error * 2.5 * TDT).clamp(0.5, 1.8);
            }
            return;
        }

        self.launch(e);
        self.assist(c.traction);
        if c.automatic {
            if !self.was_auto {
                self.parked = false;
                self.auto_wait = 0.0;
            }
            self.automatic(e);
        }
        self.was_auto = c.automatic;
        if self.shift.is_none() && self.queue != 0 {
            self.next_in_queue();
        }

        self.spark_cut = 0.0;
        let feet = match self.shift {
            Some(s) => self.run_shift(s, curve),
            None => self.drive(e, curve, c.traction),
        };
        // The right foot is quick during a shift; paddle boxes have a motor on the throttle.
        let quick = if self.refill > 0.0 { 9.0 } else if self.shift_time < 0.1 { 45.0 } else { 18.0 } * TDT;
        self.refill -= TDT;
        self.foot += (feet.throttle - self.foot).clamp(-quick, quick);
        self.want = self.foot * (1.0 - 0.8 * self.tc_cut);
        // Whatever the plan was, nobody holds on to an engine that is about to stall.
        self.cap_to = feet.cap * smooth01((w / self.idle - 0.65) / 0.2);
        self.cap_rate = feet.rate;

        let d = w - self.st.shaft_omega;
        self.shaft_was = self.st.shaft_omega;
        self.st.shifting = self.shift.is_some();
        self.st.clutch = if self.st.gear == 0 { 1.0 } else { (self.cap / self.full_cap).min(1.0) }
            * (1.0 - smooth01(self.clutch_pedal * 1.6 - 0.3));
        self.st.clutch_slipping = self.st.gear > 0
            && self.shift.is_none()
            && self.st.clutch > 0.03
            && d.abs() > 0.02 * self.red;
        self.st.traction_active = self.tc_cut > 0.04;
    }

    /// Turn the starter until the engine runs; rest it now and then; try again after a stall.
    fn ignite(&mut self, e: &EngineState) {
        let turning = e.omega / self.idle;
        // The first firings throw an engine about, so the starter stays in until it has run up.
        let runs = if self.starter { turning > 0.7 } else { e.running || turning > 0.6 };
        self.caught = if runs { self.caught + TDT } else { 0.0 };
        if !self.st.ignition || (runs && (!self.starter || self.caught > 0.12)) {
            self.starter = false;
            self.crank_time = 0.0;
            return;
        }
        if self.starter {
            self.crank_time += TDT;
            if self.crank_time > 4.0 {
                self.starter = false;
                self.crank_time = -0.8;
            }
        } else if turning < 0.5 {
            self.crank_time += TDT;
            self.starter = self.crank_time > 0.0;
        }
    }

    fn launch(&mut self, e: &EngineState) {
        let st = &mut self.st;
        let still = st.gear == 1 && self.shift.is_none() && e.running && st.speed < 0.5;
        let was = st.launch;
        st.launch = still && st.pedal > 0.6 && st.brake > if was { 0.15 } else { 0.3 };
        self.launching = (was || self.launching)
            && !st.launch
            && !self.locked
            && self.slipped < 1.5
            && self.shift.is_none()
            && st.gear == 1
            && st.pedal > 0.5;
    }

    /// Traction control and anti-lock brakes.
    fn assist(&mut self, on: bool) {
        self.sticky = if on { STICKY } else { 1.0 };
        let st = &self.st;
        let spinning = st.wheel_speed - st.speed > 0.4;
        if on && st.gear > 0 && st.pedal > 0.05 && !st.launch && (spinning || self.tc > 0.0) {
            let over = st.slip - PEAK_SLIP * 1.05;
            self.tc = (self.tc + over * TDT * if over > 0.0 { 10.0 } else { 16.0 }).clamp(0.0, 0.8);
            self.tc_cut += ((self.tc + 0.6 * over).clamp(0.0, 0.9) - self.tc_cut) * TDT * 30.0;
        } else {
            self.tc = 0.0;
            self.tc_cut -= self.tc_cut * TDT * 12.0;
        }
        let locking = on && st.slip < -0.17 && st.speed > 1.0;
        self.anti_lock = (self.anti_lock + if locking { -14.0 } else { 5.0 } * TDT).clamp(0.0, 1.0);
    }

    /// Clutch and throttle while no gear change is going on.
    fn drive(&mut self, e: &EngineState, curve: f64, traction: bool) -> Feet {
        let mut feet = Feet { throttle: curve, cap: 0.0, rate: self.full_cap / 0.05 };
        let (w, pedal) = (self.w.z, self.st.pedal);
        let shaft = self.st.shaft_omega;
        if self.st.gear == 0 || self.st.launch || (self.st.brake > 0.3 && self.st.speed < 0.5) {
            self.locked = false;
            return feet;
        }
        if self.clutch_pedal > 0.5 {
            self.locked = false;
        }
        let d = w - shaft;
        let coasting = pedal < 0.03;
        self.dawdle = if coasting && shaft < 2.0 * self.idle { self.dawdle + TDT } else { 0.0 };
        if self.locked {
            // Declutch before the road drags the engine below idle, or when the idle control would
            // otherwise push the car along for ever.
            let soon = shaft + ((shaft - self.shaft_was) / TDT).min(0.0) * 0.06;
            let slow = if coasting { 1.2 + 0.8 * smooth01((self.dawdle - 1.0) / 3.0) } else { 0.92 };
            self.locked = soon > self.idle * slow;
        } else {
            let fast = self.idle * if coasting { 2.2 } else { 1.05 };
            self.locked = d.abs() < 0.015 * self.red && shaft > fast && self.clutch_pedal < 0.2;
        }
        self.slipped = if self.locked || pedal < 0.5 { 0.0 } else { self.slipped + TDT };
        if self.locked || pedal < 0.015 {
            self.ease = 0.0;
        }
        if self.locked {
            feet.cap = self.full_cap;
            feet.rate = self.full_cap / 0.12;
            return feet;
        }
        // From here on the clutch slips.
        if self.st.ignition && !e.running && e.omega < self.idle * 0.5 {
            return feet;
        }
        if d < 0.0 {
            // The road is faster than the engine: feed the clutch in and let it pull the revs up.
            if shaft > self.idle * if coasting { 2.0 } else { 1.2 } {
                feet.cap = 0.7 * self.full_cap;
                feet.rate = self.full_cap / 0.35;
            }
            return feet;
        }
        if pedal < 0.015 && shaft < self.idle * 2.0 {
            return feet;
        }
        // Pulling away: take what torque the engine makes, more if it revs above the bite point,
        // less if it sags below, nothing if it is about to stall.
        // If that gets nowhere, more revs.
        let full = self.pull_away + (0.85 * self.red - self.pull_away) * smooth01((self.slipped - 1.5) / 4.0);
        let bite = self.idle * 1.22 + (full - self.idle * 1.22).max(0.0) * pedal;
        // A diesel on a light pedal may settle below the bite point. Meet it there.
        if w < bite && self.alpha < 0.05 * self.red && self.cap < 0.1 * self.torque {
            self.ease = (self.ease + TDT * 1.5).min(1.0);
        }
        let bite = bite + (self.idle * 0.92 - bite) * self.ease;
        let gain = self.torque / (0.16 * (self.red - self.idle));
        let alive = smooth01((w / self.idle - 0.85) / 0.25);
        let mut cap = (e.torque_nm.max(0.0) + gain * (w - bite)) * alive;
        if traction {
            // A good driver feeds in about what the tyres take, and holds the revs with the right foot.
            cap = cap.min(self.feed * self.sticky * self.grip_n / self.gears[self.st.gear as usize].ratio);
            if !self.launching {
                feet.throttle *= 1.0 - 0.9 * smooth01(((w + 0.05 * self.alpha) / bite - 1.25) / 0.6);
            }
        }
        feet.cap = cap.clamp(0.0, self.full_cap);
        feet.rate = self.full_cap / 0.08;
        feet
    }

    // ---- gear changes -------------------------------------------------------------------------------

    fn begin(&mut self, to: u8) {
        let from = self.st.gear;
        let quick = self.shift_time < 0.1
            && to > from
            && from > 0
            && self.locked
            && self.road_revs(to) > self.idle * 1.3;
        self.st.shifting = true;
        self.shift = Some(Shift { from, to, t: 0.0, quick, swapped: false, closing: false, met: false });
    }

    fn next_in_queue(&mut self) {
        let dir = self.queue.signum();
        self.queue -= dir;
        let to = self.st.gear as i32 + dir;
        let fits = (0..=self.st.gears as i32).contains(&to);
        if fits && (dir > 0 || self.road_revs(to as u8) < self.red * 1.03) {
            self.begin(to as u8);
        } else {
            self.queue = 0;
        }
    }

    /// Lever home: dogs or synchros bang into the new gear.
    fn swap(&mut self, to: u8, how_hard: f64) {
        self.st.gear = to;
        self.st.clunk = how_hard.clamp(0.0, 1.0);
        self.twist = 0.0;
        self.wound = 0.0;
        let shaft = self.st.wheel_speed * self.gears[to as usize].ratio;
        self.st.shaft_omega = shaft;
        self.shaft_was = shaft;
    }

    fn run_shift(&mut self, mut s: Shift, curve: f64) -> Feet {
        s.t += TDT;
        let time = self.shift_time;
        let mut feet = Feet { throttle: 0.0, cap: 0.0, rate: self.full_cap / 0.05 };
        let w = self.w.z;
        let mismatch = (w - self.st.wheel_speed * self.gears[s.to as usize].ratio) / self.red;
        let done = if s.to == 0 {
            if self.cap < 0.02 * self.full_cap {
                self.swap(0, 0.25);
            }
            self.st.gear == 0
        } else if s.quick {
            // Foot flat down: cut the ignition to unload the dogs, bang the next gear in, and let the
            // clutch slip for the few milliseconds it takes to pull the engine down.
            self.spark_cut = 1.0;
            feet.throttle = curve;
            feet.cap = self.sync_cap(mismatch);
            feet.rate = self.full_cap / 0.01;
            if !s.swapped && s.t > 0.5 * time {
                self.swap(s.to, 0.55 + 0.45 * self.st.pedal);
                s.swapped = true;
            }
            s.swapped && s.t > time && (mismatch < 0.012 || s.t > time + 0.15)
        } else {
            self.clutch_shift(&mut s, &mut feet, mismatch, curve)
        };
        self.shift = Some(s);
        if done {
            self.shift = None;
            if s.quick {
                // All the torque at once winds up the driveline and throws the revs up by a tenth.
                self.foot = self.foot.min(0.25);
                self.refill = 0.1;
            }
            self.locked = s.to > 0 && self.road_revs(s.to) > self.idle * 1.05;
            self.auto_wait = self.auto_wait.max(0.3);
        }
        feet
    }

    /// Clutch capacity while engine and gearbox still differ. It eases off as they meet: whatever
    /// torque is left at that moment goes into the driveline spring and comes back as a lurch.
    fn sync_cap(&self, mismatch: f64) -> f64 {
        self.torque * (0.15 + 6.0 * mismatch.abs()).min(1.4)
    }

    /// Lift, clutch, lever, revs to match, clutch, gas. True when finished.
    fn clutch_shift(&mut self, s: &mut Shift, feet: &mut Feet, mismatch: f64, curve: f64) -> bool {
        let time = self.shift_time.max(0.09);
        let up = s.to > s.from && s.from > 0;
        if !s.swapped {
            // Going up under power the gas has to be off before the clutch opens, or the revs flare.
            let lift = if up && self.wound > 0.0 { (0.36 * time).min(0.16) } else { 0.0 };
            if s.t < lift {
                feet.cap = self.full_cap;
            } else if s.t > 0.5 * time && self.cap < 0.02 * self.full_cap {
                self.swap(s.to, 0.3 + 1.2 * mismatch.abs() + 0.2 * self.st.pedal);
                s.swapped = true;
            }
        }
        if self.road_revs(s.to) < self.idle * 1.1 {
            // Too slow to couple directly, whatever a spinning wheel says; `drive` slips the clutch.
            return s.swapped;
        }
        if !s.closing {
            // Blip to where the new gear wants the revs, allowing for the engine's lag: the throttle
            // and manifold, and up to a whole cycle before the last charge has fired.
            let lag = 0.03 + 10.0 / self.w.z.max(self.idle);
            let ahead = mismatch + self.alpha * lag / self.red;
            if !up || s.swapped {
                // The slower the engine answers, the gentler the foot.
                let gain = 7.0 * (0.05 / lag).min(1.0);
                feet.throttle = (0.05 - gain * (ahead - 0.01)).clamp(0.0, 0.9);
            }
            // The clutch can pull a light engine down to a lower speed. A lorry's crank weighs as much
            // as the lorry does in the crawler gears, so there its driver waits for the revs to fall.
            let ratio = self.gears[s.to as usize].ratio;
            let heavy = self.mass / (ratio * ratio) < 4.0 * self.inertia;
            let late = s.t - time;
            let above = if up && !heavy { 1.0 } else { 0.03 + 0.4 * late.max(0.0) };
            let matched = mismatch > -0.03 && mismatch < above;
            s.closing = s.swapped && (matched || late > 0.45);
            return false;
        }
        feet.rate = self.full_cap / (0.4 * time).max(0.05);
        s.met |= mismatch.abs() < 0.02;
        feet.cap = if s.met { self.full_cap } else { self.sync_cap(mismatch) };
        // The gas comes back a moment before the revs arrive, so that it bites as they do.
        let soon = mismatch + self.alpha * 0.025 / self.red;
        if s.met || mismatch.abs() < 0.03 || (soon < 0.0) != (mismatch < 0.0) {
            feet.throttle = curve;
        }
        (s.met && mismatch.abs() < 0.05 && self.cap > 0.6 * self.full_cap) || s.t > time + 1.5
    }

    fn automatic(&mut self, e: &EngineState) {
        let (pedal, brake, gear) = (self.st.pedal, self.st.brake, self.st.gear);
        // Demand fades slowly, so lifting off before a corner does not cause an up-shift.
        self.demand = if pedal > self.demand { pedal } else { self.demand + (pedal - self.demand) * TDT / 1.6 };
        self.auto_wait -= TDT;
        self.stay -= TDT;
        if self.shift.is_some() || self.auto_wait > 0.0 || !e.running || self.clutch_pedal > 0.3 {
            return;
        }
        if gear == 0 {
            if pedal > 0.03 && !self.parked {
                self.begin(self.gear_for_speed());
            }
            return;
        }
        let p = self.demand;
        let up = (self.idle * 2.0).max(self.red * (0.30 + 0.665 * p));
        let mut down = (self.idle * 1.2).max(self.red * (0.14 + 0.42 * p));
        if brake > 0.1 {
            down = down.max(self.red * (0.32 + 0.22 * brake));
        }
        let now = self.st.shaft_omega + self.alpha.max(0.0) * 0.03;
        if gear < self.st.gears && brake < 0.1 && now > up {
            // Hold on if the next gear would only send it straight back.
            let settles = |g: u8| self.road_revs(g) > (down * 1.1).max(self.idle * 1.3);
            let forced = now > 0.965 * self.red && self.road_revs(gear + 1) > self.idle * 1.3;
            if self.st.gears > 8 && gear + 2 <= self.st.gears && settles(gear + 2) {
                return self.begin(gear + 2);
            }
            let settled = settles(gear + 1);
            if settled || forced {
                // A spinning wheel can force a shift long before the road speed is there. Then stay in that
                // gear, or the kick-down would undo it at once and the two would alternate.
                self.stay = if settled { 0.0 } else { 1.5 };
                self.begin(gear + 1);
            }
            return;
        }
        if gear > 1 && self.road_revs(gear) < down && (self.stay <= 0.0 || brake > 0.1 || pedal < 0.5) {
            let to = if self.st.speed < 2.0 {
                1
            } else if pedal > 0.9 {
                // Kick-down goes straight to the gear that pulls hardest.
                (1..gear).find(|&g| self.road_revs(g) < 0.8 * self.red).unwrap_or(gear)
            } else {
                gear - 1
            };
            let limit = if brake > 0.1 { 0.85 * self.red } else { up * 0.92 };
            if to < gear && self.road_revs(to) < limit {
                self.begin(to);
            }
        }
    }
}

#[cfg(test)]
pub(crate) mod bench {
    //! A rude little engine for testing: lag, a torque curve, idle control, stalling, and torque that
    //! swings by three times its mean at the firing frequency, as the real one does.
    use super::*;
    use crate::rig::Telemetry;

    pub struct TestEngine {
        spec: EngineSpec,
        pub st: EngineState,
        air: f64,
        idle_air: f64,
        cylinders: f64,
        catch: f64,
        limiting: bool,
    }

    impl TestEngine {
        pub fn new(spec: &EngineSpec) -> Self {
            let cylinders = if spec.litres > 10.0 { 6.0 } else { 4.0 };
            let st = EngineState::default();
            TestEngine { spec: spec.clone(), st, air: 0.0, idle_air: 0.1, cylinders, catch: 0.0, limiting: false }
        }
        pub fn step(&mut self, i: &EngineIn) {
            let (s, spec) = (&mut self.st, &self.spec);
            let r = s.rpm / spec.redline;
            let error = (spec.idle - s.rpm) / spec.idle;
            if i.throttle < 0.03 && s.rpm < spec.idle * 1.5 {
                self.idle_air = (self.idle_air + error * DT * 0.6).clamp(0.02, 0.3);
            }
            let gas = i.throttle.max((self.idle_air + error * 0.4).clamp(0.0, 0.5));
            s.throttle += (gas - s.throttle) * DT * 45.0;
            self.air += (s.throttle.powf(0.6) - self.air) * DT * 22.0;
            let limit = i.limit_rpm.unwrap_or(spec.redline).min(spec.redline);
            self.limiting = s.rpm > limit || (self.limiting && s.rpm > limit * 0.985);
            s.limiter = self.limiting;
            if i.starter {
                self.catch += DT;
            }
            if !i.ignition || (s.rpm < 0.3 * spec.idle && !i.starter) {
                self.catch = 0.0;
            }
            let fire = i.ignition && self.catch > 0.4 && !self.limiting;
            // A sine torque at standstill would only hold the crank where it is.
            let swing = 1.0 + 3.0 * (s.rpm / (0.5 * spec.idle)).min(1.0) * (s.theta.to_radians() * self.cylinders / 2.0).sin();
            let shape = 1.0 - 0.9 * (r - 0.62) * (r - 0.62);
            let drag = spec.torque_nm * (0.10 + 0.10 * r);
            let mut t = -drag * (s.omega / 5.0).min(1.0);
            if fire {
                t += (spec.torque_nm * shape + drag) * self.air * (1.0 - i.spark_cut) * swing;
            }
            if i.starter {
                t += (spec.torque_nm * 0.5 * (1.0 - s.rpm / 300.0)).max(0.0);
            }
            s.torque_nm += (t - s.torque_nm) * DT * 14.0;
            s.omega = (s.omega + (t - i.load_nm) / spec.inertia * DT).max(0.0);
            s.rpm = s.omega * 30.0 / PI;
            s.theta = (s.theta + s.omega.to_degrees() * DT) % 720.0;
            s.running = i.ignition && self.catch > 0.4 && s.rpm > spec.idle * if s.running { 0.3 } else { 0.6 };
            s.cranking = i.starter;
        }
    }

    pub struct Bench {
        pub engine: TestEngine,
        pub drive: Drivetrain,
        pub c: Controls,
        pub input: EngineIn,
        /// Largest clunk since last looked at.
        pub clunk: f64,
        pub clunks: u32,
        pub stalls: u32,
        pub time: f64,
        was_running: bool,
    }

    impl Bench {
        /// Idling in neutral.
        pub fn new(spec: &EngineSpec) -> Self {
            let mut b = Bench {
                engine: TestEngine::new(spec),
                drive: Drivetrain::new(spec),
                c: Controls::default(),
                input: EngineIn::default(),
                clunk: 0.0,
                clunks: 0,
                stalls: 0,
                time: 0.0,
                was_running: false,
            };
            b.drive.set_ignition(true);
            b.run(4.0);
            assert!(b.engine.st.running, "did not start");
            assert_eq!(b.stalls, 0, "{} cannot idle", spec.id);
            b
        }
        pub fn step(&mut self) {
            self.input = self.drive.step(&self.c, &self.engine.st);
            self.engine.step(&self.input);
            let (d, e) = (self.drive.state(), &self.engine.st);
            assert!(e.omega.is_finite() && d.speed.is_finite() && self.input.load_nm.is_finite());
            assert!((0.0..=1.0).contains(&self.input.throttle) && (0.0..=1.0).contains(&self.input.spark_cut));
            if d.clunk > 0.0 {
                self.clunk = self.clunk.max(d.clunk);
                self.clunks += 1;
            }
            if self.was_running && !e.running && d.ignition && !self.input.starter {
                self.stalls += 1;
            }
            self.was_running = e.running;
            self.time += DT;
        }
        pub fn run(&mut self, seconds: f64) {
            for _ in 0..(seconds * SR) as usize {
                self.step();
            }
        }
        /// Seconds until `stop`, at most `limit`.
        pub fn until(&mut self, limit: f64, mut stop: impl FnMut(&Bench) -> bool) -> Option<f64> {
            let start = self.time;
            while self.time - start < limit {
                self.step();
                if stop(self) {
                    return Some(self.time - start);
                }
            }
            None
        }
        pub fn shift(&mut self, dir: i32) -> ShiftResult {
            self.drive.shift(dir, &self.engine.st)
        }
        pub fn kmh(&self) -> f64 {
            self.drive.state().speed * 3.6
        }
        pub fn rpm(&self) -> f64 {
            self.engine.st.rpm
        }
        pub fn gear(&self) -> u8 {
            self.drive.state().gear
        }
        pub fn telemetry(&self) -> Telemetry {
            Telemetry { engine: self.engine.st, drive: *self.drive.state() }
        }
    }

    fn vehicle(mass: f64, vmax: f64, gears: u8, spread: f64, shift_time: f64, grip: f64) -> Load {
        Load::Vehicle { mass, vmax, gears, spread, shift_time, grip, squeal: 1.0 }
    }
    fn spec(id: &'static str, idle: f64, redline: f64, torque_nm: f64, inertia: f64, load: Load) -> EngineSpec {
        EngineSpec { id, idle, redline, torque_nm, inertia, load, ..Default::default() }
    }
    pub fn bike() -> EngineSpec {
        spec("bike", 1300.0, 14_000.0, 112.0, 0.01, vehicle(270.0, 295.0, 6, 2.6, 0.05, 0.95))
    }
    pub fn sports() -> EngineSpec {
        spec("sports", 850.0, 7800.0, 450.0, 0.14, vehicle(1500.0, 310.0, 6, 4.0, 0.22, 1.05))
    }
    pub fn f1() -> EngineSpec {
        spec("f1", 4000.0, 19_000.0, 330.0, 0.02, vehicle(1000.0, 345.0, 7, 2.9, 0.03, 1.6))
    }
    pub fn truck() -> EngineSpec {
        let load = vehicle(40_000.0, 95.0, 12, 12.0, 0.6, 0.6);
        EngineSpec { fuel: Fuel::Diesel, litres: 13.0, ..spec("truck", 550.0, 2100.0, 2300.0, 3.0, load) }
    }
    pub fn prop() -> EngineSpec {
        let load = Load::Propeller { gear: 0.48, blades: 4, level: 1.0 };
        spec("prop", 650.0, 3000.0, 2700.0, 6.0, load)
    }
    pub fn cars() -> [EngineSpec; 4] {
        [bike(), sports(), f1(), truck()]
    }
}

#[cfg(test)]
mod tests {
    use super::bench::*;
    use super::*;

    fn automatic(spec: &EngineSpec) -> Bench {
        let mut b = Bench::new(spec);
        b.c.automatic = true;
        b
    }

    #[test]
    fn zero_to_hundred_is_plausible() {
        for (spec, kmh, range) in
            [(bike(), 100.0, 2.5..4.5), (sports(), 100.0, 2.8..5.5), (f1(), 100.0, 1.7..3.2), (truck(), 60.0, 15.0..60.0)]
        {
            let mut b = automatic(&spec);
            b.c.throttle = 1.0;
            let t = b.until(120.0, |b| b.kmh() > kmh).expect(spec.id);
            println!("{}: 0-{kmh} in {t:.2} s, gear {}", spec.id, b.gear());
            assert!(range.contains(&t), "{}: 0-{kmh} in {t:.2} s", spec.id);
            assert_eq!(b.stalls, 0);
        }
    }

    #[test]
    fn top_speed_is_near_vmax_in_top_gear() {
        for spec in cars() {
            let Load::Vehicle { vmax, gears, .. } = spec.load else { unreachable!() };
            let mut b = automatic(&spec);
            b.c.throttle = 1.0;
            b.run(if spec.id == "truck" { 150.0 } else { 60.0 });
            println!("{}: {:.0} of {vmax} km/h, gear {}, {:.0} rpm", spec.id, b.kmh(), b.gear(), b.rpm());
            assert!((b.kmh() / vmax - 1.0).abs() < 0.10, "{}: {:.0} of {vmax} km/h", spec.id, b.kmh());
            assert_eq!(b.gear(), gears, "{}", spec.id);
        }
    }

    #[test]
    fn upshift_drops_the_revs_by_the_ratio_step() {
        for spec in cars() {
            let mut b = Bench::new(&spec);
            assert_eq!(b.shift(1), ShiftResult::Ok);
            b.c.throttle = 1.0;
            b.until(20.0, |b| b.rpm() > 0.93 * spec.redline && !b.drive.state().clutch_slipping).unwrap();
            let before = b.rpm();
            b.clunks = 0;
            assert_eq!(b.shift(1), ShiftResult::Ok);
            let mut top = 0.0f64;
            let mut cut = 0.0f64;
            let t = b.until(3.0, |b| {
                top = top.max(b.rpm());
                cut = cut.max(b.input.spark_cut);
                !b.drive.st.shifting && b.gear() == 2
            });
            let t = t.expect(spec.id);
            // The driveline winds up for the first few hundredths.
            b.run(0.1);
            // From the road, not the wheel: a tyre may be spinning before the shift.
            let expect = b.drive.road_revs(2) * 30.0 / PI;
            println!("{}: {before:.0} (peak {top:.0}) -> {:.0} rpm, expected {expect:.0}, {t:.3} s", spec.id, b.rpm());
            assert!((b.rpm() / expect - 1.0).abs() < 0.10, "{}", spec.id);
            assert!(top < (before * 1.05).max(1.01 * spec.redline), "{}: flare to {top:.0}", spec.id);
            assert_eq!(b.clunks, 1);
            assert_eq!(cut == 1.0, b.drive.shift_time < 0.1);
            assert!(t < b.drive.shift_time * 1.7 + 0.15, "{}: {t:.3} s", spec.id);
        }
    }

    #[test]
    fn downshift_blips_and_matches() {
        for spec in cars() {
            let mut b = Bench::new(&spec);
            b.c.automatic = true;
            b.c.throttle = 1.0;
            b.until(80.0, |b| b.gear() == 4 && !b.drive.st.shifting).expect(spec.id);
            b.c.automatic = false;
            b.c.throttle = 0.0;
            b.until(40.0, |b| b.rpm() < 0.55 * spec.redline).unwrap();
            assert_eq!(b.shift(-1), ShiftResult::Ok);
            let mut blip = 0.0f64;
            let mut jerk = 0.0f64;
            let t = b
                .until(3.0, |b| {
                    blip = blip.max(b.input.throttle);
                    jerk = jerk.max(b.drive.st.shaft_nm.abs() / b.drive.torque);
                    !b.drive.st.shifting
                })
                .expect(spec.id);
            println!("{}: down in {t:.3} s, blip {blip:.2}, clutch {jerk:.2} of peak torque", spec.id);
            assert!(blip > 0.15 && b.gear() == 3, "{}: blip {blip:.2}", spec.id);
            assert!(t < b.drive.shift_time + 0.5, "{}: {t:.3} s", spec.id);
            assert_eq!(b.stalls, 0);
        }
    }

    #[test]
    fn never_stalls_and_stops_dead() {
        for spec in cars() {
            for pedal in [0.08, 0.25, 0.6, 1.0] {
                for traction in [true, false] {
                    let mut b = Bench::new(&spec);
                    b.c.traction = traction;
                    b.shift(1);
                    b.c.throttle = pedal;
                    let mut low = f64::MAX;
                    b.until(12.0, |b| {
                        low = low.min(b.rpm());
                        b.rpm() > 0.8 * spec.redline && !b.drive.st.clutch_slipping
                    });
                    assert!(b.kmh() > 2.0, "{} did not move at {pedal}", spec.id);
                    assert!(low > 0.7 * spec.idle, "{}: sagged to {low:.0} at {pedal}", spec.id);
                    b.c.throttle = 0.0;
                    b.c.brake = 1.0;
                    b.until(20.0, |b| b.kmh() == 0.0).expect(spec.id);
                    b.run(1.0);
                    assert_eq!((b.kmh(), b.drive.st.wheel_speed), (0.0, 0.0));
                    b.c.brake = 0.0;
                    b.run(1.0);
                    assert_eq!(b.kmh(), 0.0);
                    assert_eq!(b.stalls, 0, "{} at {pedal}", spec.id);
                }
            }
        }
    }

    #[test]
    fn coasts_to_a_stop() {
        let mut b = Bench::new(&sports());
        b.shift(1);
        b.c.throttle = 0.5;
        b.until(5.0, |b| b.kmh() > 25.0).unwrap();
        b.c.throttle = 0.0;
        let mut last = f64::MAX;
        b.run(0.8);
        let t = b.until(90.0, |b| {
            let v = b.drive.st.speed;
            assert!(v <= last + 2e-5, "sped up while coasting at {v}");
            last = v;
            v == 0.0
        });
        println!("coasted for {t:.1?} s, {:.2} km/h, {:.0} rpm, {:?}", b.kmh(), b.rpm(), b.drive.st);
        assert_eq!(b.stalls, 0);
    }

    #[test]
    fn tip_in_shunts_and_settles() {
        // A smooth engine here, so that what is counted is the driveline and not the firing.
        for spec in [sports(), truck(), bike()] {
            let mut d = Drivetrain::new(&spec);
            let mut e = EngineState { running: true, ..Default::default() };
            d.st.ignition = true;
            d.st.gear = 2;
            d.locked = true;
            d.cap = d.full_cap;
            e.omega = 0.6 * d.red;
            d.w.z = e.omega;
            d.st.wheel_speed = e.omega / d.gears[2].ratio;
            d.st.speed = d.st.wheel_speed;
            let mut run = |nm: f64, seconds: f64| {
                let c = Controls { throttle: 0.5, ..Default::default() };
                (0..(seconds * SR) as usize)
                    .map(|_| {
                        let i = d.step(&c, &e);
                        e.omega += (nm - i.load_nm) / spec.inertia * DT;
                        i.load_nm
                    })
                    .collect::<Vec<f64>>()
            };
            run(-0.12 * spec.torque_nm, 0.6);
            let load = run(0.6 * spec.torque_nm, 2.5);
            let end = load[load.len() - 1];
            let mut swings = Vec::new();
            for w in load.windows(3) {
                if w[1] > w[0] && w[1] >= w[2] && w[1] > 1.02 * end {
                    swings.push(w[1] / end - 1.0);
                }
            }
            println!("{}: overshoots {:.2?}", spec.id, swings);
            assert!((1..=5).contains(&swings.len()), "{}: {swings:?}", spec.id);
            assert!(swings[0] > 0.15 && swings.iter().skip(4).all(|s| *s < 0.05));
        }
    }

    #[test]
    fn no_chatter_when_locked() {
        // Torque through a locked clutch must be far smoother than the pulsing engine that feeds it.
        let mut b = Bench::new(&sports());
        b.shift(1);
        b.c.throttle = 1.0;
        b.until(5.0, |b| b.drive.locked && b.rpm() > 5500.0).unwrap();
        b.shift(1);
        b.run(0.9);
        let (mut lo, mut hi, mut slipped) = (f64::MAX, f64::MIN, false);
        b.until(0.1, |b| {
            lo = lo.min(b.input.load_nm);
            hi = hi.max(b.input.load_nm);
            slipped |= b.drive.st.clutch_slipping;
            false
        });
        println!("load {lo:.0}..{hi:.0} Nm");
        assert!(!slipped && hi - lo < 0.35 * 450.0, "{lo:.0}..{hi:.0}");
    }

    #[test]
    fn over_rev_ends_and_queue() {
        let mut b = Bench::new(&sports());
        assert_eq!(b.shift(-1), ShiftResult::AtEnd);
        b.c.throttle = 1.0;
        for _ in 0..3 {
            assert_eq!(b.shift(1), ShiftResult::Ok);
        }
        b.until(4.0, |b| b.gear() == 3).expect("queued shifts");
        b.until(30.0, |b| b.rpm() > 6500.0 && b.drive.locked).unwrap();
        assert_eq!(b.shift(-1), ShiftResult::TooFast);
        assert_eq!(b.gear(), 3);
        // Coasting in neutral, the lever finds a gear that suits the speed.
        b.drive.neutral();
        b.c.throttle = 0.0;
        b.run(1.5);
        assert_eq!(b.gear(), 0);
        assert_eq!(b.shift(1), ShiftResult::Ok);
        b.run(1.5);
        assert!(b.gear() >= 3 && b.drive.locked, "gear {}", b.gear());
        b.c.brake = 0.8;
        b.until(15.0, |b| b.kmh() == 0.0).unwrap();
        // Gear changes at a standstill, down to neutral.
        while b.gear() > 0 {
            assert_eq!(b.shift(-1), ShiftResult::Ok);
            b.run(0.5);
        }
        for _ in 0..6 {
            assert_eq!(b.shift(1), ShiftResult::Ok);
            b.run(0.5);
        }
        assert_eq!((b.gear(), b.shift(1)), (6, ShiftResult::AtEnd));
        assert_eq!(b.stalls, 0);
    }

    #[test]
    fn automatic_kicks_down_and_does_not_hunt() {
        for spec in cars() {
            for pedal in [0.2, 0.35, 0.5, 0.75] {
                let mut b = automatic(&spec);
                b.c.throttle = pedal;
                b.run(if spec.id == "truck" { 90.0 } else { 45.0 });
                let (mut gear, mut changes) = (b.gear(), 0);
                b.until(15.0, |b| {
                    changes += u32::from(b.gear() != gear);
                    gear = b.gear();
                    false
                });
                println!("{} at {pedal}: gear {gear}, {:.0} km/h, {:.0} rpm, {changes} changes", spec.id, b.kmh(), b.rpm());
                assert!(changes <= 2, "{} hunts at {pedal}: {changes}", spec.id);
                assert_eq!(b.stalls, 0);
            }
        }
        let mut b = automatic(&sports());
        b.c.throttle = 0.35;
        b.until(40.0, |b| b.kmh() > 75.0).unwrap();
        let before = b.gear();
        b.c.throttle = 1.0;
        b.run(1.2);
        println!("kick-down {before} -> {}", b.gear());
        assert!(b.gear() < before);
        b.c.throttle = 0.0;
        b.c.brake = 0.6;
        b.until(20.0, |b| b.kmh() == 0.0).unwrap();
        b.run(1.0);
        assert_eq!((b.gear(), b.stalls), (1, 0));
    }

    #[test]
    fn launch_control_holds_and_releases() {
        for spec in cars() {
            let mut b = Bench::new(&spec);
            b.shift(1);
            b.c.brake = 1.0;
            b.run(0.4);
            b.c.throttle = 1.0;
            b.run(1.5);
            assert!(b.drive.st.launch && b.kmh() == 0.0);
            let limit = b.input.limit_rpm.unwrap();
            assert!((b.rpm() / limit - 1.0).abs() < 0.12, "{}: {:.0} of {limit:.0}", spec.id, b.rpm());
            b.c.brake = 0.0;
            b.until(4.0, |b| b.drive.locked).expect(spec.id);
            println!("{}: launched at {limit:.0} rpm, hooked up at {:.0} km/h", spec.id, b.kmh());
            b.run(0.1);
            assert!(b.input.limit_rpm.is_none() && b.stalls == 0);
        }
    }

    #[test]
    fn tyres_spin_and_lock_and_the_assists_stop_that() {
        for traction in [false, true] {
            let mut b = Bench::new(&sports());
            b.c.traction = traction;
            b.shift(1);
            b.c.throttle = 1.0;
            let (mut spin, mut cut) = (0.0f64, 0.0f64);
            b.until(2.5, |b| {
                if b.kmh() > 10.0 {
                    spin = spin.max(b.drive.st.slip);
                }
                cut = cut.max(b.input.spark_cut);
                false
            });
            b.shift(1);
            b.run(2.0);
            b.c.throttle = 0.0;
            b.c.brake = 1.0;
            let mut lock = 0.0f64;
            b.until(1.5, |b| {
                lock = lock.min(b.drive.st.slip);
                false
            });
            println!("assists {traction}: spin {spin:.2}, lock {lock:.2}, spark cut {cut:.2}");
            assert_eq!(spin < 0.35, traction, "spin {spin:.2}");
            assert_eq!(lock > -0.6, traction, "lock {lock:.2}");
            assert_eq!(cut, 0.0, "traction control must not make the engine misfire");
        }
    }

    #[test]
    fn manual_clutch() {
        let mut b = Bench::new(&sports());
        b.c.clutch = 1.0;
        b.run(0.3);
        b.shift(1);
        b.run(0.4);
        b.c.throttle = 0.5;
        b.run(0.8);
        assert_eq!(b.kmh(), 0.0);
        assert!(b.rpm() > 4000.0);
        b.c.clutch = 0.0;
        b.run(1.5);
        assert!(b.kmh() > 15.0);
        b.c.clutch = 1.0;
        b.run(0.5);
        assert!(b.drive.st.shaft_nm == 0.0 && b.drive.st.clutch < 0.01);
        assert_eq!(b.stalls, 0);
    }

    #[test]
    fn propeller_settles_near_the_redline() {
        let spec = prop();
        let mut b = Bench::new(&spec);
        assert_eq!(b.shift(1), ShiftResult::AtEnd);
        b.c.throttle = 1.0;
        b.run(8.0);
        println!("prop: {:.1} %", 100.0 * b.rpm() / spec.redline);
        assert!((b.rpm() / spec.redline - 0.97).abs() < 0.02);
        b.c.throttle = 0.0;
        b.run(5.0);
        assert!(b.engine.st.running && b.rpm() < 1.5 * spec.idle && b.kmh() == 0.0);
    }

    #[test]
    fn ignition_off_runs_down_and_a_stall_restarts() {
        let mut b = Bench::new(&sports());
        b.drive.set_ignition(false);
        b.run(4.0);
        assert!(b.rpm() < 1.0 && !b.input.starter);
        b.drive.set_ignition(true);
        b.run(3.0);
        assert!(b.engine.st.running && !b.input.starter);
        b.engine.st.omega = 0.0;
        b.run(3.0);
        assert!(b.engine.st.running, "did not restart after a stall");
    }

    #[test]
    #[ignore = "timing: run alone with --release --nocapture"]
    fn cost_per_step() {
        crate::dsp::flush_denormals();
        let mut d = Drivetrain::new(&sports());
        let mut e = EngineState { omega: 300.0, rpm: 2865.0, running: true, torque_nm: 200.0, ..Default::default() };
        d.set_ignition(true);
        d.shift(1, &e);
        let c = Controls { throttle: 0.7, automatic: true, ..Default::default() };
        let n = 20_000_000;
        let t = std::time::Instant::now();
        for _ in 0..n {
            let i = d.step(&c, &e);
            e.omega = (e.omega + (300.0 - i.load_nm) * 7.0 * DT).min(800.0);
        }
        println!("{:.1} ns per step ({e:?})", t.elapsed().as_nanos() as f64 / n as f64);
    }
}
