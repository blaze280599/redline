//! Making engines perform: scripted driving for listening, steady running for measuring.

use crate::analysis::{Halver, Track, block_dc};
use crate::autopilot::Autopilot;
use crate::engine::Engine;
use crate::rig::{Levels, Rig, Telemetry};
use crate::spec::{EngineSpec, Induction};
use crate::types::*;
use crate::{OVERSAMPLE, RATE};
use std::time::Instant;

/// Frames between decisions, as in the live audio callback.
const CHUNK: usize = 64;
const TICK: f64 = CHUNK as f64 / RATE as f64;
/// A warm start appears out of nothing, which pops. This many frames are played before recording.
const PREROLL: usize = RATE as usize / 2;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Script {
    Show,
    Idle,
    Sweep,
    Pull,
    Rev,
}

impl Script {
    pub const ALL: [Script; 5] = [Script::Show, Script::Idle, Script::Sweep, Script::Pull, Script::Rev];
    pub fn name(self) -> &'static str {
        match self {
            Script::Show => "show",
            Script::Idle => "idle",
            Script::Sweep => "sweep",
            Script::Pull => "pull",
            Script::Rev => "rev",
        }
    }
    pub fn seconds(self) -> f64 {
        match self {
            Script::Show => 45.0,
            Script::Idle => 10.0,
            Script::Sweep => 20.0,
            Script::Pull => 30.0,
            Script::Rev => 14.0,
        }
    }
}

/// A recording together with where the crank was.
pub struct Take {
    pub frames: Vec<[f32; 2]>,
    pub track: Track,
}

impl Take {
    pub fn new(spec: &EngineSpec) -> Take {
        Take { frames: Vec::new(), track: Track::new(spec.cycle.degrees()) }
    }
    pub fn push(&mut self, frame: [f32; 2], t: &Telemetry) {
        self.frames.push(frame);
        self.track.push_theta(t.engine.theta, t.engine.rpm);
    }
}

/// Play a script; `sink` receives every output frame.
pub fn perform(spec: &EngineSpec, mic: Mic, script: Script, seconds: f64, mut sink: impl FnMut([f32; 2], &Telemetry)) {
    let frames = (seconds * RATE as f64) as usize;
    let mut rig = Rig::new(spec);
    rig.set_mic(mic);
    if script == Script::Sweep {
        return sweep(rig, frames, sink);
    }
    let mut pilot = Autopilot::new(spec);
    if script == Script::Show {
        rig.start();
    } else {
        rig.warm_start();
        rig.render(&Controls::default(), &mut vec![[0.0; 2]; PREROLL]);
    }
    let mut last_shift = 0.0;
    let mut done = 0;
    while done < frames {
        let t = done as f64 / RATE as f64;
        let now = rig.telemetry();
        let controls = match script {
            Script::Show => {
                let plan = pilot.tick(TICK, &now);
                if plan.toggle_ignition {
                    rig.toggle_ignition();
                }
                if plan.shift != 0 {
                    rig.shift(plan.shift);
                }
                plan.controls
            }
            Script::Pull => {
                let braking = t > seconds * 0.8;
                let top = now.engine.limiter || now.engine.rpm > spec.redline * 0.97;
                let up = now.drive.gear == 0 || (top && !now.drive.shifting && now.drive.gear < now.drive.gears);
                if t > 1.0 && !braking && up && t - last_shift > 0.6 {
                    rig.shift(1);
                    last_shift = t;
                }
                Controls {
                    throttle: if t > 1.2 && !braking { 1.0 } else { 0.0 },
                    brake: if braking { 0.6 } else { 0.0 },
                    automatic: braking,
                    ..Default::default()
                }
            }
            Script::Rev => Controls { throttle: revving(t % 14.0), ..Default::default() },
            Script::Idle | Script::Sweep => Controls::default(),
        };
        for _ in 0..CHUNK.min(frames - done) {
            let f = rig.frame(&controls);
            sink(f, &rig.telemetry());
        }
        done += CHUNK;
    }
}

/// Throttle for blips, a sustained part-throttle rev, and three seconds on the limiter.
fn revving(t: f64) -> f64 {
    const PLAN: [(f64, f64, f64); 7] = [
        (1.0, 0.14, 0.7),
        (2.4, 0.16, 1.0),
        (3.0, 0.20, 1.0),
        (5.0, 1.5, 0.3),
        (7.5, 3.0, 1.0),
        (12.0, 0.15, 1.0),
        (12.5, 0.15, 1.0),
    ];
    PLAN.iter().find(|(at, long, _)| (*at..at + long).contains(&t)).map_or(0.0, |p| p.2)
}

/// Up through the speeds at full throttle for three quarters of the time, then down with it closed.
fn sweep(mut rig: Rig, frames: usize, mut sink: impl FnMut([f32; 2], &Telemetry)) {
    rig.warm_start();
    let slowest = (rig.spec.idle * 1.3).min(rig.spec.redline * 0.5);
    let fastest = rig.spec.redline * 0.99;
    for i in 0..PREROLL + frames {
        let u = i.saturating_sub(PREROLL) as f64 / frames as f64;
        let up = u < 0.75;
        let share = if up { u / 0.75 } else { (1.0 - u) / 0.25 };
        rig.set_dyno(Some((slowest + (fastest - slowest) * share, if up { 1.0 } else { 0.0 })));
        let frame = rig.frame(&Controls::default());
        if i >= PREROLL {
            sink(frame, &rig.telemetry());
        }
    }
}

/// The bare engine held at one speed, sources recorded separately before any microphone.
pub struct Steady {
    pub torque_nm: f64,
    pub boost_bar: f64,
    pub exhaust: Vec<Vec<f64>>,
    pub intake: Vec<Vec<f64>>,
    pub mech: Vec<Vec<f64>>,
    pub track: Track,
}

/// `levels` scale the sources so that 0 dB is full throttle at 70 % of the redline.
pub fn steady(spec: &EngineSpec, levels: Levels, rpm: f64, throttle: f64) -> Steady {
    let mut engine = Engine::new(spec);
    engine.warm_start();
    let input = EngineIn { throttle, ignition: true, hold_rpm: Some(rpm), ..Default::default() };
    let cycle_s = spec.cycle.degrees() / 6.0 / rpm;
    let spool = if matches!(spec.induction, Induction::Turbo { .. }) { 2.0 } else { 0.0 };
    let settle = f64::max(0.6 + spool, 10.0 * cycle_s);
    // At least 40 cycles, so that the order analysis can average four windows.
    let frames = ((42.0 * cycle_s).clamp(1.0, 12.0) * RATE as f64) as usize;
    for _ in 0..(settle * crate::SR) as usize {
        engine.step(&input);
    }
    let mut s = Steady {
        torque_nm: 0.0,
        boost_bar: 0.0,
        exhaust: vec![Vec::new(); 2],
        intake: vec![Vec::new()],
        mech: vec![Vec::new()],
        track: Track::new(spec.cycle.degrees()),
    };
    // `Levels` bring the two sides *together* to unit power; reports average over channels.
    let side = levels.exhaust * std::f64::consts::SQRT_2;
    let mut halvers: [Halver; 4] = Default::default();
    // The filters start empty, so what comes out while they fill is not sound.
    const FILL: usize = 64;
    for n in 0..FILL + frames {
        let pair: [EngineOut; OVERSAMPLE] = std::array::from_fn(|_| engine.step(&input));
        let mut half = |i: usize, f: fn(&EngineOut) -> f64| halvers[i].push([f(&pair[0]), f(&pair[1])]);
        let left = half(0, |o| o.exhaust[0]) * side;
        let right = half(1, |o| o.exhaust[1]) * side;
        let intake = half(2, |o| o.intake) * levels.intake;
        let mech = half(3, |o| o.mech) * levels.mech;
        if n < FILL {
            continue;
        }
        s.exhaust[0].push(left);
        s.exhaust[1].push(right);
        s.intake[0].push(intake);
        s.mech[0].push(mech);
        let st = engine.state();
        s.torque_nm += st.torque_nm / frames as f64;
        s.boost_bar += st.boost_pa / 1e5 / frames as f64;
        s.track.push_theta(st.theta, st.rpm);
    }
    for x in s.exhaust.iter_mut().chain(&mut s.intake).chain(&mut s.mech) {
        block_dc(x);
    }
    s
}

/// (seconds to build the rig, times faster than real time) at full throttle in neutral.
pub fn speed(spec: &EngineSpec) -> (f64, f64) {
    let began = Instant::now();
    let mut rig = Rig::new(spec);
    let build = began.elapsed().as_secs_f64();
    rig.warm_start();
    let controls = Controls { throttle: 1.0, ..Default::default() };
    let mut out = vec![[0f32; 2]; RATE as usize / 4];
    rig.render(&controls, &mut out);
    // The best of several runs: anything slower was somebody else using the processor.
    let best = (0..6).map(|_| {
        let began = Instant::now();
        rig.render(&controls, &mut out);
        began.elapsed().as_secs_f64()
    });
    (build, 0.25 / best.fold(f64::INFINITY, f64::min).max(1e-9))
}

/// Best torque at full throttle over the speed range: (Nm, rpm).
pub fn peak_torque(spec: &EngineSpec) -> (f64, f64) {
    let mut engine = Engine::new(spec);
    engine.warm_start();
    let spool = if matches!(spec.induction, Induction::Turbo { .. }) { 1.5 } else { 0.0 };
    let mut best = (f64::MIN, 0.0);
    // Downwards, so that a turbo spools up once.
    for share in [0.9, 0.8, 0.7, 0.55, 0.4, 0.25] {
        let rpm = (spec.redline * share).max(spec.idle * 1.2);
        let input = EngineIn { throttle: 1.0, ignition: true, hold_rpm: Some(rpm), ..Default::default() };
        let cycles = |n: f64| (n * spec.cycle.degrees() / 6.0 / rpm * crate::SR) as usize;
        let settle = ((0.5 + if share == 0.9 { spool } else { 0.0 }) * crate::SR) as usize;
        for _ in 0..settle.max(cycles(6.0)) {
            engine.step(&input);
        }
        let count = cycles(6.0);
        let sum: f64 = (0..count)
            .map(|_| {
                engine.step(&input);
                engine.state().torque_nm
            })
            .sum();
        if sum / count as f64 > best.0 {
            best = (sum / count as f64, rpm);
        }
    }
    best
}
