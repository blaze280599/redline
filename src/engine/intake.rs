//! Air path: runners, plenum, throttle plate, inlet duct and its open mouth.

use super::gas::{Side, choked_at, orifice};
use crate::dsp::{OnePole, Rng};
use crate::pipes::{Mouth, Pipe, PipeSpec};
use crate::spec::{Cycle, EngineSpec};
use crate::{DT, P_ATM, R_GAS};

pub const T_INTAKE: f64 = 315.0;
pub const K_INTAKE: f64 = choked_at(T_INTAKE);
/// Speed of sound and density of intake air
const C: f64 = 353.0;
/// Lowest pressure the flow equations will believe, Pa
const VACUUM: f64 = 0.03 * P_ATM;
const RHO: f64 = P_ATM / (R_GAS * T_INTAKE);

/// Port (a end) to plenum or throttle plate (b end).
#[derive(Clone, Debug)]
struct Runner {
    pipe: Pipe,
    /// Waves arriving at and leaving from the port end and the far end, Pa
    at: [f32; 2],
    out: [f32; 2],
    /// Flow into the port end, kg/s
    flow: f64,
}

/// A throttle plate with a pipe to the open air (a = plate, b = mouth).
#[derive(Clone, Debug)]
struct Inlet {
    pipe: Pipe,
    at: [f32; 2],
    out: [f32; 2],
    /// Pa/(kg/s)
    z: f64,
    mouth: Mouth,
    hiss: OnePole,
}

impl Inlet {
    fn new(index: usize, len: f64, area: f64) -> Inlet {
        Inlet {
            pipe: air_pipe(len, area, 9000.0, 0.985).stagger(index + 16),
            at: [0.0; 2],
            out: [0.0; 2],
            z: C / area,
            mouth: Mouth::new(area, C, RHO, 0.5),
            hiss: OnePole::new(4000.0),
        }
    }

    /// Upstream side of the plate. `boost` is added by the compressor in between.
    #[inline]
    fn side(&self, boost: f64) -> Side {
        let p = (P_ATM + boost + 2.0 * self.at[0] as f64).max(VACUUM);
        Side { p, k: K_INTAKE, z: self.z }
    }

    /// `out`: kg/s flowing from the engine into the duct. Returns the sound at the mouth, Pa.
    #[inline]
    fn finish(&mut self, out: f64, drop: f64, rng: &mut Rng) -> f64 {
        let push = out * self.z;
        let (back, sound) = self.mouth.step(self.at[1] as f64, rng);
        self.out = [self.at[0] + push as f32, back as f32];
        // Air tearing past the plate edge: loudest part-open, with a big pressure drop across it.
        let hiss = self.hiss.lp(rng.bi()) * push.abs() * (drop / P_ATM).min(1.0) * 0.06;
        sound + hiss
    }
}

fn air_pipe(len: f64, area: f64, loss_hz: f64, gain: f64) -> Pipe {
    Pipe::new(&PipeSpec { len, area, c: C, rho: RHO, loss_hz, gain, steepen: 0.0 })
}

#[derive(Clone, Debug)]
pub struct Intake {
    runners: Vec<Runner>,
    individual: bool,
    /// One, or one per runner with individual throttles
    inlets: Vec<Inlet>,
    /// Pa absolute
    pub plenum: f64,
    volume: f64,
    /// Wide-open effective area of all plates together, m^2
    pub throttle_area: f64,
    /// Cross-section of one runner, m^2
    pub runner_area: f64,
    /// Pressure step per mass flow at either end of a runner, Pa/(kg/s): c / area. Holds at any density.
    z: f64,
    smoothed: f64,
}

impl Intake {
    /// `runners`: how many separate intake ports the engine has.
    pub fn new(spec: &EngineSpec, runners: usize, piston_area: f64, rng: &mut Rng) -> Intake {
        let n = runners.max(1) as f64;
        let breath = spec.high_cam.map_or(spec.cam.breath, |h| h.1.breath);
        let bore_area = piston_area * breath;
        // Few cylinders share a plate badly, because their intake strokes do not overlap.
        let sharing = if spec.intake.individual_throttles { 3.0 } else { (5.0 / n).max(1.0).powf(0.75) };
        let two = if spec.cycle == Cycle::TwoStroke { 1.3 } else { 1.0 };
        let throttle_area = 0.10 * bore_area * n * sharing * two;
        let len = spec.intake.runner_len.max(0.03);
        let individual = spec.intake.individual_throttles;
        let runner_len = if individual { len * 0.65 } else { len };
        let runner_area = 0.27 * bore_area;
        Intake {
            runners: (0..runners)
                .map(|i| Runner {
                    // Unity gain: a broadband loss would act as an air leak under vacuum.
                    pipe: air_pipe(runner_len * (1.0 + 0.008 * rng.bi()), runner_area, 7000.0, 1.0).stagger(i),
                    at: [0.0; 2],
                    out: [0.0; 2],
                    flow: 0.0,
                })
                .collect(),
            individual,
            inlets: if individual {
                (0..runners).map(|i| Inlet::new(i, len * 0.35 * (1.0 + 0.01 * rng.bi()), runner_area * 1.35)).collect()
            } else {
                vec![Inlet::new(0, spec.intake.duct_len.max(0.05), throttle_area * 1.6)]
            },
            plenum: P_ATM,
            volume: (spec.intake.plenum_l * 1e-3).max(1e-4),
            throttle_area,
            runner_area,
            z: C / runner_area,
            smoothed: P_ATM,
        }
    }

    /// Start with a manifold already pumped down (or up) to `p`.
    pub fn preset(&mut self, p: f64) {
        self.plenum = p;
        self.smoothed = p;
        for r in &mut self.runners {
            r.at = r.pipe.fill(p - P_ATM);
            r.out = [0.5 * (p - P_ATM) as f32; 2];
        }
    }

    /// Smoothed absolute pressure behind the plates, Pa
    pub fn manifold(&self) -> f64 {
        self.smoothed
    }

    #[inline]
    pub fn arrive(&mut self) {
        for r in &mut self.runners {
            r.at = r.pipe.turn(r.out);
        }
        for i in &mut self.inlets {
            i.at = i.pipe.turn(i.out);
        }
    }

    /// Absolute pressure at an intake port without the caller's own flow, and Pa per kg/s.
    #[inline]
    pub fn port(&self, runner: usize, own: f64) -> (f64, f64) {
        let r = &self.runners[runner];
        ((P_ATM + 2.0 * r.at[0] as f64 + (r.flow - own) * self.z).max(VACUUM), self.z)
    }

    #[inline]
    pub fn set_flow(&mut self, runner: usize, old: f64, new: f64) {
        self.runners[runner].flow += new - old;
    }

    /// Close the step: plates, plenum, mouths. `open` is the total effective plate area, m^2.
    /// Returns the sound outside, Pa.
    #[inline]
    pub fn finish(&mut self, open: f64, boost: f64, rng: &mut Rng) -> f64 {
        let sound = if self.individual { self.finish_individual(open, boost, rng) } else { self.finish_plenum(open, boost, rng) };
        self.smoothed += (self.plenum - self.smoothed) * DT * 40.0;
        sound
    }

    #[inline]
    fn finish_individual(&mut self, open: f64, boost: f64, rng: &mut Rng) -> f64 {
        let each = open / self.runners.len() as f64;
        let (mut sound, mut mean) = (0.0, 0.0);
        for (r, inlet) in self.runners.iter_mut().zip(&mut self.inlets) {
            let p = (P_ATM + 2.0 * r.at[1] as f64).max(VACUUM);
            let outside = inlet.side(boost);
            let m = orifice(Side { p, k: K_INTAKE, z: self.z }, outside, each);
            r.out = [r.at[0] + (r.flow * self.z) as f32, r.at[1] - (m * self.z) as f32];
            sound += inlet.finish(m, (outside.p - p).abs(), rng);
            mean += p;
        }
        self.plenum = mean / self.runners.len() as f64;
        sound
    }

    #[inline]
    fn finish_plenum(&mut self, open: f64, boost: f64, rng: &mut Rng) -> f64 {
        // One implicit step of the plenum filling from all runners at once, in kg/s per Pa.
        let fill = self.volume / (1.4 * R_GAS * T_INTAKE * DT);
        let arriving = self.runners.iter().map(|r| r.at[1]).sum::<f32>() as f64 / self.z;
        let z = 1.0 / (fill + self.runners.len() as f64 / self.z);
        let p = ((fill * (self.plenum - P_ATM) + 2.0 * arriving) * z + P_ATM).max(VACUUM);
        let outside = self.inlets[0].side(boost);
        let m = orifice(Side { p, k: K_INTAKE, z }, outside, open);
        self.plenum = (p - z * m).clamp(VACUUM, 12.0 * P_ATM);
        let gauge = (self.plenum - P_ATM) as f32;
        for r in &mut self.runners {
            r.out = [r.at[0] + (r.flow * self.z) as f32, gauge - r.at[1]];
        }
        self.inlets[0].finish(m, (outside.p - p).abs(), rng)
    }
}
