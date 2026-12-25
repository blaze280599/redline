//! Turbo and Roots states. Their sound is made in `voices.rs`.

use crate::DT;
use crate::spec::{Cycle, EngineSpec, Fuel, Induction};

#[derive(Clone, Debug)]
pub struct Charger {
    kind: Induction,
    diesel: bool,
    scavenges: bool,
    /// Exhaust flow that brings the turbo to full boost, kg/s
    full_flow: f64,
    /// Shaft speed, 0..1
    pub shaft: f64,
    /// In the charge pipe above atmosphere, Pa
    pub boost: f64,
}

impl Charger {
    pub fn new(spec: &EngineSpec, swept_total: f64) -> Charger {
        let rated = match spec.induction {
            Induction::Turbo { boost_bar, .. } => boost_bar,
            _ => 0.0,
        };
        let cycles = spec.redline * 0.42 / 60.0 * 360.0 / spec.cycle.degrees();
        Charger {
            kind: spec.induction,
            diesel: spec.fuel == Fuel::Diesel,
            scavenges: spec.cycle == Cycle::TwoStroke,
            full_flow: swept_total * 1.05 * (1.0 + 0.8 * rated) * cycles,
            shaft: 0.0,
            boost: 0.0,
        }
    }

    /// Mean effective pressure the crank spends driving a Roots blower, Pa.
    pub fn crank_load(&self) -> f64 {
        if let Induction::Roots { .. } = self.kind { 0.45 * self.boost } else { 0.0 }
    }

    /// Straight to where full throttle would settle, for the dyno.
    pub fn spin_up(&mut self, speed: f64) {
        self.boost = match self.kind {
            Induction::Natural => 0.0,
            Induction::Turbo { boost_bar, .. } => {
                self.shaft = 1.0;
                boost_bar * 1e5
            }
            Induction::Roots { .. } => self.roots(1.0, speed),
        };
    }

    /// Settled Roots boost, Pa. It pumps a fixed volume, so pressure builds with speed.
    fn roots(&self, plate: f64, speed: f64) -> f64 {
        let asked = if self.scavenges || self.diesel { 1.0 } else { crate::dsp::smooth01(plate * 1.3) };
        self.rated_boost() * 1e5 * asked * (0.12 + 1.1 * speed).min(1.0)
    }

    /// Bar
    pub fn rated_boost(&self) -> f64 {
        match self.kind {
            Induction::Turbo { boost_bar, .. } | Induction::Roots { boost_bar, .. } => boost_bar,
            Induction::Natural => 0.0,
        }
    }

    /// `flow`: exhaust, kg/s of gas at 1000 K. `plate`: 0..1. `speed`: share of the redline.
    #[inline]
    pub fn step(&mut self, flow: f64, plate: f64, speed: f64) {
        match self.kind {
            Induction::Natural => {}
            Induction::Turbo { boost_bar, spool, .. } => {
                // Turbine work grows faster than the flow; the wastegate caps it at full boost.
                let drive = (flow / self.full_flow).clamp(0.0, 1.6);
                let target = (drive * (0.55 + 0.45 * drive)).min(1.0);
                let lag = if target > self.shaft { 0.42 / (0.4 + drive) } else { 0.9 };
                self.shaft += (target - self.shaft) * DT / (lag * spool.max(0.05));
                let made = boost_bar * 1e5 * self.shaft * self.shaft;
                // Shutting the plate opens the dump valve, or leaves the compressor to surge.
                let shut = !self.diesel && plate < 0.12;
                let (to, tau) = if shut { (0.12 * made, 0.05) } else { (made, 0.07) };
                self.boost += (to - self.boost) * DT / tau;
            }
            Induction::Roots { .. } => {
                let made = self.roots(plate, speed);
                self.boost += (made - self.boost) * DT / 0.06;
            }
        }
    }
}
