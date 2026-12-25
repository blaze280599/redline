//! What the ironwork radiates: pressure rise and piston slap ringing the block, valve gear ticking.

use super::cylinder::Work;
use crate::dsp::{Biquad, OnePole, Rng};
use crate::spec::EngineSpec;
use crate::{DT, SR};

const MODES: usize = 5;

#[derive(Clone, Debug)]
pub struct Block {
    modes: [Biquad; MODES],
    level: [f64; MODES],
    /// How strongly each cylinder drives each mode: they sit at different places along the block.
    grip: Vec<[f32; MODES]>,
    /// Decaying bursts, Pa: valve seats and piston slap
    tick: f64,
    slap: f64,
    tick_tone: OnePole,
    smooth: OnePole,
    clatter: f64,
    slap_scale: f64,
    rng: Rng,
}

impl Block {
    pub fn new(spec: &EngineSpec) -> Block {
        let mut rng = Rng::new(0xB1);
        let [a, b, c] = spec.voice.block_hz;
        let hz = [a, b, c, (b * c).sqrt() * 1.07, (c * 1.65).min(9000.0)];
        let q = [3.0, 4.5, 5.0, 6.0, 4.0];
        Block {
            modes: std::array::from_fn(|i| Biquad::bandpass(hz[i].clamp(40.0, 20_000.0), q[i], SR)),
            level: [1.0, 1.1, 0.9, 0.7, 0.6],
            grip: spec.cylinders.iter().map(|_| std::array::from_fn(|_| (0.75 + 0.5 * rng.bi()) as f32)).collect(),
            tick: 0.0,
            slap: 0.0,
            tick_tone: OnePole::new(6500.0),
            smooth: OnePole::new(10_000.0),
            clatter: spec.voice.clatter,
            slap_scale: 1.0,
            rng,
        }
    }

    /// Collects what the cylinders do in one step.
    pub fn begin(&self) -> Hits {
        Hits::default()
    }

    /// `speed`: share of the redline.
    #[inline]
    pub fn add(&mut self, hits: &mut Hits, cylinder: usize, w: &Work, speed: f64) {
        let grip = &self.grip[cylinder];
        for (h, g) in hits.0.iter_mut().zip(grip) {
            *h += w.dp as f32 * g;
        }
        if w.seats > 0 {
            // Seating velocity follows cam speed, but the lash and hydraulics keep some noise at idle.
            let hit = 2500.0 * self.clatter * (0.18 + speed * (0.4 + speed)) * w.seats as f64;
            self.tick += hit * (0.7 + 0.6 * self.rng.uni());
        }
        if w.slap > 0.0 {
            self.slap += w.slap * 0.0035 * self.slap_scale * (0.6 + 0.8 * self.rng.uni());
        }
    }

    #[inline]
    pub fn step(&mut self, hits: &Hits) -> f64 {
        let burst = self.tick_tone.lp(self.tick * self.rng.bi()) * 3.0 + self.slap * (0.5 + self.rng.bi());
        self.tick -= self.tick * DT * 2400.0;
        self.slap -= self.slap * DT * 1500.0;
        let mut sum = 0.0;
        for ((m, level), h) in self.modes.iter_mut().zip(self.level).zip(hits.0) {
            sum += m.run(h as f64 + burst) * level;
        }
        self.smooth.lp(sum)
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Hits([f32; MODES]);
