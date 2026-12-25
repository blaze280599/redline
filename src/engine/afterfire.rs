//! Unburnt mixture collecting in the hot exhaust and lighting: pops, bangs and crackle.

use crate::DT;
use crate::P_ATM;
use crate::dsp::Rng;
use crate::pipes::Network;

/// J per kg of mixture that actually lights
const HEAT: f64 = 2.4e6;

#[derive(Clone, Debug)]
struct Pocket {
    /// Node where the gas expands
    node: usize,
    /// Unburnt mixture lying about, kg
    fuel: f64,
    /// The bang in progress: volume flow, m^3/s, and its rise and decay
    amp: f64,
    rise: f64,
    body: f64,
    tail: f64,
    tau: f64,
    /// Largest sensible flow, m^3/s
    limit: f64,
}

#[derive(Clone, Debug)]
pub struct Afterfire {
    pockets: Vec<Pocket>,
    /// Pocket fed by each cylinder
    of: Vec<usize>,
    crackle: f64,
    /// Mixture in one full cylinder, kg
    unit: f64,
    /// Fuel lingers for about two engine cycles' worth of flushing
    rng: Rng,
}

impl Afterfire {
    pub fn new(ports: &[usize], net: &Network, crackle: f64, swept: f64) -> Afterfire {
        let mut pockets: Vec<Pocket> = Vec::new();
        let of = ports
            .iter()
            .map(|&port| {
                let node = net.collector(port);
                pockets.iter().position(|p| p.node == node).unwrap_or_else(|| {
                    let limit = 0.55e5 / net.impedance(node);
                    let quiet = Pocket { node, fuel: 0.0, amp: 0.0, rise: 0.0, body: 0.0, tail: 0.0, tau: 0.002, limit };
                    pockets.push(quiet);
                    pockets.len() - 1
                })
            })
            .collect();
        Afterfire { pockets, of, crackle, unit: swept * 1.15, rng: Rng::new(0xBA) }
    }

    #[inline]
    pub fn feed(&mut self, cylinder: usize, kg: f64) {
        self.pockets[self.of[cylinder]].fuel += kg;
    }

    /// `heat`: exhaust temperature 0..1.
    #[inline]
    pub fn step(&mut self, heat: f64, net: &mut Network) {
        for p in &mut self.pockets {
            if p.fuel > 0.0 {
                p.fuel -= p.fuel * DT * 2.5;
                let charges = p.fuel / self.unit;
                if p.body < 0.05 && charges > 0.06 && heat > 0.12 {
                    let eager = 5.0 * charges.min(5.0) * (0.12 + self.crackle) * (0.4 + heat);
                    if self.rng.uni() < DT * eager * 4.0 {
                        // Mostly little pops, now and then a bang: a squared random number has that spread.
                        let r = self.rng.uni();
                        let lit = p.fuel * (0.12 + 0.5 * r * r);
                        p.fuel -= lit;
                        p.tau = 0.0008 + 0.0022 * self.rng.uni();
                        let flow = 0.34 * lit * HEAT / (1.35 * P_ATM * p.tau);
                        // Big pockets do not burn all at once.
                        p.amp = p.limit * (flow / p.limit) / (1.0 + flow / p.limit);
                        (p.rise, p.body, p.tail) = (0.0, 1.0, 1.0);
                    }
                }
            }
            if p.tail > 0.0 {
                p.body -= p.body * DT / p.tau;
                p.tail -= p.tail * DT / (p.tau * 4.0);
                p.rise += (1.0 - p.rise) * DT / 0.00010;
                // The pocket swells, then shrinks again as it cools: a crack, not a thud.
                let swell = (p.body - 0.25 * p.tail) * p.rise * (1.0 + 0.4 * self.rng.bi());
                if p.tail < 1e-3 {
                    p.tail = 0.0;
                }
                net.set_fire(p.node, if p.tail > 0.0 { p.amp * swell } else { 0.0 });
            }
        }
    }
}
