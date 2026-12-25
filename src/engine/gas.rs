//! Gas flow through openings, valve timing and burn curves.

use crate::R_GAS;
use crate::spec::{Cam, Cycle};

/// Peak of the isentropic flow function and the pressure ratio where flow turns sonic, for gamma 1.37.
const PSI: f64 = 0.682;
const CHOKE: f64 = 0.533;

/// One side of an opening.
#[derive(Clone, Copy, Debug)]
pub struct Side {
    /// Pressure if nothing flowed, Pa
    pub p: f64,
    /// Choked flow of the gas that would leave this side, kg/s per m^2 and Pa: see `choked`
    pub k: f64,
    /// Pressure change per flow, Pa/(kg/s): a wave impedance or one step of a volume filling.
    pub z: f64,
}

/// Choked flow per area and pressure for gas at `kelvin`.
#[inline]
pub fn choked(kelvin: f64) -> f64 {
    PSI / (R_GAS * kelvin).sqrt()
}

/// The same for constants, whose square root the compiler will not take. By Heron's method.
pub const fn choked_at(kelvin: f64) -> f64 {
    let (mut root, mut i) = (500.0, 0);
    while i < 8 {
        root = 0.5 * (root + R_GAS * kelvin / root);
        i += 1;
    }
    PSI / root
}

/// Mass flow from `a` to `b` through `area` (m^2, discharge coefficient included), kg/s.
///
/// Solved together with the pressure change the flow itself causes on both sides, so it is stable at
/// any opening. The isentropic flow function is replaced by the ellipse that fits it within 1 %, which
/// makes the coupled equation a quadratic.
#[inline]
pub fn orifice(a: Side, b: Side, area: f64) -> f64 {
    if a.p >= b.p { downhill(a, b, area) } else { -downhill(b, a, area) }
}

#[inline]
fn downhill(up: Side, down: Side, area: f64) -> f64 {
    let k = area * up.k;
    let choking = 1.0 + k * up.z;
    // Is the far side below the critical pressure even with the choked flow k Pu / choking arriving there?
    if down.p * choking + down.z * k * up.p <= CHOKE * up.p {
        return k * up.p / choking;
    }
    // m^2 = k^2 [Pu^2 - s (Pd - CHOKE Pu)^2] with Pu, Pd linear in m.
    const S: f64 = 1.0 / ((1.0 - CHOKE) * (1.0 - CHOKE));
    let (k2, e, g) = (k * k, down.p - CHOKE * up.p, down.z + CHOKE * up.z);
    let a = 1.0 + k2 * (S * g * g - up.z * up.z);
    let b = k2 * (up.z * up.p + S * e * g);
    let c = k2 * (up.p * up.p - S * e * e);
    ((b * b + a * c.max(0.0)).sqrt() - b).max(0.0) / a
}

/// A curve sampled over the whole cycle, for lift and burn profiles.
#[derive(Clone, Debug)]
pub struct Table {
    y: Box<[f32]>,
    scale: f64,
}

impl Table {
    fn new(n: usize, span: f64, f: impl Fn(f64) -> f64) -> Table {
        Table { y: (0..=n + 1).map(|i| f(i as f64 * span / n as f64) as f32).collect(), scale: n as f64 / span }
    }
    /// `x` in 0..=span.
    #[inline]
    pub fn at(&self, x: f64) -> f64 {
        // Via 32 bits because that conversion is a single instruction.
        let u = x.max(0.0) * self.scale;
        let i = (u as i32 as usize).min(self.y.len() - 2);
        let (a, b) = (self.y[i], self.y[i + 1]);
        a as f64 + (b - a) as f64 * (u - i as i32 as f64)
    }
}

/// Opening of both valves (or ports) against cycle angle, 0..1.
#[derive(Clone, Debug)]
pub struct Timing {
    pub exhaust: Table,
    pub intake: Table,
    /// Closing angles, for the valve-seat ticks.
    pub evc: f64,
    pub ivc: f64,
}

impl Timing {
    pub fn new(cam: &Cam, cycle: Cycle) -> Timing {
        let two = cycle == Cycle::TwoStroke;
        let span = if two { 360.0 } else { 720.0 };
        let curve = |open: f64, close: f64| {
            Table::new(span as usize * 2, span, move |a| {
                // A closing past the end of the cycle wraps round.
                let a = if close > span && a < close - span { a + span } else { a };
                match cycle {
                    Cycle::FourStroke => poppet((a - open) / (close - open)),
                    Cycle::Rotary => side_port((a - open) / (close - open)),
                    Cycle::TwoStroke => piston_port(a, open),
                }
            })
        };
        let (evc, ivc) = if two { (360.0 - cam.evo, 360.0 - cam.ivo) } else { (cam.evc, cam.ivc) };
        Timing { exhaust: curve(cam.evo, evc), intake: curve(cam.ivo, ivc), evc: evc % span, ivc: ivc % span }
    }
}

/// Cam lift, then curtain area that saturates once the port throat is the narrower one.
fn poppet(u: f64) -> f64 {
    if !(0.0..=1.0).contains(&u) {
        return 0.0;
    }
    // The cube is the slow ramp that sets a valve down gently; it keeps overlap flow realistic.
    let lift = (std::f64::consts::PI * u).sin().powi(3);
    lift * 2.4 / (1.0 + 1.4 * lift)
}

/// A rotor flank or apex seal sweeping across a port: quick to open, long fully open.
fn side_port(u: f64) -> f64 {
    let ramp = |x: f64| crate::dsp::smooth01(x * 3.6);
    ramp(u) * ramp(1.0 - u)
}

/// Port in the cylinder wall, uncovered in proportion to how far the piston has passed its top edge.
fn piston_port(a: f64, open: f64) -> f64 {
    let c = |deg: f64| deg.to_radians().cos();
    ((c(open) - c(a)) / (c(open) + 1.0)).max(0.0).powf(0.85)
}

/// Fraction of the charge burnt against fraction of the burn duration.
#[derive(Clone, Debug)]
pub struct BurnCurves {
    /// Turbulent flame, or the diffusion part of a diesel burn.
    pub main: Table,
    /// Premixed part of a diesel burn: over in a few degrees, which is the knock.
    pub premixed: Table,
}

impl BurnCurves {
    pub fn new(fuel: crate::spec::Fuel) -> BurnCurves {
        use crate::spec::Fuel::*;
        let main = move |u: f64| match fuel {
            Petrol => 1.0 - (-6.0 * u.powi(3)).exp(),
            Diesel => 1.0 - (-4.8 * u.powf(1.15)).exp(),
            // Nitromethane carries its own oxygen: a long tail that is still alight at valve opening.
            Nitro => 1.0 - (-3.6 * u.powi(2)).exp(),
        };
        let end = main(1.0);
        BurnCurves {
            main: Table::new(256, 1.0, move |u| main(u.min(1.0)) / end),
            premixed: Table::new(512, 1.0, |u| crate::dsp::smooth01(u / 0.09)),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn side(p: f64, z: f64) -> Side {
        Side { p, k: choked(400.0), z }
    }

    #[test]
    fn orifice_matches_isentropic_flow() {
        let g = 1.37f64;
        for r in [0.2, 0.5, 0.6, 0.7, 0.8, 0.9, 0.97] {
            let rr = f64::max(r, 0.533);
            let exact = 1e5 / (R_GAS * 400.0).sqrt()
                * (2.0 * g / (g - 1.0) * (rr.powf(2.0 / g) - rr.powf((g + 1.0) / g))).sqrt();
            let got = orifice(side(1e5, 0.0), side(1e5 * r, 0.0), 1.0);
            assert!((got / exact - 1.0).abs() < 0.015, "ratio {r}: {got} vs {exact}");
        }
    }

    /// With realistic impedances even a huge hole cannot push flow past pressure balance.
    #[test]
    fn orifice_never_overshoots_equilibrium() {
        for area in [1e-6, 1e-4, 1e-2, 10.0] {
            for (pa, pb) in [(6e5, 1e5), (1.2e5, 1e5), (1.0001e5, 1e5), (0.4e5, 1e5), (1e5, 1e5)] {
                let (za, zb) = (3e6, 5e5);
                let m = orifice(side(pa, za), side(pb, zb), area);
                let gap = (pa - za * m) - (pb + zb * m);
                assert!(gap * (pa - pb) >= -1e-3, "area {area}, {pa} -> {pb}: gap {gap}");
            }
        }
    }

    #[test]
    fn valves_are_shut_outside_their_window() {
        let cam = Cam { evo: 130.0, evc: 372.0, ivo: 348.0, ivc: 586.0, breath: 1.0 };
        let t = Timing::new(&cam, Cycle::FourStroke);
        assert_eq!(t.exhaust.at(100.0), 0.0);
        assert!((t.exhaust.at(251.0) - 1.0).abs() < 1e-3);
        assert_eq!(t.exhaust.at(400.0), 0.0);
        assert!(t.intake.at(360.0) > 0.0 && t.exhaust.at(360.0) > 0.0);
    }
}
