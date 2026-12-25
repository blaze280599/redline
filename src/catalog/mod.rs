//! Every engine, grouped by family. Order here is the order on screen.
//!
//! Numbers are modelled on real engines; names are generic. Conventions used by the data files:
//! ports are listed by cylinder *number*, and `fire` turns a firing order into the spec's list.
use crate::spec::*;

mod heavy;
mod inline;
mod small;
mod vee;

pub fn all() -> Vec<EngineSpec> {
    let mut v = vee::engines();
    v.extend(inline::engines());
    v.extend(small::engines());
    v.extend(heavy::engines());
    v
}

/// Block resonances, Hz: the bigger and heavier the casting, the lower it rings.
const ALLOY: [f64; 3] = [950.0, 2150.0, 4100.0];
const IRON: [f64; 3] = [720.0, 1650.0, 3200.0];
const RACE: [f64; 3] = [1250.0, 2700.0, 5200.0];
const BIKE: [f64; 3] = [1400.0, 3100.0, 5800.0];
const DIESEL: [f64; 3] = [520.0, 1350.0, 2700.0];

/// `n` firings spread evenly over `cycle` shaft degrees.
fn even(n: usize, cycle: f64) -> Vec<f64> {
    (0..n).map(|i| i as f64 * cycle / n as f64).collect()
}

/// Two alternating gaps, as from a shared crankpin whose V angle does not suit the cylinder count.
fn odd_fire(n: usize, gap_a: f64, gap_b: f64) -> Vec<f64> {
    (0..n).map(|i| (i / 2) as f64 * (gap_a + gap_b) + (i % 2) as f64 * gap_a).collect()
}

/// Cylinder numbers (from 1) in firing order, their angles, and the port of each cylinder by number.
fn fire(order: &[usize], deg: &[f64], ports: &[usize]) -> Vec<Cylinder> {
    let ports: Vec<usize> = order.iter().map(|c| ports[c - 1]).collect();
    cylinders(deg, &ports)
}

/// Ports by cylinder number when odd numbers are on the left bank and even ones on the right.
fn odd_even(left: &[usize], right: &[usize]) -> Vec<usize> {
    left.iter().zip(right).flat_map(|(&l, &r)| [l, r]).collect()
}

/// 4-2-1 header. `pairs` holds cylinder numbers that share a secondary. Returns (ports, collector).
fn tri_y(ex: &mut Exhaust, lens: [f64; 4], dia: f64, pairs: [[usize; 2]; 2], second: Bore) -> (Vec<usize>, usize) {
    let mut ports = vec![0; 4];
    let collector = ex.node();
    for (i, pair) in pairs.iter().enumerate() {
        let (p, y) = ex.headers(&pair.map(|c| lens[c - 1]), dia);
        ports[pair[0] - 1] = p[0];
        ports[pair[1] - 1] = p[1];
        ex.join(y, collector, Bore { len: second.len * (1.0 + 0.03 * i as f64), ..second });
    }
    (ports, collector)
}

/// Cast log manifold: ports `pitch` apart along one straight pipe. Returns (ports, open end).
fn log(ex: &mut Exhaust, stubs: &[f64], dia: f64, pitch: Bore) -> (Vec<usize>, usize) {
    let mut end = None;
    let ports = stubs
        .iter()
        .map(|&len| {
            let port = ex.node();
            let at = match end {
                Some(last) => ex.run(last, pitch),
                None => ex.node(),
            };
            ex.join(port, at, Bore { temp: pitch.temp, ..Bore::header(len, dia) });
            end = Some(at);
            port
        })
        .collect();
    (ports, end.expect("a manifold needs a port"))
}

/// Fan out from `at` into one tailpipe per pan position, each a little longer than the last.
fn tails(ex: &mut Exhaust, at: usize, w: Bore, pans: &[f64]) {
    for (i, &pan) in pans.iter().enumerate() {
        let end = ex.run(at, Bore { len: w.len * (1.0 + 0.04 * i as f64), ..w });
        ex.tip(end, pan);
    }
}

/// Every bank's collector blows through its own scroll or turbo into one shared outlet.
fn turbines(ex: &mut Exhaust, inlets: &[usize], gain: f64) -> usize {
    let out = ex.node();
    for &i in inlets {
        ex.join(i, out, Bore::turbine(gain));
    }
    out
}

/// Straight-through box: a perforated core of about the pipe's own bore, wrapped in packing. Unlike an
/// expansion can (`Bore::muffler`) it lets the pulse pass at full height and only soaks up the top.
const fn core(len: f64, dia: f64, loss_hz: f64) -> Bore {
    Bore::new(len, dia, loss_hz, 0.94, 700.0)
}

/// The same pipe with diesel exhaust in it: far more air than fuel, so several hundred kelvin cooler.
const fn cool(b: Bore) -> Bore {
    Bore { temp: b.temp * 0.76, ..b }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashSet;

    /// Nodes reachable from `from` through the pipes.
    fn reach(ex: &Exhaust, from: usize) -> HashSet<usize> {
        let mut seen = HashSet::from([from]);
        let mut todo = vec![from];
        while let Some(n) = todo.pop() {
            for p in ex.pipes.iter().filter(|p| p.a == n || p.b == n) {
                let far = if p.a == n { p.b } else { p.a };
                if seen.insert(far) {
                    todo.push(far);
                }
            }
        }
        seen
    }

    fn firings_per_rev(e: &EngineSpec) -> f64 {
        e.cylinders.len() as f64 * 360.0 / e.cycle.degrees()
    }

    #[test]
    fn texts() {
        let all = all();
        assert!(all.len() >= 30, "only {} engines", all.len());
        for key in [|e: &EngineSpec| e.id, |e: &EngineSpec| e.name] {
            assert_eq!(all.iter().map(key).collect::<HashSet<_>>().len(), all.len(), "duplicate id or name");
        }
        for e in &all {
            assert!(!e.name.is_empty() && e.name.len() <= 22 && e.name.is_ascii(), "name: {}", e.name);
            assert!(!e.blurb.is_empty() && e.blurb.len() <= 80 && e.blurb.is_ascii(), "{}: {}", e.id, e.blurb.len());
            assert!(e.id.bytes().all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'-'), "id: {}", e.id);
        }
        assert!(all.is_sorted_by_key(|e| e.family), "a family is split up");
    }

    #[test]
    fn firing() {
        for e in all() {
            let cycle = e.cycle.degrees();
            let deg: Vec<f64> = e.cylinders.iter().map(|c| c.fire_deg).collect();
            assert!(!deg.is_empty(), "{}", e.id);
            assert!(deg.iter().all(|d| (0.0..cycle).contains(d)), "{}: {deg:?}", e.id);
            assert!(deg.is_sorted_by(|a, b| a < b), "{}: {deg:?}", e.id);
            let gaps = (0..deg.len()).map(|i| if i + 1 < deg.len() { deg[i + 1] - deg[i] } else { cycle - deg[i] + deg[0] });
            assert!((gaps.sum::<f64>() - cycle).abs() < 1e-9, "{}", e.id);
        }
    }

    #[test]
    fn plumbing() {
        for e in all() {
            let ex = &e.exhaust;
            assert!(!ex.tips.is_empty(), "{}: no tip", e.id);
            for p in &ex.pipes {
                assert!(p.a < ex.nodes && p.b < ex.nodes && p.a != p.b, "{}: {p:?}", e.id);
                // Shorter than 2 cm is under three simulation steps of travel.
                assert!(p.len >= 0.02 && p.len < 5.0, "{}: {p:?}", e.id);
                assert!(p.dia >= 0.015 && p.dia <= 0.35, "{}: {p:?}", e.id);
                assert!(p.gain > 0.2 && p.gain <= 1.0 && p.loss_hz >= 800.0, "{}: {p:?}", e.id);
                assert!((400.0..=1300.0).contains(&p.temp), "{}: {p:?}", e.id);
            }
            let ends = |n: usize| ex.pipes.iter().filter(|p| p.a == n || p.b == n).count();
            assert!((0..ex.nodes).all(|n| ends(n) > 0), "{}: loose node", e.id);
            for t in &ex.tips {
                assert!(t.node < ex.nodes && ends(t.node) == 1 && t.pan.abs() <= 1.0, "{}: {t:?}", e.id);
                let from = reach(ex, t.node);
                assert!(e.cylinders.iter().any(|c| from.contains(&c.port)), "{}: dead tip {t:?}", e.id);
            }
            let mut fed = HashSet::new();
            for c in &e.cylinders {
                assert!(c.port < ex.nodes && ends(c.port) == 1, "{}: {c:?}", e.id);
                let to = reach(ex, c.port);
                assert!(ex.tips.iter().any(|t| to.contains(&t.node)), "{}: {c:?} is plugged", e.id);
                fed.extend(to);
            }
            assert_eq!(fed.len(), ex.nodes, "{}: pipework no cylinder feeds", e.id);
            // Only the faces of one rotor share a port.
            let ports = e.cylinders.iter().map(|c| c.port).collect::<HashSet<_>>().len();
            let faces = if e.cycle == Cycle::Rotary { 3 } else { 1 };
            assert_eq!(ports * faces, e.cylinders.len(), "{}", e.id);
        }
    }

    #[test]
    fn cams() {
        for e in all() {
            let high = e.high_cam.iter().inspect(|(rpm, _)| assert!(*rpm > e.idle && *rpm < e.redline));
            for c in high.map(|h| &h.1).chain([&e.cam]) {
                assert!((0.5..=2.0).contains(&c.breath), "{}", e.id);
                if e.cycle == Cycle::TwoStroke {
                    assert!((70.0..110.0).contains(&c.evo) && c.ivo > c.evo && c.ivo < 145.0, "{}: {c:?}", e.id);
                    assert_eq!((c.evo + c.evc, c.ivo + c.ivc), (360.0, 360.0), "{}: not mirrored about BDC", e.id);
                } else {
                    assert!((95.0..150.0).contains(&c.evo) && (355.0..=410.0).contains(&c.evc), "{}: {c:?}", e.id);
                    assert!((300.0..=390.0).contains(&c.ivo) && (550.0..=625.0).contains(&c.ivc), "{}: {c:?}", e.id);
                }
            }
        }
    }

    #[test]
    fn numbers() {
        for e in all() {
            let id = e.id;
            assert!(e.idle >= 300.0 && e.idle < e.redline * 0.45, "{id}: idle");
            assert!(e.litres > 0.05 && e.litres < 40.0 && e.inertia > 0.0 && e.friction > 0.0, "{id}");
            if e.cycle == Cycle::Rotary {
                assert_eq!(e.cylinders.len() % 3, 0, "{id}: three faces per rotor");
            }
            let boost = match e.induction {
                Induction::Natural => 0.0,
                Induction::Turbo { boost_bar, .. } | Induction::Roots { boost_bar, .. } => boost_bar,
            };
            // Mean effective pressure per bar of charge: about 12 for a good road engine. A rotary's
            // chamber fires once per shaft turn, which is what a two-stroke does.
            let revs = if e.cycle == Cycle::FourStroke { 2.0 } else { 1.0 };
            let bmep = e.torque_nm * std::f64::consts::TAU * revs / (e.litres * 1e-3) / 1e5 / (1.0 + boost);
            let sane = match (e.fuel, e.cycle) {
                (Fuel::Nitro, _) => 20.0..35.0,
                (_, Cycle::TwoStroke) => 4.0..14.0,
                _ => 6.5..16.5,
            };
            assert!(sane.contains(&bmep), "{id}: {bmep:.1} bar per bar of charge");
            // Mean piston speed: only a dragster, for seconds at a time, reaches 30 m/s.
            if e.cycle != Cycle::Rotary {
                let swept = e.litres * 1e-3 / e.cylinders.len() as f64;
                let stroke = (4.0 * swept / (std::f64::consts::PI * e.bore_stroke.powi(2))).cbrt();
                let speed = 2.0 * stroke * e.redline / 60.0;
                assert!((5.0..30.5).contains(&speed), "{id}: piston {speed:.1} m/s");
            }
            // Crank alone, fully loaded, must take between 0.05 s and 10 s to run up.
            let run_up = e.inertia * e.redline * std::f64::consts::PI / 30.0 / e.torque_nm;
            assert!((0.05..10.0).contains(&run_up), "{id}: {run_up:.2} s");
            match e.load {
                Load::Vehicle { mass, vmax, gears, spread, shift_time, grip, .. } => {
                    assert!(mass > 80.0 && vmax > 10.0 && gears >= 1 && shift_time > 0.0 && grip > 0.1, "{id}");
                    assert!(if gears == 1 { spread == 1.0 } else { spread > 1.2 }, "{id}: spread");
                }
                Load::Propeller { gear, blades, .. } => assert!(gear > 0.2 && gear <= 1.0 && blades >= 2, "{id}"),
            }
            assert!(e.mix.exhaust > 0.0 && e.mix.intake > 0.0 && e.mix.mech > 0.0, "{id}");
        }
    }

    /// The patterns the ear knows.
    #[test]
    fn signatures() {
        let all = all();
        let get = |id: &str| all.iter().find(|e| e.id == id).unwrap_or_else(|| panic!("no {id}"));
        // Shaft angles at which the cylinders on the same collector (one pipe downstream) as number 1 fire.
        let bank = |e: &EngineSpec| -> Vec<f64> {
            let far = |port: usize| e.exhaust.pipes.iter().find(|p| p.a == port).unwrap().b;
            let home = far(e.cylinders[0].port);
            e.cylinders.iter().filter(|c| far(c.port) == home).map(|c| c.fire_deg).collect()
        };
        assert_eq!(bank(get("muscle-v8")), [0.0, 270.0, 450.0, 540.0]);
        assert_eq!(bank(get("flat-plane-v8")), [0.0, 180.0, 360.0, 540.0]);
        assert_eq!(bank(get("turbo-six")), [0.0, 240.0, 480.0]);
        assert_eq!(bank(get("boxer-turbo")), [0.0, 180.0]);
        let twin = get("twin-rotor");
        let rotor = |port| twin.cylinders.iter().filter(|c| c.port == port).map(|c| c.fire_deg).collect::<Vec<_>>();
        assert_eq!(rotor(twin.cylinders[0].port), [0.0, 360.0, 720.0]);
        assert_eq!(rotor(twin.cylinders[1].port), [180.0, 540.0, 900.0]);
        for (id, n) in [("four-rotor", 4.0), ("two-stroke-diesel", 8.0), ("warbird-v12", 6.0)] {
            assert_eq!(firings_per_rev(get(id)), n, "{id}");
        }
    }
}
