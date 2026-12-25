//! Motorcycles, two-strokes and rotaries.
use super::*;

pub fn engines() -> Vec<EngineSpec> {
    vec![
        cruiser_twin(),
        l_twin(),
        superbike_four(),
        crossplane_four(),
        adventure_single(),
        dirt_bike(),
        gp_125(),
        two_stroke_triple(),
        twin_rotor(),
        four_rotor(),
    ]
}

/// One length of an expansion chamber; the gas is cooler than in a four-stroke header.
const fn duct(len: f64, dia: f64, temp: f64) -> Bore {
    Bore { temp, ..Bore::header(len, dia) }
}

/// Dimensions of a two-stroke expansion chamber, m. `(length, end diameter)` unless noted.
struct Chamber {
    /// Length, port diameter, end diameter. Slightly tapered.
    header: (f64, f64, f64),
    diffuser: [(f64, f64); 2],
    /// Length only.
    belly: f64,
    /// Closes down to the stinger.
    baffle: f64,
    stinger: (f64, f64),
    silencer: Bore,
    /// Gas at the port, K.
    temp: f64,
}

impl Chamber {
    /// The header sets when the diffuser's suction returns, the distance to the middle of the baffle
    /// (exhaust duration / 12 rpm x speed of sound) when the plugging pulse does.
    fn build(&self, ex: &mut Exhaust) -> (usize, usize) {
        let port = ex.node();
        let (len, d0, d1) = self.header;
        let mut at = ex.cone(port, len, d0, d1, 3, self.temp);
        let mut dia = d1;
        for (i, (len, d)) in self.diffuser.into_iter().enumerate() {
            at = ex.cone(at, len, dia, d, 4, self.temp - 70.0 * (i as f64 + 1.0));
            dia = d;
        }
        let end = self.temp - 200.0;
        at = ex.run(at, duct(self.belly, dia, end));
        at = ex.cone(at, self.baffle, dia, self.stinger.1, 5, end);
        (port, ex.chain(at, &[duct(self.stinger.0, self.stinger.1, end), self.silencer]))
    }
}

/// 98.4 x 111.1 mm, 45 degrees, both rods on one pin: 315 then 405 degrees between bangs.
fn cruiser_twin() -> EngineSpec {
    let mut ex = Exhaust::default();
    // Two separate pipes with slash-cut slip-ons; the front one is longer.
    let mut ports = Vec::new();
    for (len, pan) in [(0.62, 0.2), (0.88, 0.45)] {
        let port = ex.node();
        let end = ex.chain(
            port,
            &[Bore::header(len, 0.043), core(0.50, 0.050, 6500.0), Bore::pipe(0.08, 0.055)],
        );
        ex.tip(end, pan);
        ports.push(port);
    }
    EngineSpec {
        name: "Cruiser V-twin",
        id: "cruiser-twin",
        blurb: "1.7 L 45-degree twin on one crankpin: bang-bang, pause, the potato beat",
        family: Family::Bike,
        cylinders: cylinders(&[0.0, 315.0], &ports), // rear cylinder first
        litres: 1.69,
        bore_stroke: 0.886,
        compression: 9.6,
        rod_ratio: 1.7,
        idle: 900.0,
        redline: 5500.0,
        inertia: 0.075, // full-circle iron flywheels
        torque_nm: 134.0,
        cam: Cam { evo: 126.0, evc: 370.0, ivo: 352.0, ivc: 584.0, breath: 0.95 },
        burn_deg: 62.0,
        burn_var: 0.09,
        intake: Intake { runner_len: 0.16, plenum_l: 0.8, duct_len: 0.12, individual_throttles: false },
        exhaust: ex,
        voice: Voice { rasp: 0.9, hiss: 0.4, crackle: 0.062, block_hz: [780.0, 2100.0, 4200.0], gear_whine: 0.1, clatter: 1.8 },
        mix: Mix { exhaust: 1.0, intake: 0.35, mech: 0.24 },
        load: Load::Vehicle { mass: 410.0, vmax: 190.0, gears: 6, spread: 3.3, shift_time: 0.3, grip: 0.8, squeal: 0.7 },
        ..Default::default()
    }
}

/// 106 x 67.9 mm with positively closed valves and, once, a rattling dry clutch.
fn l_twin() -> EngineSpec {
    let mut ex = Exhaust::default();
    let (ports, c) = ex.headers(&[0.62, 0.70], 0.054);
    let m = ex.run(c, Bore::pipe(0.38, 0.062));
    for (len, pan) in [(0.40, 0.12), (0.43, 0.3)] {
        let end = ex.chain(m, &[Bore::pipe(len, 0.054), core(0.38, 0.062, 7500.0), Bore::pipe(0.05, 0.052)]);
        ex.tip(end, pan);
    }
    EngineSpec {
        name: "Italian L-twin",
        id: "l-twin",
        blurb: "1.2 L 90-degree twin, 270/450 firing: big pistons, a booming uneven gallop",
        family: Family::Bike,
        cylinders: cylinders(&[0.0, 270.0], &ports),
        litres: 1.2,
        bore_stroke: 1.561,
        compression: 12.7,
        rod_ratio: 1.83,
        idle: 1250.0,
        redline: 10_700.0,
        inertia: 0.019,
        torque_nm: 131.0,
        cam: Cam { evo: 110.0, evc: 388.0, ivo: 334.0, ivc: 608.0, breath: 1.6 },
        burn_deg: 52.0,
        burn_var: 0.07,
        intake: Intake { runner_len: 0.22, plenum_l: 6.0, duct_len: 0.25, individual_throttles: true },
        exhaust: ex,
        voice: Voice { rasp: 1.35, hiss: 0.6, crackle: 0.064, block_hz: BIKE, gear_whine: 0.1, clatter: 1.7 },
        mix: Mix { exhaust: 1.0, intake: 0.65, mech: 0.22 },
        load: Load::Vehicle { mass: 265.0, vmax: 285.0, gears: 6, spread: 2.5, shift_time: 0.06, grip: 1.05, squeal: 0.7 },
        ..Default::default()
    }
}

/// 80 x 49.7 mm, 4-2-1 titanium header into one short can.
fn superbike_four() -> EngineSpec {
    let mut ex = Exhaust::default();
    let (ports, c) = tri_y(&mut ex, [0.36, 0.35, 0.355, 0.365], 0.038, [[1, 4], [2, 3]], Bore::header(0.15, 0.045));
    let end = ex.chain(
        c,
        &[Bore::header(0.45, 0.056), core(0.35, 0.062, 8000.0), Bore::pipe(0.05, 0.050)],
    );
    ex.tip(end, 0.3);
    EngineSpec {
        name: "Superbike Four",
        id: "superbike-four",
        blurb: "1.0 L inline four to 14500 rpm: even 180-degree firing, a scream near 480 Hz",
        family: Family::Bike,
        cylinders: fire(&[1, 3, 4, 2], &even(4, 720.0), &ports),
        litres: 1.0,
        bore_stroke: 1.61,
        compression: 13.3,
        rod_ratio: 2.0,
        idle: 1250.0,
        redline: 14_500.0,
        inertia: 0.0085,
        torque_nm: 113.0,
        cam: Cam { evo: 110.0, evc: 390.0, ivo: 330.0, ivc: 612.0, breath: 1.7 },
        burn_deg: 48.0,
        intake: Intake { runner_len: 0.18, plenum_l: 8.0, duct_len: 0.30, individual_throttles: true },
        exhaust: ex,
        voice: Voice { rasp: 1.5, hiss: 0.6, crackle: 0.0, block_hz: BIKE, gear_whine: 0.2, clatter: 0.8 },
        mix: Mix { exhaust: 1.0, intake: 0.65, mech: 0.17 },
        load: Load::Vehicle { mass: 275.0, vmax: 303.0, gears: 6, spread: 2.3, shift_time: 0.05, grip: 1.05, squeal: 0.7 },
        ..Default::default()
    }
}

/// 79 x 50.9 mm with crank throws at 0, 90, 270 and 180: 270-180-90-180 between firings.
fn crossplane_four() -> EngineSpec {
    let mut ex = Exhaust::default();
    let (ports, c) = tri_y(&mut ex, [0.40, 0.38, 0.385, 0.405], 0.038, [[1, 4], [2, 3]], Bore::header(0.24, 0.045));
    let end = ex.chain(
        c,
        &[Bore::header(0.50, 0.056), Bore::muffler(0.36, 0.095, 8000.0), Bore::pipe(0.05, 0.050)],
    );
    ex.tip(end, 0.3);
    EngineSpec {
        name: "Crossplane Four",
        id: "crossplane-four",
        blurb: "1.0 L four firing 270-180-90-180: a snarl like half of a V8 spun to 14000 rpm",
        family: Family::Bike,
        cylinders: fire(&[1, 3, 2, 4], &[0.0, 270.0, 450.0, 540.0], &ports),
        litres: 0.998,
        bore_stroke: 1.552,
        compression: 13.0,
        rod_ratio: 2.0,
        idle: 1300.0,
        redline: 14_000.0,
        inertia: 0.0095,
        torque_nm: 113.0,
        cam: Cam { evo: 110.0, evc: 390.0, ivo: 330.0, ivc: 612.0, breath: 1.7 },
        burn_deg: 48.0,
        burn_var: 0.035,
        intake: Intake { runner_len: 0.19, plenum_l: 8.0, duct_len: 0.30, individual_throttles: true },
        exhaust: ex,
        voice: Voice { rasp: 1.4, hiss: 0.6, crackle: 0.012, block_hz: BIKE, gear_whine: 0.25, clatter: 0.8 },
        mix: Mix { exhaust: 1.0, intake: 0.65, mech: 0.17 },
        load: Load::Vehicle { mass: 275.0, vmax: 299.0, gears: 6, spread: 2.3, shift_time: 0.05, grip: 1.05, squeal: 0.7 },
        ..Default::default()
    }
}

/// 100 x 83 mm air/oil-cooled single for the long way round.
fn adventure_single() -> EngineSpec {
    let mut ex = Exhaust::default();
    let port = ex.node();
    let end = ex.chain(
        port,
        &[
            Bore::header(0.85, 0.041),
            Bore::pipe(0.35, 0.045),
            core(0.45, 0.052, 5000.0),
            Bore::pipe(0.06, 0.038),
        ],
    );
    ex.tip(end, 0.35);
    EngineSpec {
        name: "Adventure Single",
        id: "adventure-single",
        blurb: "0.65 L single: one bang every two turns, so each thump is heard on its own",
        family: Family::Bike,
        cylinders: cylinders(&[0.0], &[port]),
        litres: 0.65,
        bore_stroke: 1.205,
        compression: 9.8,
        rod_ratio: 1.6,
        idle: 1350.0,
        redline: 7500.0,
        inertia: 0.024,
        torque_nm: 55.0,
        cam: Cam { evo: 124.0, evc: 376.0, ivo: 346.0, ivc: 592.0, breath: 1.25 },
        burn_deg: 60.0,
        burn_var: 0.08,
        intake: Intake { runner_len: 0.18, plenum_l: 4.0, duct_len: 0.20, individual_throttles: true },
        exhaust: ex,
        voice: Voice { rasp: 1.0, hiss: 0.4, crackle: 0.0, block_hz: BIKE, gear_whine: 0.1, clatter: 1.7 },
        mix: Mix { exhaust: 1.0, intake: 0.5, mech: 0.24 },
        load: Load::Vehicle { mass: 260.0, vmax: 165.0, gears: 5, spread: 2.7, shift_time: 0.25, grip: 0.8, squeal: 0.3 },
        ..Default::default()
    }
}

/// 66.4 x 72 mm motocross engine. Exhaust open for 190 degrees, transfers for 126.
fn dirt_bike() -> EngineSpec {
    let mut ex = Exhaust::default();
    // 0.96 m to mid-baffle: on the pipe at about 8900 rpm.
    let chamber = Chamber {
        header: (0.32, 0.040, 0.046),
        diffuser: [(0.21, 0.074), (0.17, 0.118)],
        belly: 0.13,
        baffle: 0.25,
        stinger: (0.27, 0.026),
        silencer: Bore::muffler(0.30, 0.034, 5000.0),
        temp: 860.0,
    };
    let (port, end) = chamber.build(&mut ex);
    ex.tip(end, 0.35);
    EngineSpec {
        name: "Two-stroke Dirt Bike",
        id: "dirt-bike",
        blurb: "250 cc two-stroke: gurgles off the pipe, then the chamber rings and it shrieks",
        family: Family::Bike,
        cycle: Cycle::TwoStroke,
        cylinders: cylinders(&[0.0], &[port]),
        litres: 0.249,
        bore_stroke: 0.922,
        compression: 8.5, // trapped, from exhaust closing
        rod_ratio: 1.8,
        idle: 1700.0,
        redline: 9500.0,
        inertia: 0.006,
        friction: 0.7,
        torque_nm: 48.0,
        cam: Cam { evo: 85.0, evc: 275.0, ivo: 117.0, ivc: 243.0, breath: 1.2 },
        burn_deg: 45.0,
        burn_var: 0.12, // four-strokes at light load
        intake: Intake { runner_len: 0.12, plenum_l: 5.0, duct_len: 0.12, individual_throttles: true },
        exhaust: ex,
        voice: Voice { rasp: 1.5, hiss: 0.6, crackle: 0.0, block_hz: [1600.0, 3400.0, 6400.0], gear_whine: 0.2, clatter: 0.9 },
        mix: Mix { exhaust: 1.0, intake: 0.45, mech: 0.18 },
        load: Load::Vehicle { mass: 185.0, vmax: 125.0, gears: 5, spread: 2.2, shift_time: 0.12, grip: 0.8, squeal: 0.0 },
        ..Default::default()
    }
}

/// 54 x 54.5 mm production racer: 200 degrees of exhaust and nothing at all below 9000 rpm.
fn gp_125() -> EngineSpec {
    let mut ex = Exhaust::default();
    // 0.60 m to mid-baffle: on the pipe at about 12200 rpm.
    let chamber = Chamber {
        header: (0.195, 0.039, 0.044),
        diffuser: [(0.128, 0.076), (0.102, 0.120)],
        belly: 0.085,
        baffle: 0.17,
        stinger: (0.24, 0.022),
        silencer: Bore::muffler(0.22, 0.030, 6000.0),
        temp: 900.0,
    };
    let (port, end) = chamber.build(&mut ex);
    ex.tip(end, 0.3);
    EngineSpec {
        name: "GP 125 Two-stroke",
        id: "gp-125",
        blurb: "125 cc two-stroke racer: a short, fat chamber and 13500 rpm, an angry hornet",
        family: Family::Bike,
        cycle: Cycle::TwoStroke,
        cylinders: cylinders(&[0.0], &[port]),
        litres: 0.125,
        bore_stroke: 0.99,
        compression: 8.8,
        rod_ratio: 2.1,
        idle: 2600.0,
        redline: 13_500.0,
        inertia: 0.0026,
        friction: 0.7,
        torque_nm: 25.5,
        cam: Cam { evo: 80.0, evc: 280.0, ivo: 114.0, ivc: 246.0, breath: 1.4 },
        burn_deg: 42.0,
        burn_var: 0.11,
        intake: Intake { runner_len: 0.10, plenum_l: 5.0, duct_len: 0.12, individual_throttles: true },
        exhaust: ex,
        voice: Voice { rasp: 1.7, hiss: 0.6, crackle: 0.0, block_hz: [1800.0, 3900.0, 7000.0], gear_whine: 0.35, clatter: 0.7 },
        mix: Mix { exhaust: 1.0, intake: 0.5, mech: 0.16 },
        load: Load::Vehicle { mass: 150.0, vmax: 225.0, gears: 6, spread: 2.0, shift_time: 0.06, grip: 1.1, squeal: 0.6 },
        ..Default::default()
    }
}

/// 1970s 71 x 63 mm air-cooled triple, one chamber per cylinder: two on the right, one on the left.
fn two_stroke_triple() -> EngineSpec {
    let mut ex = Exhaust::default();
    let mut ports = Vec::new();
    for (trim, pan) in [(0.0, -0.6), (0.012, 0.5), (-0.010, 0.65)] {
        // 0.97 m to mid-baffle: a mild road pipe tuned for about 6200 rpm.
        let chamber = Chamber {
            header: (0.36 + trim, 0.036, 0.040),
            diffuser: [(0.20, 0.062), (0.145, 0.092)],
            belly: 0.16,
            baffle: 0.215,
            stinger: (0.20, 0.024),
            silencer: Bore::muffler(0.28, 0.036, 3500.0),
            temp: 820.0,
        };
        let (port, end) = chamber.build(&mut ex);
        ex.tip(end, pan);
        ports.push(port);
    }
    EngineSpec {
        name: "Two-stroke Triple",
        id: "two-stroke-triple",
        blurb: "750 cc two-stroke triple: three separate chambers, ring-a-ding over fin rattle",
        family: Family::Bike,
        cycle: Cycle::TwoStroke,
        cylinders: fire(&[1, 3, 2], &even(3, 360.0), &ports),
        litres: 0.748,
        bore_stroke: 1.127,
        compression: 7.0,
        rod_ratio: 1.9,
        idle: 1200.0,
        redline: 8000.0,
        inertia: 0.02,
        friction: 0.8,
        torque_nm: 77.0,
        cam: Cam { evo: 95.0, evc: 265.0, ivo: 121.0, ivc: 239.0, breath: 1.0 },
        burn_deg: 48.0,
        burn_var: 0.12,
        intake: Intake { runner_len: 0.14, plenum_l: 5.0, duct_len: 0.15, individual_throttles: true },
        exhaust: ex,
        voice: Voice { rasp: 1.2, hiss: 0.6, crackle: 0.0, block_hz: [1300.0, 3300.0, 6200.0], gear_whine: 0.15, clatter: 1.1 },
        mix: Mix { exhaust: 1.0, intake: 0.5, mech: 0.22 },
        load: Load::Vehicle { mass: 285.0, vmax: 200.0, gears: 5, spread: 2.6, shift_time: 0.25, grip: 0.85, squeal: 0.7 },
        ..Default::default()
    }
}

/// Shaft angles and ports for a rotary: all three faces of a rotor blow through the same port.
fn rotors(phase: &[f64], ports: &[usize]) -> Vec<Cylinder> {
    let mut faces: Vec<Cylinder> = phase
        .iter()
        .zip(ports)
        .flat_map(|(&deg, &port)| (0..3).map(move |k| Cylinder { fire_deg: deg + 360.0 * k as f64, port }))
        .collect();
    faces.sort_by(|a, b| a.fire_deg.total_cmp(&b.fire_deg));
    faces
}

/// 2 x 654 cc, side intake and peripheral exhaust ports, one large single turbo.
fn twin_rotor() -> EngineSpec {
    let mut ex = Exhaust::default();
    let (ports, c) = ex.headers(&[0.24, 0.52], 0.050);
    let end = ex.chain(
        c,
        &[
            Bore::turbine(0.58),
            Bore::pipe(1.10, 0.080),
            core(0.35, 0.092, 7000.0),
            Bore::pipe(1.40, 0.076),
            core(0.40, 0.088, 9000.0),
            Bore::pipe(0.18, 0.090),
        ],
    );
    ex.tip(end, 0.4);
    EngineSpec {
        name: "Twin-rotor Turbo",
        id: "twin-rotor",
        blurb: "1.3 L rotary: no valves, ports that snap open. Brap-brap idle, buzz-saw top",
        family: Family::Oddball,
        cycle: Cycle::Rotary,
        cylinders: rotors(&[0.0, 180.0], &ports),
        litres: 1.308,
        compression: 9.0,
        idle: 850.0,
        redline: 8000.0,
        inertia: 0.12,
        torque_nm: 330.0,
        // Exhaust opens 75 before BDC and closes 48 after TDC, intake 38 after TDC to 50 after BDC,
        // in shaft degrees; divided by 1.5 for the 720-degree scale.
        cam: Cam { evo: 130.0, evc: 392.0, ivo: 385.0, ivc: 573.0, breath: 1.4 },
        burn_deg: 62.0, // long, thin chamber
        burn_var: 0.10, // exhaust gas carried round with the rotor makes the idle hunt
        intake: Intake { runner_len: 0.30, plenum_l: 3.0, duct_len: 1.00, individual_throttles: false },
        induction: Induction::Turbo { boost_bar: 0.8, spool: 1.3, whistle: 1.3, valve: DumpValve::Flutter },
        exhaust: ex,
        voice: Voice { rasp: 2.0, hiss: 0.8, crackle: 0.1, block_hz: ALLOY, gear_whine: 0.05, clatter: 0.3 },
        mix: Mix { exhaust: 1.0, intake: 0.45, mech: 0.1 },
        load: Load::Vehicle { mass: 1340.0, vmax: 260.0, gears: 5, spread: 4.0, shift_time: 0.22, grip: 1.05, squeal: 1.0 },
        ..Default::default()
    }
}

/// 4 x 654 cc endurance racer with three plugs per rotor and telescopic trumpets.
fn four_rotor() -> EngineSpec {
    let mut ex = Exhaust::default();
    let (ports, c) = ex.headers(&[0.62, 0.60, 0.61, 0.63], 0.054);
    let end = ex.chain(c, &[Bore::header(0.40, 0.085), Bore::pipe(0.90, 0.100)]);
    ex.tip(end, 0.3);
    EngineSpec {
        name: "Four-rotor Le Mans",
        id: "four-rotor",
        blurb: "2.6 L peripheral-port rotary, no muffler: four slamming ports a turn, a shriek",
        family: Family::Oddball,
        cycle: Cycle::Rotary,
        // Firing order 1-3-2-4, a quarter turn apart.
        cylinders: rotors(&[0.0, 180.0, 90.0, 270.0], &ports),
        litres: 2.616,
        compression: 10.0,
        idle: 1600.0,
        redline: 9000.0,
        inertia: 0.09,
        torque_nm: 608.0,
        // Peripheral intake: 86 before TDC to 75 after BDC; exhaust 73 before BDC to 65 after TDC.
        cam: Cam { evo: 131.0, evc: 403.0, ivo: 303.0, ivc: 590.0, breath: 1.8 },
        burn_deg: 52.0,
        burn_var: 0.10,
        intake: Intake { runner_len: 0.42, plenum_l: 8.0, duct_len: 0.35, individual_throttles: true },
        exhaust: ex,
        voice: Voice { rasp: 1.4, hiss: 0.8, crackle: 0.015, block_hz: RACE, gear_whine: 0.55, clatter: 0.3 },
        mix: Mix { exhaust: 1.0, intake: 0.55, mech: 0.1 },
        load: Load::Vehicle { mass: 910.0, vmax: 340.0, gears: 5, spread: 2.8, shift_time: 0.12, grip: 1.7, squeal: 0.6 },
        ..Default::default()
    }
}
