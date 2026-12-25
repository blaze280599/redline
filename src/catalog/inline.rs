//! Inline and boxer engines.
use super::*;

pub fn engines() -> Vec<EngineSpec> {
    vec![
        turbo_six(),
        motorsport_six(),
        rally_five(),
        hot_hatch(),
        rally_four(),
        eco_three(),
        air_cooled_six(),
        race_flat_six(),
        boxer_turbo(),
    ]
}

/// 86 x 86 mm iron block converted to one large twin-scroll turbo.
fn turbo_six() -> EngineSpec {
    let mut ex = Exhaust::default();
    let (front, a) = ex.headers(&[0.44, 0.40, 0.43], 0.042);
    let (rear, b) = ex.headers(&[0.42, 0.41, 0.45], 0.042);
    let t = turbines(&mut ex, &[a, b], 0.5);
    let end = ex.chain(
        t,
        &[
            Bore::pipe(1.20, 0.085),
            core(0.35, 0.092, 7000.0), // resonator
            Bore::pipe(1.35, 0.080),
            core(0.40, 0.088, 5500.0),
            Bore::pipe(0.20, 0.090),
        ],
    );
    ex.tip(end, 0.4);
    EngineSpec {
        name: "Turbo Straight-six",
        id: "turbo-six",
        blurb: "3.0 L iron six, one big turbo: smooth low-order howl, slow spool, dump valve",
        family: Family::Inline,
        // Front three and rear three each fire every 240 degrees, so each scroll sees even pulses.
        cylinders: fire(&[1, 5, 3, 6, 2, 4], &even(6, 720.0), &[front, rear].concat()),
        litres: 3.0,
        bore_stroke: 1.0,
        compression: 8.5,
        rod_ratio: 1.65,
        idle: 750.0,
        redline: 7300.0,
        inertia: 0.17,
        torque_nm: 610.0,
        cam: Cam { evo: 122.0, evc: 378.0, ivo: 346.0, ivc: 594.0, breath: 1.3 },
        intake: Intake { runner_len: 0.32, plenum_l: 4.5, duct_len: 1.10, individual_throttles: false },
        induction: Induction::Turbo { boost_bar: 1.2, spool: 1.7, whistle: 1.3, valve: DumpValve::BlowOff },
        exhaust: ex,
        voice: Voice { rasp: 1.1, hiss: 0.6, crackle: 0.031, block_hz: IRON, gear_whine: 0.05, clatter: 0.9 },
        mix: Mix { exhaust: 1.0, intake: 0.45, mech: 0.14 },
        load: Load::Vehicle { mass: 1570.0, vmax: 300.0, gears: 6, spread: 4.8, shift_time: 0.25, grip: 1.0, squeal: 1.0 },
        ..Default::default()
    }
}

/// 87 x 91 mm, six throttle plates, 3-1 steel headers per half engine.
fn motorsport_six() -> EngineSpec {
    let mut ex = Exhaust::default();
    let (front, a) = ex.headers(&[0.50, 0.46, 0.48], 0.043);
    let (rear, b) = ex.headers(&[0.49, 0.45, 0.47], 0.043);
    let l = ex.run(a, Bore::pipe(1.45, 0.058));
    let r = ex.run(b, Bore::pipe(1.38, 0.058));
    ex.join(l, r, Bore::pipe(0.10, 0.045));
    let m = ex.node(); // both pipes share one wide rear box
    ex.join(l, m, Bore::pipe(1.10, 0.058));
    ex.join(r, m, Bore::pipe(1.13, 0.058));
    let m = ex.run(m, core(0.35, 0.085, 8000.0));
    tails(&mut ex, m, Bore::pipe(0.22, 0.055), &[-0.55, -0.4, 0.4, 0.55]);
    EngineSpec {
        name: "Motorsport Six",
        id: "motorsport-six",
        blurb: "3.2 L straight-six on six throttles: metallic rasp behind, honking intake ahead",
        family: Family::Inline,
        cylinders: fire(&[1, 5, 3, 6, 2, 4], &even(6, 720.0), &[front, rear].concat()),
        litres: 3.25,
        bore_stroke: 0.956,
        compression: 11.5,
        rod_ratio: 1.53,
        idle: 850.0,
        redline: 8000.0,
        inertia: 0.13,
        torque_nm: 365.0,
        cam: Cam { evo: 116.0, evc: 382.0, ivo: 338.0, ivc: 600.0, breath: 1.45 },
        burn_deg: 47.0,
        burn_var: 0.035,
        intake: Intake { runner_len: 0.28, plenum_l: 6.0, duct_len: 0.45, individual_throttles: true },
        exhaust: ex,
        // Thin-walled tubular headers and a hollow box: the well-known raspy edge.
        voice: Voice { rasp: 1.6, hiss: 0.6, crackle: 0.029, block_hz: IRON, gear_whine: 0.05, clatter: 1.2 },
        mix: Mix { exhaust: 1.0, intake: 0.7, mech: 0.16 },
        load: Load::Vehicle { mass: 1570.0, vmax: 290.0, gears: 6, spread: 5.1, shift_time: 0.16, grip: 1.0, squeal: 1.0 },
        ..Default::default()
    }
}

/// Mid-1980s 79.5 x 85 mm aluminium 20-valve group B engine.
fn rally_five() -> EngineSpec {
    let mut ex = Exhaust::default();
    let (ports, c) = ex.headers(&[0.40, 0.33, 0.27, 0.32, 0.41], 0.041);
    let end = ex.chain(
        c,
        &[
            Bore::turbine(0.55),
            Bore::pipe(1.30, 0.076),
            core(0.30, 0.085, 8000.0),
            Bore::pipe(1.10, 0.076),
        ],
    );
    ex.tip(end, 0.45);
    EngineSpec {
        name: "Rally Five-cylinder",
        id: "rally-five",
        blurb: "2.1 L turbo five: 144-degree gaps give the off-beat warble between four and six",
        family: Family::Inline,
        cylinders: fire(&[1, 2, 4, 5, 3], &even(5, 720.0), &ports),
        litres: 2.11,
        bore_stroke: 0.935,
        compression: 7.5,
        rod_ratio: 1.7,
        idle: 1100.0,
        redline: 8200.0,
        inertia: 0.10,
        torque_nm: 480.0,
        cam: Cam { evo: 116.0, evc: 384.0, ivo: 336.0, ivc: 602.0, breath: 1.45 },
        burn_var: 0.045,
        intake: Intake { runner_len: 0.26, plenum_l: 4.0, duct_len: 0.90, individual_throttles: false },
        induction: Induction::Turbo { boost_bar: 1.5, spool: 1.6, whistle: 1.3, valve: DumpValve::Flutter },
        exhaust: ex,
        voice: Voice { rasp: 1.4, hiss: 0.7, crackle: 0.11, block_hz: ALLOY, gear_whine: 0.35, clatter: 1.1 },
        mix: Mix { exhaust: 1.0, intake: 0.5, mech: 0.16 },
        load: Load::Vehicle { mass: 1200.0, vmax: 220.0, gears: 6, spread: 4.0, shift_time: 0.12, grip: 0.85, squeal: 0.2 },
        ..Default::default()
    }
}

/// 86 x 86 mm. Below 5900 rpm it runs on mild lobes, above on wild ones.
fn hot_hatch() -> EngineSpec {
    let mut ex = Exhaust::default();
    let (ports, c) = tri_y(&mut ex, [0.42, 0.40, 0.41, 0.43], 0.043, [[1, 4], [2, 3]], Bore::header(0.40, 0.050));
    let m = ex.chain(
        c,
        &[
            Bore::pipe(1.05, 0.060),
            core(0.32, 0.066, 6500.0),
            Bore::pipe(1.45, 0.060),
            core(0.38, 0.068, 5500.0),
        ],
    );
    tails(&mut ex, m, Bore::pipe(0.15, 0.060), &[0.4]);
    EngineSpec {
        name: "Hot Hatch Four",
        id: "hot-hatch",
        blurb: "2.0 L four, second cam at 5900 rpm: polite until it suddenly yells to 8400",
        family: Family::Inline,
        cylinders: fire(&[1, 3, 4, 2], &even(4, 720.0), &ports),
        litres: 2.0,
        bore_stroke: 1.0,
        compression: 11.5,
        rod_ratio: 1.62,
        idle: 800.0,
        redline: 8400.0,
        inertia: 0.10,
        torque_nm: 212.0,
        cam: Cam { evo: 136.0, evc: 366.0, ivo: 356.0, ivc: 578.0, breath: 1.05 },
        high_cam: Some((5900.0, Cam { evo: 110.0, evc: 390.0, ivo: 328.0, ivc: 610.0, breath: 1.6 })),
        burn_deg: 47.0,
        intake: Intake { runner_len: 0.25, plenum_l: 3.5, duct_len: 0.55, individual_throttles: false },
        exhaust: ex,
        voice: Voice { rasp: 1.05, hiss: 0.6, crackle: 0.068, block_hz: ALLOY, gear_whine: 0.05, clatter: 1.0 },
        mix: Mix { exhaust: 1.0, intake: 0.65, mech: 0.17 },
        load: Load::Vehicle { mass: 1300.0, vmax: 250.0, gears: 6, spread: 4.3, shift_time: 0.2, grip: 0.9, squeal: 1.0 },
        ..Default::default()
    }
}

/// 85 x 88 mm iron four behind a 34 mm restrictor: huge torque, no top end, anti-lag.
fn rally_four() -> EngineSpec {
    let mut ex = Exhaust::default();
    let (ports, c) = ex.headers(&[0.46, 0.44, 0.45, 0.47], 0.043);
    let end = ex.chain(
        c,
        &[
            Bore::turbine(0.58),
            Bore::pipe(1.15, 0.080),
            core(0.28, 0.088, 7500.0),
            Bore::pipe(1.40, 0.076),
        ],
    );
    ex.tip(end, 0.35);
    EngineSpec {
        name: "Rally Four Turbo",
        id: "rally-four",
        blurb: "2.0 L turbo four with anti-lag: hard bark on power, gunfire off it",
        family: Family::Inline,
        cylinders: fire(&[1, 3, 4, 2], &even(4, 720.0), &ports),
        litres: 2.0,
        bore_stroke: 0.966,
        compression: 9.0,
        rod_ratio: 1.7,
        idle: 1500.0,
        redline: 7500.0,
        inertia: 0.09,
        torque_nm: 560.0,
        cam: Cam { evo: 120.0, evc: 380.0, ivo: 344.0, ivc: 592.0, breath: 1.35 },
        burn_var: 0.06,
        intake: Intake { runner_len: 0.22, plenum_l: 3.5, duct_len: 1.00, individual_throttles: false },
        induction: Induction::Turbo { boost_bar: 1.8, spool: 0.6, whistle: 1.2, valve: DumpValve::Flutter },
        exhaust: ex,
        voice: Voice { rasp: 1.4, hiss: 0.7, crackle: 0.18, block_hz: IRON, gear_whine: 0.7, clatter: 1.0 },
        mix: Mix { exhaust: 1.0, intake: 0.5, mech: 0.18 },
        load: Load::Vehicle { mass: 1350.0, vmax: 200.0, gears: 5, spread: 3.2, shift_time: 0.06, grip: 0.85, squeal: 0.1 },
        ..Default::default()
    }
}

/// 71.9 x 82 mm triple; the exhaust manifold is cast into the water-cooled head.
fn eco_three() -> EngineSpec {
    let mut ex = Exhaust::default();
    let (ports, c) = ex.headers(&[0.11, 0.08, 0.10], 0.032);
    let end = ex.chain(
        c,
        &[
            Bore::turbine(0.45),
            Bore::muffler(0.16, 0.10, 3500.0), // catalyst brick right behind the turbo
            Bore::pipe(1.40, 0.048),
            core(0.40, 0.056, 3000.0),
            Bore::pipe(1.20, 0.048),
            core(0.42, 0.060, 2600.0),
            Bore::pipe(0.15, 0.045),
        ],
    );
    ex.tip(end, 0.4);
    EngineSpec {
        name: "Eco Three",
        id: "eco-three",
        blurb: "1.0 L turbo triple: three pulses every two turns, a soft thrum through two boxes",
        family: Family::Inline,
        cylinders: fire(&[1, 2, 3], &even(3, 720.0), &ports),
        litres: 1.0,
        bore_stroke: 0.877,
        compression: 10.0,
        rod_ratio: 1.68,
        idle: 850.0,
        redline: 6500.0,
        inertia: 0.11, // the flywheel is unbalanced on purpose and heavy
        torque_nm: 200.0,
        cam: Cam { evo: 136.0, evc: 366.0, ivo: 356.0, ivc: 572.0, breath: 1.2 },
        burn_var: 0.055,
        intake: Intake { runner_len: 0.18, plenum_l: 1.5, duct_len: 0.90, individual_throttles: false },
        induction: Induction::Turbo { boost_bar: 1.2, spool: 0.6, whistle: 0.5, valve: DumpValve::BlowOff },
        exhaust: ex,
        voice: Voice { rasp: 0.6, hiss: 0.6, crackle: 0.0, block_hz: IRON, gear_whine: 0.0, clatter: 0.9 },
        mix: Mix { exhaust: 0.7, intake: 0.4, mech: 0.22 },
        load: Load::Vehicle { mass: 1250.0, vmax: 205.0, gears: 5, spread: 4.6, shift_time: 0.35, grip: 0.85, squeal: 1.0 },
        ..Default::default()
    }
}

/// Mid-1990s 100 x 76.4 mm: no water jacket, so the fins and the big fan are audible.
fn air_cooled_six() -> EngineSpec {
    let mut ex = Exhaust::default();
    let mut ports = Vec::new();
    let mut boxes = Vec::new();
    for (trim, down) in [(0.0, 0.55), (0.015, 0.60)] {
        let (p, c) = ex.headers(&[0.40 + trim, 0.36 + trim, 0.39 + trim], 0.042);
        ports.extend(p);
        boxes.push(ex.run(c, Bore::pipe(down, 0.055)));
    }
    ex.join(boxes[0], boxes[1], Bore::pipe(1.00, 0.030)); // crossover behind the engine
    for (b, pan) in [(boxes[0], -0.55), (boxes[1], 0.55)] {
        let end = ex.chain(b, &[core(0.42, 0.063, 5000.0), Bore::pipe(0.25, 0.055)]);
        ex.tip(end, pan);
    }
    EngineSpec {
        name: "Air-cooled Flat-six",
        id: "air-cooled-six",
        blurb: "3.6 L air-cooled boxer six: two even threes, dry clatter and a hollow growl",
        family: Family::Inline,
        cylinders: fire(&[1, 6, 2, 4, 3, 5], &even(6, 720.0), &ports),
        litres: 3.6,
        bore_stroke: 1.309,
        compression: 11.3,
        rod_ratio: 1.66,
        idle: 800.0,
        redline: 6800.0,
        inertia: 0.13,
        torque_nm: 340.0,
        cam: Cam { evo: 122.0, evc: 374.0, ivo: 348.0, ivc: 594.0, breath: 1.1 },
        burn_deg: 56.0, // wide two-valve chamber, even with two plugs
        burn_var: 0.045,
        intake: Intake { runner_len: 0.38, plenum_l: 5.0, duct_len: 0.35, individual_throttles: false },
        exhaust: ex,
        voice: Voice { rasp: 1.15, hiss: 0.5, crackle: 0.022, block_hz: [820.0, 2400.0, 4700.0], gear_whine: 0.15, clatter: 1.7 },
        mix: Mix { exhaust: 1.0, intake: 0.4, mech: 0.24 },
        load: Load::Vehicle { mass: 1430.0, vmax: 272.0, gears: 6, spread: 4.7, shift_time: 0.25, grip: 0.95, squeal: 1.0 },
        ..Default::default()
    }
}

/// 102 x 81.5 mm, individual throttles, long 3-1 headers, barely silenced.
fn race_flat_six() -> EngineSpec {
    let mut ex = Exhaust::default();
    let (left, a) = ex.headers(&[0.68, 0.66, 0.67], 0.047);
    let (right, b) = ex.headers(&[0.69, 0.67, 0.68], 0.047);
    let x = ex.node(); // the banks meet in one box whose outlets sit side by side in the middle
    ex.join(a, x, Bore::header(0.42, 0.065));
    ex.join(b, x, Bore::header(0.45, 0.065));
    let m = ex.run(x, core(0.25, 0.080, 9000.0));
    tails(&mut ex, m, Bore::pipe(0.22, 0.068), &[-0.15, 0.15]);
    EngineSpec {
        name: "Race Flat-six",
        id: "race-flat-six",
        blurb: "4.0 L boxer six at 9000 rpm: each bank a howling three, open trumpets on top",
        family: Family::Inline,
        cylinders: fire(&[1, 6, 2, 4, 3, 5], &even(6, 720.0), &[left, right].concat()),
        litres: 4.0,
        bore_stroke: 1.252,
        compression: 13.3,
        rod_ratio: 1.68,
        idle: 1200.0,
        redline: 9000.0,
        inertia: 0.072,
        torque_nm: 468.0,
        cam: Cam { evo: 108.0, evc: 390.0, ivo: 330.0, ivc: 610.0, breath: 1.6 },
        burn_deg: 47.0,
        burn_var: 0.04,
        intake: Intake { runner_len: 0.26, plenum_l: 6.0, duct_len: 0.35, individual_throttles: true },
        exhaust: ex,
        voice: Voice { rasp: 1.6, hiss: 0.7, crackle: 0.034, block_hz: ALLOY, gear_whine: 0.65, clatter: 1.1 },
        mix: Mix { exhaust: 1.0, intake: 0.7, mech: 0.18 },
        load: Load::Vehicle { mass: 1330.0, vmax: 295.0, gears: 6, spread: 3.3, shift_time: 0.05, grip: 1.5, squeal: 0.8 },
        ..Default::default()
    }
}

/// 99.5 x 79 mm. It fires evenly: the rumble comes only from the left bank's detour under the sump.
fn boxer_turbo() -> EngineSpec {
    let mut ex = Exhaust::default();
    let (right, a) = ex.headers(&[0.38, 0.24], 0.041); // cylinders 1 and 3, turbo side
    let (left, b) = ex.headers(&[0.42, 0.28], 0.041); // cylinders 2 and 4
    let join = ex.run(a, Bore::header(0.15, 0.045));
    ex.join(b, join, Bore::header(0.62, 0.045)); // half a metre further to go than the right bank
    let m = ex.chain(
        join,
        &[
            Bore::header(0.38, 0.048), // up-pipe
            Bore::turbine(0.55),
            Bore::pipe(1.10, 0.072),
            Bore::pipe(1.45, 0.070),
            core(0.42, 0.080, 5500.0),
        ],
    );
    tails(&mut ex, m, Bore::pipe(0.18, 0.055), &[0.4, 0.55]);
    EngineSpec {
        name: "Boxer Four Turbo",
        id: "boxer-turbo",
        blurb: "2.5 L flat-four: unequal headers pair up the pulses into the off-beat rumble",
        family: Family::Inline,
        // Right, right, left, left.
        cylinders: fire(&[1, 3, 2, 4], &even(4, 720.0), &odd_even(&right, &left)),
        litres: 2.46,
        bore_stroke: 1.26,
        compression: 8.2,
        rod_ratio: 1.65,
        idle: 750.0,
        redline: 6900.0,
        inertia: 0.13,
        torque_nm: 393.0,
        cam: Cam { evo: 124.0, evc: 374.0, ivo: 348.0, ivc: 590.0, breath: 1.25 },
        burn_var: 0.045,
        intake: Intake { runner_len: 0.28, plenum_l: 3.5, duct_len: 1.00, individual_throttles: false },
        induction: Induction::Turbo { boost_bar: 1.0, spool: 1.1, whistle: 0.9, valve: DumpValve::BlowOff },
        exhaust: ex,
        voice: Voice { rasp: 0.95, hiss: 0.5, crackle: 0.05, block_hz: ALLOY, gear_whine: 0.15, clatter: 1.2 },
        mix: Mix { exhaust: 1.0, intake: 0.4, mech: 0.17 },
        load: Load::Vehicle { mass: 1560.0, vmax: 255.0, gears: 6, spread: 4.7, shift_time: 0.25, grip: 1.0, squeal: 1.0 },
        ..Default::default()
    }
}
