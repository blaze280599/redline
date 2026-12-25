//! V and W engines.
use super::*;

pub fn engines() -> Vec<EngineSpec> {
    vec![
        muscle_v8(),
        blown_v8(),
        stock_car(),
        flat_plane_v8(),
        exotic_v10(),
        gt_v12(),
        gp_v10(),
        gp_v6(),
        twin_turbo_v6(),
        hyper_w16(),
    ]
}

/// Big-block of the late 1960s: 4.25 x 3.76 in, hot hydraulic cam.
fn muscle_v8() -> EngineSpec {
    let mut ex = Exhaust::default();
    let (left, cl) = ex.headers(&[0.80, 0.86, 0.90, 0.84], 0.045);
    let (right, cr) = ex.headers(&[0.82, 0.88, 0.85, 0.91], 0.045);
    let l = ex.run(cl, Bore::pipe(0.90, 0.063));
    let r = ex.run(cr, Bore::pipe(0.93, 0.063));
    ex.join(l, r, Bore::pipe(0.35, 0.055)); // the H-pipe
    let l = ex.chain(l, &[Bore::muffler(0.45, 0.13, 5000.0), Bore::pipe(1.10, 0.060)]);
    let r = ex.chain(r, &[Bore::muffler(0.45, 0.13, 5000.0), Bore::pipe(1.14, 0.060)]);
    ex.tip(l, -0.6);
    ex.tip(r, 0.6);
    EngineSpec {
        name: "Muscle V8",
        id: "muscle-v8",
        blurb: "7.0 L cross-plane V8: uneven firing on each bank makes the burble",
        family: Family::Vee,
        // L R R L R L L R: two neighbours in a row on each bank.
        cylinders: fire(&[1, 8, 4, 3, 6, 5, 7, 2], &even(8, 720.0), &odd_even(&left, &right)),
        litres: 7.0,
        bore_stroke: 1.13,
        compression: 10.3,
        rod_ratio: 1.63,
        idle: 750.0,
        redline: 6500.0,
        inertia: 0.28,
        torque_nm: 625.0,
        cam: Cam { evo: 112.0, evc: 386.0, ivo: 334.0, ivc: 604.0, breath: 1.0 },
        burn_deg: 58.0,
        burn_var: 0.065, // the overlap dilutes the charge at idle: lope
        intake: Intake { runner_len: 0.24, plenum_l: 4.0, duct_len: 0.18, individual_throttles: false },
        exhaust: ex,
        voice: Voice { rasp: 1.0, hiss: 0.6, crackle: 0.018, block_hz: IRON, gear_whine: 0.0, clatter: 1.3 },
        mix: Mix { exhaust: 1.0, intake: 0.35, mech: 0.16 },
        load: Load::Vehicle { mass: 1700.0, vmax: 225.0, gears: 4, spread: 2.5, shift_time: 0.35, grip: 0.8, squeal: 1.0 },
        ..Default::default()
    }
}

/// Modern direct-injected 103.25 x 92 mm pushrod V8 with a four-lobe Roots blower in the valley.
fn blown_v8() -> EngineSpec {
    let mut ex = Exhaust::default();
    // Cast log manifolds: short and slightly unequal.
    let (left, cl) = ex.headers(&[0.36, 0.33, 0.30, 0.32], 0.043);
    let (right, cr) = ex.headers(&[0.35, 0.33, 0.30, 0.33], 0.043);
    let l = ex.run(cl, Bore::pipe(1.06, 0.070));
    let r = ex.run(cr, Bore::pipe(1.06, 0.070));
    let x = ex.node(); // X-pipe
    ex.join(l, x, Bore::pipe(0.20, 0.070));
    ex.join(r, x, Bore::pipe(0.20, 0.070));
    for (len, side) in [(1.00, -1.0), (1.03, 1.0)] {
        let m = ex.chain(x, &[Bore::pipe(len, 0.070), Bore::muffler(0.40, 0.16, 5500.0)]);
        tails(&mut ex, m, Bore::pipe(0.28, 0.058), &[side * 0.45, side * 0.6]);
    }
    EngineSpec {
        name: "Supercharged V8",
        id: "blown-v8",
        blurb: "6.2 L cross-plane V8 under a Roots blower: burble topped by a rising whine",
        family: Family::Vee,
        cylinders: fire(&[1, 8, 7, 2, 6, 5, 4, 3], &even(8, 720.0), &odd_even(&left, &right)),
        litres: 6.2,
        bore_stroke: 1.12,
        compression: 10.0,
        rod_ratio: 1.68,
        idle: 650.0,
        redline: 6600.0,
        inertia: 0.24,
        torque_nm: 881.0,
        cam: Cam { evo: 116.0, evc: 372.0, ivo: 352.0, ivc: 582.0, breath: 1.5 },
        burn_deg: 50.0,
        burn_var: 0.04,
        intake: Intake { runner_len: 0.12, plenum_l: 3.5, duct_len: 0.55, individual_throttles: false },
        // Two four-lobe rotors: eight gulps per blower turn.
        induction: Induction::Roots { boost_bar: 0.65, ratio: 3.1, lobes: 8.0, whine: 0.8 },
        exhaust: ex,
        voice: Voice { rasp: 1.1, hiss: 0.6, crackle: 0.026, block_hz: ALLOY, gear_whine: 0.05, clatter: 1.0 },
        mix: Mix { exhaust: 1.0, intake: 0.4, mech: 0.14 },
        load: Load::Vehicle { mass: 1750.0, vmax: 325.0, gears: 7, spread: 5.2, shift_time: 0.2, grip: 1.05, squeal: 1.0 },
        ..Default::default()
    }
}

/// 358 cu in, 4.185 x 3.25 in, flat-tappet pushrod race engine.
fn stock_car() -> EngineSpec {
    let mut ex = Exhaust::default();
    let (left, cl) = ex.headers(&[0.84, 0.86, 0.85, 0.87], 0.048);
    let (right, cr) = ex.headers(&[0.85, 0.87, 0.84, 0.86], 0.048);
    // Flat boom tubes under the door sills; the diameter is that of a round pipe of equal area.
    let l = ex.chain(cl, &[Bore::header(0.25, 0.089), Bore::pipe(1.35, 0.100)]);
    let r = ex.chain(cr, &[Bore::header(0.25, 0.089), Bore::pipe(1.62, 0.100)]);
    ex.tip(l, -0.7);
    ex.tip(r, 0.7);
    EngineSpec {
        name: "Small-block Stock Car",
        id: "stock-car",
        blurb: "5.9 L pushrod V8 at 9000 rpm through open boom tubes: a flat, tearing roar",
        family: Family::Vee,
        // The race "4-7 swap" order; still uneven on each bank.
        cylinders: fire(&[1, 8, 7, 3, 6, 5, 4, 2], &even(8, 720.0), &odd_even(&left, &right)),
        litres: 5.9,
        bore_stroke: 1.29,
        compression: 12.0,
        rod_ratio: 1.9,
        idle: 1400.0,
        redline: 9000.0,
        inertia: 0.11,
        torque_nm: 700.0,
        cam: Cam { evo: 100.0, evc: 396.0, ivo: 322.0, ivc: 616.0, breath: 1.45 },
        burn_deg: 50.0,
        burn_var: 0.07,
        intake: Intake { runner_len: 0.22, plenum_l: 3.0, duct_len: 0.12, individual_throttles: false },
        exhaust: ex,
        voice: Voice { rasp: 1.0, hiss: 0.8, crackle: 0.038, block_hz: IRON, gear_whine: 0.25, clatter: 1.5 },
        mix: Mix { exhaust: 1.0, intake: 0.35, mech: 0.14 },
        load: Load::Vehicle { mass: 1560.0, vmax: 320.0, gears: 4, spread: 2.4, shift_time: 0.15, grip: 1.3, squeal: 0.7 },
        ..Default::default()
    }
}

/// Mid-engined 94 x 81 mm V8: each bank is an even-firing four.
fn flat_plane_v8() -> EngineSpec {
    let mut ex = Exhaust::default();
    let (left, cl) = ex.headers(&[0.62, 0.63, 0.61, 0.64], 0.044);
    let (right, cr) = ex.headers(&[0.63, 0.62, 0.64, 0.62], 0.044);
    let x = ex.node();
    ex.join(cl, x, Bore::pipe(0.62, 0.065));
    ex.join(cr, x, Bore::pipe(0.65, 0.065));
    let m = ex.run(x, core(0.35, 0.074, 7000.0));
    tails(&mut ex, m, Bore::pipe(0.30, 0.055), &[-0.25, 0.0, 0.25]);
    EngineSpec {
        name: "Flat-plane V8",
        id: "flat-plane-v8",
        blurb: "4.5 L V8 with a 180-degree crank: two even-firing fours make a hard howl",
        family: Family::Vee,
        cylinders: fire(&[1, 5, 3, 7, 4, 8, 2, 6], &even(8, 720.0), &[left, right].concat()),
        litres: 4.5,
        bore_stroke: 1.16,
        compression: 12.5,
        rod_ratio: 1.75,
        idle: 950.0,
        redline: 9000.0,
        inertia: 0.085,
        torque_nm: 540.0,
        cam: Cam { evo: 112.0, evc: 384.0, ivo: 336.0, ivc: 604.0, breath: 1.5 },
        burn_deg: 45.0,
        intake: Intake { runner_len: 0.30, plenum_l: 6.0, duct_len: 0.50, individual_throttles: false },
        exhaust: ex,
        voice: Voice { rasp: 1.4, hiss: 0.6, crackle: 0.019, block_hz: ALLOY, gear_whine: 0.05, clatter: 0.8 },
        mix: Mix { exhaust: 1.0, intake: 0.5, mech: 0.14 },
        load: Load::Vehicle { mass: 1500.0, vmax: 325.0, gears: 7, spread: 4.6, shift_time: 0.07, grip: 1.15, squeal: 1.0 },
        ..Default::default()
    }
}

/// 84.5 x 92.8 mm, 90-degree block with shared crankpins: gaps alternate 90 and 54 degrees.
fn exotic_v10() -> EngineSpec {
    let mut ex = Exhaust::default();
    let (left, cl) = ex.headers(&[0.52, 0.50, 0.49, 0.51, 0.53], 0.042);
    let (right, cr) = ex.headers(&[0.53, 0.51, 0.50, 0.50, 0.52], 0.042);
    let x = ex.node();
    ex.join(cl, x, Bore::pipe(0.30, 0.070));
    ex.join(cr, x, Bore::pipe(0.30, 0.070));
    for (len, side) in [(0.12, -1.0), (0.13, 1.0)] {
        let m = ex.chain(x, &[Bore::pipe(len, 0.070), core(0.32, 0.078, 7000.0)]);
        tails(&mut ex, m, Bore::pipe(0.15, 0.070), &[side * 0.3, side * 0.5]);
    }
    EngineSpec {
        name: "Exotic V10",
        id: "exotic-v10",
        blurb: "5.2 L 90-degree V10: 54/90 firing puts a growl under the five-note wail",
        family: Family::Vee,
        cylinders: fire(&[1, 6, 5, 10, 2, 7, 3, 8, 4, 9], &odd_fire(10, 90.0, 54.0), &[left, right].concat()),
        litres: 5.2,
        bore_stroke: 0.91,
        compression: 12.7,
        rod_ratio: 1.66,
        idle: 900.0,
        redline: 8700.0,
        inertia: 0.11,
        torque_nm: 565.0,
        cam: Cam { evo: 116.0, evc: 382.0, ivo: 338.0, ivc: 600.0, breath: 1.5 },
        burn_deg: 45.0,
        intake: Intake { runner_len: 0.34, plenum_l: 7.0, duct_len: 0.55, individual_throttles: false },
        exhaust: ex,
        voice: Voice { rasp: 1.35, hiss: 0.6, crackle: 0.026, block_hz: ALLOY, gear_whine: 0.05, clatter: 0.8 },
        mix: Mix { exhaust: 1.0, intake: 0.5, mech: 0.13 },
        load: Load::Vehicle { mass: 1520.0, vmax: 325.0, gears: 7, spread: 4.7, shift_time: 0.07, grip: 1.15, squeal: 1.0 },
        ..Default::default()
    }
}

/// 94 x 78 mm at 65 degrees on a 120-degree crank with shared pins: gaps alternate 65 and 55.
fn gt_v12() -> EngineSpec {
    let mut ex = Exhaust::default();
    let mut ports = Vec::new();
    let mut mains = Vec::new();
    // Everything is equal from bank to bank, or the pulses of three cylinders would not cancel out.
    for _ in 0..2 {
        // 6-3-1 per bank: front three and rear three each fire every 240 degrees.
        let (front, a) = ex.headers(&[0.48, 0.47, 0.49], 0.042);
        let (rear, b) = ex.headers(&[0.49, 0.48, 0.47], 0.042);
        let y = ex.run(a, Bore::header(0.40, 0.056));
        ex.join(b, y, Bore::header(0.40, 0.056));
        ports.extend([front, rear].concat());
        mains.push(ex.run(y, Bore::pipe(0.80, 0.070)));
    }
    let x = ex.node(); // X-pipe: only here do the two howling sixes become a twelve
    ex.join(mains[0], x, Bore::pipe(0.15, 0.070));
    ex.join(mains[1], x, Bore::pipe(0.15, 0.070));
    for side in [-1.0, 1.0] {
        let m = ex.chain(x, &[Bore::pipe(0.50 + 0.03 * side, 0.070), core(0.38, 0.078, 7000.0)]);
        tails(&mut ex, m, Bore::pipe(0.25, 0.058), &[side * 0.45, side * 0.6]);
    }
    EngineSpec {
        name: "Grand Tourer V12",
        id: "gt-v12",
        blurb: "6.5 L 65-degree V12 to 8900 rpm: six pulses a turn blend into one long scream",
        family: Family::Vee,
        cylinders: fire(&[1, 7, 5, 11, 3, 9, 6, 12, 2, 8, 4, 10], &odd_fire(12, 65.0, 55.0), &ports),
        litres: 6.5,
        bore_stroke: 1.205,
        compression: 13.6,
        rod_ratio: 1.8,
        idle: 850.0,
        redline: 8900.0,
        inertia: 0.13,
        torque_nm: 718.0,
        cam: Cam { evo: 112.0, evc: 384.0, ivo: 336.0, ivc: 604.0, breath: 1.55 },
        burn_deg: 45.0,
        burn_var: 0.025,
        intake: Intake { runner_len: 0.28, plenum_l: 9.0, duct_len: 0.60, individual_throttles: false },
        exhaust: ex,
        voice: Voice { rasp: 1.25, hiss: 0.6, crackle: 0.0, block_hz: ALLOY, gear_whine: 0.05, clatter: 0.8 },
        mix: Mix { exhaust: 1.0, intake: 0.5, mech: 0.12 },
        load: Load::Vehicle { mass: 1720.0, vmax: 340.0, gears: 7, spread: 4.5, shift_time: 0.07, grip: 1.1, squeal: 1.0 },
        ..Default::default()
    }
}

/// Early-2000s formula engine, about 97 x 40.5 mm. It cannot idle below several thousand rpm.
fn gp_v10() -> EngineSpec {
    let mut ex = Exhaust::default();
    let (left, cl) = ex.headers(&[0.46, 0.47, 0.455, 0.465, 0.47], 0.048);
    let (right, cr) = ex.headers(&[0.465, 0.46, 0.47, 0.455, 0.475], 0.048);
    let l = ex.run(cl, Bore::header(0.36, 0.082));
    let r = ex.run(cr, Bore::header(0.37, 0.082));
    ex.tip(l, -0.12);
    ex.tip(r, 0.12);
    EngineSpec {
        name: "Grand Prix V10",
        id: "gp-v10",
        blurb: "3.0 L 90-degree V10 at 19000 rpm: open 5-1 pipes, a shriek near 1.6 kHz",
        family: Family::Vee,
        cylinders: fire(&[1, 6, 5, 10, 2, 7, 3, 8, 4, 9], &odd_fire(10, 90.0, 54.0), &[left, right].concat()),
        litres: 3.0,
        bore_stroke: 2.35,
        compression: 13.5,
        rod_ratio: 2.55,
        idle: 4500.0,
        redline: 19_000.0,
        inertia: 0.035,
        friction: 1.1,
        torque_nm: 350.0,
        cam: Cam { evo: 104.0, evc: 400.0, ivo: 318.0, ivc: 616.0, breath: 1.9 },
        burn_deg: 50.0,
        burn_var: 0.045,
        intake: Intake { runner_len: 0.20, plenum_l: 10.0, duct_len: 0.30, individual_throttles: true },
        exhaust: ex,
        voice: Voice { rasp: 1.8, hiss: 0.7, crackle: 0.01, block_hz: RACE, gear_whine: 0.5, clatter: 0.5 },
        mix: Mix { exhaust: 1.0, intake: 0.6, mech: 0.12 },
        load: Load::Vehicle { mass: 605.0, vmax: 350.0, gears: 7, spread: 3.0, shift_time: 0.03, grip: 1.9, squeal: 0.4 },
        ..Default::default()
    }
}

/// 80 x 53 mm, 90-degree V on three shared pins: gaps alternate 90 and 150. One turbo for all six.
fn gp_v6() -> EngineSpec {
    let mut ex = Exhaust::default();
    let (left, cl) = ex.headers(&[0.36, 0.37, 0.39], 0.038);
    let (right, cr) = ex.headers(&[0.37, 0.38, 0.40], 0.038);
    let l = ex.run(cl, Bore::header(0.30, 0.050));
    let r = ex.run(cr, Bore::header(0.34, 0.050));
    let t = turbines(&mut ex, &[l, r], 0.5);
    let end = ex.run(t, Bore::pipe(1.05, 0.105)); // one straight, unmuffled pipe over the gearbox
    ex.tip(end, 0.0);
    EngineSpec {
        name: "Grand Prix V6 Turbo",
        id: "gp-v6",
        blurb: "1.6 L single-turbo V6: 90/150 firing through one pipe, hoarse and hollow",
        family: Family::Vee,
        cylinders: fire(&[1, 4, 2, 5, 3, 6], &odd_fire(6, 90.0, 150.0), &[left, right].concat()),
        litres: 1.6,
        bore_stroke: 1.51,
        compression: 15.0,
        rod_ratio: 2.1,
        idle: 3500.0,
        redline: 13_000.0, // the rules allow 15000, fuel flow makes anything past 12000 pointless
        inertia: 0.035,
        torque_nm: 540.0,
        cam: Cam { evo: 122.0, evc: 384.0, ivo: 338.0, ivc: 592.0, breath: 1.5 },
        burn_deg: 38.0, // pre-chamber ignition burns very fast
        burn_var: 0.03,
        intake: Intake { runner_len: 0.18, plenum_l: 4.0, duct_len: 0.80, individual_throttles: false },
        // The electric machine on the shaft all but removes the lag.
        induction: Induction::Turbo { boost_bar: 2.8, spool: 0.35, whistle: 1.3, valve: DumpValve::Flutter },
        exhaust: ex,
        voice: Voice { rasp: 1.3, hiss: 0.8, crackle: 0.023, block_hz: RACE, gear_whine: 0.5, clatter: 0.5 },
        mix: Mix { exhaust: 1.0, intake: 0.5, mech: 0.16 },
        load: Load::Vehicle { mass: 800.0, vmax: 350.0, gears: 8, spread: 3.6, shift_time: 0.03, grip: 1.9, squeal: 0.4 },
        ..Default::default()
    }
}

/// 95.5 x 88.4 mm, 60-degree V with a six-pin crank, so it fires evenly.
fn twin_turbo_v6() -> EngineSpec {
    let mut ex = Exhaust::default();
    // Manifold and turbine housing are one casting: very short runners.
    let (left, cl) = ex.headers(&[0.24, 0.20, 0.17], 0.040);
    let (right, cr) = ex.headers(&[0.25, 0.21, 0.17], 0.040);
    let y = ex.node();
    for (inlet, len) in [(cl, 0.78), (cr, 0.90)] {
        let out = ex.run(inlet, Bore::turbine(0.55));
        ex.join(out, y, Bore::pipe(len, 0.070));
    }
    let m = ex.chain(y, &[Bore::pipe(1.30, 0.085), Bore::muffler(0.45, 0.17, 5000.0)]);
    tails(&mut ex, m, Bore::pipe(0.45, 0.060), &[-0.6, -0.45, 0.45, 0.6]);
    EngineSpec {
        name: "Twin-turbo V6",
        id: "twin-turbo-v6",
        blurb: "3.8 L even-firing V6: two small turbos smooth three pulses a turn to a growl",
        family: Family::Vee,
        cylinders: fire(&[1, 2, 3, 4, 5, 6], &even(6, 720.0), &odd_even(&right, &left)),
        litres: 3.8,
        bore_stroke: 1.08,
        compression: 9.0,
        rod_ratio: 1.87,
        idle: 700.0,
        redline: 7100.0,
        inertia: 0.16,
        torque_nm: 632.0,
        cam: Cam { evo: 124.0, evc: 372.0, ivo: 350.0, ivc: 588.0, breath: 1.3 },
        burn_var: 0.05,
        intake: Intake { runner_len: 0.22, plenum_l: 5.0, duct_len: 1.10, individual_throttles: false },
        induction: Induction::Turbo { boost_bar: 1.0, spool: 0.8, whistle: 0.9, valve: DumpValve::BlowOff },
        exhaust: ex,
        voice: Voice { rasp: 1.0, hiss: 0.6, crackle: 0.0, block_hz: ALLOY, gear_whine: 0.15, clatter: 0.8 },
        mix: Mix { exhaust: 1.0, intake: 0.4, mech: 0.14 },
        load: Load::Vehicle { mass: 1820.0, vmax: 325.0, gears: 6, spread: 5.0, shift_time: 0.12, grip: 1.15, squeal: 1.0 },
        ..Default::default()
    }
}

/// 86 x 86 mm, two narrow-angle eights on one crank, one turbo per four neighbours.
fn hyper_w16() -> EngineSpec {
    let mut ex = Exhaust::default();
    let mut ports = Vec::new();
    let x = ex.node();
    // Four neighbours never fire evenly. Only equal ways out let the four clusters cancel each other's
    // half-orders and leave the even hum of sixteen.
    for _ in 0..2 {
        let side = ex.node();
        for _ in 0..2 {
            let (p, c) = ex.headers(&[0.26; 4], 0.038);
            let out = ex.run(c, Bore::turbine(0.5));
            ex.join(out, side, Bore::pipe(0.40, 0.065));
            ports.extend(p);
        }
        ex.join(side, x, Bore::pipe(0.50, 0.085));
    }
    let m = ex.run(x, core(0.50, 0.095, 5000.0));
    tails(&mut ex, m, Bore::pipe(0.25, 0.080), &[-0.2, 0.2]);
    EngineSpec {
        name: "Hyper W16",
        id: "hyper-w16",
        blurb: "8.0 L quad-turbo W16: eight pulses a turn, lopsided per bank, a deep dense hum",
        family: Family::Vee,
        // Cylinders 1-8 are one bank, 9-16 the other, so the banks do not alternate strictly.
        cylinders: fire(
            &[1, 14, 9, 4, 7, 12, 15, 6, 13, 8, 3, 16, 11, 2, 5, 10],
            &even(16, 720.0),
            &ports,
        ),
        litres: 8.0,
        bore_stroke: 1.0,
        compression: 9.0,
        rod_ratio: 1.65,
        idle: 800.0,
        redline: 6800.0,
        inertia: 0.34,
        torque_nm: 1500.0,
        cam: Cam { evo: 126.0, evc: 372.0, ivo: 350.0, ivc: 588.0, breath: 1.7 },
        burn_var: 0.025,
        intake: Intake { runner_len: 0.20, plenum_l: 10.0, duct_len: 1.30, individual_throttles: false },
        induction: Induction::Turbo { boost_bar: 1.3, spool: 1.1, whistle: 1.2, valve: DumpValve::BlowOff },
        exhaust: ex,
        voice: Voice { rasp: 0.8, hiss: 0.5, crackle: 0.0, block_hz: ALLOY, gear_whine: 0.1, clatter: 0.8 },
        mix: Mix { exhaust: 1.0, intake: 0.55, mech: 0.13 },
        load: Load::Vehicle { mass: 2070.0, vmax: 430.0, gears: 7, spread: 5.0, shift_time: 0.12, grip: 1.25, squeal: 1.0 },
        ..Default::default()
    }
}
