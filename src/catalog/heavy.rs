//! Aircraft, drag racing, trucks and farm machinery.
use super::*;

pub fn engines() -> Vec<EngineSpec> {
    vec![
        warbird_v12(),
        radial_nine(),
        top_fuel_v8(),
        semi_truck(),
        two_stroke_diesel(),
        diesel_pickup(),
        vintage_tractor(),
    ]
}

/// One open stub per cylinder, straight from the port to the air.
fn stubs(ex: &mut Exhaust, n: usize, shape: impl Fn(usize) -> (Bore, f64)) -> Vec<usize> {
    (0..n)
        .map(|i| {
            let (bore, pan) = shape(i);
            let port = ex.node();
            let end = ex.run(port, bore);
            ex.tip(end, pan);
            port
        })
        .collect()
}

/// 5.4 x 6 in, 60 degrees. Backfires and pops when throttled back: twelve open stubs.
fn warbird_v12() -> EngineSpec {
    let mut ex = Exhaust::default();
    // Bank A (1-6) to the right, bank B (7-12) to the left; stubs differ a little front to back.
    let ports = stubs(&mut ex, 12, |i| {
        let k = (i % 6) as f64;
        (Bore::header(0.27 + 0.006 * k, 0.062), if i < 6 { 0.75 - 0.06 * k } else { -0.75 + 0.06 * k })
    });
    EngineSpec {
        name: "Warbird V12",
        id: "warbird-v12",
        blurb: "27 L supercharged V12, one stub per cylinder: a crackling roar over the prop",
        family: Family::Oddball,
        // 1A 6B 4A 3B 2A 5B 6A 1B 3A 4B 5A 2B
        cylinders: fire(&[1, 12, 4, 9, 2, 11, 6, 7, 3, 10, 5, 8], &even(12, 720.0), &ports),
        litres: 27.0,
        bore_stroke: 0.9,
        compression: 6.0,
        rod_ratio: 1.7,
        idle: 650.0,
        redline: 3000.0,
        inertia: 14.0, // nearly all of it is the propeller seen through the gears
        torque_nm: 4050.0,
        // 78 before BDC, 32 after TDC, 38 before TDC, 72 after BDC
        cam: Cam { evo: 102.0, evc: 392.0, ivo: 322.0, ivc: 612.0, breath: 1.3 },
        burn_deg: 68.0,
        burn_var: 0.07,
        intake: Intake { runner_len: 0.35, plenum_l: 25.0, duct_len: 0.90, individual_throttles: false },
        // Really a centrifugal impeller geared 5.8:1; its vanes sing where a Roots would mesh.
        induction: Induction::Roots { boost_bar: 1.2, ratio: 5.79, lobes: 16.0, whine: 0.35 },
        exhaust: ex,
        voice: Voice { rasp: 1.3, hiss: 0.5, crackle: 0.051, block_hz: [420.0, 1150.0, 2500.0], gear_whine: 0.35, clatter: 1.3 },
        mix: Mix { exhaust: 1.0, intake: 0.25, mech: 0.14 },
        load: Load::Propeller { gear: 0.477, blades: 4, level: 0.45 },
        ..Default::default()
    }
}

/// 6.125 x 6.875 in nine-cylinder with a tapering collector ring behind the cylinders.
fn radial_nine() -> EngineSpec {
    let mut ex = Exhaust::default();
    let outlet = ex.node();
    let mut ports = vec![0; 9];
    // The ring is split at the top: cylinders 1-4 run down one side, 9-5 down the other.
    for arm in [&[1usize, 2, 3, 4][..], &[9, 8, 7, 6, 5]] {
        let mut last = None;
        for (i, &c) in arm.iter().enumerate() {
            let port = ex.node();
            let at = ex.run(port, Bore::header(0.20 + 0.008 * (c % 3) as f64, 0.068));
            if let Some(l) = last {
                ex.join(l, at, Bore::pipe(0.39, 0.078 + 0.012 * i as f64));
            }
            ports[c - 1] = port;
            last = Some(at);
        }
        ex.join(last.expect("arms are not empty"), outlet, Bore::pipe(0.22, 0.125));
    }
    let end = ex.run(outlet, Bore::pipe(0.55, 0.150));
    ex.tip(end, 0.3);
    EngineSpec {
        name: "Radial Nine",
        id: "radial-nine",
        blurb: "30 L radial: firing 1-3-5-7-9-2-4-6-8 round a ring gives a loose, loping rumble",
        family: Family::Oddball,
        cylinders: fire(&[1, 3, 5, 7, 9, 2, 4, 6, 8], &even(9, 720.0), &ports),
        litres: 29.9,
        bore_stroke: 0.891,
        compression: 6.45,
        rod_ratio: 2.0,
        idle: 500.0,
        redline: 2600.0,
        inertia: 18.0, // as above: propeller through the reduction gear
        torque_nm: 3420.0,
        cam: Cam { evo: 106.0, evc: 384.0, ivo: 340.0, ivc: 602.0, breath: 1.0 },
        burn_deg: 74.0, // the flame has 156 mm of bore to cross
        burn_var: 0.10,
        intake: Intake { runner_len: 0.60, plenum_l: 20.0, duct_len: 0.60, individual_throttles: false },
        // Geared centrifugal impeller again, seldom heard.
        induction: Induction::Roots { boost_bar: 0.55, ratio: 7.0, lobes: 12.0, whine: 0.12 },
        exhaust: ex,
        voice: Voice { rasp: 0.9, hiss: 0.35, crackle: 0.059, block_hz: [360.0, 980.0, 2300.0], gear_whine: 0.2, clatter: 1.7 },
        mix: Mix { exhaust: 1.0, intake: 0.25, mech: 0.18 },
        load: Load::Propeller { gear: 0.5625, blades: 3, level: 0.45 },
        ..Default::default()
    }
}

/// 4.1875 x 4.5 in hemi on 90 % nitromethane: 11000 hp for under four seconds.
fn top_fuel_v8() -> EngineSpec {
    let mut ex = Exhaust::default();
    // Zoomies: eight open pipes swept up and back. Port order is by cylinder number, odd = left.
    let ports = stubs(&mut ex, 8, |i| {
        let k = (i / 2) as f64;
        let side = if i % 2 == 0 { -1.0 } else { 1.0 };
        (Bore { temp: 1200.0, ..Bore::header(0.76 - 0.025 * k + 0.008 * side, 0.060) }, side * (0.85 - 0.1 * k))
    });
    EngineSpec {
        name: "Top Fuel V8",
        id: "top-fuel",
        blurb: "8.2 L nitro V8: still burning as the valves open, one open pipe each, violent",
        family: Family::Oddball,
        fuel: Fuel::Nitro,
        cylinders: fire(&[1, 8, 4, 3, 6, 5, 7, 2], &even(8, 720.0), &ports),
        litres: 8.2,
        bore_stroke: 0.93,
        compression: 7.0,
        rod_ratio: 1.6,
        idle: 2300.0,
        redline: 7900.0,
        inertia: 1.0, // crank, blower and a five-disc clutch pack
        friction: 1.4,
        torque_nm: 9800.0,
        cam: Cam { evo: 102.0, evc: 396.0, ivo: 330.0, ivc: 610.0, breath: 1.4 },
        burn_deg: 88.0,
        burn_var: 0.12,
        intake: Intake { runner_len: 0.15, plenum_l: 10.0, duct_len: 0.25, individual_throttles: false },
        // Three-lobe 14-71 style blower: six gulps per turn.
        induction: Induction::Roots { boost_bar: 4.1, ratio: 1.5, lobes: 6.0, whine: 0.6 },
        exhaust: ex,
        voice: Voice { rasp: 2.0, hiss: 1.2, crackle: 0.22, block_hz: [600.0, 1500.0, 3000.0], gear_whine: 0.2, clatter: 1.2 },
        mix: Mix { exhaust: 1.0, intake: 0.3, mech: 0.08 },
        // Really direct drive through a slipping clutch.
        load: Load::Vehicle { mass: 1060.0, vmax: 540.0, gears: 1, spread: 1.0, shift_time: 0.1, grip: 4.5, squeal: 0.3 },
        ..Default::default()
    }
}

/// 132 x 156 mm highway six behind a long pipe, a big box and a stack.
fn semi_truck() -> EngineSpec {
    let mut ex = Exhaust::default();
    let pitch = cool(Bore::header(0.17, 0.062));
    let (front, a) = log(&mut ex, &[0.09, 0.08, 0.08], 0.050, pitch);
    let (rear, b) = log(&mut ex, &[0.10, 0.08, 0.09], 0.050, pitch);
    let t = turbines(&mut ex, &[a, b], 0.45);
    let end = ex.chain(
        t,
        &[
            cool(Bore::pipe(2.40, 0.125)),
            cool(Bore::muffler(0.95, 0.27, 3000.0)),
            cool(Bore::pipe(1.90, 0.125)), // vertical stack
        ],
    );
    ex.tip(end, 0.3);
    EngineSpec {
        name: "Semi-truck Diesel",
        id: "semi-truck",
        blurb: "13 L turbodiesel six: hard combustion knock, deep even drone, whistling turbo",
        family: Family::Heavy,
        fuel: Fuel::Diesel,
        cylinders: fire(&[1, 5, 3, 6, 2, 4], &even(6, 720.0), &[front, rear].concat()),
        litres: 12.8,
        bore_stroke: 0.846,
        compression: 17.5,
        rod_ratio: 1.7,
        idle: 600.0,
        redline: 2100.0,
        inertia: 3.6,
        torque_nm: 2500.0,
        cam: Cam { evo: 134.0, evc: 368.0, ivo: 352.0, ivc: 574.0, breath: 1.2 },
        burn_deg: 60.0,
        burn_var: 0.025,
        intake: Intake { runner_len: 0.25, plenum_l: 12.0, duct_len: 2.00, individual_throttles: false },
        induction: Induction::Turbo { boost_bar: 2.4, spool: 2.2, whistle: 1.5, valve: DumpValve::None },
        exhaust: ex,
        voice: Voice { rasp: 0.6, hiss: 0.4, crackle: 0.0, block_hz: DIESEL, gear_whine: 0.35, clatter: 1.4 },
        mix: Mix { exhaust: 0.9, intake: 0.4, mech: 0.42 },
        load: Load::Vehicle { mass: 16_000.0, vmax: 125.0, gears: 10, spread: 12.8, shift_time: 0.7, grip: 0.45, squeal: 0.4 },
        ..Default::default()
    }
}

/// 4.25 x 5 in. The blower feeds ports at the bottom of the liner, valves let the exhaust out on top.
fn two_stroke_diesel() -> EngineSpec {
    let mut ex = Exhaust::default();
    let mut ports = Vec::new();
    for (down, pan) in [(1.50, -0.6), (1.58, 0.6)] {
        let (p, c) = log(&mut ex, &[0.09, 0.08, 0.08, 0.09], 0.055, cool(Bore::header(0.19, 0.080)));
        let end = ex.chain(
            c,
            &[
                cool(Bore::pipe(down, 0.100)),
                cool(core(0.70, 0.160, 4500.0)),
                cool(Bore::pipe(1.20, 0.100)),
            ],
        );
        ex.tip(end, pan);
        ports.extend(p);
    }
    EngineSpec {
        name: "Two-stroke Diesel V8",
        id: "two-stroke-diesel",
        blurb: "9.3 L blown two-stroke: eight bangs a turn sound twice the revs, a howling bus",
        family: Family::Heavy,
        cycle: Cycle::TwoStroke,
        fuel: Fuel::Diesel,
        // 1L 3R 3L 4R 4L 2R 2L 1R; the banks sit 63.5 degrees apart on a 90-degree crank.
        cylinders: fire(&[1, 7, 3, 8, 4, 6, 2, 5], &odd_fire(8, 63.5, 26.5), &ports),
        litres: 9.3,
        bore_stroke: 0.85,
        compression: 17.0,
        rod_ratio: 2.0,
        idle: 500.0,
        redline: 2100.0,
        inertia: 2.6,
        torque_nm: 1085.0,
        // The valves really open about 83 and shut about 243 after TDC; this is as close as a
        // timing mirrored about BDC gets without wasting compression.
        cam: Cam { evo: 103.0, evc: 257.0, ivo: 132.0, ivc: 228.0, breath: 0.8 },
        burn_deg: 42.0,
        burn_var: 0.03,
        intake: Intake { runner_len: 0.15, plenum_l: 15.0, duct_len: 0.80, individual_throttles: false },
        // Three-lobe rotors, six gulps a turn, geared 2.05:1.
        induction: Induction::Roots { boost_bar: 0.4, ratio: 2.05, lobes: 6.0, whine: 0.49 },
        exhaust: ex,
        voice: Voice { rasp: 0.35, hiss: 0.6, crackle: 0.0, block_hz: DIESEL, gear_whine: 0.55, clatter: 1.8 },
        mix: Mix { exhaust: 1.0, intake: 0.4, mech: 0.32 },
        load: Load::Vehicle { mass: 14_000.0, vmax: 105.0, gears: 5, spread: 6.0, shift_time: 0.8, grip: 0.5, squeal: 0.4 },
        ..Default::default()
    }
}

/// 107 x 124 mm pushrod six with common-rail injection and a big straight pipe.
fn diesel_pickup() -> EngineSpec {
    let mut ex = Exhaust::default();
    let pitch = cool(Bore::header(0.13, 0.050));
    let (front, a) = log(&mut ex, &[0.07, 0.06, 0.06], 0.043, pitch);
    let (rear, b) = log(&mut ex, &[0.08, 0.06, 0.07], 0.043, pitch);
    let t = turbines(&mut ex, &[a, b], 0.5);
    let end = ex.chain(
        t,
        &[
            cool(Bore::pipe(1.90, 0.100)),
            cool(Bore::muffler(0.55, 0.19, 4200.0)),
            cool(Bore::pipe(2.10, 0.100)),
        ],
    );
    ex.tip(end, 0.55);
    EngineSpec {
        name: "Diesel Pickup",
        id: "diesel-pickup",
        blurb: "6.7 L pushrod turbodiesel six: rattle at idle, then a hollow roar and whistle",
        family: Family::Heavy,
        fuel: Fuel::Diesel,
        cylinders: fire(&[1, 5, 3, 6, 2, 4], &even(6, 720.0), &[front, rear].concat()),
        litres: 6.7,
        bore_stroke: 0.863,
        compression: 16.2,
        rod_ratio: 1.55,
        idle: 750.0,
        redline: 3300.0,
        inertia: 0.95,
        torque_nm: 1250.0,
        cam: Cam { evo: 134.0, evc: 368.0, ivo: 352.0, ivc: 572.0, breath: 1.2 },
        burn_deg: 56.0,
        burn_var: 0.03,
        intake: Intake { runner_len: 0.20, plenum_l: 7.0, duct_len: 1.50, individual_throttles: false },
        induction: Induction::Turbo { boost_bar: 2.2, spool: 1.5, whistle: 1.6, valve: DumpValve::None },
        exhaust: ex,
        voice: Voice { rasp: 0.8, hiss: 0.5, crackle: 0.0, block_hz: [600.0, 1500.0, 3000.0], gear_whine: 0.25, clatter: 1.8 },
        mix: Mix { exhaust: 1.0, intake: 0.4, mech: 0.38 },
        load: Load::Vehicle { mass: 3500.0, vmax: 185.0, gears: 6, spread: 5.8, shift_time: 0.35, grip: 0.75, squeal: 0.8 },
        ..Default::default()
    }
}

/// 5.5 x 6.75 in, side-lying twin on a 180-degree crank: fires at 0 and 180, then coasts 540 degrees.
fn vintage_tractor() -> EngineSpec {
    let mut ex = Exhaust::default();
    let (ports, c) = ex.headers(&[0.26, 0.31], 0.055);
    let end = ex.chain(
        c,
        &[
            Bore { temp: 800.0, ..Bore::pipe(0.45, 0.065) },
            Bore::muffler(0.40, 0.13, 4500.0),
            Bore::pipe(0.40, 0.062),
        ],
    );
    ex.tip(end, 0.1);
    EngineSpec {
        name: "Vintage Tractor Twin",
        id: "vintage-tractor",
        blurb: "5.3 L twin at walking pace: pop-pop and a long pause while the flywheel coasts",
        family: Family::Heavy,
        cylinders: cylinders(&[0.0, 180.0], &ports),
        litres: 5.26,
        bore_stroke: 0.815,
        compression: 5.0,
        rod_ratio: 2.0,
        idle: 380.0,
        redline: 1100.0,
        inertia: 6.0, // the big hand-turned flywheel
        torque_nm: 310.0,
        cam: Cam { evo: 140.0, evc: 368.0, ivo: 366.0, ivc: 580.0, breath: 0.8 },
        burn_deg: 72.0,
        burn_var: 0.10,
        intake: Intake { runner_len: 0.30, plenum_l: 1.5, duct_len: 0.80, individual_throttles: false },
        exhaust: ex,
        voice: Voice { rasp: 0.7, hiss: 0.4, crackle: 0.0, block_hz: [420.0, 1100.0, 2400.0], gear_whine: 0.3, clatter: 0.9 },
        mix: Mix { exhaust: 1.0, intake: 0.4, mech: 0.18 },
        load: Load::Vehicle { mass: 2300.0, vmax: 21.0, gears: 4, spread: 4.0, shift_time: 0.9, grip: 0.6, squeal: 0.0 },
        ..Default::default()
    }
}
