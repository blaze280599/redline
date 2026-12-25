//! What an engine *is*: pure data. The catalogue fills these in, everything else reads them.

/// Working cycle. Crank angles in the spec are always degrees after that cylinder's firing TDC.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cycle {
    /// 720 crank degrees per cycle.
    FourStroke,
    /// 360 crank degrees per cycle, piston ports, reed valve and crankcase pumping
    /// (or a scavenge blower when `induction` is `Roots`, e.g. a two-stroke diesel).
    TwoStroke,
    /// Wankel: one entry in `cylinders` per rotor *face*, 1080 eccentric-shaft degrees per cycle.
    /// Valve timing is still given on a 720-degree scale and stretched by 1.5.
    Rotary,
}

impl Cycle {
    /// Shaft degrees per working cycle.
    pub fn degrees(self) -> f64 {
        match self {
            Cycle::FourStroke => 720.0,
            Cycle::TwoStroke => 360.0,
            Cycle::Rotary => 1080.0,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fuel {
    Petrol,
    Diesel,
    /// Slow-burning, very energetic, still burning as the exhaust valve opens.
    Nitro,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DumpValve {
    None,
    /// "Psshh": vents to atmosphere on lift-off.
    BlowOff,
    /// "Stu-tu-tu": compressor surge.
    Flutter,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Induction {
    Natural,
    /// `spool`: 1 = average lag, larger = bigger, lazier turbo. `whistle`: loudness multiplier.
    Turbo { boost_bar: f64, spool: f64, whistle: f64, valve: DumpValve },
    /// Positive displacement, lobes mesh at `lobes * ratio` times crank speed.
    Roots { boost_bar: f64, ratio: f64, lobes: f64, whine: f64 },
}

#[derive(Clone, Copy, Debug)]
pub struct Cylinder {
    /// Shaft angle at which this cylinder fires, 0..cycle.
    pub fire_deg: f64,
    /// Exhaust node its exhaust valve blows into.
    pub port: usize,
}

/// A pipe of the exhaust network. Waves run both ways and scatter at the nodes.
#[derive(Clone, Copy, Debug)]
pub struct ExPipe {
    pub a: usize,
    pub b: usize,
    /// m
    pub len: f64,
    /// Inner diameter, m
    pub dia: f64,
    /// Corner of the high-frequency loss per pass. Bare pipe 12-16 kHz, packed muffler 1-3 kHz.
    pub loss_hz: f64,
    /// Broadband pressure gain per pass. Bare pipe 0.98, muffler 0.7-0.9, turbine 0.4-0.6.
    pub gain: f64,
    /// Mean gas temperature at full load, K. Sets the speed of sound. Headers 1000, tailpipe 650.
    pub temp: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct Tip {
    pub node: usize,
    /// -1 left .. 1 right
    pub pan: f64,
}

/// The exhaust as a graph. A node with one pipe and no tip is a closed end (or a cylinder's port);
/// two pipes make a step in area; three or more make a junction; an X-pipe is a four-way node.
#[derive(Clone, Debug, Default)]
pub struct Exhaust {
    pub nodes: usize,
    pub pipes: Vec<ExPipe>,
    pub tips: Vec<Tip>,
}

/// Diameter/length/loss of one length of pipe, for the builder methods.
#[derive(Clone, Copy, Debug)]
pub struct Bore {
    pub len: f64,
    pub dia: f64,
    pub loss_hz: f64,
    pub gain: f64,
    pub temp: f64,
}

impl Bore {
    pub const fn new(len: f64, dia: f64, loss_hz: f64, gain: f64, temp: f64) -> Self {
        Bore { len, dia, loss_hz, gain, temp }
    }
    pub const fn header(len: f64, dia: f64) -> Self {
        Self::new(len, dia, 14_000.0, 0.985, 1050.0)
    }
    pub const fn pipe(len: f64, dia: f64) -> Self {
        Self::new(len, dia, 11_000.0, 0.975, 800.0)
    }
    /// Expansion can; `loss_hz` 1500 = quiet and packed, 5000 = straight-through race can.
    pub const fn muffler(len: f64, dia: f64, loss_hz: f64) -> Self {
        Self::new(len, dia, loss_hz, 0.88, 700.0)
    }
    pub const fn turbine(gain: f64) -> Self {
        Self::new(0.12, 0.05, 2600.0, gain, 950.0)
    }
}

impl Exhaust {
    pub fn node(&mut self) -> usize {
        self.nodes += 1;
        self.nodes - 1
    }
    /// Lay a pipe between two existing nodes.
    pub fn join(&mut self, a: usize, b: usize, w: Bore) {
        self.pipes.push(ExPipe { a, b, len: w.len, dia: w.dia, loss_hz: w.loss_hz, gain: w.gain, temp: w.temp });
    }
    /// Lay a pipe from `a` to a new node and return it.
    pub fn run(&mut self, a: usize, w: Bore) -> usize {
        let b = self.node();
        self.join(a, b, w);
        b
    }
    /// Lay several pipes end to end and return the last node.
    pub fn chain(&mut self, a: usize, ws: &[Bore]) -> usize {
        ws.iter().fold(a, |n, w| self.run(n, *w))
    }
    /// A cone, as `steps` short cylinders. For megaphones and two-stroke expansion chambers.
    pub fn cone(&mut self, a: usize, len: f64, dia_a: f64, dia_b: f64, steps: usize, temp: f64) -> usize {
        (0..steps).fold(a, |n, i| {
            let u = (i as f64 + 0.5) / steps as f64;
            let dia = dia_a + (dia_b - dia_a) * u;
            self.run(n, Bore::new(len / steps as f64, dia, 14_000.0, 0.995, temp))
        })
    }
    pub fn tip(&mut self, node: usize, pan: f64) {
        self.tips.push(Tip { node, pan });
    }
    /// Closed quarter-wave stub or resonator hanging off `at`.
    pub fn stub(&mut self, at: usize, len: f64, dia: f64) {
        self.run(at, Bore::pipe(len, dia));
    }
    /// One header per entry of `lens`, merging into a new collector. Returns (ports, collector).
    pub fn headers(&mut self, lens: &[f64], dia: f64) -> (Vec<usize>, usize) {
        let collector = self.node();
        let ports = lens
            .iter()
            .map(|&len| {
                let p = self.node();
                self.join(p, collector, Bore::header(len, dia));
                p
            })
            .collect();
        (ports, collector)
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Intake {
    /// Port to plenum (or to the trumpet mouth with individual throttles), m.
    pub runner_len: f64,
    /// Litres. Ignored with individual throttles.
    pub plenum_l: f64,
    /// Plenum to the open air, m.
    pub duct_len: f64,
    /// One throttle plate per cylinder and open trumpets: the race-engine howl.
    pub individual_throttles: bool,
}

/// Valve events in degrees after firing TDC (720-degree scale; 360 for two-strokes, where
/// `evo`/`ivo` are the exhaust/transfer port openings and the closings mirror them about BDC).
#[derive(Clone, Copy, Debug)]
pub struct Cam {
    pub evo: f64,
    pub evc: f64,
    pub ivo: f64,
    pub ivc: f64,
    /// Valve area multiplier, 1 = ordinary two-valve road engine, 1.6 = four-valve race head.
    pub breath: f64,
}

/// Relative loudness of each source. All are normalised at 70 % of the redline and full throttle,
/// so 1.0 means the same thing for every engine.
#[derive(Clone, Copy, Debug)]
pub struct Mix {
    pub exhaust: f64,
    pub intake: f64,
    pub mech: f64,
}

/// Exhaust character that is not geometry.
#[derive(Clone, Copy, Debug)]
pub struct Voice {
    /// Wave steepening: 0 = soft, 1 = normal, 2 = hard metallic rasp.
    pub rasp: f64,
    /// Turbulent jet noise at valves and tips, 1 = normal.
    pub hiss: f64,
    /// Overrun pops and bangs, 0..1.
    pub crackle: f64,
    /// Structure-borne resonances of the block, Hz.
    pub block_hz: [f64; 3],
    /// Straight-cut gear or timing-gear whine, 0..1.
    pub gear_whine: f64,
    /// Valve-train clatter multiplier.
    pub clatter: f64,
}

#[derive(Clone, Copy, Debug)]
pub enum Load {
    Vehicle {
        /// kg, with driver
        mass: f64,
        /// km/h in top gear at the redline
        vmax: f64,
        gears: u8,
        /// first-gear ratio / top-gear ratio
        spread: f64,
        /// Seconds; below 0.1 is a quick-shifter / seamless box.
        shift_time: f64,
        /// Tyre grip through the driven wheels, g
        grip: f64,
        /// Tyre squeal loudness, 0 on dirt.
        squeal: f64,
    },
    /// Fixed-pitch propeller. `gear` = prop speed / crank speed.
    Propeller { gear: f64, blades: u8, level: f64 },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Family {
    Vee,
    Inline,
    Bike,
    Oddball,
    Heavy,
}

#[derive(Clone, Debug)]
pub struct EngineSpec {
    /// Shown in the list, at most 22 characters.
    pub name: &'static str,
    /// One line: displacement, layout, what makes it sound that way. At most 80 characters.
    pub blurb: &'static str,
    /// Stable command-line id: lower-case, hyphens.
    pub id: &'static str,
    pub family: Family,

    pub cycle: Cycle,
    pub fuel: Fuel,
    pub cylinders: Vec<Cylinder>,
    /// Total swept volume, litres. For a rotary, chamber volume x rotors (a 13B is 1.3).
    pub litres: f64,
    pub bore_stroke: f64,
    pub compression: f64,
    pub rod_ratio: f64,

    pub idle: f64,
    pub redline: f64,
    /// Crank, flywheel and clutch, kg m^2.
    pub inertia: f64,
    /// Friction multiplier.
    pub friction: f64,
    /// Peak brake torque the real engine makes, Nm. For the drivetrain's gearing and for checks.
    pub torque_nm: f64,

    pub cam: Cam,
    /// Second cam profile and the rpm it takes over at.
    pub high_cam: Option<(f64, Cam)>,
    /// Degrees, 10-90 % is about 45 % of this. Petrol 50, big slow engines 70.
    pub burn_deg: f64,
    /// Cycle-to-cycle variation, 0.02 smooth .. 0.12 rough.
    pub burn_var: f64,

    pub intake: Intake,
    pub induction: Induction,
    pub exhaust: Exhaust,
    pub voice: Voice,
    pub mix: Mix,
    pub load: Load,
}

impl Default for EngineSpec {
    /// A plain 2.0 naturally aspirated road engine, without cylinders or exhaust.
    fn default() -> Self {
        EngineSpec {
            name: "",
            blurb: "",
            id: "",
            family: Family::Inline,
            cycle: Cycle::FourStroke,
            fuel: Fuel::Petrol,
            cylinders: Vec::new(),
            litres: 2.0,
            bore_stroke: 1.0,
            compression: 10.5,
            rod_ratio: 1.7,
            idle: 850.0,
            redline: 6800.0,
            inertia: 0.12,
            friction: 1.0,
            torque_nm: 200.0,
            cam: Cam { evo: 130.0, evc: 372.0, ivo: 348.0, ivc: 586.0, breath: 1.0 },
            high_cam: None,
            burn_deg: 52.0,
            burn_var: 0.03,
            intake: Intake { runner_len: 0.32, plenum_l: 3.0, duct_len: 0.45, individual_throttles: false },
            induction: Induction::Natural,
            exhaust: Exhaust::default(),
            voice: Voice {
                rasp: 1.0,
                hiss: 1.0,
                crackle: 0.0,
                block_hz: [850.0, 1900.0, 3600.0],
                gear_whine: 0.0,
                clatter: 1.0,
            },
            mix: Mix { exhaust: 1.0, intake: 0.35, mech: 0.18 },
            load: Load::Vehicle {
                mass: 1400.0,
                vmax: 240.0,
                gears: 6,
                spread: 4.2,
                shift_time: 0.22,
                grip: 0.95,
                squeal: 1.0,
            },
        }
    }
}

/// `fire[i]` paired with `ports[i]`.
pub fn cylinders(fire: &[f64], ports: &[usize]) -> Vec<Cylinder> {
    assert_eq!(fire.len(), ports.len(), "every cylinder needs a firing angle and a port");
    fire.iter().zip(ports).map(|(&fire_deg, &port)| Cylinder { fire_deg, port }).collect()
}
