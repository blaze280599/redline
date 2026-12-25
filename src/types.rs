//! The signals that pass between modules every simulation step.

/// What the person (or the autopilot) is asking for right now. Levels, not events.
#[derive(Clone, Copy, Debug)]
pub struct Controls {
    /// 0..1, pedal targets. The drivetrain moves the pedals at foot speed.
    pub throttle: f64,
    pub brake: f64,
    /// 1 = pedal pressed, clutch open.
    pub clutch: f64,
    pub automatic: bool,
    pub traction: bool,
}

impl Default for Controls {
    fn default() -> Self {
        Controls { throttle: 0.0, brake: 0.0, clutch: 0.0, automatic: false, traction: true }
    }
}

/// Drivetrain -> engine.
#[derive(Clone, Copy, Debug, Default)]
pub struct EngineIn {
    /// Driver demand after pedal travel, blips and torque cuts, 0..1.
    pub throttle: f64,
    pub ignition: bool,
    pub starter: bool,
    /// Share of combustion events to suppress, 0..1 (quick-shift = 1, traction control in between).
    pub spark_cut: f64,
    /// Torque the clutch or propeller takes from the crank, Nm.
    pub load_nm: f64,
    /// Lower the rev limiter to this (launch control), rpm.
    pub limit_rpm: Option<f64>,
    /// Dyno mode: hold this speed no matter the torque, rpm.
    pub hold_rpm: Option<f64>,
}

/// Engine -> everything else. Updated every step.
#[derive(Clone, Copy, Debug, Default)]
pub struct EngineState {
    /// rad/s
    pub omega: f64,
    pub rpm: f64,
    /// Shaft angle within the cycle, degrees.
    pub theta: f64,
    /// Smoothed brake torque (after friction, before the clutch), Nm.
    pub torque_nm: f64,
    /// Actual plate position, 0..1.
    pub throttle: f64,
    /// Plenum pressure, Pa absolute.
    pub manifold_pa: f64,
    /// Boost above atmospheric, Pa.
    pub boost_pa: f64,
    /// Turbo shaft speed, 0..1 of maximum.
    pub turbo: f64,
    /// 0..1: how hard the engine is working, from exhaust mass flow.
    pub load: f64,
    /// 0..1: how hot the exhaust is.
    pub heat: f64,
    pub running: bool,
    pub limiter: bool,
    pub overrun: bool,
    pub cranking: bool,
}

/// Raw source signals in pressure-like units; the rig normalises them.
#[derive(Clone, Copy, Debug, Default)]
pub struct EngineOut {
    pub exhaust: [f64; 2],
    pub intake: f64,
    pub mech: f64,
}

/// For the display only.
#[derive(Clone, Copy, Debug, Default)]
pub struct CylinderView {
    /// Pa absolute
    pub pressure: f32,
    /// 0 = TDC, 1 = BDC
    pub piston: f32,
    /// 0..1 openings
    pub intake: f32,
    pub exhaust: f32,
    /// 0..1, share burnt while burning, else 0
    pub flame: f32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ShiftResult {
    Ok,
    /// Already in top / neutral, or there is no gearbox.
    AtEnd,
    /// The downshift would over-rev the engine.
    TooFast,
}

/// Drivetrain -> voices, studio, display.
#[derive(Clone, Copy, Debug, Default)]
pub struct DriveState {
    pub pedal: f64,
    pub brake: f64,
    /// 1 = fully engaged.
    pub clutch: f64,
    /// 0 = neutral
    pub gear: u8,
    pub gears: u8,
    pub shifting: bool,
    pub clutch_slipping: bool,
    /// m/s
    pub speed: f64,
    /// Driven-wheel surface speed, m/s
    pub wheel_speed: f64,
    /// (wheel - road) / max(wheel, road)
    pub slip: f64,
    /// Gearbox input-shaft speed, rad/s
    pub shaft_omega: f64,
    /// Torque through the clutch, Nm
    pub shaft_nm: f64,
    /// Longitudinal acceleration, g
    pub accel_g: f64,
    pub traction_active: bool,
    pub launch: bool,
    pub ignition: bool,
    /// Set for exactly one step when the dogs or synchros engage, 0..1 = how hard.
    pub clunk: f64,
}

/// Synthesised (non-gas-dynamic) sources, already in "1.0 = as loud as a full-throttle exhaust" units.
#[derive(Clone, Copy, Debug, Default)]
pub struct VoiceOut {
    /// Turbo, supercharger, dump valve: heard at the front.
    pub intake: f64,
    /// Starter motor, gear whine, clunks: heard in the engine bay and cabin.
    pub mech: f64,
    /// Propeller: heard everywhere.
    pub prop: f64,
    /// Tyres and wind.
    pub road: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mic {
    /// A few metres behind the tailpipes.
    Outside,
    EngineBay,
    Cabin,
    /// A fixed microphone beside the road: the car laps past it, with Doppler and distance.
    Trackside,
}

impl Mic {
    pub const ALL: [Mic; 4] = [Mic::Outside, Mic::EngineBay, Mic::Cabin, Mic::Trackside];
    pub fn name(self) -> &'static str {
        match self {
            Mic::Outside => "Outside",
            Mic::EngineBay => "Engine bay",
            Mic::Cabin => "Cabin",
            Mic::Trackside => "Trackside",
        }
    }
    pub fn next(self) -> Mic {
        let i = Mic::ALL.iter().position(|m| *m == self).unwrap_or(0);
        Mic::ALL[(i + 1) % Mic::ALL.len()]
    }
}
