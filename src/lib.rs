//! REDLINE: physically simulated engine sounds in pure Rust. No samples, no crates.
//! See DESIGN.md for the signal flow and the module contracts.

pub mod analysis;
pub mod autopilot;
pub mod catalog;
pub mod cli;
pub mod drivetrain;
pub mod dsp;
pub mod engine;
pub mod live;
pub mod pipes;
pub mod platform;
pub mod rig;
pub mod spec;
pub mod studio;
pub mod types;
pub mod ui;
pub mod voices;
pub mod wav;

/// Output sample rate, Hz.
pub const RATE: u32 = 48_000;
/// Simulation steps per output sample.
pub const OVERSAMPLE: usize = 2;
/// Simulation rate, Hz.
pub const SR: f64 = RATE as f64 * OVERSAMPLE as f64;
/// Simulation time step, s.
pub const DT: f64 = 1.0 / SR;

/// Atmospheric pressure, Pa.
pub const P_ATM: f64 = 101_325.0;
/// Specific gas constant of air, J/(kg K).
pub const R_GAS: f64 = 287.0;
