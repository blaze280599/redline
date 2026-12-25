# REDLINE design

Physically simulated engine sounds in pure Rust: no audio samples, no crates, no other language.

```
Controls -> Drivetrain -> EngineIn -> Engine -> EngineOut (exhaust L/R, intake, mech) --\
   ^            |  ^                    |                                                 > Studio -> 48 kHz stereo
 UI / Autopilot |  '--- EngineState ----+-> Voices -> VoiceOut (turbo, prop, tyres...) --/
                '----- DriveState ------'
```

`rig.rs` wires that chain. Everything up to the Studio runs at 96 kHz (`SR`), single threaded.
`live.rs` runs a `Rig` inside the audio callback and publishes snapshots to the UI.

## Module contracts

| File | Owns | Must keep |
|---|---|---|
| `dsp.rs`, `spec.rs`, `types.rs`, `rig.rs`, `live.rs` | shared plumbing | the types everyone uses |
| `pipes.rs`, `engine.rs` | gas dynamics, combustion, crank | `Engine::{new, warm_start, state, view, pressure, step}` |
| `drivetrain.rs`, `autopilot.rs` | pedals, clutch, gearbox, tyres, car; self-driving | `Drivetrain::{new, state, set_ignition, shift, neutral, step}`, `Autopilot::{new, tick}` |
| `voices.rs`, `studio.rs` | turbo, blower, starter, prop, tyres; microphones, room, limiter | `Voices::{new, step}`, `Studio::{new, set_mic, push, pull}` |
| `catalog/*.rs` | engine data only | `engines() -> Vec<EngineSpec>` |
| `platform/*` | Win32 window and audio FFI | `run_window`, `open_audio`, `Event`, `Key` |
| `ui/*` | software canvas, font, dashboard | `ui::app::{run, screenshot}`, `Canvas::{new, resize, width, height, pixels}` |
| `cli.rs`, `wav.rs`, `analysis.rs` | command line, WAV, measuring | `cli::main`, `WavWriter::{create, write, finish}` |

## Rules

- `[dependencies]` stays empty. OS functions are declared by hand in `platform/`.
- `unsafe` only in `platform/` and `dsp::flush_denormals`.
- Nothing allocates, locks or prints per simulation step.
- Deterministic: same spec and controls give the same samples. Seed every `Rng` from a constant.
- Comments say why, or give units. Code is written here, not transcribed; the README credits what the reference projects contributed.

## Sound: what "realistic" means here, measurably

Nobody building this can hear it, so the claims are measured:

- Energy sits on engine orders (multiples of half crank speed for a four-stroke). The firing order
  n/2 dominates even-firing engines; a cross-plane V8 has strong half-orders per bank.
- Never sterile: cycle-to-cycle variation gives a harmonic-to-noise ratio of roughly 10-25 dB, not 50.
- Spectrum falls with frequency, but wave steepening puts real energy at 2-6 kHz at full load.
- Closing the throttle drops exhaust level by 10-20 dB and dulls it. Load, not rpm alone, sets the timbre.
- Idle holds within about +-6 % and never stalls. Free revving takes 0.3-1 s to the limiter, not 0.05 s.
- No DC, no clipping, no NaN, no audible aliasing, no zipper noise.
