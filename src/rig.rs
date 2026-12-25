//! One complete engine on its test rig: physics, drivetrain, synth voices and microphones.

use crate::drivetrain::Drivetrain;
use crate::dsp::OnePole;
use crate::engine::Engine;
use crate::spec::EngineSpec;
use crate::studio::Studio;
use crate::types::*;
use crate::voices::Voices;
use crate::{OVERSAMPLE, SR};

/// Per-source gains that bring exhaust, intake and mechanical noise to unit RMS on the dyno.
#[derive(Clone, Copy, Debug)]
pub struct Levels {
    pub exhaust: f64,
    pub intake: f64,
    pub mech: f64,
}

impl Levels {
    /// Hold a throwaway copy of the engine at 70 % of the redline, wide open, and measure it.
    fn measure(spec: &EngineSpec) -> Levels {
        let mut engine = Engine::new(spec);
        engine.warm_start();
        let input = EngineIn {
            throttle: 1.0,
            ignition: true,
            hold_rpm: Some(spec.redline * 0.7),
            ..Default::default()
        };
        let mut block = [OnePole::new(35.0), OnePole::new(35.0), OnePole::new(35.0), OnePole::new(35.0)];
        let (mut e, mut i, mut m) = (0.0, 0.0, 0.0);
        let (settle, total) = ((SR * 0.6) as usize, (SR * 1.0) as usize);
        for n in 0..total {
            let o = engine.step(&input);
            let l = block[0].hp(o.exhaust[0]);
            let r = block[1].hp(o.exhaust[1]);
            let a = block[2].hp(o.intake);
            let k = block[3].hp(o.mech);
            if n >= settle {
                e += l * l + r * r;
                i += a * a;
                m += k * k;
            }
        }
        let count = (total - settle) as f64;
        let gain = |sum: f64| if sum > 0.0 { (sum / count).sqrt().recip() } else { 0.0 };
        Levels { exhaust: gain(e), intake: gain(i), mech: gain(m) }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Telemetry {
    pub engine: EngineState,
    pub drive: DriveState,
}

pub struct Rig {
    pub spec: EngineSpec,
    engine: Engine,
    drive: Drivetrain,
    voices: Voices,
    studio: Studio,
    levels: Levels,
    dyno: Option<(f64, f64)>,
    road: bool,
}

impl Rig {
    /// Builds and level-matches the engine; takes tens of milliseconds, so not on the audio thread.
    pub fn new(spec: &EngineSpec) -> Rig {
        Rig {
            spec: spec.clone(),
            engine: Engine::new(spec),
            drive: Drivetrain::new(spec),
            voices: Voices::new(spec),
            studio: Studio::new(spec),
            levels: Levels::measure(spec),
            dyno: None,
            road: false,
        }
    }

    pub fn levels(&self) -> Levels {
        self.levels
    }
    /// Crank the engine from standstill, as the key would.
    pub fn start(&mut self) {
        self.drive.set_ignition(true);
    }
    /// Skip the starter: already idling.
    pub fn warm_start(&mut self) {
        self.drive.set_ignition(true);
        self.engine.warm_start();
    }
    pub fn toggle_ignition(&mut self) {
        let on = self.drive.state().ignition;
        self.drive.set_ignition(!on);
    }
    /// +1 or -1.
    pub fn shift(&mut self, dir: i32) -> ShiftResult {
        self.drive.shift(dir, self.engine.state())
    }
    pub fn neutral(&mut self) {
        self.drive.neutral();
    }
    pub fn set_mic(&mut self, mic: Mic) {
        self.studio.set_mic(mic);
    }
    pub fn telemetry(&self) -> Telemetry {
        Telemetry { engine: *self.engine.state(), drive: *self.drive.state() }
    }
    pub fn cylinders(&self, out: &mut Vec<CylinderView>) {
        self.engine.view(out);
    }

    /// Tyre and wind noise. Off by default: nothing but the engine.
    pub fn set_road(&mut self, on: bool) {
        self.road = on;
    }
    /// Strap the engine to a dyno: `(rpm, throttle)` held exactly, whatever the pedals say.
    pub fn set_dyno(&mut self, hold: Option<(f64, f64)>) {
        self.dyno = hold;
    }
    /// (shaft degrees after its firing TDC, pressure in Pa) of cylinder 1. Cheap enough for every frame.
    pub fn first_cylinder(&self) -> Option<(f64, f64)> {
        let fire = self.spec.cylinders.first()?.fire_deg;
        let deg = (self.engine.state().theta - fire).rem_euclid(self.spec.cycle.degrees());
        Some((deg, self.engine.pressure(0)))
    }

    /// One output frame at `RATE`, about -1..1, already limited.
    pub fn frame(&mut self, controls: &Controls) -> [f32; 2] {
        for _ in 0..OVERSAMPLE {
            let mut input = self.drive.step(controls, self.engine.state());
            if let Some((rpm, throttle)) = self.dyno {
                input = EngineIn { throttle, ignition: true, hold_rpm: Some(rpm), ..Default::default() };
            }
            let mut out = self.engine.step(&input);
            let mix = &self.spec.mix;
            out.exhaust = out.exhaust.map(|x| x * self.levels.exhaust * mix.exhaust);
            out.intake *= self.levels.intake * mix.intake;
            out.mech *= self.levels.mech * mix.mech;
            let mut voices = self.voices.step(self.engine.state(), self.drive.state());
            if !self.road {
                voices.road = 0.0;
            }
            self.studio.push(&out, &voices, self.engine.state(), self.drive.state());
        }
        self.studio.pull()
    }

    pub fn render(&mut self, controls: &Controls, out: &mut [[f32; 2]]) {
        for f in out {
            *f = self.frame(controls);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Wheelspin forces the first up-shift before the road speed is there; the kick-down must not undo it.
    #[test]
    fn full_throttle_never_shifts_back_down() {
        for id in ["rally-four", "gt-v12", "superbike-four"] {
            let spec = crate::catalog::all().into_iter().find(|s| s.id == id).expect("in the catalogue");
            let mut rig = Rig::new(&spec);
            rig.warm_start();
            let c = Controls { throttle: 1.0, automatic: true, ..Default::default() };
            let mut top = 0;
            for _ in 0..4 * 48_000 {
                rig.frame(&c);
                let gear = rig.telemetry().drive.gear;
                assert!(gear >= top, "{id}: {top} -> {gear}");
                top = gear;
            }
            assert!(top > 1, "{id} never shifted");
        }
    }

    /// Freewheeling fast with the engine off, wind and tyres are all there is to hear.
    #[test]
    fn wind_and_tyres_are_silent_unless_asked_for() {
        let spec = crate::catalog::all().swap_remove(0);
        let level = |on: bool| {
            let mut rig = Rig::new(&spec);
            rig.set_road(on);
            rig.warm_start();
            let mut c = Controls { throttle: 1.0, automatic: true, ..Default::default() };
            rig.render(&c, &mut vec![[0.0; 2]; 8 * 48_000]);
            assert!(rig.telemetry().drive.speed > 20.0);
            c.throttle = 0.0;
            rig.toggle_ignition();
            rig.neutral();
            rig.render(&c, &mut vec![[0.0; 2]; 5 * 48_000]);
            let mut tail = vec![[0.0; 2]; 48_000];
            rig.render(&c, &mut tail);
            tail.iter().flatten().map(|x| x * x).sum::<f32>()
        };
        let (off, on) = (level(false), level(true));
        assert!(on > 1e-3 && off < 1e-3 * on, "off {off}, on {on}");
    }
}
