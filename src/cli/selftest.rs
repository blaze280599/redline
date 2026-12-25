//! `test`: does every engine behave like an engine, and sound like one as far as numbers can tell?

use super::capture::{Script, Take, peak_torque, perform, speed};
use super::report::Condition;
use super::{has_propeller, parallel, say};
use crate::RATE;
use crate::analysis::{PRESENT, Report, expected_orders, firing_order, measure};
use crate::rig::Rig;
use crate::spec::{Cycle, EngineSpec, Family, Fuel};
use crate::types::{Controls, Mic};
use std::time::Instant;

struct Check {
    /// Column heading.
    name: &'static str,
    /// What was measured, for the table.
    got: String,
    ok: bool,
    /// What was wanted, for the list of failures.
    want: String,
}

fn check(name: &'static str, got: String, ok: bool, want: impl Into<String>) -> Check {
    Check { name, got, ok, want: want.into() }
}

/// Returns whether everything passed.
pub fn run(engines: &[EngineSpec]) -> bool {
    let began = Instant::now();
    let mut rows = parallel(engines, |spec| {
        let checks = examine(spec);
        eprint!(".");
        checks
    });
    eprintln!();
    // Alone, because the audio thread also has a core to itself.
    for (spec, row) in engines.iter().zip(&mut rows) {
        // Other programs can only make it look slower, so a poor result deserves another try.
        let x = (0..4).fold(0.0, |x: f64, _| if x >= 3.0 { x } else { x.max(speed(spec).1) });
        row.push(check("speed", format!("{x:.1}x"), x >= 3.0, "3x real time or faster"));
    }

    let wide = engines.iter().map(|e| e.id.len()).max().unwrap_or(0).max(6);
    let names: Vec<&str> = rows.first().map_or(Vec::new(), |r| r.iter().map(|c| c.name).collect());
    let widths: Vec<usize> = (0..names.len())
        .map(|i| rows.iter().map(|r| r[i].got.len() + 1).max().unwrap_or(0).max(names[i].len() + 1))
        .collect();
    let line = |cells: Vec<String>| {
        cells.iter().zip(&widths).map(|(c, w)| format!("{c:>w$}")).collect::<Vec<_>>().join(" ")
    };
    say!("{:<wide$} {}", "engine", line(names.iter().map(|n| format!("{n} ")).collect()));
    for (e, row) in engines.iter().zip(&rows) {
        let mark = |c: &Check| format!("{}{}", c.got, if c.ok { ' ' } else { '!' });
        say!("{:<wide$} {}", e.id, line(row.iter().map(mark).collect()));
    }
    let mut failed = 0;
    for (e, row) in engines.iter().zip(&rows) {
        let bad: Vec<&Check> = row.iter().filter(|c| !c.ok).collect();
        if !bad.is_empty() {
            failed += 1;
            say!("\nFAIL {}", e.id);
            bad.iter().for_each(|c| say!("  {}: got {}, want {}", c.name, c.got, c.want));
        }
    }
    let total = engines.len();
    say!("\n{} of {total} engines pass ({:.0} s)", total - failed, began.elapsed().as_secs_f64());
    failed == 0
}

/// Seconds a free rev from idle to the limiter may take. Big, slow or propeller-loaded engines need longer.
fn rev_time(spec: &EngineSpec) -> (f64, f64) {
    let slow = (5000.0 / spec.redline).max(1.0) * if spec.family == Family::Heavy { 1.7 } else { 1.0 };
    let light = spec.redline > 11_000.0 || spec.family == Family::Bike || spec.fuel == Fuel::Nitro;
    let quick = if light { 0.12 } else { 0.2 };
    if has_propeller(spec) { (0.2, 8.0) } else { (quick, 1.5 * slow) }
}

/// A rig being driven by hand while everything it does is recorded.
struct Session {
    rig: Rig,
    take: Take,
}

impl Session {
    /// Hold the throttle until `done(rpm, running, limiter)`; the seconds it took, if it happened.
    fn play(&mut self, throttle: f64, seconds: f64, done: impl Fn(f64, bool, bool) -> bool) -> Option<f64> {
        let controls = Controls { throttle, ..Default::default() };
        for n in 0..(seconds * RATE as f64) as usize {
            let frame = self.rig.frame(&controls);
            let t = self.rig.telemetry();
            self.take.push(frame, &t);
            if done(t.engine.rpm, t.engine.running, t.engine.limiter) {
                return Some((n + 1) as f64 / RATE as f64);
            }
        }
        None
    }
    fn wait(&mut self, throttle: f64, seconds: f64) {
        self.play(throttle, seconds, |_, _, _| false);
    }
    fn now(&self) -> usize {
        self.take.frames.len()
    }
}

fn examine(spec: &EngineSpec) -> Vec<Check> {
    let mut checks = Vec::new();
    let mut s = Session { rig: Rig::new(spec), take: Take::new(spec) };
    let levels = s.rig.levels();

    s.rig.start();
    let started = s.play(0.0, 6.0, |rpm, running, _| running && rpm > spec.idle * 0.6);
    let got = started.map_or("never".into(), |t| format!("{t:.1}s"));
    checks.push(check("start", got, started.is_some(), "running within 6 s of turning the key"));
    if started.is_none() {
        s.rig.warm_start(); // so that the other checks still say something
    }

    s.wait(0.0, 3.5);
    let from = s.now();
    s.wait(0.0, (20.0 * spec.cycle.degrees() / 6.0 / spec.idle).max(4.0));
    let mut idle = s.take.track.cycle_rpm(from, s.now());
    if spec.cycle == Cycle::TwoStroke {
        // Judge every engine over the same two turns.
        idle = idle.as_chunks().0.iter().map(|[a, b]| (a + b) / 2.0).collect();
    }
    let mean = idle.iter().sum::<f64>() / idle.len().max(1) as f64;
    let swing = idle.iter().map(|r| (r - mean).abs()).fold(0.0, f64::max) / mean.max(1.0) * 100.0;
    checks.push(check(
        "idle rpm",
        format!("{mean:.0}"),
        (mean / spec.idle - 1.0).abs() < 0.15,
        format!("within 15 % of {}", spec.idle),
    ));
    // Port-timed engines keep a lot of burnt gas at idle, so they really do hunt from cycle to cycle.
    let ported = matches!(spec.cycle, Cycle::Rotary | Cycle::TwoStroke) && spec.fuel == Fuel::Petrol;
    let (most, want) = if ported { (14.0, "within 14 % of its mean") } else { (6.0, "within 6 % of its mean") };
    checks.push(check("swing%", format!("{swing:.1}"), !idle.is_empty() && swing <= most, want));

    let (quickest, slowest) = rev_time(spec);
    let top = spec.redline * if has_propeller(spec) { 0.9 } else { 0.97 };
    let rev = s.play(1.0, slowest + 2.0, |rpm, _, limiter| limiter || rpm >= top);
    checks.push(check(
        "rev s",
        rev.map_or("never".into(), |t| format!("{t:.2}")),
        rev.is_some_and(|t| (quickest..=slowest).contains(&t)),
        format!("{quickest:.2} to {slowest:.1} s from idle to {top:.0} rpm"),
    ));
    s.wait(1.0, 0.5);
    let from = s.now();
    s.wait(1.0, 1.0);
    let held = s.take.track.cycle_rpm(from, s.now());
    let (low, high) = held.iter().fold((f64::MAX, 0f64), |(l, h), r| (l.min(*r), h.max(*r)));
    checks.push(check(
        "limiter",
        if held.is_empty() { "stopped".into() } else { format!("{low:.0}-{high:.0}") },
        low > spec.redline * 0.8 && high < spec.redline * 1.07,
        format!("holds 80 to 107 % of {}", spec.redline),
    ));
    s.wait(0.0, 2.0);
    let by_hand = measure(&s.take.frames, None);

    let full = Condition::run(spec, levels, "full", spec.redline * 0.7, 1.0);
    let off = Condition::run(spec, levels, "overrun", spec.redline * 0.7, 0.0);
    let (loud, quiet) = (&full.sources[0].1, &off.sources[0].1);
    let expected = expected_orders(spec, 0.7 * spec.redline);
    match &loud.orders {
        Some(o) => {
            let order = o.dominant(1)[0].0;
            let strength = expected.get((order / o.step).round() as usize - 1).copied().unwrap_or(0.0);
            checks.push(check(
                "order",
                format!("{order:.1}"),
                strength >= PRESENT,
                format!("one the firing pattern makes, such as {}", firing_order(spec)),
            ));
            let on = o.share_on(&expected) * 100.0;
            checks.push(check("fits%", format!("{on:.0}"), on >= 50.0, "half the order energy where the firing pattern puts it"));
            checks.push(check("HNR", format!("{:.0}", o.hnr_db), (6.0..=30.0).contains(&o.hnr_db), "6 to 30 dB at full load"));
            checks.push(check("repeat", format!("{:.2}", o.repeat), o.repeat < 0.999, "below 0.999: cycles must differ"));
        }
        None => {
            for name in ["order", "fits%", "HNR", "repeat"] {
                checks.push(check(name, "-".into(), false, "enough cycles to analyse"));
            }
        }
    }
    let drop = loud.rms_db - quiet.rms_db;
    checks.push(check("lift dB", format!("{drop:.0}"), drop >= 6.0, "overrun at least 6 dB quieter than full load"));

    let (torque, at) = peak_torque(spec);
    let error = (torque / spec.torque_nm - 1.0) * 100.0;
    checks.push(check(
        "torque%",
        format!("{error:+.0}"),
        error.abs() <= 35.0,
        format!("best torque ({torque:.0} Nm at {at:.0} rpm) within 35 % of {} Nm", spec.torque_nm),
    ));

    let mut show = Take::new(spec);
    let (mut ran, mut stalls, mut fastest) = (false, 0, 0f64);
    perform(spec, Mic::Outside, Script::Show, Script::Show.seconds(), |frame, t| {
        show.push(frame, t);
        // Turning the key off is no stall.
        stalls += usize::from(ran && !t.engine.running && t.drive.ignition);
        ran = t.engine.running;
        fastest = fastest.max(t.engine.rpm);
    });
    checks.push(check(
        "show",
        if stalls > 0 { format!("{stalls} stalls") } else { format!("{:.0}%", fastest / spec.redline * 100.0) },
        stalls == 0 && fastest > spec.redline * 0.5,
        "the autopilot drives without stalling and uses the revs",
    ));
    let shown = measure(&show.frames, None);

    let both = [&by_hand, &shown];
    let count = |f: fn(&Report) -> usize| both.iter().map(|r| f(r)).sum::<usize>();
    let (nan, clipped) = (count(|r| r.bad), count(|r| r.clipped));
    checks.push(check("NaN", nan.to_string(), nan == 0, "none"));
    checks.push(check("clip", clipped.to_string(), clipped == 0, "no sample at full scale"));
    let dc = by_hand.dc.max(shown.dc);
    checks.push(check("DC", format!("{dc:.4}"), dc < 0.003, "below 0.003"));
    // Shift clunks and bangs are allowed to be abrupt now and then; a habit is a fault.
    let clicks = count(|r| r.clicks.len());
    checks.push(check("clicks", clicks.to_string(), clicks <= 10, "at most 10 in the whole test; `analyse` lists them"));
    // For information: how much shock-wave crackle there is.
    checks.push(check("fronts/s", format!("{:.0}", shown.fronts), true, ""));
    checks.push(check("LUFS", format!("{:.0}", shown.lufs), (-30.0..=-9.0).contains(&shown.lufs), "-30 to -9 for the show"));
    checks
}
