//! `analyse`: measurements as a readable report or JSON.

use super::capture::{Steady, steady};
use super::say;
use crate::analysis::*;
use crate::rig::{Levels, Rig};
use crate::spec::EngineSpec;
use std::fmt;

/// One steady running condition of one engine.
pub struct Condition {
    pub name: &'static str,
    pub rpm: f64,
    pub throttle: f64,
    pub torque_nm: f64,
    pub boost_bar: f64,
    /// exhaust, intake, mech; 0 dB RMS = that source at full throttle and 70 % of the redline.
    pub sources: [(&'static str, Report); 3],
}

pub struct Analysis {
    pub title: String,
    pub spec: Option<EngineSpec>,
    pub sound: Report,
    pub steady: Vec<Condition>,
}

impl Condition {
    pub fn run(spec: &EngineSpec, levels: Levels, name: &'static str, rpm: f64, throttle: f64) -> Condition {
        let Steady { torque_nm, boost_bar, exhaust, intake, mech, track } = steady(spec, levels, rpm, throttle);
        let sources = [("exhaust", exhaust), ("intake", intake), ("mech", mech)]
            .map(|(name, x)| (name, measure_channels(&x, Some(&track))));
        Condition { name, rpm, throttle, torque_nm, boost_bar, sources }
    }
}

pub fn conditions(spec: &EngineSpec) -> Vec<Condition> {
    let levels = Rig::new(spec).levels();
    let r = spec.redline;
    let list = [
        ("idle", spec.idle, 0.0),
        ("part 40%", r * 0.5, 0.4),
        ("full 30%", (r * 0.3).max(spec.idle * 1.2), 1.0),
        ("full 50%", r * 0.5, 1.0),
        ("full 70%", r * 0.7, 1.0),
        ("full 90%", r * 0.9, 1.0),
        ("overrun", r * 0.7, 0.0),
    ];
    std::thread::scope(|s| {
        let jobs: Vec<_> = list
            .into_iter()
            .map(|(name, rpm, throttle)| {
                s.spawn(move || {
                    crate::dsp::flush_denormals();
                    Condition::run(spec, levels, name, rpm, throttle)
                })
            })
            .collect();
        jobs.into_iter().map(|j| j.join().expect("measurement panicked")).collect()
    })
}

/// A number that may not exist.
fn maybe(x: f64, decimals: usize) -> String {
    if x.is_finite() { format!("{x:.decimals$}") } else { "-".into() }
}

fn tops(o: &Orders, count: usize) -> String {
    let show = |(order, db): &(f64, f64)| {
        // Halves for four-strokes, thirds for rotaries.
        let order = format!("{order:.2}");
        format!("{}:{db:.0}", order.trim_end_matches('0').trim_end_matches('.'))
    };
    o.dominant(count).iter().filter(|o| o.1 > -60.0).map(show).collect::<Vec<_>>().join(" ")
}

impl Analysis {
    fn find(&self, name: &str) -> Option<&Condition> {
        self.steady.iter().find(|c| c.name == name)
    }

    /// Where the numbers leave the range that real engines are in.
    pub fn notes(&self) -> Vec<String> {
        let s = &self.sound;
        let mut notes = Vec::new();
        let mut note = |bad: bool, text: String| {
            if bad {
                notes.push(text);
            }
        };
        note(s.bad > 0, format!("{} samples are not numbers", s.bad));
        note(s.clipped > 0, format!("{} samples are clipped", s.clipped));
        note(s.true_peak_db > 0.0, format!("true peak {:.1} dB: will distort when converted", s.true_peak_db));
        note(s.dc > 0.003, format!("DC offset {:.4}", s.dc));
        if !s.clicks.is_empty() {
            let at: Vec<String> =
                s.clicks.iter().take(6).map(|c| format!("{:.3} s ({:+.0} dB)", c.at, c.db)).collect();
            note(true, format!("{} clicks, at {}", s.clicks.len(), at.join(", ")));
        }
        let Some(spec) = &self.spec else { return notes };
        for c in &self.steady {
            let expected = expected_orders(spec, c.rpm);
            let exhaust = &c.sources[0].1;
            let Some(o) = &exhaust.orders else {
                note(true, format!("{}: too few cycles for order analysis", c.name));
                continue;
            };
            let on = o.share_on(&expected);
            note(o.hnr_db > 25.0, format!("{}: exhaust HNR {:.0} dB is sterile (want 10-25)", c.name, o.hnr_db));
            note(o.hnr_db < 8.0, format!("{}: exhaust HNR {:.0} dB is mostly noise (want 10-25)", c.name, o.hnr_db));
            note(on < 0.6, format!("{}: only {:.0} % of the order energy fits the firing pattern", c.name, on * 100.0));
            for (source, r) in &c.sources {
                if let Some((hz, level)) = r.orders.as_ref().and_then(|o| o.stray) {
                    note(level > -30.0, format!("{}: {source} has a {hz:.0} Hz tone on no order ({level:.0} dB)", c.name));
                }
                let n = r.clicks.len();
                note(n > 0, format!("{}: {n} clicks in the {source} source", c.name));
            }
        }
        if let (Some(full), Some(off)) = (self.find("full 70%"), self.find("overrun")) {
            let drop = full.sources[0].1.rms_db - off.sources[0].1.rms_db;
            note(!(10.0..=20.0).contains(&drop), format!("overrun is {drop:.0} dB below full load (want 10-20)"));
        }
        if let Some(c) = self.find("full 90%") {
            let share = c.sources[0].1.bands[3];
            note(share < 0.003, format!("full 90%: only {:.2} % of the exhaust is at 2-6 kHz: dull", share * 100.0));
        }
        let best = self.steady.iter().map(|c| c.torque_nm).fold(f64::MIN, f64::max);
        let off = best / spec.torque_nm - 1.0;
        note(off.abs() > 0.2, format!("best torque {best:.0} Nm is {:+.0} % off the {} Nm asked for", off * 100.0, spec.torque_nm));
        notes
    }

    pub fn print(&self) {
        let s = &self.sound;
        say!("{}", self.title);
        say!(
            "  level      {:.1} LUFS, RMS {:.1} dBFS, peak {:.1} dBFS ({:.1} true), crest {:.1} dB",
            s.lufs, s.rms_db, s.peak_db, s.true_peak_db, s.crest_db
        );
        say!("  faults     DC {:.4}, {} clipped, {} NaN, {} clicks; {:.1} steep fronts/s", s.dc, s.clipped, s.bad, s.clicks.len(), s.fronts);
        say!(
            "  colour     centroid {:.0} Hz ({:.0} Hz A-weighted), tilt {:.1} dB/oct, sharpness {:.2}, roughness {:.2}",
            s.centroid_hz, s.brightness_hz, s.tilt_db_oct, s.sharpness, s.roughness
        );
        let bands: Vec<String> =
            BANDS.iter().zip(s.bands).map(|((lo, hi), b)| format!("{lo:.0}-{hi:.0}: {:.1}%", b * 100.0)).collect();
        say!("  bands Hz   {}", bands.join("  "));
        if let Some(o) = &s.orders {
            let [a, b, c] = o.hnr_bands.map(|h| maybe(h, 0));
            say!("  orders     {}", tops(o, 8));
            say!(
                "  HNR        {:.1} dB (<500 Hz {a}, 500-2k {b}, >2k {c}), cycle repetition {:.3} ({} above 500 Hz)",
                o.hnr_db, o.repeat, maybe(o.repeat_high, 3)
            );
        }
        if !self.steady.is_empty() {
            self.print_conditions();
        }
        let notes = self.notes();
        if !notes.is_empty() {
            say!("\nWORTH A LOOK");
            notes.iter().for_each(|n| say!("  - {n}"));
        }
    }

    fn print_conditions(&self) {
        if let Some(spec) = &self.spec {
            let e = expected_orders(spec, 0.7 * spec.redline);
            let expect: Vec<String> = e
                .iter()
                .enumerate()
                .filter(|(_, e)| **e >= PRESENT)
                .take(8)
                .map(|(i, e)| format!("{:.1} ({:.0}%)", (i + 1) as f64 * 360.0 / spec.cycle.degrees(), e * 100.0))
                .collect();
            say!("\nSTEADY RUNNING (bare sources; 0 dB = that source at full throttle, 70 % of the redline)");
            say!("  Asked for {} Nm. Firing order {}; the firing pattern predicts {}", spec.torque_nm, firing_order(spec), expect.join(", "));
        }
        say!(
            "  {:<9} {:>5} {:>6} {:<7} {:>6} {:>5} {:>12} {:>5} {:>5} {:>6} {:>6} {:>5} {:>5} {:>5}  loudest orders:dB",
            "", "rpm", "Nm", "source", "dB", "HNR", "lo/mid/hi", "rep", "rep+", "centr", "A-ctr", "tilt", "crest", "rough"
        );
        for c in &self.steady {
            for (i, (source, r)) in c.sources.iter().enumerate() {
                let lead = if i == 0 {
                    format!("{:<9} {:>5.0} {:>6.0}", c.name, c.rpm, c.torque_nm)
                } else {
                    " ".repeat(22)
                };
                let o = r.orders.as_ref();
                let hnr = o.map_or("-".into(), |o| format!("{:.0}", o.hnr_db));
                let split = o.map_or("-".into(), |o| o.hnr_bands.map(|h| maybe(h, 0)).join("/"));
                let rep = |f: fn(&Orders) -> f64| o.map_or("-".into(), |o| maybe(f(o), 2));
                say!(
                    "  {lead} {source:<7} {:>6.1} {hnr:>5} {split:>12} {:>5} {:>5} {:>6.0} {:>6.0} {:>5.1} {:>5.0} {:>5.2}  {}",
                    r.rms_db,
                    rep(|o| o.repeat),
                    rep(|o| o.repeat_high),
                    r.centroid_hz,
                    r.brightness_hz,
                    r.tilt_db_oct,
                    r.crest_db,
                    r.roughness,
                    o.map_or(String::new(), |o| tops(o, 6))
                );
            }
        }
        say!("  rep = correlation of each cycle with the next (rep+: above 500 Hz). 1.00 is a sterile loop.");
    }

    pub fn json(&self) -> Json {
        let mut map = vec![("title", Json::Text(self.title.clone())), ("sound", measured(&self.sound))];
        if let Some(spec) = &self.spec {
            map.push(("id", Json::Text(spec.id.into())));
            map.push(("spec_torque_nm", Json::Num(spec.torque_nm)));
            map.push(("firing_order", Json::Num(firing_order(spec))));
            map.push(("expected_orders", numbers(&expected_orders(spec, 0.7 * spec.redline))));
        }
        let steady = self.steady.iter().map(|c| {
            let mut m = vec![
                ("name", Json::Text(c.name.into())),
                ("rpm", Json::Num(c.rpm)),
                ("throttle", Json::Num(c.throttle)),
                ("torque_nm", Json::Num(c.torque_nm)),
                ("boost_bar", Json::Num(c.boost_bar)),
            ];
            m.extend(c.sources.iter().map(|(n, r)| (*n, measured(r))));
            Json::Map(m)
        });
        map.push(("steady", Json::List(steady.collect())));
        map.push(("notes", Json::List(self.notes().into_iter().map(Json::Text).collect())));
        Json::Map(map)
    }
}

fn numbers(v: &[f64]) -> Json {
    Json::List(v.iter().map(|x| Json::Num(*x)).collect())
}

fn measured(r: &Report) -> Json {
    let clicks = r.clicks.iter().map(|c| Json::Map(vec![("at_s", Json::Num(c.at)), ("db", Json::Num(c.db))]));
    let mut map = vec![
        ("seconds", Json::Num(r.seconds)),
        ("lufs", Json::Num(r.lufs)),
        ("rms_db", Json::Num(r.rms_db)),
        ("peak_db", Json::Num(r.peak_db)),
        ("true_peak_db", Json::Num(r.true_peak_db)),
        ("crest_db", Json::Num(r.crest_db)),
        ("dc", Json::Num(r.dc)),
        ("clipped", Json::Num(r.clipped as f64)),
        ("nan", Json::Num(r.bad as f64)),
        ("clicks", Json::List(clicks.collect())),
        ("steep_fronts_per_s", Json::Num(r.fronts)),
        ("centroid_hz", Json::Num(r.centroid_hz)),
        ("brightness_hz", Json::Num(r.brightness_hz)),
        ("tilt_db_oct", Json::Num(r.tilt_db_oct)),
        ("bands", numbers(&r.bands)),
        ("sharpness", Json::Num(r.sharpness)),
        ("roughness", Json::Num(r.roughness)),
    ];
    if let Some(o) = &r.orders {
        let orders = o.dominant(12).into_iter().map(|(n, db)| numbers(&[n, db]));
        map.extend([
            ("hnr_db", Json::Num(o.hnr_db)),
            ("hnr_bands", numbers(&o.hnr_bands)),
            ("repeat", Json::Num(o.repeat)),
            ("repeat_high", Json::Num(o.repeat_high)),
            ("order_windows", Json::Num(o.windows as f64)),
            ("stray", o.stray.map_or(Json::Null, |(hz, db)| numbers(&[hz, db]))),
            ("dominant_orders", Json::List(orders.collect())),
            ("order_step", Json::Num(o.step)),
            ("order_db", numbers(&o.power.iter().map(|p| db(*p)).collect::<Vec<_>>())),
        ]);
    }
    Json::Map(map)
}

pub enum Json {
    Null,
    Num(f64),
    Text(String),
    List(Vec<Json>),
    Map(Vec<(&'static str, Json)>),
}

impl fmt::Display for Json {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        match self {
            Json::Num(x) if x.is_finite() => write!(f, "{}", (x * 1e4).round() / 1e4),
            Json::Null | Json::Num(_) => f.write_str("null"),
            Json::Text(s) => {
                f.write_str("\"")?;
                for c in s.chars() {
                    match c {
                        '"' | '\\' => write!(f, "\\{c}")?,
                        c if (c as u32) < 32 => write!(f, "\\u{:04x}", c as u32)?,
                        c => write!(f, "{c}")?,
                    }
                }
                f.write_str("\"")
            }
            Json::List(v) => {
                f.write_str("[")?;
                for (i, x) in v.iter().enumerate() {
                    write!(f, "{}{x}", if i > 0 { "," } else { "" })?;
                }
                f.write_str("]")
            }
            Json::Map(v) => {
                f.write_str("{")?;
                for (i, (k, x)) in v.iter().enumerate() {
                    write!(f, "{}\"{k}\":{x}", if i > 0 { "," } else { "" })?;
                }
                f.write_str("}")
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn json_is_well_formed() {
        let j = Json::Map(vec![
            ("a", numbers(&[1.0, -0.5, f64::NAN])),
            ("b", Json::Text("x\"\\\n".into())),
            ("c", Json::Null),
        ]);
        assert_eq!(j.to_string(), r#"{"a":[1,-0.5,null],"b":"x\"\\\u000a","c":null}"#);
    }
}
