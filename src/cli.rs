//! The command line.

mod capture;
mod report;
mod selftest;

use crate::analysis::{firing_order, measure, resample, spectrogram, write_png};
use crate::analysis::{Report, Track};
use crate::catalog;
use crate::dsp::flush_denormals;
use crate::spec::{EngineSpec, Load};
use crate::types::Mic;
use crate::wav::{self, WavWriter};
use crate::ui;
use capture::{Script, Take, perform};
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::Instant;

/// `println!` that does not panic when the reader (`| head`) has gone away.
macro_rules! say {
    ($($arg:tt)*) => {{
        use std::io::Write;
        let _ = writeln!(std::io::stdout(), $($arg)*);
    }};
}
use say;

const HELP: &str = "\
REDLINE - physically simulated engine sounds

USAGE
  redline                          open the window
  redline drive [ENGINE]           open the window with this engine
  redline list                     every engine
  redline render ENGINE [OUT.wav]  write a WAV file
  redline render-all DIR           one WAV file per engine
  redline analyse ENGINE|FILE.wav  measure the sound (engine: also a table of steady conditions)
  redline test [ENGINE]            self-test of one or every engine; exit code 1 if anything fails
  redline bench [ENGINE]           how many times faster than real time
  redline screenshot ENGINE OUT.png  draw the dashboard without a window

ENGINE is an id, a number from `list`, or the start of a name if only one engine matches.

OPTIONS
  --script NAME   what to play (render, render-all, analyse). Default show
                    show    the autopilot: start, idle, revs, a drive
                    idle    idling
                    sweep   on the dyno: slowly up at full throttle, down with it closed
                    pull    full throttle through the gears
                    rev     blips and the limiter, in neutral
  --seconds N     length. The default depends on the script
  --mic NAME      outside (default), bay, cabin or trackside
  --png OUT.png   analyse: also draw a spectrogram
  --json          analyse: machine-readable
  --rpm N         analyse a file: its constant four-stroke engine speed, for order analysis
  --size WxH      screenshot: default 1280x800
  -h, --help      this text
  -V, --version

EXIT CODES
  0 success, 1 failure, 2 wrong usage";

/// What to tell the user, and with which exit code.
#[derive(Debug)]
enum Fail {
    Usage(String),
    Run(String),
    /// Everything has been said already.
    Quiet,
}

impl From<std::io::Error> for Fail {
    fn from(e: std::io::Error) -> Fail {
        Fail::Run(e.to_string())
    }
}
fn usage<T>(text: impl Into<String>) -> Result<T, Fail> {
    Err(Fail::Usage(text.into()))
}

pub fn main() -> ExitCode {
    let words: Vec<String> = std::env::args_os().skip(1).map(|a| a.to_string_lossy().into_owned()).collect();
    match run(&words) {
        Ok(()) => ExitCode::SUCCESS,
        Err(Fail::Quiet) => ExitCode::from(1),
        Err(Fail::Run(e)) => {
            eprintln!("redline: {e}");
            ExitCode::from(1)
        }
        Err(Fail::Usage(e)) => {
            eprintln!("redline: {e}\nTry `redline --help`.");
            ExitCode::from(2)
        }
    }
}

fn run(words: &[String]) -> Result<(), Fail> {
    let args = Args::parse(words)?;
    if args.has("help") {
        say!("{HELP}");
        return Ok(());
    }
    if args.has("version") {
        say!("redline {}", env!("CARGO_PKG_VERSION"));
        return Ok(());
    }
    let (command, rest) = match args.words.split_first() {
        Some((c, rest)) => (c.as_str(), rest),
        None => ("drive", &[][..]),
    };
    // (options it understands, most positional arguments)
    let (options, most): (&[&str], usize) = match command {
        "drive" => (&[], 1),
        "list" => (&[], 0),
        "render" => (&["script", "seconds", "mic"], 2),
        "render-all" => (&["script", "seconds", "mic"], 1),
        "analyse" | "analyze" => (&["script", "seconds", "mic", "png", "json", "rpm"], 1),
        "test" | "bench" => (&[], 1),
        "screenshot" => (&["size", "seconds"], 2),
        "help" => {
            say!("{HELP}");
            return Ok(());
        }
        other => return usage(format!("there is no command `{other}`")),
    };
    args.only(command, options, most)?;
    let need = |i: usize, what: &str| {
        rest.get(i).map(String::as_str).ok_or_else(|| Fail::Usage(format!("`{command}` needs {what}")))
    };
    flush_denormals();
    match command {
        "drive" => {
            let engines = catalog::all();
            let id = rest.first().map(|w| find(&engines, w)).transpose()?.map(|i| engines[i].id);
            crate::platform::hide_own_console();
            ui::app::run(id).map_err(Fail::Run)
        }
        "list" => {
            list(&catalog::all());
            Ok(())
        }
        "render" => {
            let spec = pick(need(0, "an engine")?)?;
            let play = Play::from(&args)?;
            let name = format!("{}-{}.wav", spec.id, play.script.name());
            let path = PathBuf::from(rest.get(1).unwrap_or(&name));
            let began = Instant::now();
            let r = play.render(&spec, &path)?;
            let speed = r.seconds / began.elapsed().as_secs_f64();
            say!("{}: {}", path.display(), summary(&r));
            say!("{:.1} s of {} in {:.1} s ({speed:.1}x real time)", r.seconds, spec.name, r.seconds / speed);
            Ok(())
        }
        "render-all" => {
            let dir = PathBuf::from(need(0, "a directory")?);
            let play = Play::from(&args)?;
            std::fs::create_dir_all(&dir)?;
            let results = parallel(&catalog::all(), |spec| {
                let path = dir.join(format!("{}.wav", spec.id));
                play.render(spec, &path).map(|r| say!("{:<24} {}", spec.id, summary(&r)))
            });
            results.into_iter().collect()
        }
        "analyse" | "analyze" => analyse(need(0, "an engine or a WAV file")?, &args),
        "test" => {
            let engines = chosen(rest)?;
            if selftest::run(&engines) { Ok(()) } else { Err(Fail::Quiet) }
        }
        "bench" => {
            bench(&chosen(rest)?);
            Ok(())
        }
        _ => {
            let spec = pick(need(0, "an engine")?)?;
            let out = Path::new(need(1, "an output file")?);
            let (w, h) = match args.get("size") {
                None => (1280, 800),
                Some(s) => s
                    .split_once(['x', 'X'])
                    .and_then(|(w, h)| Some((w.parse().ok()?, h.parse().ok()?)))
                    .filter(|(w, h)| (320..=7680).contains(w) && (240..=4320).contains(h))
                    .ok_or_else(|| Fail::Usage(format!("`{s}` is not a size like 1280x800")))?,
            };
            let c = ui::app::screenshot(Some(spec.id), w, h, args.seconds()?.unwrap_or(6.0)).map_err(Fail::Run)?;
            write_png(out, c.width(), c.height(), c.pixels())?;
            say!("{}: {} x {}", out.display(), c.width(), c.height());
            Ok(())
        }
    }
}

// ---------------------------------------------------------------------------------------------
// Arguments

const VALUED: [&str; 6] = ["script", "seconds", "mic", "png", "rpm", "size"];
const FLAGS: [&str; 3] = ["json", "help", "version"];

struct Args {
    words: Vec<String>,
    options: Vec<(&'static str, String)>,
}

impl Args {
    fn parse(words: &[String]) -> Result<Args, Fail> {
        let mut args = Args { words: Vec::new(), options: Vec::new() };
        let mut it = words.iter();
        while let Some(w) = it.next() {
            let Some(name) = w.strip_prefix('-').filter(|n| !n.is_empty()) else {
                args.words.push(w.clone());
                continue;
            };
            let name = match name {
                "h" | "?" => "help",
                "V" => "version",
                n => n.strip_prefix('-').unwrap_or(n),
            };
            let (name, inline) = name.split_once('=').map_or((name, None), |(n, v)| (n, Some(v.to_string())));
            if let Some(n) = VALUED.iter().find(|n| **n == name) {
                match inline.or_else(|| it.next().cloned()) {
                    Some(v) => args.options.push((n, v)),
                    None => return usage(format!("--{n} needs a value")),
                }
            } else if let (Some(n), None) = (FLAGS.iter().find(|n| **n == name), &inline) {
                args.options.push((n, String::new()));
            } else {
                return usage(format!("there is no option `{w}`"));
            }
        }
        Ok(args)
    }
    fn get(&self, name: &str) -> Option<&str> {
        self.options.iter().rev().find(|o| o.0 == name).map(|o| o.1.as_str())
    }
    fn has(&self, name: &str) -> bool {
        self.get(name).is_some()
    }
    fn only(&self, command: &str, options: &[&str], most: usize) -> Result<(), Fail> {
        if let Some((n, _)) = self.options.iter().find(|o| !options.contains(&o.0)) {
            return usage(format!("`{command}` has no option --{n}"));
        }
        match self.words.get(most + 1) {
            Some(extra) => usage(format!("unexpected argument `{extra}`")),
            None => Ok(()),
        }
    }
    fn number(&self, name: &str, from: f64, to: f64) -> Result<Option<f64>, Fail> {
        let Some(v) = self.get(name) else { return Ok(None) };
        match v.parse::<f64>() {
            Ok(x) if (from..=to).contains(&x) => Ok(Some(x)),
            _ => usage(format!("--{name} must be a number from {from} to {to}, not `{v}`")),
        }
    }
    fn seconds(&self) -> Result<Option<f64>, Fail> {
        self.number("seconds", 0.1, 7200.0)
    }
}

/// Position of the engine meant by an id, a number from the list, or a unique beginning of either name.
fn find(engines: &[EngineSpec], word: &str) -> Result<usize, Fail> {
    let word = word.to_lowercase();
    if let Some(i) = engines.iter().position(|e| e.id == word) {
        return Ok(i);
    }
    if let Ok(n) = word.parse::<usize>() {
        return match n {
            1.. if n <= engines.len() => Ok(n - 1),
            _ => usage(format!("engines are numbered 1 to {}", engines.len())),
        };
    }
    let matching = |test: &dyn Fn(&str) -> bool| -> Vec<usize> {
        let hit = |e: &EngineSpec| test(e.id) || test(&e.name.to_lowercase());
        engines.iter().enumerate().filter(|(_, e)| hit(e)).map(|(i, _)| i).collect()
    };
    let mut hits = matching(&|s| s.starts_with(&word));
    if hits.is_empty() {
        hits = matching(&|s| s.contains(&word));
    }
    match hits[..] {
        [i] => Ok(i),
        [] => usage(format!("no engine is called `{word}`; see `redline list`")),
        _ => {
            let ids: Vec<&str> = hits.iter().map(|i| engines[*i].id).collect();
            usage(format!("`{word}` could be {}", ids.join(", ")))
        }
    }
}

fn pick(word: &str) -> Result<EngineSpec, Fail> {
    let mut engines = catalog::all();
    let i = find(&engines, word)?;
    Ok(engines.swap_remove(i))
}

/// One engine if named, otherwise all.
fn chosen(rest: &[String]) -> Result<Vec<EngineSpec>, Fail> {
    match rest.first() {
        Some(w) => Ok(vec![pick(w)?]),
        None => Ok(catalog::all()),
    }
}

/// `--script`, `--seconds` and `--mic`.
struct Play {
    script: Script,
    seconds: f64,
    mic: Mic,
}

impl Play {
    fn from(args: &Args) -> Result<Play, Fail> {
        let script = match args.get("script") {
            None => Script::Show,
            Some(s) => Script::ALL
                .into_iter()
                .find(|x| x.name() == s)
                .ok_or_else(|| Fail::Usage(format!("`{s}` is not one of show, idle, sweep, pull, rev")))?,
        };
        let mic = match args.get("mic").unwrap_or("outside") {
            "outside" => Mic::Outside,
            "bay" => Mic::EngineBay,
            "cabin" => Mic::Cabin,
            "trackside" => Mic::Trackside,
            m => return usage(format!("`{m}` is not one of outside, bay, cabin, trackside")),
        };
        Ok(Play { script, mic, seconds: args.seconds()?.unwrap_or(script.seconds()) })
    }
    fn record(&self, spec: &EngineSpec) -> Take {
        let mut take = Take::new(spec);
        perform(spec, self.mic, self.script, self.seconds, |f, t| take.push(f, t));
        take
    }
    fn render(&self, spec: &EngineSpec, path: &Path) -> Result<Report, Fail> {
        let fail = |e| Fail::Run(format!("{}: {e}", path.display()));
        // Before the long part, so that a bad path fails at once.
        let mut wav = WavWriter::create(path).map_err(fail)?;
        let take = self.record(spec);
        wav.write(&take.frames).and_then(|()| wav.finish()).map_err(fail)?;
        Ok(measure(&take.frames, None))
    }
}

// ---------------------------------------------------------------------------------------------
// Commands

fn list(engines: &[EngineSpec]) {
    let wide = |f: fn(&EngineSpec) -> usize| engines.iter().map(f).max().unwrap_or(0);
    let (id, name) = (wide(|e| e.id.len()), wide(|e| e.name.chars().count()));
    let mut family = None;
    for (i, e) in engines.iter().enumerate() {
        if family.replace(e.family) != Some(e.family) {
            say!("{}{:?}", if i > 0 { "\n" } else { "" }, e.family);
        }
        say!("{:>4}  {:<id$}  {:<name$}  {:>6.0} rpm  {}", i + 1, e.id, e.name, e.redline, e.blurb);
    }
}

fn summary(r: &Report) -> String {
    let mut s = format!(
        "{:.1} LUFS, peak {:.1} dBTP, crest {:.0} dB, centroid {:.0} Hz",
        r.lufs, r.true_peak_db, r.crest_db, r.centroid_hz
    );
    for (n, what) in [(r.clipped, "clipped samples"), (r.bad, "NaN samples"), (r.clicks.len(), "clicks")] {
        if n > 0 {
            s += &format!(", {n} {what}");
        }
    }
    s
}

fn analyse(what: &str, args: &Args) -> Result<(), Fail> {
    let path = Path::new(what);
    let is_file = path.extension().is_some_and(|e| e.eq_ignore_ascii_case("wav")) || path.is_file();
    let play = Play::from(args)?;
    let rpm = args.number("rpm", 60.0, 30_000.0)?;
    let (result, frames, track) = if is_file {
        if args.has("script") || args.has("seconds") || args.has("mic") {
            return usage("--script, --seconds and --mic are for engines, not files");
        }
        let w = wav::read(path).map_err(|e| Fail::Run(format!("{what}: {e}")))?;
        if w.frames.is_empty() {
            return Err(Fail::Run(format!("{what}: the file holds no sound")));
        }
        let title = path.file_name().map_or(what.into(), |n| n.to_string_lossy().into_owned());
        let frames = resample(w.frames, w.rate);
        let track = rpm.map(|r| Track::constant(r, frames.len(), 720.0));
        let mut sound = measure(&frames, track.as_ref());
        if w.channels == 1 {
            // It was measured as two equal channels, which BS.1770 adds up.
            sound.lufs -= 3.01;
        }
        (report::Analysis { title, spec: None, sound, steady: Vec::new() }, frames, track)
    } else {
        if rpm.is_some() {
            return usage("--rpm is for files; an engine's speed is known");
        }
        let spec = pick(what)?;
        let take = play.record(&spec);
        let title = format!("{} - {} - {} S - {}", spec.name, play.script.name(), play.seconds, play.mic.name());
        let sound = measure(&take.frames, Some(&take.track));
        let steady = report::conditions(&spec);
        (report::Analysis { title, spec: Some(spec), sound, steady }, take.frames, Some(take.track))
    };
    if args.has("json") {
        say!("{}", result.json());
    } else {
        result.print();
    }
    if let Some(png) = args.get("png") {
        let firing = result.spec.as_ref().map(firing_order);
        let save = spectrogram(&result.title, &frames, track.as_ref(), firing).save(Path::new(png));
        save.map_err(|e| Fail::Run(format!("{png}: {e}")))?;
        if !args.has("json") {
            say!("\nSpectrogram: {png}");
        }
    }
    Ok(())
}

/// One at a time, because that is how the engine runs on the audio thread.
fn bench(engines: &[EngineSpec]) {
    say!("{:<24} {:>5} {:>5} {:>9} {:>10}", "engine", "cyl", "pipes", "build ms", "x realtime");
    let mut slowest: Option<(f64, &str)> = None;
    for e in engines {
        let (build, speed) = capture::speed(e);
        say!(
            "{:<24} {:>5} {:>5} {:>9.0} {:>10.1}",
            e.id,
            e.cylinders.len(),
            e.exhaust.pipes.len(),
            build * 1e3,
            speed
        );
        if slowest.is_none_or(|(s, _)| speed < s) {
            slowest = Some((speed, e.id));
        }
    }
    if let Some((s, id)) = slowest.filter(|_| engines.len() > 1) {
        say!("\nSlowest: {id} at {s:.1}x real time");
    }
}

/// Runs `f` for every engine on all cores; the results keep the order of the list.
fn parallel<R: Send>(engines: &[EngineSpec], f: impl Fn(&EngineSpec) -> R + Sync) -> Vec<R> {
    let workers = std::thread::available_parallelism().map_or(4, |n| n.get()).min(engines.len());
    let next = AtomicUsize::new(0);
    let mut results: Vec<(usize, R)> = std::thread::scope(|scope| {
        let handles: Vec<_> = (0..workers)
            .map(|_| {
                scope.spawn(|| {
                    let mut done = Vec::new();
                    while let i = next.fetch_add(1, Ordering::Relaxed)
                        && let Some(e) = engines.get(i)
                    {
                        // Named after the engine, so that a panic says which one it was.
                        let named = std::thread::Builder::new().name(e.id.into());
                        let run = named.spawn_scoped(scope, || {
                            flush_denormals();
                            f(e)
                        });
                        done.push((i, run.expect("cannot start a thread").join().expect("engine thread panicked")));
                    }
                    done
                })
            })
            .collect();
        handles.into_iter().flat_map(|h| h.join().expect("worker panicked")).collect()
    });
    results.sort_by_key(|r| r.0);
    results.into_iter().map(|r| r.1).collect()
}

/// Propellers take power as they turn, so those engines cannot rev freely.
fn has_propeller(spec: &EngineSpec) -> bool {
    matches!(spec.load, Load::Propeller { .. })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn args(line: &str) -> Result<Args, Fail> {
        Args::parse(&line.split_whitespace().map(String::from).collect::<Vec<_>>())
    }
    fn code(line: &str) -> u8 {
        let words: Vec<String> = line.split_whitespace().map(String::from).collect();
        match run(&words) {
            Ok(()) => 0,
            Err(Fail::Usage(_)) => 2,
            Err(_) => 1,
        }
    }

    #[test]
    fn options_in_any_place_and_form() {
        let a = args("render v8 --seconds 5 --mic=cabin out.wav --json").unwrap();
        assert_eq!(a.words, ["render", "v8", "out.wav"]);
        assert_eq!((a.get("seconds"), a.get("mic"), a.has("json")), (Some("5"), Some("cabin"), true));
        assert!(args("render --seconds").is_err() && args("render --colour red").is_err());
        assert!(args("list --json=yes").is_err());
    }

    #[test]
    fn wrong_usage_is_code_2() {
        for line in [
            "fly",
            "render",
            "render no-such-engine",
            "render 1 --seconds soon",
            "render 1 --seconds NaN",
            "render 1 --script dance",
            "render 1 --mic moon",
            "list extra",
            "list --json",
            "analyse 99999",
            "analyse 1 --rpm 3000",
            "screenshot 1 x.png --size huge",
        ] {
            assert_eq!(code(line), 2, "{line}");
        }
        assert_eq!(code("analyse missing.wav"), 1);
        assert_eq!(code("--help"), 0);
    }

    #[test]
    fn engines_are_found_by_id_number_and_prefix() {
        let mk = |id, name| EngineSpec { id, name, ..Default::default() };
        let e = [mk("flat-six", "Flat Six"), mk("flat-twin", "Boxer"), mk("v8", "Muscle V8"), mk("v8-race", "GT")];
        assert_eq!(find(&e, "v8").unwrap(), 2, "exact beats prefix");
        assert_eq!(find(&e, "4").unwrap(), 3);
        assert_eq!(find(&e, "FLAT-S").unwrap(), 0);
        assert_eq!(find(&e, "box").unwrap(), 1);
        assert_eq!(find(&e, "race").unwrap(), 3);
        assert!(find(&e, "flat").is_err() && find(&e, "0").is_err() && find(&e, "5").is_err());
    }

    #[test]
    fn parallel_keeps_order() {
        let e: Vec<EngineSpec> = (0..50).map(|i| EngineSpec { idle: i as f64, ..Default::default() }).collect();
        assert_eq!(parallel(&e, |s| s.idle as i32), (0..50).collect::<Vec<_>>());
    }
}
