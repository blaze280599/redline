//! The project's ears: turns a signal, and optionally the crank angle that made it, into numbers.
//!
//! Engine measures work on whole working *cycles*. The signal is resampled so that every cycle has the
//! same number of samples, whatever the engine speed does; everything the engine repeats then falls
//! exactly on a whole multiple of the cycle rate, and whatever lies in between is noise, cycle-to-cycle
//! variation or a tone that has nothing to do with the crank.

mod fft;
mod image;

pub use fft::{RealFft, Sinc, hann};
pub use image::{Image, spectrogram, write_png};

use crate::RATE;
use crate::dsp::{Biquad, OnePole};
use crate::pipes::sound_speed;
use crate::spec::EngineSpec;
use std::f64::consts::PI;

const FS: f64 = RATE as f64;
/// Stands in for minus infinity, so that averages and tables stay finite.
pub const SILENCE_DB: f64 = -120.0;

/// Decibels of a power (mean square) ratio.
pub fn db(power: f64) -> f64 {
    if power > 1e-12 { 10.0 * power.log10() } else { SILENCE_DB }
}

// ---------------------------------------------------------------------------------------------
// Crank angle

/// Where the engine was in its working cycle at every sample.
#[derive(Clone, Debug)]
pub struct Track {
    /// Unwrapped, never decreasing.
    cycles: Vec<f64>,
    pub rpm: Vec<f32>,
    cycle_deg: f64,
    theta: Option<f64>,
}

impl Track {
    pub fn new(cycle_deg: f64) -> Track {
        Track { cycles: Vec::new(), rpm: Vec::new(), cycle_deg, theta: None }
    }
    pub fn constant(rpm: f64, samples: usize, cycle_deg: f64) -> Track {
        let mut t = Track::new(cycle_deg);
        (0..samples).for_each(|_| t.push_rpm(rpm));
        t
    }
    fn advance(&mut self, deg: f64, rpm: f64) {
        let last = self.cycles.last().copied().unwrap_or(0.0);
        self.cycles.push(last + deg.max(0.0) / self.cycle_deg);
        self.rpm.push(rpm as f32);
    }
    /// One sample later the shaft is at `theta` degrees of its cycle. Exact, so preferred.
    pub fn push_theta(&mut self, theta: f64, rpm: f64) {
        let moved = (theta - self.theta.unwrap_or(theta)).rem_euclid(self.cycle_deg);
        self.theta = Some(theta);
        // More than half a cycle in one sample is an engine rocking backwards as it stops.
        self.advance(if moved > self.cycle_deg * 0.5 { 0.0 } else { moved }, rpm);
    }
    /// The same when only the speed is known.
    pub fn push_rpm(&mut self, rpm: f64) {
        self.advance(rpm * 6.0 / FS, rpm);
    }
    pub fn len(&self) -> usize {
        self.cycles.len()
    }
    pub fn is_empty(&self) -> bool {
        self.cycles.is_empty()
    }
    /// Crank order of the `k`-th multiple of the cycle rate: k/2 for a four-stroke.
    pub fn order(&self, k: usize) -> f64 {
        k as f64 * 360.0 / self.cycle_deg
    }
    /// Sample position at which `cycle` is reached, searching from sample `from`.
    fn find(&self, cycle: f64, from: usize) -> (f64, usize) {
        let mut i = from;
        while i + 2 < self.cycles.len() && self.cycles[i + 1] < cycle {
            i += 1;
        }
        let (a, b) = (self.cycles[i], self.cycles[(i + 1).min(self.cycles.len() - 1)]);
        (i as f64 + if b > a { ((cycle - a) / (b - a)).clamp(0.0, 1.0) } else { 0.0 }, i)
    }
    /// Mean speed of each complete working cycle between two samples: free of the ripple within a cycle.
    pub fn cycle_rpm(&self, from: usize, to: usize) -> Vec<f64> {
        let to = to.min(self.len());
        if from + 2 > to {
            return Vec::new();
        }
        let (first, last) = (self.cycles[from].ceil() as i64, self.cycles[to - 1].floor() as i64);
        let mut at = from;
        let crossings: Vec<f64> = (first..=last)
            .map(|c| {
                let (pos, i) = self.find(c as f64, at);
                at = i;
                pos
            })
            .collect();
        crossings.windows(2).map(|w| self.cycle_deg / 6.0 * FS / (w[1] - w[0]).max(1.0)).collect()
    }
}

// ---------------------------------------------------------------------------------------------
// Engine orders

/// Everything that depends on knowing the crank angle.
#[derive(Clone, Debug)]
pub struct Orders {
    /// Mean square of each multiple of the cycle rate; `power[0]` is the first.
    pub power: Vec<f64>,
    /// Crank orders per entry: 0.5 for a four-stroke.
    pub step: f64,
    /// Energy that repeats every cycle versus everything else, 20 Hz - 20 kHz, dB.
    pub hnr_db: f64,
    /// The same below 500 Hz, 500-2000 Hz and above 2 kHz. NaN where there is next to no sound.
    pub hnr_bands: [f64; 3],
    /// Correlation of each cycle with the next. 1 = a sterile loop, 0 = noise.
    pub repeat: f64,
    /// The same above 500 Hz: the texture rather than the note. NaN if there is nothing.
    pub repeat_high: f64,
    /// Strongest steady tone that is not on an engine order: (Hz, dB relative to everything).
    /// Turbo and gear whine are legitimate; aliasing shows up here too.
    pub stray: Option<(f64, f64)>,
    /// Averaged windows. One or two make the numbers above rough.
    pub windows: usize,
}

const MAX_ORDER: f64 = 30.0;
/// From this relative amplitude on, an order counts as made by the firing pattern.
pub const PRESENT: f64 = 0.25;

impl Orders {
    /// (crank order, dB relative to the strongest), strongest first.
    pub fn dominant(&self, count: usize) -> Vec<(f64, f64)> {
        let mut v: Vec<(f64, f64)> =
            self.power.iter().enumerate().map(|(i, p)| ((i + 1) as f64 * self.step, *p)).collect();
        v.sort_by(|a, b| b.1.total_cmp(&a.1));
        let top = v.first().map_or(1.0, |t| t.1.max(1e-30));
        v.truncate(count);
        v.iter().map(|(o, p)| (*o, db(p / top))).collect()
    }
    /// Share of the order energy that sits where the firing pattern puts it.
    pub fn share_on(&self, expected: &[f64]) -> f64 {
        let on: f64 = self.power.iter().zip(expected).filter(|(_, e)| **e >= PRESENT).map(|(p, _)| p).sum();
        on / self.power.iter().sum::<f64>().max(1e-30)
    }
}

/// Order analysis of any number of channels, power-averaged so that they cannot cancel.
/// `None` when the engine did not complete enough cycles.
pub fn orders(channels: &[Vec<f64>], track: &Track) -> Option<Orders> {
    let n = channels.iter().map(Vec::len).min()?.min(track.len());
    let (first, last) = (track.cycles.first()?.ceil(), *track.cycles.get(n.checked_sub(1)?)?);
    // Cycles per window; also the number of frequency bins from one harmonic to the next.
    let span = if last - first >= 24.0 { 16usize } else { 8 };
    let harmonics = (MAX_ORDER / track.order(1)).round() as usize;
    let sinc = Sinc::new(1.0);
    let mut fft: Option<(RealFft, Vec<f64>)> = None;
    let mut bins = Vec::new();
    let (mut windows, mut hz_sum, mut at) = (0usize, 0.0, 0);
    let (mut tone, mut noise) = ([0.0; 3], [0.0; 3]);
    // Autocorrelation at a lag of one cycle, straight from the power spectrum. (low, high band)
    let (mut same, mut all) = ([0.0; 2], [0.0; 2]);
    let mut start = first;
    while start + span as f64 <= last {
        let from = start;
        start += span as f64 / 2.0;
        let (a, i) = track.find(from, at);
        let (b, _) = track.find(from + span as f64, i);
        at = i;
        let cycle_hz = span as f64 * FS / (b - a);
        if cycle_hz < 1.5 {
            continue; // stopped or stopping
        }
        // Finer than the original sampling even where the engine is slowest, so nothing aliases.
        let size = span * ((FS / cycle_hz * 1.2) as usize).next_power_of_two();
        if fft.as_ref().is_none_or(|(f, _)| f.len() != size) {
            fft = Some((RealFft::new(size), hann(size)));
        }
        let (fft, window) = fft.as_mut()?;
        let mut spectrum = vec![0.0; size / 2 + 1];
        for x in channels {
            let mut i = i;
            let resampled = (0..size).map(|k| {
                let (pos, near) = track.find(from + (k * span) as f64 / size as f64, i);
                i = near;
                sinc.at(x, pos)
            });
            fft.add_power(resampled, window, &mut spectrum);
        }
        // One-sided, Hann (mean square 3/8): the bins now add up to the mean square of the signal.
        let scale = 2.0 / (0.375 * (size as f64).powi(2) * channels.len() as f64);
        spectrum.iter_mut().for_each(|p| *p *= scale);

        let half = span as isize / 2;
        for k in 1.. {
            let (hz, mid) = (k as f64 * cycle_hz, k * span);
            if hz > 20_000.0 || mid + span > spectrum.len() {
                break;
            }
            if hz < 20.0 {
                continue;
            }
            let (mut near, mut between) = (0.0, 0.0);
            let high = usize::from(hz >= 500.0);
            for o in -half..half {
                let p = spectrum[(mid as isize + o) as usize];
                *(if o.abs() <= 2 { &mut near } else { &mut between }) += p;
                same[high] += p * (2.0 * PI * o as f64 / span as f64).cos();
                all[high] += p;
            }
            let density = between / (span - 5) as f64;
            let band = if hz < 500.0 { 0 } else { 1 + usize::from(hz >= 2000.0) };
            tone[band] += near - 5.0 * density;
            noise[band] += span as f64 * density;
        }
        if bins.len() < spectrum.len() {
            bins.resize(spectrum.len(), 0.0);
        }
        bins.iter_mut().zip(&spectrum).for_each(|(b, p)| *b += p);
        windows += 1;
        hz_sum += cycle_hz;
    }
    if windows == 0 {
        return None;
    }
    bins.iter_mut().for_each(|b| *b /= windows as f64);
    let ratio = |t: f64, n: f64| db(t.max(0.0) / n.max(1e-30)).clamp(-30.0, 80.0);
    // A perfectly periodic signal still leaks into the neighbouring bins of the window: undo that.
    let ideal = (1.0 + 0.5 * (2.0 * PI / span as f64).cos()) / 1.5;
    let repeat = |s: f64, a: f64| s / a.max(1e-30) / ideal;
    // 80 dB below everything else is this analysis' own noise, not the engine's.
    let audible = |x: f64, power: f64| if power > 1e-8 * (all[0] + all[1]) { x } else { f64::NAN };
    let bin_hz = hz_sum / windows as f64 / span as f64;
    Some(Orders {
        power: (1..=harmonics)
            .map(|k| bins.get(k * span - 1..=k * span + 1).map_or(0.0, |b| b.iter().sum()))
            .collect(),
        step: track.order(1),
        hnr_db: ratio(tone.iter().sum(), noise.iter().sum()),
        hnr_bands: [0, 1, 2].map(|i| audible(ratio(tone[i], noise[i]), tone[i] + noise[i])),
        repeat: repeat(same[0] + same[1], all[0] + all[1]),
        repeat_high: audible(repeat(same[1], all[1]), all[1]),
        stray: if windows >= 4 { stray_tone(&bins, span, bin_hz) } else { None },
        windows,
    })
}

/// Strongest line between the harmonics that stands at least 12 dB above its surroundings.
fn stray_tone(bins: &[f64], span: usize, bin_hz: f64) -> Option<(f64, f64)> {
    let total: f64 = bins.iter().sum();
    let mut best: Option<(usize, f64)> = None;
    let mut around = Vec::new();
    for cell in 1.. {
        let base = cell * span;
        let between = base + 3..base + span - 2;
        if between.end > bins.len() || base as f64 * bin_hz > 20_000.0 {
            break;
        }
        let Some(peak) = between.clone().max_by(|a, b| bins[*a].total_cmp(&bins[*b])) else { continue };
        around.clear();
        around.extend(between.filter(|i| i.abs_diff(peak) > 1).map(|i| bins[i]));
        around.sort_by(f64::total_cmp);
        let floor = around.get(around.len() / 2).copied().unwrap_or(0.0);
        let level = bins[peak - 1..=peak + 1].iter().sum::<f64>();
        if bins[peak] > 16.0 * floor && level > 1e-6 * total && best.is_none_or(|b| level > b.1) {
            best = Some((peak, level));
        }
    }
    best.map(|(i, p)| (i as f64 * bin_hz, db(p / total)))
}

/// Relative amplitude (0..1) of each multiple of the cycle rate, from the firing angles and the time each
/// pulse needs to reach the open air: unequal pipes shift the pulses apart, the more so at high `rpm`.
/// Cylinders are grouped by the tailpipe they are nearest to, because each pipe is heard by itself:
/// that is where the half-orders of a cross-plane V8 come from.
pub fn expected_orders(spec: &EngineSpec, rpm: f64) -> Vec<f64> {
    let cycle = spec.cycle.degrees();
    let ex = &spec.exhaust;
    // Travel time from every tip to every node, s, by relaxation: the graphs are tiny.
    let reach: Vec<Vec<f64>> = ex
        .tips
        .iter()
        .map(|t| {
            let mut d = vec![f64::INFINITY; ex.nodes];
            if let Some(d) = d.get_mut(t.node) {
                *d = 0.0;
            }
            for _ in 0..ex.nodes {
                for p in ex.pipes.iter().filter(|p| p.a.max(p.b) < ex.nodes) {
                    let time = p.len / sound_speed(p.temp);
                    d[p.a] = d[p.a].min(d[p.b] + time);
                    d[p.b] = d[p.b].min(d[p.a] + time);
                }
            }
            d
        })
        .collect();
    let nearest = |port: usize| {
        let far = |t: usize| reach[t].get(port).copied().unwrap_or(f64::INFINITY);
        (0..reach.len()).min_by(|a, b| far(*a).total_cmp(&far(*b))).unwrap_or(0)
    };
    let groups = reach.len().max(1);
    let mut fires = vec![Vec::new(); groups];
    for c in &spec.cylinders {
        let tip = nearest(c.port);
        let late = reach.get(tip).and_then(|d| d.get(c.port)).filter(|t| t.is_finite()).unwrap_or(&0.0);
        fires[tip].push(c.fire_deg + 6.0 * rpm * late);
    }
    let full: f64 = fires.iter().map(|g| (g.len() as f64).powi(2)).sum();
    (1..=(MAX_ORDER * cycle / 360.0).round() as usize)
        .map(|k| {
            let power: f64 = fires
                .iter()
                .map(|g| {
                    let (s, c) = g.iter().fold((0.0, 0.0), |(s, c), f| {
                        let (ds, dc) = (2.0 * PI * k as f64 * f / cycle).sin_cos();
                        (s + ds, c + dc)
                    });
                    s * s + c * c
                })
                .sum();
            (power / full.max(1.0)).sqrt()
        })
        .collect()
}

/// Combustion events per shaft turn: 4 for a four-stroke V8.
pub fn firing_order(spec: &EngineSpec) -> f64 {
    let mut at: Vec<f64> = spec.cylinders.iter().map(|c| c.fire_deg).collect();
    at.sort_by(f64::total_cmp);
    at.dedup_by(|a, b| (*a - *b).abs() < 5.0);
    at.len() as f64 * 360.0 / spec.cycle.degrees()
}

// ---------------------------------------------------------------------------------------------
// Spectrum

/// Averaged power spectral density.
#[derive(Clone, Debug)]
pub struct Spectrum {
    /// Mean square per hertz.
    pub psd: Vec<f64>,
    pub bin_hz: f64,
}

impl Spectrum {
    /// Welch's method: 8192-point Hann windows, half overlapped, power-averaged over the channels.
    pub fn welch(channels: &[Vec<f64>]) -> Spectrum {
        const N: usize = 8192;
        let mut fft = RealFft::new(N);
        let window = hann(N);
        let mut psd = vec![0.0; N / 2 + 1];
        let mut count = 0;
        for x in channels {
            // A shorter signal is padded with silence; its level is corrected below.
            for start in (0..).step_by(N / 2).take_while(|s| *s == 0 || s + N <= x.len()) {
                fft.add_power(x[start..].iter().copied(), &window, &mut psd);
                count += 1;
            }
        }
        let filled = channels.iter().map(|x| x.len().min(N)).max().unwrap_or(N).max(1) as f64 / N as f64;
        let scale = 2.0 / (0.375 * N as f64 * FS * count.max(1) as f64 * filled);
        psd.iter_mut().for_each(|p| *p *= scale);
        Spectrum { psd, bin_hz: FS / N as f64 }
    }

    fn hz(&self, from: f64, to: f64) -> impl Iterator<Item = (f64, f64)> {
        let first = (from / self.bin_hz).ceil() as usize;
        self.psd
            .iter()
            .enumerate()
            .skip(first)
            .map(|(i, p)| (i as f64 * self.bin_hz, p * self.bin_hz))
            .take_while(move |(f, _)| *f < to)
    }
    /// Mean square between two frequencies.
    pub fn band(&self, from: f64, to: f64) -> f64 {
        self.hz(from, to).map(|(_, p)| p).sum()
    }
    fn centre(&self, weight: impl Fn(f64) -> f64) -> f64 {
        let (sum, moment) = self.hz(20.0, 20_000.0).fold((0.0, 0.0), |(s, m), (f, p)| {
            let p = p * weight(f);
            (s + p, m + p * f)
        });
        if sum > 0.0 { moment / sum } else { 0.0 }
    }
    /// Power-weighted mean frequency.
    pub fn centroid(&self) -> f64 {
        self.centre(|_| 1.0)
    }
    /// The same after A-weighting: closer to how bright it sounds.
    pub fn brightness(&self) -> f64 {
        self.centre(a_weight)
    }
    /// Slope of the density in dB per octave, 100 Hz - 10 kHz. White noise 0, pink noise -3.
    pub fn tilt(&self) -> f64 {
        let points: Vec<(f64, f64)> = (0..20)
            .map(|i| {
                let f = 100.0 * 2f64.powf((i as f64 + 0.5) / 3.0);
                let (lo, hi) = (f * 2f64.powf(-1.0 / 6.0), f * 2f64.powf(1.0 / 6.0));
                (f.log2(), 10.0 * (self.band(lo, hi) / (hi - lo) + 1e-20).log10())
            })
            .collect();
        let n = points.len() as f64;
        let (mx, my) = points.iter().fold((0.0, 0.0), |(a, b), (x, y)| (a + x / n, b + y / n));
        let (num, den) = points
            .iter()
            .fold((0.0, 0.0), |(a, b), (x, y)| (a + (x - mx) * (y - my), b + (x - mx).powi(2)));
        num / den
    }
    /// Zwicker-style sharpness, 1.0 = narrow-band noise at 1 kHz. A proxy: the level is taken as
    /// 70 dB SPL whatever it is, and masking is two straight slopes.
    pub fn sharpness(&self) -> f64 {
        let bark = |f: f64| 13.0 * (0.00076 * f).atan() + 3.5 * (f / 7500.0).powi(2).atan();
        let mut level = [0.0; 24];
        for (f, p) in self.hz(20.0, 15_500.0) {
            level[(bark(f) as usize).min(23)] += p;
        }
        let total: f64 = level.iter().sum();
        if total <= 0.0 {
            return 0.0;
        }
        let level = level.map(|p| 70.0 + db(p / total));
        let (mut sum, mut moment) = (0.0, 0.0);
        for to in 0..24 {
            let excited = (0..24)
                .map(|from| {
                    let d = to as f64 - from as f64;
                    level[from] - if d > 0.0 { 10.0 * d } else { -27.0 * d }
                })
                .fold(0.0, f64::max);
            let loud = 10f64.powf(0.023 * excited) - 1.0;
            let z = to as f64 + 0.5;
            let g = if z > 15.8 { 0.15 * (0.42 * (z - 15.8)).exp() + 0.85 } else { 1.0 };
            sum += loud;
            moment += loud * g * z;
        }
        moment / sum.max(1e-9) * 0.1
    }
}

/// A-weighting as a power gain, 1 at 1 kHz.
fn a_weight(f: f64) -> f64 {
    let f2 = f * f;
    let r = 12194f64.powi(2) * f2 * f2
        / ((f2 + 20.6f64.powi(2))
            * ((f2 + 107.7f64.powi(2)) * (f2 + 737.9f64.powi(2))).sqrt()
            * (f2 + 12194f64.powi(2)));
    (r * 1.2589).powi(2)
}

// ---------------------------------------------------------------------------------------------
// Time domain

/// Integrated loudness, ITU-R BS.1770-4, LUFS.
pub fn loudness(channels: &[Vec<f64>]) -> f64 {
    // The standard's K-weighting at 48 kHz: a head-shelf, then a high-pass.
    const STAGES: [([f64; 3], [f64; 2]); 2] = [
        ([1.53512485958697, -2.69169618940638, 1.19839281085285], [-1.69065929318241, 0.73248077421585]),
        ([1.0, -2.0, 1.0], [-1.99004745483398, 0.99007225036621]),
    ];
    const HOP: usize = RATE as usize / 10;
    let len = channels.iter().map(Vec::len).max().unwrap_or(0);
    let mut hops = vec![0.0; len.div_ceil(HOP)];
    for x in channels {
        let mut z = [[0.0; 2]; 2];
        for (i, &s) in x.iter().enumerate() {
            let mut v = s;
            for ((b, a), z) in STAGES.iter().zip(&mut z) {
                let y = b[0] * v + z[0];
                z[0] = b[1] * v - a[0] * y + z[1];
                z[1] = b[2] * v - a[1] * y;
                v = y;
            }
            hops[i / HOP] += v * v / HOP as f64;
        }
    }
    let blocks: Vec<f64> = hops.windows(4).map(|w| w.iter().sum::<f64>() / 4.0).collect();
    let lufs = |power: f64| -0.691 + db(power);
    let gated = |gate: f64| {
        let (sum, n) = blocks
            .iter()
            .filter(|p| lufs(**p) > gate)
            .fold((0.0, 0), |(s, n), p| (s + p, n + 1));
        if n > 0 { lufs(sum / n as f64) } else { SILENCE_DB }
    };
    gated((gated(-70.0) - 10.0).max(-70.0))
}

/// Highest level between the samples too, by 4x interpolation around the loud ones.
pub fn true_peak(channels: &[Vec<f64>]) -> f64 {
    let sinc = Sinc::new(1.0);
    channels.iter().fold(0.0, |best: f64, x| {
        let peak = x.iter().fold(0f64, |m, v| m.max(v.abs()));
        x.windows(2).enumerate().fold(best.max(peak), |best, (i, w)| {
            if w[0].abs().max(w[1].abs()) < peak * 0.7 {
                return best;
            }
            [0.25, 0.5, 0.75].iter().fold(best, |b, f| b.max(sinc.at(x, i as f64 + f).abs()))
        })
    })
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Click {
    /// s
    pub at: f64,
    /// Estimated height of the jump, dB relative to the RMS around it.
    pub db: f64,
}

/// Discontinuities. The fourth difference all but ignores anything a pipe or a loudspeaker could
/// produce and passes what lies near the Nyquist frequency, where only a jump has energy. A jump is a
/// few samples standing alone there; a hissing exhaust pulse, however abrupt, has loud neighbours.
///
/// Returns the clicks, which are faults, and separately the number of steep fronts: jumps that have been
/// through an anti-aliasing filter or rise over two or three samples, as a steepened pressure wave does.
/// Those are the crackle of a loud exhaust; too many sound harsh.
pub fn clicks(x: &[f64]) -> (Vec<Click>, usize) {
    const NEAR: usize = 5;
    const FAR: usize = 48;
    const BLOCK: usize = 512;
    let d4: Vec<f64> = x
        .windows(5)
        .map(|w| w[0] - 4.0 * w[1] + 6.0 * w[2] - 4.0 * w[3] + w[4])
        .collect();
    let mut found: Vec<Click> = Vec::new();
    let mut ring = Vec::with_capacity(2 * FAR);
    let mut fronts = 0;
    let mut last = [None::<usize>; 2];
    for (b, block) in d4.chunks(BLOCK).enumerate() {
        let start = b * BLOCK;
        let around = &x[start.saturating_sub(BLOCK)..(start + 2 * BLOCK).min(x.len())];
        let rms = (around.iter().map(|v| v * v).sum::<f64>() / around.len() as f64).sqrt();
        for (i, d) in block.iter().enumerate() {
            let (at, d) = (start + i, d.abs());
            // A step of height h gives 3h, a single wrong sample 6h.
            let jump = d / 3.0;
            if jump < 0.03 * rms || jump < 1e-4 {
                continue;
            }
            ring.clear();
            ring.extend(d4[at.saturating_sub(FAR)..at.saturating_sub(NEAR)].iter().map(|d| d.abs()));
            ring.extend(d4[(at + NEAR + 1).min(d4.len())..(at + FAR + 1).min(d4.len())].iter().map(|d| d.abs()));
            // Not the maximum: a drop-out is two jumps close together, and neither must hide the other.
            let rank = ring.len() * 9 / 10;
            let usual = if ring.is_empty() { 0.0 } else { *ring.select_nth_unstable_by(rank, f64::total_cmp).1 };
            if d <= 6.0 * usual {
                continue;
            }
            let sudden = one_jump(&d4[at.saturating_sub(6)..(at + 7).min(d4.len())]) > 0.92;
            let again = last[usize::from(sudden)].replace(at).is_some_and(|l| at - l < 96);
            if !sudden {
                fronts += usize::from(!again);
                continue;
            }
            let click = Click { at: (at + 2) as f64 / FS, db: 2.0 * db(jump / rms.max(1e-9)) };
            match found.last_mut() {
                Some(prev) if again && prev.db >= click.db => {}
                Some(prev) if again => *prev = click,
                _ => found.push(click),
            }
        }
    }
    (found, fronts)
}

/// How well a stretch of fourth differences matches a single step or a single wrong sample: 1 = exactly.
/// The same step after an anti-aliasing filter rings, and reaches at most 0.84.
fn one_jump(d4: &[f64]) -> f64 {
    let shapes: [&[f64]; 2] = [&[1.0, -3.0, 3.0, -1.0], &[1.0, -4.0, 6.0, -4.0, 1.0]];
    let energy = |v: &[f64]| v.iter().map(|x| x * x).sum::<f64>();
    let all = energy(d4);
    shapes
        .iter()
        .flat_map(|s| d4.windows(s.len()).map(move |w| (s, w)))
        .map(|(s, w)| w.iter().zip(*s).map(|(a, b)| a * b).sum::<f64>().powi(2) / (energy(s) * all).max(1e-30))
        .fold(0.0, f64::max)
        .sqrt()
}

/// Depth of loudness fluctuations at 20-150 Hz, where the ear hears roughness rather than rhythm or
/// pitch. 1.0 = a tone fully modulated at 70 Hz. A proxy for asper.
pub fn roughness(channels: &[Vec<f64>]) -> f64 {
    let (mut sum, mut weights) = (0.0, 0.0);
    for x in channels {
        for hz in [400.0, 800.0, 1600.0, 3200.0, 6400.0] {
            let mut band = [Biquad::bandpass(hz, 1.0, FS), Biquad::bandpass(hz, 1.0, FS)];
            let mut smooth = Biquad::lowpass(250.0, 0.7, FS);
            let mut rumble = Biquad::bandpass(70.0, 0.6, FS);
            let (mut mean, mut fluct) = (0.0, 0.0);
            for &v in x {
                let v = band.iter_mut().fold(v, |v, b| b.run(v));
                let envelope = smooth.run(v.abs());
                mean += envelope;
                fluct += rumble.run(envelope).powi(2);
            }
            let n = x.len().max(1) as f64;
            let mean = mean / n;
            if mean > 1e-9 {
                // Loudness grows with roughly the square root of amplitude.
                let w = mean.sqrt();
                sum += w * (2.0 * fluct / n).sqrt() / mean;
                weights += w;
            }
        }
    }
    if weights > 0.0 { sum / weights } else { 0.0 }
}

// ---------------------------------------------------------------------------------------------
// All together

pub const BANDS: [(f64, f64); 5] =
    [(20.0, 120.0), (120.0, 500.0), (500.0, 2000.0), (2000.0, 6000.0), (6000.0, 20_000.0)];

#[derive(Clone, Debug)]
pub struct Report {
    pub seconds: f64,
    pub lufs: f64,
    pub rms_db: f64,
    pub peak_db: f64,
    pub true_peak_db: f64,
    pub crest_db: f64,
    /// Largest channel mean, of full scale.
    pub dc: f64,
    /// Samples at or beyond full scale.
    pub clipped: usize,
    /// Samples that are not finite numbers; analysed as zero.
    pub bad: usize,
    pub clicks: Vec<Click>,
    /// Steep but band-limited pressure fronts, per second and channel. See `clicks`.
    pub fronts: f64,
    pub centroid_hz: f64,
    pub brightness_hz: f64,
    pub tilt_db_oct: f64,
    /// Share of the energy in each of `BANDS`.
    pub bands: [f64; 5],
    pub sharpness: f64,
    pub roughness: f64,
    pub orders: Option<Orders>,
}

/// Measure stereo sound at `RATE`.
pub fn measure(frames: &[[f32; 2]], track: Option<&Track>) -> Report {
    let bad = frames.iter().flatten().filter(|x| !x.is_finite()).count();
    let clean = |x: f32| if x.is_finite() { x as f64 } else { 0.0 };
    let channels = [0, 1].map(|c| frames.iter().map(|f| clean(f[c])).collect::<Vec<f64>>());
    let mut r = measure_channels(&channels, track);
    r.bad = bad;
    r
}

/// The same for any number of raw channels, which need not be scaled to +-1.
pub fn measure_channels(channels: &[Vec<f64>], track: Option<&Track>) -> Report {
    let len = channels.iter().map(Vec::len).max().unwrap_or(0);
    let count = (len * channels.len()).max(1) as f64;
    let power = channels.iter().flatten().map(|x| x * x).sum::<f64>() / count;
    let peak = channels.iter().flatten().fold(0f64, |m, x| m.max(x.abs()));
    let spectrum = Spectrum::welch(channels);
    let whole = spectrum.band(20.0, 20_000.0).max(1e-30);
    let (mut found, mut fronts) = (Vec::new(), 0);
    for x in channels {
        let (c, f) = clicks(x);
        found.extend(c);
        fronts += f;
    }
    found.sort_by(|a: &Click, b| a.at.total_cmp(&b.at));
    found.dedup_by(|a, b| (a.at - b.at).abs() < 0.002);
    Report {
        seconds: len as f64 / FS,
        lufs: loudness(channels),
        rms_db: db(power),
        peak_db: db(peak * peak),
        true_peak_db: db(true_peak(channels).powi(2)),
        crest_db: db(peak * peak / power.max(1e-30)).max(0.0),
        dc: channels.iter().map(|x| (x.iter().sum::<f64>() / len.max(1) as f64).abs()).fold(0.0, f64::max),
        clipped: channels.iter().flatten().filter(|x| x.abs() >= 0.9999).count(),
        bad: 0,
        clicks: found,
        fronts: fronts as f64 * FS / count,
        centroid_hz: spectrum.centroid(),
        brightness_hz: spectrum.brightness(),
        tilt_db_oct: spectrum.tilt(),
        bands: BANDS.map(|(lo, hi)| spectrum.band(lo, hi) / whole),
        sharpness: spectrum.sharpness(),
        roughness: roughness(channels),
        orders: track.and_then(|t| orders(channels, t)),
    }
}

/// Bring sound recorded at another rate to `RATE`.
pub fn resample(frames: Vec<[f32; 2]>, rate: u32) -> Vec<[f32; 2]> {
    if rate == RATE || frames.is_empty() {
        return frames;
    }
    let step = rate as f64 / FS;
    let sinc = Sinc::new((1.0 / step).min(1.0));
    let sides = [0, 1].map(|c| frames.iter().map(|f| f[c] as f64).collect::<Vec<f64>>());
    (0..(frames.len() as f64 / step) as usize)
        .map(|i| [0, 1].map(|c| sinc.at(&sides[c], i as f64 * step) as f32))
        .collect()
}

/// Halves the simulation rate to `RATE` without folding ultrasonics into the audible range.
pub struct Halver {
    taps: Vec<f64>,
    line: Vec<f64>,
    at: usize,
}

impl Default for Halver {
    fn default() -> Self {
        const N: usize = 95;
        let window = |i: usize| {
            let u = 2.0 * PI * (i as f64 + 0.5) / N as f64;
            0.42 - 0.5 * u.cos() + 0.08 * (2.0 * u).cos()
        };
        let taps: Vec<f64> = (0..N)
            .map(|i| {
                // Flat to 18.5 kHz, more than 70 dB down from 24.5 kHz where it starts folding back.
                let x = PI * (i as f64 - (N / 2) as f64) * 21_500.0 / FS;
                window(i) * if x == 0.0 { 1.0 } else { x.sin() / x }
            })
            .collect();
        let sum: f64 = taps.iter().sum();
        Halver { taps: taps.iter().map(|t| t / sum).collect(), line: vec![0.0; N], at: 0 }
    }
}

impl Halver {
    pub fn push(&mut self, pair: [f64; 2]) -> f64 {
        let n = self.line.len();
        for x in pair {
            self.line[self.at] = x;
            self.at = (self.at + 1) % n;
        }
        self.taps.iter().enumerate().map(|(i, t)| t * self.line[(self.at + i) % n]).sum()
    }
}

/// Remove DC and subsonics from a raw pressure signal, as a microphone does.
pub fn block_dc(x: &mut [f64]) {
    // OnePole corners are defined at the simulation rate, hence the factor.
    let mut f = [OnePole::new(12.0 * crate::OVERSAMPLE as f64), OnePole::new(12.0 * crate::OVERSAMPLE as f64)];
    f[0].z = x.first().copied().unwrap_or(0.0);
    for v in x {
        *v = f.iter_mut().fold(*v, |v, f| f.hp(v));
    }
}

#[cfg(test)]
mod tests;
