//! Signals with known answers.

use super::*;
use crate::dsp::Rng;

const N: usize = RATE as usize;

fn sine(hz: f64, amplitude: f64, samples: usize) -> Vec<f64> {
    (0..samples).map(|i| amplitude * (2.0 * PI * hz * i as f64 / FS).sin()).collect()
}

fn noise(rms: f64, samples: usize) -> Vec<f64> {
    let mut rng = Rng::new(3);
    (0..samples).map(|_| rng.bi() * rms * 3f64.sqrt()).collect()
}

/// (crank order, amplitude) tones along a track.
fn engine(track: &Track, tones: &[(f64, f64)]) -> Vec<f64> {
    let turns = track.cycle_deg / 360.0;
    track
        .cycles
        .iter()
        .map(|c| tones.iter().map(|(o, a)| a * (2.0 * PI * c * turns * o + o).sin()).sum())
        .collect()
}

fn near(got: f64, want: f64, within: f64) {
    assert!((got - want).abs() <= within, "got {got}, want {want} +- {within}");
}

#[test]
fn hnr_and_repetition_of_known_mixtures() {
    let track = Track::constant(3000.0, 6 * N, 720.0);
    let tones = [(2.0, 0.5), (4.0, 0.25), (6.0, 0.1), (0.5, 0.05), (20.0, 0.08)];
    let clean = engine(&track, &tones);
    let power: f64 = tones.iter().map(|t| t.1 * t.1 / 2.0).sum();
    let r = orders(std::slice::from_ref(&clean), &track).unwrap();
    assert!(r.hnr_db > 60.0, "clean tones: {}", r.hnr_db);
    near(r.repeat, 1.0, 1e-3);
    near(r.power[3], 0.125, 1e-3);
    near(r.power[0], 0.00125, 2e-5);
    let top = r.dominant(3);
    assert_eq!(top.iter().map(|t| t.0).collect::<Vec<_>>(), [2.0, 4.0, 6.0]);
    near(top[1].1, -6.02, 0.05);

    for want in [0.0, 10.0, 20.0, 30.0] {
        // White noise up to 24 kHz, of which 83 % lies in the analysed 20 Hz - 20 kHz.
        let rms = (power / 10f64.powf(want / 10.0) * 24.0 / 19.98).sqrt();
        let x: Vec<f64> = clean.iter().zip(noise(rms, clean.len())).map(|(a, b)| a + b).collect();
        let r = orders(&[x], &track).unwrap();
        near(r.hnr_db, want, 0.4);
        let share = 10f64.powf(want / 10.0);
        near(r.repeat, share / (1.0 + share), 0.02);
    }
}

#[test]
fn orders_stay_sharp_while_the_engine_speeds_up() {
    let mut track = Track::new(720.0);
    let n = 8 * N;
    (0..n).for_each(|i| track.push_rpm(1000.0 + 6000.0 * i as f64 / n as f64));
    let x = engine(&track, &[(4.0, 0.5), (4.5, 0.25), (12.0, 0.1)]);
    let r = orders(&[x], &track).unwrap();
    let top = r.dominant(4);
    assert_eq!(top[..3].iter().map(|t| t.0).collect::<Vec<_>>(), [4.0, 4.5, 12.0]);
    near(top[1].1, -6.02, 0.1);
    assert!(top[3].1 < -60.0 && r.hnr_db > 50.0, "{top:?} {}", r.hnr_db);
}

#[test]
fn tracks_agree_and_measure_speed() {
    // The same crank, once from its angle and once from its speed.
    let mut a = Track::new(1080.0);
    let mut theta: f64 = 1000.0;
    for _ in 0..N {
        a.push_theta(theta, 9000.0);
        theta = (theta + 9000.0 * 6.0 / FS) % 1080.0;
    }
    near(a.cycles[N - 1], 9000.0 * 6.0 * (N - 1) as f64 / FS / 1080.0, 1e-6);
    near(a.order(6), 2.0, 1e-12);
    let rpm = a.cycle_rpm(0, N);
    assert_eq!(rpm.len(), 49);
    assert!(rpm.iter().all(|r| (r - 9000.0).abs() < 0.01));
    // A dead engine must not produce orders, nor hang.
    assert!(orders(&[vec![0.0; N]], &Track::constant(0.0, N, 720.0)).is_none());
}

#[test]
fn stray_tones_are_found() {
    let track = Track::constant(3000.0, 6 * N, 720.0);
    let x = engine(&track, &[(2.0, 0.5), (4.0, 0.2)]);
    let n = noise(0.01, x.len());
    let plain: Vec<f64> = x.iter().zip(&n).map(|(a, b)| a + b).collect();
    assert_eq!(orders(std::slice::from_ref(&plain), &track).unwrap().stray, None);
    let with: Vec<f64> = plain.iter().zip(sine(7010.0, 0.02, x.len())).map(|(a, b)| a + b).collect();
    let (hz, level) = orders(&[with], &track).unwrap().stray.unwrap();
    near(hz, 7010.0, 3.0);
    near(level, db(0.0002 / 0.1451), 1.0);
}

#[test]
fn loudness_reference_tones() {
    // EBU Tech 3341, cases 1, 2 and 3.
    let tone = |dbfs: f64, s: usize| sine(1000.0, 10f64.powf(dbfs / 20.0), s * N);
    near(loudness(&[tone(-23.0, 20), tone(-23.0, 20)]), -23.0, 0.1);
    near(loudness(&[tone(-33.0, 20), tone(-33.0, 20)]), -33.0, 0.1);
    let gated = [tone(-36.0, 10), tone(-23.0, 60), tone(-36.0, 10)].concat();
    near(loudness(&[gated.clone(), gated]), -23.0, 0.1);
    // BS.1770: a full-scale sine in one channel is -3.01.
    near(loudness(&[sine(997.0, 1.0, 5 * N)]), -3.01, 0.05);
    assert_eq!(loudness(&[vec![0.0; N]]), SILENCE_DB);
}

#[test]
fn clicks_are_found_and_engines_are_not_clicks() {
    // Sharp but band-limited exhaust pulses: decaying bursts starting with a 0.15 ms rise.
    let period = 800;
    let mut x: Vec<f64> = (0..4 * N)
        .map(|i| {
            let t = (i % period) as f64;
            (1.0 - (-t / 7.0).exp()) * (-t / 90.0).exp() * (t * 0.11).cos()
        })
        .zip(noise(0.01, 4 * N))
        .map(|(a, b)| a + b)
        .collect();
    assert_eq!(clicks(&x), (vec![], 0));
    x[100_000] += 0.5;
    x[150_000..].iter_mut().for_each(|v| *v += 0.4);
    let found = clicks(&x).0;
    assert_eq!(found.len(), 2, "{found:?}");
    near(found[0].at, 100_000.0 / FS, 1e-4);
    near(found[1].at, 150_000.0 / FS, 1e-4);
    // A slow single: a short burst of hiss and then a long pause.
    let mut z = 0.0;
    let thumps: Vec<f64> = noise(1.0, 2 * N)
        .iter()
        .enumerate()
        .map(|(i, n)| {
            let t = (i % 8000) as f64;
            z += 0.3 * ((t / 20.0).min(1.0) * (-t / 200.0).exp() * (1.0 + 0.3 * n) - z);
            z
        })
        .collect();
    assert_eq!(clicks(&thumps), (vec![], 0));
    // Shock waves with a rise of two samples, twenty a second.
    let shocks: Vec<f64> = (0..N).map(|i| (i % 2400) as f64).map(|t| (t / 2.0).min(1.0) * (-t / 300.0).exp()).collect();
    let (jumps, fronts) = clicks(&shocks);
    assert_eq!(jumps, []);
    near(fronts as f64, 20.0, 1.0);
    // The same with a rise of nothing at all, but band-limited: still no digital fault.
    let mut h = Halver::default();
    let fronts = |n: usize| ((n % 4803) as f64 / -600.0).exp();
    let shocks: Vec<f64> = (0..N).map(|i| h.push([fronts(2 * i), fronts(2 * i + 1)])).collect();
    assert!(clicks(&shocks[100..]).0.is_empty());
    // A hole in an otherwise clean tone, the classic buffer glitch.
    let mut tone = sine(200.0, 0.5, N);
    tone[20_010..20_030].fill(0.0);
    assert_eq!(clicks(&tone).0.len(), 1);
}

#[test]
fn spectrum_of_known_noise() {
    let white = noise(0.1, 20 * N);
    let s = Spectrum::welch(std::slice::from_ref(&white));
    near(s.band(0.0, 24_000.0), 0.01, 2e-4);
    near(s.centroid(), 10_000.0, 100.0);
    near(s.tilt(), 0.0, 0.1);
    // One pole at 20 Hz: -6 dB per octave over the whole measured range.
    let mut z = 0.0;
    let red: Vec<f64> = white
        .iter()
        .map(|x| {
            z += 0.00262 * (x - z);
            z
        })
        .collect();
    near(Spectrum::welch(&[red]).tilt(), -6.0, 0.3);
    let r = measure_channels(&[sine(1000.0, 0.5, N)], None);
    near(r.rms_db, -9.03, 0.01);
    near(r.crest_db, 3.01, 0.01);
    near(r.centroid_hz, 1000.0, 1.0);
    near(r.bands[2], 1.0, 1e-3);
}

#[test]
fn sharpness_and_roughness_scales() {
    let s = |hz: f64| Spectrum::welch(&[sine(hz, 0.5, N)]).sharpness();
    near(s(1000.0), 1.0, 0.1);
    assert!(s(200.0) < 0.5 && s(4000.0) > 1.7 && s(10_000.0) > s(4000.0));
    let am = |hz: f64| {
        let m = (0..2 * N).map(|i| 1.0 + (2.0 * PI * hz * i as f64 / FS).sin());
        roughness(&[m.zip(sine(1600.0, 0.3, 2 * N)).map(|(a, b)| a * b).collect()])
    };
    near(am(70.0), 1.0, 0.15);
    assert!(am(4.0) < 0.2 && am(600.0) < 0.2, "{} {}", am(4.0), am(600.0));
}

#[test]
fn faults_are_counted() {
    let mut f = vec![[0.1f32, 0.3]; N];
    f[5] = [f32::NAN, 1.0];
    f[6] = [f32::INFINITY, -1.0];
    let r = measure(&f, None);
    assert_eq!((r.bad, r.clipped), (2, 2));
    near(r.dc, 0.3, 1e-4);
    // Samples straddling the peak of a sine at a quarter of the rate read 3 dB low.
    let x: Vec<f64> = (0..N).map(|i| (PI / 2.0 * i as f64 + PI / 4.0).sin()).collect();
    near(db(true_peak(&[x]).powi(2)), 0.0, 0.1);
}

#[test]
fn halver_keeps_sound_and_rejects_ultrasonics() {
    let through = |hz: f64| {
        let mut h = Halver::default();
        let x = |i: usize| (2.0 * PI * hz * i as f64 / crate::SR).sin();
        let y: Vec<f64> = (0..8000).map(|i| h.push([x(2 * i), x(2 * i + 1)])).collect();
        db(y[200..].iter().map(|v| v * v).sum::<f64>() / 7800.0 * 2.0)
    };
    near(through(1000.0), 0.0, 0.05);
    near(through(17_000.0), 0.0, 0.2);
    assert!(through(28_000.0) < -65.0, "{}", through(28_000.0));
}

#[test]
fn resampling_keeps_pitch_and_level() {
    let x: Vec<[f32; 2]> = (0..44_100)
        .map(|i| [(2.0 * PI * 5000.0 * i as f64 / 44_100.0).sin() as f32 * 0.5; 2])
        .collect();
    let y = resample(x, 44_100);
    assert_eq!(y.len(), N);
    let r = measure(&y, None);
    near(r.rms_db, -9.03, 0.05);
    near(r.centroid_hz, 5000.0, 10.0);
}

#[test]
fn firing_pattern_of_a_cross_plane_v8() {
    let spec = crate::catalog::all().into_iter().find(|s| s.id == "muscle-v8");
    let Some(spec) = spec else { return };
    near(firing_order(&spec), 4.0, 1e-9);
    let e = expected_orders(&spec, 0.0);
    near(e[7], 1.0, 1e-6); // order 4
    assert!(e[2] > 0.3 && e[4] > 0.3, "half-orders 1.5 and 2.5 come from the banks: {:?}", &e[..8]);
    assert!(e[1] < 1e-6, "each bank fires evenly enough to cancel first order");
}

/// It fires evenly, so whatever half-orders it has are made by its unequal headers, and grow with speed.
#[test]
fn unequal_headers_make_the_boxer_rumble() {
    let spec = crate::catalog::all().into_iter().find(|s| s.id == "boxer-turbo");
    let Some(spec) = spec else { return };
    let rumble = |rpm: f64| expected_orders(&spec, rpm)[2]; // order 1.5
    assert!(rumble(0.0) < 1e-6);
    assert!(rumble(1000.0) > 0.01 && rumble(5000.0) > 3.0 * rumble(1000.0), "{}", rumble(5000.0));
}
