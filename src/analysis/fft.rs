//! Radix-2 FFT for real signals, and windowed-sinc interpolation.

use std::f64::consts::PI;

type Complex = [f64; 2];

/// Real-input FFT of a fixed power-of-two size.
pub struct RealFft {
    n: usize,
    /// e^(-2 pi i k / n) for k < n/2
    twiddle: Vec<Complex>,
    work: Vec<Complex>,
}

fn mul(a: Complex, b: Complex) -> Complex {
    [a[0] * b[0] - a[1] * b[1], a[0] * b[1] + a[1] * b[0]]
}

impl RealFft {
    pub fn new(n: usize) -> RealFft {
        assert!(n >= 4 && n.is_power_of_two());
        let twiddle = (0..n / 2)
            .map(|k| {
                let (s, c) = (-2.0 * PI * k as f64 / n as f64).sin_cos();
                [c, s]
            })
            .collect();
        RealFft { n, twiddle, work: vec![[0.0; 2]; n / 2] }
    }

    pub fn len(&self) -> usize {
        self.n
    }
    pub fn is_empty(&self) -> bool {
        false
    }

    /// Adds |X[k]|^2 for k = 0..=n/2 to `out`. `x` is windowed by `window` on the way in.
    pub fn add_power(&mut self, x: impl Iterator<Item = f64>, window: &[f64], out: &mut [f64]) {
        let (m, bits) = (self.n / 2, (self.n / 2).trailing_zeros());
        assert!(window.len() == self.n && out.len() == m + 1);
        // Even samples in the real part, odd in the imaginary: half the work of a complex FFT.
        self.work.fill([0.0; 2]);
        for (i, (x, w)) in x.zip(window).enumerate() {
            let slot = (i / 2).reverse_bits() >> (usize::BITS - bits);
            self.work[slot][i & 1] = x * w;
        }
        let mut half = 1;
        while half < m {
            let stride = self.n / (2 * half);
            for block in self.work.chunks_exact_mut(2 * half) {
                let (lo, hi) = block.split_at_mut(half);
                for (k, (a, b)) in lo.iter_mut().zip(hi).enumerate() {
                    let t = mul(*b, self.twiddle[k * stride]);
                    *b = [a[0] - t[0], a[1] - t[1]];
                    *a = [a[0] + t[0], a[1] + t[1]];
                }
            }
            half *= 2;
        }
        for (k, out) in out.iter_mut().enumerate() {
            let a = self.work[k % m];
            let b = self.work[(m - k) % m];
            let even = [(a[0] + b[0]) * 0.5, (a[1] - b[1]) * 0.5];
            let odd = [(a[1] + b[1]) * 0.5, (b[0] - a[0]) * 0.5];
            let w = if k == m { [-1.0, 0.0] } else { self.twiddle[k] };
            let t = mul(odd, w);
            *out += (even[0] + t[0]).powi(2) + (even[1] + t[1]).powi(2);
        }
    }
}

/// Periodic Hann window.
pub fn hann(n: usize) -> Vec<f64> {
    (0..n).map(|i| 0.5 - 0.5 * (2.0 * PI * i as f64 / n as f64).cos()).collect()
}

/// Band-limited interpolation: Kaiser-windowed sinc, 32 zero crossings wide.
pub struct Sinc {
    table: Vec<f64>,
    /// Input samples on each side.
    half: usize,
}

const PHASES: usize = 512;

impl Sinc {
    /// `cutoff` as a share of the input's Nyquist frequency.
    pub fn new(cutoff: f64) -> Sinc {
        let half = (16.0 / cutoff).ceil() as usize;
        let bessel = |x: f64| {
            let (mut sum, mut term) = (1.0, 1.0);
            for k in 1..40 {
                term *= (x / 2.0 / k as f64).powi(2);
                sum += term;
            }
            sum
        };
        const BETA: f64 = 8.0;
        let table = (0..=half * PHASES)
            .map(|i| {
                let t = i as f64 / PHASES as f64;
                let u = (t / half as f64).min(1.0);
                let x = PI * t * cutoff;
                let sinc = if i == 0 { 1.0 } else { x.sin() / x };
                cutoff * sinc * bessel(BETA * (1.0 - u * u).sqrt()) / bessel(BETA)
            })
            .collect();
        Sinc { table, half }
    }

    /// The signal at a fractional sample position. Silence is assumed beyond the ends.
    pub fn at(&self, x: &[f64], pos: f64) -> f64 {
        let base = pos.floor();
        let first = base as isize - self.half as isize + 1;
        let mut sum = 0.0;
        for k in 0..2 * self.half as isize {
            let i = first + k;
            if i < 0 || i as usize >= x.len() {
                continue;
            }
            let t = (pos - i as f64).abs() * PHASES as f64;
            let j = t as usize;
            if j + 1 < self.table.len() {
                let f = t - j as f64;
                sum += x[i as usize] * (self.table[j] + (self.table[j + 1] - self.table[j]) * f);
            }
        }
        sum
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn matches_a_direct_transform() {
        let n = 64;
        let x: Vec<f64> = (0..n).map(|i| ((i * i * 7 + 3 * i) % 23) as f64 - 11.0).collect();
        let mut out = vec![0.0; n / 2 + 1];
        RealFft::new(n).add_power(x.iter().copied(), &vec![1.0; n], &mut out);
        for (k, got) in out.iter().enumerate() {
            let (mut re, mut im) = (0.0, 0.0);
            for (i, v) in x.iter().enumerate() {
                let (s, c) = (2.0 * PI * (i * k) as f64 / n as f64).sin_cos();
                re += v * c;
                im += v * s;
            }
            assert!((re * re + im * im - got).abs() < 1e-8 * (1.0 + got), "bin {k}");
        }
    }

    #[test]
    fn interpolates_high_frequencies() {
        // 18 kHz at 48 kHz: linear interpolation would be hopeless here.
        let w = 2.0 * PI * 18.0 / 48.0;
        let x: Vec<f64> = (0..400).map(|i| (w * i as f64).sin()).collect();
        let s = Sinc::new(1.0);
        for i in 0..1000 {
            let p = 100.0 + i as f64 * 0.1937;
            assert!((s.at(&x, p) - (w * p).sin()).abs() < 1e-3, "at {p}");
        }
    }
}
