//! Small DSP building blocks shared by every module.

use crate::SR;
use std::f64::consts::PI;

pub fn smooth01(x: f64) -> f64 {
    let x = x.clamp(0.0, 1.0);
    x * x * (3.0 - 2.0 * x)
}

/// One-pole coefficient for a corner frequency at the simulation rate.
pub fn pole(hz: f64) -> f64 {
    1.0 - (-2.0 * PI * hz / SR).exp()
}

/// Denormal numbers are up to 100x slower on x86. Call once on every thread that simulates.
pub fn flush_denormals() {
    #[cfg(target_arch = "x86_64")]
    {
        let mut csr: u32 = 0;
        // SAFETY: only sets the flush-to-zero and denormals-are-zero bits of this thread's MXCSR.
        unsafe {
            std::arch::asm!("stmxcsr [{}]", in(reg) &mut csr, options(nostack));
            csr |= 0x8040;
            std::arch::asm!("ldmxcsr [{}]", in(reg) &csr, options(nostack));
        }
    }
}

/// xorshift64*: fast, deterministic, good enough for noise.
#[derive(Clone, Debug)]
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Self {
        Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1)
    }
    #[inline]
    pub fn next_u64(&mut self) -> u64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        self.0.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    /// 0..1
    #[inline]
    pub fn uni(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 * (1.0 / (1u64 << 53) as f64)
    }
    /// -1..1
    #[inline]
    pub fn bi(&mut self) -> f64 {
        self.uni() * 2.0 - 1.0
    }
    /// Roughly normal, unit variance, bounded at +-3.5.
    #[inline]
    pub fn gauss(&mut self) -> f64 {
        (self.uni() + self.uni() + self.uni() + self.uni() - 2.0) * 1.732
    }
}

/// 6 dB/octave filter at the simulation rate.
#[derive(Clone, Debug, Default)]
pub struct OnePole {
    pub a: f64,
    pub z: f64,
}

impl OnePole {
    pub fn new(hz: f64) -> Self {
        OnePole { a: pole(hz), z: 0.0 }
    }
    pub fn set(&mut self, hz: f64) {
        self.a = pole(hz);
    }
    #[inline]
    pub fn lp(&mut self, x: f64) -> f64 {
        self.z += self.a * (x - self.z);
        self.z
    }
    #[inline]
    pub fn hp(&mut self, x: f64) -> f64 {
        x - self.lp(x)
    }
}

/// RBJ biquad, transposed direct form II.
#[derive(Clone, Debug, Default)]
pub struct Biquad {
    b: [f64; 3],
    a: [f64; 2],
    z: [f64; 2],
}

impl Biquad {
    fn from_raw(b: [f64; 3], a0: f64, a1: f64, a2: f64) -> Self {
        Biquad { b: b.map(|v| v / a0), a: [a1 / a0, a2 / a0], z: [0.0; 2] }
    }
    pub fn lowpass(hz: f64, q: f64, rate: f64) -> Self {
        let (s, c) = (2.0 * PI * hz / rate).sin_cos();
        let al = s / (2.0 * q);
        Self::from_raw([(1.0 - c) / 2.0, 1.0 - c, (1.0 - c) / 2.0], 1.0 + al, -2.0 * c, 1.0 - al)
    }
    pub fn highpass(hz: f64, q: f64, rate: f64) -> Self {
        let (s, c) = (2.0 * PI * hz / rate).sin_cos();
        let al = s / (2.0 * q);
        Self::from_raw([(1.0 + c) / 2.0, -1.0 - c, (1.0 + c) / 2.0], 1.0 + al, -2.0 * c, 1.0 - al)
    }
    /// Unity gain at the centre.
    pub fn bandpass(hz: f64, q: f64, rate: f64) -> Self {
        let (s, c) = (2.0 * PI * hz / rate).sin_cos();
        let al = s / (2.0 * q);
        Self::from_raw([al, 0.0, -al], 1.0 + al, -2.0 * c, 1.0 - al)
    }
    pub fn peak(hz: f64, q: f64, db: f64, rate: f64) -> Self {
        let (s, c) = (2.0 * PI * hz / rate).sin_cos();
        let g = 10f64.powf(db / 40.0);
        let al = s / (2.0 * q);
        Self::from_raw([1.0 + al * g, -2.0 * c, 1.0 - al * g], 1.0 + al / g, -2.0 * c, 1.0 - al / g)
    }
    /// Replace the coefficients but keep the state, for sweeping filters.
    pub fn retune(&mut self, to: Biquad) {
        self.b = to.b;
        self.a = to.a;
    }
    #[inline]
    pub fn run(&mut self, x: f64) -> f64 {
        let y = self.b[0] * x + self.z[0];
        self.z[0] = self.b[1] * x - self.a[0] * y + self.z[1];
        self.z[1] = self.b[2] * x - self.a[1] * y;
        y
    }
}

/// Fractional delay line with linear interpolation. `read(d)` before `write(x)` gives x delayed by d.
#[derive(Clone, Debug)]
pub struct Delay {
    buf: Vec<f32>,
    mask: usize,
    w: usize,
}

impl Delay {
    pub fn new(max_samples: f64) -> Self {
        let n = (max_samples as usize + 8).next_power_of_two().max(16);
        Delay { buf: vec![0.0; n], mask: n - 1, w: 0 }
    }
    #[inline]
    pub fn write(&mut self, x: f64) {
        self.buf[self.w & self.mask] = x as f32;
        self.w = self.w.wrapping_add(1);
    }
    /// `d` in samples, 1.0 ..= max.
    #[inline]
    pub fn read(&self, d: f64) -> f64 {
        let i = d as usize;
        let f = d - i as f64;
        let a = self.buf[self.w.wrapping_sub(i) & self.mask] as f64;
        let b = self.buf[self.w.wrapping_sub(i + 1) & self.mask] as f64;
        a + (b - a) * f
    }
}
