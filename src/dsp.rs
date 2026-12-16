//! Small DSP building blocks: filters, DC blocker and a fast noise source.

use std::f32::consts::PI;

/// Second-order IIR filter (RBJ cookbook), transposed direct form II.
#[derive(Clone, Copy, Default)]
pub struct Biquad {
    b0: f32,
    b1: f32,
    b2: f32,
    a1: f32,
    a2: f32,
    z1: f32,
    z2: f32,
}

impl Biquad {
    fn from_coefs(b0: f32, b1: f32, b2: f32, a0: f32, a1: f32, a2: f32) -> Self {
        Self {
            b0: b0 / a0,
            b1: b1 / a0,
            b2: b2 / a0,
            a1: a1 / a0,
            a2: a2 / a0,
            z1: 0.0,
            z2: 0.0,
        }
    }

    fn omega(fs: f32, f: f32, q: f32) -> (f32, f32) {
        let w = 2.0 * PI * (f / fs).clamp(1e-5, 0.49);
        let (s, c) = w.sin_cos();
        (c, s / (2.0 * q))
    }

    pub fn lowpass(fs: f32, f: f32, q: f32) -> Self {
        let (c, alpha) = Self::omega(fs, f, q);
        Self::from_coefs((1.0 - c) / 2.0, 1.0 - c, (1.0 - c) / 2.0, 1.0 + alpha, -2.0 * c, 1.0 - alpha)
    }

    pub fn highpass(fs: f32, f: f32, q: f32) -> Self {
        let (c, alpha) = Self::omega(fs, f, q);
        Self::from_coefs((1.0 + c) / 2.0, -(1.0 + c), (1.0 + c) / 2.0, 1.0 + alpha, -2.0 * c, 1.0 - alpha)
    }

    /// Band-pass with 0 dB gain at the center frequency.
    pub fn bandpass(fs: f32, f: f32, q: f32) -> Self {
        let (c, alpha) = Self::omega(fs, f, q);
        Self::from_coefs(alpha, 0.0, -alpha, 1.0 + alpha, -2.0 * c, 1.0 - alpha)
    }

    /// Takes over the coefficients of `other` and keeps the filter state.
    pub fn retune(&mut self, other: Biquad) {
        *self = Biquad { z1: self.z1, z2: self.z2, ..other };
    }

    #[inline]
    pub fn process(&mut self, x: f32) -> f32 {
        let y = self.b0 * x + self.z1;
        self.z1 = self.b1 * x - self.a1 * y + self.z2;
        self.z2 = self.b2 * x - self.a2 * y;
        y
    }
}

/// One-pole low-pass.
#[derive(Clone, Copy)]
pub struct OnePole {
    a: f32,
    y: f32,
}

impl OnePole {
    pub fn new(fs: f32, f: f32) -> Self {
        Self { a: 1.0 - (-2.0 * PI * f / fs).exp(), y: 0.0 }
    }

    /// Changes the cutoff and keeps the filter state.
    pub fn retune(&mut self, fs: f32, f: f32) {
        self.a = 1.0 - (-2.0 * PI * f / fs).exp();
    }

    #[inline]
    pub fn process(&mut self, x: f32) -> f32 {
        self.y += self.a * (x - self.y);
        self.y
    }
}

/// Removes DC and everything below roughly `f`.
#[derive(Clone, Copy)]
pub struct DcBlock {
    r: f32,
    x1: f32,
    y1: f32,
}

impl DcBlock {
    pub fn new(fs: f32, f: f32) -> Self {
        Self { r: 1.0 - 2.0 * PI * f / fs, x1: 0.0, y1: 0.0 }
    }

    #[inline]
    pub fn process(&mut self, x: f32) -> f32 {
        let y = x - self.x1 + self.r * self.y1;
        self.x1 = x;
        self.y1 = y;
        y
    }
}

/// xorshift32 noise source.
#[derive(Clone, Copy)]
pub struct Rng(u32);

impl Rng {
    pub fn new(seed: u32) -> Self {
        Self(seed.max(1))
    }

    #[inline]
    fn next_u32(&mut self) -> u32 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        self.0 = x;
        x
    }

    /// Uniform in [0, 1).
    #[inline]
    pub fn uniform(&mut self) -> f32 {
        (self.next_u32() >> 8) as f32 / (1u32 << 24) as f32
    }

    /// Uniform in [-1, 1).
    #[inline]
    pub fn bipolar(&mut self) -> f32 {
        self.uniform() * 2.0 - 1.0
    }

    /// Roughly normal, mean 0, standard deviation 1.
    #[inline]
    pub fn gauss(&mut self) -> f32 {
        (self.uniform() + self.uniform() + self.uniform() - 1.5) * 2.0
    }
}
