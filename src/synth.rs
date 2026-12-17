//! Procedural engine sound.
//!
//! Every cylinder emits an exhaust pressure pulse when its exhaust valve (or a two-stroke's
//! exhaust port) opens, timed on the simulated crank angle, so pitch and firing pattern follow
//! the crankshaft exactly. A two-stroke at light load misses some firings ("four-stroking"),
//! which gives it its irregular ring-ding. The
//! pulses travel through their header (a delay) into an exhaust pipe, modelled as a waveguide
//! with a reflecting open end, and then through a muffler. Dual exhausts are panned left and
//! right, which keeps the uneven per-bank firing of a crossplane V8 audible as its rumble.
//! On top come mechanical clatter, turbo whistle with blow-off or compressor
//! surge ("flutter"), overrun pops, starter motor, gear clunk and grind, gearbox whine, wind and road
//! noise, and the explosion when the engine overrevs.
//!
//! In slow motion the crank turns slower, so the cylinders fire less often, but each pulse
//! keeps its real duration and every resonance its real pitch: one firing still sounds like a
//! real bang. Events that unfold over time (blow-off, surge, gear grind, explosion) slow down
//! with the simulation. Wind and road noise follow the speed at which the world passes by in
//! slow motion, so they get quieter and softer, like a gentler airflow.

use crate::dsp::{Biquad, DcBlock, OnePole, Rng};
use crate::engines::EngineSpec;
use crate::shared::TurboSound;
use std::f32::consts::TAU;

const RING: usize = 1024;
const RING_MASK: usize = RING - 1;
/// Speed of sound in hot exhaust gas, m/s.
const C_EXHAUST: f32 = 480.0;
/// Scales the explosion so its RMS comes out a little below the engine's loudness just before.
const BOOM_GAIN: f32 = 2.1;

#[derive(Default, Clone, Copy)]
pub struct SynthInput {
    /// Crank rotation during this sample, in degrees (in simulation time).
    pub dtheta: f32,
    /// Crank rotation during one sample at real speed, in degrees. Shapes the pulses.
    pub dtheta_real: f32,
    pub rpm: f32,
    /// rpm relative to the redline.
    pub rpm_frac: f32,
    /// Fuel is burning (not stalled, not cut by the limiter or on overrun).
    pub combust: bool,
    /// Cylinder filling, 0..1.
    pub load: f32,
    pub throttle: f32,
    /// Turbo boost relative to maximum, 0..1.
    pub boost: f32,
    /// Speed at which the surroundings pass by, m/s (wind and road noise).
    pub speed: f32,
    /// Rotation of the gearbox output in rev/s, 0 when no gear is driving.
    pub shaft_rps: f32,
    pub cranking: bool,
    /// Probability factor for overrun pops, 0..1.
    pub pops: f32,
    /// The pops are heard; without it they only show as flames (`Synth::flame`).
    pub pops_audible: bool,
}

struct Cyl {
    fire: f32,
    pipe: usize,
    delay: usize,
    gain: f32,
    /// Crank degrees since the exhaust valve opened.
    age: f32,
    amp: f32,
    clat: f32,
}

struct Pipe {
    ring: Vec<f32>,
    wg: Vec<f32>,
    pos: usize,
    damp: OnePole,
    muf_a: Biquad,
    muf_b: Biquad,
    body: Biquad,
    pop: f32,
    /// Flame at the pipe's end from the last pops, 0..1.
    flame: f32,
    pan_l: f32,
    pan_r: f32,
}

pub struct Synth {
    fs: f32,
    cyls: Vec<Cyl>,
    pipes: Vec<Pipe>,
    ring_pos: usize,
    crank: f32,
    rng: Rng,
    min_dtheta: f32,
    /// Crank degrees between two firings of one cylinder (720 four-stroke, 360 two-stroke).
    period: f32,
    two_stroke: bool,
    /// Chance of a pop per firing on overrun, per unit of `SynthInput::pops`. Smaller with
    /// more cylinders, so pops stay separate bangs however often the cylinders fire.
    pop_chance: f32,

    pulse_deg: f32,
    roughness: f32,
    reflect: f32,
    body_gain: f32,
    clatter: f32,
    whine: f32,
    turbo: bool,
    pub turbo_sound: TurboSound,
    gain: f32,
    /// Reference loudness of this engine (RMS at 60 % redline, full load).
    level: f32,
    /// Running mean square of the output, and its smoothing coefficient.
    ms: f32,
    ms_a: f32,
    /// Engine loudness when the explosion started.
    boom_ref: f32,

    clat_decay: f32,
    pop_decay: f32,
    flame_decay: f32,
    flame_decay_s: f32,
    clat_hp: Biquad,
    retune_ctr: u32,
    wind: OnePole,
    road: OnePole,
    whistle_ph: f32,
    whine_ph: f32,
    starter_ph: f32,
    starter_lp: OnePole,
    bov_env: f32,
    bov_decay: f32,
    bov_bp: Biquad,
    grind_env: f32,
    grind_decay: f32,
    grind_ph: f32,
    grind_bp: Biquad,
    /// Real seconds since a gear engaged, and how loud it clunked.
    clunk_t: f32,
    clunk_amp: f32,
    clunk_bp: Biquad,
    flutter_env: f32,
    flutter_decay: f32,
    flutter_ph: f32,
    flutter_bp: Biquad,
    flutter_bp2: Biquad,
    /// Seconds since the explosion, negative when there is none.
    boom_t: f32,
    boom_ph: f32,
    boom_lp: OnePole,
    boom_rumble: OnePole,
    /// Debris hits: (time, frequency, amplitude).
    clanks: Vec<(f32, f32, f32)>,
    /// Simulation seconds per real second (1 = real time).
    scale: f32,
    bov_decay_s: f32,
    grind_decay_s: f32,
    flutter_decay_s: f32,
    dc_l: DcBlock,
    dc_r: DcBlock,
}

impl Synth {
    pub fn new(spec: &EngineSpec, fs: f32) -> Self {
        // Calibrate loudness: render a moment at full load and scale to a common level,
        // weighted by the preset's volume.
        let mut probe = Self::build(spec, fs, 1.0);
        let rms = probe.measure(spec);
        let level = 0.2 * spec.sound.volume;
        let mut synth = Self::build(spec, fs, level / rms.max(1e-5));
        synth.level = level;
        synth.set_time_scale(1.0);
        synth
    }

    fn build(spec: &EngineSpec, fs: f32, gain: f32) -> Self {
        let s = &spec.sound;
        let mut seed = Rng::new(0x9E37_79B9 ^ spec.cylinders() as u32 * 7919);
        let cyls = (0..spec.cylinders())
            .map(|i| {
                let len = spec.header_m[i];
                Cyl {
                    fire: spec.firing_angle(i),
                    pipe: spec.pipe_of[i],
                    delay: ((len / C_EXHAUST * fs) as usize).min(RING - 1),
                    // Longer headers lose more; real cylinders also differ slightly.
                    gain: (1.0 + 0.04 * seed.bipolar()) / (1.0 + 0.25 * len),
                    age: 1e9,
                    amp: 0.0,
                    clat: 0.0,
                }
            })
            .collect();
        let n_pipes = s.pipes.len();
        let pipes = s
            .pipes
            .iter()
            .enumerate()
            .map(|(i, &len)| {
                let side = if n_pipes == 1 { 0.0 } else if i == 0 { 1.0 } else { -1.0 };
                let wg_len = ((2.0 * len / C_EXHAUST * fs).round() as usize).max(8);
                Pipe {
                    ring: vec![0.0; RING],
                    wg: vec![0.0; wg_len],
                    pos: 0,
                    damp: OnePole::new(fs, 2500.0),
                    muf_a: Biquad::lowpass(fs, s.muffler_hz, 0.6),
                    muf_b: Biquad::lowpass(fs, s.muffler_hz * 1.3, 0.8),
                    body: Biquad::bandpass(fs, s.body_hz, 3.0),
                    pop: 0.0,
                    flame: 0.0,
                    pan_l: 0.5 + 0.5 * s.stereo * side,
                    pan_r: 0.5 - 0.5 * s.stereo * side,
                }
            })
            .collect();
        Self {
            fs,
            cyls,
            pipes,
            ring_pos: 0,
            crank: 0.0,
            rng: Rng::new(0x1234_5678),
            period: spec.cycle_deg(),
            pop_chance: 0.3 * (4.0 / spec.cylinders() as f32).min(1.0),
            two_stroke: spec.geometry.two_stroke,
            // Pulses always finish, even when the crank stops mid-pulse.
            min_dtheta: 60.0 * 6.0 / fs,
            pulse_deg: s.pulse_deg,
            roughness: s.roughness,
            reflect: s.reflect,
            body_gain: s.body_gain,
            clatter: s.clatter,
            whine: s.whine,
            turbo: spec.turbo.is_some(),
            turbo_sound: TurboSound::BlowOff,
            gain,
            level: 0.2,
            ms: 0.0,
            ms_a: 1.0 - (-1.0 / (0.3 * fs)).exp(),
            boom_ref: 0.0,
            clat_decay: (-1.0 / (0.0015 * fs)).exp(),
            pop_decay: (-1.0 / (0.006 * fs)).exp(),
            flame_decay: (-1.0 / (0.07 * fs)).exp(),
            flame_decay_s: 0.0,
            clat_hp: Biquad::highpass(fs, 1500.0, 0.7),
            retune_ctr: 0,
            wind: OnePole::new(fs, 600.0),
            road: OnePole::new(fs, 120.0),
            whistle_ph: 0.0,
            whine_ph: 0.0,
            starter_ph: 0.0,
            starter_lp: OnePole::new(fs, 1200.0),
            bov_env: 0.0,
            bov_decay: (-1.0 / (0.3 * fs)).exp(),
            bov_bp: Biquad::bandpass(fs, 2800.0, 0.8),
            grind_env: 0.0,
            grind_decay: (-1.0 / (0.15 * fs)).exp(),
            grind_ph: 0.0,
            grind_bp: Biquad::bandpass(fs, 2200.0, 2.0),
            clunk_t: 1.0,
            clunk_amp: 0.0,
            clunk_bp: Biquad::bandpass(fs, 1700.0, 2.5),
            flutter_env: 0.0,
            flutter_decay: (-1.0 / (0.5 * fs)).exp(),
            flutter_ph: 0.0,
            flutter_bp: Biquad::bandpass(fs, 1300.0, 1.5),
            flutter_bp2: Biquad::bandpass(fs, 3200.0, 1.0),
            boom_t: -1.0,
            boom_ph: 0.0,
            boom_lp: OnePole::new(fs, 1500.0),
            boom_rumble: OnePole::new(fs, 180.0),
            clanks: Vec::new(),
            scale: 1.0,
            bov_decay_s: 0.0,
            grind_decay_s: 0.0,
            flutter_decay_s: 0.0,
            dc_l: DcBlock::new(fs, 18.0),
            dc_r: DcBlock::new(fs, 18.0),
        }
    }

    /// RMS of the exhaust at 60 % of the redline and full load.
    fn measure(&mut self, spec: &EngineSpec) -> f32 {
        let rpm = 0.6 * spec.redline_rpm;
        let inp = SynthInput {
            dtheta: rpm * 6.0 / self.fs,
            dtheta_real: rpm * 6.0 / self.fs,
            rpm,
            rpm_frac: 0.6,
            combust: true,
            load: 1.0,
            ..Default::default()
        };
        // Measured per channel: the banks of a V engine partly cancel each other in mono.
        let mut dc_l = DcBlock::new(self.fs, 18.0);
        let mut dc_r = DcBlock::new(self.fs, 18.0);
        let n = (0.5 * self.fs) as usize;
        let mut acc = 0.0;
        for k in 0..n {
            let (l, r) = self.exhaust(&inp);
            let (l, r) = (dc_l.process(l), dc_r.process(r));
            if k > n / 2 {
                acc += 0.5 * (l * l + r * r);
            }
        }
        (acc / (n / 2) as f32).sqrt()
    }

    /// Simulation speed relative to real time; slows down everything that unfolds over time.
    /// Crank angle in degrees, 0..720.
    pub fn crank(&self) -> f32 {
        self.crank
    }

    pub fn set_time_scale(&mut self, scale: f32) {
        self.scale = scale;
        self.bov_decay_s = self.bov_decay.powf(scale);
        self.grind_decay_s = self.grind_decay.powf(scale);
        self.flame_decay_s = self.flame_decay.powf(scale);
        self.flutter_decay_s = self.flutter_decay.powf(scale);
    }

    /// The driver lifted off while the turbo was boosting.
    pub fn trigger_lift(&mut self, boost: f32) {
        let b = boost.clamp(0.0, 1.0);
        match self.turbo_sound {
            TurboSound::Off => {}
            TurboSound::BlowOff => self.bov_env = self.bov_env.max(b),
            TurboSound::Flutter => {
                self.flutter_env = self.flutter_env.max(b);
                self.flutter_ph = 0.0;
            }
        }
    }

    pub fn trigger_explosion(&mut self) {
        self.boom_t = 0.0;
        self.boom_ph = 0.0;
        self.boom_ref = self.ms.sqrt().max(0.5 * self.level);
        self.clanks = (0..9)
            .map(|_| {
                let t = 0.03 + 1.8 * self.rng.uniform().powi(2);
                let f = 900.0 + 3800.0 * self.rng.uniform();
                let a = (0.15 + 0.25 * self.rng.uniform()) * (1.0 - t / 2.5);
                (t, f, a)
            })
            .collect();
    }

    /// Flame at the end of exhaust pipe `pipe` from the last pops, 0..1.
    pub fn flame(&self, pipe: usize) -> f32 {
        self.pipes.get(pipe).map_or(0.0, |p| p.flame)
    }

    pub fn trigger_grind(&mut self) {
        self.grind_env = 1.0;
    }

    /// A gear engaged; `strength` 1 is about as loud as the engine.
    pub fn trigger_clunk(&mut self, strength: f32) {
        self.clunk_t = 0.0;
        self.clunk_amp = self.level * strength;
    }

    fn exhaust(&mut self, i: &SynthInput) -> (f32, f32) {
        let prev = self.crank;
        let next = prev + i.dtheta;
        for c in self.cyls.iter_mut() {
            let mut f = c.fire;
            while f < prev {
                f += self.period;
            }
            if i.dtheta > 0.0 && f < next {
                c.age = 0.0;
                let jitter = 1.0 + self.rng.gauss() * (0.05 + 0.07 * (1.0 - i.rpm_frac).max(0.0));
                // A two-stroke at light load does not scavenge well enough to fire every turn.
                let misfire = self.two_stroke && self.rng.uniform() < (0.3 - i.load) * 2.0;
                let burn = i.combust && !misfire;
                let base = if burn { 0.25 + 0.75 * i.load } else { 0.09 };
                // Radiated sound grows with gas velocity, so the engine gets louder with rpm.
                let rpm_gain = (i.rpm_frac / 0.6).max(0.05).powf(0.25);
                c.amp = base * c.gain * jitter * rpm_gain;
                c.clat = if burn { 0.3 + 0.7 * i.load } else { 0.1 };
                if i.pops > 0.0 && self.rng.uniform() < i.pops * self.pop_chance {
                    let bang = 0.5 + 0.8 * self.rng.uniform();
                    let p = &mut self.pipes[c.pipe];
                    // A pop while the last one still rings replaces it rather than adding up.
                    if i.pops_audible {
                        p.pop = p.pop.max(bang);
                    }
                    p.flame = p.flame.max(bang / 1.3);
                }
            } else {
                c.age += i.dtheta_real.max(self.min_dtheta);
            }
            let x = c.age / self.pulse_deg;
            if x < 10.0 {
                let e = x * (1.0 - x).exp();
                let v = c.amp * e * (1.0 + self.roughness * self.rng.bipolar());
                self.pipes[c.pipe].ring[(self.ring_pos + c.delay) & RING_MASK] += v;
            }
        }
        self.crank = if next >= 720.0 { next - 720.0 } else { next };

        let (mut l, mut r) = (0.0, 0.0);
        for p in self.pipes.iter_mut() {
            // A flame shoots out and dies in simulation time, so it lingers in slow motion.
            p.flame *= self.flame_decay_s;
            let mut x = p.ring[self.ring_pos];
            p.ring[self.ring_pos] = 0.0;
            let pop = if p.pop > 1e-4 {
                let v = p.pop * (0.6 * self.rng.bipolar() + 0.4);
                p.pop *= self.pop_decay;
                v
            } else {
                p.pop = 0.0;
                0.0
            };
            x += 1.5 * pop + 1e-18;
            let d = p.wg[p.pos];
            let y = x + self.reflect * p.damp.process(d);
            p.wg[p.pos] = y;
            p.pos += 1;
            if p.pos == p.wg.len() {
                p.pos = 0;
            }
            let o = p.muf_b.process(p.muf_a.process(y)) + p.body.process(y) * self.body_gain + 0.25 * pop;
            l += o * p.pan_l;
            r += o * p.pan_r;
        }
        self.ring_pos = (self.ring_pos + 1) & RING_MASK;
        (l * self.gain, r * self.gain)
    }

    /// Explosion: a falling low thump, the blast itself, a long rumble and debris hitting metal.
    fn boom(&mut self) -> f32 {
        let fs = self.fs;
        let t = self.boom_t;
        let attack = (t / 0.003).min(1.0);
        let f = 28.0 + 75.0 * (-t / 0.09).exp();
        self.boom_ph = (self.boom_ph + f / fs).fract();
        let thump = (self.boom_ph * TAU).sin() * (-t / 0.4).exp() * 0.9;
        let blast = self.boom_lp.process(self.rng.bipolar()) * (-t / 0.2).exp() * 2.2;
        let rumble = self.boom_rumble.process(self.rng.bipolar()) * (-t / 1.5).exp() * 5.0;
        let mut clank = 0.0;
        for &(t0, f, a) in &self.clanks {
            // Hits happen in simulation time, but the metal rings at its real pitch.
            let d = (t - t0) / self.scale;
            if (0.0..0.6).contains(&d) {
                clank += a * (-d / 0.07).exp() * ((TAU * f * d).sin() + 0.5 * (TAU * f * 2.76 * d).sin());
            }
        }
        self.boom_t += self.scale / fs;
        if self.boom_t > 5.0 {
            self.boom_t = -1.0;
        }
        (thump + blast) * attack + rumble + clank
    }

    pub fn sample(&mut self, i: &SynthInput) -> (f32, f32) {
        let fs = self.fs;
        let (ex_l, ex_r) = self.exhaust(i);

        // Mechanical clatter: valvetrain and injectors, diesel knock.
        let mut clat = 0.0;
        for c in self.cyls.iter_mut() {
            clat += c.clat;
            c.clat *= self.clat_decay;
        }
        let mech = self.clat_hp.process(self.rng.bipolar()) * clat * self.clatter * 0.35;

        let mut extra = mech;

        if self.turbo {
            let f = 1800.0 + 7500.0 * i.boost;
            self.whistle_ph = (self.whistle_ph + f / fs).fract();
            if self.turbo_sound != TurboSound::Off {
                extra += (self.whistle_ph * TAU).sin() * 0.012 * i.boost * (0.3 + 0.7 * i.throttle);
            }
        }
        // Compressor surge: without a blow-off valve the trapped boost pushes back through the
        // compressor in bursts that slow down as the pressure falls.
        if self.flutter_env > 1e-3 {
            let f = (8.0 + 18.0 * self.flutter_env) * self.scale;
            self.flutter_ph = (self.flutter_ph + f / fs).fract();
            let s = (self.flutter_ph * TAU).sin().max(0.0);
            let burst = s * s * s * s;
            let air = self.flutter_bp.process(self.rng.bipolar()) * 0.7 + self.flutter_bp2.process(self.rng.bipolar()) * 0.35;
            let tone = (self.whistle_ph * TAU).sin() * 0.25;
            extra += (air * 2.6 + tone) * burst * self.flutter_env;
            self.flutter_env *= self.flutter_decay_s;
        }
        let bov_noise = self.bov_bp.process(self.rng.bipolar());
        if self.bov_env > 1e-4 {
            extra += bov_noise * self.bov_env * 0.6;
            self.bov_env *= self.bov_decay_s;
        }

        if i.cranking {
            let f = 25.0 + i.rpm * 0.15;
            self.starter_ph = (self.starter_ph + f / fs).fract();
            let saw = 2.0 * self.starter_ph - 1.0;
            let whine = (self.starter_ph * 9.0 * TAU).sin();
            extra += self.starter_lp.process(saw) * 0.12 + whine * 0.025;
        }

        let grind_noise = self.grind_bp.process(self.rng.bipolar());
        if self.grind_env > 1e-4 {
            self.grind_ph = (self.grind_ph + 47.0 * self.scale / fs).fract();
            extra += grind_noise * self.grind_env * (0.6 + 0.4 * (self.grind_ph * TAU).sin()) * 0.9;
            self.grind_env *= self.grind_decay_s;
        }

        // Gear engaging: a dull knock through the shafts and a metallic click of the dog teeth.
        // An impact, so it keeps its real duration and pitch in slow motion.
        if self.clunk_t < 0.15 {
            let t = self.clunk_t;
            let knock = (TAU * 85.0 * t).sin() * (-t / 0.035).exp();
            let click = self.clunk_bp.process(self.rng.bipolar()) * (-t / 0.008).exp() * 2.5;
            let ring = (TAU * 1270.0 * t).sin() * (-t / 0.025).exp() * 0.25;
            extra += (knock + click + ring) * self.clunk_amp;
            self.clunk_t += 1.0 / fs;
        }

        if i.shaft_rps > 0.0 {
            self.whine_ph = (self.whine_ph + i.shaft_rps * 23.0 / fs).fract();
            extra += (self.whine_ph * TAU).sin() * 0.004 * self.whine * (0.3 + i.load);
        }

        if self.boom_t >= 0.0 {
            extra += self.boom() * self.boom_ref * BOOM_GAIN;
        }

        // In slow motion the air passes as slowly as everything else.
        let v = i.speed * self.scale;
        if self.retune_ctr == 0 {
            // Slower air sounds softer: less hiss, more whoosh.
            self.wind.retune(fs, 200.0 + 400.0 * (v / 50.0).min(1.0));
        }
        self.retune_ctr = (self.retune_ctr + 1) % 32;
        let sp = (v / 60.0).min(1.6);
        let wind = self.wind.process(self.rng.bipolar()) * 0.35 * sp * sp;
        let road = self.road.process(self.rng.bipolar()) * 0.5 * sp;
        extra += wind + road;

        let l = self.dc_l.process(ex_l + extra);
        let r = self.dc_r.process(ex_r + extra);
        let (l, r) = (l.tanh(), r.tanh());
        self.ms += self.ms_a * (0.5 * (l * l + r * r) - self.ms);
        (l, r)
    }
}

