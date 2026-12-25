//! Engine and drivetrain physics. Runs at audio rate inside the audio callback, so the sound
//! and the simulation share one clock.

use crate::engines::{self, EngineSpec};
use crate::shared::{Drivetrain, EngineState, Hint, Shared, TurboSound};
use crate::synth::{Synth, SynthInput};
use std::f32::consts::{PI, TAU};
use std::sync::Arc;
use std::sync::atomic::Ordering::Relaxed;

const RAD_TO_RPM: f32 = 60.0 / TAU;
const RAD_TO_DEG: f32 = 180.0 / PI;

/// Clutch pedal position at which the clutch starts to bite.
const BITE: f32 = 0.85;

/// Clutch pedal position (1 = pressed) to engagement (1 = fully closed). The plate's cushion
/// springs make it bite gently at first: the first third of the travel past the bite point
/// passes only a few percent of the clutch's capacity, so it can be slipped to pull away.
fn engagement(pedal: f32) -> f32 {
    let t = ((BITE - pedal) / (BITE - 0.05)).clamp(0.0, 1.0);
    t * t * t
}

fn approach(x: f32, target: f32, up: f32, down: f32, dt: f32) -> f32 {
    if target > x {
        (x + up * dt).min(target)
    } else {
        (x - down * dt).max(target)
    }
}

#[derive(Default)]
struct State {
    /// Crank speed, rad/s.
    omega: f32,
    /// Speed of the load's output shaft (wheels, propeller), rad/s.
    w_out: f32,
    /// 0 = neutral.
    gear: usize,
    throttle: f32,
    /// Clutch pedal as the driver works it.
    clutch: f32,
    /// Clutch position the quickshifter holds on top of the pedal.
    clutch_auto: f32,
    brake: f32,
    /// Manifold filling, follows the throttle plate with a short lag.
    map: f32,
    boost: f32,
    idle_i: f32,
    running: bool,
    cranking: bool,
    crank_time: f32,
    run_time: f32,
    stalled: bool,
    limiter_cut: bool,
    fuel_cut: bool,
    lift_time: f32,
    /// The quickshifter cuts the ignition during an upshift.
    shift_cut: bool,
    throttle_was_open: bool,
    /// The engine overrevved and destroyed itself.
    blown: bool,
    /// Simulation seconds since it blew.
    blown_t: f32,
    /// Damage from overrevving, 0..1; the engine lets go at 1.
    strain: f32,
    /// Gear change run by the quickshifter, if one is under way.
    quickshift: Option<Quickshift>,
    /// Shift requests that arrived during a quickshift or the rest after it, run afterwards.
    queued_shifts: i32,
    /// Simulation seconds before the quickshifter takes the next gear change.
    shift_rest: f32,
    /// Share of the engine's torque the traction control allows, 0..1.
    tc: f32,
    /// Smoothed steering-wheel input, -1..1.
    steering: f32,
}

/// Pause after a quickshift before the next one starts, in simulation seconds. Without it a
/// burst of shift requests would run through the gears faster than any real gearbox.
const SHIFT_REST: f32 = 0.2;

/// Loudness of the clunk when a gear engages, relative to the engine: the quickshifter slams
/// it in, the driver's hand on the lever is gentler.
const CLUNK_QUICKSHIFT: f32 = 1.2;
const CLUNK_MANUAL: f32 = 0.8;
const CLUNK_NEUTRAL: f32 = 0.4;

/// A gear change run by the quickshifter. It opens the clutch, brings the engine towards the
/// speed of the new gear (ignition cut going up, throttle blip going down), changes gear and
/// closes the clutch again. It runs in simulation time, so it slows down in slow motion.
#[derive(Clone, Copy)]
struct Quickshift {
    target: usize,
    /// Simulation seconds since it started.
    t: f32,
    /// Total duration in simulation seconds.
    dur: f32,
}

impl Quickshift {
    /// Share of the duration at which the gear changes: the clutch is fully open by then.
    const SWAP: f32 = 0.4;

    /// Clutch position at this moment (1 = open): opening, held open, closing.
    fn clutch(&self) -> f32 {
        let x = self.t / self.dur;
        if x < 0.25 {
            x / 0.25
        } else if x < 0.55 {
            1.0
        } else {
            ((1.0 - x) / 0.45).max(0.0)
        }
    }
}

/// Gains of the idle speed control, throttle per relative speed error (and per second).
const IDLE_KP: f32 = 1.5;
const IDLE_KI: f32 = 0.6;
/// Idle speed relative to the normal one while the clutch slips to pull away.
const ANTI_STALL: f32 = 1.25;

/// Simulation seconds an engine survives just past its critical speed.
const FAILURE_DELAY: f32 = 0.6;

/// Driver-selectable options, read once per audio buffer.
struct Options {
    pops: bool,
    limiter: bool,
    quickshift: bool,
    traction: bool,
    rain: bool,
    tread_remaining: f32,
    water_depth_mm: f32,
}

pub struct Sim {
    shared: Arc<Shared>,
    specs: Vec<EngineSpec>,
    idx: usize,
    fs: f32,
    dt: f32,
    st: State,
    synth: Synth,
    opts: Options,
    /// Simulation seconds per real second.
    scale: f32,
    /// Simulation clock in seconds.
    time: f64,
}

impl Sim {
    fn drivetrain_grip(drivetrain: i32, load_grip: f32) -> f32 {
        match Drivetrain::from_i32(drivetrain) {
            Drivetrain::Fwd => load_grip * 0.55,
            Drivetrain::Rwd => load_grip * 0.55,
            Drivetrain::Awd => load_grip,
        }
    }

    pub fn new(shared: Arc<Shared>, fs: f32) -> Self {
        let specs = engines::all();
        let idx = shared.engine.load(Relaxed).min(specs.len() - 1);
        let synth = Synth::new(&specs[idx], fs);
        let opts = Options {
            pops: true,
            limiter: true,
            quickshift: false,
            traction: true,
            rain: false,
            tread_remaining: 1.0,
            water_depth_mm: 3.0,
        };
        let mut sim = Self {
            shared,
            specs,
            idx,
            fs,
            dt: 1.0 / fs,
            st: State::default(),
            synth,
            opts,
            scale: 1.0,
            time: 0.0,
        };
        sim.reset();
        sim
    }

    /// Fresh car, standing in neutral, engine being started.
    fn reset(&mut self) {
        self.st = State {
            cranking: true,
            idle_i: 0.12,
            tc: 1.0,
            ..State::default()
        };
    }

    fn spec(&self) -> &EngineSpec {
        &self.specs[self.idx]
    }

    pub fn render(&mut self, out: &mut [f32], channels: usize) {
        let sh = self.shared.clone();
        let idx = sh.engine.load(Relaxed).min(self.specs.len() - 1);
        if idx != self.idx {
            self.idx = idx;
            self.synth = Synth::new(&self.specs[idx], self.fs);
            self.reset();
        }
        // Only a blown engine gets replaced; a working one keeps running as it is.
        if sh.repair.swap(false, Relaxed) && self.st.blown {
            self.reset();
        }
        self.opts = Options {
            pops: sh.pops_on.load(Relaxed),
            limiter: sh.limiter_on.load(Relaxed),
            quickshift: sh.quickshift_on.load(Relaxed),
            traction: sh.traction_on.load(Relaxed),
            rain: sh.rain_on.load(Relaxed),
            tread_remaining: sh.tread_remaining.load().clamp(0.0, 1.0),
            water_depth_mm: sh.water_depth_mm.load().clamp(0.0, 8.0),
        };
        self.synth.turbo_sound = TurboSound::from_i32(sh.turbo_sound.load(Relaxed));
        self.scale = sh.time_scale.load().clamp(0.001, 1.0);
        self.synth.set_time_scale(self.scale);
        if sh.ignition.swap(false, Relaxed) {
            self.toggle_ignition();
        }
        let mut shifts = sh.shift.swap(0, Relaxed);
        if self.st.quickshift.is_none() && self.st.shift_rest <= 0.0 {
            shifts += std::mem::take(&mut self.st.queued_shifts);
        }
        for _ in 0..shifts.unsigned_abs() {
            self.shift(shifts.signum());
        }

        let gas = sh.gas.load().clamp(0.0, 1.0);
        let clutch = sh.clutch.load().clamp(0.0, 1.0);
        let brake = sh.brake.load().clamp(0.0, 1.0);
        let clutch_by_key = sh.clutch_by_key.load(Relaxed);
        let vol = sh.volume.load();
        for frame in out.chunks_mut(channels.max(1)) {
            let inp = self.step(gas, clutch, brake, clutch_by_key);
            let (l, r) = self.synth.sample(&inp);
            if frame.len() == 1 {
                frame[0] = 0.5 * (l + r) * vol;
            } else {
                frame[0] = l * vol;
                frame[1] = r * vol;
                frame[2..].fill(0.0);
            }
        }
        self.publish();
    }

    fn publish(&self) {
        let s = &self.st;
        let sh = &self.shared;
        sh.rpm.store(s.omega * RAD_TO_RPM);
        sh.out_speed.store(s.w_out);
        sh.throttle_pos.store(s.throttle);
        sh.clutch_pos.store(s.clutch.max(s.clutch_auto));
        sh.brake_pos.store(s.brake);
        sh.boost.store(s.boost);
        sh.crank.store(self.synth.crank());
        sh.firing.store(
            s.running && !s.limiter_cut && !s.fuel_cut && !s.shift_cut && !s.blown,
            Relaxed,
        );
        sh.load.store(s.map);
        for (pipe, flame) in sh.flames.iter().enumerate() {
            flame.store(self.synth.flame(pipe));
        }
        sh.gear.store(s.gear as i32, Relaxed);
        let overrev = s.omega * RAD_TO_RPM > self.spec().limiter_rpm;
        sh.limiter.store(
            (s.limiter_cut && s.running) || (overrev && !s.blown),
            Relaxed,
        );
        let state = if s.blown {
            EngineState::Blown
        } else if s.cranking {
            EngineState::Cranking
        } else if s.running {
            EngineState::Running
        } else if s.stalled {
            EngineState::Stalled
        } else {
            EngineState::Off
        };
        sh.state.store(state as i32, Relaxed);
        sh.sim_time.store(self.time as f32);
        sh.blown_time.store(if s.blown { s.blown_t } else { -1.0 });
        sh.strain.store(if s.blown { 0.0 } else { s.strain });
    }

    fn toggle_ignition(&mut self) {
        let s = &mut self.st;
        if s.blown {
            self.shared.hint(Hint::Blown);
        } else if s.running || s.cranking {
            s.running = false;
            s.cranking = false;
            s.stalled = false;
        } else if s.gear > 0 && s.clutch < 0.65 {
            self.shared.hint(Hint::ClutchToStart);
        } else {
            s.cranking = true;
            s.crank_time = 0.0;
            s.stalled = false;
            s.idle_i = 0.12;
        }
    }

    fn shift(&mut self, dir: i32) {
        if self.st.quickshift.is_some() || self.st.shift_rest > 0.0 {
            self.st.queued_shifts += dir;
            return;
        }
        let n = self.spec().gearbox.gears.len() as i32;
        let target = (self.st.gear as i32 + dir).clamp(0, n) as usize;
        if target == self.st.gear {
            return;
        }
        // Pulling a gear out into neutral works without the clutch; engaging one does not,
        // unless the quickshifter changes from one gear to another.
        if target == 0 || self.st.clutch > 0.65 {
            self.st.gear = target;
            self.synth.trigger_clunk(if target == 0 {
                CLUNK_NEUTRAL
            } else {
                CLUNK_MANUAL
            });
        } else if self.opts.quickshift && self.st.gear > 0 {
            let spec = self.spec();
            let rpm_after = self.st.w_out * spec.gearbox.ratio(target) * RAD_TO_RPM;
            if rpm_after > spec.limiter_rpm {
                self.shared.hint(Hint::TooFastToDownshift);
            } else {
                let dur = spec.gearbox.shift_s;
                self.st.quickshift = Some(Quickshift {
                    target,
                    t: 0.0,
                    dur,
                });
            }
        } else {
            self.synth.trigger_grind();
            self.shared.hint(Hint::ClutchToShift);
        }
    }

    /// One sample of simulation, with the pedal positions the driver asks for (0..1).
    /// `clutch_by_key`: the clutch is worked by a key (0 or 1) rather than an analog control.
    fn step(&mut self, gas: f32, clutch: f32, brake: f32, clutch_by_key: bool) -> SynthInput {
        // Everything below runs in simulation time; slow motion shrinks the step.
        let dt = self.dt * self.scale;
        self.time += dt as f64;
        let e = &self.specs[self.idx];
        let s = &mut self.st;

        // Pedals move at finite speed and follow the driver in real time, also in slow motion.
        // An analog clutch follows the driver. A clutch key let go comes up quickly, except
        // when pulling away in first gear: then it comes up slowly through the friction zone,
        // which makes smooth starts possible with an on/off key. Without gas it lingers where
        // it starts to bite, as a driver's foot would: it waits while the engine bogs down and
        // comes up once the car rolls.
        s.throttle = approach(s.throttle, gas, 7.0, 9.0, self.dt);
        s.steering = approach(
            s.steering,
            self.shared.steering_input.load().clamp(-1.0, 1.0),
            2.5,
            2.5,
            self.dt,
        );
        let pulling_away = s.gear == 1 && s.w_out * e.gearbox.ratio(1) * RAD_TO_RPM < e.idle_rpm;
        let c_rate = if !clutch_by_key || clutch > 0.0 {
            9.0
        } else if !pulling_away || s.clutch > BITE || s.clutch < 0.12 {
            5.0
        } else if gas < 0.05 {
            if s.omega * RAD_TO_RPM > 0.85 * e.idle_rpm {
                0.3
            } else {
                0.0
            }
        } else {
            1.3
        };
        s.clutch = approach(s.clutch, clutch, c_rate, c_rate, self.dt);
        s.brake = approach(s.brake, brake, 4.0, 7.0, self.dt);

        let rpm = s.omega * RAD_TO_RPM;

        // Quickshifter: works the clutch on top of the pedal and changes gear once it is open.
        let mut shift_rpm = None;
        let mut clunk = false;
        s.shift_rest = (s.shift_rest - dt).max(0.0);
        if let Some(q) = &mut s.quickshift {
            q.t += dt;
            if q.t >= Quickshift::SWAP * q.dur && s.gear != q.target {
                s.gear = q.target;
                clunk = true;
            }
            s.clutch_auto = q.clutch();
            shift_rpm = Some(s.w_out * e.gearbox.ratio(q.target) * RAD_TO_RPM);
            if q.t >= q.dur {
                s.quickshift = None;
                s.clutch_auto = 0.0;
                s.shift_rest = SHIFT_REST;
            }
        }
        // Meanwhile it brings the engine towards the speed of the new gear: it cuts the ignition
        // above it (upshift) and blips the throttle below it (downshift).
        let (shift_cut, blip) = match shift_rpm {
            Some(want) => (
                rpm > 1.02 * want,
                ((0.98 * want - rpm) / (0.08 * want.max(100.0))).clamp(0.0, 1.0),
            ),
            None => (false, 0.0),
        };
        s.shift_cut = shift_cut;

        // Overrevving destroys the engine, however it got there (limiter off, or a downshift
        // that lets the wheels drive the crank past its limit). It holds out for a moment,
        // shorter the further past the critical speed it runs, and recovers below it.
        let mut explode = false;
        if s.blown {
            s.blown_t += dt;
        } else {
            let over = rpm / e.critical_rpm() - 1.0;
            s.strain = if over > 0.0 {
                s.strain + dt * (1.0 + 4.0 * over) / FAILURE_DELAY
            } else {
                (s.strain - dt / FAILURE_DELAY).max(0.0)
            };
            if s.strain >= 1.0 {
                s.blown = true;
                s.running = false;
                s.cranking = false;
                explode = true;
            }
        }

        // Starter motor
        let mut t_start = 0.0;
        if s.cranking {
            s.crank_time += dt;
            t_start = e.starter_torque() * (1.0 - rpm / 300.0).max(0.0);
            if s.crank_time > 0.35 && rpm > 150.0 {
                s.cranking = false;
                s.running = true;
                s.run_time = 0.0;
            } else if s.crank_time > 2.5 {
                s.cranking = false;
            }
        }
        if s.running {
            s.run_time += dt;
            if s.run_time > 0.4 && rpm < 0.35 * e.idle_rpm {
                s.running = false;
                s.stalled = true;
                self.shared.hint(Hint::Stalled);
            }
        }

        // Idle speed control (PI), only while the driver is off the gas. It also catches the
        // engine when the clutch pulls it down, and while the clutch slips to pull away it
        // raises the idle a little (anti-stall), so the car pulls away without gas.
        let eng = engagement(s.clutch.max(s.clutch_auto));
        let slipping = s.gear > 0 && eng > 0.0 && s.w_out * e.gearbox.ratio(s.gear) < 0.9 * s.omega;
        let idle_target = e.idle_rpm * if slipping { ANTI_STALL } else { 1.0 };
        let err = (idle_target - rpm) / e.idle_rpm;
        if s.running && s.throttle < 0.02 && !s.fuel_cut && err > -0.3 && err < 0.6 {
            s.idle_i = (s.idle_i + err * IDLE_KI * dt).clamp(0.0, 0.5);
        }
        let kp = if slipping { IDLE_KP * 2.5 } else { IDLE_KP };
        let idle_thr = if s.running {
            (s.idle_i + err * kp).clamp(0.0, if slipping { 1.0 } else { 0.9 })
        } else {
            0.0
        };
        let plate = s.throttle.max(idle_thr).max(blip);

        // Rev limiter with hysteresis, and fuel cut on overrun.
        if !self.opts.limiter {
            s.limiter_cut = false;
        } else if rpm > e.limiter_rpm {
            s.limiter_cut = true;
        } else if rpm < e.limiter_rpm - 150.0 {
            s.limiter_cut = false;
        }
        if s.throttle.max(blip) >= 0.02 || rpm < e.idle_rpm + 350.0 {
            s.fuel_cut = false;
        } else if rpm > e.idle_rpm + 700.0 {
            s.fuel_cut = true;
        }
        s.lift_time = if s.throttle < 0.02 {
            s.lift_time + dt
        } else {
            0.0
        };

        s.map += (plate - s.map) * (dt / 0.045).min(1.0);

        let combust = s.running && !s.limiter_cut && !s.fuel_cut && !shift_cut;
        let mut lift = None;
        let turbo_factor = if let Some(t) = &e.turbo {
            let spool = ((rpm - t.spool_start) / (t.spool_full - t.spool_start)).clamp(0.0, 1.0);
            let target = if combust { s.map * spool } else { 0.0 };
            let tau = if target > s.boost { 0.55 } else { 0.35 };
            s.boost += (target - s.boost) * dt / tau;
            if s.throttle > 0.6 {
                s.throttle_was_open = true;
            } else if s.throttle < 0.15 && s.throttle_was_open {
                s.throttle_was_open = false;
                if s.boost > 0.3 {
                    lift = Some(s.boost);
                    s.boost *= 0.6;
                }
            }
            t.na_frac + (1.0 - t.na_frac) * s.boost
        } else {
            1.0
        };

        let load = &e.load;
        let drivetrain = self.shared.drivetrain.load(Relaxed);
        let speed = load.passing_speed(s.w_out);
        let steering_angle = load.steering_angle(speed, s.steering);
        self.shared.steering_angle.store(steering_angle);
        let tire_grip = load.grip_at(
            speed,
            self.opts.rain,
            self.opts.tread_remaining,
            self.opts.water_depth_mm,
        );

        // Traction control: while the tyres spin (the clutch holds, but the engine runs ahead of
        // the wheels because they cannot take its torque), it takes torque away until they grip.
        let wheelspin = if self.opts.traction && s.gear > 0 {
            let ratio = e.gearbox.ratio(s.gear);
            let w_d = s.w_out * ratio;
            let tyre_limited =
                e.clutch_capacity() * eng > Self::drivetrain_grip(drivetrain, tire_grip) / ratio;
            // Relative slip; at low speed a margin of some 1000 rpm, so it does not bog the
            // engine down when pulling away.
            if tyre_limited {
                (s.omega - w_d) / w_d.max(110.0)
            } else {
                0.0
            }
        } else {
            0.0
        };
        // It lets the tyres slip a few percent, where they grip best.
        let tc_target = (1.0 - (wheelspin - 0.03) * 20.0).clamp(0.0, 1.0);
        let tau = if tc_target < s.tc { 0.02 } else { 0.15 };
        s.tc += (tc_target - s.tc) * (dt / tau).min(1.0);

        // Engine torque
        let fric = e.friction(rpm);
        let pump = e.pumping(rpm) * (1.0 - s.map);
        let spin = (s.omega / 20.0).min(1.0);
        let t_comb = if combust {
            (e.torque_at(rpm) + fric) * s.map * turbo_factor * s.tc
        } else {
            0.0
        };
        // A destroyed engine seizes.
        let t_seize = if s.blown {
            3.0 * e.max_torque() * (s.omega / 5.0).min(1.0)
        } else {
            0.0
        };
        let t_e = t_comb + t_start - (fric + pump) * spin - t_seize;

        // Drivetrain. The clutch transmits whatever torque keeps both sides at the same speed,
        // up to its capacity; beyond that it slips. The load is seen through the gear ratio.
        let cornering_drag = load.cornering_drag(speed, steering_angle, tire_grip);
        let t_load = load.drag(s.w_out, s.brake) + cornering_drag;
        let (t_clutch, ratio) = if s.gear > 0 {
            let ratio = e.gearbox.ratio(s.gear);
            let i_d = load.inertia() / (ratio * ratio);
            let w_d = s.w_out * ratio;
            let t_d = -t_load / ratio;
            // Clutch capacity, and the load's grip seen from the engine: beyond it the wheels spin.
            let cap = (e.clutch_capacity() * eng)
                .min(Self::drivetrain_grip(drivetrain, tire_grip) / ratio);
            let lock = (s.omega - w_d + dt * (t_e / e.inertia - t_d / i_d))
                / (dt * (1.0 / e.inertia + 1.0 / i_d));
            (lock.clamp(-cap, cap), ratio)
        } else {
            (0.0, 0.0)
        };
        s.omega = (s.omega + dt * (t_e - t_clutch) / e.inertia).max(0.0);
        s.w_out = (s.w_out + dt * (t_clutch * ratio - t_load) / load.inertia()).max(0.0);

        // Pops happen whether or not they are heard: the 3D view shows them as flames.
        let pops = if s.running
            && (s.fuel_cut || s.limiter_cut || shift_cut)
            && rpm > 0.45 * e.redline_rpm
        {
            let fade = if s.limiter_cut {
                0.5
            } else {
                (1.0 - s.lift_time / 2.5).max(0.0)
            };
            e.sound.pops * fade
        } else {
            0.0
        };
        let inp = SynthInput {
            dtheta: s.omega * dt * RAD_TO_DEG,
            dtheta_real: s.omega * self.dt * RAD_TO_DEG,
            rpm,
            rpm_frac: rpm / e.redline_rpm,
            combust,
            load: (s.map * turbo_factor).clamp(0.0, 1.0),
            throttle: s.throttle,
            boost: s.boost,
            speed: load.passing_speed(s.w_out),
            shaft_rps: if s.gear > 0 && eng > 0.5 {
                s.w_out * e.gearbox.final_drive / TAU
            } else {
                0.0
            },
            cranking: s.cranking,
            pops,
            pops_audible: self.opts.pops,
        };
        if let Some(b) = lift {
            self.synth.trigger_lift(b);
        }
        if clunk {
            self.synth.trigger_clunk(CLUNK_QUICKSHIFT);
        }
        if explode {
            self.synth.trigger_explosion();
        }
        inp
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const FS: f32 = 48_000.0;
    const BLOCK: usize = 480;

    struct Run {
        sim: Sim,
        sh: Arc<Shared>,
        buf: Vec<f32>,
        t: f32,
        peak: f32,
        acc: f64,
        n: usize,
    }

    impl Run {
        fn new(idx: usize) -> Self {
            let sh = Arc::new(Shared::new());
            sh.engine.store(idx, Relaxed);
            sh.volume.store(1.0);
            Self {
                sim: Sim::new(sh.clone(), FS),
                sh,
                buf: vec![0.0; BLOCK * 2],
                t: 0.0,
                peak: 0.0,
                acc: 0.0,
                n: 0,
            }
        }

        fn run(&mut self, secs: f32) {
            let blocks = (secs * FS / BLOCK as f32) as usize;
            for _ in 0..blocks {
                self.sim.render(&mut self.buf, 2);
                for &x in &self.buf {
                    assert!(x.is_finite(), "non-finite sample");
                    self.peak = self.peak.max(x.abs());
                    self.acc += (x * x) as f64;
                    self.n += 1;
                }
                self.t += BLOCK as f32 / FS;
            }
        }

        fn take_rms(&mut self) -> f32 {
            let r = (self.acc / self.n.max(1) as f64).sqrt() as f32;
            self.acc = 0.0;
            self.n = 0;
            r
        }

        fn rpm(&self) -> f32 {
            self.sh.rpm.load()
        }

        /// What the load's gauge shows (km/h, propeller rpm).
        fn reading(&self) -> f32 {
            self.sim.spec().load.reading(self.sh.out_speed.load())
        }
    }

    #[test]
    fn idles_starts_and_accelerates() {
        for (idx, spec) in engines::all().iter().enumerate() {
            let mut r = Run::new(idx);
            r.run(3.0);
            r.take_rms();
            r.run(1.0);
            let idle_rms = r.take_rms();
            let idle = r.rpm();
            assert_eq!(
                r.sh.state.load(Relaxed),
                EngineState::Running as i32,
                "{} not running",
                spec.name.en
            );
            assert!(
                (idle - spec.idle_rpm).abs() < 0.12 * spec.idle_rpm,
                "{}: idle at {idle}",
                spec.name.en
            );

            // Launch in first gear and run through the gears.
            r.sh.clutch.store(1.0);
            r.run(0.3);
            r.sh.shift.store(1, Relaxed);
            r.sh.gas.store(1.0);
            r.run(0.3);
            r.sh.clutch.store(0.0);
            // Up to 40 % of the load's gauge: 100 km/h or so for a car.
            let gauge = spec.load.gauge();
            let target = 0.4 * gauge.max;
            let t0 = r.t;
            let mut t_target = None;
            let mut gas_rms = 0.0;
            while r.t - t0 < 30.0 {
                r.run(0.05);
                if t_target.is_none() && r.reading() >= target {
                    t_target = Some(r.t - t0);
                }
                assert_ne!(
                    r.sh.state.load(Relaxed),
                    EngineState::Stalled as i32,
                    "{} stalled",
                    spec.name.en
                );
                let gear = r.sh.gear.load(Relaxed) as usize;
                let engaged = r.sh.clutch_pos.load() < 0.02;
                if engaged && r.rpm() > 0.95 * spec.redline_rpm && gear < spec.gearbox.gears.len() {
                    gas_rms = r.take_rms();
                    r.sh.gas.store(0.0);
                    r.sh.clutch.store(1.0);
                    r.run(0.15);
                    r.sh.shift.store(1, Relaxed);
                    r.run(0.1);
                    r.sh.clutch.store(0.0);
                    r.sh.gas.store(1.0);
                }
            }
            let reached = r.reading();
            println!(
                "{:<21} idle {:>5.0} rpm  to {:>4.0} {:<5} {:>5.1} s  after 30 s: {:>4.0} in gear {}  rms idle {:.3} wot {:.3}  peak {:.2}",
                spec.name.en,
                idle,
                target,
                gauge.unit.en,
                t_target.unwrap_or(f32::NAN),
                reached,
                r.sh.gear.load(Relaxed),
                idle_rms,
                gas_rms,
                r.peak
            );
            assert!(
                t_target.is_some(),
                "{} never reached {target} {}",
                spec.name.en,
                gauge.unit.en
            );
        }
    }

    /// A new engine is only fitted after a failure; asking for one in normal driving changes
    /// nothing.
    #[test]
    fn repair_only_after_failure() {
        let mut r = Run::new(5);
        r.run(3.0);
        r.sh.clutch.store(1.0);
        r.run(0.3);
        r.sh.shift.store(1, Relaxed);
        r.sh.gas.store(1.0);
        r.run(0.3);
        r.sh.clutch.store(0.0);
        r.run(2.0);
        let rpm = r.rpm();
        r.sh.repair.store(true, Relaxed);
        r.run(0.1);
        assert_eq!(r.sh.gear.load(Relaxed), 1, "repair reset the gearbox");
        assert!(
            r.rpm() > 0.9 * rpm,
            "repair reset the engine: {rpm} -> {}",
            r.rpm()
        );
        assert!(!r.sh.repair.load(Relaxed), "request left pending");
    }

    /// Lifting off at high revs pops; with the pop sound switched off the flames still show.
    #[test]
    fn flames_without_pop_sound() {
        let mut r = Run::new(5);
        r.sh.pops_on.store(false, Relaxed);
        r.run(3.0);
        r.sh.gas.store(1.0);
        while r.rpm() < 0.9 * r.sim.spec().redline_rpm {
            assert!(r.t < 10.0, "never revved up");
            r.run(0.01);
        }
        r.sh.gas.store(0.0);
        let mut flame = 0.0f32;
        for _ in 0..100 {
            r.run(0.01);
            flame = flame.max(r.sh.flames[0].load()).max(r.sh.flames[1].load());
        }
        assert!(flame > 0.3, "no flames on overrun: {flame}");
    }

    /// Full throttle in first gear: with traction control the engine stays with the wheels, so
    /// on the limiter the car stops gaining speed. Without it the tyres spin up to the limiter
    /// while the car is still slow.
    #[test]
    fn traction_control_keeps_engine_with_wheels() {
        for traction in [true, false] {
            let mut r = Run::new(5);
            r.sh.traction_on.store(traction, Relaxed);
            r.run(3.0);
            r.sh.clutch.store(1.0);
            r.run(0.3);
            r.sh.shift.store(1, Relaxed);
            r.sh.gas.store(1.0);
            r.run(0.3);
            r.sh.clutch.store(0.0);
            r.run(1.5);
            let wheels = r.sh.out_speed.load() * r.sim.spec().gearbox.ratio(1) * RAD_TO_RPM;
            let slip = r.rpm() / wheels - 1.0;
            if traction {
                assert!(slip < 0.08, "engine {} rpm, wheels {wheels} rpm", r.rpm());
            } else {
                assert!(
                    slip > 0.5,
                    "no wheelspin without traction control: engine {} rpm, wheels {wheels} rpm",
                    r.rpm()
                );
            }
        }
    }

    /// Every engine pulls away without gas: with the clutch key let go (it then comes up by
    /// itself), and with an analog clutch let up evenly over two seconds. Let up within a tenth
    /// of a second, the engine stalls.
    #[test]
    fn pulls_away_without_gas() {
        let start = |idx: usize, by_key: bool| {
            let mut r = Run::new(idx);
            r.sh.clutch_by_key.store(by_key, Relaxed);
            r.run(3.0);
            r.sh.clutch.store(1.0);
            r.run(0.3);
            r.sh.shift.store(1, Relaxed);
            r.run(0.2);
            r
        };
        let let_up = |r: &mut Run, secs: f32| {
            let steps = (secs / 0.01) as usize;
            for k in 0..steps {
                r.sh.clutch.store(1.0 - (k + 1) as f32 / steps as f32);
                r.run(0.01);
            }
        };
        for (idx, spec) in engines::all().iter().enumerate() {
            for (how, by_key) in [("key", true), ("analog", false)] {
                let mut r = start(idx, by_key);
                if by_key {
                    r.sh.clutch.store(0.0);
                } else {
                    let_up(&mut r, 2.0);
                }
                r.run(4.0);
                assert_eq!(
                    r.sh.state.load(Relaxed),
                    EngineState::Running as i32,
                    "{} stalled ({how})",
                    spec.name.en
                );
                let wheels = r.sh.out_speed.load() * spec.gearbox.ratio(1) * RAD_TO_RPM;
                assert!(
                    wheels > 0.8 * spec.idle_rpm,
                    "{} did not pull away ({how}): wheels at {wheels} rpm",
                    spec.name.en
                );
            }
        }

        let mut r = start(5, false);
        let_up(&mut r, 0.1);
        r.run(3.0);
        assert_eq!(r.sh.state.load(Relaxed), EngineState::Stalled as i32);
    }

    /// A clutch key let go comes up slowly only when pulling away in first gear; when changing
    /// gear on the move it comes up quickly.
    #[test]
    fn key_clutch_is_slow_only_pulling_away() {
        let mut r = Run::new(5);
        r.run(3.0);
        r.sh.clutch.store(1.0);
        r.run(0.3);
        r.sh.shift.store(2, Relaxed);
        r.run(0.1);
        r.sim.st.w_out = 60.0 / r.sim.spec().load.reading(1.0);
        r.sh.clutch.store(0.0);
        r.run(0.3);
        assert!(
            r.sh.clutch_pos.load() < 0.01,
            "clutch still at {} after an upshift",
            r.sh.clutch_pos.load()
        );
    }

    #[test]
    fn brake_in_gear_stalls() {
        let mut r = Run::new(5);
        r.run(3.0);
        r.sh.clutch.store(1.0);
        r.run(0.3);
        r.sh.shift.store(1, Relaxed);
        r.run(0.1);
        r.sh.brake.store(1.0);
        r.sh.clutch.store(0.0);
        r.run(3.0);
        assert_eq!(r.sh.state.load(Relaxed), EngineState::Stalled as i32);
    }

    /// Without the limiter every engine can rev itself to death in neutral. The explosion is
    /// about as loud as the engine at full revs, not louder.
    #[test]
    fn overrev_explodes_at_engine_loudness() {
        for (idx, spec) in engines::all().iter().enumerate() {
            let mut r = Run::new(idx);
            r.sh.limiter_on.store(false, Relaxed);
            r.run(3.0);
            r.sh.gas.store(1.0);
            let mut last = Vec::new();
            while r.sh.state.load(Relaxed) != EngineState::Blown as i32 {
                assert!(
                    r.t < 20.0,
                    "{} never reached {} rpm (stuck at {})",
                    spec.name.en,
                    spec.critical_rpm(),
                    r.rpm()
                );
                r.take_rms();
                r.run(0.05);
                last.push(r.take_rms());
            }
            let engine_rms = last.iter().rev().take(6).sum::<f32>() / 6.0;
            r.sh.gas.store(0.0);
            r.run(0.5);
            let boom_rms = r.take_rms();
            r.run(1.5);
            println!(
                "{:<20} blew at {:>5.0}: engine {:.3}  boom {:.3}  rpm after {:.0}",
                spec.name.en,
                spec.critical_rpm(),
                engine_rms,
                boom_rms,
                r.rpm()
            );
            assert!(
                boom_rms <= engine_rms * 1.05 && boom_rms > engine_rms * 0.5,
                "{}: boom {boom_rms} vs engine {engine_rms}",
                spec.name.en
            );
            assert!(r.rpm() < 1.0, "{} did not seize", spec.name.en);

            // Starting a blown engine does nothing; a new engine runs again.
            r.sh.ignition.store(true, Relaxed);
            r.run(1.0);
            assert_eq!(r.sh.state.load(Relaxed), EngineState::Blown as i32);
            r.sh.repair.store(true, Relaxed);
            r.run(3.0);
            assert_eq!(r.sh.state.load(Relaxed), EngineState::Running as i32);
        }
    }

    /// Past the critical speed the engine holds out for a moment before it lets go.
    #[test]
    fn overrev_fails_after_a_delay() {
        let mut r = Run::new(5);
        let crit = r.sim.spec().critical_rpm();
        r.sh.limiter_on.store(false, Relaxed);
        r.run(3.0);
        r.sh.gas.store(1.0);
        while r.rpm() < crit {
            assert!(r.t < 20.0, "never reached {crit} rpm");
            r.run(0.01);
        }
        let over_at = r.t;
        while r.sh.state.load(Relaxed) != EngineState::Blown as i32 {
            r.run(0.01);
        }
        let delay = r.t - over_at;
        assert!(
            delay > 0.3 && delay < 0.7,
            "blew {delay} s after passing {crit} rpm"
        );
    }

    #[test]
    fn money_shift_blows_the_engine() {
        let mut r = Run::new(5);
        r.run(3.0);
        r.sh.clutch.store(1.0);
        r.run(0.3);
        r.sh.shift.store(4, Relaxed);
        r.run(0.1);
        // 200 km/h; `reading` is proportional to the shaft speed.
        r.sim.st.w_out = 200.0 / r.sim.spec().load.reading(1.0);
        r.sh.shift.store(-3, Relaxed);
        r.run(0.1);
        r.sh.clutch.store(0.0);
        // The clutch takes about a second to bite, then the engine holds out for a moment.
        r.run(2.0);
        assert_eq!(r.sh.state.load(Relaxed), EngineState::Blown as i32);
    }

    /// In 1/20 slow motion the engine still idles, and simulation time runs 20 times slower.
    #[test]
    fn slow_motion() {
        let mut r = Run::new(5);
        r.run(3.0);
        r.sh.time_scale.store(0.05);
        let t0 = r.sh.sim_time.load();
        r.run(4.0);
        let elapsed = r.sh.sim_time.load() - t0;
        assert!((elapsed - 0.2).abs() < 0.01, "sim time advanced {elapsed}");
        assert_eq!(r.sh.state.load(Relaxed), EngineState::Running as i32);
        assert!(
            (r.rpm() - 650.0).abs() < 80.0,
            "idle in slow motion at {}",
            r.rpm()
        );

        // The pedal follows in real time, the engine revs up 20 times slower.
        r.sh.gas.store(1.0);
        r.run(0.3);
        assert!(r.sh.throttle_pos.load() > 0.99, "gas pedal slowed down");
        r.sh.clutch.store(1.0);
        r.run(0.2);
        assert!(r.sh.clutch_pos.load() > 0.99, "clutch pedal slowed down");
        r.sh.clutch.store(0.0);
        r.run(0.7);
        assert!(
            r.rpm() < 2000.0,
            "revved too fast in slow motion: {}",
            r.rpm()
        );
    }

    #[test]
    fn shifting_without_clutch_is_refused() {
        let mut r = Run::new(1);
        r.run(3.0);
        r.sh.shift.store(1, Relaxed);
        r.run(0.1);
        assert_eq!(r.sh.gear.load(Relaxed), 0);
        assert_eq!(r.sh.hint_code.load(Relaxed), Hint::ClutchToShift as u32);
    }

    /// With the quickshifter, gear changes work with the throttle held and no clutch, take
    /// as long as the preset says, and bring the engine to the speed of the new gear.
    #[test]
    fn quickshift_up_and_down() {
        for (idx, spec) in engines::all().iter().enumerate() {
            let mut r = Run::new(idx);
            r.sh.quickshift_on.store(true, Relaxed);
            r.run(3.0);
            // Pulling away still needs the clutch.
            r.sh.shift.store(1, Relaxed);
            r.run(0.1);
            assert_eq!(
                r.sh.gear.load(Relaxed),
                0,
                "{}: engaged first gear without clutch",
                spec.name.en
            );
            r.sh.clutch.store(1.0);
            r.run(0.3);
            r.sh.shift.store(1, Relaxed);
            r.sh.gas.store(1.0);
            r.run(0.3);
            r.sh.clutch.store(0.0);
            // Revved up in first gear, clutch closed and the wheels gripping.
            let in_first = |r: &Run| r.sh.out_speed.load() * spec.gearbox.ratio(1) * RAD_TO_RPM;
            while r.rpm() < 0.85 * spec.redline_rpm
                || r.sh.clutch_pos.load() > 0.0
                || r.rpm() > 1.02 * in_first(&r)
            {
                assert!(r.t < 30.0, "{} never revved up in first gear", spec.name.en);
                r.run(0.01);
            }

            // Upshift with the throttle held.
            let t0 = r.t;
            r.sh.shift.store(1, Relaxed);
            r.run(0.01);
            let mut opened = false;
            while r.sh.gear.load(Relaxed) != 2 || r.sh.clutch_pos.load() > 0.0 {
                opened |= r.sh.clutch_pos.load() > 0.99;
                assert!(
                    r.t - t0 < spec.gearbox.shift_s + 0.05,
                    "{}: upshift took too long",
                    spec.name.en
                );
                r.run(0.01);
            }
            let took = r.t - t0;
            assert!(opened, "{}: clutch never opened", spec.name.en);
            assert!(
                took > 0.9 * spec.gearbox.shift_s - 0.01,
                "{}: upshift too quick ({took} s)",
                spec.name.en
            );
            // A big drop in revs makes the closed clutch slip for a moment before it locks.
            // Off the gas, so that wheelspin in second gear does not count as slip.
            r.sh.gas.store(0.0);
            r.run(0.3);
            let ratio = spec.gearbox.ratio(2);
            let synced = r.sh.out_speed.load() * ratio * RAD_TO_RPM;
            assert!(
                (r.rpm() - synced).abs() < 0.05 * synced,
                "{}: {} rpm, gear wants {synced}",
                spec.name.en,
                r.rpm()
            );
            assert_eq!(
                r.sh.state.load(Relaxed),
                EngineState::Running as i32,
                "{} stopped",
                spec.name.en
            );

            // Brake until first gear fits again, then shift down: the blip brings the engine up
            // to speed.
            r.sh.brake.store(1.0);
            while in_first(&r) > 0.7 * spec.redline_rpm {
                assert!(r.t < 60.0, "{} does not slow down", spec.name.en);
                r.run(0.01);
            }
            r.sh.brake.store(0.0);
            let before = r.rpm();
            r.sh.shift.store(-1, Relaxed);
            r.run(spec.gearbox.shift_s + 0.05);
            assert_eq!(
                r.sh.gear.load(Relaxed),
                1,
                "{}: downshift refused",
                spec.name.en
            );
            let synced = r.sh.out_speed.load() * spec.gearbox.ratio(1) * RAD_TO_RPM;
            assert!(
                r.rpm() > before && (r.rpm() - synced).abs() < 0.05 * synced,
                "{}: {} rpm after downshift, gear wants {synced}",
                spec.name.en,
                r.rpm()
            );
            println!(
                "{:<21} upshift {:.3} s, downshift {:.0} -> {:.0} rpm",
                spec.name.en,
                took,
                before,
                r.rpm()
            );
        }
    }

    /// The quickshifter refuses a downshift that would overrev the engine.
    #[test]
    fn quickshift_refuses_overrev() {
        let mut r = Run::new(5);
        r.sh.quickshift_on.store(true, Relaxed);
        r.run(3.0);
        r.sh.clutch.store(1.0);
        r.run(0.3);
        r.sh.shift.store(4, Relaxed);
        r.run(0.1);
        r.sh.clutch.store(0.0);
        r.run(1.5);
        // At 200 km/h third gear would put the engine far past its limiter.
        r.sim.st.w_out = 200.0 / r.sim.spec().load.reading(1.0);
        r.sh.shift.store(-1, Relaxed);
        r.run(0.5);
        assert_eq!(r.sh.gear.load(Relaxed), 4);
        assert_eq!(
            r.sh.hint_code.load(Relaxed),
            Hint::TooFastToDownshift as u32
        );
        assert_ne!(r.sh.state.load(Relaxed), EngineState::Blown as i32);
    }
}
