//! State shared between the UI thread and the audio thread (which runs the simulation).

use std::sync::atomic::{AtomicBool, AtomicI32, AtomicU32, AtomicUsize, Ordering::Relaxed};

#[derive(Default)]
pub struct AtomicF32(AtomicU32);

impl AtomicF32 {
    pub fn load(&self) -> f32 {
        f32::from_bits(self.0.load(Relaxed))
    }

    pub fn store(&self, v: f32) {
        self.0.store(v.to_bits(), Relaxed);
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
#[repr(i32)]
pub enum EngineState {
    Off = 0,
    Cranking = 1,
    Running = 2,
    Stalled = 3,
    Blown = 4,
}

#[derive(Clone, Copy)]
#[repr(u32)]
pub enum Hint {
    ClutchToShift = 1,
    Stalled = 2,
    ClutchToStart = 3,
    Blown = 4,
    /// The quickshifter refused a downshift that would overrev the engine.
    TooFastToDownshift = 5,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(i32)]
pub enum TurboSound {
    Off = 0,
    BlowOff = 1,
    Flutter = 2,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(i32)]
pub enum Drivetrain {
    Fwd = 0,
    Rwd = 1,
    Awd = 2,
}

impl Drivetrain {
    pub fn next(self) -> Self {
        match self {
            Self::Fwd => Self::Rwd,
            Self::Rwd => Self::Awd,
            Self::Awd => Self::Fwd,
        }
    }

    pub fn from_i32(v: i32) -> Self {
        match v {
            1 => Self::Rwd,
            2 => Self::Awd,
            _ => Self::Fwd,
        }
    }
}

impl TurboSound {
    pub fn from_i32(v: i32) -> Self {
        match v {
            0 => Self::Off,
            2 => Self::Flutter,
            _ => Self::BlowOff,
        }
    }
}

#[derive(Default)]
pub struct Shared {
    // Inputs (UI -> simulation)
    /// Pedal positions the driver asks for, 0..1 (1 = pressed fully). Keys ask for 0 or 1,
    /// the analog triggers and sticks of a game controller for anything in between.
    pub gas: AtomicF32,
    pub clutch: AtomicF32,
    pub brake: AtomicF32,
    /// The clutch was last pressed with a key rather than a controller. Let go when pulling
    /// away in first gear, a key's clutch comes up through the bite point by itself.
    pub clutch_by_key: AtomicBool,
    /// Pending gear changes: +1 per upshift request, -1 per downshift request.
    pub shift: AtomicI32,
    /// Set by the UI to start or stop the engine.
    pub ignition: AtomicBool,
    pub engine: AtomicUsize,
    pub volume: AtomicF32,
    /// Set by the UI to replace a blown engine; ignored while the engine is intact.
    pub repair: AtomicBool,
    pub pops_on: AtomicBool,
    pub limiter_on: AtomicBool,
    /// Gear changes without the clutch: the simulation works the clutch itself.
    pub quickshift_on: AtomicBool,
    /// Traction control: takes engine torque away while the tyres spin.
    pub traction_on: AtomicBool,
    /// Wet road: reduces grip and enables speed- and tread-dependent aquaplaning.
    pub rain_on: AtomicBool,
    /// Fraction of the preset's original tyre tread remaining, 0..1.
    pub tread_remaining: AtomicF32,
    /// Standing water on the road in millimetres.
    pub water_depth_mm: AtomicF32,
    /// Steering-wheel request from keyboard or gamepad, -1..1.
    pub steering_input: AtomicF32,
    /// Road-wheel steering angle in radians, calculated by the load.
    pub steering_angle: AtomicF32,
    /// Visibility switches for the vehicle's optional 3D parts.
    pub body_on: AtomicBool,
    pub transmission_on: AtomicBool,
    pub tires_on: AtomicBool,
    pub turbo_sound: AtomicI32,
    /// Driven wheels: FWD, RWD or AWD.
    pub drivetrain: AtomicI32,
    /// Simulation seconds per real second (1 = real time, 0.05 = 1/20 slow motion).
    pub time_scale: AtomicF32,

    // Outputs (simulation -> UI)
    pub rpm: AtomicF32,
    /// Speed of the load's output shaft (wheels, propeller) in rad/s; `Load::reading` turns
    /// it into what the gauge shows.
    pub out_speed: AtomicF32,
    pub throttle_pos: AtomicF32,
    pub clutch_pos: AtomicF32,
    pub brake_pos: AtomicF32,
    /// Boost pressure relative to the engine's maximum, 0..1.
    pub boost: AtomicF32,
    /// 0 = neutral.
    pub gear: AtomicI32,
    pub state: AtomicI32,
    pub limiter: AtomicBool,
    /// Last hint code and a counter that changes with every hint.
    /// Simulation clock, and simulation seconds since the engine blew (negative if intact).
    pub sim_time: AtomicF32,
    pub blown_time: AtomicF32,
    /// How close an overrevving engine is to letting go, 0..1.
    pub strain: AtomicF32,
    /// Crank angle in degrees (0..720), the same angle the sound is generated from.
    pub crank: AtomicF32,
    /// The cylinders are burning fuel (running, no fuel or limiter cut).
    pub firing: AtomicBool,
    /// Cylinder filling, 0..1.
    pub load: AtomicF32,
    /// Flame at the end of each exhaust pipe from overrun pops, 0..1. Shown whether or not the
    /// pops are heard.
    pub flames: [AtomicF32; 2],
    pub hint_code: AtomicU32,
    pub hint_seq: AtomicU32,
}

impl Shared {
    pub fn new() -> Self {
        let s = Self::default();
        s.volume.store(0.7);
        s.time_scale.store(1.0);
        s.blown_time.store(-1.0);
        s.pops_on.store(true, Relaxed);
        s.limiter_on.store(true, Relaxed);
        s.traction_on.store(true, Relaxed);
        s.tread_remaining.store(1.0);
        s.water_depth_mm.store(3.0);
        s.transmission_on.store(true, Relaxed);
        s.tires_on.store(true, Relaxed);
        s.clutch_by_key.store(true, Relaxed);
        s.turbo_sound.store(TurboSound::BlowOff as i32, Relaxed);
        s.drivetrain.store(Drivetrain::Awd as i32, Relaxed);
        s
    }

    pub fn hint(&self, hint: Hint) {
        self.hint_code.store(hint as u32, Relaxed);
        self.hint_seq.fetch_add(1, Relaxed);
    }
}
