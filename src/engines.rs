//! Engine and vehicle presets.

use crate::i18n::Tr;
use crate::load::{Car, Load, Motorcycle, Propeller};
use std::f32::consts::PI;

pub struct Turbo {
    /// Boost starts building at this rpm ...
    pub spool_start: f32,
    /// ... and is fully available from this rpm.
    pub spool_full: f32,
    /// Share of full-boost torque available without boost.
    pub na_frac: f32,
    pub max_bar: f32,
}

pub struct Sound {
    /// Width of one exhaust pulse in crank degrees (smaller = sharper, brighter).
    pub pulse_deg: f32,
    /// Amount of turbulent noise riding on each pulse.
    pub roughness: f32,
    /// Exhaust pipe length per pipe in metres (one pipe per bank for dual exhausts).
    pub pipes: Vec<f32>,
    /// Reflection at the open pipe end (negative, below 1 in magnitude).
    pub reflect: f32,
    pub muffler_hz: f32,
    pub body_hz: f32,
    pub body_gain: f32,
    /// Mechanical noise per combustion (injectors, valvetrain, diesel knock).
    pub clatter: f32,
    /// Tendency to pop and crackle on overrun.
    pub pops: f32,
    pub volume: f32,
    /// Stereo separation of the pipes, 0..1.
    pub stereo: f32,
    /// Gearbox whine.
    pub whine: f32,
}

/// Gear ratios between the clutch and the load.
pub struct Gearbox {
    pub gears: Vec<f32>,
    pub final_drive: f32,
    /// Seconds the quickshifter takes for a gear change, from opening the clutch to closing it.
    pub shift_s: f32,
}

impl Gearbox {
    /// Overall ratio in `gear` (1-based), engine turns per output shaft turn.
    pub fn ratio(&self, gear: usize) -> f32 {
        self.gears[gear - 1] * self.final_drive
    }
}

/// How the cylinders sit around the crankshaft.
#[derive(Clone, Copy, PartialEq)]
pub enum Arrangement {
    Inline,
    /// V engine with the given bank angle in degrees.
    V(f32),
    Boxer,
    /// X engine: two V's with the given bank angle, one above and one below the crank, four
    /// banks in all. The four cylinders at one position along the crank share a crank pin.
    X(f32),
    /// Air-cooled radial: one row of cylinders around a single crank pin, with a master rod
    /// and articulated rods, driving a propeller.
    Radial,
}

/// Mechanical layout, used to draw the engine.
pub struct Geometry {
    pub arrangement: Arrangement,
    /// Bank of each cylinder (index = cylinder - 1); 0 for every cylinder of an inline or
    /// radial engine.
    pub bank: Vec<usize>,
    pub bore_mm: f32,
    pub stroke_mm: f32,
    pub valves_per_cyl: usize,
    /// Pushrod engine with one camshaft in the block instead of overhead camshafts.
    pub pushrods: bool,
    pub diesel: bool,
    /// Two-stroke: every cylinder fires once per turn, and the piston opens ports in the
    /// cylinder wall instead of valves.
    pub two_stroke: bool,
}

pub struct EngineSpec {
    pub name: Tr,
    pub layout: Tr,
    pub displacement_l: f32,
    /// Cylinder numbers (1-based) in firing order. Firing is evenly spaced over one working
    /// cycle (`cycle_deg`).
    pub firing_order: Vec<usize>,
    /// Exhaust pipe each cylinder (1-based numbering, index = cylinder - 1) feeds.
    pub pipe_of: Vec<usize>,
    /// Header length per cylinder in metres.
    pub header_m: Vec<f32>,
    /// Full-load torque curve (rpm, Nm); with a turbo, at full boost.
    pub torque: Vec<(f32, f32)>,
    pub idle_rpm: f32,
    pub redline_rpm: f32,
    pub limiter_rpm: f32,
    /// Rotating inertia of crank, flywheel and clutch in kg·m².
    pub inertia: f32,
    pub turbo: Option<Turbo>,
    pub geometry: Geometry,
    pub sound: Sound,
    pub gearbox: Gearbox,
    /// What the gearbox drives.
    pub load: Box<dyn Load>,
}

impl EngineSpec {
    pub fn cylinders(&self) -> usize {
        self.firing_order.len()
    }

    /// Crank degrees of one working cycle: two turns for a four-stroke, one for a two-stroke.
    pub fn cycle_deg(&self) -> f32 {
        if self.geometry.two_stroke {
            360.0
        } else {
            720.0
        }
    }

    /// Crank angle in degrees (0..`cycle_deg`) at which cylinder `cyl` (0-based) fires; it
    /// fires again every `cycle_deg`.
    pub fn firing_angle(&self, cyl: usize) -> f32 {
        let pos = self
            .firing_order
            .iter()
            .position(|&c| c == cyl + 1)
            .unwrap();
        pos as f32 * self.cycle_deg() / self.cylinders() as f32
    }

    pub fn torque_at(&self, rpm: f32) -> f32 {
        let c = &self.torque;
        let (r0, t0) = c[0];
        if rpm <= r0 {
            return t0 * (0.4 + 0.6 * (rpm / r0).max(0.0));
        }
        for w in c.windows(2) {
            if rpm <= w[1].0 {
                let t = (rpm - w[0].0) / (w[1].0 - w[0].0);
                return w[0].1 + t * (w[1].1 - w[0].1);
            }
        }
        let (rl, tl) = *c.last().unwrap();
        (tl * (1.0 - (rpm - rl) / (0.4 * self.limiter_rpm))).max(0.0)
    }

    fn vd_4pi(&self) -> f32 {
        self.displacement_l * 1e-3 / (4.0 * PI)
    }

    /// Mechanical friction torque (Nm), from a friction mean effective pressure.
    pub fn friction(&self, rpm: f32) -> f32 {
        self.vd_4pi() * (0.7e5 + 0.15e5 * rpm / 1000.0)
    }

    /// Pumping loss with the throttle fully closed (Nm).
    pub fn pumping(&self, rpm: f32) -> f32 {
        self.vd_4pi() * (0.4e5 + 0.1e5 * rpm / 1000.0)
    }

    pub fn starter_torque(&self) -> f32 {
        3.0 * (self.friction(0.0) + self.pumping(0.0))
    }

    pub fn max_torque(&self) -> f32 {
        self.torque.iter().map(|p| p.1).fold(0.0, f32::max)
    }

    pub fn max_power_kw(&self) -> f32 {
        let mut best = 0.0f32;
        let mut rpm = 500.0;
        while rpm <= self.limiter_rpm {
            best = best.max(self.torque_at(rpm) * rpm * 2.0 * PI / 60.0);
            rpm += 25.0;
        }
        best / 1000.0
    }

    pub fn clutch_capacity(&self) -> f32 {
        1.7 * self.max_torque()
    }

    /// The engine destroys itself beyond this speed.
    pub fn critical_rpm(&self) -> f32 {
        (self.limiter_rpm * 1.15 / 100.0).round() * 100.0
    }

    pub fn gauge_max_rpm(&self) -> f32 {
        (self.critical_rpm() / 1000.0).ceil() * 1000.0
    }
}

fn banks(n: usize, f: impl Fn(usize) -> usize) -> Vec<usize> {
    (1..=n).map(f).collect()
}

pub fn all() -> Vec<EngineSpec> {
    vec![
        EngineSpec {
            name: Tr::new("R3 1.0 Turbo", "I3 1.0 Turbo"),
            layout: Tr::new("Reihe, 3 Zylinder", "Inline, 3 cylinders"),
            displacement_l: 1.0,
            firing_order: vec![1, 2, 3],
            pipe_of: vec![0; 3],
            header_m: vec![0.42, 0.48, 0.45],
            torque: vec![
                (800.0, 90.0),
                (1500.0, 170.0),
                (2000.0, 200.0),
                (3500.0, 200.0),
                (4500.0, 185.0),
                (5500.0, 165.0),
                (6200.0, 140.0),
            ],
            idle_rpm: 850.0,
            redline_rpm: 6200.0,
            limiter_rpm: 6400.0,
            inertia: 0.11,
            turbo: Some(Turbo {
                spool_start: 1200.0,
                spool_full: 2600.0,
                na_frac: 0.55,
                max_bar: 1.1,
            }),
            geometry: Geometry {
                arrangement: Arrangement::Inline,
                bank: vec![0; 3],
                bore_mm: 71.9,
                stroke_mm: 82.0,
                valves_per_cyl: 4,
                pushrods: false,
                diesel: false,
                two_stroke: false,
            },
            sound: Sound {
                pulse_deg: 26.0,
                roughness: 0.35,
                pipes: vec![1.6],
                reflect: -0.5,
                muffler_hz: 950.0,
                body_hz: 110.0,
                body_gain: 0.6,
                clatter: 0.08,
                pops: 0.1,
                volume: 0.8,
                stereo: 0.0,
                whine: 0.4,
            },
            gearbox: Gearbox {
                gears: vec![3.77, 2.12, 1.36, 1.03, 0.84],
                final_drive: 3.65,
                shift_s: 0.5,
            },
            load: Box::new(Car {
                name: Tr::new("Kleinwagen", "City car"),
                mass: 1150.0,
                wheel_r: 0.30,
                wheelbase_m: 2.49,
                cda: 0.62,
                crr: 0.012,
                traction: 0.6,
                front_tire: Tr::new("185/65-R15", "185/65-R15"),
                rear_tire: Tr::new("185/65-R15", "185/65-R15"),
                front_tread_mm: 7.5,
                rear_tread_mm: 7.5,
                gauge_kmh: 240.0,
            }),
        },
        EngineSpec {
            name: Tr::new("R4 2.0 Sauger", "I4 2.0 NA"),
            layout: Tr::new("Reihe, 4 Zylinder", "Inline, 4 cylinders"),
            displacement_l: 2.0,
            firing_order: vec![1, 3, 4, 2],
            pipe_of: vec![0; 4],
            header_m: vec![0.55, 0.6, 0.6, 0.55],
            torque: vec![
                (800.0, 135.0),
                (2000.0, 165.0),
                (3500.0, 190.0),
                (5000.0, 205.0),
                (6000.0, 213.0),
                (7000.0, 206.0),
                (7800.0, 192.0),
                (8600.0, 160.0),
            ],
            idle_rpm: 850.0,
            redline_rpm: 8000.0,
            limiter_rpm: 8300.0,
            inertia: 0.13,
            turbo: None,
            geometry: Geometry {
                arrangement: Arrangement::Inline,
                bank: vec![0; 4],
                bore_mm: 86.0,
                stroke_mm: 86.0,
                valves_per_cyl: 4,
                pushrods: false,
                diesel: false,
                two_stroke: false,
            },
            sound: Sound {
                pulse_deg: 18.0,
                roughness: 0.3,
                pipes: vec![1.8],
                reflect: -0.55,
                muffler_hz: 1800.0,
                body_hz: 140.0,
                body_gain: 0.5,
                clatter: 0.06,
                pops: 0.35,
                volume: 0.9,
                stereo: 0.0,
                whine: 0.5,
            },
            gearbox: Gearbox {
                gears: vec![3.27, 2.13, 1.52, 1.15, 0.92, 0.78],
                final_drive: 4.53,
                shift_s: 0.3,
            },
            load: Box::new(Car {
                name: Tr::new("Kompaktsportler", "Hot hatch"),
                mass: 1280.0,
                wheel_r: 0.31,
                wheelbase_m: 2.64,
                cda: 0.66,
                crr: 0.012,
                traction: 0.65,
                front_tire: Tr::new("225/40-R18", "225/40-R18"),
                rear_tire: Tr::new("225/40-R18", "225/40-R18"),
                front_tread_mm: 6.5,
                rear_tread_mm: 6.5,
                gauge_kmh: 280.0,
            }),
        },
        EngineSpec {
            name: Tr::new("R4 2.0 Diesel", "I4 2.0 Diesel"),
            layout: Tr::new("Reihe, 4 Zylinder", "Inline, 4 cylinders"),
            displacement_l: 2.0,
            firing_order: vec![1, 3, 4, 2],
            pipe_of: vec![0; 4],
            header_m: vec![0.5, 0.5, 0.5, 0.5],
            torque: vec![
                (800.0, 150.0),
                (1250.0, 260.0),
                (1750.0, 340.0),
                (2750.0, 340.0),
                (3500.0, 300.0),
                (4200.0, 240.0),
                (4800.0, 170.0),
            ],
            idle_rpm: 800.0,
            redline_rpm: 4500.0,
            limiter_rpm: 4800.0,
            inertia: 0.20,
            turbo: Some(Turbo {
                spool_start: 1000.0,
                spool_full: 2000.0,
                na_frac: 0.45,
                max_bar: 1.4,
            }),
            geometry: Geometry {
                arrangement: Arrangement::Inline,
                bank: vec![0; 4],
                bore_mm: 81.0,
                stroke_mm: 95.5,
                valves_per_cyl: 4,
                pushrods: false,
                diesel: true,
                two_stroke: false,
            },
            sound: Sound {
                pulse_deg: 12.0,
                roughness: 0.5,
                pipes: vec![2.0],
                reflect: -0.45,
                muffler_hz: 700.0,
                body_hz: 90.0,
                body_gain: 0.8,
                clatter: 0.9,
                pops: 0.0,
                volume: 0.8,
                stereo: 0.0,
                whine: 0.3,
            },
            gearbox: Gearbox {
                gears: vec![3.78, 2.12, 1.27, 0.87, 0.67, 0.56],
                final_drive: 3.65,
                shift_s: 0.6,
            },
            load: Box::new(Car {
                name: Tr::new("Kombi", "Estate"),
                mass: 1450.0,
                wheel_r: 0.32,
                wheelbase_m: 2.79,
                cda: 0.68,
                crr: 0.011,
                traction: 0.6,
                front_tire: Tr::new("225/45-R18", "225/45-R18"),
                rear_tire: Tr::new("225/45-R18", "225/45-R18"),
                front_tread_mm: 7.5,
                rear_tread_mm: 7.5,
                gauge_kmh: 240.0,
            }),
        },
        EngineSpec {
            name: Tr::new("Boxer 4 2.5 Turbo", "Flat-4 2.5 Turbo"),
            layout: Tr::new(
                "Boxer, 4 Zylinder, ungleich lange Krümmer",
                "Flat, 4 cylinders, unequal-length headers",
            ),
            displacement_l: 2.5,
            firing_order: vec![1, 3, 2, 4],
            pipe_of: vec![0; 4],
            header_m: vec![0.35, 1.55, 0.75, 1.25],
            torque: vec![
                (800.0, 150.0),
                (2000.0, 260.0),
                (3000.0, 390.0),
                (4000.0, 407.0),
                (5000.0, 380.0),
                (6000.0, 340.0),
                (6700.0, 300.0),
                (7200.0, 250.0),
            ],
            idle_rpm: 750.0,
            redline_rpm: 6700.0,
            limiter_rpm: 7000.0,
            inertia: 0.17,
            turbo: Some(Turbo {
                spool_start: 2000.0,
                spool_full: 3400.0,
                na_frac: 0.5,
                max_bar: 1.2,
            }),
            geometry: Geometry {
                arrangement: Arrangement::Boxer,
                bank: vec![0, 1, 0, 1],
                bore_mm: 99.5,
                stroke_mm: 79.0,
                valves_per_cyl: 4,
                pushrods: false,
                diesel: false,
                two_stroke: false,
            },
            sound: Sound {
                pulse_deg: 24.0,
                roughness: 0.35,
                pipes: vec![2.2],
                reflect: -0.55,
                muffler_hz: 1100.0,
                body_hz: 95.0,
                body_gain: 0.8,
                clatter: 0.07,
                pops: 0.4,
                volume: 1.0,
                stereo: 0.0,
                whine: 0.6,
            },
            gearbox: Gearbox {
                gears: vec![3.64, 2.24, 1.52, 1.14, 0.97, 0.76],
                final_drive: 3.9,
                shift_s: 0.25,
            },
            load: Box::new(Car {
                name: Tr::new("Rallye-Limousine", "Rally saloon"),
                mass: 1500.0,
                wheel_r: 0.33,
                wheelbase_m: 2.62,
                cda: 0.70,
                crr: 0.012,
                traction: 1.0,
                front_tire: Tr::new("235/40-R18", "235/40-R18"),
                rear_tire: Tr::new("235/40-R18", "235/40-R18"),
                front_tread_mm: 7.0,
                rear_tread_mm: 7.0,
                gauge_kmh: 300.0,
            }),
        },
        EngineSpec {
            name: Tr::new("R6 3.0 Biturbo", "I6 3.0 Twin-Turbo"),
            layout: Tr::new("Reihe, 6 Zylinder", "Inline, 6 cylinders"),
            displacement_l: 3.0,
            firing_order: vec![1, 5, 3, 6, 2, 4],
            pipe_of: banks(6, |c| usize::from(c > 3)),
            header_m: vec![0.6; 6],
            torque: vec![
                (800.0, 250.0),
                (1500.0, 450.0),
                (2000.0, 500.0),
                (5000.0, 500.0),
                (6000.0, 460.0),
                (6500.0, 420.0),
                (7200.0, 330.0),
            ],
            idle_rpm: 700.0,
            redline_rpm: 7000.0,
            limiter_rpm: 7200.0,
            inertia: 0.20,
            turbo: Some(Turbo {
                spool_start: 1300.0,
                spool_full: 2300.0,
                na_frac: 0.5,
                max_bar: 1.0,
            }),
            geometry: Geometry {
                arrangement: Arrangement::Inline,
                bank: vec![0; 6],
                bore_mm: 82.0,
                stroke_mm: 94.6,
                valves_per_cyl: 4,
                pushrods: false,
                diesel: false,
                two_stroke: false,
            },
            sound: Sound {
                pulse_deg: 20.0,
                roughness: 0.25,
                pipes: vec![2.4, 2.5],
                reflect: -0.55,
                muffler_hz: 1300.0,
                body_hz: 120.0,
                body_gain: 0.6,
                clatter: 0.05,
                pops: 0.5,
                volume: 1.0,
                stereo: 0.25,
                whine: 0.5,
            },
            gearbox: Gearbox {
                gears: vec![4.11, 2.32, 1.54, 1.18, 1.0, 0.85],
                final_drive: 3.46,
                shift_s: 0.25,
            },
            load: Box::new(Car {
                name: Tr::new("Sportcoupé", "Sports coupé"),
                mass: 1600.0,
                wheel_r: 0.34,
                wheelbase_m: 2.72,
                cda: 0.62,
                crr: 0.012,
                traction: 0.7,
                front_tire: Tr::new("245/35-R19", "245/35-R19"),
                rear_tire: Tr::new("275/35-R19", "275/35-R19"),
                front_tread_mm: 6.5,
                rear_tread_mm: 6.0,
                gauge_kmh: 320.0,
            }),
        },
        EngineSpec {
            name: Tr::new("V8 6.2 Crossplane", "V8 6.2 Crossplane"),
            layout: Tr::new("V8 90°, Crossplane-Kurbelwelle", "V8 90°, crossplane crank"),
            displacement_l: 6.2,
            // GM LS firing order; odd cylinders on the left bank, even on the right.
            firing_order: vec![1, 8, 7, 2, 6, 5, 4, 3],
            pipe_of: banks(8, |c| usize::from(c % 2 == 0)),
            header_m: vec![0.8, 0.8, 0.85, 0.85, 0.9, 0.9, 0.82, 0.82],
            torque: vec![
                (700.0, 420.0),
                (1500.0, 520.0),
                (3000.0, 580.0),
                (4600.0, 630.0),
                (5500.0, 600.0),
                (6200.0, 560.0),
                (6600.0, 510.0),
                (7200.0, 380.0),
            ],
            idle_rpm: 650.0,
            redline_rpm: 6600.0,
            limiter_rpm: 6800.0,
            inertia: 0.28,
            turbo: None,
            geometry: Geometry {
                arrangement: Arrangement::V(90.0),
                bank: banks(8, |c| usize::from(c % 2 == 0)),
                bore_mm: 103.25,
                stroke_mm: 92.0,
                valves_per_cyl: 2,
                pushrods: true,
                diesel: false,
                two_stroke: false,
            },
            sound: Sound {
                pulse_deg: 28.0,
                roughness: 0.3,
                pipes: vec![2.6, 2.9],
                reflect: -0.6,
                muffler_hz: 900.0,
                body_hz: 80.0,
                body_gain: 0.9,
                clatter: 0.05,
                pops: 0.5,
                volume: 1.25,
                stereo: 0.6,
                whine: 0.4,
            },
            gearbox: Gearbox {
                gears: vec![2.97, 2.07, 1.43, 1.0, 0.84, 0.57],
                final_drive: 3.42,
                shift_s: 0.3,
            },
            load: Box::new(Car {
                name: Tr::new("Muscle-Car", "Muscle car"),
                mass: 1650.0,
                wheel_r: 0.34,
                wheelbase_m: 2.85,
                cda: 0.70,
                crr: 0.012,
                traction: 0.6,
                front_tire: Tr::new("245/40-R20", "245/40-R20"),
                rear_tire: Tr::new("275/40-R20", "275/40-R20"),
                front_tread_mm: 6.5,
                rear_tread_mm: 6.0,
                gauge_kmh: 320.0,
            }),
        },
        EngineSpec {
            name: Tr::new("V8 3.9 Flatplane", "V8 3.9 Flat-Plane"),
            layout: Tr::new("V8 90°, Flatplane-Kurbelwelle", "V8 90°, flat-plane crank"),
            displacement_l: 3.9,
            firing_order: vec![1, 5, 3, 7, 4, 8, 2, 6],
            pipe_of: banks(8, |c| usize::from(c > 4)),
            header_m: vec![0.55; 8],
            torque: vec![
                (1000.0, 300.0),
                (3000.0, 400.0),
                (4500.0, 480.0),
                (6000.0, 540.0),
                (7000.0, 535.0),
                (8000.0, 510.0),
                (9000.0, 465.0),
                (9500.0, 400.0),
            ],
            idle_rpm: 1000.0,
            redline_rpm: 9000.0,
            limiter_rpm: 9200.0,
            inertia: 0.14,
            turbo: None,
            geometry: Geometry {
                arrangement: Arrangement::V(90.0),
                bank: banks(8, |c| usize::from(c > 4)),
                bore_mm: 86.5,
                stroke_mm: 83.0,
                valves_per_cyl: 4,
                pushrods: false,
                diesel: false,
                two_stroke: false,
            },
            sound: Sound {
                pulse_deg: 16.0,
                roughness: 0.22,
                pipes: vec![1.9, 1.9],
                reflect: -0.5,
                muffler_hz: 2600.0,
                body_hz: 160.0,
                body_gain: 0.4,
                clatter: 0.05,
                pops: 0.6,
                volume: 1.15,
                stereo: 0.5,
                whine: 0.8,
            },
            gearbox: Gearbox {
                gears: vec![3.08, 2.19, 1.63, 1.29, 1.03, 0.84, 0.69],
                final_drive: 4.44,
                shift_s: 0.2,
            },
            load: Box::new(Car {
                name: Tr::new("Supersportwagen", "Supercar"),
                mass: 1480.0,
                wheel_r: 0.34,
                wheelbase_m: 2.67,
                cda: 0.68,
                crr: 0.012,
                traction: 0.75,
                front_tire: Tr::new("255/35-ZR20", "255/35-ZR20"),
                rear_tire: Tr::new("315/30-ZR21", "315/30-ZR21"),
                front_tread_mm: 6.0,
                rear_tread_mm: 5.5,
                gauge_kmh: 360.0,
            }),
        },
        EngineSpec {
            name: Tr::new("V12 6.5 Sauger", "V12 6.5 NA"),
            layout: Tr::new("V12 60°", "V12 60°"),
            displacement_l: 6.5,
            firing_order: vec![1, 7, 5, 11, 3, 9, 6, 12, 2, 8, 4, 10],
            pipe_of: banks(12, |c| usize::from(c > 6)),
            header_m: vec![0.6; 12],
            torque: vec![
                (1000.0, 450.0),
                (3000.0, 560.0),
                (5500.0, 690.0),
                (6750.0, 720.0),
                (7500.0, 700.0),
                (8500.0, 640.0),
                (9000.0, 580.0),
                (9300.0, 500.0),
            ],
            idle_rpm: 950.0,
            redline_rpm: 8700.0,
            limiter_rpm: 9000.0,
            inertia: 0.22,
            turbo: None,
            geometry: Geometry {
                arrangement: Arrangement::V(60.0),
                bank: banks(12, |c| usize::from(c > 6)),
                bore_mm: 95.0,
                stroke_mm: 76.4,
                valves_per_cyl: 4,
                pushrods: false,
                diesel: false,
                two_stroke: false,
            },
            sound: Sound {
                pulse_deg: 13.0,
                roughness: 0.2,
                pipes: vec![2.2, 2.3],
                reflect: -0.5,
                muffler_hz: 2800.0,
                body_hz: 170.0,
                body_gain: 0.35,
                clatter: 0.04,
                pops: 0.45,
                volume: 1.2,
                stereo: 0.4,
                whine: 0.7,
            },
            gearbox: Gearbox {
                gears: vec![3.09, 2.18, 1.63, 1.29, 1.03, 0.84, 0.69],
                final_drive: 3.73,
                shift_s: 0.15,
            },
            load: Box::new(Car {
                name: Tr::new("Hypercar", "Hypercar"),
                mass: 1550.0,
                wheel_r: 0.35,
                wheelbase_m: 2.65,
                cda: 0.72,
                crr: 0.012,
                traction: 0.95,
                front_tire: Tr::new("265/35-ZR21", "265/35-ZR21"),
                rear_tire: Tr::new("325/30-ZR21", "325/30-ZR21"),
                front_tread_mm: 5.5,
                rear_tread_mm: 5.5,
                gauge_kmh: 360.0,
            }),
        },
        EngineSpec {
            name: Tr::new("X24 9.6 Sauger", "X24 9.6 NA"),
            layout: Tr::new(
                "X24, vier Bänke im 90°-X, vier Pleuel je Hubzapfen",
                "X24, four banks in a 90° X, four rods per crank pin",
            ),
            displacement_l: 9.6,
            // Six throws like a V12 (1&6, 2&5, 3&4 paired, 120° apart), each carrying one
            // cylinder of every bank; this order fires all 24 evenly, every 30°. Banks:
            // 1-6 upper left, 7-12 upper right, 13-18 lower left, 19-24 lower right.
            firing_order: vec![
                1, 17, 21, 7, 5, 15, 24, 8, 4, 13, 23, 9, 6, 14, 22, 12, 2, 16, 19, 11, 3, 18, 20,
                10,
            ],
            // Left banks into the left exhaust, right banks into the right one.
            pipe_of: banks(24, |c| usize::from(matches!((c - 1) / 6, 1 | 3))),
            header_m: (0..24).map(|i| 0.5 + 0.04 * (i % 6) as f32).collect(),
            torque: vec![
                (1000.0, 520.0),
                (2500.0, 700.0),
                (4000.0, 820.0),
                (5500.0, 920.0),
                (7000.0, 990.0),
                (8000.0, 1000.0),
                (9000.0, 960.0),
                (9800.0, 880.0),
            ],
            idle_rpm: 1100.0,
            redline_rpm: 9500.0,
            limiter_rpm: 9800.0,
            inertia: 0.3,
            turbo: None,
            geometry: Geometry {
                arrangement: Arrangement::X(90.0),
                bank: banks(24, |c| (c - 1) / 6),
                bore_mm: 80.0,
                stroke_mm: 80.0,
                valves_per_cyl: 4,
                pushrods: false,
                diesel: false,
                two_stroke: false,
            },
            sound: Sound {
                pulse_deg: 11.0,
                roughness: 0.18,
                pipes: vec![2.4, 2.5],
                reflect: -0.5,
                muffler_hz: 3200.0,
                body_hz: 180.0,
                body_gain: 0.3,
                clatter: 0.04,
                pops: 0.5,
                volume: 1.25,
                stereo: 0.45,
                whine: 0.8,
            },
            gearbox: Gearbox {
                gears: vec![3.2, 2.3, 1.75, 1.38, 1.1, 0.9, 0.72],
                final_drive: 3.95,
                shift_s: 0.15,
            },
            load: Box::new(Car {
                name: Tr::new("Monster-Hypercar", "Monster hypercar"),
                mass: 1700.0,
                wheel_r: 0.35,
                wheelbase_m: 2.80,
                cda: 0.7,
                crr: 0.012,
                traction: 1.0,
                front_tire: Tr::new("335/30-ZR20", "335/30-ZR20"),
                rear_tire: Tr::new("355/25-ZR21", "355/25-ZR21"),
                front_tread_mm: 5.5,
                rear_tread_mm: 5.0,
                gauge_kmh: 440.0,
            }),
        },
        EngineSpec {
            name: Tr::new("Stern 7 7.0 Flugmotor", "Radial 7 7.0 Aero"),
            layout: Tr::new(
                "Sternmotor, 7 Zylinder, luftgekühlt",
                "Radial, 7 cylinders, air-cooled",
            ),
            displacement_l: 7.05,
            // Odd-numbered cylinders first: every other cylinder around the star.
            firing_order: vec![1, 3, 5, 7, 2, 4, 6],
            pipe_of: vec![0; 7],
            // A collector ring with its outlet at the bottom: the top cylinders' gas travels furthest.
            header_m: vec![1.5, 1.2, 0.75, 0.35, 0.35, 0.75, 1.2],
            torque: vec![
                (500.0, 380.0),
                (1000.0, 480.0),
                (1500.0, 560.0),
                (2000.0, 610.0),
                (2400.0, 620.0),
                (2600.0, 600.0),
                (2800.0, 540.0),
            ],
            idle_rpm: 600.0,
            redline_rpm: 2600.0,
            limiter_rpm: 2750.0,
            inertia: 0.35,
            turbo: None,
            geometry: Geometry {
                arrangement: Arrangement::Radial,
                bank: vec![0; 7],
                bore_mm: 108.0,
                stroke_mm: 110.0,
                valves_per_cyl: 2,
                pushrods: true,
                diesel: false,
                two_stroke: false,
            },
            sound: Sound {
                pulse_deg: 32.0,
                roughness: 0.45,
                pipes: vec![1.2],
                reflect: -0.45,
                muffler_hz: 1600.0,
                body_hz: 65.0,
                body_gain: 0.5,
                clatter: 0.25,
                pops: 0.5,
                volume: 1.2,
                stereo: 0.0,
                whine: 0.2,
            },
            gearbox: Gearbox {
                gears: vec![2.9, 1.8, 1.3, 1.0],
                final_drive: 1.0,
                shift_s: 0.5,
            },
            // Sized so that at full throttle in top gear it holds the engine near its redline.
            load: Box::new(Propeller {
                name: Tr::new("Holzpropeller", "Wooden propeller"),
                diameter: 1.3,
                blades: 2,
                inertia: 1.2,
                torque_ref: 600.0,
                rpm_ref: 2600.0,
                brake_torque: 300.0,
                gauge_rpm: 3000.0,
            }),
        },
        EngineSpec {
            name: Tr::new("Einzylinder 125 Zweitakt", "Single 125 Two-Stroke"),
            layout: Tr::new(
                "Einzylinder-Zweitakter, Membraneinlass, Resonanzauspuff",
                "Single-cylinder two-stroke, reed valve, expansion chamber",
            ),
            displacement_l: 0.125,
            firing_order: vec![1],
            pipe_of: vec![0],
            header_m: vec![0.25],
            // Weak low down, then the expansion chamber comes on song: the power band.
            torque: vec![
                (1500.0, 7.0),
                (3000.0, 8.5),
                (5000.0, 10.5),
                (7000.0, 13.5),
                (8500.0, 19.0),
                (9500.0, 22.5),
                (10500.0, 22.0),
                (11250.0, 19.5),
                (12000.0, 15.0),
            ],
            idle_rpm: 1500.0,
            redline_rpm: 11500.0,
            limiter_rpm: 12000.0,
            inertia: 0.008,
            turbo: None,
            geometry: Geometry {
                arrangement: Arrangement::Inline,
                bank: vec![0],
                bore_mm: 54.0,
                stroke_mm: 54.5,
                valves_per_cyl: 0,
                pushrods: false,
                diesel: false,
                two_stroke: true,
            },
            sound: Sound {
                pulse_deg: 24.0,
                roughness: 0.45,
                pipes: vec![0.95],
                reflect: -0.65,
                muffler_hz: 2600.0,
                body_hz: 240.0,
                body_gain: 0.35,
                clatter: 0.12,
                pops: 0.15,
                volume: 0.9,
                stereo: 0.0,
                whine: 0.35,
            },
            gearbox: Gearbox {
                gears: vec![2.5, 1.8, 1.45, 1.22, 1.07, 0.96],
                final_drive: 7.5,
                shift_s: 0.2,
            },
            // Bike and rider with a matching front/rear sport tyre setup.
            load: Box::new(Motorcycle {
                name: Tr::new("Sportmotorrad 125", "125 cc sport bike"),
                mass: 205.0,
                wheel_r: 0.30,
                wheelbase_m: 1.35,
                cda: 0.38,
                crr: 0.015,
                traction: 0.82,
                front_tire: Tr::new("120/70-17", "120/70-17"),
                rear_tire: Tr::new("150/60-17", "150/60-17"),
                front_tread_mm: 4.0,
                rear_tread_mm: 4.5,
                gauge_kmh: 200.0,
            }),
        },
        EngineSpec {
            name: Tr::new("Mopedmotor 50 Zweitakt", "Moped 50 Two-Stroke"),
            layout: Tr::new(
                "Einzylinder-Zweitakter, Membraneinlass, Einfachauspuff",
                "Single-cylinder two-stroke, reed valve, simple exhaust",
            ),
            displacement_l: 0.050,
            firing_order: vec![1],
            pipe_of: vec![0],
            header_m: vec![0.18],
            torque: vec![
                (1200.0, 18.0),
                (2500.0, 22.0),
                (4500.0, 25.0),
                (6500.0, 24.0),
                (8000.0, 20.0),
                (9000.0, 16.0),
            ],
            idle_rpm: 1200.0,
            redline_rpm: 8500.0,
            limiter_rpm: 9000.0,
            inertia: 0.002,
            turbo: None,
            geometry: Geometry {
                arrangement: Arrangement::Inline,
                bank: vec![0],
                bore_mm: 40.0,
                stroke_mm: 39.8,
                valves_per_cyl: 0,
                pushrods: false,
                diesel: false,
                two_stroke: true,
            },
            sound: Sound {
                pulse_deg: 28.0,
                roughness: 0.55,
                pipes: vec![0.65],
                reflect: -0.62,
                muffler_hz: 2200.0,
                body_hz: 210.0,
                body_gain: 0.30,
                clatter: 0.10,
                pops: 0.12,
                volume: 0.72,
                stereo: 0.0,
                whine: 0.25,
            },
            gearbox: Gearbox {
                gears: vec![3.0, 2.0, 1.35],
                final_drive: 3.5,
                shift_s: 0.25,
            },
            load: Box::new(Motorcycle {
                name: Tr::new("Moped", "Moped"),
                mass: 70.0,
                wheel_r: 0.24,
                wheelbase_m: 1.20,
                cda: 0.42,
                crr: 0.018,
                traction: 0.55,
                front_tire: Tr::new("2.25-17", "2.25-17"),
                rear_tire: Tr::new("2.25-17", "2.25-17"),
                front_tread_mm: 3.5,
                rear_tread_mm: 4.0,
                gauge_kmh: 80.0,
            }),
        },
        EngineSpec {
            name: Tr::new("Audi R8 5.2 FSI V10", "Audi R8 5.2 FSI V10"),
            layout: Tr::new(
                "V10 90°, Saugrohreinspritzung, quattro",
                "90° V10, naturally aspirated, quattro",
            ),
            displacement_l: 5.204,
            firing_order: vec![1, 6, 5, 10, 2, 7, 3, 8, 4, 9],
            pipe_of: banks(10, |c| usize::from(c > 5)),
            header_m: vec![0.58, 0.62, 0.60, 0.64, 0.61, 0.58, 0.62, 0.60, 0.64, 0.61],
            torque: vec![
                (1000.0, 350.0),
                (2500.0, 420.0),
                (4000.0, 475.0),
                (5500.0, 520.0),
                (6500.0, 540.0),
                (7500.0, 535.0),
                (8000.0, 525.0),
                (8700.0, 460.0),
            ],
            idle_rpm: 900.0,
            redline_rpm: 8700.0,
            limiter_rpm: 8900.0,
            inertia: 0.23,
            turbo: None,
            geometry: Geometry {
                arrangement: Arrangement::V(90.0),
                bank: banks(10, |c| usize::from(c > 5)),
                bore_mm: 84.5,
                stroke_mm: 92.8,
                valves_per_cyl: 4,
                pushrods: false,
                diesel: false,
                two_stroke: false,
            },
            sound: Sound {
                pulse_deg: 12.8,
                roughness: 0.30,
                pipes: vec![1.45, 1.50],
                reflect: -0.52,
                muffler_hz: 2100.0,
                body_hz: 130.0,
                body_gain: 0.45,
                clatter: 0.14,
                pops: 0.5,
                volume: 1.12,
                stereo: 0.5,
                whine: 0.65,
            },
            gearbox: Gearbox {
                gears: vec![3.133, 2.588, 1.905, 1.470, 1.231, 1.0, 0.825],
                final_drive: 3.55,
                shift_s: 0.15,
            },
            load: Box::new(Car {
                name: Tr::new("Audi R8 quattro", "Audi R8 quattro"),
                mass: 1600.0,
                wheel_r: 0.34,
                wheelbase_m: 2.65,
                cda: 0.66,
                crr: 0.012,
                traction: 0.95,
                front_tire: Tr::new("245/35-ZR19", "245/35-ZR19"),
                rear_tire: Tr::new("295/35-ZR19", "295/35-ZR19"),
                front_tread_mm: 5.5,
                rear_tread_mm: 5.5,
                gauge_kmh: 330.0,
            }),
        },
    ]
}
