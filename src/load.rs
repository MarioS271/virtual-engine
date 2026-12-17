//! What the gearbox drives. Each kind of load brings its own physics and its own gauge, so a
//! preset picks one and the simulation and the UI work with any of them.
//!
//! Everything here is seen at the output shaft behind the final drive: the wheels of a car,
//! the hub of a propeller. `w` is that shaft's speed in rad/s (never negative).

use crate::i18n::{Lang, Tr};
use std::f32::consts::TAU;

const G: f32 = 9.81;
const AIR_DENSITY: f32 = 1.2;

/// How the second gauge shows the load's speed.
pub struct GaugeSpec {
    pub caption: Tr,
    /// Unit next to a reading ("km/h").
    pub unit: Tr,
    /// Unit printed on the dial, including the label scale ("KM/H", "U/MIN · ×100").
    pub dial_unit: Tr,
    pub max: f32,
    pub label_step: f32,
    /// Dial labels show the value divided by this.
    pub label_div: f32,
    pub minor_per_label: i32,
}

pub trait Load: Send + Sync {
    /// Short name for the engine list.
    fn name(&self) -> Tr;
    /// Caption of its line on the info card ("FAHRZEUG").
    fn caption(&self) -> Tr;
    /// Its line on the info card.
    fn describe(&self, lang: Lang) -> String;
    /// Rotating inertia at the output shaft, kg·m².
    fn inertia(&self) -> f32;
    /// Torque holding the output shaft back at speed `w`, with the brake pedal at `brake`
    /// (0..1). Fades out towards standstill, so it never drives the shaft backwards.
    fn drag(&self, w: f32, brake: f32) -> f32;
    /// Largest torque the output shaft takes before it slips (tyre grip), Nm.
    fn grip(&self) -> f32;
    /// Speed at which the surroundings pass by, m/s: drives wind and road noise.
    fn passing_speed(&self, w: f32) -> f32;
    fn gauge(&self) -> GaugeSpec;
    /// Value for the gauge at speed `w`.
    fn reading(&self, w: f32) -> f32;
    /// Propeller dimensions, if this load is a propeller, so the 3D view can draw it.
    fn propeller(&self) -> Option<&Propeller> {
        None
    }
}

/// Smoothly 0 at standstill, 1 from `w0` up.
fn moving(w: f32, w0: f32) -> f32 {
    (w / w0).min(1.0)
}

pub struct Car {
    pub name: Tr,
    pub mass: f32,
    pub wheel_r: f32,
    /// Drag coefficient times frontal area in m².
    pub cda: f32,
    pub crr: f32,
    /// Largest drive force the tyres transmit, as a fraction of the car's weight.
    pub traction: f32,
    pub gauge_kmh: f32,
}

impl Load for Car {
    fn name(&self) -> Tr {
        self.name
    }

    fn caption(&self) -> Tr {
        Tr::new("FAHRZEUG", "VEHICLE")
    }

    fn describe(&self, lang: Lang) -> String {
        format!("{} · {} kg", self.name.get(lang), lang.number(self.mass, 0))
    }

    fn inertia(&self) -> f32 {
        // Wheels and driveline add a few percent to the car's mass.
        1.04 * self.mass * self.wheel_r * self.wheel_r
    }

    fn drag(&self, w: f32, brake: f32) -> f32 {
        let v = w * self.wheel_r;
        let roll = moving(v, 0.5);
        let force = 0.5 * AIR_DENSITY * self.cda * v * v + (self.crr + brake) * self.mass * G * roll;
        force * self.wheel_r
    }

    fn grip(&self) -> f32 {
        self.traction * self.mass * G * self.wheel_r
    }

    fn passing_speed(&self, w: f32) -> f32 {
        w * self.wheel_r
    }

    fn gauge(&self) -> GaugeSpec {
        let step = if self.gauge_kmh > 280.0 { 40.0 } else { 20.0 };
        GaugeSpec {
            caption: Tr::new("GESCHWINDIGKEIT", "SPEED"),
            unit: Tr::new("km/h", "km/h"),
            dial_unit: Tr::new("KM/H", "KM/H"),
            max: self.gauge_kmh,
            label_step: step,
            label_div: 1.0,
            minor_per_label: if step > 20.0 { 4 } else { 2 },
        }
    }

    fn reading(&self, w: f32) -> f32 {
        w * self.wheel_r * 3.6
    }
}

/// A propeller on a test stand: it absorbs torque growing with the square of its speed and
/// stays where it is, so nothing passes by.
pub struct Propeller {
    pub name: Tr,
    pub diameter: f32,
    pub blades: usize,
    /// Rotating inertia of propeller and hub, kg·m².
    pub inertia: f32,
    /// Torque it absorbs at `rpm_ref`; it scales with the square of the speed.
    pub torque_ref: f32,
    pub rpm_ref: f32,
    /// Torque of the propeller brake with the pedal fully down.
    pub brake_torque: f32,
    pub gauge_rpm: f32,
}

impl Load for Propeller {
    fn name(&self) -> Tr {
        self.name
    }

    fn caption(&self) -> Tr {
        Tr::new("PROPELLER", "PROPELLER")
    }

    fn describe(&self, lang: Lang) -> String {
        let blades = lang.pick("Blatt", "blade");
        format!("{} · {}-{blades} · {} m", self.name.get(lang), self.blades, lang.number(self.diameter, 1))
    }

    fn inertia(&self) -> f32 {
        self.inertia
    }

    fn drag(&self, w: f32, brake: f32) -> f32 {
        let w_ref = self.rpm_ref * TAU / 60.0;
        self.torque_ref * (w / w_ref).powi(2) + brake * self.brake_torque * moving(w, 2.0)
    }

    fn grip(&self) -> f32 {
        f32::INFINITY
    }

    fn passing_speed(&self, _w: f32) -> f32 {
        0.0
    }

    fn gauge(&self) -> GaugeSpec {
        GaugeSpec {
            caption: Tr::new("PROPELLER", "PROPELLER"),
            unit: Tr::new("U/min", "rpm"),
            dial_unit: Tr::new("U/MIN · ×100", "RPM · ×100"),
            max: self.gauge_rpm,
            label_step: 500.0,
            label_div: 100.0,
            minor_per_label: 5,
        }
    }

    fn reading(&self, w: f32) -> f32 {
        w * 60.0 / TAU
    }

    fn propeller(&self) -> Option<&Propeller> {
        Some(self)
    }
}
