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
    /// Grip under current road conditions; non-road loads keep their normal grip.
    fn grip_at(
        &self,
        _speed: f32,
        _rain: bool,
        _tread_remaining: f32,
        _water_depth_mm: f32,
    ) -> f32 {
        self.grip()
    }
    fn steering_angle(&self, _speed: f32, _input: f32) -> f32 {
        0.0
    }
    fn cornering_drag(&self, _speed: f32, _steering_angle: f32, _grip: f32) -> f32 {
        0.0
    }
    /// Speed at which the surroundings pass by, m/s: drives wind and road noise.
    fn passing_speed(&self, w: f32) -> f32;
    fn gauge(&self) -> GaugeSpec;
    /// Value for the gauge at speed `w`.
    fn reading(&self, w: f32) -> f32;
    /// Propeller dimensions, if this load is a propeller, so the 3D view can draw it.
    fn propeller(&self) -> Option<&Propeller> {
        None
    }
    /// Front and rear tyre profiles, if the load is a road vehicle.
    fn tires(&self) -> Option<(Tr, Tr)> {
        None
    }
    fn vehicle_layout(&self) -> Option<WheelLayout> {
        None
    }
    fn wheel_radius(&self) -> Option<f32> {
        None
    }
    fn tread_depths_mm(&self) -> Option<(f32, f32)> {
        None
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum WheelLayout {
    Motorcycle,
    Car,
}

/// Smoothly 0 at standstill, 1 from `w0` up.
fn moving(w: f32, w0: f32) -> f32 {
    (w / w0).min(1.0)
}

fn road_grip(dry_grip: f32, speed: f32, rain: bool, tread_mm: f32, water_depth_mm: f32) -> f32 {
    if !rain {
        return dry_grip;
    }
    let water = water_depth_mm.clamp(0.0, 8.0);
    let wet_grip = 0.86 - water * 0.025;
    let threshold_kmh = if water < 0.2 {
        f32::INFINITY
    } else {
        40.0 + 50.0 * (tread_mm.clamp(0.0, 8.0) / 7.0).sqrt() / (water / 3.0).sqrt()
    };
    let aquaplaning = ((speed * 3.6 - threshold_kmh) / 30.0).clamp(0.0, 1.0);
    dry_grip * wet_grip * (1.0 - 0.85 * aquaplaning)
}

fn cornering_drag(
    speed: f32,
    steering_angle: f32,
    wheelbase: f32,
    mass: f32,
    wheel_r: f32,
    grip: f32,
) -> f32 {
    if speed < 0.5 || steering_angle.abs() < 0.005 {
        return 0.0;
    }
    let lateral_accel = speed * speed * steering_angle.tan().abs() / wheelbase;
    let available_accel = grip / (mass * wheel_r);
    let excess = (lateral_accel / available_accel.max(0.1) - 0.8).max(0.0);
    grip * (excess * 0.12).clamp(0.0, 1.0)
}

pub struct Car {
    pub name: Tr,
    pub mass: f32,
    pub wheel_r: f32,
    pub wheelbase_m: f32,
    /// Drag coefficient times frontal area in m².
    pub cda: f32,
    pub crr: f32,
    /// Largest drive force the tyres transmit, as a fraction of the car's weight.
    pub traction: f32,
    pub front_tire: Tr,
    pub rear_tire: Tr,
    pub front_tread_mm: f32,
    pub rear_tread_mm: f32,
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
        format!(
            "{} · {} kg · {}/{}",
            self.name.get(lang),
            lang.number(self.mass, 0),
            self.front_tire.get(lang),
            self.rear_tire.get(lang),
        )
    }

    fn inertia(&self) -> f32 {
        // Wheels and driveline add a few percent to the car's mass.
        1.04 * self.mass * self.wheel_r * self.wheel_r
    }

    fn drag(&self, w: f32, brake: f32) -> f32 {
        let v = w * self.wheel_r;
        let roll = moving(v, 0.5);
        let force =
            0.5 * AIR_DENSITY * self.cda * v * v + (self.crr + brake) * self.mass * G * roll;
        force * self.wheel_r
    }

    fn grip(&self) -> f32 {
        self.traction * self.mass * G * self.wheel_r
    }

    fn grip_at(&self, speed: f32, rain: bool, tread_remaining: f32, water_depth_mm: f32) -> f32 {
        let tread =
            (self.front_tread_mm + self.rear_tread_mm) * 0.5 * tread_remaining.clamp(0.0, 1.0);
        road_grip(self.grip(), speed, rain, tread, water_depth_mm)
    }

    fn steering_angle(&self, speed: f32, input: f32) -> f32 {
        input.clamp(-1.0, 1.0) * 0.50 / (1.0 + speed * 0.05)
    }

    fn cornering_drag(&self, speed: f32, steering_angle: f32, grip: f32) -> f32 {
        cornering_drag(
            speed,
            steering_angle,
            self.wheelbase_m,
            self.mass,
            self.wheel_r,
            grip,
        )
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

    fn tires(&self) -> Option<(Tr, Tr)> {
        Some((self.front_tire, self.rear_tire))
    }

    fn vehicle_layout(&self) -> Option<WheelLayout> {
        Some(WheelLayout::Car)
    }

    fn wheel_radius(&self) -> Option<f32> {
        Some(self.wheel_r)
    }

    fn tread_depths_mm(&self) -> Option<(f32, f32)> {
        Some((self.front_tread_mm, self.rear_tread_mm))
    }
}

/// A motorbike with separate front and rear sport tyres.
pub struct Motorcycle {
    pub name: Tr,
    pub mass: f32,
    pub wheel_r: f32,
    pub wheelbase_m: f32,
    pub cda: f32,
    pub crr: f32,
    pub traction: f32,
    pub front_tire: Tr,
    pub rear_tire: Tr,
    pub front_tread_mm: f32,
    pub rear_tread_mm: f32,
    pub gauge_kmh: f32,
}

impl Load for Motorcycle {
    fn name(&self) -> Tr {
        self.name
    }

    fn caption(&self) -> Tr {
        Tr::new("MOTORRAD", "MOTORCYCLE")
    }

    fn describe(&self, lang: Lang) -> String {
        format!(
            "{} · {} kg · {}/{}",
            self.name.get(lang),
            lang.number(self.mass, 0),
            self.front_tire.get(lang),
            self.rear_tire.get(lang),
        )
    }

    fn inertia(&self) -> f32 {
        1.04 * self.mass * self.wheel_r * self.wheel_r
    }

    fn drag(&self, w: f32, brake: f32) -> f32 {
        let v = w * self.wheel_r;
        let roll = moving(v, 0.5);
        let force =
            0.5 * AIR_DENSITY * self.cda * v * v + (self.crr + brake) * self.mass * G * roll;
        force * self.wheel_r
    }

    fn grip(&self) -> f32 {
        self.traction * self.mass * G * self.wheel_r
    }

    fn grip_at(&self, speed: f32, rain: bool, tread_remaining: f32, water_depth_mm: f32) -> f32 {
        let tread =
            (self.front_tread_mm + self.rear_tread_mm) * 0.5 * tread_remaining.clamp(0.0, 1.0);
        road_grip(self.grip(), speed, rain, tread, water_depth_mm)
    }

    fn steering_angle(&self, speed: f32, input: f32) -> f32 {
        input.clamp(-1.0, 1.0) * 0.60 / (1.0 + speed * 0.04)
    }

    fn cornering_drag(&self, speed: f32, steering_angle: f32, grip: f32) -> f32 {
        cornering_drag(
            speed,
            steering_angle,
            self.wheelbase_m,
            self.mass,
            self.wheel_r,
            grip,
        )
    }

    fn passing_speed(&self, w: f32) -> f32 {
        w * self.wheel_r
    }

    fn gauge(&self) -> GaugeSpec {
        GaugeSpec {
            caption: Tr::new("GESCHWINDIGKEIT", "SPEED"),
            unit: Tr::new("km/h", "km/h"),
            dial_unit: Tr::new("KM/H", "KM/H"),
            max: self.gauge_kmh,
            label_step: 20.0,
            label_div: 1.0,
            minor_per_label: 2,
        }
    }

    fn reading(&self, w: f32) -> f32 {
        w * self.wheel_r * 3.6
    }

    fn tires(&self) -> Option<(Tr, Tr)> {
        Some((self.front_tire, self.rear_tire))
    }

    fn vehicle_layout(&self) -> Option<WheelLayout> {
        Some(WheelLayout::Motorcycle)
    }

    fn wheel_radius(&self) -> Option<f32> {
        Some(self.wheel_r)
    }

    fn tread_depths_mm(&self) -> Option<(f32, f32)> {
        Some((self.front_tread_mm, self.rear_tread_mm))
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
        format!(
            "{} · {}-{blades} · {} m",
            self.name.get(lang),
            self.blades,
            lang.number(self.diameter, 1)
        )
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn motorbike_description_includes_tyre_setup() {
        let bike = Motorcycle {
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
        };
        assert_eq!(
            bike.describe(Lang::De),
            "Sportmotorrad 125 · 205 kg · 120/70-17/150/60-17",
        );
        assert_eq!(
            bike.describe(Lang::En),
            "125 cc sport bike · 205 kg · 120/70-17/150/60-17",
        );
    }

    #[test]
    fn rain_and_worn_treads_reduce_road_grip() {
        let bike = Motorcycle {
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
        };
        let dry = bike.grip_at(30.0, false, 1.0, 3.0);
        let wet = bike.grip_at(30.0, true, 1.0, 3.0);
        let wet_deep_tread = bike.grip_at(100.0 / 3.6, true, 1.0, 3.0);
        let wet_bald = bike.grip_at(100.0 / 3.6, true, 0.0, 3.0);
        let wet_shallow_water = bike.grip_at(100.0 / 3.6, true, 1.0, 0.5);
        let wet_deep_water = bike.grip_at(100.0 / 3.6, true, 1.0, 8.0);
        assert!(wet < dry);
        assert!(wet_deep_tread > wet_bald);
        assert!(wet_shallow_water > wet_deep_water);
        let angle = bike.steering_angle(15.0, 0.5);
        assert!(bike.cornering_drag(15.0, 0.0, bike.grip()) == 0.0);
        assert!(bike.cornering_drag(15.0, angle, bike.grip()) > 0.0);
    }
}
