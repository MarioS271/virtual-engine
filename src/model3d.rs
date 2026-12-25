//! Procedural 3D model of an engine: crankshaft, connecting rods, pistons, valvetrain, intake
//! and exhaust, posed for a crank angle.
//!
//! Coordinates are metres. The crankshaft lies on the Z axis with cylinder 1 towards +Z (the
//! front, where the pulley sits) and the flywheel at the rear; Y points up.
//!
//! Every cylinder runs through its four-stroke (or two-stroke) cycle relative to its firing
//! angle. The cycle is placed so that the exhaust valve (or port) opens exactly when the sound
//! synthesis emits that cylinder's exhaust pulse, so picture and sound stay in step at any
//! speed.

use crate::dsp::Rng;
use crate::engines::{Arrangement, EngineSpec};
use crate::load::WheelLayout;
use glam::{Mat4, Quat, Vec2, Vec3, Vec4};
use std::f32::consts::{FRAC_PI_2, TAU};

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Debug)]
pub enum Mesh {
    /// Unit cube, -0.5..0.5 on every axis.
    Cube = 0,
    /// Cylinder of diameter 1 along Y, from -0.5 to 0.5.
    Cylinder = 1,
    /// Sphere of diameter 1.
    Sphere = 2,
    /// Low-poly coupe shell, with a tapered nose and rear deck.
    CarBody = 3,
}

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Debug)]
pub enum Pass {
    /// Solid, lit parts.
    Opaque,
    /// See-through shells (block, heads, intake), drawn over the solid parts.
    Ghost,
    /// Light-emitting volumes (flames, sparks), added on top.
    Glow,
}

/// Surface markers in `Part::mat.w`.
pub const KIND_GROUND: f32 = 1.0;
pub const KIND_SMOKE: f32 = 2.0;

#[derive(Clone, Copy, Debug)]
pub struct Part {
    pub mesh: Mesh,
    pub pass: Pass,
    pub xf: Mat4,
    /// Linear RGB and opacity (opacity is used by ghost parts).
    pub color: Vec4,
    /// x: metalness, y: roughness, z: glow strength (glow parts), w: surface kind.
    pub mat: Vec4,
    /// Light emitted by a solid part (linear RGB).
    pub emit: Vec3,
}

#[derive(Clone, Copy)]
struct Material {
    color: Vec3,
    metal: f32,
    rough: f32,
}

const fn material(r: f32, g: f32, b: f32, metal: f32, rough: f32) -> Material {
    Material {
        color: Vec3::new(r, g, b),
        metal,
        rough,
    }
}

const ALUMINIUM: Material = material(0.80, 0.80, 0.82, 0.85, 0.32);
const STEEL: Material = material(0.62, 0.63, 0.66, 1.0, 0.22);
const FORGED: Material = material(0.34, 0.35, 0.38, 0.9, 0.42);
const RING: Material = material(0.10, 0.10, 0.11, 0.8, 0.4);
const CERAMIC: Material = material(0.90, 0.88, 0.84, 0.0, 0.25);
const RUBBER: Material = material(0.05, 0.05, 0.055, 0.0, 0.7);
const SPRING: Material = material(0.16, 0.30, 0.20, 0.6, 0.45);
const IRON: Material = material(0.24, 0.22, 0.21, 0.6, 0.75);
const EXHAUST_VALVE: Material = material(0.50, 0.42, 0.37, 0.9, 0.4);
const WOOD: Material = material(0.42, 0.24, 0.10, 0.0, 0.35);
const TIP_PAINT: Material = material(0.95, 0.72, 0.05, 0.0, 0.45);
const STAND: Material = material(0.10, 0.11, 0.12, 0.4, 0.55);

/// Angles of everything that turns, at one instant.
#[derive(Clone, Copy, Default, Debug)]
pub struct Spin {
    /// Crank angle, degrees (0..720).
    pub crank: f32,
    /// Turbocharger wheel angle, radians.
    pub turbo: f32,
    /// Propeller angle, radians.
    pub prop: f32,
    /// Road-wheel rotation in radians.
    pub wheel: f32,
}

impl Spin {
    /// These angles turned back by `f` times `by`.
    pub fn back(self, by: Spin, f: f32) -> Spin {
        Spin {
            crank: self.crank - by.crank * f,
            turbo: self.turbo - by.turbo * f,
            prop: self.prop - by.prop * f,
            wheel: self.wheel - by.wheel * f,
        }
    }
}

#[derive(Clone, Copy)]
struct Prop {
    radius: f32,
    blades: usize,
}

/// What changes from frame to frame.
#[derive(Clone, Copy, Default)]
pub struct Pose {
    /// The cylinders burn fuel.
    pub firing: bool,
    /// The crank turns, so air moves through the cylinders.
    pub turning: bool,
    /// Cylinder filling, 0..1.
    pub load: f32,
    /// Exhaust temperature, 0 (cold) .. 1 (glowing).
    pub heat: f32,
    /// Flame at the end of each exhaust pipe from overrun pops, 0..1.
    pub flames: [f32; 2],
    /// Simulation seconds since the engine blew up.
    pub blown: Option<f32>,
    /// Current gearbox position (0 = neutral).
    pub gear: i32,
    /// 0 = FWD, 1 = RWD, 2 = AWD.
    pub drivetrain: i32,
    /// Fraction of the preset's original tyre tread remaining, 0..1.
    pub tread_remaining: f32,
    pub steering_angle: f32,
    pub show_body: bool,
    pub show_transmission: bool,
    pub show_tires: bool,
}

#[derive(Clone, Copy)]
struct Road {
    wheel_r: f32,
    layout: WheelLayout,
    ground_y: f32,
    front_tread_mm: f32,
    rear_tread_mm: f32,
    gear_count: usize,
    gear_ratios: [f32; 8],
    final_drive: f32,
    front_z: f32,
    rear_z: f32,
    track: f32,
}

struct Cyl {
    bank: usize,
    z: f32,
    /// Cylinder axis, pointing from the crank to the head (in the XY plane).
    axis: Vec2,
    /// Perpendicular to the axis, pointing to the intake side.
    side: Vec2,
    /// Firing angle from the firing order, degrees.
    fire: f32,
    /// Angle of this cylinder's crank pin at crank angle 0, degrees.
    pin0: f32,
    /// Exhaust collector this cylinder feeds.
    pipe: usize,
    /// Its rod hangs off a knuckle pin on the master rod (radial engines) instead of the crank pin.
    link: bool,
}

struct Collector {
    /// Collector centre line, start and end.
    a: Vec3,
    b: Vec3,
    turbo: Option<Turbo>,
}

#[derive(Clone, Copy)]
struct Turbo {
    centre: Vec3,
}

pub struct EngineModel {
    arrangement: Arrangement,
    audi: bool,
    cyls: Vec<Cyl>,
    bore: f32,
    /// Crank radius (half the stroke) and connecting rod length.
    r: f32,
    l: f32,
    /// Crank direction of rotation: +1 counter-clockwise, -1 clockwise seen from the front.
    rot: f32,
    deck: f32,
    valves: usize,
    pushrods: bool,
    diesel: bool,
    two_stroke: bool,
    /// Cycle position at which the exhaust opens, and the length of the working cycle, degrees.
    exhaust_opens: f32,
    cycle_len: f32,
    z_front: f32,
    z_rear: f32,
    collectors: Vec<Collector>,
    accent: Vec3,
    /// The cylinder that lets go when the engine blows.
    broken: usize,
    /// Radial engines: radius of the knuckle pins on the master rod hub and length of the
    /// articulated rods.
    knuckle_r: f32,
    link_l: f32,
    /// The propeller the engine turns, if its load is one.
    prop: Option<Prop>,
    /// Road wheels and open chassis, if this engine drives a car or motorcycle.
    road: Option<Road>,
    /// Bounding sphere and floor height, for the camera and the ground.
    pub center: Vec3,
    pub radius: f32,
    pub floor: f32,
    /// Half extent of the engine on the ground (X, Z).
    pub footprint: Vec2,
}

fn v3(p: Vec2, z: f32) -> Vec3 {
    Vec3::new(p.x, p.y, z)
}

fn ang_dist(a: f32, b: f32) -> f32 {
    let d = (a - b).rem_euclid(360.0);
    d.min(360.0 - d)
}

fn rotate(v: Vec2, rad: f32) -> Vec2 {
    let (s, c) = rad.sin_cos();
    Vec2::new(v.x * c - v.y * s, v.x * s + v.y * c)
}

/// Cylinder of radius `r` from `a` to `b`.
fn cyl_between(a: Vec3, b: Vec3, r: f32) -> Mat4 {
    let d = b - a;
    let len = d.length().max(1e-6);
    let rot = Quat::from_rotation_arc(Vec3::Y, d / len);
    Mat4::from_scale_rotation_translation(Vec3::new(2.0 * r, len, 2.0 * r), rot, (a + b) * 0.5)
}

fn wheel_spokes(
    o: &mut Out,
    center: Vec3,
    axis: Vec3,
    face_offset: f32,
    radius: f32,
    hub_radius: f32,
    count: usize,
    angle: f32,
) {
    let axis = axis.normalize();
    let around = axis.cross(Vec3::Y).normalize();
    for face in [-1.0f32, 1.0] {
        let at = center + axis * face * face_offset;
        let point = |a: f32, r: f32| {
            at + Vec3::Y * ((a + angle).cos() * r) + around * ((a + angle).sin() * r)
        };
        for spoke in 0..count {
            let a = spoke as f32 * TAU / count as f32;
            let b = point(a, radius);
            let inner = point(a + 0.12, hub_radius);
            o.solid(Mesh::Cylinder, cyl_between(inner, b, 0.009), ALUMINIUM);
        }
        for segment in 0..16 {
            let a = segment as f32 * TAU / 16.0;
            let b = (segment + 1) as f32 * TAU / 16.0;
            o.solid(
                Mesh::Cylinder,
                cyl_between(point(a, radius), point(b, radius), 0.006),
                STEEL,
            );
        }
    }
}

/// Cylinder of radius `r` and length `len` along Z, centred at `c`.
fn cyl_z(c: Vec3, r: f32, len: f32) -> Mat4 {
    Mat4::from_scale_rotation_translation(
        Vec3::new(2.0 * r, len, 2.0 * r),
        Quat::from_rotation_x(FRAC_PI_2),
        c,
    )
}

/// Box centred at `c` with edges along the (orthonormal) axes `x`, `y`, `z` and the given size.
fn cuboid(c: Vec3, x: Vec3, y: Vec3, z: Vec3, size: Vec3) -> Mat4 {
    Mat4::from_cols(
        (x * size.x).extend(0.0),
        (y * size.y).extend(0.0),
        (z * size.z).extend(0.0),
        c.extend(1.0),
    )
}

/// Smooth valve lift 0..1 for a valve open from `open` to `open + 240` cycle degrees.
fn lift(c: f32, open: f32) -> f32 {
    let t = (c - open).rem_euclid(720.0) / 240.0;
    if t < 1.0 {
        0.5 - 0.5 * (TAU * t).cos()
    } else {
        0.0
    }
}

const EXHAUST_OPENS: f32 = 140.0;
const INTAKE_OPENS: f32 = 340.0;
/// A two-stroke's piston uncovers the exhaust port this far after top dead centre and covers
/// it again as far before the next one.
const PORT_OPENS: f32 = 95.0;

/// A part thrown out of the engine.
struct Flight {
    /// The part as it sat in the engine.
    part: Part,
    vel: Vec3,
    spin_axis: Vec3,
    /// Tumbling speed, rad/s.
    spin: f32,
    /// It leaves glowing hot.
    hot: bool,
}

impl Flight {
    /// Random tumble for a part thrown with `vel`; large parts turn slower.
    fn new(part: Part, vel: Vec3, hot: bool, rng: &mut Rng) -> Self {
        let spin_axis =
            Vec3::new(rng.bipolar(), rng.bipolar(), rng.bipolar()).normalize_or(Vec3::X);
        let size = (0..3)
            .map(|i| part.xf.col(i).truncate().length())
            .fold(0.0, f32::max);
        let spin = (6.0 + 16.0 * rng.uniform()) / (1.0 + 8.0 * size);
        Self {
            part,
            vel,
            spin_axis,
            spin,
            hot,
        }
    }

    fn draw(&self, o: &mut Out, t: f32, floor: f32) {
        let mut part = self.part;
        part.xf = self.motion(t, floor) * part.xf;
        if self.hot && part.pass == Pass::Opaque {
            part.emit += Vec3::new(1.0, 0.35, 0.05) * 2.5 * (-t / 1.2).exp();
        }
        o.parts.push(part);
    }

    /// Rigid motion from where the part sat to where it is `t` seconds after the explosion:
    /// ballistic, tumbling flight until a corner touches the ground, then it tips over onto
    /// its flattest side and slides to a stop.
    fn motion(&self, t: f32, floor: f32) -> Mat4 {
        const G: f32 = 9.81;
        const STEP: f32 = 1.0 / 120.0;
        let rest = self.part.xf;
        let start = rest.w_axis.truncate();
        // The part's shape, centred on the origin.
        let shape = Mat4::from_cols(rest.x_axis, rest.y_axis, rest.z_axis, Vec4::W);
        let turn = |t: f32| Quat::from_axis_angle(self.spin_axis, self.spin * t);
        let fall = |t: f32| start + self.vel * t + Vec3::new(0.0, -0.5 * G * t * t, 0.0);
        // Half the height of the part's bounding box turned by `q`.
        let half_height = |q: Quat| {
            0.5 * (0..3)
                .map(|i| (q * shape.col(i).truncate()).y.abs())
                .sum::<f32>()
        };
        let touches = |t: f32| fall(t).y - half_height(turn(t)) <= floor;

        let mut t_hit = 0.0;
        while t_hit < t && !touches(t_hit) {
            t_hit += STEP;
        }
        let (pos, q) = if t_hit >= t && !touches(t) {
            (fall(t), turn(t))
        } else {
            // Settle onto the side whose axis is short and already close to vertical.
            let q_land = turn(t_hit);
            let axis = (0..3)
                .map(|i| q_land * shape.col(i).truncate())
                .min_by(|a, b| {
                    let score = |v: &Vec3| v.length() / (0.3 + v.normalize_or_zero().y.abs());
                    score(a).total_cmp(&score(b))
                })
                .unwrap_or(Vec3::Y)
                .normalize_or(Vec3::Y);
            let flat =
                Quat::from_rotation_arc(axis, if axis.y >= 0.0 { Vec3::Y } else { Vec3::NEG_Y })
                    * q_land;
            let s = t - t_hit;
            let tip = 1.0 - (-s * 9.0).exp();
            let q = q_land.slerp(flat, tip);
            let land = fall(t_hit);
            let slide = (1.0 - (-s * 4.0).exp()) / 4.0;
            let h = Vec3::new(self.vel.x, 0.0, self.vel.z) * 0.5 * slide;
            (
                Vec3::new(land.x + h.x, floor + half_height(q), land.z + h.z),
                q,
            )
        };
        Mat4::from_rotation_translation(q, pos) * Mat4::from_translation(-start)
    }
}

/// The engine has blown: parts drawn with `Out::loose` may be torn off and thrown.
#[derive(Clone, Copy)]
struct Blast {
    /// Seconds since the explosion.
    t: f32,
    /// Where it went off.
    at: Vec3,
    /// Distance over which it tears parts off.
    reach: f32,
    floor: f32,
}

/// Names a part (or group of parts) the explosion may tear off, so it makes the same choice
/// for it in every frame.
#[derive(Clone, Copy)]
struct Id(u32);

impl Id {
    fn new(name: &str) -> Self {
        Self(fnv1a(0x811C_9DC5, name.as_bytes()))
    }

    /// The `i`-th of several parts with this name.
    fn at(self, i: usize) -> Self {
        Self(fnv1a(self.0, &(i as u32).to_le_bytes()))
    }
}

fn fnv1a(mut h: u32, bytes: &[u8]) -> u32 {
    for &byte in bytes {
        h ^= byte as u32;
        h = h.wrapping_mul(0x0100_0193);
    }
    h
}

struct Out<'a> {
    parts: &'a mut Vec<Part>,
    blast: Option<Blast>,
}

impl<'a> Out<'a> {
    fn new(parts: &'a mut Vec<Part>, blast: Option<Blast>) -> Self {
        Self { parts, blast }
    }

    fn push(&mut self, part: Part) {
        self.parts.push(part);
    }

    /// Draws what `draw` draws as parts the explosion may tear off, each one on its own with
    /// probability `chance` (less further from the blast). Within the group a part is known
    /// by its place in the order `draw` draws them.
    fn loose(&mut self, chance: f32, id: Id, draw: impl FnOnce(&mut Out)) {
        for (k, mut part) in Self::collect(draw).into_iter().enumerate() {
            if let Some(m) = self.tear(chance, id.at(k), part.xf) {
                part.xf = m * part.xf;
            }
            self.parts.push(part);
        }
    }

    /// Like `loose`, but everything `draw` draws holds together and flies as one piece
    /// whose bounding box is `bounds`.
    fn loose_whole(&mut self, chance: f32, id: Id, bounds: Mat4, draw: impl FnOnce(&mut Out)) {
        let torn = self.tear(chance, id, bounds);
        for mut part in Self::collect(draw) {
            if let Some(m) = torn {
                part.xf = m * part.xf;
            }
            self.parts.push(part);
        }
    }

    fn collect(draw: impl FnOnce(&mut Out)) -> Vec<Part> {
        let mut parts = Vec::new();
        draw(&mut Out::new(&mut parts, None));
        parts
    }

    /// Whether the explosion tears off the part `id` with bounding box `bounds`. If so,
    /// returns the rigid motion that moves it from where it sat to where it is now.
    fn tear(&self, chance: f32, id: Id, bounds: Mat4) -> Option<Mat4> {
        let blast = self.blast?;
        let mut rng = Rng::new(id.0);
        rng.uniform();
        let off = bounds.w_axis.truncate() - blast.at;
        let d = off.length() / blast.reach;
        if rng.uniform() >= chance * 0.97 * (-d * d).exp() {
            return None;
        }
        let away = off.normalize_or(Vec3::Y);
        let dir = (away
            + Vec3::new(0.0, 0.9, 0.0)
            + Vec3::new(rng.bipolar(), rng.bipolar(), rng.bipolar()) * 0.6)
            .normalize_or(Vec3::Y);
        let speed = (1.6 + 3.0 * rng.uniform()) / (1.0 + 0.5 * d);
        let shape = Part {
            mesh: Mesh::Cube,
            pass: Pass::Opaque,
            xf: bounds,
            color: Vec4::ONE,
            mat: Vec4::ZERO,
            emit: Vec3::ZERO,
        };
        Some(Flight::new(shape, dir * speed, false, &mut rng).motion(blast.t, blast.floor))
    }

    fn solid(&mut self, mesh: Mesh, xf: Mat4, m: Material) {
        self.hot(mesh, xf, m, Vec3::ZERO);
    }

    fn hot(&mut self, mesh: Mesh, xf: Mat4, m: Material, glow: Vec3) {
        self.push(Part {
            mesh,
            pass: Pass::Opaque,
            xf,
            color: m.color.extend(1.0),
            mat: Vec4::new(m.metal, m.rough, 0.0, 0.0),
            emit: glow,
        });
    }

    fn ghost(&mut self, mesh: Mesh, xf: Mat4, tint: Vec3, alpha: f32) {
        self.push(Part {
            mesh,
            pass: Pass::Ghost,
            xf,
            color: tint.extend(alpha),
            mat: Vec4::new(0.0, 0.5, 0.0, 0.0),
            emit: Vec3::ZERO,
        });
    }

    /// Glowing volume; spheres fade out towards their silhouette, other shapes keep some edge.
    fn glow(&mut self, mesh: Mesh, xf: Mat4, color: Vec3, strength: f32) {
        if strength > 1e-3 {
            let edge = if mesh == Mesh::Sphere { 0.0 } else { 0.25 };
            self.parts.push(Part {
                mesh,
                pass: Pass::Glow,
                xf,
                color: color.extend(1.0),
                mat: Vec4::new(0.0, edge, strength, 0.0),
                emit: Vec3::ZERO,
            });
        }
    }

    /// Soft, dense-in-the-middle puff of smoke.
    fn smoke(&mut self, xf: Mat4, tint: Vec3, alpha: f32) {
        self.parts.push(Part {
            mesh: Mesh::Sphere,
            pass: Pass::Ghost,
            xf,
            color: tint.extend(alpha),
            mat: Vec4::new(0.0, 1.0, 0.0, KIND_SMOKE),
            emit: Vec3::ZERO,
        });
    }
}

impl EngineModel {
    pub fn new(spec: &EngineSpec) -> Self {
        let g = &spec.geometry;
        let b = g.bore_mm * 1e-3;
        let r = g.stroke_mm * 0.5e-3;
        let l = 3.3 * r;
        let n = spec.cylinders();
        let radial = g.arrangement == Arrangement::Radial;
        let x_engine = matches!(g.arrangement, Arrangement::X(_));
        // An X engine's four rods per crank pin need a longer pin, so its cylinders sit further
        // apart.
        let pitch = if radial {
            0.0
        } else if x_engine {
            1.45 * b
        } else {
            1.17 * b
        };
        let stagger = match g.arrangement {
            Arrangement::Inline | Arrangement::Radial => 0.0,
            Arrangement::V(_) => 0.3 * b,
            Arrangement::X(_) => 0.23 * b,
            Arrangement::Boxer => 0.5 * b,
        };

        // Position along the crank: index within the bank, cylinder 1 at the front.
        let per_bank = g.bank.iter().copied().max().unwrap_or(0) + 1;
        let mut count = vec![0usize; per_bank];
        let mut zs = Vec::with_capacity(n);
        for i in 0..n {
            let k = count[g.bank[i]];
            count[g.bank[i]] += 1;
            zs.push(-(k as f32) * pitch - g.bank[i] as f32 * stagger);
        }
        let mid = (zs.iter().copied().fold(f32::MIN, f32::max)
            + zs.iter().copied().fold(f32::MAX, f32::min))
            * 0.5;
        for z in zs.iter_mut() {
            *z -= mid;
        }

        // Real cranks turn clockwise seen from the front.
        let rot = -1.0;
        let bank_angles = |swap: bool| -> Vec<f32> {
            let mut a = match g.arrangement {
                Arrangement::Inline | Arrangement::Radial => vec![90.0, 90.0],
                Arrangement::V(v) => vec![90.0 + v * 0.5, 90.0 - v * 0.5],
                Arrangement::Boxer => vec![180.0, 0.0],
                // Upper left, upper right, lower left, lower right.
                Arrangement::X(v) => vec![
                    90.0 + v * 0.5,
                    90.0 - v * 0.5,
                    270.0 - v * 0.5,
                    270.0 + v * 0.5,
                ],
            };
            if swap {
                a.swap(0, 1);
            }
            a
        };
        // Direction of each cylinder, degrees. A radial's cylinders sit where the single crank
        // pin is when each of them fires, cylinder 1 at the top.
        let cyl_angle = |angles: &[f32], i: usize| -> f32 {
            if radial {
                90.0 + rot * spec.firing_angle(i)
            } else {
                angles[g.bank[i]]
            }
        };
        let exhaust_opens = if g.two_stroke {
            PORT_OPENS
        } else {
            EXHAUST_OPENS
        };
        let pin_of = |angles: &[f32], i: usize| -> f32 {
            let tdc = spec.firing_angle(i) - exhaust_opens;
            (cyl_angle(angles, i) - rot * tdc).rem_euclid(360.0)
        };
        // Pick the bank assignment that lets opposite cylinders share crank pins.
        let mismatch = |swap: bool| -> f32 {
            let a = bank_angles(swap);
            let b0: Vec<usize> = (0..n).filter(|&i| g.bank[i] == 0).collect();
            let b1: Vec<usize> = (0..n).filter(|&i| g.bank[i] == 1).collect();
            b0.iter()
                .zip(&b1)
                .map(|(&i, &j)| ang_dist(pin_of(&a, i), pin_of(&a, j)))
                .sum()
        };
        let swap = matches!(g.arrangement, Arrangement::V(_)) && mismatch(true) < mismatch(false);
        let angles = bank_angles(swap);

        let cyls: Vec<Cyl> = (0..n)
            .map(|i| {
                let a = cyl_angle(&angles, i).to_radians();
                let axis = Vec2::new(a.cos(), a.sin());
                let up_perp = Vec2::Y - axis * axis.y;
                // The intake side faces the valley: the upper one, or for an X engine's lower
                // banks the lower one. The exhausts leave on the other side.
                let side = if radial {
                    axis.perp()
                } else if up_perp.length() > 0.1 {
                    up_perp.normalize() * if x_engine && axis.y < 0.0 { -1.0 } else { 1.0 }
                } else {
                    Vec2::NEG_X
                };
                Cyl {
                    bank: g.bank[i],
                    z: zs[i],
                    axis,
                    side,
                    fire: spec.firing_angle(i),
                    pin0: pin_of(&angles, i),
                    pipe: spec.pipe_of[i],
                    link: radial && i > 0,
                }
            })
            .collect();

        let deck = r + l + 0.35 * b;
        // A radial has its nose case in front and the intake diffuser and accessory case behind.
        let (z_front, z_rear) = if radial {
            (1.3 * b, -1.8 * b)
        } else {
            (
                zs.iter().copied().fold(f32::MIN, f32::max) + 0.62 * b,
                zs.iter().copied().fold(f32::MAX, f32::min) - 0.62 * b,
            )
        };

        let accent = if g.two_stroke {
            Vec3::new(0.8, 0.3, 0.0)
        } else if x_engine {
            Vec3::new(0.5, 0.33, 0.02)
        } else if spec.name.de.starts_with("V12") || spec.name.de.contains("Flatplane") {
            Vec3::new(0.55, 0.02, 0.015)
        } else if g.pushrods {
            Vec3::new(0.75, 0.22, 0.01)
        } else if g.diesel {
            Vec3::new(0.03, 0.03, 0.035)
        } else if matches!(g.arrangement, Arrangement::Boxer) {
            Vec3::new(0.5, 0.03, 0.03)
        } else if radial {
            Vec3::new(0.06, 0.16, 0.08)
        } else if n == 6 {
            Vec3::new(0.02, 0.05, 0.15)
        } else {
            Vec3::new(0.12, 0.13, 0.15)
        };

        let mut model = Self {
            arrangement: g.arrangement,
            audi: spec.name.en == "Audi R8 5.2 FSI V10",
            cyls,
            bore: b,
            r,
            l,
            rot,
            deck,
            valves: g.valves_per_cyl,
            pushrods: g.pushrods,
            diesel: g.diesel,
            two_stroke: g.two_stroke,
            exhaust_opens,
            cycle_len: spec.cycle_deg(),
            z_front,
            z_rear,
            collectors: Vec::new(),
            accent,
            // A radial's second cylinder points up and outwards, so its piston flies clear.
            broken: if radial { 1 } else { n / 2 },
            knuckle_r: 0.4 * b,
            link_l: l - 0.4 * b,
            prop: spec.load.propeller().map(|p| Prop {
                radius: 0.5 * p.diameter,
                blades: p.blades,
            }),
            road: None,
            center: Vec3::ZERO,
            radius: 1.0,
            floor: 0.0,
            footprint: Vec2::ONE,
        };
        model.collectors = if radial || g.two_stroke {
            Vec::new()
        } else {
            model.plan_exhaust(spec.turbo.is_some())
        };

        if let (Some(layout), Some(wheel_r), Some((front_tread_mm, rear_tread_mm))) = (
            spec.load.vehicle_layout(),
            spec.load.wheel_radius(),
            spec.load.tread_depths_mm(),
        ) {
            let mut engine_parts = Vec::new();
            let pose = Pose::default();
            model.static_parts(&pose, &mut engine_parts);
            model.moving_parts(&pose, Spin::default(), &mut engine_parts);
            let engine_floor = engine_parts
                .iter()
                .filter(|p| p.mat.w != KIND_GROUND)
                .flat_map(|p| {
                    (0..8).map(move |corner| {
                        let c = Vec3::new(
                            if corner & 1 == 0 { -0.5 } else { 0.5 },
                            if corner & 2 == 0 { -0.5 } else { 0.5 },
                            if corner & 4 == 0 { -0.5 } else { 0.5 },
                        );
                        p.xf.transform_point3(c).y
                    })
                })
                .fold(f32::INFINITY, f32::min);
            model.floor = engine_floor - 0.01;
            model.road = Some(Road {
                wheel_r,
                layout,
                ground_y: model.floor,
                front_tread_mm,
                rear_tread_mm,
                gear_count: spec.gearbox.gears.len(),
                gear_ratios: std::array::from_fn(|i| {
                    spec.gearbox.gears.get(i).copied().unwrap_or(1.0)
                }),
                final_drive: spec.gearbox.final_drive,
                front_z: if layout == WheelLayout::Car {
                    (model.z_front + 0.65).max(1.05)
                } else {
                    0.78
                },
                rear_z: if layout == WheelLayout::Car {
                    (model.z_rear - 0.75).min(-1.05)
                } else {
                    -0.78
                },
                track: if layout == WheelLayout::Car {
                    1.55
                } else {
                    0.18
                },
            });
        }

        // Bounding box of the whole engine and road chassis.
        let mut parts = Vec::new();
        let pose = Pose::default();
        model.static_parts(&pose, &mut parts);
        model.moving_parts(&pose, Spin::default(), &mut parts);
        let (mut lo, mut hi) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
        for p in parts.iter().filter(|p| p.mat.w != KIND_GROUND) {
            for corner in 0..8 {
                let c = Vec3::new(
                    if corner & 1 == 0 { -0.5 } else { 0.5 },
                    if corner & 2 == 0 { -0.5 } else { 0.5 },
                    if corner & 4 == 0 { -0.5 } else { 0.5 },
                );
                let w = p.xf.transform_point3(c);
                lo = lo.min(w);
                hi = hi.max(w);
            }
        }
        if let Some(prop) = model.prop {
            // The whole propeller disc, whatever angle the blades stopped at.
            let (rp, zp) = (prop.radius, model.prop_z());
            lo = lo.min(Vec3::new(-rp, -rp, zp));
            hi = hi.max(Vec3::new(rp, rp, zp));
        }
        if let Some(road) = model.road {
            let r = road.wheel_r;
            lo = lo.min(Vec3::new(
                -road.track * 0.5 - r * 0.45,
                road.ground_y,
                road.rear_z - r,
            ));
            hi = hi.max(Vec3::new(
                road.track * 0.5 + r * 0.45,
                road.ground_y + r * 2.8,
                road.front_z + r,
            ));
            model.floor = road.ground_y;
        }
        model.center = (lo + hi) * 0.5;
        model.radius = (hi - lo).length() * 0.5;
        model.floor = lo.y - 0.01;
        model.footprint = Vec2::new(hi.x - lo.x, hi.z - lo.z) * 0.5;
        model
    }

    fn port(&self, c: &Cyl, out_side: f32) -> Vec3 {
        let b = self.bore;
        v3(
            c.axis * (self.deck + 0.4 * b) + c.side * (out_side * 0.7 * b),
            c.z,
        )
    }

    /// Exhaust routing: each collector gathers the headers of its cylinders.
    fn plan_exhaust(&self, turbo: bool) -> Vec<Collector> {
        let b = self.bore;
        let pipes = self.cyls.iter().map(|c| c.pipe).max().unwrap_or(0) + 1;
        (0..pipes)
            .filter_map(|p| {
                let members: Vec<&Cyl> = self.cyls.iter().filter(|c| c.pipe == p).collect();
                if members.is_empty() {
                    return None;
                }
                // Collector below and outside the exhaust ports; an X engine's sits level with
                // the crank, in the side valley between its upper and lower bank.
                let drop = if self.x_engine() { 0.0 } else { 1.1 * b };
                let mut xy = Vec2::ZERO;
                for c in &members {
                    let port = self.port(c, -1.0);
                    xy += Vec2::new(port.x, port.y) - c.side * 0.55 * b - Vec2::new(0.0, drop);
                }
                xy /= members.len() as f32;
                let zmax = members.iter().map(|c| c.z).fold(f32::MIN, f32::max);
                let zmin = members.iter().map(|c| c.z).fold(f32::MAX, f32::min);
                let out = (xy - Vec2::new(0.0, xy.y)).normalize_or(Vec2::NEG_X) * 0.75 * b;
                let turbo = turbo.then(|| Turbo {
                    centre: v3(xy + out + Vec2::new(0.0, 0.2 * b), (zmin + zmax) * 0.5),
                });
                Some(Collector {
                    a: v3(xy, zmax + 0.15 * b),
                    b: v3(xy, zmin - 0.15 * b),
                    turbo,
                })
            })
            .collect()
    }

    fn pin(&self, c: &Cyl, theta: f32) -> Vec2 {
        let a = (c.pin0 + self.rot * theta).to_radians();
        Vec2::new(a.cos(), a.sin()) * self.r
    }

    /// Distance of the piston pin from the crank axis.
    fn piston(&self, c: &Cyl, pin: Vec2) -> f32 {
        let pu = pin.dot(c.axis);
        let pw = pin.dot(c.axis.perp());
        pu + (self.l * self.l - pw * pw).max(0.0).sqrt()
    }

    /// The engine turns a propeller, whose tips sweep much further than anything else.
    pub fn has_propeller(&self) -> bool {
        self.prop.is_some()
    }

    fn radial(&self) -> bool {
        self.arrangement == Arrangement::Radial
    }

    fn x_engine(&self) -> bool {
        matches!(self.arrangement, Arrangement::X(_))
    }

    /// Where the rod's lower end sits (crank pin, or knuckle pin on a radial's master rod)
    /// and the piston pin's distance from the crank axis.
    fn rod(&self, c: &Cyl, theta: f32) -> (Vec2, f32) {
        let pin = self.pin(c, theta);
        if !c.link {
            return (pin, self.piston(c, pin));
        }
        let knuckle = self.knuckle(c, theta);
        let ku = knuckle.dot(c.axis);
        let kw = knuckle.dot(c.axis.perp());
        (
            knuckle,
            ku + (self.link_l * self.link_l - kw * kw).max(0.0).sqrt(),
        )
    }

    /// Angle (radians) the master rod swings away from its cylinder's axis.
    fn swing(&self, theta: f32) -> f32 {
        let m = &self.cyls[0];
        let pin = self.pin(m, theta);
        let d = m.axis * self.piston(m, pin) - pin;
        m.axis.perp_dot(d).atan2(m.axis.dot(d))
    }

    /// Knuckle pin of an articulated rod: fixed on the master rod hub, so it turns with the
    /// master rod's swing.
    fn knuckle(&self, c: &Cyl, theta: f32) -> Vec2 {
        self.pin(c, theta) + rotate(c.axis, self.swing(theta)) * self.knuckle_r
    }

    /// Radius of a radial's crankcase.
    fn case_r(&self) -> f32 {
        self.l - self.r + 0.05 * self.bore
    }

    /// Axial position of the propeller: on the nose case of a radial, ahead of the pulley
    /// otherwise.
    fn prop_z(&self) -> f32 {
        self.z_front + if self.radial() { 0.25 } else { 0.9 } * self.bore
    }

    /// Position in the working cycle, degrees: 0 = top dead centre at ignition.
    fn cycle(&self, c: &Cyl, theta: f32) -> f32 {
        (theta - c.fire + self.exhaust_opens).rem_euclid(self.cycle_len)
    }

    /// Valve positions of a cylinder: (offset along the side, offset along Z, is intake).
    fn valve_layout(&self) -> Vec<(f32, f32, bool)> {
        let b = self.bore;
        if self.valves >= 4 {
            vec![
                (0.21 * b, 0.19 * b, true),
                (0.21 * b, -0.19 * b, true),
                (-0.21 * b, 0.19 * b, false),
                (-0.21 * b, -0.19 * b, false),
            ]
        } else {
            vec![(0.04 * b, 0.21 * b, true), (-0.04 * b, -0.21 * b, false)]
        }
    }

    /// Parts that do not move with the crank (they may still change colour).
    pub fn static_parts(&self, pose: &Pose, out: &mut Vec<Part>) {
        let mut o = Out::new(out, self.blast(pose));
        let b = self.bore;
        let deck = self.deck;
        let bottom = self.l - self.r - 0.3 * b;
        let charred = if pose.blown.is_some() { 0.45 } else { 1.0 };

        // Ground: a wide flat disc, shaded procedurally (see-through, drawn before the other
        // see-through parts).
        let floor = self.floor;
        o.parts.push(Part {
            mesh: Mesh::Cylinder,
            pass: Pass::Ghost,
            xf: Mat4::from_scale_rotation_translation(
                Vec3::new(30.0 * self.radius, 0.002, 30.0 * self.radius),
                Quat::IDENTITY,
                Vec3::new(self.center.x, floor - 0.001, self.center.z),
            ),
            color: Vec4::ONE,
            mat: Vec4::new(0.0, 1.0, 0.0, KIND_GROUND),
            emit: Vec3::ZERO,
        });

        // Main bearing journal through the whole crank.
        o.solid(
            Mesh::Cylinder,
            cyl_z(
                Vec3::new(0.0, 0.0, (self.z_front + self.z_rear) * 0.5),
                0.23 * b,
                self.z_front - self.z_rear + 0.4 * b,
            ),
            STEEL,
        );
        if let Some(prop) = self.prop {
            self.test_stand(&mut o, prop);
        }
        if let Some(road) = self.road {
            self.road_static(&mut o, pose, road);
        }
        if self.radial() {
            self.radial_static(&mut o, pose, charred);
            return;
        }
        if self.two_stroke {
            self.two_stroke_static(&mut o, pose, charred);
            return;
        }

        let banks = self.cyls.iter().map(|c| c.bank).max().unwrap_or(0) + 1;
        let block_tint = Vec3::new(0.55, 0.68, 0.9) * charred;
        for bank in 0..banks {
            let members: Vec<&Cyl> = self.cyls.iter().filter(|c| c.bank == bank).collect();
            let c0 = members[0];
            let zmax = members.iter().map(|c| c.z).fold(f32::MIN, f32::max) + 0.6 * b;
            let zmin = members.iter().map(|c| c.z).fold(f32::MAX, f32::min) - 0.6 * b;
            let (x, y, z) = (v3(c0.side, 0.0), v3(c0.axis, 0.0), Vec3::Z);
            let zc = (zmax + zmin) * 0.5;
            let len = zmax - zmin;
            // Cylinder block of this bank.
            o.ghost(
                Mesh::Cube,
                cuboid(
                    v3(c0.axis * (bottom + deck) * 0.5, zc),
                    x,
                    y,
                    z,
                    Vec3::new(1.3 * b, deck - bottom, len),
                ),
                block_tint,
                0.05,
            );
            // Cylinder head and valve cover.
            o.ghost(
                Mesh::Cube,
                cuboid(
                    v3(c0.axis * (deck + 0.42 * b), zc),
                    x,
                    y,
                    z,
                    Vec3::new(1.3 * b, 0.84 * b, len),
                ),
                block_tint,
                0.06,
            );
            o.loose(1.0, Id::new("valve cover").at(bank), |o| {
                o.ghost(
                    Mesh::Cube,
                    cuboid(
                        v3(c0.axis * (deck + 1.0 * b), zc),
                        x,
                        y,
                        z,
                        Vec3::new(1.15 * b, 0.3 * b, len - 0.1 * b),
                    ),
                    self.accent * charred,
                    0.35,
                );
            });

            if !self.pushrods {
                // Overhead camshafts above the valves.
                o.loose(0.8, Id::new("camshafts").at(bank), |o| {
                    for (s, _, _) in self.valve_layout().into_iter().step_by(2) {
                        let p = c0.axis * (deck + 0.75 * b) + c0.side * s;
                        o.solid(
                            Mesh::Cylinder,
                            cyl_z(v3(p, zc), 0.055 * b, len - 0.1 * b),
                            STEEL,
                        );
                    }
                });
            }

            // Intake: runner per cylinder into the plenum.
            let plenum = self.plenum(c0);
            let intake_tint = Vec3::new(0.35, 0.4, 0.5) * charred;
            // One plenum per valley.
            if bank == 0
                || self.arrangement == Arrangement::Inline
                || (self.x_engine() && bank == 2)
            {
                let full = self.z_front - self.z_rear;
                o.loose(0.6, Id::new("plenum").at(bank), |o| {
                    o.ghost(
                        Mesh::Cylinder,
                        cyl_z(
                            v3(plenum, (self.z_front + self.z_rear) * 0.5),
                            0.4 * b,
                            full,
                        ),
                        intake_tint,
                        0.1,
                    );
                });
            }
            o.loose(1.0, Id::new("runners").at(bank), |o| {
                for c in &members {
                    o.ghost(
                        Mesh::Cylinder,
                        cyl_between(self.port(c, 1.0), v3(plenum, c.z), 0.15 * b),
                        intake_tint,
                        0.1,
                    );
                }
            });
        }

        // Cylinder liners.
        for (i, c) in self.cyls.iter().enumerate() {
            o.ghost(
                Mesh::Cylinder,
                cyl_between(v3(c.axis * bottom, c.z), v3(c.axis * deck, c.z), 0.53 * b),
                block_tint,
                0.04,
            );
            // Spark plug or injector.
            let (m, rad) = if self.diesel {
                (RUBBER, 0.05 * b)
            } else {
                (CERAMIC, 0.06 * b)
            };
            let plug = c.side * if self.valves >= 4 { 0.0 } else { 0.32 * b };
            o.loose(1.0, Id::new("plug").at(i), |o| {
                o.solid(
                    Mesh::Cylinder,
                    cyl_between(
                        v3(c.axis * (deck + 0.03 * b) + plug, c.z),
                        v3(c.axis * (deck + 1.05 * b) + plug, c.z),
                        rad,
                    ),
                    m,
                );
            });
        }

        // Crankcase and oil pan.
        let case_half = self.r + 0.6 * b;
        let zc = (self.z_front + self.z_rear) * 0.5;
        let zl = self.z_front - self.z_rear;
        o.ghost(
            Mesh::Cube,
            cuboid(
                Vec3::new(0.0, -0.1 * b, zc),
                Vec3::X,
                Vec3::Y,
                Vec3::Z,
                Vec3::new(2.0 * case_half, 2.0 * case_half - 0.2 * b, zl),
            ),
            block_tint,
            0.05,
        );
        // An X engine's lower banks sit where the oil pan would be; it has a dry sump.
        if !self.x_engine() {
            o.loose(0.6, Id::new("oil pan"), |o| {
                o.ghost(
                    Mesh::Cube,
                    cuboid(
                        Vec3::new(0.0, -case_half - 0.45 * b, zc),
                        Vec3::X,
                        Vec3::Y,
                        Vec3::Z,
                        Vec3::new(2.0 * case_half - 0.3 * b, 0.9 * b, zl - 0.3 * b),
                    ),
                    Vec3::new(0.2, 0.22, 0.26) * charred,
                    0.14,
                );
            });
        }

        // Exhaust, glowing with heat.
        let t = ((pose.heat - 0.35) / 0.65).clamp(0.0, 1.0);
        let glow = Vec3::new(1.0, 0.12 + 0.15 * t, 0.02 + 0.02 * t) * (t * t * 0.9);
        let iron = Material {
            color: IRON.color * charred,
            ..IRON
        };
        for (i, c) in self.cyls.iter().enumerate() {
            let col = &self.collectors[c.pipe.min(self.collectors.len() - 1)];
            let p0 = self.port(c, -1.0);
            let p1 = p0 - v3(c.side * 0.55 * b, 0.0);
            let p2 = Vec3::new(col.a.x, col.a.y, c.z);
            o.loose(1.0, Id::new("header").at(i), |o| {
                o.hot(
                    Mesh::Sphere,
                    Mat4::from_scale_rotation_translation(
                        Vec3::splat(0.34 * b),
                        Quat::IDENTITY,
                        p1,
                    ),
                    iron,
                    glow,
                );
                o.hot(Mesh::Cylinder, cyl_between(p0, p1, 0.17 * b), iron, glow);
                o.hot(Mesh::Cylinder, cyl_between(p1, p2, 0.17 * b), iron, glow);
            });
        }
        for (k, col) in self.collectors.iter().enumerate() {
            o.loose(0.6, Id::new("collector").at(k), |o| {
                o.hot(
                    Mesh::Cylinder,
                    cyl_between(col.a, col.b, 0.26 * b),
                    iron,
                    glow,
                )
            });
            o.loose(1.0, Id::new("turbo and tailpipe").at(k), |o| {
                if let Some(tb) = col.turbo {
                    // Turbine (hot side) and compressor housing next to it.
                    let turbine = self.tailpipe_start(col);
                    o.hot(
                        Mesh::Cylinder,
                        cyl_z(turbine, 0.5 * b, 0.42 * b),
                        iron,
                        glow,
                    );
                    o.hot(
                        Mesh::Cylinder,
                        cyl_between(Vec3::new(col.a.x, col.a.y, turbine.z), turbine, 0.2 * b),
                        iron,
                        glow,
                    );
                    o.ghost(
                        Mesh::Cylinder,
                        cyl_z(tb.centre - Vec3::new(0.0, 0.0, 0.25 * b), 0.48 * b, 0.4 * b),
                        Vec3::new(0.7, 0.75, 0.8) * charred,
                        0.18,
                    );
                    o.solid(
                        Mesh::Cylinder,
                        cyl_z(
                            tb.centre - Vec3::new(0.0, 0.0, 0.25 * b),
                            0.12 * b,
                            0.42 * b,
                        ),
                        ALUMINIUM,
                    );
                    self.tailpipe(o, turbine, iron, glow * 0.6);
                } else {
                    self.tailpipe(o, self.tailpipe_start(col), iron, glow * 0.7);
                }
            });
        }

        if self.pushrods {
            // Camshaft in the block, in the valley above the crank.
            o.solid(
                Mesh::Cylinder,
                cyl_z(Vec3::new(0.0, self.cam_height(), zc), 0.06 * b, zl),
                STEEL,
            );
        }
    }

    /// Centre line of the intake plenum (XY).
    fn plenum(&self, c: &Cyl) -> Vec2 {
        let b = self.bore;
        match self.arrangement {
            Arrangement::Inline | Arrangement::Radial => {
                c.axis * (self.deck + 0.3 * b) + c.side * 1.5 * b
            }
            Arrangement::V(v) => {
                Vec2::new(0.0, (self.deck + 0.55 * b) * (v * 0.5).to_radians().cos())
            }
            // Upper valley for the upper banks, lower valley for the lower ones.
            Arrangement::X(v) => Vec2::new(
                0.0,
                (self.deck + 0.55 * b) * (v * 0.5).to_radians().cos() * c.axis.y.signum(),
            ),
            Arrangement::Boxer => Vec2::new(0.0, self.r + 1.1 * b),
        }
    }

    /// Height of the exhaust pipe running to the rear, below the engine.
    fn pipe_low(&self) -> f32 {
        -(self.r + 0.6 * self.bore) - 0.6 * self.bore
    }

    /// Pipe from `from` down below the engine and back past the flywheel.
    fn tailpipe(&self, o: &mut Out, from: Vec3, m: Material, glow: Vec3) {
        let b = self.bore;
        let end = self.tailpipe_end(from);
        let bend = Vec3::new(from.x, end.y, from.z);
        o.hot(Mesh::Cylinder, cyl_between(from, bend, 0.22 * b), m, glow);
        o.hot(
            Mesh::Sphere,
            Mat4::from_scale_rotation_translation(Vec3::splat(0.44 * b), Quat::IDENTITY, bend),
            m,
            glow,
        );
        o.hot(
            Mesh::Cylinder,
            cyl_between(bend, end, 0.22 * b),
            m,
            glow * 0.5,
        );
    }

    /// Open end of the tailpipe that starts at `from`.
    fn tailpipe_end(&self, from: Vec3) -> Vec3 {
        // An X engine's lower banks fill the space below, so its pipes run straight back.
        let y = if self.x_engine() {
            from.y
        } else {
            self.pipe_low().min(from.y)
        };
        Vec3::new(from.x, y, self.z_rear - 1.2 * self.bore)
    }

    /// Where each exhaust pipe's tailpipe starts: after the turbine, at the end of the
    /// collector, or at the outlet of a radial's collector ring.
    fn tailpipe_start(&self, col: &Collector) -> Vec3 {
        match col.turbo {
            Some(tb) => tb.centre + Vec3::new(0.0, 0.0, 0.25 * self.bore),
            None => col.b,
        }
    }

    /// Outlet at the bottom of a radial's collector ring, and the ring's radius and Z.
    fn radial_ring(&self) -> (Vec3, f32, f32) {
        let ring_r = self.deck + 0.35 * self.bore;
        let ring_z = 1.05 * self.bore;
        (Vec3::new(0.0, -ring_r, ring_z), ring_r, ring_z)
    }

    /// Flame from a tailpipe ending at `end`: unburnt fuel igniting in the hot exhaust. It
    /// shoots out along `dir` (a unit vector), flickering with `phase` (degrees).
    fn flame(&self, o: &mut Out, end: Vec3, dir: Vec3, strength: f32, phase: f32) {
        let b = self.bore;
        let flicker = 0.8 + 0.2 * (phase * 3.7).to_radians().sin();
        let len = (0.8 + 2.4 * strength) * b * flicker;
        let along = |f: f32| end + dir * (f * len);
        let turn = Quat::from_rotation_arc(Vec3::NEG_Z, dir);
        let blob = |w: f32, l: f32, f: f32| {
            Mat4::from_scale_rotation_translation(Vec3::new(w, w, l), turn, along(f))
        };
        // A tapering tongue: white-yellow at the mouth, orange and then red towards the tip,
        // with a faint glow lighting the air around it.
        for (f, w, color, s) in [
            (0.12, 0.42, Vec3::new(1.0, 0.85, 0.55), 6.0),
            (0.35, 0.36, Vec3::new(1.0, 0.6, 0.2), 3.5),
            (0.6, 0.26, Vec3::new(1.0, 0.4, 0.08), 2.2),
            (0.85, 0.15, Vec3::new(0.9, 0.22, 0.04), 1.4),
        ] {
            o.glow(
                Mesh::Sphere,
                blob(w * b, 0.42 * len, f),
                color,
                s * strength,
            );
        }
        o.glow(
            Mesh::Sphere,
            blob(1.2 * b, 1.3 * len, 0.4),
            Vec3::new(1.0, 0.35, 0.05),
            0.25 * strength,
        );
    }

    /// Colour and strength of the gas in the combustion chamber at cycle position `cyc`.
    fn chamber_gas(&self, cyc: f32, pose: &Pose) -> (Vec3, f32) {
        let air = if pose.turning { 1.0 } else { 0.0 };
        let load = 0.35 + 0.65 * pose.load;
        let cold = Vec3::new(0.3, 0.55, 1.0);
        let fresh = Vec3::new(0.2, 0.5, 1.0);
        let burnt = Vec3::new(0.9, 0.25, 0.06);
        let open = self.exhaust_opens;
        if cyc < open {
            if pose.firing {
                let f = (-cyc / 32.0).exp();
                (
                    Vec3::new(1.0, 0.36 + 0.25 * f, 0.06 + 0.1 * f),
                    (0.3 + 4.5 * f) * load,
                )
            } else {
                (cold, 0.12 * air)
            }
        } else if self.two_stroke {
            // Ports open: the exhaust blows down while fresh charge from the transfer ports
            // pushes the rest out. Then the piston covers the ports and compresses.
            let close = 360.0 - open;
            if cyc < close {
                let fade = 1.0 - (cyc - open) / (close - open);
                if pose.firing {
                    (fresh.lerp(burnt, fade), (0.14 + 0.21 * fade) * load)
                } else {
                    (cold, 0.1 * air)
                }
            } else {
                let squeeze = (cyc - close) / (360.0 - close);
                (
                    Vec3::new(0.25, 0.55, 1.0),
                    (0.14 + 0.3 * squeeze * squeeze) * air * load,
                )
            }
        } else if cyc < 360.0 {
            let fade = 1.0 - (cyc - open) / (360.0 - open);
            if pose.firing {
                (burnt, 0.35 * fade * load)
            } else {
                (cold, 0.08 * air)
            }
        } else if cyc < 540.0 {
            (fresh, 0.14 * air * load)
        } else {
            let squeeze = (cyc - 540.0) / 180.0;
            (
                Vec3::new(0.25, 0.55, 1.0),
                (0.14 + 0.3 * squeeze * squeeze) * air * load,
            )
        }
    }

    /// Centre of a two-stroke's exhaust port in the cylinder wall, and the height of the pipe
    /// running below the engine.
    fn exhaust_port(&self) -> (Vec3, f32) {
        let b = self.bore;
        (
            Vec3::new(0.62 * b, self.deck - 0.75 * b, 0.0),
            -(self.r + 1.45 * b),
        )
    }

    /// The expansion chamber of a two-stroke as on a motorcycle: from the port forward and
    /// down, then back under the engine, across the crank. Returns where the chamber starts
    /// below the engine and its (distance back along -X, radius) profile: diverging cone,
    /// belly, converging cone and stinger.
    fn chamber_profile(&self) -> (Vec3, Vec<(f32, f32)>) {
        let b = self.bore;
        let (_, low) = self.exhaust_port();
        let mut prof = vec![(0.0, 0.2 * b), (0.5 * b, 0.22 * b)];
        for k in 1..=40 {
            let t = k as f32 / 40.0;
            prof.push(((0.5 + 3.2 * t) * b, (0.22 + 0.63 * t * t.sqrt()) * b));
        }
        prof.push((4.1 * b, 0.85 * b));
        for k in 1..=24 {
            let t = k as f32 / 24.0;
            prof.push(((4.1 + 1.6 * t) * b, (0.85 - 0.71 * t) * b));
        }
        prof.push((6.3 * b, 0.14 * b));
        (Vec3::new(1.7 * b, low, 0.0), prof)
    }

    /// Silencer after the stinger: start and end along the pipe, radius.
    fn silencer(&self) -> (f32, f32, f32) {
        let b = self.bore;
        (6.3 * b, 8.4 * b, 0.36 * b)
    }

    /// Open end of a two-stroke's silencer.
    fn chamber_end(&self) -> Vec3 {
        let (start, _) = self.chamber_profile();
        start - Vec3::X * (self.silencer().1 + 0.15 * self.bore)
    }

    /// Two-stroke single: barrel and head, round crankcase, reed block and carburettor feeding
    /// the crankcase, and the expansion chamber whose shape makes its power band.
    fn two_stroke_static(&self, o: &mut Out, pose: &Pose, charred: f32) {
        let b = self.bore;
        let deck = self.deck;
        let bottom = self.l - self.r - 0.3 * b;
        let block_tint = Vec3::new(0.55, 0.68, 0.9) * charred;
        let intake_tint = Vec3::new(0.35, 0.4, 0.5) * charred;
        let (x, y, z) = (Vec3::X, Vec3::Y, Vec3::Z);
        let case_r = self.r + 0.55 * b;

        // Barrel with its water jacket, liner, head and spark plug in the middle.
        o.ghost(
            Mesh::Cube,
            cuboid(
                Vec3::new(0.0, (case_r * 0.7 + deck) * 0.5, 0.0),
                x,
                y,
                z,
                Vec3::new(1.45 * b, deck - case_r * 0.7, 1.35 * b),
            ),
            block_tint,
            0.06,
        );
        o.ghost(
            Mesh::Cylinder,
            cyl_between(
                Vec3::new(0.0, bottom, 0.0),
                Vec3::new(0.0, deck, 0.0),
                0.53 * b,
            ),
            block_tint,
            0.04,
        );
        o.loose(1.0, Id::new("head"), |o| {
            o.ghost(
                Mesh::Cube,
                cuboid(
                    Vec3::new(0.0, deck + 0.22 * b, 0.0),
                    x,
                    y,
                    z,
                    Vec3::new(1.4 * b, 0.44 * b, 1.3 * b),
                ),
                self.accent * charred,
                0.35,
            );
        });
        o.loose(1.0, Id::new("plug"), |o| {
            o.solid(
                Mesh::Cylinder,
                cyl_between(
                    Vec3::new(0.0, deck + 0.03 * b, 0.0),
                    Vec3::new(0.0, deck + 0.8 * b, 0.0),
                    0.06 * b,
                ),
                CERAMIC,
            );
        });

        // Crankcase around the full-circle crank webs.
        let zl = self.z_front - self.z_rear;
        o.ghost(
            Mesh::Cylinder,
            cyl_z(
                Vec3::new(0.0, 0.0, (self.z_front + self.z_rear) * 0.5),
                case_r,
                zl,
            ),
            block_tint,
            0.05,
        );

        // Reed block at the foot of the barrel on the intake side, carburettor with its float
        // bowl, and the air filter.
        let reed_y = case_r * 0.75;
        o.loose(0.8, Id::new("reed block"), |o| {
            o.ghost(
                Mesh::Cube,
                cuboid(
                    Vec3::new(-0.95 * b, reed_y, 0.0),
                    x,
                    y,
                    z,
                    Vec3::new(0.45 * b, 0.7 * b, 0.9 * b),
                ),
                intake_tint,
                0.15,
            );
            for s in [-1.0f32, 1.0] {
                let petal = Quat::from_rotation_x(s * 0.35);
                o.solid(
                    Mesh::Cube,
                    Mat4::from_scale_rotation_translation(
                        Vec3::new(0.02 * b, 0.55 * b, 0.4 * b),
                        petal,
                        Vec3::new(-0.95 * b, reed_y, s * 0.12 * b),
                    ),
                    RUBBER,
                );
            }
        });
        o.loose(1.0, Id::new("carburettor"), |o| {
            o.ghost(
                Mesh::Cylinder,
                cyl_between(
                    Vec3::new(-1.15 * b, reed_y, 0.0),
                    Vec3::new(-2.0 * b, reed_y, 0.0),
                    0.3 * b,
                ),
                Vec3::new(0.7, 0.72, 0.75) * charred,
                0.3,
            );
            o.ghost(
                Mesh::Cylinder,
                cyl_between(
                    Vec3::new(-1.6 * b, reed_y - 0.25 * b, 0.0),
                    Vec3::new(-1.6 * b, reed_y - 0.75 * b, 0.0),
                    0.32 * b,
                ),
                Vec3::new(0.7, 0.72, 0.75) * charred,
                0.3,
            );
        });
        o.loose(0.7, Id::new("air filter"), |o| {
            o.ghost(
                Mesh::Cylinder,
                cyl_between(
                    Vec3::new(-2.0 * b, reed_y, 0.0),
                    Vec3::new(-2.7 * b, reed_y, 0.0),
                    0.55 * b,
                ),
                Vec3::new(0.08, 0.08, 0.09) * charred,
                0.5,
            );
        });

        // Expansion chamber, glowing with heat towards the port.
        let t = ((pose.heat - 0.35) / 0.65).clamp(0.0, 1.0);
        let glow = Vec3::new(1.0, 0.12 + 0.15 * t, 0.02 + 0.02 * t) * (t * t * 0.9);
        let iron = Material {
            color: IRON.color * charred,
            ..IRON
        };
        let (port, low) = self.exhaust_port();
        let (start, prof) = self.chamber_profile();
        let along = |d: f32| start - Vec3::X * d;
        let out = Vec3::new(1.6 * b, port.y - 0.2 * b, 0.0);
        let front = Vec3::new(2.3 * b, 0.5 * (port.y + low), 0.0);
        let below = Vec3::new(2.1 * b, low, 0.0);
        o.loose(1.0, Id::new("header"), |o| {
            let joint = |p: Vec3| {
                Mat4::from_scale_rotation_translation(Vec3::splat(0.4 * b), Quat::IDENTITY, p)
            };
            for (a, c) in [(port, out), (out, front), (front, below), (below, start)] {
                o.hot(Mesh::Cylinder, cyl_between(a, c, 0.2 * b), iron, glow);
                o.hot(Mesh::Sphere, joint(c), iron, glow);
            }
        });
        o.loose(0.6, Id::new("expansion chamber"), |o| {
            let n = prof.len() - 1;
            for (k, w) in prof.windows(2).enumerate() {
                let ((d0, r0), (d1, r1)) = (w[0], w[1]);
                // Hottest at the header, cooler towards the stinger.
                let heat = 1.0 - 0.7 * k as f32 / n as f32;
                o.hot(
                    Mesh::Cylinder,
                    cyl_between(along(d0), along(d1), (r0 + r1) * 0.5),
                    iron,
                    glow * heat,
                );
            }
        });
        o.loose(0.6, Id::new("silencer"), |o| {
            let (d0, d1, rs) = self.silencer();
            o.solid(
                Mesh::Cylinder,
                cyl_between(along(d0), along(d1), rs),
                ALUMINIUM,
            );
            o.solid(
                Mesh::Cylinder,
                cyl_between(along(d1), along(d1 + 0.15 * b), 0.1 * b),
                iron,
            );
        });
    }

    /// Crank of a two-stroke single: two full-circle webs that seal the crankcase, with the pin
    /// between them.
    fn two_stroke_crank(&self, o: &mut Out, theta: f32) {
        let b = self.bore;
        let c = &self.cyls[0];
        let pin = self.pin(c, theta);
        o.solid(
            Mesh::Cylinder,
            cyl_z(v3(pin, c.z), 0.2 * b, 0.42 * b),
            STEEL,
        );
        for dir in [-1.0f32, 1.0] {
            let z = c.z + dir * 0.27 * b;
            o.solid(
                Mesh::Cylinder,
                cyl_z(Vec3::new(0.0, 0.0, z), self.r + 0.3 * b, 0.12 * b),
                FORGED,
            );
            // Lightening holes opposite the pin show the webs turning.
            o.solid(
                Mesh::Cylinder,
                cyl_z(v3(-pin * 0.9, z + dir * 0.01 * b), 0.12 * b, 0.11 * b),
                RING,
            );
        }
    }

    /// Ignition rotor at the rear and primary drive gear at the front of a two-stroke, with a
    /// mark and teeth so their rotation shows.
    fn rotor_and_primary(&self, o: &mut Out, theta: f32) {
        let b = self.bore;
        let a = (self.rot * theta).to_radians();
        let rz = self.z_rear - 0.3 * b;
        let rr = 0.95 * b;
        o.solid(
            Mesh::Cylinder,
            cyl_z(Vec3::new(0.0, 0.0, rz), rr, 0.45 * b),
            STEEL,
        );
        let mark = rotate(Vec2::X, a);
        o.hot(
            Mesh::Cube,
            cuboid(
                v3(mark * 0.7 * rr, rz - 0.23 * b),
                v3(mark, 0.0),
                v3(mark.perp(), 0.0),
                Vec3::Z,
                Vec3::new(0.4 * rr, 0.08 * b, 0.02 * b),
            ),
            material(1.0, 0.45, 0.05, 0.0, 0.5),
            Vec3::new(1.0, 0.45, 0.05) * 0.4,
        );
        let gz = self.z_front + 0.25 * b;
        o.loose(0.8, Id::new("primary gear"), |o| {
            o.solid(
                Mesh::Cylinder,
                cyl_z(Vec3::new(0.0, 0.0, gz), 0.5 * b, 0.25 * b),
                FORGED,
            );
            for k in 0..14 {
                let d = rotate(Vec2::X, a + k as f32 * TAU / 14.0);
                o.solid(
                    Mesh::Cube,
                    cuboid(
                        v3(d * 0.55 * b, gz),
                        v3(d, 0.0),
                        v3(d.perp(), 0.0),
                        Vec3::Z,
                        Vec3::new(0.14 * b, 0.1 * b, 0.25 * b),
                    ),
                    FORGED,
                );
            }
        });
    }

    fn cam_height(&self) -> f32 {
        self.r + 0.75 * self.bore
    }

    /// Parts that move: everything turned by the crank, the turbo wheels and the propeller.
    pub fn moving_parts(&self, pose: &Pose, spin: Spin, out: &mut Vec<Part>) {
        let mut o = Out::new(out, self.blast(pose));
        let b = self.bore;
        let deck = self.deck;
        let blown = pose.blown;
        let theta = spin.crank;

        if self.radial() {
            self.radial_crank(&mut o, theta);
        } else if self.two_stroke {
            self.two_stroke_crank(&mut o, theta);
        } else {
            self.crank(&mut o, theta);
        }

        for (i, c) in self.cyls.iter().enumerate() {
            let (end, x) = self.rod(c, theta);
            let pp = c.axis * x;
            let cyc = self.cycle(c, theta);
            let broken = blown.is_some() && i == self.broken;

            // Connecting rod and piston (the broken cylinder's leave the engine). A radial's
            // big end is the master rod hub, drawn with the crank.
            let rod_dir = (pp - end).normalize_or(c.axis);
            let rod_w = if c.link { 0.12 * b } else { 0.17 * b };
            if !self.radial() {
                o.solid(
                    Mesh::Cylinder,
                    cyl_z(v3(end, c.z), 0.26 * b, 0.21 * b),
                    FORGED,
                );
            }
            if broken {
                self.debris(&mut o, c, end, x, rod_w, blown.unwrap_or(0.0));
            } else {
                o.solid(
                    Mesh::Cube,
                    cuboid(
                        v3((end + pp) * 0.5, c.z),
                        v3(rod_dir.perp(), 0.0),
                        v3(rod_dir, 0.0),
                        Vec3::Z,
                        Vec3::new(rod_w, (pp - end).length(), 0.12 * b),
                    ),
                    FORGED,
                );
                o.solid(
                    Mesh::Cylinder,
                    cyl_z(v3(pp, c.z), 0.15 * b, 0.17 * b),
                    FORGED,
                );
                o.solid(Mesh::Cylinder, cyl_z(v3(pp, c.z), 0.1 * b, 0.76 * b), STEEL);
                o.solid(
                    Mesh::Cylinder,
                    cyl_between(
                        v3(c.axis * (x - 0.23 * b), c.z),
                        v3(c.axis * (x + 0.32 * b), c.z),
                        0.485 * b,
                    ),
                    ALUMINIUM,
                );
                for h in [0.16, 0.23] {
                    o.solid(
                        Mesh::Cylinder,
                        cyl_between(
                            v3(c.axis * (x + h * b), c.z),
                            v3(c.axis * (x + (h + 0.025) * b), c.z),
                            0.49 * b,
                        ),
                        RING,
                    );
                }
            }

            // Gas in the combustion chamber.
            if !broken {
                let (color, strength) = self.chamber_gas(cyc, pose);
                // The chamber reaches up into the head, so it stays visible at top dead centre.
                o.glow(
                    Mesh::Cylinder,
                    cyl_between(
                        v3(c.axis * (x + 0.33 * b), c.z),
                        v3(c.axis * (deck + 0.2 * b), c.z),
                        0.47 * b,
                    ),
                    color,
                    strength,
                );
                if pose.firing && cyc < self.exhaust_opens {
                    let bloom = Mat4::from_scale_rotation_translation(
                        Vec3::splat(1.5 * b),
                        Quat::IDENTITY,
                        v3(c.axis * (x + 0.33 * b).max(deck - 0.1 * b), c.z),
                    );
                    o.glow(Mesh::Sphere, bloom, color, 0.35 * strength);
                }

                // Spark or injection just before top dead centre.
                let ign = (cyc + 10.0).rem_euclid(self.cycle_len);
                if pose.firing && ign < 14.0 {
                    let s = 1.0 - ign / 14.0;
                    let (color, size) = if self.diesel {
                        (Vec3::new(1.0, 0.85, 0.6), 0.22 * b)
                    } else {
                        (Vec3::new(0.55, 0.75, 1.0), 0.14 * b)
                    };
                    o.glow(
                        Mesh::Sphere,
                        Mat4::from_scale_rotation_translation(
                            Vec3::splat(size),
                            Quat::IDENTITY,
                            v3(c.axis * (deck - 0.02 * b), c.z),
                        ),
                        color,
                        7.0 * s,
                    );
                }

                // A two-stroke's exhaust port flashes as the piston uncovers it.
                let port_open = cyc - self.exhaust_opens;
                if self.two_stroke
                    && pose.firing
                    && port_open > 0.0
                    && port_open < 360.0 - 2.0 * self.exhaust_opens
                {
                    let f = (-port_open / 40.0).exp() * (0.35 + 0.65 * pose.load);
                    let (p, _) = self.exhaust_port();
                    o.glow(
                        Mesh::Cube,
                        cuboid(
                            p,
                            Vec3::X,
                            Vec3::Y,
                            Vec3::Z,
                            Vec3::new(0.3 * b, 0.4 * b, 0.6 * b),
                        ),
                        Vec3::new(1.0, 0.45, 0.1),
                        3.0 * f,
                    );
                }
            }

            if !self.two_stroke {
                o.loose(1.0, Id::new("valvetrain").at(i), |o| {
                    self.valvetrain(o, c, cyc)
                });
            }
        }

        if self.two_stroke {
            self.rotor_and_primary(&mut o, theta);
        } else if !self.radial() {
            self.flywheel_and_pulley(&mut o, theta);
        }
        if let Some(prop) = self.prop {
            self.propeller(&mut o, prop, spin.prop);
        }
        if let Some(road) = self.road {
            self.road_moving(&mut o, road, spin.wheel, pose);
        }

        // Turbocharger compressor wheels.
        for (k, col) in self.collectors.iter().enumerate() {
            if let Some(tb) = col.turbo {
                let c = tb.centre - Vec3::new(0.0, 0.0, 0.3 * b);
                o.loose(1.0, Id::new("compressor wheel").at(k), |o| {
                    for k in 0..7 {
                        let d = rotate(Vec2::X, spin.turbo + k as f32 * TAU / 7.0);
                        let twist = Quat::from_axis_angle(v3(d, 0.0), 0.5);
                        let base = Mat4::from_cols(
                            v3(d, 0.0).extend(0.0),
                            v3(d.perp(), 0.0).extend(0.0),
                            Vec3::Z.extend(0.0),
                            (c + v3(d * 0.25 * b, 0.0)).extend(1.0),
                        );
                        o.solid(
                            Mesh::Cube,
                            base * Mat4::from_quat(twist)
                                * Mat4::from_scale(Vec3::new(0.3 * b, 0.025 * b, 0.22 * b)),
                            ALUMINIUM,
                        );
                    }
                });
            }
        }

        // Flames from the tailpipes on overrun pops.
        if blown.is_none() {
            let ends: Vec<(Vec3, Vec3)> = if self.radial() {
                vec![(self.tailpipe_end(self.radial_ring().0), Vec3::NEG_Z)]
            } else if self.two_stroke {
                vec![(self.chamber_end(), Vec3::NEG_X)]
            } else {
                self.collectors
                    .iter()
                    .map(|col| (self.tailpipe_end(self.tailpipe_start(col)), Vec3::NEG_Z))
                    .collect()
            };
            for (k, (end, dir)) in ends.into_iter().enumerate() {
                let strength = pose.flames.get(k).copied().unwrap_or(0.0);
                if strength > 0.02 {
                    self.flame(
                        &mut o,
                        end,
                        dir,
                        strength.min(1.0),
                        theta + 131.0 * k as f32,
                    );
                }
            }
        }

        if let Some(t) = blown {
            self.fireball(&mut o, t);
        }
    }

    /// Crank pins, webs and counterweights of an inline, V or boxer engine.
    fn crank(&self, o: &mut Out, theta: f32) {
        let b = self.bore;
        let mut order: Vec<usize> = (0..self.cyls.len()).collect();
        order.sort_by(|&i, &j| self.cyls[j].z.total_cmp(&self.cyls[i].z));
        for (k, &i) in order.iter().enumerate() {
            let c = &self.cyls[i];
            let pin = self.pin(c, theta);
            o.solid(
                Mesh::Cylinder,
                cyl_z(v3(pin, c.z), 0.2 * b, 0.27 * b),
                STEEL,
            );
            for dir in [-1.0f32, 1.0] {
                let nb = if dir > 0.0 {
                    k.checked_sub(1).map(|j| order[j])
                } else {
                    order.get(k + 1).copied()
                };
                let near = nb.filter(|&j| (self.cyls[j].z - c.z).abs() < 0.6 * b);
                match near {
                    Some(j) if ang_dist(self.cyls[j].pin0, c.pin0) < 5.0 => {}
                    Some(j) => {
                        // Connecting web between two pins at different angles; drawn once.
                        if dir < 0.0 {
                            let other = &self.cyls[j];
                            let p2 = self.pin(other, theta);
                            let along = (p2 - pin).normalize_or(Vec2::X);
                            let mid = v3((pin + p2) * 0.5, (c.z + other.z) * 0.5);
                            let gap = ((c.z - other.z).abs() - 0.27 * b).max(0.06 * b);
                            o.solid(
                                Mesh::Cube,
                                cuboid(
                                    mid,
                                    v3(along, 0.0),
                                    v3(along.perp(), 0.0),
                                    Vec3::Z,
                                    Vec3::new((p2 - pin).length() + 0.45 * b, 0.5 * b, gap),
                                ),
                                FORGED,
                            );
                        }
                    }
                    None => {
                        let d = pin.normalize_or(Vec2::X);
                        let z = c.z + dir * 0.18 * b;
                        o.solid(
                            Mesh::Cube,
                            cuboid(
                                v3(d * (self.r - 0.08 * b) * 0.5, z),
                                v3(d, 0.0),
                                v3(d.perp(), 0.0),
                                Vec3::Z,
                                Vec3::new(self.r + 0.52 * b, 0.52 * b, 0.09 * b),
                            ),
                            FORGED,
                        );
                        o.solid(
                            Mesh::Cylinder,
                            cyl_z(v3(-d * 0.18 * b, z), 0.5 * b, 0.09 * b),
                            FORGED,
                        );
                    }
                }
            }
        }
    }

    /// Flywheel and front pulley with marks, so their rotation shows.
    fn flywheel_and_pulley(&self, o: &mut Out, theta: f32) {
        let b = self.bore;
        let a = (self.rot * theta).to_radians();
        let fw_r = (1.45 * b).max(0.13);
        let fw_z = self.z_rear - 0.3 * b;
        o.solid(
            Mesh::Cylinder,
            cyl_z(Vec3::new(0.0, 0.0, fw_z), fw_r, 0.035),
            STEEL,
        );
        o.solid(
            Mesh::Cylinder,
            cyl_z(Vec3::new(0.0, 0.0, fw_z - 0.004), fw_r + 0.008, 0.018),
            IRON,
        );
        for k in 0..6 {
            let d = rotate(Vec2::X, a + k as f32 * TAU / 6.0);
            o.solid(
                Mesh::Cylinder,
                cyl_z(v3(d * 0.3 * fw_r, fw_z + 0.02), 0.012, 0.012),
                FORGED,
            );
        }
        let mark = rotate(Vec2::X, a);
        o.hot(
            Mesh::Cube,
            cuboid(
                v3(mark * 0.78 * fw_r, fw_z + 0.018),
                v3(mark, 0.0),
                v3(mark.perp(), 0.0),
                Vec3::Z,
                Vec3::new(0.3 * fw_r, 0.03, 0.004),
            ),
            material(1.0, 0.45, 0.05, 0.0, 0.5),
            Vec3::new(1.0, 0.45, 0.05) * 0.4,
        );
        let pz = self.z_front + 0.35 * b;
        o.loose(0.8, Id::new("pulley"), |o| {
            o.solid(
                Mesh::Cylinder,
                cyl_z(Vec3::new(0.0, 0.0, pz), 0.62 * b, 0.28 * b),
                RUBBER,
            );
            o.solid(
                Mesh::Cylinder,
                cyl_z(Vec3::new(0.0, 0.0, pz), 0.5 * b, 0.3 * b),
                FORGED,
            );
            o.solid(
                Mesh::Cube,
                cuboid(
                    v3(mark * 0.42 * b, pz + 0.15 * b),
                    v3(mark, 0.0),
                    v3(mark.perp(), 0.0),
                    Vec3::Z,
                    Vec3::new(0.18 * b, 0.04 * b, 0.01 * b),
                ),
                material(1.0, 1.0, 1.0, 0.0, 0.5),
            );
        });
    }

    /// Where the engine bursts: the head of the broken cylinder.
    fn blast_centre(&self) -> Vec3 {
        let c = &self.cyls[self.broken];
        v3(c.axis * (self.deck + 0.3 * self.bore), c.z)
    }

    fn blast(&self, pose: &Pose) -> Option<Blast> {
        pose.blown.map(|t| Blast {
            t,
            at: self.blast_centre(),
            reach: 2.6 * self.bore,
            floor: self.floor,
        })
    }

    fn valvetrain(&self, o: &mut Out, c: &Cyl, cyc: f32) {
        if self.radial() {
            return self.radial_valvetrain(o, c, cyc);
        }
        let b = self.bore;
        let deck = self.deck;
        let max_lift = 0.1 * b;
        for (s, dz, intake) in self.valve_layout() {
            let open = if intake { INTAKE_OPENS } else { EXHAUST_OPENS };
            let h = lift(cyc, open) * max_lift;
            let base = c.side * s;
            let z = c.z + dz;
            let at = |d: f32| v3(base + c.axis * d, z);
            let (m, rv) = match (intake, self.valves >= 4) {
                (true, true) => (STEEL, 0.17 * b),
                (false, true) => (EXHAUST_VALVE, 0.14 * b),
                (true, false) => (STEEL, 0.23 * b),
                (false, false) => (EXHAUST_VALVE, 0.19 * b),
            };
            o.solid(
                Mesh::Cylinder,
                cyl_between(at(deck - h), at(deck - h + 0.04 * b), rv),
                m,
            );
            o.solid(
                Mesh::Cylinder,
                cyl_between(at(deck - h + 0.04 * b), at(deck + 0.62 * b - h), 0.025 * b),
                m,
            );
            o.solid(
                Mesh::Cylinder,
                cyl_between(at(deck + 0.36 * b), at(deck + 0.56 * b - h), 0.07 * b),
                SPRING,
            );

            // The lobe points at its valve at full lift; camshafts turn at half crank speed.
            let peak = open + 120.0;
            let cam_turn = (self.rot * (cyc - peak) * 0.5).to_radians();
            if self.pushrods {
                let cam = Vec2::new(0.0, self.cam_height());
                let rocker = base + c.axis * (deck + 0.72 * b) + c.side * 0.3 * b;
                let d = (rocker - cam).normalize();
                let nose = rotate(d, cam_turn);
                o.solid(
                    Mesh::Cylinder,
                    cyl_z(v3(cam + nose * 0.04 * b, z), 0.1 * b, 0.12 * b),
                    STEEL,
                );
                let push_top = rocker + d * h;
                o.solid(
                    Mesh::Cylinder,
                    cyl_between(v3(cam + d * (0.16 * b + h), z), v3(push_top, z), 0.025 * b),
                    STEEL,
                );
                o.solid(
                    Mesh::Cylinder,
                    cyl_between(
                        v3(cam + d * (0.14 * b + h), z),
                        v3(cam + d * (0.3 * b + h), z),
                        0.06 * b,
                    ),
                    FORGED,
                );
                let tip = base + c.axis * (deck + 0.65 * b - h);
                let along = (tip - push_top).normalize_or(c.side);
                o.solid(
                    Mesh::Cube,
                    cuboid(
                        v3((tip + push_top) * 0.5, z),
                        v3(along, 0.0),
                        v3(along.perp(), 0.0),
                        Vec3::Z,
                        Vec3::new((tip - push_top).length() + 0.08 * b, 0.07 * b, 0.07 * b),
                    ),
                    FORGED,
                );
            } else {
                let cam = base + c.axis * (deck + 0.75 * b);
                let nose = rotate(-c.axis, cam_turn);
                o.solid(
                    Mesh::Cylinder,
                    cyl_z(v3(cam + nose * 0.045 * b, z), 0.11 * b, 0.1 * b),
                    STEEL,
                );
                o.solid(
                    Mesh::Cylinder,
                    cyl_between(at(deck + 0.6 * b - h), at(deck + 0.685 * b - h), 0.09 * b),
                    FORGED,
                );
            }
        }
    }

    /// The broken cylinder: piston and rod leave through the block, followed by shrapnel of
    /// the block and head flying in all directions.
    fn debris(&self, o: &mut Out, c: &Cyl, end: Vec2, x: f32, rod_w: f32, t: f32) {
        let b = self.bore;
        let floor = self.floor;
        let mut rng = Rng::new(0x5EED_1234);
        let up = v3(c.axis, 0.0);
        let side = v3(c.side, 0.0);
        let solid = |mesh: Mesh, xf: Mat4, m: Material| Part {
            mesh,
            pass: Pass::Opaque,
            xf,
            color: m.color.extend(1.0),
            mat: Vec4::new(m.metal, m.rough, 0.0, 0.0),
            emit: Vec3::ZERO,
        };

        let pp = c.axis * x;
        let piston = cyl_between(
            v3(c.axis * (x - 0.23 * b), c.z),
            v3(c.axis * (x + 0.32 * b), c.z),
            0.485 * b,
        );
        Flight::new(
            solid(Mesh::Cylinder, piston, ALUMINIUM),
            up * 3.6 + side * 0.6 + Vec3::Z * 0.3,
            false,
            &mut rng,
        )
        .draw(o, t, floor);
        let rod_dir = (pp - end).normalize_or(c.axis);
        let rod = cuboid(
            v3((end + pp) * 0.5, c.z),
            v3(rod_dir.perp(), 0.0),
            v3(rod_dir, 0.0),
            Vec3::Z,
            Vec3::new(rod_w, (pp - end).length(), 0.12 * b),
        );
        Flight::new(
            solid(Mesh::Cube, rod, FORGED),
            up * 2.6 - side * 0.9 + Vec3::Z * 0.2,
            false,
            &mut rng,
        )
        .draw(o, t, floor);
        let wrist_pin = cyl_z(v3(pp, c.z), 0.1 * b, 0.76 * b);
        Flight::new(
            solid(Mesh::Cylinder, wrist_pin, STEEL),
            up * 2.0 + side * 1.4 - Vec3::Z * 0.8,
            false,
            &mut rng,
        )
        .draw(o, t, floor);

        let head = self.blast_centre();
        for k in 0..40 {
            // Most shrapnel bursts out of the top, the rest through the sides of the block.
            let bias = if k % 3 == 0 { 0.4 } else { 1.6 };
            let dir = (up * bias + Vec3::new(rng.bipolar(), rng.bipolar(), rng.bipolar()))
                .normalize_or(up);
            let speed = 1.5 + 3.5 * rng.uniform();
            let size = (0.04 + 0.14 * rng.uniform()) * b;
            let scale = Vec3::new(
                size * (1.0 + rng.uniform()),
                size,
                size * (0.6 + rng.uniform()),
            );
            let start = head + dir * 0.3 * b;
            let shard = Mat4::from_scale_rotation_translation(scale, Quat::IDENTITY, start);
            Flight::new(
                solid(Mesh::Cube, shard, if k % 4 == 0 { ALUMINIUM } else { IRON }),
                dir * speed,
                true,
                &mut rng,
            )
            .draw(o, t, floor);
        }
    }

    /// Open 3D chassis for car and motorcycle presets.
    fn road_static(&self, o: &mut Out, pose: &Pose, road: Road) {
        let r = road.wheel_r;
        let tread_scale = pose.tread_remaining.clamp(0.0, 1.0);
        let charred = if pose.blown.is_some() { 0.45 } else { 1.0 };
        let frame = Material {
            color: Vec3::new(0.10, 0.12, 0.14) * charred,
            metal: 0.8,
            rough: 0.4,
        };

        match road.layout {
            WheelLayout::Car => {
                let track = road.track;
                let front_z = road.front_z;
                let rear_z = road.rear_z;
                let y = road.ground_y + r;

                let front_hub = Vec3::new(0.0, y, front_z);
                let rear_hub = Vec3::new(0.0, y, rear_z);
                for side in [-1.0f32, 1.0] {
                    let x = side * track * 0.38;
                    for z in [front_z, rear_z] {
                        o.solid(
                            Mesh::Cylinder,
                            cyl_between(
                                Vec3::new(x, road.ground_y + 0.08, z),
                                Vec3::new(x, y, z),
                                0.018,
                            ),
                            frame,
                        );
                        o.solid(
                            Mesh::Cylinder,
                            cyl_between(
                                Vec3::new(x, y, z),
                                Vec3::new(x * 0.72, road.ground_y + 0.08, z),
                                0.018,
                            ),
                            frame,
                        );
                    }
                    o.solid(
                        Mesh::Cylinder,
                        cyl_between(
                            Vec3::new(x, y + 0.06, front_z - 0.15),
                            Vec3::new(x, y + 0.06, rear_z + 0.15),
                            0.035,
                        ),
                        frame,
                    );
                }
                for z in [front_z, (front_z + rear_z) * 0.5, rear_z] {
                    o.solid(
                        Mesh::Cylinder,
                        cyl_between(
                            Vec3::new(-track * 0.36, y + 0.06, z),
                            Vec3::new(track * 0.36, y + 0.06, z),
                            0.035,
                        ),
                        frame,
                    );
                }
                for side in [-1.0f32, 1.0] {
                    for z in [front_z, rear_z] {
                        let x = side * track * 0.5;
                        let inner_x = side * track * 0.29;
                        let hub = Vec3::new(x, y, z);
                        for dz in [-0.14, 0.14] {
                            let arm = Vec3::new(inner_x, y - 0.11, z + dz);
                            o.solid(Mesh::Cylinder, cyl_between(hub, arm, 0.019), frame);
                        }
                        o.solid(
                            Mesh::Cylinder,
                            cyl_between(
                                Vec3::new(inner_x, y + r * 0.75, z - 0.10),
                                Vec3::new(x, y - r * 0.10, z),
                                0.025,
                            ),
                            STEEL,
                        );
                    }
                }

                if pose.show_tires {
                    let driven_front = pose.drivetrain == 0 || pose.drivetrain == 2;
                    let driven_rear = pose.drivetrain == 1 || pose.drivetrain == 2;
                    for &z in &[front_z, rear_z] {
                        let driven = if z > 0.0 { driven_front } else { driven_rear };
                        let tread = (if z > 0.0 {
                            road.front_tread_mm
                        } else {
                            road.rear_tread_mm
                        }) * tread_scale
                            * 0.001;
                        let steering = if z == front_z {
                            pose.steering_angle
                        } else {
                            0.0
                        };
                        let axis = Vec3::new(steering.cos(), 0.0, steering.sin());
                        for &side in &[-1.0f32, 1.0] {
                            let center = Vec3::new(side * track * 0.5, y, z);
                            o.solid(
                                Mesh::Cylinder,
                                cyl_between(center - axis * 0.13, center + axis * 0.13, r - tread),
                                RUBBER,
                            );
                            for band in 0..6 {
                                let offset = -0.108 + band as f32 * 0.043;
                                let at = center + axis * offset;
                                o.solid(
                                    Mesh::Cylinder,
                                    cyl_between(at - axis * 0.015, at + axis * 0.015, r),
                                    RUBBER,
                                );
                            }
                            for face in [-1.0f32, 1.0] {
                                let rotor = center + axis * (face * 0.12);
                                o.solid(
                                    Mesh::Cylinder,
                                    cyl_between(
                                        rotor - axis * 0.008,
                                        rotor + axis * 0.008,
                                        r * 0.42,
                                    ),
                                    ALUMINIUM,
                                );
                            }
                            o.solid(
                                Mesh::Cylinder,
                                cyl_between(center - axis * 0.152, center + axis * 0.152, r * 0.15),
                                STEEL,
                            );
                            let caliper =
                                center + axis * 0.14 + Vec3::Y * (r * 0.18) + Vec3::Z * (r * 0.42);
                            o.solid(
                                Mesh::Cube,
                                cuboid(
                                    caliper,
                                    Vec3::X,
                                    Vec3::Y,
                                    Vec3::Z,
                                    Vec3::new(0.035, 0.10, 0.12),
                                ),
                                material(0.58, 0.035, 0.025, 0.35, 0.45),
                            );
                            if pose.show_transmission && driven {
                                o.solid(
                                    Mesh::Cube,
                                    cuboid(
                                        center,
                                        Vec3::X,
                                        Vec3::Y,
                                        Vec3::Z,
                                        Vec3::new(0.20, 0.035, 0.035),
                                    ),
                                    STEEL,
                                );
                            }
                        }
                    }
                }

                if pose.show_transmission {
                    // Compact transaxle, with the selected gear exposed above the case.
                    let gearbox = Vec3::new(0.0, 0.0, self.z_rear - 0.18);
                    o.solid(
                        Mesh::Sphere,
                        Mat4::from_scale_rotation_translation(
                            Vec3::new(0.52, 0.24, 0.34),
                            Quat::IDENTITY,
                            gearbox,
                        ),
                        FORGED,
                    );
                    let gear_count = road.gear_count.min(8);
                    for i in 0..gear_count {
                        let ratio = road.gear_ratios[i].clamp(0.5, 4.0);
                        let small_r = 0.043 / ratio.sqrt();
                        let large_r = 0.043 * ratio.sqrt();
                        let x = gearbox.x + (i as f32 - (gear_count - 1) as f32 * 0.5) * 0.064;
                        let center_y = gearbox.y + 0.08;
                        let z = gearbox.z;
                        let active = pose.gear == (i + 1) as i32;
                        for (y, radius) in [
                            (center_y + (small_r + large_r) * 0.5, small_r),
                            (center_y - (small_r + large_r) * 0.5, large_r),
                        ] {
                            let centre = Vec3::new(x, y, z);
                            let metal = if active { TIP_PAINT } else { STEEL };
                            o.solid(
                                Mesh::Cylinder,
                                cyl_between(
                                    centre - Vec3::X * 0.018,
                                    centre + Vec3::X * 0.018,
                                    radius,
                                ),
                                metal,
                            );
                            for tooth in 0..12 {
                                let a = tooth as f32 * TAU / 12.0;
                                let p = centre + Vec3::new(0.0, a.cos() * radius, a.sin() * radius);
                                o.solid(
                                    Mesh::Cube,
                                    cuboid(
                                        p,
                                        Vec3::X,
                                        Vec3::Y,
                                        Vec3::Z,
                                        Vec3::new(0.016, 0.014, 0.014),
                                    ),
                                    metal,
                                );
                            }
                        }
                    }

                    if pose.drivetrain == 0 || pose.drivetrain == 2 {
                        o.solid(
                            Mesh::Cylinder,
                            cyl_between(
                                Vec3::new(-track * 0.5, y, front_z),
                                Vec3::new(track * 0.5, y, front_z),
                                0.035,
                            ),
                            STEEL,
                        );
                    }
                    if pose.drivetrain == 1 || pose.drivetrain == 2 {
                        o.solid(
                            Mesh::Cylinder,
                            cyl_between(
                                Vec3::new(-track * 0.5, y, rear_z),
                                Vec3::new(track * 0.5, y, rear_z),
                                0.045,
                            ),
                            STEEL,
                        );
                        o.solid(Mesh::Cylinder, cyl_between(gearbox, rear_hub, 0.035), STEEL);
                    }
                    if pose.drivetrain == 0 {
                        o.solid(
                            Mesh::Cylinder,
                            cyl_between(gearbox, front_hub, 0.035),
                            STEEL,
                        );
                    }
                    if pose.drivetrain == 2 {
                        o.solid(
                            Mesh::Cylinder,
                            cyl_between(gearbox, front_hub, 0.025),
                            STEEL,
                        );
                    }
                }
            }
            WheelLayout::Motorcycle => {
                let y = road.ground_y + r;
                let neck = Vec3::new(0.0, road.ground_y + 0.72, 0.34);
                let pivot = Vec3::new(0.0, road.ground_y + 0.28, -0.18);
                let rear = Vec3::new(0.0, y, -0.78);
                let tube = |a, b, radius| cyl_between(a, b, radius);
                o.solid(
                    Mesh::Cylinder,
                    tube(neck, Vec3::new(0.0, road.ground_y + 0.66, -0.50), 0.027),
                    frame,
                );
                o.solid(
                    Mesh::Cylinder,
                    tube(neck, Vec3::new(0.0, road.ground_y + 0.10, 0.06), 0.030),
                    frame,
                );
                o.solid(
                    Mesh::Cylinder,
                    tube(
                        Vec3::new(0.0, road.ground_y + 0.10, 0.06),
                        Vec3::new(0.0, road.ground_y + 0.12, -0.36),
                        0.030,
                    ),
                    frame,
                );
                o.solid(
                    Mesh::Cylinder,
                    tube(
                        Vec3::new(0.0, road.ground_y + 0.66, -0.50),
                        Vec3::new(0.0, road.ground_y + 0.62, -0.77),
                        0.025,
                    ),
                    frame,
                );
                o.solid(
                    Mesh::Cylinder,
                    tube(
                        Vec3::new(-0.26, road.ground_y + 0.78, 0.48),
                        Vec3::new(0.26, road.ground_y + 0.78, 0.48),
                        0.018,
                    ),
                    STEEL,
                );
                o.solid(
                    Mesh::Cylinder,
                    tube(
                        Vec3::new(0.0, road.ground_y + 0.66, -0.50),
                        Vec3::new(0.0, road.ground_y + 0.66, -0.58),
                        0.026,
                    ),
                    STEEL,
                );
                for side in [-1.0f32, 1.0] {
                    let x = side * 0.065;
                    o.solid(
                        Mesh::Cylinder,
                        tube(
                            Vec3::new(x, neck.y, neck.z),
                            Vec3::new(x, y + 0.02, 0.78),
                            0.018,
                        ),
                        STEEL,
                    );
                    o.solid(
                        Mesh::Cylinder,
                        tube(
                            Vec3::new(x, pivot.y, pivot.z),
                            Vec3::new(x, rear.y, rear.z),
                            0.022,
                        ),
                        frame,
                    );
                    o.solid(
                        Mesh::Cylinder,
                        tube(
                            Vec3::new(x, road.ground_y + 0.67, -0.50),
                            Vec3::new(x, road.ground_y + 0.62, -0.77),
                            0.018,
                        ),
                        frame,
                    );
                }
                o.solid(
                    Mesh::Cube,
                    cuboid(
                        Vec3::new(0.0, road.ground_y + 0.64, -0.59),
                        Vec3::X,
                        Vec3::Y,
                        Vec3::Z,
                        Vec3::new(0.20, 0.07, 0.38),
                    ),
                    RUBBER,
                );
                o.solid(
                    Mesh::Sphere,
                    Mat4::from_scale_rotation_translation(
                        Vec3::new(0.12, 0.055, 0.18),
                        Quat::IDENTITY,
                        Vec3::new(0.0, road.ground_y + 0.73, 0.10),
                    ),
                    material(0.10, 0.12, 0.14, 0.3, 0.45),
                );
                for side in [-1.0f32, 1.0] {
                    o.solid(
                        Mesh::Cylinder,
                        tube(
                            Vec3::new(side * 0.17, road.ground_y + 0.40, -0.08),
                            Vec3::new(side * 0.25, road.ground_y + 0.40, -0.08),
                            0.025,
                        ),
                        RUBBER,
                    );
                }
                if pose.show_tires {
                    for (axle, &z) in [road.front_z, road.rear_z].iter().enumerate() {
                        let tread = (if axle == 0 {
                            road.front_tread_mm
                        } else {
                            road.rear_tread_mm
                        }) * tread_scale
                            * 0.001;
                        o.solid(
                            Mesh::Cylinder,
                            cyl_between(Vec3::new(-0.09, y, z), Vec3::new(0.09, y, z), r - tread),
                            RUBBER,
                        );
                        for band in 0..3 {
                            let bx = -0.06 + band as f32 * 0.06;
                            o.solid(
                                Mesh::Cylinder,
                                cyl_between(
                                    Vec3::new(bx - 0.022, y, z),
                                    Vec3::new(bx + 0.022, y, z),
                                    r,
                                ),
                                RUBBER,
                            );
                        }
                        o.solid(
                            Mesh::Cylinder,
                            cyl_between(Vec3::new(-0.105, y, z), Vec3::new(0.105, y, z), r * 0.24),
                            FORGED,
                        );
                        o.solid(
                            Mesh::Cylinder,
                            cyl_between(Vec3::new(-0.11, y, z), Vec3::new(0.11, y, z), r * 0.11),
                            STEEL,
                        );
                    }
                }

                if pose.show_transmission {
                    // The moped's gearbox is part of the crankcase; its gears and chain are visible.
                    let gearbox = Vec3::new(0.02, 0.0, -0.10);
                    o.solid(
                        Mesh::Sphere,
                        Mat4::from_scale_rotation_translation(
                            Vec3::new(0.13, 0.16, 0.20),
                            Quat::IDENTITY,
                            gearbox,
                        ),
                        FORGED,
                    );
                    let gear_count = road.gear_count.min(6);
                    for i in 0..gear_count {
                        let ratio = road.gear_ratios[i].clamp(0.5, 4.0);
                        let small_r = 0.026 / ratio.sqrt();
                        let large_r = 0.026 * ratio.sqrt();
                        let x = gearbox.x + (i as f32 - (gear_count - 1) as f32 * 0.5) * 0.038;
                        let center_y = gearbox.y + 0.02;
                        let z = gearbox.z - 0.02;
                        let active = pose.gear == (i + 1) as i32;
                        for (y, radius) in [
                            (center_y + (small_r + large_r) * 0.5, small_r),
                            (center_y - (small_r + large_r) * 0.5, large_r),
                        ] {
                            let centre = Vec3::new(x, y, z);
                            let metal = if active { TIP_PAINT } else { STEEL };
                            o.solid(
                                Mesh::Cylinder,
                                cyl_between(
                                    centre - Vec3::X * 0.012,
                                    centre + Vec3::X * 0.012,
                                    radius,
                                ),
                                metal,
                            );
                            for tooth in 0..10 {
                                let a = tooth as f32 * TAU / 10.0;
                                let p = centre + Vec3::new(0.0, a.cos() * radius, a.sin() * radius);
                                o.solid(
                                    Mesh::Cube,
                                    cuboid(
                                        p,
                                        Vec3::X,
                                        Vec3::Y,
                                        Vec3::Z,
                                        Vec3::new(0.012, 0.010, 0.010),
                                    ),
                                    metal,
                                );
                            }
                        }
                        if active {
                            o.hot(
                                Mesh::Cube,
                                cuboid(
                                    Vec3::new(x, center_y + 0.07, z),
                                    Vec3::X,
                                    Vec3::Y,
                                    Vec3::Z,
                                    Vec3::new(0.018, 0.012, 0.025),
                                ),
                                TIP_PAINT,
                                Vec3::new(1.0, 0.55, 0.05) * 1.2,
                            );
                        }
                    }
                    let chain_x = 0.09;
                    let output = Vec3::new(chain_x, gearbox.y - 0.05, gearbox.z - 0.04);
                    let front_sprocket_r = 0.026;
                    let rear_sprocket_r = front_sprocket_r * road.final_drive.min(5.0);
                    for (center, radius) in [
                        (output, front_sprocket_r),
                        (Vec3::new(chain_x, rear.y, rear.z), rear_sprocket_r),
                    ] {
                        o.solid(
                            Mesh::Cylinder,
                            cyl_between(
                                center - Vec3::X * 0.012,
                                center + Vec3::X * 0.012,
                                radius * 0.72,
                            ),
                            STEEL,
                        );
                        for tooth in 0..12 {
                            let a = tooth as f32 * TAU / 12.0;
                            let p = center + Vec3::new(0.0, a.cos() * radius, a.sin() * radius);
                            o.solid(
                                Mesh::Cube,
                                cuboid(
                                    p,
                                    Vec3::X,
                                    Vec3::Y,
                                    Vec3::Z,
                                    Vec3::new(0.018, 0.009, 0.009),
                                ),
                                STEEL,
                            );
                        }
                    }
                    for offset in [-0.018, 0.018] {
                        let a = Vec3::new(chain_x, output.y + offset, output.z);
                        let b = Vec3::new(chain_x, rear.y + offset, rear.z);
                        for link in 0..18 {
                            let from = a.lerp(b, link as f32 / 18.0);
                            let to = a.lerp(b, (link + 1) as f32 / 18.0);
                            o.solid(Mesh::Cylinder, cyl_between(from, to, 0.005), STEEL);
                        }
                    }
                }
            }
        }
        if pose.show_body && road.layout == WheelLayout::Car {
            self.road_body(o, road, charred);
        }
    }

    fn road_body(&self, o: &mut Out, road: Road, charred: f32) {
        let paint = if self.audi {
            Vec3::new(0.42, 0.028, 0.016)
        } else {
            Vec3::new(0.22, 0.26, 0.3)
        } * charred;
        let lacquer = Material {
            color: paint,
            metal: 0.82,
            rough: 0.19,
        };
        let glass = material(0.018, 0.035, 0.05, 0.65, 0.16);
        let ground = road.ground_y;
        let wheelbase = road.front_z - road.rear_z;
        let mid = (road.front_z + road.rear_z) * 0.5;
        let width = road.track;
        let r = road.wheel_r;
        // A low continuous body shell covers the frame; the dark cabin defines a coupe.
        let shell = Mat4::from_scale_rotation_translation(
            Vec3::new(width, r * 1.2, wheelbase),
            Quat::IDENTITY,
            Vec3::new(0.0, ground + r, mid),
        );
        o.solid(Mesh::CarBody, shell, lacquer);
        let cabin = Vec3::new(0.0, ground + r * 1.75, mid - wheelbase * 0.015);
        o.solid(
            Mesh::Sphere,
            Mat4::from_scale_rotation_translation(
                Vec3::new(width * 0.58, r * 0.82, wheelbase * 0.30),
                Quat::IDENTITY,
                cabin,
            ),
            glass,
        );

        for side in [-1.0f32, 1.0] {
            let light = Vec3::new(side * width * 0.14, ground + r * 0.94, road.front_z - 0.015);
            o.solid(
                Mesh::Cube,
                cuboid(
                    light,
                    Vec3::X,
                    Vec3::Y,
                    Vec3::Z,
                    Vec3::new(width * 0.07, r * 0.045, 0.025),
                ),
                material(0.82, 0.90, 1.0, 0.25, 0.2),
            );
            let tail = Vec3::new(side * width * 0.14, ground + r * 0.94, road.rear_z + 0.015);
            o.solid(
                Mesh::Cube,
                cuboid(
                    tail,
                    Vec3::X,
                    Vec3::Y,
                    Vec3::Z,
                    Vec3::new(width * 0.07, r * 0.045, 0.025),
                ),
                material(0.72, 0.025, 0.018, 0.25, 0.25),
            );
        }
    }

    /// Rotating spokes make wheel motion visible even when the tyre tread is symmetrical.
    fn road_moving(&self, o: &mut Out, road: Road, wheel_angle: f32, pose: &Pose) {
        if !pose.show_tires {
            return;
        }
        let r = road.wheel_r;
        match road.layout {
            WheelLayout::Car => {
                let track = road.track;
                let cy = road.ground_y + r;
                for &z in &[road.front_z, road.rear_z] {
                    for &side in &[-1.0f32, 1.0] {
                        let x = side * track * 0.5;
                        let steer = if z == road.front_z {
                            pose.steering_angle
                        } else {
                            0.0
                        };
                        let axis = Vec3::new(steer.cos(), 0.0, steer.sin());
                        wheel_spokes(
                            o,
                            Vec3::new(x, cy, z),
                            axis,
                            0.153,
                            r * 0.53,
                            r * 0.16,
                            5,
                            wheel_angle,
                        );
                    }
                }
            }
            WheelLayout::Motorcycle => {
                let cy = road.ground_y + r;
                for &z in &[road.front_z, road.rear_z] {
                    let steer = if z == road.front_z {
                        pose.steering_angle
                    } else {
                        0.0
                    };
                    let axis = Vec3::new(steer.cos(), 0.0, steer.sin());
                    wheel_spokes(
                        o,
                        Vec3::new(0.0, cy, z),
                        axis,
                        0.112,
                        r * 0.60,
                        r * 0.12,
                        8,
                        wheel_angle,
                    );
                }
            }
        }
    }

    /// Radial engine: crankcase with nose and accessory cases, finned cylinders, intake pipes
    /// from the diffuser behind them, exhaust collector ring in front, and the test stand.
    fn radial_static(&self, o: &mut Out, pose: &Pose, charred: f32) {
        let b = self.bore;
        let deck = self.deck;
        let bottom = self.l - self.r - 0.3 * b;
        let case_r = self.case_r();
        let block_tint = Vec3::new(0.55, 0.68, 0.9) * charred;
        let fin_tint = Vec3::new(0.7, 0.74, 0.8) * charred;
        let intake_tint = Vec3::new(0.35, 0.4, 0.5) * charred;
        let on_z = |z: f32| Vec3::new(0.0, 0.0, z);

        // Crankcase, nose case, intake diffuser and accessory case.
        o.ghost(
            Mesh::Cylinder,
            cyl_z(Vec3::ZERO, case_r, 1.1 * b),
            block_tint,
            0.07,
        );
        o.ghost(
            Mesh::Cylinder,
            cyl_between(on_z(0.55 * b), on_z(0.95 * b), 0.7 * case_r),
            self.accent * charred,
            0.3,
        );
        o.ghost(
            Mesh::Cylinder,
            cyl_between(on_z(0.95 * b), on_z(self.z_front), 0.45 * case_r),
            self.accent * charred,
            0.3,
        );
        o.ghost(
            Mesh::Cylinder,
            cyl_between(on_z(-0.55 * b), on_z(-1.15 * b), 0.92 * case_r),
            intake_tint,
            0.12,
        );
        o.ghost(
            Mesh::Cylinder,
            cyl_between(on_z(-1.15 * b), on_z(-1.7 * b), 0.6 * case_r),
            block_tint,
            0.08,
        );

        let t = ((pose.heat - 0.35) / 0.65).clamp(0.0, 1.0);
        let glow = Vec3::new(1.0, 0.12 + 0.15 * t, 0.02 + 0.02 * t) * (t * t * 0.9);
        let iron = Material {
            color: IRON.color * charred,
            ..IRON
        };
        let (outlet, ring_r, ring_z) = self.radial_ring();
        for (i, c) in self.cyls.iter().enumerate() {
            let at = |d: f32, dz: f32| v3(c.axis * d, c.z + dz);
            let out = |d: f32, s: f32| v3(c.axis * d + c.side * s, c.z);
            // Barrel with cooling fins, and the head with its own fins.
            o.ghost(
                Mesh::Cylinder,
                cyl_between(at(bottom, 0.0), at(deck, 0.0), 0.53 * b),
                block_tint,
                0.04,
            );
            o.loose(0.7, Id::new("barrel fins").at(i), |o| {
                let fin_from = case_r + 0.05 * b;
                for k in 0..8 {
                    let d = fin_from + (deck - fin_from) * (k as f32 + 0.5) / 8.0;
                    o.ghost(
                        Mesh::Cylinder,
                        cyl_between(at(d - 0.012 * b, 0.0), at(d + 0.012 * b, 0.0), 0.74 * b),
                        fin_tint,
                        0.1,
                    );
                }
            });
            o.loose(0.5, Id::new("head").at(i), |o| {
                o.ghost(
                    Mesh::Cylinder,
                    cyl_between(at(deck, 0.0), at(deck + 0.7 * b, 0.0), 0.62 * b),
                    block_tint,
                    0.07,
                );
            });
            o.loose(0.7, Id::new("head fins").at(i), |o| {
                for k in 0..4 {
                    let d = deck + (0.12 + 0.15 * k as f32) * b;
                    o.ghost(
                        Mesh::Cylinder,
                        cyl_between(at(d - 0.015 * b, 0.0), at(d + 0.015 * b, 0.0), 0.82 * b),
                        fin_tint,
                        0.1,
                    );
                }
            });
            o.loose(1.0, Id::new("head fittings").at(i), |o| {
                // Rocker boxes, reaching forward to the pushrods.
                for (dz, s) in [(-0.25 * b, -0.2 * b), (0.25 * b, 0.2 * b)] {
                    let centre = v3(
                        c.axis * (deck + 0.68 * b) + c.side * (0.5 * s),
                        c.z + (0.85 * b + dz) * 0.5,
                    );
                    let size = Vec3::new(0.4 * b, 0.25 * b, (0.85 * b - dz).abs() + 0.25 * b);
                    o.ghost(
                        Mesh::Cube,
                        cuboid(centre, v3(c.side, 0.0), v3(c.axis, 0.0), Vec3::Z, size),
                        self.accent * charred,
                        0.35,
                    );
                }
                // Two spark plugs per cylinder, one on each side of the head.
                for sx in [-1.0f32, 1.0] {
                    o.solid(
                        Mesh::Cylinder,
                        cyl_between(
                            out(deck + 0.25 * b, sx * 0.45 * b),
                            out(deck + 0.4 * b, sx * b),
                            0.06 * b,
                        ),
                        CERAMIC,
                    );
                }
                // Intake pipe from the diffuser behind the crankcase into the back of the head.
                o.ghost(
                    Mesh::Cylinder,
                    cyl_between(
                        at(deck + 0.35 * b, -0.55 * b),
                        at(deck + 0.2 * b, -0.85 * b),
                        0.13 * b,
                    ),
                    intake_tint,
                    0.12,
                );
                o.ghost(
                    Mesh::Cylinder,
                    cyl_between(
                        at(deck + 0.2 * b, -0.85 * b),
                        at(0.85 * case_r, -0.85 * b),
                        0.13 * b,
                    ),
                    intake_tint,
                    0.12,
                );
                // Exhaust stub from the front of the head into the collector ring.
                o.hot(
                    Mesh::Cylinder,
                    cyl_between(at(deck + 0.35 * b, 0.55 * b), at(ring_r, ring_z), 0.15 * b),
                    iron,
                    glow,
                );
            });
        }

        // Collector ring in front of the cylinders, with its outlet at the bottom.
        let segs = 4 * self.cyls.len();
        let ring = |k: usize| {
            let a = k as f32 * TAU / segs as f32;
            Vec3::new(a.cos() * ring_r, a.sin() * ring_r, ring_z)
        };
        o.loose(0.8, Id::new("collector ring"), |o| {
            for k in 0..segs {
                o.hot(
                    Mesh::Cylinder,
                    cyl_between(ring(k), ring(k + 1), 0.17 * b),
                    iron,
                    glow,
                );
                o.hot(
                    Mesh::Sphere,
                    Mat4::from_scale_rotation_translation(
                        Vec3::splat(0.34 * b),
                        Quat::IDENTITY,
                        ring(k),
                    ),
                    iron,
                    glow,
                );
            }
        });
        o.loose(0.4, Id::new("tailpipe"), |o| {
            self.tailpipe(o, outlet, iron, glow * 0.7)
        });
    }

    /// Radius of the mounting plate behind the engine, and where it sits.
    fn mount(&self) -> (f32, f32) {
        let b = self.bore;
        if self.radial() {
            (0.75 * self.case_r(), self.z_rear)
        } else {
            (self.r + 0.6 * b, self.z_rear - 0.6 * b)
        }
    }

    /// Test stand for an engine turning a propeller: a mounting plate behind the engine and
    /// two A-frames down to skids below the propeller tips.
    fn test_stand(&self, o: &mut Out, prop: Prop) {
        let b = self.bore;
        let (mount_r, zm) = self.mount();
        o.solid(
            Mesh::Cylinder,
            cyl_z(Vec3::new(0.0, 0.0, zm + 0.05 * b), mount_r, 0.1 * b),
            STAND,
        );
        let foot_y = -(prop.radius + 0.06);
        let (front, rear) = (zm + 0.1, zm - 0.4);
        for sx in [-1.0f32, 1.0] {
            let top = Vec3::new(sx * 0.45 * mount_r, -0.65 * mount_r, zm);
            let x = sx * 0.42;
            for z in [front, rear] {
                o.solid(
                    Mesh::Cylinder,
                    cyl_between(top, Vec3::new(x, foot_y + 0.025, z), 0.02),
                    STAND,
                );
            }
            o.solid(
                Mesh::Cube,
                cyl_between(
                    Vec3::new(x, foot_y + 0.025, front + 0.05),
                    Vec3::new(x, foot_y + 0.025, rear - 0.05),
                    0.025,
                ),
                STAND,
            );
        }
        for z in [front, rear] {
            o.solid(
                Mesh::Cube,
                cyl_between(
                    Vec3::new(-0.42, foot_y + 0.025, z),
                    Vec3::new(0.42, foot_y + 0.025, z),
                    0.02,
                ),
                STAND,
            );
        }
    }

    /// Radial engine: single-throw crank, master rod hub with the knuckle pins of the
    /// articulated rods, and the cam ring.
    fn radial_crank(&self, o: &mut Out, theta: f32) {
        let b = self.bore;
        let pin = self.pin(&self.cyls[0], theta);
        let d = pin.normalize_or(Vec2::X);
        o.solid(
            Mesh::Cylinder,
            cyl_z(v3(pin, 0.0), 0.2 * b, 0.62 * b),
            STEEL,
        );
        for z in [-0.36 * b, 0.36 * b] {
            o.solid(
                Mesh::Cube,
                cuboid(
                    v3(d * (self.r - 0.08 * b) * 0.5, z),
                    v3(d, 0.0),
                    v3(d.perp(), 0.0),
                    Vec3::Z,
                    Vec3::new(self.r + 0.52 * b, 0.52 * b, 0.1 * b),
                ),
                FORGED,
            );
            o.solid(
                Mesh::Cylinder,
                cyl_z(v3(-d * 0.25 * b, z), 0.6 * b, 0.1 * b),
                FORGED,
            );
        }
        o.solid(
            Mesh::Cylinder,
            cyl_z(v3(pin, 0.0), self.knuckle_r + 0.14 * b, 0.24 * b),
            FORGED,
        );
        for c in self.cyls.iter().filter(|c| c.link) {
            o.solid(
                Mesh::Cylinder,
                cyl_z(v3(self.knuckle(c, theta), 0.0), 0.07 * b, 0.3 * b),
                STEEL,
            );
        }

        // Cam ring at the front of the crankcase: (n + 1) / 2 lobes per track, turning
        // against the crank at 1 / (n + 1) of its speed.
        let lobes = (self.cyls.len() + 1) / 2;
        let ring_a = (-self.rot * theta / (2 * lobes) as f32).to_radians();
        let (ring_r, zc) = (0.55 * self.case_r(), 0.48 * b);
        o.solid(
            Mesh::Cylinder,
            cyl_z(Vec3::new(0.0, 0.0, zc), ring_r, 0.06 * b),
            STEEL,
        );
        for k in 0..lobes {
            let dir = rotate(Vec2::X, ring_a + k as f32 * TAU / lobes as f32);
            o.solid(
                Mesh::Cube,
                cuboid(
                    v3(dir * ring_r, zc),
                    v3(dir, 0.0),
                    v3(dir.perp(), 0.0),
                    Vec3::Z,
                    Vec3::new(0.12 * b, 0.2 * b, 0.06 * b),
                ),
                STEEL,
            );
        }
    }

    /// Radial engine: intake valve at the back of the head, exhaust valve at the front, both
    /// worked by pushrods from the cam ring in front of the crankcase.
    fn radial_valvetrain(&self, o: &mut Out, c: &Cyl, cyc: f32) {
        let b = self.bore;
        let deck = self.deck;
        let case_r = self.case_r();
        for (intake, dz, s) in [(true, -0.25 * b, -0.2 * b), (false, 0.25 * b, 0.2 * b)] {
            let open = if intake { INTAKE_OPENS } else { EXHAUST_OPENS };
            let h = lift(cyc, open) * 0.1 * b;
            let z = c.z + dz;
            let at = |d: f32| v3(c.axis * d, z);
            let (m, rv) = if intake {
                (STEEL, 0.23 * b)
            } else {
                (EXHAUST_VALVE, 0.19 * b)
            };
            o.solid(
                Mesh::Cylinder,
                cyl_between(at(deck - h), at(deck - h + 0.04 * b), rv),
                m,
            );
            o.solid(
                Mesh::Cylinder,
                cyl_between(at(deck - h + 0.04 * b), at(deck + 0.62 * b - h), 0.025 * b),
                m,
            );
            o.solid(
                Mesh::Cylinder,
                cyl_between(at(deck + 0.36 * b), at(deck + 0.56 * b - h), 0.07 * b),
                SPRING,
            );
            let low = v3(c.axis * (0.8 * case_r + h) + c.side * s, c.z + 0.5 * b);
            let top = v3(c.axis * (deck + 0.6 * b + h) + c.side * s, c.z + 0.85 * b);
            o.solid(Mesh::Cylinder, cyl_between(low, top, 0.025 * b), STEEL);
            o.solid(
                Mesh::Cube,
                cyl_between(top, at(deck + 0.65 * b - h), 0.035 * b),
                FORGED,
            );
        }
    }

    /// Wooden propeller with painted tips and a spinner, at `angle` (radians). Each blade can
    /// break off whole.
    fn propeller(&self, o: &mut Out, prop: Prop, angle: f32) {
        let b = self.bore;
        let zp = self.prop_z();
        let a = self.rot * angle;
        o.solid(
            Mesh::Cylinder,
            cyl_between(
                Vec3::new(0.0, 0.0, self.z_front),
                Vec3::new(0.0, 0.0, zp),
                0.2 * b,
            ),
            STEEL,
        );
        o.solid(
            Mesh::Cylinder,
            cyl_z(Vec3::new(0.0, 0.0, zp), 0.45 * b, 0.4 * b),
            FORGED,
        );
        let spinner = Material {
            color: self.accent * 2.0,
            ..ALUMINIUM
        };
        o.solid(
            Mesh::Sphere,
            Mat4::from_scale_rotation_translation(
                Vec3::new(0.85 * b, 0.85 * b, 1.5 * b),
                Quat::IDENTITY,
                Vec3::new(0.0, 0.0, zp + 0.2 * b),
            ),
            spinner,
        );
        let root = 0.35 * b;
        let (r_tip, paint) = (prop.radius, 0.06);
        const SECTIONS: usize = 12;
        for k in 0..prop.blades {
            let d = rotate(Vec2::Y, a + k as f32 * TAU / prop.blades as f32);
            let along = v3(d, 0.0);
            // Direction the blade moves in.
            let travel = v3(d.perp(), 0.0) * self.rot;
            let bounds = cuboid(
                along * (root + r_tip) * 0.5 + Vec3::new(0.0, 0.0, zp),
                along,
                travel,
                Vec3::Z,
                Vec3::new(r_tip - root, 0.13, 0.08),
            );
            o.loose_whole(0.8, Id::new("propeller blade").at(k), bounds, |o| {
                for i in 0..=SECTIONS {
                    let (r0, r1, m) = if i < SECTIONS {
                        let step = (r_tip - paint - root) / SECTIONS as f32;
                        (root + step * i as f32, root + step * (i + 1) as f32, WOOD)
                    } else {
                        (r_tip - paint, r_tip, TIP_PAINT)
                    };
                    let f = ((r0 + r1) * 0.5 - root) / (r_tip - root);
                    // Wide in the middle, twisted flatter towards the tip.
                    let chord = 0.05 + 0.08 * (std::f32::consts::PI * f.powf(0.7)).sin().max(0.3);
                    let pitch = (42.0 - 28.0 * f).to_radians();
                    let chord_dir = travel * pitch.cos() - Vec3::Z * pitch.sin();
                    let thick = along.cross(chord_dir);
                    let size = Vec3::new(r1 - r0 + 0.002, chord, 0.032 - 0.02 * f);
                    o.solid(
                        Mesh::Cube,
                        cuboid(
                            along * (r0 + r1) * 0.5 + Vec3::new(0.0, 0.0, zp),
                            along,
                            chord_dir,
                            thick,
                            size,
                        ),
                        m,
                    );
                }
            });
        }
    }

    fn fireball(&self, o: &mut Out, t: f32) {
        let b = self.bore;
        let at = self.blast_centre();
        let grow = 1.0 - (-t * 7.0).exp();
        o.glow(
            Mesh::Sphere,
            Mat4::from_scale_rotation_translation(
                Vec3::splat((0.5 + 3.2 * grow) * b),
                Quat::IDENTITY,
                at,
            ),
            Vec3::new(1.0, 0.45, 0.12),
            3.0 * (-t * 3.0).exp(),
        );
        o.glow(
            Mesh::Sphere,
            Mat4::from_scale_rotation_translation(
                Vec3::splat((0.4 + 1.5 * grow) * b),
                Quat::IDENTITY,
                at,
            ),
            Vec3::new(1.0, 0.9, 0.7),
            8.0 * (-t * 12.0).exp(),
        );
        // Smoke rising from the hole.
        for k in 0..6 {
            let age = t - k as f32 * 0.25;
            if age > 0.0 {
                let fade = (-age / 4.0).exp() * (1.0 - (-age * 4.0).exp());
                let p = at
                    + Vec3::new(
                        0.08 * (k as f32 * 2.3).sin(),
                        age * 0.25,
                        0.08 * (k as f32 * 1.7).cos(),
                    );
                o.smoke(
                    Mat4::from_scale_rotation_translation(
                        Vec3::splat((1.2 + age * 1.1) * b),
                        Quat::IDENTITY,
                        p,
                    ),
                    Vec3::new(0.05, 0.045, 0.04),
                    0.8 * fade,
                );
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::engines;

    #[test]
    fn every_engine_builds_with_sane_kinematics() {
        for spec in engines::all() {
            let m = EngineModel::new(&spec);
            assert!(
                m.radius > 0.1 && m.radius < 2.0,
                "{}: radius {}",
                spec.name.en,
                m.radius
            );
            for c in &m.cyls {
                // Top dead centre at ignition: the piston reaches r + l. Articulated rods on a
                // radial's master rod come close; their stroke differs a little.
                let tol = if c.link { 0.07 * m.r } else { 1e-3 * m.r };
                let tdc = c.fire - m.exhaust_opens;
                let x = m.rod(c, tdc).1;
                assert!((x - (m.r + m.l)).abs() < tol, "{}: tdc {x}", spec.name.en);
                assert!(m.cycle(c, tdc) < 1e-3 || m.cycle(c, tdc) > m.cycle_len - 0.01);
                // Bottom dead centre half a turn later.
                let x = m.rod(c, tdc + 180.0).1;
                assert!((x - (m.l - m.r)).abs() < tol, "{}: bdc {x}", spec.name.en);
                // No piston ever leaves its bore or hits the head.
                for k in 0..36 {
                    let x = m.rod(c, k as f32 * 10.0).1;
                    assert!(
                        x > m.l - m.r - tol && x < m.r + m.l + tol,
                        "{}: piston at {x}",
                        spec.name.en
                    );
                }
            }
            let mut parts = Vec::new();
            let pose = Pose {
                firing: true,
                turning: true,
                load: 1.0,
                heat: 1.0,
                ..Pose::default()
            };
            m.static_parts(&pose, &mut parts);
            for k in 0..72 {
                m.moving_parts(
                    &pose,
                    Spin {
                        crank: k as f32 * 10.0,
                        ..Spin::default()
                    },
                    &mut parts,
                );
            }
            assert!(parts.iter().all(|p| p.xf.is_finite()), "{}", spec.name.en);
        }
    }

    #[test]
    fn v8_pairs_share_crank_pins() {
        for spec in engines::all()
            .into_iter()
            .filter(|s| s.name.de.starts_with("V8"))
        {
            let m = EngineModel::new(&spec);
            let pins: Vec<f32> = m.cyls.iter().map(|c| c.pin0).collect();
            let shared = (0..pins.len())
                .filter(|&i| {
                    (0..pins.len()).any(|j| {
                        j != i
                            && ang_dist(pins[i], pins[j]) < 1.0
                            && (m.cyls[i].z - m.cyls[j].z).abs() < 0.6 * m.bore
                    })
                })
                .count();
            assert_eq!(shared, 8, "{}: {pins:?}", spec.name.en);
        }
    }
}
