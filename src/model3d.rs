//! Procedural 3D model of an engine: crankshaft, connecting rods, pistons, valvetrain, intake
//! and exhaust, posed for a crank angle.
//!
//! Coordinates are metres. The crankshaft lies on the Z axis with cylinder 1 towards +Z (the
//! front, where the pulley sits) and the flywheel at the rear; Y points up.
//!
//! Every cylinder runs through its four-stroke cycle relative to its firing angle. The cycle is
//! placed so that the exhaust valve opens exactly when the sound synthesis emits that
//! cylinder's exhaust pulse, so picture and sound stay in step at any speed.

use crate::dsp::Rng;
use crate::engines::{Arrangement, EngineSpec};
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
    Material { color: Vec3::new(r, g, b), metal, rough }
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
    /// Simulation seconds since the engine blew up.
    pub blown: Option<f32>,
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
    z_front: f32,
    z_rear: f32,
    collectors: Vec<Collector>,
    accent: Vec3,
    /// The cylinder that lets go when the engine blows.
    broken: usize,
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

fn wrap720(a: f32) -> f32 {
    a.rem_euclid(720.0)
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

/// Cylinder of radius `r` and length `len` along Z, centred at `c`.
fn cyl_z(c: Vec3, r: f32, len: f32) -> Mat4 {
    Mat4::from_scale_rotation_translation(Vec3::new(2.0 * r, len, 2.0 * r), Quat::from_rotation_x(FRAC_PI_2), c)
}

/// Box centred at `c` with edges along the (orthonormal) axes `x`, `y`, `z` and the given size.
fn cuboid(c: Vec3, x: Vec3, y: Vec3, z: Vec3, size: Vec3) -> Mat4 {
    Mat4::from_cols((x * size.x).extend(0.0), (y * size.y).extend(0.0), (z * size.z).extend(0.0), c.extend(1.0))
}

/// Smooth valve lift 0..1 for a valve open from `open` to `open + 240` cycle degrees.
fn lift(c: f32, open: f32) -> f32 {
    let t = (c - open).rem_euclid(720.0) / 240.0;
    if t < 1.0 { 0.5 - 0.5 * (TAU * t).cos() } else { 0.0 }
}

const EXHAUST_OPENS: f32 = 140.0;
const INTAKE_OPENS: f32 = 340.0;

/// A part thrown out of the engine.
struct Flight {
    start: Vec3,
    vel: Vec3,
    /// Height of its centre above the ground when it lies there.
    size: f32,
    mesh: Mesh,
    scale: Vec3,
    m: Material,
    hot: bool,
}

impl Flight {
    /// Ballistic flight until it hits the ground, then a slide to a stop.
    fn draw(&self, o: &mut Out, rng: &mut Rng, t: f32, floor: f32) {
        let spin_axis = Vec3::new(rng.bipolar(), rng.bipolar(), rng.bipolar()).normalize_or(Vec3::X);
        let spin = 8.0 + 14.0 * rng.uniform();
        let g = 9.81;
        let (vy, y0) = (self.vel.y, self.start.y - (floor + self.size));
        let t_hit = (vy + (vy * vy + 2.0 * g * y0.max(0.0)).sqrt()) / g;
        let fall = |t: f32| self.start + self.vel * t + Vec3::new(0.0, -0.5 * g * t * t, 0.0);
        let (pos, angle) = if t < t_hit {
            (fall(t), spin * t)
        } else {
            let land = fall(t_hit);
            let slide = (1.0 - (-(t - t_hit) * 3.0).exp()) / 3.0;
            let h = Vec3::new(self.vel.x, 0.0, self.vel.z) * 0.5;
            (Vec3::new(land.x + h.x * slide, floor + self.size, land.z + h.z * slide), spin * (t_hit + 0.3 * slide))
        };
        let xf = Mat4::from_scale_rotation_translation(self.scale, Quat::from_axis_angle(spin_axis, angle), pos);
        let heat = if self.hot { 2.5 * (-t / 1.2).exp() } else { 0.0 };
        o.hot(self.mesh, xf, self.m, Vec3::new(1.0, 0.35, 0.05) * heat);
    }
}

struct Out<'a>(&'a mut Vec<Part>);

impl Out<'_> {
    fn solid(&mut self, mesh: Mesh, xf: Mat4, m: Material) {
        self.hot(mesh, xf, m, Vec3::ZERO);
    }

    fn hot(&mut self, mesh: Mesh, xf: Mat4, m: Material, glow: Vec3) {
        self.0.push(Part { mesh, pass: Pass::Opaque, xf, color: m.color.extend(1.0), mat: Vec4::new(m.metal, m.rough, 0.0, 0.0), emit: glow });
    }

    fn ghost(&mut self, mesh: Mesh, xf: Mat4, tint: Vec3, alpha: f32) {
        self.0.push(Part { mesh, pass: Pass::Ghost, xf, color: tint.extend(alpha), mat: Vec4::new(0.0, 0.5, 0.0, 0.0), emit: Vec3::ZERO });
    }

    /// Glowing volume; spheres fade out towards their silhouette, other shapes keep some edge.
    fn glow(&mut self, mesh: Mesh, xf: Mat4, color: Vec3, strength: f32) {
        if strength > 1e-3 {
            let edge = if mesh == Mesh::Sphere { 0.0 } else { 0.25 };
            self.0.push(Part { mesh, pass: Pass::Glow, xf, color: color.extend(1.0), mat: Vec4::new(0.0, edge, strength, 0.0), emit: Vec3::ZERO });
        }
    }

    /// Soft, dense-in-the-middle puff of smoke.
    fn smoke(&mut self, xf: Mat4, tint: Vec3, alpha: f32) {
        self.0.push(Part { mesh: Mesh::Sphere, pass: Pass::Ghost, xf, color: tint.extend(alpha), mat: Vec4::new(0.0, 1.0, 0.0, KIND_SMOKE), emit: Vec3::ZERO });
    }
}

impl EngineModel {
    pub fn new(spec: &EngineSpec) -> Self {
        let g = &spec.geometry;
        let b = g.bore_mm * 1e-3;
        let r = g.stroke_mm * 0.5e-3;
        let l = 3.3 * r;
        let n = spec.cylinders();
        let pitch = 1.17 * b;
        let stagger = match g.arrangement {
            Arrangement::Inline => 0.0,
            Arrangement::V(_) => 0.3 * b,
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
        let mid = (zs.iter().copied().fold(f32::MIN, f32::max) + zs.iter().copied().fold(f32::MAX, f32::min)) * 0.5;
        for z in zs.iter_mut() {
            *z -= mid;
        }

        // Real cranks turn clockwise seen from the front.
        let rot = -1.0;
        let bank_angles = |swap: bool| -> [f32; 2] {
            let a = match g.arrangement {
                Arrangement::Inline => [90.0, 90.0],
                Arrangement::V(v) => [90.0 + v * 0.5, 90.0 - v * 0.5],
                Arrangement::Boxer => [180.0, 0.0],
            };
            if swap { [a[1], a[0]] } else { a }
        };
        let pin_of = |angles: [f32; 2], i: usize| -> f32 {
            let tdc = spec.firing_angle(i) - EXHAUST_OPENS;
            (angles[g.bank[i]] - rot * tdc).rem_euclid(360.0)
        };
        // Pick the bank assignment that lets opposite cylinders share crank pins.
        let mismatch = |swap: bool| -> f32 {
            let a = bank_angles(swap);
            let b0: Vec<usize> = (0..n).filter(|&i| g.bank[i] == 0).collect();
            let b1: Vec<usize> = (0..n).filter(|&i| g.bank[i] == 1).collect();
            b0.iter().zip(&b1).map(|(&i, &j)| ang_dist(pin_of(a, i), pin_of(a, j))).sum()
        };
        let swap = matches!(g.arrangement, Arrangement::V(_)) && mismatch(true) < mismatch(false);
        let angles = bank_angles(swap);

        let cyls: Vec<Cyl> = (0..n)
            .map(|i| {
                let a = angles[g.bank[i]].to_radians();
                let axis = Vec2::new(a.cos(), a.sin());
                let up_perp = Vec2::Y - axis * axis.y;
                let side = if up_perp.length() > 0.1 { up_perp.normalize() } else { Vec2::NEG_X };
                Cyl { bank: g.bank[i], z: zs[i], axis, side, fire: spec.firing_angle(i), pin0: pin_of(angles, i), pipe: spec.pipe_of[i] }
            })
            .collect();

        let deck = r + l + 0.35 * b;
        let z_front = zs.iter().copied().fold(f32::MIN, f32::max) + 0.62 * b;
        let z_rear = zs.iter().copied().fold(f32::MAX, f32::min) - 0.62 * b;

        let accent = if spec.name.starts_with("V12") || spec.name.contains("Flatplane") || spec.name.starts_with("V10") {
            Vec3::new(0.55, 0.02, 0.015)
        } else if g.pushrods {
            Vec3::new(0.75, 0.22, 0.01)
        } else if g.diesel {
            Vec3::new(0.03, 0.03, 0.035)
        } else if matches!(g.arrangement, Arrangement::Boxer) {
            Vec3::new(0.5, 0.03, 0.03)
        } else if n == 6 {
            Vec3::new(0.02, 0.05, 0.15)
        } else {
            Vec3::new(0.12, 0.13, 0.15)
        };

        let mut model = Self {
            arrangement: g.arrangement,
            cyls,
            bore: b,
            r,
            l,
            rot,
            deck,
            valves: g.valves_per_cyl,
            pushrods: g.pushrods,
            diesel: g.diesel,
            z_front,
            z_rear,
            collectors: Vec::new(),
            accent,
            broken: n / 2,
            center: Vec3::ZERO,
            radius: 1.0,
            floor: 0.0,
            footprint: Vec2::ONE,
        };
        model.collectors = model.plan_exhaust(spec.turbo.is_some());

        // Bounding box of the whole engine.
        let mut parts = Vec::new();
        let pose = Pose::default();
        model.static_parts(&pose, &mut parts);
        model.moving_parts(&pose, 0.0, 0.0, &mut parts);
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
        model.center = (lo + hi) * 0.5;
        model.radius = (hi - lo).length() * 0.5;
        model.floor = lo.y - 0.01;
        model.footprint = Vec2::new(hi.x - lo.x, hi.z - lo.z) * 0.5;
        model
    }

    fn port(&self, c: &Cyl, out_side: f32) -> Vec3 {
        let b = self.bore;
        v3(c.axis * (self.deck + 0.4 * b) + c.side * (out_side * 0.7 * b), c.z)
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
                // Collector below and outside the exhaust ports.
                let mut xy = Vec2::ZERO;
                for c in &members {
                    let port = self.port(c, -1.0);
                    xy += Vec2::new(port.x, port.y) - c.side * 0.55 * b + Vec2::new(0.0, -1.1 * b);
                }
                xy /= members.len() as f32;
                let zmax = members.iter().map(|c| c.z).fold(f32::MIN, f32::max);
                let zmin = members.iter().map(|c| c.z).fold(f32::MAX, f32::min);
                let out = (xy - Vec2::new(0.0, xy.y)).normalize_or(Vec2::NEG_X) * 0.75 * b;
                let turbo = turbo.then(|| Turbo { centre: v3(xy + out + Vec2::new(0.0, 0.2 * b), (zmin + zmax) * 0.5) });
                Some(Collector { a: v3(xy, zmax + 0.15 * b), b: v3(xy, zmin - 0.15 * b), turbo })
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

    /// Position in the four-stroke cycle, degrees: 0 = top dead centre at ignition.
    fn cycle(&self, c: &Cyl, theta: f32) -> f32 {
        wrap720(theta - c.fire + EXHAUST_OPENS)
    }

    /// Valve positions of a cylinder: (offset along the side, offset along Z, is intake).
    fn valve_layout(&self) -> Vec<(f32, f32, bool)> {
        let b = self.bore;
        if self.valves >= 4 {
            vec![(0.21 * b, 0.19 * b, true), (0.21 * b, -0.19 * b, true), (-0.21 * b, 0.19 * b, false), (-0.21 * b, -0.19 * b, false)]
        } else {
            vec![(0.04 * b, 0.21 * b, true), (-0.04 * b, -0.21 * b, false)]
        }
    }

    /// Parts that do not move with the crank (they may still change colour).
    pub fn static_parts(&self, pose: &Pose, out: &mut Vec<Part>) {
        let mut o = Out(out);
        let b = self.bore;
        let deck = self.deck;
        let bottom = self.l - self.r - 0.3 * b;
        let charred = if pose.blown.is_some() { 0.45 } else { 1.0 };

        // Ground: a wide flat disc, shaded procedurally (see-through, drawn before the other
        // see-through parts).
        let floor = self.floor;
        o.0.push(Part {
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
        o.solid(Mesh::Cylinder, cyl_z(Vec3::new(0.0, 0.0, (self.z_front + self.z_rear) * 0.5), 0.23 * b, self.z_front - self.z_rear + 0.4 * b), STEEL);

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
            o.ghost(Mesh::Cube, cuboid(v3(c0.axis * (bottom + deck) * 0.5, zc), x, y, z, Vec3::new(1.3 * b, deck - bottom, len)), block_tint, 0.05);
            // Cylinder head and valve cover.
            o.ghost(Mesh::Cube, cuboid(v3(c0.axis * (deck + 0.42 * b), zc), x, y, z, Vec3::new(1.3 * b, 0.84 * b, len)), block_tint, 0.06);
            o.ghost(Mesh::Cube, cuboid(v3(c0.axis * (deck + 1.0 * b), zc), x, y, z, Vec3::new(1.15 * b, 0.3 * b, len - 0.1 * b)), self.accent * charred, 0.35);

            if !self.pushrods {
                // Overhead camshafts above the valves.
                for (s, _, _) in self.valve_layout().into_iter().step_by(2) {
                    let p = c0.axis * (deck + 0.75 * b) + c0.side * s;
                    o.solid(Mesh::Cylinder, cyl_z(v3(p, zc), 0.055 * b, len - 0.1 * b), STEEL);
                }
            }

            // Intake: runner per cylinder into the plenum.
            let plenum = self.plenum(c0);
            let intake_tint = Vec3::new(0.35, 0.4, 0.5) * charred;
            if bank == 0 || self.arrangement == Arrangement::Inline {
                let full = self.z_front - self.z_rear;
                o.ghost(Mesh::Cylinder, cyl_z(v3(plenum, (self.z_front + self.z_rear) * 0.5), 0.4 * b, full), intake_tint, 0.1);
            }
            for c in &members {
                o.ghost(Mesh::Cylinder, cyl_between(self.port(c, 1.0), v3(plenum, c.z), 0.15 * b), intake_tint, 0.1);
            }
        }

        // Cylinder liners.
        for c in &self.cyls {
            o.ghost(Mesh::Cylinder, cyl_between(v3(c.axis * bottom, c.z), v3(c.axis * deck, c.z), 0.53 * b), block_tint, 0.04);
            // Spark plug or injector.
            let (m, rad) = if self.diesel { (RUBBER, 0.05 * b) } else { (CERAMIC, 0.06 * b) };
            let plug = c.side * if self.valves >= 4 { 0.0 } else { 0.32 * b };
            o.solid(Mesh::Cylinder, cyl_between(v3(c.axis * (deck + 0.03 * b) + plug, c.z), v3(c.axis * (deck + 1.05 * b) + plug, c.z), rad), m);
        }

        // Crankcase and oil pan.
        let case_half = self.r + 0.6 * b;
        let zc = (self.z_front + self.z_rear) * 0.5;
        let zl = self.z_front - self.z_rear;
        o.ghost(Mesh::Cube, cuboid(Vec3::new(0.0, -0.1 * b, zc), Vec3::X, Vec3::Y, Vec3::Z, Vec3::new(2.0 * case_half, 2.0 * case_half - 0.2 * b, zl)), block_tint, 0.05);
        o.ghost(
            Mesh::Cube,
            cuboid(Vec3::new(0.0, -case_half - 0.45 * b, zc), Vec3::X, Vec3::Y, Vec3::Z, Vec3::new(2.0 * case_half - 0.3 * b, 0.9 * b, zl - 0.3 * b)),
            Vec3::new(0.2, 0.22, 0.26) * charred,
            0.14,
        );

        // Exhaust, glowing with heat.
        let t = ((pose.heat - 0.35) / 0.65).clamp(0.0, 1.0);
        let glow = Vec3::new(1.0, 0.12 + 0.15 * t, 0.02 + 0.02 * t) * (t * t * 0.9);
        let iron = Material { color: IRON.color * charred, ..IRON };
        for c in &self.cyls {
            let col = &self.collectors[c.pipe.min(self.collectors.len() - 1)];
            let p0 = self.port(c, -1.0);
            let p1 = p0 - v3(c.side * 0.55 * b, 0.0);
            let p2 = Vec3::new(col.a.x, col.a.y, c.z);
            o.hot(Mesh::Sphere, Mat4::from_scale_rotation_translation(Vec3::splat(0.34 * b), Quat::IDENTITY, p1), iron, glow);
            o.hot(Mesh::Cylinder, cyl_between(p0, p1, 0.17 * b), iron, glow);
            o.hot(Mesh::Cylinder, cyl_between(p1, p2, 0.17 * b), iron, glow);
        }
        for col in &self.collectors {
            o.hot(Mesh::Cylinder, cyl_between(col.a, col.b, 0.26 * b), iron, glow);
            if let Some(tb) = col.turbo {
                // Turbine (hot side) and compressor housing next to it.
                let turbine = tb.centre + Vec3::new(0.0, 0.0, 0.25 * b);
                o.hot(Mesh::Cylinder, cyl_z(turbine, 0.5 * b, 0.42 * b), iron, glow);
                o.hot(Mesh::Cylinder, cyl_between(Vec3::new(col.a.x, col.a.y, turbine.z), turbine, 0.2 * b), iron, glow);
                o.ghost(Mesh::Cylinder, cyl_z(tb.centre - Vec3::new(0.0, 0.0, 0.25 * b), 0.48 * b, 0.4 * b), Vec3::new(0.7, 0.75, 0.8) * charred, 0.18);
                o.solid(Mesh::Cylinder, cyl_z(tb.centre - Vec3::new(0.0, 0.0, 0.25 * b), 0.12 * b, 0.42 * b), ALUMINIUM);
                self.tailpipe(&mut o, turbine, iron, glow * 0.6);
            } else {
                self.tailpipe(&mut o, col.b, iron, glow * 0.7);
            }
        }

        if self.pushrods {
            // Camshaft in the block, in the valley above the crank.
            o.solid(Mesh::Cylinder, cyl_z(Vec3::new(0.0, self.cam_height(), zc), 0.06 * b, zl), STEEL);
        }
    }

    /// Centre line of the intake plenum (XY).
    fn plenum(&self, c: &Cyl) -> Vec2 {
        let b = self.bore;
        match self.arrangement {
            Arrangement::Inline => c.axis * (self.deck + 0.3 * b) + c.side * 1.5 * b,
            Arrangement::V(v) => Vec2::new(0.0, (self.deck + 0.55 * b) * (v * 0.5).to_radians().cos()),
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
        let bend = Vec3::new(from.x, self.pipe_low().min(from.y), from.z);
        let end = Vec3::new(from.x, bend.y, self.z_rear - 1.2 * b);
        o.hot(Mesh::Cylinder, cyl_between(from, bend, 0.22 * b), m, glow);
        o.hot(Mesh::Sphere, Mat4::from_scale_rotation_translation(Vec3::splat(0.44 * b), Quat::IDENTITY, bend), m, glow);
        o.hot(Mesh::Cylinder, cyl_between(bend, end, 0.22 * b), m, glow * 0.5);
    }

    fn cam_height(&self) -> f32 {
        self.r + 0.75 * self.bore
    }

    /// Parts that move with the crank at angle `theta` (degrees).
    pub fn moving_parts(&self, pose: &Pose, theta: f32, turbo_angle: f32, out: &mut Vec<Part>) {
        let mut o = Out(out);
        let b = self.bore;
        let deck = self.deck;
        let blown = pose.blown;

        // Crank pins and webs.
        let mut order: Vec<usize> = (0..self.cyls.len()).collect();
        order.sort_by(|&i, &j| self.cyls[j].z.total_cmp(&self.cyls[i].z));
        for (k, &i) in order.iter().enumerate() {
            let c = &self.cyls[i];
            let pin = self.pin(c, theta);
            o.solid(Mesh::Cylinder, cyl_z(v3(pin, c.z), 0.2 * b, 0.27 * b), STEEL);
            for dir in [-1.0f32, 1.0] {
                let nb = if dir > 0.0 { k.checked_sub(1).map(|j| order[j]) } else { order.get(k + 1).copied() };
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
                            o.solid(Mesh::Cube, cuboid(mid, v3(along, 0.0), v3(along.perp(), 0.0), Vec3::Z, Vec3::new((p2 - pin).length() + 0.45 * b, 0.5 * b, gap)), FORGED);
                        }
                    }
                    None => {
                        let d = pin.normalize_or(Vec2::X);
                        let z = c.z + dir * 0.18 * b;
                        o.solid(Mesh::Cube, cuboid(v3(d * (self.r - 0.08 * b) * 0.5, z), v3(d, 0.0), v3(d.perp(), 0.0), Vec3::Z, Vec3::new(self.r + 0.52 * b, 0.52 * b, 0.09 * b)), FORGED);
                        o.solid(Mesh::Cylinder, cyl_z(v3(-d * 0.18 * b, z), 0.5 * b, 0.09 * b), FORGED);
                    }
                }
            }
        }

        for (i, c) in self.cyls.iter().enumerate() {
            let pin = self.pin(c, theta);
            let x = self.piston(c, pin);
            let pp = c.axis * x;
            let cyc = self.cycle(c, theta);
            let broken = blown.is_some() && i == self.broken;

            // Connecting rod and piston (the broken cylinder's leave the engine).
            let rod_dir = (pp - pin).normalize_or(c.axis);
            o.solid(Mesh::Cylinder, cyl_z(v3(pin, c.z), 0.26 * b, 0.21 * b), FORGED);
            if broken {
                self.debris(&mut o, c, pin, pp, blown.unwrap_or(0.0));
            } else {
                o.solid(Mesh::Cube, cuboid(v3((pin + pp) * 0.5, c.z), v3(rod_dir.perp(), 0.0), v3(rod_dir, 0.0), Vec3::Z, Vec3::new(0.17 * b, (pp - pin).length(), 0.12 * b)), FORGED);
                o.solid(Mesh::Cylinder, cyl_z(v3(pp, c.z), 0.15 * b, 0.17 * b), FORGED);
                o.solid(Mesh::Cylinder, cyl_z(v3(pp, c.z), 0.1 * b, 0.76 * b), STEEL);
                o.solid(Mesh::Cylinder, cyl_between(v3(c.axis * (x - 0.23 * b), c.z), v3(c.axis * (x + 0.32 * b), c.z), 0.485 * b), ALUMINIUM);
                for h in [0.16, 0.23] {
                    o.solid(Mesh::Cylinder, cyl_between(v3(c.axis * (x + h * b), c.z), v3(c.axis * (x + (h + 0.025) * b), c.z), 0.49 * b), RING);
                }
            }

            // Gas in the combustion chamber.
            if !broken {
                let air = if pose.turning { 1.0 } else { 0.0 };
                let load = 0.35 + 0.65 * pose.load;
                let (color, strength) = if cyc < EXHAUST_OPENS {
                    if pose.firing {
                        let f = (-cyc / 32.0).exp();
                        (Vec3::new(1.0, 0.36 + 0.25 * f, 0.06 + 0.1 * f), (0.3 + 4.5 * f) * load)
                    } else {
                        (Vec3::new(0.3, 0.55, 1.0), 0.12 * air)
                    }
                } else if cyc < 360.0 {
                    let fade = 1.0 - (cyc - EXHAUST_OPENS) / (360.0 - EXHAUST_OPENS);
                    if pose.firing { (Vec3::new(0.9, 0.25, 0.06), 0.35 * fade * load) } else { (Vec3::new(0.3, 0.55, 1.0), 0.08 * air) }
                } else if cyc < 540.0 {
                    (Vec3::new(0.2, 0.5, 1.0), 0.14 * air * load)
                } else {
                    let squeeze = (cyc - 540.0) / 180.0;
                    (Vec3::new(0.25, 0.55, 1.0), (0.14 + 0.3 * squeeze * squeeze) * air * load)
                };
                // The chamber reaches up into the head, so it stays visible at top dead centre.
                o.glow(Mesh::Cylinder, cyl_between(v3(c.axis * (x + 0.33 * b), c.z), v3(c.axis * (deck + 0.2 * b), c.z), 0.47 * b), color, strength);
                if pose.firing && cyc < EXHAUST_OPENS {
                    let bloom = Mat4::from_scale_rotation_translation(Vec3::splat(1.5 * b), Quat::IDENTITY, v3(c.axis * (x + 0.33 * b).max(deck - 0.1 * b), c.z));
                    o.glow(Mesh::Sphere, bloom, color, 0.35 * strength);
                }

                // Spark or injection just before top dead centre.
                let ign = wrap720(cyc + 10.0);
                if pose.firing && ign < 14.0 {
                    let s = 1.0 - ign / 14.0;
                    let (color, size) = if self.diesel { (Vec3::new(1.0, 0.85, 0.6), 0.22 * b) } else { (Vec3::new(0.55, 0.75, 1.0), 0.14 * b) };
                    o.glow(Mesh::Sphere, Mat4::from_scale_rotation_translation(Vec3::splat(size), Quat::IDENTITY, v3(c.axis * (deck - 0.02 * b), c.z)), color, 7.0 * s);
                }
            }

            self.valvetrain(&mut o, c, cyc);
        }

        // Flywheel and front pulley with marks, so their rotation shows.
        let a = (self.rot * theta).to_radians();
        let fw_r = (1.45 * b).max(0.13);
        let fw_z = self.z_rear - 0.3 * b;
        o.solid(Mesh::Cylinder, cyl_z(Vec3::new(0.0, 0.0, fw_z), fw_r, 0.035), STEEL);
        o.solid(Mesh::Cylinder, cyl_z(Vec3::new(0.0, 0.0, fw_z - 0.004), fw_r + 0.008, 0.018), IRON);
        for k in 0..6 {
            let d = rotate(Vec2::X, a + k as f32 * TAU / 6.0);
            o.solid(Mesh::Cylinder, cyl_z(v3(d * 0.3 * fw_r, fw_z + 0.02), 0.012, 0.012), FORGED);
        }
        let mark = rotate(Vec2::X, a);
        o.hot(Mesh::Cube, cuboid(v3(mark * 0.78 * fw_r, fw_z + 0.018), v3(mark, 0.0), v3(mark.perp(), 0.0), Vec3::Z, Vec3::new(0.3 * fw_r, 0.03, 0.004)), material(1.0, 0.45, 0.05, 0.0, 0.5), Vec3::new(1.0, 0.45, 0.05) * 0.4);
        let pz = self.z_front + 0.35 * b;
        o.solid(Mesh::Cylinder, cyl_z(Vec3::new(0.0, 0.0, pz), 0.62 * b, 0.28 * b), RUBBER);
        o.solid(Mesh::Cylinder, cyl_z(Vec3::new(0.0, 0.0, pz), 0.5 * b, 0.3 * b), FORGED);
        o.solid(Mesh::Cube, cuboid(v3(mark * 0.42 * b, pz + 0.15 * b), v3(mark, 0.0), v3(mark.perp(), 0.0), Vec3::Z, Vec3::new(0.18 * b, 0.04 * b, 0.01 * b)), material(1.0, 1.0, 1.0, 0.0, 0.5));

        // Turbocharger compressor wheels.
        for col in &self.collectors {
            if let Some(tb) = col.turbo {
                let c = tb.centre - Vec3::new(0.0, 0.0, 0.3 * b);
                for k in 0..7 {
                    let d = rotate(Vec2::X, turbo_angle + k as f32 * TAU / 7.0);
                    let twist = Quat::from_axis_angle(v3(d, 0.0), 0.5);
                    let base = Mat4::from_cols(v3(d, 0.0).extend(0.0), v3(d.perp(), 0.0).extend(0.0), Vec3::Z.extend(0.0), (c + v3(d * 0.25 * b, 0.0)).extend(1.0));
                    o.solid(Mesh::Cube, base * Mat4::from_quat(twist) * Mat4::from_scale(Vec3::new(0.3 * b, 0.025 * b, 0.22 * b)), ALUMINIUM);
                }
            }
        }

        if let Some(t) = blown {
            self.fireball(&mut o, t);
        }
    }

    fn valvetrain(&self, o: &mut Out, c: &Cyl, cyc: f32) {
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
            o.solid(Mesh::Cylinder, cyl_between(at(deck - h), at(deck - h + 0.04 * b), rv), m);
            o.solid(Mesh::Cylinder, cyl_between(at(deck - h + 0.04 * b), at(deck + 0.62 * b - h), 0.025 * b), m);
            o.solid(Mesh::Cylinder, cyl_between(at(deck + 0.36 * b), at(deck + 0.56 * b - h), 0.07 * b), SPRING);

            // The lobe points at its valve at full lift; camshafts turn at half crank speed.
            let peak = open + 120.0;
            let cam_turn = (self.rot * (cyc - peak) * 0.5).to_radians();
            if self.pushrods {
                let cam = Vec2::new(0.0, self.cam_height());
                let rocker = base + c.axis * (deck + 0.72 * b) + c.side * 0.3 * b;
                let d = (rocker - cam).normalize();
                let nose = rotate(d, cam_turn);
                o.solid(Mesh::Cylinder, cyl_z(v3(cam + nose * 0.04 * b, z), 0.1 * b, 0.12 * b), STEEL);
                let push_top = rocker + d * h;
                o.solid(Mesh::Cylinder, cyl_between(v3(cam + d * (0.16 * b + h), z), v3(push_top, z), 0.025 * b), STEEL);
                o.solid(Mesh::Cylinder, cyl_between(v3(cam + d * (0.14 * b + h), z), v3(cam + d * (0.3 * b + h), z), 0.06 * b), FORGED);
                let tip = base + c.axis * (deck + 0.65 * b - h);
                let along = (tip - push_top).normalize_or(c.side);
                o.solid(Mesh::Cube, cuboid(v3((tip + push_top) * 0.5, z), v3(along, 0.0), v3(along.perp(), 0.0), Vec3::Z, Vec3::new((tip - push_top).length() + 0.08 * b, 0.07 * b, 0.07 * b)), FORGED);
            } else {
                let cam = base + c.axis * (deck + 0.75 * b);
                let nose = rotate(-c.axis, cam_turn);
                o.solid(Mesh::Cylinder, cyl_z(v3(cam + nose * 0.045 * b, z), 0.11 * b, 0.1 * b), STEEL);
                o.solid(Mesh::Cylinder, cyl_between(at(deck + 0.6 * b - h), at(deck + 0.685 * b - h), 0.09 * b), FORGED);
            }
        }
    }

    /// The broken cylinder: piston and rod leave through the block, followed by debris.
    fn debris(&self, o: &mut Out, c: &Cyl, pin: Vec2, pp: Vec2, t: f32) {
        let b = self.bore;
        let floor = self.floor;
        let mut rng = Rng::new(0x5EED_1234);
        let up = v3(c.axis, 0.0);
        let side = v3(c.side, 0.0);
        let piston_at = v3(c.axis * (self.piston(c, pin) + 0.05 * b), c.z);
        let fly = |o: &mut Out, rng: &mut Rng, f: Flight| f.draw(o, rng, t, floor);
        fly(o, &mut rng, Flight { start: piston_at, vel: up * 3.6 + side * 0.6 + Vec3::Z * 0.3, size: 0.3 * b, mesh: Mesh::Cylinder, scale: Vec3::new(0.97 * b, 0.55 * b, 0.97 * b), m: ALUMINIUM, hot: false });
        let rod_mid = v3((pin + pp) * 0.5, c.z);
        fly(o, &mut rng, Flight { start: rod_mid, vel: up * 2.6 - side * 0.7 + Vec3::Z * 0.2, size: 0.1 * b, mesh: Mesh::Cube, scale: Vec3::new(0.17 * b, self.l, 0.12 * b), m: FORGED, hot: false });
        let head = v3(c.axis * (self.deck + 0.3 * b), c.z);
        for _ in 0..16 {
            let dir = (up * 2.0 + Vec3::new(rng.bipolar(), rng.bipolar(), rng.bipolar()) * 0.7).normalize_or(up);
            let speed = 1.5 + 2.8 * rng.uniform();
            let size = (0.05 + 0.12 * rng.uniform()) * b;
            let scale = Vec3::new(size * (1.0 + rng.uniform()), size, size * (0.6 + rng.uniform()));
            fly(o, &mut rng, Flight { start: head, vel: dir * speed, size: size * 0.5, mesh: Mesh::Cube, scale, m: IRON, hot: true });
        }
    }

    fn fireball(&self, o: &mut Out, t: f32) {
        let b = self.bore;
        let c = &self.cyls[self.broken];
        let at = v3(c.axis * (self.deck + 0.3 * b), c.z);
        let grow = 1.0 - (-t * 7.0).exp();
        o.glow(Mesh::Sphere, Mat4::from_scale_rotation_translation(Vec3::splat((0.5 + 3.2 * grow) * b), Quat::IDENTITY, at), Vec3::new(1.0, 0.45, 0.12), 3.0 * (-t * 3.0).exp());
        o.glow(Mesh::Sphere, Mat4::from_scale_rotation_translation(Vec3::splat((0.4 + 1.5 * grow) * b), Quat::IDENTITY, at), Vec3::new(1.0, 0.9, 0.7), 8.0 * (-t * 12.0).exp());
        // Smoke rising from the hole.
        for k in 0..6 {
            let age = t - k as f32 * 0.25;
            if age > 0.0 {
                let fade = (-age / 4.0).exp() * (1.0 - (-age * 4.0).exp());
                let p = at + Vec3::new(0.08 * (k as f32 * 2.3).sin(), age * 0.25, 0.08 * (k as f32 * 1.7).cos());
                o.smoke(Mat4::from_scale_rotation_translation(Vec3::splat((1.2 + age * 1.1) * b), Quat::IDENTITY, p), Vec3::new(0.05, 0.045, 0.04), 0.8 * fade);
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
            assert!(m.radius > 0.1 && m.radius < 1.5, "{}: radius {}", spec.name, m.radius);
            for c in &m.cyls {
                // Top dead centre at ignition: the piston reaches r + l.
                let tdc = c.fire - EXHAUST_OPENS;
                let x = m.piston(c, m.pin(c, tdc));
                assert!((x - (m.r + m.l)).abs() < 1e-4, "{}: tdc {x}", spec.name);
                assert!(m.cycle(c, tdc) < 1e-3 || m.cycle(c, tdc) > 719.99);
                // Bottom dead centre half a turn later.
                let x = m.piston(c, m.pin(c, tdc + 180.0));
                assert!((x - (m.l - m.r)).abs() < 1e-3, "{}: bdc {x}", spec.name);
            }
            let mut parts = Vec::new();
            let pose = Pose { firing: true, turning: true, load: 1.0, heat: 1.0, ..Pose::default() };
            m.static_parts(&pose, &mut parts);
            for k in 0..72 {
                m.moving_parts(&pose, k as f32 * 10.0, 0.0, &mut parts);
            }
            assert!(parts.iter().all(|p| p.xf.is_finite()), "{}", spec.name);
        }
    }

    #[test]
    fn v8_pairs_share_crank_pins() {
        for spec in engines::all().into_iter().filter(|s| s.name.starts_with("V8")) {
            let m = EngineModel::new(&spec);
            let pins: Vec<f32> = m.cyls.iter().map(|c| c.pin0).collect();
            let shared = (0..pins.len()).filter(|&i| (0..pins.len()).any(|j| j != i && ang_dist(pins[i], pins[j]) < 1.0 && (m.cyls[i].z - m.cyls[j].z).abs() < 0.6 * m.bore)).count();
            assert_eq!(shared, 8, "{}: {pins:?}", spec.name);
        }
    }
}
