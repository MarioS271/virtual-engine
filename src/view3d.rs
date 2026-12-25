//! The engine view: follows the simulation, holds the camera and turns both into frames.

use crate::engines::EngineSpec;
use crate::model3d::{EngineModel, Pose, Spin};
use crate::render3d::{Camera, Ground, Renderer};
use crate::shared::{EngineState, Shared};
use glam::Vec3;
use slint::wgpu_30::wgpu;
use std::f32::consts::TAU;
use std::sync::atomic::Ordering::Relaxed;
use std::time::Instant;

const YAW: f32 = 0.75;
const PITCH: f32 = 0.38;
/// Fraction of a frame the virtual shutter stays open (motion blur length).
const SHUTTER: f32 = 0.5;

pub struct View3d {
    renderer: Renderer,
    model: EngineModel,
    engine: usize,
    yaw: f32,
    pitch: f32,
    zoom: f32,
    /// Displayed crank angle in degrees, following the simulation smoothly between its updates.
    theta: f32,
    seen: f32,
    seen_at: Instant,
    last: Instant,
    heat: f32,
    turbo: f32,
    /// Propeller angle in radians: it turns with the load's output shaft.
    prop: f32,
    /// Road-wheel angle in radians.
    wheel: f32,
    /// Camera offset while an overrevving engine is about to let go.
    shake: Vec3,
    shake_phase: f32,
}

fn srgb_to_linear(c: u8) -> f32 {
    let c = c as f32 / 255.0;
    if c <= 0.04045 {
        c / 12.92
    } else {
        ((c + 0.055) / 1.055).powf(2.4)
    }
}

impl View3d {
    pub fn new(
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        spec: &EngineSpec,
        engine: usize,
    ) -> Self {
        let now = Instant::now();
        Self {
            renderer: Renderer::new(device, queue),
            model: EngineModel::new(spec),
            engine,
            yaw: YAW,
            pitch: PITCH,
            zoom: 0.78,
            theta: 0.0,
            seen: -1.0,
            seen_at: now,
            last: now,
            heat: 0.0,
            turbo: 0.0,
            prop: 0.0,
            wheel: 0.0,
            shake: Vec3::ZERO,
            shake_phase: 0.0,
        }
    }

    pub fn orbit(&mut self, dx: f32, dy: f32) {
        self.yaw -= dx * 0.007;
        self.pitch = (self.pitch + dy * 0.007).clamp(-0.2, 1.5);
    }

    pub fn zoom(&mut self, delta: f32) {
        self.zoom = (self.zoom * (-delta * 0.0015).exp()).clamp(0.4, 3.0);
    }

    pub fn reset(&mut self) {
        (self.yaw, self.pitch, self.zoom) = (YAW, PITCH, 0.78);
    }

    /// Renders the current state. `w`/`h` in physical pixels, `bg` the sRGB background,
    /// `hud` the share of the view height covered by the HUD at the bottom.
    pub fn frame(
        &mut self,
        shared: &Shared,
        specs: &[EngineSpec],
        w: u32,
        h: u32,
        bg: [u8; 3],
        hud: f32,
    ) -> wgpu::Texture {
        let idx = shared.engine.load(Relaxed).min(specs.len() - 1);
        let spec = &specs[idx];
        if idx != self.engine {
            self.engine = idx;
            self.model = EngineModel::new(spec);
            self.heat = 0.0;
        }

        let now = Instant::now();
        let dt = (now - self.last).as_secs_f32().clamp(0.0, 0.1);
        self.last = now;
        let scale = shared.time_scale.load().clamp(0.001, 1.0);
        let rpm = shared.rpm.load().max(0.0);
        // Crank speed on screen, degrees per real second.
        let speed = rpm * 6.0 * scale;

        let published = shared.crank.load();
        if published != self.seen {
            self.seen = published;
            self.seen_at = now;
        }
        let target = published + speed * (now - self.seen_at).as_secs_f32().min(0.05);
        self.theta += speed * dt;
        let err = (target - self.theta + 360.0).rem_euclid(720.0) - 360.0;
        if err.abs() > 90.0 {
            self.theta = target;
        } else {
            self.theta += err * (dt * 8.0).min(1.0);
        }
        self.theta = self.theta.rem_euclid(720.0);

        let firing = shared.firing.load(Relaxed);
        let load = shared.load.load();
        let running = shared.state.load(Relaxed) == EngineState::Running as i32;
        // Exhaust temperature follows the power being made; a limiter bouncing at full
        // throttle keeps it hot.
        let heat_target = if running {
            0.15 + 0.85 * load * (rpm / spec.redline_rpm).min(1.0)
        } else {
            0.0
        };
        let rate = if heat_target > self.heat {
            1.0 / 4.0
        } else {
            1.0 / 20.0
        };
        self.heat += (heat_target - self.heat) * (1.0 - (-dt * scale * rate).exp());

        let boost = shared.boost.load();
        let turbo_speed = (boost * 40.0 + if running { 1.5 } else { 0.0 }) * TAU * scale;
        self.turbo = (self.turbo + turbo_speed * dt).rem_euclid(TAU * 7.0);
        let prop_speed = shared.out_speed.load() * scale;
        self.prop = (self.prop + prop_speed * dt).rem_euclid(TAU);
        let wheel_r = spec.load.wheel_radius().unwrap_or(0.34);
        let wheel_speed = shared.out_speed.load() * scale;
        self.wheel = (self.wheel + wheel_speed * dt / wheel_r).rem_euclid(TAU);

        // The engine trembles harder the closer it gets to failing.
        let strain = shared.strain.load().clamp(0.0, 1.0);
        self.shake_phase = (self.shake_phase + dt) % 100.0;
        let p = self.shake_phase;
        self.shake = Vec3::new((p * 83.0).sin(), (p * 127.0).sin(), (p * 101.0).sin())
            * (0.012 * self.model.radius * strain * strain);

        let blown_time = shared.blown_time.load();
        let pose = Pose {
            firing,
            turning: rpm > 30.0,
            load,
            heat: self.heat,
            flames: [shared.flames[0].load(), shared.flames[1].load()],
            blown: (blown_time >= 0.0).then(|| (shared.sim_time.load() - blown_time).max(0.0)),
            gear: shared.gear.load(Relaxed),
            drivetrain: shared.drivetrain.load(Relaxed),
            tread_remaining: shared.tread_remaining.load().clamp(0.0, 1.0),
            steering_angle: shared.steering_angle.load(),
            show_body: shared.body_on.load(Relaxed),
            show_transmission: shared.transmission_on.load(Relaxed),
            show_tires: shared.tires_on.load(Relaxed),
        };

        // Sub-frames spread over the open shutter.
        let motion = Motion {
            at: Spin {
                crank: self.theta,
                turbo: self.turbo,
                prop: self.prop,
                wheel: self.wheel,
            },
            sweep: Spin {
                crank: speed * dt * SHUTTER,
                turbo: turbo_speed * dt * SHUTTER,
                prop: prop_speed * dt * SHUTTER,
                wheel: wheel_speed * dt * SHUTTER / wheel_r,
            },
        };
        self.draw(&pose, &motion, w, h, bg, hud)
    }

    /// Renders the engine in `pose`, blurred over the sweep in `motion`.
    pub fn draw(
        &mut self,
        pose: &Pose,
        motion: &Motion,
        w: u32,
        h: u32,
        bg: [u8; 3],
        hud: f32,
    ) -> wgpu::Texture {
        // Enough sub-frames for the crank (a step of 6° at most), and finer ones for a
        // propeller, whose long blades would otherwise show as a fan instead of a disc.
        let for_crank = ((motion.sweep.crank / 6.0).ceil() as usize).min(16);
        let for_prop = if self.model.has_propeller() {
            ((motion.sweep.prop.to_degrees() / 4.0).ceil() as usize).min(40)
        } else {
            0
        };
        let subs = for_crank.max(for_prop).max(4);
        let mut fixed = Vec::new();
        self.model.static_parts(pose, &mut fixed);
        let moving: Vec<_> = (0..subs)
            .map(|k| {
                let back = 1.0 - (k as f32 + 0.5) / subs as f32;
                let mut parts = Vec::new();
                self.model
                    .moving_parts(pose, motion.at.back(motion.sweep, back), &mut parts);
                parts
            })
            .collect();

        let m = &self.model;
        let dist = m.radius * 3.6 * self.zoom;
        let dir = Vec3::new(
            self.pitch.cos() * self.yaw.sin(),
            self.pitch.sin(),
            self.pitch.cos() * self.yaw.cos(),
        );
        let target = m.center + self.shake;
        let cam = Camera {
            eye: target + dir * dist,
            target,
            fov_y: 30f32.to_radians(),
            shift_y: hud * 0.4,
        };
        let ground = Ground {
            center: Vec3::new(m.center.x, m.floor, m.center.z),
            shadow: m.footprint,
            fade: m.radius * 2.5,
        };
        let bg = Vec3::new(
            srgb_to_linear(bg[0]),
            srgb_to_linear(bg[1]),
            srgb_to_linear(bg[2]),
        );
        self.renderer
            .render(w, h, bg, &cam, &ground, &fixed, &moving)
    }
}

/// Where everything that turns stands at the end of a frame, and how far it turned while the
/// shutter was open.
pub struct Motion {
    pub at: Spin,
    pub sweep: Spin,
}

#[cfg(test)]
mod snapshots {
    //! Renders reference pictures without a window:
    //! `VE_SNAP_DIR=/some/dir cargo test --release snapshots -- --ignored`

    use super::*;
    use crate::engines;
    use futures_lite::future::block_on;

    struct Shot {
        name: &'static str,
        engine: usize,
        pose: Pose,
        motion: Motion,
        yaw: f32,
        pitch: f32,
        zoom: f32,
    }

    fn save(device: &wgpu::Device, queue: &wgpu::Queue, tex: &wgpu::Texture, path: &str) {
        let (w, h) = (tex.width(), tex.height());
        let bpr = (w * 4).div_ceil(256) * 256;
        let buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: None,
            size: (bpr * h) as u64,
            usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
            mapped_at_creation: false,
        });
        let mut enc = device.create_command_encoder(&Default::default());
        enc.copy_texture_to_buffer(
            wgpu::TexelCopyTextureInfo {
                texture: tex,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            wgpu::TexelCopyBufferInfo {
                buffer: &buf,
                layout: wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(bpr),
                    rows_per_image: Some(h),
                },
            },
            wgpu::Extent3d {
                width: w,
                height: h,
                depth_or_array_layers: 1,
            },
        );
        queue.submit([enc.finish()]);
        buf.slice(..).map_async(wgpu::MapMode::Read, |r| r.unwrap());
        device.poll(wgpu::PollType::wait_indefinitely()).unwrap();
        let data = buf.slice(..).get_mapped_range().unwrap();
        let mut rgba = Vec::with_capacity((w * h * 4) as usize);
        for row in 0..h {
            let at = (row * bpr) as usize;
            rgba.extend_from_slice(&data[at..at + (w * 4) as usize]);
        }
        let file = std::io::BufWriter::new(std::fs::File::create(path).unwrap());
        let mut enc = png::Encoder::new(file, w, h);
        enc.set_color(png::ColorType::Rgba);
        enc.set_depth(png::BitDepth::Eight);
        enc.write_header().unwrap().write_image_data(&rgba).unwrap();
    }

    #[test]
    #[ignore]
    fn render_snapshots() {
        let dir = std::env::var("VE_SNAP_DIR").expect("VE_SNAP_DIR");
        let only = std::env::var("VE_SNAP_ONLY").ok();
        let instance = wgpu::Instance::default();
        let adapter =
            block_on(instance.request_adapter(&wgpu::RequestAdapterOptions::default())).unwrap();
        let (device, queue) =
            block_on(adapter.request_device(&wgpu::DeviceDescriptor::default())).unwrap();
        let specs = engines::all();
        let idle = Pose {
            firing: true,
            turning: true,
            load: 0.2,
            heat: 0.15,
            flames: [0.0; 2],
            blown: None,
            gear: 1,
            drivetrain: 2,
            tread_remaining: 1.0,
            show_tires: true,
            show_transmission: true,
            ..Pose::default()
        };
        let still = |crank| Motion {
            at: Spin {
                crank,
                ..Spin::default()
            },
            sweep: Spin::default(),
        };
        let rolling = |crank| Motion {
            at: Spin {
                crank,
                wheel: 0.8,
                ..Spin::default()
            },
            sweep: Spin::default(),
        };
        let shots = [
            Shot {
                name: "r3",
                engine: 0,
                pose: idle,
                motion: still(100.0),
                yaw: YAW,
                pitch: PITCH,
                zoom: 1.0,
            },
            Shot {
                name: "r4_intake",
                engine: 1,
                pose: idle,
                motion: still(300.0),
                yaw: -0.8,
                pitch: 0.35,
                zoom: 1.0,
            },
            Shot {
                name: "diesel",
                engine: 2,
                pose: idle,
                motion: still(200.0),
                yaw: YAW,
                pitch: PITCH,
                zoom: 1.0,
            },
            Shot {
                name: "boxer",
                engine: 3,
                pose: idle,
                motion: still(40.0),
                yaw: 0.3,
                pitch: 0.35,
                zoom: 1.0,
            },
            Shot {
                name: "r6_hot",
                engine: 4,
                pose: Pose {
                    load: 1.0,
                    heat: 1.0,
                    ..idle
                },
                motion: Motion {
                    at: Spin::default(),
                    sweep: Spin {
                        crank: 420.0,
                        turbo: 3.0,
                        prop: 0.0,
                        ..Spin::default()
                    },
                },
                yaw: 1.9,
                pitch: 0.3,
                zoom: 1.0,
            },
            Shot {
                name: "v8_cross",
                engine: 5,
                pose: idle,
                motion: still(10.0),
                yaw: YAW,
                pitch: PITCH,
                zoom: 1.0,
            },
            Shot {
                name: "v8_flat_fire",
                engine: 6,
                pose: Pose {
                    load: 1.0,
                    heat: 0.4,
                    ..idle
                },
                motion: still(50.0),
                yaw: 0.25,
                pitch: 0.75,
                zoom: 0.7,
            },
            Shot {
                name: "v12",
                engine: 7,
                pose: idle,
                motion: rolling(500.0),
                yaw: YAW,
                pitch: PITCH,
                zoom: 0.72,
            },
            Shot {
                name: "x24",
                engine: 8,
                pose: idle,
                motion: still(300.0),
                yaw: YAW,
                pitch: PITCH,
                zoom: 1.0,
            },
            Shot {
                name: "x24_front",
                engine: 8,
                pose: Pose {
                    load: 1.0,
                    heat: 0.8,
                    ..idle
                },
                motion: still(40.0),
                yaw: 0.0,
                pitch: 0.05,
                zoom: 0.8,
            },
            Shot {
                name: "x24_side",
                engine: 8,
                pose: idle,
                motion: still(100.0),
                yaw: 1.45,
                pitch: 0.1,
                zoom: 0.75,
            },
            Shot {
                name: "x24_rear_pops",
                engine: 8,
                pose: Pose {
                    firing: false,
                    load: 0.0,
                    heat: 0.7,
                    flames: [1.0, 0.8],
                    ..idle
                },
                motion: still(10.0),
                yaw: 2.6,
                pitch: 0.3,
                zoom: 1.0,
            },
            Shot {
                name: "v8_below",
                engine: 5,
                pose: idle,
                motion: still(10.0),
                yaw: YAW,
                pitch: -0.2,
                zoom: 1.0,
            },
            Shot {
                name: "radial",
                engine: 9,
                pose: idle,
                motion: still(60.0),
                yaw: YAW,
                pitch: PITCH,
                zoom: 1.0,
            },
            Shot {
                name: "radial_front",
                engine: 9,
                pose: Pose {
                    load: 1.0,
                    heat: 0.9,
                    ..idle
                },
                motion: still(200.0),
                yaw: 0.25,
                pitch: 0.15,
                zoom: 0.75,
            },
            Shot {
                name: "radial_spin",
                engine: 9,
                pose: Pose {
                    load: 1.0,
                    heat: 0.6,
                    ..idle
                },
                motion: Motion {
                    at: Spin::default(),
                    sweep: Spin {
                        crank: 150.0,
                        turbo: 0.0,
                        prop: 150f32.to_radians(),
                        ..Spin::default()
                    },
                },
                yaw: 1.2,
                pitch: 0.3,
                zoom: 1.0,
            },
            Shot {
                name: "radial_boom_0.3",
                engine: 9,
                pose: Pose {
                    blown: Some(0.3),
                    heat: 0.8,
                    ..idle
                },
                motion: still(60.0),
                yaw: YAW,
                pitch: PITCH,
                zoom: 1.2,
            },
            Shot {
                name: "radial_boom_6",
                engine: 9,
                pose: Pose {
                    blown: Some(6.0),
                    heat: 0.3,
                    firing: false,
                    turning: false,
                    ..idle
                },
                motion: still(60.0),
                yaw: YAW,
                pitch: PITCH,
                zoom: 1.2,
            },
            Shot {
                name: "two_stroke",
                engine: 10,
                pose: idle,
                motion: still(60.0),
                yaw: YAW,
                pitch: PITCH,
                zoom: 1.0,
            },
            Shot {
                name: "moped",
                engine: 11,
                pose: idle,
                motion: rolling(40.0),
                yaw: 0.55,
                pitch: 0.28,
                zoom: 0.72,
            },
            Shot {
                name: "audi_v10",
                engine: 12,
                pose: idle,
                motion: rolling(120.0),
                yaw: YAW,
                pitch: PITCH,
                zoom: 0.72,
            },
            Shot {
                name: "audi_r8_body",
                engine: 12,
                pose: Pose {
                    show_body: true,
                    ..idle
                },
                motion: rolling(120.0),
                yaw: YAW,
                pitch: PITCH,
                zoom: 0.72,
            },
            Shot {
                name: "audi_r8_engine_only",
                engine: 12,
                pose: Pose {
                    show_tires: false,
                    show_transmission: false,
                    ..idle
                },
                motion: still(120.0),
                yaw: YAW,
                pitch: PITCH,
                zoom: 0.8,
            },
            Shot {
                name: "two_stroke_fire",
                engine: 10,
                pose: Pose {
                    load: 1.0,
                    heat: 0.9,
                    ..idle
                },
                motion: still(-80.0),
                yaw: 0.35,
                pitch: 0.2,
                zoom: 0.8,
            },
            Shot {
                name: "two_stroke_side",
                engine: 10,
                pose: Pose {
                    load: 1.0,
                    heat: 0.9,
                    ..idle
                },
                motion: still(20.0),
                yaw: 1.5,
                pitch: 0.1,
                zoom: 0.8,
            },
            Shot {
                name: "two_stroke_pops",
                engine: 10,
                pose: Pose {
                    firing: false,
                    load: 0.0,
                    heat: 0.6,
                    flames: [1.0, 0.0],
                    ..idle
                },
                motion: still(10.0),
                yaw: 2.6,
                pitch: 0.3,
                zoom: 1.0,
            },
            Shot {
                name: "pops_v8",
                engine: 5,
                pose: Pose {
                    firing: false,
                    load: 0.0,
                    heat: 0.6,
                    flames: [1.0, 0.6],
                    ..idle
                },
                motion: still(10.0),
                yaw: 2.6,
                pitch: 0.3,
                zoom: 1.0,
            },
            Shot {
                name: "pops_r4",
                engine: 1,
                pose: Pose {
                    firing: false,
                    load: 0.0,
                    heat: 0.6,
                    flames: [0.8, 0.0],
                    ..idle
                },
                motion: still(10.0),
                yaw: 2.6,
                pitch: 0.3,
                zoom: 1.0,
            },
            Shot {
                name: "pops_radial",
                engine: 9,
                pose: Pose {
                    firing: false,
                    load: 0.0,
                    heat: 0.6,
                    flames: [1.0, 0.0],
                    ..idle
                },
                motion: still(10.0),
                yaw: 2.6,
                pitch: 0.3,
                zoom: 1.0,
            },
            Shot {
                name: "boom_0.15",
                engine: 5,
                pose: Pose {
                    blown: Some(0.15),
                    heat: 0.8,
                    ..idle
                },
                motion: still(10.0),
                yaw: YAW,
                pitch: PITCH,
                zoom: 1.3,
            },
            Shot {
                name: "boom_0.6",
                engine: 5,
                pose: Pose {
                    blown: Some(0.6),
                    heat: 0.8,
                    ..idle
                },
                motion: still(10.0),
                yaw: YAW,
                pitch: PITCH,
                zoom: 1.6,
            },
            Shot {
                name: "boom_1.5",
                engine: 5,
                pose: Pose {
                    blown: Some(1.5),
                    heat: 0.6,
                    firing: false,
                    turning: false,
                    ..idle
                },
                motion: still(10.0),
                yaw: YAW,
                pitch: PITCH,
                zoom: 1.6,
            },
            Shot {
                name: "boom_r6_6",
                engine: 4,
                pose: Pose {
                    blown: Some(6.0),
                    heat: 0.3,
                    firing: false,
                    turning: false,
                    ..idle
                },
                motion: still(10.0),
                yaw: 1.9,
                pitch: 0.5,
                zoom: 1.6,
            },
            Shot {
                name: "boom_6",
                engine: 5,
                pose: Pose {
                    blown: Some(6.0),
                    heat: 0.3,
                    firing: false,
                    turning: false,
                    ..idle
                },
                motion: still(10.0),
                yaw: YAW,
                pitch: PITCH,
                zoom: 1.6,
            },
        ];
        for s in shots
            .iter()
            .filter(|s| only.as_deref().is_none_or(|o| s.name.starts_with(o)))
        {
            let mut view = View3d::new(&device, &queue, &specs[s.engine], s.engine);
            (view.yaw, view.pitch, view.zoom) = (s.yaw, s.pitch, s.zoom);
            let tex = view.draw(&s.pose, &s.motion, 1180, 460, [0x16, 0x1a, 0x22], 0.2);
            save(&device, &queue, &tex, &format!("{dir}/{}.png", s.name));
        }
    }
}
