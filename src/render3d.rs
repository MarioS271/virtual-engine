//! Offscreen wgpu renderer for the engine model. Slint shows the finished frame as an image.
//!
//! Every frame is the average of several sub-frames spread over the time the virtual camera
//! shutter is open. Fast parts blur like on film instead of strobing, and a sub-pixel jitter
//! between the sub-frames smooths the edges of everything else.

use crate::model3d::{KIND_GROUND, Mesh, Part, Pass};
use bytemuck::{Pod, Zeroable};
use glam::{Mat3, Mat4, Vec2, Vec3};
use slint::wgpu_30::wgpu;
use std::num::NonZeroU64;
use wgpu::util::DeviceExt;

const HDR: wgpu::TextureFormat = wgpu::TextureFormat::Rgba16Float;
const DEPTH: wgpu::TextureFormat = wgpu::TextureFormat::Depth32Float;
const OUT: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8Unorm;
const SLOT: u64 = 256;

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct Instance {
    model: [[f32; 4]; 4],
    normal: [[f32; 4]; 3],
    color: [f32; 4],
    mat: [f32; 4],
    emit: [f32; 4],
}

impl Instance {
    fn new(p: &Part) -> Self {
        let n = Mat3::from_mat4(p.xf).inverse().transpose();
        Self {
            model: p.xf.to_cols_array_2d(),
            normal: [n.x_axis.extend(0.0).into(), n.y_axis.extend(0.0).into(), n.z_axis.extend(0.0).into()],
            color: p.color.into(),
            mat: p.mat.into(),
            emit: p.emit.extend(0.0).into(),
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct Globals {
    view_proj: [[f32; 4]; 4],
    cam_pos: [f32; 4],
    light: [f32; 4],
    bg: [f32; 4],
    ground: [f32; 4],
    shadow: [f32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct Vertex {
    pos: [f32; 3],
    nrm: [f32; 3],
}

pub struct Camera {
    pub eye: Vec3,
    pub target: Vec3,
    pub fov_y: f32,
    /// Moves the picture up by this fraction of the view height (room for the HUD below).
    pub shift_y: f32,
}

pub struct Ground {
    pub center: Vec3,
    pub shadow: Vec2,
    pub fade: f32,
}

struct GpuMesh {
    vb: wgpu::Buffer,
    ib: wgpu::Buffer,
    count: u32,
}

struct Draw {
    mesh: Mesh,
    first: u32,
    count: u32,
}

#[derive(Default)]
struct Batch {
    solid: Vec<Draw>,
    ghost: Vec<Draw>,
    glow: Vec<Draw>,
}

struct Targets {
    size: (u32, u32),
    hdr_view: wgpu::TextureView,
    depth_view: wgpu::TextureView,
    accum_view: wgpu::TextureView,
    hdr_src: wgpu::BindGroup,
    accum_src: wgpu::BindGroup,
    out: [wgpu::Texture; 2],
}

pub struct Renderer {
    device: wgpu::Device,
    queue: wgpu::Queue,
    meshes: [GpuMesh; 4],
    solid: wgpu::RenderPipeline,
    ghost: wgpu::RenderPipeline,
    glow: wgpu::RenderPipeline,
    accum: wgpu::RenderPipeline,
    finish: wgpu::RenderPipeline,
    globals_layout: wgpu::BindGroupLayout,
    globals_buf: wgpu::Buffer,
    globals_slots: u64,
    globals_bg: wgpu::BindGroup,
    tex_layout: wgpu::BindGroupLayout,
    inst_buf: wgpu::Buffer,
    inst_cap: u64,
    targets: Option<Targets>,
    flip: usize,
    frame: u32,
}

fn cube() -> (Vec<Vertex>, Vec<u32>) {
    let mut v = Vec::new();
    let mut i = Vec::new();
    for axis in 0..3 {
        for sign in [-1.0f32, 1.0] {
            let mut n = [0.0; 3];
            n[axis] = sign;
            let (u, w) = ((axis + 1) % 3, (axis + 2) % 3);
            let base = v.len() as u32;
            for (a, b) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
                let mut p = [0.0; 3];
                p[axis] = 0.5 * sign;
                p[u] = 0.5 * a;
                p[w] = 0.5 * b;
                v.push(Vertex { pos: p, nrm: n });
            }
            if sign > 0.0 {
                i.extend([base, base + 1, base + 2, base, base + 2, base + 3]);
            } else {
                i.extend([base, base + 2, base + 1, base, base + 3, base + 2]);
            }
        }
    }
    (v, i)
}

fn cylinder(seg: u32) -> (Vec<Vertex>, Vec<u32>) {
    let mut v = Vec::new();
    let mut i = Vec::new();
    for k in 0..=seg {
        let a = k as f32 / seg as f32 * std::f32::consts::TAU;
        let (s, c) = a.sin_cos();
        v.push(Vertex { pos: [0.5 * c, -0.5, 0.5 * s], nrm: [c, 0.0, s] });
        v.push(Vertex { pos: [0.5 * c, 0.5, 0.5 * s], nrm: [c, 0.0, s] });
    }
    for k in 0..seg {
        let b = 2 * k;
        i.extend([b, b + 1, b + 3, b, b + 3, b + 2]);
    }
    for (y, ny) in [(-0.5f32, -1.0f32), (0.5, 1.0)] {
        let centre = v.len() as u32;
        v.push(Vertex { pos: [0.0, y, 0.0], nrm: [0.0, ny, 0.0] });
        for k in 0..=seg {
            let a = k as f32 / seg as f32 * std::f32::consts::TAU;
            let (s, c) = a.sin_cos();
            v.push(Vertex { pos: [0.5 * c, y, 0.5 * s], nrm: [0.0, ny, 0.0] });
        }
        for k in 0..seg {
            let (a, b) = (centre + 1 + k, centre + 2 + k);
            if ny > 0.0 { i.extend([centre, b, a]) } else { i.extend([centre, a, b]) }
        }
    }
    (v, i)
}

fn sphere(rings: u32, seg: u32) -> (Vec<Vertex>, Vec<u32>) {
    let mut v = Vec::new();
    let mut i = Vec::new();
    for r in 0..=rings {
        let phi = r as f32 / rings as f32 * std::f32::consts::PI;
        for k in 0..=seg {
            let th = k as f32 / seg as f32 * std::f32::consts::TAU;
            let n = [phi.sin() * th.cos(), phi.cos(), phi.sin() * th.sin()];
            v.push(Vertex { pos: [0.5 * n[0], 0.5 * n[1], 0.5 * n[2]], nrm: n });
        }
    }
    let w = seg + 1;
    for r in 0..rings {
        for k in 0..seg {
            let a = r * w + k;
            i.extend([a, a + 1, a + w, a + 1, a + w + 1, a + w]);
        }
    }
    (v, i)
}

fn triangle(v: &mut Vec<Vertex>, i: &mut Vec<u32>, a: Vec3, mut b: Vec3, mut c: Vec3, outward: Vec3) {
    let mut normal = (b - a).cross(c - a);
    if normal.dot(outward) < 0.0 {
        std::mem::swap(&mut b, &mut c);
        normal = -normal;
    }
    let base = v.len() as u32;
    for point in [a, b, c] {
        v.push(Vertex { pos: point.to_array(), nrm: normal.normalize_or_zero().to_array() });
    }
    i.extend([base, base + 1, base + 2]);
}

fn car_body() -> (Vec<Vertex>, Vec<u32>) {
    let sections = [
        (-0.50, 0.24, -0.32, -0.10),
        (-0.42, 0.42, -0.48, 0.30),
        (-0.20, 0.48, -0.50, 0.42),
        (0.12, 0.47, -0.50, 0.36),
        (0.40, 0.36, -0.42, 0.20),
        (0.50, 0.20, -0.22, -0.02),
    ];
    let profile = |width: f32, bottom: f32, top: f32| [
        Vec2::new(-width, bottom),
        Vec2::new(-width, bottom * 0.55 + top * 0.45),
        Vec2::new(-width * 0.65, top),
        Vec2::new(width * 0.65, top),
        Vec2::new(width, bottom * 0.55 + top * 0.45),
        Vec2::new(width, bottom),
    ];
    let mut v = Vec::new();
    let mut i = Vec::new();
    for pair in sections.windows(2) {
        let (z0, w0, b0, t0) = pair[0];
        let (z1, w1, b1, t1) = pair[1];
        let p0 = profile(w0, b0, t0);
        let p1 = profile(w1, b1, t1);
        for edge in 0..p0.len() {
            let next = (edge + 1) % p0.len();
            let a = Vec3::new(p0[edge].x, p0[edge].y, z0);
            let b = Vec3::new(p0[next].x, p0[next].y, z0);
            let c = Vec3::new(p1[next].x, p1[next].y, z1);
            let d = Vec3::new(p1[edge].x, p1[edge].y, z1);
            let outward = (a + b + c + d) * 0.25;
            triangle(&mut v, &mut i, a, b, c, Vec3::new(outward.x, outward.y, 0.0));
            triangle(&mut v, &mut i, a, c, d, Vec3::new(outward.x, outward.y, 0.0));
        }
    }
    for (section, sign) in [(sections[0], -1.0), (sections[5], 1.0)] {
        let (z, width, bottom, top) = section;
        let ring = profile(width, bottom, top).map(|p| Vec3::new(p.x, p.y, z));
        let center = ring.iter().copied().sum::<Vec3>() / ring.len() as f32;
        for edge in 0..ring.len() {
            triangle(&mut v, &mut i, center, ring[edge], ring[(edge + 1) % ring.len()], Vec3::Z * sign);
        }
    }
    (v, i)
}

/// Halton low-discrepancy sequence, for the sub-pixel jitter.
fn halton(mut i: u32, base: u32) -> f32 {
    let (mut f, mut r) = (1.0, 0.0);
    while i > 0 {
        f /= base as f32;
        r += f * (i % base) as f32;
        i /= base;
    }
    r
}

impl Renderer {
    pub fn new(device: &wgpu::Device, queue: &wgpu::Queue) -> Self {
        let upload = |(v, i): (Vec<Vertex>, Vec<u32>)| GpuMesh {
            vb: device.create_buffer_init(&wgpu::util::BufferInitDescriptor { label: None, contents: bytemuck::cast_slice(&v), usage: wgpu::BufferUsages::VERTEX }),
            ib: device.create_buffer_init(&wgpu::util::BufferInitDescriptor { label: None, contents: bytemuck::cast_slice(&i), usage: wgpu::BufferUsages::INDEX }),
            count: i.len() as u32,
        };
        let meshes = [upload(cube()), upload(cylinder(40)), upload(sphere(16, 28)), upload(car_body())];

        let globals_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("globals"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: true,
                    min_binding_size: NonZeroU64::new(size_of::<Globals>() as u64),
                },
                count: None,
            }],
        });
        let tex_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("source"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Texture {
                    sample_type: wgpu::TextureSampleType::Float { filterable: false },
                    view_dimension: wgpu::TextureViewDimension::D2,
                    multisampled: false,
                },
                count: None,
            }],
        });

        let scene = device.create_shader_module(wgpu::ShaderModuleDescriptor { label: Some("scene"), source: wgpu::ShaderSource::Wgsl(include_str!("scene.wgsl").into()) });
        let post = device.create_shader_module(wgpu::ShaderModuleDescriptor { label: Some("post"), source: wgpu::ShaderSource::Wgsl(include_str!("post.wgsl").into()) });
        let scene_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor { label: None, bind_group_layouts: &[Some(&globals_layout)], immediate_size: 0 });
        let post_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor { label: None, bind_group_layouts: &[Some(&tex_layout)], immediate_size: 0 });

        let vert_attrs = wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x3];
        let inst_attrs = wgpu::vertex_attr_array![
            2 => Float32x4, 3 => Float32x4, 4 => Float32x4, 5 => Float32x4,
            6 => Float32x4, 7 => Float32x4, 8 => Float32x4,
            9 => Float32x4, 10 => Float32x4, 11 => Float32x4
        ];
        let buffers = [
            Some(wgpu::VertexBufferLayout { array_stride: size_of::<Vertex>() as u64, step_mode: wgpu::VertexStepMode::Vertex, attributes: &vert_attrs }),
            Some(wgpu::VertexBufferLayout { array_stride: size_of::<Instance>() as u64, step_mode: wgpu::VertexStepMode::Instance, attributes: &inst_attrs }),
        ];
        let scene_pipe = |label: &str, fs: &str, blend: Option<wgpu::BlendState>, depth_write: bool, cull: Option<wgpu::Face>| {
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some(label),
                layout: Some(&scene_layout),
                vertex: wgpu::VertexState { module: &scene, entry_point: Some("vs_main"), compilation_options: Default::default(), buffers: &buffers },
                primitive: wgpu::PrimitiveState { cull_mode: cull, ..Default::default() },
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: DEPTH,
                    depth_write_enabled: Some(depth_write),
                    depth_compare: Some(wgpu::CompareFunction::Less),
                    stencil: Default::default(),
                    bias: Default::default(),
                }),
                multisample: Default::default(),
                fragment: Some(wgpu::FragmentState {
                    module: &scene,
                    entry_point: Some(fs),
                    compilation_options: Default::default(),
                    targets: &[Some(wgpu::ColorTargetState { format: HDR, blend, write_mask: wgpu::ColorWrites::ALL })],
                }),
                multiview_mask: None,
                cache: None,
            })
        };
        let additive = wgpu::BlendComponent { src_factor: wgpu::BlendFactor::One, dst_factor: wgpu::BlendFactor::One, operation: wgpu::BlendOperation::Add };
        let solid = scene_pipe("solid", "fs_solid", None, true, Some(wgpu::Face::Back));
        let ghost = scene_pipe("ghost", "fs_ghost", Some(wgpu::BlendState::ALPHA_BLENDING), false, None);
        let glow = scene_pipe("glow", "fs_glow", Some(wgpu::BlendState { color: additive, alpha: additive }), false, Some(wgpu::Face::Back));

        let post_pipe = |label: &str, fs: &str, format: wgpu::TextureFormat, blend: Option<wgpu::BlendState>| {
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some(label),
                layout: Some(&post_layout),
                vertex: wgpu::VertexState { module: &post, entry_point: Some("vs_full"), compilation_options: Default::default(), buffers: &[] },
                primitive: Default::default(),
                depth_stencil: None,
                multisample: Default::default(),
                fragment: Some(wgpu::FragmentState {
                    module: &post,
                    entry_point: Some(fs),
                    compilation_options: Default::default(),
                    targets: &[Some(wgpu::ColorTargetState { format, blend, write_mask: wgpu::ColorWrites::ALL })],
                }),
                multiview_mask: None,
                cache: None,
            })
        };
        let weighted = wgpu::BlendComponent { src_factor: wgpu::BlendFactor::Constant, dst_factor: wgpu::BlendFactor::One, operation: wgpu::BlendOperation::Add };
        let accum = post_pipe("accumulate", "fs_copy", HDR, Some(wgpu::BlendState { color: weighted, alpha: weighted }));
        let finish = post_pipe("finish", "fs_final", OUT, None);

        let (globals_buf, globals_bg) = Self::make_globals(device, &globals_layout, 8);
        let inst_cap = 4096;
        let inst_buf = Self::make_instances(device, inst_cap);
        Self {
            device: device.clone(),
            queue: queue.clone(),
            meshes,
            solid,
            ghost,
            glow,
            accum,
            finish,
            globals_layout,
            globals_buf,
            globals_slots: 8,
            globals_bg,
            tex_layout,
            inst_buf,
            inst_cap,
            targets: None,
            flip: 0,
            frame: 0,
        }
    }

    fn make_globals(device: &wgpu::Device, layout: &wgpu::BindGroupLayout, slots: u64) -> (wgpu::Buffer, wgpu::BindGroup) {
        let buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("globals"),
            size: slots * SLOT,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: None,
            layout,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding { buffer: &buf, offset: 0, size: NonZeroU64::new(size_of::<Globals>() as u64) }),
            }],
        });
        (buf, bg)
    }

    fn make_instances(device: &wgpu::Device, cap: u64) -> wgpu::Buffer {
        device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("instances"),
            size: cap * size_of::<Instance>() as u64,
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        })
    }

    fn targets(&mut self, w: u32, h: u32) -> &Targets {
        if self.targets.as_ref().is_none_or(|t| t.size != (w, h)) {
            let tex = |label: &str, format, usage| {
                self.device.create_texture(&wgpu::TextureDescriptor {
                    label: Some(label),
                    size: wgpu::Extent3d { width: w, height: h, depth_or_array_layers: 1 },
                    mip_level_count: 1,
                    sample_count: 1,
                    dimension: wgpu::TextureDimension::D2,
                    format,
                    usage,
                    view_formats: &[],
                })
            };
            let rw = wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING;
            let hdr = tex("hdr", HDR, rw);
            let accum = tex("accum", HDR, rw);
            let depth = tex("depth", DEPTH, wgpu::TextureUsages::RENDER_ATTACHMENT);
            let hdr_view = hdr.create_view(&Default::default());
            let accum_view = accum.create_view(&Default::default());
            let src = |view: &wgpu::TextureView| {
                self.device.create_bind_group(&wgpu::BindGroupDescriptor {
                    label: None,
                    layout: &self.tex_layout,
                    entries: &[wgpu::BindGroupEntry { binding: 0, resource: wgpu::BindingResource::TextureView(view) }],
                })
            };
            self.targets = Some(Targets {
                size: (w, h),
                hdr_src: src(&hdr_view),
                accum_src: src(&accum_view),
                hdr_view,
                accum_view,
                depth_view: depth.create_view(&Default::default()),
                out: [tex("out a", OUT, rw | wgpu::TextureUsages::COPY_SRC), tex("out b", OUT, rw | wgpu::TextureUsages::COPY_SRC)],
            });
        }
        self.targets.as_ref().unwrap()
    }

    /// Appends the parts as instances, grouped into draw calls. Ghost parts are drawn back to
    /// front, so they stay in that order.
    fn batch(parts: &[Part], eye: Vec3, inst: &mut Vec<Instance>) -> Batch {
        let mut out = Batch::default();
        let mut push = |list: &mut Vec<Draw>, sel: &mut dyn Iterator<Item = &Part>| {
            for p in sel {
                let first = inst.len() as u32;
                inst.push(Instance::new(p));
                match list.last_mut() {
                    Some(d) if d.mesh == p.mesh && d.first + d.count == first => d.count += 1,
                    _ => list.push(Draw { mesh: p.mesh, first, count: 1 }),
                }
            }
        };
        let mut solid: Vec<&Part> = parts.iter().filter(|p| p.pass == Pass::Opaque).collect();
        solid.sort_by_key(|p| p.mesh);
        push(&mut out.solid, &mut solid.into_iter());
        let mut ghost: Vec<&Part> = parts.iter().filter(|p| p.pass == Pass::Ghost).collect();
        // The floor lies behind everything else, so it comes first.
        ghost.sort_by(|a, b| {
            let ground = |p: &Part| p.mat.w == KIND_GROUND;
            let da = a.xf.w_axis.truncate().distance_squared(eye);
            let db = b.xf.w_axis.truncate().distance_squared(eye);
            ground(b).cmp(&ground(a)).then(db.total_cmp(&da))
        });
        push(&mut out.ghost, &mut ghost.into_iter());
        let mut glow: Vec<&Part> = parts.iter().filter(|p| p.pass == Pass::Glow).collect();
        glow.sort_by_key(|p| p.mesh);
        push(&mut out.glow, &mut glow.into_iter());
        out
    }

    /// Renders one frame: `fixed` parts are the same in every sub-frame, `moving` holds the
    /// moving parts of each sub-frame, in time order.
    pub fn render(&mut self, w: u32, h: u32, bg: Vec3, cam: &Camera, ground: &Ground, fixed: &[Part], moving: &[Vec<Part>]) -> wgpu::Texture {
        let (w, h) = (w.clamp(16, 4096), h.clamp(16, 4096));
        let subs = moving.len().max(1);

        let view = glam::camera::rh::view::look_at_mat4(cam.eye, cam.target, Vec3::Y);
        let dist = cam.eye.distance(cam.target);
        let proj = glam::camera::rh::proj::directx::perspective(cam.fov_y, w as f32 / h as f32, (dist * 0.02).max(0.01), dist * 20.0);
        let mut globals = vec![0u8; subs * SLOT as usize];
        for k in 0..subs {
            self.frame = self.frame.wrapping_add(1);
            let i = self.frame % 64 + 1;
            let jitter = Vec2::new(halton(i, 2) - 0.5, halton(i, 3) - 0.5) * 2.0 / Vec2::new(w as f32, h as f32);
            let shift = Mat4::from_translation(Vec3::new(jitter.x, jitter.y + 2.0 * cam.shift_y, 0.0));
            let g = Globals {
                view_proj: (shift * proj * view).to_cols_array_2d(),
                cam_pos: cam.eye.extend(1.0).into(),
                light: Vec3::new(0.45, 0.85, 0.55).normalize().extend(0.0).into(),
                bg: bg.extend(1.0).into(),
                ground: ground.center.extend(ground.fade).into(),
                shadow: [ground.shadow.x, ground.shadow.y, 0.0, 0.0],
            };
            let at = k * SLOT as usize;
            globals[at..at + size_of::<Globals>()].copy_from_slice(bytemuck::bytes_of(&g));
        }
        if subs as u64 > self.globals_slots {
            self.globals_slots = (subs as u64).next_power_of_two();
            (self.globals_buf, self.globals_bg) = Self::make_globals(&self.device, &self.globals_layout, self.globals_slots);
        }
        self.queue.write_buffer(&self.globals_buf, 0, &globals);

        let mut inst = Vec::new();
        let fixed_batch = Self::batch(fixed, cam.eye, &mut inst);
        let moving_batches: Vec<Batch> = moving.iter().map(|m| Self::batch(m, cam.eye, &mut inst)).collect();
        if inst.len() as u64 > self.inst_cap {
            self.inst_cap = (inst.len() as u64).next_power_of_two();
            self.inst_buf = Self::make_instances(&self.device, self.inst_cap);
        }
        self.queue.write_buffer(&self.inst_buf, 0, bytemuck::cast_slice(&inst));

        self.targets(w, h);
        let t = self.targets.as_ref().unwrap();
        let mut enc = self.device.create_command_encoder(&Default::default());
        let empty = Batch::default();
        for k in 0..subs {
            {
                let mut pass = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                    label: Some("scene"),
                    color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                        view: &t.hdr_view,
                        depth_slice: None,
                        resolve_target: None,
                        ops: wgpu::Operations {
                            load: wgpu::LoadOp::Clear(wgpu::Color { r: bg.x as f64, g: bg.y as f64, b: bg.z as f64, a: 1.0 }),
                            store: wgpu::StoreOp::Store,
                        },
                    })],
                    depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                        view: &t.depth_view,
                        depth_ops: Some(wgpu::Operations { load: wgpu::LoadOp::Clear(1.0), store: wgpu::StoreOp::Discard }),
                        stencil_ops: None,
                    }),
                    timestamp_writes: None,
                    occlusion_query_set: None,
                    multiview_mask: None,
                });
                pass.set_bind_group(0, &self.globals_bg, &[(k as u64 * SLOT) as u32]);
                pass.set_vertex_buffer(1, self.inst_buf.slice(..));
                let mov = moving_batches.get(k).unwrap_or(&empty);
                for (pipe, lists) in [
                    (&self.solid, [&fixed_batch.solid, &mov.solid]),
                    (&self.ghost, [&fixed_batch.ghost, &mov.ghost]),
                    (&self.glow, [&fixed_batch.glow, &mov.glow]),
                ] {
                    pass.set_pipeline(pipe);
                    for d in lists.into_iter().flatten() {
                        let m = &self.meshes[d.mesh as usize];
                        pass.set_vertex_buffer(0, m.vb.slice(..));
                        pass.set_index_buffer(m.ib.slice(..), wgpu::IndexFormat::Uint32);
                        pass.draw_indexed(0..m.count, 0, d.first..d.first + d.count);
                    }
                }
            }
            let mut pass = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("accumulate"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &t.accum_view,
                    depth_slice: None,
                    resolve_target: None,
                    ops: wgpu::Operations {
                        load: if k == 0 { wgpu::LoadOp::Clear(wgpu::Color::TRANSPARENT) } else { wgpu::LoadOp::Load },
                        store: wgpu::StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: None,
                timestamp_writes: None,
                occlusion_query_set: None,
                multiview_mask: None,
            });
            let wgt = 1.0 / subs as f64;
            pass.set_blend_constant(wgpu::Color { r: wgt, g: wgt, b: wgt, a: wgt });
            pass.set_pipeline(&self.accum);
            pass.set_bind_group(0, &t.hdr_src, &[]);
            pass.draw(0..3, 0..1);
        }
        let out = t.out[self.flip].clone();
        {
            let view = out.create_view(&Default::default());
            let mut pass = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("finish"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &view,
                    depth_slice: None,
                    resolve_target: None,
                    ops: wgpu::Operations { load: wgpu::LoadOp::Clear(wgpu::Color::BLACK), store: wgpu::StoreOp::Store },
                })],
                depth_stencil_attachment: None,
                timestamp_writes: None,
                occlusion_query_set: None,
                multiview_mask: None,
            });
            pass.set_pipeline(&self.finish);
            pass.set_bind_group(0, &t.accum_src, &[]);
            pass.draw(0..3, 0..1);
        }
        self.queue.submit([enc.finish()]);
        self.flip ^= 1;
        out
    }
}
