// Engine parts: lit solids, see-through ghost shells and additive glow volumes.

struct Globals {
    view_proj: mat4x4<f32>,
    cam_pos: vec4<f32>,
    // Direction towards the key light.
    light: vec4<f32>,
    // Background colour (linear).
    bg: vec4<f32>,
    // xyz: centre of the engine's shadow on the ground, w: fade radius of the ground.
    ground: vec4<f32>,
    // xy: half extent of the shadow (X, Z).
    shadow: vec4<f32>,
};

@group(0) @binding(0) var<uniform> g: Globals;

struct VIn {
    @location(0) pos: vec3<f32>,
    @location(1) nrm: vec3<f32>,
    @location(2) m0: vec4<f32>,
    @location(3) m1: vec4<f32>,
    @location(4) m2: vec4<f32>,
    @location(5) m3: vec4<f32>,
    @location(6) n0: vec4<f32>,
    @location(7) n1: vec4<f32>,
    @location(8) n2: vec4<f32>,
    @location(9) color: vec4<f32>,
    @location(10) mat: vec4<f32>,
    @location(11) emit: vec4<f32>,
};

struct VOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) wpos: vec3<f32>,
    @location(1) nrm: vec3<f32>,
    @location(2) color: vec4<f32>,
    @location(3) mat: vec4<f32>,
    @location(4) emit: vec3<f32>,
};

@vertex
fn vs_main(v: VIn) -> VOut {
    let m = mat4x4<f32>(v.m0, v.m1, v.m2, v.m3);
    let nm = mat3x3<f32>(v.n0.xyz, v.n1.xyz, v.n2.xyz);
    let wp = m * vec4<f32>(v.pos, 1.0);
    var o: VOut;
    o.clip = g.view_proj * wp;
    o.wpos = wp.xyz;
    o.nrm = nm * v.nrm;
    o.color = v.color;
    o.mat = v.mat;
    o.emit = v.emit.xyz;
    return o;
}

// Studio environment: dark floor, soft sky and one bright softbox for reflections.
fn env(r: vec3<f32>) -> vec3<f32> {
    let sky = mix(vec3<f32>(0.02, 0.022, 0.028), vec3<f32>(0.20, 0.23, 0.30), smoothstep(-0.25, 0.9, r.y));
    let softbox = pow(max(dot(r, normalize(vec3<f32>(0.35, 0.85, 0.4))), 0.0), 30.0) * 2.5;
    let rim = pow(max(dot(r, normalize(vec3<f32>(-0.8, 0.3, -0.5))), 0.0), 12.0) * vec3<f32>(0.25, 0.35, 0.55);
    return sky + vec3<f32>(softbox) + rim;
}

fn lit(o: VOut, n: vec3<f32>) -> vec3<f32> {
    let v = normalize(g.cam_pos.xyz - o.wpos);
    let l = normalize(g.light.xyz);
    let h = normalize(l + v);
    let base = o.color.rgb;
    let metal = o.mat.x;
    let rough = o.mat.y;
    let ndl = max(dot(n, l), 0.0);
    let fill = max(dot(n, normalize(vec3<f32>(-0.7, 0.2, -0.6))), 0.0);
    let ambient = mix(vec3<f32>(0.03, 0.028, 0.026), vec3<f32>(0.09, 0.10, 0.13), n.y * 0.5 + 0.5);
    let key = vec3<f32>(1.0, 0.96, 0.9) * 2.2;
    let fill_c = vec3<f32>(0.3, 0.4, 0.6) * 0.6;
    let diffuse = base * (ambient + key * ndl + fill_c * fill) * (1.0 - 0.75 * metal);
    let shin = mix(200.0, 10.0, rough);
    let f0 = mix(vec3<f32>(0.04), base, metal);
    let nv = max(dot(n, v), 0.0);
    let fres = f0 + (vec3<f32>(1.0) - f0) * pow(1.0 - nv, 5.0);
    let spec = key * pow(max(dot(n, h), 0.0), shin) * (shin + 8.0) / 50.0 * fres * ndl;
    let refl = env(reflect(-v, n)) * fres * (1.0 - 0.7 * rough);
    return diffuse + spec + refl + o.emit;
}

fn ground(o: VOut) -> vec4<f32> {
    let rel = o.wpos.xz - g.ground.xz;
    // Grid of 5 cm, fading out with distance.
    let cell = o.wpos.xz / 0.05;
    let fw = max(fwidth(cell), vec2<f32>(1e-4));
    let gx = 1.0 - clamp((0.5 - abs(fract(cell.x) - 0.5)) / fw.x, 0.0, 1.0);
    let gz = 1.0 - clamp((0.5 - abs(fract(cell.y) - 0.5)) / fw.y, 0.0, 1.0);
    let grid = max(gx, gz) * (1.0 - smoothstep(0.3, 1.0, max(fw.x, fw.y)));
    let fade = exp(-dot(rel, rel) / (g.ground.w * g.ground.w));
    let s = length(rel / (g.shadow.xy * 1.15 + vec2<f32>(0.03)));
    let shadow = (1.0 - smoothstep(0.35, 1.5, s)) * 0.75;
    let line = g.bg.rgb * 1.6 + vec3<f32>(0.02, 0.024, 0.032);
    if (g.cam_pos.y < o.wpos.y) {
        // Seen from below the floor is only its grid lines.
        return vec4<f32>(line, grid * fade * 0.8);
    }
    // From above: a slightly lighter floor with the engine's soft shadow.
    let c = (g.bg.rgb * 1.6 + vec3<f32>(0.010, 0.012, 0.016) * grid * 2.0) * (1.0 - shadow);
    return vec4<f32>(c, fade);
}

@fragment
fn fs_solid(o: VOut, @builtin(front_facing) front: bool) -> @location(0) vec4<f32> {
    var n = normalize(o.nrm);
    if (!front) {
        n = -n;
    }
    return vec4<f32>(lit(o, n), 1.0);
}

@fragment
fn fs_ghost(o: VOut, @builtin(front_facing) front: bool) -> @location(0) vec4<f32> {
    if (o.mat.w > 0.5 && o.mat.w < 1.5) {
        // The floor is a thin disc: draw only the face towards the camera.
        if (!front) {
            discard;
        }
        return ground(o);
    }
    var n = normalize(o.nrm);
    if (!front) {
        n = -n;
    }
    let v = normalize(g.cam_pos.xyz - o.wpos);
    if (o.mat.w > 1.5) {
        // Smoke: dense in the middle, invisible at the silhouette.
        let core = pow(abs(dot(n, v)), 2.0);
        return vec4<f32>(o.color.rgb, o.color.a * core);
    }
    let edge = pow(1.0 - abs(dot(n, v)), 2.5);
    let c = lit(o, n) * 0.5 + o.color.rgb * 0.25 + vec3<f32>(0.25, 0.32, 0.45) * edge;
    let a = o.color.a * (1.0 + 2.5 * edge);
    return vec4<f32>(c, clamp(a, 0.0, 0.85));
}

@fragment
fn fs_glow(o: VOut) -> @location(0) vec4<f32> {
    let n = normalize(o.nrm);
    let v = normalize(g.cam_pos.xyz - o.wpos);
    let core = pow(abs(dot(n, v)), 1.3);
    let edge = o.mat.y;
    return vec4<f32>(o.color.rgb * o.mat.z * (edge + (1.0 - edge) * core), 0.0);
}
