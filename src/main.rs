mod audio;
mod dsp;
mod engines;
mod model3d;
mod render3d;
mod shared;
mod sim;
mod synth;
mod view3d;

use shared::Shared;
use slint::{GraphicsAPI, ModelRc, RenderingState, SharedString, Timer, TimerMode, VecModel};
use std::cell::{Cell, RefCell};
use std::collections::HashSet;
use std::rc::Rc;
use std::sync::Arc;
use std::sync::atomic::Ordering::Relaxed;
use std::time::{Duration, Instant};

slint::include_modules!();

const HINT_DURATION: Duration = Duration::from_millis(2500);
/// Simulation speed per slow-motion step of the UI.
const TIME_SCALES: [f32; 7] = [1.0, 0.5, 0.2, 0.1, 0.05, 0.02, 0.01];

/// German number format: thousands separated by '.', `decimals` places after ','.
fn de(v: f32, decimals: usize) -> String {
    let s = format!("{v:.decimals$}");
    let (int, frac) = s.split_once('.').map_or((s.as_str(), None), |(i, f)| (i, Some(f)));
    let mut out = String::new();
    for (i, ch) in int.chars().enumerate() {
        if i > 0 && (int.len() - i) % 3 == 0 {
            out.push('.');
        }
        out.push(ch);
    }
    if let Some(f) = frac {
        out.push(',');
        out.push_str(f);
    }
    out
}

fn show_engine(ui: &AppWindow, e: &engines::EngineSpec) {
    let kw = e.max_power_kw();
    ui.set_gauge_max_rpm(e.gauge_max_rpm());
    ui.set_redline_rpm(e.redline_rpm);
    ui.set_critical_rpm(e.critical_rpm());
    ui.set_gauge_max_speed(e.car.gauge_kmh);
    ui.set_speed_label_step(if e.car.gauge_kmh > 280.0 { 40.0 } else { 20.0 });
    ui.set_has_turbo(e.turbo.is_some());
    ui.set_info_layout(e.layout.into());
    ui.set_info_disp(format!("{} l", de(e.displacement_l, 1)).into());
    ui.set_info_power(format!("{} PS · {} kW", de(kw * 1.36, 0), de(kw, 0)).into());
    ui.set_info_torque(format!("{} Nm", de(e.max_torque(), 0)).into());
    ui.set_info_redline(format!("{} U/min", de(e.redline_rpm, 0)).into());
    ui.set_info_charge(match &e.turbo {
        Some(t) => format!("Turbo · {} bar", de(t.max_bar, 1)).into(),
        None => "Sauger".into(),
    });
    ui.set_info_car(format!("{} · {} kg · {}-Gang", e.car.name, de(e.car.mass, 0), e.car.gears.len()).into());
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let specs = Rc::new(engines::all());
    let shared = Arc::new(Shared::new());

    // The engine view renders with wgpu on Slint's own device; without it, a placeholder shows.
    let wgpu_ready = slint::BackendSelector::new().require_wgpu_30(slint::wgpu_30::WGPUConfiguration::default()).select();
    if let Err(err) = &wgpu_ready {
        eprintln!("3D-Ansicht nicht verfügbar: {err}");
    }

    let ui = AppWindow::new()?;
    let entries: Vec<EngineEntry> = specs
        .iter()
        .map(|e| EngineEntry {
            name: e.name.into(),
            sub: format!("{} · {} PS", e.car.name, de(e.max_power_kw() * 1.36, 0)).into(),
        })
        .collect();
    ui.set_engines(ModelRc::new(VecModel::from(entries)));
    ui.set_volume(0.7);
    show_engine(&ui, &specs[0]);

    let _stream = match audio::start(shared.clone()) {
        Ok(stream) => Some(stream),
        Err(err) => {
            eprintln!("Audio nicht verfügbar: {err}");
            ui.set_audio_error(format!("Kein Ton: {err}").into());
            audio::run_silent(shared.clone());
            None
        }
    };

    ui.on_engine_picked({
        let ui = ui.as_weak();
        let specs = specs.clone();
        let shared = shared.clone();
        move |i| {
            shared.engine.store(i as usize, Relaxed);
            if let Some(ui) = ui.upgrade() {
                show_engine(&ui, &specs[i as usize]);
            }
        }
    });

    ui.on_volume_changed({
        let shared = shared.clone();
        move |v| shared.volume.store(v)
    });

    // Keys held down repeat their press event; only the first press counts for one-shot actions.
    let held = Rc::new(RefCell::new(HashSet::<SharedString>::new()));
    ui.on_control({
        let shared = shared.clone();
        let held = held.clone();
        move |name, pressed| {
            let fresh = if pressed {
                held.borrow_mut().insert(name.clone())
            } else {
                held.borrow_mut().remove(&name);
                false
            };
            match name.as_str() {
                "gas" => shared.gas.store(pressed, Relaxed),
                "clutch" => shared.clutch.store(pressed, Relaxed),
                "brake" => shared.brake.store(pressed, Relaxed),
                "up" if fresh => {
                    shared.shift.fetch_add(1, Relaxed);
                }
                "down" if fresh => {
                    shared.shift.fetch_sub(1, Relaxed);
                }
                "ignition" if fresh => shared.ignition.store(true, Relaxed),
                "repair" if fresh => shared.repair.store(true, Relaxed),
                _ => {}
            }
        }
    });

    ui.on_options_changed({
        let ui = ui.as_weak();
        let shared = shared.clone();
        move || {
            let Some(ui) = ui.upgrade() else { return };
            shared.pops_on.store(ui.get_pops_enabled(), Relaxed);
            shared.limiter_on.store(ui.get_limiter_enabled(), Relaxed);
            shared.turbo_sound.store(ui.get_turbo_sound(), Relaxed);
        }
    });

    ui.on_time_changed({
        let ui = ui.as_weak();
        let shared = shared.clone();
        move || {
            let Some(ui) = ui.upgrade() else { return };
            let step = (ui.get_time_step().max(0) as usize).min(TIME_SCALES.len() - 1);
            shared.time_scale.store(TIME_SCALES[step]);
        }
    });

    ui.on_repair({
        let shared = shared.clone();
        move || shared.repair.store(true, Relaxed)
    });

    ui.on_release_all({
        let shared = shared.clone();
        move || {
            held.borrow_mut().clear();
            shared.gas.store(false, Relaxed);
            shared.clutch.store(false, Relaxed);
            shared.brake.store(false, Relaxed);
        }
    });

    let view3d = Rc::new(RefCell::new(None::<view3d::View3d>));
    let notifier = ui.window().set_rendering_notifier({
        let ui = ui.as_weak();
        let shared = shared.clone();
        let specs = specs.clone();
        let view3d = view3d.clone();
        move |state, api| {
            let Some(ui) = ui.upgrade() else { return };
            match (state, api) {
                (RenderingState::RenderingSetup, GraphicsAPI::WGPU30 { device, queue, .. }) => {
                    let idx = shared.engine.load(Relaxed).min(specs.len() - 1);
                    *view3d.borrow_mut() = Some(view3d::View3d::new(device, queue, &specs[idx], idx));
                    ui.set_has_3d(true);
                }
                (RenderingState::BeforeRendering, _) if ui.get_view() == 1 => {
                    let mut view = view3d.borrow_mut();
                    let Some(view) = view.as_mut() else { return };
                    let sf = ui.window().scale_factor();
                    let (w, h) = (ui.get_scene_width() * sf, ui.get_scene_height() * sf);
                    if w < 1.0 || h < 1.0 {
                        return;
                    }
                    let bg = ui.get_scene_bg();
                    let hud = (104.0 * sf / h).min(0.5);
                    let tex = view.frame(&shared, &specs, w.round() as u32, h.round() as u32, [bg.red(), bg.green(), bg.blue()], hud);
                    match slint::Image::try_from(tex) {
                        Ok(img) => ui.set_scene(img),
                        Err(err) => eprintln!("3D-Bild nicht übernommen: {err}"),
                    }
                    ui.window().request_redraw();
                }
                (RenderingState::RenderingTeardown, _) => {
                    *view3d.borrow_mut() = None;
                    ui.set_has_3d(false);
                }
                _ => {}
            }
        }
    });
    if let Err(err) = notifier {
        eprintln!("3D-Ansicht nicht verfügbar: {err}");
    }

    ui.on_orbit({
        let view3d = view3d.clone();
        move |dx, dy| {
            if let Some(v) = view3d.borrow_mut().as_mut() {
                v.orbit(dx, dy);
            }
        }
    });
    ui.on_zoom({
        let view3d = view3d.clone();
        move |d| {
            if let Some(v) = view3d.borrow_mut().as_mut() {
                v.zoom(d);
            }
        }
    });
    ui.on_reset_view({
        let view3d = view3d.clone();
        move || {
            if let Some(v) = view3d.borrow_mut().as_mut() {
                v.reset();
            }
        }
    });

    let timer = Timer::default();
    let last_hint = Cell::new(0u32);
    let hint_since = Cell::new(None::<Instant>);
    let started = Instant::now();
    timer.start(TimerMode::Repeated, Duration::from_millis(16), {
        let ui = ui.as_weak();
        let shared = shared.clone();
        let specs = specs.clone();
        move || {
            let Some(ui) = ui.upgrade() else { return };
            let spec = &specs[shared.engine.load(Relaxed).min(specs.len() - 1)];
            ui.set_rpm(shared.rpm.load());
            ui.set_speed(shared.kmh.load());
            ui.set_throttle(shared.throttle_pos.load());
            ui.set_clutch(shared.clutch_pos.load());
            ui.set_brake(shared.brake_pos.load());
            let gear = shared.gear.load(Relaxed);
            ui.set_gear(if gear == 0 { "N".into() } else { gear.to_string().into() });
            let state = shared.state.load(Relaxed);
            ui.set_engine_state(state);
            ui.set_boom_t(shared.blown_time.load());
            ui.set_clock(shared.sim_time.load());
            let boost = shared.boost.load();
            ui.set_boost(boost);
            if let Some(t) = &spec.turbo {
                ui.set_boost_text(format!("{} bar", de(boost * t.max_bar, 1)).into());
            }
            let blink = shared.limiter.load(Relaxed) && started.elapsed().as_millis() / 70 % 2 == 0;
            ui.set_limiter_blink(blink);

            let seq = shared.hint_seq.load(Relaxed);
            if seq != last_hint.get() {
                last_hint.set(seq);
                hint_since.set(Some(Instant::now()));
                let text = match shared.hint_code.load(Relaxed) {
                    1 => "Kupplung treten (Shift), um zu schalten",
                    2 => "Motor abgewürgt · E zum Starten",
                    3 => "Zum Starten Kupplung treten oder Leerlauf einlegen",
                    4 => "Motorschaden · R für einen neuen Motor",
                    _ => "",
                };
                ui.set_hint(text.into());
            } else if hint_since.get().is_some_and(|t| t.elapsed() > HINT_DURATION) {
                hint_since.set(None);
                ui.set_hint("".into());
            }
        }
    });

    ui.run()?;
    Ok(())
}
