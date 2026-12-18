mod audio;
mod dsp;
mod engines;
mod gamepad;
mod i18n;
mod load;
mod model3d;
mod render3d;
mod shared;
mod sim;
mod synth;
mod view3d;

use gamepad::{Gamepads, PadAction, Pedals, StickRepeat};
use i18n::Lang;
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
/// What full stick travel does to the camera, per second, in pixels of a mouse drag or scroll.
const PAD_ORBIT_SPEED: f32 = 420.0;
const PAD_ZOOM_SPEED: f32 = 700.0;
/// Simulation speed per slow-motion step of the UI.
const TIME_SCALES: [f32; 7] = [1.0, 0.5, 0.2, 0.1, 0.05, 0.02, 0.01];


fn strings(items: &[&str]) -> ModelRc<SharedString> {
    ModelRc::new(VecModel::from(items.iter().map(|&s| s.into()).collect::<Vec<SharedString>>()))
}

/// Every fixed text of the UI in `lang`.
fn ui_text(lang: Lang) -> UiText {
    let t = |de, en| SharedString::from(lang.pick(de, en));
    let slow: Vec<String> = TIME_SCALES
        .iter()
        .map(|&s| if s == 1.0 { lang.pick("Echtzeit", "Real time").to_string() } else { format!("{} 1/{}", lang.pick("Zeitlupe", "Slow motion"), (1.0 / s).round()) })
        .collect();
    UiText {
        state_off: t("Aus", "Off"),
        state_starting: t("Startet …", "Starting …"),
        state_running: t("Läuft", "Running"),
        state_stalled: t("Abgewürgt", "Stalled"),
        state_blown: t("Motorschaden", "Blown"),
        slow_motion: strings(&slow.iter().map(String::as_str).collect::<Vec<_>>()),
        options: t("Optionen", "Options"),
        volume: t("Lautstärke", "Volume"),
        language: t("Sprache", "Language"),
        pops: t("Schubknallen", "Overrun pops"),
        pops_desc: t("Knallen und Knistern im Auspuff beim Gaswegnehmen und am Begrenzer", "Pops and crackles from the exhaust when lifting off and on the limiter"),
        limiter: t("Drehzahlbegrenzer", "Rev limiter"),
        limiter_desc: t("Ohne Begrenzer kann der Motor überdrehen und platzen", "Without the limiter the engine can overrev and blow up"),
        traction: t("Traktionskontrolle", "Traction control"),
        traction_desc: t("Nimmt Leistung weg, wenn die Räder durchdrehen. Aus: Burnouts", "Takes power away when the wheels spin. Off: burnouts"),
        quickshift: t("Quickshifter", "Quickshifter"),
        quickshift_desc: t(
            "Gangwechsel ohne Kupplung, mit Zündunterbrechung und Zwischengas. Zum Anfahren braucht es die Kupplung",
            "Gear changes without the clutch, with ignition cut and throttle blip. Pulling away needs the clutch",
        ),
        turbo_sound: t("Turbo-Geräusch", "Turbo sound"),
        turbo_sound_desc: t("Pfeifen, und was beim Gaswegnehmen passiert", "Whistle, and what happens when lifting off"),
        turbo_sound_none: t("Wirkt nur bei Turbomotoren", "Only affects turbocharged engines"),
        turbo_sounds: strings(&[lang.pick("Aus", "Off"), "Pssh", "Stututu"]),
        new_engine: t("Neuen Motor einbauen", "Fit a new engine"),
        views: strings(&["Cockpit", lang.pick("Motor", "Engine")]),
        view_title: t("3D-Motoransicht", "3D engine view"),
        view_desc: t("Kurbelwelle, Pleuel, Kolben und Ventile, live und synchron zum Sound", "Crankshaft, rods, pistons and valves, live and in sync with the sound"),
        view_missing: t(
            "Die 3D-Ansicht braucht eine Grafikkarte mit Vulkan, Metal, DirectX 12 oder OpenGL ES.",
            "The 3D view needs a graphics card with Vulkan, Metal, DirectX 12 or OpenGL ES.",
        ),
        view_controls: t("Ziehen: drehen\nMausrad: zoomen\nDoppelklick: Ansicht zurücksetzen", "Drag: rotate\nScroll wheel: zoom\nDouble-click: reset view"),
        camera_mode: t("Kamera · rechter Stick drehen · linker Stick zoomen", "Camera · right stick rotate · left stick zoom"),
        engine: t("MOTOR", "ENGINE"),
        rpm: t("DREHZAHL", "ENGINE SPEED"),
        rpm_unit: t("U/min", "rpm"),
        rpm_dial_unit: t("U/MIN · ×1000", "RPM · ×1000"),
        gear: t("GANG", "GEAR"),
        shift: t("schalten  (alternativ I / K)", "shift  (or I / K)"),
        boost: t("LADEDRUCK", "BOOST"),
        pedals: t("PEDALE", "PEDALS"),
        clutch: t("Kupplung", "Clutch"),
        brake: t("Bremse", "Brake"),
        throttle: t("Gas", "Throttle"),
        layout: t("BAUART", "LAYOUT"),
        displacement: t("HUBRAUM", "DISPLACEMENT"),
        power: t("LEISTUNG", "POWER"),
        torque: t("DREHMOMENT", "TORQUE"),
        redline: t("MAX. DREHZAHL", "REDLINE"),
        induction: t("AUFLADUNG", "INDUCTION"),
    }
}

/// Pedal positions asked for by the keyboard (0 or 1) and by game controllers; the
/// simulation gets the larger of the two.
#[derive(Default)]
struct PedalInput {
    keys: Pedals,
    pads: Pedals,
    /// The clutch was last pressed with the key rather than a controller.
    clutch_by_key: bool,
}

impl PedalInput {
    fn publish(&mut self, shared: &Shared) {
        if self.keys.clutch > 0.0 {
            self.clutch_by_key = true;
        } else if self.pads.clutch > 0.0 {
            self.clutch_by_key = false;
        }
        shared.gas.store(self.keys.gas.max(self.pads.gas));
        shared.clutch.store(self.keys.clutch.max(self.pads.clutch));
        shared.brake.store(self.keys.brake.max(self.pads.brake));
        shared.clutch_by_key.store(self.clutch_by_key, Relaxed);
    }
}

/// The hint for a `Hint` code from the simulation, empty for none. `pad` names the controls
/// of a game controller instead of keys.
fn hint_text(code: u32, lang: Lang, pad: bool) -> &'static str {
    match (code, pad) {
        (1, false) => lang.pick("Kupplung treten (Shift), um zu schalten", "Press the clutch (Shift) to change gear"),
        (1, true) => lang.pick("Kupplung treten (linker Stick nach unten), um zu schalten", "Press the clutch (left stick down) to change gear"),
        (2, false) => lang.pick("Motor abgewürgt · E zum Starten", "Engine stalled · E to start"),
        (2, true) => lang.pick("Motor abgewürgt · Start zum Starten", "Engine stalled · Start to start"),
        (3, _) => lang.pick("Zum Starten Kupplung treten oder Leerlauf einlegen", "Press the clutch or select neutral to start"),
        (4, false) => lang.pick("Motorschaden · R für einen neuen Motor", "Engine blown · R for a new engine"),
        (4, true) => lang.pick("Motorschaden · Select für einen neuen Motor", "Engine blown · Select for a new engine"),
        (5, _) => lang.pick("Zu schnell zum Runterschalten", "Too fast to shift down"),
        _ => "",
    }
}

/// Sets every text of the UI that depends on the language.
fn show_language(ui: &AppWindow, lang: Lang, specs: &[engines::EngineSpec], engine: usize, audio_error: Option<&str>) {
    ui.global::<I18n>().set_t(ui_text(lang));
    ui.set_language(lang.index() as i32);
    let entries: Vec<EngineEntry> = specs
        .iter()
        .map(|e| EngineEntry {
            name: e.name.get(lang).into(),
            sub: format!("{} · {} {}", e.load.name().get(lang), lang.number(e.max_power_kw() * 1.36, 0), lang.pick("PS", "hp")).into(),
        })
        .collect();
    ui.set_engines(ModelRc::new(VecModel::from(entries)));
    if let Some(err) = audio_error {
        ui.set_audio_error(format!("{}: {err}", lang.pick("Kein Ton", "No sound")).into());
    }
    show_engine(ui, &specs[engine], lang);
}

fn show_engine(ui: &AppWindow, e: &engines::EngineSpec, lang: Lang) {
    let kw = e.max_power_kw();
    ui.set_gauge_max_rpm(e.gauge_max_rpm());
    ui.set_redline_rpm(e.redline_rpm);
    ui.set_critical_rpm(e.critical_rpm());
    let g = e.load.gauge();
    ui.set_output_gauge(OutputGauge {
        caption: g.caption.get(lang).into(),
        unit: g.unit.get(lang).into(),
        dial_unit: g.dial_unit.get(lang).into(),
        max: g.max,
        label_step: g.label_step,
        label_div: g.label_div,
        minor_per_label: g.minor_per_label,
    });
    ui.set_has_turbo(e.turbo.is_some());
    let n = |v, decimals| lang.number(v, decimals);
    ui.set_info_layout(e.layout.get(lang).into());
    ui.set_info_disp(format!("{} l", n(e.displacement_l, 1)).into());
    ui.set_info_power(format!("{} {} · {} kW", n(kw * 1.36, 0), lang.pick("PS", "hp"), n(kw, 0)).into());
    ui.set_info_torque(format!("{} Nm", n(e.max_torque(), 0)).into());
    ui.set_info_redline(format!("{} {}", n(e.redline_rpm, 0), lang.pick("U/min", "rpm")).into());
    ui.set_info_charge(match &e.turbo {
        Some(t) => format!("Turbo · {} bar", n(t.max_bar, 1)).into(),
        None => lang.pick("Sauger", "Naturally aspirated").into(),
    });
    ui.set_info_car_label(e.load.caption().get(lang).into());
    let gears = e.gearbox.gears.len();
    let gearbox = match lang {
        Lang::De => format!("{gears}-Gang"),
        Lang::En => format!("{gears}-speed"),
    };
    ui.set_info_car(format!("{} · {gearbox}", e.load.describe(lang)).into());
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
    let lang = Rc::new(Cell::new(Lang::from_env()));
    ui.set_languages(strings(&Lang::ALL.map(Lang::name)));
    ui.set_volume(0.7);

    let (_stream, audio_error) = match audio::start(shared.clone()) {
        Ok(stream) => (Some(stream), None),
        Err(err) => {
            eprintln!("Audio nicht verfügbar: {err}");
            audio::run_silent(shared.clone());
            (None, Some(err.to_string()))
        }
    };
    let audio_error = Rc::new(audio_error);
    show_language(&ui, lang.get(), &specs, 0, audio_error.as_deref());

    // Code of the hint on screen, 0 for none; the language switch translates it.
    let hint_shown = Rc::new(Cell::new(0u32));
    // The driver last used a game controller rather than the keyboard; hints name its controls.
    let pad_used = Rc::new(Cell::new(false));
    let pedals = Rc::new(RefCell::new(PedalInput::default()));
    ui.on_language_changed({
        let ui = ui.as_weak();
        let specs = specs.clone();
        let shared = shared.clone();
        let lang = lang.clone();
        let hint_shown = hint_shown.clone();
        let pad_used = pad_used.clone();
        move |i| {
            let Some(ui) = ui.upgrade() else { return };
            lang.set(Lang::ALL[(i as usize).min(Lang::ALL.len() - 1)]);
            let engine = shared.engine.load(Relaxed).min(specs.len() - 1);
            show_language(&ui, lang.get(), &specs, engine, audio_error.as_deref());
            ui.set_hint(hint_text(hint_shown.get(), lang.get(), pad_used.get()).into());
        }
    });

    ui.on_engine_picked({
        let ui = ui.as_weak();
        let specs = specs.clone();
        let shared = shared.clone();
        let lang = lang.clone();
        move |i| {
            shared.engine.store(i as usize, Relaxed);
            if let Some(ui) = ui.upgrade() {
                show_engine(&ui, &specs[i as usize], lang.get());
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
        let pedals = pedals.clone();
        let pad_used = pad_used.clone();
        move |name, pressed| {
            let fresh = if pressed {
                held.borrow_mut().insert(name.clone())
            } else {
                held.borrow_mut().remove(&name);
                false
            };
            if pressed {
                pad_used.set(false);
            }
            let pos = if pressed { 1.0 } else { 0.0 };
            let mut p = pedals.borrow_mut();
            match name.as_str() {
                "gas" => p.keys.gas = pos,
                "clutch" => p.keys.clutch = pos,
                "brake" => p.keys.brake = pos,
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
            p.publish(&shared);
        }
    });

    ui.on_options_changed({
        let ui = ui.as_weak();
        let shared = shared.clone();
        move || {
            let Some(ui) = ui.upgrade() else { return };
            shared.pops_on.store(ui.get_pops_enabled(), Relaxed);
            shared.limiter_on.store(ui.get_limiter_enabled(), Relaxed);
            shared.quickshift_on.store(ui.get_quickshift_enabled(), Relaxed);
            shared.traction_on.store(ui.get_traction_enabled(), Relaxed);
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
        let pedals = pedals.clone();
        move || {
            held.borrow_mut().clear();
            let mut p = pedals.borrow_mut();
            p.keys = Pedals::default();
            p.publish(&shared);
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

    let mut gamepads = Gamepads::new().map_err(|err| eprintln!("Controller nicht verfügbar: {err}")).ok();
    let mut pad_actions = Vec::new();

    // Camera mode of the controller's sticks (engine view only), and the menu stick's repeat.
    let mut camera_mode = false;
    let mut menu_stick = StickRepeat::default();
    let mut option_stick = StickRepeat::default();
    let mut last_tick = Instant::now();

    let timer = Timer::default();
    let last_hint = Cell::new(0u32);
    let hint_since = Cell::new(None::<Instant>);
    let started = Instant::now();
    timer.start(TimerMode::Repeated, Duration::from_millis(16), {
        let ui = ui.as_weak();
        let shared = shared.clone();
        let specs = specs.clone();
        let lang = lang.clone();
        let hint_shown = hint_shown.clone();
        let pad_used = pad_used.clone();
        let view3d = view3d.clone();
        move || {
            let Some(ui) = ui.upgrade() else { return };
            let lang = lang.get();
            let now = Instant::now();
            let dt = now.duration_since(last_tick).as_secs_f32().min(0.05);
            last_tick = now;

            if let Some(pads) = gamepads.as_mut() {
                let menu_open = ui.get_engine_menu_open();
                let options_open = ui.get_options_open();
                let camera = camera_mode && ui.get_view() == 1;
                let state = pads.poll(&mut pad_actions, !camera && !menu_open && !options_open);
                let pos = state.pedals;
                let mut p = pedals.borrow_mut();
                if pos != p.pads {
                    if pos != Pedals::default() {
                        pad_used.set(true);
                    }
                    p.pads = pos;
                    p.publish(&shared);
                }
                for action in pad_actions.drain(..) {
                    pad_used.set(true);
                    match action {
                        PadAction::ShiftUp => _ = shared.shift.fetch_add(1, Relaxed),
                        PadAction::ShiftDown => _ = shared.shift.fetch_sub(1, Relaxed),
                        PadAction::Up if menu_open => ui.invoke_move_engine_cursor(-1),
                        PadAction::Down if menu_open => ui.invoke_move_engine_cursor(1),
                        PadAction::Up if options_open => ui.invoke_move_options_cursor(-1),
                        PadAction::Down if options_open => ui.invoke_move_options_cursor(1),
                        PadAction::Slower if options_open => ui.invoke_adjust_option(-1),
                        PadAction::Faster if options_open => ui.invoke_adjust_option(1),
                        PadAction::Confirm if options_open => ui.invoke_activate_option(),
                        PadAction::ToggleOptions if options_open => ui.invoke_close_options(),
                        PadAction::ToggleOptions => {
                            ui.invoke_close_engine_menu();
                            ui.invoke_open_options();
                        }
                        PadAction::Up => _ = shared.shift.fetch_add(1, Relaxed),
                        PadAction::Down => _ = shared.shift.fetch_sub(1, Relaxed),
                        PadAction::Confirm if menu_open => ui.invoke_pick_engine_cursor(),
                        PadAction::Confirm => {}
                        PadAction::ToggleEngineMenu if menu_open => ui.invoke_close_engine_menu(),
                        PadAction::ToggleEngineMenu => {
                            ui.invoke_close_options();
                            ui.invoke_open_engine_menu();
                        }
                        PadAction::ToggleCamera => camera_mode = !camera_mode && ui.get_view() == 1,
                        PadAction::Ignition => shared.ignition.store(true, Relaxed),
                        PadAction::Repair => shared.repair.store(true, Relaxed),
                        PadAction::ToggleView => {
                            ui.set_view(1 - ui.get_view());
                            camera_mode = false;
                        }
                        PadAction::Slower | PadAction::Faster => {
                            let step = ui.get_time_step() + if matches!(action, PadAction::Slower) { 1 } else { -1 };
                            ui.set_time_step(step.clamp(0, TIME_SCALES.len() as i32 - 1));
                            ui.invoke_time_changed();
                        }
                    }
                }

                let camera = camera_mode && ui.get_view() == 1;
                if camera && !menu_open && !options_open && let Some(v) = view3d.borrow_mut().as_mut() {
                    let s = state.sticks;
                    v.orbit(s.right_x * PAD_ORBIT_SPEED * dt, -s.right_y * PAD_ORBIT_SPEED * dt);
                    v.zoom(s.left_y * PAD_ZOOM_SPEED * dt);
                }
                if menu_open {
                    let step = menu_stick.step(state.sticks.left_y, now);
                    if step != 0 {
                        pad_used.set(true);
                        ui.invoke_move_engine_cursor(step);
                    }
                }
                if options_open {
                    // Up / down pick the entry; left / right change it, the volume smoothly.
                    let s = state.sticks;
                    if ui.get_options_cursor() == 0 {
                        ui.invoke_nudge_volume(s.left_x * 0.5 * dt);
                    } else {
                        let step = -option_stick.step(s.left_x, now);
                        if step != 0 {
                            ui.invoke_adjust_option(step);
                        }
                    }
                    let step = menu_stick.step(s.left_y, now);
                    if step != 0 {
                        ui.invoke_move_options_cursor(step);
                    }
                }
                ui.set_camera_mode(camera);
            }

            let spec = &specs[shared.engine.load(Relaxed).min(specs.len() - 1)];
            ui.set_rpm(shared.rpm.load());
            ui.set_output(spec.load.reading(shared.out_speed.load()));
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
                ui.set_boost_text(format!("{} bar", lang.number(boost * t.max_bar, 1)).into());
            }
            let blink = shared.limiter.load(Relaxed) && started.elapsed().as_millis() / 70 % 2 == 0;
            ui.set_limiter_blink(blink);

            let seq = shared.hint_seq.load(Relaxed);
            if seq != last_hint.get() {
                last_hint.set(seq);
                hint_since.set(Some(Instant::now()));
                hint_shown.set(shared.hint_code.load(Relaxed));
                ui.set_hint(hint_text(hint_shown.get(), lang, pad_used.get()).into());
            } else if hint_since.get().is_some_and(|t| t.elapsed() > HINT_DURATION) {
                hint_since.set(None);
                hint_shown.set(0);
                ui.set_hint("".into());
            }
        }
    });

    ui.run()?;
    Ok(())
}
