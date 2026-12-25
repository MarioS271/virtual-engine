mod audio;
mod dsp;
mod engines;
mod gamepad;
mod i18n;
mod load;
mod model3d;
mod render3d;
mod setup;
mod shared;
mod sim;
mod synth;
mod view3d;

use gamepad::{Gamepads, PadAction, Pedals};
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
/// Simulation speed per slow-motion step of the UI.
const TIME_SCALES: [f32; 7] = [1.0, 0.5, 0.2, 0.1, 0.05, 0.02, 0.01];

fn strings(items: &[&str]) -> ModelRc<SharedString> {
    ModelRc::new(VecModel::from(
        items
            .iter()
            .map(|&s| s.into())
            .collect::<Vec<SharedString>>(),
    ))
}

/// Every fixed text of the UI in `lang`.
fn ui_text(lang: Lang) -> UiText {
    let t = |de, en| SharedString::from(lang.pick(de, en));
    let slow: Vec<String> = TIME_SCALES
        .iter()
        .map(|&s| {
            if s == 1.0 {
                lang.pick("Echtzeit", "Real time").to_string()
            } else {
                format!(
                    "{} 1/{}",
                    lang.pick("Zeitlupe", "Slow motion"),
                    (1.0 / s).round()
                )
            }
        })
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
        pops_desc: t(
            "Knallen und Knistern im Auspuff beim Gaswegnehmen und am Begrenzer",
            "Pops and crackles from the exhaust when lifting off and on the limiter",
        ),
        limiter: t("Drehzahlbegrenzer", "Rev limiter"),
        limiter_desc: t(
            "Ohne Begrenzer kann der Motor überdrehen und platzen",
            "Without the limiter the engine can overrev and blow up",
        ),
        traction: t("Traktionskontrolle", "Traction control"),
        traction_desc: t(
            "Nimmt Leistung weg, wenn die Räder durchdrehen. Aus: Burnouts",
            "Takes power away when the wheels spin. Off: burnouts",
        ),
        quickshift: t("Quickshifter", "Quickshifter"),
        quickshift_desc: t(
            "Gangwechsel ohne Kupplung, mit Zündunterbrechung und Zwischengas. Zum Anfahren braucht es die Kupplung",
            "Gear changes without the clutch, with ignition cut and throttle blip. Pulling away needs the clutch",
        ),
        rain: t("Regen / nasse Fahrbahn", "Rain / wet road"),
        rain_desc: t(
            "Weniger Grip; bei hoher Geschwindigkeit und wenig Profil droht Aquaplaning",
            "Less grip; high speed and shallow tread increase aquaplaning",
        ),
        tire_tread: t("Reifenprofiltiefe", "Tyre tread remaining"),
        tire_tread_desc: t(
            "Regelt das Profil aller Reifen; Resttiefe steht in der Fahrzeugkarte",
            "Adjusts tread on all tyres; remaining depth is shown on the vehicle card",
        ),
        body_view: t("Karosserie", "Body"),
        body_view_desc: t(
            "Karosserie ein- oder ausblenden",
            "Show or hide the body shell",
        ),
        transmission_view: t("Getriebe", "Transmission"),
        transmission_view_desc: t(
            "Getriebe und Antriebswellen ein- oder ausblenden",
            "Show or hide the gearbox and driveshafts",
        ),
        tires_view: t("Reifen", "Tyres"),
        tires_view_desc: t(
            "Reifen und Bremsen ein- oder ausblenden",
            "Show or hide tyres and brakes",
        ),
        water_depth: t("Wassertiefe", "Water depth"),
        water_depth_desc: t(
            "Stehendes Wasser auf der Fahrbahn, 0 bis 8 mm",
            "Standing water on the road, 0 to 8 mm",
        ),
        save_setup: t("Fahrzeug-Setup speichern", "Save vehicle setup"),
        turbo_sound: t("Turbo-Geräusch", "Turbo sound"),
        turbo_sound_desc: t(
            "Pfeifen, und was beim Gaswegnehmen passiert",
            "Whistle, and what happens when lifting off",
        ),
        turbo_sound_none: t(
            "Wirkt nur bei Turbomotoren",
            "Only affects turbocharged engines",
        ),
        turbo_sounds: strings(&[lang.pick("Aus", "Off"), "Pssh", "Stututu"]),
        new_engine: t("Neuen Motor einbauen", "Fit a new engine"),
        views: strings(&["Cockpit", lang.pick("Motor", "Engine")]),
        view_title: t("3D-Motoransicht", "3D engine view"),
        view_desc: t(
            "Kurbelwelle, Pleuel, Kolben und Ventile, live und synchron zum Sound",
            "Crankshaft, rods, pistons and valves, live and in sync with the sound",
        ),
        view_missing: t(
            "Die 3D-Ansicht braucht eine Grafikkarte mit Vulkan, Metal, DirectX 12 oder OpenGL ES.",
            "The 3D view needs a graphics card with Vulkan, Metal, DirectX 12 or OpenGL ES.",
        ),
        view_controls: t(
            "Ziehen: drehen · Mausrad: zoomen\n←/→: lenken · Doppelklick: zurücksetzen",
            "Drag: rotate · Scroll: zoom\n←/→: steer · Double-click: reset",
        ),
        engine: t("MOTOR", "ENGINE"),
        rpm: t("DREHZAHL", "ENGINE SPEED"),
        rpm_unit: t("U/min", "rpm"),
        rpm_dial_unit: t("U/MIN · ×1000", "RPM · ×1000"),
        gear: t("GANG", "GEAR"),
        shift: t("schalten  (alternativ I / K)", "shift  (or I / K)"),
        drivetrain_label: t("ANTRIEB", "DRIVETRAIN"),
        drivetrain_name: t("Allrad", "AWD"),
        front_tire_label: t("VORN", "FRONT"),
        rear_tire_label: t("HINTEN", "REAR"),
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
/// simulation gets the larger of the two. Steering uses the strongest absolute input.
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
        let steering = if self.keys.steer.abs() >= self.pads.steer.abs() {
            self.keys.steer
        } else {
            self.pads.steer
        };
        shared.steering_input.store(steering);
        shared.clutch_by_key.store(self.clutch_by_key, Relaxed);
    }
}

/// The hint for a `Hint` code from the simulation, empty for none. `pad` names the controls
/// of a game controller instead of keys.
fn hint_text(code: u32, lang: Lang, pad: bool) -> &'static str {
    match (code, pad) {
        (1, false) => lang.pick(
            "Kupplung treten (Shift), um zu schalten",
            "Press the clutch (Shift) to change gear",
        ),
        (1, true) => lang.pick(
            "Kupplung treten (linker Stick nach unten), um zu schalten",
            "Press the clutch (left stick down) to change gear",
        ),
        (2, false) => lang.pick(
            "Motor abgewürgt · E zum Starten",
            "Engine stalled · E to start",
        ),
        (2, true) => lang.pick(
            "Motor abgewürgt · Start zum Starten",
            "Engine stalled · Start to start",
        ),
        (3, _) => lang.pick(
            "Zum Starten Kupplung treten oder Leerlauf einlegen",
            "Press the clutch or select neutral to start",
        ),
        (4, false) => lang.pick(
            "Motorschaden · R für einen neuen Motor",
            "Engine blown · R for a new engine",
        ),
        (4, true) => lang.pick(
            "Motorschaden · Select für einen neuen Motor",
            "Engine blown · Select for a new engine",
        ),
        (5, _) => lang.pick("Zu schnell zum Runterschalten", "Too fast to shift down"),
        _ => "",
    }
}

/// Sets every text of the UI that depends on the language.
fn show_language(
    ui: &AppWindow,
    lang: Lang,
    specs: &[engines::EngineSpec],
    engine: usize,
    audio_error: Option<&str>,
) {
    ui.global::<I18n>().set_t(ui_text(lang));
    ui.set_language(lang.index() as i32);
    let entries: Vec<EngineEntry> = specs
        .iter()
        .map(|e| EngineEntry {
            name: e.name.get(lang).into(),
            sub: format!(
                "{} · {} {}",
                e.load.name().get(lang),
                lang.number(e.max_power_kw() * 1.36, 0),
                lang.pick("PS", "hp")
            )
            .into(),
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
    ui.set_info_power(
        format!(
            "{} {} · {} kW",
            n(kw * 1.36, 0),
            lang.pick("PS", "hp"),
            n(kw, 0)
        )
        .into(),
    );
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
    match e.load.tires() {
        Some((front, rear)) => {
            let (front_tread, rear_tread) = e.load.tread_depths_mm().unwrap_or((0.0, 0.0));
            ui.set_info_front_tire(
                format!("{} · {} mm", front.get(lang), n(front_tread, 1)).into(),
            );
            ui.set_info_rear_tire(format!("{} · {} mm", rear.get(lang), n(rear_tread, 1)).into());
            ui.set_has_tires(true);
        }
        None => {
            ui.set_info_front_tire("".into());
            ui.set_info_rear_tire("".into());
            ui.set_has_tires(false);
        }
    }
}

fn apply_setup(ui: &AppWindow, shared: &Shared, setup: setup::VehicleSetup) {
    shared.drivetrain.store(setup.drivetrain, Relaxed);
    shared.pops_on.store(setup.pops, Relaxed);
    shared.limiter_on.store(setup.limiter, Relaxed);
    shared.traction_on.store(setup.traction, Relaxed);
    shared.quickshift_on.store(setup.quickshift, Relaxed);
    shared.rain_on.store(setup.rain, Relaxed);
    shared.tread_remaining.store(setup.tread_remaining);
    shared.water_depth_mm.store(setup.water_depth_mm);
    shared.body_on.store(setup.body, Relaxed);
    shared.transmission_on.store(setup.transmission, Relaxed);
    shared.tires_on.store(setup.tires, Relaxed);
    shared.turbo_sound.store(setup.turbo_sound, Relaxed);

    ui.set_pops_enabled(setup.pops);
    ui.set_limiter_enabled(setup.limiter);
    ui.set_traction_enabled(setup.traction);
    ui.set_quickshift_enabled(setup.quickshift);
    ui.set_rain_enabled(setup.rain);
    ui.set_tread_remaining(setup.tread_remaining);
    ui.set_water_depth(setup.water_depth_mm / 8.0);
    ui.set_body_visible(setup.body);
    ui.set_transmission_visible(setup.transmission);
    ui.set_tires_visible(setup.tires);
    ui.set_turbo_sound(setup.turbo_sound);
}

fn restore_setup(ui: &AppWindow, shared: &Shared, name: &str, lang: Lang) {
    match setup::load(name) {
        Ok(Some(setup)) => apply_setup(ui, shared, setup),
        Ok(None) => {}
        Err(error) => {
            eprintln!("Fahrzeug-Setup konnte nicht geladen werden: {error}");
            ui.set_setup_status(
                lang.pick("Setup konnte nicht geladen werden", "Could not load setup")
                    .into(),
            );
        }
    }
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let specs = Rc::new(engines::all());
    let shared = Arc::new(Shared::new());

    // The engine view renders with wgpu on Slint's own device; without it, a placeholder shows.
    let wgpu_ready = slint::BackendSelector::new()
        .require_wgpu_30(slint::wgpu_30::WGPUConfiguration::default())
        .select();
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
    restore_setup(&ui, &shared, &specs[0].name.en, lang.get());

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
            let i = (i as usize).min(specs.len() - 1);
            shared.engine.store(i, Relaxed);
            if let Some(ui) = ui.upgrade() {
                show_engine(&ui, &specs[i], lang.get());
                ui.set_setup_status("".into());
                restore_setup(&ui, &shared, &specs[i].name.en, lang.get());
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
                "drivetrain" if fresh => {
                    let mode = shared::Drivetrain::from_i32(shared.drivetrain.load(Relaxed)).next();
                    shared.drivetrain.store(mode as i32, Relaxed);
                }
                _ => {}
            }
            let keys = held.borrow();
            let left = keys.iter().any(|key| key.as_str() == "steer-left");
            let right = keys.iter().any(|key| key.as_str() == "steer-right");
            p.keys.steer = (if right { 1.0 } else { 0.0 }) - (if left { 1.0 } else { 0.0 });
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
            shared
                .quickshift_on
                .store(ui.get_quickshift_enabled(), Relaxed);
            shared.traction_on.store(ui.get_traction_enabled(), Relaxed);
            shared.rain_on.store(ui.get_rain_enabled(), Relaxed);
            shared
                .tread_remaining
                .store(ui.get_tread_remaining().clamp(0.0, 1.0));
            shared
                .water_depth_mm
                .store(ui.get_water_depth().clamp(0.0, 1.0) * 8.0);
            shared.body_on.store(ui.get_body_visible(), Relaxed);
            shared
                .transmission_on
                .store(ui.get_transmission_visible(), Relaxed);
            shared.tires_on.store(ui.get_tires_visible(), Relaxed);
            shared.turbo_sound.store(ui.get_turbo_sound(), Relaxed);
            ui.set_setup_status("".into());
        }
    });

    ui.on_save_setup({
        let ui = ui.as_weak();
        let specs = specs.clone();
        let shared = shared.clone();
        let lang = lang.clone();
        move || {
            let Some(ui) = ui.upgrade() else { return };
            let engine = shared.engine.load(Relaxed).min(specs.len() - 1);
            let setup = setup::VehicleSetup {
                drivetrain: shared.drivetrain.load(Relaxed),
                pops: shared.pops_on.load(Relaxed),
                limiter: shared.limiter_on.load(Relaxed),
                traction: shared.traction_on.load(Relaxed),
                quickshift: shared.quickshift_on.load(Relaxed),
                rain: shared.rain_on.load(Relaxed),
                tread_remaining: shared.tread_remaining.load().clamp(0.0, 1.0),
                water_depth_mm: shared.water_depth_mm.load().clamp(0.0, 8.0),
                body: shared.body_on.load(Relaxed),
                transmission: shared.transmission_on.load(Relaxed),
                tires: shared.tires_on.load(Relaxed),
                turbo_sound: shared.turbo_sound.load(Relaxed),
            };
            match setup::save(&specs[engine].name.en, setup) {
                Ok(()) => {
                    ui.set_setup_status(lang.get().pick("Setup gespeichert", "Setup saved").into())
                }
                Err(error) => {
                    eprintln!("Fahrzeug-Setup konnte nicht gespeichert werden: {error}");
                    ui.set_setup_status(
                        lang.get()
                            .pick(
                                "Setup konnte nicht gespeichert werden",
                                "Could not save setup",
                            )
                            .into(),
                    );
                }
            }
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
                    *view3d.borrow_mut() =
                        Some(view3d::View3d::new(device, queue, &specs[idx], idx));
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
                    let tex = view.frame(
                        &shared,
                        &specs,
                        w.round() as u32,
                        h.round() as u32,
                        [bg.red(), bg.green(), bg.blue()],
                        hud,
                    );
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

    let mut gamepads = Gamepads::new()
        .map_err(|err| eprintln!("Controller nicht verfügbar: {err}"))
        .ok();
    let mut pad_actions = Vec::new();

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
        move || {
            let Some(ui) = ui.upgrade() else { return };
            let lang = lang.get();

            if let Some(pads) = gamepads.as_mut() {
                let pos = pads.poll(&mut pad_actions);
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
                        PadAction::Ignition => shared.ignition.store(true, Relaxed),
                        PadAction::Repair => shared.repair.store(true, Relaxed),
                        PadAction::ToggleView => ui.set_view(1 - ui.get_view()),
                        PadAction::Slower | PadAction::Faster => {
                            let step = ui.get_time_step()
                                + if matches!(action, PadAction::Slower) {
                                    1
                                } else {
                                    -1
                                };
                            ui.set_time_step(step.clamp(0, TIME_SCALES.len() as i32 - 1));
                            ui.invoke_time_changed();
                        }
                    }
                }
            }

            let spec = &specs[shared.engine.load(Relaxed).min(specs.len() - 1)];
            let tread_remaining = shared.tread_remaining.load().clamp(0.0, 1.0);
            ui.set_rain_enabled(shared.rain_on.load(Relaxed));
            ui.set_tread_remaining(tread_remaining);
            ui.set_water_depth((shared.water_depth_mm.load() / 8.0).clamp(0.0, 1.0));
            ui.set_body_visible(shared.body_on.load(Relaxed));
            ui.set_transmission_visible(shared.transmission_on.load(Relaxed));
            ui.set_tires_visible(shared.tires_on.load(Relaxed));
            if let Some((front, rear)) = spec.load.tires() {
                let (front_mm, rear_mm) = spec.load.tread_depths_mm().unwrap_or((0.0, 0.0));
                ui.set_info_front_tire(
                    format!(
                        "{} · {} mm",
                        front.get(lang),
                        lang.number(front_mm * tread_remaining, 1)
                    )
                    .into(),
                );
                ui.set_info_rear_tire(
                    format!(
                        "{} · {} mm",
                        rear.get(lang),
                        lang.number(rear_mm * tread_remaining, 1)
                    )
                    .into(),
                );
            }
            ui.set_rpm(shared.rpm.load());
            ui.set_output(spec.load.reading(shared.out_speed.load()));
            ui.set_throttle(shared.throttle_pos.load());
            ui.set_clutch(shared.clutch_pos.load());
            ui.set_brake(shared.brake_pos.load());
            let gear = shared.gear.load(Relaxed);
            ui.set_gear(if gear == 0 {
                "N".into()
            } else {
                gear.to_string().into()
            });
            let drivetrain = match shared::Drivetrain::from_i32(shared.drivetrain.load(Relaxed)) {
                shared::Drivetrain::Fwd => lang.pick("Vorderradantrieb", "FWD"),
                shared::Drivetrain::Rwd => lang.pick("Hinterradantrieb", "RWD"),
                shared::Drivetrain::Awd => lang.pick("Allradantrieb", "AWD"),
            };
            ui.set_drivetrain_name(drivetrain.into());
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
            } else if hint_since
                .get()
                .is_some_and(|t| t.elapsed() > HINT_DURATION)
            {
                hint_since.set(None);
                hint_shown.set(0);
                ui.set_hint("".into());
            }
        }
    });

    ui.run()?;
    Ok(())
}
