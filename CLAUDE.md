# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Commands

Building on Linux needs the ALSA and udev headers (`libasound2-dev`, `libudev-dev`); without them `alsa-sys` or `libudev-sys` (game controllers, via gilrs) fails in its build script.

```sh
cargo build --release
cargo run --release
cargo test --release                      # all tests (release: the sim tests run many seconds of audio-rate simulation)
cargo test --release slow_motion          # a single test by name
VE_SNAP_DIR=/dir cargo test --release snapshots -- --ignored   # render the 3D view offscreen into PNGs
VE_SNAP_DIR=/dir VE_SNAP_ONLY=v8 cargo test --release snapshots -- --ignored   # only shots whose name starts with "v8"
```

The snapshot test (`src/view3d.rs`, `mod snapshots`) creates its own wgpu device, so 3D changes can be checked visually without opening a window or taking screenshots.

## Architecture

Two threads share state only through atomics in `src/shared.rs` (`Shared`, with an `AtomicF32` wrapper): inputs from the UI to the simulation (pedal positions 0..1, shift requests, ignition, engine choice, options, `time_scale`) and outputs back (rpm, speed, pedal positions, gear, state, crank angle, hints).

- **Audio thread** (`src/audio.rs`, cpal): the output callback runs `Sim::render` (`src/sim.rs`), which steps the physics once per sample at 48 kHz and feeds each step's `SynthInput` to `Synth::sample` (`src/synth.rs`). Physics and sound share one clock. Without an audio device, `audio::run_silent` runs the same sim on a plain thread.
- **UI thread** (`src/main.rs`, Slint): a 16 ms timer copies the outputs into UI properties; callbacks write the inputs. The same timer polls game controllers (`src/gamepad.rs`, gilrs); each pedal gets the larger of the keyboard (0 or 1) and the controller (analog), see `PedalInput`. All of the UI is `ui/app.slint`, compiled by `build.rs`. It is built from custom components (no std widgets) with a global `Theme` whose `burn` property chars the colours after an explosion. The cockpit and the engine view are both always instantiated and switched with `visible`, because `AppWindow` reads the engine view's size (`scene-width`/`scene-height`) for rendering.

### Engines

`src/engines.rs` holds the eleven presets as data: torque curve, firing order, `pipe_of` (which exhaust pipe each cylinder feeds), sound parameters, `Gearbox` (ratios and `shift_s`, the quickshifter's gear change time), `load` and `Geometry` (arrangement, banks, bore/stroke, valvetrain, `two_stroke`). A two-stroke fires every turn instead of every second turn: `EngineSpec::cycle_deg` (360 or 720) spaces the firing angles, the synth's pulses and the 3D model's cycle. `pipe_of` drives both the stereo exhaust in the synth and the exhaust collectors/turbos in the 3D model, so a new preset needs all of these fields to be consistent.

`src/load.rs` defines what the gearbox drives as the `Load` trait: inertia, drag torque and grip at the output shaft, the speed at which the surroundings pass by (wind and road noise), and the second gauge (`GaugeSpec`, `reading`). `Car` and `Propeller` implement it. The sim only integrates the output shaft speed (`State::w_out`, published as `Shared::out_speed`) and asks the preset's load for everything else, so a new kind of load is one more `impl Load` and nothing else changes. `Load::propeller` tells the 3D view to draw a propeller (on the output shaft) and a test stand.

### Sound

Each cylinder emits an exhaust pulse when the synth's crank angle passes its firing angle; pulses go through per-cylinder header delays into waveguide pipes, a muffler and body resonance, with banks panned left/right. Loudness is calibrated per engine in `Synth::new`.

Overrun pops are decided in the synth even when their sound is off (`SynthInput::pops_audible`): each pop also lights a decaying flame per pipe (`Synth::flame`), which goes through `Shared::flames` and `Pose::flames` to the 3D view, where it shoots out of that pipe's tailpipe.

### Slow motion

`time_scale` scales the physics `dt`, but the design keeps the real world audible:
- pedals move at real-time rates
- each exhaust pulse keeps its real duration and pitch (`dtheta_real`)
- events that unfold over time (gear grind, explosion) slow down via `Synth::set_time_scale`
- the turbo's blow-off and surge play at real speed: slowed down they sound like a different noise
- airflow noises (wind, road) follow the apparent air speed, so they get quieter and duller rather than lower-pitched

Keep these rules when adding sounds or physics.

### 3D view

- `main.rs` selects Slint's wgpu backend (`BackendSelector::require_wgpu_30`, cargo features `unstable-wgpu-30` + `renderer-femtovg-wgpu`) before creating the window.
- A rendering notifier creates `View3d` with Slint's own device/queue in `RenderingSetup`. In `BeforeRendering`, while the engine view is shown, it renders a frame into a texture, sets it as the `scene` image and requests the next redraw.
- If wgpu is unavailable, `has-3d` stays false and a placeholder shows.

Modules:
- `src/model3d.rs`: pure CPU. `EngineModel` turns a preset into `Part`s for a crank angle: instanced cube/cylinder/sphere with a transform and a material, in one of three passes (opaque, see-through "ghost", additive glow). This is where kinematics, valve timing, crank-pin layout and the explosion debris live. `moving_parts` takes a `Spin` (crank, turbo and propeller angles).
  - Parts the explosion may tear off are drawn inside `o.loose(chance, Id::new("name").at(i), |o| ...)`: each part in it flies on its own (chance falls off with distance from the broken cylinder), and its fate depends only on the `Id` and its place within that closure, so the closure must draw the same parts in the same order every frame. `o.loose_whole` keeps everything it draws together as one piece (a propeller blade).
  - Radial engines (`Arrangement::Radial`) place each cylinder where the single crank pin is when it fires, so any odd firing order like 1-3-5-7-2-4-6 lines up. Cylinder 1 carries the master rod; the others ride on knuckle pins of its hub (`EngineModel::rod`), so their pistons reach TDC/BDC a few percent short of `r + l`/`l - r`. They have their own drawing functions (`radial_static`, `radial_crank`, `radial_valvetrain`). With a propeller, `View3d::draw` uses up to 40 motion-blur sub-frames so the blades blur into a disc.
  - X engines (`Arrangement::X`) are two V's on one crank, one above and one below it. The four cylinders at one position along the crank share a pin, side by side, so the cylinders sit further apart than in a V (`pitch`). Intakes sit in the upper and lower valley, exhausts in the side valleys. The firing order has to suit the crank: each throw's four cylinders fire at angles that differ by the angles between their banks (see the X24 preset).
  - The two-stroke single (`Geometry::two_stroke`) has its own drawing functions (`two_stroke_static`, `two_stroke_crank`, `rotor_and_primary`): no valvetrain, a port in the cylinder wall, reed block and carburettor, and an expansion chamber that runs under the engine across the crank.
  - **Sync rule:** the working cycle is offset by `EXHAUST_OPENS` (four-stroke) or `PORT_OPENS` (two-stroke) so that the exhaust valve or port opens exactly when the synth emits that cylinder's pulse.
- `src/render3d.rs` + `scene.wgsl`/`post.wgsl`:
  - The scene renders into an Rgba16Float target, once per motion-blur sub-frame with sub-pixel jitter.
  - The sub-frames are averaged into an accumulation target.
  - A final pass encodes sRGB by hand into an Rgba8Unorm texture, double-buffered, because Slint only imports Rgba8 textures.
- `src/view3d.rs`: smooths the crank angle (published once per audio buffer) into a per-frame angle, integrates header heat, turbo wheel and propeller angles, holds the orbit camera and picks the sub-frame count from how far the crank and the propeller turn during the shutter.

glam 0.34 has no `Mat4::look_at_*`/`perspective_*`; use `glam::camera::rh::view::look_at_mat4` and `glam::camera::rh::proj::directx::perspective` (wgpu clip space).

## Conventions

- The UI speaks German and English (`src/i18n.rs`). Every user-facing text is written in both, side by side: inline with `lang.pick("…", "…")`, or as `Tr::new("…", "…")` where it is stored as data (preset names and layouts, loads, gauges). The Slint UI holds no fixed text: it reads `I18n.t` (struct `UiText`), which `main.rs` fills in `ui_text`; numbers go through `Lang::number`. A new text in `app.slint` is a new `UiText` field.
- The README, code, comments and identifiers are English; terminal messages are German.
- Commit messages follow Conventional Commits; see [Commits and releases](#commits-and-releases).
- `Cargo.lock` is committed; Slint's wgpu integration is an unstable feature tied to the Slint minor version, so update Slint deliberately.

## Commits and releases

Every push to `main` runs CI (`.github/workflows/ci.yml`): tests and builds for Linux and Windows, then a release if one is due. `.github/scripts/next-version.sh` works out the version from the commit messages since the last `vX.Y.Z` tag and writes the release notes from their subjects. Commit messages therefore follow [Conventional Commits](https://www.conventionalcommits.org):

```
<type>: <subject>

<body: why the change is made, wrapped at about 72 characters>
```

| Type | Use for | Release |
|---|---|---|
| `feat` | something the user can do, hear or see that the app could not before | minor (1.2.0 → 1.3.0) |
| `fix` | wrong or unpleasant behaviour, sound or look | patch (1.2.0 → 1.2.1) |
| `perf` | faster, same behaviour | patch |
| `refactor` | restructured code, same behaviour | patch |
| `revert` | undoing an earlier commit | patch |
| `docs` | README, CLAUDE.md, comments only | none |
| `ci` | workflow and release scripts | none |
| `build` | Cargo.toml profiles, build.rs, dependencies | none |
| `test` | tests only | none |
| `style` | formatting only | none |
| `chore` | anything else that does not touch the app | none |

- A breaking change, such as a dropped preset or option, is marked with `!` after the type (`feat!: …`) or a `BREAKING CHANGE: …` paragraph in the body, and raises the major version (1.2.0 → 2.0.0).
- The subject goes into the release notes as it is, with its first letter capitalized, under Features, Fixes or Other changes. So write it for someone who uses the app: imperative, lowercase after the colon, no full stop, at most about 72 characters, and about the effect rather than the code (`fix: keep overrun pops apart on engines with many cylinders`, not `fix: change pop_chance in synth.rs`).
- No scopes (`feat(synth): …`): the script accepts them but drops them from the notes.
- One logical change per commit. When a change both adds something and fixes something, split it, so each lands under the right heading and bumps the version correctly.
- The type decides whether a release happens: a commit that changes the app needs a type with a release, even if it also edits docs.
- Merge commits are skipped; only the commits they bring in count.
