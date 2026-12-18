# Virtual Engine

Real-time engine simulator with engine sound synthesized live and a 3D view of the running engine.

Physics and sound run in the audio callback at 48 kHz on the same clock: each cylinder fires its exhaust pulse at the simulated crank angle. Engine speed, firing order and sound therefore follow the crankshaft exactly, from idle to the limiter.

## Features

- **Cockpit:** rev counter and a second gauge for whatever the gearbox drives (speedometer for a car, propeller speed for the aero engine), gear indicator with shift lights, boost gauge, pedal display
- **Engine view (3D):**
  - crankshaft, rods, pistons, valves, camshafts, headers and turbochargers, in sync with the sound; for the two-stroke the ports, reed valve, carburettor and expansion chamber
  - combustion chamber with intake charge, spark and flame
  - headers that glow under load
  - flames from the tailpipes on overrun pops, also with the pop sound switched off
  - motion blur at high engine speed
- **Eleven engines**, each with its own gearbox, sound and load: a vehicle, or a propeller on a test stand
- **Slow motion** down to 1/100: the simulation runs slower while every single firing pulse still sounds real. The pedals respond in real time.
- **Options:** overrun pops, rev limiter, traction control, quickshifter, turbo sound (off, blow-off valve "Pssh", compressor surge "Stututu")
- **Traction control** (on by default): when the tyres cannot take the engine's torque, it takes power away and lets them slip only a few percent, so the engine speed stays tied to the road speed. Switched off, a strong car spins its wheels up to the limiter while it is still slow.
- **Quickshifter** (off by default): changes from one gear to another without the clutch. It opens and closes the clutch itself, cuts the ignition on upshifts and blips the throttle on downshifts. A gear change takes as long as the vehicle's gearbox: over half a second in the estate, 0.15 s in the hypercar, followed by a short rest before the next one. Every gear audibly clunks into place. It refuses a downshift that would push the engine past its limiter. Pulling away from neutral needs the clutch.
- **Pulling away without gas** works as in a real car: let the clutch come up evenly over a second or two and the idle control holds the engine (raising the idle a little while the clutch slips). Let it come up too fast and the engine stalls. On the keyboard, releasing `Shift` when pulling away in first gear lets the clutch come up through the bite point by itself, lingering there without gas until the car rolls; in every other case it comes up quickly.
- **Language:** English or German, switchable under Options. The app starts in English unless the system language is German (`LC_ALL`, `LC_MESSAGES` or `LANG`).
- **Engine failure:** above the critical engine speed the engine holds out for a moment (a little over half a second, shorter the further over) and trembles more and more in the 3D view. If the speed drops back below in time, it recovers; otherwise it explodes. Valvetrain, headers, spark plugs, intake and shrapnel fly off in all directions and are missing from the engine afterwards, and the surface is charred. `R` fits a new engine.

## Engines

| Engine | Layout |
|---|---|
| I3 1.0 Turbo | Inline, 3 cylinders |
| I4 2.0 NA | Inline, 4 cylinders |
| I4 2.0 Diesel | Inline, 4 cylinders, turbo |
| Flat-4 2.5 Turbo | Flat, 4 cylinders, unequal-length headers |
| I6 3.0 Twin-Turbo | Inline, 6 cylinders |
| V8 6.2 Crossplane | V8 90°, crossplane crank, cam-in-block |
| V8 3.9 Flat-Plane | V8 90°, flat-plane crank |
| V12 6.5 NA | V12 60° |
| X24 9.6 NA | X, four banks of six cylinders at 90°, four rods on each crank pin; drives a monster hypercar |
| Radial 7 7.0 Aero | Radial, 7 cylinders, air-cooled, master and articulated rods; drives a wooden propeller on a test stand through the gearbox |
| Single 125 Two-Stroke | Single-cylinder two-stroke, reed valve, expansion chamber; fires every turn, with a narrow power band and an irregular "ring-ding" at light load; drives a sport bike |

## Controls

The layout is made for two hands on a 60% keyboard.

![Keyboard layout: Space throttle, Shift clutch, D brake, I and K shift up and down, E ignition, R new engine, M view, comma and period slow motion](docs/controls-keyboard.svg)

| Key | Action |
|---|---|
| `Space` | Throttle |
| `Shift` | Clutch |
| `D` | Brake |
| `↑` / `I` | Shift up (clutch pressed, or with the quickshifter) |
| `↓` / `K` | Shift down (clutch pressed, or with the quickshifter) |
| `E` | Ignition on / off |
| `R` | Fit a new engine (after an engine failure) |
| `,` / `.` | Slow motion slower / faster |
| `M` | Switch between cockpit and engine view |

In the engine view, dragging with the mouse rotates the camera, the scroll wheel zooms and a double-click resets the view.

### Game controller

Any common game controller works (Xbox, PlayStation, Switch Pro, 8BitDo and others), on Linux and Windows. Triggers and sticks are analog: the pedals go exactly as far as you press them, so you can hold the throttle at half or slip the clutch by hand. To pull away without gas, let the left stick come back up evenly over a second or two. Keyboard and controller work at the same time.

![Controller layout: right trigger throttle, left trigger brake, left stick down clutch, bumpers and D-pad up and down shift, D-pad left and right slow motion, Start ignition, Select new engine, Y view, B engine menu, X options, stick click camera mode](docs/controls-controller.svg)

| Control | Action |
|---|---|
| Right trigger | Throttle |
| Left trigger | Brake |
| Left stick down | Clutch |
| Right stick up / down | Throttle / brake (for controllers without analog triggers) |
| Right / left bumper | Shift up / down |
| D-pad up / down | Shift up / down |
| D-pad left / right | Slow motion slower / faster |
| Start | Ignition on / off |
| Select (Back, View, Share) | Fit a new engine (after an engine failure) |
| Y (triangle) | Switch between cockpit and engine view |
| A (cross) | Confirm: fit the highlighted engine, flip or advance the highlighted option |
| B (circle) | Open / close the engine menu |
| X (square) | Open / close the options |
| Left / right stick click | Camera mode on / off (engine view) |

With the engine menu open, the left stick up / down (or the D-pad) moves the highlight, A fits the highlighted engine and B closes the menu again. The sticks leave the pedals alone while the menu is open.

With the options open, the left stick up / down picks an entry. Left / right changes it: the volume, a switch off / on, or the previous / next choice (turbo sound, language). A flips a switch or goes on to the next choice, wrapping around, and X closes the options. The D-pad up / down and left / right work like the stick. The sticks leave the pedals alone while the options are open.

In camera mode the right stick rotates the 3D view and the left stick zooms (up zooms in). One mode is shared by both sticks, and a click on either stick switches it. A pill at the top of the engine view shows while the mode is on; the sticks work the pedals again once it is off or when you switch to the cockpit.

## Download

Ready-to-run builds for Linux (x86_64) and Windows (x86_64) are on the [Releases](https://github.com/MarioS271/virtual-engine/releases) page. Every change to `main` that touches the app is published there automatically; the top release is the newest.

Version numbers follow [Semantic Versioning](https://semver.org) and come from the commit messages, written as [Conventional Commits](https://www.conventionalcommits.org): a `feat:` commit raises the minor version (1.2.0 → 1.3.0), a `fix:`, `perf:` or `refactor:` commit the patch version (1.2.0 → 1.2.1), and a breaking change (`feat!:` or `BREAKING CHANGE:` in the message body) the major version. Commits of type `docs:`, `ci:`, `chore:`, `test:`, `style:` or `build:` publish nothing. The release notes list the changes grouped by kind.

- **Windows:** unpack the zip and run `virtual-engine.exe`.
- **Linux:** unpack the archive and run `./virtual-engine`. It needs the ALSA and udev libraries (`libasound2`, `libudev1`), which most systems already have.

## Building and running

Requirements:

- Rust 1.95 or newer
- On Linux, the ALSA and udev development files, e.g. `sudo apt install libasound2-dev libudev-dev` (Debian/Ubuntu) or `sudo dnf install alsa-lib-devel systemd-devel` (Fedora)
- For the 3D view, a graphics card with Vulkan, Metal, DirectX 12 or OpenGL ES. Without one, the engine view shows a notice and everything else works normally.

```sh
cargo run --release
```

Without an audio device the simulation keeps running silently, and a notice appears at the bottom of the window.

## Tests

```sh
cargo test --release
```

The 3D view can be rendered into PNG images without opening a window:

```sh
VE_SNAP_DIR=/path/to/folder cargo test --release snapshots -- --ignored
```

`VE_SNAP_ONLY=v8` renders only the images whose name starts with `v8`.

## License

GNU General Public License, version 3 or later. The full text is in [LICENSE](LICENSE).
