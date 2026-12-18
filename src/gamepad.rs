//! Game controller input through gilrs (Linux, Windows). The analog triggers and sticks
//! work the pedals in steps as fine as the controller reports; buttons shift, start the engine,
//! fit a new engine, switch the view and change the slow motion.
//!
//! | Control                 | Action                    |
//! |-------------------------|---------------------------|
//! | right trigger           | throttle                  |
//! | left trigger            | brake                     |
//! | left stick down         | clutch                    |
//! | right stick up / down   | throttle / brake          |
//! | right / left bumper     | shift up / down           |
//! | D-pad up / down         | shift up / down           |
//! | D-pad left / right      | slow motion slower / faster |
//! | Start                   | ignition on / off         |
//! | Select (Back, View)     | fit a new engine          |
//! | Y (triangle)            | cockpit / engine view     |
//! | stick click (L3 / R3)   | camera mode on / off (engine view) |
//!
//! In camera mode the right stick rotates the 3D view and the left stick zooms (up zooms in).
//! The sticks leave the pedals alone then.

use gilrs::{Axis, Button, EventType, Gilrs};

/// Stick travel ignored around the centre, so a stick at rest does not touch a pedal.
const STICK_DEADZONE: f32 = 0.15;
/// Trigger travel ignored at the top, so a trigger at rest does not touch a pedal.
const TRIGGER_DEADZONE: f32 = 0.04;

/// Pedal positions the controllers ask for, 0..1.
#[derive(Clone, Copy, Default, PartialEq)]
pub struct Pedals {
    pub gas: f32,
    pub clutch: f32,
    pub brake: f32,
}

/// Stick positions past the dead zone, -1..1, up and right positive. With several controllers
/// connected, each axis follows the one pushed furthest.
#[derive(Clone, Copy, Default)]
pub struct Sticks {
    pub left_y: f32,
    pub right_x: f32,
    pub right_y: f32,
}

/// What the controllers ask for right now.
#[derive(Clone, Copy, Default)]
pub struct PadState {
    pub pedals: Pedals,
    pub sticks: Sticks,
}

/// One-shot actions of the controller buttons.
#[derive(Clone, Copy, Debug)]
pub enum PadAction {
    ShiftUp,
    ShiftDown,
    ToggleCamera,
    Ignition,
    Repair,
    ToggleView,
    Slower,
    Faster,
}

pub struct Gamepads {
    gilrs: Gilrs,
}

impl Gamepads {
    pub fn new() -> Result<Self, gilrs::Error> {
        Ok(Self { gilrs: Gilrs::new()? })
    }

    /// Takes in what happened since the last call: the actions of the buttons pressed, and the
    /// pedal and stick positions. With several controllers connected, each pedal follows the one
    /// that presses it furthest. The sticks work the pedals only when `sticks_drive` is set.
    pub fn poll(&mut self, actions: &mut Vec<PadAction>, sticks_drive: bool) -> PadState {
        while let Some(ev) = self.gilrs.next_event() {
            if let EventType::ButtonPressed(button, _) = ev.event
                && let Some(action) = action_of(button)
            {
                actions.push(action);
            }
        }
        let mut p = Pedals::default();
        let mut sticks = Sticks::default();
        let pushed = |best: f32, v: f32| if v.abs() > best.abs() { v } else { best };
        for (_, pad) in self.gilrs.gamepads() {
            let trigger = |b| pad.button_data(b).map_or(0.0, |d| beyond(d.value(), TRIGGER_DEADZONE));
            let left_y = pad.value(Axis::LeftStickY);
            let right_x = pad.value(Axis::RightStickX);
            let right_y = pad.value(Axis::RightStickY);
            p.gas = p.gas.max(trigger(Button::RightTrigger2));
            p.brake = p.brake.max(trigger(Button::LeftTrigger2));
            if sticks_drive {
                p.gas = p.gas.max(beyond(right_y, STICK_DEADZONE));
                p.brake = p.brake.max(beyond(-right_y, STICK_DEADZONE));
                p.clutch = p.clutch.max(beyond(-left_y, STICK_DEADZONE));
            }
            sticks.left_y = pushed(sticks.left_y, signed_beyond(left_y, STICK_DEADZONE));
            sticks.right_x = pushed(sticks.right_x, signed_beyond(right_x, STICK_DEADZONE));
            sticks.right_y = pushed(sticks.right_y, signed_beyond(right_y, STICK_DEADZONE));
        }
        PadState { pedals: p, sticks }
    }
}

/// Travel of an axis past its dead zone, scaled back to 0..1.
fn beyond(v: f32, deadzone: f32) -> f32 {
    ((v - deadzone) / (1.0 - deadzone)).clamp(0.0, 1.0)
}

/// Like `beyond`, for both directions of the axis.
fn signed_beyond(v: f32, deadzone: f32) -> f32 {
    beyond(v.abs(), deadzone).copysign(v)
}

fn action_of(button: Button) -> Option<PadAction> {
    Some(match button {
        Button::RightTrigger | Button::DPadUp => PadAction::ShiftUp,
        Button::LeftTrigger | Button::DPadDown => PadAction::ShiftDown,
        Button::LeftThumb | Button::RightThumb => PadAction::ToggleCamera,
        Button::Start => PadAction::Ignition,
        Button::Select => PadAction::Repair,
        Button::North => PadAction::ToggleView,
        Button::DPadLeft => PadAction::Slower,
        Button::DPadRight => PadAction::Faster,
        _ => return None,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dead_zones() {
        assert_eq!(beyond(0.1, STICK_DEADZONE), 0.0);
        assert_eq!(beyond(-0.8, STICK_DEADZONE), 0.0);
        assert_eq!(beyond(1.0, STICK_DEADZONE), 1.0);
        assert!((beyond(0.575, STICK_DEADZONE) - 0.5).abs() < 1e-6);
        assert_eq!(beyond(0.02, TRIGGER_DEADZONE), 0.0);
        assert_eq!(signed_beyond(-1.0, STICK_DEADZONE), -1.0);
        assert_eq!(signed_beyond(-0.1, STICK_DEADZONE), 0.0);
    }
}
