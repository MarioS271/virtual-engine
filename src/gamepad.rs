//! Game controller input through gilrs (Linux, Windows, macOS). The analog triggers and sticks
//! work the pedals in steps as fine as the controller reports; buttons shift, start the engine,
//! fit a new engine, switch the view and change the slow motion.
//!
//! | Control                 | Action                    |
//! |-------------------------|---------------------------|
//! | right trigger           | throttle                  |
//! | left trigger            | brake                     |
//! | left stick down         | clutch                    |
//! | left stick left / right | steering                  |
//! | right stick up / down   | throttle / brake          |
//! | right / left bumper     | shift up / down           |
//! | D-pad up / down         | shift up / down           |
//! | D-pad left / right      | slow motion slower / faster |
//! | Start                   | ignition on / off         |
//! | Select (Back, View)     | fit a new engine          |
//! | Y (triangle)            | cockpit / engine view     |

use gilrs::{Axis, Button, EventType, Gilrs};

/// Stick travel ignored around the centre, so a stick at rest does not touch a pedal.
const STICK_DEADZONE: f32 = 0.15;
/// Trigger travel ignored at the top, so a trigger at rest does not touch a pedal.
const TRIGGER_DEADZONE: f32 = 0.04;

/// Pedal positions (0..1) and steering (-1..1) from a controller.
#[derive(Clone, Copy, Default, PartialEq)]
pub struct Pedals {
    pub gas: f32,
    pub clutch: f32,
    pub brake: f32,
    pub steer: f32,
}

/// One-shot actions of the controller buttons.
#[derive(Clone, Copy, Debug)]
pub enum PadAction {
    ShiftUp,
    ShiftDown,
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
        Ok(Self {
            gilrs: Gilrs::new()?,
        })
    }

    /// Takes in what happened since the last call: the actions of the buttons pressed, and the
    /// pedal positions. With several controllers connected, each pedal follows the one that
    /// presses it furthest.
    pub fn poll(&mut self, actions: &mut Vec<PadAction>) -> Pedals {
        while let Some(ev) = self.gilrs.next_event() {
            if let EventType::ButtonPressed(button, _) = ev.event
                && let Some(action) = action_of(button)
            {
                actions.push(action);
            }
        }
        let mut p = Pedals::default();
        for (_, pad) in self.gilrs.gamepads() {
            let trigger = |b| {
                pad.button_data(b)
                    .map_or(0.0, |d| beyond(d.value(), TRIGGER_DEADZONE))
            };
            let left_y = pad.value(Axis::LeftStickY);
            let left_x = pad.value(Axis::LeftStickX);
            let right_y = pad.value(Axis::RightStickY);
            p.gas = p
                .gas
                .max(trigger(Button::RightTrigger2))
                .max(beyond(right_y, STICK_DEADZONE));
            p.brake = p
                .brake
                .max(trigger(Button::LeftTrigger2))
                .max(beyond(-right_y, STICK_DEADZONE));
            p.clutch = p.clutch.max(beyond(-left_y, STICK_DEADZONE));
            let steer = steering_axis(left_x);
            if steer.abs() > p.steer.abs() {
                p.steer = steer;
            }
        }
        p
    }
}

/// Travel of an axis past its dead zone, scaled back to 0..1.
fn beyond(v: f32, deadzone: f32) -> f32 {
    ((v - deadzone) / (1.0 - deadzone)).clamp(0.0, 1.0)
}

fn steering_axis(v: f32) -> f32 {
    v.signum() * beyond(v.abs(), STICK_DEADZONE)
}

fn action_of(button: Button) -> Option<PadAction> {
    Some(match button {
        Button::RightTrigger | Button::DPadUp => PadAction::ShiftUp,
        Button::LeftTrigger | Button::DPadDown => PadAction::ShiftDown,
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
    }

    #[test]
    fn steering_dead_zone_preserves_direction() {
        assert_eq!(steering_axis(0.1), 0.0);
        assert_eq!(steering_axis(1.0), 1.0);
        assert_eq!(steering_axis(-1.0), -1.0);
        assert!((steering_axis(0.575) - 0.5).abs() < 1e-6);
        assert!((steering_axis(-0.575) + 0.5).abs() < 1e-6);
    }
}
