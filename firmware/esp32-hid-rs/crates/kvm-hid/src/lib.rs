#![no_std]

use kvm_protocol::Command;

pub const REPORT_ID_KEYBOARD: u8 = 1;
pub const REPORT_ID_MOUSE: u8 = 2;
pub const REPORT_ID_ABS_MOUSE: u8 = 3;
pub const ITF_KEYBOARD: u8 = 0;
pub const ITF_MOUSE: u8 = 1;

#[derive(Debug, Clone, PartialEq)]
pub struct KeyboardReport { pub modifier: u8, pub keycodes: [u8; 6] }

impl KeyboardReport {
    pub fn key_down(modifier: u8, keycode: u8) -> Self {
        Self { modifier, keycodes: [keycode, 0, 0, 0, 0, 0] }
    }
    pub fn release() -> Self { Self { modifier: 0, keycodes: [0; 6] } }
}

#[derive(Debug, Clone, PartialEq)]
pub struct MouseReport { pub buttons: u8, pub dx: i8, pub dy: i8, pub vertical: i8, pub horizontal: i8 }

impl MouseReport {
    pub fn movement(dx: i16, dy: i16) -> Self {
        Self { buttons: 0, dx: clamp_i8(dx), dy: clamp_i8(dy), vertical: 0, horizontal: 0 }
    }
    pub fn buttons(buttons: u8) -> Self { Self { buttons, dx: 0, dy: 0, vertical: 0, horizontal: 0 } }
    pub fn scroll(delta: i8) -> Self { Self { buttons: 0, dx: 0, dy: 0, vertical: delta, horizontal: 0 } }
}

#[derive(Debug, Clone, PartialEq)]
pub enum HidAction { Keyboard(KeyboardReport), Mouse(MouseReport), Reset }

pub fn dispatch(cmd: &Command) -> HidAction {
    match cmd {
        Command::KeyDown { modifier, keycode } => HidAction::Keyboard(KeyboardReport::key_down(*modifier, *keycode)),
        Command::KeyUp => HidAction::Keyboard(KeyboardReport::release()),
        Command::MouseMove { dx, dy } => HidAction::Mouse(MouseReport::movement(*dx, *dy)),
        Command::MouseButton { buttons } => HidAction::Mouse(MouseReport::buttons(*buttons)),
        Command::MouseScroll { delta } => HidAction::Mouse(MouseReport::scroll(*delta)),
        Command::Reset => HidAction::Reset,
    }
}

fn clamp_i8(v: i16) -> i8 {
    if v > 127 { 127 } else if v < -128 { -128 } else { v as i8 }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_key_down() {
        match dispatch(&Command::KeyDown { modifier: 0x02, keycode: 0x04 }) {
            HidAction::Keyboard(r) => { assert_eq!(r.modifier, 0x02); assert_eq!(r.keycodes[0], 0x04); assert_eq!(r.keycodes[1..], [0; 5]); }
            other => panic!("Expected Keyboard, got {:?}", other),
        }
    }

    #[test]
    fn test_key_up() {
        match dispatch(&Command::KeyUp) {
            HidAction::Keyboard(r) => { assert_eq!(r.modifier, 0); assert_eq!(r.keycodes, [0; 6]); }
            other => panic!("Expected Keyboard, got {:?}", other),
        }
    }

    #[test]
    fn test_mouse_move_clamp() {
        match dispatch(&Command::MouseMove { dx: 200, dy: -200 }) {
            HidAction::Mouse(r) => { assert_eq!(r.dx, 127); assert_eq!(r.dy, -128); }
            other => panic!("Expected Mouse, got {:?}", other),
        }
    }

    #[test]
    fn test_mouse_move_normal() {
        match dispatch(&Command::MouseMove { dx: 10, dy: -5 }) {
            HidAction::Mouse(r) => { assert_eq!(r.dx, 10); assert_eq!(r.dy, -5); assert_eq!(r.buttons, 0); }
            other => panic!("Expected Mouse, got {:?}", other),
        }
    }

    #[test]
    fn test_mouse_button() {
        match dispatch(&Command::MouseButton { buttons: 0x05 }) {
            HidAction::Mouse(r) => { assert_eq!(r.buttons, 0x05); assert_eq!(r.dx, 0); }
            other => panic!("Expected Mouse, got {:?}", other),
        }
    }

    #[test]
    fn test_mouse_scroll() {
        match dispatch(&Command::MouseScroll { delta: -3 }) {
            HidAction::Mouse(r) => { assert_eq!(r.vertical, -3); assert_eq!(r.buttons, 0); }
            other => panic!("Expected Mouse, got {:?}", other),
        }
    }

    #[test]
    fn test_reset() { assert_eq!(dispatch(&Command::Reset), HidAction::Reset); }

    #[test]
    fn test_clamp_i8_values() {
        assert_eq!(clamp_i8(0), 0);
        assert_eq!(clamp_i8(127), 127);
        assert_eq!(clamp_i8(128), 127);
        assert_eq!(clamp_i8(1000), 127);
        assert_eq!(clamp_i8(-128), -128);
        assert_eq!(clamp_i8(-129), -128);
        assert_eq!(clamp_i8(-1000), -128);
    }
}
