# ESP32-S3 Rust Firmware Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Rewrite the ESP32-S3 HID firmware in Rust with platform-independent protocol and HID crates testable on x86.

**Architecture:** Rust workspace with three crates: `kvm-protocol` (no_std parser/builder), `kvm-hid` (no_std HID report generation), `kvm-firmware` (ESP-IDF binary with UART + TinyUSB). Test vectors generated from Python `protocol.py` for cross-validation.

**Tech Stack:** Rust, no_std, esp-idf-hal, TinyUSB FFI, serde_json (dev), arrayvec

---

### Task 1: Scaffold Rust workspace

**Files:**
- Create: `firmware/esp32-hid-rs/Cargo.toml`
- Create: `firmware/esp32-hid-rs/crates/kvm-protocol/Cargo.toml`
- Create: `firmware/esp32-hid-rs/crates/kvm-protocol/src/lib.rs`
- Create: `firmware/esp32-hid-rs/crates/kvm-hid/Cargo.toml`
- Create: `firmware/esp32-hid-rs/crates/kvm-hid/src/lib.rs`
- Create: `firmware/esp32-hid-rs/rust-toolchain.toml`

- [ ] **Step 1: Create workspace Cargo.toml**

```toml
# firmware/esp32-hid-rs/Cargo.toml
[workspace]
members = ["crates/kvm-protocol", "crates/kvm-hid"]
resolver = "2"
```

Note: `kvm-firmware` is excluded from the default workspace members because it requires the xtensa toolchain. It will be added later.

- [ ] **Step 2: Create kvm-protocol crate**

```toml
# firmware/esp32-hid-rs/crates/kvm-protocol/Cargo.toml
[package]
name = "kvm-protocol"
version = "0.1.0"
edition = "2021"

[features]
default = []
std = []

[dev-dependencies]
serde = { version = "1", features = ["derive"] }
serde_json = "1"
```

```rust
// firmware/esp32-hid-rs/crates/kvm-protocol/src/lib.rs
#![no_std]

/// UART protocol between KVMD and ESP32-S3 HID bridge.
///
/// Packet format: [type:1][length:1][payload:0-255][checksum:1]
/// Checksum: sum of all bytes before checksum, masked to u8.

pub const CMD_KEY_DOWN: u8 = 0x01;
pub const CMD_KEY_UP: u8 = 0x02;
pub const CMD_MOUSE_MOVE: u8 = 0x03;
pub const CMD_MOUSE_BUTTON: u8 = 0x04;
pub const CMD_MOUSE_SCROLL: u8 = 0x05;
pub const CMD_RESET: u8 = 0x06;

pub const MAX_PAYLOAD: usize = 255;
```

- [ ] **Step 3: Create kvm-hid crate**

```toml
# firmware/esp32-hid-rs/crates/kvm-hid/Cargo.toml
[package]
name = "kvm-hid"
version = "0.1.0"
edition = "2021"

[dependencies]
kvm-protocol = { path = "../kvm-protocol" }
```

```rust
// firmware/esp32-hid-rs/crates/kvm-hid/src/lib.rs
#![no_std]

pub use kvm_protocol;
```

- [ ] **Step 4: Create rust-toolchain.toml**

```toml
# firmware/esp32-hid-rs/rust-toolchain.toml
[toolchain]
channel = "stable"
```

- [ ] **Step 5: Verify workspace compiles**

Run: `cd firmware/esp32-hid-rs && cargo check`
Expected: Compiles with no errors.

- [ ] **Step 6: Commit**

```bash
git add firmware/esp32-hid-rs/
git commit -m "feat(firmware): scaffold Rust workspace with kvm-protocol and kvm-hid crates"
```

---

### Task 2: kvm-protocol — Command type and parser

**Files:**
- Modify: `firmware/esp32-hid-rs/crates/kvm-protocol/src/lib.rs`

- [ ] **Step 1: Define Command enum and Parser**

```rust
// firmware/esp32-hid-rs/crates/kvm-protocol/src/lib.rs
#![no_std]

pub const CMD_KEY_DOWN: u8 = 0x01;
pub const CMD_KEY_UP: u8 = 0x02;
pub const CMD_MOUSE_MOVE: u8 = 0x03;
pub const CMD_MOUSE_BUTTON: u8 = 0x04;
pub const CMD_MOUSE_SCROLL: u8 = 0x05;
pub const CMD_RESET: u8 = 0x06;

pub const MAX_PAYLOAD: usize = 255;
pub const HEADER_SIZE: usize = 2;
pub const CHECKSUM_SIZE: usize = 1;
pub const MAX_PACKET_SIZE: usize = HEADER_SIZE + MAX_PAYLOAD + CHECKSUM_SIZE;

#[derive(Debug, Clone, PartialEq)]
pub enum Command {
    KeyDown { modifier: u8, keycode: u8 },
    KeyUp,
    MouseMove { dx: i16, dy: i16 },
    MouseButton { buttons: u8 },
    MouseScroll { delta: i8 },
    Reset,
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum ParseState {
    Type,
    Length,
    Payload,
    Checksum,
}

pub struct Parser {
    state: ParseState,
    cmd_type: u8,
    length: u8,
    payload: [u8; MAX_PAYLOAD],
    payload_idx: u8,
    running_sum: u8,
}

impl Parser {
    pub fn new() -> Self {
        Self {
            state: ParseState::Type,
            cmd_type: 0,
            length: 0,
            payload: [0; MAX_PAYLOAD],
            payload_idx: 0,
            running_sum: 0,
        }
    }

    /// Feed a single byte. Returns Some(Command) when a complete valid packet is parsed.
    pub fn feed(&mut self, byte: u8) -> Option<Command> {
        match self.state {
            ParseState::Type => {
                self.cmd_type = byte;
                self.running_sum = byte;
                self.state = ParseState::Length;
                None
            }
            ParseState::Length => {
                self.length = byte;
                self.running_sum = self.running_sum.wrapping_add(byte);
                self.payload_idx = 0;
                self.state = if byte == 0 {
                    ParseState::Checksum
                } else {
                    ParseState::Payload
                };
                None
            }
            ParseState::Payload => {
                self.payload[self.payload_idx as usize] = byte;
                self.payload_idx += 1;
                self.running_sum = self.running_sum.wrapping_add(byte);
                if self.payload_idx >= self.length {
                    self.state = ParseState::Checksum;
                }
                None
            }
            ParseState::Checksum => {
                self.state = ParseState::Type;
                if byte == self.running_sum {
                    self.decode_command()
                } else {
                    None
                }
            }
        }
    }

    fn decode_command(&self) -> Option<Command> {
        match self.cmd_type {
            CMD_KEY_DOWN if self.length >= 2 => Some(Command::KeyDown {
                modifier: self.payload[0],
                keycode: self.payload[1],
            }),
            CMD_KEY_UP => Some(Command::KeyUp),
            CMD_MOUSE_MOVE if self.length >= 4 => {
                let dx = i16::from_le_bytes([self.payload[0], self.payload[1]]);
                let dy = i16::from_le_bytes([self.payload[2], self.payload[3]]);
                Some(Command::MouseMove { dx, dy })
            }
            CMD_MOUSE_BUTTON if self.length >= 1 => {
                Some(Command::MouseButton { buttons: self.payload[0] })
            }
            CMD_MOUSE_SCROLL if self.length >= 1 => {
                Some(Command::MouseScroll { delta: self.payload[0] as i8 })
            }
            CMD_RESET => Some(Command::Reset),
            _ => None,
        }
    }
}

impl Default for Parser {
    fn default() -> Self { Self::new() }
}

/// Compute checksum: sum of all bytes, masked to u8.
pub fn checksum(data: &[u8]) -> u8 {
    data.iter().fold(0u8, |acc, &b| acc.wrapping_add(b))
}

/// Build a protocol packet. Returns the number of bytes written to buf.
/// Returns 0 if buf is too small.
pub fn build_packet(buf: &mut [u8], cmd: &Command) -> usize {
    let (cmd_type, payload_data, payload_len) = match cmd {
        Command::KeyDown { modifier, keycode } => {
            (CMD_KEY_DOWN, [*modifier, *keycode, 0, 0], 2)
        }
        Command::KeyUp => (CMD_KEY_UP, [0; 4], 0),
        Command::MouseMove { dx, dy } => {
            let dxb = dx.to_le_bytes();
            let dyb = dy.to_le_bytes();
            (CMD_MOUSE_MOVE, [dxb[0], dxb[1], dyb[0], dyb[1]], 4)
        }
        Command::MouseButton { buttons } => {
            (CMD_MOUSE_BUTTON, [*buttons, 0, 0, 0], 1)
        }
        Command::MouseScroll { delta } => {
            (CMD_MOUSE_SCROLL, [*delta as u8, 0, 0, 0], 1)
        }
        Command::Reset => (CMD_RESET, [0; 4], 0),
    };

    let total = HEADER_SIZE + payload_len + CHECKSUM_SIZE;
    if buf.len() < total {
        return 0;
    }

    buf[0] = cmd_type;
    buf[1] = payload_len as u8;
    for i in 0..payload_len {
        buf[2 + i] = payload_data[i];
    }
    buf[2 + payload_len] = checksum(&buf[..2 + payload_len]);
    total
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_parse_key_down() {
        let mut parser = Parser::new();
        // CMD_KEY_DOWN, length=2, modifier=0x00, keycode=0x04, checksum
        let pkt = [0x01, 0x02, 0x00, 0x04, 0x07];
        let mut result = None;
        for &b in &pkt {
            result = parser.feed(b).or(result);
        }
        assert_eq!(result, Some(Command::KeyDown { modifier: 0, keycode: 4 }));
    }

    #[test]
    fn test_parse_reset() {
        let mut parser = Parser::new();
        // CMD_RESET, length=0, checksum
        let pkt = [0x06, 0x00, 0x06];
        let mut result = None;
        for &b in &pkt {
            result = parser.feed(b).or(result);
        }
        assert_eq!(result, Some(Command::Reset));
    }

    #[test]
    fn test_parse_mouse_move() {
        let mut parser = Parser::new();
        // CMD_MOUSE_MOVE, length=4, dx=-100 (LE), dy=50 (LE), checksum
        let dx: i16 = -100;
        let dy: i16 = 50;
        let dxb = dx.to_le_bytes();
        let dyb = dy.to_le_bytes();
        let mut pkt = [0x03, 0x04, dxb[0], dxb[1], dyb[0], dyb[1], 0x00];
        pkt[6] = checksum(&pkt[..6]);
        let mut result = None;
        for &b in &pkt {
            result = parser.feed(b).or(result);
        }
        assert_eq!(result, Some(Command::MouseMove { dx: -100, dy: 50 }));
    }

    #[test]
    fn test_bad_checksum() {
        let mut parser = Parser::new();
        let pkt = [0x01, 0x02, 0x00, 0x04, 0xFF]; // bad checksum
        let mut result = None;
        for &b in &pkt {
            result = parser.feed(b).or(result);
        }
        assert_eq!(result, None);
    }

    #[test]
    fn test_build_roundtrip() {
        let cmd = Command::KeyDown { modifier: 0x02, keycode: 0x04 };
        let mut buf = [0u8; MAX_PACKET_SIZE];
        let len = build_packet(&mut buf, &cmd);
        assert!(len > 0);

        let mut parser = Parser::new();
        let mut result = None;
        for &b in &buf[..len] {
            result = parser.feed(b).or(result);
        }
        assert_eq!(result, Some(cmd));
    }

    #[test]
    fn test_build_roundtrip_all_commands() {
        let commands = [
            Command::KeyDown { modifier: 0x02, keycode: 0x04 },
            Command::KeyUp,
            Command::MouseMove { dx: -100, dy: 50 },
            Command::MouseButton { buttons: 0x03 },
            Command::MouseScroll { delta: -1 },
            Command::Reset,
        ];
        for cmd in &commands {
            let mut buf = [0u8; MAX_PACKET_SIZE];
            let len = build_packet(&mut buf, cmd);
            assert!(len > 0, "build_packet failed for {:?}", cmd);

            let mut parser = Parser::new();
            let mut result = None;
            for &b in &buf[..len] {
                result = parser.feed(b).or(result);
            }
            assert_eq!(result.as_ref(), Some(cmd), "roundtrip failed for {:?}", cmd);
        }
    }
}
```

- [ ] **Step 2: Run tests**

Run: `cd firmware/esp32-hid-rs && cargo test -p kvm-protocol`
Expected: All 6 tests pass.

- [ ] **Step 3: Commit**

```bash
git add firmware/esp32-hid-rs/crates/kvm-protocol/
git commit -m "feat(firmware): kvm-protocol crate — parser, builder, command types with tests"
```

---

### Task 3: Test vector generation and cross-validation

**Files:**
- Create: `scripts/generate-test-vectors.py`
- Create: `firmware/esp32-hid-rs/test-vectors/protocol.json`
- Modify: `firmware/esp32-hid-rs/crates/kvm-protocol/Cargo.toml` (add serde dev-dep)
- Modify: `firmware/esp32-hid-rs/crates/kvm-protocol/src/lib.rs` (add cross-validation tests)

- [ ] **Step 1: Create test vector generation script**

```python
#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# ///
"""Generate test vectors from protocol.py for Rust cross-validation."""
import json
import struct
import sys
import os

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'software', 'sim'))
from protocol import build_packet, CMD_KEY_DOWN, CMD_KEY_UP, CMD_MOUSE_MOVE, CMD_MOUSE_BUTTON, CMD_MOUSE_SCROLL, CMD_RESET

vectors = {
    "parse": [
        {
            "input": list(build_packet(CMD_KEY_DOWN, bytes([0x00, 0x04]))),
            "expected": {"type": "KeyDown", "modifier": 0, "keycode": 4}
        },
        {
            "input": list(build_packet(CMD_KEY_DOWN, bytes([0x02, 0x1A]))),
            "expected": {"type": "KeyDown", "modifier": 2, "keycode": 26}
        },
        {
            "input": list(build_packet(CMD_KEY_UP, b"")),
            "expected": {"type": "KeyUp"}
        },
        {
            "input": list(build_packet(CMD_MOUSE_MOVE, struct.pack("<hh", -100, 50))),
            "expected": {"type": "MouseMove", "dx": -100, "dy": 50}
        },
        {
            "input": list(build_packet(CMD_MOUSE_MOVE, struct.pack("<hh", 0, 0))),
            "expected": {"type": "MouseMove", "dx": 0, "dy": 0}
        },
        {
            "input": list(build_packet(CMD_MOUSE_MOVE, struct.pack("<hh", 32767, -32768))),
            "expected": {"type": "MouseMove", "dx": 32767, "dy": -32768}
        },
        {
            "input": list(build_packet(CMD_MOUSE_BUTTON, bytes([0x01]))),
            "expected": {"type": "MouseButton", "buttons": 1}
        },
        {
            "input": list(build_packet(CMD_MOUSE_BUTTON, bytes([0x07]))),
            "expected": {"type": "MouseButton", "buttons": 7}
        },
        {
            "input": list(build_packet(CMD_MOUSE_SCROLL, bytes([0x01]))),
            "expected": {"type": "MouseScroll", "delta": 1}
        },
        {
            "input": list(build_packet(CMD_MOUSE_SCROLL, bytes([0xFF]))),
            "expected": {"type": "MouseScroll", "delta": -1}
        },
        {
            "input": list(build_packet(CMD_RESET, b"")),
            "expected": {"type": "Reset"}
        },
    ],
    "build": [
        {
            "command": {"type": "KeyDown", "modifier": 0, "keycode": 4},
            "expected": list(build_packet(CMD_KEY_DOWN, bytes([0x00, 0x04])))
        },
        {
            "command": {"type": "KeyUp"},
            "expected": list(build_packet(CMD_KEY_UP, b""))
        },
        {
            "command": {"type": "MouseMove", "dx": -100, "dy": 50},
            "expected": list(build_packet(CMD_MOUSE_MOVE, struct.pack("<hh", -100, 50)))
        },
        {
            "command": {"type": "MouseButton", "buttons": 3},
            "expected": list(build_packet(CMD_MOUSE_BUTTON, bytes([0x03])))
        },
        {
            "command": {"type": "MouseScroll", "delta": -1},
            "expected": list(build_packet(CMD_MOUSE_SCROLL, bytes([0xFF])))
        },
        {
            "command": {"type": "Reset"},
            "expected": list(build_packet(CMD_RESET, b""))
        },
    ]
}

out_path = os.path.join(os.path.dirname(__file__), '..', 'firmware', 'esp32-hid-rs', 'test-vectors', 'protocol.json')
os.makedirs(os.path.dirname(out_path), exist_ok=True)
with open(out_path, 'w') as f:
    json.dump(vectors, f, indent=2)
print(f"Generated {len(vectors['parse'])} parse + {len(vectors['build'])} build vectors → {out_path}")
```

- [ ] **Step 2: Run the script to generate test vectors**

Run: `uv run scripts/generate-test-vectors.py`
Expected: `Generated 11 parse + 6 build vectors → firmware/esp32-hid-rs/test-vectors/protocol.json`

- [ ] **Step 3: Add cross-validation tests to kvm-protocol**

Add to `firmware/esp32-hid-rs/crates/kvm-protocol/src/lib.rs`, inside `#[cfg(test)] mod tests`:

```rust
    #[cfg(test)]
    mod cross_validation {
        use super::*;
        use serde::Deserialize;

        #[derive(Deserialize)]
        struct TestVectors {
            parse: Vec<ParseVector>,
            build: Vec<BuildVector>,
        }

        #[derive(Deserialize)]
        struct ParseVector {
            input: Vec<u8>,
            expected: serde_json::Value,
        }

        #[derive(Deserialize)]
        struct BuildVector {
            command: serde_json::Value,
            expected: Vec<u8>,
        }

        fn json_to_command(v: &serde_json::Value) -> Command {
            match v["type"].as_str().unwrap() {
                "KeyDown" => Command::KeyDown {
                    modifier: v["modifier"].as_u64().unwrap() as u8,
                    keycode: v["keycode"].as_u64().unwrap() as u8,
                },
                "KeyUp" => Command::KeyUp,
                "MouseMove" => Command::MouseMove {
                    dx: v["dx"].as_i64().unwrap() as i16,
                    dy: v["dy"].as_i64().unwrap() as i16,
                },
                "MouseButton" => Command::MouseButton {
                    buttons: v["buttons"].as_u64().unwrap() as u8,
                },
                "MouseScroll" => Command::MouseScroll {
                    delta: v["delta"].as_i64().unwrap() as i8,
                },
                "Reset" => Command::Reset,
                other => panic!("Unknown command type: {}", other),
            }
        }

        #[test]
        fn test_parse_vectors_from_python() {
            let data: TestVectors = serde_json::from_str(
                include_str!("../../../test-vectors/protocol.json")
            ).unwrap();

            for (i, v) in data.parse.iter().enumerate() {
                let mut parser = Parser::new();
                let mut result = None;
                for &byte in &v.input {
                    result = parser.feed(byte).or(result);
                }
                let expected = json_to_command(&v.expected);
                assert_eq!(result, Some(expected), "Parse vector {} failed", i);
            }
        }

        #[test]
        fn test_build_vectors_match_python() {
            let data: TestVectors = serde_json::from_str(
                include_str!("../../../test-vectors/protocol.json")
            ).unwrap();

            for (i, v) in data.build.iter().enumerate() {
                let cmd = json_to_command(&v.command);
                let mut buf = [0u8; MAX_PACKET_SIZE];
                let len = build_packet(&mut buf, &cmd);
                assert_eq!(&buf[..len], &v.expected[..], "Build vector {} failed for {:?}", i, cmd);
            }
        }
    }
```

- [ ] **Step 4: Run cross-validation tests**

Run: `cd firmware/esp32-hid-rs && cargo test -p kvm-protocol`
Expected: All tests pass including the two cross-validation tests.

- [ ] **Step 5: Commit**

```bash
git add scripts/generate-test-vectors.py firmware/esp32-hid-rs/test-vectors/ firmware/esp32-hid-rs/crates/kvm-protocol/
git commit -m "feat(firmware): cross-validation tests — Python test vectors verified in Rust"
```

---

### Task 4: kvm-hid — HID report generation

**Files:**
- Modify: `firmware/esp32-hid-rs/crates/kvm-hid/src/lib.rs`

- [ ] **Step 1: Implement HID report types and dispatch**

```rust
// firmware/esp32-hid-rs/crates/kvm-hid/src/lib.rs
#![no_std]

use kvm_protocol::Command;

pub const REPORT_ID_KEYBOARD: u8 = 1;
pub const REPORT_ID_MOUSE: u8 = 2;
pub const REPORT_ID_ABS_MOUSE: u8 = 3;

pub const ITF_KEYBOARD: u8 = 0;
pub const ITF_MOUSE: u8 = 1;

#[derive(Debug, Clone, PartialEq)]
pub struct KeyboardReport {
    pub modifier: u8,
    pub keycodes: [u8; 6],
}

impl KeyboardReport {
    pub fn key_down(modifier: u8, keycode: u8) -> Self {
        Self {
            modifier,
            keycodes: [keycode, 0, 0, 0, 0, 0],
        }
    }

    pub fn release() -> Self {
        Self { modifier: 0, keycodes: [0; 6] }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct MouseReport {
    pub buttons: u8,
    pub dx: i8,
    pub dy: i8,
    pub vertical: i8,
    pub horizontal: i8,
}

impl MouseReport {
    pub fn movement(dx: i16, dy: i16) -> Self {
        Self {
            buttons: 0,
            dx: clamp_i8(dx),
            dy: clamp_i8(dy),
            vertical: 0,
            horizontal: 0,
        }
    }

    pub fn buttons(buttons: u8) -> Self {
        Self { buttons, dx: 0, dy: 0, vertical: 0, horizontal: 0 }
    }

    pub fn scroll(delta: i8) -> Self {
        Self { buttons: 0, dx: 0, dy: 0, vertical: delta, horizontal: 0 }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct AbsMouseReport {
    pub buttons: u8,
    pub x: u16,
    pub y: u16,
}

#[derive(Debug, Clone, PartialEq)]
pub enum HidAction {
    Keyboard(KeyboardReport),
    Mouse(MouseReport),
    Reset,
}

/// Translate a protocol Command into a HID action.
pub fn dispatch(cmd: &Command) -> HidAction {
    match cmd {
        Command::KeyDown { modifier, keycode } => {
            HidAction::Keyboard(KeyboardReport::key_down(*modifier, *keycode))
        }
        Command::KeyUp => {
            HidAction::Keyboard(KeyboardReport::release())
        }
        Command::MouseMove { dx, dy } => {
            HidAction::Mouse(MouseReport::movement(*dx, *dy))
        }
        Command::MouseButton { buttons } => {
            HidAction::Mouse(MouseReport::buttons(*buttons))
        }
        Command::MouseScroll { delta } => {
            HidAction::Mouse(MouseReport::scroll(*delta))
        }
        Command::Reset => HidAction::Reset,
    }
}

fn clamp_i8(v: i16) -> i8 {
    if v > 127 { 127 }
    else if v < -128 { -128 }
    else { v as i8 }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_key_down_dispatch() {
        let cmd = Command::KeyDown { modifier: 0x02, keycode: 0x04 };
        match dispatch(&cmd) {
            HidAction::Keyboard(report) => {
                assert_eq!(report.modifier, 0x02);
                assert_eq!(report.keycodes[0], 0x04);
                assert_eq!(report.keycodes[1..], [0; 5]);
            }
            other => panic!("Expected Keyboard, got {:?}", other),
        }
    }

    #[test]
    fn test_key_up_dispatch() {
        let cmd = Command::KeyUp;
        match dispatch(&cmd) {
            HidAction::Keyboard(report) => {
                assert_eq!(report.modifier, 0);
                assert_eq!(report.keycodes, [0; 6]);
            }
            other => panic!("Expected Keyboard, got {:?}", other),
        }
    }

    #[test]
    fn test_mouse_move_clamp() {
        let cmd = Command::MouseMove { dx: 200, dy: -200 };
        match dispatch(&cmd) {
            HidAction::Mouse(report) => {
                assert_eq!(report.dx, 127);
                assert_eq!(report.dy, -128);
            }
            other => panic!("Expected Mouse, got {:?}", other),
        }
    }

    #[test]
    fn test_mouse_move_normal() {
        let cmd = Command::MouseMove { dx: 10, dy: -5 };
        match dispatch(&cmd) {
            HidAction::Mouse(report) => {
                assert_eq!(report.dx, 10);
                assert_eq!(report.dy, -5);
                assert_eq!(report.buttons, 0);
            }
            other => panic!("Expected Mouse, got {:?}", other),
        }
    }

    #[test]
    fn test_mouse_button_dispatch() {
        let cmd = Command::MouseButton { buttons: 0x05 };
        match dispatch(&cmd) {
            HidAction::Mouse(report) => {
                assert_eq!(report.buttons, 0x05);
                assert_eq!(report.dx, 0);
                assert_eq!(report.dy, 0);
            }
            other => panic!("Expected Mouse, got {:?}", other),
        }
    }

    #[test]
    fn test_mouse_scroll_dispatch() {
        let cmd = Command::MouseScroll { delta: -3 };
        match dispatch(&cmd) {
            HidAction::Mouse(report) => {
                assert_eq!(report.vertical, -3);
                assert_eq!(report.buttons, 0);
            }
            other => panic!("Expected Mouse, got {:?}", other),
        }
    }

    #[test]
    fn test_reset_dispatch() {
        let cmd = Command::Reset;
        assert_eq!(dispatch(&cmd), HidAction::Reset);
    }

    #[test]
    fn test_clamp_i8() {
        assert_eq!(clamp_i8(0), 0);
        assert_eq!(clamp_i8(127), 127);
        assert_eq!(clamp_i8(128), 127);
        assert_eq!(clamp_i8(1000), 127);
        assert_eq!(clamp_i8(-128), -128);
        assert_eq!(clamp_i8(-129), -128);
        assert_eq!(clamp_i8(-1000), -128);
    }
}
```

- [ ] **Step 2: Run tests**

Run: `cd firmware/esp32-hid-rs && cargo test -p kvm-hid`
Expected: All 8 tests pass.

- [ ] **Step 3: Commit**

```bash
git add firmware/esp32-hid-rs/crates/kvm-hid/
git commit -m "feat(firmware): kvm-hid crate — HID report generation with tests"
```

---

### Task 5: mise tasks for firmware

**Files:**
- Modify: `mise.toml`

- [ ] **Step 1: Add firmware tasks**

Add to `mise.toml`:

```toml
[tasks."firmware:test"]
description = "Run Rust firmware unit tests (native x86)"
run = "cd {{config_root}}/firmware/esp32-hid-rs && cargo test"

[tasks."firmware:vectors"]
description = "Regenerate test vectors from Python protocol.py"
run = "uv run {{config_root}}/scripts/generate-test-vectors.py"
```

- [ ] **Step 2: Verify tasks work**

Run: `mise run firmware:test`
Expected: All tests pass (kvm-protocol + kvm-hid).

Run: `mise run firmware:vectors`
Expected: Test vectors regenerated.

- [ ] **Step 3: Commit**

```bash
git add mise.toml
git commit -m "feat: add mise firmware:test and firmware:vectors tasks"
```
