# ESP32-S3 HID Firmware — Rust Rewrite

## Overview

Replace the 763-line C firmware (`firmware/esp32-hid/`) with a Rust workspace (`firmware/esp32-hid-rs/`). Platform-independent protocol and HID crates testable on x86, ESP-IDF binary for the target.

## Workspace

```
firmware/esp32-hid-rs/
├── Cargo.toml                    # workspace root
├── crates/
│   ├── kvm-protocol/             # no_std, 0 dependencies
│   │   ├── Cargo.toml
│   │   └── src/lib.rs
│   ├── kvm-hid/                  # no_std, depends on kvm-protocol
│   │   ├── Cargo.toml
│   │   └── src/lib.rs
│   └── kvm-firmware/             # std, esp-idf-hal + TinyUSB FFI
│       ├── Cargo.toml
│       ├── build.rs
│       └── src/main.rs
├── test-vectors/
│   └── protocol.json             # generated from Python protocol.py
└── sdkconfig.defaults
```

## Crate: `kvm-protocol`

`#![no_std]`, zero external dependencies.

### Types

```rust
#[derive(Debug, Clone, PartialEq)]
pub enum Command {
    KeyDown { modifier: u8, keycode: u8 },
    KeyUp,
    MouseMove { dx: i16, dy: i16 },
    MouseButton { buttons: u8 },
    MouseScroll { delta: i8 },
    Reset,
}
```

### Constants

```rust
pub const CMD_KEY_DOWN: u8 = 0x01;
pub const CMD_KEY_UP: u8 = 0x02;
pub const CMD_MOUSE_MOVE: u8 = 0x03;
pub const CMD_MOUSE_BUTTON: u8 = 0x04;
pub const CMD_MOUSE_SCROLL: u8 = 0x05;
pub const CMD_RESET: u8 = 0x06;

pub const MAX_PAYLOAD: usize = 255;
pub const HEADER_SIZE: usize = 2;
pub const CHECKSUM_SIZE: usize = 1;
```

### Parser

State machine matching the C implementation exactly:

```rust
pub struct Parser {
    state: ParseState,
    cmd_type: u8,
    length: u8,
    payload: [u8; MAX_PAYLOAD],
    payload_idx: u8,
    running_sum: u8,
}

impl Parser {
    pub fn new() -> Self;
    pub fn feed(&mut self, byte: u8) -> Option<Command>;
}
```

`feed()` returns `Some(Command)` when a complete valid packet is parsed, `None` otherwise. On checksum mismatch, silently resets (matches C behavior).

### Packet Builder

```rust
pub fn build_packet(cmd: &Command) -> ArrayVec<u8, 260>;
pub fn checksum(data: &[u8]) -> u8;
```

`ArrayVec` from the `arrayvec` crate (no_std compatible, single dependency) or a fixed-size buffer with length.

### Wire Format

Identical to the Python `protocol.py` and C `protocol.{h,c}`:

```
[type:1][length:1][payload:0-255][checksum:1]
```

- Checksum = sum of all preceding bytes, truncated to u8
- KEY_DOWN payload: `[modifier:1][keycode:1]`
- KEY_UP payload: empty
- MOUSE_MOVE payload: `[dx:i16 LE][dy:i16 LE]`
- MOUSE_BUTTON payload: `[buttons:1]`
- MOUSE_SCROLL payload: `[delta:i8]`
- RESET payload: empty

## Crate: `kvm-hid`

`#![no_std]`, depends on `kvm-protocol`.

### Report Types

```rust
pub struct KeyboardReport {
    pub modifier: u8,
    pub keycodes: [u8; 6],
}

pub struct MouseReport {
    pub buttons: u8,
    pub dx: i8,
    pub dy: i8,
    pub vertical: i8,
    pub horizontal: i8,
}

pub struct AbsMouseReport {
    pub buttons: u8,
    pub x: u16,
    pub y: u16,
}
```

### Dispatch

```rust
pub enum HidAction {
    Keyboard(KeyboardReport),
    KeyboardRelease,
    Mouse(MouseReport),
    AbsMouse(AbsMouseReport),
    Reset, // release all keys and buttons
    Unknown(u8),
}

pub fn dispatch(cmd: &Command) -> HidAction;
```

### Clamping

```rust
fn clamp_i8(v: i16) -> i8; // [-128, 127]
```

### Report Serialization

Each report type implements:

```rust
impl KeyboardReport {
    pub fn to_bytes(&self) -> [u8; 8]; // modifier + reserved + 6 keycodes
}

impl MouseReport {
    pub fn to_bytes(&self) -> [u8; 5]; // buttons, dx, dy, vertical, horizontal
}

impl AbsMouseReport {
    pub fn to_bytes(&self) -> [u8; 5]; // buttons, x_lo, x_hi, y_lo, y_hi
}
```

## Crate: `kvm-firmware`

`std` mode, targets `xtensa-esp32s3-espidf`.

### Dependencies

```toml
[dependencies]
kvm-protocol = { path = "../kvm-protocol" }
kvm-hid = { path = "../kvm-hid" }
esp-idf-hal = "0.44"
esp-idf-svc = "0.49"
log = "0.4"
esp-idf-sys = { version = "0.35", features = ["binstart"] }
```

### UART

```rust
use esp_idf_hal::uart::{UartDriver, config::Config};
use esp_idf_hal::gpio;

let uart = UartDriver::new(
    peripherals.uart1,
    gpio::PinDriver::output(peripherals.pins.gpio17)?,
    gpio::PinDriver::input(peripherals.pins.gpio18)?,
    Option::<gpio::AnyIOPin>::None,
    Option::<gpio::AnyIOPin>::None,
    &Config::new().baudrate(Hertz(115_200)),
)?;
```

### TinyUSB FFI

Manual `extern "C"` bindings (not full bindgen — only 6 functions needed):

```rust
extern "C" {
    fn tud_hid_n_ready(itf: u8) -> bool;
    fn tud_hid_n_keyboard_report(itf: u8, report_id: u8, modifier: u8, keycodes: *const u8);
    fn tud_hid_n_mouse_report(itf: u8, report_id: u8, buttons: u8, dx: i8, dy: i8, vertical: i8, horizontal: i8);
    fn tud_hid_n_report(itf: u8, report_id: u8, report: *const u8, len: u16);
}
```

### USB Descriptors

Port `usb_descriptors.c` to Rust `static` arrays with `#[no_mangle]` callback functions:

```rust
#[no_mangle]
pub extern "C" fn tud_hid_get_report_cb(...) -> u16 { 0 }

#[no_mangle]
pub extern "C" fn tud_hid_set_report_cb(...) { /* log LED state */ }

#[no_mangle]
pub extern "C" fn tud_descriptor_device_cb() -> *const u8 { ... }

#[no_mangle]
pub extern "C" fn tud_descriptor_configuration_cb(_index: u8) -> *const u8 { ... }

#[no_mangle]
pub extern "C" fn tud_descriptor_string_cb(_index: u8, _langid: u16) -> *const u16 { ... }
```

### Main Loop

```rust
fn main() -> Result<()> {
    esp_idf_svc::log::EspLogger::initialize_default();
    let peripherals = Peripherals::take()?;

    // UART setup
    let uart = /* ... */;

    // TinyUSB init
    unsafe { tinyusb_driver_install(&cfg) };

    // Channel
    let (tx, rx) = std::sync::mpsc::channel::<Command>();

    // UART rx thread
    std::thread::spawn(move || {
        let mut parser = Parser::new();
        let mut buf = [0u8; 128];
        loop {
            let n = uart.read(&mut buf, BLOCK_20MS).unwrap_or(0);
            for &byte in &buf[..n] {
                if let Some(cmd) = parser.feed(byte) {
                    let _ = tx.send(cmd);
                }
            }
        }
    });

    // HID dispatch (main thread)
    for cmd in rx {
        match dispatch(&cmd) {
            HidAction::Keyboard(report) => { /* tud_hid_n_keyboard_report */ }
            HidAction::Mouse(report) => { /* tud_hid_n_mouse_report */ }
            // ...
        }
    }

    Ok(())
}
```

## Test Vectors

### Generation

`scripts/generate-test-vectors.py`:

```python
#!/usr/bin/env python3
"""Generate test vectors from protocol.py for Rust cross-validation."""
import json, sys
sys.path.insert(0, 'software/sim')
from protocol import *

vectors = {
    "parse": [
        {"input": list(build_packet(CMD_KEY_DOWN, bytes([0x02, 0x04]))),
         "expected": {"type": "KeyDown", "modifier": 2, "keycode": 4}},
        # ... all command types
    ],
    "build": [
        {"command": {"type": "KeyDown", "modifier": 2, "keycode": 4},
         "expected": list(build_packet(CMD_KEY_DOWN, bytes([0x02, 0x04])))},
        # ... all command types
    ],
}

json.dump(vectors, open('firmware/esp32-hid-rs/test-vectors/protocol.json', 'w'), indent=2)
```

### Rust Tests

```rust
#[cfg(test)]
mod cross_validation {
    use super::*;

    #[derive(Deserialize)]
    struct ParseVector { input: Vec<u8>, expected: serde_json::Value }

    #[test]
    fn test_parse_vectors() {
        let data: TestVectors = serde_json::from_str(include_str!("../../test-vectors/protocol.json")).unwrap();
        for v in &data.parse {
            let mut parser = Parser::new();
            let mut result = None;
            for &byte in &v.input {
                result = parser.feed(byte).or(result);
            }
            assert!(result.is_some());
            // verify command matches expected
        }
    }
}
```

## Build + CI

### mise tasks

```toml
[tasks."firmware:test"]
description = "Run protocol + HID unit tests (native x86)"
run = "cd firmware/esp32-hid-rs && cargo test"

[tasks."firmware:build"]
description = "Build ESP32-S3 firmware"
run = """
cd firmware/esp32-hid-rs
cargo build --target xtensa-esp32s3-espidf -p kvm-firmware --release
"""

[tasks."firmware:flash"]
description = "Flash firmware to ESP32-S3"
run = """
cd firmware/esp32-hid-rs
espflash flash target/xtensa-esp32s3-espidf/release/kvm-firmware
"""

[tasks."firmware:vectors"]
description = "Regenerate test vectors from Python protocol.py"
run = "uv run scripts/generate-test-vectors.py"
```

### CI pipeline

```yaml
firmware-test:
  stage: test
  image: rust:latest
  script:
    - cd firmware/esp32-hid-rs
    - cargo test -p kvm-protocol -p kvm-hid
```

## Migration

- Rust firmware lives at `firmware/esp32-hid-rs/`
- C firmware remains at `firmware/esp32-hid/` until Rust version is validated on hardware
- Delete C version once Rust firmware passes hardware testing
