//! kvm-bridge — UART protocol → QMP input injection + HID logging
//!
//! Replaces hid_qemu_bridge.py with Rust:
//!   KVMD → UART → [this binary] → QMP → QEMU VM
//!                                → HID report logs (stderr)

use std::io::{BufRead, BufReader, Write};
use std::os::unix::net::UnixStream;

use clap::Parser;
use serde_json::{json, Value};

use kvm_sim::{HidSink, open_uart, run_loop};

#[derive(Parser)]
#[command(name = "kvm-bridge", about = "ESP32 HID → QEMU QMP bridge (Rust)")]
struct Args {
    #[arg(long)]
    uart: String,
    #[arg(long)]
    qmp: String,
    #[arg(long, default_value = "115200")]
    baud: u32,
}

/// HID keycode → QEMU qcode name (common keys)
fn hid_to_qcode(keycode: u8) -> Option<&'static str> {
    match keycode {
        0x04 => Some("a"), 0x05 => Some("b"), 0x06 => Some("c"), 0x07 => Some("d"),
        0x08 => Some("e"), 0x09 => Some("f"), 0x0A => Some("g"), 0x0B => Some("h"),
        0x0C => Some("i"), 0x0D => Some("j"), 0x0E => Some("k"), 0x0F => Some("l"),
        0x10 => Some("m"), 0x11 => Some("n"), 0x12 => Some("o"), 0x13 => Some("p"),
        0x14 => Some("q"), 0x15 => Some("r"), 0x16 => Some("s"), 0x17 => Some("t"),
        0x18 => Some("u"), 0x19 => Some("v"), 0x1A => Some("w"), 0x1B => Some("x"),
        0x1C => Some("y"), 0x1D => Some("z"),
        0x1E => Some("1"), 0x1F => Some("2"), 0x20 => Some("3"), 0x21 => Some("4"),
        0x22 => Some("5"), 0x23 => Some("6"), 0x24 => Some("7"), 0x25 => Some("8"),
        0x26 => Some("9"), 0x27 => Some("0"),
        0x28 => Some("ret"), 0x29 => Some("esc"), 0x2A => Some("backspace"),
        0x2B => Some("tab"), 0x2C => Some("spc"),
        0x2D => Some("minus"), 0x2E => Some("equal"),
        0x2F => Some("bracket_left"), 0x30 => Some("bracket_right"),
        0x31 => Some("backslash"), 0x33 => Some("semicolon"),
        0x34 => Some("apostrophe"), 0x35 => Some("grave_accent"),
        0x36 => Some("comma"), 0x37 => Some("dot"), 0x38 => Some("slash"),
        0x39 => Some("caps_lock"),
        0x3A => Some("f1"), 0x3B => Some("f2"), 0x3C => Some("f3"), 0x3D => Some("f4"),
        0x3E => Some("f5"), 0x3F => Some("f6"), 0x40 => Some("f7"), 0x41 => Some("f8"),
        0x42 => Some("f9"), 0x43 => Some("f10"), 0x44 => Some("f11"), 0x45 => Some("f12"),
        0x49 => Some("insert"), 0x4A => Some("home"), 0x4B => Some("pgup"),
        0x4C => Some("delete"), 0x4D => Some("end"), 0x4E => Some("pgdn"),
        0x4F => Some("right"), 0x50 => Some("left"), 0x51 => Some("down"), 0x52 => Some("up"),
        0xE0 => Some("ctrl"), 0xE1 => Some("shift"), 0xE2 => Some("alt"), 0xE3 => Some("meta_l"),
        _ => None,
    }
}

/// HID modifier bits → QEMU qcode key events
fn modifier_to_events(modifier: u8, down: bool) -> Vec<Value> {
    let mut events = Vec::new();
    let mods = [
        (0x01, "ctrl"), (0x02, "shift"), (0x04, "alt"), (0x08, "meta_l"),
    ];
    for (bit, qcode) in &mods {
        if modifier & bit != 0 {
            events.push(json!({"type": "key", "data": {"down": down, "key": {"type": "qcode", "data": qcode}}}));
        }
    }
    events
}

/// QEMU mouse button mapping
fn mouse_button_mask(buttons: u8) -> Vec<Value> {
    let mut events = Vec::new();
    let btns = [(0x01, 0), (0x02, 2), (0x04, 1)]; // left=0, right=2, middle=1
    for (bit, qemu_btn) in &btns {
        events.push(json!({
            "type": "btn",
            "data": {"down": buttons & bit != 0, "button": qemu_btn}
        }));
    }
    events
}

struct QmpBridge {
    stream: UnixStream,
    reader: BufReader<UnixStream>,
    last_modifier: u8,
    last_keycodes: [u8; 6],
    last_buttons: u8,
}

impl QmpBridge {
    fn connect(path: &str) -> Self {
        let stream = UnixStream::connect(path).unwrap_or_else(|e| {
            eprintln!("[kvm-bridge] Failed to connect to QMP {}: {}", path, e);
            std::process::exit(1);
        });
        let reader = BufReader::new(stream.try_clone().unwrap());
        let mut bridge = Self {
            stream,
            reader,
            last_modifier: 0,
            last_keycodes: [0; 6],
            last_buttons: 0,
        };

        // Read greeting
        bridge.read_response();
        // Send qmp_capabilities
        bridge.send_cmd(&json!({"execute": "qmp_capabilities"}));
        bridge.read_response();

        eprintln!("[kvm-bridge] QMP connected: {}", path);
        bridge
    }

    fn send_cmd(&mut self, cmd: &Value) {
        let data = serde_json::to_string(cmd).unwrap() + "\n";
        let _ = self.stream.write_all(data.as_bytes());
        let _ = self.stream.flush();
    }

    fn read_response(&mut self) -> Option<Value> {
        let mut line = String::new();
        match self.reader.read_line(&mut line) {
            Ok(0) | Err(_) => None,
            Ok(_) => serde_json::from_str(&line).ok(),
        }
    }

    fn input_send(&mut self, events: Vec<Value>) {
        if events.is_empty() { return; }
        self.send_cmd(&json!({
            "execute": "input-send-event",
            "arguments": {"events": events}
        }));
        // Read response (don't block on it)
        let _ = self.read_response();
    }
}

impl HidSink for QmpBridge {
    fn keyboard(&mut self, modifier: u8, keycodes: &[u8; 6]) {
        let mut events = Vec::new();

        // Release old modifier bits that are no longer held
        let released_mods = self.last_modifier & !modifier;
        events.extend(modifier_to_events(released_mods, false));

        // Press new modifier bits
        let pressed_mods = modifier & !self.last_modifier;
        events.extend(modifier_to_events(pressed_mods, true));

        // Release old keys
        for &old_key in &self.last_keycodes {
            if old_key != 0 && !keycodes.contains(&old_key) {
                if let Some(qcode) = hid_to_qcode(old_key) {
                    events.push(json!({"type": "key", "data": {"down": false, "key": {"type": "qcode", "data": qcode}}}));
                }
            }
        }

        // Press new keys
        for &new_key in keycodes {
            if new_key != 0 && !self.last_keycodes.contains(&new_key) {
                if let Some(qcode) = hid_to_qcode(new_key) {
                    events.push(json!({"type": "key", "data": {"down": true, "key": {"type": "qcode", "data": qcode}}}));
                }
            }
        }

        self.last_modifier = modifier;
        self.last_keycodes = *keycodes;

        self.input_send(events);
    }

    fn mouse(&mut self, buttons: u8, dx: i8, dy: i8, vertical: i8, _horizontal: i8) {
        let mut events = Vec::new();

        // Button changes
        if buttons != self.last_buttons {
            events.extend(mouse_button_mask(buttons));
            self.last_buttons = buttons;
        }

        // Movement
        if dx != 0 || dy != 0 {
            events.push(json!({"type": "rel", "data": {"axis": "x", "value": dx}}));
            events.push(json!({"type": "rel", "data": {"axis": "y", "value": dy}}));
        }

        // Scroll
        if vertical != 0 {
            events.push(json!({"type": "rel", "data": {"axis": "wheel", "value": vertical}}));
        }

        self.input_send(events);
    }

    fn reset(&mut self) {
        // Release all keys
        let mut events = modifier_to_events(self.last_modifier, false);
        for &key in &self.last_keycodes {
            if key != 0 {
                if let Some(qcode) = hid_to_qcode(key) {
                    events.push(json!({"type": "key", "data": {"down": false, "key": {"type": "qcode", "data": qcode}}}));
                }
            }
        }
        events.extend(mouse_button_mask(0));

        self.last_modifier = 0;
        self.last_keycodes = [0; 6];
        self.last_buttons = 0;

        self.input_send(events);
    }
}

fn main() {
    let args = Args::parse();
    eprintln!("[kvm-bridge] UART: {} @ {} baud", args.uart, args.baud);
    eprintln!("[kvm-bridge] QMP: {}", args.qmp);

    let mut port = open_uart(&args.uart, args.baud);
    let mut sink = QmpBridge::connect(&args.qmp);

    eprintln!("[kvm-bridge] Running: UART → Rust protocol → QMP → QEMU");
    run_loop(&mut port, &mut sink);
}
