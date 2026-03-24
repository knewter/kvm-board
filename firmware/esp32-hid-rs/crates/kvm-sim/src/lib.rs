//! Shared logic for kvm-sim and kvm-bridge.
//!
//! Both read UART protocol, parse with kvm-protocol, dispatch with kvm-hid.
//! The difference: kvm-sim just logs, kvm-bridge also sends QMP to QEMU.

use std::io::Read;
use std::time::Duration;

use kvm_hid::{dispatch, HidAction};
use kvm_protocol::{Command, Parser};
use serialport::SerialPort;

/// What to do with each dispatched HID action
pub trait HidSink {
    fn keyboard(&mut self, modifier: u8, keycodes: &[u8; 6]);
    fn mouse(&mut self, buttons: u8, dx: i8, dy: i8, vertical: i8, horizontal: i8);
    fn reset(&mut self);
}

/// Read UART, parse protocol, dispatch HID actions to the sink
pub fn run_loop(port: &mut Box<dyn SerialPort>, sink: &mut impl HidSink) {
    let mut parser = Parser::new();
    let mut buf = [0u8; 256];
    let mut cmd_count: u64 = 0;

    loop {
        match port.read(&mut buf) {
            Ok(n) if n > 0 => {
                for &byte in &buf[..n] {
                    if let Some(cmd) = parser.feed(byte) {
                        cmd_count += 1;
                        match dispatch(&cmd) {
                            HidAction::Keyboard(report) => {
                                eprintln!(
                                    "[{:>6}] HID:KB mod={:#04x} keys=[{:#04x},{:#04x},{:#04x},{:#04x},{:#04x},{:#04x}]",
                                    cmd_count, report.modifier,
                                    report.keycodes[0], report.keycodes[1], report.keycodes[2],
                                    report.keycodes[3], report.keycodes[4], report.keycodes[5],
                                );
                                sink.keyboard(report.modifier, &report.keycodes);
                            }
                            HidAction::Mouse(report) => {
                                eprintln!(
                                    "[{:>6}] HID:MOUSE btn={:#04x} dx={} dy={} scroll={}",
                                    cmd_count, report.buttons, report.dx, report.dy, report.vertical,
                                );
                                sink.mouse(report.buttons, report.dx, report.dy, report.vertical, report.horizontal);
                            }
                            HidAction::Reset => {
                                eprintln!("[{:>6}] HID:RESET", cmd_count);
                                sink.reset();
                            }
                        }
                    }
                }
            }
            Ok(_) => {}
            Err(ref e) if e.kind() == std::io::ErrorKind::TimedOut => {}
            Err(e) => {
                eprintln!("[kvm] Read error: {}", e);
                break;
            }
        }
    }
}

pub fn open_uart(path: &str, baud: u32) -> Box<dyn SerialPort> {
    serialport::new(path, baud)
        .timeout(Duration::from_millis(100))
        .open()
        .unwrap_or_else(|e| {
            eprintln!("Failed to open {}: {}", path, e);
            std::process::exit(1);
        })
}
