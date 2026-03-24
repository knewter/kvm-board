//! kvm-sim — Native x86 ESP32 HID simulator
//!
//! Reads UART protocol packets from a serial port (or PTY),
//! parses them with kvm-protocol, dispatches with kvm-hid,
//! and logs the resulting HID reports.
//!
//! Plugs into the existing socat/UART simulation pipeline:
//!   KVMD → UART → [this binary] → logged HID reports

use std::io::Read;
use std::time::Duration;

use clap::Parser as ClapParser;
use serialport::SerialPort;

use kvm_hid::{dispatch, HidAction};
use kvm_protocol::Parser;

#[derive(ClapParser)]
#[command(name = "kvm-sim", about = "ESP32 HID simulator — reads UART, logs HID reports")]
struct Args {
    /// Serial port / PTY path (e.g. /dev/pts/5 or socat symlink)
    #[arg(long)]
    uart: String,

    /// Baud rate
    #[arg(long, default_value = "115200")]
    baud: u32,
}

fn main() {
    let args = Args::parse();

    eprintln!("[kvm-sim] Opening UART: {} @ {} baud", args.uart, args.baud);

    let mut port = serialport::new(&args.uart, args.baud)
        .timeout(Duration::from_millis(100))
        .open()
        .unwrap_or_else(|e| {
            eprintln!("[kvm-sim] Failed to open {}: {}", args.uart, e);
            std::process::exit(1);
        });

    eprintln!("[kvm-sim] Connected. Waiting for protocol packets...");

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
                                println!(
                                    "[{:>6}] HID:KB mod={:#04x} keys=[{:#04x},{:#04x},{:#04x},{:#04x},{:#04x},{:#04x}]",
                                    cmd_count,
                                    report.modifier,
                                    report.keycodes[0], report.keycodes[1],
                                    report.keycodes[2], report.keycodes[3],
                                    report.keycodes[4], report.keycodes[5],
                                );
                            }
                            HidAction::Mouse(report) => {
                                println!(
                                    "[{:>6}] HID:MOUSE btn={:#04x} dx={} dy={} scroll={}",
                                    cmd_count,
                                    report.buttons, report.dx, report.dy, report.vertical,
                                );
                            }
                            HidAction::Reset => {
                                println!("[{:>6}] HID:RESET", cmd_count);
                            }
                        }
                    }
                }
            }
            Ok(_) => {} // no data
            Err(ref e) if e.kind() == std::io::ErrorKind::TimedOut => {} // normal
            Err(e) => {
                eprintln!("[kvm-sim] Read error: {}", e);
                break;
            }
        }
    }
}
