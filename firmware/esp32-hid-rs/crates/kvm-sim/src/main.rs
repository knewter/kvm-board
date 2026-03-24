//! kvm-sim — log-only mode (no QEMU, just prints HID reports)

use clap::Parser;
use kvm_sim::{HidSink, open_uart, run_loop};

#[derive(Parser)]
#[command(name = "kvm-sim", about = "ESP32 HID simulator — reads UART, logs HID reports")]
struct Args {
    #[arg(long)]
    uart: String,
    #[arg(long, default_value = "115200")]
    baud: u32,
}

/// Sink that does nothing — logging is handled by run_loop
struct LogOnly;

impl HidSink for LogOnly {
    fn keyboard(&mut self, _modifier: u8, _keycodes: &[u8; 6]) {}
    fn mouse(&mut self, _buttons: u8, _dx: i8, _dy: i8, _vertical: i8, _horizontal: i8) {}
    fn reset(&mut self) {}
}

fn main() {
    let args = Args::parse();
    eprintln!("[kvm-sim] UART: {} @ {} baud", args.uart, args.baud);
    let mut port = open_uart(&args.uart, args.baud);
    eprintln!("[kvm-sim] Connected. Waiting for commands...");
    run_loop(&mut port, &mut LogOnly);
}
