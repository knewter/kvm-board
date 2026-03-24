use std::sync::mpsc;
use std::thread;
use std::time::Duration;

use esp_idf_hal::peripherals::Peripherals;
use esp_idf_hal::uart::{self, UartDriver};
use esp_idf_hal::units::Hertz;
use esp_idf_sys as _;
use log::{info, warn};

use kvm_hid::{dispatch, HidAction, KeyboardReport, MouseReport};
use kvm_hid::{ITF_KEYBOARD, ITF_MOUSE, REPORT_ID_KEYBOARD, REPORT_ID_MOUSE};
use kvm_protocol::{Command, Parser};

// --- TinyUSB FFI ---

extern "C" {
    fn tud_hid_n_ready(itf: u8) -> bool;
    fn tud_hid_n_keyboard_report(
        itf: u8,
        report_id: u8,
        modifier: u8,
        keycodes: *const u8,
    );
    fn tud_hid_n_mouse_report(
        itf: u8,
        report_id: u8,
        buttons: u8,
        dx: i8,
        dy: i8,
        vertical: i8,
        horizontal: i8,
    );
}

// --- TinyUSB callbacks (required by the stack) ---

#[no_mangle]
pub extern "C" fn tud_hid_get_report_cb(
    _itf: u8,
    _report_id: u8,
    _report_type: u8,
    _buffer: *mut u8,
    _reqlen: u16,
) -> u16 {
    0
}

#[no_mangle]
pub extern "C" fn tud_hid_set_report_cb(
    itf: u8,
    report_id: u8,
    _report_type: u8,
    buffer: *const u8,
    bufsize: u16,
) {
    if itf == ITF_KEYBOARD && report_id == REPORT_ID_KEYBOARD && bufsize >= 1 {
        let leds = unsafe { *buffer };
        info!(
            "Keyboard LEDs: NumLock={} CapsLock={} ScrollLock={}",
            (leds >> 0) & 1,
            (leds >> 1) & 1,
            (leds >> 2) & 1
        );
    }
}

// --- HID sending ---

fn send_keyboard(report: &KeyboardReport) {
    unsafe {
        if !tud_hid_n_ready(ITF_KEYBOARD) {
            return;
        }
        tud_hid_n_keyboard_report(
            ITF_KEYBOARD,
            REPORT_ID_KEYBOARD,
            report.modifier,
            report.keycodes.as_ptr(),
        );
    }
}

fn send_mouse(report: &MouseReport) {
    unsafe {
        if !tud_hid_n_ready(ITF_MOUSE) {
            return;
        }
        tud_hid_n_mouse_report(
            ITF_MOUSE,
            REPORT_ID_MOUSE,
            report.buttons,
            report.dx,
            report.dy,
            report.vertical,
            report.horizontal,
        );
    }
}

// --- Main ---

fn main() {
    esp_idf_svc::log::EspLogger::initialize_default();

    info!("KVM HID Bridge (Rust) starting");

    let peripherals = Peripherals::take().unwrap();

    // UART1 setup — protocol link to Milk-V Duo S
    let config = uart::config::Config::new().baudrate(Hertz(115_200));
    let uart = UartDriver::new(
        peripherals.uart1,
        peripherals.pins.gpio17, // TX
        peripherals.pins.gpio18, // RX
        Option::<esp_idf_hal::gpio::AnyIOPin>::None,
        Option::<esp_idf_hal::gpio::AnyIOPin>::None,
        &config,
    )
    .expect("Failed to init UART1");

    info!("UART1 init: 115200 baud, TX=GPIO17 RX=GPIO18");

    // Command channel
    let (tx, rx) = mpsc::channel::<Command>();

    // UART receive thread
    thread::spawn(move || {
        let mut parser = Parser::new();
        let mut buf = [0u8; 128];

        loop {
            match uart.read(&mut buf, 20) {
                Ok(n) if n > 0 => {
                    for &byte in &buf[..n] {
                        if let Some(cmd) = parser.feed(byte) {
                            if tx.send(cmd).is_err() {
                                warn!("Command channel closed");
                                return;
                            }
                        }
                    }
                }
                _ => {}
            }
        }
    });

    info!("Tasks started — waiting for commands");

    // HID dispatch (main thread)
    for cmd in rx {
        match dispatch(&cmd) {
            HidAction::Keyboard(report) => send_keyboard(&report),
            HidAction::Mouse(report) => send_mouse(&report),
            HidAction::Reset => {
                send_keyboard(&KeyboardReport::release());
                send_mouse(&MouseReport::buttons(0));
                info!("RESET: all keys and buttons released");
            }
        }
    }
}
