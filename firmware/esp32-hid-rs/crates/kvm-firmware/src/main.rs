#![no_std]
#![no_main]

extern crate alloc;

use embassy_executor::Spawner;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use esp_alloc as _;
use esp_backtrace as _;
use esp_hal::uart::{Uart, Config as UartConfig};
use log::info;
use static_cell::StaticCell;

use kvm_hid::{dispatch, HidAction};
use kvm_protocol::{Command, Parser};

#[cfg(not(feature = "sim"))]
use embassy_usb::class::hid::{HidWriter, Config as HidConfig, State as HidState};
#[cfg(not(feature = "sim"))]
use embassy_usb::Builder;
#[cfg(not(feature = "sim"))]
use esp_hal::otg_fs::{Usb, asynch::{Config as UsbOtgConfig, Driver as UsbDriver}};
#[cfg(not(feature = "sim"))]
use usbd_hid::descriptor::{KeyboardReport, MouseReport, SerializedDescriptor};

// Command channel: UART rx → HID dispatch
static CMD_CHANNEL: Channel<CriticalSectionRawMutex, Command, 16> = Channel::new();

/// UART receive task — reads bytes, parses protocol, sends commands
#[embassy_executor::task]
async fn uart_rx_task(mut uart: Uart<'static, esp_hal::Async>) {
    let mut parser = Parser::new();
    let mut buf = [0u8; 128];

    info!("UART rx task running");

    loop {
        match uart.read_async(&mut buf).await {
            Ok(n) if n > 0 => {
                for &byte in &buf[..n] {
                    if let Some(cmd) = parser.feed(byte) {
                        CMD_CHANNEL.send(cmd).await;
                    }
                }
            }
            _ => {}
        }
    }
}

// ---- Simulation mode: log HID reports to console ----

#[cfg(feature = "sim")]
#[embassy_executor::task]
async fn hid_sim_task() {
    info!("HID sim task running (USB disabled, logging to console)");
    loop {
        let cmd = CMD_CHANNEL.receive().await;
        match dispatch(&cmd) {
            HidAction::Keyboard(report) => {
                info!(
                    "HID:KB mod={:#04x} keys=[{:#04x},{:#04x},{:#04x},{:#04x},{:#04x},{:#04x}]",
                    report.modifier,
                    report.keycodes[0], report.keycodes[1], report.keycodes[2],
                    report.keycodes[3], report.keycodes[4], report.keycodes[5],
                );
            }
            HidAction::Mouse(report) => {
                info!(
                    "HID:MOUSE btn={:#04x} dx={} dy={} vert={} horiz={}",
                    report.buttons, report.dx, report.dy, report.vertical, report.horizontal,
                );
            }
            HidAction::Reset => {
                info!("HID:RESET all keys and buttons released");
            }
        }
    }
}

// ---- Real USB mode ----

#[cfg(not(feature = "sim"))]
#[embassy_executor::task]
async fn usb_task(mut device: embassy_usb::UsbDevice<'static, UsbDriver<'static>>) {
    device.run().await;
}

#[cfg(not(feature = "sim"))]
#[embassy_executor::task]
async fn hid_dispatch_task(
    mut kb_writer: HidWriter<'static, UsbDriver<'static>, 8>,
    mut mouse_writer: HidWriter<'static, UsbDriver<'static>, 7>,
) {
    info!("HID dispatch task running (USB active)");
    loop {
        let cmd = CMD_CHANNEL.receive().await;
        match dispatch(&cmd) {
            HidAction::Keyboard(report) => {
                let data = [
                    report.modifier, 0,
                    report.keycodes[0], report.keycodes[1], report.keycodes[2],
                    report.keycodes[3], report.keycodes[4], report.keycodes[5],
                ];
                let _ = kb_writer.write(&data).await;
            }
            HidAction::Mouse(report) => {
                let data = [
                    report.buttons,
                    report.dx as u8, report.dy as u8,
                    report.vertical as u8, report.horizontal as u8,
                ];
                let _ = mouse_writer.write(&data).await;
            }
            HidAction::Reset => {
                let _ = kb_writer.write(&[0u8; 8]).await;
                let _ = mouse_writer.write(&[0u8; 5]).await;
                info!("RESET: all keys and buttons released");
            }
        }
    }
}

#[esp_rtos::main]
async fn main(spawner: Spawner) {
    let config = esp_hal::Config::default();
    let peripherals = esp_hal::init(config);
    esp_println::logger::init_logger_from_env();

    info!("KVM HID Bridge (Rust/embassy) starting");
    #[cfg(feature = "sim")]
    info!("*** SIMULATION MODE — USB disabled, HID reports logged to console ***");

    // UART1: protocol link to Milk-V Duo S
    let uart_config = UartConfig::default().with_baudrate(115_200);
    let uart = Uart::new(peripherals.UART1, uart_config)
        .unwrap()
        .with_rx(peripherals.GPIO18)
        .with_tx(peripherals.GPIO17)
        .into_async();

    info!("UART1 init: 115200 baud, TX=GPIO17 RX=GPIO18");

    // Spawn UART rx task (always needed)
    spawner.spawn(uart_rx_task(uart)).unwrap();

    // USB or simulation HID output
    #[cfg(feature = "sim")]
    {
        spawner.spawn(hid_sim_task()).unwrap();
    }

    #[cfg(not(feature = "sim"))]
    {
        let usb = Usb::new(peripherals.USB0, peripherals.GPIO20, peripherals.GPIO19);
        static EP_OUT_BUF: StaticCell<[u8; 256]> = StaticCell::new();
        let ep_out_buffer = EP_OUT_BUF.init([0u8; 256]);
        let driver = UsbDriver::new(usb, ep_out_buffer, UsbOtgConfig::default());

        let mut usb_config = embassy_usb::Config::new(0x303A, 0x4004);
        usb_config.manufacturer = Some("KVM-Board");
        usb_config.product = Some("KVM HID Bridge");
        usb_config.serial_number = Some("KVM-001");
        usb_config.max_power = 100;
        usb_config.composite_with_iads = true;

        static CONFIG_DESC: StaticCell<[u8; 256]> = StaticCell::new();
        static BOS_DESC: StaticCell<[u8; 256]> = StaticCell::new();
        static MSOS_DESC: StaticCell<[u8; 256]> = StaticCell::new();
        static CONTROL_BUF: StaticCell<[u8; 64]> = StaticCell::new();

        let mut builder = Builder::new(
            driver,
            usb_config,
            CONFIG_DESC.init([0; 256]),
            BOS_DESC.init([0; 256]),
            MSOS_DESC.init([0; 256]),
            CONTROL_BUF.init([0; 64]),
        );

        static KB_STATE: StaticCell<HidState> = StaticCell::new();
        let kb_config = HidConfig {
            report_descriptor: KeyboardReport::desc(),
            request_handler: None,
            poll_ms: 5,
            max_packet_size: 64,
        };
        let kb_writer = HidWriter::<_, 8>::new(&mut builder, KB_STATE.init(HidState::new()), kb_config);

        static MOUSE_STATE: StaticCell<HidState> = StaticCell::new();
        let mouse_config = HidConfig {
            report_descriptor: MouseReport::desc(),
            request_handler: None,
            poll_ms: 5,
            max_packet_size: 64,
        };
        let mouse_writer = HidWriter::<_, 7>::new(&mut builder, MOUSE_STATE.init(HidState::new()), mouse_config);

        let usb_device = builder.build();

        spawner.spawn(usb_task(usb_device)).unwrap();
        spawner.spawn(hid_dispatch_task(kb_writer, mouse_writer)).unwrap();
        info!("USB HID composite device configured");
    }

    info!("All tasks started — waiting for UART commands");
}
