#![no_std]
#![no_main]

extern crate alloc;

use esp_alloc as _;
use embassy_executor::Spawner;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_usb::class::hid::{HidWriter, Config as HidConfig, State as HidState};
use embassy_usb::Builder;
use esp_backtrace as _;
use esp_hal::uart::{Uart, Config as UartConfig};
use esp_hal::otg_fs::{Usb, asynch::{Config as UsbOtgConfig, Driver as UsbDriver}};
use log::info;
use static_cell::StaticCell;
use usbd_hid::descriptor::{KeyboardReport, MouseReport, SerializedDescriptor};

use kvm_hid::{dispatch, HidAction};
use kvm_protocol::{Command, Parser};

// Channel for commands from UART to HID dispatch
static CMD_CHANNEL: Channel<CriticalSectionRawMutex, Command, 16> = Channel::new();

// Custom absolute pointer HID report descriptor
// Matches the C firmware: 3 buttons + 16-bit absolute X,Y [0, 32767]
const ABS_MOUSE_REPORT_DESC: &[u8] = &[
    0x05, 0x01,       // Usage Page (Generic Desktop)
    0x09, 0x02,       // Usage (Mouse)
    0xA1, 0x01,       // Collection (Application)
    0x85, 0x03,       //   Report ID (3)
    // 3 buttons
    0x05, 0x09,       //   Usage Page (Button)
    0x19, 0x01,       //   Usage Minimum (1)
    0x29, 0x03,       //   Usage Maximum (3)
    0x15, 0x00,       //   Logical Minimum (0)
    0x25, 0x01,       //   Logical Maximum (1)
    0x95, 0x03,       //   Report Count (3)
    0x75, 0x01,       //   Report Size (1)
    0x81, 0x02,       //   Input (Data, Var, Abs)
    // Padding
    0x95, 0x01,       //   Report Count (1)
    0x75, 0x05,       //   Report Size (5)
    0x81, 0x01,       //   Input (Const)
    // Absolute X, Y
    0x05, 0x01,       //   Usage Page (Generic Desktop)
    0x09, 0x30,       //   Usage (X)
    0x09, 0x31,       //   Usage (Y)
    0x15, 0x00,       //   Logical Minimum (0)
    0x26, 0xFF, 0x7F, //   Logical Maximum (32767)
    0x35, 0x00,       //   Physical Minimum (0)
    0x46, 0xFF, 0x7F, //   Physical Maximum (32767)
    0x95, 0x02,       //   Report Count (2)
    0x75, 0x10,       //   Report Size (16)
    0x81, 0x02,       //   Input (Data, Var, Abs)
    0xC0,             // End Collection
];

/// UART receive task — reads bytes, parses protocol, sends commands to channel
#[embassy_executor::task]
async fn uart_rx_task(mut uart: Uart<'static, esp_hal::Async>) {
    let mut parser = Parser::new();
    let mut buf = [0u8; 128];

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

/// USB device task — runs the USB stack
#[embassy_executor::task]
async fn usb_task(mut device: embassy_usb::UsbDevice<'static, UsbDriver<'static>>) {
    device.run().await;
}

/// HID dispatch task — receives commands and writes HID reports
#[embassy_executor::task]
async fn hid_dispatch_task(
    mut kb_writer: HidWriter<'static, UsbDriver<'static>, 8>,
    mut mouse_writer: HidWriter<'static, UsbDriver<'static>, 7>,
) {
    loop {
        let cmd = CMD_CHANNEL.receive().await;
        match dispatch(&cmd) {
            HidAction::Keyboard(report) => {
                let data = [
                    report.modifier,
                    0, // reserved
                    report.keycodes[0],
                    report.keycodes[1],
                    report.keycodes[2],
                    report.keycodes[3],
                    report.keycodes[4],
                    report.keycodes[5],
                ];
                let _ = kb_writer.write(&data).await;
            }
            HidAction::Mouse(report) => {
                let data = [
                    report.buttons,
                    report.dx as u8,
                    report.dy as u8,
                    report.vertical as u8,
                    report.horizontal as u8,
                ];
                let _ = mouse_writer.write(&data).await;
            }
            HidAction::Reset => {
                // Release all keys
                let _ = kb_writer.write(&[0u8; 8]).await;
                // Release all buttons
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

    // UART1: protocol link to Milk-V Duo S
    let uart_config = UartConfig::default().with_baudrate(115_200);
    let uart = Uart::new(peripherals.UART1, uart_config)
        .unwrap()
        .with_rx(peripherals.GPIO18)
        .with_tx(peripherals.GPIO17)
        .into_async();

    info!("UART1 init: 115200 baud, TX=GPIO17 RX=GPIO18");

    // USB OTG
    let usb = Usb::new(peripherals.USB0, peripherals.GPIO20, peripherals.GPIO19);
    static EP_OUT_BUF: StaticCell<[u8; 256]> = StaticCell::new();
    let ep_out_buffer = EP_OUT_BUF.init([0u8; 256]);
    let driver = UsbDriver::new(usb, ep_out_buffer, UsbOtgConfig::default());

    // USB device config
    let mut usb_config = embassy_usb::Config::new(0x303A, 0x4004); // Espressif VID
    usb_config.manufacturer = Some("KVM-Board");
    usb_config.product = Some("KVM HID Bridge");
    usb_config.serial_number = Some("KVM-001");
    usb_config.max_power = 100;
    usb_config.composite_with_iads = true;

    // Buffers for USB builder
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

    // Keyboard HID interface (report ID 1)
    static KB_STATE: StaticCell<HidState> = StaticCell::new();
    let kb_config = HidConfig {
        report_descriptor: KeyboardReport::desc(),
        request_handler: None,
        poll_ms: 5,
        max_packet_size: 64,
    };
    let kb_writer = HidWriter::<_, 8>::new(&mut builder, KB_STATE.init(HidState::new()), kb_config);

    // Mouse HID interface (report ID 2 = relative, 3 = absolute)
    static MOUSE_STATE: StaticCell<HidState> = StaticCell::new();
    let mouse_config = HidConfig {
        report_descriptor: MouseReport::desc(),
        request_handler: None,
        poll_ms: 5,
        max_packet_size: 64,
    };
    let mouse_writer = HidWriter::<_, 7>::new(&mut builder, MOUSE_STATE.init(HidState::new()), mouse_config);

    let usb_device = builder.build();

    info!("USB HID composite device configured (keyboard + mouse)");

    // Spawn tasks
    spawner.spawn(usb_task(usb_device)).unwrap();
    spawner.spawn(hid_dispatch_task(kb_writer, mouse_writer)).unwrap();
    spawner.spawn(uart_rx_task(uart)).unwrap();

    info!("Tasks started — waiting for UART commands");
}
