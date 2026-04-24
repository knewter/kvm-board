use serde::Deserialize;
use std::collections::HashMap;
use std::path::{Path, PathBuf};

#[derive(Debug, Deserialize)]
pub struct SimConfig {
    pub pcb_file: PathBuf,
    pub state_file: PathBuf,
    pub socket_dir: PathBuf,
    pub device: Vec<DeviceConfig>,
}

#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum DeviceType {
    Qemu,
    Pipe,
}

impl Default for DeviceType {
    fn default() -> Self {
        DeviceType::Qemu
    }
}

#[derive(Debug, Deserialize)]
pub struct DeviceConfig {
    pub refdes: String,
    pub name: String,
    #[serde(default)]
    pub device_type: DeviceType,
    #[serde(default)]
    pub qemu_bin: String,
    #[serde(default)]
    pub machine: String,
    #[serde(default)]
    pub firmware: PathBuf,
    #[serde(default)]
    pub gdb_port: u16,
    #[serde(default)]
    pub chardevs: HashMap<String, String>,
    pub pin_map: HashMap<String, String>,
    /// Extra QMP sockets for QEMU (e.g. separate HID + ATX control)
    #[serde(default)]
    pub extra_qmp: Vec<String>,
}

impl SimConfig {
    pub fn load(path: &Path) -> Result<Self, Box<dyn std::error::Error>> {
        let content = std::fs::read_to_string(path)?;
        let config: SimConfig = toml::from_str(&content)?;
        Ok(config)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_parse_sim_config() {
        let toml_str = r#"
pcb_file = "hardware/kvm-carrier.kicad_pcb"
state_file = "site/public/pcb/sim-state.json"
socket_dir = "/tmp/kvm-sim"

[[device]]
refdes = "U1"
name = "ESP32-S3"
qemu_bin = "qemu-system-xtensa"
machine = "esp32s3"
firmware = "firmware/esp32-hid-rs/target/xtensa-esp32s3-none-elf/release/kvm-firmware"
gdb_port = 1234

[device.chardevs]
UART1 = "uart1"

[device.pin_map]
UART1_TX = "GPIO17"
UART1_RX = "GPIO18"

[[device]]
refdes = "U2"
name = "Duo S"
qemu_bin = "qemu-system-riscv64"
machine = "virt"
firmware = "iso/tinycore.iso"
gdb_port = 1235

[device.chardevs]
UART0 = "serial0"

[device.pin_map]
UART0_TX = "TX"
UART0_RX = "RX"
"#;
        let config: SimConfig = toml::from_str(toml_str).expect("Failed to parse sim config");

        assert_eq!(
            config.pcb_file,
            PathBuf::from("hardware/kvm-carrier.kicad_pcb")
        );
        assert_eq!(
            config.state_file,
            PathBuf::from("site/public/pcb/sim-state.json")
        );
        assert_eq!(config.socket_dir, PathBuf::from("/tmp/kvm-sim"));
        assert_eq!(config.device.len(), 2);

        let esp = &config.device[0];
        assert_eq!(esp.refdes, "U1");
        assert_eq!(esp.name, "ESP32-S3");
        assert_eq!(esp.qemu_bin, "qemu-system-xtensa");
        assert_eq!(esp.machine, "esp32s3");
        assert_eq!(esp.gdb_port, 1234);
        assert_eq!(esp.chardevs.get("UART1").unwrap(), "uart1");
        assert_eq!(esp.pin_map.get("UART1_TX").unwrap(), "GPIO17");
        assert_eq!(esp.pin_map.get("UART1_RX").unwrap(), "GPIO18");

        let duo = &config.device[1];
        assert_eq!(duo.refdes, "U2");
        assert_eq!(duo.name, "Duo S");
        assert_eq!(duo.qemu_bin, "qemu-system-riscv64");
        assert_eq!(duo.machine, "virt");
        assert_eq!(duo.firmware, PathBuf::from("iso/tinycore.iso"));
        assert_eq!(duo.gdb_port, 1235);
        assert_eq!(duo.chardevs.get("UART0").unwrap(), "serial0");
        assert_eq!(duo.pin_map.get("UART0_TX").unwrap(), "TX");
        assert_eq!(duo.pin_map.get("UART0_RX").unwrap(), "RX");
    }
}
