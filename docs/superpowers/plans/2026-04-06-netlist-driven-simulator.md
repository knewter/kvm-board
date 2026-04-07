# Netlist-Driven Board Simulator Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build a Rust orchestrator that reads the PCB netlist, spawns QEMU instances for ESP32-S3 and Duo S, routes UART traffic between them based on net connectivity, and exposes simulation state to an Astro dashboard page.

**Architecture:** New `crates/simulator` workspace member depends on `designgraph` for netlist parsing. Single tokio-based binary spawns QEMU processes, connects to their chardev Unix sockets, and fans out bytes per-net. Writes `sim-state.json` for the Astro UI to poll.

**Tech Stack:** Rust (tokio, serde, tracing), designgraph crate, QEMU (Espressif xtensa + generic riscv64), Astro + DaisyUI + Tailwind

---

## File Structure

### New files

| File | Responsibility |
|------|----------------|
| `crates/simulator/Cargo.toml` | Crate manifest with designgraph, tokio, serde, tracing deps |
| `crates/simulator/src/main.rs` | CLI entry: parse args, load config, build netlist, spawn QEMUs, run event loop |
| `crates/simulator/src/config.rs` | Parse `hardware/sim.toml` into typed structs |
| `crates/simulator/src/netlist.rs` | Extract net-to-pins map from DesignGraph, resolve chardev-to-net wiring |
| `crates/simulator/src/qemu.rs` | Spawn QEMU process with chardev sockets + GDB port, GDB release, QMP shutdown |
| `crates/simulator/src/router.rs` | Per-net tokio tasks: read from one endpoint, fan-out to all others |
| `crates/simulator/src/peripheral.rs` | `Peripheral` trait definition (no implementations yet) |
| `crates/simulator/src/state.rs` | Collect traffic stats per net, serialize to JSON, write to disk periodically |
| `hardware/sim.toml` | Simulation config: PCB file path, device definitions, chardev/pin mappings |
| `site/src/pages/simulator.astro` | Dashboard page polling `sim-state.json` |

### Modified files

| File | Change |
|------|--------|
| `Cargo.toml` (root) | Add `"crates/simulator"` to workspace members |
| `crates/designgraph/src/import/kicad_pcb.rs` | Add `load_kicad_pcb_pad_nets()` to parse pad-to-net assignments from footprint blocks |
| `mise.toml` | Add `sim:board` and `sim:dev` tasks |
| `site/src/layouts/Layout.astro` | Add "Simulator" nav link |

---

## Task 1: Fix designgraph PCB importer — pad-to-net extraction

**Files:**
- Modify: `crates/designgraph/src/import/kicad_pcb.rs`

This is the prerequisite. The `.kicad_pcb` file has `(pad "1" smd roundrect ... (net "USB_CC1"))` inside each footprint block. The current importer only reads positions. We add a method to also read pad-to-net assignments and populate `Component.pins`.

- [ ] **Step 1: Write the failing test**

Add to the bottom of the `#[cfg(test)] mod tests` block in `crates/designgraph/src/import/kicad_pcb.rs`:

```rust
#[test]
fn test_load_kicad_pcb_pad_nets() {
    let dir = std::env::temp_dir().join("designgraph_pad_nets_test");
    std::fs::create_dir_all(&dir).unwrap();
    let pcb_path = dir.join("test_pad_nets.kicad_pcb");

    let pcb_content = r#"(kicad_pcb (version 20240108) (generator "test")
  (net 0 "")
  (net 1 "VCC")
  (net 2 "GND")
  (net 3 "SDA")
  (footprint "Resistor_SMD:R_0402"
    (at 100.0 80.0)
    (layer "F.Cu")
    (fp_text reference "R1" (at 0 -2) (layer "F.SilkS") (effects (font (size 1 1) (thickness 0.15))))
    (pad "1" smd roundrect
      (at -0.51 0)
      (size 0.54 0.64)
      (layers "F.Cu" "F.Mask" "F.Paste")
      (roundrect_rratio 0.25)
      (net "VCC")
    )
    (pad "2" smd roundrect
      (at 0.51 0)
      (size 0.54 0.64)
      (layers "F.Cu" "F.Mask" "F.Paste")
      (roundrect_rratio 0.25)
      (net "GND")
    )
  )
  (footprint "Package_QFP:LQFP-48"
    (at 105.5 82.3 180)
    (layer "F.Cu")
    (property "Reference" "U1" (at 0 -6) (layer "F.SilkS") (effects (font (size 1 1) (thickness 0.15))))
    (pad "21" smd rect
      (at -3.5 0)
      (size 0.3 1.0)
      (layers "F.Cu" "F.Mask" "F.Paste")
      (net "SDA")
    )
    (pad "22" smd rect
      (at -3.5 0.5)
      (size 0.3 1.0)
      (layers "F.Cu" "F.Mask" "F.Paste")
      (net "GND")
    )
  )
)"#;

    std::fs::write(&pcb_path, pcb_content).unwrap();

    let mut dg = DesignGraph {
        board: Board {
            name: "test".into(),
            description: None,
            revision: None,
            width: 100.0,
            height: 80.0,
            layers: 4,
            stackup: None,
        },
        components: vec![
            Component {
                ref_: "R1".into(),
                value: "10k".into(),
                footprint: "Resistor_SMD:R_0402".into(),
                mpn: None,
                subcircuit: None,
                pins: IndexMap::new(),
            },
            Component {
                ref_: "U1".into(),
                value: "IC".into(),
                footprint: "Package_QFP:LQFP-48".into(),
                mpn: None,
                subcircuit: None,
                pins: IndexMap::new(),
            },
        ],
        nets: vec![],
        constraints: None,
        placement: None,
        routing: None,
        violations: vec![],
    };

    let count = dg.load_kicad_pcb_pad_nets(&pcb_path).unwrap();

    // R1 has 2 pads, U1 has 2 pads = 4 total pad-net assignments
    assert_eq!(count, 4);

    // Check R1 pins
    let r1 = dg.components.iter().find(|c| c.ref_ == "R1").unwrap();
    assert_eq!(r1.pins.get("1").unwrap(), "VCC");
    assert_eq!(r1.pins.get("2").unwrap(), "GND");

    // Check U1 pins
    let u1 = dg.components.iter().find(|c| c.ref_ == "U1").unwrap();
    assert_eq!(u1.pins.get("21").unwrap(), "SDA");
    assert_eq!(u1.pins.get("22").unwrap(), "GND");

    let _ = std::fs::remove_file(&pcb_path);
}
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cargo test -p designgraph test_load_kicad_pcb_pad_nets -- --nocapture 2>&1 | tee /tmp/kvm-sim/test-pad-nets.log`

Expected: compilation error — `load_kicad_pcb_pad_nets` method doesn't exist.

- [ ] **Step 3: Implement `load_kicad_pcb_pad_nets`**

Add this method to the `impl DesignGraph` block in `crates/designgraph/src/import/kicad_pcb.rs`, after `load_kicad_pcb_positions`:

```rust
/// Read a `.kicad_pcb` file and populate component `pins` maps from pad net assignments.
/// Returns the number of pad-net assignments successfully read.
pub fn load_kicad_pcb_pad_nets(&mut self, path: &Path) -> Result<usize, std::io::Error> {
    let content = std::fs::read_to_string(path)?;
    let lines: Vec<&str> = content.lines().collect();

    // Build mapping: KiCad ref → index into self.components
    let mut ref_to_idx: std::collections::HashMap<String, usize> =
        std::collections::HashMap::new();
    for (idx, comp) in self.components.iter().enumerate() {
        ref_to_idx.insert(comp.ref_.clone(), idx);
        if let Some(dot_pos) = comp.ref_.rfind('.') {
            let suffix = &comp.ref_[dot_pos + 1..];
            ref_to_idx.entry(suffix.to_string()).or_insert(idx);
        }
    }

    let mut count = 0usize;
    let mut i = 0;

    while i < lines.len() {
        let line = lines[i].trim();

        if line.starts_with("(footprint ") {
            let mut ref_name: Option<String> = None;
            let mut pads: Vec<(String, String)> = Vec::new(); // (pad_number, net_name)
            let mut depth: i32 = 0;

            for ch in line.chars() {
                match ch {
                    '(' => depth += 1,
                    ')' => depth -= 1,
                    _ => {}
                }
            }

            let mut j = i + 1;
            while j < lines.len() && depth > 0 {
                let inner = lines[j].trim();

                for ch in inner.chars() {
                    match ch {
                        '(' => depth += 1,
                        ')' => depth -= 1,
                        _ => {}
                    }
                }

                // Extract reference (KiCad 9 + KiCad 10)
                if ref_name.is_none() {
                    if inner.contains("fp_text reference") {
                        ref_name = extract_reference(inner);
                    } else if inner.contains("\"Reference\"") {
                        if let Some(start) = inner.find("\"Reference\"") {
                            let after = &inner[start + 12..];
                            if let Some(q1) = after.find('"') {
                                let rest = &after[q1 + 1..];
                                if let Some(q2) = rest.find('"') {
                                    ref_name = Some(rest[..q2].to_string());
                                }
                            }
                        }
                    }
                }

                // Extract pad net assignments: (pad "N" ... (net "name"))
                if inner.starts_with("(pad ") {
                    // Extract pad number: (pad "N" ...)
                    if let Some(q1) = inner.find('"') {
                        let rest = &inner[q1 + 1..];
                        if let Some(q2) = rest.find('"') {
                            let pad_num = rest[..q2].to_string();

                            // Look for (net "name") on this line or subsequent lines within the pad block
                            let mut pad_depth: i32 = 0;
                            for ch in inner.chars() {
                                match ch {
                                    '(' => pad_depth += 1,
                                    ')' => pad_depth -= 1,
                                    _ => {}
                                }
                            }

                            let net_name = extract_net_name(inner);
                            if let Some(net) = net_name {
                                pads.push((pad_num, net));
                            } else if pad_depth > 0 {
                                // Net might be on a subsequent line
                                let mut k = j + 1;
                                while k < lines.len() && pad_depth > 0 {
                                    let pad_line = lines[k].trim();
                                    for ch in pad_line.chars() {
                                        match ch {
                                            '(' => pad_depth += 1,
                                            ')' => pad_depth -= 1,
                                            _ => {}
                                        }
                                    }
                                    if let Some(net) = extract_net_name(pad_line) {
                                        pads.push((pad_num.clone(), net));
                                        break;
                                    }
                                    k += 1;
                                }
                            }
                        }
                    }
                }

                j += 1;
            }

            // Apply pad-net assignments to the matching component
            if let Some(ref r) = ref_name {
                if let Some(&idx) = ref_to_idx.get(r.as_str()) {
                    for (pad_num, net_name) in pads {
                        self.components[idx].pins.insert(pad_num, net_name);
                        count += 1;
                    }
                }
            }

            i = j;
        } else {
            i += 1;
        }
    }

    Ok(count)
}
```

Also add this helper function before the `impl DesignGraph` block:

```rust
/// Extract a net name from a line containing `(net "name")`.
fn extract_net_name(line: &str) -> Option<String> {
    let marker = "(net \"";
    let start = line.find(marker)? + marker.len();
    let end = line[start..].find('"')? + start;
    let name = &line[start..end];
    if name.is_empty() {
        None // Skip unassigned nets (net "")
    } else {
        Some(name.to_string())
    }
}
```

- [ ] **Step 4: Run test to verify it passes**

Run: `cargo test -p designgraph test_load_kicad_pcb_pad_nets -- --nocapture 2>&1 | tee /tmp/kvm-sim/test-pad-nets.log`

Expected: PASS

- [ ] **Step 5: Run all designgraph tests**

Run: `cargo test -p designgraph 2>&1 | tee /tmp/kvm-sim/test-designgraph-all.log`

Expected: all tests pass, no regressions.

- [ ] **Step 6: Commit**

```bash
git add crates/designgraph/src/import/kicad_pcb.rs
git commit -m "feat(designgraph): add load_kicad_pcb_pad_nets for pad-to-net extraction"
```

---

## Task 2: Create simulator crate scaffold + config parser

**Files:**
- Create: `crates/simulator/Cargo.toml`
- Create: `crates/simulator/src/main.rs`
- Create: `crates/simulator/src/config.rs`
- Create: `hardware/sim.toml`
- Modify: `Cargo.toml` (root workspace)

- [ ] **Step 1: Add simulator to workspace**

In root `Cargo.toml`, change:

```toml
[workspace]
members = ["crates/designgraph", "crates/router"]
resolver = "2"
```

to:

```toml
[workspace]
members = ["crates/designgraph", "crates/router", "crates/simulator"]
resolver = "2"
```

- [ ] **Step 2: Create `crates/simulator/Cargo.toml`**

```toml
[package]
name = "simulator"
version = "0.1.0"
edition = "2021"

[[bin]]
name = "simulator"
path = "src/main.rs"

[dependencies]
designgraph = { path = "../designgraph" }
tokio = { version = "1", features = ["full"] }
serde = { version = "1", features = ["derive"] }
serde_json = "1"
toml = "0.8"
tracing = "0.1"
tracing-subscriber = { version = "0.3", features = ["env-filter"] }
```

- [ ] **Step 3: Create `hardware/sim.toml`**

```toml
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
```

- [ ] **Step 4: Write the config parser test**

Create `crates/simulator/src/config.rs`:

```rust
use serde::Deserialize;
use std::collections::HashMap;
use std::path::{Path, PathBuf};

#[derive(Debug, Clone, Deserialize)]
pub struct SimConfig {
    pub pcb_file: PathBuf,
    pub state_file: PathBuf,
    pub socket_dir: PathBuf,
    pub device: Vec<DeviceConfig>,
}

#[derive(Debug, Clone, Deserialize)]
pub struct DeviceConfig {
    pub refdes: String,
    pub name: String,
    pub qemu_bin: String,
    pub machine: String,
    pub firmware: PathBuf,
    pub gdb_port: u16,
    pub chardevs: HashMap<String, String>,
    pub pin_map: HashMap<String, String>,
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
firmware = "firmware/kvm-firmware"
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

        let config: SimConfig = toml::from_str(toml_str).unwrap();
        assert_eq!(config.device.len(), 2);
        assert_eq!(config.device[0].refdes, "U1");
        assert_eq!(config.device[0].name, "ESP32-S3");
        assert_eq!(config.device[0].chardevs.get("UART1").unwrap(), "uart1");
        assert_eq!(config.device[0].pin_map.get("UART1_TX").unwrap(), "GPIO17");
        assert_eq!(config.device[1].refdes, "U2");
        assert_eq!(config.device[1].gdb_port, 1235);
        assert_eq!(config.socket_dir, PathBuf::from("/tmp/kvm-sim"));
    }
}
```

- [ ] **Step 5: Create minimal `main.rs`**

Create `crates/simulator/src/main.rs`:

```rust
mod config;

use std::path::PathBuf;

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env()
                .unwrap_or_else(|_| "simulator=info".into()),
        )
        .init();

    let config_path = std::env::args()
        .nth(2) // --config <path>
        .or_else(|| {
            let args: Vec<String> = std::env::args().collect();
            args.iter()
                .position(|a| a == "--config")
                .and_then(|i| args.get(i + 1).cloned())
        })
        .unwrap_or_else(|| "hardware/sim.toml".to_string());

    let config = config::SimConfig::load(&PathBuf::from(&config_path))?;
    tracing::info!(
        devices = config.device.len(),
        pcb = %config.pcb_file.display(),
        "Loaded simulation config"
    );

    Ok(())
}
```

- [ ] **Step 6: Verify it compiles and test passes**

Run: `cargo test -p simulator 2>&1 | tee /tmp/kvm-sim/test-config.log && cargo build -p simulator 2>&1 | tee /tmp/kvm-sim/build-simulator.log`

Expected: test passes, binary compiles.

- [ ] **Step 7: Commit**

```bash
git add Cargo.toml crates/simulator/ hardware/sim.toml
git commit -m "feat(simulator): scaffold crate with config parser and sim.toml"
```

---

## Task 3: Netlist extraction module

**Files:**
- Create: `crates/simulator/src/netlist.rs`
- Modify: `crates/simulator/src/main.rs`

This module uses designgraph to load the PCB, extract pad-to-net assignments, and resolve which chardev endpoints share nets.

- [ ] **Step 1: Write the netlist module with tests**

Create `crates/simulator/src/netlist.rs`:

```rust
use std::collections::HashMap;
use std::path::Path;

use designgraph::model::DesignGraph;

use crate::config::DeviceConfig;

/// A resolved connection: two chardev endpoints that should be wired together.
#[derive(Debug, Clone)]
pub struct NetConnection {
    pub net_name: String,
    pub endpoints: Vec<ChardevEndpoint>,
}

/// One side of a connection: a device's chardev on a specific net.
#[derive(Debug, Clone)]
pub struct ChardevEndpoint {
    pub refdes: String,
    pub device_name: String,
    pub chardev_name: String, // e.g. "UART1"
    pub pin_name: String,     // e.g. "GPIO17"
}

/// Build a net graph from the PCB file and resolve which chardevs connect.
///
/// Returns a list of NetConnections — each net that has 2+ chardev endpoints.
pub fn resolve_connections(
    dg: &DesignGraph,
    devices: &[DeviceConfig],
) -> Vec<NetConnection> {
    // Build pin → net lookup from all components: (refdes, pad_name) → net_name
    let mut pin_to_net: HashMap<(String, String), String> = HashMap::new();
    for comp in &dg.components {
        // Use the suffix (after last dot) as the KiCad refdes
        let kicad_ref = comp
            .ref_
            .rfind('.')
            .map(|i| &comp.ref_[i + 1..])
            .unwrap_or(&comp.ref_);
        for (pad_name, net_name) in &comp.pins {
            pin_to_net.insert(
                (kicad_ref.to_string(), pad_name.clone()),
                net_name.clone(),
            );
            // Also store with full ref
            pin_to_net.insert(
                (comp.ref_.clone(), pad_name.clone()),
                net_name.clone(),
            );
        }
    }

    // For each device's pin_map entries, find which net they belong to
    // Group endpoints by net name
    let mut net_endpoints: HashMap<String, Vec<ChardevEndpoint>> = HashMap::new();

    for device in devices {
        for (chardev_label, pin_name) in &device.pin_map {
            // chardev_label is e.g. "UART1_TX", pin_name is e.g. "GPIO17"
            // Derive chardev name: strip _TX/_RX suffix to get the chardev group
            let chardev_name = chardev_label
                .rsplit_once('_')
                .map(|(prefix, _)| prefix)
                .unwrap_or(chardev_label)
                .to_string();

            let key = (device.refdes.clone(), pin_name.clone());
            if let Some(net_name) = pin_to_net.get(&key) {
                net_endpoints
                    .entry(net_name.clone())
                    .or_default()
                    .push(ChardevEndpoint {
                        refdes: device.refdes.clone(),
                        device_name: device.name.clone(),
                        chardev_name,
                        pin_name: pin_name.clone(),
                    });
            } else {
                tracing::warn!(
                    refdes = %device.refdes,
                    pin = %pin_name,
                    "Pin not found in PCB netlist"
                );
            }
        }
    }

    // Return only nets with 2+ endpoints (actual connections)
    net_endpoints
        .into_iter()
        .filter(|(_, eps)| eps.len() >= 2)
        .map(|(net_name, endpoints)| NetConnection {
            net_name,
            endpoints,
        })
        .collect()
}

/// Load the PCB file and extract pad-to-net assignments into the DesignGraph.
pub fn load_pcb_netlist(
    dg: &mut DesignGraph,
    pcb_path: &Path,
) -> Result<usize, Box<dyn std::error::Error>> {
    let count = dg.load_kicad_pcb_pad_nets(pcb_path)?;
    tracing::info!(pad_nets = count, "Loaded pad-to-net assignments from PCB");
    Ok(count)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::DeviceConfig;
    use designgraph::model::{Board, Component, DesignGraph};
    use indexmap::IndexMap;
    use std::collections::HashMap;

    fn make_test_dg() -> DesignGraph {
        let mut u1_pins = IndexMap::new();
        u1_pins.insert("GPIO17".to_string(), "UART_TX".to_string());
        u1_pins.insert("GPIO18".to_string(), "UART_RX".to_string());

        let mut u2_pins = IndexMap::new();
        u2_pins.insert("RX".to_string(), "UART_TX".to_string());
        u2_pins.insert("TX".to_string(), "UART_RX".to_string());

        DesignGraph {
            board: Board {
                name: "test".into(),
                description: None,
                revision: None,
                width: 120.0,
                height: 92.0,
                layers: 4,
                stackup: None,
            },
            components: vec![
                Component {
                    ref_: "U1".into(),
                    value: "ESP32-S3".into(),
                    footprint: "QFN-56".into(),
                    mpn: None,
                    subcircuit: None,
                    pins: u1_pins,
                },
                Component {
                    ref_: "U2".into(),
                    value: "SG2000".into(),
                    footprint: "BGA-256".into(),
                    mpn: None,
                    subcircuit: None,
                    pins: u2_pins,
                },
            ],
            nets: vec![],
            constraints: None,
            placement: None,
            routing: None,
            violations: vec![],
        }
    }

    fn make_test_devices() -> Vec<DeviceConfig> {
        vec![
            DeviceConfig {
                refdes: "U1".into(),
                name: "ESP32-S3".into(),
                qemu_bin: "qemu-system-xtensa".into(),
                machine: "esp32s3".into(),
                firmware: "firmware.elf".into(),
                gdb_port: 1234,
                chardevs: HashMap::from([("UART1".into(), "uart1".into())]),
                pin_map: HashMap::from([
                    ("UART1_TX".into(), "GPIO17".into()),
                    ("UART1_RX".into(), "GPIO18".into()),
                ]),
            },
            DeviceConfig {
                refdes: "U2".into(),
                name: "Duo S".into(),
                qemu_bin: "qemu-system-riscv64".into(),
                machine: "virt".into(),
                firmware: "tinycore.iso".into(),
                gdb_port: 1235,
                chardevs: HashMap::from([("UART0".into(), "serial0".into())]),
                pin_map: HashMap::from([
                    ("UART0_TX".into(), "TX".into()),
                    ("UART0_RX".into(), "RX".into()),
                ]),
            },
        ]
    }

    #[test]
    fn test_resolve_connections_finds_shared_nets() {
        let dg = make_test_dg();
        let devices = make_test_devices();
        let connections = resolve_connections(&dg, &devices);

        // UART_TX net has U1.GPIO17 and U2.RX → one connection
        // UART_RX net has U1.GPIO18 and U2.TX → one connection
        assert_eq!(connections.len(), 2);

        let tx_conn = connections.iter().find(|c| c.net_name == "UART_TX").unwrap();
        assert_eq!(tx_conn.endpoints.len(), 2);
        assert!(tx_conn.endpoints.iter().any(|e| e.refdes == "U1"));
        assert!(tx_conn.endpoints.iter().any(|e| e.refdes == "U2"));

        let rx_conn = connections.iter().find(|c| c.net_name == "UART_RX").unwrap();
        assert_eq!(rx_conn.endpoints.len(), 2);
    }

    #[test]
    fn test_resolve_connections_ignores_unconnected_nets() {
        let mut dg = make_test_dg();
        // Add a component with pins not in any device's pin_map
        let mut extra_pins = IndexMap::new();
        extra_pins.insert("1".to_string(), "ORPHAN_NET".to_string());
        dg.components.push(Component {
            ref_: "R1".into(),
            value: "10k".into(),
            footprint: "R_0402".into(),
            mpn: None,
            subcircuit: None,
            pins: extra_pins,
        });

        let devices = make_test_devices();
        let connections = resolve_connections(&dg, &devices);

        // ORPHAN_NET has only R1 (not a device), so no connection for it
        assert!(connections.iter().all(|c| c.net_name != "ORPHAN_NET"));
    }
}
```

- [ ] **Step 2: Wire netlist module into main.rs**

Update `crates/simulator/src/main.rs`:

```rust
mod config;
mod netlist;

use std::path::PathBuf;

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env()
                .unwrap_or_else(|_| "simulator=info".into()),
        )
        .init();

    let config_path = std::env::args()
        .skip(1)
        .collect::<Vec<_>>()
        .windows(2)
        .find(|w| w[0] == "--config")
        .map(|w| w[1].clone())
        .unwrap_or_else(|| "hardware/sim.toml".to_string());

    let config = config::SimConfig::load(&PathBuf::from(&config_path))?;
    tracing::info!(
        devices = config.device.len(),
        pcb = %config.pcb_file.display(),
        "Loaded simulation config"
    );

    // Load PCB and extract pad-to-net assignments
    let mut dg = designgraph::model::DesignGraph {
        board: designgraph::model::Board {
            name: "kvm-carrier".into(),
            description: None,
            revision: None,
            width: 120.0,
            height: 92.0,
            layers: 4,
            stackup: None,
        },
        components: vec![],
        nets: vec![],
        constraints: None,
        placement: None,
        routing: None,
        violations: vec![],
    };

    // First load the TOML design to get component definitions
    // Then load PCB pad-net assignments on top
    netlist::load_pcb_netlist(&mut dg, &config.pcb_file)?;

    let connections = netlist::resolve_connections(&dg, &config.device);
    for conn in &connections {
        let eps: Vec<String> = conn
            .endpoints
            .iter()
            .map(|e| format!("{}.{}", e.refdes, e.pin_name))
            .collect();
        tracing::info!(net = %conn.net_name, endpoints = ?eps, "Resolved net connection");
    }

    tracing::info!(connections = connections.len(), "Net resolution complete");

    Ok(())
}
```

- [ ] **Step 3: Run tests**

Run: `cargo test -p simulator 2>&1 | tee /tmp/kvm-sim/test-netlist.log`

Expected: all tests pass (config + netlist).

- [ ] **Step 4: Commit**

```bash
git add crates/simulator/src/netlist.rs crates/simulator/src/main.rs
git commit -m "feat(simulator): netlist extraction and chardev-to-net resolution"
```

---

## Task 4: QEMU process management

**Files:**
- Create: `crates/simulator/src/qemu.rs`
- Modify: `crates/simulator/src/main.rs`

Spawns QEMU processes with chardev Unix sockets and GDB ports. Handles synchronized start via GDB `c` packet and clean shutdown via QMP `quit`.

- [ ] **Step 1: Write the QEMU module**

Create `crates/simulator/src/qemu.rs`:

```rust
use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::process::Stdio;

use tokio::io::{AsyncBufReadExt, AsyncReadExt, AsyncWriteExt, BufReader};
use tokio::net::UnixStream;
use tokio::process::{Child, Command};

use crate::config::DeviceConfig;

/// A running QEMU instance with its chardev sockets.
pub struct QemuInstance {
    pub refdes: String,
    pub name: String,
    pub child: Child,
    pub gdb_port: u16,
    pub qmp_socket_path: PathBuf,
    pub chardev_socket_paths: HashMap<String, PathBuf>, // chardev_id → socket path
}

/// Spawn a QEMU instance for a device config.
///
/// Creates Unix socket paths under `socket_dir` for each chardev and QMP.
/// Starts QEMU paused (`-S`).
pub async fn spawn(
    device: &DeviceConfig,
    socket_dir: &Path,
) -> Result<QemuInstance, Box<dyn std::error::Error>> {
    let qmp_path = socket_dir.join(format!("{}-qmp.sock", device.refdes));
    let mut chardev_paths: HashMap<String, PathBuf> = HashMap::new();

    // Clean up stale sockets
    let _ = std::fs::remove_file(&qmp_path);

    let mut args: Vec<String> = vec![
        "-M".into(),
        device.machine.clone(),
        "-nographic".into(),
        "-S".into(), // start paused
    ];

    // Firmware: if it's an ISO, use -cdrom; otherwise -kernel
    if device
        .firmware
        .extension()
        .map_or(false, |e| e == "iso")
    {
        args.extend(["-cdrom".into(), device.firmware.display().to_string()]);
        args.extend(["-m".into(), "512M".into()]);
    } else {
        args.extend(["-kernel".into(), device.firmware.display().to_string()]);
    }

    // GDB server
    args.extend([
        "-gdb".into(),
        format!("tcp::{}", device.gdb_port),
    ]);

    // QMP socket
    args.extend([
        "-chardev".into(),
        format!(
            "socket,id=qmp,path={},server=on,wait=off",
            qmp_path.display()
        ),
        "-mon".into(),
        "chardev=qmp,mode=control".into(),
    ]);

    // Chardev sockets for each peripheral
    for (chardev_label, chardev_id) in &device.chardevs {
        let sock_path = socket_dir.join(format!("{}-{}.sock", device.refdes, chardev_id));
        let _ = std::fs::remove_file(&sock_path);

        args.extend([
            "-chardev".into(),
            format!(
                "socket,id={},path={},server=on,wait=off",
                chardev_id,
                sock_path.display()
            ),
            "-serial".into(),
            format!("chardev:{}", chardev_id),
        ]);

        chardev_paths.insert(chardev_label.clone(), sock_path);
    }

    tracing::info!(
        refdes = %device.refdes,
        bin = %device.qemu_bin,
        machine = %device.machine,
        gdb_port = device.gdb_port,
        "Spawning QEMU"
    );

    let child = Command::new(&device.qemu_bin)
        .args(&args)
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()?;

    tracing::info!(
        refdes = %device.refdes,
        pid = child.id().unwrap_or(0),
        "QEMU started (paused)"
    );

    Ok(QemuInstance {
        refdes: device.refdes.clone(),
        name: device.name.clone(),
        child,
        gdb_port: device.gdb_port,
        qmp_socket_path: qmp_path,
        chardev_socket_paths: chardev_paths,
    })
}

/// Send GDB Remote Serial Protocol "continue" command to release a paused QEMU.
pub async fn gdb_continue(port: u16) -> Result<(), Box<dyn std::error::Error>> {
    let mut stream = tokio::net::TcpStream::connect(format!("127.0.0.1:{}", port)).await?;

    // GDB RSP: send $c#63 (continue command, checksum of 'c' = 0x63)
    stream.write_all(b"+$c#63").await?;

    // Read acknowledgment
    let mut buf = [0u8; 64];
    let _ = tokio::time::timeout(std::time::Duration::from_secs(2), stream.read(&mut buf)).await;

    tracing::debug!(port, "Sent GDB continue");
    Ok(())
}

/// Send QMP quit command to gracefully stop QEMU.
pub async fn qmp_quit(socket_path: &Path) -> Result<(), Box<dyn std::error::Error>> {
    let mut stream = UnixStream::connect(socket_path).await?;

    // QMP handshake: read greeting, send capabilities negotiation
    let mut reader = BufReader::new(&mut stream);
    let mut greeting = String::new();
    reader.read_line(&mut greeting).await?;

    let stream = reader.into_inner();
    stream
        .write_all(b"{\"execute\": \"qmp_capabilities\"}\n")
        .await?;

    // Brief pause for response
    tokio::time::sleep(std::time::Duration::from_millis(100)).await;

    stream
        .write_all(b"{\"execute\": \"quit\"}\n")
        .await?;

    tracing::debug!(path = %socket_path.display(), "Sent QMP quit");
    Ok(())
}

/// Connect to a chardev Unix socket, retrying until it becomes available.
pub async fn connect_chardev(
    socket_path: &Path,
    timeout: std::time::Duration,
) -> Result<UnixStream, Box<dyn std::error::Error>> {
    let start = std::time::Instant::now();
    loop {
        match UnixStream::connect(socket_path).await {
            Ok(stream) => {
                tracing::debug!(path = %socket_path.display(), "Connected to chardev socket");
                return Ok(stream);
            }
            Err(_) if start.elapsed() < timeout => {
                tokio::time::sleep(std::time::Duration::from_millis(100)).await;
            }
            Err(e) => {
                return Err(format!(
                    "Timeout connecting to {}: {}",
                    socket_path.display(),
                    e
                )
                .into());
            }
        }
    }
}
```

- [ ] **Step 2: Wire QEMU module into main.rs**

Update `crates/simulator/src/main.rs` — add `mod qemu;` and after the netlist resolution, add QEMU spawn logic:

```rust
mod config;
mod netlist;
mod qemu;

use std::path::PathBuf;

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env()
                .unwrap_or_else(|_| "simulator=info".into()),
        )
        .init();

    let config_path = std::env::args()
        .skip(1)
        .collect::<Vec<_>>()
        .windows(2)
        .find(|w| w[0] == "--config")
        .map(|w| w[1].clone())
        .unwrap_or_else(|| "hardware/sim.toml".to_string());

    let config = config::SimConfig::load(&PathBuf::from(&config_path))?;
    tracing::info!(
        devices = config.device.len(),
        pcb = %config.pcb_file.display(),
        "Loaded simulation config"
    );

    // Ensure socket directory exists
    std::fs::create_dir_all(&config.socket_dir)?;

    // Load PCB and extract pad-to-net assignments
    let mut dg = designgraph::model::DesignGraph {
        board: designgraph::model::Board {
            name: "kvm-carrier".into(),
            description: None,
            revision: None,
            width: 120.0,
            height: 92.0,
            layers: 4,
            stackup: None,
        },
        components: vec![],
        nets: vec![],
        constraints: None,
        placement: None,
        routing: None,
        violations: vec![],
    };

    netlist::load_pcb_netlist(&mut dg, &config.pcb_file)?;

    let connections = netlist::resolve_connections(&dg, &config.device);
    for conn in &connections {
        let eps: Vec<String> = conn
            .endpoints
            .iter()
            .map(|e| format!("{}.{}", e.refdes, e.pin_name))
            .collect();
        tracing::info!(net = %conn.net_name, endpoints = ?eps, "Resolved net connection");
    }
    tracing::info!(connections = connections.len(), "Net resolution complete");

    // Spawn QEMU instances
    let mut instances = Vec::new();
    for device in &config.device {
        let instance = qemu::spawn(device, &config.socket_dir).await?;
        instances.push(instance);
    }

    // Wait briefly for sockets to appear, then connect chardevs
    tokio::time::sleep(std::time::Duration::from_secs(1)).await;

    // Release all QEMU instances simultaneously
    for instance in &instances {
        qemu::gdb_continue(instance.gdb_port).await?;
        tracing::info!(refdes = %instance.refdes, "Released QEMU (running)");
    }

    tracing::info!("All QEMU instances running. Press Ctrl-C to stop.");

    // Wait for Ctrl-C
    tokio::signal::ctrl_c().await?;
    tracing::info!("Shutting down...");

    // Graceful shutdown
    for instance in &mut instances {
        if let Err(e) = qemu::qmp_quit(&instance.qmp_socket_path).await {
            tracing::warn!(refdes = %instance.refdes, error = %e, "QMP quit failed, killing");
            let _ = instance.child.kill().await;
        }
        let _ = instance.child.wait().await;
        tracing::info!(refdes = %instance.refdes, "QEMU stopped");
    }

    Ok(())
}
```

- [ ] **Step 3: Verify it compiles**

Run: `cargo build -p simulator 2>&1 | tee /tmp/kvm-sim/build-qemu.log`

Expected: compiles successfully. (No unit tests for QEMU spawn — requires actual QEMU binaries.)

- [ ] **Step 4: Commit**

```bash
git add crates/simulator/src/qemu.rs crates/simulator/src/main.rs
git commit -m "feat(simulator): QEMU process management with chardev sockets and GDB/QMP control"
```

---

## Task 5: Bus router — per-net byte fan-out

**Files:**
- Create: `crates/simulator/src/router.rs`
- Modify: `crates/simulator/src/main.rs`

The core of the simulation: for each net with 2+ chardev endpoints, shuttle bytes between them.

- [ ] **Step 1: Write the router module**

Create `crates/simulator/src/router.rs`:

```rust
use std::collections::HashMap;
use std::path::PathBuf;
use std::sync::Arc;

use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::UnixStream;
use tokio::sync::Mutex;

use crate::netlist::NetConnection;
use crate::qemu::QemuInstance;
use crate::state::TrafficStats;

/// Resolve which socket paths to wire together for a given net connection.
///
/// For each endpoint in the connection, find the matching chardev socket path
/// from the QEMU instances.
pub fn resolve_socket_paths(
    conn: &NetConnection,
    instances: &[QemuInstance],
) -> Vec<(String, PathBuf)> {
    let instance_map: HashMap<&str, &QemuInstance> =
        instances.iter().map(|i| (i.refdes.as_str(), i)).collect();

    let mut paths = Vec::new();
    for ep in &conn.endpoints {
        if let Some(instance) = instance_map.get(ep.refdes.as_str()) {
            // Find the chardev socket that matches this endpoint's chardev_name
            for (chardev_label, sock_path) in &instance.chardev_socket_paths {
                // chardev_label is e.g. "UART1", chardev_name from endpoint is also "UART1"
                if chardev_label == &ep.chardev_name {
                    paths.push((
                        format!("{}.{}", ep.refdes, ep.pin_name),
                        sock_path.clone(),
                    ));
                }
            }
        }
    }
    paths
}

/// Spawn a tokio task that routes bytes between two endpoints on the same net.
pub fn spawn_two_way_route(
    net_name: String,
    label_a: String,
    mut stream_a: UnixStream,
    label_b: String,
    mut stream_b: UnixStream,
    stats: Arc<Mutex<TrafficStats>>,
) -> tokio::task::JoinHandle<()> {
    tokio::spawn(async move {
        let mut buf_a = [0u8; 4096];
        let mut buf_b = [0u8; 4096];

        loop {
            tokio::select! {
                result = stream_a.read(&mut buf_a) => {
                    match result {
                        Ok(0) | Err(_) => {
                            tracing::info!(net = %net_name, "Connection closed on {}", label_a);
                            break;
                        }
                        Ok(n) => {
                            if stream_b.write_all(&buf_a[..n]).await.is_err() {
                                break;
                            }
                            let mut s = stats.lock().await;
                            s.record(&net_name, n);
                        }
                    }
                }
                result = stream_b.read(&mut buf_b) => {
                    match result {
                        Ok(0) | Err(_) => {
                            tracing::info!(net = %net_name, "Connection closed on {}", label_b);
                            break;
                        }
                        Ok(n) => {
                            if stream_a.write_all(&buf_b[..n]).await.is_err() {
                                break;
                            }
                            let mut s = stats.lock().await;
                            s.record(&net_name, n);
                        }
                    }
                }
            }
        }
    })
}
```

- [ ] **Step 2: Verify it compiles**

This depends on the `state` module (Task 6), so we'll create a minimal stub first. Create `crates/simulator/src/state.rs`:

```rust
use std::collections::HashMap;

pub struct TrafficStats {
    pub bytes_total: HashMap<String, usize>,
    last_reset: std::time::Instant,
    bytes_since_reset: HashMap<String, usize>,
}

impl TrafficStats {
    pub fn new() -> Self {
        Self {
            bytes_total: HashMap::new(),
            last_reset: std::time::Instant::now(),
            bytes_since_reset: HashMap::new(),
        }
    }

    pub fn record(&mut self, net_name: &str, bytes: usize) {
        *self.bytes_total.entry(net_name.to_string()).or_default() += bytes;
        *self
            .bytes_since_reset
            .entry(net_name.to_string())
            .or_default() += bytes;
    }

    pub fn bytes_per_sec(&mut self) -> HashMap<String, f64> {
        let elapsed = self.last_reset.elapsed().as_secs_f64().max(0.001);
        let rates: HashMap<String, f64> = self
            .bytes_since_reset
            .iter()
            .map(|(k, &v)| (k.clone(), v as f64 / elapsed))
            .collect();
        self.bytes_since_reset.clear();
        self.last_reset = std::time::Instant::now();
        rates
    }
}
```

Update `crates/simulator/src/main.rs` to add:

```rust
mod config;
mod netlist;
mod qemu;
mod router;
mod state;
```

Run: `cargo build -p simulator 2>&1 | tee /tmp/kvm-sim/build-router.log`

Expected: compiles.

- [ ] **Step 3: Commit**

```bash
git add crates/simulator/src/router.rs crates/simulator/src/state.rs crates/simulator/src/main.rs
git commit -m "feat(simulator): bus router for per-net byte fan-out between chardev sockets"
```

---

## Task 6: State emission — JSON for UI

**Files:**
- Modify: `crates/simulator/src/state.rs`
- Modify: `crates/simulator/src/main.rs`

Expand the state module to emit `sim-state.json` periodically.

- [ ] **Step 1: Write the full state module with serialization**

Replace `crates/simulator/src/state.rs` with:

```rust
use std::collections::HashMap;
use std::path::Path;
use std::sync::Arc;

use serde::Serialize;
use tokio::sync::Mutex;

use crate::netlist::NetConnection;

#[derive(Debug, Serialize)]
pub struct SimState {
    pub status: String,
    pub started_at: String,
    pub uptime_secs: u64,
    pub devices: Vec<DeviceState>,
    pub nets: Vec<NetState>,
    pub log: Vec<String>,
}

#[derive(Debug, Serialize)]
pub struct DeviceState {
    pub refdes: String,
    pub name: String,
    pub pid: u32,
    pub status: String,
}

#[derive(Debug, Serialize)]
pub struct NetState {
    pub name: String,
    pub endpoints: Vec<String>,
    pub bytes_total: usize,
    pub bytes_per_sec: f64,
}

pub struct TrafficStats {
    pub bytes_total: HashMap<String, usize>,
    last_reset: std::time::Instant,
    bytes_since_reset: HashMap<String, usize>,
}

impl TrafficStats {
    pub fn new() -> Self {
        Self {
            bytes_total: HashMap::new(),
            last_reset: std::time::Instant::now(),
            bytes_since_reset: HashMap::new(),
        }
    }

    pub fn record(&mut self, net_name: &str, bytes: usize) {
        *self.bytes_total.entry(net_name.to_string()).or_default() += bytes;
        *self
            .bytes_since_reset
            .entry(net_name.to_string())
            .or_default() += bytes;
    }

    pub fn bytes_per_sec(&mut self) -> HashMap<String, f64> {
        let elapsed = self.last_reset.elapsed().as_secs_f64().max(0.001);
        let rates: HashMap<String, f64> = self
            .bytes_since_reset
            .iter()
            .map(|(k, &v)| (k.clone(), v as f64 / elapsed))
            .collect();
        self.bytes_since_reset.clear();
        self.last_reset = std::time::Instant::now();
        rates
    }
}

/// Spawn a background task that writes sim-state.json every 500ms.
pub fn spawn_state_writer(
    state_file: std::path::PathBuf,
    stats: Arc<Mutex<TrafficStats>>,
    devices: Vec<DeviceState>,
    connections: Vec<NetConnection>,
    start_time: std::time::Instant,
    started_at: String,
) -> tokio::task::JoinHandle<()> {
    tokio::spawn(async move {
        let mut interval = tokio::time::interval(std::time::Duration::from_millis(500));
        loop {
            interval.tick().await;

            let mut s = stats.lock().await;
            let rates = s.bytes_per_sec();
            let net_states: Vec<NetState> = connections
                .iter()
                .map(|conn| {
                    let endpoints: Vec<String> = conn
                        .endpoints
                        .iter()
                        .map(|e| format!("{}.{}", e.refdes, e.pin_name))
                        .collect();
                    NetState {
                        name: conn.net_name.clone(),
                        endpoints,
                        bytes_total: s
                            .bytes_total
                            .get(&conn.net_name)
                            .copied()
                            .unwrap_or(0),
                        bytes_per_sec: rates
                            .get(&conn.net_name)
                            .copied()
                            .unwrap_or(0.0),
                    }
                })
                .collect();
            drop(s);

            let state = SimState {
                status: "running".to_string(),
                started_at: started_at.clone(),
                uptime_secs: start_time.elapsed().as_secs(),
                devices: devices.clone(),
                nets: net_states,
                log: vec![],
            };

            if let Ok(json) = serde_json::to_string_pretty(&state) {
                let _ = std::fs::write(&state_file, json);
            }
        }
    })
}

/// Write a final "stopped" state.
pub fn write_stopped_state(state_file: &Path, started_at: &str, uptime_secs: u64) {
    let state = SimState {
        status: "stopped".to_string(),
        started_at: started_at.to_string(),
        uptime_secs,
        devices: vec![],
        nets: vec![],
        log: vec!["Simulator stopped.".to_string()],
    };
    if let Ok(json) = serde_json::to_string_pretty(&state) {
        let _ = std::fs::write(state_file, json);
    }
}

#[derive(Clone)]
impl DeviceState {
    // Clone is derived above via the derive macro on the struct
}
```

Wait — `DeviceState` already has `#[derive(Debug, Serialize)]`. We need `Clone`. Update the derive:

```rust
#[derive(Debug, Clone, Serialize)]
pub struct DeviceState {
    pub refdes: String,
    pub name: String,
    pub pid: u32,
    pub status: String,
}
```

Remove the orphan `impl DeviceState` block at the bottom.

- [ ] **Step 2: Integrate everything in main.rs — full event loop**

Replace `crates/simulator/src/main.rs` with the complete version:

```rust
mod config;
mod netlist;
mod qemu;
mod router;
mod state;

use std::path::PathBuf;
use std::sync::Arc;
use tokio::sync::Mutex;

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env()
                .unwrap_or_else(|_| "simulator=info".into()),
        )
        .init();

    let config_path = std::env::args()
        .skip(1)
        .collect::<Vec<_>>()
        .windows(2)
        .find(|w| w[0] == "--config")
        .map(|w| w[1].clone())
        .unwrap_or_else(|| "hardware/sim.toml".to_string());

    let config = config::SimConfig::load(&PathBuf::from(&config_path))?;
    tracing::info!(
        devices = config.device.len(),
        pcb = %config.pcb_file.display(),
        "Loaded simulation config"
    );

    // Ensure socket directory exists
    std::fs::create_dir_all(&config.socket_dir)?;

    // Load PCB and extract pad-to-net assignments
    let mut dg = designgraph::model::DesignGraph {
        board: designgraph::model::Board {
            name: "kvm-carrier".into(),
            description: None,
            revision: None,
            width: 120.0,
            height: 92.0,
            layers: 4,
            stackup: None,
        },
        components: vec![],
        nets: vec![],
        constraints: None,
        placement: None,
        routing: None,
        violations: vec![],
    };

    netlist::load_pcb_netlist(&mut dg, &config.pcb_file)?;

    let connections = netlist::resolve_connections(&dg, &config.device);
    for conn in &connections {
        let eps: Vec<String> = conn
            .endpoints
            .iter()
            .map(|e| format!("{}.{}", e.refdes, e.pin_name))
            .collect();
        tracing::info!(net = %conn.net_name, endpoints = ?eps, "Resolved net connection");
    }
    tracing::info!(connections = connections.len(), "Net resolution complete");

    // Spawn QEMU instances
    let mut instances = Vec::new();
    for device in &config.device {
        let instance = qemu::spawn(device, &config.socket_dir).await?;
        instances.push(instance);
    }

    // Build device states for the UI
    let device_states: Vec<state::DeviceState> = instances
        .iter()
        .map(|i| state::DeviceState {
            refdes: i.refdes.clone(),
            name: i.name.clone(),
            pid: i.child.id().unwrap_or(0),
            status: "running".to_string(),
        })
        .collect();

    // Connect to chardev sockets
    let timeout = std::time::Duration::from_secs(10);
    let stats = Arc::new(Mutex::new(state::TrafficStats::new()));
    let mut route_handles = Vec::new();

    for conn in &connections {
        let socket_paths = router::resolve_socket_paths(conn, &instances);
        if socket_paths.len() == 2 {
            let (label_a, path_a) = &socket_paths[0];
            let (label_b, path_b) = &socket_paths[1];

            let stream_a = qemu::connect_chardev(path_a, timeout).await?;
            let stream_b = qemu::connect_chardev(path_b, timeout).await?;

            let handle = router::spawn_two_way_route(
                conn.net_name.clone(),
                label_a.clone(),
                stream_a,
                label_b.clone(),
                stream_b,
                stats.clone(),
            );
            route_handles.push(handle);
            tracing::info!(net = %conn.net_name, "Route active: {} <-> {}", label_a, label_b);
        } else {
            tracing::warn!(
                net = %conn.net_name,
                endpoints = socket_paths.len(),
                "Skipping net (need exactly 2 endpoints for now)"
            );
        }
    }

    // Release all QEMU instances simultaneously
    for instance in &instances {
        qemu::gdb_continue(instance.gdb_port).await?;
        tracing::info!(refdes = %instance.refdes, "Released QEMU (running)");
    }

    // Start state writer
    let start_time = std::time::Instant::now();
    let started_at = chrono_now();
    let _state_handle = state::spawn_state_writer(
        config.state_file.clone(),
        stats.clone(),
        device_states,
        connections.clone(),
        start_time,
        started_at.clone(),
    );

    tracing::info!("Simulation running. Press Ctrl-C to stop.");

    // Wait for Ctrl-C
    tokio::signal::ctrl_c().await?;
    tracing::info!("Shutting down...");

    // Abort route tasks
    for handle in route_handles {
        handle.abort();
    }

    // Graceful shutdown
    for instance in &mut instances {
        if let Err(e) = qemu::qmp_quit(&instance.qmp_socket_path).await {
            tracing::warn!(refdes = %instance.refdes, error = %e, "QMP quit failed, killing");
            let _ = instance.child.kill().await;
        }
        let _ = instance.child.wait().await;
        tracing::info!(refdes = %instance.refdes, "QEMU stopped");
    }

    // Write final state
    state::write_stopped_state(
        &config.state_file,
        &started_at,
        start_time.elapsed().as_secs(),
    );

    Ok(())
}

fn chrono_now() -> String {
    // Simple ISO 8601 timestamp without chrono dependency
    let dur = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .unwrap_or_default();
    format!("{}Z", dur.as_secs())
}
```

- [ ] **Step 3: Verify it compiles**

Run: `cargo build -p simulator 2>&1 | tee /tmp/kvm-sim/build-full.log`

Expected: compiles.

- [ ] **Step 4: Run all simulator tests**

Run: `cargo test -p simulator 2>&1 | tee /tmp/kvm-sim/test-all.log`

Expected: all tests pass.

- [ ] **Step 5: Commit**

```bash
git add crates/simulator/src/state.rs crates/simulator/src/main.rs
git commit -m "feat(simulator): state emission and full orchestrator event loop"
```

---

## Task 7: Peripheral trait (future extension point)

**Files:**
- Create: `crates/simulator/src/peripheral.rs`
- Modify: `crates/simulator/src/main.rs`

Empty trait — no implementations. Just the extension point.

- [ ] **Step 1: Write the peripheral trait**

Create `crates/simulator/src/peripheral.rs`:

```rust
/// A virtual peripheral that can respond to bus data.
///
/// Implement this trait for virtual sensors, bridges, or other devices
/// that exist in the simulation but don't have their own QEMU instance.
///
/// Not used in phase A — this is the extension point for adding virtual
/// peripherals (e.g., BME280 temperature sensor, KVMD bridge) later.
pub trait Peripheral: Send + Sync {
    fn name(&self) -> &str;

    /// Called when data arrives on a net this peripheral is connected to.
    /// Returns response bytes to send back on the same net, or None.
    fn on_data(&mut self, data: &[u8]) -> Option<Vec<u8>>;
}
```

- [ ] **Step 2: Add module declaration to main.rs**

Add `mod peripheral;` to the module list in `crates/simulator/src/main.rs`.

- [ ] **Step 3: Verify it compiles**

Run: `cargo build -p simulator 2>&1 | tee /tmp/kvm-sim/build-peripheral.log`

Expected: compiles (trait is defined but unused — that's intentional).

- [ ] **Step 4: Commit**

```bash
git add crates/simulator/src/peripheral.rs crates/simulator/src/main.rs
git commit -m "feat(simulator): Peripheral trait for future virtual device models"
```

---

## Task 8: mise tasks

**Files:**
- Modify: `mise.toml`

- [ ] **Step 1: Add sim:board and sim:dev tasks**

Add to `mise.toml` (after the existing sim tasks):

```toml
[tasks."sim:board"]
description = "Run netlist-driven board simulation (ESP32-S3 + Duo S via QEMU)"
run = """
mkdir -p /tmp/kvm-sim
cargo build --workspace -p simulator --release 2>&1 | tee /tmp/kvm-sim/build.log
./target/release/simulator --config hardware/sim.toml 2>&1 | tee /tmp/kvm-sim/simulator.log
"""

[tasks."sim:dev"]
description = "Run board simulation + Astro dev server"
depends = ["sim:board"]
run = "cd site && npm run dev"
```

- [ ] **Step 2: Verify mise sees the tasks**

Run: `mise tasks | grep sim:board`

Expected: shows `sim:board` with description.

- [ ] **Step 3: Commit**

```bash
git add mise.toml
git commit -m "feat: add mise sim:board and sim:dev tasks for board simulation"
```

---

## Task 9: Simulator dashboard UI page

**Files:**
- Create: `site/src/pages/simulator.astro`
- Modify: `site/src/layouts/Layout.astro`

Same polling pattern as `converge.astro`. Polls `sim-state.json` every 1200ms.

- [ ] **Step 1: Add Simulator link to navigation**

In `site/src/layouts/Layout.astro`, add a Simulator nav link after the Pipeline link:

Find:
```html
<a href="/pipeline" class="text-[0.55rem] font-bold uppercase tracking-[0.15em] opacity-50 hover:opacity-100 hover:text-primary transition-all duration-150">Pipeline</a>
```

Add after it:
```html
<a href="/simulator" class="text-[0.55rem] font-bold uppercase tracking-[0.15em] opacity-50 hover:opacity-100 hover:text-primary transition-all duration-150">Simulator</a>
```

- [ ] **Step 2: Create the simulator page**

Create `site/src/pages/simulator.astro`:

```astro
---
import Layout from '../layouts/Layout.astro';
---
<Layout title="Board Simulator">
  <div class="min-h-screen bg-base-200">
    <!-- Header bar -->
    <div class="bg-base-100 border-b border-base-300 px-6 py-3 flex items-center justify-between sticky top-12 z-40">
      <div class="flex items-center gap-4">
        <span id="pulse" class="w-2 h-2 rounded-full bg-base-content/20"></span>
        <span class="text-xs font-bold uppercase tracking-widest">Board Simulator</span>
        <span id="status-badge" class="text-xs px-2 py-0.5 font-mono bg-base-200">offline</span>
        <span id="uptime" class="text-xs font-mono text-base-content/30"></span>
      </div>
      <div class="flex items-center gap-4">
        <a href="/dev" class="text-xs text-base-content/40 hover:text-primary transition-colors">Pipeline</a>
        <a href="/converge" class="text-xs text-base-content/40 hover:text-primary transition-colors">Convergence</a>
      </div>
    </div>

    <div class="max-w-[1400px] mx-auto p-4 grid grid-cols-12 gap-4">

      <!-- Left: Devices -->
      <div class="col-span-3 space-y-3">
        <div class="bg-base-100 p-3">
          <div class="text-[0.6rem] font-bold uppercase tracking-widest text-base-content/30 mb-2">Devices</div>
          <div id="devices-panel" class="space-y-2">
            <div class="text-xs text-base-content/20">No simulation running</div>
          </div>
        </div>
      </div>

      <!-- Center: Net Activity -->
      <div class="col-span-6 space-y-3">
        <div class="bg-base-100 p-3">
          <div class="text-[0.6rem] font-bold uppercase tracking-widest text-base-content/30 mb-2">Net Activity</div>
          <div id="nets-panel" class="space-y-1">
            <div class="text-xs text-base-content/20">No active nets</div>
          </div>
        </div>

        <div class="bg-base-100 p-3">
          <div class="flex items-center justify-between mb-2">
            <div class="text-[0.6rem] font-bold uppercase tracking-widest text-base-content/30">Traffic Summary</div>
            <div id="total-bytes" class="text-xs font-mono text-base-content/40">0 B</div>
          </div>
          <canvas id="traffic-chart" class="w-full" height="120"></canvas>
        </div>
      </div>

      <!-- Right: Log -->
      <div class="col-span-3 space-y-3">
        <div class="bg-base-100 p-3">
          <div class="text-[0.6rem] font-bold uppercase tracking-widest text-base-content/30 mb-2">Stats</div>
          <div class="grid grid-cols-2 gap-2 text-center">
            <div>
              <div id="stat-devices" class="text-2xl font-bold tabular-nums text-base-content/15">0</div>
              <div class="text-[0.55rem] uppercase tracking-wider text-base-content/30">Devices</div>
            </div>
            <div>
              <div id="stat-nets" class="text-2xl font-bold tabular-nums text-base-content/15">0</div>
              <div class="text-[0.55rem] uppercase tracking-wider text-base-content/30">Active Nets</div>
            </div>
          </div>
        </div>

        <div class="bg-base-100 p-3">
          <div class="text-[0.6rem] font-bold uppercase tracking-widest text-base-content/30 mb-2">Log</div>
          <div id="log-panel" class="text-xs text-base-content/40 space-y-0.5 max-h-64 overflow-y-auto font-mono">
            <div>Waiting for simulation...</div>
          </div>
        </div>
      </div>
    </div>
  </div>

  <style>
    @keyframes pulse-glow {
      0%, 100% { opacity: 0.3; }
      50% { opacity: 1; }
    }
    .pulse-active {
      animation: pulse-glow 1.5s ease-in-out infinite;
      background-color: oklch(var(--p));
    }
  </style>

  <script is:inline>
    const POLL = 1200;
    let prev = null;
    let trafficHistory = [];
    const $ = s => document.getElementById(s);

    function formatBytes(b) {
      if (b < 1024) return b + ' B';
      if (b < 1048576) return (b / 1024).toFixed(1) + ' KB';
      return (b / 1048576).toFixed(1) + ' MB';
    }

    function formatUptime(secs) {
      const h = Math.floor(secs / 3600);
      const m = Math.floor((secs % 3600) / 60);
      const s = secs % 60;
      return (h > 0 ? h + ':' : '') +
        String(m).padStart(2, '0') + ':' +
        String(s).padStart(2, '0');
    }

    function updateDevices(devices) {
      if (!devices || !devices.length) {
        $('devices-panel').innerHTML = '<div class="text-xs text-base-content/20">No simulation running</div>';
        return;
      }
      $('devices-panel').innerHTML = devices.map(d => {
        const color = d.status === 'running' ? 'text-success' : 'text-error';
        return `<div class="flex items-center gap-2 p-2 bg-base-200/50 rounded">
          <span class="w-1.5 h-1.5 rounded-full ${d.status === 'running' ? 'bg-success' : 'bg-error'}"></span>
          <div class="flex-1 min-w-0">
            <div class="text-xs font-bold">${d.refdes} <span class="font-normal text-base-content/50">${d.name}</span></div>
            <div class="text-[0.55rem] text-base-content/30 font-mono">PID ${d.pid}</div>
          </div>
          <span class="text-[0.55rem] font-mono ${color}">${d.status}</span>
        </div>`;
      }).join('');
    }

    function updateNets(nets) {
      if (!nets || !nets.length) {
        $('nets-panel').innerHTML = '<div class="text-xs text-base-content/20">No active nets</div>';
        return;
      }

      const maxRate = Math.max(...nets.map(n => n.bytes_per_sec), 1);

      $('nets-panel').innerHTML = nets.map(n => {
        const pct = Math.min(100, (n.bytes_per_sec / maxRate) * 100);
        const eps = n.endpoints.join(' \u2194 ');
        return `<div class="p-2 bg-base-200/50 rounded">
          <div class="flex items-center justify-between mb-1">
            <span class="text-xs font-bold font-mono">${n.name}</span>
            <span class="text-[0.55rem] font-mono text-base-content/50">${formatBytes(Math.round(n.bytes_per_sec))}/s</span>
          </div>
          <div class="w-full bg-base-300 rounded-full h-1 mb-1">
            <div class="bg-primary h-1 rounded-full transition-all duration-300" style="width: ${pct}%"></div>
          </div>
          <div class="text-[0.5rem] text-base-content/30 font-mono">${eps} \u2014 ${formatBytes(n.bytes_total)} total</div>
        </div>`;
      }).join('');

      // Total bytes
      const total = nets.reduce((sum, n) => sum + n.bytes_total, 0);
      $('total-bytes').textContent = formatBytes(total);
    }

    function drawTrafficChart(nets) {
      const totalRate = nets ? nets.reduce((sum, n) => sum + n.bytes_per_sec, 0) : 0;
      trafficHistory.push(totalRate);
      if (trafficHistory.length > 60) trafficHistory.shift();

      const canvas = $('traffic-chart');
      const ctx = canvas.getContext('2d');
      const dpr = window.devicePixelRatio || 1;
      const rect = canvas.getBoundingClientRect();
      canvas.width = rect.width * dpr;
      canvas.height = rect.height * dpr;
      ctx.scale(dpr, dpr);
      const W = rect.width;
      const H = rect.height;

      ctx.clearRect(0, 0, W, H);
      if (trafficHistory.length < 2) return;

      const maxVal = Math.max(...trafficHistory, 1);
      const stepX = W / (trafficHistory.length - 1);

      ctx.beginPath();
      ctx.strokeStyle = 'oklch(0.7 0.15 250)';
      ctx.lineWidth = 1.5;
      trafficHistory.forEach((v, i) => {
        const x = i * stepX;
        const y = H - (v / maxVal) * (H - 8) - 4;
        if (i === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      });
      ctx.stroke();

      // Fill under the line
      ctx.lineTo((trafficHistory.length - 1) * stepX, H);
      ctx.lineTo(0, H);
      ctx.closePath();
      ctx.fillStyle = 'oklch(0.7 0.15 250 / 0.1)';
      ctx.fill();
    }

    function updateStatus(data) {
      const badge = $('status-badge');
      badge.textContent = data.status;
      badge.className = `text-xs px-2 py-0.5 font-mono ${
        data.status === 'running' ? 'bg-primary/20 text-primary' :
        data.status === 'stopped' ? 'bg-error/20 text-error' : 'bg-base-200'
      }`;
      const pulse = $('pulse');
      pulse.className = data.status === 'running'
        ? 'w-2 h-2 rounded-full pulse-active'
        : 'w-2 h-2 rounded-full bg-base-content/20';

      if (data.uptime_secs != null) {
        $('uptime').textContent = formatUptime(data.uptime_secs);
      }
    }

    function updateStats(data) {
      $('stat-devices').textContent = data.devices ? data.devices.length : 0;
      $('stat-devices').className = 'text-2xl font-bold tabular-nums ' +
        (data.devices && data.devices.length ? 'text-primary' : 'text-base-content/15');
      const activeNets = data.nets ? data.nets.filter(n => n.bytes_per_sec > 0).length : 0;
      $('stat-nets').textContent = activeNets;
      $('stat-nets').className = 'text-2xl font-bold tabular-nums ' +
        (activeNets > 0 ? 'text-success' : 'text-base-content/15');
    }

    function updateLog(data) {
      if (!data.log || !data.log.length) return;
      $('log-panel').innerHTML = data.log.map(l =>
        `<div>${l}</div>`
      ).join('');
    }

    async function poll() {
      try {
        const r = await fetch('/pcb/sim-state.json?t=' + Date.now());
        if (!r.ok) return;
        const d = await r.json();
        const j = JSON.stringify(d);
        if (j === prev) {
          drawTrafficChart(d.nets);
          return;
        }
        prev = j;

        updateStatus(d);
        updateDevices(d.devices);
        updateNets(d.nets);
        drawTrafficChart(d.nets);
        updateStats(d);
        updateLog(d);
      } catch (e) {}
    }

    setInterval(poll, POLL);
    poll();
  </script>
</Layout>
```

- [ ] **Step 3: Verify the site builds**

Run: `cd /mnt/MediaVolume/home/jadams/src/gitlab.daringbit.com/josh/kvm-board/site && npm run build 2>&1 | tee /tmp/kvm-sim/site-build.log`

Expected: builds successfully with the new page.

- [ ] **Step 4: Commit**

```bash
git add site/src/pages/simulator.astro site/src/layouts/Layout.astro
git commit -m "feat(site): add simulator dashboard page with net activity monitoring"
```

---

## Task 10: Integration verification

**Files:** None (verification only)

- [ ] **Step 1: Run full workspace build**

Run: `cargo build --workspace 2>&1 | tee /tmp/kvm-sim/build-workspace.log`

Expected: all crates compile.

- [ ] **Step 2: Run full workspace tests**

Run: `cargo test --workspace 2>&1 | tee /tmp/kvm-sim/test-workspace.log`

Expected: all tests pass.

- [ ] **Step 3: Verify mise task is registered**

Run: `mise tasks 2>&1 | grep -E "sim:(board|dev)"`

Expected: both tasks listed with descriptions.

- [ ] **Step 4: Verify site builds with new page**

Run: `cd /mnt/MediaVolume/home/jadams/src/gitlab.daringbit.com/josh/kvm-board/site && npm run build 2>&1 | tee /tmp/kvm-sim/site-final-build.log`

Expected: build succeeds, `/simulator` route exists.

- [ ] **Step 5: Final commit (if any fixups needed)**

If any fixes were required during verification, commit them:

```bash
git add -A
git commit -m "fix: integration fixups for simulator crate"
```
