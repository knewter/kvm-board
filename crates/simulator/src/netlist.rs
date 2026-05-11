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

/// Load pad-to-net assignments from a KiCad PCB file into the DesignGraph.
pub fn load_pcb_netlist(
    dg: &mut DesignGraph,
    pcb_path: &Path,
) -> Result<usize, Box<dyn std::error::Error>> {
    let count = dg.load_kicad_pcb_pad_nets(pcb_path)?;
    tracing::info!(pad_nets = count, "Loaded pad-to-net assignments from PCB");
    Ok(count)
}

/// For each device's `pin_map` entries, look up which net that pin belongs to
/// in the DesignGraph components. Group endpoints by net. Return only nets with
/// 2+ endpoints.
pub fn resolve_connections(dg: &DesignGraph, devices: &[DeviceConfig]) -> Vec<NetConnection> {
    // Build HashMap<(refdes, pad_name), net_name> from all components' pins.
    // Store both the full ref (e.g. "psu.U1") and the suffix (e.g. "U1").
    let mut pin_to_net: HashMap<(String, String), String> = HashMap::new();
    for comp in &dg.components {
        for (pad_name, net_name) in &comp.pins {
            if net_name.is_empty() {
                continue;
            }
            // Store with full ref
            pin_to_net.insert((comp.ref_.clone(), pad_name.clone()), net_name.clone());
            // Also store with suffix (part after last '.')
            if let Some(suffix) = comp.ref_.rsplit('.').next() {
                if suffix != comp.ref_ {
                    pin_to_net.insert((suffix.to_string(), pad_name.clone()), net_name.clone());
                }
            }
        }
    }

    // Group endpoints by net name
    let mut net_endpoints: HashMap<String, Vec<ChardevEndpoint>> = HashMap::new();

    for device in devices {
        for (chardev_key, pin_name) in &device.pin_map {
            // Look up the net for this device's pin
            let net_name = pin_to_net
                .get(&(device.refdes.clone(), pin_name.clone()))
                .cloned();

            if let Some(net_name) = net_name {
                // Strip _TX/_RX suffix to get the chardev group name
                let chardev_name = chardev_key
                    .strip_suffix("_TX")
                    .or_else(|| chardev_key.strip_suffix("_RX"))
                    .unwrap_or(chardev_key)
                    .to_string();

                let endpoint = ChardevEndpoint {
                    refdes: device.refdes.clone(),
                    device_name: device.name.clone(),
                    chardev_name,
                    pin_name: pin_name.clone(),
                };

                net_endpoints.entry(net_name).or_default().push(endpoint);
            }
        }
    }

    // Return only nets with 2+ endpoints
    let mut connections: Vec<NetConnection> = net_endpoints
        .into_iter()
        .filter(|(_, eps)| eps.len() >= 2)
        .map(|(net_name, endpoints)| NetConnection {
            net_name,
            endpoints,
        })
        .collect();

    // Sort for deterministic output
    connections.sort_by(|a, b| a.net_name.cmp(&b.net_name));
    connections
}

#[cfg(test)]
mod tests {
    use super::*;
    use designgraph::model::{Board, Component};
    use indexmap::IndexMap;

    fn make_dg(components: Vec<Component>) -> DesignGraph {
        DesignGraph {
            board: Board {
                name: "test".into(),
                description: None,
                revision: None,
                width: 100.0,
                height: 100.0,
                layers: 4,
                stackup: None,
                net_classes: Vec::new(),
                stackup_vias: Vec::new(),
            },
            components,
            nets: vec![],
            constraints: None,
            placement: None,
            routing: None,
            violations: vec![],
            routing_constraints: None,
        }
    }

    fn make_device(refdes: &str, name: &str, pin_map: Vec<(&str, &str)>) -> DeviceConfig {
        DeviceConfig {
            refdes: refdes.into(),
            name: name.into(),
            device_type: crate::config::DeviceType::Qemu,
            qemu_bin: "qemu".into(),
            machine: "virt".into(),
            firmware: "fw".into(),
            gdb_port: 1234,
            chardevs: HashMap::new(),
            pin_map: pin_map
                .into_iter()
                .map(|(k, v)| (k.to_string(), v.to_string()))
                .collect(),
            extra_qmp: vec![],
        }
    }

    #[test]
    fn test_resolve_connections_finds_shared_nets() {
        // U1: GPIO17 -> UART_TX net, GPIO18 -> UART_RX net
        let mut u1_pins = IndexMap::new();
        u1_pins.insert("GPIO17".to_string(), "UART_TX".to_string());
        u1_pins.insert("GPIO18".to_string(), "UART_RX".to_string());

        // U2: RX -> UART_TX net, TX -> UART_RX net
        let mut u2_pins = IndexMap::new();
        u2_pins.insert("RX".to_string(), "UART_TX".to_string());
        u2_pins.insert("TX".to_string(), "UART_RX".to_string());

        let dg = make_dg(vec![
            Component {
                ref_: "U1".into(),
                value: "ESP32".into(),
                footprint: "QFN".into(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: u1_pins,
                swappable_pad_groups: vec![],
            },
            Component {
                ref_: "U2".into(),
                value: "DuoS".into(),
                footprint: "QFN".into(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: u2_pins,
                swappable_pad_groups: vec![],
            },
        ]);

        let devices = vec![
            make_device(
                "U1",
                "ESP32-S3",
                vec![("UART1_TX", "GPIO17"), ("UART1_RX", "GPIO18")],
            ),
            make_device("U2", "Duo S", vec![("UART0_TX", "RX"), ("UART0_RX", "TX")]),
        ];

        let connections = resolve_connections(&dg, &devices);
        assert_eq!(
            connections.len(),
            2,
            "Expected 2 connections (UART_TX and UART_RX nets)"
        );

        for conn in &connections {
            assert_eq!(conn.endpoints.len(), 2, "Each net should have 2 endpoints");
            let refdes_set: Vec<&str> = conn.endpoints.iter().map(|e| e.refdes.as_str()).collect();
            assert!(refdes_set.contains(&"U1"), "U1 should be an endpoint");
            assert!(refdes_set.contains(&"U2"), "U2 should be an endpoint");
        }

        // Check that chardev names have suffixes stripped
        for conn in &connections {
            for ep in &conn.endpoints {
                assert!(
                    !ep.chardev_name.ends_with("_TX") && !ep.chardev_name.ends_with("_RX"),
                    "Chardev name '{}' should not end with _TX or _RX",
                    ep.chardev_name
                );
            }
        }
    }

    #[test]
    fn test_resolve_connections_ignores_unconnected_nets() {
        // U1 with a pin on a shared net
        let mut u1_pins = IndexMap::new();
        u1_pins.insert("GPIO17".to_string(), "UART_TX".to_string());

        // R1 with a pin on an orphan net (R1 is NOT a device)
        let mut r1_pins = IndexMap::new();
        r1_pins.insert("1".to_string(), "ORPHAN_NET".to_string());

        let dg = make_dg(vec![
            Component {
                ref_: "U1".into(),
                value: "ESP32".into(),
                footprint: "QFN".into(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: u1_pins,
                swappable_pad_groups: vec![],
            },
            Component {
                ref_: "R1".into(),
                value: "10k".into(),
                footprint: "0402".into(),
                mpn: None,
                model: None,
                subcircuit: None,
                pins: r1_pins,
                swappable_pad_groups: vec![],
            },
        ]);

        // Only U1 is a device; R1 is passive, not in devices list
        let devices = vec![make_device("U1", "ESP32-S3", vec![("UART1_TX", "GPIO17")])];

        let connections = resolve_connections(&dg, &devices);

        // UART_TX has only 1 endpoint (U1), so it should NOT appear
        // ORPHAN_NET has 0 device endpoints, so it should NOT appear
        assert!(
            connections.is_empty(),
            "No connections should exist when no net has 2+ device endpoints"
        );

        // Also verify ORPHAN_NET specifically doesn't appear
        let net_names: Vec<&str> = connections.iter().map(|c| c.net_name.as_str()).collect();
        assert!(
            !net_names.contains(&"ORPHAN_NET"),
            "ORPHAN_NET should not appear in connections"
        );
    }
}
