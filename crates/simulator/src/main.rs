mod config;
mod netlist;
mod peripheral;
mod qemu;
mod router;
mod state;

use std::collections::HashMap;
use std::path::PathBuf;
use std::sync::Arc;
use std::time::{Duration, Instant};

use config::DeviceType;
use tokio::sync::Mutex;

fn chrono_now() -> String {
    let dur = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .unwrap_or_default();
    format!("{}Z", dur.as_secs())
}

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env()
                .unwrap_or_else(|_| "simulator=info".into()),
        )
        .init();

    // 1. Load config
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

    std::fs::create_dir_all(&config.socket_dir)?;

    // 2. Load PCB netlist + resolve connections
    let components: Vec<designgraph::model::Component> = config
        .device
        .iter()
        .map(|d| designgraph::model::Component {
            ref_: d.refdes.clone(),
            value: d.name.clone(),
            footprint: String::new(),
            mpn: None,
            subcircuit: None,
            pins: indexmap::IndexMap::new(),
        })
        .collect();

    let mut dg = designgraph::model::DesignGraph {
        board: designgraph::model::Board {
            name: "kvm-carrier".into(),
            description: None,
            revision: None,
            width: 120.0,
            height: 92.0,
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

    // 3. Spawn devices — QEMU instances and pipe devices
    //    Build a unified chardev socket map: (refdes, chardev_label) → socket_path
    let mut instances: Vec<qemu::QemuInstance> = Vec::new();
    let mut pipe_devices: Vec<qemu::PipeDevice> = Vec::new();
    let mut all_chardev_paths: HashMap<String, HashMap<String, PathBuf>> = HashMap::new();
    let mut device_states: Vec<state::DeviceState> = Vec::new();

    for device in &config.device {
        match device.device_type {
            DeviceType::Qemu => {
                match qemu::spawn(device, &config.socket_dir).await {
                    Ok(mut instance) => {
                        tokio::time::sleep(Duration::from_millis(200)).await;
                        match instance.child.try_wait() {
                            Ok(Some(status)) => {
                                tracing::error!(
                                    refdes = %instance.refdes,
                                    exit_code = ?status.code(),
                                    "QEMU exited immediately, skipping"
                                );
                            }
                            _ => {
                                device_states.push(state::DeviceState {
                                    refdes: instance.refdes.clone(),
                                    name: instance.name.clone(),
                                    pid: instance.child.id().unwrap_or(0),
                                    status: "running".into(),
                                });
                                all_chardev_paths.insert(
                                    instance.refdes.clone(),
                                    instance.chardev_socket_paths.clone(),
                                );
                                instances.push(instance);
                            }
                        }
                    }
                    Err(e) => {
                        tracing::error!(refdes = %device.refdes, error = %e, "Failed to spawn QEMU");
                    }
                }
            }
            DeviceType::Pipe => {
                match qemu::create_pipe_device(device, &config.socket_dir).await {
                    Ok(pipe) => {
                        device_states.push(state::DeviceState {
                            refdes: pipe.refdes.clone(),
                            name: pipe.name.clone(),
                            pid: 0,
                            status: "pipe".into(),
                        });
                        all_chardev_paths.insert(
                            pipe.refdes.clone(),
                            pipe.chardev_socket_paths.clone(),
                        );
                        pipe_devices.push(pipe);
                    }
                    Err(e) => {
                        tracing::error!(refdes = %device.refdes, error = %e, "Failed to create pipe");
                    }
                }
            }
        }
    }

    if instances.is_empty() && pipe_devices.is_empty() {
        return Err("No devices could be created".into());
    }

    // 4. Connect chardev sockets and spawn routes
    let timeout = Duration::from_secs(30); // longer timeout for pipe devices (waiting for external processes)
    let stats = Arc::new(Mutex::new(state::TrafficStats::new()));
    let mut route_handles = Vec::new();
    let mut connected_pairs: std::collections::HashSet<(PathBuf, PathBuf)> =
        std::collections::HashSet::new();

    // Resolve socket paths using the unified map
    for conn in &connections {
        let mut socket_paths: Vec<(String, PathBuf, bool)> = Vec::new(); // (label, path, is_pipe)

        for ep in &conn.endpoints {
            if let Some(chardevs) = all_chardev_paths.get(&ep.refdes) {
                if let Some(path) = chardevs.get(&ep.chardev_name) {
                    let is_pipe = pipe_devices.iter().any(|p| p.refdes == ep.refdes);
                    socket_paths.push((
                        format!("{}.{}", ep.refdes, ep.chardev_name),
                        path.clone(),
                        is_pipe,
                    ));
                }
            }
        }

        if socket_paths.len() == 2 {
            let (label_a, path_a, is_pipe_a) = &socket_paths[0];
            let (label_b, path_b, is_pipe_b) = &socket_paths[1];

            let pair = if path_a < path_b {
                (path_a.clone(), path_b.clone())
            } else {
                (path_b.clone(), path_a.clone())
            };

            if !connected_pairs.insert(pair) {
                tracing::debug!(net = %conn.net_name, "Skipping duplicate socket pair");
                continue;
            }

            // For pipe devices, accept incoming connections (server mode)
            // For QEMU devices, connect to QEMU's server socket (client mode)
            let stream_a = if *is_pipe_a {
                match qemu::accept_pipe_client(path_a, timeout).await {
                    Ok(s) => s,
                    Err(e) => {
                        tracing::warn!(net = %conn.net_name, path = %path_a.display(), error = %e, "Pipe accept failed");
                        continue;
                    }
                }
            } else {
                match qemu::connect_chardev(path_a, timeout).await {
                    Ok(s) => s,
                    Err(e) => {
                        tracing::warn!(net = %conn.net_name, path = %path_a.display(), error = %e, "Chardev connect failed");
                        continue;
                    }
                }
            };

            let stream_b = if *is_pipe_b {
                match qemu::accept_pipe_client(path_b, timeout).await {
                    Ok(s) => s,
                    Err(e) => {
                        tracing::warn!(net = %conn.net_name, path = %path_b.display(), error = %e, "Pipe accept failed");
                        continue;
                    }
                }
            } else {
                match qemu::connect_chardev(path_b, timeout).await {
                    Ok(s) => s,
                    Err(e) => {
                        tracing::warn!(net = %conn.net_name, path = %path_b.display(), error = %e, "Chardev connect failed");
                        continue;
                    }
                }
            };

            tracing::info!(
                net = %conn.net_name,
                a = %label_a,
                b = %label_b,
                "Route active"
            );

            let handle = router::spawn_two_way_route(
                conn.net_name.clone(),
                label_a.clone(),
                stream_a,
                label_b.clone(),
                stream_b,
                Arc::clone(&stats),
            );
            route_handles.push(handle);
        } else {
            tracing::warn!(
                net = %conn.net_name,
                found = socket_paths.len(),
                "Skipping net: expected 2 endpoints"
            );
        }
    }

    // 5. Release all QEMUs via GDB continue
    for instance in &instances {
        if let Err(e) = qemu::gdb_continue(instance.gdb_port).await {
            tracing::warn!(refdes = %instance.refdes, error = %e, "GDB continue failed");
        } else {
            tracing::info!(refdes = %instance.refdes, "Released QEMU (running)");
        }
    }

    // 6. Start state writer
    let start_time = Instant::now();
    let started_at = chrono_now();
    let state_writer = state::spawn_state_writer(
        config.state_file.clone(),
        Arc::clone(&stats),
        device_states,
        connections.clone(),
        start_time,
        started_at.clone(),
    );

    tracing::info!("Simulation running. Press Ctrl-C to stop.");

    // 7. Wait for Ctrl-C
    tokio::signal::ctrl_c().await?;
    tracing::info!("Shutting down...");

    // 8. Cleanup
    for handle in &route_handles {
        handle.abort();
    }
    state_writer.abort();

    for instance in &mut instances {
        if let Err(e) = qemu::qmp_quit(&instance.qmp_socket_path).await {
            tracing::warn!(refdes = %instance.refdes, error = %e, "QMP quit failed, killing");
            let _ = instance.child.kill().await;
        }
        let _ = instance.child.wait().await;
        tracing::info!(refdes = %instance.refdes, "QEMU stopped");
    }

    // Clean up pipe sockets
    for pipe in &pipe_devices {
        for path in pipe.chardev_socket_paths.values() {
            let _ = std::fs::remove_file(path);
        }
    }

    state::write_stopped_state(&config.state_file, &started_at, start_time.elapsed().as_secs());
    tracing::info!("Stopped");

    Ok(())
}
