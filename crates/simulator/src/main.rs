mod config;
mod netlist;
mod peripheral;
mod qemu;
mod router;
mod state;

use std::path::PathBuf;
use std::sync::Arc;
use std::time::{Duration, Instant};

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

    // Ensure socket directory exists
    std::fs::create_dir_all(&config.socket_dir)?;

    // 2. Load PCB netlist + resolve connections
    //
    // Pre-populate components from sim config devices so that
    // load_kicad_pcb_pad_nets can match footprints to components.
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

    // 3. Spawn QEMU instances (continue on failure so partial sims work)
    let mut instances = Vec::new();
    for device in &config.device {
        match qemu::spawn(device, &config.socket_dir).await {
            Ok(mut instance) => {
                // Brief delay then check if process is still alive
                tokio::time::sleep(Duration::from_millis(200)).await;
                match instance.child.try_wait() {
                    Ok(Some(status)) => {
                        tracing::error!(
                            refdes = %instance.refdes,
                            exit_code = ?status.code(),
                            "QEMU exited immediately after spawn, skipping device"
                        );
                    }
                    _ => instances.push(instance),
                }
            }
            Err(e) => {
                tracing::error!(refdes = %device.refdes, error = %e, "Failed to spawn QEMU, skipping device");
            }
        }
    }

    if instances.is_empty() {
        return Err("No QEMU instances could be spawned".into());
    }

    // 4. Build DeviceState list from instances
    let device_states: Vec<state::DeviceState> = instances
        .iter()
        .map(|inst| state::DeviceState {
            refdes: inst.refdes.clone(),
            name: inst.name.clone(),
            pid: inst.child.id().unwrap_or(0),
            status: "running".into(),
        })
        .collect();

    // 5. Connect chardev sockets (10s timeout)
    let timeout = Duration::from_secs(10);
    let stats = Arc::new(Mutex::new(state::TrafficStats::new()));
    let mut route_handles = Vec::new();

    // Deduplicate connections that resolve to the same socket pair.
    // UART TX and RX are separate nets but share the same bidirectional chardev socket,
    // so we only connect each unique socket pair once.
    let mut connected_pairs: std::collections::HashSet<(PathBuf, PathBuf)> =
        std::collections::HashSet::new();

    for conn in &connections {
        // 6. For each 2-endpoint connection, resolve sockets and spawn route
        let socket_paths = router::resolve_socket_paths(conn, &instances);

        if socket_paths.len() == 2 {
            let (label_a, path_a) = &socket_paths[0];
            let (label_b, path_b) = &socket_paths[1];

            // Normalize pair order for dedup
            let pair = if path_a < path_b {
                (path_a.clone(), path_b.clone())
            } else {
                (path_b.clone(), path_a.clone())
            };

            if !connected_pairs.insert(pair) {
                tracing::debug!(
                    net = %conn.net_name,
                    "Skipping duplicate socket pair (already connected)"
                );
                continue;
            }

            let stream_a = match qemu::connect_chardev(path_a, timeout).await {
                Ok(s) => s,
                Err(e) => {
                    tracing::warn!(net = %conn.net_name, path = %path_a.display(), error = %e, "Chardev connect failed, skipping net");
                    continue;
                }
            };
            let stream_b = match qemu::connect_chardev(path_b, timeout).await {
                Ok(s) => s,
                Err(e) => {
                    tracing::warn!(net = %conn.net_name, path = %path_b.display(), error = %e, "Chardev connect failed, skipping net");
                    continue;
                }
            };

            tracing::info!(
                net = %conn.net_name,
                a = %label_a,
                b = %label_b,
                "Connected chardev sockets"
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
                "Skipping net: expected 2 socket endpoints"
            );
        }
    }

    // 7. Release all QEMUs via GDB continue
    for instance in &instances {
        qemu::gdb_continue(instance.gdb_port).await?;
        tracing::info!(refdes = %instance.refdes, "Released QEMU (running)");
    }

    // 8. Start state writer background task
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

    tracing::info!("All QEMU instances running. Press Ctrl-C to stop.");

    // 9. Wait for Ctrl-C
    tokio::signal::ctrl_c().await?;
    tracing::info!("Shutting down...");

    // 10. Abort route tasks, QMP quit, write stopped state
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

    let uptime_secs = start_time.elapsed().as_secs();
    state::write_stopped_state(&config.state_file, &started_at, uptime_secs);
    tracing::info!(uptime_secs, "Wrote stopped state");

    Ok(())
}
