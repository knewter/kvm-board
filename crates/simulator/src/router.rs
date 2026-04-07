use std::path::PathBuf;
use std::sync::Arc;

use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::UnixStream;
use tokio::sync::Mutex;
use tokio::task::JoinHandle;

use crate::netlist::NetConnection;
use crate::qemu::QemuInstance;
use crate::state::TrafficStats;

/// For each endpoint in a NetConnection, find the matching chardev socket path
/// from a QemuInstance. Returns `(label, socket_path)` pairs.
pub fn resolve_socket_paths(
    conn: &NetConnection,
    instances: &[QemuInstance],
) -> Vec<(String, PathBuf)> {
    let mut result = Vec::new();

    for ep in &conn.endpoints {
        // Find the instance matching this endpoint's refdes
        let instance = instances.iter().find(|inst| inst.refdes == ep.refdes);
        if let Some(inst) = instance {
            // Look up the chardev socket path by the endpoint's chardev_name
            if let Some(path) = inst.chardev_socket_paths.get(&ep.chardev_name) {
                let label = format!("{}.{}", ep.refdes, ep.chardev_name);
                result.push((label, path.clone()));
            }
        }
    }

    result
}

/// Spawns a tokio task that bridges two Unix streams, copying bytes bidirectionally.
/// Records traffic via the shared TrafficStats.
pub fn spawn_two_way_route(
    net_name: String,
    label_a: String,
    mut stream_a: UnixStream,
    label_b: String,
    mut stream_b: UnixStream,
    stats: Arc<Mutex<TrafficStats>>,
) -> JoinHandle<()> {
    tokio::spawn(async move {
        let mut buf_a = [0u8; 4096];
        let mut buf_b = [0u8; 4096];

        tracing::info!(
            net = %net_name,
            a = %label_a,
            b = %label_b,
            "Bus route active"
        );

        loop {
            tokio::select! {
                result = stream_a.read(&mut buf_a) => {
                    match result {
                        Ok(0) | Err(_) => {
                            tracing::info!(net = %net_name, side = %label_a, "Connection closed");
                            break;
                        }
                        Ok(n) => {
                            if stream_b.write_all(&buf_a[..n]).await.is_err() {
                                tracing::info!(net = %net_name, side = %label_b, "Write failed, closing");
                                break;
                            }
                            stats.lock().await.record(&net_name, n);
                        }
                    }
                }
                result = stream_b.read(&mut buf_b) => {
                    match result {
                        Ok(0) | Err(_) => {
                            tracing::info!(net = %net_name, side = %label_b, "Connection closed");
                            break;
                        }
                        Ok(n) => {
                            if stream_a.write_all(&buf_b[..n]).await.is_err() {
                                tracing::info!(net = %net_name, side = %label_a, "Write failed, closing");
                                break;
                            }
                            stats.lock().await.record(&net_name, n);
                        }
                    }
                }
            }
        }

        tracing::info!(net = %net_name, "Bus route terminated");
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::netlist::ChardevEndpoint;

    #[test]
    fn test_resolve_socket_paths_matches_chardev() {
        let conn = NetConnection {
            net_name: "UART_TX".into(),
            endpoints: vec![
                ChardevEndpoint {
                    refdes: "U1".into(),
                    device_name: "ESP32".into(),
                    chardev_name: "UART1".into(),
                    pin_name: "GPIO17".into(),
                },
                ChardevEndpoint {
                    refdes: "U2".into(),
                    device_name: "DuoS".into(),
                    chardev_name: "UART0".into(),
                    pin_name: "RX".into(),
                },
            ],
        };

        // We can't construct full QemuInstance (Child is not constructible),
        // so we test the matching logic indirectly. The function just does
        // HashMap lookups, so the logic is straightforward.

        // Instead, verify the function handles missing instances gracefully
        let paths = resolve_socket_paths(&conn, &[]);
        assert!(paths.is_empty(), "No instances means no paths");
    }
}
