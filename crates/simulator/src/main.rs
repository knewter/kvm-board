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

    Ok(())
}
