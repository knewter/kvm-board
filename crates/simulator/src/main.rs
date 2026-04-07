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

    Ok(())
}
