use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::Instant;

use serde::Serialize;
use tokio::sync::Mutex;
use tokio::task::JoinHandle;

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

#[derive(Debug, Clone, Serialize)]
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
    pub history: Vec<f64>,
}

pub struct TrafficStats {
    pub bytes_total: HashMap<String, usize>,
    last_sample: Instant,
    prev_totals: HashMap<String, usize>,
    smoothed_rates: HashMap<String, f64>,
}

impl TrafficStats {
    pub fn new() -> Self {
        Self {
            bytes_total: HashMap::new(),
            last_sample: Instant::now(),
            prev_totals: HashMap::new(),
            smoothed_rates: HashMap::new(),
        }
    }

    pub fn record(&mut self, net_name: &str, bytes: usize) {
        *self.bytes_total.entry(net_name.to_string()).or_insert(0) += bytes;
    }

    /// Compute smoothed bytes/sec using exponential moving average.
    /// Call this every 500ms from the state writer.
    pub fn sample_rates(&mut self) -> HashMap<String, f64> {
        let elapsed = self.last_sample.elapsed().as_secs_f64().max(0.01);
        let alpha = 0.3; // EMA smoothing factor (higher = more responsive)

        for (name, &total) in &self.bytes_total {
            let prev = self.prev_totals.get(name).copied().unwrap_or(0);
            let delta = total.saturating_sub(prev);
            let instant_rate = delta as f64 / elapsed;
            let smoothed = self.smoothed_rates.get(name).copied().unwrap_or(0.0);
            let new_rate = alpha * instant_rate + (1.0 - alpha) * smoothed;
            self.smoothed_rates.insert(name.clone(), new_rate);
        }

        self.prev_totals = self.bytes_total.clone();
        self.last_sample = Instant::now();
        self.smoothed_rates.clone()
    }
}

/// Spawns a background task that writes simulator state to a JSON file every 500ms.
pub fn spawn_state_writer(
    state_file: PathBuf,
    stats: Arc<Mutex<TrafficStats>>,
    devices: Vec<DeviceState>,
    connections: Vec<NetConnection>,
    start_time: Instant,
    started_at: String,
) -> JoinHandle<()> {
    tokio::spawn(async move {
        let mut interval = tokio::time::interval(std::time::Duration::from_millis(500));
        // Per-net rate history for sparklines (last 120 samples = 60 seconds)
        let mut history: HashMap<String, Vec<f64>> = HashMap::new();
        const MAX_HISTORY: usize = 120;

        loop {
            interval.tick().await;

            let uptime_secs = start_time.elapsed().as_secs();

            let (rates, totals) = {
                let mut s = stats.lock().await;
                let rates = s.sample_rates();
                let totals = s.bytes_total.clone();
                (rates, totals)
            };

            let nets: Vec<NetState> = connections
                .iter()
                .map(|conn| {
                    let endpoints: Vec<String> = conn
                        .endpoints
                        .iter()
                        .map(|ep| format!("{}.{}", ep.refdes, ep.chardev_name))
                        .collect();
                    let rate = rates.get(&conn.net_name).copied().unwrap_or(0.0);
                    let hist = history.entry(conn.net_name.clone()).or_default();
                    hist.push(rate);
                    if hist.len() > MAX_HISTORY {
                        hist.drain(..hist.len() - MAX_HISTORY);
                    }
                    NetState {
                        name: conn.net_name.clone(),
                        endpoints,
                        bytes_total: totals.get(&conn.net_name).copied().unwrap_or(0),
                        bytes_per_sec: rate,
                        history: hist.clone(),
                    }
                })
                .collect();

            let state = SimState {
                status: "running".into(),
                started_at: started_at.clone(),
                uptime_secs,
                devices: devices.clone(),
                nets,
                log: vec![],
            };

            if let Ok(json) = serde_json::to_string_pretty(&state) {
                let _ = std::fs::write(&state_file, json);
            }
        }
    })
}

/// Write a final "stopped" state to the state file.
pub fn write_stopped_state(state_file: &Path, started_at: &str, uptime_secs: u64) {
    let state = SimState {
        status: "stopped".into(),
        started_at: started_at.into(),
        uptime_secs,
        devices: vec![],
        nets: vec![],
        log: vec!["Simulator stopped".into()],
    };

    if let Ok(json) = serde_json::to_string_pretty(&state) {
        let _ = std::fs::write(state_file, json);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_traffic_stats_record_and_totals() {
        let mut stats = TrafficStats::new();
        stats.record("UART_TX", 100);
        stats.record("UART_TX", 50);
        stats.record("UART_RX", 200);

        assert_eq!(stats.bytes_total["UART_TX"], 150);
        assert_eq!(stats.bytes_total["UART_RX"], 200);
    }

    #[test]
    fn test_traffic_stats_sample_rates() {
        let mut stats = TrafficStats::new();
        stats.record("UART_TX", 100);

        let rates = stats.sample_rates();
        assert!(rates.contains_key("UART_TX"));
        assert!(rates["UART_TX"] > 0.0);

        // Totals should remain
        assert_eq!(stats.bytes_total["UART_TX"], 100);

        // Second sample with no new data — rate decays toward 0
        let rates2 = stats.sample_rates();
        assert!(rates2["UART_TX"] < rates["UART_TX"]);
    }

    #[test]
    fn test_write_stopped_state() {
        let dir = std::env::temp_dir().join("kvm-sim-test");
        let _ = std::fs::create_dir_all(&dir);
        let state_file = dir.join("test-stopped-state.json");

        write_stopped_state(&state_file, "1234567890Z", 42);

        let content = std::fs::read_to_string(&state_file).expect("should read state file");
        let parsed: serde_json::Value =
            serde_json::from_str(&content).expect("should parse JSON");

        assert_eq!(parsed["status"], "stopped");
        assert_eq!(parsed["started_at"], "1234567890Z");
        assert_eq!(parsed["uptime_secs"], 42);

        let _ = std::fs::remove_file(&state_file);
    }
}
