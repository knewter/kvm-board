# Netlist-Driven Board Simulator

**Date:** 2026-04-06
**Status:** Design approved

## Overview

A Rust orchestrator that reads the PCB netlist from `designgraph`, spawns QEMU instances for each MCU/SBC on the board, and routes data between them over Unix sockets according to which pins share nets. This turns the `.kicad_pcb` file into a runnable simulation — change the PCB, change the simulation wiring automatically.

Two phases:
- **Phase A:** Two QEMU instances (ESP32-S3 + RISC-V virt) exchanging UART traffic routed through the PCB netlist
- **Phase B:** Astro UI page showing simulation state (devices, net activity, log tail)

## Architecture

```
                       +----------------------------------+
                       |   crates/simulator (Rust bin)    |
                       |                                  |
   .kicad_pcb ------->|  netlist.rs: net->pins map       |
   (designgraph)       |  config.rs: sim.toml loader      |
                       |  qemu.rs: process lifecycle      |
                       |  router.rs: tokio bus fan-out    |
                       |  peripheral.rs: trait (future)   |
                       |  state.rs: JSON emitter          |
                       +----+----------------+------------+
                            |                |
               unix socket  |                | unix socket
                            |                |
                   +--------v------+  +------v----------+
                   | qemu-system-  |  | qemu-system-    |
                   |   xtensa      |  |   riscv64       |
                   | -M esp32s3    |  | -M virt         |
                   | kvm-firmware  |  | tinycore.iso    |
                   | -gdb :1234    |  | -gdb :1235      |
                   +---------------+  +-----------------+

   sim-state.json ---> site/src/pages/simulator.astro (polls every 1200ms)
```

## Crate: `crates/simulator/`

### Files

| File | Purpose |
|------|---------|
| `main.rs` | CLI entry: load config, parse netlist, spawn QEMUs, run event loop |
| `netlist.rs` | Extract `HashMap<NetName, Vec<(RefDes, PadName)>>` from `.kicad_pcb` via designgraph |
| `qemu.rs` | Spawn QEMU with chardev sockets + GDB port, send GDB `c` to release, QMP `quit` to stop |
| `router.rs` | Per-net tokio tasks: read from one endpoint, fan-out to all others on same net |
| `peripheral.rs` | `Peripheral` trait + registry (no implementations in phase A) |
| `state.rs` | Collect traffic stats, write `sim-state.json` every 500ms |
| `config.rs` | Parse `hardware/sim.toml` |

### Dependencies

```toml
[dependencies]
designgraph = { path = "../designgraph" }
tokio = { version = "1", features = ["full"] }
serde = { version = "1", features = ["derive"] }
serde_json = "1"
toml = "0.8"
tracing = "0.1"
tracing-subscriber = "0.3"
```

No external QEMU/GDB crates. GDB Remote Serial Protocol client is ~50 lines (packets: `?`, `c`, `g`). QMP is JSON over Unix socket.

## Config: `hardware/sim.toml`

```toml
pcb_file = "hardware/kvm-carrier.kicad_pcb"
state_file = "site/public/pcb/sim-state.json"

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

## Netlist Extraction

The orchestrator uses `designgraph` to load the `.kicad_pcb` and extract pad-level net assignments: `(refdes, pad_name) -> net_name`.

**Prerequisite:** The designgraph KiCad PCB importer must correctly parse pad-to-net assignments from the PCB file. This is currently broken (all pads have zero net assignments). Fixing this is a required first step before the simulator can work.

**Wiring logic:** For each device's `pin_map` entry (e.g., `U1.GPIO17`), look up which net that pad belongs to. Find all other device pins on the same net. Connect their chardev sockets together.

## Runtime Behavior

### Startup

1. Parse `hardware/sim.toml`
2. Load `.kicad_pcb` via designgraph, build net graph
3. Resolve chardev-to-net mappings for each device
4. Create `/tmp/kvm-sim/` directory, generate Unix socket paths
5. Spawn QEMU processes with `-S` (paused), chardev sockets, GDB ports
6. Wait for chardev socket connections
7. Send GDB `c` to all instances (synchronized start)
8. Enter tokio event loop

### Event Loop

Per-net tokio tasks shuttle bytes between endpoints:

```rust
// For each net with 2+ chardev endpoints:
loop {
    tokio::select! {
        bytes = a.read_buf() => { b.write_all(&bytes); stats.record(net, bytes.len()); }
        bytes = b.read_buf() => { a.write_all(&bytes); stats.record(net, bytes.len()); }
    }
}
```

For nets with >2 endpoints (bus topology), fan-out to all others.

### State Emission

Background task writes `site/public/pcb/sim-state.json` every 500ms:

```json
{
  "status": "running",
  "started_at": "2026-04-06T12:00:00Z",
  "uptime_secs": 42,
  "devices": [
    { "refdes": "U1", "name": "ESP32-S3", "pid": 12345, "status": "running" },
    { "refdes": "U2", "name": "Duo S", "pid": 12346, "status": "running" }
  ],
  "nets": [
    {
      "name": "UART_TX",
      "endpoints": ["U1.GPIO17", "U2.RX"],
      "bytes_total": 1024,
      "bytes_per_sec": 48,
      "last_activity": "2026-04-06T12:00:41Z"
    }
  ],
  "log": ["[12:00:00] Loaded 47 nets from kvm-carrier.kicad_pcb", "..."]
}
```

### Shutdown

Ctrl-C (SIGINT) -> send QMP `{"execute": "quit"}` to each QEMU -> await process exit -> write final state with `"status": "stopped"`.

## Peripheral Trait (Phase A: empty, future use)

```rust
#[async_trait]
pub trait Peripheral: Send + Sync {
    fn name(&self) -> &str;
    async fn on_bus_event(&mut self, data: &[u8]) -> Option<Vec<u8>>;
}
```

No implementations in phase A. This is the extension point for virtual sensors, and eventually for bridging the KVMD Python stack (the full-stack goal).

## UI: `site/src/pages/simulator.astro`

Polls `/pcb/sim-state.json` every 1200ms. Same pattern as `converge.astro` and `dev.astro`.

### Layout

- **Header:** Status indicator (running/stopped), uptime
- **Devices panel:** Card per QEMU instance — refdes, chip name, PID, status dot
- **Net Activity panel:** List of active nets with name, endpoints, bytes/sec, relative throughput bars (DaisyUI progress). Sorted by activity.
- **Log panel:** Last 20 log lines from orchestrator

### Styling

DaisyUI + Tailwind, matching existing site theme system. No new dependencies.

### Navigation

Add "Simulator" to the site nav bar alongside existing Pipeline, Convergence, etc.

## mise Tasks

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

## Implementation Order

1. Fix designgraph PCB importer to extract pad-level net assignments
2. Create `crates/simulator/` with config parsing and netlist extraction
3. QEMU process management (spawn, chardev sockets, GDB release, shutdown)
4. Bus router (tokio per-net byte fan-out)
5. State emission (JSON file for UI)
6. Integration test: two QEMUs exchange UART bytes through the netlist
7. mise task `sim:board`
8. Astro UI page `simulator.astro`
9. mise task `sim:dev`

## Known Limitations

- **UART only for phase A.** I2C/SPI chardev exposure requires patching QEMU — out of scope.
- **No WiFi/BLE.** Espressif QEMU stubs out radios.
- **Duo S is generic virt, not SG2000.** Fine for Linux userspace; low-level peripherals won't match.
- **No deterministic time sync.** Both QEMUs free-run. Add `-icount` and GDB sync barriers later if needed.
- **No analog simulation.** Digital protocol-level only. SPICE integration (paprika/ngspice) is a future possibility.

## Follow-up: Full-Stack Simulation

After phase A+B work, the next goal is running real `kvm-firmware` on ESP32-S3 + the actual KVMD Python stack on RISC-V Linux — full KVM pipeline simulated end-to-end. The `Peripheral` trait and the orchestrator's device-agnostic routing make this a configuration change rather than an architecture change.
