# kehVM Pipeline V2 — Convergent PCB Design System

> A Rust-core, TOML-defined, constraint-driven PCB design system that replaces KiCad file passing with a unified in-memory DesignGraph. Circuits are defined in hierarchical TOML. Placement, routing, and verification operate on the same graph. Convergence is automatic.

## Motivation

Our current pipeline (Python scripts passing KiCad files) works but has structural limits:
- Each stage re-parses KiCad files (slow, lossy)
- No feedback loop without manually running `iterate.py`
- Circuit definition is 2500 lines of S-expression string manipulation
- Constraints live in a separate file from the circuit they constrain
- No live preview — edit, run, wait, open KiCad

Commercial tools (JITX, Cadence Allegro) solve this with unified data models and automatic convergence. We can build the open-source equivalent.

## Architecture Overview

```
TOML files (circuit + constraints)
    ↓
DesignGraph (Rust, in-memory)
    ↓
┌─────────────────────────────────┐
│ Convergence Engine              │
│   ├── Analytical Placer (PyTorch)│
│   ├── Router (Rust, topological)│
│   ├── DRC (built-in + kicad-cli)│
│   └── Feedback loop (automatic) │
└─────────────────────────────────┘
    ↓
KiCad export (.kicad_pcb, .kicad_sch)
    ↓
Live preview (WebSocket → browser)
    ↓
CI/CD (DRC as tests)
```

## Phases

| Phase | Deliverable | Depends On |
|-------|------------|-----------|
| 1. DesignGraph | Rust data model + TOML parser + KiCad export + PyO3 bindings | Nothing |
| 2. Convergence Engine | Automatic placement↔routing↔DRC loop | Phase 1 |
| 3. Topological Router | Rubber-band-equivalent routing in Rust | Phase 1 |
| 4. Live Preview | WebSocket streaming of solver state to browser | Phase 1 |
| 5. CI/CD | DRC-as-tests in GitLab CI | Phase 1 |

---

## Phase 1: DesignGraph

### Data Model

```rust
pub struct DesignGraph {
    pub board: Board,
    pub components: Vec<Component>,
    pub nets: Vec<Net>,
    pub constraints: Constraints,
    pub placement: Placement,      // initially empty
    pub routing: Routing,          // initially empty
    pub violations: Vec<Violation>, // initially empty
}

pub struct Board {
    pub name: String,
    pub width: f64,   // mm
    pub height: f64,
    pub layers: u8,
    pub stackup: Vec<LayerDef>,
}

pub struct Component {
    pub ref_: String,          // "U5"
    pub value: String,         // "TC358743XBG"
    pub footprint: String,     // "csBGA-64_5x5mm_P0.5mm"
    pub pins: Vec<Pin>,
    pub subcircuit: String,    // which subcircuit this belongs to
}

pub struct Pin {
    pub number: String,   // "A2" or "pin1"
    pub name: String,     // "CSI_D0P"
    pub electrical_type: PinType, // input/output/passive/power
}

pub struct Net {
    pub name: String,
    pub pins: Vec<PinRef>,     // [("U5", "A2"), ("J10", "pin3")]
    pub class: Option<String>, // "differential", "power", etc.
}

pub struct PinRef {
    pub component: String,
    pub pin: String,
}

pub struct Constraints {
    pub edges: Vec<EdgeConstraint>,
    pub modules: Vec<ModuleConstraint>,
    pub groups: Vec<GroupConstraint>,
    pub near: Vec<NearConstraint>,
    pub exclusions: Vec<ExclusionZone>,
    pub routing: RoutingConstraints,
}

pub struct EdgeConstraint {
    pub ref_: String,
    pub side: Side,           // Top, Bottom, Left, Right
    pub align: EdgeAlign,     // Flush, Inset, PcbEdgeMarker
    pub label: Option<String>,
    pub inset: f64,
}

pub struct ModuleConstraint {
    pub name: String,
    pub headers: Vec<String>, // ["J1", "J2"]
    pub spacing: f64,         // mm between headers
    pub edge: Side,
}

pub struct GroupConstraint {
    pub name: String,
    pub refs: Vec<String>,
    pub zone: Zone,           // Center, UnderModule(name), TopStrip, etc.
    pub stack: StackDir,      // Horizontal, Vertical
    pub spacing: f64,
}

pub struct NearConstraint {
    pub ref_: String,
    pub target: String,
    pub max_distance: f64,
}

pub struct Placement {
    pub positions: HashMap<String, Position>, // ref -> (x, y, rotation)
}

pub struct Routing {
    pub traces: Vec<Trace>,
    pub vias: Vec<Via>,
    pub zones: Vec<CopperZone>,
}
```

### TOML Format

Top-level (`kehvm.toml`):
```toml
[board]
name = "kehVM"
description = "KVM-Over-IP Carrier"
revision = "0.2.0"
width = 120.0
height = 92.0
layers = 4
stackup = ["F.Cu", "In1.Cu:GND", "In2.Cu:+3V3", "B.Cu"]

[imports]
power = "circuits/power-supply.toml"
hdmi = "circuits/hdmi-capture.toml"
usb = "circuits/usb-hub.toml"
duos = "circuits/milkv-duos.toml"
esp32 = "circuits/esp32-s3.toml"
atx = "circuits/atx-control.toml"
conn = "circuits/connectors.toml"

# Cross-subcircuit nets connect ports between subcircuits
[[net]]
name = "CSI_D0P"
pins = ["hdmi.U5.H2", "duos.J1.pin3", "conn.J_CSI.pin3"]

[[net]]
name = "USB_UP_DP"
pins = ["duos.J2.pin1", "usb.U6.pin2"]

# ... all 77 cross-subcircuit nets
```

Subcircuit (`circuits/power-supply.toml`):
```toml
[subcircuit]
name = "power_supply"
description = "USB-C PD input, 4 LDO regulators"

[ports]
VBUS = "input"
V3_3 = "output"
V2_5 = "output"
V1_8 = "output"
V1_2 = "output"
GND = "bidirectional"

[[component]]
ref = "R1"
value = "5.1k"
footprint = "R_0402_1005Metric"
mpn = "RC0402FR-075K1L"

[[component]]
ref = "R2"
value = "5.1k"
footprint = "R_0402_1005Metric"
mpn = "RC0402FR-075K1L"

[[component]]
ref = "U1"
value = "AMS1117-3.3"
footprint = "SOT-223-3_TabPin2"
mpn = "AMS1117-3.3"
pins = { pin1 = "GND", pin2 = "VOUT", pin3 = "VIN" }

[[component]]
ref = "C1"
value = "47u"
footprint = "C_1206_3216Metric"
mpn = "GRM31CR61C476ME15L"

# Internal nets (stay within subcircuit)
[[net]]
name = "LED_ANODE"
pins = ["R3.pin2", "D1.pin2"]

# Nets connected to ports (exposed to parent)
[[net]]
name = "VBUS"
pins = ["C1.pin1", "R_LED.pin1", "U1.pin3"]
port = "VBUS"

[[net]]
name = "+3V3"
pins = ["U1.pin2", "C2.pin1", "C3.pin1"]
port = "V3_3"
```

Constraints remain in `constraints.toml` (same format as today, loaded alongside circuit TOML).

### Crate Structure

```
crates/
  designgraph/
    src/
      lib.rs              # DesignGraph + public API
      model/
        mod.rs
        board.rs          # Board, LayerDef
        component.rs      # Component, Pin, PinType
        net.rs            # Net, PinRef
        constraint.rs     # All constraint types
        placement.rs      # Placement, Position
        routing.rs        # Trace, Via, CopperZone
        violation.rs      # DRC violation types
      toml/
        mod.rs
        parser.rs         # TOML → DesignGraph
        subcircuit.rs     # Subcircuit resolution + port wiring
      export/
        mod.rs
        kicad_pcb.rs      # DesignGraph → .kicad_pcb S-expressions
        kicad_sch.rs      # DesignGraph → .kicad_sch S-expressions
      import/
        mod.rs
        kicad_pcb.rs      # .kicad_pcb → update Placement/Routing in graph
      validate.rs         # Consistency checks
      python.rs           # PyO3 module
    Cargo.toml
```

### Python Bindings

```python
from designgraph import DesignGraph

# Load
design = DesignGraph.from_toml("hardware/design/kehvm.toml")
design.load_constraints("hardware/constraints.toml")

# Query
u5 = design.component("U5")
csi_pins = design.net_pins("CSI_D0P")
edges = design.constraints.edges  # list of EdgeConstraint

# Placement (from analytical placer)
design.set_position("U5", x=60.5, y=72.5, rotation=0.0)

# Export
design.to_kicad_pcb("hardware/kvm-carrier.kicad_pcb")
design.to_kicad_sch("hardware/kvm-carrier.kicad_sch")

# Import routing results back
design.load_kicad_pcb("hardware/kvm-carrier-routed.kicad_pcb")

# Read violations
design.load_drc_json("drc-results.json")
for v in design.violations:
    print(f"{v.type}: {v.description} at ({v.x}, {v.y})")
```

### Integration with Existing Pipeline

```
kehvm.toml + constraints.toml
    ↓
DesignGraph.from_toml()           # Rust parses, validates
    ↓
layout_board.py reads via PyO3    # same PyTorch analytical placer
    ↓
design.set_position(...)          # positions flow into graph
    ↓
design.to_kicad_pcb()             # Rust writes .kicad_pcb
    ↓
KiCadRoutingTools (unchanged)     # routes the .kicad_pcb
    ↓
design.load_kicad_pcb()           # traces flow back into graph
    ↓
kicad-cli pcb drc (unchanged)     # validates
    ↓
design.load_drc_json()            # violations in graph
```

### Success Criteria

1. `DesignGraph::from_toml("kehvm.toml")` loads 78 components, 77 nets, all constraints
2. `design.validate()` catches missing refs, duplicate names, invalid pins
3. `design.to_kicad_pcb()` produces valid PCB that opens in KiCad and matches current layout
4. `design.to_kicad_sch()` produces valid schematics passing ERC
5. Analytical placer operates through PyO3 bindings (no KiCad file parsing)
6. Round-trip: TOML → DesignGraph → KiCad → load back → positions preserved

---

## Phase 2: Convergence Engine

Formalize `iterate.py` into an automatic placement↔routing↔DRC feedback loop that operates on the DesignGraph.

### Architecture

```python
class ConvergenceEngine:
    def __init__(self, design: DesignGraph):
        self.design = design
        self.placer = AnalyticalPlacer(design)
        self.best_violations = float('inf')
        self.best_placement = None

    def solve(self, max_rounds: int = 5) -> DesignGraph:
        for round in range(max_rounds):
            # 1. Place
            feedback = self.extract_feedback() if round > 0 else None
            self.placer.place(self.design, feedback=feedback,
                            lr_scale=0.7 if round > 0 else 1.0)

            # 2. Route
            self.design.to_kicad_pcb(TMP_PCB)
            run_routing_pipeline(TMP_PCB)
            self.design.load_kicad_pcb(TMP_ROUTED)

            # 3. Verify
            run_drc(TMP_ROUTED)
            self.design.load_drc_json(DRC_JSON)

            # 4. Check convergence
            v = len(self.design.actionable_violations())
            if v < self.best_violations:
                self.best_violations = v
                self.best_placement = self.design.placement.clone()
            if v == 0:
                break

        self.design.placement = self.best_placement
        return self.design

    def extract_feedback(self) -> RoutingFeedback:
        """Convert violations + unrouted nets into placer penalties."""
        return RoutingFeedback(
            failed_net_weights=self.weight_failed_nets(),
            congestion_bins=self.compute_congestion(),
            zone_conflicts=self.find_zone_conflicts(),
        )
```

### What Changes from Current `iterate.py`

- Feedback extraction moves from shell script parsing to structured DesignGraph queries
- Placer reads constraints from DesignGraph (not re-parsing constraints.toml each round)
- No intermediate file I/O between placement rounds (positions stay in-memory)
- Convergence metrics logged to DesignGraph (accessible for live preview)
- Router still uses KiCad files (until Phase 3 replaces it)

### Success Criteria

1. `engine.solve()` converges to ≤ 5 violations in ≤ 5 rounds (matching current `iterate.py`)
2. No manual intervention required
3. Each round's metrics (violations, unconnected, shorts) accessible from Python
4. Best-round selection is automatic

---

## Phase 3: Topological Router

Replace grid-based A* routing (KiCadRoutingTools) with a topological router in Rust that operates directly on the DesignGraph.

### Architecture (JITX-inspired)

Three-step process:

**Step 1: Legal Connections** (trivial)
- From DesignGraph nets, enumerate which pads must connect.

**Step 2: Topological Route Search** (NP-hard, heuristic)
- Model obstacles (component pads, board edges, keep-out zones) as a planar graph.
- Find routes as **homotopy classes** — how traces navigate around obstacles.
- Represent as **Rubber Band Equivalents (RBEs)**: endpoints + waypoints with CW/CCW orientation.
- This determines the topology (which side of each obstacle a trace passes) without computing exact geometry.
- Use A* or BFS on the obstacle graph. Ripup-and-reroute for conflicts.

**Step 3: Geometry Realization** (deterministic)
- Given an RBE, compute the minimal-length trace that follows the topology.
- Apply design rules: trace width, clearance, via placement.
- This step can fail (geometry doesn't fit) — degrade gracefully and report which RBEs couldn't be realized.

### Key Advantages Over Grid-Based

- **Denser routing**: 33% improvement (JITX benchmark) — fits 8 traces where grid fits 6
- **No grid artifacts**: Traces at any angle, not just 0°/45°/90°
- **Faster rerouting**: Topology unchanged when obstacle moves slightly, only geometry recalculates
- **Better for differential pairs**: Natural pairing in topological space

### Integration

```rust
impl DesignGraph {
    pub fn route(&mut self, config: &RoutingConfig) -> RoutingResult {
        let obstacles = self.collect_obstacles();
        let nets = self.unrouted_nets();

        // Step 1: enumerate connections
        let connections = nets.iter()
            .flat_map(|n| n.point_to_point_pairs())
            .collect();

        // Step 2: find topological routes
        let rbes = topological_search(connections, obstacles, config);

        // Step 3: realize geometry
        let traces = realize_geometry(rbes, config.design_rules);

        self.routing.traces = traces;
        RoutingResult { routed: traces.len(), failed: rbes.failed() }
    }
}
```

### Success Criteria

1. Routes the KVM board (77 nets) with ≤ 30 unrouted (matching KiCadRoutingTools baseline)
2. 0 shorts
3. Operates on DesignGraph directly (no KiCad file I/O)
4. Differential pair support (CSI, HDMI, ETH nets)
5. Multi-layer support (4 layers with via cost)
6. Runs in < 60 seconds for full board

---

## Phase 4: Live Preview

Stream DesignGraph state to the browser during placement and routing, so the user watches convergence in real-time.

### Architecture

```
DesignGraph (Rust)
    ↓ (on placement/routing update)
WebSocket server (Rust, warp or axum)
    ↓ (JSON patches)
Browser (site dev server, WebGL canvas)
```

### Protocol

The Rust server sends incremental updates:
```json
{"type": "placement", "ref": "U5", "x": 60.5, "y": 72.5, "rotation": 0}
{"type": "trace", "net": "CSI_D0P", "points": [[60.5, 72.5], [24.3, 86.8]]}
{"type": "violation", "type": "short", "x": 45.0, "y": 32.0, "nets": ["GND", "+3V3"]}
{"type": "convergence", "round": 2, "violations": 3, "unrouted": 12}
```

The browser renders:
- Board outline + component footprints (from DesignGraph export)
- Traces as they're routed (blue lines, updating in real-time)
- Violations as red markers
- Convergence chart (violations per round)

### Integration with Astro Site

New page at `/live` (alongside existing `/dev` pipeline page):
- WebSocket connects to Rust server on `:3030`
- WebGL canvas renders board state
- Controls: start/stop solver, adjust parameters, select round

### Success Criteria

1. Browser shows component placement updating in real-time during analytical placer iteration
2. Traces appear as router completes each net
3. Violations highlighted with clickable markers
4. Convergence chart shows improvement across rounds
5. < 100ms latency from solver update to browser render

---

## Phase 5: CI/CD

DRC and constraint validation as automated tests in GitLab CI.

### Pipeline

```yaml
stages:
  - validate    # TOML syntax + constraint consistency
  - place       # analytical placer
  - route       # topological router (Phase 3) or KiCadRoutingTools
  - drc         # design rule check
  - export      # KiCad files + Gerber

validate:
  script: |
    cargo run -p designgraph -- validate hardware/design/kehvm.toml
  # Checks: all refs exist, no duplicate names, valid pin refs,
  # constraints reference real components, footprints are known

place:
  script: |
    python scripts/kicad/layout_board_v2.py
  artifacts:
    paths: [hardware/kvm-carrier.kicad_pcb]

route:
  script: |
    python scripts/kicad/route_board.py
  artifacts:
    paths: [hardware/kvm-carrier-routed.kicad_pcb]

drc:
  script: |
    kicad-cli pcb drc hardware/kvm-carrier-routed.kicad_pcb \
      --format json --output drc.json
    python scripts/check_drc.py drc.json \
      --max-shorts 0 \
      --max-unconnected 10
  # Fails the pipeline if shorts > 0 or unconnected > threshold

export:
  script: |
    kicad-cli pcb export gerbers hardware/kvm-carrier-routed.kicad_pcb
  artifacts:
    paths: [hardware/gerbers/]
  only: [tags]  # only on release tags
```

### Success Criteria

1. CI catches broken TOML (missing component ref, invalid pin) before placement runs
2. CI fails on shorts (zero tolerance)
3. CI warns on unconnected > threshold (configurable)
4. CI produces Gerber artifacts on tagged releases

---

## Migration Path

### Phase 1 (DesignGraph)

1. Write Rust crate with TOML parser + KiCad export
2. Convert `gen_schematics.py` content into TOML subcircuit files
3. Verify: TOML → DesignGraph → KiCad matches current schematic output
4. Wire `layout_board.py` to read from DesignGraph via PyO3 (instead of kipy IPC)
5. Verify: same placement results with DesignGraph as data source
6. Delete `gen_schematics.py` (replaced by TOML + Rust export)

### Phase 2 (Convergence Engine)

1. Port `iterate.py` logic into Python class using DesignGraph
2. Feedback extraction reads from DesignGraph violations (not shell output parsing)
3. Verify: same convergence behavior as current `iterate.py`

### Phase 3 (Topological Router)

1. Implement obstacle graph construction from DesignGraph
2. Implement RBE search (A* on homotopy classes)
3. Implement geometry realization with design rule checking
4. Benchmark against KiCadRoutingTools on KVM board
5. If comparable or better: replace KiCadRoutingTools in pipeline

### Phase 4 (Live Preview)

1. Add WebSocket server to designgraph crate
2. Add observer pattern to DesignGraph (notify on mutation)
3. Build WebGL renderer in Astro site
4. Wire convergence engine to broadcast updates

### Phase 5 (CI/CD)

1. Add `designgraph validate` CLI command
2. Write `check_drc.py` threshold checker
3. Add `.gitlab-ci.yml` pipeline definition

## Non-Goals

- GUI editor (KiCad remains the editor for manual tweaks)
- Component library management (use KiCad's libraries)
- Simulation (SPICE, signal integrity — separate tools)
- Manufacturing ordering (JLCPCB, PCBWay — separate workflow)
- Schematic capture GUI (TOML files edited in text editor / IDE)
