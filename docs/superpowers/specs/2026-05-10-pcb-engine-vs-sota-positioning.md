# pcb-engine vs SOTA — Architecture Positioning

**Date**: 2026-05-10
**Purpose**: Map where `pcb-engine` sits relative to industry / academic SOTA
in placement and routing. Identify what we already have, what is weak, what is
missing, and the highest-leverage next moves.

**Methodology**: surveyed FreeRouting, OpenROAD (RePlAce / FastRoute /
TritonRoute), DREAMPlace, AutoDMP, KiCadRoutingTools, KiCad PNS, Altium
Situs / ActiveRoute, Cadence Allegro X / OrbitIO, Mentor Xpedition Sketch
Router, JITX, and recent academic RL placers (MaskPlace, ChiPFormer,
AlphaChip). Cross-referenced with our own architecture docs:
`docs/superpowers/specs/2026-05-06-unified-place-route-engine-design.md`,
`docs/superpowers/specs/2026-05-10-pcb-engine-phase4.9-layer-b-maturation-design.md`,
`docs/pcb-engine-status.md`, and the source under
`crates/pcb-{world,placer-v2,escape,global-router,detailed-router,engine}/`
plus `crates/router/`.

## TL;DR

- We are an **OpenROAD-shaped PCB pipeline** with a router whose core
  algorithms (3D visibility-graph A* + Pathfinder negotiated congestion +
  PNS-style recursive shove + padstack-per-span) are **on par with or
  ahead of every open-source PCB router in existence**, including
  FreeRouting and KiCadRoutingTools. The legacy `crates/router/` is our
  competitive moat; the rest is orchestration around it.
- We are **measurably ahead of the OSS PCB world** on three axes:
  cross-stage place↔route feedback (Phase 4.7), coordinated dense-package
  escape (Phase 2), and structured DRC-driven hint generation (Phase 4.9).
  No OSS PCB tool combines these.
- We are **measurably behind ASIC SOTA** on placer math: rotation-blind
  gradient (`feedback_u5_rotation_45_works_but_placer_gradient_blind.md`),
  no electrostatic FFT density solve, no Lipschitz step, no
  Barzilai-Borwein–Nesterov (DREAMPlace 2.0+). These are perf and quality
  improvements, not architecture rewrites.
- We are **deliberately not competing** on RL/learned placement
  (AlphaChip, MaskPlace, ChiPFormer). They are unproven on PCB-scale
  problems with ~50 components and continuous rotation, and the
  scientific record on AlphaChip is contested. Determinism beats
  stochastic search for our use case.
- The remaining kvm `0S/3U` plateau is a **fab-tier physics wall** (0.5 mm
  BGA pitch + 0.45 mm thru-via hole-to-hole DRC, per
  `feedback_diff_pair_n_padstack_wall.md`), not an algorithm gap. No
  amount of architecture work fixes it; HDI microvias or rotation/placement
  change does.

## Our architecture (one-page summary)

```
TOML (DesignGraph)
        │
        ▼
┌─────────────────────────────────────────────────────────────┐
│             SpatialWorld (shared oracle)                     │
│  pads, tracks, vias, planes, escapes, keepouts, congestion,  │
│  failure heatmap, board polygon + SDF                        │
└─────────────────────────────────────────────────────────────┘
        ▲           ▲           ▲           ▲           ▲
        │           │           │           │           │
   ┌────┴──┐   ┌────┴──┐   ┌────┴──┐   ┌────┴──┐    ┌──┴──────┐
   │Place  │   │Escape │   │Global │   │Detail │    │Validator│
   │(P1.x) │──▶│ (P2.x)│──▶│ (P3.x)│──▶│ (P4.x)│───▶│  +DRC   │
   └───────┘   └───────┘   └───────┘   └───────┘    └─────────┘
        ▲                                  │             │
        │                                  ▼             │
        │                          inner DRC loop        │
        │              (RescueBudget, HintBudget,        │
        │               HintHistory, NetClassExporter,   │
        │               DrcFilter)  -- Phase 4.9         │
        │                                  │             │
        │                                  ▼             │
        │                          Feedback variants     │
        │                          (RespreadRegion,      │
        │                           RespreadCluster,     │
        │                           ReescapePackage,     │
        │                           BumpHistory, …)      │
        │                                  │             │
        └──────────── Phase 4.7 outer ─────┘             │
                     cross-stage loop                    │
                                                         ▼
                                                   ShrinkAdvance
                                                   (Phase 5)
```

**Stages and crates (current state)**:

| Phase | Crate | Role | Notes |
|-------|-------|------|-------|
| 0 | `pcb-world` | SpatialWorld + queries + congestion + heatmap + SDF | shared oracle |
| 1 | `pcb-placer-v2` | analytical placer with 8 cost terms (HPWL / Density / EdgeSDF / PinAccess / RUDY / GlobalRoute / FailureHeatmap / Rotation) | 739 LOC of cost code |
| 2 | `pcb-escape` | coordinated dense-package escape allocator | the only OSS PCB tool with this stage |
| 3 | `pcb-global-router` | FastRoute-style g-cell maze + PathFinder | feeds congestion back to placer |
| 4 | `pcb-detailed-router` | adapter to `crates/router/` | Phase 4.9 inner DRC loop here |
| 4 (algorithms) | `crates/router/` | 3D-VG A* + Pathfinder + PNS shove + padstack-per-span + multi-layer BGA escape | the load-bearing algorithm; ~30 modules |
| 4.7 | `pcb-engine/src/phase4_7.rs` | place→escape→global→detailed→feedback→re-place outer loop | the spec's headline feature |
| 5 | `pcb-engine/src/phase5.rs` | integrated shrink (UniformOffset; PerEdgeSlack pending) | Phase 5.5 covers polygons |

**Key architectural commitments**: shared world model with structural-sharing
snapshots; transactional stage commits; deterministic given (designgraph, seed);
continuous component rotation (`f32`/`f64`, never quantized to 45° steps); all
feedback flows through six structured `Feedback` variants, never as router
internal state hidden from the placer.

## SOTA comparison

### Free / open source

#### FreeRouting

[freerouting/freerouting](https://github.com/freerouting/freerouting) is the
canonical OSS PCB autorouter. Architecture: A* search on free-space polygons
inside a `BatchAutorouter` Java loop that does multiple passes of
[rip-up-and-reroute with linearly-escalating ripup cost per pass](https://www.protoexpress.com/blog/how-to-autoroute-pcb-layout-in-kicad-using-freerouting-plugin/).
No place stage — it consumes a placed PCB and produces tracks. No coordinated
BGA escape. No DRC integration beyond clearance rules at routing time. v2.1.0
(2024) added a scoring system but the algorithm core is unchanged from the
1990s.

**What we can learn**: the rip-up-cost-escalation idiom is exactly what our
PathFinder `history` term and `RescueBudget` (Phase 4.9) implement, but ours
is per-net+per-round bounded with a hard termination cap rather than
unbounded passes. We are strictly more disciplined. **What they have we
don't**: a mature, battle-tested batch loop with 30 years of corner cases.
**Net**: we are ahead architecturally; behind in field-test miles.

#### OpenROAD (RePlAce / FastRoute / TritonRoute)

[OpenROAD](https://openroad.readthedocs.io/) is the open-source ASIC RTL-to-GDS
flow. Its three relevant components:

- **RePlAce** ([gpl docs](https://openroad.readthedocs.io/en/latest/main/src/gpl/README.html))
  — analytical electrostatic placement using Nesterov's method, congestion-aware
  via FastRoute integration. This is the algorithm `pcb-placer-v2` is modeled
  on, minus the FFT density solve.
- **FastRoute** ([grt docs](https://openroad.readthedocs.io/en/latest/main/src/grt/README.html))
  — 2D maze global router with layer assignment, fast enough to run inside
  the placer iteration loop for routability feedback. This is exactly what
  `pcb-global-router` does (Phase 3).
- **TritonRoute** ([paper](https://www.researchgate.net/publication/342292568_TritonRoute_The_Open_Source_Detailed_Router))
  — A* / Lee detailed routing with iterative search-and-repair. Our
  `crates/router/` is this same shape, with the addition of recursive shove
  (which TritonRoute does not have — it relies on rip-up-reroute alone).

**What we can learn**:
- The Tcl-driven, file-free, single-database architecture is what our
  `SpatialWorld` is converging to. The OpenROAD principle "no file-based
  communication between stages" is one we should make explicit.
- FastRoute's congestion map feeding RePlAce is exactly the
  `GlobalRouteOverflow` placer cost term in Phase 3 — already implemented.
- TritonRoute does **not** do per-net rescue budgets; we do (Phase 4.9
  `RescueBudget`). This is a small advance over TritonRoute.

**What they have we don't**: deeper FastRoute congestion model (NetGen-aware
edge capacity adjustment), more years of search-and-repair tuning, and an
absolute mountain of integration with timing/CTS that we don't need for PCB.

#### DREAMPlace / DREAMPlace 2.0–4.0

DREAMPlace ([DAC'19 paper](https://yibolin.com/publications/papers/PLACE_DAC2019_Lin.pdf))
is GPU-accelerated analytical placement built on PyTorch, ~40× faster than
RePlAce with equal quality. DREAMPlace 2.0 added detailed placement;
[DREAMPlace 3.0](https://yibolin.com/publications/papers/PLACE_ICCAD2020_Gu.pdf)
introduced multi-electrostatics for fence regions; DREAMPlace 4.0 added
timing-driven net weighting. The core innovations:

1. **GPU-FFT-accelerated electrostatic density** — the Poisson equation
   solved per-iteration via FFT, batched on GPU.
2. **Barzilai-Borwein-enhanced Nesterov step size** — adaptive step that
   converges faster than fixed LR.
3. **Noise injection at high-overflow plateaus** — escapes local minima.
4. **Divergence-based termination** — stop when the system stops improving.

**What we can learn**:
- BB-Nesterov / Lipschitz step (`project_sota_research.md`'s priority #1) is
  ~20 LOC and high-impact; we still have not landed it. Worth doing.
- Overflow-based early stopping (priority #2) is similarly small.
- Noise injection at plateau is the analog of "reinitialize when stuck"
  that the kvm placer would benefit from when it pulls U5 to a bad
  rotation-blind local minimum.

**What we deliberately reject**: GPU FFT density. The
[unified-place-route-engine spec](docs/superpowers/specs/2026-05-06-unified-place-route-engine-design.md#determinism-contract)
calls this out — CUDA `scatter_add_` is non-deterministic, and determinism
is non-negotiable for our golden-file CI. CPU-only loses ~40× speed but kvm
placer time is already not the bottleneck (router is).

#### AutoDMP

[AutoDMP](https://research.nvidia.com/publication/2023-03_autodmp-automated-dreamplace-based-macro-placement)
(NVIDIA, ISPD 2023) wraps DREAMPlace with a multi-objective hyperparameter
optimizer (MOTPE) to auto-tune placer weights. Places 2.7M cells + 320 macros
in 3 hours on an A100.

**What we can learn**: the placer has ~12 weight knobs (`Knobs` in
`pcb-placer-v2`); we hand-tune them. A MOTPE / Bayesian-opt sweep on a
small-board fixture set could replace hand-tuning. Estimated effort: medium;
estimated impact: medium (placer cost is not the kvm bottleneck, but for new
boards this would remove a per-board tuning step).

#### KiCadRoutingTools

[KiCadRoutingTools](https://github.com/drandyhaas/KiCadRoutingTools) (Andy Haas,
2024) is a Python+Rust router for KiCad. Reads/writes `.kicad_pcb` directly.
Notable features: auto-detected BGA exclusion zones, P/N offset-track via
exclusion, fnmatch net selection. Distinguishes itself from FreeRouting on
power-net handling and ground/power planes.
[Hackaday writeup](https://hackaday.io/project/204891-kicad-automated-routing-tools/log/245963-comparison-to-freerouting).

**What we can learn**: BGA exclusion zones auto-detected from footprints is
exactly our Phase 2 dense-package detection (pad-pitch + count threshold).
Our coordinated escape allocator is strictly more powerful (it places vias,
not just excludes them). KiCadRoutingTools is the closest OSS analog to our
Phase 2; we have already surpassed it.

#### KiCad PNS (Push and Shove)

[KiCad's PNS router](https://docs.kicad.org/doxygen/namespacePNS.html) is the
interactive shove engine. Algorithms: walkaround + line-placement + shove +
topology-aware net assembly. PNS is interactive only — no batch/global
component. The shove algorithm in `pns_shove.cpp` is the gold standard for
"move existing tracks to make room" without violating DRC.

**What we can learn**: our `crates/router/coupled_pair.rs` and
`pad_swap.rs` and the recursive shove path in `route_design.rs` already
implement the same primitive. Cross-reference is healthy — confirms our
shove implementation is on the right track. PNS does **not** have a batch
loop; we do.

### Commercial (public knowledge only)

Disclaimer: only marketing, conference talks, and public docs. Internals
unknown.

#### Cadence Allegro X / OrbitIO

[Allegro X](https://www.cadence.com/en_US/home/tools/pcb-design-and-analysis/allegro-x-design-platform.html)
markets "AI for efficient component placement and routing, reducing design
tasks from days to minutes". [OrbitIO](https://www.cadence.com/en_US/home/tools/ic-package-design-and-analysis/cross-platform-co-design-and-analysis/orbitio-interconnect-designer.html)
is their cross-substrate (silicon ↔ package ↔ PCB) IO planner — unifies
signal/bump/ball assignment with connectivity-driven pin reassignment.
Public materials emphasize "instantaneous feedback" on system-wide changes.

**What we can learn**: pin/ball assignment as a placement-time decision (vs.
fixed at netlist time) is something OrbitIO does and we don't. Our
`PinSwap` Feedback variant is a starting point but is currently unused on
kvm. **What we don't know**: the actual algorithms.

#### Altium Designer (Situs + ActiveRoute)

Altium has two routers:

- **[Situs Topological Autorouter](https://www.altium.com/documentation/altium-designer/pcb/routing/situs-topological-autorouter)**:
  triangulates free space between obstacles, then weaves nets through the
  triangulated map at any angle (not rectilinear). Spec describes it as
  "shape-independent". Closest analog to our visibility-graph router, but
  more flexible because it allows non-octilinear paths.
- **[ActiveRoute](https://www.altium.com/documentation/altium-designer/pcb/routing/activeroute)**:
  guided multi-net interactive routing. User selects nets and a region; tool
  routes them clean. Not a full autorouter.

**What we can learn**: our visibility-graph is already topology-aware in the
same sense Situs is. We're octilinear-only by choice (our pipeline is 100%
octilinear per `project_3d_vg_router.md`); going to fully-arbitrary angles
would be a generalization but not a fundamental architecture change.

#### Mentor (Siemens) Xpedition Sketch Router

[Sketch Router](https://semiwiki.com/eda/3323-sketch-router-and-auto-assist-pcb-layout/)
captures user intent via a "swooshed" mouse trunk, then auto-routes a bundle
of signals along that trunk. The sketch is a soft constraint; the detailed
router conforms to it.

**What we can learn**: our global router's per-net path being "a soft guide,
not a hard constraint" for the detailed router (per
[unified-place-route-engine spec §Detailed router](docs/superpowers/specs/2026-05-06-unified-place-route-engine-design.md))
is exactly the Sketch Router pattern, just without the human-drawn trunk.
The user-input dimension is something we could add for hard cases (e.g.,
the kvm HDMI cluster) — let the user sketch a corridor through the BGA
that the router must conform to, instead of trying to discover it.

#### JITX

[JITX](https://www.jitx.com/) is a code-driven PCB design platform.
Programmatic schematic + layout + manufacturing files; the
[router is constraint-driven](https://blog.jitx.com/jitx-corporate-blog/whats-new-in-jitx-2025)
("given a set of rules, it directly makes a layout that meets the rules
rather than just report a check failed"). Code-driven means parametric
designs generate variants automatically.

**What we can learn**: this is the closest-spirit competitor. Our
TOML→DesignGraph→engine pipeline is the same shape. Their public materials
emphasize "feedback-driven optimization where simulation results inform
design updates automatically" — same idiom as our cross-stage feedback. We
have no visibility into their internals; the architectural target is the
same.

### Recent academic (2022–2026)

#### MaskPlace (NeurIPS 2022)

[MaskPlace](https://arxiv.org/abs/2211.13382) recasts placement as
pixel-level visual representation learning with RL. 60–90% wirelength
reduction vs prior RL methods, zero overlap. Operates on a high-resolution
canvas with millions of modules.

**What we can learn**: RL on PCB-scale (~50 components) is overkill — the
search space is small enough for analytical methods to dominate. MaskPlace
is a tool for million-cell ASICs, not 50-component PCBs. Not adopted.

#### ChiPFormer (ICML 2023)

[ChiPFormer](https://proceedings.mlr.press/v202/lai23c/lai23c.pdf) is offline
RL — pretrains a placement policy on a corpus of designs, fine-tunes on
unseen circuits in minutes. 10× speedup over MaskPlace.

**What we can learn**: the offline-pretrain idea is interesting if/when we
have a corpus of N PCBs to learn from (we have ~5: kvm + sub-projects).
Given the small corpus and the unique kvm BGA wall, transfer learning is
unlikely to help. Park for future revisit when corpus reaches 50+ designs.

#### AlphaChip (Nature 2021, addendum 2024)

[AlphaChip / DeepMind](https://deepmind.google/blog/how-alphachip-transformed-computer-chip-design/)
is RL macro placement. Used in production on TPU v5e/v5p/Trillium. Widely
controversial — see
[The False Dawn](https://arxiv.org/html/2306.09633v10) and the
[Wikipedia controversy article](https://en.wikipedia.org/wiki/AlphaChip_(controversy))
for failed independent replications. Three years post-publication, no
peer-reviewed replication of the reported gains.

**What we can learn**: skepticism. The RL-for-placement narrative is
contested. Our deterministic analytical placer is on much firmer scientific
ground. Do not invest here.

#### Other 2024–2025 work

- [Benchmarking End-To-End Performance of AI-Based Chip Placement Algorithms](https://arxiv.org/pdf/2407.15026)
  (2024) found AI placers consistently underperform analytical placers
  (DREAMPlace, RePlAce) on end-to-end PPA. Reinforces "skip RL".
- [GNN survey for routing](https://www.mdpi.com/2071-1050/16/21/9239) (Oct
  2024) — GNN routing work is mostly *communication networks*, not PCBs.
  No actionable PCB result.

## Where we are

| Capability | Our state | SOTA equivalent | Gap |
|---|---|---|---|
| Analytical global placer | ePlace-style, 8 cost terms, continuous (x, y, θ) | DREAMPlace 4.0, RePlAce | Behind on step-size (no Lipschitz / BB-Nesterov), no FFT density (deliberate — determinism), no plateau noise injection |
| Discrete rotation search in placer | Continuous rotation as variable, but **gradient is rotation-blind** in HPWL term per `feedback_u5_rotation_45_works_but_placer_gradient_blind.md` | Standard analytical placers reduce to discrete via legalization | Real gap: U5 lands at bad rotation; bench regression 4→13 fails when forcing 45°. ~1 day of placer work |
| Routability-aware placer terms | RUDY + pin-access + edge-SDF + failure-heatmap + global-route-overflow | RePlAce (FastRoute feedback) | At parity; we have one term (failure-heatmap from prior router rounds) RePlAce does not |
| Coordinated dense-package escape allocator | Phase 2: signal/diff-pair/plane-drop coordination | Mostly absent in OSS; commercial tools (OrbitIO, Allegro) likely have something analogous | We are ahead of OSS PCB tools |
| Global router | FastRoute-style 2D maze + PathFinder | OpenROAD FastRoute | Approximate parity; ours has fewer years of capacity-tuning |
| Detailed router | 3D-VG A* + PathFinder + PNS shove + padstack-per-span + multi-layer BGA escape + targeted rip-up | TritonRoute (no shove); FreeRouting (no padstack-per-span); KiCad PNS (no batch) | **We are ahead of every OSS PCB router on this combined feature set** |
| DRC-driven recovery | kicad-cli DRC round-trip, structured hint generation, severity-weighted, history-deduped (Phase 4.9) | OpenROAD DRC iteration; FreeRouting rip-up passes | At parity / slightly ahead via HintBudget + HintScorer |
| Cross-stage feedback (Place ↔ Route) | Phase 4.7: Feedback variants modify world heatmap, escape state, g-cell history; placer re-runs reading them | OpenROAD: GlobalRoute → Place feedback only; not Detail → Place. Commercial: marketing claims, no public detail | **We are ahead of OSS** |
| Termination guarantee on rescue loops | RescueBudget {max_per_net: 8, max_total: 200} (Phase 4.9) | TritonRoute: bounded by max-iterations, not per-net | Slight advance over OSS |
| Net-class-aware DRC export | Phase 4.9 `write_net_classes` | Standard in commercial; absent in FreeRouting | At parity with commercial (limited fields) |
| GPU placer | No (deliberate; determinism) | DREAMPlace | Real gap on perf only; ~40× factor; not the bottleneck |
| RL / NN-based placer or router | None | MaskPlace, ChiPFormer, AlphaChip | Speculative; benchmarks suggest no gain over analytical for our scale |
| Integrated shrink (rectangular) | Phase 5: UniformOffset, drops-and-replaces objects | Commercial (Allegro panel sizing); academic: not common | Ahead — uncommon feature |
| Integrated shrink (polygon, L-shaped, slack-driven) | Phase 5.5 plan, not implemented | Commercial only | Behind commercial; ahead of OSS |
| Pin/ball reassignment | `PinSwap` Feedback variant exists, unused | OrbitIO (commercial), JITX | Real gap; primitive present but no policy |
| Continuous (non-octilinear) trace angles | No (octilinear-only) | Altium Situs (any-angle), Mentor Sketch Router | Architecture allows it; not implemented |
| Fully programmatic / parametric design | TOML → DesignGraph → engine | JITX (code as design) | At parity in spirit; less polished surface |
| Determinism CI | Byte-identical golden files | OpenROAD: no; DREAMPlace: GPU non-deterministic | **We are ahead of every system surveyed** |

## Where we want to go

Prioritized by (impact on kvm 0/0 goal × architectural leverage) ÷ effort.

### 1. Rotation-aware HPWL gradient (placer fix)

**SOTA inspiration**: standard practice in any analytical placer that supports
rotation; DREAMPlace handles fixed orientations, our spec calls for
continuous rotation as first-class.

**What**: extend the HPWL gradient in `pcb-placer-v2/src/cost/hpwl.rs` to
account for `pin_world(x, y, θ)` so `∂HPWL/∂x`, `∂HPWL/∂y`, and `∂HPWL/∂θ`
all reflect the rotation matrix's effect on pin world positions. Per
`feedback_u5_rotation_45_works_but_placer_gradient_blind.md`, this single
fix unblocks U5=45° rotation, which `feedback_u5_rotation_45_works_but_placer_gradient_blind.md`
documents as a known wall-breaker on kvm.

**Impact**: high — directly addresses the kvm 0/3 plateau by enabling
rotation-search to find geometries that don't need 4 thru-vias at
column-2 of U5.

**Effort**: medium (~1 day).

### 2. Lipschitz / BB-Nesterov step size (placer)

**SOTA inspiration**: DREAMPlace 2.0+; the BB-enabled Nesterov is a
known win.

**What**: replace fixed learning rate in the placer's Nesterov loop with an
adaptive step computed from gradient history, per
[DREAMPlace 2.0 paper](https://yibolin.com/publications/papers/PLACE_CSTIC2020_Lin.pdf).
~20 LOC. Companion: overflow-based early stopping (~10 LOC).

**Impact**: medium — eliminates per-board LR tuning, faster convergence.
Won't fix the BGA wall but reduces noise in placer output, making the
heatmap more meaningful.

**Effort**: small.

### 3. HDI microvia padstacks for HDMI nets (the kvm wall)

**SOTA inspiration**: any modern fine-pitch BGA design uses stacked microvias
at <0.5 mm pitch; this is fab-tier convention.

**What**: extend `crates/router/geometry.rs` Stackup to include F.Cu→In4.Cu
+ In4.Cu→B.Cu microvia padstacks (0.23 mm/0.10 mm). Per
`feedback_diff_pair_n_padstack_wall.md`, this is the only algorithmic move
that breaks the 0.5 mm BGA pitch + 0.45 mm thru-via hole-to-hole DRC wall.
Requires a fab-tier upgrade (JLCPCB JLC0416H or PCBWay HDI tier). Cost
implication for the user, not just code.

**Impact**: very high — directly breaks the documented structural wall.

**Effort**: small in code (catalog entries + per-net padstack picker is
already implemented per `feedback_padstack_per_span.md`); medium in
manufacturing process (qualifying the new fab tier).

### 4. Pin/ball reassignment policy (PinSwap Feedback)

**SOTA inspiration**: OrbitIO, JITX. The primitive `PinSwap` Feedback
variant exists in `pcb-world` but no stage emits it on kvm.

**What**: when escape allocator finds a pin pair P/N where one is
infeasible, emit `PinSwap(component, pad_a, pad_b)` if the design's
NetClass allows it (e.g., differential pairs are symmetric). Requires
DesignGraph to declare which pads are interchangeable. Per
`feedback_pinswap_proves_capacity_wall.md`, a naive attempt at pin-swap
made routing worse on kvm (4→6 fail), so this needs a feasibility check
on the swap before applying.

**Impact**: medium — adds a degree of freedom. May or may not break the
kvm wall (the wall is geometric, but pin reassignment changes what
"column-2" means).

**Effort**: medium (~1 week including DesignGraph schema extension).

### 5. Sketch-router-style user corridor input

**SOTA inspiration**: Mentor Xpedition Sketch Router.

**What**: extend constraints.toml with optional `[[routing_corridor]]`
entries: a polygon + layer + net-list that the router treats as a hard
constraint (only those nets, only inside that polygon). Lets the user
break unrouted-net plateaus by hand-drawing a corridor through the BGA
escape that the router would otherwise miss. The global router already
treats per-net paths as soft guides; adding a hard-constraint variant is
a minor extension.

**Impact**: medium — escape valve for the user when the engine is stuck.
Pragmatic for the kvm wall.

**Effort**: small (constraints schema + global router constraint check).

### 6. AutoDMP-style placer-knob auto-tuning

**SOTA inspiration**: AutoDMP (NVIDIA, ISPD 2023).

**What**: a small Bayesian-opt sweep harness over the 12 `Knobs` weights,
running on a fixture set (synthetic 4×4 BGA + kvm + sub-projects) and
choosing a Pareto-optimal weight vector per board. Replaces hand-tuning.

**Impact**: low (kvm bottleneck is router, not placer cost weights), but
removes a maintenance burden as new boards arrive.

**Effort**: medium.

## Fundamental constraints

What is **not addressable** by our architecture alone and would require
significantly different fab tier or board redesign:

- **kvm 0.5 mm BGA pitch + 0.45 mm thru-via wall** (per
  `feedback_diff_pair_n_padstack_wall.md`): four thru-vias at column-2 of
  U5 violate hole-to-hole DRC by 0.20 mm. No router algorithm can fit
  4×0.45 mm holes in 1.5 mm of column space at 0.5 mm pitch. Breaks only
  via:
  1. HDI stacked microvias (fab-tier upgrade — see Move #3),
  2. Different placement that avoids the column-2 escape (rotation, see
     Move #1, or moving J6),
  3. Reduced diff-pair count (drop an HDMI lane — capability loss),
  4. Manual jumper wires post-assembly.
- **Determinism rules out GPU placer.** Phase 4.9's gate makes this an
  explicit non-goal. ~40× perf left on the table; acceptable because the
  router dominates wall-clock, not the placer.
- **DRC noise floor in kicad-cli.** Phase 4.9 reduced filtered
  `other_violations` from 3611 to ~3400 by emitting net-classes; further
  reduction blocked on the exporter completing the `(setup …)` block and
  silkscreen-reference suppression (the documented "Phase 4.9.7"
  follow-up). Architecture-clean; mechanical work pending.

## Open questions

Things to research in subsequent specs:

1. **Is OpenROAD's FastRoute history term the same as ours?** We modeled
   ours from the [grt README](https://openroad.readthedocs.io/en/latest/main/src/grt/README.html)
   but never compared decay schedules and `α`/`β` constants directly.
   Worth a 1-day reading of OpenROAD source to confirm we're at parity.
2. **Can we get a usable kvm result with octilinear → arbitrary-angle
   relaxation?** Altium Situs allows it; we don't. Unclear if it would
   help the BGA escape (the wall is hole-to-hole DRC, not angle).
3. **What does Cadence/Allegro's "AI for placement" actually do?** Public
   marketing only. Worth one trial-license afternoon if anyone has access.
4. **Is JITX's "constraint-driven router" doing anything we aren't?**
   They publish very little technical detail. The
   [USB cable tester case study](https://www.jitx.com/blog/automating-everything-in-a-usb-cable-tester-pcb-design)
   is the closest public material; worth re-reading with our taxonomy in
   hand.
5. **Does ChiPFormer's offline-RL idea work on a corpus of 5 PCBs?**
   Almost certainly not (designed for ASIC corpora of N>>5), but worth a
   one-paragraph dismissal-or-revisit in 6 months when our corpus grows.
6. **Why did Phase 4.7's `weight_heat = 0.5` not produce monotonic
   improvement on kvm rounds 0→1?** The placer moved components but
   coverage stayed at 55.3%. Either the heatmap kernel is too diffuse
   (per the existing "Gaussian centered on failed-net centroid" follow-up
   in `docs/pcb-engine-status.md`), or the wall is geometric and no
   amount of placer movement helps. Phase 4.9-mature inner stage should
   be re-run to disambiguate (it's item #1 on the active follow-ups).

## Sources

- [freerouting/freerouting](https://github.com/freerouting/freerouting)
- [FreeRouting documentation](https://freerouting.org/freerouting/manual/routing-options)
- [OpenROAD Global Placement (gpl)](https://openroad.readthedocs.io/en/latest/main/src/gpl/README.html)
- [OpenROAD Global Routing (grt)](https://openroad.readthedocs.io/en/latest/main/src/grt/README.html)
- [OpenROAD Wikipedia](https://en.wikipedia.org/wiki/OpenROAD_Project)
- [TritonRoute paper (ResearchGate)](https://www.researchgate.net/publication/342292568_TritonRoute_The_Open_Source_Detailed_Router)
- [DREAMPlace (DAC 2019)](https://yibolin.com/publications/papers/PLACE_DAC2019_Lin.pdf)
- [DREAMPlace 2.0 (CSTIC 2020)](https://yibolin.com/publications/papers/PLACE_CSTIC2020_Lin.pdf)
- [DREAMPlace 3.0 (ICCAD 2020)](https://yibolin.com/publications/papers/PLACE_ICCAD2020_Gu.pdf)
- [AutoDMP (NVIDIA / ISPD 2023)](https://research.nvidia.com/publication/2023-03_autodmp-automated-dreamplace-based-macro-placement)
- [KiCadRoutingTools](https://github.com/drandyhaas/KiCadRoutingTools)
- [KiCad PNS namespace docs](https://docs.kicad.org/doxygen/namespacePNS.html)
- [Coloquinte / Coriolis (LIP6)](https://github.com/lip6/coriolis)
- [Altium Situs Topological Autorouter](https://www.altium.com/documentation/altium-designer/pcb/routing/situs-topological-autorouter)
- [Altium ActiveRoute](https://www.altium.com/documentation/altium-designer/pcb/routing/activeroute)
- [Cadence Allegro X](https://www.cadence.com/en_US/home/tools/pcb-design-and-analysis/allegro-x-design-platform.html)
- [Cadence OrbitIO](https://www.cadence.com/en_US/home/tools/ic-package-design-and-analysis/cross-platform-co-design-and-analysis/orbitio-interconnect-designer.html)
- [Mentor Xpedition Sketch Router (Semiwiki)](https://semiwiki.com/eda/3323-sketch-router-and-auto-assist-pcb-layout/)
- [JITX](https://www.jitx.com/)
- [JITX 2025 blog](https://blog.jitx.com/jitx-corporate-blog/whats-new-in-jitx-2025)
- [MaskPlace (NeurIPS 2022)](https://arxiv.org/abs/2211.13382)
- [ChiPFormer (ICML 2023)](https://proceedings.mlr.press/v202/lai23c/lai23c.pdf)
- [AlphaChip (DeepMind blog)](https://deepmind.google/blog/how-alphachip-transformed-computer-chip-design/)
- [The False Dawn — AlphaChip critique](https://arxiv.org/html/2306.09633v10)
- [AlphaChip controversy (Wikipedia)](https://en.wikipedia.org/wiki/AlphaChip_(controversy))
- [Benchmarking AI Chip Placement (2024)](https://arxiv.org/pdf/2407.15026)
- Internal: [`docs/superpowers/specs/2026-05-06-unified-place-route-engine-design.md`](2026-05-06-unified-place-route-engine-design.md)
- Internal: [`docs/superpowers/specs/2026-05-10-pcb-engine-phase4.9-layer-b-maturation-design.md`](2026-05-10-pcb-engine-phase4.9-layer-b-maturation-design.md)
- Internal: [`docs/pcb-engine-status.md`](../../pcb-engine-status.md)
