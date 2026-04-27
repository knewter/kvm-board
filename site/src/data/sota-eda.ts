export type SotaProfile = {
  slug: string;
  title: string;
  vendor: string;
  kind: string;
  stance: string;
  summary: string;
  howItWorks: string[];
  comparedToOurs: string[];
  gaps: string[];
  recommendations: string[];
  sources: { label: string; url: string }[];
};

export const sotaProfiles: SotaProfile[] = [
  {
    slug: 'altium-activeroute',
    title: 'Altium ActiveRoute and Interactive Routing',
    vendor: 'Altium',
    kind: 'PCB interactive + guided automatic routing',
    stance: 'Human-guided detailed routing with automatic glossing, push/shove, walkaround, and rule-aware multi-net routing.',
    summary:
      'Altium is not trying to make a black-box autorouter the designer blindly trusts. Its strongest routing story is auto-interactive: the user selects nets, layers, and intent, while the router handles local geometry, obstacle avoidance, differential pair rules, and post-route glossing.',
    howItWorks: [
      'Interactive routing starts from an electrical object on the chosen net and continuously proposes legal track/via geometry as the cursor moves.',
      'The routing engine supports conflict modes such as push-and-shove, hug-and-push, walkaround, and collision highlighting. Those modes make routing an online detailed-routing problem instead of a static one-shot A* path.',
      'ActiveRoute operates on selected nets or connections, not the whole board by default. The designer scopes the problem and gives layer/corridor intent, then the tool routes multiple nets within those constraints.',
      'Glossing is a first-class post-process. During and after routing, Altium smooths/cleans tracks to reduce unnecessary bends, fix rule interactions at room boundaries, and improve manufacturability.',
      'Rules drive the engine: widths, clearances, differential-pair gaps, layer rules, rooms, and classes are consulted while producing geometry.',
    ],
    comparedToOurs: [
      'Our router is more autonomous, but less interactive and less intent-aware. We route the whole design from TOML constraints, while Altium assumes a skilled designer can scope and guide hard regions.',
      'Our detailed geometry is mostly produced by sequential 3D A* plus post-hoc sweeps. Altium treats local shove/walk/gloss as core detailed-routing operations.',
      'Our DRC cleanup is scriptable but late. Altium tries to keep the route legal while it is being drawn, then glosses immediately.',
      'Our diff-pair path now has a default coupling bias, but it is still not a true simultaneous pair router with skew/gap in the search state. Altium exposes diff-pair routing and tuning as an interactive primitive.',
    ],
    gaps: [
      'Machine-generated sketch/intent corridors now exist for coarse guides, but no interactive or user-scoped sketch router yet.',
      'An early recursive shove/rollback path exists in detailed ECO, but it is not yet a mature online push-and-shove environment.',
      'No first-class glossing/smoothing stage with design-rule awareness.',
      'Pair-aware routing is started through coupling bias, but not yet mature multi-net co-routing.',
    ],
    recommendations: [
      'Add a generic route-intent layer: corridors, preferred layers, bundle order, and keep-together groups derived from constraints, not net-name hardcoding.',
      'Promote ECO shove from cleanup into the detailed router: move blockers, repair them, and keep the whole transaction legal.',
      'Add a post-route gloss pass that simplifies bends, centers traces in channels, and rechecks DRC after every local edit.',
      'Replace pair bias with coupled two-net search that carries pair spacing and skew in the state, not as independent A* fallback.',
    ],
    sources: [
      { label: 'Altium Interactive Routing documentation', url: 'https://www.altium.com/documentation/altium-designer/interactive-routing-ad' },
      { label: 'Altium ActiveRoute documentation', url: 'https://www.altium.com/documentation/altium-designer/activeroute-pcb?version=20' },
      { label: 'Altium Interactive Routing datasheet', url: 'https://resources.altium.com/p/interactive-routing-datasheet' },
    ],
  },
  {
    slug: 'cadence-allegro-x',
    title: 'Cadence Allegro X',
    vendor: 'Cadence',
    kind: 'Enterprise constraint-driven PCB/package co-design',
    stance: 'A constraint database and verification loop wrapped around high-capacity placement/routing, package/PCB co-design, and AI-assisted productivity.',
    summary:
      'Allegro X is a high-end enterprise PCB platform. Public details are less algorithmic than open tools, but the architecture is clear: constraints, collaboration, advanced routing, real-time checks, package/PCB awareness, and now AI-assisted automation are treated as one system.',
    howItWorks: [
      'The central object is the design constraint system: electrical, physical, spacing, topology, high-speed, manufacturing, and team rules are shared by placement, routing, and checking.',
      'Routing is integrated with real-time feedback rather than a separate final pass. The tool family emphasizes advanced routing engines and design checks during layout.',
      'Allegro X spans IC/package/PCB workflows, so pin swaps, package escape, board routing, and manufacturing checks can be coordinated across domains.',
      'Team design and data management matter at SOTA scale: multiple designers can work with shared constraints and controlled design data.',
      'Cadence is explicitly pushing Allegro X AI toward automating placement and routing of PCB/package reference designs to reduce turnaround time.',
    ],
    comparedToOurs: [
      'We have TOML constraints and KiCad DRC, but not a unified constraint database that every placer/router/cleanup decision consults with the same semantics.',
      'We mostly optimize single-board layout. Allegro-style flows treat package pins, board escape, manufacturing, and high-speed verification as coupled.',
      'Our feedback is file-based and round-based. Enterprise tools keep checks closer to edit-time and route-time.',
      'Our automation is reproducible and script-native; Allegro is stronger on constraint coverage, enterprise collaboration, and high-speed closure.',
    ],
    gaps: [
      'Constraint semantics are incomplete and scattered across TOML, Python config, Rust router config, KiCad DRC, and cleanup scripts.',
      'No package/connector pin optimization loop beyond placement/routing side effects.',
      'No integrated SI/PI/DFM verification feeding placement and routing decisions.',
      'No team-level or design-reuse abstraction for repeated blocks.',
    ],
    recommendations: [
      'Create a single typed constraint graph used by schematic generation, placement, routing, cleanup, DRC, and site reporting.',
      'Add constraint provenance to every router decision and failure record so the system can explain which rule blocked progress.',
      'Add pin-swap and connector/header assignment optimization where the schematic permits equivalence.',
      'Start a reusable-block flow: place/route a subcircuit once, then instantiate, legalize, and ECO it as a macro.',
    ],
    sources: [
      { label: 'Cadence Allegro X Design Platform', url: 'https://www.cadence.com/en_US/home/tools/pcb-design-and-analysis/pc-design-flows/allegro-right-first-time-design.html' },
      { label: 'Cadence PCB design authoring overview', url: 'https://www.cadence.com/en_US/home/tools/pcb-design-and-analysis/design-authoring.html' },
      { label: 'Allegro PCB Design Solution datasheet', url: 'https://login.cadence.com/content/dam/cadence-www/global/en_US/documents/tools/pcb-design-analysis/allegro-pcb-design-solution-ds.pdf' },
    ],
  },
  {
    slug: 'siemens-xpedition',
    title: 'Siemens Xpedition',
    vendor: 'Siemens EDA',
    kind: 'Enterprise PCB layout, routing, verification, and digital thread',
    stance: 'Constraint-driven PCB automation with sketch/interactive routing, shift-left verification, collaboration, and AI-assisted design support.',
    summary:
      'Xpedition is positioned as an enterprise PCB environment where routing is not isolated. It is tied to constraints, design reuse, MCAD/ECAD collaboration, verification, supply-chain data, and increasingly AI-assisted workflow support.',
    howItWorks: [
      'Xpedition supports advanced interactive routing aids such as trace width changes, gloss spreading, trace centering, and automatic removal of unused pads.',
      'Siemens distinguishes interactive, automatic, and sketch routing: the designer can roughly indicate topology/corridors and let automation complete detailed routing.',
      'The flow is correct-by-construction and constraint-driven: rules are meant to be active during layout, not just checked after layout.',
      'Shift-left verification is core. Signal integrity, power integrity, thermal, DFM, and cross-domain checks are brought earlier to reduce respins.',
      'Enterprise collaboration and digital thread support mean placement/routing decisions are connected to library, manufacturing, MCAD, and design-management data.',
    ],
    comparedToOurs: [
      'Our automation is stronger on reproducibility from source files, but weaker on sketch-level human intent and cross-domain verification.',
      'Our live dev page is improving, but Xpedition-style tools expose route progress, rule status, and design state continuously.',
      'Our router has local repair attempts; Xpedition-class routing aid is more like a persistent push/shove/gloss environment.',
      'Our board shrink loop is ad hoc, though global capacity reservation now gives the router a first routability signal before detailed A*. Xpedition-like flows would treat mechanical, placement, and routing capacity as a shared optimization problem.',
    ],
    gaps: [
      'Machine-generated sketch corridors exist, but not a full sketch-routing database with scope, ownership, and guide-violation reporting.',
      'No integrated SI/PI/thermal/DFM feedback into placement cost.',
      'No mature design reuse or hierarchical physical blocks.',
      'No board-mechanical co-optimization loop beyond fixed connector/cartouche constraints.',
    ],
    recommendations: [
      'Promote machine-generated sketch routing into a guide database: coarse corridors from global routing become constraints for detailed routing and reporting.',
      'Add route-progress telemetry and per-net decision traces to the dev site; make failures inspectable while routing runs.',
      'Promote mechanical keepouts, connector edge constraints, and cartouche constraints into one placement legality model.',
      'Add verification plugins that produce weighted feedback maps, not just pass/fail DRC counts.',
    ],
    sources: [
      { label: 'Siemens Xpedition Enterprise overview', url: 'https://www.siemens.com/en-us/products/pcb/xpedition/enterprise/' },
      { label: 'Siemens Xpedition interactive PCB routing aids', url: 'https://resources.sw.siemens.com/en-US/product-demo-interactive-pcb-routing-aids' },
      { label: 'Siemens blog: interactive, auto, and sketch routing', url: 'https://blogs.sw.siemens.com/electronic-systems-design/2023/11/13/navigating-the-maze-of-pcb-routing-understanding-interactive-auto-and-sketch-routing-techniques/' },
      { label: 'Siemens Xpedition Standard overview', url: 'https://www.siemens.com/en-us/products/pcb/xpedition/standard/' },
    ],
  },
  {
    slug: 'kicad-freerouting',
    title: 'KiCad Push-and-Shove and Freerouting',
    vendor: 'Open-source PCB ecosystem',
    kind: 'Interactive routing plus external DSN/SES autorouting',
    stance: 'KiCad excels at interactive push-and-shove; Freerouting is a DSN/SES autorouter with fanout, cost tuning, post-route optimization, and broad EDA integration.',
    summary:
      'This is the closest open-source PCB reference point. KiCad does not rely on a built-in black-box autorouter; its production strength is interactive push-and-shove. Freerouting fills the automatic-routing role through Specctra DSN/SES exchange.',
    howItWorks: [
      'KiCad interactive routing supports push-and-shove, walkaround, collision highlighting, differential pairs, and length/skew tuning.',
      'Push-and-shove recursively moves existing traces/vias to make room for the trace being drawn while preserving design rules.',
      'Freerouting consumes a Specctra/Electra DSN design and emits a SES session file. That decouples the router from the CAD editor and makes it broadly integrable.',
      'Freerouting lets users choose usable layers, preferred routing directions, via insertion, fanout before autorouting, post-route via/wirelength reduction, and detailed route costs.',
      'The open ecosystem makes progress visible: KiCad has API/doxygen references for PNS internals; Freerouting exposes code, CLI, GUI, API, and release artifacts.',
    ],
    comparedToOurs: [
      'Our flow is more fully automated than KiCad interactive routing, but KiCad has a stronger local shove model.',
      'Our router is integrated directly with TOML and KiCad PCB output, while Freerouting relies on DSN/SES interchange.',
      'Our cost model is still young. Freerouting exposes many user-tunable cost/detail parameters.',
      'Our detailed ECO pass now has recursive shove/rollback, but KiCad PNS-style shove is still the more mature abstraction for local conflicts because it operates during every local edit.',
    ],
    gaps: [
      'Recursive shove/rollback exists in ECO, but it is not yet integrated into the main detailed route commit path.',
      'No mature route-cost tuning UI or per-layer/per-via detailed route controls.',
      'No standard DSN/SES import/export loop for comparing against external routers.',
      'No robust post-route optimizer for via count and cumulative trace length.',
    ],
    recommendations: [
      'Promote the PNS-inspired shove stack from ECO into the main route accept/retry loop: colliding item discovery, recursive displacement, rollback, and line/via fixup.',
      'Expose router knobs in constraints TOML and the dev site, then record the exact knobs used in benchmark results.',
      'Add DSN/SES export/import as a competitor harness so we can benchmark Freerouting on identical placements.',
      'Split cleanup into legalizing optimizer passes: via reduction, track shortening, trace centering, and dangling artifact removal.',
    ],
    sources: [
      { label: 'KiCad PCB Editor master documentation', url: 'https://docs.kicad.org/master/ko/pcbnew/pcbnew.html' },
      { label: 'KiCad PNS shove API reference', url: 'https://docs.kicad.org/doxygen/classPNS_1_1SHOVE.html' },
      { label: 'Freerouting GitHub repository', url: 'https://github.com/freerouting/freerouting' },
      { label: 'Freerouting routing options manual', url: 'https://freerouting.org/freerouting/manual/routing-options' },
    ],
  },
  {
    slug: 'openroad-replace-tritonroute',
    title: 'OpenROAD RePlAce, FastRoute, and TritonRoute',
    vendor: 'OpenROAD',
    kind: 'Open-source IC placement, global routing, and detailed routing',
    stance: 'A staged physical-design flow: analytical global placement, routability/timing feedback, global routing guides, then detailed routing with strict design-rule handling.',
    summary:
      'OpenROAD is not a PCB tool, but its architecture is highly relevant. It separates placement, global routing, and detailed routing, with routability/timing feedback loops and a detailed router descended from TritonRoute.',
    howItWorks: [
      'Global placement is based on RePlAce: analytic nonlinear placement using electrostatic density modeling and Nesterov optimization.',
      'Routability-driven placement runs routing-demand estimation such as RUDY, inflates cells in congested tiles, and iterates until congestion metrics improve or stop improving.',
      'Timing-driven placement can reweight nets with bad slack through OpenSTA/repair-design integration.',
      'Global routing plans coarse route guides and congestion before exact detailed wires are committed.',
      'Detailed routing is based on TritonRoute, which uses an in-memory database and end-to-end detailed-routing scheme aware of connectivity and design-rule constraints.',
    ],
    comparedToOurs: [
      'Our placer already borrows the analytical/Nesterov family, but our routability loop is weaker and less calibrated.',
      'Our router no longer jumps straight from placement to detailed paths: it now seeds global route-guide reservations and Pathfinder history before detailed A*. OpenROAD still has a more explicit global-routing database with guide ownership and violation reporting.',
      'Our detailed route search has local sweeps/patches plus early pin-access and validation work. TritonRoute-style detailed routing treats guide compliance, pin access, and DRC legality as core objectives across the whole detailed router.',
      'Our timing/electrical model is limited to net weights and diff-pair metadata. OpenROAD integrates timing and routability into placement decisions.',
    ],
    gaps: [
      'Global capacity reservation exists and improved the compact board benchmark to 0 shorts / 8 actionable opens, but it is still not a full guide database with capacities, ownership, and guide-violation repair.',
      'No calibrated RUDY/global-routing congestion heatmap that changes component sizes/weights during placement.',
      'Pad-access filtering exists for patch routing and endpoint radial access is now enabled by default, but not yet a full dense-package pin-access oracle for every main-route endpoint and via site.',
      'Strict pre-commit geometry validation exists for rescue/patch candidates, but main sequential route commit still relies too much on retries, sweeps, and later rollback.',
    ],
    recommendations: [
      'Promote global capacity reservation into a full global-routing stage: per-net route guides, layer demand, congestion maps, capacities, ownership, and guide-violation repair before detailed A*.',
      'Feed congestion back into placement as inflation, not just net-weight boosts.',
      'Build a pin-access oracle for every pad and branch: legal access points, via candidates, escape channels, and blocker explanations before A* starts.',
      'Make detailed routing transactional: routes should prefer guide boxes, pre-validate every committed branch, shove blockers when necessary, and report guide violations separately from DRC.',
    ],
    sources: [
      { label: 'OpenROAD global placement documentation', url: 'https://openroad.readthedocs.io/en/latest/main/src/gpl/README.html' },
      { label: 'OpenROAD detailed routing documentation', url: 'https://openroad.readthedocs.io/en/latest/main/src/drt/README.html' },
      { label: 'TritonRoute paper metadata', url: 'https://www.researchgate.net/publication/342292568_TritonRoute_The_Open_Source_Detailed_Router' },
      { label: 'TritonRoute open-sourcing announcement', url: 'https://theopenroadproject.org/news/thank-you-ioplacer-2/' },
    ],
  },
  {
    slug: 'dreamplace',
    title: 'DREAMPlace',
    vendor: 'NVIDIA / academic open-source EDA',
    kind: 'GPU-accelerated analytical placement',
    stance: 'Recasts analytical placement as neural-network-like optimization in PyTorch, accelerating wirelength and density kernels on GPUs.',
    summary:
      'DREAMPlace is one of the clearest SOTA signals for our placer because our placer is already PyTorch/Nesterov-like. The lesson is not just GPU use; it is a clean separation between differentiable global placement kernels, detailed placement, routability, and timing extensions.',
    howItWorks: [
      'DREAMPlace maps analytical placement to deep-learning toolkit operations, so objective evaluation and gradient computation run efficiently on GPU.',
      'It is based on the ePlace/RePlAce analytical placer family, using wirelength and density objectives with custom high-performance kernels.',
      'The NVIDIA research summary reports around 40x speedup in global placement versus multi-threaded RePlAce without quality loss.',
      'The architecture is framework-oriented: core kernels can be reused and extended for detailed placement, macro placement, routability, and timing-aware variants.',
      'Later research builds on DREAMPlace for GPU macro placement, timing-driven placement, and routability-aware learning methods.',
    ],
    comparedToOurs: [
      'Our fast placer uses PyTorch and Nesterov-style optimization, but lacks DREAMPlace-level kernel maturity and benchmark discipline.',
      'Our density/routability model is board-specific and evolving; DREAMPlace-style flows treat wirelength, density, legality, and routability as separable tested kernels.',
      'Our legalization is greedy and PCB-aware. DREAMPlace has a stronger global/detailed placement separation, though for IC cells rather than PCB components.',
      'Our placement objective still under-models connector mechanics, BGA escape, route layers, and post-route DRC cost.',
    ],
    gaps: [
      'No benchmark suite with known placements, seeds, and repeatable quality metrics.',
      'No optimized custom kernels for the expensive placement terms.',
      'No formal detailed-placement stage after global placement beyond greedy legalization.',
      'No smooth differentiable proxy for BGA escape or route-guide feasibility.',
    ],
    recommendations: [
      'Split placement into global placement, detailed placement, and legalization with independent metrics.',
      'Build a small board benchmark suite and track HPWL, overlap, DRC, route success, area, and runtime per commit.',
      'Add differentiable routability terms: pin density, escape-channel pressure, connector corridor cost, and layer-demand heatmaps.',
      'Keep PyTorch for iteration speed, but isolate hot kernels so Rust/CUDA replacements are possible later.',
    ],
    sources: [
      { label: 'NVIDIA Research DREAMPlace summary', url: 'https://research.nvidia.com/publication/2020-06_dreamplace-deep-learning-toolkit-enabled-gpu-acceleration-modern-vlsi-placement' },
      { label: 'DREAMPlace paper PDF', url: 'https://research.nvidia.com/sites/default/files/pubs/2019-06_DREAMPlace%3A-Deep-Learning/54_1_Lin_DREAMPLACE.pdf' },
      { label: 'NVIDIA AutoDMP blog using DREAMPlace', url: 'https://developer.nvidia.com/blog/autodmp-optimizes-macro-placement-for-chip-design-with-ai-and-gpus/' },
    ],
  },
  {
    slug: 'learning-based-macro-placement',
    title: 'Learning-Based Macro Placement',
    vendor: 'Google Research / TILOS / academic AI4EDA',
    kind: 'Reinforcement-learning and learning-assisted floorplanning',
    stance: 'Promising but contested: learned priors can accelerate macro placement across repeated design families, but claims need reproducible end-to-end benchmarking.',
    summary:
      'Learning-based placement is relevant to us only after we have a robust conventional flow. Google Circuit Training frames placement as a learned sequential decision problem. TILOS and follow-on work emphasize reproducibility, stronger baselines, and full-flow evaluation.',
    howItWorks: [
      'Circuit Training treats chip floorplanning as reinforcement learning: an agent places macros sequentially and receives reward from downstream quality proxies.',
      'The model uses graph representations of the netlist so experience from prior designs can transfer to new placements.',
      'The open-source release includes a pre-trained checkpoint and positions learning as improving speed, reliability, and quality as more related examples are seen.',
      'Independent assessment efforts focus on reconstructing missing pieces, publishing benchmark cases, and evaluating post-route outcomes rather than only proxy scores.',
      'The main architectural lesson is dataset leverage: if many boards share circuit patterns, footprints, constraints, or connectors, a learned policy can propose better initial placements or hyperparameters.',
    ],
    comparedToOurs: [
      'We have too little data and too much router instability to make RL the core placer today.',
      'We do have repeated board families and generated designs, which could become a training/evaluation corpus.',
      'Our deterministic analytical placer is easier to debug. Learning should augment it with initializations, cost weights, and macro ordering, not replace it yet.',
      'Our site/benchmark pipeline could become the reproducibility harness that learning-based methods require.',
    ],
    gaps: [
      'No dataset of routed/failed board attempts with normalized features and outcomes.',
      'No learned warm-starts for component placement, net weighting, route ordering, or ECO blocker selection.',
      'No strict train/test separation or benchmark reporting, which would make learned improvements suspect.',
      'No synthetic board generator tuned to our actual design domain.',
    ],
    recommendations: [
      'Do not start with RL. First log every placement/routing run as structured examples: constraints, placements, route metrics, DRC, and images.',
      'Use supervised learning first: predict congested regions, failed nets, route ordering, and useful net-weight boosts.',
      'Use learned priors only as suggestions into deterministic optimization, with reproducible fallbacks.',
      'Adopt TILOS-style full-flow benchmarking: compare post-route DRC, unconnected, area, wirelength, vias, and runtime, not just proxy objective.',
    ],
    sources: [
      { label: 'Google Research Circuit Training repository', url: 'https://github.com/google-research/circuit_training' },
      { label: 'Nature: A graph placement methodology for fast chip design', url: 'https://www.nature.com/articles/s41586-021-03544-w' },
      { label: 'TILOS MacroPlacement reproducibility repository', url: 'https://github.com/TILOS-AI-Institute/MacroPlacement' },
      { label: 'Assessment of reinforcement learning for macro placement', url: 'https://arxiv.org/abs/2302.11014' },
    ],
  },
];

export const summaryRecommendations = [
  'Promote constraints into one typed design database shared by schematic generation, placement, routing, cleanup, DRC, and site reporting.',
  'Promote the new global capacity reservation into a full global router: route guides, layer demand, congestion maps, capacity ownership, guide violations, and routability feedback to placement.',
  'Continue maturing the detailed router: full pin-access oracle, production-grade recursive shove, transactional main-route commit, and guide-aware A* are now partially started.',
  'Make differential pairs and bundles first-class multi-net routing objects instead of independent routes with a reference bias.',
  'Expand route-intent/sketch corridors from branch guides into a full global-routing guide database derived from constraints, not net names.',
  'Add benchmarking discipline: stable datasets, fixed seeds, competitor harnesses, and post-route metrics per commit.',
  'Instrument everything: live logs, structured failure records, per-net blocker histories, and visual heatmaps on the dev site.',
];
