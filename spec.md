# Kinection Specification: Headless, Agent-Native PCB Placement and Routing Engine

December 2026 · @toyoshim

---

## 1. Overview and Design Principles

**Kinection** (**Ki**Cad / **Kine**ma + Con**nection**) is an offline, headless, agent-native printed circuit board (PCB) physical design engine written in Rust. Paired with **Kinema** (which replaces graphical schematic capture with a strict structural subset of Verilog), Kinection replaces manual GUI PCB layout with an interactive, verifiable Model Context Protocol (MCP) and CLI toolchain covering the complete physical layout lifecycle: mechanical board definition, direct netlist synchronization, automated and manual placement, channel capacity estimation, critical fanout and manual routing, steerable negotiated-congestion auto-routing, copper pours and return stitching, silkscreen layout, visual board rendering, and deterministic `.kicad_pcb` export.

### 1.1 Background and Motivation

Experience laying out dense 2-layer boards (such as RP2350B-based MSX and Famicom cartridges) with AI agents exposed five structural limitations in existing workflows:

1. **GUI Synchronization Bottlenecks**: Relying on KiCad's GUI netlist importer breaks headless automation and loses hierarchical intent (`MCU.U_MCU`), proximity groups (`nearby`), and physical net metadata present in `kinema ir --json`.
2. **Opaque Autorouter Failures**: A final count of unrouted nets gives an agent too little information to decide whether to slide a connector, shift an IC block, change layer corridor assignments, or revisit GPIO pin assignments in Kinema.
3. **Lack of Relocatable Physical Blocks**: Subsystems such as an MCU with QSPI flash, SMPS inductor, crystal, and bypass capacitors require shifting components and pre-tuned critical copper together as a rigid unit while rerouting only boundary-crossing nets.
4. **Unsteered Global Routing**: Ordered buses often require distinct layer and corridor assignments (e.g., keeping a data bus in a dedicated `B.Cu` band while reserving a separate `B.Cu` hop box for address permutations).
5. **Post-Route GUI Dependency**: Completing a board without manual GUI touch-ups requires integrated GND/power fanout, copper zone island detection, stitching vias, dangling stub cleanup, and reference designator silkscreen placement.

### 1.2 Core Design Principles

1. **Logical Ground Truth Remains in Kinema**: Electrical connectivity, component selection, and logical net attributes originate exclusively in Kinema (`.v` + `kinema.toml`). Kinection never mutates pad-to-net assignments.
2. **Native Physical Ground Truth (`board.kinection.json`)**: Kinection owns a KiCad-independent, deterministic JSON state model capturing board-frame coordinates `(u, v)`, locks, sliding constraints, relocatable blocks, routing corridors, and copper provenance tags (`manual`, `fanout`, `block:<id>`, `auto:<group>`). KiCad `.kicad_pcb` files are deterministic build exports.
3. **Zero KiCad PCB Editor Dependency**: Every physical layout operation is performed directly through Kinection's MCP server or CLI. KiCad (`kicad-cli`) is used strictly downstream for DRC sign-off (`kinema check --strict`), visual inspection, and Gerber/drill fabrication export—isolated behind an adapter crate so even downstream KiCad tasks can eventually be replaced.
4. **Interactive Auto + Targeted Manual Control**: Agents invoke global solvers (`place-auto`, `route-auto`) and refine complete or partial results interactively (`place-move`, `place-block`, `route-manual`, `route-tune`, `snapshot`) guided by multimodal feedback.
5. **Actionable Multimodal Feedback & Context-Engineering-Free (`agent-man`)**: Built on `agent-man`, Kinection embeds self-discoverable guides (`kinection guide`) and diagnostic remediations (`kinection explain <CODE>`), while MCP tools return structured JSON metrics alongside pure-Rust rendered PNG/SVG board views (`ToolResult::text_and_image`).

---

## 2. System Architecture and End-to-End Workflow

```text
Kinema (.v + kinema.toml)
   │
   │  kinema ir --json (+ rules)
   ▼
┌─────────────────────────────────────────────────────────────────────────┐
│ Kinection (Single Rust Binary: CLI + agent-man Docs + MCP Server)       │
│                                                                         │
│  1. Board & Sync    : init, outline, keepout, sync (.kicad_mod + UUID)  │
│  2. Placement Loop  : place-set/lock/block ⇄ place-auto ⇄ estimate      │
│  3. Routing Loop    : fanout, route-manual/tune ⇄ route-auto (corridors)│
│  4. Finishing Loop  : pour & stitch, cleanup, silk                      │
│  5. Feedback & Diff : inspect, render (SVG + MCP PNG), snapshot         │
└──────────────────────────────────┬──────────────────────────────────────┘
                                   │  export-kicad
                                   ▼
                            board.kicad_pcb
                                   │
                                   ▼
         kinema check --strict / kicad-cli pcb drc & export gerbers
```

### 2.1 Cargo Workspace Crate Decomposition

| Crate | Responsibility |
| :--- | :--- |
| `kinection-model` | KiCad-independent native physical board model (`BoardState`), board-frame `(u, v)` coordinate math, exact fixed-point (`0.1 µm` `i64`/`i128`) Constrained Delaunay Triangulation (CDT) & Funnel shortest-path geometry, flat BVH & spatial grid indices, provenance & lock state, diagnostic codes, deterministic JSON I/O, and named snapshots. |
| `kinection-kicad` | Adapter layer: Kinema `FlatNetlistIR` (`ir.json`), `kinema.toml`, and fallback `.net` importer; `fp-lib-table` & `.kicad_mod` geometry parser; UUID-matched incremental board sync; deterministic KiCad 9/10 `.kicad_pcb` exporter; headless `kicad-cli` DRC & Gerber runner. |
| `kinection-place` | Constrained manual/anchor/edge-slide/align/block placement (moving attached block copper atomically), courtyard/outline/keepout/decoupling-distance validator, three-stage macro + Nesterov analytical + simulated-annealing auto-placer with front/double-sided policies (`--sides`), and CDT-portal geometric channel-capacity & pin-swap estimator. |
| `kinection-route` | SMD pad/pour fanout generator, octilinear manual & differential-pair router, serpentine length-matching tuner, steerable multi-layer gridless CDT topological Rubber-Band Sketch + continuous geometric Octilinear Push-and-Shove router with regional layer corridors, single/multi-layer twin-via coupled differential pairs, cross-phase rip-up repair, and structured bottleneck diagnostics. |
| `kinection-finish` | Copper pour zone management, flooded island connectivity analyzer & automatic stitching-via generator, dangling copper cleanup, collision-free silkscreen placer, and pure-Rust SVG/PNG board renderer. |
| `kinection-ui` | Embedded pure-Rust local HTTP + SSE server and interactive Canvas Web UI observing `board.kinection.json` and orchestrating reproducible `kinection` CLI workflows. |
| `kinection-cli` | `kinection` executable integrating `clap` subcommands, `agent-man` (`guide`, `explain`, embedded `docs/`, static `SUMMARY.md`/`SKILL.md`/`llms.txt`), local Web UI launcher (`kinection ui`), and multimodal stdio MCP server (`kinection mcp`). |

---

## 3. Coordinate System and Transform Conventions

### 3.1 Board Frame `(u, v)` vs. KiCad Sheet Space `(x, y)`

All user- and agent-facing coordinates use the **Board Frame** `(u, v)` in millimeters:
- `u` increases **left to right** (`+X` in KiCad).
- `v` increases **bottom to top** (`-Y` in KiCad).
- With KiCad sheet origin $(X_0, Y_0)$ (default $(100.0, 170.0)\text{ mm}$):
  $$x_{\text{kicad}} = X_0 + u, \qquad y_{\text{kicad}} = Y_0 - v$$
  $$u = x_{\text{kicad}} - X_0, \qquad v = Y_0 - y_{\text{kicad}}$$

### 3.2 Footprint Local Frame and Rotation Convention

Footprint definitions loaded from `.kicad_mod` store pad centers and graphics in local coordinates $(l_x, l_y)$ where $+l_x$ points right and $+l_y$ points down when viewed on `F.Cu` at $0^\circ$.
- Placement specifies `(u, v, rot_deg, side)` where `rot_deg` $\in [0, 360)$ is **counter-clockwise** on screen (matching KiCad's `(at x y rot)` convention).
- For `side == ComponentSide::Back` (`B.Cu`), local geometry is mirrored across the X axis before rotation:
  $$(l_x', l_y') = (l_x, -l_y), \qquad \theta_{\text{pad}}' = -\theta_{\text{pad}}$$
  and `F.*` / `B.*` footprint layers swap. For `ComponentSide::Front` (`F.Cu`), $(l_x', l_y') = (l_x, l_y)$ and $\theta_{\text{pad}}' = \theta_{\text{pad}}$.
- Rotating by $\alpha = \text{rot\_deg}$ counter-clockwise on screen yields screen offsets:
  $$\Delta x = l_x' \cos\alpha + l_y' \sin\alpha, \qquad \Delta y = -l_x' \sin\alpha + l_y' \cos\alpha$$
- Therefore, a pad's center in **Board Frame** `(u, v)` is:
  $$u_{\text{pad}} = u + \Delta x = u + l_x' \cos\alpha + l_y' \sin\alpha$$
  $$v_{\text{pad}} = v - \Delta y = v + l_x' \sin\alpha - l_y' \cos\alpha$$
- When exporting `.kicad_pcb`, child `pad`, `property`, and `fp_text` nodes carry absolute angles $(\theta_{\text{pad}}' + \text{rot\_deg}) \bmod 360^\circ$.

---

## 4. Native Physical Data Model (`board.kinection.json`)

The canonical project file (default `board.kinection.json`) serializes `BoardState` deterministically (sorted keys/collections, rounded 4-decimal millimeter coordinates):

- **`BoardFrame`**: `{ origin_x: f64, origin_y: f64 }`.
- **`LayerStackup`**:
  - Supported presets: `2-layer` (`F.Cu`, `B.Cu`) and `4-layer` (`F.Cu`, `In1.Cu`, `In2.Cu`, `B.Cu`), with configurable board `thickness_mm` (default `1.6`, e.g. `1.2` for edge-connector cartridges).
  - Copper layers are indexed `0..N` and identified by canonical names (`F.Cu`, `In1.Cu`, `In2.Cu`, `B.Cu`).
- **`BoardOutline`**:
  - `outer: Contour` (closed sequence of `ContourPrimitive::Line { start, end }` and `ContourPrimitive::Arc { start, mid, end }` in `(u, v)`).
  - `cutouts: Vec<Contour>` (internal slots and mechanical cutouts).
- **`KeepoutZone`**:
  - `name`, `layers: Vec<String>`, `polygon: Vec<Point2D>`, flags `{ forbid_footprints, forbid_tracks, forbid_vias, forbid_copperpour }`.
- **`DesignRules`**:
  - Global minimums: `min_clearance_mm`, `min_track_width_mm`, `min_via_diameter_mm`, `min_via_drill_mm`, `min_hole_to_hole_mm`, `edge_clearance_mm`, `courtyard_clearance_mm`.
  - `netclasses: BTreeMap<String, NetclassRule>` (`clearance_mm`, `track_width_mm`, `via_diameter_mm`, `via_drill_mm`, `diff_pair_width_mm`, `diff_pair_gap_mm`).
  - Physical net constraints: `diffpairs: Vec<DiffPairConstraint>`, `max_lengths: Vec<MaxLengthConstraint>`, `skew_groups: Vec<SkewGroupConstraint>`, `default_decouple_max_mm: f64`.
- **`FootprintDef` Library Cache**:
  - Cached physical definitions keyed by `footprint_id` (`Library:Name`): pads (`number`, `kind: Smd | ThruHole | NpThruHole`, `shape: Circle | Rect | RoundRect | Oval | Custom`, `local_at`, `local_angle_deg`, `size`, `drill`, `layers`), courtyard polygons, body outline, default silk offset, and raw `.kicad_mod` S-expression body for faithful `.kicad_pcb` emission.
- **`ComponentInstance`**:
  - `uuid`, `path` (hierarchical Kinema path, e.g. `MCU.U_MCU`), `module_name`, `refdes`, `value`, `mpn`, `footprint_id`, `dnp`, `properties`.
  - `placement: Option<Placement>` (`{ u, v, rot_deg, side }`).
  - `constraint: PlacementConstraint`:
    - `Free`
    - `Locked`
    - `SlideSegment { a: Point2D, b: Point2D, rot_deg: Option<f64> }` (e.g. sliding a connector along an edge)
    - `RegionBox { u0: f64, v0: f64, u1: f64, v1: f64 }`
  - `block_id: Option<String>`
  - `silk: Option<SilkOverride>` (`{ du, dv, rot_deg, hidden }`)
- **`RelocatableBlock`**:
  - `id`, `anchor: Point2D`, `rot_deg: f64`, `members: Vec<String>` (instance paths), `copper_tag: String` (`block:<id>`), `locked: bool` (`#[serde(default)]`). Moving or rotating a block transforms all member placements and all `TrackSegment`/`Via` items tagged with `copper_tag` rigidly, and reports nets crossing the block boundary. Unlocked blocks participate in `place-auto` as rigid copper-preserving super-macros; locking a block via `place-lock` anchors it in place.
- **`NetDef` & `NearbyConstraint`**:
  - `NetDef`: `{ name, netclass, width_mm, clearance_mm, diffpair, role: Signal | Power | Pour, pads: Vec<PadRef> }`.
  - `NearbyConstraint`: `{ hub_wire, hub_path, members, pads, max_distance_mm }`.
- **`RoutingCorridor`**:
  - Named steering rule for a net selector (explicit list, prefix, or bus pattern `CHR[*]`, `G[16..24]`):
  - `layer_costs: BTreeMap<String, f64>` (`< 0.0` = hard forbidden outside regional overrides, `> 0.0` = step cost multiplier).
  - `via_cost: f64`, `regions: Vec<LayerRegionCost>` (`{ layer, u0, v0, u1, v1, cost }`), `via_regions: Vec<Rect2D>` (if non-empty, vias for these nets are permitted only inside these boxes).
- **Physical Copper (`TrackSegment`, `Via`, `CopperZone`)**:
  - Every `TrackSegment` and `Via` carries a deterministic or assigned UUID, `net`, geometry in `(u, v)`, `locked: bool`, and `provenance: Provenance` (`Manual`, `Fanout`, `Block(String)`, `Auto { group: String, phase: u32 }`).
  - `CopperZone`: `{ id, name, net, layer, priority, clearance_mm, min_thickness_mm, thermal_gap_mm, thermal_bridge_width_mm, polygon: Vec<Point2D> }`.

---

## 5. Algorithms and Diagnostic Design

### 5.1 Direct Synchronization (`kinection-kicad::sync`)

- Reads `kinema ir --json` (`FlatNetlistIR`) and optional `kinema.toml` (`[rules]`, `[netclass]`, `[kicad]`). Also supports importing KiCad `.net` files as a fallback.
- Resolves every unique `footprint_id` through `fp-lib-table` (`${KIPRJMOD}`, environment variables, `/usr/share/kicad/footprints`, and explicit `-I` search directories). Missing footprints fail atomically with `footprint-not-found` before mutating state.
- Matches components by `uuid`:
  - Existing matched components keep their `placement`, `constraint`, `block_id`, and `silk`. If `footprint_id` changed, connected unlocked tracks at affected pads are flagged as `stale_copper`.
  - Removed components are deleted; unlocked copper on deleted nets is pruned.
  - Added components remain unplaced (`placement: None`) ready for `place-set` or `place-auto`.

### 5.2 Placement & Channel Capacity Estimation (`kinection-place`)

1. **Manual & Block Operations**:
   - Individual placement/movement validates against `Locked` (`anchor-locked`) and `SlideSegment` / `RegionBox` constraints (`edge-slide-violation`), reporting any resulting `courtyard-overlap`, `out-of-outline`, or `keepout-violation`.
   - Block relocation shifts/rotates all member components and block-tagged copper together, returning `boundary_nets` (nets having at least one pad inside the block and one pad or track endpoint outside).
2. **Auto-Placement (`place-auto`)**:
   - Accepts optional scope (`--only-unplaced`, `--patterns MCU.*`, etc.), side policy (`--sides <front|passives-back|both>`), wall-clock budget (`--max-seconds`), and deterministic `--seed`.
   - Executes a three-stage solver:
     1. **Subcircuit Macro, Circuit-Function & Block Clustering**: Groups movable hub ICs with their `nearby_groups` decoupling capacitors and crystal + load-cap sub-clusters into pad-row-clear `MacroUnit` clusters (supporting opposite-side `B.Cu` bypass placement under `--sides passives-back`) alongside unlocked `RelocatableBlock` rigid super-macros, while detecting symmetric differential-pair series passives, 2-pin passive series signal chains, and split pour domains (`AGND` + bridging NetTies).
     2. **Nesterov Analytical Global Placement with Pin-Orientation Torque**: Minimizes criticality-weighted Weighted-Average smoothed pin-to-pin wirelength, bus chord-crossing torque, circuit-function attraction springs, and RUDY/electrostatic bin density to align facing buses before discrete refinement.
     3. **Multi-Granularity Simulated Annealing & Legalizer**: Refines macro, symmetric-pair, and individual component poses with `SpatialGrid2D`-accelerated overlap, through-hole drill clearance, decoupling distance, ratsnest crossing, chain monotonicity, split-domain compactness, and CDT channel-deficit scoring, followed by pairwise overlap repulsion and zero-temperature legalization polish.
3. **Channel Capacity & Crossing Estimator (`estimate`)**:
   - Evaluates candidate placements in milliseconds using an exact `0.1 µm` fixed-point Constrained Delaunay Triangulation (CDT) over obstacle polygons, keepouts, and board contours.
   - Extracts CDT constraint-free portals between neighboring obstacles, projects unrouted 2-pin MST edges across portals to count `requested_tracks` and `ratsnest_crossings`, computes per-layer `estimated_capacity` minus locked copper, and emits advisory `pin_swap_hints` when swapping two pins on a component bank untangles bus crossings.
   - Flags portals where `requested_tracks > total_layer_capacity` with `channel-capacity-deficit`.

### 5.3 Fanout, Manual/Tuned Routing, and Gridless CDT + PNS Autorouting (`kinection-route`)

1. **Automatic Fanout (`fanout`)**:
   - Generates escape stubs and vias for SMD pads on designated pour/plane nets (e.g. `GND`, `AGND`, `V3_D`) or staggered fine-pitch IC signal/power rows (`--stagger`).
   - Clusters adjacent same-net pads on a footprint, prefers under-package space for multi-pin QFN/SOIC/TSSOP footprints, enforces pad-to-via anti-wicking separation (`>= via_radius + 0.1 mm`), via-to-via pitch, and other-net copper clearance.
2. **Manual, Diff-Pair, and Serpentine Tuning (`route-manual`, `route-tune`)**:
   - `route-manual`: Places octilinear track polylines and layer-transition vias in `(u, v)` with optional `--via-diameter` / `--via-drill` overrides (validated against board minimums), `--batch <file>` JSON/JSONL atomic batch validation & commit, lock flags, or block tags. Supports coupled parallel differential-pair generation from a centerline path, width, and gap.
   - `route-tune`: Inserts or adjusts octilinear trombone/serpentine meanders along an eligible segment of a net to reach a target routed length or reduce `skew_groups` spread below tolerance.
3. **Steerable Multi-Layer Gridless CDT Topological + Continuous Push-and-Shove Router (`route-auto`)**:
   - **Multi-Layer CDT Portal & 3D Via Graph**: Builds exact per-layer CDT meshes aligned to board edges, pads, footprint copper graphics (`net_tie_pad_groups`), solder-mask openings, keepouts, locked copper, and `RoutingCorridor` boundaries, computing exact continuous portal clearances, 2-layer `B.Cu` return-plane preservation zones under ICs & critical traces, diffpair/series-resistor pad-gap guards, and legal 3D via transition sites.
   - **Global Bus Channel Ordering, OSMT Steiner Trees & Rubber-Band Sketch Negotiation**: Schedules critical/clock/max-length nets ahead of wide power and signals, pre-routes fine-pitch permuted buses via a global 2-layer 45-degree fanout + VCG/Left-Edge channel stage, constructs Octilinear Steiner Minimum Trees (snapping multi-terminal T-taps onto real embedded copper and verifying post-commit connectivity), negotiates homotopic portal paths via Topological PathFinder with stagnation early-stop, and tightens paths via Funnel shortest-path rubber-bands.
   - **Continuous Chamfered Octilinear Embedding & Push-and-Shove**: Synthesizes continuous `round4` octilinear copper segments with automatic $45^\circ$ corner chamfering (eliminating $90^\circ$ bends), power width fallback down to netclass `min_width_mm` with open-channel trunk widening, chirality-matched QFN/stacked-resistor/interleaved-USB-C coupled differential pairs (single-layer and multi-layer twin-via), and continuous geometric lateral Push-and-Shove (`shove_depth`) plus `--ripup-unlocked` cross-phase repair.
   - **Actionable Failure Diagnostics**:
     - Runs an obstacle-only topological + geometric reachability check (ignoring negotiable peers) on any unrouted net (skipping proven fixed-infeasible nets early):
       - If unreachable against fixed obstacles alone $\rightarrow$ status `infeasible` (`route-infeasible`), reporting exact disconnected pad groups, narrowest CDT passage `{ layer, location, available_mm, required_mm }`, and nearest blocking components/keepouts/locked nets.
       - If reachable alone but unresolved within `--iters` / `--max-seconds` (or early-stopped on stagnation) $\rightarrow$ status `partial` / `timeout` (`route-timeout`), extracting `{ layer, region: [u0, v0, u1, v1], between: [ref_a, ref_b], competing_nets, requested_tracks, estimated_capacity, crossing_pairs, hint }`.

### 5.4 Pours, Stitching, Cleanup, Silkscreen, and Rendering (`kinection-finish`)

1. **Copper Pours & Island Stitching (`pour`)**:
   - Registers copper pour zones (`GND`, `AGND`, inner planes) from board outline inset or explicit polygons.
   - Evaluates flooded copper connectivity on a clearance-aware grid to detect disconnected pour islands (`pour-island-isolated`), automatically packs stitching vias across overlapping front/back pour areas at a specified pitch, and reports any isolated pads/islands needing return bridges.
2. **Copper Cleanup (`cleanup`)**:
   - Removes dangling unlocked track stubs (degree-1 endpoints not terminating on a pad or zone connection) and redundant zero-length segments.
3. **Silkscreen Layout (`silk`)**:
   - Positions Reference Designator labels near each component courtyard while avoiding bare copper pads, vias, board edges/cutouts, and neighboring labels.
4. **Pure-Rust Multimodal Renderer (`render`)**:
   - Generates clean vector **SVG** and anti-aliased **PNG** images directly in Rust:
     - Board-frame `(u, v)` coordinate grid and axis ticks, `Edge.Cuts` outline/cutouts, shaded keepout zones, component courtyards, pin-1 indicators, pads colored by layer, true-width round-capped tracks, vias, MST ratsnests (filterable by net), and highlighted diagnostic bottleneck boxes.
     - Supports `--zoom u0,v0,u1,v1` so an agent can inspect dense QFN escapes or narrow bus channels at high resolution via MCP `ToolResult::text_and_image`.

---

## 6. CLI and MCP Tool Surface

All subcommands below (excluding `guide`, `explain`, `mcp`) are exposed identically as CLI subcommands (`kinection <cmd> ...`) and MCP tools (`kinection mcp` over stdio). Every visual/mutating tool optionally renders and returns a PNG preview when `--render` (or MCP preview flag) is enabled.

| Command / MCP Tool | Purpose |
| :--- | :--- |
| `init` | Create a new `board.kinection.json` with layer stackup (`2` or `4`), thickness, frame origin, and rule preset (e.g. `jlcpcb-2layer`, `jlcpcb-4layer`). |
| `outline` | Set board outer contour (`--rect w,h` or polygon/arc spec) and internal cutouts/slots in `(u, v)`. |
| `keepout` | Add, update, or remove mechanical/routing keepout zones in `(u, v)`. |
| `sync` | Synchronize components, pads, nets, nearby groups, and rules directly from `kinema ir --json` (and `kinema.toml` / `.kicad_mod` libraries) without KiCad GUI. |
| `place-set` | Place or constrain one or more components (`path=u,v[,rot[,side]]`), or attach `locked` / `slide` / `region` constraints. |
| `place-move` | Shift/rotate/flip an instance or group of instances by delta or to target coordinates respecting constraints. |
| `place-align` | Align or evenly distribute a list of instances along `u` or `v` with specified pitch/rotation. |
| `place-block` | Define, move, rotate, or dissolve a relocatable block (`id`, member paths/prefixes) together with its internal tagged copper, reporting boundary-crossing nets. |
| `place-lock` | Lock or unlock placement for selected instances or relocatable blocks (`block:<id>`). |
| `place-auto` | Run deterministic three-stage macro, Nesterov analytical, and simulated-annealing auto-placement with `--sides <front\|passives-back\|both>`. |
| `estimate` | Compute CDT-portal channel capacity, ratsnest crossings, advisory pin-swap hints, decoupling distances, and courtyard overlaps. |
| `fanout` | Generate SMD pad escape stubs and vias for pour/plane nets (`GND`, `AGND`, etc.) or staggered fine-pitch IC rows. |
| `corridor` | Define or remove named routing corridors (net selectors, layer costs/blocks, regional boxes, via boxes). |
| `route-manual` | Add manual octilinear track polylines, vias (with optional `--via-diameter`/`--via-drill`), coupled differential pairs, or `--batch <file>` atomic batches in `(u, v)`. |
| `route-tune` | Length-match or meander-tune selected nets / skew groups to a target length or max skew. |
| `route-auto` | Run steerable multi-layer gridless CDT topological + continuous geometric Push-and-Shove routing (including single/multi-layer twin-via diffpairs), returning structured bottleneck diagnostics on partial/failed runs. |
| `route-clear` | Remove unlocked copper matching a net selector, provenance tag, or bounding box. |
| `route-lock` / `route-unlock` | Lock or unlock existing copper tracks and vias matching net selectors, provenance tags, or a bounding region without rerouting. |
| `pour` | Add/update copper pour zones, analyze isolated pour islands, and place stitching vias. |
| `cleanup` | Prune dangling unlocked track stubs and redundant vias. |
| `silk` | Auto-place or manually offset component Reference Designator silkscreen labels. |
| `inspect` | Return comprehensive JSON status: placement summary, overlaps, decoupling violations, unrouted nets, routed lengths/skews, and pour islands. |
| `audit` | Run a comprehensive physical and electrical design audit across placement, clearance, connectivity, skew/length budgets, and pours. |
| `render` | Render the full board or a zoomed `(u0, v0, u1, v1)` window to SVG/PNG (returned directly as an MCP image content block). |
| `snapshot` | Save, list, diff/compare, or restore named board state snapshots for non-destructive what-if exploration. |
| `export-kicad` | Deterministically export `board.kicad_pcb` (and optional `.kicad_pro`/`.kicad_dru`) for KiCad viewing, `kinema check --strict`, and manufacturing. |
| `drc` | Export and run headless `kicad-cli pcb drc --refill-zones` (and optional Gerber/drill/CPL export), mapping violations back to `(u, v)` and Kinema paths. |
| `ui` | Launch the embedded pure-Rust HTTP/SSE local web workbench for live board observation and CLI workflow triggering. |
| `guide` / `explain` / `mcp` | `agent-man` embedded documentation browser, diagnostic code explainer, and stdio MCP server. |

---

## 7. Diagnostic Rule Catalog (`kinection explain <CODE>`)

Every diagnostic emitted by Kinection carries a stable kebab-case code backed by a dedicated remediation page in `docs/rules/<CODE>.md`:

- `footprint-not-found`: Footprint library or `.kicad_mod` file could not be resolved via `fp-lib-table` or search paths.
- `instance-not-found`: Referenced Kinema instance path or RefDes does not exist in `BoardState`.
- `net-not-found`: Referenced net name or selector matched zero nets in `BoardState`.
- `anchor-locked`: Attempted to move or auto-place a component whose constraint is `Locked`.
- `edge-slide-violation`: Requested placement falls outside a component's permitted `SlideSegment` or `RegionBox`.
- `courtyard-overlap`: Two same-side component courtyards intersect beyond tolerance.
- `out-of-outline`: Component courtyard, pad, track, or via violates the board outline or internal cutout clearance.
- `keepout-violation`: Physical item intrudes into a keepout zone forbidding its item kind.
- `decouple-distance-exceeded`: Decoupling capacitor pad exceeds `max_distance_mm` from its hub IC supply pad.
- `channel-capacity-deficit`: Pre-route geometric channel cut has fewer estimated track lanes than crossing ratsnest demand.
- `route-infeasible`: Net endpoints are topologically unreachable even without negotiable peer nets (blocked by fixed obstacles, keepouts, or hard corridor masks).
- `route-timeout`: PathFinder negotiation reached iteration limit with unresolved congestion; includes hotspot region, layer, competing nets, and capacity estimate.
- `diffpair-skew-exceeded`: Routed differential pair P/N length difference or coupling gap violates constraints.
- `length-limit-exceeded`: Routed net length (including via barrel thickness) exceeds declared `max_length_mm` or `skew_group` tolerance.
- `pour-island-isolated`: Copper pour zone contains an isolated island or unreached pour pad lacking stitching or return bridging.
- `kicad-drc-violation`: Downstream `kicad-cli pcb drc` reported a physical DRC or unconnected-items error.

---

## 8. Implementation Milestones

1. **Milestone 1 — Workspace, Native Model & KiCad Sync/Export Foundation**:
   - `kinection-model` (`BoardState`, `(u, v)` transforms, geometry primitives, diagnostics, JSON persistence, snapshots) and `kinection-kicad` (`FlatNetlistIR` + `kinema.toml` + `.kicad_mod` loader, UUID sync, deterministic `.kicad_pcb` exporter, `kicad-cli` DRC wrapper).
2. **Milestone 2 — Placement Engine & Pre-Route Capacity Estimator**:
   - `kinection-place` (`place-set`, `place-move`, `place-align`, `place-block` with attached copper transform & boundary-net detection, overlap/keepout/decouple-distance checks, seeded `place-auto`, and `estimate` channel-cut capacity analysis).
3. **Milestone 3 — Steerable Routing Engine, Fanout & Length Tuning**:
   - `kinection-route` (SMD pour & staggered QFN `fanout`, `route-manual` + diffpair, `route-tune` serpentine meanders, multi-layer variable-width gridless CDT topological + continuous geometric Push-and-Shove `route-auto` with regional corridors, single/multi-layer twin-via diffpairs, unlocked rip-up repair, and `infeasible` vs. `timeout` bottleneck JSON diagnostics).
4. **Milestone 4 — Finishing & Pure-Rust Multimodal Renderer**:
   - `kinection-finish` (`pour` island analysis & stitching vias, `cleanup` stub pruning, `silk` collision-free label placement, and pure-Rust SVG + PNG renderer with zoom & bottleneck overlays).
5. **Milestone 5 — CLI, `agent-man` Documentation & Multimodal MCP Verification**:
   - `kinection-cli` unifying all commands & MCP tools, complete `docs/guides` & `docs/rules` blessed via `agent-man`, end-to-end tests reproducing the [kinema#23](https://github.com/toyoshim-i/kinema/issues/23) narrow-channel bus workflow (blocked attempt $\rightarrow$ bottleneck JSON + zoom PNG $\rightarrow$ connector slide $\rightarrow$ clean partial reroute preserving locked copper $\rightarrow$ `kicad-cli pcb drc` pass with 0 violations).
