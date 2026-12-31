use clap::{CommandFactory, FromArgMatches, Parser, Subcommand};
use std::path::PathBuf;
use std::process::ExitCode;

mod commands;
mod doc;

use commands::CommandResult;

const DEFAULT_BOARD_FILE: &str = "board.kinection.json";

#[derive(Parser)]
#[command(
    name = "kinection",
    version,
    about = "Headless, Agent-Native PCB Placement and Routing Engine",
    after_help = "Learn more:\n  Run 'kinection guide' to browse physical layout workflows, coordinates, and routing guides.\n  Run 'kinection explain <CODE>' for diagnostic remediation.\n  Run 'kinection mcp' to launch as an MCP server for AI coding agents.\n  Run 'kinection ui' to launch the live browser PCB viewer and CLI workflow UI."
)]
struct Cli {
    #[command(subcommand)]
    command: Commands,
}

#[derive(Subcommand, Clone, Debug)]
pub enum Commands {
    /// Initialize a new native physical board state file (board.kinection.json)
    Init {
        /// Path to board.kinection.json state file
        #[arg(short, long, default_value = DEFAULT_BOARD_FILE)]
        board: PathBuf,
        /// Project name
        #[arg(long, default_value = "kinection_board")]
        name: String,
        /// Copper layer count (2 or 4)
        #[arg(long, default_value_t = 2)]
        layers: usize,
        /// PCB thickness in millimeters
        #[arg(long, default_value_t = 1.6)]
        thickness: f64,
        /// KiCad sheet origin X coordinate in mm
        #[arg(long, default_value_t = 100.0)]
        origin_x: f64,
        /// KiCad sheet origin Y coordinate in mm
        #[arg(long, default_value_t = 170.0)]
        origin_y: f64,
        /// Design rule preset ('jlcpcb-2layer' or 'jlcpcb-4layer')
        #[arg(long)]
        preset: Option<String>,
        /// Overwrite existing state file if present
        #[arg(long)]
        overwrite: bool,
        /// Emit structured JSON to stdout
        #[arg(long)]
        json: bool,
    },
    /// Configure board outer contour and internal mechanical cutouts in (u, v) millimeters
    Outline {
        #[arg(short, long, default_value = DEFAULT_BOARD_FILE)]
        board: PathBuf,
        /// Import Edge.Cuts gr_line/gr_arc/gr_rect/gr_circle contours directly from a .kicad_pcb file
        #[arg(long)]
        from_kicad: Option<PathBuf>,
        /// Rectangular outer contour 'w,h' or 'u0,v0,u1,v1' in mm
        #[arg(long)]
        rect: Option<String>,
        /// Optional uniform corner fillet radius in mm for --rect
        #[arg(long)]
        radius: Option<f64>,
        /// Optional uniform 45-degree corner chamfer size in mm for --rect
        #[arg(long)]
        chamfer: Option<f64>,
        /// Per-corner override for --rect: '<bl|br|tr|tl|sw|se|ne|nw|all>:<fillet=R|chamfer=D|sharp>' (repeatable)
        #[arg(long)]
        corner: Vec<String>,
        /// Polygonal outer contour 'u0,v0;u1,v1;u2,v2;...' in mm
        #[arg(long)]
        polygon: Option<String>,
        /// Add rectangular internal slot/cutout 'u0,v0,u1,v1'
        #[arg(long)]
        cutout_rect: Vec<String>,
        /// Add circular internal cutout 'u,v,r' in mm (repeatable)
        #[arg(long)]
        cutout_circle: Vec<String>,
        /// Add rounded stadium slot cutout 'u0,v0,u1,v1,width' in mm (repeatable)
        #[arg(long)]
        cutout_slot: Vec<String>,
        /// Add polygonal internal cutout 'u0,v0;u1,v1;...'
        #[arg(long)]
        cutout_poly: Vec<String>,
        /// Clear existing internal cutouts before adding new ones
        #[arg(long)]
        clear_cutouts: bool,
        #[arg(long)]
        json: bool,
    },
    /// Add, update, or remove polygonal keepout zones in (u, v) millimeters
    Keepout {
        #[arg(short, long, default_value = DEFAULT_BOARD_FILE)]
        board: PathBuf,
        /// Name of keepout zone to add or update
        #[arg(long)]
        add: Option<String>,
        /// Name of keepout zone to remove
        #[arg(long)]
        remove: Option<String>,
        /// Rectangular keepout bounds 'u0,v0,u1,v1'
        #[arg(long)]
        rect: Option<String>,
        /// Polygonal keepout bounds 'u0,v0;u1,v1;...'
        #[arg(long)]
        polygon: Option<String>,
        /// Target copper layers (comma-separated, e.g. 'F.Cu,B.Cu' or '*.Cu')
        #[arg(long)]
        layers: Vec<String>,
        /// Forbidden items (comma-separated: footprints,tracks,vias,copperpour,all)
        #[arg(long)]
        forbid: Vec<String>,
        /// Enforce only inside Kinection (router/fanout/pour/placement); omit from KiCad export
        #[arg(long)]
        router_only: bool,
        /// Net names or glob patterns exempt from track/via/pour restrictions (also omits from KiCad export)
        #[arg(long)]
        allow_nets: Vec<String>,
        #[arg(long)]
        json: bool,
    },
    /// Synchronize components, footprints, nets, and rules directly from Kinema IR JSON (without KiCad GUI)
    Sync {
        #[arg(short, long, default_value = DEFAULT_BOARD_FILE)]
        board: PathBuf,
        /// Path to Kinema FlatNetlistIR JSON file (`kinema ir --json > ir.json`)
        #[arg(long)]
        ir: Option<PathBuf>,
        /// Optional fallback KiCad S-expression .net netlist file
        #[arg(long)]
        netlist: Option<PathBuf>,
        /// Optional path to kinema.toml for rules, netclasses, and library paths
        #[arg(long)]
        kinema_toml: Option<PathBuf>,
        /// Explicit path to fp-lib-table
        #[arg(long)]
        fp_lib_table: Option<PathBuf>,
        /// Explicit path to KiCad system footprint directory
        #[arg(long)]
        kicad_footprint_dir: Option<PathBuf>,
        /// Additional footprint search directories (.pretty or parent folders)
        #[arg(short = 'I', long = "search-path")]
        search_paths: Vec<PathBuf>,
        #[arg(long)]
        json: bool,
    },
    /// Set component placements ('path=u,v[,rot[,front|back]]') and/or mechanical constraints (supports wildcards with constraint flags)
    PlaceSet {
        #[arg(short, long, default_value = DEFAULT_BOARD_FILE)]
        board: PathBuf,
        /// Placement assignments 'path=u,v[,rot[,front|back]]' or component patterns ('AUD_*') when setting constraints only
        #[arg(required = true)]
        specs: Vec<String>,
        /// Lock placed component(s) as fixed anchors
        #[arg(long)]
        lock: bool,
        /// Clear constraints to free movement
        #[arg(long)]
        free: bool,
        /// Constrain movement to slide segment 'u0,v0,u1,v1[,rot_deg]'
        #[arg(long)]
        slide: Option<String>,
        /// Constrain movement inside bounding box 'u0,v0,u1,v1'
        #[arg(long)]
        region: Option<String>,
        /// Attach rendered PNG preview in MCP responses
        #[arg(long)]
        render: bool,
        #[arg(long)]
        json: bool,
    },
    /// Move, nudge, rotate, or flip a component while respecting anchor and slide constraints
    PlaceMove {
        #[arg(short, long, default_value = DEFAULT_BOARD_FILE)]
        board: PathBuf,
        /// Component Kinema instance path or RefDes
        target: String,
        /// Target absolute coordinates 'u,v'
        #[arg(long)]
        to: Option<String>,
        /// Relative delta 'du,dv'
        #[arg(long)]
        by: Option<String>,
        /// Target absolute rotation in degrees (or delta degrees when used with --by)
        #[arg(long)]
        rot: Option<f64>,
        /// Flip component between front (F.Cu) and back (B.Cu)
        #[arg(long)]
        flip: bool,
        /// Override lock constraint for this move
        #[arg(long)]
        force: bool,
        #[arg(long)]
        render: bool,
        #[arg(long)]
        json: bool,
    },
    /// Align or evenly distribute a list of components along a line with fixed step pitch
    PlaceAlign {
        #[arg(short, long, default_value = DEFAULT_BOARD_FILE)]
        board: PathBuf,
        /// Component paths, prefixes ('CHR.RN*'), or comma-separated names
        #[arg(required = true)]
        targets: Vec<String>,
        /// Starting coordinates 'u,v' for the first component
        #[arg(long)]
        start: String,
        /// Step increment 'du,dv' per component
        #[arg(long)]
        step: String,
        /// Optional uniform rotation angle in degrees
        #[arg(long)]
        rot: Option<f64>,
        #[arg(long)]
        render: bool,
        #[arg(long)]
        json: bool,
    },
    /// Define, move, rotate, or dissolve a relocatable block together with its internal tagged copper
    PlaceBlock {
        #[arg(short, long, default_value = DEFAULT_BOARD_FILE)]
        board: PathBuf,
        /// Identifier for the relocatable block (e.g. 'mcu_core')
        block_id: String,
        /// Member component patterns to group (e.g. 'MCU.*')
        #[arg(long)]
        define: Vec<String>,
        /// Explicit block anchor 'u,v' when defining
        #[arg(long)]
        anchor: Option<String>,
        /// Capture internal copper tracks/vias inside block envelope under 'block:<id>' tag
        #[arg(long)]
        capture_copper: bool,
        /// New anchor 'u,v' to shift the block and its internal copper to
        #[arg(long)]
        move_to: Option<String>,
        /// Counter-clockwise rotation delta in degrees around block anchor
        #[arg(long, default_value_t = 0.0)]
        rotate_by: f64,
        /// Dissolve the block definition while keeping current placements
        #[arg(long)]
        dissolve: bool,
        #[arg(long)]
        render: bool,
        #[arg(long)]
        json: bool,
    },
    /// Lock or unlock placement for components or relocatable blocks matching patterns
    PlaceLock {
        #[arg(short, long, default_value = DEFAULT_BOARD_FILE)]
        board: PathBuf,
        /// Component or block patterns ('J_SLOT', 'MCU.*', 'block:mcu_core', '*')
        #[arg(required = true)]
        patterns: Vec<String>,
        /// Unlock instead of locking
        #[arg(long)]
        unlock: bool,
        #[arg(long)]
        json: bool,
    },
    /// Run deterministic three-stage macro, analytical, and simulated-annealing auto-placement
    PlaceAuto {
        #[arg(short, long, default_value = DEFAULT_BOARD_FILE)]
        board: PathBuf,
        /// Deterministic PRNG seed for reproducible placement
        #[arg(long, default_value_t = 42)]
        seed: u64,
        /// Only place currently unplaced components
        #[arg(long)]
        only_unplaced: bool,
        /// Optional component patterns to scope auto-placement (default '*')
        #[arg(long)]
        patterns: Vec<String>,
        /// Simulated annealing iteration count
        #[arg(long, default_value_t = 2500)]
        iters: usize,
        /// Extra routing channel margin around multi-pin ICs in mm
        #[arg(long, default_value_t = 0.8)]
        channel_margin: f64,
        /// Component side placement policy ('front', 'passives-back', or 'both')
        #[arg(long, default_value = "front")]
        sides: String,
        /// Optional wall-clock budget in seconds (keeps the best placement found so far)
        #[arg(long)]
        max_seconds: Option<f64>,
        /// Write candidate board to a separate path without overwriting --board
        #[arg(short, long)]
        out: Option<PathBuf>,
        #[arg(long)]
        render: bool,
        #[arg(long)]
        json: bool,
    },
    /// Score candidate placement and estimate geometric routing channel capacities before routing
    Estimate {
        #[arg(short, long, default_value = DEFAULT_BOARD_FILE)]
        board: PathBuf,
        #[arg(long)]
        render: bool,
        #[arg(long)]
        json: bool,
    },
    /// Generate SMD pad escape stubs and through-hole vias for ground/pour nets or fine-pitch IC rows
    Fanout {
        #[arg(short, long, default_value = DEFAULT_BOARD_FILE)]
        board: PathBuf,
        /// Target nets (comma-separated; defaults to Pour nets, or all nets with --stagger)
        #[arg(long)]
        nets: Vec<String>,
        /// Limit fanout to matching component paths or refdes (comma-separated)
        #[arg(long = "component")]
        components: Vec<String>,
        /// Escape stub track width in mm
        #[arg(long, default_value_t = 0.30)]
        stub_width: f64,
        /// Minimum center-to-center spacing between fanout vias in mm
        #[arg(long, default_value_t = 0.85)]
        via_pitch: f64,
        /// Disable inward under-package via preference on multi-pin ICs
        #[arg(long)]
        no_under_body: bool,
        /// Stagger outward vias across rows for fine-pitch QFN/QFP signal and power pins
        #[arg(long)]
        stagger: bool,
        #[arg(long)]
        render: bool,
        #[arg(long)]
        json: bool,
    },
    /// Define or remove named routing corridors steering layer costs, regional lanes, and via boxes
    Corridor {
        #[arg(short, long, default_value = DEFAULT_BOARD_FILE)]
        board: PathBuf,
        /// Corridor rule name
        #[arg(long)]
        name: String,
        /// Remove the named corridor
        #[arg(long)]
        remove: bool,
        /// Net selectors governed by this corridor (e.g. 'G[16..24]', 'CHR[*]')
        #[arg(long)]
        nets: Vec<String>,
        /// Default per-layer step multiplier ('F.Cu=1.0,B.Cu=-1.0'; <0 forbids layer outside regions)
        #[arg(long)]
        layer_cost: Option<String>,
        /// Base via transition cost for matching nets
        #[arg(long, default_value_t = 12.0)]
        via_cost: f64,
        /// Regional layer override 'Layer:u0,v0,u1,v1:cost' (repeatable)
        #[arg(long)]
        region: Vec<String>,
        /// Permitted via bounding box 'u0,v0,u1,v1' (repeatable; restricts vias to listed boxes)
        #[arg(long)]
        via_region: Vec<String>,
        #[arg(long)]
        json: bool,
    },
    /// Add manual octilinear track polylines, vias, or coupled differential pairs in (u, v) mm
    RouteManual {
        #[arg(short, long, default_value = DEFAULT_BOARD_FILE)]
        board: PathBuf,
        /// Single net name to route
        #[arg(long)]
        net: Option<String>,
        /// Differential pair 'POS_NET,NEG_NET' to route along centerline
        #[arg(long)]
        diffpair: Option<String>,
        /// Copper layer name (e.g. 'F.Cu', 'B.Cu')
        #[arg(long, default_value = "F.Cu")]
        layer: String,
        /// Semicolon-separated waypoints 'u0,v0;u1,v1;...' (optional when placing standalone --vias)
        #[arg(long)]
        points: Option<String>,
        /// Optional semicolon-separated via positions 'u0,v0;u1,v1'
        #[arg(long)]
        vias: Option<String>,
        /// Optional track width override in mm
        #[arg(long)]
        width: Option<f64>,
        /// Optional differential-pair edge-to-edge gap in mm
        #[arg(long)]
        gap: Option<f64>,
        /// Optional via outer diameter override in mm (validated against board min_via_diameter_mm)
        #[arg(long)]
        via_diameter: Option<f64>,
        /// Optional via drill diameter override in mm (validated against board min_via_drill_mm)
        #[arg(long)]
        via_drill: Option<f64>,
        /// Optional JSON array or JSONL batch file of manual routes to validate and commit atomically
        #[arg(long)]
        batch: Option<PathBuf>,
        /// Optional relocatable block ID to bind copper provenance to ('block:<id>')
        #[arg(long)]
        block: Option<String>,
        /// Lock created copper against rip-up or route-clear
        #[arg(long)]
        lock: bool,
        /// Commit manual copper even when immediate clearance checks report violations
        #[arg(long)]
        force: bool,
        #[arg(long)]
        render: bool,
        #[arg(long)]
        json: bool,
    },
    /// Length-match or meander-tune routed nets or skew groups using octilinear serpentines
    RouteTune {
        #[arg(short, long, default_value = DEFAULT_BOARD_FILE)]
        board: PathBuf,
        /// Target net patterns (e.g. 'MCU.QSPI_SD*')
        #[arg(long)]
        nets: Vec<String>,
        /// Named skew group from board rules
        #[arg(long)]
        skew_group: Option<String>,
        /// Explicit target length in mm (defaults to longest net in group)
        #[arg(long)]
        target_length: Option<f64>,
        /// Maximum lateral meander amplitude in mm
        #[arg(long, default_value_t = 3.0)]
        max_amplitude: f64,
        /// Meander tooth pitch in mm
        #[arg(long, default_value_t = 0.8)]
        pitch: f64,
        /// Minimum copper gap between opposing meander legs in multiples of track width
        #[arg(long, default_value_t = 3.0)]
        min_gap_factor: f64,
        /// Match every net to the target length exactly instead of stopping within max_skew
        #[arg(long)]
        exact: bool,
        #[arg(long)]
        render: bool,
        #[arg(long)]
        json: bool,
    },
    /// Run steerable multi-layer gridless CDT topological and Push-and-Shove routing with bottleneck diagnostics
    RouteAuto {
        #[arg(short, long, default_value = DEFAULT_BOARD_FILE)]
        board: PathBuf,
        /// Net selectors to route (e.g. 'CHR[*]', 'G[0..15]', or '*' for all non-pour nets)
        #[arg(long)]
        nets: Vec<String>,
        /// Provenance group tag name
        #[arg(long, default_value = "auto")]
        group: String,
        /// Routing phase number
        #[arg(long, default_value_t = 1)]
        phase: u32,
        /// Maximum PathFinder negotiation iterations
        #[arg(long, default_value_t = 40)]
        iters: usize,
        /// Default via transition cost when no corridor specifies one
        #[arg(long, default_value_t = 12.0)]
        via_cost: f64,
        /// Maximum recursive continuous Push-and-Shove cascade depth (0 disables shoving)
        #[arg(long, default_value_t = 6)]
        shove_depth: usize,
        /// Optional wall-clock budget in seconds (commits best conflict-free subset found so far)
        #[arg(long)]
        max_seconds: Option<f64>,
        /// Allow ripping up and repairing conflicting unlocked auto-routed nets from earlier phases
        #[arg(long)]
        ripup_unlocked: bool,
        /// Lock newly routed copper upon completion
        #[arg(long)]
        lock: bool,
        /// Write candidate board to a separate path without overwriting --board
        #[arg(short, long)]
        out: Option<PathBuf>,
        #[arg(long)]
        render: bool,
        #[arg(long)]
        json: bool,
    },
    /// Clear copper tracks and vias matching net selectors, provenance tags, or a bounding region
    RouteClear {
        #[arg(short, long, default_value = DEFAULT_BOARD_FILE)]
        board: PathBuf,
        /// Net selectors to clear (default '*')
        #[arg(long)]
        nets: Vec<String>,
        /// Filter by provenance tag prefix ('auto', 'fanout', 'manual', 'block:mcu')
        #[arg(long)]
        provenance: Option<String>,
        /// Restrict clearing to bounding box 'u0,v0,u1,v1'
        #[arg(long)]
        region: Option<String>,
        /// Also remove locked copper
        #[arg(long)]
        include_locked: bool,
        #[arg(long)]
        json: bool,
    },
    /// Lock copper tracks and vias matching net selectors, provenance tags, or a bounding region
    RouteLock {
        #[arg(short, long, default_value = DEFAULT_BOARD_FILE)]
        board: PathBuf,
        /// Net selectors to lock (default '*')
        #[arg(long)]
        nets: Vec<String>,
        /// Filter by provenance tag prefix ('auto', 'fanout', 'manual', 'block:mcu')
        #[arg(long)]
        provenance: Option<String>,
        /// Restrict locking to bounding box 'u0,v0,u1,v1'
        #[arg(long)]
        region: Option<String>,
        #[arg(long)]
        json: bool,
    },
    /// Unlock copper tracks and vias matching net selectors, provenance tags, or a bounding region
    RouteUnlock {
        #[arg(short, long, default_value = DEFAULT_BOARD_FILE)]
        board: PathBuf,
        /// Net selectors to unlock (default '*')
        #[arg(long)]
        nets: Vec<String>,
        /// Filter by provenance tag prefix ('auto', 'fanout', 'manual', 'block:mcu')
        #[arg(long)]
        provenance: Option<String>,
        /// Restrict unlocking to bounding box 'u0,v0,u1,v1'
        #[arg(long)]
        region: Option<String>,
        #[arg(long)]
        json: bool,
    },
    /// Apply copper pour zones, detect isolated pour islands, and pack stitching vias
    Pour {
        #[arg(short, long, default_value = DEFAULT_BOARD_FILE)]
        board: PathBuf,
        /// Net name for the copper pour
        #[arg(long, default_value = "GND")]
        net: String,
        /// Copper layers to pour (comma-separated, e.g. 'F.Cu,B.Cu')
        #[arg(long)]
        layers: Vec<String>,
        /// Optional custom zone polygon 'u0,v0;u1,v1;...' (defaults to inset board outline)
        #[arg(long)]
        polygon: Option<String>,
        /// Inset distance from board outer outline in mm
        #[arg(long, default_value_t = 0.35)]
        inset: f64,
        /// Zone fill priority
        #[arg(long, default_value_t = 0)]
        priority: u32,
        /// Optional zone clearance override in mm
        #[arg(long)]
        clearance: Option<f64>,
        /// Stitching via grid pitch in mm
        #[arg(long)]
        stitch_pitch: Option<f64>,
        /// Disable automatic stitching via insertion
        #[arg(long)]
        no_stitch: bool,
        /// Per-pad zone connection override 'REF.PAD=solid|thermal|none' (repeatable)
        #[arg(long = "pad-connect")]
        pad_connects: Vec<String>,
        /// Per-net zone connection override 'NET=solid|thermal|none' (repeatable)
        #[arg(long = "net-connect")]
        net_connects: Vec<String>,
        /// Automatically resolve starved thermal pads (none if track/via connected, else solid)
        #[arg(long)]
        fix_starved: bool,
        #[arg(long)]
        render: bool,
        #[arg(long)]
        json: bool,
    },
    /// Prune dangling unlocked track stubs, zero-length segments, and orphan vias
    Cleanup {
        #[arg(short, long, default_value = DEFAULT_BOARD_FILE)]
        board: PathBuf,
        #[arg(long)]
        json: bool,
    },
    /// Automatically place or manually adjust component Reference Designator silkscreen labels
    Silk {
        #[arg(short, long, default_value = DEFAULT_BOARD_FILE)]
        board: PathBuf,
        /// Run collision-free automatic silkscreen placement
        #[arg(long)]
        auto: bool,
        /// Recompute existing silkscreen overrides during --auto
        #[arg(long)]
        overwrite: bool,
        /// Hide labels that remain unresolved after multi-ring --auto placement
        #[arg(long)]
        hide_unresolved: bool,
        /// Set manual offset 'target=du,dv[,rot_deg]'
        #[arg(long)]
        set: Option<String>,
        /// Optional RefDes text height in mm for --set (defaults to 1.0 mm)
        #[arg(long)]
        size: Option<f64>,
        /// Hide Reference Designator silkscreen for component
        #[arg(long)]
        hide: Option<String>,
        #[arg(long)]
        json: bool,
    },
    /// Inspect overall board metrics, placement validation, routed net lengths, and unrouted clusters
    Inspect {
        #[arg(short, long, default_value = DEFAULT_BOARD_FILE)]
        board: PathBuf,
        #[arg(long)]
        json: bool,
    },
    /// Audit GND return-path loops, diffpair reference-plane integrity, active pour islands, and 90-deg bends
    Audit {
        #[arg(short, long, default_value = DEFAULT_BOARD_FILE)]
        board: PathBuf,
        #[arg(long)]
        json: bool,
    },
    /// Render full or zoomed board preview (outline, courtyards, pads, tracks, ratsnest) to PNG/SVG
    Render {
        #[arg(short, long, default_value = DEFAULT_BOARD_FILE)]
        board: PathBuf,
        /// Output image file path (.png or .svg)
        #[arg(short, long)]
        output: Option<PathBuf>,
        /// Additional SVG output file path
        #[arg(long)]
        svg_output: Option<PathBuf>,
        /// Zoom window 'u0,v0,u1,v1' in Board Frame mm
        #[arg(long)]
        zoom: Option<String>,
        /// Raster width in pixels
        #[arg(long, default_value_t = 1200)]
        width: u32,
        /// Raster height in pixels
        #[arg(long, default_value_t = 850)]
        height: u32,
        /// Filter visible copper layers (comma-separated)
        #[arg(long)]
        layers: Vec<String>,
        /// Filter visible nets/ratsnest to matching net patterns
        #[arg(long)]
        only_nets: Vec<String>,
        /// Hide ratsnest lines for specified nets (default 'GND,AGND')
        #[arg(long)]
        hide_ratsnest: Vec<String>,
        /// Hide all unrouted ratsnest lines
        #[arg(long)]
        no_ratsnest: bool,
        /// Hide (u, v) coordinate grid and rulers
        #[arg(long)]
        no_grid: bool,
        /// Horizontally mirror the rendered view (as seen looking at the bottom side)
        #[arg(long)]
        mirror_back: bool,
        /// Highlight region 'u0,v0,u1,v1[:label]' (repeatable)
        #[arg(long)]
        highlight: Vec<String>,
        #[arg(long)]
        json: bool,
    },
    /// Save, list, compare, or restore named board snapshots for non-destructive what-if exploration
    Snapshot {
        #[arg(short, long, default_value = DEFAULT_BOARD_FILE)]
        board: PathBuf,
        /// Save current board state under snapshot name
        #[arg(long)]
        save: Option<String>,
        /// Restore board state from snapshot name
        #[arg(long)]
        restore: Option<String>,
        /// List saved snapshots
        #[arg(long)]
        list: bool,
        /// Compare snapshot ('<base>' vs current, or '<base>..<target>')
        #[arg(long)]
        compare: Option<String>,
        #[arg(long)]
        json: bool,
    },
    /// Deterministically export native board state to KiCad 9/10 .kicad_pcb
    ExportKicad {
        #[arg(short, long, default_value = DEFAULT_BOARD_FILE)]
        board: PathBuf,
        /// Output .kicad_pcb path
        #[arg(short, long, default_value = "board.kicad_pcb")]
        output: PathBuf,
        /// Also export companion .kicad_pro and .kicad_dru rule files
        #[arg(long)]
        write_rules: bool,
        /// Skip automatic KiCad zone refill when kicad-cli is available
        #[arg(long)]
        no_refill_zones: bool,
        #[arg(long)]
        json: bool,
    },
    /// Export .kicad_pcb and run headless kicad-cli DRC (plus optional Gerber/drill/POS export)
    Drc {
        #[arg(short, long, default_value = DEFAULT_BOARD_FILE)]
        board: PathBuf,
        /// Explicit .kicad_pcb output path to check
        #[arg(long)]
        kicad_pcb: Option<PathBuf>,
        /// Skip zone refill before DRC
        #[arg(long)]
        no_refill: bool,
        /// Export Gerbers, Excellon drill, and POS CSV into directory when DRC passes
        #[arg(long)]
        export_fab: Option<PathBuf>,
        #[arg(long)]
        render: bool,
        #[arg(long)]
        json: bool,
    },
    /// View embedded guides, workflows, and topic index
    Guide {
        /// Topic ID or search keyword (e.g. 'workflow', 'placement', 'routing'). Omit for index.
        topic: Option<String>,
        #[arg(long)]
        json: bool,
        #[arg(long)]
        plain: bool,
    },
    /// Explain a diagnostic rule code in detail
    Explain {
        /// Diagnostic rule code (e.g. 'route-timeout', 'channel-capacity-deficit')
        code: String,
        #[arg(long)]
        json: bool,
        #[arg(long)]
        plain: bool,
    },
    /// Start Model Context Protocol (MCP) server over stdio
    Mcp,
    /// Start local web frontend for live PCB observation, inspection, and CLI workflow control
    Ui {
        /// Path to board.kinection.json state file to watch and operate on
        #[arg(short, long, default_value = DEFAULT_BOARD_FILE)]
        board: PathBuf,
        /// Bind address for the local HTTP/SSE server
        #[arg(long, default_value = "127.0.0.1")]
        host: String,
        /// TCP port for the local HTTP/SSE server (use 0 for an ephemeral OS-assigned port)
        #[arg(short, long, default_value_t = 3210)]
        port: u16,
        /// Automatically open the web UI in the default browser on startup
        #[arg(long)]
        open: bool,
    },
}

fn execute_command(
    command: Commands,
    default_mode: Option<agent_man::RenderMode>,
) -> (CommandResult, bool) {
    let mcp_mode = default_mode == Some(agent_man::RenderMode::Mcp);
    match command {
        Commands::Init {
            board,
            name,
            layers,
            thickness,
            origin_x,
            origin_y,
            preset,
            overwrite,
            json,
        } => (
            commands::cmd_init(
                &board,
                &name,
                layers,
                thickness,
                origin_x,
                origin_y,
                preset.as_deref(),
                overwrite,
            ),
            json,
        ),
        Commands::Outline {
            board,
            from_kicad,
            rect,
            radius,
            chamfer,
            corner,
            polygon,
            cutout_rect,
            cutout_circle,
            cutout_slot,
            cutout_poly,
            clear_cutouts,
            json,
        } => (
            commands::cmd_outline(
                &board,
                from_kicad.as_deref(),
                rect.as_deref(),
                radius,
                chamfer,
                &corner,
                polygon.as_deref(),
                &cutout_rect,
                &cutout_circle,
                &cutout_slot,
                &cutout_poly,
                clear_cutouts,
            ),
            json,
        ),
        Commands::Keepout {
            board,
            add,
            remove,
            rect,
            polygon,
            layers,
            forbid,
            router_only,
            allow_nets,
            json,
        } => (
            commands::cmd_keepout(
                &board,
                add.as_deref(),
                remove.as_deref(),
                rect.as_deref(),
                polygon.as_deref(),
                &layers,
                &forbid,
                router_only,
                &allow_nets,
            ),
            json,
        ),
        Commands::Sync {
            board,
            ir,
            netlist,
            kinema_toml,
            fp_lib_table,
            kicad_footprint_dir,
            search_paths,
            json,
        } => (
            commands::cmd_sync(
                &board,
                ir.as_deref(),
                netlist.as_deref(),
                kinema_toml.as_deref(),
                fp_lib_table,
                kicad_footprint_dir,
                search_paths,
                mcp_mode,
            ),
            json,
        ),
        Commands::PlaceSet {
            board,
            specs,
            lock,
            free,
            slide,
            region,
            render,
            json,
        } => (
            commands::cmd_place_set(
                &board,
                &specs,
                lock,
                free,
                slide.as_deref(),
                region.as_deref(),
                render,
                mcp_mode,
            ),
            json,
        ),
        Commands::PlaceMove {
            board,
            target,
            to,
            by,
            rot,
            flip,
            force,
            render,
            json,
        } => (
            commands::cmd_place_move(
                &board,
                &target,
                to.as_deref(),
                by.as_deref(),
                rot,
                flip,
                force,
                render,
                mcp_mode,
            ),
            json,
        ),
        Commands::PlaceAlign {
            board,
            targets,
            start,
            step,
            rot,
            render,
            json,
        } => (
            commands::cmd_place_align(&board, &targets, &start, &step, rot, render, mcp_mode),
            json,
        ),
        Commands::PlaceBlock {
            board,
            block_id,
            define,
            anchor,
            capture_copper,
            move_to,
            rotate_by,
            dissolve,
            render,
            json,
        } => (
            commands::cmd_place_block(
                &board,
                &block_id,
                &define,
                anchor.as_deref(),
                capture_copper,
                move_to.as_deref(),
                rotate_by,
                dissolve,
                render,
                mcp_mode,
            ),
            json,
        ),
        Commands::PlaceLock {
            board,
            patterns,
            unlock,
            json,
        } => (commands::cmd_place_lock(&board, &patterns, unlock), json),
        Commands::PlaceAuto {
            board,
            seed,
            only_unplaced,
            patterns,
            iters,
            channel_margin,
            sides,
            max_seconds,
            out,
            render,
            json,
        } => (
            commands::cmd_place_auto(
                &board,
                seed,
                only_unplaced,
                &patterns,
                iters,
                channel_margin,
                &sides,
                max_seconds,
                out.as_deref(),
                render,
                mcp_mode,
            ),
            json,
        ),
        Commands::Estimate {
            board,
            render,
            json,
        } => (commands::cmd_estimate(&board, render, mcp_mode), json),
        Commands::Fanout {
            board,
            nets,
            components,
            stub_width,
            via_pitch,
            no_under_body,
            stagger,
            render,
            json,
        } => (
            commands::cmd_fanout(
                &board,
                &nets,
                &components,
                stub_width,
                via_pitch,
                !no_under_body,
                stagger,
                render,
            ),
            json,
        ),
        Commands::Corridor {
            board,
            name,
            remove,
            nets,
            layer_cost,
            via_cost,
            region,
            via_region,
            json,
        } => (
            commands::cmd_corridor(
                &board,
                &name,
                remove,
                &nets,
                layer_cost.as_deref(),
                via_cost,
                &region,
                &via_region,
            ),
            json,
        ),
        Commands::RouteManual {
            board,
            net,
            diffpair,
            layer,
            points,
            vias,
            width,
            gap,
            via_diameter,
            via_drill,
            batch,
            block,
            lock,
            force,
            render,
            json,
        } => (
            commands::cmd_route_manual(
                &board,
                net.as_deref(),
                diffpair.as_deref(),
                &layer,
                points.as_deref(),
                vias.as_deref(),
                width,
                gap,
                via_diameter,
                via_drill,
                batch.as_deref(),
                block.as_deref(),
                lock,
                force,
                render,
                mcp_mode,
            ),
            json,
        ),
        Commands::RouteTune {
            board,
            nets,
            skew_group,
            target_length,
            max_amplitude,
            pitch,
            min_gap_factor,
            exact,
            render,
            json,
        } => (
            commands::cmd_route_tune(
                &board,
                &nets,
                skew_group,
                target_length,
                max_amplitude,
                pitch,
                min_gap_factor,
                exact,
                render,
                mcp_mode,
            ),
            json,
        ),
        Commands::RouteAuto {
            board,
            nets,
            group,
            phase,
            iters,
            via_cost,
            shove_depth,
            max_seconds,
            ripup_unlocked,
            lock,
            out,
            render,
            json,
        } => (
            commands::cmd_route_auto(
                &board,
                &nets,
                &group,
                phase,
                iters,
                via_cost,
                shove_depth,
                max_seconds,
                ripup_unlocked,
                lock,
                out.as_deref(),
                render,
                mcp_mode,
            ),
            json,
        ),
        Commands::RouteClear {
            board,
            nets,
            provenance,
            region,
            include_locked,
            json,
        } => (
            commands::cmd_route_clear(
                &board,
                &nets,
                provenance.as_deref(),
                region.as_deref(),
                include_locked,
            ),
            json,
        ),
        Commands::RouteLock {
            board,
            nets,
            provenance,
            region,
            json,
        } => (
            commands::cmd_route_lock(
                &board,
                &nets,
                provenance.as_deref(),
                region.as_deref(),
                true,
            ),
            json,
        ),
        Commands::RouteUnlock {
            board,
            nets,
            provenance,
            region,
            json,
        } => (
            commands::cmd_route_lock(
                &board,
                &nets,
                provenance.as_deref(),
                region.as_deref(),
                false,
            ),
            json,
        ),
        Commands::Pour {
            board,
            net,
            layers,
            polygon,
            inset,
            priority,
            clearance,
            stitch_pitch,
            no_stitch,
            pad_connects,
            net_connects,
            fix_starved,
            render,
            json,
        } => (
            commands::cmd_pour(
                &board,
                &net,
                &layers,
                polygon.as_deref(),
                inset,
                priority,
                clearance,
                stitch_pitch,
                no_stitch,
                &pad_connects,
                &net_connects,
                fix_starved,
                render,
                mcp_mode,
            ),
            json,
        ),
        Commands::Cleanup { board, json } => (commands::cmd_cleanup(&board), json),
        Commands::Silk {
            board,
            auto,
            overwrite,
            hide_unresolved,
            set,
            size,
            hide,
            json,
        } => (
            commands::cmd_silk(
                &board,
                auto,
                overwrite,
                hide_unresolved,
                set.as_deref(),
                size,
                hide.as_deref(),
            ),
            json,
        ),
        Commands::Inspect { board, json } => (commands::cmd_inspect(&board), json),
        Commands::Audit { board, json } => (commands::cmd_audit(&board), json),
        Commands::Render {
            board,
            output,
            svg_output,
            zoom,
            width,
            height,
            layers,
            only_nets,
            hide_ratsnest,
            no_ratsnest,
            no_grid,
            mirror_back,
            highlight,
            json,
        } => (
            commands::cmd_render(
                &board,
                output.as_deref(),
                svg_output.as_deref(),
                zoom.as_deref(),
                width,
                height,
                &layers,
                &only_nets,
                &hide_ratsnest,
                no_ratsnest,
                no_grid,
                mirror_back,
                &highlight,
                mcp_mode,
            ),
            json,
        ),
        Commands::Snapshot {
            board,
            save,
            restore,
            list,
            compare,
            json,
        } => (
            commands::cmd_snapshot(
                &board,
                save.as_deref(),
                restore.as_deref(),
                list,
                compare.as_deref(),
            ),
            json,
        ),
        Commands::ExportKicad {
            board,
            output,
            write_rules,
            no_refill_zones,
            json,
        } => (
            commands::cmd_export_kicad(&board, &output, write_rules, no_refill_zones),
            json,
        ),
        Commands::Drc {
            board,
            kicad_pcb,
            no_refill,
            export_fab,
            render,
            json,
        } => (
            commands::cmd_drc(
                &board,
                kicad_pcb.as_deref(),
                !no_refill,
                export_fab.as_deref(),
                render,
                mcp_mode,
            ),
            json,
        ),
        Commands::Guide { topic, json, plain } => {
            let doc_engine = doc::build_doc_engine();
            let mode = if json {
                agent_man::RenderMode::Json
            } else if plain || !std::io::IsTerminal::is_terminal(&std::io::stdout()) {
                agent_man::RenderMode::Agent
            } else {
                agent_man::RenderMode::Terminal
            };
            let res = match doc_engine.guide(topic.as_deref(), mode) {
                Ok(content) => CommandResult::text_only(content),
                Err(e) => CommandResult::err(e.to_string()),
            };
            (res, false)
        }
        Commands::Explain { code, json, plain } => {
            let doc_engine = doc::build_doc_engine();
            let mode = if json {
                agent_man::RenderMode::Json
            } else if plain || !std::io::IsTerminal::is_terminal(&std::io::stdout()) {
                agent_man::RenderMode::Agent
            } else {
                agent_man::RenderMode::Terminal
            };
            let res = match doc_engine.explain(&code, mode) {
                Ok(content) => CommandResult::text_only(content),
                Err(e) => CommandResult::err(e.to_string()),
            };
            (res, false)
        }
        Commands::Mcp => unreachable!("Mcp subcommand is handled directly in main"),
        Commands::Ui { .. } => unreachable!("Ui subcommand is handled directly in main"),
    }
}

pub fn build_mcp_engine() -> Result<agent_man::DocEngine, String> {
    let mut engine = doc::build_doc_engine();
    let cmd = Cli::command();

    engine
        .register_clap_tools(cmd, &["guide", "explain", "mcp", "ui"], |_name, matches| {
            let res = match Cli::from_arg_matches(&matches) {
                Ok(cli) => execute_command(cli.command, Some(agent_man::RenderMode::Mcp)).0,
                Err(e) => CommandResult::err(e.to_string()),
            };
            res.to_tool_result().into()
        })
        .map_err(|e| e.to_string())?;

    for tool in &mut engine.tools {
        let see = match tool.name.as_str() {
            "init" | "sync" => Some("workflow"),
            "outline" | "keepout" => Some("coordinates"),
            "place-set" | "place-move" | "place-align" | "place-block" | "place-lock"
            | "place-auto" | "estimate" | "snapshot" => Some("placement"),
            "fanout" | "corridor" | "route-manual" | "route-tune" | "route-auto"
            | "route-clear" | "route-lock" | "route-unlock" => Some("routing"),
            "pour" | "cleanup" | "silk" | "audit" | "export-kicad" | "drc" => Some("finishing"),
            "inspect" | "render" => Some("mcp"),
            _ => None,
        };
        if let Some(page) = see {
            tool.see_page = Some(page.into());
        }
    }

    Ok(engine)
}

fn run_mcp() -> ExitCode {
    let engine = match build_mcp_engine() {
        Ok(e) => e,
        Err(e) => {
            eprintln!("Error registering MCP tools: {e}");
            return ExitCode::from(1);
        }
    };

    if let Err(e) = engine.serve_stdio() {
        eprintln!("Error running MCP server: {e}");
        ExitCode::from(1)
    } else {
        ExitCode::SUCCESS
    }
}

fn run_ui(board: PathBuf, host: String, port: u16, open: bool) -> ExitCode {
    let explain_cb: kinection_ui::ExplainCallback = std::sync::Arc::new(|code: &str| {
        let doc_engine = doc::build_doc_engine();
        doc_engine
            .explain(code, agent_man::RenderMode::Agent)
            .map_err(|e| e.to_string())
    });

    let mut cfg = kinection_ui::UiServerConfig::new(board);
    cfg.host = host;
    cfg.port = port;
    cfg.open_browser = open;
    cfg.explain_fn = Some(explain_cb);

    if let Err(e) = kinection_ui::run_ui_blocking(cfg) {
        eprintln!("Error running Kinection Web UI: {e}");
        ExitCode::from(1)
    } else {
        ExitCode::SUCCESS
    }
}

fn main() -> ExitCode {
    let cli = Cli::parse();

    match cli.command {
        Commands::Mcp => run_mcp(),
        Commands::Ui {
            board,
            host,
            port,
            open,
        } => run_ui(board, host, port, open),
        other => {
            let (result, json_flag) = execute_command(other, None);
            result.print_cli(json_flag);
            result.exit_code()
        }
    }
}

#[cfg(test)]
mod mcp_schema_tests {
    use super::*;

    #[test]
    fn test_mcp_tool_registration_and_doc_cross_references() {
        let engine = build_mcp_engine().expect("MCP engine builds cleanly");
        assert!(engine.tools.len() >= 22);
        let issues = engine.check_tools();
        assert!(
            issues.is_empty(),
            "MCP tool validation issues: {:#?}",
            issues
        );
    }
}
