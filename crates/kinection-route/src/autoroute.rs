use crate::RouteError;
use crate::geom_util::{
    CachedOutline, build_net_clearance_map, circle_hits_keepout, coalesce_collinear_octilinear,
    copper_sets_conflict, dist_point_to_pad, is_track_segment_clean, keepout_forbids_track,
    keepout_forbids_via, octilinearize_polyline,
};
use crate::manual::offset_octilinear_polyline;
use kinection_model::geom::point_to_segment_distance;
use kinection_model::{
    BoardState, Diagnostic, DiffPairConstraint, NetRole, PadKind, Point2D, Provenance, Rect2D,
    RoutingCorridor, TrackSegment, Via, WorldPad, codes, deterministic_uuid, round4,
};
use serde::{Deserialize, Serialize};
use std::cmp::Ordering;
use std::collections::{BTreeSet, BinaryHeap, HashMap};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum RouteStatus {
    Complete,
    Partial,
    Infeasible,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BottleneckInfo {
    pub layer: String,
    pub region: Rect2D,
    pub between: Vec<String>,
    pub competing_nets: Vec<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub blocking_items: Vec<String>,
    pub requested_tracks: usize,
    pub estimated_capacity: usize,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NetRouteSummary {
    pub net: String,
    pub routed: bool,
    pub status: String,
    pub length_mm: f64,
    pub via_count: usize,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AutoRouteConfig {
    pub net_patterns: Vec<String>,
    pub group_name: String,
    pub phase: u32,
    pub grid_res_mm: f64,
    pub max_iters: usize,
    pub window_margin_mm: f64,
    pub bend_45_cost: f64,
    pub bend_90_cost: f64,
    pub default_via_cost: f64,
    pub ripup_unlocked: bool,
    pub lock_routed: bool,
    /// Print lightweight progress lines to stderr.
    #[serde(default)]
    pub progress: bool,
}

impl Default for AutoRouteConfig {
    fn default() -> Self {
        Self {
            net_patterns: vec!["*".into()],
            group_name: "auto".into(),
            phase: 1,
            grid_res_mm: 0.10,
            max_iters: 40,
            window_margin_mm: 10.0,
            bend_45_cost: 0.35,
            bend_90_cost: 1.20,
            default_via_cost: 12.0,
            ripup_unlocked: false,
            lock_routed: false,
            progress: false,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AutoRouteReport {
    pub status: RouteStatus,
    pub routed: Vec<String>,
    pub unrouted: Vec<String>,
    pub infeasible: Vec<String>,
    pub timeout: Vec<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bottleneck: Option<BottleneckInfo>,
    pub net_summaries: Vec<NetRouteSummary>,
    pub iterations_used: usize,
    pub diagnostics: Vec<Diagnostic>,
    /// Multi-pad nets where every reachable terminal cluster was connected but some pads
    /// could not be reached; those pads are listed explicitly.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub partial: Vec<PartialNetInfo>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct UnreachablePad {
    /// `<component path>.<pad number>`
    pub pad: String,
    pub location: Point2D,
    /// Copper / keepout items immediately around the pad that block its escape.
    pub blocked_by: Vec<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PartialNetInfo {
    pub net: String,
    pub routed_clusters: usize,
    pub total_clusters: usize,
    pub unreachable_pads: Vec<UnreachablePad>,
}

const DX: [i32; 8] = [1, 1, 0, -1, -1, -1, 0, 1];
const DY: [i32; 8] = [0, 1, 1, 1, 0, -1, -1, -1];
const SQRT_2: f32 = std::f32::consts::SQRT_2;
const INITIAL_PASS_PRESSURE: f32 = 30.0;

#[derive(Debug, Clone)]
struct GridSpec {
    u0: f64,
    v0: f64,
    res: f64,
    gw: usize,
    gh: usize,
    layers: Vec<String>,
}

impl GridSpec {
    fn from_board(board: &BoardState, res: f64) -> Self {
        let res = res.clamp(0.025, 0.50);
        let mut bbox: Option<Rect2D> = board.outline.bbox();
        for pad in board.world_pads() {
            let pb = pad.bbox();
            bbox = Some(bbox.map_or(pb, |b| b.union(pb)));
        }
        for seg in &board.tracks {
            let sb = Rect2D::new(seg.start.u, seg.start.v, seg.end.u, seg.end.v);
            bbox = Some(bbox.map_or(sb, |b| b.union(sb)));
        }
        for via in &board.vias {
            let vb = Rect2D::new(via.at.u, via.at.v, via.at.u, via.at.v);
            bbox = Some(bbox.map_or(vb, |b| b.union(vb)));
        }
        let bb = bbox
            .unwrap_or_else(|| Rect2D::new(0.0, 0.0, 50.0, 50.0))
            .expand(4.0);
        let gw = (((bb.u1 - bb.u0) / res).ceil() as usize + 1).max(4);
        let gh = (((bb.v1 - bb.v0) / res).ceil() as usize + 1).max(4);
        Self {
            u0: bb.u0,
            v0: bb.v0,
            res,
            gw,
            gh,
            layers: board.stackup.copper_layers.clone(),
        }
    }

    #[inline]
    fn to_grid(&self, pt: Point2D) -> (i32, i32) {
        let ix = ((pt.u - self.u0) / self.res).round() as i32;
        let iy = ((pt.v - self.v0) / self.res).round() as i32;
        (ix, iy)
    }

    #[inline]
    fn grid_to_point(&self, ix: usize, iy: usize) -> Point2D {
        Point2D::new(
            self.u0 + (ix as f64) * self.res,
            self.v0 + (iy as f64) * self.res,
        )
    }

    #[inline]
    fn window_for_bbox(&self, rect: Rect2D, margin: f64) -> (usize, usize, usize, usize) {
        let r = rect.expand(margin);
        let x0 = (((r.u0 - self.u0) / self.res).floor() as isize).clamp(0, self.gw as isize - 1)
            as usize;
        let y0 = (((r.v0 - self.v0) / self.res).floor() as isize).clamp(0, self.gh as isize - 1)
            as usize;
        let x1 = (((r.u1 - self.u0) / self.res).ceil() as isize + 1).clamp(1, self.gw as isize)
            as usize;
        let y1 = (((r.v1 - self.v0) / self.res).ceil() as isize + 1).clamp(1, self.gh as isize)
            as usize;
        (x0, y0, x1.max(x0 + 1), y1.max(y0 + 1))
    }
}

struct ObstacleBucket {
    track_owner: Vec<i32>, // [L * gh * gw]
    via_owner: Vec<i32>,   // [gh * gw]
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
struct BucketKey {
    width_um: u32,
    clr_um: u32,
    via_d_um: u32,
    via_dr_um: u32,
}

#[derive(Debug, Clone)]
struct TerminalSeed {
    layer: usize,
    ix: usize,
    iy: usize,
    exact_anchor: Point2D,
    escape_via_pt: Option<(Point2D, f64)>,
}

#[derive(Debug, Clone)]
struct TerminalCluster {
    seeds: Vec<TerminalSeed>,
    bbox: Rect2D,
}

#[derive(Debug, Clone)]
struct RouteJob {
    net: String,
    nominal_width_mm: f64,
    width_mm: f64,
    clearance_mm: f64,
    via_diam_mm: f64,
    via_drill_mm: f64,
    halo_track_rad_sq_cells: i32,
    halo_track_max_d: i32,
    extra_probe_max_d: i32,
    extra_probe_rad_sq_cells: i32,
    halo_via_rad_sq_cells: i32,
    halo_via_max_d: i32,
    /// Precomputed per-cell base step cost (`< 0.0` = blocked for this job).
    base_cost: Vec<f32>,
    /// Precomputed per-2D-cell via permission for this job.
    via_allowed: Vec<bool>,
    base_via_cost: f32,
    h_min: f32,
    clusters: Vec<TerminalCluster>,
    pads: Vec<WorldPad>,
}

#[derive(Debug, Clone, Default)]
struct RoutedSolution {
    subpaths: Vec<SubPath>,
    center_track_cells: Vec<usize>,
    center_via_cells: Vec<usize>,
    halo_track_cells: Vec<usize>,
    halo_via_cells: Vec<usize>,
    tracks: Vec<TrackSegment>,
    vias: Vec<Via>,
}

#[derive(Debug, Clone)]
struct SubPath {
    start_anchor: Point2D,
    start_escape: Option<(Point2D, f64)>,
    end_anchor: Point2D,
    end_escape: Option<(Point2D, f64)>,
    nodes: Vec<(usize, usize, usize)>,
}

/// Reusable generation-stamped A* scratch memory (zero allocations across negotiation iterations!).
struct AstarScratch {
    gen_counter: u32,
    seen_gen: Vec<u32>,
    closed_gen: Vec<u32>,
    g_cost: Vec<f32>,
    parent: Vec<u32>,
    start_seed: Vec<u32>,
    best_cell_gen: Vec<u32>,
    best_cell_g: Vec<f32>,
    target_gen: Vec<u32>,
    target_idx: Vec<u32>,
    heap: BinaryHeap<HeapItem>,
}

impl AstarScratch {
    fn new(total_cells: usize) -> Self {
        let total_states = total_cells * 9;
        Self {
            gen_counter: 1,
            seen_gen: vec![0; total_states],
            closed_gen: vec![0; total_states],
            g_cost: vec![0.0; total_states],
            parent: vec![u32::MAX; total_states],
            start_seed: vec![0; total_states],
            best_cell_gen: vec![0; total_cells],
            best_cell_g: vec![0.0; total_cells],
            target_gen: vec![0; total_cells],
            target_idx: vec![0; total_cells],
            heap: BinaryHeap::with_capacity(16384),
        }
    }

    fn next_run(&mut self) -> u32 {
        self.gen_counter = self.gen_counter.wrapping_add(1);
        if self.gen_counter == 0 {
            self.seen_gen.fill(0);
            self.closed_gen.fill(0);
            self.best_cell_gen.fill(0);
            self.target_gen.fill(0);
            self.gen_counter = 1;
        }
        self.heap.clear();
        self.gen_counter
    }
}

#[derive(Copy, Clone, PartialEq)]
struct HeapItem {
    f: f32,
    state: u32,
}

impl Eq for HeapItem {}

impl Ord for HeapItem {
    #[inline]
    fn cmp(&self, other: &Self) -> Ordering {
        other.f.total_cmp(&self.f)
    }
}

impl PartialOrd for HeapItem {
    #[inline]
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

pub fn auto_route(
    board: &mut BoardState,
    cfg: &AutoRouteConfig,
) -> Result<AutoRouteReport, RouteError> {
    let explicit_non_wildcard = !(cfg.net_patterns.len() == 1 && cfg.net_patterns[0].trim() == "*");
    let selected = if !explicit_non_wildcard {
        board
            .nets
            .iter()
            .filter(|n| {
                n.role != NetRole::Pour
                    && (n.pads.len() >= 2 || board.net_connectivity(&n.name).total_pads >= 2)
            })
            .map(|n| n.name.clone())
            .collect::<Vec<_>>()
    } else {
        let matched = board.select_nets(&cfg.net_patterns);
        if matched.is_empty() {
            return Err(RouteError::net_not_found(cfg.net_patterns.join(",")));
        }
        matched
            .into_iter()
            .filter(|name| {
                board.find_net(name).is_some_and(|n| {
                    let exact = cfg.net_patterns.iter().any(|p| p.trim() == name);
                    (n.pads.len() >= 2 || board.net_connectivity(&n.name).total_pads >= 2)
                        && (exact || n.role != NetRole::Pour)
                })
            })
            .collect()
    };

    if selected.is_empty() {
        return Ok(AutoRouteReport {
            status: RouteStatus::Complete,
            routed: Vec::new(),
            unrouted: Vec::new(),
            infeasible: Vec::new(),
            timeout: Vec::new(),
            bottleneck: None,
            net_summaries: Vec::new(),
            iterations_used: 0,
            diagnostics: Vec::new(),
            partial: Vec::new(),
        });
    }

    let selected_set: BTreeSet<String> = selected.iter().cloned().collect();
    board
        .tracks
        .retain(|t| !(selected_set.contains(&t.net) && !t.locked && t.provenance.is_auto()));
    board
        .vias
        .retain(|v| !(selected_set.contains(&v.net) && !v.locked && v.provenance.is_auto()));

    let coupled_dp_nets = route_coupled_diffpairs(board, &selected_set, cfg);

    let mut result = if selected.len() > 1 {
        seeded_sequential_then_negotiate(board, &selected, &coupled_dp_nets, cfg)?
    } else {
        execute_negotiation_pass(board, &selected, cfg, false)?
    };

    if cfg.ripup_unlocked && !result.unrouted.is_empty() {
        let repair_neighbors = find_repair_neighbor_nets(board, &result.unrouted, &selected_set);
        if !repair_neighbors.is_empty() {
            let mut backup_board = board.clone();
            let mut combined = repair_neighbors;
            for n in &selected {
                if !combined.contains(n) {
                    combined.push(n.clone());
                }
            }
            let comb_set: BTreeSet<String> = combined
                .iter()
                .filter(|n| !coupled_dp_nets.contains(*n) || result.unrouted.contains(*n))
                .cloned()
                .collect();
            backup_board
                .tracks
                .retain(|t| !(comb_set.contains(&t.net) && !t.locked && t.provenance.is_auto()));
            backup_board
                .vias
                .retain(|v| !(comb_set.contains(&v.net) && !v.locked && v.provenance.is_auto()));

            let repair_res = execute_negotiation_pass(&mut backup_board, &combined, cfg, true)?;
            if repair_res.unrouted.len() < result.unrouted.len() {
                *board = backup_board;
                result = filter_report_to_selected(board, repair_res, &selected);
            }
        }
    }

    Ok(result)
}

/// Multi-net strategy: route each net in selection order against the copper already committed
/// (clean, parallel lanes like hand-driven sequential routing), then run a joint PathFinder
/// negotiation only for nets that remain unrouted together with the nearby nets from this run
/// that block them, keeping whichever copper connects more nets.
fn seeded_sequential_then_negotiate(
    board: &mut BoardState,
    selected: &[String],
    coupled_dp_nets: &BTreeSet<String>,
    cfg: &AutoRouteConfig,
) -> Result<AutoRouteReport, RouteError> {
    let seq_cfg = AutoRouteConfig {
        max_iters: cfg.max_iters.min(6),
        ..cfg.clone()
    };
    let mut merged = AutoRouteReport {
        status: RouteStatus::Complete,
        routed: Vec::new(),
        unrouted: Vec::new(),
        infeasible: Vec::new(),
        timeout: Vec::new(),
        bottleneck: None,
        net_summaries: Vec::new(),
        iterations_used: 0,
        diagnostics: Vec::new(),
        partial: Vec::new(),
    };
    for (i, net) in selected.iter().enumerate() {
        if cfg.progress {
            eprintln!("route-auto: sequential seed {}/{}: {net}", i + 1, selected.len());
        }
        let r = execute_negotiation_pass(board, std::slice::from_ref(net), &seq_cfg, false)?;
        merged.iterations_used = merged.iterations_used.max(r.iterations_used);
        merged.routed.extend(r.routed);
        merged.unrouted.extend(r.unrouted);
        merged.infeasible.extend(r.infeasible);
        merged.timeout.extend(r.timeout);
        merged.diagnostics.extend(r.diagnostics);
        merged.partial.extend(r.partial);
        if merged.bottleneck.is_none() {
            merged.bottleneck = r.bottleneck;
        }
    }
    let seq_unrouted: Vec<String> = selected
        .iter()
        .filter(|n| !board.net_connectivity(n).is_fully_routed())
        .cloned()
        .collect();
    if seq_unrouted.is_empty() {
        return Ok(filter_report_to_selected(board, merged, selected));
    }

    // Joint rip-up-and-reroute: failed nets plus this run's nets whose copper surrounds them.
    let selected_set: BTreeSet<String> = selected.iter().cloned().collect();
    let mut joint: Vec<String> = seq_unrouted.clone();
    for n in find_repair_neighbor_nets(board, &seq_unrouted, &BTreeSet::new()) {
        if selected_set.contains(&n) && !joint.contains(&n) && !coupled_dp_nets.contains(&n) {
            joint.push(n);
        }
    }
    // Keep the caller's ordering.
    joint.sort_by_key(|n| selected.iter().position(|s| s == n).unwrap_or(usize::MAX));
    if cfg.progress {
        eprintln!(
            "route-auto: {} net(s) unrouted after sequential seed; negotiating {} net(s) jointly",
            seq_unrouted.len(),
            joint.len()
        );
    }
    let joint_set: BTreeSet<String> = joint.iter().cloned().collect();
    let mut trial = board.clone();
    trial
        .tracks
        .retain(|t| !(joint_set.contains(&t.net) && !t.locked && t.provenance.is_auto()));
    trial
        .vias
        .retain(|v| !(joint_set.contains(&v.net) && !v.locked && v.provenance.is_auto()));
    let joint_rep = execute_negotiation_pass(&mut trial, &joint, cfg, false)?;
    let trial_unrouted = selected
        .iter()
        .filter(|n| !trial.net_connectivity(n).is_fully_routed())
        .count();

    if trial_unrouted < seq_unrouted.len() {
        *board = trial;
        refine_nets_individually(board, &joint, &seq_cfg)?;
        // Nets outside the joint set keep their sequential outcome.
        merged.routed.retain(|n| !joint_set.contains(n));
        merged.infeasible.retain(|n| !joint_set.contains(n));
        merged.timeout.retain(|n| !joint_set.contains(n));
        merged.partial.retain(|p| !joint_set.contains(&p.net));
        merged
            .diagnostics
            .retain(|d| !d.nets.iter().any(|n| joint_set.contains(n)));
        merged.routed.extend(joint_rep.routed);
        merged.infeasible.extend(joint_rep.infeasible);
        merged.timeout.extend(joint_rep.timeout);
        merged.partial.extend(joint_rep.partial);
        merged.diagnostics.extend(joint_rep.diagnostics);
        merged.bottleneck = joint_rep.bottleneck.or(merged.bottleneck);
    } else {
        // Keep the sequential copper, but the joint attempt explains the remaining failures
        // better (capacity bottleneck vs. "blocked by the previous net").
        let still: BTreeSet<&String> = seq_unrouted.iter().collect();
        merged.infeasible.retain(|n| !still.contains(n));
        merged.timeout.retain(|n| !still.contains(n));
        merged.partial.retain(|p| !still.contains(&p.net) || joint_rep.partial.is_empty());
        merged
            .diagnostics
            .retain(|d| !d.nets.iter().any(|n| still.contains(n)));
        merged
            .infeasible
            .extend(joint_rep.infeasible.into_iter().filter(|n| still.contains(n)));
        merged
            .timeout
            .extend(joint_rep.timeout.into_iter().filter(|n| still.contains(n)));
        for n in seq_unrouted.iter() {
            if !merged.infeasible.contains(n) && !merged.timeout.contains(n) {
                merged.timeout.push(n.clone());
            }
        }
        merged.diagnostics.extend(joint_rep.diagnostics);
        if joint_rep.bottleneck.is_some() {
            merged.bottleneck = joint_rep.bottleneck;
        }
    }
    merged.iterations_used = merged.iterations_used.max(joint_rep.iterations_used);
    Ok(filter_report_to_selected(board, merged, selected))
}

/// Local rip-up-and-reroute polish: re-route each net alone against everything else and keep
/// the new copper only when it stays connected with fewer vias or a shorter length.
fn refine_nets_individually(
    board: &mut BoardState,
    nets: &[String],
    cfg: &AutoRouteConfig,
) -> Result<(), RouteError> {
    for net in nets {
        let before = board.net_connectivity(net);
        if !before.is_fully_routed() {
            continue;
        }
        let mut trial = board.clone();
        trial
            .tracks
            .retain(|t| !(t.net == *net && !t.locked && t.provenance.is_auto()));
        trial
            .vias
            .retain(|v| !(v.net == *net && !v.locked && v.provenance.is_auto()));
        execute_negotiation_pass(&mut trial, std::slice::from_ref(net), cfg, false)?;
        let after = trial.net_connectivity(net);
        let better = after.is_fully_routed()
            && (after.via_count < before.via_count
                || (after.via_count == before.via_count
                    && after.track_length_mm + 0.05 < before.track_length_mm));
        if better {
            *board = trial;
        }
    }
    Ok(())
}

fn find_repair_neighbor_nets(
    board: &BoardState,
    failed_nets: &[String],
    already_selected: &BTreeSet<String>,
) -> Vec<String> {
    let all_pads = board.world_pads();
    let mut windows: Vec<Rect2D> = Vec::new();
    for net in failed_nets {
        let pts: Vec<Point2D> = all_pads
            .iter()
            .filter(|p| p.net.as_deref() == Some(net.as_str()))
            .map(|p| p.center)
            .collect();
        if let Some(bb) = Rect2D::from_points(&pts) {
            windows.push(bb.expand(5.0));
        }
    }
    let mut neighbors = BTreeSet::new();
    for seg in &board.tracks {
        if !seg.locked
            && seg.provenance.is_auto()
            && !already_selected.contains(&seg.net)
            && windows
                .iter()
                .any(|w| w.intersects_segment(seg.start, seg.end))
        {
            neighbors.insert(seg.net.clone());
            if neighbors.len() >= 14 {
                break;
            }
        }
    }
    neighbors.into_iter().collect()
}

fn filter_report_to_selected(
    board: &BoardState,
    full: AutoRouteReport,
    selected: &[String],
) -> AutoRouteReport {
    let sel: BTreeSet<&str> = selected.iter().map(String::as_str).collect();
    // Routed / unrouted are derived from the board's actual copper connectivity.
    let routed: Vec<String> = selected
        .iter()
        .filter(|n| board.net_connectivity(n).is_fully_routed())
        .cloned()
        .collect();
    let infeasible: Vec<String> = full
        .infeasible
        .into_iter()
        .filter(|n| sel.contains(n.as_str()))
        .collect();
    let timeout: Vec<String> = full
        .timeout
        .into_iter()
        .filter(|n| sel.contains(n.as_str()))
        .collect();
    let unrouted: Vec<String> = selected
        .iter()
        .filter(|n| !routed.contains(n))
        .cloned()
        .collect();
    let infeasible: Vec<String> = infeasible
        .into_iter()
        .filter(|n| unrouted.contains(n))
        .collect();
    let timeout: Vec<String> = timeout
        .into_iter()
        .filter(|n| unrouted.contains(n))
        .collect();
    let mut net_summaries = Vec::with_capacity(selected.len());
    for name in selected {
        let conn = board.net_connectivity(name);
        let is_routed = conn.is_fully_routed();
        let st = if is_routed {
            "routed"
        } else if infeasible.contains(name) {
            "infeasible"
        } else {
            "timeout"
        };
        net_summaries.push(NetRouteSummary {
            net: name.clone(),
            routed: is_routed,
            status: if !is_routed && full.partial.iter().any(|p| &p.net == name) {
                "partial".to_string()
            } else {
                st.to_string()
            },
            length_mm: conn.total_routed_length_mm,
            via_count: conn.via_count,
        });
    }
    let partial: Vec<PartialNetInfo> = full
        .partial
        .into_iter()
        .filter(|p| sel.contains(p.net.as_str()))
        .collect();
    let status = if unrouted.is_empty() {
        RouteStatus::Complete
    } else if !infeasible.is_empty() && routed.is_empty() && timeout.is_empty() && partial.is_empty() {
        RouteStatus::Infeasible
    } else {
        RouteStatus::Partial
    };
    AutoRouteReport {
        status,
        routed,
        unrouted,
        infeasible,
        timeout,
        bottleneck: full.bottleneck,
        net_summaries,
        iterations_used: full.iterations_used,
        diagnostics: full.diagnostics,
        partial,
    }
}

fn execute_negotiation_pass(
    board: &mut BoardState,
    target_nets: &[String],
    cfg: &AutoRouteConfig,
    is_repair: bool,
) -> Result<AutoRouteReport, RouteError> {
    let grid = GridSpec::from_board(board, cfg.grid_res_mm);
    let outline = CachedOutline::from_board_outline(&board.outline);
    let all_pads = board.world_pads();
    let net_clr_map = build_net_clearance_map(board);

    let mut net_id_map: HashMap<String, i32> = HashMap::with_capacity(board.nets.len());
    for (idx, net) in board.nets.iter().enumerate() {
        net_id_map.insert(net.name.clone(), (idx + 1) as i32);
    }
    let mouth_lanes = build_pad_mouth_lanes(board, &all_pads, &net_id_map);

    let mut already_routed = Vec::new();
    let mut jobs: Vec<RouteJob> = Vec::new();
    let mut pre_infeasible: Vec<(String, Vec<String>)> = Vec::new();
    // net -> (routed cluster count, total clusters, unreachable pads)
    let mut partial_jobs: HashMap<String, (usize, usize, Vec<WorldPad>)> = HashMap::new();
    let mut bucket_cache: HashMap<BucketKey, ObstacleBucket> = HashMap::new();

    // Baseline signal half-width & clearance so wide power nets do NOT inflate signal-to-signal pitch!
    let base_signal_w = board
        .rules
        .default_netclass
        .track_width_mm
        .max(board.rules.min_track_width_mm);
    let base_signal_hw = base_signal_w * 0.5;
    let base_min_clr = board.rules.min_clearance_mm;

    let plane_size = grid.gw * grid.gh;
    let total_cells = grid.layers.len() * plane_size;

    for net_name in target_nets {
        let Some(net_def) = board.find_net(net_name) else {
            continue;
        };
        let conn = board.net_connectivity(net_name);
        if conn.is_fully_routed() {
            already_routed.push(net_name.clone());
            continue;
        }
        if conn.placed_pads < 2 || conn.pad_clusters.len() < 2 {
            pre_infeasible.push((
                net_name.clone(),
                vec!["unplaced component pads".to_string()],
            ));
            continue;
        }

        let nominal_width_mm = board.rules.effective_width(net_def);
        let clearance_mm = board.rules.effective_clearance(net_def);
        let (via_diam_mm, via_drill_mm) = board.rules.effective_via(net_def);
        let net_id = *net_id_map.get(net_name).unwrap_or(&0);
        let corr = board.corridor_for_net(net_name);
        let net_pads: Vec<WorldPad> = all_pads
            .iter()
            .filter(|p| p.net.as_deref() == Some(net_name.as_str()))
            .cloned()
            .collect();

        // Try nominal width first (with continuous fine-pitch neckdown escape seeds); if a wide
        // power net still cannot connect across dense fine-pitch decoupling channels, fall back
        // to `base_signal_w` for A* and post-widen open trunk segments up to `nominal_width_mm`.
        let mut candidate_widths = vec![nominal_width_mm];
        if nominal_width_mm > base_signal_w + 1e-4 {
            if nominal_width_mm > 0.45 && 0.40 > base_signal_w + 0.05 {
                candidate_widths.push(0.40);
            }
            candidate_widths.push(base_signal_w);
        }

        type BuiltJobPrecomp = (f64, Vec<TerminalCluster>, Vec<f32>, Vec<bool>, f32, f32);
        let mut built_job: Option<BuiltJobPrecomp> = None;
        // Best partial candidate: (reachable group, precomp) when no width connects every cluster.
        let mut best_partial: Option<(Vec<usize>, BuiltJobPrecomp)> = None;

        for &cand_w in &candidate_widths {
            let key = BucketKey {
                width_um: (cand_w * 1000.0).round() as u32,
                clr_um: (clearance_mm * 1000.0).round() as u32,
                via_d_um: (via_diam_mm * 1000.0).round() as u32,
                via_dr_um: (via_drill_mm * 1000.0).round() as u32,
            };

            bucket_cache.entry(key).or_insert_with(|| {
                build_obstacle_bucket(
                    board,
                    &grid,
                    &outline,
                    &all_pads,
                    &net_clr_map,
                    &net_id_map,
                    cand_w,
                    clearance_mm,
                    via_diam_mm,
                    via_drill_mm,
                )
            });

            let bucket = bucket_cache.get(&key).unwrap();
            let neck_w = base_signal_w.min(cand_w).min(nominal_width_mm);
            let clusters = build_terminal_clusters(
                board,
                &grid,
                &outline,
                &all_pads,
                &net_clr_map,
                bucket,
                net_name,
                net_id,
                clearance_mm,
                neck_w,
                cand_w,
                &conn.pad_clusters,
            );

            let (mut base_cost, mut via_allowed, base_via_cost, h_min) = precompute_job_costs(
                &grid,
                bucket,
                net_id,
                &net_pads,
                corr,
                cfg.default_via_cost,
            );
            apply_pad_mouth_lanes(
                &grid,
                &mouth_lanes,
                net_id,
                via_diam_mm,
                cand_w,
                clearance_mm,
                true,
                &mut base_cost,
                &mut via_allowed,
            );
            // Keep the A* heuristic admissible under the own-lane discount.
            let h_min = if mouth_lanes.is_empty() {
                h_min
            } else {
                (h_min * OWN_LANE_BIAS).max(0.2)
            };

            let mut groups =
                cluster_reachability_groups(&grid, &base_cost, &via_allowed, &clusters);
            let mut largest = groups
                .iter()
                .max_by_key(|g| g.len())
                .cloned()
                .unwrap_or_default();

            // If a tight corridor + expanded neighbor via-collar disconnected a cluster, retry
            // with only the core pad-mouth collar & track steering so reachability never regresses.
            if largest.len() < clusters.len() && !mouth_lanes.is_empty() {
                let (mut fb_cost, mut fb_via, _, _) = precompute_job_costs(
                    &grid,
                    bucket,
                    net_id,
                    &net_pads,
                    corr,
                    cfg.default_via_cost,
                );
                apply_pad_mouth_lanes(
                    &grid,
                    &mouth_lanes,
                    net_id,
                    via_diam_mm,
                    cand_w,
                    clearance_mm,
                    false,
                    &mut fb_cost,
                    &mut fb_via,
                );
                let fb_groups = cluster_reachability_groups(&grid, &fb_cost, &fb_via, &clusters);
                let fb_largest = fb_groups
                    .iter()
                    .max_by_key(|g| g.len())
                    .cloned()
                    .unwrap_or_default();
                if fb_largest.len() > largest.len() {
                    base_cost = fb_cost;
                    via_allowed = fb_via;
                    groups = fb_groups;
                    largest = fb_largest;
                }
            }
            let _ = groups;
            if largest.len() == clusters.len() {
                built_job = Some((
                    cand_w,
                    clusters,
                    base_cost,
                    via_allowed,
                    base_via_cost,
                    h_min,
                ));
                break;
            }
            if largest.len() >= 2
                && best_partial
                    .as_ref()
                    .is_none_or(|(g, _)| largest.len() > g.len())
            {
                best_partial = Some((
                    largest,
                    (cand_w, clusters, base_cost, via_allowed, base_via_cost, h_min),
                ));
            }
        }

        // Partial routing: when some terminal pads are sealed off, still connect every cluster
        // that is mutually reachable and report the isolated pads explicitly.
        if built_job.is_none() {
            if let Some((group, (w, clusters, bc, va, bvc, hm))) = best_partial.take() {
                let in_group: BTreeSet<usize> = group.iter().copied().collect();
                let mut unreachable = Vec::new();
                for (ci, pads) in conn.pad_clusters.iter().enumerate() {
                    if !in_group.contains(&ci) {
                        unreachable.extend(pads.iter().cloned());
                    }
                }
                let total = clusters.len();
                let kept: Vec<TerminalCluster> = clusters
                    .into_iter()
                    .enumerate()
                    .filter(|(ci, _)| in_group.contains(ci))
                    .map(|(_, c)| c)
                    .collect();
                partial_jobs.insert(net_name.clone(), (kept.len(), total, unreachable));
                built_job = Some((w, kept, bc, va, bvc, hm));
            }
        }

        let Some((width_mm, clusters, base_cost, via_allowed, base_via_cost, h_min)) = built_job
        else {
            let blockers = describe_unreachable_net(board, &all_pads, net_name);
            pre_infeasible.push((net_name.clone(), blockers));
            continue;
        };

        // Symmetric halo for signal nets (`width_mm <= base_signal_w`) avoids pitch inflation;
        // wide nets stamp `width_mm` self-halo AND probe `extra_probe_max_d` around their center.
        let own_hw = width_mm * 0.5;
        let halo_track_mm = own_hw + own_hw.max(base_signal_hw) + clearance_mm - 1e-4;
        let halo_track_cells_f = halo_track_mm / grid.res;
        let halo_track_max_d = halo_track_cells_f.floor() as i32;
        let halo_track_rad_sq_cells = (halo_track_cells_f * halo_track_cells_f).floor() as i32;

        let extra_mm = (own_hw - base_signal_hw).max(0.0) + (clearance_mm - base_min_clr).max(0.0);
        let (extra_probe_max_d, extra_probe_rad_sq_cells) = if extra_mm > 1e-4 {
            let ef = extra_mm / grid.res;
            let ed = ef.ceil() as i32;
            (ed, (ef * ef).ceil() as i32)
        } else {
            (0, 0)
        };

        let halo_via_mm = via_diam_mm + clearance_mm - 1e-4;
        let halo_via_cells_f = halo_via_mm / grid.res;
        let halo_via_max_d = halo_via_cells_f.floor() as i32;
        let halo_via_rad_sq_cells = (halo_via_cells_f * halo_via_cells_f).floor() as i32;

        jobs.push(RouteJob {
            net: net_name.clone(),
            nominal_width_mm,
            width_mm,
            clearance_mm,
            via_diam_mm,
            via_drill_mm,
            halo_track_rad_sq_cells,
            halo_track_max_d,
            extra_probe_max_d,
            extra_probe_rad_sq_cells,
            halo_via_rad_sq_cells,
            halo_via_max_d,
            base_cost,
            via_allowed,
            base_via_cost,
            h_min,
            clusters,
            pads: net_pads,
        });
    }

    // Wide nets first; within a width class keep the caller's selection order (bus-index order
    // for `BUS[*]` selectors) so the near-sequential first pass packs lanes side by side.
    jobs.sort_by(|a, b| b.width_mm.total_cmp(&a.width_mm));

    let mut halo_track_count: Vec<u16> = vec![0; total_cells];
    let mut halo_via_count: Vec<u16> = vec![0; plane_size];
    let mut history_track: Vec<f32> = vec![0.0; total_cells];
    let mut history_via: Vec<f32> = vec![0.0; plane_size];
    let mut solutions: Vec<Option<RoutedSolution>> = vec![None; jobs.len()];
    let mut scratch = AstarScratch::new(total_cells);

    let max_iters = cfg.max_iters.max(1);
    let mut iterations_used = 0usize;
    let provenance = Provenance::Auto {
        group: if is_repair {
            format!("{}:repair", cfg.group_name)
        } else {
            cfg.group_name.clone()
        },
        phase: cfg.phase,
    };

    let mut best_snapshot: Option<(usize, f64, Vec<Option<RoutedSolution>>)> = None;
    for iter in 0..max_iters {
        iterations_used = iter + 1;
        // Iteration 0 routes jobs one after another against the halos of already-placed peers
        // with a high penalty, mimicking clean sequential routing; later iterations negotiate
        // only the remaining conflicts with a ramping penalty.
        let pressure = if iter == 0 {
            INITIAL_PASS_PRESSURE
        } else {
            1.8_f32 * (1.30_f32).powi(iter as i32).min(64.0)
        };

        let mut need_reroute = vec![false; jobs.len()];
        if iter == 0 {
            need_reroute.fill(true);
        } else {
            for (ji, sol_opt) in solutions.iter().enumerate() {
                let Some(sol) = sol_opt else {
                    need_reroute[ji] = true;
                    continue;
                };
                // A job's own halo covers its center cells (+1); > 1 means a peer job's halo encroaches!
                if sol
                    .center_track_cells
                    .iter()
                    .any(|&idx| {
                        probe_halo_at(
                            &grid,
                            &halo_track_count,
                            idx,
                            jobs[ji].extra_probe_max_d,
                            jobs[ji].extra_probe_rad_sq_cells,
                        ) > 1
                    })
                    || sol
                        .center_via_cells
                        .iter()
                        .any(|&idx| halo_via_count[idx] > 1)
                {
                    need_reroute[ji] = true;
                }
            }
            // Exact continuous verification
            for i in 0..jobs.len() {
                for j in (i + 1)..jobs.len() {
                    if let (Some(si), Some(sj)) = (&solutions[i], &solutions[j]) {
                        if copper_sets_conflict(
                            board,
                            &si.tracks,
                            &si.vias,
                            jobs[i].clearance_mm,
                            &sj.tracks,
                            &sj.vias,
                            jobs[j].clearance_mm,
                        ) {
                            need_reroute[i] = true;
                            need_reroute[j] = true;
                            bump_continuous_conflict_history(
                                &grid,
                                &si.tracks,
                                &si.vias,
                                &sj.tracks,
                                &sj.vias,
                                &mut history_track,
                                &mut history_via,
                            );
                        }
                    }
                }
            }
        }

        if !need_reroute.iter().any(|&b| b) {
            break;
        }

        let mut any_solution_changed = false;
        for ji in 0..jobs.len() {
            if !need_reroute[ji] {
                continue;
            }
            if let Some(old) = solutions[ji].take() {
                any_solution_changed = true;
                for idx in old.halo_track_cells {
                    halo_track_count[idx] = halo_track_count[idx].saturating_sub(1);
                }
                for idx in old.halo_via_cells {
                    halo_via_count[idx] = halo_via_count[idx].saturating_sub(1);
                }
            }

            let job = &jobs[ji];
            let corr = board.corridor_for_net(&job.net);

            if let Some(mut sol) = route_single_job(
                &grid,
                job,
                corr,
                cfg,
                &mut scratch,
                &halo_track_count,
                &halo_via_count,
                &history_track,
                &history_via,
                pressure,
                false,
            ) {
                any_solution_changed = true;
                materialize_solution_copper(&grid, job, &provenance, cfg.lock_routed, &mut sol);
                for &idx in &sol.halo_track_cells {
                    halo_track_count[idx] = halo_track_count[idx].saturating_add(1);
                }
                for &idx in &sol.halo_via_cells {
                    halo_via_count[idx] = halo_via_count[idx].saturating_add(1);
                }
                solutions[ji] = Some(sol);
            }
        }

        // Bump history cost ONLY on center cells where a job sits inside another job's halo!
        let mut any_conflict = false;
        for (ji, sol_opt) in solutions.iter().enumerate() {
            let Some(sol) = sol_opt else {
                continue;
            };
            let ep_d = jobs[ji].extra_probe_max_d;
            let ep_sq = jobs[ji].extra_probe_rad_sq_cells;
            for &idx in &sol.center_track_cells {
                let hc = probe_halo_at(&grid, &halo_track_count, idx, ep_d, ep_sq);
                if hc > 1 {
                    any_conflict = true;
                    history_track[idx] += 1.4 * ((hc - 1) as f32);
                }
            }
            for &idx in &sol.center_via_cells {
                if halo_via_count[idx] > 1 {
                    any_conflict = true;
                    history_via[idx] += 2.2 * ((halo_via_count[idx] - 1) as f32);
                }
            }
        }

        // Remember the best conflict-free subset seen so far: later negotiation rounds can
        // degrade an excellent near-sequential first pass, and the final commit must never be
        // worse than the best intermediate state.
        {
            let committed = greedy_conflict_free_subset(board, &jobs, &solutions);
            let len: f64 = committed
                .iter()
                .filter_map(|&ji| solutions[ji].as_ref())
                .flat_map(|sol| sol.tracks.iter().map(|t| t.length_mm()))
                .sum();
            let better = best_snapshot.as_ref().is_none_or(|(cnt, blen, _)| {
                committed.len() > *cnt || (committed.len() == *cnt && len + 1e-6 < *blen)
            });
            if better {
                best_snapshot = Some((committed.len(), len, solutions.clone()));
            }
            if cfg.progress && jobs.len() > 1 {
                let conflict_nets = jobs.len().saturating_sub(committed.len());
                let unrouted_now = solutions.iter().filter(|s| s.is_none()).count();
                eprintln!(
                    "route-auto: iter {}/{max_iters}: {conflict_nets} conflict(s), {unrouted_now} unrouted",
                    iter + 1
                );
            }
        }

        if !any_conflict && !any_solution_changed {
            break;
        }

        if !any_conflict && solutions.iter().all(|s| s.is_some()) {
            let mut cont_conflict = false;
            'outer: for i in 0..jobs.len() {
                for j in (i + 1)..jobs.len() {
                    let si = solutions[i].as_ref().unwrap();
                    let sj = solutions[j].as_ref().unwrap();
                    if copper_sets_conflict(
                        board,
                        &si.tracks,
                        &si.vias,
                        jobs[i].clearance_mm,
                        &sj.tracks,
                        &sj.vias,
                        jobs[j].clearance_mm,
                    ) {
                        cont_conflict = true;
                        break 'outer;
                    }
                }
            }
            if !cont_conflict {
                break;
            }
        }
    }

    // Commit maximal conflict-free subset (from the final state or the best snapshot).
    let mut committed_indices = greedy_conflict_free_subset(board, &jobs, &solutions);
    if let Some((cnt, _, snap)) = best_snapshot {
        if cnt > committed_indices.len() {
            solutions = snap;
            committed_indices = greedy_conflict_free_subset(board, &jobs, &solutions);
        }
    }

    let committed_set: BTreeSet<usize> = committed_indices.iter().copied().collect();
    for &ji in &committed_indices {
        if let Some(sol) = &solutions[ji] {
            board.tracks.extend(sol.tracks.clone());
            board.vias.extend(sol.vias.clone());
        }
    }

    // Post-widen trunk segments for any wide power/netclass jobs that used narrower routing width
    widen_committed_power_trunks(board, &outline, &all_pads, &net_clr_map, &jobs, &committed_indices);

    let mut routed = already_routed;
    let mut infeasible = Vec::new();
    let mut timeout = Vec::new();
    let mut diagnostics = Vec::new();
    let mut partial: Vec<PartialNetInfo> = Vec::new();
    for &ji in &committed_indices {
        let net = &jobs[ji].net;
        let Some((routed_clusters, total_clusters, pads)) = partial_jobs.get(net) else {
            routed.push(net.clone());
            continue;
        };
        let unreachable_pads: Vec<UnreachablePad> = pads
            .iter()
            .map(|p| UnreachablePad {
                pad: format!("{}.{}", p.component_path, p.pad_number),
                location: p.center.round4(),
                blocked_by: identify_pad_blockers(board, &all_pads, p, net),
            })
            .collect();
        let listing: Vec<String> = unreachable_pads
            .iter()
            .map(|u| {
                if u.blocked_by.is_empty() {
                    u.pad.clone()
                } else {
                    format!("{} (blocked by {})", u.pad, u.blocked_by.join(", "))
                }
            })
            .collect();
        let pts: Vec<Point2D> = unreachable_pads.iter().map(|u| u.location).collect();
        let mut d = Diagnostic::error(
            codes::ROUTE_INFEASIBLE,
            format!(
                "Net '{net}' partially routed: connected {routed_clusters}/{total_clusters} terminal clusters; unreachable pads: {}",
                listing.join("; ")
            ),
        )
        .with_nets([net.clone()])
        .with_instances(pads.iter().map(|p| p.component_path.clone()));
        if pts.len() == 1 {
            d = d.with_location(pts[0]);
        } else if let Some(r) = Rect2D::from_points(&pts) {
            d = d.with_region(r.expand(0.5));
        }
        diagnostics.push(d);
        infeasible.push(net.clone());
        partial.push(PartialNetInfo {
            net: net.clone(),
            routed_clusters: *routed_clusters,
            total_clusters: *total_clusters,
            unreachable_pads,
        });
    }
    let mut solo_paths_for_timeout: Vec<(usize, RoutedSolution)> = Vec::new();
    let mut first_infeasible_blockers: Vec<String> = Vec::new();
    let mut first_infeasible_region: Option<Rect2D> = None;

    for (net, blockers) in pre_infeasible {
        if first_infeasible_blockers.is_empty() {
            first_infeasible_blockers = blockers.clone();
            let pts: Vec<Point2D> = all_pads
                .iter()
                .filter(|p| p.net.as_deref() == Some(net.as_str()))
                .map(|p| p.center)
                .collect();
            first_infeasible_region = Rect2D::from_points(&pts).map(|r| r.expand(2.0));
        }
        diagnostics.push(
            Diagnostic::error(
                codes::ROUTE_INFEASIBLE,
                format!(
                    "Net '{net}' cannot connect any terminal clusters ({})",
                    if blockers.is_empty() {
                        "blocked by fixed obstacles".to_string()
                    } else {
                        blockers.join("; ")
                    }
                ),
            )
            .with_nets([net.clone()]),
        );
        infeasible.push(net);
    }

    let zero_track = vec![0u16; total_cells];
    let zero_via = vec![0u16; plane_size];
    let zero_ht = vec![0.0f32; total_cells];
    let zero_hv = vec![0.0f32; plane_size];

    for (ji, job) in jobs.iter().enumerate() {
        if committed_set.contains(&ji) {
            continue;
        }
        let corr = board.corridor_for_net(&job.net);

        if let Some(solo) = route_single_job(
            &grid,
            job,
            corr,
            cfg,
            &mut scratch,
            &zero_track,
            &zero_via,
            &zero_ht,
            &zero_hv,
            0.0,
            true,
        ) {
            timeout.push(job.net.clone());
            solo_paths_for_timeout.push((ji, solo));
        } else {
            let blockers = identify_nearby_blockers(board, &all_pads, &job.net);
            if first_infeasible_blockers.is_empty() {
                first_infeasible_blockers = blockers.clone();
                let pts: Vec<Point2D> = job.pads.iter().map(|p| p.center).collect();
                first_infeasible_region = Rect2D::from_points(&pts).map(|r| r.expand(2.0));
            }
            diagnostics.push(
                Diagnostic::error(
                    codes::ROUTE_INFEASIBLE,
                    format!(
                        "Net '{}' is topologically unreachable against fixed obstacles/corridors (blocking items: {})",
                        job.net,
                        if blockers.is_empty() {
                            "keepout/corridor/outline".to_string()
                        } else {
                            blockers.join(", ")
                        }
                    ),
                )
                .with_nets([job.net.clone()]),
            );
            infeasible.push(job.net.clone());
        }
    }

    let bottleneck = if !timeout.is_empty() {
        let bn = build_timeout_bottleneck(
            board,
            &grid,
            &jobs,
            &solutions,
            &committed_indices,
            &solo_paths_for_timeout,
            &history_track,
        );
        diagnostics.push(
            Diagnostic::warning(
                codes::ROUTE_TIMEOUT,
                format!(
                    "Negotiation timed out after {} iterations ({} nets unrouted; bottleneck on {} between [{}]: requested {} tracks vs estimated capacity {})",
                    iterations_used,
                    timeout.len(),
                    bn.layer,
                    bn.between.join(", "),
                    bn.requested_tracks,
                    bn.estimated_capacity
                ),
            )
            .with_layer(bn.layer.clone())
            .with_region(bn.region)
            .with_instances(bn.between.clone())
            .with_nets(timeout.clone())
            .with_details(serde_json::to_value(&bn).unwrap_or(serde_json::Value::Null)),
        );
        Some(bn)
    } else if !infeasible.is_empty() {
        let reg = first_infeasible_region
            .unwrap_or_else(|| Rect2D::new(0.0, 0.0, 10.0, 10.0))
            .round4();
        let between = nearest_components_to_rect(board, reg, 2);
        Some(BottleneckInfo {
            layer: grid.layers[0].clone(),
            region: reg,
            between,
            competing_nets: infeasible.clone(),
            blocking_items: first_infeasible_blockers,
            requested_tracks: infeasible.len(),
            estimated_capacity: 0,
        })
    } else {
        None
    };

    let mut unrouted = Vec::new();
    let mut net_summaries = Vec::with_capacity(target_nets.len());
    for name in target_nets {
        let is_routed = routed.contains(name);
        if !is_routed {
            unrouted.push(name.clone());
        }
        let conn = board.net_connectivity(name);
        let st = if is_routed {
            "routed"
        } else if partial.iter().any(|p| &p.net == name) {
            "partial"
        } else if infeasible.contains(name) {
            "infeasible"
        } else {
            "timeout"
        };
        net_summaries.push(NetRouteSummary {
            net: name.clone(),
            routed: is_routed,
            status: st.to_string(),
            length_mm: conn.total_routed_length_mm,
            via_count: conn.via_count,
        });
    }

    let status = if unrouted.is_empty() {
        RouteStatus::Complete
    } else if !infeasible.is_empty() && routed.is_empty() && timeout.is_empty() && partial.is_empty() {
        RouteStatus::Infeasible
    } else {
        RouteStatus::Partial
    };

    Ok(AutoRouteReport {
        status,
        routed,
        unrouted,
        infeasible,
        timeout,
        bottleneck,
        net_summaries,
        iterations_used,
        diagnostics,
        partial,
    })
}

fn greedy_conflict_free_subset(
    board: &BoardState,
    jobs: &[RouteJob],
    solutions: &[Option<RoutedSolution>],
) -> Vec<usize> {
    let mut committed: Vec<usize> = Vec::new();
    for ji in 0..jobs.len() {
        let Some(cand) = &solutions[ji] else {
            continue;
        };
        let conflicts = committed.iter().any(|&ci| {
            let prev = solutions[ci].as_ref().unwrap();
            copper_sets_conflict(
                board,
                &cand.tracks,
                &cand.vias,
                jobs[ji].clearance_mm,
                &prev.tracks,
                &prev.vias,
                jobs[ci].clearance_mm,
            )
        });
        if !conflicts {
            committed.push(ji);
        }
    }
    committed
}

/// Exit lane in front of a fine-pitch SMD pad (QFN/TSSOP rows at <= 0.65 mm pitch).
struct PadMouthLane {
    net_id: i32,
    center: Point2D,
    /// Unit vector pointing outward along the pad axis (away from the package body).
    axis: (f64, f64),
    /// Lane extent along `axis`, measured from the pad center.
    along: (f64, f64),
    half_width: f64,
    layers: Vec<String>,
}

const FINE_PITCH_ROW_MM: f64 = 0.65;
const PAD_MOUTH_LENGTH_MM: f64 = 1.20;
const FOREIGN_LANE_PENALTY: f32 = 18.0;
const OWN_LANE_BIAS: f32 = 0.85;

/// Builds outward exit lanes for unrouted fine-pitch pads so that early nets neither drop vias
/// across a neighbour's pad mouth nor bend 45 degrees over the neighbour's exit, which permanently
/// sealed adjacent 0.40 mm pins.
fn build_pad_mouth_lanes(
    board: &BoardState,
    all_pads: &[WorldPad],
    net_id_map: &HashMap<String, i32>,
) -> Vec<PadMouthLane> {
    // Only guard multi-pad nets that still need copper routed out of their fine-pitch pads.
    let mut needs_escape_nets: BTreeSet<&str> = BTreeSet::new();
    for net in &board.nets {
        if net.pads.len() >= 2 && !board.net_connectivity(&net.name).is_fully_routed() {
            needs_escape_nets.insert(net.name.as_str());
        }
    }

    let mut lanes = Vec::new();
    for pad in all_pads {
        if pad.kind != PadKind::Smd || pad.copper_layers.is_empty() {
            continue;
        }
        let Some(pad_net) = pad.net.as_deref() else {
            continue;
        };
        if !needs_escape_nets.contains(pad_net) {
            continue;
        }
        let pitch = all_pads
            .iter()
            .filter(|o| {
                o.component_path == pad.component_path
                    && o.pad_number != pad.pad_number
                    && o.kind == PadKind::Smd
                    && o.copper_layers.iter().any(|l| pad.copper_layers.contains(l))
            })
            .map(|o| o.center.dist(pad.center))
            .filter(|d| *d > 1e-3)
            .fold(f64::INFINITY, f64::min);
        if !pitch.is_finite() || pitch > FINE_PITCH_ROW_MM + 1e-6 {
            continue;
        }
        let Some(comp) = board.find_component(&pad.component_path) else {
            continue;
        };
        let Some(pl) = comp.placement else {
            continue;
        };
        let rad = pad.angle_deg.to_radians();
        let (sn, cs) = rad.sin_cos();
        let (mut axis, half_len) = if pad.size_w >= pad.size_h {
            ((cs, sn), pad.size_w * 0.5)
        } else {
            ((-sn, cs), pad.size_h * 0.5)
        };
        let to_pad = (pad.center.u - pl.u, pad.center.v - pl.v);
        if to_pad.0 * axis.0 + to_pad.1 * axis.1 < 0.0 {
            axis = (-axis.0, -axis.1);
        }
        let Some(&net_id) = net_id_map.get(pad_net) else {
            continue;
        };
        lanes.push(PadMouthLane {
            net_id,
            center: pad.center,
            axis,
            along: (half_len, half_len + PAD_MOUTH_LENGTH_MM),
            half_width: pitch * 0.5,
            layers: pad.copper_layers.clone(),
        });
    }
    lanes
}

/// Applies pad-mouth lanes to one job's cost grid: no vias anywhere in a lane (collar) nor within
/// via-exclusion distance of an unrouted neighbour's lane when `expand_neighbor_via_collar` is set,
/// other nets pay a strong penalty to cross a lane, and the owning net is biased to exit straight.
#[allow(clippy::too_many_arguments)]
fn apply_pad_mouth_lanes(
    grid: &GridSpec,
    lanes: &[PadMouthLane],
    net_id: i32,
    via_diam_mm: f64,
    width_mm: f64,
    clearance_mm: f64,
    expand_neighbor_via_collar: bool,
    base_cost: &mut [f32],
    via_allowed: &mut [bool],
) {
    if lanes.is_empty() {
        return;
    }
    let plane = grid.gw * grid.gh;
    let via_excl = via_diam_mm * 0.5 + width_mm * 0.5 + clearance_mm;
    for lane in lanes {
        let is_own = lane.net_id == net_id;
        let collar_pad = if !is_own && expand_neighbor_via_collar {
            via_excl
        } else {
            0.0
        };
        let (au, av) = lane.axis;
        let a0_ext = (lane.along.0 - collar_pad).max(0.0);
        let a1_ext = lane.along.1 + collar_pad;
        let hw_ext = lane.half_width + collar_pad;
        let corners = [
            (a0_ext, -hw_ext),
            (a1_ext, -hw_ext),
            (a1_ext, hw_ext),
            (a0_ext, hw_ext),
        ]
        .map(|(a, l)| Point2D::new(lane.center.u + au * a - av * l, lane.center.v + av * a + au * l));
        let Some(bb) = Rect2D::from_points(&corners) else {
            continue;
        };
        let (x0, y0, x1, y1) = grid.window_for_bbox(bb, 0.0);
        let layer_idx: Vec<usize> = lane
            .layers
            .iter()
            .filter_map(|l| grid.layers.iter().position(|gl| gl == l))
            .collect();
        for iy in y0..y1 {
            for ix in x0..x1 {
                let pt = grid.grid_to_point(ix, iy);
                let du = pt.u - lane.center.u;
                let dv = pt.v - lane.center.v;
                let a = du * au + dv * av;
                let lat = (-du * av + dv * au).abs();
                if a < a0_ext || a > a1_ext || lat > hw_ext {
                    continue;
                }
                let p_idx = iy * grid.gw + ix;
                via_allowed[p_idx] = false;
                if a < lane.along.0 || a > lane.along.1 || lat > lane.half_width {
                    continue;
                }
                for &li in &layer_idx {
                    let g = li * plane + p_idx;
                    if base_cost[g] <= 0.0 {
                        continue;
                    }
                    if is_own {
                        base_cost[g] *= OWN_LANE_BIAS;
                    } else {
                        base_cost[g] *= FOREIGN_LANE_PENALTY;
                    }
                }
            }
        }
    }
}

fn precompute_job_costs(
    grid: &GridSpec,
    bucket: &ObstacleBucket,
    net_id: i32,
    job_pads: &[WorldPad],
    corridor: Option<&RoutingCorridor>,
    default_via_cost: f64,
) -> (Vec<f32>, Vec<bool>, f32, f32) {
    let l_count = grid.layers.len();
    let plane = grid.gw * grid.gh;
    let mut base_cost = vec![-1.0_f32; l_count * plane];
    let mut via_allowed = vec![false; plane];

    for iy in 0..grid.gh {
        for ix in 0..grid.gw {
            let p_idx = iy * grid.gw + ix;
            let v_own = bucket.via_owner[p_idx];
            if v_own == 0 || v_own == net_id {
                let pt = grid.grid_to_point(ix, iy);
                if corridor.is_none_or(|c| c.allows_via_at(pt)) {
                    via_allowed[p_idx] = true;
                }
            }
        }
    }

    for (li, lname) in grid.layers.iter().enumerate() {
        let default_mult = if li == 0 {
            1.0_f32
        } else if li + 1 == l_count {
            1.30_f32
        } else {
            1.15_f32
        };
        let layer_base = corridor
            .and_then(|c| c.layer_costs.get(lname).copied())
            .map(|v| v as f32)
            .unwrap_or(default_mult);
        let has_regions = corridor.is_some_and(|c| !c.regions.is_empty());

        for iy in 0..grid.gh {
            for ix in 0..grid.gw {
                let g_idx = li * plane + iy * grid.gw + ix;
                let own = bucket.track_owner[g_idx];
                if own != 0 && own != net_id {
                    continue;
                }
                if !has_regions && layer_base >= 0.0 {
                    base_cost[g_idx] = layer_base;
                } else if let Some(corr) = corridor {
                    let pt = grid.grid_to_point(ix, iy);
                    let c = corr.cell_cost(lname, pt);
                    if c >= 0.0 {
                        base_cost[g_idx] = c as f32;
                    }
                } else {
                    base_cost[g_idx] = default_mult;
                }
            }
        }

        // Unmask own pads when corridor hard-blocks a layer so the pad can drop an immediate via
        if layer_base < 0.0 {
            for pad in job_pads {
                if !pad.copper_layers.contains(lname) {
                    continue;
                }
                let (x0, y0, x1, y1) = grid.window_for_bbox(pad.bbox(), grid.res);
                for iy in y0..y1 {
                    for ix in x0..x1 {
                        let g_idx = li * plane + iy * grid.gw + ix;
                        let own = bucket.track_owner[g_idx];
                        if (own == 0 || own == net_id)
                            && base_cost[g_idx] < 0.0
                            && pad.touches_point_on_layer(grid.grid_to_point(ix, iy), lname, 0.05)
                        {
                            base_cost[g_idx] = 2.0;
                        }
                    }
                }
            }
        }
    }

    let mut min_pos = 1.0_f32;
    for &c in &base_cost {
        if c > 0.0 && c < min_pos {
            min_pos = c;
        }
    }
    let base_via_cost = corridor.map_or(default_via_cost, |c| c.via_cost) as f32;
    (base_cost, via_allowed, base_via_cost, min_pos.clamp(0.25, 1.0))
}

#[allow(clippy::too_many_arguments)]
fn build_obstacle_bucket(
    board: &BoardState,
    grid: &GridSpec,
    outline: &CachedOutline,
    all_pads: &[WorldPad],
    net_clr_map: &HashMap<String, f64>,
    net_id_map: &HashMap<String, i32>,
    width_mm: f64,
    clearance_mm: f64,
    via_diam_mm: f64,
    via_drill_mm: f64,
) -> ObstacleBucket {
    let l_count = grid.layers.len();
    let plane = grid.gw * grid.gh;
    let mut track_owner = vec![0i32; l_count * plane];
    let mut via_owner = vec![0i32; plane];

    // Keep the diagonal chord sagitta guard tight (<= 0.015 mm on 0.10 mm grid) so parallel
    // 0.20 mm tracks + 0.15 mm clearance keep comfortable margin on 0.40 mm QFN pin pitches.
    let diag_margin = (grid.res * 0.14).min(0.015);
    let half_w = width_mm * 0.5;
    let via_r = via_diam_mm * 0.5;
    let via_drill_r = via_drill_mm * 0.5;
    let edge_clr = board.rules.edge_clearance_mm;

    // 1. Outline & cutouts
    for iy in 0..grid.gh {
        for ix in 0..grid.gw {
            let pt = grid.grid_to_point(ix, iy);
            let p_idx = iy * grid.gw + ix;
            if !outline.circle_inside(pt, via_r, edge_clr) {
                via_owner[p_idx] = -1;
            }
            if !outline.circle_inside(pt, half_w, edge_clr) {
                for li in 0..l_count {
                    track_owner[li * plane + p_idx] = -1;
                }
            }
        }
    }

    // 1b. Keepouts (stamped strictly inside each keepout's bounding box!)
    for kz in &board.keepouts {
        let Some(kb) = Rect2D::from_points(&kz.polygon) else {
            continue;
        };
        let block_via = keepout_forbids_via(kz, &grid.layers);
        let max_r = half_w.max(via_r);
        let (x0, y0, x1, y1) = grid.window_for_bbox(kb, max_r + grid.res);
        for iy in y0..y1 {
            for ix in x0..x1 {
                let pt = grid.grid_to_point(ix, iy);
                let p_idx = iy * grid.gw + ix;
                if block_via && circle_hits_keepout(pt, via_r, &kz.polygon) {
                    via_owner[p_idx] = -1;
                }
                if circle_hits_keepout(pt, half_w, &kz.polygon) {
                    for (li, lname) in grid.layers.iter().enumerate() {
                        if keepout_forbids_track(kz, lname) {
                            track_owner[li * plane + p_idx] = -1;
                        }
                    }
                }
            }
        }
    }

    let stamp = |arr: &mut [i32], idx: usize, val: i32| {
        let cur = arr[idx];
        if cur == 0 {
            arr[idx] = val;
        } else if cur != val {
            arr[idx] = -1;
        }
    };

    // 2. Pads
    for pad in all_pads {
        let owner = pad
            .net
            .as_ref()
            .and_then(|n| net_id_map.get(n).copied())
            .unwrap_or(-1);
        let pad_clr = pad
            .net
            .as_ref()
            .and_then(|n| net_clr_map.get(n).copied())
            .unwrap_or(board.rules.min_clearance_mm);
        let req_clr = clearance_mm.max(pad_clr);
        let track_rad = half_w + req_clr + diag_margin;
        let via_rad = via_r + req_clr + diag_margin;
        let hole_rad = pad.drill_mm.map_or(0.0, |dr| {
            dr * 0.5 + via_drill_r + board.rules.min_hole_to_hole_mm + diag_margin
        });
        let max_rad = track_rad.max(via_rad).max(hole_rad);
        let pb = pad.bbox().expand(max_rad + grid.res);
        let (x0, y0, x1, y1) = grid.window_for_bbox(pb, 0.0);

        let pad_layer_indices: Vec<usize> = pad
            .copper_layers
            .iter()
            .filter_map(|l| grid.layers.iter().position(|gl| gl == l))
            .collect();

        for iy in y0..y1 {
            for ix in x0..x1 {
                let pt = grid.grid_to_point(ix, iy);
                let d_pad = dist_point_to_pad(pt, pad);
                let p_idx = iy * grid.gw + ix;

                if d_pad < via_rad || (hole_rad > 0.0 && pt.dist(pad.center) < hole_rad) {
                    let anti_wick_same_net =
                        owner > 0 && pad.drill_mm.is_none() && d_pad < via_r + 0.05;
                    if anti_wick_same_net {
                        via_owner[p_idx] = -1;
                    } else {
                        stamp(&mut via_owner, p_idx, owner);
                    }
                }

                if d_pad < track_rad {
                    for &li in &pad_layer_indices {
                        stamp(&mut track_owner, li * plane + p_idx, owner);
                    }
                }
                if let Some(dr) = pad.drill_mm {
                    let d_hole = pt.dist(pad.center) - dr * 0.5;
                    if d_hole < track_rad {
                        for li in 0..l_count {
                            stamp(&mut track_owner, li * plane + p_idx, owner);
                        }
                    }
                }
            }
        }
    }

    // 3. Preserved / Fixed Tracks
    for seg in &board.tracks {
        let Some(li) = grid.layers.iter().position(|l| l == &seg.layer) else {
            continue;
        };
        let owner = net_id_map.get(&seg.net).copied().unwrap_or(-1);
        let seg_clr = net_clr_map
            .get(&seg.net)
            .copied()
            .unwrap_or(board.rules.min_clearance_mm);
        let req_clr = clearance_mm.max(seg_clr);
        let track_rad = seg.width_mm * 0.5 + half_w + req_clr + diag_margin;
        let via_rad = seg.width_mm * 0.5 + via_r + req_clr + diag_margin;
        let sb = Rect2D::new(seg.start.u, seg.start.v, seg.end.u, seg.end.v)
            .expand(track_rad.max(via_rad) + grid.res);
        let (x0, y0, x1, y1) = grid.window_for_bbox(sb, 0.0);

        for iy in y0..y1 {
            for ix in x0..x1 {
                let pt = grid.grid_to_point(ix, iy);
                let d = point_to_segment_distance(pt, seg.start, seg.end);
                let p_idx = iy * grid.gw + ix;
                if d < track_rad {
                    stamp(&mut track_owner, li * plane + p_idx, owner);
                }
                if d < via_rad {
                    stamp(&mut via_owner, p_idx, owner);
                }
            }
        }
    }

    // 4. Preserved / Fixed Vias
    for via in &board.vias {
        let owner = net_id_map.get(&via.net).copied().unwrap_or(-1);
        let v_clr = net_clr_map
            .get(&via.net)
            .copied()
            .unwrap_or(board.rules.min_clearance_mm);
        let req_clr = clearance_mm.max(v_clr);
        let track_rad = via.diameter_mm * 0.5 + half_w + req_clr + diag_margin;
        let via_cu_rad = via.diameter_mm * 0.5 + via_r + req_clr + diag_margin;
        let via_hole_rad =
            via.drill_mm * 0.5 + via_drill_r + board.rules.min_hole_to_hole_mm + diag_margin;
        let via_rad = via_cu_rad.max(via_hole_rad);
        let vb = Rect2D::new(via.at.u, via.at.v, via.at.u, via.at.v)
            .expand(track_rad.max(via_rad) + grid.res);
        let (x0, y0, x1, y1) = grid.window_for_bbox(vb, 0.0);

        for iy in y0..y1 {
            for ix in x0..x1 {
                let pt = grid.grid_to_point(ix, iy);
                let d = pt.dist(via.at);
                let p_idx = iy * grid.gw + ix;
                if d < via_rad {
                    stamp(&mut via_owner, p_idx, owner);
                }
                if d < track_rad {
                    for (li, lname) in grid.layers.iter().enumerate() {
                        if board.via_spans_layer(via, lname) {
                            stamp(&mut track_owner, li * plane + p_idx, owner);
                        }
                    }
                }
            }
        }
    }

    ObstacleBucket {
        track_owner,
        via_owner,
    }
}

#[allow(clippy::too_many_arguments)]
fn build_terminal_clusters(
    board: &BoardState,
    grid: &GridSpec,
    outline: &CachedOutline,
    all_pads: &[WorldPad],
    net_clr_map: &HashMap<String, f64>,
    bucket: &ObstacleBucket,
    net_name: &str,
    net_id: i32,
    clearance_mm: f64,
    neck_width_mm: f64,
    track_width_mm: f64,
    pad_clusters: &[Vec<WorldPad>],
) -> Vec<TerminalCluster> {
    let plane = grid.gw * grid.gh;
    let allowed = |li: usize, ix: usize, iy: usize| -> bool {
        let v = bucket.track_owner[li * plane + iy * grid.gw + ix];
        v == 0 || v == net_id
    };

    let net_segs: Vec<&TrackSegment> = board.tracks.iter().filter(|s| s.net == net_name).collect();
    let mut out = Vec::with_capacity(pad_clusters.len());

    for cluster_pads in pad_clusters {
        let mut seeds: Vec<TerminalSeed> = Vec::new();
        let mut seen: BTreeSet<(usize, usize, usize)> = BTreeSet::new();
        let mut pts_for_bbox = Vec::new();

        for pad in cluster_pads {
            pts_for_bbox.push(pad.center);
            let layer_indices: Vec<usize> = pad
                .copper_layers
                .iter()
                .filter_map(|l| grid.layers.iter().position(|gl| gl == l))
                .collect();

            let min_pad_dim = pad.size_w.min(pad.size_h);
            let is_fine_pitch_pad = min_pad_dim <= 0.34;

            let pb = pad.bbox().expand(grid.res);
            let (x0, y0, x1, y1) = grid.window_for_bbox(pb, 0.0);
            // Wide nets (e.g. 1.0 mm Power5V) must not enter a pad at full width when that stub
            // would violate clearance to neighbouring other-net pads (SOT-23 0.95 mm pitch);
            // such pads fall back to necked-down pad-axis escape seeds instead.
            let check_entry_width = track_width_mm > neck_width_mm + 1e-4;
            let wide_entry_clean = |li: usize, gp: Point2D| -> bool {
                !check_entry_width
                    || is_track_segment_clean(
                        board,
                        outline,
                        all_pads,
                        net_clr_map,
                        net_name,
                        clearance_mm,
                        &grid.layers[li],
                        pad.center.round4(),
                        gp,
                        track_width_mm,
                    )
            };
            for &li in &layer_indices {
                let mut best_for_pad: Option<(f64, usize, usize)> = None;
                let mut pad_direct_count = 0usize;
                let mut needs_neckdown = false;
                for iy in y0..y1 {
                    for ix in x0..x1 {
                        if !allowed(li, ix, iy) {
                            continue;
                        }
                        let gp = grid.grid_to_point(ix, iy);
                        // For narrow fine-pitch pads (e.g. 0.40 mm QFN-80 with 0.22 mm width), only
                        // accept direct in-pad grid cells that lie within 0.025 mm of the pad's narrow
                        // centerline; off-grid pads instead use exact continuous axis escape seeds below!
                        if is_fine_pitch_pad && lateral_offset_from_pad_axis(gp, pad) > 0.025 {
                            continue;
                        }
                        let d_pad = dist_point_to_pad(gp, pad);
                        if d_pad <= grid.res * 0.85 {
                            if !wide_entry_clean(li, gp.round4()) {
                                needs_neckdown = true;
                                continue;
                            }
                            if d_pad <= 1e-4 && seen.insert((li, ix, iy)) {
                                seeds.push(TerminalSeed {
                                    layer: li,
                                    ix,
                                    iy,
                                    exact_anchor: pad.center,
                                    escape_via_pt: None,
                                });
                                pad_direct_count += 1;
                            }
                            let dc = gp.dist(pad.center);
                            if best_for_pad.is_none_or(|b| dc < b.0) {
                                best_for_pad = Some((dc, ix, iy));
                            }
                        }
                    }
                }
                if let Some((_, bix, biy)) = best_for_pad {
                    if seen.insert((li, bix, biy)) {
                        seeds.push(TerminalSeed {
                            layer: li,
                            ix: bix,
                            iy: biy,
                            exact_anchor: pad.center,
                            escape_via_pt: None,
                        });
                        pad_direct_count += 1;
                    }
                }

                // If direct grid seeds inside the pad are absent or fine-pitch/wide-trace neckdown
                // is needed, generate exact continuous pad-axis escape seeds out to clean grid cells!
                if pad_direct_count == 0 || is_fine_pitch_pad || needs_neckdown {
                    add_pad_axis_escape_seeds(
                        board,
                        grid,
                        outline,
                        all_pads,
                        net_clr_map,
                        bucket,
                        net_name,
                        net_id,
                        clearance_mm,
                        neck_width_mm,
                        track_width_mm,
                        pad,
                        li,
                        &mut seen,
                        &mut seeds,
                    );
                }
            }

            for seg in &net_segs {
                let Some(li) = grid.layers.iter().position(|l| l == &seg.layer) else {
                    continue;
                };
                if pad.touches_point_on_layer(seg.start, &seg.layer, seg.width_mm + 0.1)
                    || pad.touches_point_on_layer(seg.end, &seg.layer, seg.width_mm + 0.1)
                {
                    for &ep in &[seg.start, seg.end] {
                        pts_for_bbox.push(ep);
                        let (gx, gy) = grid.to_grid(ep);
                        for dy in -1..=1 {
                            for dx in -1..=1 {
                                let nx = gx + dx;
                                let ny = gy + dy;
                                if nx >= 0
                                    && (nx as usize) < grid.gw
                                    && ny >= 0
                                    && (ny as usize) < grid.gh
                                    && allowed(li, nx as usize, ny as usize)
                                    && grid.grid_to_point(nx as usize, ny as usize).dist(ep)
                                        <= grid.res * 0.9
                                    && seen.insert((li, nx as usize, ny as usize))
                                {
                                    seeds.push(TerminalSeed {
                                        layer: li,
                                        ix: nx as usize,
                                        iy: ny as usize,
                                        exact_anchor: ep,
                                        escape_via_pt: None,
                                    });
                                }
                            }
                        }
                    }
                }
            }
        }

        let bbox =
            Rect2D::from_points(&pts_for_bbox).unwrap_or_else(|| Rect2D::new(0.0, 0.0, 1.0, 1.0));
        out.push(TerminalCluster { seeds, bbox });
    }
    out
}

/// Lateral distance from `pt` to the major axis of `pad`.
fn lateral_offset_from_pad_axis(pt: Point2D, pad: &WorldPad) -> f64 {
    let loc = if pad.angle_deg.abs() <= 1e-6 {
        pt
    } else {
        pt.rotate_around(pad.center, -pad.angle_deg)
    };
    if pad.size_w >= pad.size_h {
        (loc.v - pad.center.v).abs()
    } else {
        (loc.u - pad.center.u).abs()
    }
}

#[allow(clippy::too_many_arguments)]
fn add_pad_axis_escape_seeds(
    board: &BoardState,
    grid: &GridSpec,
    outline: &CachedOutline,
    all_pads: &[WorldPad],
    net_clr_map: &HashMap<String, f64>,
    bucket: &ObstacleBucket,
    net_name: &str,
    net_id: i32,
    clearance_mm: f64,
    neck_width_mm: f64,
    track_width_mm: f64,
    pad: &WorldPad,
    li: usize,
    seen: &mut BTreeSet<(usize, usize, usize)>,
    seeds: &mut Vec<TerminalSeed>,
) {
    let plane = grid.gw * grid.gh;
    let allowed = |ix: usize, iy: usize| -> bool {
        let v = bucket.track_owner[li * plane + iy * grid.gw + ix];
        v == 0 || v == net_id
    };
    let layer_name = &grid.layers[li];

    // Candidate neck widths: nominal neck_width_mm first, then board.rules.min_track_width_mm
    let min_rule_w = board.rules.min_track_width_mm;
    let mut try_widths: Vec<f64> = Vec::new();
    // Wide nets first try the widest pad-entry stub that still clears neighbouring pads
    // (bounded by the pad's narrow dimension), stepping down to the signal neck width.
    let widest_entry = track_width_mm.min(pad.size_w.min(pad.size_h));
    if widest_entry > neck_width_mm + 0.05 {
        try_widths.push(round4(widest_entry));
        let mid = round4(0.5 * (widest_entry + neck_width_mm));
        if mid > neck_width_mm + 0.05 {
            try_widths.push(mid);
        }
    }
    try_widths.push(neck_width_mm.max(min_rule_w));
    if min_rule_w + 1e-4 < neck_width_mm.max(min_rule_w) {
        try_widths.push(min_rule_w);
    }

    // Build major-axis directions (and minor-axis fallback for square/round pads)
    let rad = pad.angle_deg.to_radians();
    let (s, c) = rad.sin_cos();
    let (maj_dir, half_len) = if pad.size_w >= pad.size_h {
        ((c, s), pad.size_w * 0.5)
    } else {
        ((-s, c), pad.size_h * 0.5)
    };
    let mut dirs = vec![maj_dir, (-maj_dir.0, -maj_dir.1)];
    if (pad.size_w - pad.size_h).abs() <= 0.15 {
        let min_dir = (-maj_dir.1, maj_dir.0);
        dirs.push(min_dir);
        dirs.push((-min_dir.0, -min_dir.1));
    }

    for &w_esc in &try_widths {
        let mut added_for_width = 0usize;
        for &(du, dv) in &dirs {
            let mut added_for_dir = 0usize;
            for step in 0..8 {
                let dist = half_len + 0.25 + (step as f64) * 0.18;
                let probe_pt = Point2D::new(pad.center.u + du * dist, pad.center.v + dv * dist);
                let (gx, gy) = grid.to_grid(probe_pt);

                for oy in -1..=1 {
                    for ox in -1..=1 {
                        let nx = gx + ox;
                        let ny = gy + oy;
                        if nx < 0 || (nx as usize) >= grid.gw || ny < 0 || (ny as usize) >= grid.gh
                        {
                            continue;
                        }
                        let ux = nx as usize;
                        let uy = ny as usize;
                        if !allowed(ux, uy) || seen.contains(&(li, ux, uy)) {
                            continue;
                        }
                        let gp = grid.grid_to_point(ux, uy).round4();

                        // Construct exact octilinear knee `esc_pt` along the pad's continuous axis
                        // so `pad.center -> esc_pt` exits straight between neighbor pads and
                        // `esc_pt -> gp` makes a clean 45-degree step onto the grid outside the pads!
                        let esc_pt = if du.abs() > 0.99 && dv.abs() < 1e-3 {
                            let lat = (gp.v - pad.center.v).abs();
                            let eu = gp.u - du.signum() * lat;
                            if (eu - pad.center.u) * du.signum() < half_len + 0.08 {
                                continue;
                            }
                            Point2D::new(round4(eu), round4(pad.center.v))
                        } else if dv.abs() > 0.99 && du.abs() < 1e-3 {
                            let lat = (gp.u - pad.center.u).abs();
                            let ev = gp.v - dv.signum() * lat;
                            if (ev - pad.center.v) * dv.signum() < half_len + 0.08 {
                                continue;
                            }
                            Point2D::new(round4(pad.center.u), round4(ev))
                        } else {
                            probe_pt.round4()
                        };

                        let seg1 = octilinearize_polyline(&[pad.center.round4(), esc_pt]);
                        let seg2 = octilinearize_polyline(&[esc_pt, gp]);
                        let clean = seg1
                            .windows(2)
                            .chain(seg2.windows(2))
                            .all(|seg_w| {
                                seg_w[0].dist(seg_w[1]) <= 1e-5
                                    || is_track_segment_clean(
                                        board,
                                        outline,
                                        all_pads,
                                        net_clr_map,
                                        net_name,
                                        clearance_mm,
                                        layer_name,
                                        seg_w[0],
                                        seg_w[1],
                                        w_esc,
                                    )
                            });

                        if clean && seen.insert((li, ux, uy)) {
                            seeds.push(TerminalSeed {
                                layer: li,
                                ix: ux,
                                iy: uy,
                                exact_anchor: pad.center.round4(),
                                escape_via_pt: Some((esc_pt, w_esc)),
                            });
                            added_for_dir += 1;
                            added_for_width += 1;
                            if added_for_dir >= 2 {
                                break;
                            }
                        }
                    }
                    if added_for_dir >= 2 {
                        break;
                    }
                }
                if added_for_dir >= 2 {
                    break;
                }
            }
        }
        if added_for_width > 0 {
            break;
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn route_single_job(
    grid: &GridSpec,
    job: &RouteJob,
    corridor: Option<&RoutingCorridor>,
    cfg: &AutoRouteConfig,
    scratch: &mut AstarScratch,
    halo_track_count: &[u16],
    halo_via_count: &[u16],
    history_track: &[f32],
    history_via: &[f32],
    pressure: f32,
    full_board_only: bool,
) -> Option<RoutedSolution> {
    if job.clusters.len() < 2 {
        return Some(RoutedSolution::default());
    }

    let mut tree_seeds: Vec<TerminalSeed> = job.clusters[0].seeds.clone();
    let mut tree_bbox: Rect2D = job.clusters[0].bbox;
    let mut remaining: Vec<usize> = (1..job.clusters.len()).collect();
    let mut subpaths: Vec<SubPath> = Vec::with_capacity(job.clusters.len() - 1);

    while !remaining.is_empty() {
        let (rem_pos, &target_ci) = remaining
            .iter()
            .enumerate()
            .min_by(|(_, a), (_, b)| {
                tree_bbox
                    .dist_to_rect(job.clusters[**a].bbox)
                    .total_cmp(&tree_bbox.dist_to_rect(job.clusters[**b].bbox))
            })?;

        let target_cluster = &job.clusters[target_ci];
        let mut search_rect = tree_bbox.union(target_cluster.bbox);
        if let Some(corr) = corridor {
            for r in &corr.regions {
                search_rect = search_rect.union(r.rect);
            }
            for vr in &corr.via_regions {
                search_rect = search_rect.union(*vr);
            }
        }

        let sp = if full_board_only {
            astar_connect(
                grid,
                job,
                cfg,
                scratch,
                &tree_seeds,
                &target_cluster.seeds,
                target_cluster.bbox,
                (0, 0, grid.gw, grid.gh),
                halo_track_count,
                halo_via_count,
                history_track,
                history_via,
                pressure,
            )?
        } else {
            let win = grid.window_for_bbox(search_rect, cfg.window_margin_mm);
            astar_connect(
                grid,
                job,
                cfg,
                scratch,
                &tree_seeds,
                &target_cluster.seeds,
                target_cluster.bbox,
                win,
                halo_track_count,
                halo_via_count,
                history_track,
                history_via,
                pressure,
            )
            .or_else(|| {
                if win != (0, 0, grid.gw, grid.gh) {
                    astar_connect(
                        grid,
                        job,
                        cfg,
                        scratch,
                        &tree_seeds,
                        &target_cluster.seeds,
                        target_cluster.bbox,
                        (0, 0, grid.gw, grid.gh),
                        halo_track_count,
                        halo_via_count,
                        history_track,
                        history_via,
                        pressure,
                    )
                } else {
                    None
                }
            })?
        };

        let mut sp = sp;
        prune_redundant_via_pairs(grid, job, &mut sp, halo_track_count, history_track);

        for &(li, ix, iy) in &sp.nodes {
            let pt = grid.grid_to_point(ix, iy);
            tree_bbox = tree_bbox.union(Rect2D::new(pt.u, pt.v, pt.u, pt.v));
            tree_seeds.push(TerminalSeed {
                layer: li,
                ix,
                iy,
                exact_anchor: pt,
                escape_via_pt: None,
            });
        }
        tree_seeds.extend(target_cluster.seeds.iter().cloned());
        tree_bbox = tree_bbox.union(target_cluster.bbox);
        subpaths.push(sp);
        remaining.swap_remove(rem_pos);
    }

    let (center_track_cells, center_via_cells, halo_track_cells, halo_via_cells) =
        compute_stamped_cells(grid, job, &subpaths);

    Some(RoutedSolution {
        subpaths,
        center_track_cells,
        center_via_cells,
        halo_track_cells,
        halo_via_cells,
        tracks: Vec::new(),
        vias: Vec::new(),
    })
}

/// Octilinear grid walk from `(x0, y0)` to `(x1, y1)` (diagonal run first, then straight),
/// excluding the start cell.
fn octilinear_cell_walk(x0: usize, y0: usize, x1: usize, y1: usize) -> Vec<(usize, usize)> {
    let mut out = Vec::new();
    let (mut x, mut y) = (x0 as i64, y0 as i64);
    let (tx, ty) = (x1 as i64, y1 as i64);
    while (x, y) != (tx, ty) {
        let sx = (tx - x).signum();
        let sy = (ty - y).signum();
        x += sx;
        y += sy;
        out.push((x as usize, y as usize));
    }
    out
}

/// Removes `A -> via -> B ... B -> via -> A` detours when a direct octilinear run on layer `A`
/// between the two via sites is free of fixed obstacles and peer halos and costs less than the
/// detour plus both vias (so corridor layer preferences are still honoured).
fn prune_redundant_via_pairs(
    grid: &GridSpec,
    job: &RouteJob,
    sp: &mut SubPath,
    halo_track_count: &[u16],
    history_track: &[f32],
) {
    let plane = grid.gw * grid.gh;
    let cell_cost = |l: usize, ix: usize, iy: usize| -> f32 {
        let idx = l * plane + iy * grid.gw + ix;
        job.base_cost[idx] + history_track[idx]
    };
    let mut changed = true;
    while changed {
        changed = false;
        let nodes = &sp.nodes;
        let via_idx: Vec<usize> = (1..nodes.len())
            .filter(|&k| nodes[k].0 != nodes[k - 1].0)
            .collect();
        for w in via_idx.windows(2) {
            let (k1, k2) = (w[0], w[1]);
            let layer_a = nodes[k1 - 1].0;
            if nodes[k2].0 != layer_a {
                continue;
            }
            let (_, px, py) = nodes[k1 - 1];
            let (_, qx, qy) = nodes[k2];
            // Original detour cost: cells strictly after the first via up to the second via
            // site, plus both via transitions.
            let mut old_cost = 2.0 * job.base_via_cost;
            for k in k1..k2 {
                let (l, ix, iy) = nodes[k];
                let (_, ax, ay) = nodes[k - 1];
                let step = if ax != ix && ay != iy { SQRT_2 } else { 1.0 };
                if (ax, ay) != (ix, iy) {
                    old_cost += step * cell_cost(l, ix, iy);
                }
            }
            let walk = octilinear_cell_walk(px, py, qx, qy);
            let mut ok = true;
            let mut new_cost = 0.0_f32;
            let (mut cx, mut cy) = (px, py);
            for &(nx, ny) in &walk {
                let idx = layer_a * plane + ny * grid.gw + nx;
                if job.base_cost[idx] < 0.0 || halo_track_count[idx] > 0 {
                    ok = false;
                    break;
                }
                if nx != cx && ny != cy {
                    let c1 = layer_a * plane + cy * grid.gw + nx;
                    let c2 = layer_a * plane + ny * grid.gw + cx;
                    if job.base_cost[c1] < 0.0 || job.base_cost[c2] < 0.0 {
                        ok = false;
                        break;
                    }
                    new_cost += SQRT_2 * cell_cost(layer_a, nx, ny);
                } else {
                    new_cost += cell_cost(layer_a, nx, ny);
                }
                cx = nx;
                cy = ny;
            }
            if ok && new_cost + 1e-3 < old_cost {
                let mut replaced: Vec<(usize, usize, usize)> = nodes[..k1].to_vec();
                replaced.extend(walk.iter().map(|&(x, y)| (layer_a, x, y)));
                replaced.extend_from_slice(&nodes[k2 + 1..]);
                sp.nodes = replaced;
                changed = true;
                break;
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn astar_connect(
    grid: &GridSpec,
    job: &RouteJob,
    cfg: &AutoRouteConfig,
    scratch: &mut AstarScratch,
    starts: &[TerminalSeed],
    targets: &[TerminalSeed],
    target_bbox: Rect2D,
    window: (usize, usize, usize, usize),
    halo_track_count: &[u16],
    halo_via_count: &[u16],
    history_track: &[f32],
    history_via: &[f32],
    pressure: f32,
) -> Option<SubPath> {
    let (wx0, wy0, wx1, wy1) = window;
    let l_count = grid.layers.len();
    let gw = grid.gw;
    let plane = gw * grid.gh;
    let run_gen = scratch.next_run();

    let mut any_target = false;
    for (ti, ts) in targets.iter().enumerate() {
        if ts.ix >= wx0 && ts.ix < wx1 && ts.iy >= wy0 && ts.iy < wy1 {
            let g_cell = ts.layer * plane + ts.iy * gw + ts.ix;
            scratch.target_gen[g_cell] = run_gen;
            scratch.target_idx[g_cell] = ti as u32;
            any_target = true;
        }
    }
    if !any_target {
        return None;
    }

    let (tx0, ty0) = grid.to_grid(Point2D::new(target_bbox.u0, target_bbox.v0));
    let (tx1, ty1) = grid.to_grid(Point2D::new(target_bbox.u1, target_bbox.v1));
    let t_min_x = tx0.min(tx1);
    let t_max_x = tx0.max(tx1);
    let t_min_y = ty0.min(ty1);
    let t_max_y = ty0.max(ty1);
    let h_min = job.h_min;

    let heuristic = |ix: usize, iy: usize| -> f32 {
        let x = ix as i32;
        let y = iy as i32;
        let dx = if x < t_min_x {
            (t_min_x - x) as f32
        } else if x > t_max_x {
            (x - t_max_x) as f32
        } else {
            0.0
        };
        let dy = if y < t_min_y {
            (t_min_y - y) as f32
        } else if y > t_max_y {
            (y - t_max_y) as f32
        } else {
            0.0
        };
        let mn = dx.min(dy);
        let mx = dx.max(dy);
        h_min * ((mx - mn) + SQRT_2 * mn)
    };

    for (si, ss) in starts.iter().enumerate() {
        if ss.ix >= wx0 && ss.ix < wx1 && ss.iy >= wy0 && ss.iy < wy1 {
            let g_cell = ss.layer * plane + ss.iy * gw + ss.ix;
            let s = g_cell * 9 + 8;
            if scratch.seen_gen[s] != run_gen {
                scratch.seen_gen[s] = run_gen;
                scratch.g_cost[s] = 0.0;
                scratch.parent[s] = u32::MAX;
                scratch.start_seed[s] = si as u32;
                scratch.best_cell_gen[g_cell] = run_gen;
                scratch.best_cell_g[g_cell] = 0.0;
                scratch.heap.push(HeapItem {
                    f: heuristic(ss.ix, ss.iy),
                    state: s as u32,
                });
            }
        }
    }

    let b45 = cfg.bend_45_cost as f32;
    let b90 = cfg.bend_90_cost as f32;
    let max_turn_slack = b90 + 0.05;
    let base_cost = &job.base_cost;
    let via_allowed = &job.via_allowed;
    let base_via_cost = job.base_via_cost;

    let mut found_state: Option<(usize, usize)> = None;

    while let Some(top) = scratch.heap.pop() {
        let s = top.state as usize;
        if scratch.closed_gen[s] == run_gen {
            continue;
        }
        scratch.closed_gen[s] = run_gen;

        let dir = s % 9;
        let g_cell = s / 9;
        if scratch.target_gen[g_cell] == run_gen {
            found_state = Some((s, scratch.target_idx[g_cell] as usize));
            break;
        }

        let gs = scratch.g_cost[s];
        // Prune dominated arrival directions at the same cell
        if scratch.best_cell_gen[g_cell] == run_gen
            && gs > scratch.best_cell_g[g_cell] + max_turn_slack
        {
            continue;
        }

        let l = g_cell / plane;
        let p_idx = g_cell % plane;
        let iy = p_idx / gw;
        let ix = p_idx % gw;
        let origin_si = scratch.start_seed[s];

        // 1. 8-way planar steps
        for nd in 0..8usize {
            let mut bend = 0.0_f32;
            if dir < 8 {
                let mut diff = nd.abs_diff(dir);
                if diff > 4 {
                    diff = 8 - diff;
                }
                if diff >= 3 {
                    continue;
                }
                if diff == 1 {
                    bend = b45;
                } else if diff == 2 {
                    bend = b90;
                }
            }

            let nx_i = ix as i32 + DX[nd];
            let ny_i = iy as i32 + DY[nd];
            if nx_i < wx0 as i32 || nx_i >= wx1 as i32 || ny_i < wy0 as i32 || ny_i >= wy1 as i32 {
                continue;
            }
            let nx = nx_i as usize;
            let ny = ny_i as usize;
            let n_cell = l * plane + ny * gw + nx;
            let base = base_cost[n_cell];
            if base < 0.0 {
                continue;
            }

            // Diagonal corner-cutting guard
            if (nd & 1) == 1
                && (base_cost[l * plane + iy * gw + nx] < 0.0
                    || base_cost[l * plane + ny * gw + ix] < 0.0)
            {
                continue;
            }

            let hc = probe_halo_at(
                grid,
                halo_track_count,
                n_cell,
                job.extra_probe_max_d,
                job.extra_probe_rad_sq_cells,
            );
            let cm = (base + history_track[n_cell]) * (1.0 + (hc as f32) * pressure);
            let step_len = if (nd & 1) == 1 { SQRT_2 } else { 1.0 };
            let ng = gs + step_len * cm + bend;

            if scratch.best_cell_gen[n_cell] == run_gen {
                if ng > scratch.best_cell_g[n_cell] + max_turn_slack {
                    continue;
                }
                if ng < scratch.best_cell_g[n_cell] {
                    scratch.best_cell_g[n_cell] = ng;
                }
            } else {
                scratch.best_cell_gen[n_cell] = run_gen;
                scratch.best_cell_g[n_cell] = ng;
            }

            let ns = n_cell * 9 + nd;
            if scratch.seen_gen[ns] != run_gen || ng < scratch.g_cost[ns] {
                scratch.seen_gen[ns] = run_gen;
                scratch.g_cost[ns] = ng;
                scratch.parent[ns] = s as u32;
                scratch.start_seed[ns] = origin_si;
                scratch.heap.push(HeapItem {
                    f: ng + heuristic(nx, ny),
                    state: ns as u32,
                });
            }
        }

        // 2. Through-hole via transitions. A state that was itself reached through a via may
        //    not drop another via (no stacked F->B->F hopscotch), and the destination layer's
        //    track history/halo is charged so layer hopping cannot undercut congestion cost.
        let arrived_by_via = dir == 8 && scratch.parent[s] != u32::MAX;
        if via_allowed[p_idx] && !arrived_by_via {
            let v_base =
                (base_via_cost + history_via[p_idx]) * (1.0 + (halo_via_count[p_idx] as f32) * pressure);
            for nl in 0..l_count {
                if nl == l {
                    continue;
                }
                let n_cell = nl * plane + p_idx;
                if base_cost[n_cell] < 0.0 {
                    continue;
                }
                let dest_hc = probe_halo_at(
                    grid,
                    halo_track_count,
                    n_cell,
                    job.extra_probe_max_d,
                    job.extra_probe_rad_sq_cells,
                );
                let ng = gs
                    + v_base
                    + history_track[n_cell] * (1.0 + (dest_hc as f32) * pressure)
                    + (dest_hc as f32) * pressure;
                if scratch.best_cell_gen[n_cell] == run_gen {
                    if ng > scratch.best_cell_g[n_cell] + max_turn_slack {
                        continue;
                    }
                    if ng < scratch.best_cell_g[n_cell] {
                        scratch.best_cell_g[n_cell] = ng;
                    }
                } else {
                    scratch.best_cell_gen[n_cell] = run_gen;
                    scratch.best_cell_g[n_cell] = ng;
                }

                let ns = n_cell * 9 + 8;
                if scratch.seen_gen[ns] != run_gen || ng < scratch.g_cost[ns] {
                    scratch.seen_gen[ns] = run_gen;
                    scratch.g_cost[ns] = ng;
                    scratch.parent[ns] = s as u32;
                    scratch.start_seed[ns] = origin_si;
                    scratch.heap.push(HeapItem {
                        f: ng + heuristic(ix, iy),
                        state: ns as u32,
                    });
                }
            }
        }
    }

    let (end_state, target_i) = found_state?;
    let start_i = scratch.start_seed[end_state] as usize;
    let mut rev_nodes: Vec<(usize, usize, usize)> = Vec::new();
    let mut cur = end_state;
    loop {
        let g_cell = cur / 9;
        let l = g_cell / plane;
        let p_idx = g_cell % plane;
        let iy = p_idx / gw;
        let ix = p_idx % gw;
        if rev_nodes.last() != Some(&(l, ix, iy)) {
            rev_nodes.push((l, ix, iy));
        }
        let p = scratch.parent[cur];
        if p == u32::MAX {
            break;
        }
        cur = p as usize;
    }
    rev_nodes.reverse();

    Some(SubPath {
        start_anchor: starts[start_i].exact_anchor,
        start_escape: starts[start_i].escape_via_pt,
        end_anchor: targets[target_i].exact_anchor,
        end_escape: targets[target_i].escape_via_pt,
        nodes: rev_nodes,
    })
}

#[inline]
fn probe_halo_at(
    grid: &GridSpec,
    halo_track_count: &[u16],
    g_cell: usize,
    extra_max_d: i32,
    extra_rad_sq: i32,
) -> u16 {
    if extra_max_d <= 0 {
        return halo_track_count[g_cell];
    }
    let plane = grid.gw * grid.gh;
    let l = g_cell / plane;
    let p_idx = g_cell % plane;
    let iy = (p_idx / grid.gw) as i32;
    let ix = (p_idx % grid.gw) as i32;
    let mut best = halo_track_count[g_cell];
    for dy in -extra_max_d..=extra_max_d {
        let ny = iy + dy;
        if ny < 0 || ny >= grid.gh as i32 {
            continue;
        }
        for dx in -extra_max_d..=extra_max_d {
            if dx * dx + dy * dy > extra_rad_sq {
                continue;
            }
            let nx = ix + dx;
            if nx >= 0 && nx < grid.gw as i32 {
                let c = halo_track_count[l * plane + (ny as usize) * grid.gw + (nx as usize)];
                if c > best {
                    best = c;
                }
            }
        }
    }
    best
}

fn compute_stamped_cells(
    grid: &GridSpec,
    job: &RouteJob,
    subpaths: &[SubPath],
) -> (Vec<usize>, Vec<usize>, Vec<usize>, Vec<usize>) {
    let plane = grid.gw * grid.gh;
    let mut center_track: Vec<usize> = Vec::new();
    let mut center_via: Vec<usize> = Vec::new();
    let mut halo_track: Vec<usize> = Vec::new();
    let mut halo_via: Vec<usize> = Vec::new();

    let rt_max = job.halo_track_max_d;
    let rt_sq = job.halo_track_rad_sq_cells;
    let rv_max = job.halo_via_max_d;
    let rv_sq = job.halo_via_rad_sq_cells;

    for sp in subpaths {
        if !sp.nodes.is_empty() {
            let start_l = sp.nodes[0].0;
            let first_gp = grid.grid_to_point(sp.nodes[0].1, sp.nodes[0].2);
            if let Some((esc_pt, esc_w)) = sp.start_escape {
                stamp_escape_segment_halo(
                    grid,
                    start_l,
                    sp.start_anchor,
                    esc_pt,
                    first_gp,
                    esc_w,
                    job.clearance_mm,
                    &mut center_track,
                    &mut halo_track,
                );
            }
            let &(end_l, eix, eiy) = sp.nodes.last().unwrap();
            let last_gp = grid.grid_to_point(eix, eiy);
            if let Some((esc_pt, esc_w)) = sp.end_escape {
                stamp_escape_segment_halo(
                    grid,
                    end_l,
                    last_gp,
                    esc_pt,
                    sp.end_anchor,
                    esc_w,
                    job.clearance_mm,
                    &mut center_track,
                    &mut halo_track,
                );
            }
        }
        for (idx, &(l, ix, iy)) in sp.nodes.iter().enumerate() {
            center_track.push(l * plane + iy * grid.gw + ix);

            for dy in -rt_max..=rt_max {
                let ny = iy as i32 + dy;
                if ny < 0 || ny >= grid.gh as i32 {
                    continue;
                }
                for dx in -rt_max..=rt_max {
                    if dx * dx + dy * dy > rt_sq {
                        continue;
                    }
                    let nx = ix as i32 + dx;
                    if nx >= 0 && nx < grid.gw as i32 {
                        halo_track.push(l * plane + (ny as usize) * grid.gw + (nx as usize));
                    }
                }
            }

            if idx > 0 {
                let (pl, px, py) = sp.nodes[idx - 1];
                if pl != l && px == ix && py == iy {
                    let p_center = iy * grid.gw + ix;
                    center_via.push(p_center);
                    for li in 0..grid.layers.len() {
                        center_track.push(li * plane + p_center);
                    }
                    for dy in -rv_max..=rv_max {
                        let ny = iy as i32 + dy;
                        if ny < 0 || ny >= grid.gh as i32 {
                            continue;
                        }
                        for dx in -rv_max..=rv_max {
                            if dx * dx + dy * dy > rv_sq {
                                continue;
                            }
                            let nx = ix as i32 + dx;
                            if nx >= 0 && nx < grid.gw as i32 {
                                let p_i = (ny as usize) * grid.gw + (nx as usize);
                                halo_via.push(p_i);
                                for li in 0..grid.layers.len() {
                                    halo_track.push(li * plane + p_i);
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    center_track.sort_unstable();
    center_track.dedup();
    center_via.sort_unstable();
    center_via.dedup();
    halo_track.sort_unstable();
    halo_track.dedup();
    halo_via.sort_unstable();
    halo_via.dedup();
    (center_track, center_via, halo_track, halo_via)
}

#[allow(clippy::too_many_arguments)]
fn stamp_escape_segment_halo(
    grid: &GridSpec,
    layer: usize,
    p0: Point2D,
    p1: Point2D,
    p2: Point2D,
    esc_w: f64,
    clr_mm: f64,
    center_track: &mut Vec<usize>,
    halo_track: &mut Vec<usize>,
) {
    let plane = grid.gw * grid.gh;
    let halo_mm = esc_w + clr_mm - 1e-4;
    let hf = halo_mm / grid.res;
    let max_d = hf.floor() as i32;
    let rad_sq = (hf * hf).floor() as i32;

    for (a, b) in [(p0, p1), (p1, p2)] {
        let len = a.dist(b);
        let steps = ((len / (grid.res * 0.5)).ceil() as usize).max(1);
        for k in 0..=steps {
            let pt = a.lerp(b, (k as f64) / (steps as f64));
            let (gx, gy) = grid.to_grid(pt);
            if gx >= 0 && (gx as usize) < grid.gw && gy >= 0 && (gy as usize) < grid.gh {
                center_track.push(layer * plane + (gy as usize) * grid.gw + (gx as usize));
            }
            for dy in -max_d..=max_d {
                let ny = gy + dy;
                if ny < 0 || ny >= grid.gh as i32 {
                    continue;
                }
                for dx in -max_d..=max_d {
                    if dx * dx + dy * dy > rad_sq {
                        continue;
                    }
                    let nx = gx + dx;
                    if nx >= 0 && nx < grid.gw as i32 {
                        halo_track.push(layer * plane + (ny as usize) * grid.gw + (nx as usize));
                    }
                }
            }
        }
    }
}

fn materialize_solution_copper(
    grid: &GridSpec,
    job: &RouteJob,
    provenance: &Provenance,
    locked: bool,
    sol: &mut RoutedSolution,
) {
    sol.tracks.clear();
    sol.vias.clear();

    let first_layer = grid.layers.first().cloned().unwrap_or_else(|| "F.Cu".into());
    let last_layer = grid.layers.last().cloned().unwrap_or_else(|| "B.Cu".into());
    let mut seg_counter = 0usize;
    let mut via_counter = 0usize;

    for sp in &sol.subpaths {
        if sp.nodes.is_empty() {
            continue;
        }
        let first_layer_idx = sp.nodes[0].0;
        let first_gp = grid.grid_to_point(sp.nodes[0].1, sp.nodes[0].2).round4();

        if let Some((esc_pt, neck_w)) = sp.start_escape {
            let p1 = octilinearize_polyline(&[sp.start_anchor.round4(), esc_pt]);
            let p2 = octilinearize_polyline(&[esc_pt, first_gp]);
            emit_simplified_segments(
                &job.net,
                &grid.layers[first_layer_idx],
                neck_w,
                provenance,
                locked,
                &p1,
                &mut seg_counter,
                &mut sol.tracks,
            );
            emit_simplified_segments(
                &job.net,
                &grid.layers[first_layer_idx],
                neck_w,
                provenance,
                locked,
                &p2,
                &mut seg_counter,
                &mut sol.tracks,
            );
        }

        let mut run_layer = first_layer_idx;
        let mut run_pts: Vec<Point2D> = Vec::new();
        if sp.start_escape.is_none() && sp.start_anchor.dist(first_gp) > 1e-4 {
            let entry = octilinearize_polyline(&[sp.start_anchor.round4(), first_gp]);
            run_pts.extend(entry);
        } else {
            run_pts.push(first_gp);
        }

        for &(l, ix, iy) in &sp.nodes[1..] {
            let gp = grid.grid_to_point(ix, iy).round4();
            if l == run_layer {
                run_pts.push(gp);
            } else {
                emit_simplified_segments(
                    &job.net,
                    &grid.layers[run_layer],
                    job.width_mm,
                    provenance,
                    locked,
                    &run_pts,
                    &mut seg_counter,
                    &mut sol.tracks,
                );
                via_counter += 1;
                sol.vias.push(Via {
                    id: deterministic_uuid(&[
                        "auto_via",
                        &job.net,
                        &via_counter.to_string(),
                        &format!("{:.4},{:.4}", gp.u, gp.v),
                    ]),
                    net: job.net.clone(),
                    at: gp,
                    diameter_mm: round4(job.via_diam_mm),
                    drill_mm: round4(job.via_drill_mm),
                    layers: (first_layer.clone(), last_layer.clone()),
                    provenance: provenance.clone(),
                    locked,
                });
                run_layer = l;
                run_pts.clear();
                run_pts.push(gp);
            }
        }

        let last_gp = *run_pts.last().unwrap();
        if sp.end_escape.is_none() && sp.end_anchor.dist(last_gp) > 1e-4 {
            let exit = octilinearize_polyline(&[last_gp, sp.end_anchor.round4()]);
            run_pts.extend(exit.into_iter().skip(1));
        }
        emit_simplified_segments(
            &job.net,
            &grid.layers[run_layer],
            job.width_mm,
            provenance,
            locked,
            &run_pts,
            &mut seg_counter,
            &mut sol.tracks,
        );

        if let Some((esc_pt, neck_w)) = sp.end_escape {
            let p1 = octilinearize_polyline(&[last_gp, esc_pt]);
            let p2 = octilinearize_polyline(&[esc_pt, sp.end_anchor.round4()]);
            emit_simplified_segments(
                &job.net,
                &grid.layers[run_layer],
                neck_w,
                provenance,
                locked,
                &p1,
                &mut seg_counter,
                &mut sol.tracks,
            );
            emit_simplified_segments(
                &job.net,
                &grid.layers[run_layer],
                neck_w,
                provenance,
                locked,
                &p2,
                &mut seg_counter,
                &mut sol.tracks,
            );
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn emit_simplified_segments(
    net: &str,
    layer: &str,
    width_mm: f64,
    provenance: &Provenance,
    locked: bool,
    pts: &[Point2D],
    counter: &mut usize,
    out: &mut Vec<TrackSegment>,
) {
    let clean = coalesce_collinear_octilinear(pts);
    for pair in clean.windows(2) {
        let a = pair[0].round4();
        let b = pair[1].round4();
        if a.dist(b) <= 1e-5 {
            continue;
        }
        *counter += 1;
        out.push(TrackSegment {
            id: deterministic_uuid(&[
                "auto_seg",
                net,
                layer,
                &counter.to_string(),
                &format!("{:.4},{:.4}->{:.4},{:.4}", a.u, a.v, b.u, b.v),
            ]),
            net: net.to_string(),
            layer: layer.to_string(),
            width_mm: round4(width_mm),
            start: a,
            end: b,
            provenance: provenance.clone(),
            locked,
        });
    }
}

fn bump_continuous_conflict_history(
    grid: &GridSpec,
    tracks_a: &[TrackSegment],
    vias_a: &[Via],
    tracks_b: &[TrackSegment],
    vias_b: &[Via],
    history_track: &mut [f32],
    history_via: &mut [f32],
) {
    let plane = grid.gw * grid.gh;
    for ta in tracks_a {
        let Some(la) = grid.layers.iter().position(|l| l == &ta.layer) else {
            continue;
        };
        for tb in tracks_b {
            if ta.layer == tb.layer {
                let mid = ta
                    .start
                    .lerp(ta.end, 0.5)
                    .lerp(tb.start.lerp(tb.end, 0.5), 0.5);
                let (ix, iy) = grid.to_grid(mid);
                for dy in -2..=2 {
                    for dx in -2..=2 {
                        let nx = ix + dx;
                        let ny = iy + dy;
                        if nx >= 0
                            && (nx as usize) < grid.gw
                            && ny >= 0
                            && (ny as usize) < grid.gh
                        {
                            history_track[la * plane + (ny as usize) * grid.gw + (nx as usize)] +=
                                2.5;
                        }
                    }
                }
            }
        }
    }
    for va in vias_a.iter().chain(vias_b.iter()) {
        let (ix, iy) = grid.to_grid(va.at);
        if ix >= 0 && (ix as usize) < grid.gw && iy >= 0 && (iy as usize) < grid.gh {
            history_via[(iy as usize) * grid.gw + (ix as usize)] += 3.0;
        }
    }
}

fn identify_nearby_blockers(
    board: &BoardState,
    all_pads: &[WorldPad],
    net_name: &str,
) -> Vec<String> {
    let own_pts: Vec<Point2D> = all_pads
        .iter()
        .filter(|p| p.net.as_deref() == Some(net_name))
        .map(|p| p.center)
        .collect();
    if own_pts.is_empty() {
        return Vec::new();
    }
    let search_bb = Rect2D::from_points(&own_pts)
        .unwrap_or_else(|| Rect2D::new(0.0, 0.0, 1.0, 1.0))
        .expand(4.0);

    let mut blockers = BTreeSet::new();
    if let Some(corr) = board.corridor_for_net(net_name) {
        if corr.layer_costs.values().any(|&c| c < 0.0) || !corr.via_regions.is_empty() {
            blockers.insert(format!("corridor:{}", corr.name));
        }
    }
    for kz in &board.keepouts {
        if (kz.forbid_tracks || kz.forbid_vias)
            && Rect2D::from_points(&kz.polygon).is_some_and(|kb| kb.intersects(search_bb))
        {
            blockers.insert(format!("keepout:{}", kz.name));
        }
    }
    for seg in &board.tracks {
        if seg.net != net_name && search_bb.intersects_segment(seg.start, seg.end) {
            blockers.insert(format!("net:{}", seg.net));
        }
    }
    for comp in &board.components {
        if let Some(pl) = comp.placement {
            if search_bb.contains(pl.position())
                && !all_pads
                    .iter()
                    .any(|p| p.component_path == comp.path && p.net.as_deref() == Some(net_name))
            {
                blockers.insert(comp.path.clone());
            }
        }
    }
    blockers.into_iter().take(6).collect()
}

fn build_timeout_bottleneck(
    board: &BoardState,
    grid: &GridSpec,
    jobs: &[RouteJob],
    solutions: &[Option<RoutedSolution>],
    committed_indices: &[usize],
    solo_paths: &[(usize, RoutedSolution)],
    history_track: &[f32],
) -> BottleneckInfo {
    let plane = grid.gw * grid.gh;

    let mut best_cell: Option<(f32, usize, usize, usize)> = None;
    for (_, solo) in solo_paths {
        for sp in &solo.subpaths {
            for &(l, ix, iy) in &sp.nodes {
                let h = history_track[l * plane + iy * grid.gw + ix];
                if best_cell.is_none_or(|b| h > b.0) {
                    best_cell = Some((h, l, ix, iy));
                }
            }
        }
    }
    if best_cell.is_none_or(|b| b.0 <= 0.0) {
        for l in 0..grid.layers.len() {
            for iy in 0..grid.gh {
                for ix in 0..grid.gw {
                    let h = history_track[l * plane + iy * grid.gw + ix];
                    if best_cell.is_none_or(|b| h > b.0) {
                        best_cell = Some((h, l, ix, iy));
                    }
                }
            }
        }
    }

    let (_, peak_l, peak_ix, peak_iy) = best_cell.unwrap_or((0.0, 0, grid.gw / 2, grid.gh / 2));
    let center = grid.grid_to_point(peak_ix, peak_iy);
    let region = Rect2D::new(
        center.u - 3.0,
        center.v - 3.0,
        center.u + 3.0,
        center.v + 3.0,
    )
    .round4();
    let layer_name = grid.layers[peak_l].clone();

    let mut competing = BTreeSet::new();
    let mut committed_in_region = 0usize;
    for &ci in committed_indices {
        if let Some(sol) = &solutions[ci] {
            if sol
                .tracks
                .iter()
                .any(|t| t.layer == layer_name && region.intersects_segment(t.start, t.end))
            {
                competing.insert(jobs[ci].net.clone());
                committed_in_region += 1;
            }
        }
    }
    for &(ji, ref solo) in solo_paths {
        let touches = solo.subpaths.iter().any(|sp| {
            sp.nodes
                .iter()
                .any(|&(l, ix, iy)| l == peak_l && region.contains(grid.grid_to_point(ix, iy)))
        });
        if touches {
            competing.insert(jobs[ji].net.clone());
        }
    }
    if competing.is_empty() {
        for &(ji, _) in solo_paths {
            competing.insert(jobs[ji].net.clone());
        }
    }

    let between = nearest_components_to_rect(board, region, 2);
    let requested_tracks = competing.len().max(committed_in_region + solo_paths.len());

    let pitch =
        board.rules.default_netclass.track_width_mm + board.rules.default_netclass.clearance_mm;
    let geom_cap = if between.len() == 2 {
        let c0 = board
            .find_component(&between[0])
            .and_then(|c| board.component_world_courtyard(c));
        let c1 = board
            .find_component(&between[1])
            .and_then(|c| board.component_world_courtyard(c));
        if let (Some(p0), Some(p1)) = (c0, c1) {
            let span = kinection_model::geom::polygon_to_polygon_distance(&p0, &p1);
            (span / pitch.max(0.1)).floor() as usize
        } else {
            committed_in_region
        }
    } else {
        committed_in_region
    };
    let estimated_capacity = if committed_in_region > 0 {
        committed_in_region.max(geom_cap.min(requested_tracks.saturating_sub(1)))
    } else {
        geom_cap.min(requested_tracks.saturating_sub(1))
    };

    BottleneckInfo {
        layer: layer_name,
        region,
        between,
        competing_nets: competing.into_iter().collect(),
        blocking_items: Vec::new(),
        requested_tracks,
        estimated_capacity,
    }
}

/// Partitions terminal clusters into groups that are mutually reachable through allowed grid
/// cells (and vias). Clusters without any seed form singleton groups.
fn cluster_reachability_groups(
    grid: &GridSpec,
    base_cost: &[f32],
    via_allowed: &[bool],
    clusters: &[TerminalCluster],
) -> Vec<Vec<usize>> {
    let l_count = grid.layers.len();
    let gw = grid.gw;
    let gh = grid.gh;
    let plane = gw * gh;
    let mut assigned = vec![false; clusters.len()];
    let mut groups = Vec::new();
    let mut visited = vec![false; l_count * plane];
    let mut queue = std::collections::VecDeque::with_capacity(2048);

    for start in 0..clusters.len() {
        if assigned[start] {
            continue;
        }
        assigned[start] = true;
        if clusters[start].seeds.is_empty() {
            groups.push(vec![start]);
            continue;
        }
        visited.fill(false);
        queue.clear();
        for s in &clusters[start].seeds {
            let idx = s.layer * plane + s.iy * gw + s.ix;
            if base_cost[idx] >= 0.0 && !visited[idx] {
                visited[idx] = true;
                queue.push_back((s.layer, s.ix, s.iy));
            }
        }
        while let Some((l, ix, iy)) = queue.pop_front() {
            for nd in 0..8usize {
                let nx_i = ix as i32 + DX[nd];
                let ny_i = iy as i32 + DY[nd];
                if nx_i < 0 || nx_i >= gw as i32 || ny_i < 0 || ny_i >= gh as i32 {
                    continue;
                }
                let nx = nx_i as usize;
                let ny = ny_i as usize;
                let n_idx = l * plane + ny * gw + nx;
                if visited[n_idx] || base_cost[n_idx] < 0.0 {
                    continue;
                }
                if (nd & 1) == 1
                    && (base_cost[l * plane + iy * gw + nx] < 0.0
                        || base_cost[l * plane + ny * gw + ix] < 0.0)
                {
                    continue;
                }
                visited[n_idx] = true;
                queue.push_back((l, nx, ny));
            }
            let p_idx = iy * gw + ix;
            if via_allowed[p_idx] {
                for nl in 0..l_count {
                    if nl != l {
                        let n_idx = nl * plane + p_idx;
                        if !visited[n_idx] && base_cost[n_idx] >= 0.0 {
                            visited[n_idx] = true;
                            queue.push_back((nl, ix, iy));
                        }
                    }
                }
            }
        }
        let mut group = vec![start];
        for (ci, cl) in clusters.iter().enumerate() {
            if assigned[ci] {
                continue;
            }
            if cl
                .seeds
                .iter()
                .any(|s| visited[s.layer * plane + s.iy * gw + s.ix])
            {
                assigned[ci] = true;
                group.push(ci);
            }
        }
        groups.push(group);
    }
    groups
}

/// Copper and keepout items closest around `pad` (searching 1 / 2.5 / 5 mm rings) that
/// belong to other nets, i.e. the concrete obstacles sealing the pad off.
fn identify_pad_blockers(
    board: &BoardState,
    all_pads: &[WorldPad],
    pad: &WorldPad,
    net_name: &str,
) -> Vec<String> {
    // Grow the search ring until the closest enclosing obstacles are found.
    for reach_mm in [1.0, 2.5, 5.0] {
        let found = pad_blockers_within(board, all_pads, pad, net_name, reach_mm);
        if !found.is_empty() {
            return found;
        }
    }
    Vec::new()
}

fn pad_blockers_within(
    board: &BoardState,
    all_pads: &[WorldPad],
    pad: &WorldPad,
    net_name: &str,
    reach_mm: f64,
) -> Vec<String> {
    let reach = pad.bbox().expand(reach_mm);
    let mut out: Vec<(f64, String)> = Vec::new();
    for other in all_pads {
        if other.net.as_deref() == Some(net_name)
            || (other.component_path == pad.component_path && other.pad_number == pad.pad_number)
            || !other.copper_layers.iter().any(|l| pad.copper_layers.contains(l))
        {
            continue;
        }
        if reach.intersects(other.bbox()) {
            out.push((
                other.center.dist(pad.center),
                format!(
                    "pad {}.{}[{}]",
                    other.component_path,
                    other.pad_number,
                    other.net.as_deref().unwrap_or("no-net")
                ),
            ));
        }
    }
    for seg in &board.tracks {
        if seg.net != net_name
            && pad.copper_layers.contains(&seg.layer)
            && reach.intersects_segment(seg.start, seg.end)
        {
            let d = point_to_segment_distance(pad.center, seg.start, seg.end);
            out.push((d, format!("track {} on {}", seg.net, seg.layer)));
        }
    }
    for via in &board.vias {
        if via.net != net_name && reach.expand(via.diameter_mm * 0.5).contains(via.at) {
            out.push((via.at.dist(pad.center), format!("via {}", via.net)));
        }
    }
    for kz in &board.keepouts {
        if (kz.forbid_tracks || kz.forbid_vias)
            && Rect2D::from_points(&kz.polygon).is_some_and(|kb| kb.intersects(reach))
        {
            out.push((0.0, format!("keepout {}", kz.name)));
        }
    }
    out.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut seen = BTreeSet::new();
    out.into_iter()
        .filter(|(_, s)| seen.insert(s.clone()))
        .map(|(_, s)| s)
        .take(4)
        .collect()
}

/// Describes why no terminal clusters of `net_name` can be connected, naming each pad with
/// its immediate blockers (falling back to the coarse nearby-item scan).
fn describe_unreachable_net(board: &BoardState, all_pads: &[WorldPad], net_name: &str) -> Vec<String> {
    let mut out = Vec::new();
    for pad in all_pads.iter().filter(|p| p.net.as_deref() == Some(net_name)) {
        let bl = identify_pad_blockers(board, all_pads, pad, net_name);
        if !bl.is_empty() {
            out.push(format!(
                "{}.{} blocked by {}",
                pad.component_path,
                pad.pad_number,
                bl.join(", ")
            ));
        }
        if out.len() >= 6 {
            break;
        }
    }
    if out.is_empty() {
        out = identify_nearby_blockers(board, all_pads, net_name);
    }
    out
}

fn nearest_components_to_rect(board: &BoardState, rect: Rect2D, count: usize) -> Vec<String> {
    let center = rect.center();
    let mut dists: Vec<(f64, String)> = board
        .components
        .iter()
        .filter_map(|c| {
            if let Some(poly) = board.component_world_courtyard(c) {
                let d = kinection_model::geom::point_to_polygon_boundary_distance(center, &poly);
                Some((d, c.path.clone()))
            } else {
                c.placement
                    .map(|pl| (pl.position().dist(center), c.path.clone()))
            }
        })
        .collect();
    dists.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.cmp(&b.1)));
    dists.into_iter().take(count).map(|(_, p)| p).collect()
}

/// Post-widen open trunk segments of wide power/netclass jobs that fell back to narrower width
/// so they still achieve maximum safe copper width up to `nominal_width_mm`.
fn widen_committed_power_trunks(
    board: &mut BoardState,
    outline: &CachedOutline,
    all_pads: &[WorldPad],
    net_clr_map: &HashMap<String, f64>,
    jobs: &[RouteJob],
    committed_indices: &[usize],
) {
    for &ji in committed_indices {
        let job = &jobs[ji];
        if job.nominal_width_mm <= job.width_mm + 1e-4 {
            continue;
        }
        let nom = job.nominal_width_mm;
        let cur = job.width_mm;
        let candidates = [
            nom,
            round4(cur + (nom - cur) * 0.75),
            round4(cur + (nom - cur) * 0.50),
            round4(cur + (nom - cur) * 0.25),
        ];

        for idx in 0..board.tracks.len() {
            if board.tracks[idx].net != job.net
                || board.tracks[idx].locked
                || !board.tracks[idx].provenance.is_auto()
                || board.tracks[idx].width_mm >= nom - 1e-4
                || board.tracks[idx].length_mm() < 0.35
            {
                continue;
            }
            let seg_layer = board.tracks[idx].layer.clone();
            let a = board.tracks[idx].start;
            let b = board.tracks[idx].end;

            for &cand_w in &candidates {
                if cand_w <= board.tracks[idx].width_mm + 1e-4 {
                    continue;
                }
                if is_track_segment_clean(
                    board,
                    outline,
                    all_pads,
                    net_clr_map,
                    &job.net,
                    job.clearance_mm,
                    &seg_layer,
                    a,
                    b,
                    cand_w,
                ) {
                    board.tracks[idx].width_mm = round4(cand_w);
                    break;
                }
            }
        }
    }
}

/// Route coupled differential pairs (`board.rules.diffpairs`) together before single-ended
/// PathFinder negotiation so same-layer coupled gap, width, and intra-pair skew satisfy
/// `kinema check --strict` (`max_uncoupled = 0mm`) and KiCad DRC.
fn route_coupled_diffpairs(
    board: &mut BoardState,
    selected_set: &BTreeSet<String>,
    cfg: &AutoRouteConfig,
) -> BTreeSet<String> {
    let mut routed_dp_nets = BTreeSet::new();
    if board.rules.diffpairs.is_empty() {
        return routed_dp_nets;
    }

    let grid = GridSpec::from_board(board, cfg.grid_res_mm);
    let outline = CachedOutline::from_board_outline(&board.outline);
    let net_clr_map = build_net_clearance_map(board);
    let provenance = Provenance::Auto {
        group: format!("{}:diffpair", cfg.group_name),
        phase: cfg.phase,
    };

    let diffpairs: Vec<DiffPairConstraint> = board.rules.diffpairs.clone();
    for dp in &diffpairs {
        if !selected_set.contains(&dp.pos_net) || !selected_set.contains(&dp.neg_net) {
            continue;
        }
        let pos_conn = board.net_connectivity(&dp.pos_net);
        let neg_conn = board.net_connectivity(&dp.neg_net);
        if pos_conn.is_fully_routed() && neg_conn.is_fully_routed() {
            continue;
        }
        if pos_conn.pad_clusters.len() < 2 || neg_conn.pad_clusters.len() < 2 {
            continue;
        }

        if try_route_one_coupled_diffpair(
            board,
            &grid,
            &outline,
            &net_clr_map,
            dp,
            cfg,
            &provenance,
        ) {
            routed_dp_nets.insert(dp.pos_net.clone());
            routed_dp_nets.insert(dp.neg_net.clone());
        }
    }

    routed_dp_nets
}

fn try_route_one_coupled_diffpair(
    board: &mut BoardState,
    grid: &GridSpec,
    outline: &CachedOutline,
    net_clr_map: &HashMap<String, f64>,
    dp: &DiffPairConstraint,
    cfg: &AutoRouteConfig,
    provenance: &Provenance,
) -> bool {
    let all_pads = board.world_pads();
    let pos_pads: Vec<WorldPad> = all_pads
        .iter()
        .filter(|p| p.net.as_deref() == Some(dp.pos_net.as_str()))
        .cloned()
        .collect();
    let neg_pads: Vec<WorldPad> = all_pads
        .iter()
        .filter(|p| p.net.as_deref() == Some(dp.neg_net.as_str()))
        .cloned()
        .collect();
    if pos_pads.len() < 2 || neg_pads.len() < 2 {
        return false;
    }

    // Pair adjacent (pos, neg) pads at each component/endpoint (`dist <= 4.0 mm`), picking the
    // two farthest endpoint pairs across the board (so duplicate USB-C A6/B6 pads pair cleanly).
    let mut pairs: Vec<(WorldPad, WorldPad)> = Vec::new();
    for pp in &pos_pads {
        if let Some(np) = neg_pads
            .iter()
            .filter(|np| np.component_path == pp.component_path && np.center.dist(pp.center) <= 4.0)
            .min_by(|a, b| a.center.dist(pp.center).total_cmp(&b.center.dist(pp.center)))
        {
            pairs.push((pp.clone(), np.clone()));
        }
    }
    if pairs.len() < 2 {
        for pp in &pos_pads {
            if let Some(np) = neg_pads
                .iter()
                .filter(|np| np.center.dist(pp.center) <= 4.5)
                .min_by(|a, b| a.center.dist(pp.center).total_cmp(&b.center.dist(pp.center)))
            {
                if !pairs.iter().any(|(ep, _)| ep.center.dist(pp.center) < 0.05) {
                    pairs.push((pp.clone(), np.clone()));
                }
            }
        }
    }
    if pairs.len() < 2 {
        return false;
    }

    let mut best_pair_indices: Option<(usize, usize, f64)> = None;
    for i in 0..pairs.len() {
        for j in (i + 1)..pairs.len() {
            if pairs[i].0.component_path == pairs[j].0.component_path
                && pairs[i].0.pad_number != pairs[j].0.pad_number
                && pairs[i].0.center.dist(pairs[j].0.center) < 2.5
            {
                continue;
            }
            let mid_i = pairs[i].0.center.lerp(pairs[i].1.center, 0.5);
            let mid_j = pairs[j].0.center.lerp(pairs[j].1.center, 0.5);
            let d = mid_i.dist(mid_j);
            if d > 0.5 && best_pair_indices.is_none_or(|b| d > b.2) {
                best_pair_indices = Some((i, j, d));
            }
        }
    }
    let Some((ia, ib, _)) = best_pair_indices else {
        return false;
    };
    let (pos_a, neg_a) = (&pairs[ia].0, &pairs[ia].1);
    let (pos_b, neg_b) = (&pairs[ib].0, &pairs[ib].1);

    let width_mm = dp.width_mm.max(board.rules.min_track_width_mm);
    let gap_mm = dp.gap_mm.max(board.rules.min_clearance_mm);
    let min_gap = dp.min_gap_mm.unwrap_or(gap_mm).max(board.rules.min_clearance_mm);
    let half_pitch = (width_mm + gap_mm) * 0.5;
    let bundle_width = 2.0 * width_mm + gap_mm + 0.02;

    let (Some(pos_def), Some(neg_def)) =
        (board.find_net(&dp.pos_net), board.find_net(&dp.neg_net))
    else {
        return false;
    };
    let ext_clr = board
        .rules
        .effective_clearance(pos_def)
        .max(board.rules.effective_clearance(neg_def));
    let (via_diam, via_drill) = board.rules.effective_via(pos_def);
    let pad_escape = dp.pad_escape_mm.unwrap_or(2.0).clamp(0.9, 2.0);

    // Map BOTH pos_net and neg_net to the same friendly owner ID `1` in the bundle ObstacleBucket
    let mut dp_id_map: HashMap<String, i32> = HashMap::with_capacity(board.nets.len());
    for (idx, net) in board.nets.iter().enumerate() {
        if net.name == dp.pos_net || net.name == dp.neg_net {
            dp_id_map.insert(net.name.clone(), 1);
        } else {
            dp_id_map.insert(net.name.clone(), (idx + 2) as i32);
        }
    }

    let bucket = build_obstacle_bucket(
        board,
        grid,
        outline,
        &all_pads,
        net_clr_map,
        &dp_id_map,
        bundle_width,
        ext_clr,
        via_diam,
        via_drill,
    );

    let corr = board
        .corridor_for_net(&dp.pos_net)
        .or_else(|| board.corridor_for_net(&dp.neg_net));

    // Order candidate layers: corridor-preferred first, then F.Cu (0), then B.Cu / inner layers
    let mut layer_order: Vec<usize> = (0..grid.layers.len()).collect();
    layer_order.sort_by(|&a, &b| {
        let ca = corr
            .and_then(|c| c.layer_costs.get(&grid.layers[a]).copied())
            .unwrap_or(1.0 + (a as f64) * 0.2);
        let cb = corr
            .and_then(|c| c.layer_costs.get(&grid.layers[b]).copied())
            .unwrap_or(1.0 + (b as f64) * 0.2);
        let ba = if ca < 0.0 { 999.0 } else { ca };
        let bb = if cb < 0.0 { 999.0 } else { cb };
        ba.total_cmp(&bb)
    });

    let plane = grid.gw * grid.gh;
    let total_cells = grid.layers.len() * plane;
    let zero_u16 = vec![0u16; total_cells];
    let zero_via_u16 = vec![0u16; plane];
    let zero_f32 = vec![0.0f32; total_cells];
    let zero_via_f32 = vec![0.0f32; plane];
    let mut scratch = AstarScratch::new(total_cells);

    let mid_a = pos_a.center.lerp(neg_a.center, 0.5);
    let mid_b = pos_b.center.lerp(neg_b.center, 0.5);

    for &li in &layer_order {
        let lname = &grid.layers[li];
        if corr.is_some_and(|c| {
            c.layer_costs.get(lname).is_some_and(|&v| v < 0.0) && c.regions.is_empty()
        }) {
            continue;
        }

        // Collect clean bundle launch seeds around `mid_a` and `mid_b` within `pad_escape * 0.82`
        let launch_rad = (pad_escape * 0.82).max(0.95);
        let collect_bundle_seeds = |mid: Point2D, pa: &WorldPad, na: &WorldPad| -> Vec<TerminalSeed> {
            let mut out = Vec::new();
            let pair_pitch = pa.center.dist(na.center);
            let ideal_dist = if pair_pitch <= 0.65 { 0.85 } else { 0.60 };
            let min_dist = if pair_pitch <= 0.65 { 0.55 } else { 0.20 };
            let sb = Rect2D::new(mid.u, mid.v, mid.u, mid.v).expand(launch_rad);
            let (x0, y0, x1, y1) = grid.window_for_bbox(sb, 0.0);
            for iy in y0..y1 {
                for ix in x0..x1 {
                    let own = bucket.track_owner[li * plane + iy * grid.gw + ix];
                    if own != 0 && own != 1 {
                        continue;
                    }
                    let gp = grid.grid_to_point(ix, iy);
                    let dm = gp.dist(mid);
                    if dm >= min_dist
                        && dm <= launch_rad
                        && gp.dist(pa.center) <= pad_escape - 0.05
                        && gp.dist(na.center) <= pad_escape - 0.05
                    {
                        out.push(TerminalSeed {
                            layer: li,
                            ix,
                            iy,
                            exact_anchor: gp,
                            escape_via_pt: None,
                        });
                    }
                }
            }
            out.sort_by(|s1, s2| {
                let d1 = (grid.grid_to_point(s1.ix, s1.iy).dist(mid) - ideal_dist).abs();
                let d2 = (grid.grid_to_point(s2.ix, s2.iy).dist(mid) - ideal_dist).abs();
                d1.total_cmp(&d2)
            });
            out.truncate(28);
            out
        };

        let starts = collect_bundle_seeds(mid_a, pos_a, neg_a);
        let targets = collect_bundle_seeds(mid_b, pos_b, neg_b);
        if starts.is_empty() || targets.is_empty() {
            continue;
        }

        // Build single-layer `base_cost` (`via_allowed = false` so the pair stays coupled on `li`)
        let mut base_cost = vec![-1.0_f32; total_cells];
        for iy in 0..grid.gh {
            for ix in 0..grid.gw {
                let g_idx = li * plane + iy * grid.gw + ix;
                let own = bucket.track_owner[g_idx];
                if own == 0 || own == 1 {
                    let c = corr.map_or(1.0, |cr| cr.cell_cost(lname, grid.grid_to_point(ix, iy)));
                    if c >= 0.0 {
                        base_cost[g_idx] = c as f32;
                    }
                }
            }
        }
        let via_allowed = vec![false; plane];
        let target_bbox =
            Rect2D::new(mid_b.u, mid_b.v, mid_b.u, mid_b.v).expand(launch_rad);

        let dummy_job = RouteJob {
            net: dp.name.clone(),
            nominal_width_mm: bundle_width,
            width_mm: bundle_width,
            clearance_mm: ext_clr,
            via_diam_mm: via_diam,
            via_drill_mm: via_drill,
            halo_track_rad_sq_cells: 0,
            halo_track_max_d: 0,
            extra_probe_max_d: 0,
            extra_probe_rad_sq_cells: 0,
            halo_via_rad_sq_cells: 0,
            halo_via_max_d: 0,
            base_cost,
            via_allowed,
            base_via_cost: 50.0,
            h_min: 0.5,
            clusters: Vec::new(),
            pads: Vec::new(),
        };

        let Some(sp) = astar_connect(
            grid,
            &dummy_job,
            cfg,
            &mut scratch,
            &starts,
            &targets,
            target_bbox,
            (0, 0, grid.gw, grid.gh),
            &zero_u16,
            &zero_via_u16,
            &zero_f32,
            &zero_via_f32,
            0.0,
        ) else {
            continue;
        };
        if sp.nodes.len() < 2 {
            continue;
        }

        let raw_center: Vec<Point2D> = sp
            .nodes
            .iter()
            .map(|&(_, ix, iy)| grid.grid_to_point(ix, iy).round4())
            .collect();
        let centerline = smooth_centerline_for_offset(
            &coalesce_collinear_octilinear(&raw_center),
            (half_pitch * 2.6).max(0.45),
            pos_a.center,
            neg_a.center,
            pos_b.center,
            neg_b.center,
            pad_escape,
        );
        if centerline.len() < 2 {
            continue;
        }

        let (Ok(off_plus), Ok(off_minus)) = (
            offset_octilinear_polyline(&centerline, half_pitch),
            offset_octilinear_polyline(&centerline, -half_pitch),
        ) else {
            continue;
        };

        // Pick non-crossing polarity assignment (`+half_pitch` vs `-half_pitch`)
        let d_direct = off_plus[0].dist(pos_a.center) + off_minus[0].dist(neg_a.center);
        let d_swapped = off_minus[0].dist(pos_a.center) + off_plus[0].dist(neg_a.center);
        let (pos_trunk, neg_trunk) = if d_direct <= d_swapped {
            (off_plus, off_minus)
        } else {
            (off_minus, off_plus)
        };

        if let Some((pos_tracks, pos_vias, neg_tracks, neg_vias)) = build_and_verify_diffpair_copper(
            board,
            outline,
            &all_pads,
            net_clr_map,
            dp,
            lname,
            width_mm,
            min_gap,
            ext_clr,
            via_diam,
            via_drill,
            pos_a,
            pos_b,
            &pos_trunk,
            neg_a,
            neg_b,
            &neg_trunk,
            provenance,
            cfg.lock_routed,
        ) {
            board.tracks.extend(pos_tracks);
            board.vias.extend(pos_vias);
            board.tracks.extend(neg_tracks);
            board.vias.extend(neg_vias);
            return true;
        }
    }

    false
}

/// Remove sub-miter grid staircase steps (`< min_seg_len`) from an octilinear centerline so
/// `offset_octilinear_polyline(±half_pitch)` never folds backwards on 1-cell corners.
fn smooth_centerline_for_offset(
    pts: &[Point2D],
    min_seg_len: f64,
    pos_a: Point2D,
    neg_a: Point2D,
    pos_b: Point2D,
    neg_b: Point2D,
    pad_escape: f64,
) -> Vec<Point2D> {
    let mut cur = coalesce_collinear_octilinear(pts);
    for _ in 0..24 {
        if cur.len() <= 2 {
            break;
        }
        // Trim short leading stub if `cur[1]` still lies inside `pad_escape`
        if cur[0].dist(cur[1]) < min_seg_len {
            if cur[1].dist(pos_a) <= pad_escape && cur[1].dist(neg_a) <= pad_escape {
                cur.remove(0);
                continue;
            } else {
                let rep = octilinearize_polyline(&[cur[0], cur[2]]);
                cur.splice(0..=2, rep);
                cur = coalesce_collinear_octilinear(&cur);
                continue;
            }
        }
        // Trim short trailing stub if `cur[n-2]` still lies inside `pad_escape`
        let n = cur.len();
        if cur[n - 2].dist(cur[n - 1]) < min_seg_len {
            if cur[n - 2].dist(pos_b) <= pad_escape && cur[n - 2].dist(neg_b) <= pad_escape {
                cur.pop();
                continue;
            } else {
                let rep = octilinearize_polyline(&[cur[n - 3], cur[n - 1]]);
                cur.splice((n - 3)..n, rep);
                cur = coalesce_collinear_octilinear(&cur);
                continue;
            }
        }
        // Replace first short interior segment `cur[i]..cur[i+1]` with clean 2-segment octilinear bridge
        let mut changed = false;
        for i in 1..(cur.len() - 2) {
            if cur[i].dist(cur[i + 1]) < min_seg_len {
                let rep = octilinearize_polyline(&[cur[i - 1], cur[i + 2]]);
                cur.splice((i - 1)..=(i + 2), rep);
                cur = coalesce_collinear_octilinear(&cur);
                changed = true;
                break;
            }
        }
        if !changed {
            break;
        }
    }
    cur
}

type DiffPairCopper = (Vec<TrackSegment>, Vec<Via>, Vec<TrackSegment>, Vec<Via>);

#[allow(clippy::too_many_arguments)]
fn build_and_verify_diffpair_copper(
    board: &BoardState,
    outline: &CachedOutline,
    all_pads: &[WorldPad],
    net_clr_map: &HashMap<String, f64>,
    dp: &DiffPairConstraint,
    trunk_layer: &str,
    width_mm: f64,
    min_gap: f64,
    ext_clr: f64,
    via_diam: f64,
    via_drill: f64,
    pos_a: &WorldPad,
    pos_b: &WorldPad,
    pos_trunk: &[Point2D],
    neg_a: &WorldPad,
    neg_b: &WorldPad,
    neg_trunk: &[Point2D],
    provenance: &Provenance,
    locked: bool,
) -> Option<DiffPairCopper> {
    let first_layer = board
        .stackup
        .copper_layers
        .first()
        .cloned()
        .unwrap_or_else(|| "F.Cu".into());
    let last_layer = board
        .stackup
        .copper_layers
        .last()
        .cloned()
        .unwrap_or_else(|| "B.Cu".into());

    let mut pos_tracks = Vec::new();
    let mut pos_vias = Vec::new();
    let mut neg_tracks = Vec::new();
    let mut neg_vias = Vec::new();
    let mut p_cnt = 0usize;
    let mut n_cnt = 0usize;

    // Emit main coupled trunks on `trunk_layer`
    emit_simplified_segments(
        &dp.pos_net,
        trunk_layer,
        width_mm,
        provenance,
        locked,
        pos_trunk,
        &mut p_cnt,
        &mut pos_tracks,
    );
    emit_simplified_segments(
        &dp.neg_net,
        trunk_layer,
        width_mm,
        provenance,
        locked,
        neg_trunk,
        &mut n_cnt,
        &mut neg_tracks,
    );

    // Check main trunks do not violate `min_gap` against each other
    if copper_sets_conflict(
        board,
        &pos_tracks,
        &pos_vias,
        min_gap - 1e-3,
        &neg_tracks,
        &neg_vias,
        min_gap - 1e-3,
    ) {
        return None;
    }

    // Helper to connect a pad to a trunk endpoint (directly on `trunk_layer` if the pad carries
    // `trunk_layer`, or dropping a via at the trunk endpoint if switching layers!).
    let attach_endpoint = |net_name: &str,
                               pad: &WorldPad,
                               trunk_ep: Point2D,
                               is_start: bool,
                               tracks_out: &mut Vec<TrackSegment>,
                               vias_out: &mut Vec<Via>,
                               cnt: &mut usize|
     -> bool {
        let pad_layer = if pad.copper_layers.iter().any(|l| l == trunk_layer) {
            trunk_layer.to_string()
        } else if let Some(first_cu) = pad.copper_layers.first() {
            first_cu.clone()
        } else {
            return false;
        };

        if pad_layer != trunk_layer {
            // Check via at `trunk_ep` is clean against board obstacles
            if !outline.circle_inside(trunk_ep, via_diam * 0.5, board.rules.edge_clearance_mm) {
                return false;
            }
            for op in all_pads {
                if op.net.as_deref() == Some(net_name) {
                    if op.drill_mm.is_none() && dist_point_to_pad(trunk_ep, op) < via_diam * 0.5 + 0.05 {
                        return false;
                    }
                    continue;
                }
                let p_clr = op
                    .net
                    .as_ref()
                    .and_then(|n| net_clr_map.get(n).copied())
                    .unwrap_or(board.rules.min_clearance_mm)
                    .max(ext_clr);
                if (op.copper_layers.iter().any(|l| l == trunk_layer || l == &pad_layer)
                    && dist_point_to_pad(trunk_ep, op) < via_diam * 0.5 + p_clr - 1e-4)
                    || op.drill_mm.is_some_and(|dr| {
                        trunk_ep.dist(op.center)
                            < dr * 0.5 + via_drill * 0.5 + board.rules.min_hole_to_hole_mm - 1e-4
                    })
                {
                    return false;
                }
            }
            vias_out.push(Via {
                id: deterministic_uuid(&[
                    "dp_via",
                    net_name,
                    &format!("{:.4},{:.4}", trunk_ep.u, trunk_ep.v),
                ]),
                net: net_name.to_string(),
                at: trunk_ep.round4(),
                diameter_mm: round4(via_diam),
                drill_mm: round4(via_drill),
                layers: (first_layer.clone(), last_layer.clone()),
                provenance: provenance.clone(),
                locked,
            });
        }

        if pad.center.dist(trunk_ep) <= 1e-4 {
            return true;
        }

        // Try both octilinear knee orientations (`octilinearize_polyline` and mirrored knee)
        let (a, b) = if is_start {
            (pad.center.round4(), trunk_ep.round4())
        } else {
            (trunk_ep.round4(), pad.center.round4())
        };
        let cand_a = octilinearize_polyline(&[a, b]);
        let cand_b = {
            let mut rev = octilinearize_polyline(&[b, a]);
            rev.reverse();
            rev
        };
        for pts in [cand_a, cand_b] {
            let ok = pts.windows(2).all(|w| {
                w[0].dist(w[1]) <= 1e-5
                    || is_track_segment_clean(
                        board,
                        outline,
                        all_pads,
                        net_clr_map,
                        net_name,
                        ext_clr,
                        &pad_layer,
                        w[0],
                        w[1],
                        width_mm,
                    )
            });
            if ok {
                emit_simplified_segments(
                    net_name,
                    &pad_layer,
                    width_mm,
                    provenance,
                    locked,
                    &pts,
                    cnt,
                    tracks_out,
                );
                return true;
            }
        }
        false
    };

    let p_last = *pos_trunk.last()?;
    let n_last = *neg_trunk.last()?;
    if !attach_endpoint(
        &dp.pos_net,
        pos_a,
        pos_trunk[0],
        true,
        &mut pos_tracks,
        &mut pos_vias,
        &mut p_cnt,
    ) || !attach_endpoint(
        &dp.pos_net,
        pos_b,
        p_last,
        false,
        &mut pos_tracks,
        &mut pos_vias,
        &mut p_cnt,
    ) || !attach_endpoint(
        &dp.neg_net,
        neg_a,
        neg_trunk[0],
        true,
        &mut neg_tracks,
        &mut neg_vias,
        &mut n_cnt,
    ) || !attach_endpoint(
        &dp.neg_net,
        neg_b,
        n_last,
        false,
        &mut neg_tracks,
        &mut neg_vias,
        &mut n_cnt,
    ) {
        return None;
    }

    // Verify all segments on both nets against board obstacles AND against each other
    for seg in pos_tracks.iter().chain(neg_tracks.iter()) {
        if !is_track_segment_clean(
            board,
            outline,
            all_pads,
            net_clr_map,
            &seg.net,
            ext_clr,
            &seg.layer,
            seg.start,
            seg.end,
            seg.width_mm,
        ) {
            return None;
        }
    }
    let min_board_clr = board.rules.min_clearance_mm;
    if copper_sets_conflict(
        board,
        &pos_tracks,
        &pos_vias,
        min_board_clr,
        &neg_tracks,
        &neg_vias,
        min_board_clr,
    ) {
        return None;
    }

    Some((pos_tracks, pos_vias, neg_tracks, neg_vias))
}
