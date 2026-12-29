mod astar;
mod diagnostics;
mod diffpair;
mod escape;
mod grid;

use self::astar::{
    bump_continuous_conflict_history, reroute_conflicted_branches, route_single_job, AstarScratch,
    SubPath,
};
use self::diagnostics::{
    build_timeout_bottleneck, cluster_reachability_groups, describe_unreachable_net,
    greedy_conflict_free_subset, identify_nearby_blockers, identify_pad_blockers,
    nearest_components_to_rect,
};
use self::diffpair::route_coupled_diffpairs;
use self::escape::{
    build_terminal_clusters, materialize_solution_copper, widen_committed_power_trunks,
    TerminalCluster,
};
use self::grid::{
    apply_pad_mouth_lanes, build_obstacle_bucket, build_pad_mouth_lanes, precompute_job_costs,
    probe_halo_at, BucketKey, GridSpec, ObstacleBucket, PadMouthLane, OWN_LANE_BIAS,
};
use crate::geom_util::{build_net_clearance_map, copper_sets_conflict, CachedOutline};
use crate::RouteError;
use kinection_model::geom::point_to_segment_distance;
use kinection_model::{
    codes, BoardState, Diagnostic, NetRole, Point2D, Provenance, Rect2D, TrackSegment, Via,
    WorldPad,
};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeSet, HashMap};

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

/// Shared PathFinder halo occupancy and historical congestion arrays.
struct CongestionMap {
    halo_track: Vec<u16>,
    halo_via: Vec<u16>,
    history_track: Vec<f32>,
    history_via: Vec<f32>,
}

impl CongestionMap {
    fn new(total_cells: usize, plane_size: usize) -> Self {
        Self {
            halo_track: vec![0; total_cells],
            halo_via: vec![0; plane_size],
            history_track: vec![0.0; total_cells],
            history_via: vec![0.0; plane_size],
        }
    }

    fn stamp_solution(&mut self, sol: &RoutedSolution) {
        for &idx in &sol.halo_track_cells {
            self.halo_track[idx] = self.halo_track[idx].saturating_add(1);
        }
        for &idx in &sol.halo_via_cells {
            self.halo_via[idx] = self.halo_via[idx].saturating_add(1);
        }
    }

    fn unstamp_solution(&mut self, sol: &RoutedSolution) {
        for &idx in &sol.halo_track_cells {
            self.halo_track[idx] = self.halo_track[idx].saturating_sub(1);
        }
        for &idx in &sol.halo_via_cells {
            self.halo_via[idx] = self.halo_via[idx].saturating_sub(1);
        }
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
        let mut exclude = selected_set.clone();
        for n in &coupled_dp_nets {
            if !result.unrouted.contains(n) {
                exclude.insert(n.clone());
            }
        }
        let repair_neighbors =
            find_repair_neighbor_nets(board, &result.unrouted, &result.partial, None, &exclude, 16);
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
/// Reusable per-board routing state shared across sequential seed nets so obstacle buckets,
/// outline discretization, pad lists, and A* scratch memory are never rebuilt per net.
struct SeqRouteContext {
    grid: GridSpec,
    outline: CachedOutline,
    all_pads: Vec<WorldPad>,
    net_clr_map: HashMap<String, f64>,
    net_id_map: HashMap<String, i32>,
    mouth_lanes: Vec<PadMouthLane>,
    bucket_cache: HashMap<BucketKey, ObstacleBucket>,
    scratch: AstarScratch,
}

impl SeqRouteContext {
    fn from_board(board: &BoardState, grid_res_mm: f64) -> Self {
        let grid = GridSpec::from_board(board, grid_res_mm);
        let outline = CachedOutline::from_board_outline(&board.outline);
        let all_pads = board.world_pads();
        let net_clr_map = build_net_clearance_map(board);
        let mut net_id_map: HashMap<String, i32> = HashMap::with_capacity(board.nets.len());
        for (idx, net) in board.nets.iter().enumerate() {
            net_id_map.insert(net.name.clone(), (idx + 1) as i32);
        }
        let mouth_lanes = build_pad_mouth_lanes(board, &all_pads, &net_id_map);
        let total_cells = grid.layers.len() * grid.gw * grid.gh;
        Self {
            grid,
            outline,
            all_pads,
            net_clr_map,
            net_id_map,
            mouth_lanes,
            bucket_cache: HashMap::new(),
            scratch: AstarScratch::new(total_cells),
        }
    }

    fn record_committed(
        &mut self,
        board: &BoardState,
        net_name: &str,
        new_tracks: &[TrackSegment],
        new_vias: &[Via],
    ) {
        if !new_tracks.is_empty() || !new_vias.is_empty() {
            for bucket in self.bucket_cache.values_mut() {
                bucket.stamp_tracks_and_vias(
                    board,
                    &self.grid,
                    &self.net_clr_map,
                    &self.net_id_map,
                    new_tracks,
                    new_vias,
                );
            }
        }
        if board.net_connectivity(net_name).is_fully_routed() {
            if let Some(&net_id) = self.net_id_map.get(net_name) {
                self.mouth_lanes.retain(|lane| lane.net_id != net_id);
            }
        }
    }
}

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
    let mut seq_ctx = SeqRouteContext::from_board(board, cfg.grid_res_mm);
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
            eprintln!(
                "route-auto: sequential seed {}/{}: {net}",
                i + 1,
                selected.len()
            );
        }
        let tracks_before = board.tracks.len();
        let vias_before = board.vias.len();
        let r = execute_negotiation_pass_with_ctx(
            board,
            std::slice::from_ref(net),
            &seq_cfg,
            false,
            &mut seq_ctx,
        )?;
        seq_ctx.record_committed(
            board,
            net,
            &board.tracks[tracks_before..],
            &board.vias[vias_before..],
        );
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

    // Joint rip-up-and-reroute: failed nets plus this run's unlocked nets whose copper
    // directly blocks their pads (prioritized over general bounding-box neighbors).
    let selected_set: BTreeSet<String> = selected.iter().cloned().collect();
    let mut exclude: BTreeSet<String> = coupled_dp_nets.clone();
    for n in &seq_unrouted {
        exclude.insert(n.clone());
    }
    let mut joint: Vec<String> = seq_unrouted.clone();
    for n in find_repair_neighbor_nets(
        board,
        &seq_unrouted,
        &merged.partial,
        Some(&selected_set),
        &exclude,
        16,
    ) {
        if !joint.contains(&n) {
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
        merged
            .partial
            .retain(|p| !still.contains(&p.net) || joint_rep.partial.is_empty());
        merged
            .diagnostics
            .retain(|d| !d.nets.iter().any(|n| still.contains(n)));
        merged.infeasible.extend(
            joint_rep
                .infeasible
                .into_iter()
                .filter(|n| still.contains(n)),
        );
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
    partials: &[PartialNetInfo],
    allow_only: Option<&BTreeSet<String>>,
    exclude: &BTreeSet<String>,
    limit: usize,
) -> Vec<String> {
    let all_pads = board.world_pads();
    let failed_set: BTreeSet<&str> = failed_nets.iter().map(String::as_str).collect();
    let eligible = |net: &str| -> bool {
        !exclude.contains(net)
            && !failed_set.contains(net)
            && allow_only.is_none_or(|allowed| allowed.contains(net))
    };

    // Prioritize exact unreachable pads of partial nets, and all pads of fully unrouted nets.
    let mut priority_pads: Vec<&WorldPad> = Vec::new();
    let mut windows: Vec<Rect2D> = Vec::new();
    for net in failed_nets {
        let net_pads: Vec<&WorldPad> = all_pads
            .iter()
            .filter(|p| p.net.as_deref() == Some(net.as_str()))
            .collect();
        if let Some(partial) = partials.iter().find(|p| &p.net == net) {
            let unreach: BTreeSet<&str> = partial
                .unreachable_pads
                .iter()
                .map(|u| u.pad.as_str())
                .collect();
            for p in &net_pads {
                let key = format!("{}.{}", p.component_path, p.pad_number);
                if unreach.contains(key.as_str()) {
                    priority_pads.push(p);
                }
            }
        } else {
            priority_pads.extend(net_pads.iter().copied());
        }
        let pts: Vec<Point2D> = net_pads.iter().map(|p| p.center).collect();
        if let Some(bb) = Rect2D::from_points(&pts) {
            windows.push(bb.expand(5.0));
        }
    }

    // 1. Immediate pad blockers (tracks/vias closest to the blocked pads), sorted by distance.
    let mut pad_blocker_dist: HashMap<String, f64> = HashMap::new();
    for pad in &priority_pads {
        let reach = pad.bbox().expand(2.0);
        for seg in &board.tracks {
            if seg.locked
                || !seg.provenance.is_auto()
                || !eligible(&seg.net)
                || !pad.copper_layers.contains(&seg.layer)
                || !reach.intersects_segment(seg.start, seg.end)
            {
                continue;
            }
            let d = point_to_segment_distance(pad.center, seg.start, seg.end);
            pad_blocker_dist
                .entry(seg.net.clone())
                .and_modify(|cur| *cur = cur.min(d))
                .or_insert(d);
        }
        for via in &board.vias {
            if via.locked
                || !via.provenance.is_auto()
                || !eligible(&via.net)
                || !reach.expand(via.diameter_mm * 0.5).contains(via.at)
            {
                continue;
            }
            let d = via.at.dist(pad.center);
            pad_blocker_dist
                .entry(via.net.clone())
                .and_modify(|cur| *cur = cur.min(d))
                .or_insert(d);
        }
    }
    let mut sorted_blockers: Vec<(f64, String)> =
        pad_blocker_dist.into_iter().map(|(n, d)| (d, n)).collect();
    sorted_blockers.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.cmp(&b.1)));

    let mut neighbors = BTreeSet::new();
    for (_, net) in sorted_blockers {
        if neighbors.len() >= limit {
            break;
        }
        neighbors.insert(net);
    }

    // 2. Fill remaining budget with eligible unlocked auto nets in the failed nets' bboxes.
    if neighbors.len() < limit {
        for seg in &board.tracks {
            if !seg.locked
                && seg.provenance.is_auto()
                && eligible(&seg.net)
                && windows
                    .iter()
                    .any(|w| w.intersects_segment(seg.start, seg.end))
            {
                neighbors.insert(seg.net.clone());
                if neighbors.len() >= limit {
                    break;
                }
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
    let unrouted: Vec<String> = selected
        .iter()
        .filter(|n| !routed.contains(n))
        .cloned()
        .collect();
    let infeasible: Vec<String> = full
        .infeasible
        .into_iter()
        .filter(|n| sel.contains(n.as_str()) && unrouted.contains(n))
        .collect();
    let timeout: Vec<String> = full
        .timeout
        .into_iter()
        .filter(|n| sel.contains(n.as_str()) && unrouted.contains(n))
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
    } else if !infeasible.is_empty()
        && routed.is_empty()
        && timeout.is_empty()
        && partial.is_empty()
    {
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
    let mut ctx = SeqRouteContext::from_board(board, cfg.grid_res_mm);
    execute_negotiation_pass_with_ctx(board, target_nets, cfg, is_repair, &mut ctx)
}

fn execute_negotiation_pass_with_ctx(
    board: &mut BoardState,
    target_nets: &[String],
    cfg: &AutoRouteConfig,
    is_repair: bool,
    ctx: &mut SeqRouteContext,
) -> Result<AutoRouteReport, RouteError> {
    let grid = &ctx.grid;
    let outline = &ctx.outline;
    let all_pads = &ctx.all_pads;
    let net_clr_map = &ctx.net_clr_map;
    let net_id_map = &ctx.net_id_map;
    let mouth_lanes = &ctx.mouth_lanes;
    let bucket_cache = &mut ctx.bucket_cache;
    let scratch = &mut ctx.scratch;

    let mut already_routed = Vec::new();
    let mut jobs: Vec<RouteJob> = Vec::new();
    let mut pre_infeasible: Vec<(String, Vec<String>)> = Vec::new();
    // net -> (routed cluster count, total clusters, unreachable pads)
    let mut partial_jobs: HashMap<String, (usize, usize, Vec<WorldPad>)> = HashMap::new();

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
                    grid,
                    outline,
                    all_pads,
                    net_clr_map,
                    net_id_map,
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
                grid,
                outline,
                all_pads,
                net_clr_map,
                bucket,
                net_name,
                net_id,
                clearance_mm,
                neck_w,
                cand_w,
                &conn.pad_clusters,
            );

            let (mut base_cost, mut via_allowed, base_via_cost, h_min) = precompute_job_costs(
                board,
                grid,
                bucket,
                net_name,
                net_id,
                cand_w,
                via_diam_mm,
                &net_pads,
                corr,
                cfg.default_via_cost,
            );
            apply_pad_mouth_lanes(
                grid,
                mouth_lanes,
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

            let pad_total = conn.pad_clusters.len();
            let mut groups = cluster_reachability_groups(grid, &base_cost, &via_allowed, &clusters);
            let mut largest = groups
                .iter()
                .max_by_key(|g| {
                    let pad_cnt = g.iter().filter(|&&ci| !clusters[ci].is_trunk_only).count();
                    (pad_cnt, g.len())
                })
                .cloned()
                .unwrap_or_default();

            // If a tight corridor + expanded neighbor via-collar disconnected a cluster, retry
            // with only the core pad-mouth collar & track steering so reachability never regresses.
            if largest.len() < clusters.len() && !mouth_lanes.is_empty() {
                let (mut fb_cost, mut fb_via, _, _) = precompute_job_costs(
                    board,
                    grid,
                    bucket,
                    net_name,
                    net_id,
                    cand_w,
                    via_diam_mm,
                    &net_pads,
                    corr,
                    cfg.default_via_cost,
                );
                apply_pad_mouth_lanes(
                    grid,
                    mouth_lanes,
                    net_id,
                    via_diam_mm,
                    cand_w,
                    clearance_mm,
                    false,
                    &mut fb_cost,
                    &mut fb_via,
                );
                let fb_groups = cluster_reachability_groups(grid, &fb_cost, &fb_via, &clusters);
                let fb_largest = fb_groups
                    .iter()
                    .max_by_key(|g| {
                        let pad_cnt = g.iter().filter(|&&ci| !clusters[ci].is_trunk_only).count();
                        (pad_cnt, g.len())
                    })
                    .cloned()
                    .unwrap_or_default();
                let cur_pads = largest
                    .iter()
                    .filter(|&&ci| !clusters[ci].is_trunk_only)
                    .count();
                let fb_pads = fb_largest
                    .iter()
                    .filter(|&&ci| !clusters[ci].is_trunk_only)
                    .count();
                if fb_pads > cur_pads || (fb_pads == cur_pads && fb_largest.len() > largest.len()) {
                    base_cost = fb_cost;
                    via_allowed = fb_via;
                    groups = fb_groups;
                    largest = fb_largest;
                }
            }
            let _ = groups;
            let reached_pads = largest
                .iter()
                .filter(|&&ci| !clusters[ci].is_trunk_only)
                .count();
            if reached_pads == pad_total {
                // Keep all reachable clusters (including floating locked trunks), dropping any
                // unreachable trunk-only orphan so it cannot falsely mark the net infeasible.
                let keep_set: BTreeSet<usize> = largest.iter().copied().collect();
                let kept_clusters: Vec<TerminalCluster> = clusters
                    .into_iter()
                    .enumerate()
                    .filter(|(ci, cl)| !cl.is_trunk_only || keep_set.contains(ci))
                    .map(|(_, cl)| cl)
                    .collect();
                built_job = Some((
                    cand_w,
                    kept_clusters,
                    base_cost,
                    via_allowed,
                    base_via_cost,
                    h_min,
                ));
                break;
            }
            let best_pads = best_partial
                .as_ref()
                .map_or(0, |(g, (_, cls, _, _, _, _))| {
                    g.iter().filter(|&&ci| !cls[ci].is_trunk_only).count()
                });
            if reached_pads >= 2 && reached_pads > best_pads {
                best_partial = Some((
                    largest,
                    (
                        cand_w,
                        clusters,
                        base_cost,
                        via_allowed,
                        base_via_cost,
                        h_min,
                    ),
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
                let total = conn.pad_clusters.len();
                let kept: Vec<TerminalCluster> = clusters
                    .into_iter()
                    .enumerate()
                    .filter(|(ci, _)| in_group.contains(ci))
                    .map(|(_, c)| c)
                    .collect();
                let routed_pads = in_group.iter().filter(|&&ci| ci < total).count();
                partial_jobs.insert(net_name.clone(), (routed_pads, total, unreachable));
                built_job = Some((w, kept, bc, va, bvc, hm));
            }
        }

        let Some((width_mm, clusters, base_cost, via_allowed, base_via_cost, h_min)) = built_job
        else {
            let blockers = describe_unreachable_net(board, all_pads, net_name);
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

    let mut congestion = CongestionMap::new(total_cells, plane_size);
    let mut solutions: Vec<Option<RoutedSolution>> = vec![None; jobs.len()];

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

    type ConflictSignature = (usize, usize, Vec<(usize, usize)>);
    let mut best_snapshot: Option<(usize, f64, Vec<Option<RoutedSolution>>)> = None;
    let mut last_conflict_sig: Option<ConflictSignature> = None;
    let mut stagnant_iters = 0usize;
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
        let mut continuous_conflict_jobs = vec![false; jobs.len()];
        let mut conflict_pairs: Vec<(usize, usize)> = Vec::new();
        if iter == 0 {
            need_reroute.fill(true);
        } else {
            for (ji, sol_opt) in solutions.iter().enumerate() {
                let Some(sol) = sol_opt else {
                    need_reroute[ji] = true;
                    continue;
                };
                // A job's own halo covers its center cells (+1); > 1 means a peer job's halo encroaches!
                if sol.center_track_cells.iter().any(|&idx| {
                    probe_halo_at(
                        grid,
                        &congestion.halo_track,
                        idx,
                        jobs[ji].extra_probe_max_d,
                        jobs[ji].extra_probe_rad_sq_cells,
                    ) > 1
                }) || sol
                    .center_via_cells
                    .iter()
                    .any(|&idx| congestion.halo_via[idx] > 1)
                {
                    need_reroute[ji] = true;
                    conflict_pairs.push((ji, ji));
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
                            continuous_conflict_jobs[i] = true;
                            continuous_conflict_jobs[j] = true;
                            conflict_pairs.push((i, j));
                            bump_continuous_conflict_history(
                                grid,
                                &si.tracks,
                                &si.vias,
                                &sj.tracks,
                                &sj.vias,
                                &mut congestion,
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
            // For high-fanout nets, identify which Steiner branches touch conflicts before
            // un-stamping so clean branches can be preserved (with periodic full reroutes).
            let branch_mask = solutions[ji].as_ref().and_then(|old| {
                if iter == 0
                    || old.subpaths.len() < 3
                    || continuous_conflict_jobs[ji]
                    || stagnant_iters >= 2
                    || iter % 5 == 4
                {
                    return None;
                }
                let ep_d = jobs[ji].extra_probe_max_d;
                let ep_sq = jobs[ji].extra_probe_rad_sq_cells;
                let mask: Vec<bool> = old
                    .subpaths
                    .iter()
                    .map(|sp| {
                        sp.nodes.iter().enumerate().any(|(k, &(l, ix, iy))| {
                            let p_idx = iy * grid.gw + ix;
                            let g_cell = l * plane_size + p_idx;
                            if probe_halo_at(grid, &congestion.halo_track, g_cell, ep_d, ep_sq) > 1
                            {
                                return true;
                            }
                            k > 0 && sp.nodes[k - 1].0 != l && congestion.halo_via[p_idx] > 1
                        })
                    })
                    .collect();
                let hits = mask.iter().filter(|&&b| b).count();
                (hits > 0 && hits < mask.len()).then_some(mask)
            });

            let old_opt = solutions[ji].take();
            if let Some(ref old) = old_opt {
                any_solution_changed = true;
                congestion.unstamp_solution(old);
            }

            let job = &jobs[ji];
            let corr = board.corridor_for_net(&job.net);

            let repaired = match (&old_opt, &branch_mask) {
                (Some(old), Some(mask)) => reroute_conflicted_branches(
                    grid,
                    job,
                    corr,
                    cfg,
                    scratch,
                    &congestion,
                    pressure,
                    &old.subpaths,
                    mask,
                ),
                _ => None,
            };
            let next_sol = repaired.or_else(|| {
                route_single_job(grid, job, corr, cfg, scratch, &congestion, pressure, false)
            });
            if let Some(mut sol) = next_sol {
                any_solution_changed = true;
                materialize_solution_copper(grid, job, &provenance, cfg.lock_routed, &mut sol);
                congestion.stamp_solution(&sol);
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
                let hc = probe_halo_at(grid, &congestion.halo_track, idx, ep_d, ep_sq);
                if hc > 1 {
                    any_conflict = true;
                    congestion.history_track[idx] += 1.4 * ((hc - 1) as f32);
                }
            }
            for &idx in &sol.center_via_cells {
                if congestion.halo_via[idx] > 1 {
                    any_conflict = true;
                    congestion.history_via[idx] += 2.2 * ((congestion.halo_via[idx] - 1) as f32);
                }
            }
        }

        // Remember the best conflict-free subset seen so far: later negotiation rounds can
        // degrade an excellent near-sequential first pass, and the final commit must never be
        // worse than the best intermediate state.
        let mut improved_best = false;
        let (conflict_nets, unrouted_now) = {
            let committed = greedy_conflict_free_subset(board, &jobs, &solutions);
            let len: f64 = committed
                .iter()
                .filter_map(|&ji| solutions[ji].as_ref())
                .flat_map(|sol| sol.tracks.iter().map(TrackSegment::length_mm))
                .sum();
            let better = best_snapshot.as_ref().is_none_or(|(cnt, blen, _)| {
                committed.len() > *cnt || (committed.len() == *cnt && len + 1e-6 < *blen)
            });
            if better {
                improved_best = true;
                best_snapshot = Some((committed.len(), len, solutions.clone()));
            }
            let conflict_nets = jobs.len().saturating_sub(committed.len());
            let unrouted_now = solutions.iter().filter(|s| s.is_none()).count();
            if cfg.progress && jobs.len() > 1 {
                eprintln!(
                    "route-auto: iter {}/{max_iters}: {conflict_nets} conflict(s), {unrouted_now} unrouted",
                    iter + 1
                );
            }
            (conflict_nets, unrouted_now)
        };

        if !any_conflict && !any_solution_changed {
            break;
        }

        if iter > 0 && (any_conflict || unrouted_now > 0) {
            conflict_pairs.sort_unstable();
            conflict_pairs.dedup();
            let sig = (conflict_nets, unrouted_now, conflict_pairs);
            if !improved_best && last_conflict_sig.as_ref() == Some(&sig) {
                stagnant_iters += 1;
            } else {
                stagnant_iters = 0;
                last_conflict_sig = Some(sig);
            }
            if iter >= 6 && stagnant_iters >= 6 {
                if cfg.progress && jobs.len() > 1 {
                    eprintln!(
                        "route-auto: stopping early at iter {}/{max_iters} (stagnant for {stagnant_iters} iterations)",
                        iter + 1
                    );
                }
                break;
            }
        } else {
            stagnant_iters = 0;
            last_conflict_sig = None;
        }

        if !any_conflict && solutions.iter().all(Option::is_some) {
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
    widen_committed_power_trunks(
        board,
        outline,
        all_pads,
        net_clr_map,
        &jobs,
        &committed_indices,
    );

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
                blocked_by: identify_pad_blockers(board, all_pads, p, net),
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

    let empty_congestion = CongestionMap::new(total_cells, plane_size);

    for (ji, job) in jobs.iter().enumerate() {
        if committed_set.contains(&ji) {
            continue;
        }
        let corr = board.corridor_for_net(&job.net);

        if let Some(solo) =
            route_single_job(grid, job, corr, cfg, scratch, &empty_congestion, 0.0, true)
        {
            timeout.push(job.net.clone());
            solo_paths_for_timeout.push((ji, solo));
        } else {
            let blockers = identify_nearby_blockers(board, all_pads, &job.net);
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
            grid,
            &jobs,
            &solutions,
            &committed_indices,
            &solo_paths_for_timeout,
            &congestion.history_track,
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
    } else if !infeasible.is_empty()
        && routed.is_empty()
        && timeout.is_empty()
        && partial.is_empty()
    {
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

#[cfg(test)]
mod tests {
    use super::*;
    use kinection_model::{
        ComponentInstance, ComponentPadBinding, ComponentSide, Contour, DesignRules, FootprintDef,
        LayerStackup, NetDef, PadDef, PadKind, PadRef, PadShape, Placement, PlacementConstraint,
    };
    use std::collections::BTreeMap;

    #[test]
    fn test_find_repair_neighbor_nets_prioritizes_selected_pad_blockers() {
        // Issue #11: >14 unrelated unlocked auto tracks inside the 5 mm bbox must not crowd out
        // the current batch's immediate pad-blocking nets before filtering to `selected_set`.
        let mut board = BoardState::new(
            "blocker_pick",
            LayerStackup::two_layer(1.6),
            DesignRules::jlcpcb_2layer(),
        );
        board.outline.outer = Contour::rect(0.0, 0.0, 30.0, 20.0);
        board.footprints.insert(
            "FP:P".into(),
            FootprintDef {
                footprint_id: "FP:P".into(),
                pads: vec![PadDef {
                    number: "1".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::Rect,
                    local_x: 0.0,
                    local_y: 0.0,
                    local_angle_deg: 0.0,
                    size_w: 0.4,
                    size_h: 0.4,
                    drill_mm: None,
                    layers: vec!["F.Cu".into()],
                }],
                courtyards: vec![vec![(-0.3, -0.3), (0.3, -0.3), (0.3, 0.3), (-0.3, 0.3)]],
                silk_lines: Vec::new(),
                fab_lines: Vec::new(),
                raw_kicad_mod: None,
            },
        );
        for (path, u) in [("A", 10.0), ("B", 20.0)] {
            board.components.push(ComponentInstance {
                uuid: path.into(),
                path: path.into(),
                module_name: "TP".into(),
                refdes: path.into(),
                value: "TP".into(),
                footprint_id: "FP:P".into(),
                mpn: None,
                dnp: false,
                properties: BTreeMap::new(),
                pads: vec![ComponentPadBinding {
                    pad_number: "1".into(),
                    port_name: "1".into(),
                    etype: "passive".into(),
                    net: Some("G[26]".into()),
                }],
                placement: Some(Placement::new(u, 10.0, 0.0, ComponentSide::Front)),
                constraint: PlacementConstraint::Locked,
                block_id: None,
                silk: None,
            });
        }
        board.nets.push(NetDef {
            name: "G[26]".into(),
            width_mm: None,
            clearance_mm: None,
            current: None,
            netclass: None,
            diffpair: None,
            role: NetRole::Signal,
            pads: ["A", "B"]
                .into_iter()
                .map(|c| PadRef {
                    component_path: c.into(),
                    component_ref: c.into(),
                    pad_number: "1".into(),
                    port_name: "1".into(),
                    etype: "passive".into(),
                })
                .collect(),
        });

        let auto_prov = Provenance::Auto {
            group: "auto".into(),
            phase: 1,
        };
        // 18 unrelated unlocked auto tracks crossing the bbox (outside selected_set).
        for k in 0..18 {
            board.tracks.push(TrackSegment {
                id: format!("other_{k}"),
                net: format!("OTHER[{k}]"),
                layer: "F.Cu".into(),
                width_mm: 0.2,
                start: Point2D::new(10.0 + k as f64 * 0.2, 6.0),
                end: Point2D::new(10.0 + k as f64 * 0.2, 14.0),
                provenance: auto_prov.clone(),
                locked: false,
            });
        }
        // Two immediate pad-blocking tracks from the current batch right beside pad A.
        for (idx, net) in ["G[25]", "G[27]"].into_iter().enumerate() {
            let v = if idx == 0 { 9.55 } else { 10.45 };
            board.tracks.push(TrackSegment {
                id: format!("blk_{idx}"),
                net: net.into(),
                layer: "F.Cu".into(),
                width_mm: 0.2,
                start: Point2D::new(9.0, v),
                end: Point2D::new(12.0, v),
                provenance: auto_prov.clone(),
                locked: false,
            });
        }

        let selected: BTreeSet<String> = ["G[25]", "G[26]", "G[27]"]
            .into_iter()
            .map(String::from)
            .collect();
        let exclude: BTreeSet<String> = ["G[26]".to_string()].into_iter().collect();
        let picked = find_repair_neighbor_nets(
            &board,
            &["G[26]".to_string()],
            &[],
            Some(&selected),
            &exclude,
            16,
        );
        assert_eq!(picked, vec!["G[25]".to_string(), "G[27]".to_string()]);
    }
}
