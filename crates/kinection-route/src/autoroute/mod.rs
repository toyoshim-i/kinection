mod bus_channel;
mod diagnostics;
mod diffpair;
mod embed;
mod portal_graph;
mod shove;
mod sketch;
mod steiner;

use self::bus_channel::{pre_route_permuted_bus_channels, pre_route_river_bundles};
use self::diagnostics::{
    build_portal_timeout_bottleneck, describe_narrowest_passage, describe_unreachable_net,
    greedy_conflict_free_subset, identify_nearby_blockers, identify_pad_blockers,
    nearest_components_to_rect,
};
use self::diffpair::route_coupled_diffpairs;
use self::embed::{embed_job_branches, widen_committed_power_trunks, ContinuousRouteEnv};
use self::portal_graph::{
    build_board_portal_graph, build_job_topo_mask, partition_reachable_clusters,
    search_topological_branch, BoardPortalGraph, JobTopoMask, PortalCongestion, TopoBranch,
    TopoEndpointSeed,
};
use self::shove::{prune_redundant_via_detours, try_push_and_shove_route};
use self::steiner::{build_gridless_terminal_clusters, TerminalCluster};
use crate::geom_util::{build_net_clearance_map, copper_sets_conflict, CachedOutline};
use crate::RouteError;
use kinection_model::{
    codes, BoardState, Diagnostic, NetRole, Point2D, Provenance, Rect2D, TrackSegment, Via,
    WorldPad,
};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeSet, HashMap};
use std::time::{Duration, Instant};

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
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub crossing_pairs: Vec<(String, String)>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hint: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NetRouteSummary {
    pub net: String,
    pub routed: bool,
    pub status: String,
    pub length_mm: f64,
    pub via_count: usize,
}

fn default_shove_depth() -> usize {
    6
}

/// Gridless CDT Topological Rubber-Band + Continuous Octilinear Push-and-Shove Autorouter config.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AutoRouteConfig {
    pub net_patterns: Vec<String>,
    pub group_name: String,
    pub phase: u32,
    pub max_iters: usize,
    pub bend_45_cost: f64,
    pub bend_90_cost: f64,
    pub default_via_cost: f64,
    pub ripup_unlocked: bool,
    pub lock_routed: bool,
    /// Maximum recursive continuous Push-and-Shove cascade depth (`0` disables shoving).
    #[serde(default = "default_shove_depth")]
    pub shove_depth: usize,
    /// Optional wall-clock time budget in seconds.
    #[serde(default)]
    pub max_seconds: Option<f64>,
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
            max_iters: 40,
            bend_45_cost: 0.35,
            bend_90_cost: 1.20,
            default_via_cost: 12.0,
            ripup_unlocked: false,
            lock_routed: false,
            shove_depth: default_shove_depth(),
            max_seconds: None,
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
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub partial: Vec<PartialNetInfo>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct UnreachablePad {
    pub pad: String,
    pub location: Point2D,
    pub blocked_by: Vec<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PartialNetInfo {
    pub net: String,
    pub routed_clusters: usize,
    pub total_clusters: usize,
    pub unreachable_pads: Vec<UnreachablePad>,
}

#[derive(Debug, Clone)]
struct RouteJob {
    net: String,
    net_id: i32,
    /// Routing priority tier (`0` = critical/max-length/skew/crystal, `1` = wide power, `2` = standard signals/buses, #33).
    priority_tier: u8,
    nominal_width_mm: f64,
    min_width_mm: f64,
    width_mm: f64,
    clearance_mm: f64,
    via_diam_mm: f64,
    via_drill_mm: f64,
    portal_pitch_mm: f32,
    skew_slack_mm: f64,
    mask: JobTopoMask,
    clusters: Vec<TerminalCluster>,
    pad_clusters: Vec<Vec<WorldPad>>,
    pads: Vec<WorldPad>,
}

#[derive(Debug, Clone, Default)]
struct RoutedSolution {
    branches: Vec<TopoBranch>,
    tracks: Vec<TrackSegment>,
    vias: Vec<Via>,
    tap_points: Vec<(String, Point2D)>,
    bbox: Rect2D,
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

    let started = Instant::now();
    let deadline = cfg
        .max_seconds
        .filter(|&s| s > 0.0)
        .map(|s| started + Duration::from_secs_f64(s));

    let selected_set: BTreeSet<String> = selected.iter().cloned().collect();
    board
        .tracks
        .retain(|t| !(selected_set.contains(&t.net) && !t.locked && t.provenance.is_auto()));
    board
        .vias
        .retain(|v| !(selected_set.contains(&v.net) && !v.locked && v.provenance.is_auto()));

    let dp_outcome = route_coupled_diffpairs(board, &selected_set, cfg, deadline);
    let coupled_dp_nets = dp_outcome.routed_nets;
    let strict_failed_dp_nets = dp_outcome.failed_strict_nets;

    let mut result = execute_gridless_pass(
        board,
        &selected,
        &strict_failed_dp_nets,
        cfg,
        false,
        deadline,
    )?;
    if !dp_outcome.diagnostics.is_empty() {
        let mut combined_diags = dp_outcome.diagnostics;
        combined_diags.extend(result.diagnostics);
        result.diagnostics = combined_diags;
    }

    if cfg.ripup_unlocked
        && !result.unrouted.is_empty()
        && deadline.is_none_or(|d| Instant::now() < d)
    {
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
                .filter(|n| {
                    !strict_failed_dp_nets.contains(*n)
                        && (!coupled_dp_nets.contains(*n) || result.unrouted.contains(*n))
                })
                .cloned()
                .collect();
            backup_board
                .tracks
                .retain(|t| !(comb_set.contains(&t.net) && !t.locked && t.provenance.is_auto()));
            backup_board
                .vias
                .retain(|v| !(comb_set.contains(&v.net) && !v.locked && v.provenance.is_auto()));

            let repair_res = execute_gridless_pass(
                &mut backup_board,
                &combined,
                &strict_failed_dp_nets,
                cfg,
                true,
                deadline,
            )?;
            if repair_res.unrouted.len() < result.unrouted.len() {
                *board = backup_board;
                let mut filtered = filter_report_to_selected(board, repair_res, &selected);
                for d in &result.diagnostics {
                    if d.code == codes::DIFFPAIR_SKEW_EXCEEDED
                        || (d.code == codes::ROUTE_INFEASIBLE
                            && d.nets.iter().any(|n| strict_failed_dp_nets.contains(n)))
                    {
                        filtered.diagnostics.push(d.clone());
                    }
                }
                result = filtered;
            }
        }
    }

    Ok(result)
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
            windows.push(bb.expand(5.5));
        }
    }
    // Protect coupled diffpair nets from single-net ripup so earlier-phase coupled diffpairs
    // are never torn apart into uncoupled single-ended traces!
    let dp_protected: BTreeSet<&str> = board
        .rules
        .diffpairs
        .iter()
        .flat_map(|dp| [dp.pos_net.as_str(), dp.neg_net.as_str()])
        .collect();
    let mut neighbors = BTreeSet::new();
    for seg in &board.tracks {
        if !seg.locked
            && seg.provenance.is_auto()
            && !already_selected.contains(&seg.net)
            && !dp_protected.contains(seg.net.as_str())
            && windows
                .iter()
                .any(|w| w.intersects_segment(seg.start, seg.end))
        {
            neighbors.insert(seg.net.clone());
            if neighbors.len() >= 16 {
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
    let partial: Vec<PartialNetInfo> = full
        .partial
        .into_iter()
        .filter(|p| sel.contains(p.net.as_str()))
        .collect();

    let mut net_summaries = Vec::with_capacity(selected.len());
    for name in selected {
        let conn = board.net_connectivity(name);
        let is_routed = conn.is_fully_routed();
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

/// Multi-terminal OSMT / Steiner topological branch router over `BoardPortalGraph`:
/// Connects all required (`!is_trunk_only`) pad clusters while tapping into optional floating
/// locked trunks (`is_trunk_only`) whenever they offer a closer spine, and allowing later branches
/// to T-tap anywhere along earlier branches of the same net!
fn route_job_topological(
    pgraph: &BoardPortalGraph,
    congestion: &PortalCongestion,
    job: &RouteJob,
    pressure: f32,
) -> Option<Vec<TopoBranch>> {
    let req_indices: Vec<usize> = job
        .clusters
        .iter()
        .enumerate()
        .filter(|(_, c)| !c.is_trunk_only)
        .map(|(i, _)| i)
        .collect();
    if req_indices.len() < 2 {
        return Some(Vec::new());
    }

    let first_ci = req_indices[0];
    let mut tree_seeds: Vec<TopoEndpointSeed> = job.clusters[first_ci].seeds.clone();
    let mut tree_bbox: Rect2D = job.clusters[first_ci].bbox;

    let mut rem_req: Vec<usize> = req_indices[1..].to_vec();
    let mut rem_trunks: Vec<usize> = job
        .clusters
        .iter()
        .enumerate()
        .filter(|(_, c)| c.is_trunk_only)
        .map(|(i, _)| i)
        .collect();

    let mut branches: Vec<TopoBranch> = Vec::with_capacity(rem_req.len() + 1);

    while !rem_req.is_empty() {
        let (req_pos, &best_req_ci) = rem_req
            .iter()
            .enumerate()
            .min_by(|(_, a), (_, b)| {
                tree_bbox
                    .dist_to_rect(job.clusters[**a].bbox)
                    .total_cmp(&tree_bbox.dist_to_rect(job.clusters[**b].bbox))
            })
            .unwrap();
        let req_dist = tree_bbox.dist_to_rect(job.clusters[best_req_ci].bbox);

        // Check if an unused floating locked trunk (`is_trunk_only`) sits significantly closer to
        // `tree_bbox` AND bridges toward `best_req_ci`!
        let trunk_pick = rem_trunks
            .iter()
            .enumerate()
            .filter(|(_, &ti)| {
                let d_to_tree = tree_bbox.dist_to_rect(job.clusters[ti].bbox);
                let d_to_goal = job.clusters[ti]
                    .bbox
                    .dist_to_rect(job.clusters[best_req_ci].bbox);
                d_to_tree + d_to_goal + 1.5 < req_dist
            })
            .min_by(|(_, a), (_, b)| {
                tree_bbox
                    .dist_to_rect(job.clusters[**a].bbox)
                    .total_cmp(&tree_bbox.dist_to_rect(job.clusters[**b].bbox))
            })
            .map(|(pos, &ci)| (pos, ci));

        let target_ci = if let Some((t_pos, t_ci)) = trunk_pick {
            rem_trunks.swap_remove(t_pos);
            t_ci
        } else {
            rem_req.swap_remove(req_pos);
            best_req_ci
        };

        let target_cl = &job.clusters[target_ci];
        let br = search_topological_branch(
            pgraph,
            &job.mask,
            congestion,
            job.net_id,
            job.width_mm,
            job.portal_pitch_mm,
            &tree_seeds,
            &target_cl.seeds,
            target_cl.bbox,
            pressure,
        )?;

        // Add intermediate triangle centroids & vias of `br` as Steiner T-tap seeds for subsequent terminals!
        for run in &br.runs {
            for &ti in &run.tri_chain {
                let c_pt = pgraph.layers[run.layer].mesh.triangles[ti].centroid;
                tree_bbox = tree_bbox.union(Rect2D::new(c_pt.u, c_pt.v, c_pt.u, c_pt.v));
                tree_seeds.push(TopoEndpointSeed {
                    layer: run.layer,
                    tri_idx: ti,
                    exact_anchor: c_pt,
                    launch_pt: c_pt,
                    escape_width: None,
                    is_steiner_tap: true,
                });
            }
        }
        tree_seeds.extend(target_cl.seeds.iter().cloned());
        tree_bbox = tree_bbox.union(target_cl.bbox);
        branches.push(br);
    }

    Some(branches)
}

fn compute_skew_slack_nets(board: &BoardState, all_pads: &[WorldPad]) -> HashMap<String, f64> {
    let mut short_skew_nets: HashMap<String, f64> = HashMap::new();
    for sg in &board.rules.skew_groups {
        let nets = board.select_nets(&sg.nets);
        if nets.len() < 2 {
            continue;
        }
        let spans: Vec<(String, f64)> = nets
            .into_iter()
            .map(|n| {
                let pts: Vec<Point2D> = all_pads
                    .iter()
                    .filter(|p| p.net.as_deref() == Some(n.as_str()))
                    .map(|p| p.center)
                    .collect();
                let sp = Rect2D::from_points(&pts).map_or(0.0, |r| r.width() + r.height());
                (n, sp)
            })
            .collect();
        let max_sp = spans.iter().map(|s| s.1).fold(0.0_f64, f64::max);
        for (n, sp) in spans {
            let deficit = max_sp - sp;
            if deficit > sg.max_skew_mm * 0.5 && deficit > 0.25 {
                let (w, c) = board.find_net(&n).map_or(
                    (
                        board.rules.default_netclass.track_width_mm,
                        board.rules.default_netclass.clearance_mm,
                    ),
                    |nd| {
                        (
                            board.rules.effective_width(nd),
                            board.rules.effective_clearance(nd),
                        )
                    },
                );
                // Reserve lateral meander space (`>= 1.5 * width + clearance`, capped to stay routable)
                let slack = (w * 1.5 + c).clamp(0.45, 1.80);
                short_skew_nets
                    .entry(n)
                    .and_modify(|v| *v = v.max(slack))
                    .or_insert(slack);
            }
        }
    }
    short_skew_nets
}

fn execute_gridless_pass(
    board: &mut BoardState,
    target_nets: &[String],
    strict_failed_dp_nets: &BTreeSet<String>,
    cfg: &AutoRouteConfig,
    is_repair: bool,
    deadline: Option<Instant>,
) -> Result<AutoRouteReport, RouteError> {
    let outline = CachedOutline::from_board_outline(&board.outline);
    let all_pads = board.world_pads();
    let net_clr_map = build_net_clearance_map(board);
    let fixed_tracks = board.tracks.clone();
    let fixed_vias = board.vias.clone();

    let mut net_id_map: HashMap<String, i32> = HashMap::with_capacity(board.nets.len());
    for (idx, net) in board.nets.iter().enumerate() {
        net_id_map.insert(net.name.clone(), (idx + 1) as i32);
    }

    let pgraph = build_board_portal_graph(board, &outline, &all_pads, &net_clr_map, &net_id_map);
    let env = ContinuousRouteEnv::new(
        board,
        &pgraph,
        &outline,
        &all_pads,
        &net_clr_map,
        &fixed_tracks,
        &fixed_vias,
    );

    let short_skew_nets = compute_skew_slack_nets(board, &all_pads);
    let base_signal_w = board
        .rules
        .default_netclass
        .track_width_mm
        .max(board.rules.min_track_width_mm);

    // Precompute criticality-ordered routing tiers (#33):
    // Tier 0 = max_lengths / skew_groups / crystal oscillator nets; Tier 1 = wide power; Tier 2 = signals/buses.
    let mut critical_nets: BTreeSet<String> = BTreeSet::new();
    for ml in &board.rules.max_lengths {
        critical_nets.extend(board.select_nets(&ml.nets));
    }
    for sg in &board.rules.skew_groups {
        critical_nets.extend(board.select_nets(&sg.nets));
    }
    for comp in &board.components {
        let pfx: String = comp
            .refdes
            .trim()
            .chars()
            .take_while(|c| c.is_ascii_alphabetic())
            .collect::<String>()
            .to_ascii_uppercase();
        let fp_u = comp.footprint_id.to_ascii_uppercase();
        let is_xtal = (2..=4).contains(&comp.pads.len())
            && (matches!(pfx.as_str(), "Y" | "X" | "XTAL")
                || fp_u.contains("CRYSTAL")
                || fp_u.contains("XTAL")
                || fp_u.contains("RESONATOR"));
        if is_xtal {
            for p in &comp.pads {
                if let Some(n) = &p.net {
                    if board
                        .find_net(n)
                        .is_some_and(|nd| nd.role != NetRole::Pour && nd.pads.len() <= 5)
                    {
                        critical_nets.insert(n.clone());
                    }
                }
            }
        }
    }

    let mut already_routed = Vec::new();
    let mut jobs: Vec<RouteJob> = Vec::new();
    let mut pre_infeasible: Vec<(String, Vec<String>)> = Vec::new();
    let mut partial_jobs: HashMap<String, (usize, usize, Vec<WorldPad>)> = HashMap::new();
    let mut pre_timeout: Vec<String> = Vec::new();

    enum NetPrepOutcome {
        Skip,
        AlreadyRouted(String),
        Timeout(String),
        Infeasible(String, Vec<String>),
        Ready(Box<RouteJob>, Option<(String, usize, usize, Vec<WorldPad>)>),
    }

    let prep_one_net = |net_name: &String| -> NetPrepOutcome {
        if strict_failed_dp_nets.contains(net_name) {
            return NetPrepOutcome::Infeasible(
                net_name.clone(),
                vec!["coupled diffpair routing failed under max_uncoupled_mm = 0".to_string()],
            );
        }
        let Some(net_def) = board.find_net(net_name) else {
            return NetPrepOutcome::Skip;
        };
        let conn = board.net_connectivity(net_name);
        if conn.is_fully_routed() {
            return NetPrepOutcome::AlreadyRouted(net_name.clone());
        }
        if deadline.is_some_and(|d| Instant::now() >= d) {
            return NetPrepOutcome::Timeout(net_name.clone());
        }
        if conn.placed_pads < 2 || conn.pad_clusters.len() < 2 {
            return NetPrepOutcome::Infeasible(
                net_name.clone(),
                vec!["unplaced component pads".to_string()],
            );
        }

        let nominal_width_mm = board.rules.effective_width(net_def);
        let min_width_mm = board.rules.effective_min_width(net_def);
        let has_explicit_min_w = net_def
            .netclass
            .as_deref()
            .and_then(|nc| board.rules.netclasses.get(nc))
            .and_then(|r| r.min_width_mm)
            .is_some();
        let clearance_mm = board.rules.effective_clearance(net_def);
        let (via_diam_mm, via_drill_mm) = board.rules.effective_via(net_def);
        let net_id = *net_id_map.get(net_name).unwrap_or(&0);
        let corr = board.corridor_for_net(net_name);
        let net_pads: Vec<WorldPad> = all_pads
            .iter()
            .filter(|p| p.net.as_deref() == Some(net_name.as_str()))
            .cloned()
            .collect();

        // Always attempt full `nominal_width_mm` FIRST (relying on `steiner.rs` fine-pitch
        // pad-entry neckdown!) so wide power trunks reserve real trunk space against signal nets,
        // then step cleanly down to `floor_w` (strictly `>= min_width_mm`) if needed (#32).
        let floor_w = if has_explicit_min_w {
            min_width_mm
        } else {
            base_signal_w.min(nominal_width_mm).max(min_width_mm)
        };
        let mut candidate_widths = vec![nominal_width_mm];
        if nominal_width_mm > floor_w + 1e-4 {
            for frac in [0.75, 0.50, 0.30] {
                let mid_w = kinection_model::round4(floor_w + (nominal_width_mm - floor_w) * frac);
                if mid_w < nominal_width_mm - 0.02
                    && mid_w > floor_w + 0.02
                    && !candidate_widths.iter().any(|&w| (w - mid_w).abs() < 0.02)
                {
                    candidate_widths.push(mid_w);
                }
            }
            candidate_widths.push(floor_w);
        }

        let mut built: Option<(f64, Vec<TerminalCluster>, JobTopoMask)> = None;
        let mut best_partial: Option<(Vec<usize>, f64, Vec<TerminalCluster>, JobTopoMask)> = None;
        let mut last_failed_mask: Option<(f64, JobTopoMask)> = None;

        for &cand_w in &candidate_widths {
            if deadline.is_some_and(|d| Instant::now() >= d) {
                return NetPrepOutcome::Timeout(net_name.clone());
            }
            let neck_w = if has_explicit_min_w {
                min_width_mm.min(cand_w).min(nominal_width_mm)
            } else {
                base_signal_w.min(cand_w).min(nominal_width_mm)
            };
            let clusters = build_gridless_terminal_clusters(
                board,
                &pgraph,
                &outline,
                &all_pads,
                &net_clr_map,
                net_name,
                clearance_mm,
                neck_w,
                cand_w,
                &conn.pad_clusters,
            );
            let pad_cluster_count = conn.pad_clusters.len();
            let req_cluster_tris: Vec<Vec<(usize, usize)>> = clusters[..pad_cluster_count]
                .iter()
                .map(|c| c.seeds.iter().map(|s| (s.layer, s.tri_idx)).collect())
                .collect();

            let mut best_mask_and_group: Option<(JobTopoMask, Vec<usize>)> = None;
            for expand_collar in [true, false] {
                let mask = build_job_topo_mask(
                    board,
                    &pgraph,
                    &outline,
                    &all_pads,
                    &net_clr_map,
                    &fixed_tracks,
                    &fixed_vias,
                    net_name,
                    net_id,
                    &net_pads,
                    cand_w,
                    clearance_mm,
                    via_diam_mm,
                    via_drill_mm,
                    corr,
                    cfg.default_via_cost,
                    expand_collar,
                );
                let groups = partition_reachable_clusters(&pgraph, &mask, &req_cluster_tris);
                let largest = groups
                    .into_iter()
                    .max_by_key(|g| g.len())
                    .unwrap_or_default();
                let take = best_mask_and_group
                    .as_ref()
                    .is_none_or(|(_, prev_g)| largest.len() > prev_g.len());
                if take {
                    let done = largest.len() == pad_cluster_count;
                    best_mask_and_group = Some((mask, largest));
                    if done {
                        break;
                    }
                }
            }

            let (mask, largest) = best_mask_and_group.unwrap();
            if largest.len() == pad_cluster_count {
                built = Some((cand_w, clusters, mask));
                break;
            }
            if largest.len() >= 2
                && best_partial
                    .as_ref()
                    .is_none_or(|(g, _, _, _)| largest.len() > g.len())
            {
                best_partial = Some((largest, cand_w, clusters, mask));
            } else {
                last_failed_mask = Some((cand_w, mask));
            }
        }

        let mut partial_entry: Option<(String, usize, usize, Vec<WorldPad>)> = None;
        if built.is_none() {
            if let Some((group, cand_w, clusters, mask)) = best_partial.take() {
                let in_group: BTreeSet<usize> = group.iter().copied().collect();
                let mut unreachable = Vec::new();
                for (ci, pads) in conn.pad_clusters.iter().enumerate() {
                    if !in_group.contains(&ci) {
                        unreachable.extend(pads.iter().cloned());
                    }
                }
                let total_req = conn.pad_clusters.len();
                let kept: Vec<TerminalCluster> = clusters
                    .into_iter()
                    .enumerate()
                    .filter(|(ci, c)| c.is_trunk_only || in_group.contains(ci))
                    .map(|(_, c)| c)
                    .collect();
                partial_entry = Some((net_name.clone(), group.len(), total_req, unreachable));
                built = Some((cand_w, kept, mask));
            }
        }

        let Some((width_mm, clusters, mask)) = built else {
            let mut blockers = describe_unreachable_net(board, &all_pads, net_name);
            if let Some((tried_w, failed_mask)) = last_failed_mask {
                let dummy_job = RouteJob {
                    net: net_name.clone(),
                    net_id,
                    priority_tier: 0,
                    nominal_width_mm,
                    min_width_mm: floor_w,
                    width_mm: tried_w,
                    clearance_mm,
                    via_diam_mm,
                    via_drill_mm,
                    portal_pitch_mm: (tried_w + clearance_mm) as f32,
                    skew_slack_mm: 0.0,
                    mask: failed_mask,
                    clusters: Vec::new(),
                    pad_clusters: Vec::new(),
                    pads: net_pads,
                };
                if let Some((layer, pt, avail, req)) =
                    describe_narrowest_passage(&pgraph, &dummy_job)
                {
                    blockers.push(format!(
                        "narrowest gap {avail:.2} mm on {layer} at ({:.2}, {:.2}) < required {req:.2} mm (min width {tried_w:.2} mm + 2*clr {clearance_mm:.2} mm)",
                        pt.u, pt.v
                    ));
                }
            }
            return NetPrepOutcome::Infeasible(net_name.clone(), blockers);
        };

        let skew_slack_mm = short_skew_nets.get(net_name).copied().unwrap_or(0.0);
        let priority_tier = if critical_nets.contains(net_name) {
            0
        } else if nominal_width_mm > base_signal_w + 1e-4 || net_def.role == NetRole::Power {
            1
        } else {
            2
        };

        NetPrepOutcome::Ready(
            Box::new(RouteJob {
                net: net_name.clone(),
                net_id,
                priority_tier,
                nominal_width_mm,
                min_width_mm: floor_w,
                width_mm,
                clearance_mm,
                via_diam_mm,
                via_drill_mm,
                portal_pitch_mm: (width_mm + clearance_mm + skew_slack_mm) as f32,
                skew_slack_mm,
                mask,
                clusters,
                pad_clusters: conn.pad_clusters,
                pads: net_pads,
            }),
            partial_entry,
        )
    };

    // Build per-net topological masks in parallel across CPU cores while preserving exact
    // deterministic input ordering (#34).
    let n_threads = std::thread::available_parallelism()
        .map(|n| n.get())
        .unwrap_or(1)
        .min(target_nets.len().max(1));
    let prep_outcomes: Vec<NetPrepOutcome> = if n_threads >= 2 && target_nets.len() >= 4 {
        let chunk_size = target_nets.len().div_ceil(n_threads);
        std::thread::scope(|s| {
            let handles: Vec<_> = target_nets
                .chunks(chunk_size)
                .map(|chunk| {
                    s.spawn(|| {
                        chunk
                            .iter()
                            .map(&prep_one_net)
                            .collect::<Vec<NetPrepOutcome>>()
                    })
                })
                .collect();
            let mut merged = Vec::with_capacity(target_nets.len());
            for h in handles {
                merged.extend(h.join().expect("route-auto net prep worker panicked"));
            }
            merged
        })
    } else {
        target_nets.iter().map(&prep_one_net).collect()
    };

    for outcome in prep_outcomes {
        match outcome {
            NetPrepOutcome::Skip => {}
            NetPrepOutcome::AlreadyRouted(n) => already_routed.push(n),
            NetPrepOutcome::Timeout(n) => pre_timeout.push(n),
            NetPrepOutcome::Infeasible(n, blockers) => pre_infeasible.push((n, blockers)),
            NetPrepOutcome::Ready(job, partial_entry) => {
                if let Some((n, ok_c, tot_c, unr)) = partial_entry {
                    partial_jobs.insert(n, (ok_c, tot_c, unr));
                }
                jobs.push(*job);
            }
        }
    }

    // Critical nets first, then wide power nets, then signals/buses (preserving caller bus order within each tier, #33)!
    jobs.sort_by(|a, b| {
        a.priority_tier
            .cmp(&b.priority_tier)
            .then_with(|| b.width_mm.total_cmp(&a.width_mm))
    });

    let provenance = Provenance::Auto {
        group: if is_repair {
            format!("{}:repair", cfg.group_name)
        } else {
            cfg.group_name.clone()
        },
        phase: cfg.phase,
    };

    let mut solutions: Vec<Option<RoutedSolution>> = vec![None; jobs.len()];
    let mut fixed_infeasible: Vec<bool> = vec![false; jobs.len()];

    // Fast single-layer River Routing pre-stage for crossing-free parallel buses (#34),
    // followed by the 2-layer orthogonal channel stage for permuted fine-pitch buses (#31).
    let river_seeded = pre_route_river_bundles(
        &env,
        &jobs,
        &mut solutions,
        &fixed_infeasible,
        cfg,
        &provenance,
        deadline,
    );
    if cfg.progress && river_seeded > 0 {
        eprintln!("route-auto: river-routing stage pre-routed {river_seeded} net(s)");
    }

    let bus_seeded = if deadline.is_some_and(|d| Instant::now() >= d) {
        0
    } else {
        pre_route_permuted_bus_channels(
            &env,
            &jobs,
            &mut solutions,
            &fixed_infeasible,
            cfg,
            &provenance,
        )
    };
    if cfg.progress && bus_seeded > 0 {
        eprintln!("route-auto: global bus channel stage pre-routed {bus_seeded} net(s)");
    }

    let mut congestion = PortalCongestion::new(&pgraph);
    // Global Topological Pre-Sketch: stamp every unseeded job's initial CDT portal & via flow
    // before geometric embedding on `iter == 0` so River-Routing portal lane partitioning
    // (`sketch.rs`) sees the entire multi-net bus simultaneously!
    let mut pre_sketched: Vec<Option<Vec<TopoBranch>>> = vec![None; jobs.len()];
    if jobs.len() >= 2 {
        for (ji, job) in jobs.iter().enumerate() {
            if solutions[ji].is_some() {
                continue;
            }
            if deadline.is_some_and(|d| Instant::now() >= d) {
                break;
            }
            if let Some(brs) = route_job_topological(&pgraph, &congestion, job, 2.5) {
                congestion.stamp_branches(&pgraph, ji, job.portal_pitch_mm, &brs);
                pre_sketched[ji] = Some(brs);
            }
        }
    }

    let empty_congestion = PortalCongestion::new(&pgraph);
    let empty_sols: Vec<Option<RoutedSolution>> = vec![None; jobs.len()];
    let max_iters = if jobs.is_empty() {
        0
    } else {
        cfg.max_iters.max(1)
    };
    let mut iterations_used = 0usize;
    let mut best_snapshot: Option<(usize, f64, Vec<Option<RoutedSolution>>)> = None;
    let mut no_improve_iters = 0usize;
    let mut stagnated = false;

    for iter in 0..max_iters {
        if iter > 0 && deadline.is_some_and(|d| Instant::now() >= d) {
            break;
        }
        iterations_used = iter + 1;
        let pressure = if iter == 0 {
            16.0_f32
        } else {
            (2.2_f32 * (1.30_f32).powi(iter as i32)).min(72.0)
        };

        let mut need_reroute = vec![false; jobs.len()];
        if iter == 0 {
            for (ji, flag) in need_reroute.iter_mut().enumerate() {
                *flag = solutions[ji].is_none() && !fixed_infeasible[ji];
            }
        } else {
            for (ji, sol_opt) in solutions.iter().enumerate() {
                if fixed_infeasible[ji] {
                    continue;
                }
                if sol_opt.is_none() {
                    need_reroute[ji] = true;
                    // Also rip up & penalize nearby peer solutions around `ji`'s terminals so
                    // conflict-free early peers cannot stay frozen while starving `ji`!
                    let pts: Vec<Point2D> = jobs[ji].pads.iter().map(|p| p.center).collect();
                    if let Some(j_bb) = Rect2D::from_points(&pts) {
                        for pad_pt in &pts {
                            for li in 0..pgraph.layers.len() {
                                congestion.bump_conflict_point(&pgraph, li, *pad_pt, 2.2);
                            }
                        }
                        for (pj, p_opt) in solutions.iter().enumerate() {
                            if pj != ji && !fixed_infeasible[pj] {
                                if let Some(psol) = p_opt {
                                    if psol.bbox.expand(2.0).intersects(j_bb.expand(2.0)) {
                                        need_reroute[pj] = true;
                                    }
                                }
                            }
                        }
                    }
                }
            }
            for i in 0..jobs.len() {
                for j in (i + 1)..jobs.len() {
                    if let (Some(si), Some(sj)) = (&solutions[i], &solutions[j]) {
                        if si.bbox.expand(1.0).intersects(sj.bbox)
                            && copper_sets_conflict(
                                board,
                                &si.tracks,
                                &si.vias,
                                jobs[i].clearance_mm,
                                &sj.tracks,
                                &sj.vias,
                                jobs[j].clearance_mm,
                            )
                        {
                            need_reroute[i] = true;
                            need_reroute[j] = true;
                            bump_pair_conflict_portals(&pgraph, si, sj, &mut congestion);
                        }
                    }
                }
            }
        }

        if !need_reroute.iter().any(|&b| b) {
            break;
        }

        let mut any_changed = false;
        let total_reroute = need_reroute.iter().filter(|&&b| b).count();
        let mut done_reroute = 0usize;
        let mut last_progress = Instant::now();
        for ji in 0..jobs.len() {
            if !need_reroute[ji] || fixed_infeasible[ji] {
                continue;
            }
            if (iter > 0 || ji > 0) && deadline.is_some_and(|d| Instant::now() >= d) {
                break;
            }
            done_reroute += 1;
            if cfg.progress && last_progress.elapsed() >= std::time::Duration::from_secs(2) {
                eprintln!(
                    "route-auto: iter {}/{} net {}/{} ({})",
                    iter + 1,
                    max_iters,
                    done_reroute,
                    total_reroute,
                    jobs[ji].net
                );
                last_progress = Instant::now();
            }

            if let Some(pre) = pre_sketched[ji].take() {
                congestion.unstamp_branches(ji, &pre);
            }
            if let Some(old) = solutions[ji].take() {
                any_changed = true;
                congestion.unstamp_branches(ji, &old.branches);
            }

            // 1. Try direct conflict-free topological + continuous octilinear route around existing peers
            let mut placed_clean = false;
            if let Some(branches) = route_job_topological(&pgraph, &congestion, &jobs[ji], pressure)
            {
                if let Some(clean_sol) = embed_job_branches(
                    &env,
                    &congestion,
                    &jobs,
                    &solutions,
                    ji,
                    &branches,
                    cfg,
                    &provenance,
                    pressure,
                    true,
                ) {
                    congestion.stamp_branches(
                        &pgraph,
                        ji,
                        jobs[ji].portal_pitch_mm,
                        &clean_sol.branches,
                    );
                    solutions[ji] = Some(clean_sol);
                    any_changed = true;
                    placed_clean = true;
                }
            }

            // 2. If blocked by unlocked peers, run Continuous Geometric Push-and-Shove (`shove.rs`)!
            let run_pns = iter <= 4 || iter % 2 == 0;
            if !placed_clean && run_pns {
                let mut local_cfg = cfg.clone();
                if iter > 2 {
                    local_cfg.shove_depth = cfg.shove_depth.min(3);
                }
                if try_push_and_shove_route(
                    &env,
                    &mut congestion,
                    &jobs,
                    &mut solutions,
                    ji,
                    &local_cfg,
                    &provenance,
                ) {
                    any_changed = true;
                    placed_clean = true;
                }
            }

            // 3. Otherwise place negotiated-congestion route (`forbid_peer_conflicts = false`)
            //    so Topological PathFinder builds historical portal pressure across competing nets!
            if !placed_clean {
                if let Some(branches) =
                    route_job_topological(&pgraph, &congestion, &jobs[ji], pressure)
                {
                    if let Some(neg_sol) = embed_job_branches(
                        &env,
                        &congestion,
                        &jobs,
                        &solutions,
                        ji,
                        &branches,
                        cfg,
                        &provenance,
                        pressure,
                        false,
                    ) {
                        congestion.stamp_branches(
                            &pgraph,
                            ji,
                            jobs[ji].portal_pitch_mm,
                            &neg_sol.branches,
                        );
                        solutions[ji] = Some(neg_sol);
                        any_changed = true;
                    }
                }
            }

            // 4. Geometric width fallback down to `job.min_width_mm` (#32):
            //    Distinguish fixed-obstacle width bottlenecks (where even solo routing against
            //    fixed obstacles alone fails at `width_mm` -> narrow immediately on `iter == 0`)
            //    from negotiable peer congestion (where solo routing succeeds at `width_mm` ->
            //    preserve full nominal width while PathFinder negotiates peers, falling back
            //    only if still blocked after `iter >= 5`)!
            let mut solo_failed_at_cur_w = false;
            if solutions[ji].is_none() {
                let solo_cur = route_job_topological(&pgraph, &empty_congestion, &jobs[ji], 0.0)
                    .and_then(|brs| {
                        embed_job_branches(
                            &env,
                            &empty_congestion,
                            &jobs,
                            &empty_sols,
                            ji,
                            &brs,
                            cfg,
                            &provenance,
                            0.0,
                            true,
                        )
                    });
                solo_failed_at_cur_w = solo_cur.is_none();
            }

            if solutions[ji].is_none()
                && jobs[ji].width_mm > jobs[ji].min_width_mm + 1e-4
                && (solo_failed_at_cur_w || iter >= 5)
            {
                let cur_w = jobs[ji].width_mm;
                let floor_w = jobs[ji].min_width_mm;
                let mut fallback_widths: Vec<f64> = Vec::new();
                for frac in [0.65, 0.35] {
                    let mw = kinection_model::round4(floor_w + (cur_w - floor_w) * frac);
                    if mw < cur_w - 0.02 && mw > floor_w + 0.02 {
                        fallback_widths.push(mw);
                    }
                }
                fallback_widths.push(floor_w);
                let orig_job = jobs[ji].clone();
                let corr = board.corridor_for_net(&orig_job.net);
                let mut narrowed_ok = false;
                for cand_w in fallback_widths {
                    if deadline.is_some_and(|d| Instant::now() >= d) {
                        break;
                    }
                    let neck_w = orig_job.min_width_mm.min(cand_w);
                    let clusters = build_gridless_terminal_clusters(
                        board,
                        &pgraph,
                        &outline,
                        &all_pads,
                        &net_clr_map,
                        &orig_job.net,
                        orig_job.clearance_mm,
                        neck_w,
                        cand_w,
                        &orig_job.pad_clusters,
                    );
                    let mask = build_job_topo_mask(
                        board,
                        &pgraph,
                        &outline,
                        &all_pads,
                        &net_clr_map,
                        &fixed_tracks,
                        &fixed_vias,
                        &orig_job.net,
                        orig_job.net_id,
                        &orig_job.pads,
                        cand_w,
                        orig_job.clearance_mm,
                        orig_job.via_diam_mm,
                        orig_job.via_drill_mm,
                        corr,
                        cfg.default_via_cost,
                        false,
                    );
                    jobs[ji].width_mm = cand_w;
                    jobs[ji].portal_pitch_mm =
                        (cand_w + orig_job.clearance_mm + orig_job.skew_slack_mm) as f32;
                    jobs[ji].clusters = clusters;
                    jobs[ji].mask = mask;

                    if let Some(brs) =
                        route_job_topological(&pgraph, &congestion, &jobs[ji], pressure)
                    {
                        if let Some(sol) = embed_job_branches(
                            &env,
                            &congestion,
                            &jobs,
                            &solutions,
                            ji,
                            &brs,
                            cfg,
                            &provenance,
                            pressure,
                            true,
                        )
                        .or_else(|| {
                            embed_job_branches(
                                &env,
                                &congestion,
                                &jobs,
                                &solutions,
                                ji,
                                &brs,
                                cfg,
                                &provenance,
                                pressure,
                                false,
                            )
                        }) {
                            congestion.stamp_branches(
                                &pgraph,
                                ji,
                                jobs[ji].portal_pitch_mm,
                                &sol.branches,
                            );
                            solutions[ji] = Some(sol);
                            any_changed = true;
                            narrowed_ok = true;
                            break;
                        }
                    }
                }
                if !narrowed_ok {
                    jobs[ji] = orig_job;
                }
            }

            // 5. Multi-terminal partial-cluster geometric fallback & fixed-infeasible early detection (#32):
            //    If a net STILL failed even after any width fallback down to `min_width_mm`,
            //    test solo geometric embeddability against fixed obstacles alone. For 3+ cluster
            //    nets, drop unreachable cluster(s) so routable branches still commit cleanly; if 0
            //    branches can embed solo, mark `fixed_infeasible[ji] = true` so subsequent
            //    iterations never spin or rip up peers!
            if solutions[ji].is_none() && solo_failed_at_cur_w {
                let solo_ok = route_job_topological(&pgraph, &empty_congestion, &jobs[ji], 0.0)
                    .and_then(|brs| {
                        embed_job_branches(
                            &env,
                            &empty_congestion,
                            &jobs,
                            &empty_sols,
                            ji,
                            &brs,
                            cfg,
                            &provenance,
                            0.0,
                            true,
                        )
                    });
                if solo_ok.is_none() {
                    let req_indices: Vec<usize> = jobs[ji]
                        .clusters
                        .iter()
                        .enumerate()
                        .filter(|(_, c)| !c.is_trunk_only)
                        .map(|(idx, _)| idx)
                        .collect();
                    let mut recovered_partial = false;
                    if req_indices.len() >= 3 && !partial_jobs.contains_key(&jobs[ji].net) {
                        let orig_clusters = jobs[ji].clusters.clone();
                        let total_req = req_indices.len();
                        for &drop_ci in &req_indices {
                            if deadline.is_some_and(|d| Instant::now() >= d) {
                                break;
                            }
                            jobs[ji].clusters = orig_clusters
                                .iter()
                                .enumerate()
                                .filter(|&(idx, _)| idx != drop_ci)
                                .map(|(_, c)| c.clone())
                                .collect();
                            if let Some(brs) =
                                route_job_topological(&pgraph, &congestion, &jobs[ji], pressure)
                            {
                                if let Some(sol) = embed_job_branches(
                                    &env,
                                    &congestion,
                                    &jobs,
                                    &solutions,
                                    ji,
                                    &brs,
                                    cfg,
                                    &provenance,
                                    pressure,
                                    true,
                                )
                                .or_else(|| {
                                    embed_job_branches(
                                        &env,
                                        &congestion,
                                        &jobs,
                                        &solutions,
                                        ji,
                                        &brs,
                                        cfg,
                                        &provenance,
                                        pressure,
                                        false,
                                    )
                                }) {
                                    let unreachable = jobs[ji]
                                        .pad_clusters
                                        .get(drop_ci)
                                        .cloned()
                                        .unwrap_or_default();
                                    partial_jobs.insert(
                                        jobs[ji].net.clone(),
                                        (total_req - 1, total_req, unreachable),
                                    );
                                    congestion.stamp_branches(
                                        &pgraph,
                                        ji,
                                        jobs[ji].portal_pitch_mm,
                                        &sol.branches,
                                    );
                                    solutions[ji] = Some(sol);
                                    any_changed = true;
                                    recovered_partial = true;
                                    break;
                                }
                            }
                        }
                        if !recovered_partial {
                            jobs[ji].clusters = orig_clusters;
                        }
                    }
                    if !recovered_partial {
                        fixed_infeasible[ji] = true;
                    }
                }
            }
        }

        // Update CDT portal & via congestion history where demand exceeds physical portal free span
        let mut any_over = false;
        for (li, lg) in pgraph.layers.iter().enumerate() {
            for pi in 0..lg.mesh.portals.len() {
                let dem = congestion.portal_demand_mm[li][pi];
                let cap = lg.portal_free_span_mm[pi] as f32;
                if dem > cap + 1e-3 && congestion.portal_occ[li][pi].len() >= 2 {
                    any_over = true;
                    congestion.portal_history[li][pi] += 1.5 * ((dem - cap) / 0.30).max(0.5);
                }
            }
        }
        for vs in 0..pgraph.via_sites.len() {
            if congestion.via_occ[vs] > 1 {
                any_over = true;
                congestion.via_history[vs] += 2.2 * ((congestion.via_occ[vs] - 1) as f32);
            }
        }

        let committed_now = greedy_conflict_free_subset(board, &jobs, &solutions);
        let len_now: f64 = committed_now
            .iter()
            .filter_map(|&ji| solutions[ji].as_ref())
            .flat_map(|s| s.tracks.iter().map(TrackSegment::length_mm))
            .sum();
        if best_snapshot.as_ref().is_none_or(|(cnt, blen, _)| {
            committed_now.len() > *cnt || (committed_now.len() == *cnt && len_now + 1e-5 < *blen)
        }) {
            let count_improved = best_snapshot
                .as_ref()
                .is_none_or(|(cnt, _, _)| committed_now.len() > *cnt);
            if count_improved {
                no_improve_iters = 0;
            } else {
                no_improve_iters += 1;
            }
            best_snapshot = Some((committed_now.len(), len_now, solutions.clone()));
        } else {
            no_improve_iters += 1;
        }

        let routable_jobs = jobs.len() - fixed_infeasible.iter().filter(|&&b| b).count();
        if cfg.progress && jobs.len() > 1 {
            let conflicts = routable_jobs.saturating_sub(committed_now.len());
            let missing = solutions
                .iter()
                .enumerate()
                .filter(|&(ji, s)| s.is_none() && !fixed_infeasible[ji])
                .count();
            eprintln!(
                "route-auto: iter {}/{max_iters}: {conflicts} conflict(s), {missing} unrouted",
                iter + 1
            );
        }

        if committed_now.len() >= routable_jobs {
            break;
        }
        if !any_over && !any_changed {
            break;
        }
        // Stagnation / oscillation early-stop (#31): if conflict count fails to improve across
        // consecutive iterations without progress, stop early and diagnose crossing pairs!
        let stag_limit = if routable_jobs <= 4 { 10 } else { 16 };
        if iter >= stag_limit && no_improve_iters >= stag_limit {
            stagnated = true;
            break;
        }
    }

    let mut committed_indices = greedy_conflict_free_subset(board, &jobs, &solutions);
    if let Some((cnt, _, snap)) = best_snapshot {
        if cnt > committed_indices.len() {
            solutions = snap;
            committed_indices = greedy_conflict_free_subset(board, &jobs, &solutions);
        }
    }

    // Post-route continuous compaction: prune redundant `A -> Via -> B -> Via -> A` detours!
    prune_redundant_via_detours(
        &env,
        &jobs,
        &mut solutions,
        &committed_indices,
        cfg,
        &provenance,
        deadline,
    );

    let committed_set: BTreeSet<usize> = committed_indices.iter().copied().collect();

    // Evaluate solo reachability for any uncommitted jobs against fixed obstacles BEFORE mutating `board`!
    let mut solo_outcomes: Vec<(usize, Option<Vec<TopoBranch>>)> = Vec::new();
    for (ji, job) in jobs.iter().enumerate() {
        if committed_set.contains(&ji) {
            continue;
        }
        if fixed_infeasible[ji] {
            solo_outcomes.push((ji, None));
            continue;
        }
        if deadline.is_some_and(|d| Instant::now() >= d) {
            // Respect wall-clock budget: classify remaining uncommitted nets directly as timeout
            solo_outcomes.push((ji, Some(Vec::new())));
            continue;
        }
        let solo_ok = route_job_topological(&pgraph, &empty_congestion, job, 0.0).and_then(|brs| {
            embed_job_branches(
                &env,
                &empty_congestion,
                &jobs,
                &empty_sols,
                ji,
                &brs,
                cfg,
                &provenance,
                0.0,
                true,
            )
            .map(|_| brs)
        });
        solo_outcomes.push((ji, solo_ok));
    }

    for &ji in &committed_indices {
        if let Some(sol) = &solutions[ji] {
            board.tracks.extend(sol.tracks.clone());
            board.vias.extend(sol.vias.clone());
        }
    }

    widen_committed_power_trunks(
        board,
        &outline,
        &all_pads,
        &net_clr_map,
        &jobs,
        &committed_indices,
    );

    let mut routed = already_routed;
    let mut infeasible = Vec::new();
    let mut timeout = pre_timeout;
    let mut diagnostics = Vec::new();
    let mut partial: Vec<PartialNetInfo> = Vec::new();

    for &ji in &committed_indices {
        let net = &jobs[ji].net;
        let Some((routed_clusters, total_clusters, pads)) = partial_jobs.get(net) else {
            // Post-commit connectivity gate (#29): verify with the exact same `net_connectivity`
            // check used by `inspect` so a net with any open cluster is NEVER falsely reported routed!
            let post_conn = board.net_connectivity(net);
            if post_conn.is_fully_routed() {
                routed.push(net.clone());
                continue;
            }
            let open_clusters = post_conn.pad_clusters.len();
            let largest_idx = post_conn
                .pad_clusters
                .iter()
                .enumerate()
                .max_by_key(|(_, c)| c.len())
                .map(|(i, _)| i)
                .unwrap_or(0);
            let mut open_pads: Vec<UnreachablePad> = Vec::new();
            let mut insts: Vec<String> = Vec::new();
            for (ci, cl) in post_conn.pad_clusters.iter().enumerate() {
                if ci == largest_idx {
                    continue;
                }
                for p in cl {
                    insts.push(p.component_path.clone());
                    open_pads.push(UnreachablePad {
                        pad: format!("{}.{}", p.component_path, p.pad_number),
                        location: p.center.round4(),
                        blocked_by: vec!["post-commit copper discontinuity".to_string()],
                    });
                }
            }
            let pts: Vec<Point2D> = open_pads.iter().map(|u| u.location).collect();
            let mut d = Diagnostic::error(
                codes::ROUTE_INFEASIBLE,
                format!(
                    "Net '{net}' committed copper left {open_clusters} disconnected pad clusters (open pads: {})",
                    open_pads
                        .iter()
                        .map(|u| u.pad.as_str())
                        .collect::<Vec<_>>()
                        .join(", ")
                ),
            )
            .with_nets([net.clone()])
            .with_instances(insts);
            if pts.len() == 1 {
                d = d.with_location(pts[0]);
            } else if let Some(r) = Rect2D::from_points(&pts) {
                d = d.with_region(r.expand(0.5));
            }
            diagnostics.push(d);
            partial.push(PartialNetInfo {
                net: net.clone(),
                routed_clusters: 1,
                total_clusters: open_clusters,
                unreachable_pads: open_pads,
            });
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

    let mut solo_branches_for_timeout: Vec<(usize, Vec<TopoBranch>)> = Vec::new();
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

    for (ji, solo_ok) in solo_outcomes {
        let job = &jobs[ji];
        if let Some(brs) = solo_ok {
            timeout.push(job.net.clone());
            solo_branches_for_timeout.push((ji, brs));
        } else {
            let blockers = identify_nearby_blockers(board, &all_pads, &job.net);
            let passage = describe_narrowest_passage(&pgraph, job);
            if first_infeasible_blockers.is_empty() {
                first_infeasible_blockers = blockers.clone();
                let pts: Vec<Point2D> = job.pads.iter().map(|p| p.center).collect();
                first_infeasible_region = Rect2D::from_points(&pts).map(|r| r.expand(2.0));
            }
            let passage_note = passage
                .as_ref()
                .map(|(layer, pt, avail, req)| {
                    format!(
                        "; narrowest passage on {layer} at ({:.2}, {:.2}): available {:.2} mm < required {:.2} mm",
                        pt.u, pt.v, avail, req
                    )
                })
                .unwrap_or_default();
            let mut diag = Diagnostic::error(
                codes::ROUTE_INFEASIBLE,
                format!(
                    "Net '{}' is topologically unreachable against fixed obstacles/corridors (blocking items: {}){}",
                    job.net,
                    if blockers.is_empty() {
                        "keepout/corridor/outline".to_string()
                    } else {
                        blockers.join(", ")
                    },
                    passage_note
                ),
            )
            .with_nets([job.net.clone()]);
            if let Some((layer, pt, avail, req)) = passage {
                diag = diag
                    .with_layer(layer.clone())
                    .with_location(pt)
                    .with_details(serde_json::json!({
                        "narrowest_passage": {
                            "layer": layer,
                            "location": pt,
                            "available_mm": kinection_model::round4(avail),
                            "required_mm": kinection_model::round4(req),
                        }
                    }));
            }
            diagnostics.push(diag);
            infeasible.push(job.net.clone());
        }
    }

    let bottleneck = if !timeout.is_empty() {
        let bn = build_portal_timeout_bottleneck(
            board,
            &pgraph,
            &congestion,
            &jobs,
            &solutions,
            &committed_indices,
            &solo_branches_for_timeout,
            stagnated,
        );
        let hint_suffix = bn
            .hint
            .as_deref()
            .map(|h| format!(" — {h}"))
            .unwrap_or_default();
        diagnostics.push(
            Diagnostic::warning(
                codes::ROUTE_TIMEOUT,
                format!(
                    "Negotiation {} after {} iterations ({} nets unrouted; bottleneck on {} between [{}]: requested {} tracks vs estimated capacity {}){}",
                    if stagnated { "stagnated" } else { "timed out" },
                    iterations_used,
                    timeout.len(),
                    bn.layer,
                    bn.between.join(", "),
                    bn.requested_tracks,
                    bn.estimated_capacity,
                    hint_suffix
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
            layer: pgraph.layers[0].layer_name.clone(),
            region: reg,
            between,
            competing_nets: infeasible.clone(),
            blocking_items: first_infeasible_blockers,
            requested_tracks: infeasible.len(),
            estimated_capacity: 0,
            crossing_pairs: Vec::new(),
            hint: None,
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

fn bump_pair_conflict_portals(
    pgraph: &BoardPortalGraph,
    si: &RoutedSolution,
    sj: &RoutedSolution,
    congestion: &mut PortalCongestion,
) {
    for ta in &si.tracks {
        let Some(li) = pgraph.layers.iter().position(|l| l.layer_name == ta.layer) else {
            continue;
        };
        for tb in &sj.tracks {
            if ta.layer == tb.layer
                && kinection_model::geom::segment_to_segment_distance(
                    ta.start, ta.end, tb.start, tb.end,
                ) <= (ta.width_mm + tb.width_mm) * 0.5 + 0.35
            {
                let mid = ta
                    .start
                    .lerp(ta.end, 0.5)
                    .lerp(tb.start.lerp(tb.end, 0.5), 0.5);
                congestion.bump_conflict_point(pgraph, li, mid, 2.8);
            }
        }
    }
    for v in si.vias.iter().chain(sj.vias.iter()) {
        for li in 0..pgraph.layers.len() {
            congestion.bump_conflict_point(pgraph, li, v.at, 2.5);
        }
    }
}
