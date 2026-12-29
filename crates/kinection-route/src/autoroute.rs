use crate::RouteError;
use crate::geom_util::{
    CachedOutline, build_net_clearance_map, circle_hits_keepout, coalesce_collinear_octilinear,
    copper_sets_conflict, dist_point_to_pad, keepout_forbids_track, keepout_forbids_via,
};
use kinection_model::geom::point_to_segment_distance;
use kinection_model::{
    BoardState, Diagnostic, NetRole, Point2D, Provenance, Rect2D, RoutingCorridor, TrackSegment,
    Via, WorldPad, codes, deterministic_uuid, round4,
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
}

const DX: [i32; 8] = [1, 1, 0, -1, -1, -1, 0, 1];
const DY: [i32; 8] = [0, 1, 1, 1, 0, -1, -1, -1];
const SQRT_2: f32 = std::f32::consts::SQRT_2;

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
}

#[derive(Debug, Clone)]
struct TerminalCluster {
    seeds: Vec<TerminalSeed>,
    bbox: Rect2D,
}

#[derive(Debug, Clone)]
struct RouteJob {
    net: String,
    width_mm: f64,
    clearance_mm: f64,
    via_diam_mm: f64,
    via_drill_mm: f64,
    halo_track_rad_sq_cells: i32,
    halo_track_max_d: i32,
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
    end_anchor: Point2D,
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
        });
    }

    let selected_set: BTreeSet<String> = selected.iter().cloned().collect();
    board
        .tracks
        .retain(|t| !(selected_set.contains(&t.net) && !t.locked && t.provenance.is_auto()));
    board
        .vias
        .retain(|v| !(selected_set.contains(&v.net) && !v.locked && v.provenance.is_auto()));

    let mut result = execute_negotiation_pass(board, &selected, cfg, false)?;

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
            let comb_set: BTreeSet<String> = combined.iter().cloned().collect();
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
    let routed: Vec<String> = full
        .routed
        .into_iter()
        .filter(|n| sel.contains(n.as_str()))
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
    let unrouted: Vec<String> = full
        .unrouted
        .into_iter()
        .filter(|n| sel.contains(n.as_str()))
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
            status: st.to_string(),
            length_mm: conn.total_routed_length_mm,
            via_count: conn.via_count,
        });
    }
    let status = if unrouted.is_empty() {
        RouteStatus::Complete
    } else if !infeasible.is_empty() && routed.is_empty() && timeout.is_empty() {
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

    let mut already_routed = Vec::new();
    let mut jobs: Vec<RouteJob> = Vec::new();
    let mut pre_infeasible: Vec<(String, Vec<String>)> = Vec::new();
    let mut bucket_cache: HashMap<BucketKey, ObstacleBucket> = HashMap::new();

    // Determine max peer half-width among target nets for exact full-halo stamping
    let max_peer_half_w = target_nets
        .iter()
        .filter_map(|n| board.find_net(n))
        .map(|nd| board.rules.effective_width(nd) * 0.5)
        .fold(0.10_f64, f64::max);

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

        let width_mm = board.rules.effective_width(net_def);
        let clearance_mm = board.rules.effective_clearance(net_def);
        let (via_diam_mm, via_drill_mm) = board.rules.effective_via(net_def);
        let key = BucketKey {
            width_um: (width_mm * 1000.0).round() as u32,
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
                width_mm,
                clearance_mm,
                via_diam_mm,
                via_drill_mm,
            )
        });

        let net_id = *net_id_map.get(net_name).unwrap_or(&0);
        let bucket = bucket_cache.get(&key).unwrap();
        let clusters = build_terminal_clusters(
            board,
            &grid,
            bucket,
            net_name,
            net_id,
            &conn.pad_clusters,
        );

        if clusters.iter().any(|c| c.seeds.is_empty()) {
            let blockers = identify_nearby_blockers(board, &all_pads, net_name);
            pre_infeasible.push((net_name.clone(), blockers));
            continue;
        }

        let net_pads: Vec<WorldPad> = all_pads
            .iter()
            .filter(|p| p.net.as_deref() == Some(net_name.as_str()))
            .cloned()
            .collect();

        // Precompute per-cell `base_cost` and `via_allowed` ONCE for this job!
        let corr = board.corridor_for_net(net_name);
        let (base_cost, via_allowed, base_via_cost, h_min) =
            precompute_job_costs(&grid, bucket, net_id, &net_pads, corr, cfg.default_via_cost);

        if !are_clusters_reachable(&grid, &base_cost, &via_allowed, &clusters) {
            let blockers = identify_nearby_blockers(board, &all_pads, net_name);
            pre_infeasible.push((net_name.clone(), blockers));
            continue;
        }

        // Full-halo radius for track-to-track center exclusion: `half_w_self + peer_half_w + clearance`
        let peer_hw = width_mm.mul_add(0.5, 0.0).max(max_peer_half_w);
        let halo_track_mm = width_mm * 0.5 + peer_hw + clearance_mm - 1e-4;
        let halo_track_cells_f = halo_track_mm / grid.res;
        let halo_track_max_d = halo_track_cells_f.floor() as i32;
        let halo_track_rad_sq_cells = (halo_track_cells_f * halo_track_cells_f).floor() as i32;

        let halo_via_mm = via_diam_mm * 0.5 + via_diam_mm * 0.5 + clearance_mm - 1e-4;
        let halo_via_cells_f = halo_via_mm / grid.res;
        let halo_via_max_d = halo_via_cells_f.floor() as i32;
        let halo_via_rad_sq_cells = (halo_via_cells_f * halo_via_cells_f).floor() as i32;

        jobs.push(RouteJob {
            net: net_name.clone(),
            width_mm,
            clearance_mm,
            via_diam_mm,
            via_drill_mm,
            halo_track_rad_sq_cells,
            halo_track_max_d,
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

    for iter in 0..max_iters {
        iterations_used = iter + 1;
        let pressure = 1.8_f32 * (1.30_f32).powi(iter as i32).min(64.0);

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
                    .any(|&idx| halo_track_count[idx] > 1)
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
        for sol in solutions.iter().flatten() {
            for &idx in &sol.center_track_cells {
                if halo_track_count[idx] > 1 {
                    any_conflict = true;
                    history_track[idx] += 1.4 * ((halo_track_count[idx] - 1) as f32);
                }
            }
            for &idx in &sol.center_via_cells {
                if halo_via_count[idx] > 1 {
                    any_conflict = true;
                    history_via[idx] += 2.2 * ((halo_via_count[idx] - 1) as f32);
                }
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

    // Commit maximal conflict-free subset
    let mut committed_indices: Vec<usize> = Vec::new();
    for ji in 0..jobs.len() {
        let Some(cand) = &solutions[ji] else {
            continue;
        };
        let conflicts = committed_indices.iter().any(|&ci| {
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
            committed_indices.push(ji);
        }
    }

    let committed_set: BTreeSet<usize> = committed_indices.iter().copied().collect();
    for &ji in &committed_indices {
        if let Some(sol) = &solutions[ji] {
            board.tracks.extend(sol.tracks.clone());
            board.vias.extend(sol.vias.clone());
        }
    }

    let mut routed = already_routed;
    for &ji in &committed_indices {
        routed.push(jobs[ji].net.clone());
    }

    let mut infeasible = Vec::new();
    let mut timeout = Vec::new();
    let mut diagnostics = Vec::new();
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
                    "Net '{net}' has blocked or unplaced terminal pads (blocking items: {})",
                    if blockers.is_empty() {
                        "fixed obstacles".to_string()
                    } else {
                        blockers.join(", ")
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
    } else if !infeasible.is_empty() && routed.is_empty() && timeout.is_empty() {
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
    })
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

    let diag_margin = grid.res * 0.36;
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

fn build_terminal_clusters(
    board: &BoardState,
    grid: &GridSpec,
    bucket: &ObstacleBucket,
    net_name: &str,
    net_id: i32,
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

            let pb = pad.bbox().expand(grid.res);
            let (x0, y0, x1, y1) = grid.window_for_bbox(pb, 0.0);
            for &li in &layer_indices {
                let mut best_for_pad: Option<(f64, usize, usize)> = None;
                for iy in y0..y1 {
                    for ix in x0..x1 {
                        if !allowed(li, ix, iy) {
                            continue;
                        }
                        let gp = grid.grid_to_point(ix, iy);
                        let d_pad = dist_point_to_pad(gp, pad);
                        if d_pad <= grid.res * 0.85 {
                            if d_pad <= 1e-4 && seen.insert((li, ix, iy)) {
                                seeds.push(TerminalSeed {
                                    layer: li,
                                    ix,
                                    iy,
                                    exact_anchor: pad.center,
                                });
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
                        });
                    }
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

        for &(li, ix, iy) in &sp.nodes {
            let pt = grid.grid_to_point(ix, iy);
            tree_bbox = tree_bbox.union(Rect2D::new(pt.u, pt.v, pt.u, pt.v));
            tree_seeds.push(TerminalSeed {
                layer: li,
                ix,
                iy,
                exact_anchor: pt,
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

            let cm = (base + history_track[n_cell]) * (1.0 + (halo_track_count[n_cell] as f32) * pressure);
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

        // 2. Through-hole via transitions
        if via_allowed[p_idx] {
            let v_cost =
                (base_via_cost + history_via[p_idx]) * (1.0 + (halo_via_count[p_idx] as f32) * pressure);
            let ng = gs + v_cost;
            for nl in 0..l_count {
                if nl == l {
                    continue;
                }
                let n_cell = nl * plane + p_idx;
                if base_cost[n_cell] < 0.0 {
                    continue;
                }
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
        end_anchor: targets[target_i].exact_anchor,
        nodes: rev_nodes,
    })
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
        let mut run_layer = sp.nodes[0].0;
        let mut run_pts: Vec<Point2D> = Vec::new();
        let first_gp = grid.grid_to_point(sp.nodes[0].1, sp.nodes[0].2);
        if sp.start_anchor.dist(first_gp) > 1e-4 {
            run_pts.push(sp.start_anchor.round4());
        }
        run_pts.push(first_gp.round4());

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
        if sp.end_anchor.dist(last_gp) > 1e-4 {
            run_pts.push(sp.end_anchor.round4());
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

fn are_clusters_reachable(
    grid: &GridSpec,
    base_cost: &[f32],
    via_allowed: &[bool],
    clusters: &[TerminalCluster],
) -> bool {
    if clusters.len() < 2 {
        return true;
    }
    let l_count = grid.layers.len();
    let gw = grid.gw;
    let gh = grid.gh;
    let plane = gw * gh;
    let mut visited = vec![false; l_count * plane];
    let mut queue = std::collections::VecDeque::with_capacity(2048);

    for s in &clusters[0].seeds {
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

    clusters[1..].iter().all(|cl| {
        cl.seeds
            .iter()
            .any(|s| visited[s.layer * plane + s.iy * gw + s.ix])
    })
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
