use super::escape::TerminalSeed;
use super::grid::{compute_stamped_cells, probe_halo_at, GridSpec};
use super::{AutoRouteConfig, CongestionMap, RouteJob, RoutedSolution, DX, DY, SQRT_2};
use kinection_model::{Point2D, Rect2D, RoutingCorridor, TrackSegment, Via};
use std::cmp::Ordering;
use std::collections::BinaryHeap;

#[derive(Debug, Clone)]
pub(super) struct SubPath {
    pub(super) start_anchor: Point2D,
    pub(super) start_escape: Option<(Point2D, f64)>,
    pub(super) end_anchor: Point2D,
    pub(super) end_escape: Option<(Point2D, f64)>,
    pub(super) nodes: Vec<(usize, usize, usize)>,
}

/// Reusable generation-stamped A* scratch memory (zero allocations across negotiation iterations!).
pub(super) struct AstarScratch {
    pub(super) gen_counter: u32,
    pub(super) seen_gen: Vec<u32>,
    pub(super) closed_gen: Vec<u32>,
    pub(super) g_cost: Vec<f32>,
    pub(super) parent: Vec<u32>,
    pub(super) start_seed: Vec<u32>,
    pub(super) best_cell_gen: Vec<u32>,
    pub(super) best_cell_g: Vec<f32>,
    pub(super) target_gen: Vec<u32>,
    pub(super) target_idx: Vec<u32>,
    pub(super) heap: BinaryHeap<HeapItem>,
}

impl AstarScratch {
    pub(super) fn new(total_cells: usize) -> Self {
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

    pub(super) fn next_run(&mut self) -> u32 {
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
pub(super) struct HeapItem {
    pub(super) f: f32,
    pub(super) state: u32,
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

#[allow(clippy::too_many_arguments)]
pub(super) fn route_single_job(
    grid: &GridSpec,
    job: &RouteJob,
    corridor: Option<&RoutingCorridor>,
    cfg: &AutoRouteConfig,
    scratch: &mut AstarScratch,
    congestion: &CongestionMap,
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
        let (rem_pos, &target_ci) = remaining.iter().enumerate().min_by(|(_, a), (_, b)| {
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
                congestion,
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
                congestion,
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
                        congestion,
                        pressure,
                    )
                } else {
                    None
                }
            })?
        };

        let mut sp = sp;
        prune_redundant_via_pairs(grid, job, &mut sp, congestion);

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

/// Re-routes only the Steiner branches (`SubPath`s) flagged in `conflicted_mask` while keeping
/// clean branches attached to their terminal clusters. Returns `None` if partial repair cannot
/// reconnect all resulting components (callers should fall back to [`route_single_job`]).
#[allow(clippy::too_many_arguments)]
pub(super) fn reroute_conflicted_branches(
    grid: &GridSpec,
    job: &RouteJob,
    corridor: Option<&RoutingCorridor>,
    cfg: &AutoRouteConfig,
    scratch: &mut AstarScratch,
    congestion: &CongestionMap,
    pressure: f32,
    prev_subpaths: &[SubPath],
    conflicted_mask: &[bool],
) -> Option<RoutedSolution> {
    let n_clusters = job.clusters.len();
    if n_clusters < 3 || prev_subpaths.len() != conflicted_mask.len() {
        return None;
    }
    let conflicted_count = conflicted_mask.iter().filter(|&&b| b).count();
    if conflicted_count == 0 || conflicted_count >= prev_subpaths.len() {
        return None;
    }

    let kept_indices: Vec<usize> = prev_subpaths
        .iter()
        .enumerate()
        .filter(|(i, _)| !conflicted_mask[*i])
        .map(|(i, _)| i)
        .collect();

    // Disjoint-set over [0..n_clusters) clusters and [n_clusters..n_clusters + kept) subpaths.
    let n_kept = kept_indices.len();
    let total = n_clusters + n_kept;
    let mut parent: Vec<usize> = (0..total).collect();
    let find = |parent: &mut [usize], mut x: usize| -> usize {
        while parent[x] != x {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        x
    };
    let union = |parent: &mut [usize], a: usize, b: usize| {
        let ra = find(parent, a);
        let rb = find(parent, b);
        if ra != rb {
            parent[rb] = ra;
        }
    };

    // Map grid node (l, ix, iy) -> first owner node id so touching kept subpaths & clusters merge.
    let mut node_owner: std::collections::HashMap<(usize, usize, usize), usize> =
        std::collections::HashMap::new();
    for (ci, cl) in job.clusters.iter().enumerate() {
        for s in &cl.seeds {
            if let Some(&prev_owner) = node_owner.get(&(s.layer, s.ix, s.iy)) {
                union(&mut parent, ci, prev_owner);
            } else {
                node_owner.insert((s.layer, s.ix, s.iy), ci);
            }
        }
    }
    for (ki, &si) in kept_indices.iter().enumerate() {
        let owner = n_clusters + ki;
        for &node in &prev_subpaths[si].nodes {
            if let Some(&prev_owner) = node_owner.get(&node) {
                union(&mut parent, owner, prev_owner);
            } else {
                node_owner.insert(node, owner);
            }
        }
    }

    // Group clusters and kept subpaths by connected component root.
    let mut comp_seeds: std::collections::BTreeMap<usize, (Vec<TerminalSeed>, Rect2D)> =
        std::collections::BTreeMap::new();
    for (ci, cl) in job.clusters.iter().enumerate() {
        let root = find(&mut parent, ci);
        let entry = comp_seeds
            .entry(root)
            .or_insert_with(|| (Vec::new(), cl.bbox));
        entry.0.extend(cl.seeds.iter().cloned());
        entry.1 = entry.1.union(cl.bbox);
    }
    for (ki, &si) in kept_indices.iter().enumerate() {
        let root = find(&mut parent, n_clusters + ki);
        for &(li, ix, iy) in &prev_subpaths[si].nodes {
            let pt = grid.grid_to_point(ix, iy);
            let seed = TerminalSeed {
                layer: li,
                ix,
                iy,
                exact_anchor: pt,
                escape_via_pt: None,
            };
            let pt_rect = Rect2D::new(pt.u, pt.v, pt.u, pt.v);
            comp_seeds
                .entry(root)
                .and_modify(|(seeds, bb)| {
                    seeds.push(seed.clone());
                    *bb = bb.union(pt_rect);
                })
                .or_insert_with(|| (vec![seed], pt_rect));
        }
    }

    let mut comps: Vec<(Vec<TerminalSeed>, Rect2D)> = comp_seeds.into_values().collect();
    if comps.len() < 2 || comps.iter().any(|(s, _)| s.is_empty()) {
        return None;
    }

    let (mut tree_seeds, mut tree_bbox) = comps.swap_remove(0);
    let mut subpaths: Vec<SubPath> = kept_indices
        .into_iter()
        .map(|si| prev_subpaths[si].clone())
        .collect();

    while !comps.is_empty() {
        let (rem_pos, _) = comps.iter().enumerate().min_by(|(_, a), (_, b)| {
            tree_bbox
                .dist_to_rect(a.1)
                .total_cmp(&tree_bbox.dist_to_rect(b.1))
        })?;
        let (target_seeds, target_bbox) = &comps[rem_pos];
        let mut search_rect = tree_bbox.union(*target_bbox);
        if let Some(corr) = corridor {
            for r in &corr.regions {
                search_rect = search_rect.union(r.rect);
            }
            for vr in &corr.via_regions {
                search_rect = search_rect.union(*vr);
            }
        }
        let win = grid.window_for_bbox(search_rect, cfg.window_margin_mm);
        let mut sp = astar_connect(
            grid,
            job,
            cfg,
            scratch,
            &tree_seeds,
            target_seeds,
            *target_bbox,
            win,
            congestion,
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
                    target_seeds,
                    *target_bbox,
                    (0, 0, grid.gw, grid.gh),
                    congestion,
                    pressure,
                )
            } else {
                None
            }
        })?;
        prune_redundant_via_pairs(grid, job, &mut sp, congestion);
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
        let (t_seeds, t_bbox) = comps.swap_remove(rem_pos);
        tree_seeds.extend(t_seeds);
        tree_bbox = tree_bbox.union(t_bbox);
        subpaths.push(sp);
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
pub(super) fn octilinear_cell_walk(
    x0: usize,
    y0: usize,
    x1: usize,
    y1: usize,
) -> Vec<(usize, usize)> {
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
pub(super) fn prune_redundant_via_pairs(
    grid: &GridSpec,
    job: &RouteJob,
    sp: &mut SubPath,
    congestion: &CongestionMap,
) {
    let plane = grid.gw * grid.gh;
    let cell_cost = |l: usize, ix: usize, iy: usize| -> f32 {
        let idx = l * plane + iy * grid.gw + ix;
        job.base_cost[idx] + congestion.history_track[idx]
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
                if job.base_cost[idx] < 0.0 || congestion.halo_track[idx] > 0 {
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
pub(super) fn astar_connect(
    grid: &GridSpec,
    job: &RouteJob,
    cfg: &AutoRouteConfig,
    scratch: &mut AstarScratch,
    starts: &[TerminalSeed],
    targets: &[TerminalSeed],
    target_bbox: Rect2D,
    window: (usize, usize, usize, usize),
    congestion: &CongestionMap,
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
                &congestion.halo_track,
                n_cell,
                job.extra_probe_max_d,
                job.extra_probe_rad_sq_cells,
            );
            let cm = (base + congestion.history_track[n_cell]) * (1.0 + (hc as f32) * pressure);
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
            let v_base = (base_via_cost + congestion.history_via[p_idx])
                * (1.0 + (congestion.halo_via[p_idx] as f32) * pressure);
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
                    &congestion.halo_track,
                    n_cell,
                    job.extra_probe_max_d,
                    job.extra_probe_rad_sq_cells,
                );
                let ng = gs
                    + v_base
                    + congestion.history_track[n_cell] * (1.0 + (dest_hc as f32) * pressure)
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

pub(super) fn bump_continuous_conflict_history(
    grid: &GridSpec,
    tracks_a: &[TrackSegment],
    vias_a: &[Via],
    tracks_b: &[TrackSegment],
    vias_b: &[Via],
    congestion: &mut CongestionMap,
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
                        if nx >= 0 && (nx as usize) < grid.gw && ny >= 0 && (ny as usize) < grid.gh
                        {
                            congestion.history_track
                                [la * plane + (ny as usize) * grid.gw + (nx as usize)] += 2.5;
                        }
                    }
                }
            }
        }
    }
    for va in vias_a.iter().chain(vias_b.iter()) {
        let (ix, iy) = grid.to_grid(va.at);
        if ix >= 0 && (ix as usize) < grid.gw && iy >= 0 && (iy as usize) < grid.gh {
            congestion.history_via[(iy as usize) * grid.gw + (ix as usize)] += 3.0;
        }
    }
}
