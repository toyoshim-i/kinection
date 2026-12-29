use super::escape::TerminalCluster;
use super::grid::GridSpec;
use super::{BottleneckInfo, RouteJob, RoutedSolution, DX, DY};
use crate::geom_util::copper_sets_conflict;
use kinection_model::geom::point_to_segment_distance;
use kinection_model::{BoardState, Point2D, Rect2D, WorldPad};
use std::collections::BTreeSet;

pub(super) fn greedy_conflict_free_subset(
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

pub(super) fn identify_nearby_blockers(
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
            && !kz.allows_net(net_name)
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

pub(super) fn build_timeout_bottleneck(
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
pub(super) fn cluster_reachability_groups(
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
pub(super) fn identify_pad_blockers(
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

pub(super) fn pad_blockers_within(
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
            || !other
                .copper_layers
                .iter()
                .any(|l| pad.copper_layers.contains(l))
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
            && !kz.allows_net(net_name)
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
pub(super) fn describe_unreachable_net(
    board: &BoardState,
    all_pads: &[WorldPad],
    net_name: &str,
) -> Vec<String> {
    let mut out = Vec::new();
    for pad in all_pads
        .iter()
        .filter(|p| p.net.as_deref() == Some(net_name))
    {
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

pub(super) fn nearest_components_to_rect(
    board: &BoardState,
    rect: Rect2D,
    count: usize,
) -> Vec<String> {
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
