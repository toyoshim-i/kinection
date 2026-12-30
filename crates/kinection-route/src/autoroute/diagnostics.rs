use super::portal_graph::{BoardPortalGraph, PortalCongestion, TopoBranch};
use super::{BottleneckInfo, RouteJob, RoutedSolution};
use crate::geom_util::copper_sets_conflict;
use kinection_model::geom::{point_to_segment_distance, segments_properly_cross};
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

/// Detect pairs of competing/timeout 2-terminal nets whose direct endpoint chords cross,
/// revealing a permutation / ordering bottleneck when PathFinder stagnates (#31).
pub(super) fn detect_crossing_net_pairs(
    jobs: &[RouteJob],
    competing_nets: &[String],
) -> Vec<(String, String)> {
    let comp_set: BTreeSet<&str> = competing_nets.iter().map(String::as_str).collect();
    let mut chords: Vec<(&str, Point2D, Point2D)> = Vec::new();
    for job in jobs {
        if !comp_set.contains(job.net.as_str()) || job.pad_clusters.len() != 2 {
            continue;
        }
        let Some(p0) = job.pad_clusters[0].first() else {
            continue;
        };
        let Some(p1) = job.pad_clusters[1].first() else {
            continue;
        };
        chords.push((job.net.as_str(), p0.center, p1.center));
    }
    let mut pairs: Vec<(String, String)> = Vec::new();
    for i in 0..chords.len() {
        for j in (i + 1)..chords.len() {
            if segments_properly_cross(chords[i].1, chords[i].2, chords[j].1, chords[j].2, 1e-4) {
                let (a, b) = if chords[i].0 <= chords[j].0 {
                    (chords[i].0.to_string(), chords[j].0.to_string())
                } else {
                    (chords[j].0.to_string(), chords[i].0.to_string())
                };
                pairs.push((a, b));
                if pairs.len() >= 12 {
                    return pairs;
                }
            }
        }
    }
    pairs
}

/// Extract structured `BottleneckInfo` directly from overloaded CDT portals and solo topological runs.
#[allow(clippy::too_many_arguments)]
pub(super) fn build_portal_timeout_bottleneck(
    board: &BoardState,
    pgraph: &BoardPortalGraph,
    congestion: &PortalCongestion,
    jobs: &[RouteJob],
    solutions: &[Option<RoutedSolution>],
    committed_indices: &[usize],
    solo_branches: &[(usize, Vec<TopoBranch>)],
    stagnated: bool,
) -> BottleneckInfo {
    let mut best_portal: Option<(f32, usize, Point2D)> = None;

    for (_, branches) in solo_branches {
        for br in branches {
            for run in &br.runs {
                let lg = &pgraph.layers[run.layer];
                for &p_idx in &run.portal_chain {
                    let h = congestion.portal_history[run.layer][p_idx]
                        + (congestion.portal_demand_mm[run.layer][p_idx]
                            - (lg.portal_free_span_mm[p_idx] as f32))
                            .max(0.0)
                            * 4.0;
                    if best_portal.is_none_or(|b| h > b.0) {
                        best_portal = Some((h, run.layer, lg.mesh.portals[p_idx].midpoint));
                    }
                }
            }
        }
    }

    if best_portal.is_none_or(|b| b.0 <= 0.0) {
        for (li, lg) in pgraph.layers.iter().enumerate() {
            for (pi, portal) in lg.mesh.portals.iter().enumerate() {
                let h = congestion.portal_history[li][pi];
                if best_portal.is_none_or(|b| h > b.0) {
                    best_portal = Some((h, li, portal.midpoint));
                }
            }
        }
    }

    let (_, peak_l, center) = best_portal.unwrap_or((0.0, 0, pgraph.bounds.center()));
    let region = Rect2D::new(
        center.u - 3.0,
        center.v - 3.0,
        center.u + 3.0,
        center.v + 3.0,
    )
    .round4();
    let layer_name = pgraph.layers[peak_l].layer_name.clone();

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
    for &(ji, ref branches) in solo_branches {
        let touches = branches.iter().any(|br| {
            br.runs.iter().any(|run| {
                run.layer == peak_l
                    && (region.contains(run.start_launch)
                        || region.contains(run.end_launch)
                        || run.portal_chain.iter().any(|&pi| {
                            region.contains(pgraph.layers[peak_l].mesh.portals[pi].midpoint)
                        }))
            })
        });
        if touches {
            competing.insert(jobs[ji].net.clone());
        }
    }
    if competing.is_empty() {
        for &(ji, _) in solo_branches {
            competing.insert(jobs[ji].net.clone());
        }
    }

    let between = nearest_components_to_rect(board, region, 2);
    let requested_tracks = competing
        .len()
        .max(committed_in_region + solo_branches.len());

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

    let competing_list: Vec<String> = competing.into_iter().collect();
    let crossing_pairs = detect_crossing_net_pairs(jobs, &competing_list);
    let hint = if !crossing_pairs.is_empty() {
        Some(format!(
            "Detected {} crossing net pair(s){}; this is typically an ordering/permutation bottleneck — consider pin swapping, corridor layer separation, or widening the channel",
            crossing_pairs.len(),
            if stagnated {
                " causing PathFinder stagnation/oscillation"
            } else {
                ""
            }
        ))
    } else if stagnated {
        Some(
            "PathFinder negotiation stagnated without reducing conflicts — widen the channel, add a layer corridor, or adjust component placement".into(),
        )
    } else {
        None
    };

    BottleneckInfo {
        layer: layer_name,
        region,
        between,
        competing_nets: competing_list,
        blocking_items: Vec::new(),
        requested_tracks,
        estimated_capacity,
        crossing_pairs,
        hint,
    }
}

pub(super) fn identify_pad_blockers(
    board: &BoardState,
    all_pads: &[WorldPad],
    pad: &WorldPad,
    net_name: &str,
) -> Vec<String> {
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

/// Inspect CDT portals inside `job`'s terminal corridor to locate the narrowest physical
/// bottleneck passage where available gap is below `required = width_mm + 2 * clearance_mm` (#32).
pub(super) fn describe_narrowest_passage(
    pgraph: &BoardPortalGraph,
    job: &RouteJob,
) -> Option<(String, Point2D, f64, f64)> {
    let pts: Vec<Point2D> = job.pads.iter().map(|p| p.center).collect();
    let corr_bb = Rect2D::from_points(&pts)?.expand(3.5);
    let required = job.width_mm + 2.0 * job.clearance_mm;
    let mut best: Option<(f64, String, Point2D, f64)> = None;

    for (li, lg) in pgraph.layers.iter().enumerate() {
        for (pi, portal) in lg.mesh.portals.iter().enumerate() {
            if !corr_bb.contains(portal.midpoint) {
                continue;
            }
            // Skip portals touching own pads (pad-to-pad gaps on the same net aren't obstacles)
            let (ref e0, ref e1) = lg.portal_ends[pi];
            let own_end = e0.as_ref().is_some_and(|e| e.owner_net_id == job.net_id)
                || e1.as_ref().is_some_and(|e| e.owner_net_id == job.net_id);
            if own_end {
                continue;
            }
            // Must sit adjacent to at least one reachable triangle for this job
            let adj_ok = job.mask.tri_cost[li][portal.tri_a] >= 0.0
                || portal
                    .tri_b
                    .is_some_and(|t1| job.mask.tri_cost[li][t1] >= 0.0);
            if !adj_ok {
                continue;
            }
            let avail = lg.portal_free_span_mm[pi];
            if avail > 0.02 && avail < required {
                let deficit = required - avail;
                if best.as_ref().is_none_or(|b| deficit > b.0) {
                    best = Some((
                        deficit,
                        lg.layer_name.clone(),
                        portal.midpoint.round4(),
                        avail,
                    ));
                }
            }
        }
    }
    best.map(|(_, layer, pt, avail)| (layer, pt, avail, required))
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
