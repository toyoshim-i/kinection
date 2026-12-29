use super::astar::{astar_connect, AstarScratch};
use super::escape::{emit_simplified_segments, TerminalSeed};
use super::grid::{build_obstacle_bucket, GridSpec};
use super::{AutoRouteConfig, CongestionMap, RouteJob};
use crate::geom_util::{
    build_net_clearance_map, coalesce_collinear_octilinear, copper_sets_conflict,
    dist_point_to_pad, is_track_segment_clean, octilinearize_polyline, CachedOutline,
};
use crate::manual::offset_octilinear_polyline;
use kinection_model::{
    deterministic_uuid, round4, BoardState, DiffPairConstraint, Point2D, Provenance, Rect2D,
    TrackSegment, Via, WorldPad,
};
use std::collections::{BTreeSet, HashMap};

/// Route coupled differential pairs (`board.rules.diffpairs`) together before single-ended
/// PathFinder negotiation so same-layer coupled gap, width, and intra-pair skew satisfy
/// `kinema check --strict` (`max_uncoupled = 0mm`) and KiCad DRC.
pub(super) fn route_coupled_diffpairs(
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

pub(super) fn try_route_one_coupled_diffpair(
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
            .min_by(|a, b| {
                a.center
                    .dist(pp.center)
                    .total_cmp(&b.center.dist(pp.center))
            })
        {
            pairs.push((pp.clone(), np.clone()));
        }
    }
    if pairs.len() < 2 {
        for pp in &pos_pads {
            if let Some(np) = neg_pads
                .iter()
                .filter(|np| np.center.dist(pp.center) <= 4.5)
                .min_by(|a, b| {
                    a.center
                        .dist(pp.center)
                        .total_cmp(&b.center.dist(pp.center))
                })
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
    let min_gap = dp
        .min_gap_mm
        .unwrap_or(gap_mm)
        .max(board.rules.min_clearance_mm);
    let half_pitch = (width_mm + gap_mm) * 0.5;
    let bundle_width = 2.0 * width_mm + gap_mm + 0.02;

    let (Some(pos_def), Some(neg_def)) = (board.find_net(&dp.pos_net), board.find_net(&dp.neg_net))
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
    let empty_congestion = CongestionMap::new(total_cells, plane);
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
        let collect_bundle_seeds =
            |mid: Point2D, pa: &WorldPad, na: &WorldPad| -> Vec<TerminalSeed> {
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
        let target_bbox = Rect2D::new(mid_b.u, mid_b.v, mid_b.u, mid_b.v).expand(launch_rad);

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
            &empty_congestion,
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
pub(super) fn smooth_centerline_for_offset(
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
pub(super) fn build_and_verify_diffpair_copper(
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
                    if op.drill_mm.is_none()
                        && dist_point_to_pad(trunk_ep, op) < via_diam * 0.5 + 0.05
                    {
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
                if (op
                    .copper_layers
                    .iter()
                    .any(|l| l == trunk_layer || l == &pad_layer)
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
                    net_name, &pad_layer, width_mm, provenance, locked, &pts, cnt, tracks_out,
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
