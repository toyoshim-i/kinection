use crate::validate::{PlacementValidation, effective_world_courtyard, validate_placement};
use kinection_model::geom::{
    mst_edges, point_in_polygon, point_strictly_in_polygon, point_to_segment_distance,
    segment_to_segment_distance, segments_intersect, segments_properly_cross,
};
use kinection_model::{
    BoardState, ComponentSide, Diagnostic, NetDef, NetRole, PadKind, Point2D, Rect2D, WorldPad,
    codes, round4,
};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ChannelCut {
    pub between: (String, String),
    pub cut_start: Point2D,
    pub cut_end: Point2D,
    pub region: Rect2D,
    pub clearance_span_mm: f64,
    pub requested_tracks: usize,
    pub per_layer_capacity: BTreeMap<String, usize>,
    pub total_estimated_capacity: usize,
    pub crossing_nets: Vec<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CapacityEstimateReport {
    pub total_ratsnest_mst_mm: f64,
    pub total_hpwl_mm: f64,
    pub unplaced_components: usize,
    pub evaluated_cuts: usize,
    pub deficit_cuts: usize,
    pub bottleneck_cuts: Vec<ChannelCut>,
    pub placement_score: f64,
    pub validation: PlacementValidation,
    pub diagnostics: Vec<Diagnostic>,
}

#[derive(Clone)]
struct UnroutedMstEdge {
    net: String,
    a: Point2D,
    b: Point2D,
    comp_a: String,
    comp_b: String,
}

#[derive(Clone)]
struct PlacedObstacle {
    path: String,
    side: ComponentSide,
    has_thru_hole: bool,
    poly: Vec<Point2D>,
    bbox: Rect2D,
    is_component: bool,
}

#[derive(Clone, Copy)]
struct BridgeGeom {
    start: Point2D,
    end: Point2D,
    dist: f64,
    facing_half_span: f64,
    ext_a: f64,
    ext_b: f64,
}

fn closest_bridge_between_segments(
    a0: Point2D,
    a1: Point2D,
    b0: Point2D,
    b1: Point2D,
) -> BridgeGeom {
    if segments_intersect(a0, a1, b0, b1) {
        let mid = a0.lerp(a1, 0.5);
        return BridgeGeom {
            start: mid,
            end: mid,
            dist: 0.0,
            facing_half_span: 0.0,
            ext_a: 0.0,
            ext_b: 0.0,
        };
    }

    let da_u = a1.u - a0.u;
    let da_v = a1.v - a0.v;
    let len_a = da_u.hypot(da_v);
    let db_u = b1.u - b0.u;
    let db_v = b1.v - b0.v;
    let len_b = db_u.hypot(db_v);

    // If segments are nearly parallel and overlap along their tangent direction, center the cut
    // in the middle of their overlapping facing interval.
    if len_a > 1e-6 && len_b > 1e-6 {
        let dir_u = da_u / len_a;
        let dir_v = da_v / len_a;
        let sin_angle = (da_u * db_v - da_v * db_u).abs() / (len_a * len_b);
        if sin_angle < 0.08 {
            let sb0 = (b0.u - a0.u) * dir_u + (b0.v - a0.v) * dir_v;
            let sb1 = (b1.u - a0.u) * dir_u + (b1.v - a0.v) * dir_v;
            let ov_lo = 0.0_f64.max(sb0.min(sb1));
            let ov_hi = len_a.min(sb0.max(sb1));
            if ov_hi > ov_lo + 1e-4 {
                let s_mid = 0.5 * (ov_lo + ov_hi);
                let pa = Point2D::new(a0.u + dir_u * s_mid, a0.v + dir_v * s_mid);
                let (pb, _) = pa.project_onto_segment(b0, b1);
                return BridgeGeom {
                    start: pa,
                    end: pb,
                    dist: pa.dist(pb),
                    facing_half_span: 0.5 * (ov_hi - ov_lo),
                    ext_a: 0.25,
                    ext_b: 0.25,
                };
            }
        }
    }

    let cands = [
        (a0, a0.project_onto_segment(b0, b1).0),
        (a1, a1.project_onto_segment(b0, b1).0),
        (b0.project_onto_segment(a0, a1).0, b0),
        (b1.project_onto_segment(a0, a1).0, b1),
    ];
    let mut best = (cands[0].0, cands[0].1, cands[0].0.dist(cands[0].1));
    for &(pa, pb) in &cands[1..] {
        let d = pa.dist(pb);
        if d < best.2 {
            best = (pa, pb, d);
        }
    }
    BridgeGeom {
        start: best.0,
        end: best.1,
        dist: best.2,
        facing_half_span: 0.0,
        ext_a: 0.25,
        ext_b: 0.25,
    }
}

fn polygon_half_depth_along(poly: &[Point2D], boundary_pt: Point2D, inward_dir: (f64, f64)) -> f64 {
    let mut max_d = 0.0_f64;
    for p in poly {
        let d = (p.u - boundary_pt.u) * inward_dir.0 + (p.v - boundary_pt.v) * inward_dir.1;
        if d > max_d {
            max_d = d;
        }
    }
    (0.5 * max_d).clamp(0.25, 4.0)
}

fn closest_bridge_between_polygons(poly_a: &[Point2D], poly_b: &[Point2D]) -> Option<BridgeGeom> {
    if poly_a.len() < 2 || poly_b.len() < 2 {
        return None;
    }
    let edges_a = if poly_a.len() == 2 { 1 } else { poly_a.len() };
    let edges_b = if poly_b.len() == 2 { 1 } else { poly_b.len() };

    let mut best: Option<BridgeGeom> = None;
    for i in 0..edges_a {
        let a0 = poly_a[i];
        let a1 = poly_a[(i + 1) % poly_a.len()];
        for j in 0..edges_b {
            let b0 = poly_b[j];
            let b1 = poly_b[(j + 1) % poly_b.len()];
            let cand = closest_bridge_between_segments(a0, a1, b0, b1);
            let take = match best {
                None => true,
                Some(prev) => {
                    if cand.dist + 1e-4 < prev.dist {
                        true
                    } else if (cand.dist - prev.dist).abs() <= 1e-4 {
                        cand.facing_half_span > prev.facing_half_span
                    } else {
                        false
                    }
                }
            };
            if take {
                best = Some(cand);
            }
        }
    }
    if let Some(mut b) = best {
        if b.dist > 1e-6 {
            let n_u = (b.end.u - b.start.u) / b.dist;
            let n_v = (b.end.v - b.start.v) / b.dist;
            b.ext_a = if poly_a.len() >= 3 {
                polygon_half_depth_along(poly_a, b.start, (-n_u, -n_v))
            } else {
                0.05
            };
            b.ext_b = if poly_b.len() >= 3 {
                polygon_half_depth_along(poly_b, b.end, (n_u, n_v))
            } else {
                0.05
            };
        }
        Some(b)
    } else {
        None
    }
}

fn cut_passes_through_polygon(cut_start: Point2D, cut_end: Point2D, poly: &[Point2D]) -> bool {
    if poly.len() < 3 {
        return false;
    }
    let p0 = cut_start.lerp(cut_end, 0.02);
    let p1 = cut_start.lerp(cut_end, 0.98);
    let mid = cut_start.lerp(cut_end, 0.5);

    if point_strictly_in_polygon(p0, poly, 1e-4)
        || point_strictly_in_polygon(p1, poly, 1e-4)
        || point_strictly_in_polygon(mid, poly, 1e-4)
    {
        return true;
    }

    for i in 0..poly.len() {
        let e0 = poly[i];
        let e1 = poly[(i + 1) % poly.len()];
        if segments_properly_cross(p0, p1, e0, e1, 1e-5) {
            return true;
        }
    }
    false
}

fn mst_edge_crosses_cut(
    edge: &UnroutedMstEdge,
    between: &(String, String),
    bridge: BridgeGeom,
) -> bool {
    // A direct pin-to-pin connection between the two components forming the cut runs *across*
    // the bridge between them rather than competing as a pass-through lane *between* them.
    if (edge.comp_a == between.0 && edge.comp_b == between.1)
        || (edge.comp_a == between.1 && edge.comp_b == between.0)
    {
        return false;
    }

    if segments_intersect(edge.a, edge.b, bridge.start, bridge.end) {
        return true;
    }

    let len = bridge.dist;
    if len <= 1e-6 {
        return false;
    }

    let mid = bridge.start.lerp(bridge.end, 0.5);
    let n_u = (bridge.end.u - bridge.start.u) / len;
    let n_v = (bridge.end.v - bridge.start.v) / len;
    let t_u = -n_v;
    let t_v = n_u;

    let da0_u = edge.a.u - mid.u;
    let da0_v = edge.a.v - mid.v;
    let s0 = da0_u * t_u + da0_v * t_v;
    let w0 = da0_u * n_u + da0_v * n_v;

    let da1_u = edge.b.u - mid.u;
    let da1_v = edge.b.v - mid.v;
    let s1 = da1_u * t_u + da1_v * t_v;
    let w1 = da1_u * n_u + da1_v * n_v;

    let s_lo = s0.min(s1);
    let s_hi = s0.max(s1);
    if s_hi - s_lo < 0.35 {
        return false;
    }

    // Collinear topological cut segment extending to the midline of facing obstacle courtyards:
    // any foreign ratsnest chord piercing the facing half of obstacle A or B must detour into this channel.
    let demand_start = Point2D::new(
        bridge.start.u - n_u * bridge.ext_a,
        bridge.start.v - n_v * bridge.ext_a,
    );
    let demand_end = Point2D::new(
        bridge.end.u + n_u * bridge.ext_b,
        bridge.end.v + n_v * bridge.ext_b,
    );
    if segments_intersect(edge.a, edge.b, demand_start, demand_end) {
        return true;
    }

    let half_s = bridge.facing_half_span.max(0.5);
    let ov_s0 = s_lo.max(-half_s);
    let ov_s1 = s_hi.min(half_s);
    let crosses_center = s0 * s1 <= 0.0;
    let enters_channel = ov_s1 - ov_s0 >= 0.25;
    if !crosses_center && !enters_channel {
        return false;
    }

    let s_eval = 0.0_f64.clamp(ov_s0, ov_s1);
    let denom = s1 - s0;
    let w_eval = if denom.abs() > 1e-9 {
        w0 + ((s_eval - s0) / denom) * (w1 - w0)
    } else {
        0.5 * (w0 + w1)
    };

    w_eval >= -0.5 * len - bridge.ext_a && w_eval <= 0.5 * len + bridge.ext_b
}

fn collect_placed_pads_for_net(net_def: &NetDef, all_world_pads: &[WorldPad]) -> Vec<WorldPad> {
    let mut out: Vec<WorldPad> = all_world_pads
        .iter()
        .filter(|wp| wp.net.as_deref() == Some(net_def.name.as_str()))
        .cloned()
        .collect();

    for pref in &net_def.pads {
        let already = out.iter().any(|wp| {
            (wp.component_path == pref.component_path
                || (!pref.component_ref.is_empty() && wp.component_ref == pref.component_ref))
                && wp.pad_number == pref.pad_number
        });
        if !already {
            if let Some(wp) = all_world_pads.iter().find(|wp| {
                (wp.component_path == pref.component_path
                    || (!pref.component_ref.is_empty() && wp.component_ref == pref.component_ref))
                    && wp.pad_number == pref.pad_number
            }) {
                out.push(wp.clone());
            }
        }
    }
    out
}

fn compute_layer_capacities(
    board: &BoardState,
    cut_start: Point2D,
    cut_end: Point2D,
    clearance_span_mm: f64,
) -> (BTreeMap<String, usize>, usize) {
    let default_width = board
        .rules
        .default_netclass
        .track_width_mm
        .max(board.rules.min_track_width_mm);
    let default_clearance = board
        .rules
        .default_netclass
        .clearance_mm
        .max(board.rules.min_clearance_mm);
    let pitch = (default_width + default_clearance).max(0.05);

    let cut_mid = cut_start.lerp(cut_end, 0.5);
    let cut_len = clearance_span_mm.max(1e-6);
    let dir_u = (cut_end.u - cut_start.u) / cut_len;
    let dir_v = (cut_end.v - cut_start.v) / cut_len;

    let mut per_layer = BTreeMap::new();
    let mut total = 0usize;

    for layer in &board.stackup.copper_layers {
        let blocked_by_keepout = board.keepouts.iter().any(|ko| {
            if !ko.forbid_tracks || !ko.applies_to_layer(layer) || ko.polygon.len() < 3 {
                return false;
            }
            if point_in_polygon(cut_mid, &ko.polygon)
                || point_strictly_in_polygon(cut_start.lerp(cut_end, 0.25), &ko.polygon, 1e-4)
                || point_strictly_in_polygon(cut_start.lerp(cut_end, 0.75), &ko.polygon, 1e-4)
            {
                return true;
            }
            for i in 0..ko.polygon.len() {
                let e0 = ko.polygon[i];
                let e1 = ko.polygon[(i + 1) % ko.polygon.len()];
                if segments_properly_cross(cut_start, cut_end, e0, e1, 1e-5) {
                    return true;
                }
            }
            false
        });

        if blocked_by_keepout {
            per_layer.insert(layer.clone(), 0);
            continue;
        }

        // Collect 1D intervals [lo, hi] along `0..clearance_span_mm` occupied by existing/locked tracks
        // on this layer so multi-segment track vertices on the cut are never double-subtracted.
        let mut intervals: Vec<(f64, f64)> = Vec::new();
        for seg in &board.tracks {
            if &seg.layer != layer {
                continue;
            }
            let dist = segment_to_segment_distance(seg.start, seg.end, cut_start, cut_end);
            if dist <= seg.width_mm * 0.5 + 1e-4 {
                let seg_clr = board
                    .find_net(&seg.net)
                    .map_or(default_clearance, |n| board.rules.effective_clearance(n));
                let half_occ = (seg.width_mm + seg_clr) * 0.5;

                // Project closest point onto `cut_start..cut_end`
                let sample = if point_to_segment_distance(seg.start, cut_start, cut_end)
                    <= point_to_segment_distance(seg.end, cut_start, cut_end)
                {
                    if segments_intersect(seg.start, seg.end, cut_start, cut_end) {
                        line_intersection_or_proj(seg.start, seg.end, cut_start, cut_end)
                    } else {
                        seg.start.project_onto_segment(cut_start, cut_end).0
                    }
                } else if segments_intersect(seg.start, seg.end, cut_start, cut_end) {
                    line_intersection_or_proj(seg.start, seg.end, cut_start, cut_end)
                } else {
                    seg.end.project_onto_segment(cut_start, cut_end).0
                };

                let pos = ((sample.u - cut_start.u) * dir_u + (sample.v - cut_start.v) * dir_v)
                    .clamp(0.0, clearance_span_mm);
                let lo = (pos - half_occ).max(0.0);
                let hi = (pos + half_occ).min(clearance_span_mm);
                if hi > lo {
                    intervals.push((lo, hi));
                }
            }
        }

        intervals.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
        let mut occupied = 0.0;
        let mut cur: Option<(f64, f64)> = None;
        for (lo, hi) in intervals {
            match cur {
                None => cur = Some((lo, hi)),
                Some((c_lo, c_hi)) if lo <= c_hi + 1e-4 => {
                    cur = Some((c_lo, c_hi.max(hi)));
                }
                Some((c_lo, c_hi)) => {
                    occupied += c_hi - c_lo;
                    cur = Some((lo, hi));
                }
            }
        }
        if let Some((c_lo, c_hi)) = cur {
            occupied += c_hi - c_lo;
        }

        let avail = (clearance_span_mm - occupied).max(0.0);
        let cap = ((avail + 1e-6) / pitch).floor() as usize;
        per_layer.insert(layer.clone(), cap);
        total += cap;
    }

    (per_layer, total)
}

fn line_intersection_or_proj(a0: Point2D, a1: Point2D, b0: Point2D, b1: Point2D) -> Point2D {
    let r_u = a1.u - a0.u;
    let r_v = a1.v - a0.v;
    let s_u = b1.u - b0.u;
    let s_v = b1.v - b0.v;
    let denom = r_u * s_v - r_v * s_u;
    if denom.abs() <= 1e-9 {
        return a0.lerp(a1, 0.5).project_onto_segment(b0, b1).0;
    }
    let qp_u = b0.u - a0.u;
    let qp_v = b0.v - a0.v;
    let u_param = ((qp_u * r_v - qp_v * r_u) / denom).clamp(0.0, 1.0);
    b0.lerp(b1, u_param)
}

/// Perform fast pre-route geometric channel-cut capacity analysis and placement quality scoring.
pub fn estimate_routing_capacity(board: &BoardState) -> CapacityEstimateReport {
    let validation = validate_placement(board);
    let unplaced_components = validation.unplaced_components.len();
    let all_world_pads = board.world_pads();

    // 1. Build per-net MST segments and HPWL for unrouted non-Pour nets with >= 2 placed pads.
    let mut mst_segments: Vec<UnroutedMstEdge> = Vec::new();
    let mut total_ratsnest_mst_mm = 0.0;
    let mut total_hpwl_mm = 0.0;

    for net in &board.nets {
        if net.role == NetRole::Pour {
            continue;
        }
        let net_pads = collect_placed_pads_for_net(net, &all_world_pads);
        if net_pads.len() < 2 {
            continue;
        }

        if let Some(bbox) = Rect2D::from_points(
            &net_pads.iter().map(|p| p.center).collect::<Vec<_>>(),
        ) {
            total_hpwl_mm += bbox.width() + bbox.height();
        }

        let conn = board.net_connectivity(&net.name);
        if conn.is_fully_routed() && conn.placed_pads == net_pads.len() {
            continue;
        }

        if conn.pad_clusters.len() >= 2 && (conn.track_length_mm > 0.0 || conn.via_count > 0) {
            // Partially routed net: build MST across disconnected pad clusters using closest cluster pads.
            let reps: Vec<&WorldPad> = conn.pad_clusters.iter().map(|c| &c[0]).collect();
            let pts: Vec<Point2D> = reps.iter().map(|p| p.center).collect();
            for (ia, ib, dist) in mst_edges(&pts) {
                total_ratsnest_mst_mm += dist;
                mst_segments.push(UnroutedMstEdge {
                    net: net.name.clone(),
                    a: reps[ia].center,
                    b: reps[ib].center,
                    comp_a: reps[ia].component_path.clone(),
                    comp_b: reps[ib].component_path.clone(),
                });
            }
        } else {
            let pts: Vec<Point2D> = net_pads.iter().map(|p| p.center).collect();
            for (ia, ib, dist) in mst_edges(&pts) {
                total_ratsnest_mst_mm += dist;
                mst_segments.push(UnroutedMstEdge {
                    net: net.name.clone(),
                    a: net_pads[ia].center,
                    b: net_pads[ib].center,
                    comp_a: net_pads[ia].component_path.clone(),
                    comp_b: net_pads[ib].component_path.clone(),
                });
            }
        }
    }

    // 2. Collect placed component courtyard obstacles
    let mut comp_obs: Vec<PlacedObstacle> = Vec::new();
    for comp in &board.components {
        let Some(pl) = comp.placement else {
            continue;
        };
        let Some(poly) = effective_world_courtyard(board, comp) else {
            continue;
        };
        let Some(bbox) = Rect2D::from_points(&poly) else {
            continue;
        };
        let has_thru_hole = board
            .footprints
            .get(&comp.footprint_id)
            .is_some_and(|fp| fp.pads.iter().any(|p| p.kind != PadKind::Smd));
        comp_obs.push(PlacedObstacle {
            path: comp.path.clone(),
            side: pl.side,
            has_thru_hole,
            poly,
            bbox,
            is_component: true,
        });
    }
    comp_obs.sort_by(|a, b| a.path.cmp(&b.path));

    let blocked_by_third_comp = |bridge: BridgeGeom,
                                 skip_a: Option<usize>,
                                 skip_b: Option<usize>,
                                 side_filter: Option<ComponentSide>|
     -> bool {
        let cut_bbox = Rect2D::from_points(&[bridge.start, bridge.end])
            .unwrap_or_default()
            .expand(0.01);
        for (k, third) in comp_obs.iter().enumerate() {
            if Some(k) == skip_a || Some(k) == skip_b {
                continue;
            }
            if let Some(side) = side_filter {
                if third.side != side && !third.has_thru_hole {
                    continue;
                }
            }
            if !third.bbox.intersects(cut_bbox) {
                continue;
            }
            if cut_passes_through_polygon(bridge.start, bridge.end, &third.poly) {
                return true;
            }
        }
        false
    };

    let mut candidate_cuts: Vec<((String, String), BridgeGeom, bool, bool)> = Vec::new();

    // (a) Pairs of placed component courtyards within 25.0 mm
    for i in 0..comp_obs.len() {
        for j in (i + 1)..comp_obs.len() {
            if comp_obs[i].side != comp_obs[j].side
                && !comp_obs[i].has_thru_hole
                && !comp_obs[j].has_thru_hole
            {
                continue;
            }
            if comp_obs[i].bbox.dist_to_rect(comp_obs[j].bbox) > 25.0 {
                continue;
            }
            if let Some(bridge) =
                closest_bridge_between_polygons(&comp_obs[i].poly, &comp_obs[j].poly)
            {
                if bridge.dist > 0.05
                    && bridge.dist <= 25.0
                    && !blocked_by_third_comp(
                        bridge,
                        Some(i),
                        Some(j),
                        Some(comp_obs[i].side),
                    )
                {
                    candidate_cuts.push((
                        (comp_obs[i].path.clone(), comp_obs[j].path.clone()),
                        bridge,
                        comp_obs[i].is_component,
                        comp_obs[j].is_component,
                    ));
                }
            }
        }
    }

    // (b) Placed component courtyards to nearby keepout polygons and internal cutouts (within 25.0 mm)
    for (i, comp) in comp_obs.iter().enumerate() {
        for ko in &board.keepouts {
            if (!ko.forbid_tracks && !ko.forbid_footprints) || ko.polygon.len() < 3 {
                continue;
            }
            let Some(ko_bbox) = Rect2D::from_points(&ko.polygon) else {
                continue;
            };
            if comp.bbox.dist_to_rect(ko_bbox) > 25.0 {
                continue;
            }
            if let Some(bridge) = closest_bridge_between_polygons(&comp.poly, &ko.polygon) {
                if bridge.dist > 0.05
                    && bridge.dist <= 25.0
                    && !blocked_by_third_comp(bridge, Some(i), None, Some(comp.side))
                {
                    candidate_cuts.push((
                        (comp.path.clone(), format!("keepout:{}", ko.name)),
                        bridge,
                        true,
                        false,
                    ));
                }
            }
        }

        for (ci, cutout) in board.outline.cutouts.iter().enumerate() {
            let cut_poly = cutout.discretize(0.05);
            if cut_poly.len() < 3 {
                continue;
            }
            let Some(cut_bbox) = Rect2D::from_points(&cut_poly) else {
                continue;
            };
            if comp.bbox.dist_to_rect(cut_bbox) > 25.0 {
                continue;
            }
            if let Some(bridge) = closest_bridge_between_polygons(&comp.poly, &cut_poly) {
                if bridge.dist > 0.05
                    && bridge.dist <= 25.0
                    && !blocked_by_third_comp(bridge, Some(i), None, Some(comp.side))
                {
                    candidate_cuts.push((
                        (comp.path.clone(), format!("cutout:{ci}")),
                        bridge,
                        true,
                        false,
                    ));
                }
            }
        }
    }

    // (c) Placed component courtyards to closest board outer outline edges (within 15.0 mm)
    if !board.outline.outer.is_empty() {
        let outer_poly = board.outline.outer.discretize(0.05);
        if outer_poly.len() >= 3 {
            for (i, comp) in comp_obs.iter().enumerate() {
                let mut edge_bridges: Vec<BridgeGeom> = Vec::new();
                for ei in 0..outer_poly.len() {
                    let b0 = outer_poly[ei];
                    let b1 = outer_poly[(ei + 1) % outer_poly.len()];
                    if let Some(bridge) = closest_bridge_between_polygons(&comp.poly, &[b0, b1]) {
                        if bridge.dist > 0.05 && bridge.dist <= 15.0 {
                            edge_bridges.push(bridge);
                        }
                    }
                }
                edge_bridges.sort_by(|a, b| {
                    a.dist
                        .partial_cmp(&b.dist)
                        .unwrap_or(std::cmp::Ordering::Equal)
                        .then_with(|| {
                            b.facing_half_span
                                .partial_cmp(&a.facing_half_span)
                                .unwrap_or(std::cmp::Ordering::Equal)
                        })
                });

                let mut chosen_dirs: Vec<(f64, f64)> = Vec::new();
                for bridge in edge_bridges {
                    let du = (bridge.end.u - bridge.start.u) / bridge.dist;
                    let dv = (bridge.end.v - bridge.start.v) / bridge.dist;
                    if chosen_dirs
                        .iter()
                        .any(|&(cu, cv)| cu * du + cv * dv > std::f64::consts::FRAC_1_SQRT_2)
                    {
                        continue;
                    }
                    chosen_dirs.push((du, dv));
                    if !blocked_by_third_comp(bridge, Some(i), None, Some(comp.side)) {
                        let edge_label = cardinal_outline_label(du, dv);
                        candidate_cuts.push((
                            (comp.path.clone(), edge_label),
                            bridge,
                            true,
                            false,
                        ));
                    }
                }
            }
        }
    }

    // 3. Evaluate all candidate cuts
    let evaluated_cuts = candidate_cuts.len();
    let mut deficit_cuts = 0usize;
    let mut bottleneck_cuts = Vec::new();
    let mut diagnostics = validation.diagnostics.clone();

    for (between, bridge, is_comp_a, is_comp_b) in candidate_cuts {
        let mut requested_tracks = 0usize;
        let mut crossing_set = BTreeSet::new();
        for edge in &mst_segments {
            if mst_edge_crosses_cut(edge, &between, bridge) {
                requested_tracks += 1;
                crossing_set.insert(edge.net.clone());
            }
        }

        let cut_start = bridge.start.round4();
        let cut_end = bridge.end.round4();
        let clearance_span_mm = round4(bridge.dist);
        let region = Rect2D::from_points(&[cut_start, cut_end])
            .unwrap_or_default()
            .expand(0.5)
            .round4();

        let (per_layer_capacity, total_estimated_capacity) =
            compute_layer_capacities(board, cut_start, cut_end, bridge.dist);
        let crossing_nets: Vec<String> = crossing_set.into_iter().collect();

        if requested_tracks > total_estimated_capacity && requested_tracks > 0 {
            deficit_cuts += 1;
            let mut instances = Vec::new();
            if is_comp_a {
                instances.push(between.0.clone());
            }
            if is_comp_b {
                instances.push(between.1.clone());
            }
            diagnostics.push(
                Diagnostic::warning(
                    codes::CHANNEL_CAPACITY_DEFICIT,
                    format!(
                        "Channel between '{}' and '{}' (span {:.2} mm) demands {} tracks ({} nets) but has estimated capacity {}",
                        between.0,
                        between.1,
                        clearance_span_mm,
                        requested_tracks,
                        crossing_nets.len(),
                        total_estimated_capacity
                    ),
                )
                .with_location(cut_start.lerp(cut_end, 0.5))
                .with_region(region)
                .with_instances(instances)
                .with_nets(crossing_nets.clone())
                .with_details(serde_json::json!({
                    "between": [between.0, between.1],
                    "requested_tracks": requested_tracks,
                    "estimated_capacity": total_estimated_capacity,
                    "per_layer_capacity": per_layer_capacity,
                    "clearance_span_mm": clearance_span_mm,
                })),
            );
        }

        if requested_tracks > 0 {
            bottleneck_cuts.push(ChannelCut {
                between,
                cut_start,
                cut_end,
                region,
                clearance_span_mm,
                requested_tracks,
                per_layer_capacity,
                total_estimated_capacity,
                crossing_nets,
            });
        }
    }

    // Sort worst deficit first, then highest utilization ratio, then requested_tracks descending.
    bottleneck_cuts.sort_by(|a, b| {
        let def_a = a.requested_tracks.saturating_sub(a.total_estimated_capacity);
        let def_b = b.requested_tracks.saturating_sub(b.total_estimated_capacity);
        let util_a = (a.requested_tracks as f64) / ((a.total_estimated_capacity.max(1)) as f64);
        let util_b = (b.requested_tracks as f64) / ((b.total_estimated_capacity.max(1)) as f64);
        def_b
            .cmp(&def_a)
            .then_with(|| {
                util_b
                    .partial_cmp(&util_a)
                    .unwrap_or(std::cmp::Ordering::Equal)
            })
            .then_with(|| b.requested_tracks.cmp(&a.requested_tracks))
            .then_with(|| a.between.cmp(&b.between))
    });

    let total_ratsnest_mst_mm = round4(total_ratsnest_mst_mm);
    let total_hpwl_mm = round4(total_hpwl_mm);
    let hard_violations = validation.overlaps.len()
        + validation.out_of_outline.len()
        + validation.keepout_violations.len();
    let placement_score = round4(
        total_ratsnest_mst_mm
            + 1000.0 * (unplaced_components as f64)
            + 5000.0 * (hard_violations as f64)
            + 1000.0 * (validation.decouple_violations.len() as f64)
            + 500.0 * (deficit_cuts as f64),
    );

    CapacityEstimateReport {
        total_ratsnest_mst_mm,
        total_hpwl_mm,
        unplaced_components,
        evaluated_cuts,
        deficit_cuts,
        bottleneck_cuts,
        placement_score,
        validation,
        diagnostics,
    }
}

fn cardinal_outline_label(du: f64, dv: f64) -> String {
    if dv.abs() >= du.abs() {
        if dv >= 0.0 {
            "outline:north".into()
        } else {
            "outline:south".into()
        }
    } else if du >= 0.0 {
        "outline:east".into()
    } else {
        "outline:west".into()
    }
}
