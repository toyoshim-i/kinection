use crate::validate::{effective_world_courtyard, validate_placement, PlacementValidation};
use kinection_model::cdt::CdtBuilder;
use kinection_model::geom::{
    mst_edges, point_in_polygon, point_strictly_in_polygon, point_to_segment_distance,
    segment_to_segment_distance, segments_intersect, segments_properly_cross,
};
use kinection_model::spatial::FlatBvh;
use kinection_model::{
    codes, round4, BoardState, ComponentSide, Diagnostic, NetDef, NetRole, PadKind, Point2D,
    Rect2D, WorldPad,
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

/// Advisory hint suggesting a two-pin swap on a component bank (to be applied in Kinema `.v`)
/// that strictly untangles ratsnest crossings without increasing wirelength excessively.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PinSwapHint {
    pub component: String,
    pub pad_a: String,
    pub net_a: String,
    pub pad_b: String,
    pub net_b: String,
    pub crossings_reduced: usize,
    pub wirelength_delta_mm: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CapacityEstimateReport {
    pub total_ratsnest_mst_mm: f64,
    pub total_hpwl_mm: f64,
    pub ratsnest_crossings: usize,
    pub unplaced_components: usize,
    pub evaluated_cuts: usize,
    pub deficit_cuts: usize,
    pub bottleneck_cuts: Vec<ChannelCut>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub pin_swap_hints: Vec<PinSwapHint>,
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
    pad_a: String,
    comp_b: String,
    pad_b: String,
    layer_mask: u8,
}

#[derive(Clone)]
struct PlacedObstacle {
    path: String,
    side: ComponentSide,
    has_thru_hole: bool,
    poly: Vec<Point2D>,
    bbox: Rect2D,
    opp_polys: Vec<(Rect2D, Vec<Point2D>)>,
}

#[derive(Clone, Copy)]
struct BridgeGeom {
    start: Point2D,
    end: Point2D,
    dist: f64,
    normal: (f64, f64),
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
            normal: (1.0, 0.0),
            facing_half_span: 0.0,
            ext_a: 0.25,
            ext_b: 0.25,
        };
    }

    let da_u = a1.u - a0.u;
    let da_v = a1.v - a0.v;
    let len_a = da_u.hypot(da_v);
    let db_u = b1.u - b0.u;
    let db_v = b1.v - b0.v;
    let len_b = db_u.hypot(db_v);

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
                let dist = pa.dist(pb);
                let normal = if dist > 1e-6 {
                    ((pb.u - pa.u) / dist, (pb.v - pa.v) / dist)
                } else {
                    (-dir_v, dir_u)
                };
                return BridgeGeom {
                    start: pa,
                    end: pb,
                    dist,
                    normal,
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
    let normal = if best.2 > 1e-6 {
        (
            (best.1.u - best.0.u) / best.2,
            (best.1.v - best.0.v) / best.2,
        )
    } else {
        (1.0, 0.0)
    };
    BridgeGeom {
        start: best.0,
        end: best.1,
        dist: best.2,
        normal,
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
        let (n_u, n_v) = if b.dist > 1e-6 {
            (
                (b.end.u - b.start.u) / b.dist,
                (b.end.v - b.start.v) / b.dist,
            )
        } else {
            let ca = Rect2D::from_points(poly_a).map_or(b.start, Rect2D::center);
            let cb = Rect2D::from_points(poly_b).map_or(b.end, Rect2D::center);
            let d = ca.dist(cb);
            if d > 1e-6 {
                ((cb.u - ca.u) / d, (cb.v - ca.v) / d)
            } else {
                b.normal
            }
        };
        b.normal = (n_u, n_v);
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
    if (edge.comp_a == between.0 && edge.comp_b == between.1)
        || (edge.comp_a == between.1 && edge.comp_b == between.0)
    {
        return false;
    }

    if bridge.dist > 1e-6 && segments_intersect(edge.a, edge.b, bridge.start, bridge.end) {
        return true;
    }

    let len = bridge.dist;
    let (n_u, n_v) = bridge.normal;
    if n_u.hypot(n_v) <= 1e-6 {
        return false;
    }

    let mid = bridge.start.lerp(bridge.end, 0.5);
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

    // Determine whether this chord starts/ends on one of the two bounding obstacles.
    // For incident chords, restrict inward extension to facing-side pads (<= 1.0 mm inset) so
    // pins exiting the opposite face of an IC are NOT falsely counted in this cut.
    let inc_a = edge.comp_a == between.0 || edge.comp_b == between.0;
    let inc_b = edge.comp_a == between.1 || edge.comp_b == between.1;
    let eff_ext_a = if inc_a {
        bridge.ext_a.min(1.0)
    } else {
        bridge.ext_a
    };
    let eff_ext_b = if inc_b {
        bridge.ext_b.min(1.0)
    } else {
        bridge.ext_b
    };

    if inc_a {
        let w_pad = if edge.comp_a == between.0 { w0 } else { w1 };
        if w_pad < -0.5 * len - eff_ext_a - 1e-4 {
            return false;
        }
    }
    if inc_b {
        let w_pad = if edge.comp_a == between.1 { w0 } else { w1 };
        if w_pad > 0.5 * len + eff_ext_b + 1e-4 {
            return false;
        }
    }

    let demand_start = Point2D::new(
        bridge.start.u - n_u * eff_ext_a,
        bridge.start.v - n_v * eff_ext_a,
    );
    let demand_end = Point2D::new(
        bridge.end.u + n_u * eff_ext_b,
        bridge.end.v + n_v * eff_ext_b,
    );
    if segments_intersect(edge.a, edge.b, demand_start, demand_end) {
        return true;
    }

    let half_s = bridge.facing_half_span.max(0.5);
    let ov_s0 = s_lo.max(-half_s);
    let ov_s1 = s_hi.min(half_s);
    let crosses_center = s0 * s1 <= 0.0;
    // Non-incident pass-through chords must actually cross the channel centerline (`s = 0`).
    // Incident pads on the facing edge may enter and exit one end of the channel.
    let enters_channel = (inc_a || inc_b) && (ov_s1 - ov_s0 >= 0.25);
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

    w_eval >= -0.5 * len - eff_ext_a && w_eval <= 0.5 * len + eff_ext_b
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

fn pad_layer_mask(board: &BoardState, pad: &WorldPad) -> u8 {
    let mut mask = 0u8;
    for (idx, lname) in board.stackup.copper_layers.iter().enumerate().take(8) {
        if pad.copper_layers.contains(lname) {
            mask |= 1u8 << idx;
        }
    }
    if mask == 0 {
        mask = 1;
    }
    mask
}

fn compute_layer_capacities(
    board: &BoardState,
    all_world_pads: &[WorldPad],
    cut_start: Point2D,
    cut_end: Point2D,
    clearance_span_mm: f64,
    skip_comps: (Option<&str>, Option<&str>),
    crossing_nets: &BTreeSet<String>,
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

    if clearance_span_mm <= 1e-6 {
        let mut per_layer = BTreeMap::new();
        for layer in &board.stackup.copper_layers {
            per_layer.insert(layer.clone(), 0);
        }
        return (per_layer, 0);
    }

    let cut_len = clearance_span_mm.max(1e-6);
    let dir_u = (cut_end.u - cut_start.u) / cut_len;
    let dir_v = (cut_end.v - cut_start.v) / cut_len;

    let mut per_layer = BTreeMap::new();
    let mut total = 0usize;

    for layer in &board.stackup.copper_layers {
        let mut intervals: Vec<(f64, f64)> = Vec::new();

        // 1. Keepout intervals along the cut (respecting `allow_nets` when crossing nets are known)
        for ko in &board.keepouts {
            if !ko.forbid_tracks || !ko.applies_to_layer(layer) || ko.polygon.len() < 3 {
                continue;
            }
            if !ko.allow_nets.is_empty()
                && !crossing_nets.is_empty()
                && crossing_nets
                    .iter()
                    .all(|n| ko.allow_nets.iter().any(|a| a == n))
            {
                continue;
            }
            // Collect all crossing parameters `t` in [0, 1] along `cut_start -> cut_end`.
            let mut ts = vec![0.0_f64, 1.0_f64];
            for i in 0..ko.polygon.len() {
                let e0 = ko.polygon[i];
                let e1 = ko.polygon[(i + 1) % ko.polygon.len()];
                if segments_intersect(cut_start, cut_end, e0, e1) {
                    let pt = line_intersection_or_proj(e0, e1, cut_start, cut_end);
                    let t = (((pt.u - cut_start.u) * dir_u + (pt.v - cut_start.v) * dir_v)
                        / cut_len)
                        .clamp(0.0, 1.0);
                    ts.push(t);
                }
            }
            ts.sort_by(|a, b| a.total_cmp(b));
            for win in ts.windows(2) {
                if win[1] - win[0] <= 1e-6 {
                    continue;
                }
                let mid = cut_start.lerp(cut_end, 0.5 * (win[0] + win[1]));
                if point_in_polygon(mid, &ko.polygon) {
                    intervals.push((win[0] * clearance_span_mm, win[1] * clearance_span_mm));
                }
            }
        }

        // 2. Copper pads from third-party components (e.g., B.Cu SMD under an F.Cu gap or THT pads)
        for pad in all_world_pads {
            if skip_comps.0 == Some(pad.component_path.as_str())
                || skip_comps.1 == Some(pad.component_path.as_str())
                || !pad.copper_layers.contains(layer)
            {
                continue;
            }
            let pad_clr = pad
                .net
                .as_deref()
                .and_then(|n| board.find_net(n))
                .map_or(default_clearance, |n| board.rules.effective_clearance(n));
            if pad.dist_to_segment(cut_start, cut_end) <= pad_clr + 1e-4 {
                let (ew, eh) = pad.effective_size();
                let rad = pad.angle_deg.to_radians();
                let (s, c) = rad.sin_cos();
                let proj_u = (c * dir_u + s * dir_v).abs();
                let proj_v = (-s * dir_u + c * dir_v).abs();
                let half_occ = 0.5 * (ew * proj_u + eh * proj_v) + pad_clr;
                let sample = pad.center.project_onto_segment(cut_start, cut_end).0;
                let pos = ((sample.u - cut_start.u) * dir_u + (sample.v - cut_start.v) * dir_v)
                    .clamp(0.0, clearance_span_mm);
                let lo = (pos - half_occ).max(0.0);
                let hi = (pos + half_occ).min(clearance_span_mm);
                if hi > lo {
                    intervals.push((lo, hi));
                }
            }
        }

        // 3. Existing tracks on this layer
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

        // 4. Existing vias spanning this layer
        for via in &board.vias {
            if !board.via_spans_layer(via, layer) {
                continue;
            }
            let dist = point_to_segment_distance(via.at, cut_start, cut_end);
            if dist <= via.diameter_mm * 0.5 + 1e-4 {
                let via_clr = board
                    .find_net(&via.net)
                    .map_or(default_clearance, |n| board.rules.effective_clearance(n));
                let half_occ = (via.diameter_mm + via_clr) * 0.5;
                let sample = via.at.project_onto_segment(cut_start, cut_end).0;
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

/// Add a polygon to `CdtBuilder` with edges subdivided every `max_step_mm` so long facing
/// courtyard/outline boundaries always share direct free-space CDT portals.
fn add_subdivided_polygon_to_cdt(
    cdt: &mut CdtBuilder,
    poly: &[Point2D],
    tag: u32,
    max_step_mm: f64,
) {
    if poly.is_empty() {
        return;
    }
    if poly.len() == 1 {
        cdt.add_point(poly[0], tag);
        return;
    }
    let n = poly.len();
    let edge_count = if n == 2 { 1 } else { n };
    for i in 0..edge_count {
        let a = poly[i];
        let b = poly[(i + 1) % n];
        let len = a.dist(b);
        let steps = ((len / max_step_mm).ceil() as usize).clamp(1, 32);
        let mut prev = a;
        for s in 1..=steps {
            let next = if s == steps {
                b
            } else {
                a.lerp(b, (s as f64) / (steps as f64))
            };
            cdt.add_constraint_segment(prev, next, tag, tag);
            prev = next;
        }
    }
}

#[derive(Clone, PartialEq, Eq, PartialOrd, Ord)]
enum CutSiteId {
    Comp(usize),
    Keepout(usize),
    Cutout(usize),
    OutlineEdge(usize),
}

/// Discover free-space-adjacent obstacle pairs using Constrained Delaunay Triangulation (`CdtBuilder`)
/// on each active component side (`Front` and `Back`).
fn discover_cdt_adjacent_pairs(
    board: &BoardState,
    comp_obs: &[PlacedObstacle],
    outer_poly: &[Point2D],
    cutout_polys: &[Vec<Point2D>],
    side: ComponentSide,
) -> BTreeSet<(CutSiteId, CutSiteId)> {
    let mut sites: Vec<CutSiteId> = Vec::new();
    let mut builder = CdtBuilder::new();

    for (ci, comp) in comp_obs.iter().enumerate() {
        if comp.side == side {
            let tag = (sites.len() + 1) as u32;
            sites.push(CutSiteId::Comp(ci));
            add_subdivided_polygon_to_cdt(&mut builder, &comp.poly, tag, 2.8);
        } else if !comp.opp_polys.is_empty() {
            let tag = (sites.len() + 1) as u32;
            sites.push(CutSiteId::Comp(ci));
            for (_, op) in &comp.opp_polys {
                add_subdivided_polygon_to_cdt(&mut builder, op, tag, 2.8);
            }
        } else if comp.has_thru_hole {
            let tag = (sites.len() + 1) as u32;
            sites.push(CutSiteId::Comp(ci));
            add_subdivided_polygon_to_cdt(&mut builder, &comp.poly, tag, 2.8);
        }
    }

    if sites.is_empty() {
        return BTreeSet::new();
    }

    let side_layer = match side {
        ComponentSide::Front => "F.Cu",
        ComponentSide::Back => "B.Cu",
    };

    for (ki, ko) in board.keepouts.iter().enumerate() {
        if (!ko.forbid_tracks && !ko.forbid_footprints)
            || !ko.applies_to_layer(side_layer)
            || ko.polygon.len() < 3
        {
            continue;
        }
        let tag = (sites.len() + 1) as u32;
        sites.push(CutSiteId::Keepout(ki));
        add_subdivided_polygon_to_cdt(&mut builder, &ko.polygon, tag, 3.0);
    }

    for (ci, cut_poly) in cutout_polys.iter().enumerate() {
        if cut_poly.len() < 3 {
            continue;
        }
        let tag = (sites.len() + 1) as u32;
        sites.push(CutSiteId::Cutout(ci));
        add_subdivided_polygon_to_cdt(&mut builder, cut_poly, tag, 3.0);
    }

    if outer_poly.len() >= 3 {
        for ei in 0..outer_poly.len() {
            let a = outer_poly[ei];
            let b = outer_poly[(ei + 1) % outer_poly.len()];
            let tag = (sites.len() + 1) as u32;
            sites.push(CutSiteId::OutlineEdge(ei));
            add_subdivided_polygon_to_cdt(&mut builder, &[a, b], tag, 4.0);
        }
    }

    let mesh = builder.build();
    let mut pairs = BTreeSet::new();

    for portal in &mesh.portals {
        if portal.constrained {
            continue;
        }
        let p0 = mesh.vertices[portal.v0].pt;
        let p1 = mesh.vertices[portal.v1].pt;
        let mid = p0.lerp(p1, 0.5);
        // Reject exterior air portals outside concave board outlines or across internal cutouts.
        if outer_poly.len() >= 3 && !point_in_polygon(mid, outer_poly) {
            continue;
        }
        if cutout_polys
            .iter()
            .any(|c| c.len() >= 3 && point_strictly_in_polygon(mid, c, 1e-4))
        {
            continue;
        }
        let tags_0 = &mesh.vertices[portal.v0].tags;
        let tags_1 = &mesh.vertices[portal.v1].tags;
        for &t0 in tags_0 {
            let Some(s0) = sites.get((t0 as usize).wrapping_sub(1)) else {
                continue;
            };
            for &t1 in tags_1 {
                if t0 == t1 {
                    continue;
                }
                let Some(s1) = sites.get((t1 as usize).wrapping_sub(1)) else {
                    continue;
                };
                if !matches!(s0, CutSiteId::Comp(_)) && !matches!(s1, CutSiteId::Comp(_)) {
                    continue;
                }
                let ordered = if s0 <= s1 {
                    (s0.clone(), s1.clone())
                } else {
                    (s1.clone(), s0.clone())
                };
                pairs.insert(ordered);
            }
        }
    }

    pairs
}

/// Count same-layer proper ratsnest chord crossings using [`FlatBvh`] in $O(E \log E + K)$.
fn count_mst_crossings(edges: &[UnroutedMstEdge]) -> (usize, Vec<usize>) {
    if edges.len() < 2 {
        return (0, vec![0; edges.len()]);
    }
    let entries: Vec<(Rect2D, usize)> = edges
        .iter()
        .enumerate()
        .map(|(idx, e)| (Rect2D::new(e.a.u, e.a.v, e.b.u, e.b.v), idx))
        .collect();
    let bvh = FlatBvh::build(entries);
    let mut total = 0usize;
    let mut per_edge = vec![0usize; edges.len()];
    let mut hits = Vec::new();

    for (i, ei) in edges.iter().enumerate() {
        let q = Rect2D::new(ei.a.u, ei.a.v, ei.b.u, ei.b.v);
        bvh.query_rect(q, &mut hits);
        for &j in &hits {
            if j <= i {
                continue;
            }
            let ej = &edges[j];
            if ei.net == ej.net || (ei.layer_mask & ej.layer_mask) == 0 {
                continue;
            }
            if segments_properly_cross(ei.a, ei.b, ej.a, ej.b, 1e-4) {
                total += 1;
                per_edge[i] += 1;
                per_edge[j] += 1;
            }
        }
    }
    (total, per_edge)
}

fn refdes_alpha_prefix(refdes: &str) -> String {
    refdes
        .trim()
        .chars()
        .take_while(|c| c.is_ascii_alphabetic())
        .collect::<String>()
        .to_ascii_uppercase()
}

fn is_fixed_function_token(name: &str) -> bool {
    let upper = name.to_ascii_uppercase();
    let tail = upper.rsplit('.').next().unwrap_or(&upper);
    let tokens: Vec<&str> = tail
        .split(|c: char| !c.is_ascii_alphanumeric())
        .filter(|s| !s.is_empty())
        .collect();
    if matches!(
        tail,
        "GND"
            | "AGND"
            | "DGND"
            | "PGND"
            | "VSS"
            | "VSSA"
            | "VSSD"
            | "VDD"
            | "VDDA"
            | "VDDD"
            | "VCC"
            | "VBUS"
            | "VBAT"
            | "VREF"
            | "3V3"
            | "5V"
            | "1V8"
            | "1V2"
            | "1V1"
            | "12V"
            | "24V"
    ) {
        return true;
    }
    if tail.starts_with("GND")
        || tail.ends_with("GND")
        || tail.starts_with("VDD")
        || tail.starts_with("VCC")
        || tail.starts_with("VSS")
        || tail.starts_with("VBUS")
        || tail.starts_with("VBAT")
        || tail.starts_with("VREF")
        || tail.starts_with("AVDD")
        || tail.starts_with("DVDD")
        || tail.starts_with("PVDD")
        || tail.starts_with("IOVDD")
    {
        return true;
    }
    tokens.iter().any(|t| {
        matches!(
            *t,
            "GND"
                | "VSS"
                | "VDD"
                | "VCC"
                | "VREF"
                | "VBAT"
                | "VBUS"
                | "3V3"
                | "5V"
                | "1V8"
                | "1V2"
                | "1V1"
                | "12V"
                | "CLK"
                | "SCLK"
                | "SCK"
                | "MCLK"
                | "BCLK"
                | "XTAL"
                | "XIN"
                | "XOUT"
                | "OSC"
                | "RST"
                | "NRST"
                | "RESET"
                | "SWD"
                | "SWCLK"
                | "SWDIO"
                | "JTAG"
                | "TCK"
                | "TMS"
                | "TDI"
                | "TDO"
                | "BOOT"
                | "BOOT0"
                | "MOSI"
                | "MISO"
                | "SDA"
                | "SCL"
                | "USB"
                | "DP"
                | "DM"
                | "EN"
                | "CE"
                | "CS"
                | "NCS"
        )
    })
}

fn is_swappable_component(comp: &kinection_model::ComponentInstance) -> bool {
    if comp.pads.len() < 4 {
        return false;
    }
    let prefix = refdes_alpha_prefix(&comp.refdes);
    if matches!(
        prefix.as_str(),
        "J" | "CN"
            | "P"
            | "H"
            | "SW"
            | "BT"
            | "Y"
            | "X"
            | "TP"
            | "FID"
            | "MP"
            | "L"
            | "FB"
            | "F"
            | "D"
            | "LED"
            | "Q"
            | "T"
    ) {
        return false;
    }
    let fp_upper = comp.footprint_id.to_ascii_uppercase();
    if fp_upper.contains("CONN")
        || fp_upper.contains("HEADER")
        || fp_upper.contains("SOCKET")
        || fp_upper.contains("USB")
        || fp_upper.contains("FPC")
        || fp_upper.contains("FFC")
    {
        return false;
    }
    true
}

/// Identify single-component 2-pin signal swaps that strictly untangle ratsnest crossings.
fn compute_pin_swap_hints(
    board: &BoardState,
    edges: &[UnroutedMstEdge],
    per_edge_crossings: &[usize],
) -> Vec<PinSwapHint> {
    if edges.len() < 2 {
        return Vec::new();
    }

    let dp_nets: BTreeSet<&str> = board
        .rules
        .diffpairs
        .iter()
        .flat_map(|dp| [dp.pos_net.as_str(), dp.neg_net.as_str()])
        .collect();
    let signal_nets: BTreeSet<&str> = board
        .nets
        .iter()
        .filter(|n| {
            n.role == NetRole::Signal
                && !dp_nets.contains(n.name.as_str())
                && !is_fixed_function_token(&n.name)
        })
        .map(|n| n.name.as_str())
        .collect();

    // Collect ALL incident MST edges per `(component, pad)` (including 0-crossing branches of
    // multi-drop nets) so crossing & wirelength deltas after a swap are exact.
    type PadEdgeMap<'a> = BTreeMap<&'a str, Vec<(usize, bool)>>;
    let mut comp_pad_edges: BTreeMap<&str, PadEdgeMap<'_>> = BTreeMap::new();
    for (ei, e) in edges.iter().enumerate() {
        if !signal_nets.contains(e.net.as_str()) {
            continue;
        }
        if e.comp_a != e.comp_b {
            comp_pad_edges
                .entry(e.comp_a.as_str())
                .or_default()
                .entry(e.pad_a.as_str())
                .or_default()
                .push((ei, true));
            comp_pad_edges
                .entry(e.comp_b.as_str())
                .or_default()
                .entry(e.pad_b.as_str())
                .or_default()
                .push((ei, false));
        }
    }

    let mut working = edges.to_vec();
    let mut hints = Vec::new();

    for (comp_path, pad_map) in comp_pad_edges {
        if pad_map.len() < 2 {
            continue;
        }
        let Some(comp) = board.find_component(comp_path) else {
            continue;
        };
        if !is_swappable_component(comp) {
            continue;
        }

        // Only consider pads with a single unique swappable signal net on this component,
        // compatible electrical type, and at least one crossing edge.
        let mut net_pad_counts: BTreeMap<&str, usize> = BTreeMap::new();
        for inc_list in pad_map.values() {
            let mut pad_nets = BTreeSet::new();
            for &(ei, _) in inc_list {
                pad_nets.insert(edges[ei].net.as_str());
            }
            if pad_nets.len() == 1 {
                if let Some(&n) = pad_nets.iter().next() {
                    *net_pad_counts.entry(n).or_insert(0) += 1;
                }
            }
        }

        struct PadCand<'a> {
            pad_num: &'a str,
            net: &'a str,
            etype: String,
            inc: Vec<(usize, bool)>,
            has_crossing: bool,
        }
        let mut candidates: Vec<PadCand<'_>> = Vec::new();
        for (pad_num, inc_list) in pad_map {
            let first_net = edges[inc_list[0].0].net.as_str();
            if !inc_list.iter().all(|&(ei, _)| edges[ei].net == first_net) {
                continue;
            }
            if net_pad_counts.get(first_net) != Some(&1) {
                continue;
            }
            let binding = comp.pads.iter().find(|p| p.pad_number == pad_num);
            if let Some(b) = binding {
                let et = b.etype.trim().to_ascii_lowercase();
                if matches!(
                    et.as_str(),
                    "power_in"
                        | "power_out"
                        | "no_connect"
                        | "open_collector"
                        | "open_emitter"
                        | "free"
                ) {
                    continue;
                }
                if is_fixed_function_token(&b.port_name) {
                    continue;
                }
            }
            let etype = binding
                .map(|b| b.etype.trim().to_ascii_lowercase())
                .unwrap_or_default();
            let has_crossing = inc_list.iter().any(|&(ei, _)| per_edge_crossings[ei] > 0);
            candidates.push(PadCand {
                pad_num,
                net: first_net,
                etype,
                inc: inc_list,
                has_crossing,
            });
        }
        if candidates.len() < 2 {
            continue;
        }

        let count_edges_crossings = |state: &[UnroutedMstEdge], idxs: &[usize]| -> usize {
            let mut c = 0usize;
            for (pos, &idx) in idxs.iter().enumerate() {
                let e = &state[idx];
                for (k, ek) in state.iter().enumerate() {
                    if k == idx {
                        continue;
                    }
                    if let Some(k_pos) = idxs.iter().position(|&x| x == k) {
                        if k_pos < pos {
                            continue;
                        }
                    }
                    if e.net != ek.net
                        && (e.layer_mask & ek.layer_mask) != 0
                        && segments_properly_cross(e.a, e.b, ek.a, ek.b, 1e-4)
                    {
                        c += 1;
                    }
                }
            }
            c
        };

        let mut used_local = vec![false; candidates.len()];
        for a_pos in 0..candidates.len() {
            if used_local[a_pos] || !candidates[a_pos].has_crossing {
                continue;
            }
            let mut best_swap: Option<(usize, usize, f64)> = None;

            for b_pos in (a_pos + 1)..candidates.len() {
                if used_local[b_pos] {
                    continue;
                }
                let ca = &candidates[a_pos];
                let cb = &candidates[b_pos];
                if ca.net == cb.net || ca.pad_num == cb.pad_num {
                    continue;
                }
                if !ca.etype.is_empty() && !cb.etype.is_empty() && ca.etype != cb.etype {
                    continue;
                }
                let (e0_a, f0_a) = ca.inc[0];
                let (e0_b, f0_b) = cb.inc[0];
                let pt_a = if f0_a {
                    working[e0_a].a
                } else {
                    working[e0_a].b
                };
                let pt_b = if f0_b {
                    working[e0_b].a
                } else {
                    working[e0_b].b
                };
                if pt_a.dist(pt_b) > 10.0 {
                    continue;
                }

                let mut affected: Vec<usize> = ca
                    .inc
                    .iter()
                    .chain(cb.inc.iter())
                    .map(|&(ei, _)| ei)
                    .collect();
                affected.sort_unstable();
                affected.dedup();

                let before_cross = count_edges_crossings(&working, &affected);
                if before_cross == 0 {
                    continue;
                }
                let before_len: f64 = affected
                    .iter()
                    .map(|&ei| working[ei].a.dist(working[ei].b))
                    .sum();

                for &(ei, is_first) in &ca.inc {
                    if is_first {
                        working[ei].a = pt_b;
                    } else {
                        working[ei].b = pt_b;
                    }
                }
                for &(ei, is_first) in &cb.inc {
                    if is_first {
                        working[ei].a = pt_a;
                    } else {
                        working[ei].b = pt_a;
                    }
                }

                let after_cross = count_edges_crossings(&working, &affected);
                let after_len: f64 = affected
                    .iter()
                    .map(|&ei| working[ei].a.dist(working[ei].b))
                    .sum();

                for &(ei, is_first) in &ca.inc {
                    if is_first {
                        working[ei].a = pt_a;
                    } else {
                        working[ei].b = pt_a;
                    }
                }
                for &(ei, is_first) in &cb.inc {
                    if is_first {
                        working[ei].a = pt_b;
                    } else {
                        working[ei].b = pt_b;
                    }
                }

                if after_cross < before_cross && after_len <= before_len + 2.5 {
                    let gain = before_cross - after_cross;
                    let d_len = after_len - before_len;
                    let better = best_swap
                        .is_none_or(|(_, bg, bl)| gain > bg || (gain == bg && d_len + 1e-4 < bl));
                    if better {
                        best_swap = Some((b_pos, gain, d_len));
                    }
                }
            }

            if let Some((b_pos, gain, d_len)) = best_swap {
                let ca = &candidates[a_pos];
                let cb = &candidates[b_pos];
                let (e0_a, f0_a) = ca.inc[0];
                let (e0_b, f0_b) = cb.inc[0];
                let pt_a = if f0_a {
                    working[e0_a].a
                } else {
                    working[e0_a].b
                };
                let pt_b = if f0_b {
                    working[e0_b].a
                } else {
                    working[e0_b].b
                };
                let pad_a = ca.pad_num.to_string();
                let pad_b = cb.pad_num.to_string();

                for &(ei, is_first) in &ca.inc {
                    if is_first {
                        working[ei].a = pt_b;
                        working[ei].pad_a = pad_b.clone();
                    } else {
                        working[ei].b = pt_b;
                        working[ei].pad_b = pad_b.clone();
                    }
                }
                for &(ei, is_first) in &cb.inc {
                    if is_first {
                        working[ei].a = pt_a;
                        working[ei].pad_a = pad_a.clone();
                    } else {
                        working[ei].b = pt_a;
                        working[ei].pad_b = pad_a.clone();
                    }
                }

                used_local[a_pos] = true;
                used_local[b_pos] = true;
                hints.push(PinSwapHint {
                    component: comp_path.to_string(),
                    pad_a,
                    net_a: ca.net.to_string(),
                    pad_b,
                    net_b: cb.net.to_string(),
                    crossings_reduced: gain,
                    wirelength_delta_mm: round4(d_len),
                });
                if hints.len() >= 16 {
                    break;
                }
            }
        }
        if hints.len() >= 16 {
            break;
        }
    }

    hints.sort_by(|a, b| {
        b.crossings_reduced
            .cmp(&a.crossings_reduced)
            .then_with(|| a.wirelength_delta_mm.total_cmp(&b.wirelength_delta_mm))
            .then_with(|| a.component.cmp(&b.component))
    });
    hints
}

/// Perform fast pre-route CDT channel-cut capacity analysis, ratsnest crossing analysis,
/// pin-swap advisory generation, and placement quality scoring.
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

        if let Some(bbox) =
            Rect2D::from_points(&net_pads.iter().map(|p| p.center).collect::<Vec<_>>())
        {
            total_hpwl_mm += bbox.width() + bbox.height();
        }

        let conn = board.net_connectivity(&net.name);
        if conn.is_fully_routed() && conn.placed_pads == net_pads.len() {
            continue;
        }

        if conn.pad_clusters.len() >= 2 && (conn.track_length_mm > 0.0 || conn.via_count > 0) {
            let reps: Vec<&WorldPad> = conn.pad_clusters.iter().map(|c| &c[0]).collect();
            let pts: Vec<Point2D> = reps.iter().map(|p| p.center).collect();
            for (ia, ib, dist) in mst_edges(&pts) {
                total_ratsnest_mst_mm += dist;
                let ma = pad_layer_mask(board, reps[ia]);
                let mb = pad_layer_mask(board, reps[ib]);
                mst_segments.push(UnroutedMstEdge {
                    net: net.name.clone(),
                    a: reps[ia].center,
                    b: reps[ib].center,
                    comp_a: reps[ia].component_path.clone(),
                    pad_a: reps[ia].pad_number.clone(),
                    comp_b: reps[ib].component_path.clone(),
                    pad_b: reps[ib].pad_number.clone(),
                    layer_mask: if (ma & mb) != 0 { ma & mb } else { ma | mb },
                });
            }
        } else {
            let pts: Vec<Point2D> = net_pads.iter().map(|p| p.center).collect();
            for (ia, ib, dist) in mst_edges(&pts) {
                total_ratsnest_mst_mm += dist;
                let ma = pad_layer_mask(board, &net_pads[ia]);
                let mb = pad_layer_mask(board, &net_pads[ib]);
                mst_segments.push(UnroutedMstEdge {
                    net: net.name.clone(),
                    a: net_pads[ia].center,
                    b: net_pads[ib].center,
                    comp_a: net_pads[ia].component_path.clone(),
                    pad_a: net_pads[ia].pad_number.clone(),
                    comp_b: net_pads[ib].component_path.clone(),
                    pad_b: net_pads[ib].pad_number.clone(),
                    layer_mask: if (ma & mb) != 0 { ma & mb } else { ma | mb },
                });
            }
        }
    }

    let (ratsnest_crossings, per_edge_crossings) = count_mst_crossings(&mst_segments);
    let pin_swap_hints = compute_pin_swap_hints(board, &mst_segments, &per_edge_crossings);

    // 2. Collect placed component courtyard obstacles + spatial BVH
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
        let opp_polys = board
            .component_opposite_side_obstacles(comp, pl.side.flipped())
            .into_iter()
            .filter_map(|p| Rect2D::from_points(&p).map(|r| (r, p)))
            .collect();
        comp_obs.push(PlacedObstacle {
            path: comp.path.clone(),
            side: pl.side,
            has_thru_hole,
            poly,
            bbox,
            opp_polys,
        });
    }
    comp_obs.sort_by(|a, b| a.path.cmp(&b.path));

    let comp_bvh = FlatBvh::build(
        comp_obs
            .iter()
            .enumerate()
            .map(|(i, c)| (c.bbox, i))
            .collect(),
    );

    let blocked_by_third_comp = |bridge: BridgeGeom,
                                 skip_a: Option<usize>,
                                 skip_b: Option<usize>,
                                 side_filter: Option<ComponentSide>|
     -> bool {
        let cut_bbox = Rect2D::from_points(&[bridge.start, bridge.end])
            .unwrap_or_default()
            .expand(0.01);
        let mut hits = Vec::new();
        comp_bvh.query_rect(cut_bbox, &mut hits);
        for k in hits {
            if Some(k) == skip_a || Some(k) == skip_b {
                continue;
            }
            let third = &comp_obs[k];
            if let Some(side) = side_filter {
                if third.side == side {
                    if cut_passes_through_polygon(bridge.start, bridge.end, &third.poly) {
                        return true;
                    }
                } else if !third.opp_polys.is_empty() {
                    if third
                        .opp_polys
                        .iter()
                        .any(|(_, op)| cut_passes_through_polygon(bridge.start, bridge.end, op))
                    {
                        return true;
                    }
                } else if third.has_thru_hole
                    && cut_passes_through_polygon(bridge.start, bridge.end, &third.poly)
                {
                    return true;
                }
            } else if cut_passes_through_polygon(bridge.start, bridge.end, &third.poly) {
                return true;
            }
        }
        false
    };

    let outer_poly = if board.outline.outer.is_empty() {
        Vec::new()
    } else {
        board.outline.outer.discretize(0.05)
    };
    let cutout_polys: Vec<Vec<Point2D>> = board
        .outline
        .cutouts
        .iter()
        .map(|c| c.discretize(0.05))
        .collect();

    // Discover topological free-space neighbors via CDT on Front (and Back if double-sided)
    let mut cdt_pairs = discover_cdt_adjacent_pairs(
        board,
        &comp_obs,
        &outer_poly,
        &cutout_polys,
        ComponentSide::Front,
    );
    if comp_obs.iter().any(|c| c.side == ComponentSide::Back) {
        cdt_pairs.extend(discover_cdt_adjacent_pairs(
            board,
            &comp_obs,
            &outer_poly,
            &cutout_polys,
            ComponentSide::Back,
        ));
    }

    let mut candidate_cuts: Vec<((String, String), BridgeGeom, bool, bool)> = Vec::new();
    let mut comp_outline_candidates: BTreeMap<usize, Vec<BridgeGeom>> = BTreeMap::new();

    for (s_a, s_b) in cdt_pairs {
        match (s_a, s_b) {
            (CutSiteId::Comp(i), CutSiteId::Comp(j)) => {
                if comp_obs[i].bbox.dist_to_rect(comp_obs[j].bbox) > 25.0 {
                    continue;
                }
                if let Some(bridge) =
                    closest_bridge_between_polygons(&comp_obs[i].poly, &comp_obs[j].poly)
                {
                    let side_flt = if comp_obs[i].side == comp_obs[j].side {
                        Some(comp_obs[i].side)
                    } else {
                        None
                    };
                    if bridge.dist >= 0.0
                        && bridge.dist <= 25.0
                        && !blocked_by_third_comp(bridge, Some(i), Some(j), side_flt)
                    {
                        candidate_cuts.push((
                            (comp_obs[i].path.clone(), comp_obs[j].path.clone()),
                            bridge,
                            true,
                            true,
                        ));
                    }
                }
            }
            (CutSiteId::Comp(i), CutSiteId::Keepout(ki)) => {
                let ko = &board.keepouts[ki];
                if let Some(bridge) =
                    closest_bridge_between_polygons(&comp_obs[i].poly, &ko.polygon)
                {
                    if bridge.dist >= 0.0
                        && bridge.dist <= 25.0
                        && !blocked_by_third_comp(bridge, Some(i), None, Some(comp_obs[i].side))
                    {
                        candidate_cuts.push((
                            (comp_obs[i].path.clone(), format!("keepout:{}", ko.name)),
                            bridge,
                            true,
                            false,
                        ));
                    }
                }
            }
            (CutSiteId::Comp(i), CutSiteId::Cutout(ci)) => {
                let cut_poly = &cutout_polys[ci];
                if let Some(bridge) = closest_bridge_between_polygons(&comp_obs[i].poly, cut_poly) {
                    if bridge.dist >= 0.0
                        && bridge.dist <= 25.0
                        && !blocked_by_third_comp(bridge, Some(i), None, Some(comp_obs[i].side))
                    {
                        candidate_cuts.push((
                            (comp_obs[i].path.clone(), format!("cutout:{ci}")),
                            bridge,
                            true,
                            false,
                        ));
                    }
                }
            }
            (CutSiteId::Comp(i), CutSiteId::OutlineEdge(ei)) => {
                if outer_poly.len() >= 3 {
                    let b0 = outer_poly[ei];
                    let b1 = outer_poly[(ei + 1) % outer_poly.len()];
                    if let Some(bridge) =
                        closest_bridge_between_polygons(&comp_obs[i].poly, &[b0, b1])
                    {
                        if bridge.dist >= 0.0 && bridge.dist <= 15.0 {
                            comp_outline_candidates.entry(i).or_default().push(bridge);
                        }
                    }
                }
            }
            _ => {}
        }
    }

    for (i, mut edge_bridges) in comp_outline_candidates {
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
        let mut used_labels: BTreeSet<String> = BTreeSet::new();
        for bridge in edge_bridges {
            let (du, dv) = if bridge.dist > 1e-6 {
                (
                    (bridge.end.u - bridge.start.u) / bridge.dist,
                    (bridge.end.v - bridge.start.v) / bridge.dist,
                )
            } else {
                bridge.normal
            };
            if chosen_dirs
                .iter()
                .any(|&(cu, cv)| cu * du + cv * dv > std::f64::consts::FRAC_1_SQRT_2)
            {
                continue;
            }
            let edge_label = cardinal_outline_label(du, dv);
            if !used_labels.insert(edge_label.clone()) {
                continue;
            }
            chosen_dirs.push((du, dv));
            if !blocked_by_third_comp(bridge, Some(i), None, Some(comp_obs[i].side)) {
                candidate_cuts.push(((comp_obs[i].path.clone(), edge_label), bridge, true, false));
            }
        }
    }

    // 3. Evaluate all CDT-discovered candidate cuts
    let evaluated_cuts = candidate_cuts.len();
    let mut deficit_cuts = 0usize;
    let mut bottleneck_cuts = Vec::new();
    let mut diagnostics = validation.diagnostics.clone();

    for (between, bridge, is_comp_a, is_comp_b) in candidate_cuts {
        let mut crossing_set = BTreeSet::new();
        for edge in &mst_segments {
            if mst_edge_crosses_cut(edge, &between, bridge) {
                crossing_set.insert(edge.net.clone());
            }
        }
        let requested_tracks = crossing_set.len();

        let cut_start = bridge.start.round4();
        let cut_end = bridge.end.round4();
        let clearance_span_mm = round4(bridge.dist);
        let region = Rect2D::from_points(&[cut_start, cut_end])
            .unwrap_or_default()
            .expand(0.5)
            .round4();

        let skip_comps = (
            is_comp_a.then_some(between.0.as_str()),
            is_comp_b.then_some(between.1.as_str()),
        );
        let (per_layer_capacity, total_estimated_capacity) = compute_layer_capacities(
            board,
            &all_world_pads,
            cut_start,
            cut_end,
            bridge.dist,
            skip_comps,
            &crossing_set,
        );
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

    bottleneck_cuts.sort_by(|a, b| {
        let def_a = a
            .requested_tracks
            .saturating_sub(a.total_estimated_capacity);
        let def_b = b
            .requested_tracks
            .saturating_sub(b.total_estimated_capacity);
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
            + 8.0 * (ratsnest_crossings as f64)
            + 1000.0 * (unplaced_components as f64)
            + 5000.0 * (hard_violations as f64)
            + 1000.0 * (validation.decouple_violations.len() as f64)
            + 500.0 * (deficit_cuts as f64),
    );

    CapacityEstimateReport {
        total_ratsnest_mst_mm,
        total_hpwl_mm,
        ratsnest_crossings,
        unplaced_components,
        evaluated_cuts,
        deficit_cuts,
        bottleneck_cuts,
        pin_swap_hints,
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
