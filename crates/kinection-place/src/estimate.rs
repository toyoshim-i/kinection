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
        if comp.side != side && !comp.has_thru_hole {
            continue;
        }
        let tag = (sites.len() + 1) as u32;
        sites.push(CutSiteId::Comp(ci));
        add_subdivided_polygon_to_cdt(&mut builder, &comp.poly, tag, 2.8);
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
        .filter(|n| n.role == NetRole::Signal && !dp_nets.contains(n.name.as_str()))
        .map(|n| n.name.as_str())
        .collect();

    // Group eligible 2-pin signal MST edges touching each multi-pin component.
    let mut comp_incidents: BTreeMap<&str, Vec<(usize, bool)>> = BTreeMap::new();
    for (ei, e) in edges.iter().enumerate() {
        if per_edge_crossings[ei] == 0 || !signal_nets.contains(e.net.as_str()) {
            continue;
        }
        if e.comp_a != e.comp_b {
            comp_incidents
                .entry(e.comp_a.as_str())
                .or_default()
                .push((ei, true));
            comp_incidents
                .entry(e.comp_b.as_str())
                .or_default()
                .push((ei, false));
        }
    }

    let mut working = edges.to_vec();
    let mut hints = Vec::new();

    for (comp_path, inc) in comp_incidents {
        if inc.len() < 2 {
            continue;
        }
        let Some(comp) = board.find_component(comp_path) else {
            continue;
        };
        if comp.pads.len() < 4 {
            continue;
        }
        // Only consider pads where each net attaches once on this component.
        let mut net_counts: BTreeMap<&str, usize> = BTreeMap::new();
        for &(ei, _) in &inc {
            *net_counts.entry(edges[ei].net.as_str()).or_insert(0) += 1;
        }
        let candidates: Vec<(usize, bool)> = inc
            .into_iter()
            .filter(|&(ei, _)| net_counts.get(edges[ei].net.as_str()) == Some(&1))
            .collect();
        if candidates.len() < 2 {
            continue;
        }

        let count_pair_crossings = |state: &[UnroutedMstEdge], idx1: usize, idx2: usize| -> usize {
            let mut c = 0usize;
            for (k, ek) in state.iter().enumerate() {
                if k == idx1 || k == idx2 {
                    continue;
                }
                for &idx in &[idx1, idx2] {
                    let e = &state[idx];
                    if e.net != ek.net
                        && (e.layer_mask & ek.layer_mask) != 0
                        && segments_properly_cross(e.a, e.b, ek.a, ek.b, 1e-4)
                    {
                        c += 1;
                    }
                }
            }
            let e1 = &state[idx1];
            let e2 = &state[idx2];
            if e1.net != e2.net
                && (e1.layer_mask & e2.layer_mask) != 0
                && segments_properly_cross(e1.a, e1.b, e2.a, e2.b, 1e-4)
            {
                c += 1;
            }
            c
        };

        let mut used_local = vec![false; candidates.len()];
        for a_pos in 0..candidates.len() {
            if used_local[a_pos] {
                continue;
            }
            let (ei_a, is_first_a) = candidates[a_pos];
            let mut best_swap: Option<(usize, usize, f64)> = None;

            for b_pos in (a_pos + 1)..candidates.len() {
                if used_local[b_pos] {
                    continue;
                }
                let (ei_b, is_first_b) = candidates[b_pos];
                if working[ei_a].net == working[ei_b].net {
                    continue;
                }
                let (pt_a, pad_a) = if is_first_a {
                    (working[ei_a].a, working[ei_a].pad_a.as_str())
                } else {
                    (working[ei_a].b, working[ei_a].pad_b.as_str())
                };
                let (pt_b, pad_b) = if is_first_b {
                    (working[ei_b].a, working[ei_b].pad_a.as_str())
                } else {
                    (working[ei_b].b, working[ei_b].pad_b.as_str())
                };
                if pad_a == pad_b || pt_a.dist(pt_b) > 18.0 {
                    continue;
                }

                let before_cross = count_pair_crossings(&working, ei_a, ei_b);
                if before_cross == 0 {
                    continue;
                }
                let before_len =
                    working[ei_a].a.dist(working[ei_a].b) + working[ei_b].a.dist(working[ei_b].b);

                // Trial swap of pad coordinates on `comp`
                if is_first_a {
                    working[ei_a].a = pt_b;
                } else {
                    working[ei_a].b = pt_b;
                }
                if is_first_b {
                    working[ei_b].a = pt_a;
                } else {
                    working[ei_b].b = pt_a;
                }

                let after_cross = count_pair_crossings(&working, ei_a, ei_b);
                let after_len =
                    working[ei_a].a.dist(working[ei_a].b) + working[ei_b].a.dist(working[ei_b].b);

                // Revert trial
                if is_first_a {
                    working[ei_a].a = pt_a;
                } else {
                    working[ei_a].b = pt_a;
                }
                if is_first_b {
                    working[ei_b].a = pt_b;
                } else {
                    working[ei_b].b = pt_b;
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
                let (ei_b, is_first_b) = candidates[b_pos];
                let (pt_a, pad_a) = if is_first_a {
                    (working[ei_a].a, working[ei_a].pad_a.clone())
                } else {
                    (working[ei_a].b, working[ei_a].pad_b.clone())
                };
                let (pt_b, pad_b) = if is_first_b {
                    (working[ei_b].a, working[ei_b].pad_a.clone())
                } else {
                    (working[ei_b].b, working[ei_b].pad_b.clone())
                };

                if is_first_a {
                    working[ei_a].a = pt_b;
                    working[ei_a].pad_a = pad_b.clone();
                } else {
                    working[ei_a].b = pt_b;
                    working[ei_a].pad_b = pad_b.clone();
                }
                if is_first_b {
                    working[ei_b].a = pt_a;
                    working[ei_b].pad_a = pad_a.clone();
                } else {
                    working[ei_b].b = pt_a;
                    working[ei_b].pad_b = pad_a.clone();
                }

                used_local[a_pos] = true;
                used_local[b_pos] = true;
                hints.push(PinSwapHint {
                    component: comp_path.to_string(),
                    pad_a,
                    net_a: working[ei_a].net.clone(),
                    pad_b,
                    net_b: working[ei_b].net.clone(),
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
                mst_segments.push(UnroutedMstEdge {
                    net: net.name.clone(),
                    a: reps[ia].center,
                    b: reps[ib].center,
                    comp_a: reps[ia].component_path.clone(),
                    pad_a: reps[ia].pad_number.clone(),
                    comp_b: reps[ib].component_path.clone(),
                    pad_b: reps[ib].pad_number.clone(),
                    layer_mask: pad_layer_mask(board, reps[ia]) & pad_layer_mask(board, reps[ib]),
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
        comp_obs.push(PlacedObstacle {
            path: comp.path.clone(),
            side: pl.side,
            has_thru_hole,
            poly,
            bbox,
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
                if third.side != side && !third.has_thru_hole {
                    continue;
                }
            }
            if cut_passes_through_polygon(bridge.start, bridge.end, &third.poly) {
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
                    if bridge.dist > 0.05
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
                    if bridge.dist > 0.05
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
                    if bridge.dist > 0.05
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
                        if bridge.dist > 0.05 && bridge.dist <= 15.0 {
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
            if !blocked_by_third_comp(bridge, Some(i), None, Some(comp_obs[i].side)) {
                let edge_label = cardinal_outline_label(du, dv);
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
