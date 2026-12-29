use kinection_model::geom::{
    point_in_polygon, point_to_polygon_boundary_distance, point_to_segment_distance,
    segment_to_segment_distance, segments_properly_cross,
};
use kinection_model::{
    is_octilinear, round4, BoardOutline, BoardState, KeepoutZone, PadShape, Point2D, Rect2D,
    TrackSegment, Via, WorldPad,
};
use std::collections::HashMap;

/// Pre-discretized board outline & cutouts for fast repeated containment + clearance queries.
#[derive(Debug, Clone)]
pub(crate) struct CachedOutline {
    pub has_outer: bool,
    pub outer_poly: Vec<Point2D>,
    pub outer_bbox: Option<Rect2D>,
    pub is_axis_aligned_rect: bool,
    pub cutout_polys: Vec<Vec<Point2D>>,
}

impl CachedOutline {
    pub fn from_board_outline(outline: &BoardOutline) -> Self {
        if outline.outer.is_empty() {
            let cutout_polys: Vec<Vec<Point2D>> = outline
                .cutouts
                .iter()
                .map(|c| c.discretize(0.05))
                .filter(|p| p.len() >= 3)
                .collect();
            return Self {
                has_outer: false,
                outer_poly: Vec::new(),
                outer_bbox: None,
                is_axis_aligned_rect: false,
                cutout_polys,
            };
        }
        let outer_poly = outline.outer.discretize(0.05);
        let outer_bbox = Rect2D::from_points(&outer_poly);
        let is_axis_aligned_rect = if let Some(bb) = outer_bbox {
            outer_poly.len() == 4
                && outer_poly.iter().all(|p| {
                    ((p.u - bb.u0).abs() < 1e-4 || (p.u - bb.u1).abs() < 1e-4)
                        && ((p.v - bb.v0).abs() < 1e-4 || (p.v - bb.v1).abs() < 1e-4)
                })
        } else {
            false
        };
        let cutout_polys: Vec<Vec<Point2D>> = outline
            .cutouts
            .iter()
            .map(|c| c.discretize(0.05))
            .filter(|p| p.len() >= 3)
            .collect();
        Self {
            has_outer: outer_poly.len() >= 3,
            outer_poly,
            outer_bbox,
            is_axis_aligned_rect,
            cutout_polys,
        }
    }

    /// True if circle `(pt, radius)` lies inside `outer` and outside all `cutouts`
    /// with at least `edge_clearance` margin from every `Edge.Cuts` boundary.
    pub fn circle_inside(&self, pt: Point2D, radius: f64, edge_clearance: f64) -> bool {
        let req = radius + edge_clearance;
        if self.has_outer {
            if self.is_axis_aligned_rect {
                let bb = self.outer_bbox.unwrap();
                if pt.u < bb.u0 + req - 1e-5
                    || pt.u > bb.u1 - req + 1e-5
                    || pt.v < bb.v0 + req - 1e-5
                    || pt.v > bb.v1 - req + 1e-5
                {
                    return false;
                }
            } else {
                if !point_in_polygon(pt, &self.outer_poly) {
                    return false;
                }
                if req > 0.0
                    && point_to_polygon_boundary_distance(pt, &self.outer_poly) < req - 1e-5
                {
                    return false;
                }
            }
        }
        for cut in &self.cutout_polys {
            if point_in_polygon(pt, cut) {
                return false;
            }
            if req > 0.0 && point_to_polygon_boundary_distance(pt, cut) < req - 1e-5 {
                return false;
            }
        }
        true
    }

    /// True if capsule `(a..b, half_width)` lies cleanly inside `outer` and outside all `cutouts`
    /// with at least `edge_clearance` margin.
    pub fn segment_inside(
        &self,
        a: Point2D,
        b: Point2D,
        half_width: f64,
        edge_clearance: f64,
    ) -> bool {
        if !self.circle_inside(a, half_width, edge_clearance)
            || !self.circle_inside(b, half_width, edge_clearance)
            || !self.circle_inside(a.lerp(b, 0.5), half_width, edge_clearance)
        {
            return false;
        }
        let req = half_width + edge_clearance;
        if self.has_outer && !self.is_axis_aligned_rect {
            for i in 0..self.outer_poly.len() {
                let p0 = self.outer_poly[i];
                let p1 = self.outer_poly[(i + 1) % self.outer_poly.len()];
                if segments_properly_cross(a, b, p0, p1, 1e-6) {
                    return false;
                }
                if req > 0.0 && segment_to_segment_distance(a, b, p0, p1) < req - 1e-5 {
                    return false;
                }
            }
        }
        for cut in &self.cutout_polys {
            for i in 0..cut.len() {
                let p0 = cut[i];
                let p1 = cut[(i + 1) % cut.len()];
                if segments_properly_cross(a, b, p0, p1, 1e-6) {
                    return false;
                }
                if req > 0.0 && segment_to_segment_distance(a, b, p0, p1) < req - 1e-5 {
                    return false;
                }
            }
        }
        true
    }
}

/// Exact distance from a 2D point to a `WorldPad` copper shape (0.0 if inside).
#[inline]
pub(crate) fn dist_point_to_pad(pt: Point2D, pad: &WorldPad) -> f64 {
    let loc = if pad.angle_deg.abs() <= 1e-6 {
        pt
    } else {
        pt.rotate_around(pad.center, -pad.angle_deg)
    };
    let dx = (loc.u - pad.center.u).abs();
    let dy = (loc.v - pad.center.v).abs();
    match pad.shape {
        PadShape::Circle => {
            let r = pad.size_w.min(pad.size_h) * 0.5;
            (dx.hypot(dy) - r).max(0.0)
        }
        _ => {
            let ex = (dx - pad.size_w * 0.5).max(0.0);
            let ey = (dy - pad.size_h * 0.5).max(0.0);
            ex.hypot(ey)
        }
    }
}

/// Exact distance from a segment `(a..b)` to a `WorldPad` copper shape (0.0 if intersecting).
pub(crate) fn dist_segment_to_pad(a: Point2D, b: Point2D, pad: &WorldPad) -> f64 {
    let (al, bl) = if pad.angle_deg.abs() <= 1e-6 {
        (a, b)
    } else {
        (
            a.rotate_around(pad.center, -pad.angle_deg),
            b.rotate_around(pad.center, -pad.angle_deg),
        )
    };
    match pad.shape {
        PadShape::Circle => {
            let r = pad.size_w.min(pad.size_h) * 0.5;
            (point_to_segment_distance(pad.center, al, bl) - r).max(0.0)
        }
        _ => {
            let hw = pad.size_w * 0.5;
            let hh = pad.size_h * 0.5;
            let rect = Rect2D::new(
                pad.center.u - hw,
                pad.center.v - hh,
                pad.center.u + hw,
                pad.center.v + hh,
            );
            if rect.intersects_segment(al, bl) {
                return 0.0;
            }
            let corners = [
                Point2D::new(rect.u0, rect.v0),
                Point2D::new(rect.u1, rect.v0),
                Point2D::new(rect.u1, rect.v1),
                Point2D::new(rect.u0, rect.v1),
            ];
            let mut best = rect.dist_to_point(al).min(rect.dist_to_point(bl));
            for c in corners {
                best = best.min(point_to_segment_distance(c, al, bl));
            }
            best
        }
    }
}

pub(crate) fn circle_hits_keepout(pt: Point2D, radius: f64, poly: &[Point2D]) -> bool {
    if poly.len() < 3 {
        return false;
    }
    point_in_polygon(pt, poly) || point_to_polygon_boundary_distance(pt, poly) < radius - 1e-5
}

pub(crate) fn segment_hits_keepout(a: Point2D, b: Point2D, half_w: f64, poly: &[Point2D]) -> bool {
    if poly.len() < 3 {
        return false;
    }
    if point_in_polygon(a, poly)
        || point_in_polygon(b, poly)
        || point_in_polygon(a.lerp(b, 0.5), poly)
    {
        return true;
    }
    for i in 0..poly.len() {
        let p0 = poly[i];
        let p1 = poly[(i + 1) % poly.len()];
        if segment_to_segment_distance(a, b, p0, p1) < half_w - 1e-5 {
            return true;
        }
    }
    false
}

pub(crate) fn keepout_forbids_via(
    kz: &KeepoutZone,
    copper_layers: &[String],
    net_name: &str,
) -> bool {
    kz.forbid_vias
        && !kz.allows_net(net_name)
        && (kz.applies_to_layer("*.Cu") || copper_layers.iter().any(|l| kz.applies_to_layer(l)))
}

pub(crate) fn keepout_forbids_track(kz: &KeepoutZone, layer: &str, net_name: &str) -> bool {
    kz.forbid_tracks && kz.applies_to_layer(layer) && !kz.allows_net(net_name)
}

/// Build a lookup map from net name to its effective clearance.
pub(crate) fn build_net_clearance_map(board: &BoardState) -> HashMap<String, f64> {
    let mut map = HashMap::with_capacity(board.nets.len());
    for n in &board.nets {
        map.insert(n.name.clone(), board.rules.effective_clearance(n));
    }
    map
}

/// Convert an arbitrary sequence of waypoints into a strictly octilinear polyline
/// (inserting 45° + orthogonal knees where consecutive waypoints are non-octilinear,
/// and coalescing collinear consecutive steps).
pub(crate) fn octilinearize_polyline(waypoints: &[Point2D]) -> Vec<Point2D> {
    if waypoints.is_empty() {
        return Vec::new();
    }
    let mut raw: Vec<Point2D> = Vec::with_capacity(waypoints.len() * 2);
    let first = waypoints[0].round4();
    raw.push(first);

    for wp in &waypoints[1..] {
        let target = wp.round4();
        let cur = *raw.last().unwrap();
        if cur.dist(target) <= 1e-6 {
            continue;
        }
        if is_octilinear(cur, target, 1e-4) {
            raw.push(target);
            continue;
        }
        let du = target.u - cur.u;
        let dv = target.v - cur.v;
        let ad_u = du.abs();
        let ad_v = dv.abs();
        let su = du.signum();
        let sv = dv.signum();

        // Option A: 45-degree diagonal first, then orthogonal
        // Option B: orthogonal first, then 45-degree diagonal
        let (knee_diag_first, knee_orth_first) = if ad_u > ad_v {
            (
                Point2D::new(round4(cur.u + su * ad_v), round4(cur.v + sv * ad_v)),
                Point2D::new(round4(cur.u + su * (ad_u - ad_v)), cur.v),
            )
        } else {
            (
                Point2D::new(round4(cur.u + su * ad_u), round4(cur.v + sv * ad_u)),
                Point2D::new(cur.u, round4(cur.v + sv * (ad_v - ad_u))),
            )
        };

        // Pick knee that forms a smoother turn with the incoming segment direction if one exists
        let knee = if raw.len() >= 2 {
            let prev = raw[raw.len() - 2];
            let in_vec = Point2D::new(cur.u - prev.u, cur.v - prev.v);
            let in_len = (in_vec.u.hypot(in_vec.v)).max(1e-9);
            let score = |k: Point2D| -> f64 {
                let d1 = Point2D::new(k.u - cur.u, k.v - cur.v);
                let l1 = d1.u.hypot(d1.v).max(1e-9);
                (in_vec.u * d1.u + in_vec.v * d1.v) / (in_len * l1)
            };
            if score(knee_diag_first) >= score(knee_orth_first) {
                knee_diag_first
            } else {
                knee_orth_first
            }
        } else {
            knee_diag_first
        };

        if cur.dist(knee) > 1e-6 && knee.dist(target) > 1e-6 {
            raw.push(knee);
        }
        raw.push(target);
    }

    coalesce_collinear_octilinear(&raw)
}

/// Remove redundant intermediate vertices along collinear segments.
pub(crate) fn coalesce_collinear_octilinear(pts: &[Point2D]) -> Vec<Point2D> {
    if pts.len() <= 2 {
        return pts.to_vec();
    }
    let mut out: Vec<Point2D> = Vec::with_capacity(pts.len());
    for &p in pts {
        if let Some(&last) = out.last() {
            if last.dist(p) <= 1e-6 {
                continue;
            }
        }
        while out.len() >= 2 {
            let a = out[out.len() - 2];
            let b = out[out.len() - 1];
            let v1_u = b.u - a.u;
            let v1_v = b.v - a.v;
            let v2_u = p.u - b.u;
            let v2_v = p.v - b.v;
            let l1 = v1_u.hypot(v1_v);
            let l2 = v2_u.hypot(v2_v);
            if l1 <= 1e-6 || l2 <= 1e-6 {
                out.pop();
                continue;
            }
            let cross = (v1_u * v2_v - v1_v * v2_u).abs() / (l1 * l2);
            let dot = (v1_u * v2_u + v1_v * v2_v) / (l1 * l2);
            if cross <= 1e-4 && dot > 0.999 && is_octilinear(a, p, 1e-3) {
                out.pop();
            } else {
                break;
            }
        }
        out.push(p);
    }
    out
}

/// Check if a proposed track segment `(a..b, width_mm)` on `layer` for `net_name`
/// is completely clean of outline, keepout, and other-net pad/track/via clearance violations.
#[allow(clippy::too_many_arguments)]
pub(crate) fn is_track_segment_clean(
    board: &BoardState,
    outline: &CachedOutline,
    all_pads: &[WorldPad],
    net_clr_map: &HashMap<String, f64>,
    net_name: &str,
    net_clr: f64,
    layer: &str,
    a: Point2D,
    b: Point2D,
    width_mm: f64,
) -> bool {
    let half_w = width_mm * 0.5;
    if !outline.segment_inside(a, b, half_w, board.rules.edge_clearance_mm) {
        return false;
    }
    for kz in &board.keepouts {
        if keepout_forbids_track(kz, layer, net_name)
            && segment_hits_keepout(a, b, half_w, &kz.polygon)
        {
            return false;
        }
    }
    for pad in all_pads {
        if pad.net.as_deref() == Some(net_name) {
            continue;
        }
        let other_clr = pad
            .net
            .as_deref()
            .and_then(|n| net_clr_map.get(n).copied())
            .unwrap_or(board.rules.min_clearance_mm);
        let req = half_w + net_clr.max(other_clr);
        if pad.copper_layers.iter().any(|l| l == layer)
            && dist_segment_to_pad(a, b, pad) < req - 1e-5
        {
            return false;
        }
        if let Some(drill) = pad.drill_mm {
            if point_to_segment_distance(pad.center, a, b)
                < half_w + drill * 0.5 + req - half_w - 1e-5
            {
                return false;
            }
        }
    }
    for seg in &board.tracks {
        if seg.net == net_name || seg.layer != layer {
            continue;
        }
        let other_clr = net_clr_map
            .get(&seg.net)
            .copied()
            .unwrap_or(board.rules.min_clearance_mm);
        let req = half_w + seg.width_mm * 0.5 + net_clr.max(other_clr);
        if segment_to_segment_distance(a, b, seg.start, seg.end) < req - 1e-5 {
            return false;
        }
    }
    for via in &board.vias {
        if via.net == net_name || !board.via_spans_layer(via, layer) {
            continue;
        }
        let other_clr = net_clr_map
            .get(&via.net)
            .copied()
            .unwrap_or(board.rules.min_clearance_mm);
        let req = half_w + via.diameter_mm * 0.5 + net_clr.max(other_clr);
        if point_to_segment_distance(via.at, a, b) < req - 1e-5 {
            return false;
        }
    }
    true
}

/// Check if two different nets' copper items (`(tracks_a, vias_a)` vs `(tracks_b, vias_b)`)
/// violate clearance in exact continuous geometry.
pub(crate) fn copper_sets_conflict(
    board: &BoardState,
    tracks_a: &[TrackSegment],
    vias_a: &[Via],
    clr_a: f64,
    tracks_b: &[TrackSegment],
    vias_b: &[Via],
    clr_b: f64,
) -> bool {
    let req_clr = clr_a.max(clr_b);
    let tol = 1e-4;

    for ta in tracks_a {
        let hwa = ta.width_mm * 0.5;
        for tb in tracks_b {
            if ta.layer == tb.layer {
                let req = hwa + tb.width_mm * 0.5 + req_clr;
                if segment_to_segment_distance(ta.start, ta.end, tb.start, tb.end) < req - tol {
                    return true;
                }
            }
        }
        for vb in vias_b {
            if board.via_spans_layer(vb, &ta.layer) {
                let req = hwa + vb.diameter_mm * 0.5 + req_clr;
                if point_to_segment_distance(vb.at, ta.start, ta.end) < req - tol {
                    return true;
                }
            }
        }
    }

    for va in vias_a {
        let rva = va.diameter_mm * 0.5;
        let dra = va.drill_mm * 0.5;
        for tb in tracks_b {
            if board.via_spans_layer(va, &tb.layer) {
                let req = rva + tb.width_mm * 0.5 + req_clr;
                if point_to_segment_distance(va.at, tb.start, tb.end) < req - tol {
                    return true;
                }
            }
        }
        for vb in vias_b {
            let req_cu = rva + vb.diameter_mm * 0.5 + req_clr;
            let req_hole = dra + vb.drill_mm * 0.5 + board.rules.min_hole_to_hole_mm;
            if va.at.dist(vb.at) < req_cu.max(req_hole) - tol {
                return true;
            }
        }
    }

    false
}
