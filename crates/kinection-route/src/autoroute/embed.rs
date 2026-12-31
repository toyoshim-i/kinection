use super::portal_graph::{
    is_via_site_allowed_for_job, BoardPortalGraph, PortalCongestion, TopoBranch,
};
use super::sketch::compute_run_rubber_band;
use super::{AutoRouteConfig, RouteJob, RoutedSolution};
use crate::geom_util::{
    coalesce_collinear_octilinear, dist_point_to_pad, dist_segment_to_pad, is_track_segment_clean,
    keepout_forbids_track, octilinearize_polyline, segment_hits_keepout, CachedOutline,
};
use kinection_model::geom::{point_to_segment_distance, segment_to_segment_distance};
use kinection_model::spatial::{circumscribed_octagon, FlatBvh};
use kinection_model::{
    deterministic_uuid, is_octilinear, round4, BoardState, Point2D, Provenance, Rect2D,
    RoutingCorridor, TrackSegment, Via, WorldPad,
};
use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap};

/// Spatial BVH acceleration over fixed board obstacles and peer copper for sub-millisecond
/// continuous octilinear tangent visibility & clearance queries.
pub(super) struct ContinuousRouteEnv<'a> {
    pub(super) board: &'a BoardState,
    pub(super) pgraph: &'a BoardPortalGraph,
    pub(super) outline: &'a CachedOutline,
    pub(super) all_pads: &'a [WorldPad],
    pub(super) net_clr_map: &'a HashMap<String, f64>,
    pub(super) fixed_tracks: &'a [TrackSegment],
    pub(super) fixed_vias: &'a [Via],
    pub(super) pad_bvh: FlatBvh,
    pub(super) fixed_track_bvh: FlatBvh,
}

impl<'a> ContinuousRouteEnv<'a> {
    pub(super) fn new(
        board: &'a BoardState,
        pgraph: &'a BoardPortalGraph,
        outline: &'a CachedOutline,
        all_pads: &'a [WorldPad],
        net_clr_map: &'a HashMap<String, f64>,
        fixed_tracks: &'a [TrackSegment],
        fixed_vias: &'a [Via],
    ) -> Self {
        let pad_bvh = FlatBvh::build(
            all_pads
                .iter()
                .enumerate()
                .map(|(i, p)| (p.bbox(), i))
                .collect(),
        );
        let fixed_track_bvh = FlatBvh::build(
            fixed_tracks
                .iter()
                .enumerate()
                .map(|(i, s)| {
                    (
                        Rect2D::new(s.start.u, s.start.v, s.end.u, s.end.v)
                            .expand(s.width_mm * 0.5),
                        i,
                    )
                })
                .collect(),
        );
        Self {
            board,
            pgraph,
            outline,
            all_pads,
            net_clr_map,
            fixed_tracks,
            fixed_vias,
            pad_bvh,
            fixed_track_bvh,
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn is_point_fixed_clean(
        &self,
        net_name: &str,
        net_clr: f64,
        layer_idx: usize,
        width_mm: f64,
        corridor: Option<&RoutingCorridor>,
        own_pads: &[WorldPad],
        pt: Point2D,
    ) -> bool {
        let half_w = width_mm * 0.5;
        let lname = &self.pgraph.layers[layer_idx].layer_name;
        if !self
            .outline
            .circle_inside(pt, half_w, self.board.rules.edge_clearance_mm)
        {
            return false;
        }
        if let Some(corr) = corridor {
            if corr.cell_cost(lname, pt) < 0.0 {
                let on_own_pad = own_pads
                    .iter()
                    .any(|p| p.copper_layers.contains(lname) && dist_point_to_pad(pt, p) <= 0.45);
                if !on_own_pad {
                    return false;
                }
            }
        }
        for kz in &self.board.keepouts {
            if keepout_forbids_track(kz, lname, net_name)
                && crate::geom_util::circle_hits_keepout(pt, half_w, &kz.polygon)
            {
                return false;
            }
        }
        for gfx in &self.pgraph.fp_copper {
            if &gfx.layer == lname
                && !gfx.allows_net(net_name)
                && gfx.bbox.expand(half_w + net_clr + 0.05).contains(pt)
                && gfx.dist_to_point(pt) < half_w + net_clr - 1e-5
            {
                return false;
            }
        }
        for op in &self.pgraph.mask_openings {
            if &op.copper_layer == lname
                && op.bbox.expand(half_w + 0.05).contains(pt)
                && op.dist_to_point(pt) < half_w - 1e-4
            {
                let min_own = own_pads
                    .iter()
                    .filter(|p| {
                        p.component_path == op.component_path && p.copper_layers.contains(lname)
                    })
                    .map(|p| p.dist_to_point(pt))
                    .fold(f64::INFINITY, f64::min);
                if !(min_own <= 0.02 || (min_own <= 0.18 && op.dist_to_boundary(pt) <= 0.20)) {
                    return false;
                }
            }
        }
        let max_clr = net_clr.max(0.50);
        let mut hits = Vec::new();
        self.pad_bvh.query_rect(
            Rect2D::new(pt.u, pt.v, pt.u, pt.v).expand(half_w + max_clr + 0.5),
            &mut hits,
        );
        for &pi in &hits {
            let pad = &self.all_pads[pi];
            if pad.net.as_deref() == Some(net_name) {
                continue;
            }
            let p_clr = pad
                .net
                .as_deref()
                .and_then(|n| self.net_clr_map.get(n).copied())
                .unwrap_or(self.board.rules.min_clearance_mm);
            let req = half_w + net_clr.max(p_clr);
            if pad.copper_layers.contains(lname) && dist_point_to_pad(pt, pad) < req - 1e-5 {
                return false;
            }
            if let Some(dr) = pad.drill_mm {
                if pt.dist(pad.center) < dr * 0.5 + req - 1e-5 {
                    return false;
                }
            }
        }
        self.fixed_track_bvh.query_rect(
            Rect2D::new(pt.u, pt.v, pt.u, pt.v).expand(half_w + max_clr + 1.0),
            &mut hits,
        );
        for &ti in &hits {
            let seg = &self.fixed_tracks[ti];
            if seg.net == net_name || &seg.layer != lname {
                continue;
            }
            let s_clr = self
                .net_clr_map
                .get(&seg.net)
                .copied()
                .unwrap_or(self.board.rules.min_clearance_mm);
            let req = half_w + seg.width_mm * 0.5 + net_clr.max(s_clr);
            if point_to_segment_distance(pt, seg.start, seg.end) < req - 1e-5 {
                return false;
            }
        }
        for fv in self.fixed_vias {
            if fv.net == net_name || !self.board.via_spans_layer(fv, lname) {
                continue;
            }
            let v_clr = self
                .net_clr_map
                .get(&fv.net)
                .copied()
                .unwrap_or(self.board.rules.min_clearance_mm);
            let req = half_w + fv.diameter_mm * 0.5 + net_clr.max(v_clr);
            if pt.dist(fv.at) < req - 1e-5 {
                return false;
            }
        }
        true
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn is_segment_fixed_clean(
        &self,
        net_name: &str,
        net_clr: f64,
        layer_idx: usize,
        width_mm: f64,
        corridor: Option<&RoutingCorridor>,
        own_pads: &[WorldPad],
        a: Point2D,
        b: Point2D,
    ) -> bool {
        let half_w = width_mm * 0.5;
        let lname = &self.pgraph.layers[layer_idx].layer_name;
        if !self
            .outline
            .segment_inside(a, b, half_w, self.board.rules.edge_clearance_mm)
        {
            return false;
        }
        if let Some(corr) = corridor {
            let base_c = corr.layer_costs.get(lname).copied().unwrap_or(1.0);
            let has_neg_reg = corr
                .regions
                .iter()
                .any(|r| r.layer == *lname && r.cost < 0.0);
            if base_c < 0.0 || has_neg_reg {
                let seg_bb = Rect2D::new(a.u, a.v, b.u, b.v);
                // Convex fast path: if both endpoints lie in the same positive region and no
                // negative region intersects the segment bounding box, every interior point is legal.
                let inside_positive_box = !corr
                    .regions
                    .iter()
                    .any(|r| r.layer == *lname && r.cost < 0.0 && r.rect.intersects(seg_bb))
                    && corr.regions.iter().any(|r| {
                        r.layer == *lname
                            && r.cost >= 0.0
                            && r.rect.contains(a)
                            && r.rect.contains(b)
                    });
                if !inside_positive_box {
                    let seg_len = a.dist(b);
                    let steps = ((seg_len / 0.20).ceil() as usize).clamp(4, 256);
                    for k in 0..=steps {
                        let t = (k as f64) / (steps as f64);
                        let pt = a.lerp(b, t);
                        if corr.cell_cost(lname, pt) < 0.0 {
                            let on_own_pad = own_pads.iter().any(|p| {
                                p.copper_layers.contains(lname) && dist_point_to_pad(pt, p) <= 0.45
                            });
                            if !on_own_pad {
                                return false;
                            }
                        }
                    }
                }
            }
        }
        for kz in &self.board.keepouts {
            if keepout_forbids_track(kz, lname, net_name)
                && segment_hits_keepout(a, b, half_w, &kz.polygon)
            {
                return false;
            }
        }
        for gfx in &self.pgraph.fp_copper {
            if &gfx.layer == lname
                && !gfx.allows_net(net_name)
                && gfx
                    .bbox
                    .expand(half_w + net_clr + 0.05)
                    .intersects_segment(a, b)
                && gfx.dist_to_segment(a, b) < half_w + net_clr - 1e-5
            {
                return false;
            }
        }
        for op in &self.pgraph.mask_openings {
            if &op.copper_layer == lname
                && op.segment_intrudes_outside_own_pads(a, b, width_mm, net_name, self.all_pads)
            {
                return false;
            }
        }
        let max_clr = net_clr.max(0.50);
        let q = Rect2D::new(a.u, a.v, b.u, b.v).expand(half_w + max_clr + 1.0);
        let mut hits = Vec::new();
        self.pad_bvh.query_rect(q, &mut hits);
        for &pi in &hits {
            let pad = &self.all_pads[pi];
            if pad.net.as_deref() == Some(net_name) {
                continue;
            }
            let p_clr = pad
                .net
                .as_deref()
                .and_then(|n| self.net_clr_map.get(n).copied())
                .unwrap_or(self.board.rules.min_clearance_mm);
            let req = half_w + net_clr.max(p_clr);
            if pad.copper_layers.contains(lname) && dist_segment_to_pad(a, b, pad) < req - 1e-5 {
                return false;
            }
            if let Some(dr) = pad.drill_mm {
                if point_to_segment_distance(pad.center, a, b) < dr * 0.5 + req - 1e-5 {
                    return false;
                }
            }
        }
        self.fixed_track_bvh.query_rect(q, &mut hits);
        for &ti in &hits {
            let seg = &self.fixed_tracks[ti];
            if seg.net == net_name || &seg.layer != lname {
                continue;
            }
            let s_clr = self
                .net_clr_map
                .get(&seg.net)
                .copied()
                .unwrap_or(self.board.rules.min_clearance_mm);
            let req = half_w + seg.width_mm * 0.5 + net_clr.max(s_clr);
            if segment_to_segment_distance(a, b, seg.start, seg.end) < req - 1e-5 {
                return false;
            }
        }
        for fv in self.fixed_vias {
            if fv.net == net_name || !self.board.via_spans_layer(fv, lname) {
                continue;
            }
            let v_clr = self
                .net_clr_map
                .get(&fv.net)
                .copied()
                .unwrap_or(self.board.rules.min_clearance_mm);
            let req = half_w + fv.diameter_mm * 0.5 + net_clr.max(v_clr);
            if point_to_segment_distance(fv.at, a, b) < req - 1e-5 {
                return false;
            }
        }
        true
    }
}

/// Count how many active peer solutions conflict with segment `a..b` on `layer_name`.
#[allow(clippy::too_many_arguments)]
pub(super) fn count_segment_peer_conflicts(
    board: &BoardState,
    jobs: &[RouteJob],
    solutions: &[Option<RoutedSolution>],
    self_job_idx: usize,
    layer_name: &str,
    a: Point2D,
    b: Point2D,
    width_mm: f64,
    clr_mm: f64,
) -> usize {
    let hw = width_mm * 0.5;
    let seg_bb = Rect2D::new(a.u, a.v, b.u, b.v).expand(hw + clr_mm + 1.2);
    let mut conflicts = 0usize;
    for (pj, sol_opt) in solutions.iter().enumerate() {
        if pj == self_job_idx {
            continue;
        }
        let Some(sol) = sol_opt else {
            continue;
        };
        if !sol.bbox.intersects(seg_bb) {
            continue;
        }
        let req_clr = clr_mm.max(jobs[pj].clearance_mm);
        let mut hit = false;
        for ts in &sol.tracks {
            if ts.layer == layer_name
                && segment_to_segment_distance(a, b, ts.start, ts.end)
                    < hw + ts.width_mm * 0.5 + req_clr - 1e-4
            {
                hit = true;
                break;
            }
        }
        if !hit {
            for v in &sol.vias {
                if board.via_spans_layer(v, layer_name)
                    && point_to_segment_distance(v.at, a, b)
                        < hw + v.diameter_mm * 0.5 + req_clr - 1e-4
                {
                    hit = true;
                    break;
                }
            }
        }
        if hit {
            conflicts += 1;
        }
    }
    conflicts
}

/// Count how many active peer solutions conflict with a via `(at, via_diam, via_drill)` for `self_job_idx`.
#[allow(clippy::too_many_arguments)]
pub(super) fn count_via_peer_conflicts(
    board: &BoardState,
    jobs: &[RouteJob],
    solutions: &[Option<RoutedSolution>],
    self_job_idx: usize,
    at: Point2D,
    via_diam_mm: f64,
    via_drill_mm: f64,
    clr_mm: f64,
) -> usize {
    let vr = via_diam_mm * 0.5;
    let dr = via_drill_mm * 0.5;
    let q = Rect2D::new(at.u, at.v, at.u, at.v).expand(vr + clr_mm + 1.2);
    let mut conflicts = 0usize;
    for (pj, sol_opt) in solutions.iter().enumerate() {
        if pj == self_job_idx {
            continue;
        }
        let Some(sol) = sol_opt else {
            continue;
        };
        if !sol.bbox.intersects(q) {
            continue;
        }
        let req_clr = clr_mm.max(jobs[pj].clearance_mm);
        let mut hit = false;
        for v in &sol.vias {
            let req_cu = vr + v.diameter_mm * 0.5 + req_clr;
            let req_hole = dr + v.drill_mm * 0.5 + board.rules.min_hole_to_hole_mm;
            if at.dist(v.at) < req_cu.max(req_hole) - 1e-4 {
                hit = true;
                break;
            }
        }
        if !hit {
            for ts in &sol.tracks {
                if point_to_segment_distance(at, ts.start, ts.end)
                    < vr + ts.width_mm * 0.5 + req_clr - 1e-4
                {
                    hit = true;
                    break;
                }
            }
        }
        if hit {
            conflicts += 1;
        }
    }
    conflicts
}

/// Generate the two canonical 1-bend ($45^\circ$) octilinear polylines connecting `a` to `b`:
/// `[diag_first, orth_first]`.
pub(super) fn two_octilinear_bridges(a: Point2D, b: Point2D) -> [Vec<Point2D>; 2] {
    let a = a.round4();
    let b = b.round4();
    if a.dist(b) <= 1e-6 {
        return [vec![a], vec![a]];
    }
    if is_octilinear(a, b, 1e-4) {
        return [vec![a, b], vec![a, b]];
    }
    let du = b.u - a.u;
    let dv = b.v - a.v;
    let ad_u = du.abs();
    let ad_v = dv.abs();
    let su = du.signum();
    let sv = dv.signum();

    let (k_diag, k_orth) = if ad_u > ad_v {
        (
            Point2D::new(round4(a.u + su * ad_v), round4(a.v + sv * ad_v)),
            Point2D::new(round4(a.u + su * (ad_u - ad_v)), a.v),
        )
    } else {
        (
            Point2D::new(round4(a.u + su * ad_u), round4(a.v + sv * ad_u)),
            Point2D::new(a.u, round4(a.v + sv * (ad_v - ad_u))),
        )
    };
    let mk = |k: Point2D| -> Vec<Point2D> {
        if a.dist(k) > 1e-5 && k.dist(b) > 1e-5 {
            vec![a, k, b]
        } else {
            vec![a, b]
        }
    };
    [mk(k_diag), mk(k_orth)]
}

/// Embed all `TopoBranch`es of `job` into continuous DRC-verified octilinear `TrackSegment`s
/// and `Via`s, snapping transition vias continuously if a peer via/track encroaches.
#[allow(clippy::too_many_arguments)]
pub(super) fn embed_job_branches(
    env: &ContinuousRouteEnv<'_>,
    congestion: &PortalCongestion,
    jobs: &[RouteJob],
    solutions: &[Option<RoutedSolution>],
    job_idx: usize,
    branches: &[TopoBranch],
    cfg: &AutoRouteConfig,
    provenance: &Provenance,
    pressure: f32,
    forbid_peer_conflicts: bool,
) -> Option<RoutedSolution> {
    let job = &jobs[job_idx];
    let corr = env.board.corridor_for_net(&job.net);
    let first_layer = env
        .board
        .stackup
        .copper_layers
        .first()
        .cloned()
        .unwrap_or_else(|| "F.Cu".into());
    let last_layer = env
        .board
        .stackup
        .copper_layers
        .last()
        .cloned()
        .unwrap_or_else(|| "B.Cu".into());

    let mut tracks: Vec<TrackSegment> = Vec::new();
    let mut vias: Vec<Via> = Vec::new();
    let mut tap_points: Vec<(String, Point2D)> = Vec::new();
    let mut seg_counter = 0usize;
    let mut via_counter = 0usize;

    for (br_idx, br) in branches.iter().enumerate() {
        // Skip a secondary T-tap branch when earlier branches of this net already overlap the
        // target terminal pad on the destination layer, preventing redundant stubs (#39).
        if br_idx > 0 && br.runs.first().is_some_and(|r| r.start_is_tap) && !tracks.is_empty() {
            if let Some(last_run) = br.runs.last() {
                let end_layer = &env.pgraph.layers[last_run.layer].layer_name;
                let end_pt = last_run.end_anchor;
                if let Some(target_pad) = job.pads.iter().find(|p| {
                    p.copper_layers.iter().any(|l| l == end_layer)
                        && dist_point_to_pad(end_pt, p) <= 0.05
                }) {
                    let already_touched = tracks.iter().any(|t| {
                        &t.layer == end_layer
                            && dist_segment_to_pad(t.start, t.end, target_pad)
                                <= t.width_mm * 0.5 + 1e-4
                    }) || vias.iter().any(|v| {
                        env.board.via_spans_layer(v, end_layer)
                            && dist_point_to_pad(v.at, target_pad) <= v.diameter_mm * 0.5 + 1e-4
                    });
                    if already_touched {
                        continue;
                    }
                }
            }
        }

        // Resolve continuous via coordinates first (nudging around peer vias/tracks when needed!)
        let mut resolved_vias: Vec<Point2D> = Vec::with_capacity(br.vias.len());
        for (vi_idx, &(_, raw_vpt)) in br.vias.iter().enumerate() {
            let in_layer = br.runs[vi_idx].layer;
            let out_layer = br.runs[vi_idx + 1].layer;
            let v_pt = find_clean_continuous_via(
                env,
                jobs,
                solutions,
                job_idx,
                corr,
                in_layer,
                out_layer,
                raw_vpt,
                forbid_peer_conflicts,
            )?;
            resolved_vias.push(v_pt);
            via_counter += 1;
            vias.push(Via {
                id: deterministic_uuid(&[
                    "auto_via",
                    &job.net,
                    &via_counter.to_string(),
                    &format!("{:.4},{:.4}", v_pt.u, v_pt.v),
                ]),
                net: job.net.clone(),
                at: v_pt,
                diameter_mm: round4(job.via_diam_mm),
                drill_mm: round4(job.via_drill_mm),
                layers: (first_layer.clone(), last_layer.clone()),
                provenance: provenance.clone(),
                locked: cfg.lock_routed,
            });
        }

        for (ri, run) in br.runs.iter().enumerate() {
            let mut adj_run = run.clone();
            if ri > 0 {
                let vp = resolved_vias[ri - 1];
                adj_run.start_anchor = vp;
                adj_run.start_launch = vp;
                adj_run.start_escape_width = None;
            }
            if ri < resolved_vias.len() {
                let vp = resolved_vias[ri];
                adj_run.end_anchor = vp;
                adj_run.end_launch = vp;
                adj_run.end_escape_width = None;
            }

            let lname = &env.pgraph.layers[adj_run.layer].layer_name;

            // 0. If this branch begins at a topological Steiner T-tap on an earlier branch, snap
            //    its start strictly onto the nearest real embedded track/via of earlier branches
            //    on the same layer so T-junctions NEVER start in free space (#29)!
            let mut snapped_from_tap = false;
            if ri == 0 && adj_run.start_is_tap {
                if br_idx == 0 {
                    return None;
                }
                let raw_tap = adj_run.start_anchor;
                let mut best_pt: Option<Point2D> = None;
                let mut best_dist = f64::INFINITY;
                let mut best_seg_idx: Option<usize> = None;

                for (si, prev_seg) in tracks.iter().enumerate() {
                    if prev_seg.layer != *lname {
                        continue;
                    }
                    let (proj, _) = raw_tap.project_onto_segment(prev_seg.start, prev_seg.end);
                    let d = raw_tap.dist(proj);
                    if d < best_dist {
                        best_dist = d;
                        best_pt = Some(proj.round4());
                        best_seg_idx = Some(si);
                    }
                }
                for prev_via in &vias {
                    if env.board.via_spans_layer(prev_via, lname) {
                        let d = raw_tap.dist(prev_via.at);
                        if d < best_dist {
                            best_dist = d;
                            best_pt = Some(prev_via.at.round4());
                            best_seg_idx = None;
                        }
                    }
                }
                let snapped_tap = best_pt?;
                // Split the tapped parent segment at `snapped_tap` if interior so both KiCad and
                // downstream shovers see an explicit shared T-junction vertex.
                if let Some(si) = best_seg_idx {
                    let orig = tracks[si].clone();
                    if snapped_tap.dist(orig.start) > 1e-4 && snapped_tap.dist(orig.end) > 1e-4 {
                        tracks[si].end = snapped_tap;
                        seg_counter += 1;
                        tracks.push(TrackSegment {
                            id: deterministic_uuid(&[
                                "auto_tap_split",
                                &orig.id,
                                &seg_counter.to_string(),
                                &format!("{:.4},{:.4}", snapped_tap.u, snapped_tap.v),
                            ]),
                            net: orig.net,
                            layer: orig.layer,
                            width_mm: orig.width_mm,
                            start: snapped_tap,
                            end: orig.end,
                            provenance: orig.provenance,
                            locked: orig.locked,
                        });
                    }
                }
                adj_run.start_anchor = snapped_tap;
                adj_run.start_launch = snapped_tap;
                adj_run.start_escape_width = None;
                tap_points.push((lname.clone(), snapped_tap));
                snapped_from_tap = true;
            }

            // 1. Emit start pad-axis escape stub if present (checking peer conflicts when forbidden!)
            if let Some(neck_w) = adj_run.start_escape_width {
                if adj_run.start_anchor.dist(adj_run.start_launch) > 1e-5 {
                    let stub =
                        octilinearize_polyline(&[adj_run.start_anchor, adj_run.start_launch]);
                    if forbid_peer_conflicts {
                        for w in stub.windows(2) {
                            if w[0].dist(w[1]) > 1e-6
                                && count_segment_peer_conflicts(
                                    env.board,
                                    jobs,
                                    solutions,
                                    job_idx,
                                    lname,
                                    w[0],
                                    w[1],
                                    neck_w,
                                    job.clearance_mm,
                                ) > 0
                            {
                                return None;
                            }
                        }
                    }
                    emit_segments_into(
                        &job.net,
                        lname,
                        neck_w,
                        provenance,
                        cfg.lock_routed,
                        &stub,
                        &mut seg_counter,
                        &mut tracks,
                    );
                }
            }

            // 2. Compute taut Funnel rubber-band waypoints and embed as continuous chamfered octilinear trace!
            if adj_run.start_launch.dist(adj_run.end_launch) > 1e-5 {
                let rbs = compute_run_rubber_band(
                    env.pgraph,
                    congestion,
                    job_idx,
                    job.net_id,
                    job.width_mm,
                    job.clearance_mm,
                    job.portal_pitch_mm as f64,
                    &adj_run,
                );

                let oct_pts = match synthesize_octilinear_run(
                    env,
                    jobs,
                    solutions,
                    job_idx,
                    adj_run.layer,
                    corr,
                    &rbs,
                    cfg,
                    pressure,
                    forbid_peer_conflicts,
                ) {
                    Some(pts) => pts,
                    None if snapped_from_tap => synthesize_octilinear_run(
                        env,
                        jobs,
                        solutions,
                        job_idx,
                        adj_run.layer,
                        corr,
                        &[adj_run.start_launch, adj_run.end_launch],
                        cfg,
                        pressure,
                        forbid_peer_conflicts,
                    )?,
                    None => return None,
                };

                emit_segments_into(
                    &job.net,
                    lname,
                    job.width_mm,
                    provenance,
                    cfg.lock_routed,
                    &oct_pts,
                    &mut seg_counter,
                    &mut tracks,
                );
            }

            // 3. Emit end pad-axis escape stub if present (checking peer conflicts when forbidden!)
            if let Some(neck_w) = adj_run.end_escape_width {
                if adj_run.end_launch.dist(adj_run.end_anchor) > 1e-5 {
                    let stub = octilinearize_polyline(&[adj_run.end_launch, adj_run.end_anchor]);
                    if forbid_peer_conflicts {
                        for w in stub.windows(2) {
                            if w[0].dist(w[1]) > 1e-6
                                && count_segment_peer_conflicts(
                                    env.board,
                                    jobs,
                                    solutions,
                                    job_idx,
                                    lname,
                                    w[0],
                                    w[1],
                                    neck_w,
                                    job.clearance_mm,
                                ) > 0
                            {
                                return None;
                            }
                        }
                    }
                    emit_segments_into(
                        &job.net,
                        lname,
                        neck_w,
                        provenance,
                        cfg.lock_routed,
                        &stub,
                        &mut seg_counter,
                        &mut tracks,
                    );
                }
            }
        }
    }

    // Prune any dangling dead-end segments that no longer terminate at a pad, via, fixed same-net
    // copper, or another segment after T-tap snapping (#39).
    prune_dangling_net_branches(
        &mut tracks,
        &vias,
        &job.net,
        &job.pads,
        env.fixed_tracks,
        env.fixed_vias,
        env.board,
    );

    let bbox = compute_copper_bbox(&tracks, &vias);
    Some(RoutedSolution {
        branches: branches.to_vec(),
        tracks,
        vias,
        tap_points,
        bbox,
    })
}

/// Iteratively removes degree-1 dead-end segments whose free endpoint is not anchored on any
/// same-net pad, via, fixed track/via, or another routed segment on the same layer (#39).
fn prune_dangling_net_branches(
    tracks: &mut Vec<TrackSegment>,
    vias: &[Via],
    net: &str,
    net_pads: &[WorldPad],
    fixed_tracks: &[TrackSegment],
    fixed_vias: &[Via],
    board: &BoardState,
) {
    let endpoint_anchored = |pt: Point2D,
                             layer: &str,
                             width_mm: f64,
                             skip_idx: usize,
                             cur_tracks: &[TrackSegment]|
     -> bool {
        let half_w = width_mm * 0.5;
        if net_pads.iter().any(|p| {
            p.copper_layers.iter().any(|l| l == layer) && dist_point_to_pad(pt, p) <= half_w + 0.02
        }) {
            return true;
        }
        if vias.iter().any(|v| {
            board.via_spans_layer(v, layer) && pt.dist(v.at) <= v.diameter_mm * 0.5 + half_w + 0.02
        }) {
            return true;
        }
        if fixed_vias.iter().any(|v| {
            v.net == net
                && board.via_spans_layer(v, layer)
                && pt.dist(v.at) <= v.diameter_mm * 0.5 + half_w + 0.02
        }) {
            return true;
        }
        if fixed_tracks.iter().any(|ft| {
            ft.net == net
                && ft.layer == layer
                && point_to_segment_distance(pt, ft.start, ft.end)
                    <= ft.width_mm * 0.5 + half_w + 0.02
        }) {
            return true;
        }
        for (oi, other) in cur_tracks.iter().enumerate() {
            if oi == skip_idx || other.layer != layer {
                continue;
            }
            if point_to_segment_distance(pt, other.start, other.end) <= 0.02 {
                return true;
            }
        }
        false
    };

    loop {
        let mut remove_idx: Option<usize> = None;
        for (i, seg) in tracks.iter().enumerate() {
            let start_ok = endpoint_anchored(seg.start, &seg.layer, seg.width_mm, i, tracks);
            let end_ok = endpoint_anchored(seg.end, &seg.layer, seg.width_mm, i, tracks);
            if !start_ok || !end_ok {
                remove_idx = Some(i);
                break;
            }
        }
        if let Some(idx) = remove_idx {
            tracks.remove(idx);
        } else {
            break;
        }
    }
}

pub(super) fn compute_copper_bbox(tracks: &[TrackSegment], vias: &[Via]) -> Rect2D {
    let mut bb: Option<Rect2D> = None;
    for t in tracks {
        let r = Rect2D::new(t.start.u, t.start.v, t.end.u, t.end.v).expand(t.width_mm * 0.5);
        bb = Some(bb.map_or(r, |b| b.union(r)));
    }
    for v in vias {
        let r = Rect2D::new(v.at.u, v.at.v, v.at.u, v.at.v).expand(v.diameter_mm * 0.5);
        bb = Some(bb.map_or(r, |b| b.union(r)));
    }
    bb.unwrap_or_default()
}

#[allow(clippy::too_many_arguments)]
fn find_clean_continuous_via(
    env: &ContinuousRouteEnv<'_>,
    jobs: &[RouteJob],
    solutions: &[Option<RoutedSolution>],
    job_idx: usize,
    corridor: Option<&RoutingCorridor>,
    in_layer: usize,
    out_layer: usize,
    hint_pt: Point2D,
    forbid_peer_conflicts: bool,
) -> Option<Point2D> {
    let job = &jobs[job_idx];

    for expand_collar in [true, false] {
        let mut best_soft: Option<(usize, f64, Point2D)> = None;
        for r in [0.0, 0.25, 0.52, 0.82, 1.15, 1.50, 1.90, 2.35, 2.85, 3.40] {
            let spokes = if r == 0.0 { 1 } else { 16 };
            for s in 0..spokes {
                let cand = if r == 0.0 {
                    hint_pt.round4()
                } else {
                    let ang = (s as f64) * std::f64::consts::TAU / (spokes as f64);
                    Point2D::new(hint_pt.u + r * ang.cos(), hint_pt.v + r * ang.sin()).round4()
                };
                if !env.is_point_fixed_clean(
                    &job.net,
                    job.clearance_mm,
                    in_layer,
                    job.width_mm,
                    corridor,
                    &job.pads,
                    cand,
                ) || !env.is_point_fixed_clean(
                    &job.net,
                    job.clearance_mm,
                    out_layer,
                    job.width_mm,
                    corridor,
                    &job.pads,
                    cand,
                ) {
                    continue;
                }
                if !is_via_site_allowed_for_job(
                    env.board,
                    env.outline,
                    env.all_pads,
                    env.net_clr_map,
                    &env.pgraph.mouth_lanes,
                    env.fixed_tracks,
                    env.fixed_vias,
                    &job.net,
                    job.net_id,
                    job.width_mm,
                    job.clearance_mm,
                    job.via_diam_mm,
                    job.via_drill_mm,
                    corridor,
                    cand,
                    expand_collar,
                ) {
                    continue;
                }
                let peer_c = count_via_peer_conflicts(
                    env.board,
                    jobs,
                    solutions,
                    job_idx,
                    cand,
                    job.via_diam_mm,
                    job.via_drill_mm,
                    job.clearance_mm,
                );
                if peer_c == 0 {
                    return Some(cand);
                }
                if !forbid_peer_conflicts
                    && best_soft.is_none_or(|(bc, bd, _)| peer_c < bc || (peer_c == bc && r < bd))
                {
                    best_soft = Some((peer_c, r, cand));
                }
            }
        }
        if let Some((_, _, pt)) = best_soft {
            return Some(pt);
        }
    }
    None
}

/// Convert a Funnel rubber-band waypoint chain `rbs` into an exact DRC-clean, chamfered
/// octilinear polyline using direct bridges where clean and continuous tangent visibility A*
/// around obstacles and peer copper wherever needed.
#[allow(clippy::too_many_arguments)]
pub(super) fn synthesize_octilinear_run(
    env: &ContinuousRouteEnv<'_>,
    jobs: &[RouteJob],
    solutions: &[Option<RoutedSolution>],
    job_idx: usize,
    layer_idx: usize,
    corridor: Option<&RoutingCorridor>,
    rbs: &[Point2D],
    cfg: &AutoRouteConfig,
    pressure: f32,
    forbid_peer_conflicts: bool,
) -> Option<Vec<Point2D>> {
    if rbs.len() < 2 {
        return Some(rbs.to_vec());
    }
    let job = &jobs[job_idx];
    let lname = &env.pgraph.layers[layer_idx].layer_name;
    let start_ep = rbs[0].round4();
    let goal_ep = rbs.last().unwrap().round4();
    for ep in [start_ep, goal_ep] {
        let on_own_pad = job
            .pads
            .iter()
            .any(|p| p.copper_layers.contains(lname) && p.center.dist(ep) <= 0.05);
        if !on_own_pad
            && !env.is_point_fixed_clean(
                &job.net,
                job.clearance_mm,
                layer_idx,
                job.width_mm,
                corridor,
                &job.pads,
                ep,
            )
        {
            return None;
        }
    }

    let corridor_prefers_bcu_at = |pt: Point2D| -> bool {
        corridor.is_some_and(|c| {
            c.layer_costs
                .get(lname)
                .is_some_and(|&v| (0.0..=1.0).contains(&v))
                || c.regions
                    .iter()
                    .any(|r| &r.layer == lname && r.rect.contains(pt) && r.cost >= 0.0)
        })
    };
    let is_bcu_return_layer = env.pgraph.has_two_layer_pour && layer_idx == 1;

    let bridge_ok = |pts: &[Point2D]| -> bool {
        pts.windows(2).all(|w| {
            if w[0].dist(w[1]) <= 1e-6 {
                return true;
            }
            if !env.is_segment_fixed_clean(
                &job.net,
                job.clearance_mm,
                layer_idx,
                job.width_mm,
                corridor,
                &job.pads,
                w[0],
                w[1],
            ) {
                return false;
            }
            let crosses_mouth = env.pgraph.mouth_lanes.iter().any(|lane| {
                lane.net_id != job.net_id
                    && lane.segment_crosses_lane_with_width(w[0], w[1], layer_idx, job.width_mm)
            });
            if crosses_mouth {
                return false;
            }
            // Do not take the blind direct shortcut through a foreign diffpair/series-resistor gap
            // or across a protected 2-layer B.Cu return-plane island; let tangent A* route around it!
            let crosses_gap = env.pgraph.protected_gap_zones.iter().any(|gz| {
                gz.layer_idx == layer_idx
                    && !gz.allowed_net_ids.contains(&job.net_id)
                    && gz.rect.intersects_segment(w[0], w[1])
            });
            if crosses_gap {
                return false;
            }
            if is_bcu_return_layer && !corridor_prefers_bcu_at(w[0].lerp(w[1], 0.5)) {
                let crosses_rp = env
                    .pgraph
                    .return_plane_zones
                    .iter()
                    .any(|rpz| rpz.rect.intersects_segment(w[0], w[1]));
                if crosses_rp {
                    return false;
                }
            }
            !forbid_peer_conflicts
                || count_segment_peer_conflicts(
                    env.board,
                    jobs,
                    solutions,
                    job_idx,
                    lname,
                    w[0],
                    w[1],
                    job.width_mm,
                    job.clearance_mm,
                ) == 0
        })
    };

    let bridge_crowding = |pts: &[Point2D]| -> f64 {
        let mut crowd = 0.0;
        for w in pts.windows(2) {
            if w[0].dist(w[1]) <= 1e-5 {
                continue;
            }
            for pad in env.all_pads {
                if pad.net.as_deref() == Some(job.net.as_str()) {
                    continue;
                }
                let d = point_to_segment_distance(pad.center, w[0], w[1]);
                if d < 8.0 {
                    crowd += 1.0 / (d + 0.35);
                }
            }
            for (pj, sol_opt) in solutions.iter().enumerate() {
                if pj == job_idx {
                    continue;
                }
                if let Some(sol) = sol_opt {
                    for ts in &sol.tracks {
                        if &ts.layer == lname {
                            let d = segment_to_segment_distance(w[0], w[1], ts.start, ts.end);
                            if d < 5.0 {
                                crowd += 1.5 / (d + 0.25);
                            }
                        }
                    }
                }
            }
        }
        crowd
    };

    let pick_best_bridge = |a: Point2D, b: Point2D| -> Option<Vec<Point2D>> {
        let [c0, c1] = two_octilinear_bridges(a, b);
        let ok0 = bridge_ok(&c0);
        let ok1 = bridge_ok(&c1);
        match (ok0, ok1) {
            (true, true) => {
                if bridge_crowding(&c1) + 1e-6 < bridge_crowding(&c0) {
                    Some(c1)
                } else {
                    Some(c0)
                }
            }
            (true, false) => Some(c0),
            (false, true) => Some(c1),
            (false, false) => None,
        }
    };

    // Fast path: when the Funnel rubber-band is a single direct span (`rbs.len() == 2`),
    // check if a direct 1-bend bridge is completely clean! (When `rbs.len() > 2`, preserve
    // the Funnel / River-Routing lane waypoints so parallel bus lanes never jump out of order!)
    let start = rbs[0].round4();
    let goal = rbs.last().unwrap().round4();
    if rbs.len() == 2 {
        if let Some(cand) = pick_best_bridge(start, goal) {
            return Some(chamfer_90_corners(
                env,
                jobs,
                solutions,
                job_idx,
                layer_idx,
                corridor,
                &cand,
                forbid_peer_conflicts,
            ));
        }
    }

    // Try greedy multi-span direct octilinear stitching along Funnel waypoints
    let mut stitched: Vec<Point2D> = vec![start];
    let mut stitch_clean = true;
    for pair in rbs.windows(2) {
        let a = *stitched.last().unwrap();
        let b = pair[1].round4();
        if let Some(best_c) = pick_best_bridge(a, b) {
            stitched.extend_from_slice(&best_c[1..]);
        } else {
            stitch_clean = false;
            break;
        }
    }
    if stitch_clean {
        let tightened = tighten_and_chamfer_polyline(
            env,
            jobs,
            solutions,
            job_idx,
            layer_idx,
            corridor,
            &stitched,
            forbid_peer_conflicts,
        );
        return Some(tightened);
    }

    // General path: Continuous Octilinear Tangent Visibility A* guided by the Funnel corridor!
    for margin in [5.0, 22.0] {
        if let Some(raw_path) = route_continuous_tangent_astar(
            env,
            jobs,
            solutions,
            job_idx,
            layer_idx,
            corridor,
            rbs,
            margin,
            cfg,
            pressure,
            forbid_peer_conflicts,
        ) {
            let tightened = tighten_and_chamfer_polyline(
                env,
                jobs,
                solutions,
                job_idx,
                layer_idx,
                corridor,
                &raw_path,
                forbid_peer_conflicts,
            );
            return Some(tightened);
        }
    }

    None
}

#[derive(Copy, Clone, PartialEq)]
struct TangentHeapItem {
    f: f64,
    state: usize,
}
impl Eq for TangentHeapItem {}
impl Ord for TangentHeapItem {
    #[inline]
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .f
            .total_cmp(&self.f)
            .then_with(|| other.state.cmp(&self.state))
    }
}
impl PartialOrd for TangentHeapItem {
    #[inline]
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

#[inline]
fn octilinear_dir_index(a: Point2D, b: Point2D) -> Option<u8> {
    let du = b.u - a.u;
    let dv = b.v - a.v;
    if du.hypot(dv) <= 1e-6 {
        return None;
    }
    let sx = if du.abs() <= 1e-4 {
        0
    } else if du > 0.0 {
        1
    } else {
        -1
    };
    let sy = if dv.abs() <= 1e-4 {
        0
    } else if dv > 0.0 {
        1
    } else {
        -1
    };
    match (sx, sy) {
        (1, 0) => Some(0),
        (1, 1) => Some(1),
        (0, 1) => Some(2),
        (-1, 1) => Some(3),
        (-1, 0) => Some(4),
        (-1, -1) => Some(5),
        (0, -1) => Some(6),
        (1, -1) => Some(7),
        _ => None,
    }
}

#[inline]
fn turn_angle_steps(d1: u8, d2: u8) -> u8 {
    let diff = d1.abs_diff(d2);
    if diff > 4 {
        8 - diff
    } else {
        diff
    }
}

#[allow(clippy::too_many_arguments)]
fn route_continuous_tangent_astar(
    env: &ContinuousRouteEnv<'_>,
    jobs: &[RouteJob],
    solutions: &[Option<RoutedSolution>],
    job_idx: usize,
    layer_idx: usize,
    corridor: Option<&RoutingCorridor>,
    rbs: &[Point2D],
    search_margin_mm: f64,
    cfg: &AutoRouteConfig,
    pressure: f32,
    forbid_peer_conflicts: bool,
) -> Option<Vec<Point2D>> {
    let job = &jobs[job_idx];
    let lname = &env.pgraph.layers[layer_idx].layer_name;
    let start = rbs[0].round4();
    let goal = rbs.last().unwrap().round4();
    let search_box = Rect2D::from_points(rbs)
        .unwrap_or_else(|| Rect2D::new(start.u, start.v, goal.u, goal.v))
        .expand(search_margin_mm);

    let half_w = job.width_mm * 0.5;
    let mut raw_wps: Vec<Point2D> = Vec::with_capacity(320);

    // 1. Funnel waypoints + subdivided intermediate guide points
    for w in rbs {
        raw_wps.push(w.round4());
    }
    for pair in rbs.windows(2) {
        let len = pair[0].dist(pair[1]);
        if len > 2.5 {
            let steps = ((len / 2.5).ceil() as usize).min(8);
            for s in 1..steps {
                raw_wps.push(pair[0].lerp(pair[1], (s as f64) / (steps as f64)).round4());
            }
        }
    }

    // 2. Exact octilinear clearance corners around nearby foreign pads
    let mut hits = Vec::new();
    env.pad_bvh.query_rect(search_box, &mut hits);
    for pi in hits.drain(..) {
        let pad = &env.all_pads[pi];
        if pad.net.as_deref() == Some(job.net.as_str())
            || (!pad.copper_layers.contains(lname) && pad.drill_mm.is_none())
        {
            continue;
        }
        let p_clr = pad
            .net
            .as_deref()
            .and_then(|n| env.net_clr_map.get(n).copied())
            .unwrap_or(env.board.rules.min_clearance_mm);
        let m = half_w + job.clearance_mm.max(p_clr) + 0.008;
        let hw = pad.size_w * 0.5 + m;
        let hh = pad.size_h * 0.5 + m;
        for (ox, oy) in [
            (-hw, -hh),
            (hw, -hh),
            (hw, hh),
            (-hw, hh),
            (0.0, -hh),
            (0.0, hh),
            (-hw, 0.0),
            (hw, 0.0),
        ] {
            let pt = Point2D::new(pad.center.u + ox, pad.center.v + oy)
                .rotate_around(pad.center, pad.angle_deg)
                .round4();
            if search_box.contains(pt) {
                raw_wps.push(pt);
            }
        }
    }

    // 3. Keepout & corridor region corners
    for kz in &env.board.keepouts {
        if keepout_forbids_track(kz, lname, &job.net) {
            for &v in &kz.polygon {
                if search_box.contains(v) {
                    for p in circumscribed_octagon(v, half_w + 0.025) {
                        raw_wps.push(p);
                    }
                }
            }
        }
    }
    if let Some(corr) = corridor {
        for reg in &corr.regions {
            if &reg.layer == lname && reg.cost >= 0.0 {
                let inset = reg.rect.expand(-0.08);
                for c in inset.to_polygon() {
                    if search_box.contains(c) {
                        raw_wps.push(c.round4());
                    }
                }
            }
        }
    }

    // 4. Parallel offset rails & end-cap octagons around fixed tracks and fixed vias
    let add_track_rails = |seg: &TrackSegment, seg_clr: f64, out_wps: &mut Vec<Point2D>| {
        if !search_box.intersects_segment(seg.start, seg.end) {
            return;
        }
        let pitch = half_w + seg.width_mm * 0.5 + job.clearance_mm.max(seg_clr) + 0.008;
        let len = seg.start.dist(seg.end);
        if len > 1e-4 {
            let nu = -(seg.end.v - seg.start.v) / len;
            let nv = (seg.end.u - seg.start.u) / len;
            let steps = ((len / 3.2).ceil() as usize).clamp(2, 12);
            for sign in [-1.0, 1.0] {
                for s in 0..=steps {
                    let base = seg.start.lerp(seg.end, (s as f64) / (steps as f64));
                    let pt = Point2D::new(base.u + sign * nu * pitch, base.v + sign * nv * pitch)
                        .round4();
                    if search_box.contains(pt) {
                        out_wps.push(pt);
                    }
                }
            }
        }
        for ep in [seg.start, seg.end] {
            if search_box.contains(ep) {
                for p in circumscribed_octagon(ep, pitch) {
                    out_wps.push(p);
                }
            }
        }
    };

    env.fixed_track_bvh.query_rect(search_box, &mut hits);
    for ti in hits.drain(..) {
        let seg = &env.fixed_tracks[ti];
        if seg.net != job.net && &seg.layer == lname {
            let s_clr = env
                .net_clr_map
                .get(&seg.net)
                .copied()
                .unwrap_or(env.board.rules.min_clearance_mm);
            add_track_rails(seg, s_clr, &mut raw_wps);
        }
    }
    for fv in env.fixed_vias {
        if fv.net != job.net && env.board.via_spans_layer(fv, lname) && search_box.contains(fv.at) {
            let v_clr = env
                .net_clr_map
                .get(&fv.net)
                .copied()
                .unwrap_or(env.board.rules.min_clearance_mm);
            let pitch = half_w + fv.diameter_mm * 0.5 + job.clearance_mm.max(v_clr) + 0.008;
            for p in circumscribed_octagon(fv.at, pitch) {
                raw_wps.push(p);
            }
        }
    }

    // 5. Parallel offset rails & via octagons around active peer solutions!
    for (pj, sol_opt) in solutions.iter().enumerate() {
        if pj == job_idx {
            continue;
        }
        let Some(sol) = sol_opt else {
            continue;
        };
        if !sol.bbox.intersects(search_box) {
            continue;
        }
        let p_clr = jobs[pj].clearance_mm + job.skew_slack_mm.max(jobs[pj].skew_slack_mm);
        for ts in &sol.tracks {
            if &ts.layer == lname {
                add_track_rails(ts, p_clr, &mut raw_wps);
            }
        }
        for v in &sol.vias {
            if env.board.via_spans_layer(v, lname) && search_box.contains(v.at) {
                let pitch = half_w + v.diameter_mm * 0.5 + job.clearance_mm.max(p_clr) + 0.008;
                for p in circumscribed_octagon(v.at, pitch) {
                    raw_wps.push(p);
                }
            }
        }
    }

    // 6. Pad-mouth exit tips so paths cleanly clear fine-pitch pad mouths before turning!
    for lane in &env.pgraph.mouth_lanes {
        if (lane.layer_mask & (1u8 << layer_idx)) != 0 {
            let tip = Point2D::new(
                lane.center.u + lane.axis.0 * (lane.along.1 + 0.12),
                lane.center.v + lane.axis.1 * (lane.along.1 + 0.12),
            )
            .round4();
            if search_box.contains(tip) {
                raw_wps.push(tip);
            }
        }
    }

    // 7. Detour corners around foreign diffpair/pad-gap zones & 2-layer B.Cu return-plane islands (#33)
    for gz in &env.pgraph.protected_gap_zones {
        if gz.layer_idx == layer_idx
            && !gz.allowed_net_ids.contains(&job.net_id)
            && gz.rect.intersects(search_box)
        {
            for c in gz
                .rect
                .expand(half_w + job.clearance_mm + 0.25)
                .to_polygon()
            {
                if search_box.contains(c) {
                    raw_wps.push(c.round4());
                }
            }
        }
    }
    if env.pgraph.has_two_layer_pour && layer_idx == 1 {
        for rpz in &env.pgraph.return_plane_zones {
            if rpz.rect.intersects(search_box) {
                for c in rpz
                    .rect
                    .expand(half_w + job.clearance_mm + 0.35)
                    .to_polygon()
                {
                    if search_box.contains(c) {
                        raw_wps.push(c.round4());
                    }
                }
            }
        }
    }

    // Filter fixed-clean waypoints (`start` = index 0, `goal` = index 1), deduplicate within 0.06 mm,
    // and cap total waypoints to 260 closest to the Funnel rubber-band!
    let mut wps: Vec<Point2D> = Vec::with_capacity(264);
    wps.push(start);
    wps.push(goal);

    let dist_to_rbs = |pt: Point2D| -> f64 {
        rbs.windows(2)
            .map(|w| point_to_segment_distance(pt, w[0], w[1]))
            .fold(pt.dist(start).min(pt.dist(goal)), f64::min)
    };

    let mut filtered: Vec<(f64, Point2D)> = Vec::new();
    for pt in raw_wps {
        if pt.dist_sq(start) < 0.05 * 0.05 || pt.dist_sq(goal) < 0.05 * 0.05 {
            continue;
        }
        if !env.is_point_fixed_clean(
            &job.net,
            job.clearance_mm,
            layer_idx,
            job.width_mm,
            corridor,
            &job.pads,
            pt,
        ) {
            continue;
        }
        filtered.push((dist_to_rbs(pt), pt));
    }
    filtered.sort_by(|a, b| a.0.total_cmp(&b.0));

    for (_, pt) in filtered {
        if wps.len() >= 300 {
            break;
        }
        if wps.iter().all(|e| e.dist_sq(pt) >= 0.06 * 0.06) {
            wps.push(pt);
        }
    }

    let n = wps.len();
    // Track how many Funnel guide points sit at the start of `wps` (`0..guide_count`)
    let guide_count = rbs.len().min(n);
    // Precompute directional 8-octant neighbors (`4` closest per octant + Funnel guide points + `goal = 1`)
    // so dense local pad-corner clusters never starve long-range open-space edges!
    let mut adj: Vec<Vec<usize>> = Vec::with_capacity(n);
    for i in 0..n {
        let pi = wps[i];
        let mut octants: [Vec<(f64, usize)>; 8] = Default::default();
        for (j, &pj) in wps.iter().enumerate() {
            if j == i || j == 0 {
                continue;
            }
            let du = pj.u - pi.u;
            let dv = pj.v - pi.v;
            let dsq = du * du + dv * dv;
            if dsq <= 1e-10 {
                continue;
            }
            let ang = dv.atan2(du).rem_euclid(std::f64::consts::TAU);
            let oct = (((ang / std::f64::consts::TAU) * 8.0).floor() as usize).min(7);
            octants[oct].push((dsq, j));
        }
        let mut list: Vec<usize> = Vec::with_capacity(40);
        for bucket in &mut octants {
            bucket.sort_by(|a, b| a.0.total_cmp(&b.0));
            for &(_, j) in bucket.iter().take(6) {
                list.push(j);
            }
        }
        for g in 1..=guide_count.min(n - 1) {
            if g != i && !list.contains(&g) {
                list.push(g);
            }
        }
        if i != 1 && !list.contains(&1) {
            list.push(1);
        }
        adj.push(list);
    }

    // State = `wp_idx * 9 + dir` (`dir = 0..8` arrival octilinear dir, `8` = start)
    let total_states = n * 9;
    let mut g_cost = vec![f64::INFINITY; total_states];
    let mut best_wp_g = vec![f64::INFINITY; n];
    let mut closed = vec![false; total_states];
    let mut parent = vec![usize::MAX; total_states];
    let mut parent_knee: Vec<Option<Point2D>> = vec![None; total_states];

    let min_mult = corridor
        .and_then(|c| c.layer_costs.get(lname).copied())
        .filter(|&v| v > 0.0)
        .unwrap_or(1.0)
        .min(0.5);

    let s0 = 8usize; // wp 0, dir 8
    g_cost[s0] = 0.0;
    best_wp_g[0] = 0.0;
    let mut heap = BinaryHeap::new();
    heap.push(TangentHeapItem {
        f: start.dist(goal) * min_mult,
        state: s0,
    });

    let mut goal_state: Option<usize> = None;

    while let Some(top) = heap.pop() {
        let s = top.state;
        if closed[s] {
            continue;
        }
        closed[s] = true;
        let u = s / 9;
        let in_dir = s % 9;
        let gs = g_cost[s];

        if u == 1 {
            goal_state = Some(s);
            break;
        }
        if gs > best_wp_g[u] + cfg.bend_90_cost + 0.5 {
            continue;
        }

        let pu = wps[u];
        for &v in &adj[u] {
            let pv = wps[v];
            for bridge in two_octilinear_bridges(pu, pv) {
                if bridge.len() < 2 {
                    continue;
                }
                let Some(first_dir) = octilinear_dir_index(bridge[0], bridge[1]) else {
                    continue;
                };
                if in_dir < 8 && turn_angle_steps(in_dir as u8, first_dir) >= 3 {
                    // Forbid acute >= 135-deg hairpins!
                    continue;
                }
                let last_dir =
                    octilinear_dir_index(bridge[bridge.len() - 2], bridge[bridge.len() - 1])
                        .unwrap_or(first_dir);

                // Validate segments & score bridge
                let mut valid = true;
                let mut seg_cost = 0.0;
                for w in bridge.windows(2) {
                    let len = w[0].dist(w[1]);
                    if len <= 1e-6 {
                        continue;
                    }
                    if !env.is_segment_fixed_clean(
                        &job.net,
                        job.clearance_mm,
                        layer_idx,
                        job.width_mm,
                        corridor,
                        &job.pads,
                        w[0],
                        w[1],
                    ) {
                        valid = false;
                        break;
                    }
                    let peer_c = count_segment_peer_conflicts(
                        env.board,
                        jobs,
                        solutions,
                        job_idx,
                        lname,
                        w[0],
                        w[1],
                        job.width_mm,
                        job.clearance_mm,
                    );
                    if forbid_peer_conflicts && peer_c > 0 {
                        valid = false;
                        break;
                    }
                    let mid = w[0].lerp(w[1], 0.5);
                    let mut cmult = corridor
                        .map(|c| c.cell_cost(lname, mid).max(0.25))
                        .unwrap_or(1.0);
                    if env.pgraph.has_two_layer_pour && layer_idx == 1 {
                        let corr_wants_bcu = corridor.is_some_and(|c| {
                            c.layer_costs
                                .get(lname)
                                .is_some_and(|&v| (0.0..=1.0).contains(&v))
                                || c.regions.iter().any(|r| {
                                    &r.layer == lname && r.rect.contains(mid) && r.cost >= 0.0
                                })
                        });
                        if !corr_wants_bcu {
                            let mut rp_mult = 1.0_f64;
                            for rpz in &env.pgraph.return_plane_zones {
                                if rpz.rect.intersects_segment(w[0], w[1]) {
                                    rp_mult = rp_mult.max(rpz.bcu_mult as f64);
                                }
                            }
                            cmult *= rp_mult;
                        }
                    }
                    let mut gap_pen = 0.0;
                    for gz in &env.pgraph.protected_gap_zones {
                        if gz.layer_idx == layer_idx
                            && !gz.allowed_net_ids.contains(&job.net_id)
                            && gz.rect.intersects_segment(w[0], w[1])
                        {
                            gap_pen += 28.0;
                        }
                    }
                    let mut mouth_pen = 0.0;
                    for lane in &env.pgraph.mouth_lanes {
                        if lane.net_id != job.net_id {
                            if lane.segment_crosses_lane_with_width(
                                w[0],
                                w[1],
                                layer_idx,
                                job.width_mm,
                            ) {
                                if forbid_peer_conflicts {
                                    valid = false;
                                    break;
                                }
                                mouth_pen += 32.0;
                            } else if lane.segment_crosses_shadow_with_width(
                                w[0],
                                w[1],
                                layer_idx,
                                job.width_mm,
                            ) {
                                mouth_pen += 18.0;
                            }
                        }
                    }
                    if !valid {
                        break;
                    }
                    seg_cost += len * cmult
                        + mouth_pen
                        + gap_pen
                        + (peer_c as f64) * (pressure as f64).max(1.0) * 18.0;
                }
                if !valid {
                    continue;
                }

                // Turn cost at `u` + internal knee bend cost
                let mut turn_pen = 0.0;
                if in_dir < 8 {
                    match turn_angle_steps(in_dir as u8, first_dir) {
                        1 => turn_pen += cfg.bend_45_cost,
                        2 => turn_pen += cfg.bend_90_cost * 1.5,
                        _ => {}
                    }
                }
                if bridge.len() == 3 {
                    match turn_angle_steps(first_dir, last_dir) {
                        1 => turn_pen += cfg.bend_45_cost,
                        2 => turn_pen += cfg.bend_90_cost * 1.5,
                        3.. => continue,
                        _ => {}
                    }
                }

                let ng = gs + seg_cost + turn_pen;
                if ng < best_wp_g[v] {
                    best_wp_g[v] = ng;
                } else if ng > best_wp_g[v] + cfg.bend_90_cost + 0.5 {
                    continue;
                }

                let ns = v * 9 + (last_dir as usize);
                if ng + 1e-6 < g_cost[ns] {
                    g_cost[ns] = ng;
                    parent[ns] = s;
                    parent_knee[ns] = if bridge.len() == 3 {
                        Some(bridge[1])
                    } else {
                        None
                    };
                    heap.push(TangentHeapItem {
                        f: ng + pv.dist(goal) * min_mult,
                        state: ns,
                    });
                }
            }
        }
    }

    let end_s = goal_state?;
    let mut rev_pts: Vec<Point2D> = Vec::new();
    let mut cur = end_s;
    loop {
        let wp_i = cur / 9;
        rev_pts.push(wps[wp_i]);
        if let Some(knee) = parent_knee[cur] {
            rev_pts.push(knee);
        }
        let p = parent[cur];
        if p == usize::MAX {
            break;
        }
        cur = p;
    }
    rev_pts.reverse();
    Some(coalesce_collinear_octilinear(&rev_pts))
}

/// Rubber-band shortcutting + automatic $45^\circ$ corner chamfering (eliminating $90^\circ$ bends!).
#[allow(clippy::too_many_arguments)]
pub(super) fn tighten_and_chamfer_polyline(
    env: &ContinuousRouteEnv<'_>,
    jobs: &[RouteJob],
    solutions: &[Option<RoutedSolution>],
    job_idx: usize,
    layer_idx: usize,
    corridor: Option<&RoutingCorridor>,
    pts: &[Point2D],
    forbid_peer_conflicts: bool,
) -> Vec<Point2D> {
    let job = &jobs[job_idx];
    let lname = &env.pgraph.layers[layer_idx].layer_name;
    let mut cur = coalesce_collinear_octilinear(pts);

    let seg_valid = |a: Point2D, b: Point2D| -> bool {
        if a.dist(b) <= 1e-6 {
            return true;
        }
        if !env.is_segment_fixed_clean(
            &job.net,
            job.clearance_mm,
            layer_idx,
            job.width_mm,
            corridor,
            &job.pads,
            a,
            b,
        ) {
            return false;
        }
        if env.pgraph.mouth_lanes.iter().any(|lane| {
            lane.net_id != job.net_id
                && lane.segment_crosses_lane_with_width(a, b, layer_idx, job.width_mm)
        }) {
            return false;
        }
        // Never shortcut a deliberate detour back across a foreign diffpair/pad-gap zone
        // or a protected 2-layer B.Cu return-plane island (#33).
        if env.pgraph.protected_gap_zones.iter().any(|gz| {
            gz.layer_idx == layer_idx
                && !gz.allowed_net_ids.contains(&job.net_id)
                && gz.rect.intersects_segment(a, b)
        }) {
            return false;
        }
        if env.pgraph.has_two_layer_pour && layer_idx == 1 {
            let mid = a.lerp(b, 0.5);
            let corr_wants_bcu = corridor.is_some_and(|c| {
                c.layer_costs
                    .get(lname)
                    .is_some_and(|&v| (0.0..=1.0).contains(&v))
                    || c.regions
                        .iter()
                        .any(|r| &r.layer == lname && r.rect.contains(mid) && r.cost >= 0.0)
            });
            if !corr_wants_bcu
                && env
                    .pgraph
                    .return_plane_zones
                    .iter()
                    .any(|rpz| rpz.rect.intersects_segment(a, b))
            {
                return false;
            }
        }
        if forbid_peer_conflicts
            && count_segment_peer_conflicts(
                env.board,
                jobs,
                solutions,
                job_idx,
                lname,
                a,
                b,
                job.width_mm,
                job.clearance_mm,
            ) > 0
        {
            return false;
        }
        true
    };

    // Pass 1: Shortcut multi-segment staircases (`cur[i] -> cur[j]`) with shorter 1-bend octilinear bridges!
    for _ in 0..3 {
        let mut changed = false;
        let mut i = 0usize;
        while i + 2 < cur.len() {
            let max_j = (i + 5).min(cur.len() - 1);
            let mut jumped = false;
            for j in (i + 2..=max_j).rev() {
                let old_len: f64 = cur[i..=j].windows(2).map(|w| w[0].dist(w[1])).sum();
                for cand in two_octilinear_bridges(cur[i], cur[j]) {
                    let new_len: f64 = cand.windows(2).map(|w| w[0].dist(w[1])).sum();
                    if new_len + 1e-3 < old_len && cand.windows(2).all(|w| seg_valid(w[0], w[1])) {
                        // Also ensure shortcut doesn't create an acute hairpin at `i` or `j`
                        let in_ok = i == 0
                            || octilinear_dir_index(cur[i - 1], cur[i])
                                .zip(octilinear_dir_index(cand[0], cand[1]))
                                .is_none_or(|(d0, d1)| turn_angle_steps(d0, d1) <= 2);
                        let out_ok = j + 1 >= cur.len()
                            || octilinear_dir_index(cand[cand.len() - 2], cand[cand.len() - 1])
                                .zip(octilinear_dir_index(cur[j], cur[j + 1]))
                                .is_none_or(|(d0, d1)| turn_angle_steps(d0, d1) <= 2);
                        if in_ok && out_ok {
                            cur.splice(i..=j, cand);
                            cur = coalesce_collinear_octilinear(&cur);
                            changed = true;
                            jumped = true;
                            break;
                        }
                    }
                }
                if jumped {
                    break;
                }
            }
            if !jumped {
                i += 1;
            }
        }
        if !changed {
            break;
        }
    }

    chamfer_90_corners(
        env,
        jobs,
        solutions,
        job_idx,
        layer_idx,
        corridor,
        &cur,
        forbid_peer_conflicts,
    )
}

/// Replace every $90^\circ$ corner (`turn_angle_steps == 2`) with a DRC-clean $45^\circ$ chamfer
/// so signal-integrity audit sees zero 90-degree bends!
#[allow(clippy::too_many_arguments)]
pub(super) fn chamfer_90_corners(
    env: &ContinuousRouteEnv<'_>,
    jobs: &[RouteJob],
    solutions: &[Option<RoutedSolution>],
    job_idx: usize,
    layer_idx: usize,
    corridor: Option<&RoutingCorridor>,
    pts: &[Point2D],
    forbid_peer_conflicts: bool,
) -> Vec<Point2D> {
    if pts.len() < 3 {
        return pts.to_vec();
    }
    let job = &jobs[job_idx];
    let lname = &env.pgraph.layers[layer_idx].layer_name;
    let mut cur = coalesce_collinear_octilinear(pts);

    let mut i = 1usize;
    while i + 1 < cur.len() {
        let a = cur[i - 1];
        let b = cur[i];
        let c = cur[i + 1];
        let (Some(d1), Some(d2)) = (octilinear_dir_index(a, b), octilinear_dir_index(b, c)) else {
            i += 1;
            continue;
        };
        if turn_angle_steps(d1, d2) != 2 {
            i += 1;
            continue;
        }
        let len1 = a.dist(b);
        let len2 = b.dist(c);
        let max_leg = (len1.min(len2) * 0.46).min(1.20);
        if max_leg < 0.08 {
            i += 1;
            continue;
        }

        let u1 = ((a.u - b.u) / len1, (a.v - b.v) / len1);
        let u2 = ((c.u - b.u) / len2, (c.v - b.v) / len2);

        let mut applied = false;
        for frac in [1.0, 0.70, 0.45, 0.25] {
            let leg = max_leg * frac;
            if leg < 0.08 {
                continue;
            }
            let p1 = Point2D::new(b.u + u1.0 * leg, b.v + u1.1 * leg).round4();
            let p2 = Point2D::new(b.u + u2.0 * leg, b.v + u2.1 * leg).round4();
            if !is_octilinear(p1, p2, 1e-3) {
                continue;
            }
            if !env.is_segment_fixed_clean(
                &job.net,
                job.clearance_mm,
                layer_idx,
                job.width_mm,
                corridor,
                &job.pads,
                p1,
                p2,
            ) {
                continue;
            }
            if env.pgraph.mouth_lanes.iter().any(|lane| {
                lane.net_id != job.net_id
                    && lane.segment_crosses_lane_with_width(p1, p2, layer_idx, job.width_mm)
            }) {
                continue;
            }
            if forbid_peer_conflicts
                && count_segment_peer_conflicts(
                    env.board,
                    jobs,
                    solutions,
                    job_idx,
                    lname,
                    p1,
                    p2,
                    job.width_mm,
                    job.clearance_mm,
                ) > 0
            {
                continue;
            }
            cur.splice(i..=i, [p1, p2]);
            applied = true;
            i += 2;
            break;
        }
        if !applied {
            i += 1;
        }
    }

    coalesce_collinear_octilinear(&cur)
}

#[allow(clippy::too_many_arguments)]
pub(super) fn emit_segments_into(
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

/// Post-widen open trunk segments of wide power/netclass jobs that used narrower routing width
/// so they achieve maximum safe copper width up to `nominal_width_mm`.
pub(super) fn widen_committed_power_trunks(
    board: &mut BoardState,
    outline: &CachedOutline,
    all_pads: &[WorldPad],
    net_clr_map: &HashMap<String, f64>,
    jobs: &[RouteJob],
    committed_indices: &[usize],
) {
    for &ji in committed_indices {
        let job = &jobs[ji];
        if job.nominal_width_mm <= job.width_mm + 1e-4 {
            continue;
        }
        let nom = job.nominal_width_mm;
        let cur = job.width_mm;
        let candidates = [
            nom,
            round4(cur + (nom - cur) * 0.75),
            round4(cur + (nom - cur) * 0.50),
            round4(cur + (nom - cur) * 0.25),
        ];

        // Split long segments (> 3.5 mm) near fine-pitch escapes so the open trunk portion
        // can widen up to `nom` while keeping a short narrow neck near dense pads!
        let mut split_new: Vec<TrackSegment> = Vec::new();
        for idx in 0..board.tracks.len() {
            if board.tracks[idx].net != job.net
                || board.tracks[idx].locked
                || !board.tracks[idx].provenance.is_auto()
                || board.tracks[idx].width_mm >= nom - 1e-4
                || board.tracks[idx].length_mm() < 3.5
            {
                continue;
            }
            let seg_layer = board.tracks[idx].layer.clone();
            let a = board.tracks[idx].start;
            let b = board.tracks[idx].end;
            if is_track_segment_clean(
                board,
                outline,
                all_pads,
                net_clr_map,
                &job.net,
                job.clearance_mm,
                &seg_layer,
                a,
                b,
                nom,
            ) {
                continue;
            }
            let len = a.dist(b);
            let t_cut = (2.4 / len).clamp(0.15, 0.45);
            let mut did_split = false;
            for (p_split, widen_second) in [
                (a.lerp(b, t_cut).round4(), true),
                (a.lerp(b, 1.0 - t_cut).round4(), false),
            ] {
                let (w_a, w_b) = if widen_second {
                    (p_split, b)
                } else {
                    (a, p_split)
                };
                if is_track_segment_clean(
                    board,
                    outline,
                    all_pads,
                    net_clr_map,
                    &job.net,
                    job.clearance_mm,
                    &seg_layer,
                    w_a,
                    w_b,
                    nom,
                ) {
                    let orig = board.tracks[idx].clone();
                    board.tracks[idx].end = p_split;
                    split_new.push(TrackSegment {
                        id: deterministic_uuid(&[
                            "auto_widen_split",
                            &orig.id,
                            &format!("{:.4},{:.4}", p_split.u, p_split.v),
                        ]),
                        net: orig.net,
                        layer: orig.layer,
                        width_mm: orig.width_mm,
                        start: p_split,
                        end: b,
                        provenance: orig.provenance,
                        locked: orig.locked,
                    });
                    did_split = true;
                    break;
                }
            }
            // 3-way split `[neck_a, wide_mid, neck_b]` when BOTH endpoints touch fine-pitch pads!
            if !did_split && len >= 3.2 {
                for neck_mm in [0.9, 1.4, 2.0, 2.4] {
                    if neck_mm * 2.0 + 0.8 >= len {
                        continue;
                    }
                    let t1 = (neck_mm / len).clamp(0.08, 0.42);
                    let t2 = 1.0 - t1;
                    let p1 = a.lerp(b, t1).round4();
                    let p2 = a.lerp(b, t2).round4();
                    if is_track_segment_clean(
                        board,
                        outline,
                        all_pads,
                        net_clr_map,
                        &job.net,
                        job.clearance_mm,
                        &seg_layer,
                        p1,
                        p2,
                        nom,
                    ) {
                        let orig = board.tracks[idx].clone();
                        board.tracks[idx].end = p1;
                        split_new.push(TrackSegment {
                            id: deterministic_uuid(&[
                                "auto_widen_mid",
                                &orig.id,
                                &format!("{:.4},{:.4}->{:.4},{:.4}", p1.u, p1.v, p2.u, p2.v),
                            ]),
                            net: orig.net.clone(),
                            layer: orig.layer.clone(),
                            width_mm: round4(nom),
                            start: p1,
                            end: p2,
                            provenance: orig.provenance.clone(),
                            locked: orig.locked,
                        });
                        split_new.push(TrackSegment {
                            id: deterministic_uuid(&[
                                "auto_widen_tail",
                                &orig.id,
                                &format!("{:.4},{:.4}->{:.4},{:.4}", p2.u, p2.v, b.u, b.v),
                            ]),
                            net: orig.net,
                            layer: orig.layer,
                            width_mm: orig.width_mm,
                            start: p2,
                            end: b,
                            provenance: orig.provenance,
                            locked: orig.locked,
                        });
                        did_split = true;
                        break;
                    }
                }
            }
            // Interior-pinch split: when a long trunk passes through a narrow gap in the middle,
            // subdivide into ~1.0 mm probes and merge contiguous clean wide runs vs narrow runs!
            if !did_split && len >= 4.0 {
                let steps = ((len / 1.0).ceil() as usize).clamp(4, 48);
                let mut chunk_wide: Vec<bool> = Vec::with_capacity(steps);
                for s in 0..steps {
                    let p0 = a.lerp(b, s as f64 / steps as f64).round4();
                    let p1 = a.lerp(b, (s + 1) as f64 / steps as f64).round4();
                    chunk_wide.push(is_track_segment_clean(
                        board,
                        outline,
                        all_pads,
                        net_clr_map,
                        &job.net,
                        job.clearance_mm,
                        &seg_layer,
                        p0,
                        p1,
                        nom,
                    ));
                }
                if chunk_wide.iter().any(|&w| w) && chunk_wide.iter().any(|&w| !w) {
                    let orig = board.tracks[idx].clone();
                    let mut runs: Vec<(Point2D, Point2D, f64)> = Vec::new();
                    let mut s = 0usize;
                    while s < steps {
                        let is_w = chunk_wide[s];
                        let mut e = s + 1;
                        while e < steps && chunk_wide[e] == is_w {
                            e += 1;
                        }
                        let p0 = if s == 0 {
                            a
                        } else {
                            a.lerp(b, s as f64 / steps as f64).round4()
                        };
                        let p1 = if e == steps {
                            b
                        } else {
                            a.lerp(b, e as f64 / steps as f64).round4()
                        };
                        let w_run = if is_w
                            && is_track_segment_clean(
                                board,
                                outline,
                                all_pads,
                                net_clr_map,
                                &job.net,
                                job.clearance_mm,
                                &seg_layer,
                                p0,
                                p1,
                                nom,
                            ) {
                            round4(nom)
                        } else {
                            orig.width_mm
                        };
                        if let Some(last) = runs.last_mut() {
                            if (last.2 - w_run).abs() <= 1e-4 {
                                last.1 = p1;
                                s = e;
                                continue;
                            }
                        }
                        runs.push((p0, p1, w_run));
                        s = e;
                    }
                    if runs.len() >= 2 && runs.iter().any(|r| r.2 >= nom - 1e-4) {
                        board.tracks[idx].start = runs[0].0;
                        board.tracks[idx].end = runs[0].1;
                        board.tracks[idx].width_mm = runs[0].2;
                        for (ri, &(p0, p1, w_run)) in runs.iter().enumerate().skip(1) {
                            split_new.push(TrackSegment {
                                id: deterministic_uuid(&[
                                    "auto_widen_pinch",
                                    &orig.id,
                                    &ri.to_string(),
                                    &format!("{:.4},{:.4}->{:.4},{:.4}", p0.u, p0.v, p1.u, p1.v),
                                ]),
                                net: orig.net.clone(),
                                layer: orig.layer.clone(),
                                width_mm: w_run,
                                start: p0,
                                end: p1,
                                provenance: orig.provenance.clone(),
                                locked: orig.locked,
                            });
                        }
                    }
                }
            }
        }
        board.tracks.extend(split_new);

        for idx in 0..board.tracks.len() {
            if board.tracks[idx].net != job.net
                || board.tracks[idx].locked
                || !board.tracks[idx].provenance.is_auto()
                || board.tracks[idx].width_mm >= nom - 1e-4
                || board.tracks[idx].length_mm() < 0.35
            {
                continue;
            }
            let seg_layer = board.tracks[idx].layer.clone();
            let a = board.tracks[idx].start;
            let b = board.tracks[idx].end;

            for &cand_w in &candidates {
                if cand_w <= board.tracks[idx].width_mm + 1e-4 {
                    continue;
                }
                if is_track_segment_clean(
                    board,
                    outline,
                    all_pads,
                    net_clr_map,
                    &job.net,
                    job.clearance_mm,
                    &seg_layer,
                    a,
                    b,
                    cand_w,
                ) {
                    board.tracks[idx].width_mm = round4(cand_w);
                    break;
                }
            }
        }
    }
}
