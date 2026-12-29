use super::astar::SubPath;
use super::RouteJob;
use crate::geom_util::{
    circle_hits_keepout, dist_point_to_pad, keepout_forbids_track, keepout_forbids_via,
    CachedOutline,
};
use kinection_model::geom::point_to_segment_distance;
use kinection_model::{BoardState, PadKind, Point2D, Rect2D, RoutingCorridor, WorldPad};
use std::collections::{BTreeSet, HashMap};

#[derive(Debug, Clone)]
pub(super) struct GridSpec {
    pub(super) u0: f64,
    pub(super) v0: f64,
    pub(super) res: f64,
    pub(super) gw: usize,
    pub(super) gh: usize,
    pub(super) layers: Vec<String>,
}

impl GridSpec {
    pub(super) fn from_board(board: &BoardState, res: f64) -> Self {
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
    pub(super) fn to_grid(&self, pt: Point2D) -> (i32, i32) {
        let ix = ((pt.u - self.u0) / self.res).round() as i32;
        let iy = ((pt.v - self.v0) / self.res).round() as i32;
        (ix, iy)
    }

    #[inline]
    pub(super) fn grid_to_point(&self, ix: usize, iy: usize) -> Point2D {
        Point2D::new(
            self.u0 + (ix as f64) * self.res,
            self.v0 + (iy as f64) * self.res,
        )
    }

    #[inline]
    pub(super) fn window_for_bbox(
        &self,
        rect: Rect2D,
        margin: f64,
    ) -> (usize, usize, usize, usize) {
        let r = rect.expand(margin);
        let x0 = (((r.u0 - self.u0) / self.res).floor() as isize).clamp(0, self.gw as isize - 1)
            as usize;
        let y0 = (((r.v0 - self.v0) / self.res).floor() as isize).clamp(0, self.gh as isize - 1)
            as usize;
        let x1 =
            (((r.u1 - self.u0) / self.res).ceil() as isize + 1).clamp(1, self.gw as isize) as usize;
        let y1 =
            (((r.v1 - self.v0) / self.res).ceil() as isize + 1).clamp(1, self.gh as isize) as usize;
        (x0, y0, x1.max(x0 + 1), y1.max(y0 + 1))
    }
}

pub(super) struct ObstacleBucket {
    pub(super) track_owner: Vec<i32>, // [L * gh * gw]
    pub(super) via_owner: Vec<i32>,   // [gh * gw]
    width_mm: f64,
    clearance_mm: f64,
    via_diam_mm: f64,
    via_drill_mm: f64,
}

impl ObstacleBucket {
    /// Incrementally stamp newly committed tracks and vias into an existing bucket without
    /// rebuilding the outline, keepouts, pads, or previously stamped copper.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn stamp_tracks_and_vias(
        &mut self,
        board: &BoardState,
        grid: &GridSpec,
        net_clr_map: &HashMap<String, f64>,
        net_id_map: &HashMap<String, i32>,
        tracks: &[kinection_model::TrackSegment],
        vias: &[kinection_model::Via],
    ) {
        let plane = grid.gw * grid.gh;
        let diag_margin = (grid.res * 0.14).min(0.015);
        let half_w = self.width_mm * 0.5;
        let via_r = self.via_diam_mm * 0.5;
        let via_drill_r = self.via_drill_mm * 0.5;

        let stamp = |arr: &mut [i32], idx: usize, val: i32| {
            let cur = arr[idx];
            if cur == 0 {
                arr[idx] = val;
            } else if cur != val {
                arr[idx] = -1;
            }
        };

        for seg in tracks {
            let Some(li) = grid.layers.iter().position(|l| l == &seg.layer) else {
                continue;
            };
            let owner = net_id_map.get(&seg.net).copied().unwrap_or(-1);
            let seg_clr = net_clr_map
                .get(&seg.net)
                .copied()
                .unwrap_or(board.rules.min_clearance_mm);
            let req_clr = self.clearance_mm.max(seg_clr);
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
                        stamp(&mut self.track_owner, li * plane + p_idx, owner);
                    }
                    if d < via_rad {
                        stamp(&mut self.via_owner, p_idx, owner);
                    }
                }
            }
        }

        for via in vias {
            let owner = net_id_map.get(&via.net).copied().unwrap_or(-1);
            let v_clr = net_clr_map
                .get(&via.net)
                .copied()
                .unwrap_or(board.rules.min_clearance_mm);
            let req_clr = self.clearance_mm.max(v_clr);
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
                        stamp(&mut self.via_owner, p_idx, owner);
                    }
                    if d < track_rad {
                        for (li, lname) in grid.layers.iter().enumerate() {
                            if board.via_spans_layer(via, lname) {
                                stamp(&mut self.track_owner, li * plane + p_idx, owner);
                            }
                        }
                    }
                }
            }
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub(super) struct BucketKey {
    pub(super) width_um: u32,
    pub(super) clr_um: u32,
    pub(super) via_d_um: u32,
    pub(super) via_dr_um: u32,
}

/// Exit lane in front of a fine-pitch SMD pad (QFN/TSSOP rows at <= 0.65 mm pitch).
pub(super) struct PadMouthLane {
    pub(super) net_id: i32,
    pub(super) center: Point2D,
    /// Unit vector pointing outward along the pad axis (away from the package body).
    pub(super) axis: (f64, f64),
    /// Lane extent along `axis`, measured from the pad center.
    pub(super) along: (f64, f64),
    pub(super) half_width: f64,
    pub(super) layers: Vec<String>,
}

pub(super) const FINE_PITCH_ROW_MM: f64 = 0.65;
pub(super) const PAD_MOUTH_LENGTH_MM: f64 = 1.20;
pub(super) const FOREIGN_LANE_PENALTY: f32 = 18.0;
pub(super) const OWN_LANE_BIAS: f32 = 0.85;

/// Builds outward exit lanes for unrouted fine-pitch pads so that early nets neither drop vias
/// across a neighbour's pad mouth nor bend 45 degrees over the neighbour's exit, which permanently
/// sealed adjacent 0.40 mm pins.
pub(super) fn build_pad_mouth_lanes(
    board: &BoardState,
    all_pads: &[WorldPad],
    net_id_map: &HashMap<String, i32>,
) -> Vec<PadMouthLane> {
    // Only guard multi-pad nets that still need copper routed out of their fine-pitch pads.
    let mut needs_escape_nets: BTreeSet<&str> = BTreeSet::new();
    for net in &board.nets {
        if net.pads.len() >= 2 && !board.net_connectivity(&net.name).is_fully_routed() {
            needs_escape_nets.insert(net.name.as_str());
        }
    }

    let mut lanes = Vec::new();
    for pad in all_pads {
        if pad.kind != PadKind::Smd || pad.copper_layers.is_empty() {
            continue;
        }
        let Some(pad_net) = pad.net.as_deref() else {
            continue;
        };
        if !needs_escape_nets.contains(pad_net) {
            continue;
        }
        let pitch = all_pads
            .iter()
            .filter(|o| {
                o.component_path == pad.component_path
                    && o.pad_number != pad.pad_number
                    && o.kind == PadKind::Smd
                    && o.copper_layers
                        .iter()
                        .any(|l| pad.copper_layers.contains(l))
            })
            .map(|o| o.center.dist(pad.center))
            .filter(|d| *d > 1e-3)
            .fold(f64::INFINITY, f64::min);
        if !pitch.is_finite() || pitch > FINE_PITCH_ROW_MM + 1e-6 {
            continue;
        }
        let Some(comp) = board.find_component(&pad.component_path) else {
            continue;
        };
        let Some(pl) = comp.placement else {
            continue;
        };
        let rad = pad.angle_deg.to_radians();
        let (sn, cs) = rad.sin_cos();
        let (mut axis, half_len) = if pad.size_w >= pad.size_h {
            ((cs, sn), pad.size_w * 0.5)
        } else {
            ((-sn, cs), pad.size_h * 0.5)
        };
        let to_pad = (pad.center.u - pl.u, pad.center.v - pl.v);
        if to_pad.0 * axis.0 + to_pad.1 * axis.1 < 0.0 {
            axis = (-axis.0, -axis.1);
        }
        let Some(&net_id) = net_id_map.get(pad_net) else {
            continue;
        };
        lanes.push(PadMouthLane {
            net_id,
            center: pad.center,
            axis,
            along: (half_len, half_len + PAD_MOUTH_LENGTH_MM),
            half_width: pitch * 0.5,
            layers: pad.copper_layers.clone(),
        });
    }
    lanes
}

/// Applies pad-mouth lanes to one job's cost grid: no vias anywhere in a lane (collar) nor within
/// via-exclusion distance of an unrouted neighbour's lane when `expand_neighbor_via_collar` is set,
/// other nets pay a strong penalty to cross a lane, and the owning net is biased to exit straight.
#[allow(clippy::too_many_arguments)]
pub(super) fn apply_pad_mouth_lanes(
    grid: &GridSpec,
    lanes: &[PadMouthLane],
    net_id: i32,
    via_diam_mm: f64,
    width_mm: f64,
    clearance_mm: f64,
    expand_neighbor_via_collar: bool,
    base_cost: &mut [f32],
    via_allowed: &mut [bool],
) {
    if lanes.is_empty() {
        return;
    }
    let plane = grid.gw * grid.gh;
    let via_excl = via_diam_mm * 0.5 + width_mm * 0.5 + clearance_mm;
    for lane in lanes {
        let is_own = lane.net_id == net_id;
        let collar_pad = if !is_own && expand_neighbor_via_collar {
            via_excl
        } else {
            0.0
        };
        let (au, av) = lane.axis;
        let a0_ext = (lane.along.0 - collar_pad).max(0.0);
        let a1_ext = lane.along.1 + collar_pad;
        let hw_ext = lane.half_width + collar_pad;
        let corners = [
            (a0_ext, -hw_ext),
            (a1_ext, -hw_ext),
            (a1_ext, hw_ext),
            (a0_ext, hw_ext),
        ]
        .map(|(a, l)| {
            Point2D::new(
                lane.center.u + au * a - av * l,
                lane.center.v + av * a + au * l,
            )
        });
        let Some(bb) = Rect2D::from_points(&corners) else {
            continue;
        };
        let (x0, y0, x1, y1) = grid.window_for_bbox(bb, 0.0);
        let layer_idx: Vec<usize> = lane
            .layers
            .iter()
            .filter_map(|l| grid.layers.iter().position(|gl| gl == l))
            .collect();
        for iy in y0..y1 {
            for ix in x0..x1 {
                let pt = grid.grid_to_point(ix, iy);
                let du = pt.u - lane.center.u;
                let dv = pt.v - lane.center.v;
                let a = du * au + dv * av;
                let lat = (-du * av + dv * au).abs();
                if a < a0_ext || a > a1_ext || lat > hw_ext {
                    continue;
                }
                let p_idx = iy * grid.gw + ix;
                via_allowed[p_idx] = false;
                if a < lane.along.0 || a > lane.along.1 || lat > lane.half_width {
                    continue;
                }
                for &li in &layer_idx {
                    let g = li * plane + p_idx;
                    if base_cost[g] <= 0.0 {
                        continue;
                    }
                    if is_own {
                        base_cost[g] *= OWN_LANE_BIAS;
                    } else {
                        base_cost[g] *= FOREIGN_LANE_PENALTY;
                    }
                }
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
pub(super) fn precompute_job_costs(
    board: &BoardState,
    grid: &GridSpec,
    bucket: &ObstacleBucket,
    net_name: &str,
    net_id: i32,
    width_mm: f64,
    via_diam_mm: f64,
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
                        if (own == 0 || own != net_id)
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

    // Apply net-scoped keepouts (those with non-empty `allow_nets`) per job so allowed nets
    // stay free inside the guard region while unrelated nets remain blocked.
    let half_w = width_mm * 0.5;
    let via_r = via_diam_mm * 0.5;
    for kz in &board.keepouts {
        if kz.allow_nets.is_empty() || kz.allows_net(net_name) {
            continue;
        }
        let Some(kb) = Rect2D::from_points(&kz.polygon) else {
            continue;
        };
        let block_via = keepout_forbids_via(kz, &grid.layers, net_name);
        let max_r = half_w.max(via_r);
        let (x0, y0, x1, y1) = grid.window_for_bbox(kb, max_r + grid.res);
        for iy in y0..y1 {
            for ix in x0..x1 {
                let pt = grid.grid_to_point(ix, iy);
                let p_idx = iy * grid.gw + ix;
                if block_via && circle_hits_keepout(pt, via_r, &kz.polygon) {
                    via_allowed[p_idx] = false;
                }
                if circle_hits_keepout(pt, half_w, &kz.polygon) {
                    for (li, lname) in grid.layers.iter().enumerate() {
                        if keepout_forbids_track(kz, lname, net_name) {
                            base_cost[li * plane + p_idx] = -1.0;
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
    (
        base_cost,
        via_allowed,
        base_via_cost,
        min_pos.clamp(0.25, 1.0),
    )
}

#[allow(clippy::too_many_arguments)]
pub(super) fn build_obstacle_bucket(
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

    // Keep the diagonal chord sagitta guard tight (<= 0.015 mm on 0.10 mm grid) so parallel
    // 0.20 mm tracks + 0.15 mm clearance keep comfortable margin on 0.40 mm QFN pin pitches.
    let diag_margin = (grid.res * 0.14).min(0.015);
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

    // 1b. Global keepouts (net-allowlist keepouts are applied per job in `precompute_job_costs`)
    for kz in &board.keepouts {
        if !kz.allow_nets.is_empty() {
            continue;
        }
        let Some(kb) = Rect2D::from_points(&kz.polygon) else {
            continue;
        };
        let block_via = keepout_forbids_via(kz, &grid.layers, "");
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
                        if keepout_forbids_track(kz, lname, "") {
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

    let mut bucket = ObstacleBucket {
        track_owner,
        via_owner,
        width_mm,
        clearance_mm,
        via_diam_mm,
        via_drill_mm,
    };
    // 3. Preserved / Fixed Tracks & 4. Preserved / Fixed Vias
    bucket.stamp_tracks_and_vias(
        board,
        grid,
        net_clr_map,
        net_id_map,
        &board.tracks,
        &board.vias,
    );
    bucket
}

#[inline]
pub(super) fn probe_halo_at(
    grid: &GridSpec,
    halo_track_count: &[u16],
    g_cell: usize,
    extra_max_d: i32,
    extra_rad_sq: i32,
) -> u16 {
    if extra_max_d <= 0 {
        return halo_track_count[g_cell];
    }
    let plane = grid.gw * grid.gh;
    let l = g_cell / plane;
    let p_idx = g_cell % plane;
    let iy = (p_idx / grid.gw) as i32;
    let ix = (p_idx % grid.gw) as i32;
    let mut best = halo_track_count[g_cell];
    for dy in -extra_max_d..=extra_max_d {
        let ny = iy + dy;
        if ny < 0 || ny >= grid.gh as i32 {
            continue;
        }
        for dx in -extra_max_d..=extra_max_d {
            if dx * dx + dy * dy > extra_rad_sq {
                continue;
            }
            let nx = ix + dx;
            if nx >= 0 && nx < grid.gw as i32 {
                let c = halo_track_count[l * plane + (ny as usize) * grid.gw + (nx as usize)];
                if c > best {
                    best = c;
                }
            }
        }
    }
    best
}

pub(super) fn compute_stamped_cells(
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
        if !sp.nodes.is_empty() {
            let start_l = sp.nodes[0].0;
            let first_gp = grid.grid_to_point(sp.nodes[0].1, sp.nodes[0].2);
            if let Some((esc_pt, esc_w)) = sp.start_escape {
                stamp_escape_segment_halo(
                    grid,
                    start_l,
                    sp.start_anchor,
                    esc_pt,
                    first_gp,
                    esc_w,
                    job.clearance_mm,
                    &mut center_track,
                    &mut halo_track,
                );
            }
            let &(end_l, eix, eiy) = sp.nodes.last().unwrap();
            let last_gp = grid.grid_to_point(eix, eiy);
            if let Some((esc_pt, esc_w)) = sp.end_escape {
                stamp_escape_segment_halo(
                    grid,
                    end_l,
                    last_gp,
                    esc_pt,
                    sp.end_anchor,
                    esc_w,
                    job.clearance_mm,
                    &mut center_track,
                    &mut halo_track,
                );
            }
        }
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

#[allow(clippy::too_many_arguments)]
pub(super) fn stamp_escape_segment_halo(
    grid: &GridSpec,
    layer: usize,
    p0: Point2D,
    p1: Point2D,
    p2: Point2D,
    esc_w: f64,
    clr_mm: f64,
    center_track: &mut Vec<usize>,
    halo_track: &mut Vec<usize>,
) {
    let plane = grid.gw * grid.gh;
    let halo_mm = esc_w + clr_mm - 1e-4;
    let hf = halo_mm / grid.res;
    let max_d = hf.floor() as i32;
    let rad_sq = (hf * hf).floor() as i32;

    for (a, b) in [(p0, p1), (p1, p2)] {
        let len = a.dist(b);
        let steps = ((len / (grid.res * 0.5)).ceil() as usize).max(1);
        for k in 0..=steps {
            let pt = a.lerp(b, (k as f64) / (steps as f64));
            let (gx, gy) = grid.to_grid(pt);
            if gx >= 0 && (gx as usize) < grid.gw && gy >= 0 && (gy as usize) < grid.gh {
                center_track.push(layer * plane + (gy as usize) * grid.gw + (gx as usize));
            }
            for dy in -max_d..=max_d {
                let ny = gy + dy;
                if ny < 0 || ny >= grid.gh as i32 {
                    continue;
                }
                for dx in -max_d..=max_d {
                    if dx * dx + dy * dy > rad_sq {
                        continue;
                    }
                    let nx = gx + dx;
                    if nx >= 0 && nx < grid.gw as i32 {
                        halo_track.push(layer * plane + (ny as usize) * grid.gw + (nx as usize));
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use kinection_model::{Contour, DesignRules, LayerStackup, Provenance, TrackSegment, Via};

    #[test]
    fn test_incremental_stamp_matches_full_bucket_rebuild() {
        let mut board = BoardState::new(
            "inc_bucket",
            LayerStackup::two_layer(1.6),
            DesignRules::jlcpcb_2layer(),
        );
        board.outline.outer = Contour::rect(0.0, 0.0, 12.0, 10.0);
        let grid = GridSpec::from_board(&board, 0.25);
        let outline = CachedOutline::from_board_outline(&board.outline);
        let all_pads = board.world_pads();
        let net_clr_map = HashMap::new();
        let mut net_id_map = HashMap::new();
        net_id_map.insert("N1".to_string(), 1);
        net_id_map.insert("N2".to_string(), 2);

        let mut inc = build_obstacle_bucket(
            &board,
            &grid,
            &outline,
            &all_pads,
            &net_clr_map,
            &net_id_map,
            0.20,
            0.15,
            0.45,
            0.25,
        );
        let segs = vec![
            TrackSegment {
                id: "s1".into(),
                net: "N1".into(),
                layer: "F.Cu".into(),
                width_mm: 0.20,
                start: Point2D::new(2.0, 3.0),
                end: Point2D::new(8.0, 3.0),
                provenance: Provenance::Manual,
                locked: false,
            },
            TrackSegment {
                id: "s2".into(),
                net: "N2".into(),
                layer: "B.Cu".into(),
                width_mm: 0.25,
                start: Point2D::new(4.0, 2.0),
                end: Point2D::new(4.0, 7.0),
                provenance: Provenance::Manual,
                locked: false,
            },
        ];
        let vias = vec![Via {
            id: "v1".into(),
            net: "N1".into(),
            at: Point2D::new(8.0, 3.0),
            diameter_mm: 0.45,
            drill_mm: 0.25,
            layers: ("F.Cu".into(), "B.Cu".into()),
            provenance: Provenance::Manual,
            locked: false,
        }];
        board.tracks.extend(segs.clone());
        board.vias.extend(vias.clone());
        inc.stamp_tracks_and_vias(&board, &grid, &net_clr_map, &net_id_map, &segs, &vias);

        let rebuilt = build_obstacle_bucket(
            &board,
            &grid,
            &outline,
            &all_pads,
            &net_clr_map,
            &net_id_map,
            0.20,
            0.15,
            0.45,
            0.25,
        );
        assert_eq!(inc.track_owner, rebuilt.track_owner);
        assert_eq!(inc.via_owner, rebuilt.via_owner);
    }
}
