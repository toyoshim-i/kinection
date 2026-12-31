use crate::geom_util::{
    circle_hits_keepout, dist_point_to_pad, dist_segment_to_pad, keepout_forbids_track,
    keepout_forbids_via, segment_hits_keepout, CachedOutline,
};
use kinection_model::cdt::{CdtBuilder, CdtMesh};
use kinection_model::geom::{
    point_in_polygon, point_to_segment_distance, segment_to_segment_distance, segments_intersect,
};
use kinection_model::spatial::FlatBvh;
use kinection_model::{
    BoardState, NetRole, PadKind, Point2D, Rect2D, RoutingCorridor, TrackSegment, Via,
    WorldFootprintCopper, WorldMaskOpening, WorldPad,
};
use std::cmp::Ordering;
use std::collections::{BTreeSet, BinaryHeap, HashMap, VecDeque};

pub(super) const FINE_PITCH_ROW_MM: f64 = 0.65;
pub(super) const PAD_MOUTH_LENGTH_MM: f64 = 1.25;
pub(super) const PAD_TRACK_MOUTH_MM: f64 = 0.22;
pub(super) const PAD_SHADOW_LENGTH_MM: f64 = 2.95;
pub(super) const FOREIGN_LANE_COST_MULT: f32 = 16.0;

/// Reserved outward exit lane in front of an unrouted fine-pitch SMD pad (`<= 0.65 mm` pitch).
#[derive(Debug, Clone)]
pub(super) struct PadMouthLane {
    pub(super) net_id: i32,
    pub(super) center: Point2D,
    pub(super) axis: (f64, f64),
    pub(super) along: (f64, f64),
    pub(super) half_width: f64,
    pub(super) layer_mask: u8,
    pub(super) ideal_via_pt: Option<Point2D>,
}

impl PadMouthLane {
    #[inline]
    pub(super) fn blocks_via_at(
        &self,
        pt: Point2D,
        net_id: i32,
        reserve_neighbor_fanout: bool,
    ) -> bool {
        let du = pt.u - self.center.u;
        let dv = pt.v - self.center.v;
        let a = du * self.axis.0 + dv * self.axis.1;
        let lat = (-du * self.axis.1 + dv * self.axis.0).abs();
        let lat_pad = if self.net_id == net_id { 0.0 } else { 0.02 };
        if a >= self.along.0 && a <= self.along.1 && lat <= self.half_width + lat_pad {
            return true;
        }
        if reserve_neighbor_fanout && self.net_id != net_id {
            if let Some(iv) = self.ideal_via_pt {
                if pt.dist_sq(iv) < 0.72 * 0.72 {
                    return true;
                }
                let exit_pt = Point2D::new(
                    self.center.u + self.axis.0 * (self.along.0 + PAD_TRACK_MOUTH_MM),
                    self.center.v + self.axis.1 * (self.along.0 + PAD_TRACK_MOUTH_MM),
                );
                if point_to_segment_distance(pt, exit_pt, iv) < 0.52 {
                    return true;
                }
            }
        }
        false
    }

    #[inline]
    pub(super) fn contains_point_on_layer(&self, pt: Point2D, layer_idx: usize) -> bool {
        if (self.layer_mask & (1u8 << layer_idx)) == 0 {
            return false;
        }
        let du = pt.u - self.center.u;
        let dv = pt.v - self.center.v;
        let a = du * self.axis.0 + dv * self.axis.1;
        let lat = (-du * self.axis.1 + dv * self.axis.0).abs();
        a >= self.along.0
            && a <= self.along.0 + PAD_SHADOW_LENGTH_MM
            && lat < self.half_width - 1e-4
    }

    pub(super) fn segment_crosses_lane_with_width(
        &self,
        a: Point2D,
        b: Point2D,
        layer_idx: usize,
        track_width_mm: f64,
    ) -> bool {
        if (self.layer_mask & (1u8 << layer_idx)) == 0 {
            return false;
        }
        let p0 = Point2D::new(
            self.center.u + self.axis.0 * self.along.0,
            self.center.v + self.axis.1 * self.along.0,
        );
        let t_end = (self.along.0 + PAD_TRACK_MOUTH_MM).min(self.along.1);
        let p1 = Point2D::new(
            self.center.u + self.axis.0 * t_end,
            self.center.v + self.axis.1 * t_end,
        );
        let extra = (track_width_mm * 0.5 - 0.10).max(0.0);
        segment_to_segment_distance(a, b, p0, p1) < self.half_width + extra - 1e-4
    }

    pub(super) fn segment_crosses_shadow_with_width(
        &self,
        a: Point2D,
        b: Point2D,
        layer_idx: usize,
        track_width_mm: f64,
    ) -> bool {
        if (self.layer_mask & (1u8 << layer_idx)) == 0 {
            return false;
        }
        let p0 = Point2D::new(
            self.center.u + self.axis.0 * self.along.0,
            self.center.v + self.axis.1 * self.along.0,
        );
        let p1 = self.ideal_via_pt.unwrap_or_else(|| {
            let s1 = self.along.0 + PAD_SHADOW_LENGTH_MM;
            Point2D::new(
                self.center.u + self.axis.0 * s1,
                self.center.v + self.axis.1 * s1,
            )
        });
        let extra = (track_width_mm * 0.5 - 0.10).max(0.0);
        segment_to_segment_distance(a, b, p0, p1) < self.half_width + extra - 1e-4
    }
}

pub(super) fn build_pad_mouth_lanes(
    board: &BoardState,
    all_pads: &[WorldPad],
    net_id_map: &HashMap<String, i32>,
) -> Vec<PadMouthLane> {
    let mut needs_escape_nets: BTreeSet<&str> = BTreeSet::new();
    for net in &board.nets {
        if net.pads.len() >= 2 && !board.net_connectivity(&net.name).is_fully_routed() {
            needs_escape_nets.insert(net.name.as_str());
        }
    }

    // Compute natural two-column staggered fanout via slots across each fine-pitch SMD row
    // (including already-routed pins in the row so slot parities and lateral fanout stay invariant
    // across sequential pin-by-pin routing calls!).
    let mut row_groups: HashMap<(String, i64, i64, i64), Vec<Point2D>> = HashMap::new();
    for pad in all_pads {
        if pad.kind != PadKind::Smd || pad.copper_layers.is_empty() {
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
        let mut axis = if pad.size_w >= pad.size_h {
            (cs, sn)
        } else {
            (-sn, cs)
        };
        let to_pad = (pad.center.u - pl.u, pad.center.v - pl.v);
        if to_pad.0 * axis.0 + to_pad.1 * axis.1 < 0.0 {
            axis = (-axis.0, -axis.1);
        }
        let along_coord = ((pad.center.u * axis.0 + pad.center.v * axis.1) * 10.0).round() as i64;
        let row_key = (
            pad.component_path.clone(),
            (axis.0 * 100.0).round() as i64,
            (axis.1 * 100.0).round() as i64,
            along_coord,
        );
        row_groups.entry(row_key).or_default().push(pad.center);
    }

    let min_fan_pitch = board.rules.min_via_diameter_mm * 0.5
        + board.rules.min_track_width_mm.max(0.20) * 0.5
        + board.rules.min_clearance_mm
        + 0.05;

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
        let mut layer_mask = 0u8;
        for (li, lname) in board.stackup.copper_layers.iter().enumerate().take(8) {
            if pad.copper_layers.contains(lname) {
                layer_mask |= 1u8 << li;
            }
        }
        let along_coord = ((pad.center.u * axis.0 + pad.center.v * axis.1) * 10.0).round() as i64;
        let row_key = (
            pad.component_path.clone(),
            (axis.0 * 100.0).round() as i64,
            (axis.1 * 100.0).round() as i64,
            along_coord,
        );
        let ideal_via_pt = row_groups.get(&row_key).and_then(|pts| {
            if pts.len() < 2 {
                return None;
            }
            let perp = (-axis.1, axis.0);
            let mut sorted: Vec<(f64, Point2D)> = pts
                .iter()
                .map(|&p| (p.u * perp.0 + p.v * perp.1, p))
                .collect();
            sorted.sort_by(|a, b| a.0.total_cmp(&b.0));
            let s_min = sorted.first().unwrap().0;
            let s_max = sorted.last().unwrap().0;
            let s_mid = 0.5 * (s_min + s_max);
            let rank = sorted
                .iter()
                .position(|(_, p)| p.dist_sq(pad.center) < 1e-4)?;
            let my_s = sorted[rank].0 - s_mid;
            let fan_ratio = (min_fan_pitch / pitch).max(1.0);
            let s_fan = my_s * fan_ratio;
            let d_col = half_len + PAD_MOUTH_LENGTH_MM + 0.08 + ((rank % 2) as f64) * 0.84;
            let base_along = pad.center.u * axis.0 + pad.center.v * axis.1;
            Some(
                Point2D::new(
                    axis.0 * (base_along + d_col) + perp.0 * (s_mid + s_fan),
                    axis.1 * (base_along + d_col) + perp.1 * (s_mid + s_fan),
                )
                .round4(),
            )
        });

        lanes.push(PadMouthLane {
            net_id,
            center: pad.center,
            axis,
            along: (half_len, half_len + PAD_MOUTH_LENGTH_MM),
            half_width: pitch * 0.5,
            layer_mask,
            ideal_via_pt,
        });
    }
    lanes
}

/// Candidate continuous 3D via location connecting multiple copper layers.
#[derive(Debug, Clone)]
pub(super) struct ViaSite {
    pub(super) pt: Point2D,
    /// Triangle index on each copper layer containing `pt` (`None` if outside mesh on that layer).
    pub(super) layer_tri: Vec<Option<usize>>,
}

#[derive(Debug, Clone)]
pub(super) struct PortalObstacleEnd {
    pub(super) owner_net_id: i32,
    pub(super) half_size_mm: f64,
    pub(super) clearance_mm: f64,
    pub(super) is_outline: bool,
    pub(super) pad_half_dims: Option<(f64, f64, f64)>,
}

impl PortalObstacleEnd {
    #[inline]
    pub(super) fn directional_inset_mm(&self, dir_u: f64, dir_v: f64) -> f64 {
        if self.is_outline {
            self.clearance_mm
        } else if let Some((hw, hh, ang_deg)) = self.pad_half_dims {
            let rad = ang_deg.to_radians();
            let (s, c) = rad.sin_cos();
            let pu = (c * dir_u + s * dir_v).abs();
            let pv = (-s * dir_u + c * dir_v).abs();
            hw * pu + hh * pv
        } else {
            self.half_size_mm
        }
    }
}

#[derive(Debug, Clone)]
pub(super) struct LayerCdtGraph {
    pub(super) layer_name: String,
    pub(super) mesh: CdtMesh,
    pub(super) tri_inside_outline: Vec<bool>,
    pub(super) tri_keepouts: Vec<Vec<usize>>,
    /// Indices into `BoardPortalGraph::fp_copper` covering this triangle's centroid.
    pub(super) tri_fp_copper: Vec<Vec<usize>>,
    /// Indices into `BoardPortalGraph::mask_openings` covering this triangle's centroid.
    pub(super) tri_mask_openings: Vec<Vec<usize>>,
    /// Owner pad net_id if `tri.centroid` sits directly inside a pad on this layer (`0` otherwise).
    pub(super) tri_pad_owner: Vec<i32>,
    /// Endpoint obstacle metadata `(end_v0, end_v1)` for each CDT portal.
    pub(super) portal_ends: Vec<(Option<PortalObstacleEnd>, Option<PortalObstacleEnd>)>,
    /// Unobstructed edge-to-edge span across each portal after subtracting fixed obstacles/tracks.
    pub(super) portal_free_span_mm: Vec<f64>,
    /// Indices into `BoardPortalGraph::via_sites` located inside or on the boundary of each triangle.
    pub(super) tri_via_sites: Vec<Vec<usize>>,
}

/// Soft return-plane preservation region on `B.Cu` (2-layer boards with a Pour net, #33).
#[derive(Debug, Clone)]
pub(super) struct ReturnPlaneZone {
    pub(super) rect: Rect2D,
    pub(super) bcu_mult: f32,
}

/// Soft-protected narrow gap between pads of a diffpair series component or between
/// coupled diffpair tracks, discouraging foreign signal intrusion (#33).
#[derive(Debug, Clone)]
pub(super) struct ProtectedGapZone {
    pub(super) layer_idx: usize,
    pub(super) rect: Rect2D,
    pub(super) allowed_net_ids: BTreeSet<i32>,
}

#[derive(Debug, Clone)]
pub(super) struct BoardPortalGraph {
    pub(super) layers: Vec<LayerCdtGraph>,
    pub(super) via_sites: Vec<ViaSite>,
    pub(super) mouth_lanes: Vec<PadMouthLane>,
    pub(super) fp_copper: Vec<WorldFootprintCopper>,
    pub(super) mask_openings: Vec<WorldMaskOpening>,
    pub(super) has_two_layer_pour: bool,
    pub(super) return_plane_zones: Vec<ReturnPlaneZone>,
    pub(super) protected_gap_zones: Vec<ProtectedGapZone>,
    pub(super) bounds: Rect2D,
    /// Spatial indices built once per pass for O(log N) obstacle queries in `build_job_topo_mask` (#34).
    pub(super) pad_bvh: FlatBvh,
    pub(super) layer_pad_bvhs: Vec<FlatBvh>,
    pub(super) fixed_track_bvhs: Vec<FlatBvh>,
    pub(super) fixed_track_all_bvh: FlatBvh,
    pub(super) fixed_via_bvh: FlatBvh,
    pub(super) keepout_bvh: FlatBvh,
    pub(super) max_net_clearance_mm: f64,
}

#[derive(Debug, Clone)]
pub(super) struct PlanarTopoRun {
    pub(super) layer: usize,
    pub(super) start_anchor: Point2D,
    pub(super) start_launch: Point2D,
    pub(super) start_escape_width: Option<f64>,
    /// True when this run starts from a synthetic topological Steiner T-tap on an earlier branch
    /// and must snap onto real embedded copper from earlier branches during embedding.
    pub(super) start_is_tap: bool,
    pub(super) end_anchor: Point2D,
    pub(super) end_launch: Point2D,
    pub(super) end_escape_width: Option<f64>,
    pub(super) tri_chain: Vec<usize>,
    pub(super) portal_chain: Vec<usize>,
}

#[derive(Debug, Clone, Default)]
pub(super) struct TopoBranch {
    pub(super) runs: Vec<PlanarTopoRun>,
    pub(super) vias: Vec<(Option<usize>, Point2D)>,
}

/// Shared portal & via congestion state for Topological PathFinder negotiation.
#[derive(Debug, Clone)]
pub(super) struct PortalCongestion {
    /// `[layer][portal_idx] -> Vec<(job_idx, required_pitch_mm, flow_pos_along_portal)>`
    pub(super) portal_occ: Vec<Vec<Vec<(usize, f32, f32)>>>,
    pub(super) portal_demand_mm: Vec<Vec<f32>>,
    pub(super) portal_history: Vec<Vec<f32>>,
    pub(super) via_occ: Vec<u16>,
    pub(super) via_history: Vec<f32>,
}

/// Exact parameter `t in [0.0, 1.0]` along portal `p0 -> p1` where the line through `a -> b` crosses it.
#[inline]
pub(super) fn chord_portal_crossing_t(a: Point2D, b: Point2D, p0: Point2D, p1: Point2D) -> f64 {
    let dcu = b.u - a.u;
    let dcv = b.v - a.v;
    let dpu = p1.u - p0.u;
    let dpv = p1.v - p0.v;
    let denom = dpu * dcv - dpv * dcu;
    if denom.abs() > 1e-8 {
        let du = a.u - p0.u;
        let dv = a.v - p0.v;
        ((du * dcv - dv * dcu) / denom).clamp(0.0, 1.0)
    } else {
        a.lerp(b, 0.5).project_onto_segment(p0, p1).1
    }
}

/// Local portal crossing parameter along `portal.v0 -> portal.v1`.
/// When the corridor flows forward relative to `start_launch -> end_launch` (non-U-turn), uses the
/// exact global chord crossing with smooth monotonic tails outside `[0, 1]` so parallel buses keep
/// strict continuous River-Routing order even when wrapping around a shared obstacle vertex.
/// Only switches to local corridor tangent `(prev_pt -> next_pt)` on genuine U-turns where the
/// local flow opposes the global chord.
pub(super) fn local_portal_crossing_t(
    lg: &LayerCdtGraph,
    run: &PlanarTopoRun,
    step_k: usize,
) -> f64 {
    let p_idx = run.portal_chain[step_k];
    let portal = &lg.mesh.portals[p_idx];
    let p0 = lg.mesh.vertices[portal.v0].pt;
    let p1 = lg.mesh.vertices[portal.v1].pt;

    let prev_pt = if step_k == 0 {
        run.start_launch
    } else {
        lg.mesh.portals[run.portal_chain[step_k - 1]].midpoint
    };
    let next_pt = if step_k + 1 >= run.portal_chain.len() {
        run.end_launch
    } else {
        lg.mesh.portals[run.portal_chain[step_k + 1]].midpoint
    };

    let dcu = run.end_launch.u - run.start_launch.u;
    let dcv = run.end_launch.v - run.start_launch.v;
    let ldu = next_pt.u - prev_pt.u;
    let ldv = next_pt.v - prev_pt.v;
    let dpu = p1.u - p0.u;
    let dpv = p1.v - p0.v;

    // Genuine U-turn: local corridor direction opposes global chord direction
    let is_uturn = dcu * ldu + dcv * ldv < -1e-6;
    if !is_uturn {
        let denom = dpu * dcv - dpv * dcu;
        if denom.abs() > 1e-8 {
            let du = run.start_launch.u - p0.u;
            let dv = run.start_launch.v - p0.v;
            let t_raw = (du * dcv - dv * dcu) / denom;
            if t_raw < 0.0 {
                // Continuous monotonic compression into (-0.02, 0.0)
                return 0.02 * (t_raw / (1.0 - t_raw));
            } else if t_raw > 1.0 {
                // Continuous monotonic compression into (1.0, 1.02)
                let ex = t_raw - 1.0;
                return 1.0 + 0.02 * (ex / (1.0 + ex));
            } else {
                return t_raw;
            }
        }
        return run
            .start_launch
            .lerp(run.end_launch, 0.5)
            .project_onto_segment(p0, p1)
            .1;
    }

    // U-turn fallback: local corridor crossing biased gently by net midpoint projection
    let base_t = chord_portal_crossing_t(prev_pt, next_pt, p0, p1);
    let plen = p0.dist(p1).max(1e-6);
    let pu = dpu / plen;
    let pv = dpv / plen;
    let net_mid = run.start_launch.lerp(run.end_launch, 0.5);
    let rel_u = net_mid.u - portal.midpoint.u;
    let rel_v = net_mid.v - portal.midpoint.v;
    let bias = ((rel_u * pu + rel_v * pv) / (plen.max(2.0) * 10.0)).clamp(-0.08, 0.08);
    (base_t + bias).clamp(0.02, 0.98)
}

impl PortalCongestion {
    pub(super) fn new(pgraph: &BoardPortalGraph) -> Self {
        let mut portal_occ = Vec::with_capacity(pgraph.layers.len());
        let mut portal_demand_mm = Vec::with_capacity(pgraph.layers.len());
        let mut portal_history = Vec::with_capacity(pgraph.layers.len());
        for lg in &pgraph.layers {
            let pc = lg.mesh.portals.len();
            portal_occ.push(vec![Vec::new(); pc]);
            portal_demand_mm.push(vec![0.0; pc]);
            portal_history.push(vec![0.0; pc]);
        }
        let vc = pgraph.via_sites.len();
        Self {
            portal_occ,
            portal_demand_mm,
            portal_history,
            via_occ: vec![0; vc],
            via_history: vec![0.0; vc],
        }
    }

    pub(super) fn stamp_branches(
        &mut self,
        pgraph: &BoardPortalGraph,
        job_idx: usize,
        pitch_mm: f32,
        branches: &[TopoBranch],
    ) {
        for br in branches {
            for run in &br.runs {
                let lg = &pgraph.layers[run.layer];
                for (step_k, &p_idx) in run.portal_chain.iter().enumerate() {
                    let t = local_portal_crossing_t(lg, run, step_k);
                    let occ = &mut self.portal_occ[run.layer][p_idx];
                    if !occ.iter().any(|o| o.0 == job_idx) {
                        occ.push((job_idx, pitch_mm, t as f32));
                        self.portal_demand_mm[run.layer][p_idx] += pitch_mm;
                    }
                }
            }
            for &(vs_opt, _) in &br.vias {
                if let Some(vs) = vs_opt {
                    self.via_occ[vs] = self.via_occ[vs].saturating_add(1);
                }
            }
        }
    }

    pub(super) fn unstamp_branches(&mut self, job_idx: usize, branches: &[TopoBranch]) {
        for br in branches {
            for run in &br.runs {
                for &p_idx in &run.portal_chain {
                    let occ = &mut self.portal_occ[run.layer][p_idx];
                    if let Some(pos) = occ.iter().position(|o| o.0 == job_idx) {
                        let removed = occ.remove(pos);
                        self.portal_demand_mm[run.layer][p_idx] =
                            (self.portal_demand_mm[run.layer][p_idx] - removed.1).max(0.0);
                    }
                }
            }
            for &(vs_opt, _) in &br.vias {
                if let Some(vs) = vs_opt {
                    self.via_occ[vs] = self.via_occ[vs].saturating_sub(1);
                }
            }
        }
    }

    pub(super) fn bump_conflict_point(
        &mut self,
        pgraph: &BoardPortalGraph,
        layer_idx: usize,
        pt: Point2D,
        amount: f32,
    ) {
        let Some(lg) = pgraph.layers.get(layer_idx) else {
            return;
        };
        if let Some(ti) = lg.mesh.locate_triangle(pt) {
            for &p_idx in &lg.mesh.triangles[ti].portals {
                self.portal_history[layer_idx][p_idx] += amount;
            }
        }
    }
}

pub(super) fn build_board_portal_graph(
    board: &BoardState,
    outline: &CachedOutline,
    all_pads: &[WorldPad],
    net_clr_map: &HashMap<String, f64>,
    net_id_map: &HashMap<String, i32>,
) -> BoardPortalGraph {
    let mouth_lanes = build_pad_mouth_lanes(board, all_pads, net_id_map);

    let mut bbox: Option<Rect2D> = outline.outer_bbox;
    for pad in all_pads {
        let pb = pad.bbox();
        bbox = Some(bbox.map_or(pb, |b| b.union(pb)));
    }
    for seg in &board.tracks {
        let sb = Rect2D::new(seg.start.u, seg.start.v, seg.end.u, seg.end.v);
        bbox = Some(bbox.map_or(sb, |b| b.union(sb)));
    }
    let bounds = bbox
        .unwrap_or_else(|| Rect2D::new(0.0, 0.0, 50.0, 50.0))
        .expand(4.0);

    // Pre-collect obstacle info table indexed by `tag >= 1` per layer
    let mut layer_graphs: Vec<LayerCdtGraph> =
        Vec::with_capacity(board.stackup.copper_layers.len());
    let mut candidate_via_pts: Vec<Point2D> = Vec::new();
    // High-priority pre-staggered fine-pitch row fanout via slots first so deduplication preserves them!
    for lane in &mouth_lanes {
        if let Some(iv) = lane.ideal_via_pt {
            candidate_via_pts.push(iv);
            candidate_via_pts
                .push(Point2D::new(iv.u + lane.axis.0 * 0.84, iv.v + lane.axis.1 * 0.84).round4());
        }
    }
    for seg in &board.tracks {
        candidate_via_pts.push(seg.start.round4());
        candidate_via_pts.push(seg.end.round4());
        if seg.length_mm() >= 2.0 {
            candidate_via_pts.push(seg.start.lerp(seg.end, 0.5).round4());
        }
    }

    // Generate staggered escape via candidate points outside fine-pitch pad mouths!
    for lane in &mouth_lanes {
        let perp = (-lane.axis.1, lane.axis.0);
        for r_off in [0.08, 0.44, 0.84, 1.25, 1.70, 2.20, 2.75] {
            let d = lane.along.1 + r_off;
            for lat in [0.0, -0.36, 0.36, -0.80, 0.80, -1.45, 1.45] {
                candidate_via_pts.push(
                    Point2D::new(
                        lane.center.u + lane.axis.0 * d + perp.0 * lat,
                        lane.center.v + lane.axis.1 * d + perp.1 * lat,
                    )
                    .round4(),
                );
            }
        }
    }
    // Seed staggered candidate via lattice inside RoutingCorridor fanout & via boxes
    let add_rect_via_lattice = |rect: Rect2D, out: &mut Vec<Point2D>| {
        let inset = rect.expand(-0.35);
        if inset.width() <= 0.1 || inset.height() <= 0.1 {
            return;
        }
        let step = 0.76;
        let nx = ((inset.width() / step).ceil() as usize).clamp(1, 36);
        let ny = ((inset.height() / step).ceil() as usize).clamp(1, 36);
        for iy in 0..=ny {
            let v = inset.v0 + inset.height() * ((iy as f64) / (ny.max(1) as f64));
            let stagger = if iy % 2 == 1 {
                0.5 / (nx.max(1) as f64)
            } else {
                0.0
            };
            for ix in 0..=nx {
                let frac = ((ix as f64) / (nx.max(1) as f64) + stagger).min(1.0);
                let u = inset.u0 + inset.width() * frac;
                out.push(Point2D::new(u, v).round4());
            }
        }
    };
    for corr in board.corridors.values() {
        for vr in &corr.via_regions {
            add_rect_via_lattice(*vr, &mut candidate_via_pts);
        }
        for reg in &corr.regions {
            if reg.cost >= 0.0 && reg.rect.width() * reg.rect.height() <= 220.0 {
                add_rect_via_lattice(reg.rect, &mut candidate_via_pts);
            }
        }
    }
    // Seed candidate via transition points 1.25 mm outside layer-specific track keepout walls
    // so signals & twin-via differential pairs can hop cleanly onto another layer right before a barrier!
    for kz in &board.keepouts {
        if kz.forbid_tracks && !kz.forbid_vias && kz.polygon.len() >= 3 {
            let n = kz.polygon.len();
            for i in 0..n {
                let a = kz.polygon[i];
                let b = kz.polygon[(i + 1) % n];
                let len = a.dist(b);
                if len < 0.5 {
                    continue;
                }
                let nu = -(b.v - a.v) / len;
                let nv = (b.u - a.u) / len;
                let steps = ((len / 2.2).ceil() as usize).clamp(1, 24);
                for s in 0..=steps {
                    let base = a.lerp(b, (s as f64) / (steps as f64));
                    for sign in [-1.0, 1.0] {
                        let cand =
                            Point2D::new(base.u + sign * nu * 1.25, base.v + sign * nv * 1.25)
                                .round4();
                        if !point_in_polygon(cand, &kz.polygon) {
                            candidate_via_pts.push(cand);
                        }
                    }
                }
            }
        }
    }
    // Also add escape via candidates around non-fine-pitch SMD pads (especially when corridors force via jumps!)
    let d45 = std::f64::consts::FRAC_1_SQRT_2;
    for (pi, pad) in all_pads.iter().enumerate() {
        if pad.kind == PadKind::Smd {
            let r_base = pad.size_w.max(pad.size_h) * 0.5 + 0.55;
            // Stagger alternate pins of medium-pitch rows (<= 1.05 mm, e.g. 0.80 mm SOIC/connector buses)
            // into two clean columns so 8+ adjacent vias never collide along a single line!
            let stagger_mult = if (pi % 2) == 1 { 1.85 } else { 1.05 };
            for &(du, dv) in &[(1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)] {
                candidate_via_pts.push(
                    Point2D::new(
                        pad.center.u + du * r_base * stagger_mult,
                        pad.center.v + dv * r_base * stagger_mult,
                    )
                    .round4(),
                );
            }
            for &(du, dv) in &[
                (1.0, 0.0),
                (-1.0, 0.0),
                (0.0, 1.0),
                (0.0, -1.0),
                (d45, d45),
                (-d45, d45),
                (d45, -d45),
                (-d45, -d45),
            ] {
                for mult in [1.0, 1.75] {
                    candidate_via_pts.push(
                        Point2D::new(
                            pad.center.u + du * r_base * mult,
                            pad.center.v + dv * r_base * mult,
                        )
                        .round4(),
                    );
                }
            }
        }
    }

    let fp_copper = board.world_footprint_copper();
    let mask_openings = board.world_mask_openings();

    // Precompute 2-layer return-plane protection zones & diffpair/pad-gap guard zones (#33)
    let has_two_layer_pour = board.stackup.copper_layers.len() == 2
        && board.nets.iter().any(|n| n.role == NetRole::Pour);
    let dp_net_names: BTreeSet<&str> = board
        .rules
        .diffpairs
        .iter()
        .flat_map(|dp| [dp.pos_net.as_str(), dp.neg_net.as_str()])
        .collect();
    let max_len_nets: BTreeSet<String> = board
        .rules
        .max_lengths
        .iter()
        .flat_map(|ml| board.select_nets(&ml.nets))
        .collect();

    let mut return_plane_zones: Vec<ReturnPlaneZone> = Vec::new();
    if has_two_layer_pour {
        for comp in &board.components {
            if comp.placement.is_some() && comp.pads.len() >= 8 {
                if let Some(poly) = board.component_world_courtyard(comp) {
                    if let Some(r) = Rect2D::from_points(&poly) {
                        return_plane_zones.push(ReturnPlaneZone {
                            rect: r.expand(0.25),
                            bcu_mult: 3.8,
                        });
                    }
                }
            }
        }
        let fcu_name = board
            .stackup
            .copper_layers
            .first()
            .map(String::as_str)
            .unwrap_or("F.Cu");
        for seg in &board.tracks {
            if seg.layer != fcu_name {
                continue;
            }
            if dp_net_names.contains(seg.net.as_str()) {
                let r = Rect2D::new(seg.start.u, seg.start.v, seg.end.u, seg.end.v).expand(0.60);
                return_plane_zones.push(ReturnPlaneZone {
                    rect: r,
                    bcu_mult: 4.5,
                });
            } else if max_len_nets.contains(&seg.net) {
                let r = Rect2D::new(seg.start.u, seg.start.v, seg.end.u, seg.end.v).expand(0.45);
                return_plane_zones.push(ReturnPlaneZone {
                    rect: r,
                    bcu_mult: 3.5,
                });
            }
        }
    }

    let mut protected_gap_zones: Vec<ProtectedGapZone> = Vec::new();
    if !dp_net_names.is_empty() {
        // 1. Inter-pad gap of 2-pin SMD series components on any diffpair net (e.g. USB termination R8/R9)
        for comp in &board.components {
            if comp.placement.is_none() || comp.pads.len() != 2 {
                continue;
            }
            let touches_dp = comp
                .pads
                .iter()
                .any(|p| p.net.as_deref().is_some_and(|n| dp_net_names.contains(n)));
            if !touches_dp {
                continue;
            }
            let cpads: Vec<&WorldPad> = all_pads
                .iter()
                .filter(|p| p.component_path == comp.path && p.kind == PadKind::Smd)
                .collect();
            if cpads.len() == 2 {
                let (p0, p1) = (cpads[0], cpads[1]);
                for (li, lname) in board.stackup.copper_layers.iter().enumerate() {
                    if p0.copper_layers.contains(lname) && p1.copper_layers.contains(lname) {
                        let base = Rect2D::new(p0.center.u, p0.center.v, p1.center.u, p1.center.v);
                        let pad_margin = p0.size_w.min(p0.size_h).max(0.45) * 0.55;
                        let mut allowed = BTreeSet::new();
                        for p in [p0, p1] {
                            if let Some(n) = &p.net {
                                if let Some(&nid) = net_id_map.get(n) {
                                    allowed.insert(nid);
                                }
                            }
                        }
                        protected_gap_zones.push(ProtectedGapZone {
                            layer_idx: li,
                            rect: base.expand(pad_margin),
                            allowed_net_ids: allowed,
                        });
                    }
                }
            }
        }
        // 2. Narrow corridor between already-routed coupled diffpair tracks on the same layer
        for dp in &board.rules.diffpairs {
            let mut allowed = BTreeSet::new();
            if let Some(&id) = net_id_map.get(&dp.pos_net) {
                allowed.insert(id);
            }
            if let Some(&id) = net_id_map.get(&dp.neg_net) {
                allowed.insert(id);
            }
            for (li, lname) in board.stackup.copper_layers.iter().enumerate() {
                let pos_segs: Vec<&TrackSegment> = board
                    .tracks
                    .iter()
                    .filter(|s| &s.layer == lname && s.net == dp.pos_net)
                    .collect();
                let neg_segs: Vec<&TrackSegment> = board
                    .tracks
                    .iter()
                    .filter(|s| &s.layer == lname && s.net == dp.neg_net)
                    .collect();
                for ps in &pos_segs {
                    for ns in &neg_segs {
                        if segment_to_segment_distance(ps.start, ps.end, ns.start, ns.end) <= 1.25 {
                            let r = Rect2D::from_points(&[ps.start, ps.end, ns.start, ns.end])
                                .unwrap_or_default()
                                .expand(0.15);
                            protected_gap_zones.push(ProtectedGapZone {
                                layer_idx: li,
                                rect: r,
                                allowed_net_ids: allowed.clone(),
                            });
                        }
                    }
                }
            }
        }
    }

    for lname in &board.stackup.copper_layers {
        let mut builder = CdtBuilder::new();
        let mut tag_meta: Vec<PortalObstacleEnd> = Vec::new();

        let mut alloc_tag = |owner_net_id: i32,
                             half_size_mm: f64,
                             clearance_mm: f64,
                             is_outline: bool,
                             pad_half_dims: Option<(f64, f64, f64)>|
         -> u32 {
            tag_meta.push(PortalObstacleEnd {
                owner_net_id,
                half_size_mm,
                clearance_mm,
                is_outline,
                pad_half_dims,
            });
            tag_meta.len() as u32
        };

        // 1. Board outer boundary (or bounds fallback)
        let edge_tag = alloc_tag(-1, 0.0, board.rules.edge_clearance_mm, true, None);
        let outer_ring = if outline.has_outer {
            outline.outer_poly.clone()
        } else {
            bounds.to_polygon()
        };
        add_subdivided_ring(&mut builder, &outer_ring, edge_tag, edge_tag, 4.0);

        for cut in &outline.cutout_polys {
            let c_tag = alloc_tag(-1, 0.0, board.rules.edge_clearance_mm, true, None);
            add_subdivided_ring(&mut builder, cut, c_tag, c_tag, 3.0);
        }

        // 2. Keepout region boundaries (soft region-splitting edges (`seg_tag = 1`, NOT obstacle tags)
        //    so `allow_nets` nets can still cross keepout boundaries when permitted!)
        for kz in &board.keepouts {
            if (kz.forbid_tracks || kz.forbid_vias)
                && kz.applies_to_layer(lname)
                && kz.polygon.len() >= 3
            {
                add_subdivided_ring(&mut builder, &kz.polygon, 0, 0, 3.5);
            }
        }

        // 2b. Footprint copper graphics (NetTies, printed antennas, etc.) and solder-mask openings
        for gfx in &fp_copper {
            if &gfx.layer == lname && gfx.points.len() >= 2 {
                if gfx.filled && gfx.points.len() >= 3 {
                    add_subdivided_ring(&mut builder, &gfx.points, 0, 0, 2.5);
                } else {
                    for w in gfx.points.windows(2) {
                        builder.add_constraint_segment(w[0], w[1], 0, 0);
                    }
                }
            }
        }
        for op in &mask_openings {
            if &op.copper_layer == lname && op.points.len() >= 3 {
                add_subdivided_ring(&mut builder, &op.points, 0, 0, 2.5);
            }
        }

        // 2c. Soft return-plane boundary hints on B.Cu so CDT triangles separate IC ground islands cleanly (#33)
        if has_two_layer_pour
            && lname
                == board
                    .stackup
                    .copper_layers
                    .last()
                    .map(String::as_str)
                    .unwrap_or("B.Cu")
        {
            for rpz in &return_plane_zones {
                for corner in rpz.rect.to_polygon() {
                    if outline.circle_inside(corner, 0.05, board.rules.edge_clearance_mm) {
                        builder.add_point(corner.round4(), 0);
                    }
                }
            }
        }

        // 3. RoutingCorridor region & via_region boundaries so CDT triangles respect regional boxes!
        for corr in board.corridors.values() {
            for reg in &corr.regions {
                if &reg.layer == lname {
                    add_subdivided_ring(&mut builder, &reg.rect.to_polygon(), 0, 0, 1.8);
                }
            }
            for vr in &corr.via_regions {
                add_subdivided_ring(&mut builder, &vr.to_polygon(), 0, 0, 1.8);
            }
        }

        // 4. Pads on this layer (or thru-hole drills)
        for pad in all_pads {
            let on_layer = pad.copper_layers.contains(lname);
            if !on_layer && pad.drill_mm.is_none() {
                continue;
            }
            let owner = pad
                .net
                .as_ref()
                .and_then(|n| net_id_map.get(n).copied())
                .unwrap_or(-1);
            let p_clr = pad
                .net
                .as_ref()
                .and_then(|n| net_clr_map.get(n).copied())
                .unwrap_or(board.rules.min_clearance_mm);
            let (half_sz, pad_dims) = if on_layer {
                let (ew, eh) = pad.effective_size();
                (ew.min(eh) * 0.5, Some((ew * 0.5, eh * 0.5, pad.angle_deg)))
            } else {
                let hr = pad.drill_mm.unwrap_or(0.0) * 0.5;
                (hr, None)
            };
            let p_tag = alloc_tag(owner, half_sz, p_clr, false, pad_dims);
            builder.add_point(pad.center, p_tag);
            // For large blocking pads (> 1.8 mm), also add corner sites so portal spans measure true edge gap!
            if on_layer && pad.size_w.max(pad.size_h) > 1.8 {
                let c_tag = alloc_tag(owner, 0.0, p_clr, false, None);
                add_subdivided_ring(&mut builder, &pad.polygon(), c_tag, 0, 3.0);
            }
        }

        // 5. Preserved / Fixed Tracks & Vias on this layer
        for seg in &board.tracks {
            if &seg.layer != lname {
                continue;
            }
            let owner = net_id_map.get(&seg.net).copied().unwrap_or(-1);
            let s_clr = net_clr_map
                .get(&seg.net)
                .copied()
                .unwrap_or(board.rules.min_clearance_mm);
            let t_tag = alloc_tag(owner, seg.width_mm * 0.5, s_clr, false, None);
            let len = seg.start.dist(seg.end);
            let steps = ((len / 2.5).ceil() as usize).clamp(1, 32);
            let mut prev = seg.start;
            for s in 1..=steps {
                let nxt = if s == steps {
                    seg.end
                } else {
                    seg.start.lerp(seg.end, (s as f64) / (steps as f64))
                };
                builder.add_constraint_segment(prev, nxt, t_tag, t_tag);
                prev = nxt;
            }
        }
        for via in &board.vias {
            if !board.via_spans_layer(via, lname) {
                continue;
            }
            let owner = net_id_map.get(&via.net).copied().unwrap_or(-1);
            let v_clr = net_clr_map
                .get(&via.net)
                .copied()
                .unwrap_or(board.rules.min_clearance_mm);
            let v_tag = alloc_tag(owner, via.diameter_mm * 0.5, v_clr, false, None);
            builder.add_point(via.at, v_tag);
        }

        // 6. Very coarse free-space Steiner lattice (`8.5 mm` pitch) so open transit layers keep
        //    wide natural CDT portals capable of carrying whole buses in ordered lanes without
        //    artificial triangle fragmentation!
        let step_mm = 8.5;
        let nx = ((bounds.width() / step_mm).floor() as usize).clamp(2, 48);
        let ny = ((bounds.height() / step_mm).floor() as usize).clamp(2, 48);
        for iy in 1..ny {
            let v = bounds.v0 + bounds.height() * ((iy as f64) / (ny as f64));
            for ix in 1..nx {
                let u = bounds.u0 + bounds.width() * ((ix as f64) / (nx as f64));
                let pt = Point2D::new(u, v).round4();
                if outline.circle_inside(pt, 0.1, board.rules.edge_clearance_mm) {
                    builder.add_point(pt, 0);
                }
            }
        }

        let mesh = builder.build();
        let tri_count = mesh.triangles.len();
        let mut tri_inside_outline = vec![false; tri_count];
        let mut tri_keepouts = vec![Vec::new(); tri_count];
        let mut tri_fp_copper = vec![Vec::new(); tri_count];
        let mut tri_mask_openings = vec![Vec::new(); tri_count];
        let mut tri_pad_owner = vec![0i32; tri_count];

        for (ti, tri) in mesh.triangles.iter().enumerate() {
            let c = tri.centroid;
            tri_inside_outline[ti] = outline.circle_inside(c, 0.0, 0.0);
            for (ki, kz) in board.keepouts.iter().enumerate() {
                if (kz.forbid_tracks || kz.forbid_vias)
                    && kz.applies_to_layer(lname)
                    && kz.polygon.len() >= 3
                    && point_in_polygon(c, &kz.polygon)
                {
                    tri_keepouts[ti].push(ki);
                }
            }
            for (gi, gfx) in fp_copper.iter().enumerate() {
                if &gfx.layer == lname && gfx.bbox.contains(c) && gfx.dist_to_point(c) <= 1e-4 {
                    tri_fp_copper[ti].push(gi);
                }
            }
            for (oi, op) in mask_openings.iter().enumerate() {
                if &op.copper_layer == lname && op.bbox.contains(c) && op.dist_to_point(c) <= 1e-4 {
                    tri_mask_openings[ti].push(oi);
                }
            }
            for pad in all_pads {
                if pad.copper_layers.contains(lname) && dist_point_to_pad(c, pad) <= 1e-4 {
                    tri_pad_owner[ti] = pad
                        .net
                        .as_ref()
                        .and_then(|n| net_id_map.get(n).copied())
                        .unwrap_or(-1);
                    break;
                }
            }
            if tri_inside_outline[ti] {
                candidate_via_pts.push(c);
            }
        }

        let mut portal_ends = Vec::with_capacity(mesh.portals.len());
        let mut portal_free_span_mm = Vec::with_capacity(mesh.portals.len());

        for portal in &mesh.portals {
            let p0 = mesh.vertices[portal.v0].pt;
            let p1 = mesh.vertices[portal.v1].pt;
            let plen = portal.length_mm.max(1e-6);
            let dir_u = (p1.u - p0.u) / plen;
            let dir_v = (p1.v - p0.v) / plen;
            let end0 = mesh.vertices[portal.v0]
                .tags
                .first()
                .and_then(|&t| tag_meta.get((t as usize).wrapping_sub(1)).cloned());
            let end1 = mesh.vertices[portal.v1]
                .tags
                .first()
                .and_then(|&t| tag_meta.get((t as usize).wrapping_sub(1)).cloned());
            let sub0 = end0
                .as_ref()
                .map_or(0.0, |e| e.directional_inset_mm(dir_u, dir_v));
            let sub1 = end1
                .as_ref()
                .map_or(0.0, |e| e.directional_inset_mm(dir_u, dir_v));
            let free_span = (portal.length_mm - sub0 - sub1).max(0.0);
            portal_ends.push((end0, end1));
            portal_free_span_mm.push(free_span);

            if !portal.constrained && portal.length_mm >= 0.75 {
                candidate_via_pts.push(portal.midpoint.round4());
            }
        }

        layer_graphs.push(LayerCdtGraph {
            layer_name: lname.clone(),
            mesh,
            tri_inside_outline,
            tri_keepouts,
            tri_fp_copper,
            tri_mask_openings,
            tri_pad_owner,
            portal_ends,
            portal_free_span_mm,
            tri_via_sites: vec![Vec::new(); tri_count],
        });
    }

    // Deduplicate candidate 3D via sites (`>= 0.28 mm` minimum spacing so sites stay lean & fast!)
    let mut via_sites: Vec<ViaSite> = Vec::new();
    let min_via_r = board.rules.min_via_diameter_mm * 0.5;
    for pt in candidate_via_pts {
        if !outline.circle_inside(pt, min_via_r, board.rules.edge_clearance_mm) {
            continue;
        }
        if via_sites
            .iter()
            .any(|existing| existing.pt.dist_sq(pt) < 0.26 * 0.26)
        {
            continue;
        }
        let mut layer_tri = Vec::with_capacity(layer_graphs.len());
        let mut hits = 0usize;
        for lg in &layer_graphs {
            let t_opt = lg
                .mesh
                .locate_triangle_matching(pt, |ti| lg.tri_inside_outline[ti]);
            if t_opt.is_some() {
                hits += 1;
            }
            layer_tri.push(t_opt);
        }
        if hits >= 2 {
            let vs_idx = via_sites.len();
            for (li, &t_opt) in layer_tri.iter().enumerate() {
                if let Some(ti) = t_opt {
                    layer_graphs[li].tri_via_sites[ti].push(vs_idx);
                }
            }
            via_sites.push(ViaSite { pt, layer_tri });
        }
    }

    // Build spatial indices once per pass for O(log N) obstacle lookups in `build_job_topo_mask` (#34).
    let max_net_clearance_mm = net_clr_map
        .values()
        .copied()
        .fold(board.rules.min_clearance_mm, f64::max);
    let pad_bvh = FlatBvh::build(
        all_pads
            .iter()
            .enumerate()
            .map(|(i, p)| (p.bbox(), i))
            .collect(),
    );
    let layer_pad_bvhs: Vec<FlatBvh> = layer_graphs
        .iter()
        .map(|lg| {
            let entries = all_pads
                .iter()
                .enumerate()
                .filter(|(_, p)| p.copper_layers.iter().any(|l| l == &lg.layer_name))
                .map(|(i, p)| (p.bbox(), i))
                .collect();
            FlatBvh::build(entries)
        })
        .collect();
    let fixed_track_bvhs: Vec<FlatBvh> = layer_graphs
        .iter()
        .map(|lg| {
            let entries = board
                .tracks
                .iter()
                .enumerate()
                .filter(|(_, s)| s.layer == lg.layer_name)
                .map(|(i, s)| {
                    (
                        Rect2D::new(s.start.u, s.start.v, s.end.u, s.end.v)
                            .expand(s.width_mm * 0.5),
                        i,
                    )
                })
                .collect();
            FlatBvh::build(entries)
        })
        .collect();
    let fixed_track_all_bvh = FlatBvh::build(
        board
            .tracks
            .iter()
            .enumerate()
            .map(|(i, s)| {
                (
                    Rect2D::new(s.start.u, s.start.v, s.end.u, s.end.v).expand(s.width_mm * 0.5),
                    i,
                )
            })
            .collect(),
    );
    let fixed_via_bvh = FlatBvh::build(
        board
            .vias
            .iter()
            .enumerate()
            .map(|(i, v)| {
                let r = v.diameter_mm * 0.5;
                (
                    Rect2D::new(v.at.u - r, v.at.v - r, v.at.u + r, v.at.v + r),
                    i,
                )
            })
            .collect(),
    );
    let keepout_bvh = FlatBvh::build(
        board
            .keepouts
            .iter()
            .enumerate()
            .filter_map(|(i, kz)| Rect2D::from_points(&kz.polygon).map(|bb| (bb, i)))
            .collect(),
    );

    BoardPortalGraph {
        layers: layer_graphs,
        via_sites,
        mouth_lanes,
        fp_copper,
        mask_openings,
        has_two_layer_pour,
        return_plane_zones,
        protected_gap_zones,
        bounds,
        pad_bvh,
        layer_pad_bvhs,
        fixed_track_bvhs,
        fixed_track_all_bvh,
        fixed_via_bvh,
        keepout_bvh,
        max_net_clearance_mm,
    }
}

fn add_subdivided_ring(
    cdt: &mut CdtBuilder,
    poly: &[Point2D],
    vert_tag: u32,
    seg_tag: u32,
    max_step: f64,
) {
    if poly.len() < 2 {
        return;
    }
    let n = poly.len();
    for i in 0..n {
        let a = poly[i];
        let b = poly[(i + 1) % n];
        let len = a.dist(b);
        let steps = ((len / max_step).ceil() as usize).clamp(1, 32);
        let mut prev = a;
        for s in 1..=steps {
            let nxt = if s == steps {
                b
            } else {
                a.lerp(b, (s as f64) / (steps as f64))
            };
            if seg_tag > 0 {
                cdt.add_constraint_segment(prev, nxt, vert_tag, seg_tag);
            } else {
                cdt.add_point(nxt, vert_tag);
            }
            prev = nxt;
        }
    }
}

#[allow(clippy::too_many_arguments)]
pub(super) fn is_via_site_allowed_for_job(
    board: &BoardState,
    outline: &CachedOutline,
    all_pads: &[WorldPad],
    net_clr_map: &HashMap<String, f64>,
    mouth_lanes: &[PadMouthLane],
    fixed_tracks: &[TrackSegment],
    fixed_vias: &[Via],
    net_name: &str,
    net_id: i32,
    _width_mm: f64,
    clr_mm: f64,
    via_diam_mm: f64,
    via_drill_mm: f64,
    corridor: Option<&RoutingCorridor>,
    pt: Point2D,
    expand_neighbor_collar: bool,
) -> bool {
    let via_r = via_diam_mm * 0.5;
    let drill_r = via_drill_mm * 0.5;
    if !outline.circle_inside(pt, via_r, board.rules.edge_clearance_mm) {
        return false;
    }
    if corridor.is_some_and(|c| !c.allows_via_at(pt)) {
        return false;
    }
    for lane in mouth_lanes {
        if lane.blocks_via_at(pt, net_id, expand_neighbor_collar) {
            return false;
        }
    }
    for kz in &board.keepouts {
        if keepout_forbids_via(kz, &board.stackup.copper_layers, net_name)
            && circle_hits_keepout(pt, via_r, &kz.polygon)
        {
            return false;
        }
    }
    for gfx in board.world_footprint_copper() {
        if !gfx.allows_net(net_name) && gfx.dist_to_point(pt) < via_r + clr_mm - 1e-4 {
            return false;
        }
    }
    for op in board.world_mask_openings() {
        if op.via_intrudes(pt, via_r) {
            return false;
        }
    }
    let track_legal_layers = board
        .stackup
        .copper_layers
        .iter()
        .filter(|lname| {
            !board.keepouts.iter().any(|kz| {
                keepout_forbids_track(kz, lname, net_name)
                    && circle_hits_keepout(pt, via_r + 0.05, &kz.polygon)
            })
        })
        .count();
    if track_legal_layers < 2 {
        return false;
    }
    for pad in all_pads {
        let same_net = pad.net.as_deref() == Some(net_name);
        if same_net {
            // Anti-wicking separation from SMD pads (`>= via_r + 0.05 mm`)
            if pad.drill_mm.is_none() && dist_point_to_pad(pt, pad) < via_r + 0.05 {
                return false;
            }
            continue;
        }
        let other_clr = pad
            .net
            .as_deref()
            .and_then(|n| net_clr_map.get(n).copied())
            .unwrap_or(board.rules.min_clearance_mm);
        let req = via_r + clr_mm.max(other_clr);
        if dist_point_to_pad(pt, pad) < req - 1e-4 {
            return false;
        }
        if let Some(dr) = pad.drill_mm {
            let hole_req = dr * 0.5 + drill_r + board.rules.min_hole_to_hole_mm;
            if pt.dist(pad.center) < hole_req - 1e-4 {
                return false;
            }
        }
    }
    for seg in fixed_tracks {
        if seg.net == net_name {
            continue;
        }
        let other_clr = net_clr_map
            .get(&seg.net)
            .copied()
            .unwrap_or(board.rules.min_clearance_mm);
        let req = via_r + seg.width_mm * 0.5 + clr_mm.max(other_clr);
        if point_to_segment_distance(pt, seg.start, seg.end) < req - 1e-4 {
            return false;
        }
    }
    for fv in fixed_vias {
        if fv.net == net_name {
            continue;
        }
        let other_clr = net_clr_map
            .get(&fv.net)
            .copied()
            .unwrap_or(board.rules.min_clearance_mm);
        let req_cu = via_r + fv.diameter_mm * 0.5 + clr_mm.max(other_clr);
        let req_hole = drill_r + fv.drill_mm * 0.5 + board.rules.min_hole_to_hole_mm;
        if pt.dist(fv.at) < req_cu.max(req_hole) - 1e-4 {
            return false;
        }
    }
    true
}

/// Fast BVH-indexed variant of [`is_via_site_allowed_for_job`] reusing cached `pgraph`
/// footprint copper, mask openings, and spatial indices (#34).
#[allow(clippy::too_many_arguments)]
fn is_via_site_allowed_for_job_indexed(
    board: &BoardState,
    pgraph: &BoardPortalGraph,
    outline: &CachedOutline,
    all_pads: &[WorldPad],
    net_clr_map: &HashMap<String, f64>,
    fixed_tracks: &[TrackSegment],
    fixed_vias: &[Via],
    net_name: &str,
    net_id: i32,
    clr_mm: f64,
    via_diam_mm: f64,
    via_drill_mm: f64,
    corridor: Option<&RoutingCorridor>,
    pt: Point2D,
    expand_neighbor_collar: bool,
    scratch: &mut Vec<usize>,
) -> bool {
    let via_r = via_diam_mm * 0.5;
    let drill_r = via_drill_mm * 0.5;
    if !outline.circle_inside(pt, via_r, board.rules.edge_clearance_mm) {
        return false;
    }
    if corridor.is_some_and(|c| !c.allows_via_at(pt)) {
        return false;
    }
    for lane in &pgraph.mouth_lanes {
        if lane.blocks_via_at(pt, net_id, expand_neighbor_collar) {
            return false;
        }
    }
    let ko_query = Rect2D::new(pt.u, pt.v, pt.u, pt.v).expand(via_r + 0.06);
    pgraph.keepout_bvh.query_rect(ko_query, scratch);
    for &ki in scratch.iter() {
        let kz = &board.keepouts[ki];
        if keepout_forbids_via(kz, &board.stackup.copper_layers, net_name)
            && circle_hits_keepout(pt, via_r, &kz.polygon)
        {
            return false;
        }
    }
    for gfx in &pgraph.fp_copper {
        if !gfx.allows_net(net_name) && gfx.dist_to_point(pt) < via_r + clr_mm - 1e-4 {
            return false;
        }
    }
    for op in &pgraph.mask_openings {
        if op.via_intrudes(pt, via_r) {
            return false;
        }
    }
    if !scratch.is_empty() {
        let track_legal_layers = board
            .stackup
            .copper_layers
            .iter()
            .filter(|lname| {
                !scratch.iter().any(|&ki| {
                    let kz = &board.keepouts[ki];
                    keepout_forbids_track(kz, lname, net_name)
                        && circle_hits_keepout(pt, via_r + 0.05, &kz.polygon)
                })
            })
            .count();
        if track_legal_layers < 2 {
            return false;
        }
    }

    let max_clr = clr_mm.max(pgraph.max_net_clearance_mm);
    let pad_q = Rect2D::new(pt.u, pt.v, pt.u, pt.v)
        .expand(via_r + max_clr + board.rules.min_hole_to_hole_mm + 0.1);
    pgraph.pad_bvh.query_rect(pad_q, scratch);
    for &pi in scratch.iter() {
        let pad = &all_pads[pi];
        let same_net = pad.net.as_deref() == Some(net_name);
        if same_net {
            if pad.drill_mm.is_none() && dist_point_to_pad(pt, pad) < via_r + 0.05 {
                return false;
            }
            continue;
        }
        let other_clr = pad
            .net
            .as_deref()
            .and_then(|n| net_clr_map.get(n).copied())
            .unwrap_or(board.rules.min_clearance_mm);
        let req = via_r + clr_mm.max(other_clr);
        if dist_point_to_pad(pt, pad) < req - 1e-4 {
            return false;
        }
        if let Some(dr) = pad.drill_mm {
            let hole_req = dr * 0.5 + drill_r + board.rules.min_hole_to_hole_mm;
            if pt.dist(pad.center) < hole_req - 1e-4 {
                return false;
            }
        }
    }

    let tr_q = Rect2D::new(pt.u, pt.v, pt.u, pt.v).expand(via_r + max_clr + 0.1);
    pgraph.fixed_track_all_bvh.query_rect(tr_q, scratch);
    for &ti in scratch.iter() {
        let Some(seg) = fixed_tracks.get(ti) else {
            continue;
        };
        if seg.net == net_name {
            continue;
        }
        let other_clr = net_clr_map
            .get(&seg.net)
            .copied()
            .unwrap_or(board.rules.min_clearance_mm);
        let req = via_r + seg.width_mm * 0.5 + clr_mm.max(other_clr);
        if point_to_segment_distance(pt, seg.start, seg.end) < req - 1e-4 {
            return false;
        }
    }

    let via_q = Rect2D::new(pt.u, pt.v, pt.u, pt.v)
        .expand(via_r + max_clr + board.rules.min_hole_to_hole_mm + 0.1);
    pgraph.fixed_via_bvh.query_rect(via_q, scratch);
    for &vi in scratch.iter() {
        let Some(fv) = fixed_vias.get(vi) else {
            continue;
        };
        if fv.net == net_name {
            continue;
        }
        let other_clr = net_clr_map
            .get(&fv.net)
            .copied()
            .unwrap_or(board.rules.min_clearance_mm);
        let req_cu = via_r + fv.diameter_mm * 0.5 + clr_mm.max(other_clr);
        let req_hole = drill_r + fv.drill_mm * 0.5 + board.rules.min_hole_to_hole_mm;
        if pt.dist(fv.at) < req_cu.max(req_hole) - 1e-4 {
            return false;
        }
    }
    true
}

/// Precomputed per-job traversability and step multipliers over `BoardPortalGraph`.
#[derive(Debug, Clone)]
pub(super) struct JobTopoMask {
    /// `[layer][tri_idx]` step multiplier (`< 0.0` = impassable).
    pub(super) tri_cost: Vec<Vec<f32>>,
    /// `[layer][portal_idx]` true if `job` can physically squeeze through this CDT portal against fixed obstacles.
    pub(super) portal_passable: Vec<Vec<bool>>,
    /// `[via_site_idx]` true if `job` may place a via at `via_sites[vs]`.
    pub(super) via_allowed: Vec<bool>,
    pub(super) base_via_cost: f32,
    pub(super) h_min: f32,
}

#[allow(clippy::too_many_arguments)]
pub(super) fn build_job_topo_mask(
    board: &BoardState,
    pgraph: &BoardPortalGraph,
    outline: &CachedOutline,
    all_pads: &[WorldPad],
    net_clr_map: &HashMap<String, f64>,
    fixed_tracks: &[TrackSegment],
    fixed_vias: &[Via],
    net_name: &str,
    net_id: i32,
    job_pads: &[WorldPad],
    width_mm: f64,
    clr_mm: f64,
    via_diam_mm: f64,
    via_drill_mm: f64,
    corridor: Option<&RoutingCorridor>,
    default_via_cost: f64,
    expand_neighbor_collar: bool,
) -> JobTopoMask {
    let l_count = pgraph.layers.len();
    let half_w = width_mm * 0.5;
    let mut tri_cost = Vec::with_capacity(l_count);
    let mut portal_passable = Vec::with_capacity(l_count);
    let mut h_min = 1.0_f32;
    let mut query_scratch: Vec<usize> = Vec::with_capacity(64);
    let max_clr = clr_mm.max(pgraph.max_net_clearance_mm);

    for (li, lg) in pgraph.layers.iter().enumerate() {
        let lname = &lg.layer_name;
        let is_bcu_return_layer = pgraph.has_two_layer_pour && li == 1;
        let default_mult = if li == 0 {
            1.0_f32
        } else if is_bcu_return_layer {
            1.55_f32
        } else if li + 1 == l_count {
            1.28_f32
        } else {
            1.12_f32
        };

        let mut tc = vec![-1.0_f32; lg.mesh.triangles.len()];
        for (ti, tri) in lg.mesh.triangles.iter().enumerate() {
            if !lg.tri_inside_outline[ti] {
                continue;
            }
            if lg.tri_pad_owner[ti] != 0 && lg.tri_pad_owner[ti] != net_id {
                continue;
            }
            let blocked_ko = lg.tri_keepouts[ti]
                .iter()
                .any(|&ki| keepout_forbids_track(&board.keepouts[ki], lname, net_name));
            if blocked_ko {
                continue;
            }
            let blocked_fp_cu = lg.tri_fp_copper[ti]
                .iter()
                .any(|&gi| !pgraph.fp_copper[gi].allows_net(net_name));
            if blocked_fp_cu {
                continue;
            }
            let c_pt = tri.centroid;
            let blocked_mask = lg.tri_mask_openings[ti].iter().any(|&oi| {
                let op = &pgraph.mask_openings[oi];
                let on_own_comp_pad = job_pads.iter().any(|p| {
                    p.component_path == op.component_path
                        && p.copper_layers.contains(lname)
                        && dist_point_to_pad(c_pt, p) <= 0.05
                });
                !on_own_comp_pad
            });
            if blocked_mask {
                continue;
            }
            let mut mult = if let Some(corr) = corridor {
                let cv = corr.cell_cost(lname, c_pt);
                if cv < 0.0 {
                    // Allow own pad triangle when corridor blocks the pad's layer so it can escape to a nearby via!
                    let touches_own_pad = job_pads.iter().any(|p| {
                        p.copper_layers.contains(lname) && dist_point_to_pad(c_pt, p) <= 0.75
                    });
                    if touches_own_pad {
                        2.2
                    } else {
                        -1.0
                    }
                } else {
                    let is_local_fanout_layer =
                        corr.layer_costs.get(lname).is_some_and(|&base| base < 0.0);
                    if is_local_fanout_layer {
                        (cv as f32) * 1.75
                    } else {
                        cv as f32
                    }
                }
            } else {
                default_mult
            };
            if mult < 0.0 {
                continue;
            }
            for lane in &pgraph.mouth_lanes {
                if lane.net_id != net_id && lane.contains_point_on_layer(c_pt, li) {
                    mult *= FOREIGN_LANE_COST_MULT;
                }
            }
            // 2-layer return-plane preservation under ICs & critical F.Cu corridors (#33)
            if is_bcu_return_layer {
                let corridor_prefers_bcu = corridor.is_some_and(|c| {
                    c.layer_costs
                        .get(lname)
                        .is_some_and(|&v| (0.0..=1.0).contains(&v))
                        || c.regions
                            .iter()
                            .any(|r| &r.layer == lname && r.rect.contains(c_pt) && r.cost >= 0.0)
                });
                if !corridor_prefers_bcu {
                    let mut rp_mult = 1.0_f32;
                    for rpz in &pgraph.return_plane_zones {
                        if rpz.rect.contains(c_pt) {
                            rp_mult = rp_mult.max(rpz.bcu_mult);
                        }
                    }
                    mult *= rp_mult;
                }
            }
            // Diffpair & series-resistor pad-gap soft protection (#33)
            for gz in &pgraph.protected_gap_zones {
                if gz.layer_idx == li
                    && !gz.allowed_net_ids.contains(&net_id)
                    && gz.rect.contains(c_pt)
                {
                    mult *= 18.0_f32;
                }
            }
            if mult > 0.0 && mult < h_min {
                h_min = mult;
            }
            tc[ti] = mult;
        }

        let mut pp = vec![false; lg.mesh.portals.len()];
        for (pi, portal) in lg.mesh.portals.iter().enumerate() {
            let Some(tb) = portal.tri_b else {
                continue;
            };
            if tc[portal.tri_a] < 0.0 || tc[tb] < 0.0 {
                continue;
            }
            if portal.constrained {
                // Constrained obstacle segment is impassable unless owned by this same net!
                let (e0, e1) = &lg.portal_ends[pi];
                let own_seg = e0.as_ref().is_some_and(|e| e.owner_net_id == net_id)
                    && e1.as_ref().is_some_and(|e| e.owner_net_id == net_id);
                if !own_seg {
                    continue;
                }
            }
            let (e0, e1) = &lg.portal_ends[pi];
            let req0 = match e0 {
                Some(e) if e.owner_net_id != net_id => {
                    e.half_size_mm + clr_mm.max(e.clearance_mm) + half_w
                }
                _ => 0.0,
            };
            let req1 = match e1 {
                Some(e) if e.owner_net_id != net_id => {
                    e.half_size_mm + clr_mm.max(e.clearance_mm) + half_w
                }
                _ => 0.0,
            };
            if req0 + req1 > portal.length_mm + 1e-3 {
                continue;
            }

            // Also verify the chord between adjacent triangle centroids doesn't cross a forbidden keepout wall
            // or foreign fixed track segment (using FlatBvh spatial indices, #34)!
            let ca = lg.mesh.triangles[portal.tri_a].centroid;
            let cb = lg.mesh.triangles[tb].centroid;
            let chord_bb = Rect2D::new(ca.u, ca.v, cb.u, cb.v).expand(0.03);
            if !pgraph.keepout_bvh.is_empty() {
                pgraph.keepout_bvh.query_rect(chord_bb, &mut query_scratch);
                let ko_hit = query_scratch.iter().any(|&ki| {
                    let kz = &board.keepouts[ki];
                    keepout_forbids_track(kz, lname, net_name)
                        && segment_hits_keepout(ca, cb, 0.02, &kz.polygon)
                });
                if ko_hit {
                    continue;
                }
            }
            if !pgraph.fixed_track_bvhs[li].is_empty() {
                pgraph.fixed_track_bvhs[li].query_rect(chord_bb, &mut query_scratch);
                let fixed_cross = query_scratch.iter().any(|&ti| {
                    fixed_tracks.get(ti).is_some_and(|seg| {
                        seg.net != net_name
                            && &seg.layer == lname
                            && segments_intersect(ca, cb, seg.start, seg.end)
                    })
                });
                if fixed_cross {
                    continue;
                }
            }
            // Also check foreign pads blocking the entire portal interior (via layer pad BVH, #34)!
            let p_v0 = lg.mesh.vertices[portal.v0].pt;
            let p_v1 = lg.mesh.vertices[portal.v1].pt;
            if !pgraph.layer_pad_bvhs[li].is_empty() {
                let p_mid_a = p_v0.lerp(p_v1, 0.3);
                let p_mid_b = p_v0.lerp(p_v1, 0.7);
                let pad_q = Rect2D::new(p_mid_a.u, p_mid_a.v, p_mid_b.u, p_mid_b.v)
                    .expand(half_w + max_clr);
                pgraph.layer_pad_bvhs[li].query_rect(pad_q, &mut query_scratch);
                let pad_sealed = query_scratch.iter().any(|&pad_idx| {
                    let pad = &all_pads[pad_idx];
                    if pad.net.as_deref() == Some(net_name) {
                        return false;
                    }
                    let p_clr = pad
                        .net
                        .as_deref()
                        .and_then(|n| net_clr_map.get(n).copied())
                        .unwrap_or(board.rules.min_clearance_mm);
                    let req = half_w + clr_mm.max(p_clr);
                    dist_point_to_pad(portal.midpoint, pad) < req - 1e-3
                        && dist_segment_to_pad(p_mid_a, p_mid_b, pad) < req - 1e-3
                });
                if pad_sealed {
                    continue;
                }
            }

            pp[pi] = true;
        }

        tri_cost.push(tc);
        portal_passable.push(pp);
    }

    let via_allowed: Vec<bool> = pgraph
        .via_sites
        .iter()
        .map(|vs| {
            is_via_site_allowed_for_job_indexed(
                board,
                pgraph,
                outline,
                all_pads,
                net_clr_map,
                fixed_tracks,
                fixed_vias,
                net_name,
                net_id,
                clr_mm,
                via_diam_mm,
                via_drill_mm,
                corridor,
                vs.pt,
                expand_neighbor_collar,
                &mut query_scratch,
            )
        })
        .collect();

    let base_via_cost = corridor.map_or(default_via_cost, |c| c.via_cost) as f32;
    JobTopoMask {
        tri_cost,
        portal_passable,
        via_allowed,
        base_via_cost,
        h_min: h_min.clamp(0.25, 1.0),
    }
}

/// Partition terminal clusters `(layer, tri_idx)` anchors into mutually reachable components
/// over the multi-layer CDT portal + 3D via graph.
pub(super) fn partition_reachable_clusters(
    pgraph: &BoardPortalGraph,
    mask: &JobTopoMask,
    cluster_tris: &[Vec<(usize, usize)>],
) -> Vec<Vec<usize>> {
    let l_count = pgraph.layers.len();
    let max_tris = pgraph
        .layers
        .iter()
        .map(|l| l.mesh.triangles.len())
        .max()
        .unwrap_or(1);
    let mut visited = vec![false; l_count * max_tris];
    let mut used_vias = vec![false; pgraph.via_sites.len()];
    let mut assigned = vec![false; cluster_tris.len()];
    let mut groups = Vec::new();
    let mut queue = VecDeque::new();

    for start in 0..cluster_tris.len() {
        if assigned[start] {
            continue;
        }
        assigned[start] = true;
        if cluster_tris[start].is_empty() {
            groups.push(vec![start]);
            continue;
        }
        visited.fill(false);
        used_vias.fill(false);
        queue.clear();

        for &(li, ti) in &cluster_tris[start] {
            if mask.tri_cost[li][ti] >= 0.0 {
                let key = li * max_tris + ti;
                if !visited[key] {
                    visited[key] = true;
                    queue.push_back((li, ti));
                }
            }
        }

        while let Some((li, ti)) = queue.pop_front() {
            let lg = &pgraph.layers[li];
            let tri = &lg.mesh.triangles[ti];
            for e in 0..3 {
                let p_idx = tri.portals[e];
                if !mask.portal_passable[li][p_idx] {
                    continue;
                }
                if let Some(nt) = tri.neighbors[e] {
                    if mask.tri_cost[li][nt] >= 0.0 {
                        let key = li * max_tris + nt;
                        if !visited[key] {
                            visited[key] = true;
                            queue.push_back((li, nt));
                        }
                    }
                }
            }
            for &vs in &lg.tri_via_sites[ti] {
                if !mask.via_allowed[vs] || used_vias[vs] {
                    continue;
                }
                used_vias[vs] = true;
                for (nl, &nt_opt) in pgraph.via_sites[vs].layer_tri.iter().enumerate() {
                    if nl != li {
                        if let Some(nt) = nt_opt {
                            if mask.tri_cost[nl][nt] >= 0.0 {
                                let key = nl * max_tris + nt;
                                if !visited[key] {
                                    visited[key] = true;
                                    queue.push_back((nl, nt));
                                }
                            }
                        }
                    }
                }
            }
        }

        let mut group = vec![start];
        for (ci, ctris) in cluster_tris.iter().enumerate() {
            if !assigned[ci] && ctris.iter().any(|&(li, ti)| visited[li * max_tris + ti]) {
                assigned[ci] = true;
                group.push(ci);
            }
        }
        groups.push(group);
    }

    groups
}

#[derive(Copy, Clone, PartialEq)]
struct TopoHeapItem {
    f: f32,
    node: u32,
}

impl Eq for TopoHeapItem {}
impl Ord for TopoHeapItem {
    #[inline]
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .f
            .total_cmp(&self.f)
            .then_with(|| other.node.cmp(&self.node))
    }
}
impl PartialOrd for TopoHeapItem {
    #[inline]
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

#[derive(Debug, Clone)]
pub(super) struct TopoEndpointSeed {
    pub(super) layer: usize,
    pub(super) tri_idx: usize,
    pub(super) exact_anchor: Point2D,
    pub(super) launch_pt: Point2D,
    pub(super) escape_width: Option<f64>,
    pub(super) is_steiner_tap: bool,
}

/// Search the multi-layer CDT portal + 3D via graph using negotiated congestion costs
/// to produce a topological corridor (`TopoBranch`) connecting `starts` to `targets`.
#[allow(clippy::too_many_arguments)]
pub(super) fn search_topological_branch(
    pgraph: &BoardPortalGraph,
    mask: &JobTopoMask,
    congestion: &PortalCongestion,
    job_net_id: i32,
    job_width_mm: f64,
    job_pitch_mm: f32,
    starts: &[TopoEndpointSeed],
    targets: &[TopoEndpointSeed],
    target_bbox: Rect2D,
    pressure: f32,
) -> Option<TopoBranch> {
    let l_count = pgraph.layers.len();
    let max_tris = pgraph
        .layers
        .iter()
        .map(|l| l.mesh.triangles.len())
        .max()
        .unwrap_or(1);
    let total_tri_nodes = l_count * max_tris;
    let total_nodes = total_tri_nodes + pgraph.via_sites.len();

    let mut g_cost = vec![f32::INFINITY; total_nodes];
    let mut closed = vec![false; total_nodes];
    let mut parent = vec![u32::MAX; total_nodes];
    let mut parent_portal = vec![usize::MAX; total_nodes];
    let mut origin_seed = vec![0u32; total_nodes];
    let mut target_lookup: HashMap<usize, Vec<usize>> = HashMap::new();

    for (ti_idx, ts) in targets.iter().enumerate() {
        if mask.tri_cost[ts.layer][ts.tri_idx] >= 0.0 {
            target_lookup
                .entry(ts.layer * max_tris + ts.tri_idx)
                .or_default()
                .push(ti_idx);
        }
    }
    if target_lookup.is_empty() {
        return None;
    }

    let h_min = mask.h_min;
    let heuristic = |pt: Point2D| -> f32 { (target_bbox.dist_to_point(pt) as f32) * h_min };

    let mut start_lookup: HashMap<usize, Vec<usize>> = HashMap::new();
    let mut heap = BinaryHeap::new();
    for (si, ss) in starts.iter().enumerate() {
        if mask.tri_cost[ss.layer][ss.tri_idx] < 0.0 {
            continue;
        }
        let node = ss.layer * max_tris + ss.tri_idx;
        start_lookup.entry(node).or_default().push(si);
        let c_pt = pgraph.layers[ss.layer].mesh.triangles[ss.tri_idx].centroid;
        let init_g = (ss.launch_pt.dist(c_pt) as f32) * mask.tri_cost[ss.layer][ss.tri_idx];
        let cand_f = init_g + (target_bbox.dist_to_point(ss.launch_pt) as f32) * h_min;
        let prev_best_f = if g_cost[node].is_finite() {
            let prev_si = origin_seed[node] as usize;
            g_cost[node] + (target_bbox.dist_to_point(starts[prev_si].launch_pt) as f32) * h_min
        } else {
            f32::INFINITY
        };
        if cand_f < prev_best_f {
            g_cost[node] = init_g;
            origin_seed[node] = si as u32;
            heap.push(TopoHeapItem {
                f: init_g + heuristic(c_pt),
                node: node as u32,
            });
        }
    }

    let mut found_goal: Option<(usize, usize)> = None;

    while let Some(top) = heap.pop() {
        let u = top.node as usize;
        if closed[u] {
            continue;
        }
        closed[u] = true;
        let gu = g_cost[u];
        let orig = origin_seed[u];

        if let Some(t_list) = target_lookup.get(&u) {
            // Pick target seed closest to the actual arrival point (via site, start launch, or triangle centroid)
            let li = u / max_tris;
            let ti = u % max_tris;
            let ref_pt = if parent[u] == u32::MAX {
                starts[orig as usize].launch_pt
            } else if (parent[u] as usize) >= total_tri_nodes {
                pgraph.via_sites[(parent[u] as usize) - total_tri_nodes].pt
            } else {
                pgraph.layers[li].mesh.triangles[ti].centroid
            };
            let best_ti = *t_list
                .iter()
                .min_by(|&&a, &&b| {
                    targets[a]
                        .launch_pt
                        .dist(ref_pt)
                        .total_cmp(&targets[b].launch_pt.dist(ref_pt))
                })
                .unwrap();
            found_goal = Some((u, best_ti));
            break;
        }

        if u < total_tri_nodes {
            let li = u / max_tris;
            let ti = u % max_tris;
            let lg = &pgraph.layers[li];
            let tri = &lg.mesh.triangles[ti];
            let c_u = tri.centroid;

            // 1. Planar CDT portal transitions
            for e in 0..3 {
                let p_idx = tri.portals[e];
                if !mask.portal_passable[li][p_idx] {
                    continue;
                }
                let Some(nt) = tri.neighbors[e] else {
                    continue;
                };
                let mult_nt = mask.tri_cost[li][nt];
                if mult_nt < 0.0 {
                    continue;
                }
                let v_node = li * max_tris + nt;
                if closed[v_node] {
                    continue;
                }

                let c_v = lg.mesh.triangles[nt].centroid;
                let step_mm = (c_u.dist(c_v) as f32).max(0.15);
                let base_mult = 0.5 * (mask.tri_cost[li][ti] + mult_nt);

                let free_cap = (lg.portal_free_span_mm[p_idx] as f32).max(0.15);
                let cur_dem = congestion.portal_demand_mm[li][p_idx];
                let over_ratio = ((cur_dem + job_pitch_mm - free_cap) / job_pitch_mm).max(0.0);
                let hist = congestion.portal_history[li][p_idx];

                let cong_mult = (base_mult + hist) * (1.0 + over_ratio * pressure);
                let mut shadow_pen = 0.0_f32;
                for lane in &pgraph.mouth_lanes {
                    if lane.net_id != job_net_id
                        && lane.segment_crosses_shadow_with_width(c_u, c_v, li, job_width_mm)
                    {
                        shadow_pen += 14.0;
                    }
                }
                let ng = gu + step_mm * cong_mult + shadow_pen;

                if ng < g_cost[v_node] {
                    g_cost[v_node] = ng;
                    parent[v_node] = u as u32;
                    parent_portal[v_node] = p_idx;
                    origin_seed[v_node] = orig;
                    heap.push(TopoHeapItem {
                        f: ng + heuristic(c_v),
                        node: v_node as u32,
                    });
                }
            }

            // 2. Enter a 3D ViaSite inside this triangle (preventing back-to-back via hopscotch!)
            let came_from_via = parent[u] != u32::MAX && (parent[u] as usize) >= total_tri_nodes;
            if !came_from_via {
                for &vs in &lg.tri_via_sites[ti] {
                    if !mask.via_allowed[vs] {
                        continue;
                    }
                    let vs_node = total_tri_nodes + vs;
                    if closed[vs_node] {
                        continue;
                    }
                    let v_pt = pgraph.via_sites[vs].pt;
                    let (eff_orig, base_g_and_approach) = if parent[u] == u32::MAX {
                        // Direct start-triangle -> via transition: pick closest start seed in `u` and use exact distance!
                        let best_si = start_lookup
                            .get(&u)
                            .and_then(|list| {
                                list.iter().copied().min_by(|&a, &b| {
                                    starts[a]
                                        .launch_pt
                                        .dist(v_pt)
                                        .total_cmp(&starts[b].launch_pt.dist(v_pt))
                                })
                            })
                            .unwrap_or(orig as usize);
                        let exact_d =
                            (starts[best_si].launch_pt.dist(v_pt) as f32) * mask.tri_cost[li][ti];
                        (best_si as u32, exact_d)
                    } else {
                        (orig, gu + (c_u.dist(v_pt) as f32) * mask.tri_cost[li][ti])
                    };
                    let v_occ = congestion.via_occ[vs] as f32;
                    let v_cost = (mask.base_via_cost + congestion.via_history[vs])
                        * (1.0 + v_occ * pressure * 1.5);
                    let src_lp = starts[eff_orig as usize].launch_pt;
                    let mut via_shadow_pen = 0.0_f32;
                    if starts[eff_orig as usize].layer == li {
                        for lane in &pgraph.mouth_lanes {
                            if lane.net_id == job_net_id {
                                if lane
                                    .ideal_via_pt
                                    .is_some_and(|iv| v_pt.dist_sq(iv) <= 0.30 * 0.30)
                                {
                                    via_shadow_pen -= 2.5;
                                }
                            } else if lane.segment_crosses_shadow_with_width(
                                src_lp,
                                v_pt,
                                li,
                                job_width_mm,
                            ) {
                                via_shadow_pen += 28.0;
                            }
                        }
                    }
                    let ng = (base_g_and_approach + v_cost + via_shadow_pen).max(0.1);
                    if ng < g_cost[vs_node] {
                        g_cost[vs_node] = ng;
                        parent[vs_node] = u as u32;
                        parent_portal[vs_node] = usize::MAX;
                        origin_seed[vs_node] = eff_orig;
                        heap.push(TopoHeapItem {
                            f: ng + heuristic(v_pt),
                            node: vs_node as u32,
                        });
                    }
                }
            }
        } else {
            // At a 3D ViaSite `vs`: step onto any other allowed copper layer's containing triangle!
            let vs = u - total_tri_nodes;
            let prev_u = parent[u] as usize;
            let prev_li = prev_u / max_tris;
            let v_pt = pgraph.via_sites[vs].pt;

            for (nl, &nt_opt) in pgraph.via_sites[vs].layer_tri.iter().enumerate() {
                if nl == prev_li {
                    continue;
                }
                let Some(nt) = nt_opt else {
                    continue;
                };
                let mult_nt = mask.tri_cost[nl][nt];
                if mult_nt < 0.0 {
                    continue;
                }
                let v_node = nl * max_tris + nt;
                if closed[v_node] {
                    continue;
                }
                let c_v = pgraph.layers[nl].mesh.triangles[nt].centroid;
                let depart = (v_pt.dist(c_v) as f32) * mult_nt;
                let ng = gu + depart;
                if ng < g_cost[v_node] {
                    g_cost[v_node] = ng;
                    parent[v_node] = u as u32;
                    parent_portal[v_node] = usize::MAX;
                    origin_seed[v_node] = orig;
                    heap.push(TopoHeapItem {
                        f: ng + heuristic(c_v),
                        node: v_node as u32,
                    });
                }
            }
        }
    }

    let (goal_node, target_si) = found_goal?;
    let start_si = origin_seed[goal_node] as usize;

    // Reconstruct node chain from `start` to `goal_node`
    let mut chain: Vec<(usize, usize)> = Vec::new(); // `(node, portal_used_to_enter_node)`
    let mut cur = goal_node;
    loop {
        chain.push((cur, parent_portal[cur]));
        let p = parent[cur];
        if p == u32::MAX {
            break;
        }
        cur = p as usize;
    }
    chain.reverse();

    // Split chain at `ViaSite` nodes (`node >= total_tri_nodes`) into `PlanarTopoRun`s + `vias`
    let start_ep = &starts[start_si];
    let target_ep = &targets[target_si];

    let mut runs: Vec<PlanarTopoRun> = Vec::new();
    let mut vias: Vec<(Option<usize>, Point2D)> = Vec::new();

    let mut cur_layer = start_ep.layer;
    let mut cur_start_anc = start_ep.exact_anchor;
    let mut cur_start_launch = start_ep.launch_pt;
    let mut cur_start_esc = start_ep.escape_width;
    let mut cur_start_is_tap = start_ep.is_steiner_tap;
    let mut cur_tris: Vec<usize> = Vec::new();
    let mut cur_portals: Vec<usize> = Vec::new();

    for &(node, p_in) in &chain {
        if node < total_tri_nodes {
            let li = node / max_tris;
            let ti = node % max_tris;
            cur_layer = li;
            if !cur_tris.is_empty() && p_in != usize::MAX {
                cur_portals.push(p_in);
            }
            cur_tris.push(ti);
        } else {
            let vs = node - total_tri_nodes;
            let v_pt = pgraph.via_sites[vs].pt;
            runs.push(PlanarTopoRun {
                layer: cur_layer,
                start_anchor: cur_start_anc,
                start_launch: cur_start_launch,
                start_escape_width: cur_start_esc,
                start_is_tap: cur_start_is_tap,
                end_anchor: v_pt,
                end_launch: v_pt,
                end_escape_width: None,
                tri_chain: std::mem::take(&mut cur_tris),
                portal_chain: std::mem::take(&mut cur_portals),
            });
            vias.push((Some(vs), v_pt));
            cur_start_anc = v_pt;
            cur_start_launch = v_pt;
            cur_start_esc = None;
            cur_start_is_tap = false;
        }
    }

    runs.push(PlanarTopoRun {
        layer: cur_layer,
        start_anchor: cur_start_anc,
        start_launch: cur_start_launch,
        start_escape_width: cur_start_esc,
        start_is_tap: cur_start_is_tap,
        end_anchor: target_ep.exact_anchor,
        end_launch: target_ep.launch_pt,
        end_escape_width: target_ep.escape_width,
        tri_chain: cur_tris,
        portal_chain: cur_portals,
    });

    Some(TopoBranch { runs, vias })
}
