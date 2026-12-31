use super::circuit::{extract_circuit_constraints, CircuitConstraints};
use crate::auto_place::{AutoPlaceConfig, SidePolicy};
use crate::error::PlaceError;
use crate::validate::resolve_nearby_pad_numbers;
use kinection_model::geom::{
    mst_edges, point_in_polygon, point_to_segment_distance, polygon_contained_in, polygons_overlap,
    segment_to_segment_distance, segments_intersect, segments_properly_cross,
};
use kinection_model::spatial::{offset_polygon_outward, SpatialGrid2D};
use kinection_model::{
    normalize_angle_deg, round4, BoardState, ComponentInstance, ComponentSide, NetRole, PadKind,
    Placement, PlacementConstraint, Point2D, Provenance, Rect2D,
};
use std::collections::{BTreeMap, BTreeSet};

fn point_to_polygon_distance(pt: Point2D, poly: &[Point2D]) -> f64 {
    if poly.is_empty() {
        return 0.0;
    }
    let mut best = f64::INFINITY;
    for i in 0..poly.len() {
        let e0 = poly[i];
        let e1 = poly[(i + 1) % poly.len()];
        best = best.min(point_to_segment_distance(pt, e0, e1));
    }
    best
}

pub(super) const SAFETY_COURTYARD_PAD_MM: f64 = 0.015;
pub(super) const SAFETY_OUTLINE_MARGIN_MM: f64 = 0.02;
pub(super) const CROSSING_PENALTY_WEIGHT: f64 = 6.5;

#[derive(Clone)]
pub(super) struct CompStatic {
    pub(super) path: String,
    pub(super) hierarchy_prefix: String,
    pub(super) constraint: PlacementConstraint,
    pub(super) movable: bool,
    pub(super) can_flip_side: bool,
    pub(super) block_id: Option<String>,
    pub(super) block_idx: Option<usize>,
    pub(super) pad_count: usize,
    pub(super) has_thru_hole: bool,
    pub(super) local_courtyard: Vec<(f64, f64)>,
    pub(super) local_opp_obstacles: Vec<Vec<(f64, f64)>>,
    pub(super) courtyard_area: f64,
    pub(super) approx_radius: f64,
    pub(super) local_pads: Vec<(f64, f64)>,
    pub(super) local_pad_thru_hole: Vec<bool>,
    pub(super) local_pad_radii: Vec<f64>,
    pub(super) local_pad_nets: Vec<Option<String>>,
    pub(super) pad_num_to_idx: BTreeMap<String, usize>,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct CompPose {
    pub(super) placed: bool,
    pub(super) u: f64,
    pub(super) v: f64,
    pub(super) rot_deg: f64,
    pub(super) side: ComponentSide,
    pub(super) slide_t: f64,
}

#[derive(Clone)]
pub(super) struct CompGeomCache {
    pub(super) true_poly: Vec<Point2D>,
    pub(super) dilated_poly: Vec<Point2D>,
    pub(super) true_bbox: Rect2D,
    pub(super) inflated_bbox: Rect2D,
    pub(super) query_bbox: Rect2D,
    pub(super) pad_centers: Vec<Point2D>,
    pub(super) opp_obstacles: Vec<(Rect2D, Vec<Point2D>)>,
}

pub(super) struct NetBinding {
    pub(super) pads: Vec<(usize, usize)>, // (comp_idx, local_pad_idx)
    pub(super) weight: f64,
    /// Circuit-criticality HPWL multiplier (`1.0` default; elevated for diffpairs, clocks/crystals, max-length, and power nets).
    pub(super) hpwl_weight: f64,
}

/// Symmetric 2-pin passive pair wired to the positive and negative nets of a differential pair (#25).
#[derive(Clone, Copy)]
pub(super) struct DiffPairSymPair {
    pub(super) comp_a: usize,
    pub(super) comp_b: usize,
    pub(super) ideal_pitch_mm: f64,
}

/// Soft-but-strong pad-to-pad proximity constraint (e.g., crystal to MCU XIN/XOUT, load caps to crystal) (#25).
pub(super) struct SoftProximitySpec {
    pub(super) anchor_idx: usize,
    pub(super) anchor_pads: Vec<usize>,
    pub(super) target_idx: usize,
    pub(super) target_pads: Vec<usize>,
    pub(super) ideal_max_mm: f64,
    pub(super) weight: f64,
}

/// Ordered 2-pin passive signal chain (e.g. `driver -> R1 -> R2 -> load`) penalized for fold-backs (#25).
pub(super) struct SignalChainSpec {
    pub(super) nodes: Vec<usize>,
}

/// Component bridging two distinct pour domains (e.g., NetTie between `GND` and `AGND`) (#25).
pub(super) struct PourBridgeSpec {
    pub(super) bridge_idx: usize,
    pub(super) domain_a: Vec<usize>,
    pub(super) domain_b: Vec<usize>,
}

#[derive(Clone, Copy)]
pub(super) struct SignalChord {
    pub(super) net_idx: usize,
    pub(super) comp_a: usize,
    pub(super) pad_a: usize,
    pub(super) comp_b: usize,
    pub(super) pad_b: usize,
}

pub(super) struct DecoupleSpec {
    pub(super) hub_idx: usize,
    pub(super) cap_idx: usize,
    pub(super) hub_pads: Vec<usize>,
    pub(super) cap_pads: Vec<usize>,
    pub(super) limit_mm: f64,
}

pub(super) struct KeepoutObstacle {
    pub(super) polygon: Vec<Point2D>,
    pub(super) bbox: Rect2D,
    pub(super) front: bool,
    pub(super) back: bool,
}

/// Locked copper track treated as a hard obstacle for foreign-net pads during re-placement (#37).
pub(super) struct LockedTrackObstacle {
    pub(super) net: String,
    pub(super) is_front: bool,
    pub(super) is_back: bool,
    pub(super) start: Point2D,
    pub(super) end: Point2D,
    pub(super) half_width_mm: f64,
    pub(super) clearance_mm: f64,
    pub(super) bbox: Rect2D,
}

/// Locked via treated as a hard obstacle for foreign-net pads during re-placement (#37).
pub(super) struct LockedViaObstacle {
    pub(super) net: String,
    pub(super) spans_front: bool,
    pub(super) spans_back: bool,
    pub(super) at: Point2D,
    pub(super) radius_mm: f64,
    pub(super) clearance_mm: f64,
    pub(super) bbox: Rect2D,
}

/// Straight routing corridor between two fixed endpoints of a differential pair (#37).
pub(super) struct FixedDiffPairCorridor {
    pub(super) pos_net: String,
    pub(super) neg_net: String,
    pub(super) start: Point2D,
    pub(super) end: Point2D,
    pub(super) half_width_mm: f64,
    pub(super) bbox: Rect2D,
}

#[derive(Clone)]
pub(super) struct BlockLocalTrack {
    pub(super) is_front: bool,
    pub(super) is_back: bool,
    pub(super) width_mm: f64,
    pub(super) rel_start: Point2D,
    pub(super) rel_end: Point2D,
}

#[derive(Clone)]
pub(super) struct BlockLocalVia {
    pub(super) diameter_mm: f64,
    pub(super) spans_front: bool,
    pub(super) spans_back: bool,
    pub(super) rel_at: Point2D,
}

#[derive(Clone)]
pub(super) struct UnlockedBlockSpec {
    pub(super) id: String,
    pub(super) orig_anchor: Point2D,
    pub(super) orig_rot_deg: f64,
    /// `(comp_idx, orig_u, orig_v, orig_rot_deg, orig_side)`
    pub(super) members: Vec<(usize, f64, f64, f64, ComponentSide)>,
    pub(super) member_set: BTreeSet<usize>,
    pub(super) local_tracks: Vec<BlockLocalTrack>,
    pub(super) local_vias: Vec<BlockLocalVia>,
}

pub(super) struct CompIndex {
    pub(super) nets: Vec<Vec<usize>>,
    pub(super) groups: Vec<Vec<usize>>,
    pub(super) decouples: Vec<Vec<usize>>,
    pub(super) chords: Vec<Vec<usize>>,
    pub(super) sym_pairs: Vec<Vec<usize>>,
    pub(super) soft_proximities: Vec<Vec<usize>>,
    pub(super) chains: Vec<Vec<usize>>,
    pub(super) pour_domains: Vec<Vec<usize>>,
    pub(super) pour_bridges: Vec<Vec<usize>>,
}

/// Coarse RUDY (Rectangular Uniform wire DensitY) congestion grid refreshed periodically.
#[derive(Clone)]
pub(super) struct RudyGrid {
    u0: f64,
    v0: f64,
    cell_mm: f64,
    cols: usize,
    rows: usize,
    /// Excess wire density penalty per cell (`>= 0.0`).
    excess: Vec<f64>,
}

impl RudyGrid {
    pub(super) fn new(outer_bbox: Rect2D) -> Self {
        let b = outer_bbox.normalized().expand(1.0);
        let cell_mm = 4.0;
        let cols = ((b.width() / cell_mm).ceil() as usize).clamp(1, 128);
        let rows = ((b.height() / cell_mm).ceil() as usize).clamp(1, 128);
        Self {
            u0: b.u0,
            v0: b.v0,
            cell_mm,
            cols,
            rows,
            excess: vec![0.0; cols * rows],
        }
    }

    pub(super) fn refresh(&mut self, ctx: &SolverCtx, poses: &[CompPose], geoms: &[CompGeomCache]) {
        self.excess.fill(0.0);
        let cell_area = self.cell_mm * self.cell_mm;
        // Effective capacity in mm of wire track area per mm^2 across available signal layers
        let cap_ratio = 0.42 * (ctx.copper_layers.max(1) as f64);

        for net in &ctx.nets {
            let mut u0 = f64::INFINITY;
            let mut v0 = f64::INFINITY;
            let mut u1 = f64::NEG_INFINITY;
            let mut v1 = f64::NEG_INFINITY;
            let mut cnt = 0usize;
            for &(ci, pi) in &net.pads {
                if !poses[ci].placed {
                    continue;
                }
                let pt = geoms[ci]
                    .pad_centers
                    .get(pi)
                    .copied()
                    .unwrap_or_else(|| Point2D::new(poses[ci].u, poses[ci].v));
                u0 = u0.min(pt.u);
                v0 = v0.min(pt.v);
                u1 = u1.max(pt.u);
                v1 = v1.max(pt.v);
                cnt += 1;
            }
            if cnt < 2 {
                continue;
            }
            let w = (u1 - u0).max(0.8);
            let h = (v1 - v0).max(0.8);
            let wire_area = (w + h) * ctx.default_pitch_mm;
            let density = wire_area / (w * h);

            let x0 = (((u0 - self.u0) / self.cell_mm).floor() as isize)
                .clamp(0, self.cols as isize - 1) as usize;
            let x1 = (((u1 - self.u0) / self.cell_mm).floor() as isize)
                .clamp(0, self.cols as isize - 1) as usize;
            let y0 = (((v0 - self.v0) / self.cell_mm).floor() as isize)
                .clamp(0, self.rows as isize - 1) as usize;
            let y1 = (((v1 - self.v0) / self.cell_mm).floor() as isize)
                .clamp(0, self.rows as isize - 1) as usize;

            for iy in y0..=y1 {
                for ix in x0..=x1 {
                    self.excess[iy * self.cols + ix] += density;
                }
            }
        }

        for val in &mut self.excess {
            let over = (*val - cap_ratio).max(0.0);
            *val = over * over * (0.25 * cell_area);
        }
    }

    #[inline]
    pub(super) fn sample_bbox_penalty(&self, bbox: Rect2D) -> f64 {
        let x0 = (((bbox.u0 - self.u0) / self.cell_mm).floor() as isize)
            .clamp(0, self.cols as isize - 1) as usize;
        let x1 = (((bbox.u1 - self.u0) / self.cell_mm).floor() as isize)
            .clamp(0, self.cols as isize - 1) as usize;
        let y0 = (((bbox.v0 - self.v0) / self.cell_mm).floor() as isize)
            .clamp(0, self.rows as isize - 1) as usize;
        let y1 = (((bbox.v1 - self.v0) / self.cell_mm).floor() as isize)
            .clamp(0, self.rows as isize - 1) as usize;
        let mut s = 0.0;
        let mut n = 0usize;
        for iy in y0..=y1 {
            for ix in x0..=x1 {
                s += self.excess[iy * self.cols + ix];
                n += 1;
            }
        }
        if n > 0 {
            s / (n as f64)
        } else {
            0.0
        }
    }
}

pub(super) struct SolverCtx {
    pub(super) comps: Vec<CompStatic>,
    pub(super) movable_indices: Vec<usize>,
    pub(super) unlocked_blocks: Vec<UnlockedBlockSpec>,
    pub(super) nets: Vec<NetBinding>,
    pub(super) chords: Vec<SignalChord>,
    pub(super) comp_neighbors: Vec<Vec<(usize, f64)>>,
    pub(super) module_groups: Vec<Vec<usize>>,
    pub(super) decouples: Vec<DecoupleSpec>,
    pub(super) sym_pairs: Vec<DiffPairSymPair>,
    pub(super) soft_proximities: Vec<SoftProximitySpec>,
    pub(super) signal_chains: Vec<SignalChainSpec>,
    pub(super) pour_domains: Vec<Vec<usize>>,
    pub(super) pour_bridges: Vec<PourBridgeSpec>,
    pub(super) has_outline: bool,
    pub(super) outer_poly: Vec<Point2D>,
    pub(super) outer_bbox: Rect2D,
    pub(super) cutouts: Vec<(Vec<Point2D>, Rect2D)>,
    pub(super) keepouts: Vec<KeepoutObstacle>,
    pub(super) locked_tracks: Vec<LockedTrackObstacle>,
    pub(super) locked_vias: Vec<LockedViaObstacle>,
    pub(super) fixed_dp_corridors: Vec<FixedDiffPairCorridor>,
    pub(super) channel_margin_mm: f64,
    pub(super) crtyd_clearance_mm: f64,
    pub(super) edge_clearance_mm: f64,
    pub(super) min_clearance_mm: f64,
    pub(super) default_pitch_mm: f64,
    pub(super) copper_layers: usize,
}

impl SolverCtx {
    pub(super) fn build_spatial_grid(
        &self,
        poses: &[CompPose],
        geoms: &[CompGeomCache],
    ) -> SpatialGrid2D {
        let cell = (self.channel_margin_mm * 2.0 + 4.5).clamp(4.0, 14.0);
        let mut grid = SpatialGrid2D::new(self.outer_bbox.expand(15.0), cell, self.comps.len());
        for i in 0..self.comps.len() {
            if poses[i].placed {
                grid.insert_or_update(i, geoms[i].query_bbox);
            }
        }
        grid
    }

    pub(super) fn compute_geom(&self, idx: usize, pose: CompPose) -> CompGeomCache {
        let cs = &self.comps[idx];
        if !pose.placed {
            return CompGeomCache {
                true_poly: Vec::new(),
                dilated_poly: Vec::new(),
                true_bbox: Rect2D::default(),
                inflated_bbox: Rect2D::default(),
                query_bbox: Rect2D::default(),
                pad_centers: Vec::new(),
                opp_obstacles: Vec::new(),
            };
        }
        let pl = Placement {
            u: pose.u,
            v: pose.v,
            rot_deg: pose.rot_deg,
            side: pose.side,
        };
        let true_poly: Vec<Point2D> = cs
            .local_courtyard
            .iter()
            .map(|&(lx, ly)| pl.local_to_board(lx, ly))
            .collect();
        let pad_margin = SAFETY_COURTYARD_PAD_MM + self.crtyd_clearance_mm * 0.5;
        let dilated_poly = offset_polygon_outward(&true_poly, pad_margin);
        let raw_bbox = Rect2D::from_points(&true_poly)
            .unwrap_or_else(|| Rect2D::new(pose.u - 0.5, pose.v - 0.5, pose.u + 0.5, pose.v + 0.5));
        let true_bbox = raw_bbox.expand(pad_margin);
        let inflated_bbox = if cs.pad_count >= 8 {
            raw_bbox.expand(self.channel_margin_mm.max(pad_margin))
        } else {
            true_bbox
        };
        let pad_centers = cs
            .local_pads
            .iter()
            .map(|&(lx, ly)| pl.local_to_board(lx, ly))
            .collect();
        let mut query_bbox = inflated_bbox;
        let opp_obstacles: Vec<(Rect2D, Vec<Point2D>)> = cs
            .local_opp_obstacles
            .iter()
            .filter_map(|ring| {
                let poly: Vec<Point2D> = ring
                    .iter()
                    .map(|&(lx, ly)| pl.local_to_board(lx, ly))
                    .collect();
                Rect2D::from_points(&poly).map(|r| {
                    let er = r.expand(SAFETY_COURTYARD_PAD_MM);
                    query_bbox = query_bbox.union(er);
                    (er, poly)
                })
            })
            .collect();

        CompGeomCache {
            true_poly,
            dilated_poly,
            true_bbox,
            inflated_bbox,
            query_bbox,
            pad_centers,
            opp_obstacles,
        }
    }

    pub(super) fn clamp_pose(&self, idx: usize, mut pose: CompPose) -> CompPose {
        pose.rot_deg = normalize_angle_deg(pose.rot_deg);
        if !self.comps[idx].can_flip_side {
            // Side remains unchanged by caller unless allowed
        }
        match &self.comps[idx].constraint {
            PlacementConstraint::Free => {
                pose.u = pose.u.clamp(self.outer_bbox.u0, self.outer_bbox.u1);
                pose.v = pose.v.clamp(self.outer_bbox.v0, self.outer_bbox.v1);
            }
            PlacementConstraint::Locked => {}
            PlacementConstraint::SlideSegment { a, b, rot_deg } => {
                pose.slide_t = pose.slide_t.clamp(0.0, 1.0);
                let pt = a.lerp(*b, pose.slide_t);
                pose.u = pt.u;
                pose.v = pt.v;
                if let Some(sr) = *rot_deg {
                    pose.rot_deg = normalize_angle_deg(sr);
                }
            }
            PlacementConstraint::RegionBox { rect } => {
                let norm = rect.normalized();
                pose.u = pose.u.clamp(norm.u0, norm.u1);
                pose.v = pose.v.clamp(norm.v0, norm.v1);
            }
        }
        pose
    }

    /// Reconstruct `(anchor, delta_rot_deg)` of an unlocked block directly from its first member pose.
    pub(super) fn block_pose_from_members(
        &self,
        bi: usize,
        poses: &[CompPose],
    ) -> Option<(Point2D, f64)> {
        let blk = &self.unlocked_blocks[bi];
        let &(ci, orig_u, orig_v, orig_rot, _) = blk.members.first()?;
        if !poses[ci].placed {
            return None;
        }
        let drot = normalize_angle_deg(poses[ci].rot_deg - orig_rot);
        let rot_orig = Point2D::new(orig_u, orig_v).rotate_around(blk.orig_anchor, drot);
        let anc = Point2D::new(
            blk.orig_anchor.u + (poses[ci].u - rot_orig.u),
            blk.orig_anchor.v + (poses[ci].v - rot_orig.v),
        );
        Some((anc, drot))
    }

    #[inline]
    fn transform_rel_pt(rel: Point2D, anchor: Point2D, drot_deg: f64) -> Point2D {
        let rad = drot_deg.to_radians();
        let (s, c) = rad.sin_cos();
        Point2D::new(
            anchor.u + rel.u * c - rel.v * s,
            anchor.v + rel.u * s + rel.v * c,
        )
    }

    fn block_copper_boundary_penalty(&self, bi: usize, poses: &[CompPose]) -> f64 {
        let blk = &self.unlocked_blocks[bi];
        if blk.local_tracks.is_empty() && blk.local_vias.is_empty() {
            return 0.0;
        }
        let Some((anchor, drot)) = self.block_pose_from_members(bi, poses) else {
            return 0.0;
        };
        let mut pen = 0.0;
        let edge_clr = self.edge_clearance_mm;

        for tr in &blk.local_tracks {
            let a = Self::transform_rel_pt(tr.rel_start, anchor, drot);
            let b = Self::transform_rel_pt(tr.rel_end, anchor, drot);
            let mid = a.lerp(b, 0.5);
            let rad = tr.width_mm * 0.5;
            if self.has_outline {
                let inside = point_in_polygon(a, &self.outer_poly)
                    && point_in_polygon(b, &self.outer_poly)
                    && point_in_polygon(mid, &self.outer_poly);
                if !inside {
                    let d = point_to_polygon_distance(mid, &self.outer_poly).max(0.05);
                    pen += 12_000.0 + 4_000.0 * d;
                } else {
                    for k in 0..self.outer_poly.len() {
                        let e0 = self.outer_poly[k];
                        let e1 = self.outer_poly[(k + 1) % self.outer_poly.len()];
                        let d = segment_to_segment_distance(a, b, e0, e1);
                        if d < rad + edge_clr {
                            pen += 12_000.0 + 4_000.0 * (rad + edge_clr - d);
                            break;
                        }
                    }
                }
                for (cut_poly, cut_bbox) in &self.cutouts {
                    let sb = Rect2D::new(a.u, a.v, b.u, b.v).expand(rad + edge_clr);
                    if sb.intersects(*cut_bbox)
                        && (point_in_polygon(a, cut_poly)
                            || point_in_polygon(b, cut_poly)
                            || point_in_polygon(mid, cut_poly)
                            || cut_poly.iter().enumerate().any(|(k, &e0)| {
                                let e1 = cut_poly[(k + 1) % cut_poly.len()];
                                segments_intersect(a, b, e0, e1)
                                    || segment_to_segment_distance(a, b, e0, e1) < rad + edge_clr
                            }))
                    {
                        pen += 12_000.0;
                    }
                }
            }
            for ko in &self.keepouts {
                if !((tr.is_front && ko.front) || (tr.is_back && ko.back)) {
                    continue;
                }
                let sb = Rect2D::new(a.u, a.v, b.u, b.v).expand(rad);
                if sb.intersects(ko.bbox)
                    && (point_in_polygon(a, &ko.polygon)
                        || point_in_polygon(b, &ko.polygon)
                        || point_in_polygon(mid, &ko.polygon)
                        || ko.polygon.iter().enumerate().any(|(k, &e0)| {
                            let e1 = ko.polygon[(k + 1) % ko.polygon.len()];
                            segments_intersect(a, b, e0, e1)
                                || segment_to_segment_distance(a, b, e0, e1) < rad
                        }))
                {
                    pen += 12_000.0;
                }
            }
        }

        for via in &blk.local_vias {
            let pt = Self::transform_rel_pt(via.rel_at, anchor, drot);
            let rad = via.diameter_mm * 0.5;
            if self.has_outline {
                if !point_in_polygon(pt, &self.outer_poly)
                    || point_to_polygon_distance(pt, &self.outer_poly) < rad + edge_clr
                {
                    let d = point_to_polygon_distance(pt, &self.outer_poly).max(0.05);
                    pen += 12_000.0 + 4_000.0 * d;
                }
                for (cut_poly, cut_bbox) in &self.cutouts {
                    if cut_bbox.expand(rad + edge_clr).contains(pt)
                        && (point_in_polygon(pt, cut_poly)
                            || point_to_polygon_distance(pt, cut_poly) < rad + edge_clr)
                    {
                        pen += 12_000.0;
                    }
                }
            }
            for ko in &self.keepouts {
                if !((via.spans_front && ko.front) || (via.spans_back && ko.back)) {
                    continue;
                }
                if ko.bbox.expand(rad).contains(pt)
                    && (point_in_polygon(pt, &ko.polygon)
                        || point_to_polygon_distance(pt, &ko.polygon) < rad)
                {
                    pen += 12_000.0;
                }
            }
        }

        pen
    }

    fn block_copper_vs_comp_penalty(
        &self,
        bi: usize,
        comp_idx: usize,
        poses: &[CompPose],
        geoms: &[CompGeomCache],
    ) -> f64 {
        let blk = &self.unlocked_blocks[bi];
        if (blk.local_tracks.is_empty() && blk.local_vias.is_empty())
            || blk.member_set.contains(&comp_idx)
            || !poses[comp_idx].placed
        {
            return 0.0;
        }
        let Some((anchor, drot)) = self.block_pose_from_members(bi, poses) else {
            return 0.0;
        };
        let cs = &self.comps[comp_idx];
        let g = &geoms[comp_idx];
        let c_side = poses[comp_idx].side;
        let clr = self.min_clearance_mm;
        let mut pen = 0.0;

        for tr in &blk.local_tracks {
            let a = Self::transform_rel_pt(tr.rel_start, anchor, drot);
            let b = Self::transform_rel_pt(tr.rel_end, anchor, drot);
            let rad = tr.width_mm * 0.5 + clr;
            let sb = Rect2D::new(a.u, a.v, b.u, b.v).expand(rad + 1.0);
            if !sb.intersects(g.query_bbox) {
                continue;
            }
            for (pi, &pc) in g.pad_centers.iter().enumerate() {
                let pad_th = cs.local_pad_thru_hole.get(pi).copied().unwrap_or(false);
                let pad_on_layer = pad_th
                    || (c_side == ComponentSide::Front && tr.is_front)
                    || (c_side == ComponentSide::Back && tr.is_back);
                if !pad_on_layer {
                    continue;
                }
                let pad_r = cs.local_pad_radii.get(pi).copied().unwrap_or(0.3);
                let req = rad + pad_r;
                let d = point_to_segment_distance(pc, a, b);
                if d < req {
                    pen += 15_000.0 + 6_000.0 * (req - d);
                }
            }
        }

        for via in &blk.local_vias {
            let pt = Self::transform_rel_pt(via.rel_at, anchor, drot);
            let rad = via.diameter_mm * 0.5 + clr;
            if !g.query_bbox.expand(rad + 1.0).contains(pt) {
                continue;
            }
            for (pi, &pc) in g.pad_centers.iter().enumerate() {
                let pad_th = cs.local_pad_thru_hole.get(pi).copied().unwrap_or(false);
                let pad_on_layer = pad_th
                    || (c_side == ComponentSide::Front && via.spans_front)
                    || (c_side == ComponentSide::Back && via.spans_back);
                if !pad_on_layer {
                    continue;
                }
                let pad_r = cs.local_pad_radii.get(pi).copied().unwrap_or(0.3);
                let req = rad + pad_r;
                let d = pt.dist(pc);
                if d < req {
                    pen += 15_000.0 + 6_000.0 * (req - d);
                }
            }
        }

        pen
    }

    pub(super) fn single_comp_boundary_penalty(
        &self,
        idx: usize,
        pose: CompPose,
        geom: &CompGeomCache,
    ) -> f64 {
        if !pose.placed {
            return 0.0;
        }
        let mut penalty = 0.0;

        if self.has_outline && !matches!(self.comps[idx].constraint, PlacementConstraint::Locked) {
            if matches!(
                self.comps[idx].constraint,
                PlacementConstraint::SlideSegment { .. }
            ) {
                let anchor_pt = Point2D::new(pose.u, pose.v);
                if !point_in_polygon(anchor_pt, &self.outer_poly) {
                    penalty += 12_000.0;
                }
                for &pc in &geom.pad_centers {
                    if !point_in_polygon(pc, &self.outer_poly) {
                        let over = self.outer_bbox.dist_to_point(pc).max(0.05);
                        penalty += 12_000.0 + 6_000.0 * over;
                    }
                }
            } else {
                let inside_bbox = self
                    .outer_bbox
                    .expand(-SAFETY_OUTLINE_MARGIN_MM)
                    .contains_rect(geom.true_bbox);
                let inside_poly = polygon_contained_in(
                    &geom.true_poly,
                    &self.outer_poly,
                    SAFETY_OUTLINE_MARGIN_MM,
                );
                if !inside_bbox || !inside_poly {
                    let over_u = (self.outer_bbox.u0 - geom.true_bbox.u0).max(0.0)
                        + (geom.true_bbox.u1 - self.outer_bbox.u1).max(0.0);
                    let over_v = (self.outer_bbox.v0 - geom.true_bbox.v0).max(0.0)
                        + (geom.true_bbox.v1 - self.outer_bbox.v1).max(0.0);
                    let ctr = geom.true_bbox.center();
                    let dist_to_edge = if point_in_polygon(ctr, &self.outer_poly) {
                        0.0
                    } else {
                        point_to_polygon_distance(ctr, &self.outer_poly)
                    };
                    penalty += 12_000.0 + 6_000.0 * (over_u + over_v + dist_to_edge);
                }
            }
            for (cut_poly, cut_bbox) in &self.cutouts {
                if cut_bbox.intersects(geom.true_bbox)
                    && polygons_overlap(&geom.true_poly, cut_poly, 0.0)
                {
                    let area = cut_bbox.overlap_area(geom.true_bbox).max(0.05);
                    penalty += 12_000.0 + 6_000.0 * area;
                }
            }
        }

        for ko in &self.keepouts {
            let applies = match pose.side {
                ComponentSide::Front => ko.front,
                ComponentSide::Back => ko.back,
            };
            if applies
                && ko.bbox.intersects(geom.true_bbox)
                && polygons_overlap(&geom.true_poly, &ko.polygon, 0.0)
            {
                let area = ko.bbox.overlap_area(geom.true_bbox).max(0.05);
                penalty += 12_000.0 + 6_000.0 * area;
            }
        }

        // Keep Region-constrained component courtyards inside their allowed region so pads do not
        // protrude over adjacent locked copper or stack hard against the region boundary (#37).
        if let PlacementConstraint::RegionBox { rect, .. } = self.comps[idx].constraint {
            let over_u =
                (rect.u0 - geom.true_bbox.u0).max(0.0) + (geom.true_bbox.u1 - rect.u1).max(0.0);
            let over_v =
                (rect.v0 - geom.true_bbox.v0).max(0.0) + (geom.true_bbox.v1 - rect.v1).max(0.0);
            if over_u > 1e-4 || over_v > 1e-4 {
                penalty += 3_000.0 + 2_000.0 * (over_u + over_v);
            }
        }

        // Treat locked tracks and vias as hard obstacles for pads of other nets (#37).
        if (!self.locked_tracks.is_empty() || !self.locked_vias.is_empty())
            && self.comps[idx].movable
        {
            let comp = &self.comps[idx];
            let on_front = pose.side == ComponentSide::Front;
            for (pi, &pc) in geom.pad_centers.iter().enumerate() {
                let pad_r = comp.local_pad_radii.get(pi).copied().unwrap_or(0.25);
                let is_th = comp.local_pad_thru_hole.get(pi).copied().unwrap_or(false);
                let pad_net = comp.local_pad_nets.get(pi).and_then(|o| o.as_deref());
                for tr in &self.locked_tracks {
                    if pad_net == Some(tr.net.as_str()) {
                        continue;
                    }
                    let same_layer =
                        is_th || (on_front && tr.is_front) || (!on_front && tr.is_back);
                    if !same_layer {
                        continue;
                    }
                    let req = pad_r + tr.half_width_mm + tr.clearance_mm.max(self.min_clearance_mm);
                    if !tr.bbox.expand(req).contains(pc) {
                        continue;
                    }
                    let d = point_to_segment_distance(pc, tr.start, tr.end);
                    if d < req {
                        penalty += 12_000.0 + 6_000.0 * (req - d);
                    }
                }
                for via in &self.locked_vias {
                    if pad_net == Some(via.net.as_str()) {
                        continue;
                    }
                    let same_layer =
                        is_th || (on_front && via.spans_front) || (!on_front && via.spans_back);
                    if !same_layer {
                        continue;
                    }
                    let req = pad_r + via.radius_mm + via.clearance_mm.max(self.min_clearance_mm);
                    if !via.bbox.expand(req).contains(pc) {
                        continue;
                    }
                    let d = pc.dist(via.at);
                    if d < req {
                        penalty += 12_000.0 + 6_000.0 * (req - d);
                    }
                }
            }
        }

        // Reserve the straight corridor of differential pairs whose both endpoints are fixed (#37).
        if !self.fixed_dp_corridors.is_empty() && self.comps[idx].movable {
            let comp = &self.comps[idx];
            let ctr = geom.true_bbox.center();
            let comp_r = 0.5 * geom.true_bbox.width().max(geom.true_bbox.height());
            for corr in &self.fixed_dp_corridors {
                let belongs_to_dp = comp.local_pad_nets.iter().any(|n| {
                    n.as_deref() == Some(corr.pos_net.as_str())
                        || n.as_deref() == Some(corr.neg_net.as_str())
                });
                if belongs_to_dp || !corr.bbox.intersects(geom.true_bbox) {
                    continue;
                }
                let d = point_to_segment_distance(ctr, corr.start, corr.end);
                let req = corr.half_width_mm + comp_r;
                if d < req {
                    penalty += 220.0 + 120.0 * (req - d);
                }
            }
        }

        penalty
    }

    pub(super) fn pair_overlap_penalty(
        &self,
        i: usize,
        pose_i: CompPose,
        geom_i: &CompGeomCache,
        j: usize,
        pose_j: CompPose,
        geom_j: &CompGeomCache,
    ) -> f64 {
        if !pose_i.placed || !pose_j.placed {
            return 0.0;
        }
        if !geom_i.query_bbox.intersects(geom_j.query_bbox) {
            return 0.0;
        }
        if pose_i.side != pose_j.side {
            let mut opp_pen = 0.0;
            for (ob_box, ob_poly) in &geom_j.opp_obstacles {
                if geom_i.true_bbox.intersects(*ob_box)
                    && polygons_overlap(&geom_i.dilated_poly, ob_poly, 0.0)
                {
                    let area = geom_i.true_bbox.overlap_area(*ob_box).max(0.02);
                    opp_pen += 15_000.0 + 8_000.0 * area;
                }
            }
            for (ob_box, ob_poly) in &geom_i.opp_obstacles {
                if geom_j.true_bbox.intersects(*ob_box)
                    && polygons_overlap(&geom_j.dilated_poly, ob_poly, 0.0)
                {
                    let area = geom_j.true_bbox.overlap_area(*ob_box).max(0.02);
                    opp_pen += 15_000.0 + 8_000.0 * area;
                }
            }
            return opp_pen;
        }
        if !geom_i.inflated_bbox.intersects(geom_j.inflated_bbox) {
            return 0.0;
        }

        let mut pen = 0.0;
        if geom_i.true_bbox.intersects(geom_j.true_bbox) {
            let overlaps = polygons_overlap(&geom_i.true_poly, &geom_j.true_poly, 0.0)
                || polygons_overlap(&geom_i.dilated_poly, &geom_j.dilated_poly, 0.0);
            if overlaps {
                let area = geom_i.true_bbox.overlap_area(geom_j.true_bbox).max(0.02);
                pen += 15_000.0 + 8_000.0 * area;
            }
        }

        if self.comps[i].pad_count >= 8 || self.comps[j].pad_count >= 8 {
            let ch_area = geom_i.inflated_bbox.overlap_area(geom_j.inflated_bbox);
            if ch_area > 0.0 {
                pen += 45.0 * ch_area;
            }
        }

        pen
    }

    #[inline]
    pub(super) fn chord_endpoints(
        &self,
        ch: &SignalChord,
        poses: &[CompPose],
        geoms: &[CompGeomCache],
    ) -> Option<(Point2D, Point2D, u8)> {
        if !poses[ch.comp_a].placed || !poses[ch.comp_b].placed {
            return None;
        }
        let pa = geoms[ch.comp_a]
            .pad_centers
            .get(ch.pad_a)
            .copied()
            .unwrap_or_else(|| Point2D::new(poses[ch.comp_a].u, poses[ch.comp_a].v));
        let pb = geoms[ch.comp_b]
            .pad_centers
            .get(ch.pad_b)
            .copied()
            .unwrap_or_else(|| Point2D::new(poses[ch.comp_b].u, poses[ch.comp_b].v));
        let pad_a_th = self.comps[ch.comp_a]
            .local_pad_thru_hole
            .get(ch.pad_a)
            .copied()
            .unwrap_or(self.comps[ch.comp_a].has_thru_hole);
        let pad_b_th = self.comps[ch.comp_b]
            .local_pad_thru_hole
            .get(ch.pad_b)
            .copied()
            .unwrap_or(self.comps[ch.comp_b].has_thru_hole);
        let mask_a = if pad_a_th {
            3u8
        } else if poses[ch.comp_a].side == ComponentSide::Front {
            1u8
        } else {
            2u8
        };
        let mask_b = if pad_b_th {
            3u8
        } else if poses[ch.comp_b].side == ComponentSide::Front {
            1u8
        } else {
            2u8
        };
        let mask = if (mask_a & mask_b) != 0 {
            mask_a & mask_b
        } else {
            mask_a | mask_b
        };
        Some((pa, pb, mask))
    }

    #[inline]
    fn chords_cross(
        &self,
        c1: usize,
        c2: usize,
        poses: &[CompPose],
        geoms: &[CompGeomCache],
    ) -> bool {
        let ch1 = &self.chords[c1];
        let ch2 = &self.chords[c2];
        if ch1.net_idx == ch2.net_idx {
            return false;
        }
        let Some((a0, a1, m1)) = self.chord_endpoints(ch1, poses, geoms) else {
            return false;
        };
        let Some((b0, b1, m2)) = self.chord_endpoints(ch2, poses, geoms) else {
            return false;
        };
        if (m1 & m2) == 0 {
            return false;
        }
        if a0.u.max(a1.u) < b0.u.min(b1.u)
            || b0.u.max(b1.u) < a0.u.min(a1.u)
            || a0.v.max(a1.v) < b0.v.min(b1.v)
            || b0.v.max(b1.v) < a0.v.min(a1.v)
        {
            return false;
        }
        segments_properly_cross(a0, a1, b0, b1, 1e-4)
    }

    pub(super) fn total_chord_crossings(
        &self,
        poses: &[CompPose],
        geoms: &[CompGeomCache],
    ) -> usize {
        let mut count = 0usize;
        for i in 0..self.chords.len() {
            for j in (i + 1)..self.chords.len() {
                if self.chords_cross(i, j, poses, geoms) {
                    count += 1;
                }
            }
        }
        count
    }

    pub(super) fn net_hpwl(&self, ni: usize, poses: &[CompPose], geoms: &[CompGeomCache]) -> f64 {
        let net = &self.nets[ni];
        let mut u0 = f64::INFINITY;
        let mut v0 = f64::INFINITY;
        let mut u1 = f64::NEG_INFINITY;
        let mut v1 = f64::NEG_INFINITY;
        let mut cnt = 0usize;
        for &(ci, pi) in &net.pads {
            if !poses[ci].placed {
                continue;
            }
            let pt = geoms[ci]
                .pad_centers
                .get(pi)
                .copied()
                .unwrap_or_else(|| Point2D::new(poses[ci].u, poses[ci].v));
            u0 = u0.min(pt.u);
            v0 = v0.min(pt.v);
            u1 = u1.max(pt.u);
            v1 = v1.max(pt.v);
            cnt += 1;
        }
        if cnt >= 2 {
            net.hpwl_weight * ((u1 - u0) + (v1 - v0))
        } else {
            0.0
        }
    }

    pub(super) fn sym_pair_cost(&self, si: usize, poses: &[CompPose]) -> f64 {
        let sp = &self.sym_pairs[si];
        if !poses[sp.comp_a].placed || !poses[sp.comp_b].placed {
            return 0.0;
        }
        let pa = poses[sp.comp_a];
        let pb = poses[sp.comp_b];
        let d = (pa.u - pb.u).hypot(pa.v - pb.v);
        let over = (d - sp.ideal_pitch_mm).max(0.0);
        let side_pen = if pa.side != pb.side { 15.0 } else { 0.0 };
        let drot = (pa.rot_deg - pb.rot_deg).rem_euclid(180.0);
        let rdiff = drot.min(180.0 - drot);
        8.0 * over + 1.4 * over * over.min(15.0) + 0.12 * rdiff + side_pen
    }

    pub(super) fn soft_proximity_cost(
        &self,
        pi: usize,
        poses: &[CompPose],
        geoms: &[CompGeomCache],
    ) -> f64 {
        let spec = &self.soft_proximities[pi];
        if !poses[spec.anchor_idx].placed || !poses[spec.target_idx].placed {
            return 0.0;
        }
        let ag = &geoms[spec.anchor_idx];
        let tg = &geoms[spec.target_idx];
        let a_pts: Vec<Point2D> = if spec.anchor_pads.is_empty() {
            vec![Point2D::new(
                poses[spec.anchor_idx].u,
                poses[spec.anchor_idx].v,
            )]
        } else {
            spec.anchor_pads
                .iter()
                .filter_map(|&p| ag.pad_centers.get(p).copied())
                .collect()
        };
        let t_pts: Vec<Point2D> = if spec.target_pads.is_empty() {
            vec![Point2D::new(
                poses[spec.target_idx].u,
                poses[spec.target_idx].v,
            )]
        } else {
            spec.target_pads
                .iter()
                .filter_map(|&p| tg.pad_centers.get(p).copied())
                .collect()
        };
        if a_pts.is_empty() || t_pts.is_empty() {
            return 0.0;
        }
        let mut best_d = f64::INFINITY;
        for &ap in &a_pts {
            for &tp in &t_pts {
                best_d = best_d.min(ap.dist(tp));
            }
        }
        if poses[spec.anchor_idx].side != poses[spec.target_idx].side {
            best_d += 0.35;
        }
        let over = (best_d - spec.ideal_max_mm).max(0.0);
        spec.weight * best_d + 3.5 * over * over.min(18.0)
    }

    pub(super) fn signal_chain_cost(&self, ci: usize, poses: &[CompPose]) -> f64 {
        let nodes = &self.signal_chains[ci].nodes;
        if nodes.len() < 3 {
            return 0.0;
        }
        let mut cost = 0.0;
        for w in nodes.windows(3) {
            let (a, b, c) = (w[0], w[1], w[2]);
            if !poses[a].placed || !poses[b].placed || !poses[c].placed {
                continue;
            }
            let v1u = poses[b].u - poses[a].u;
            let v1v = poses[b].v - poses[a].v;
            let v2u = poses[c].u - poses[b].u;
            let v2v = poses[c].v - poses[b].v;
            let l1 = v1u.hypot(v1v);
            let l2 = v2u.hypot(v2v);
            if l1 > 0.25 && l2 > 0.25 {
                let cos_ang = (v1u * v2u + v1v * v2v) / (l1 * l2);
                if cos_ang < 0.0 {
                    cost += 3.0 * (-cos_ang) * l1.min(l2).min(8.0);
                }
            }
        }
        cost
    }

    pub(super) fn pour_domain_cost(&self, di: usize, poses: &[CompPose]) -> f64 {
        let domain = &self.pour_domains[di];
        let mut su = 0.0;
        let mut sv = 0.0;
        let mut cnt = 0usize;
        for &idx in domain {
            if poses[idx].placed {
                su += poses[idx].u;
                sv += poses[idx].v;
                cnt += 1;
            }
        }
        if cnt < 2 {
            return 0.0;
        }
        let cu = su / (cnt as f64);
        let cv = sv / (cnt as f64);
        domain
            .iter()
            .filter(|&&idx| poses[idx].placed)
            .map(|&idx| 0.55 * (poses[idx].u - cu).hypot(poses[idx].v - cv))
            .sum()
    }

    pub(super) fn pour_bridge_cost(&self, bi: usize, poses: &[CompPose]) -> f64 {
        let spec = &self.pour_bridges[bi];
        if !poses[spec.bridge_idx].placed {
            return 0.0;
        }
        let centroid = |list: &[usize]| -> Option<Point2D> {
            let mut su = 0.0;
            let mut sv = 0.0;
            let mut cnt = 0usize;
            for &idx in list {
                if poses[idx].placed {
                    su += poses[idx].u;
                    sv += poses[idx].v;
                    cnt += 1;
                }
            }
            if cnt > 0 {
                Some(Point2D::new(su / (cnt as f64), sv / (cnt as f64)))
            } else {
                None
            }
        };
        let (Some(ca), Some(cb)) = (centroid(&spec.domain_a), centroid(&spec.domain_b)) else {
            return 0.0;
        };
        // Pull NetTie / pour-bridge toward the boundary between the smaller secondary pour domain
        // (`domain_b`) and the main pour domain (`domain_a`).
        let boundary_pt = cb.lerp(ca, 0.30);
        let bp = Point2D::new(poses[spec.bridge_idx].u, poses[spec.bridge_idx].v);
        2.5 * bp.dist(boundary_pt)
    }

    pub(super) fn total_hpwl(&self, poses: &[CompPose], geoms: &[CompGeomCache]) -> f64 {
        (0..self.nets.len())
            .map(|ni| self.net_hpwl(ni, poses, geoms))
            .sum()
    }

    pub(super) fn group_pull(&self, gi: usize, poses: &[CompPose]) -> f64 {
        let group = &self.module_groups[gi];
        let mut su = 0.0;
        let mut sv = 0.0;
        let mut cnt = 0usize;
        for &idx in group {
            if poses[idx].placed {
                su += poses[idx].u;
                sv += poses[idx].v;
                cnt += 1;
            }
        }
        if cnt < 2 {
            return 0.0;
        }
        let cu = su / (cnt as f64);
        let cv = sv / (cnt as f64);
        group
            .iter()
            .filter(|&&idx| poses[idx].placed)
            .map(|&idx| 0.12 * (poses[idx].u - cu).hypot(poses[idx].v - cv))
            .sum()
    }

    pub(super) fn decouple_distance(
        &self,
        spec: &DecoupleSpec,
        poses: &[CompPose],
        geoms: &[CompGeomCache],
    ) -> Option<(f64, Point2D, Point2D)> {
        if !poses[spec.hub_idx].placed || !poses[spec.cap_idx].placed {
            return None;
        }
        let hub_geom = &geoms[spec.hub_idx];
        let cap_geom = &geoms[spec.cap_idx];
        let hub_pts: Vec<Point2D> = if spec.hub_pads.is_empty() {
            vec![Point2D::new(poses[spec.hub_idx].u, poses[spec.hub_idx].v)]
        } else {
            spec.hub_pads
                .iter()
                .filter_map(|&pi| hub_geom.pad_centers.get(pi).copied())
                .collect()
        };
        let cap_pts: Vec<Point2D> = if spec.cap_pads.is_empty() {
            vec![Point2D::new(poses[spec.cap_idx].u, poses[spec.cap_idx].v)]
        } else {
            spec.cap_pads
                .iter()
                .filter_map(|&pi| cap_geom.pad_centers.get(pi).copied())
                .collect()
        };
        if hub_pts.is_empty() || cap_pts.is_empty() {
            return None;
        }
        // Back-side placement adds board thickness via-barrel inductance penalty (~0.45 * thickness)
        let z_extra = if poses[spec.hub_idx].side != poses[spec.cap_idx].side {
            0.35
        } else {
            0.0
        };
        let mut best = (hub_pts[0].dist(cap_pts[0]), hub_pts[0], cap_pts[0]);
        for &hp in &hub_pts {
            for &cp in &cap_pts {
                let d = hp.dist(cp);
                if d < best.0 {
                    best = (d, hp, cp);
                }
            }
        }
        Some((best.0 + z_extra, best.1, best.2))
    }

    pub(super) fn decouple_cost(
        &self,
        di: usize,
        poses: &[CompPose],
        geoms: &[CompGeomCache],
    ) -> f64 {
        let spec = &self.decouples[di];
        let Some((dist, _, _)) = self.decouple_distance(spec, poses, geoms) else {
            return 0.0;
        };
        let mut cost = 2.0 * dist;
        let safe_limit = (spec.limit_mm - 0.05).max(0.1);
        if dist > safe_limit {
            let excess = dist - safe_limit;
            cost += 14_000.0 + 6_000.0 * excess + 1_500.0 * excess * excess;
        }
        cost
    }

    pub(super) fn total_cost(&self, poses: &[CompPose], geoms: &[CompGeomCache]) -> f64 {
        let mut cost = self.total_hpwl(poses, geoms);
        for gi in 0..self.module_groups.len() {
            cost += self.group_pull(gi, poses);
        }
        for di in 0..self.decouples.len() {
            cost += self.decouple_cost(di, poses, geoms);
        }
        for si in 0..self.sym_pairs.len() {
            cost += self.sym_pair_cost(si, poses);
        }
        for pi in 0..self.soft_proximities.len() {
            cost += self.soft_proximity_cost(pi, poses, geoms);
        }
        for ci in 0..self.signal_chains.len() {
            cost += self.signal_chain_cost(ci, poses);
        }
        for di in 0..self.pour_domains.len() {
            cost += self.pour_domain_cost(di, poses);
        }
        for bi in 0..self.pour_bridges.len() {
            cost += self.pour_bridge_cost(bi, poses);
        }
        if !self.chords.is_empty() {
            cost += CROSSING_PENALTY_WEIGHT * (self.total_chord_crossings(poses, geoms) as f64);
        }
        for i in 0..self.comps.len() {
            if poses[i].placed {
                cost += self.single_comp_boundary_penalty(i, poses[i], &geoms[i]);
            }
        }
        for i in 0..self.comps.len() {
            if !poses[i].placed {
                continue;
            }
            for j in (i + 1)..self.comps.len() {
                if !poses[j].placed {
                    continue;
                }
                cost += self.pair_overlap_penalty(i, poses[i], &geoms[i], j, poses[j], &geoms[j]);
            }
        }
        for bi in 0..self.unlocked_blocks.len() {
            cost += self.block_copper_boundary_penalty(bi, poses);
            for j in 0..self.comps.len() {
                cost += self.block_copper_vs_comp_penalty(bi, j, poses, geoms);
            }
        }
        cost
    }

    pub(super) fn build_comp_index(&self) -> CompIndex {
        let n = self.comps.len();
        let mut nets = vec![Vec::new(); n];
        for (ni, net) in self.nets.iter().enumerate() {
            let mut seen = BTreeSet::new();
            for &(ci, _) in &net.pads {
                if seen.insert(ci) {
                    nets[ci].push(ni);
                }
            }
        }
        let mut groups = vec![Vec::new(); n];
        for (gi, g) in self.module_groups.iter().enumerate() {
            for &ci in g {
                groups[ci].push(gi);
            }
        }
        let mut decouples = vec![Vec::new(); n];
        for (di, d) in self.decouples.iter().enumerate() {
            decouples[d.hub_idx].push(di);
            if d.cap_idx != d.hub_idx {
                decouples[d.cap_idx].push(di);
            }
        }
        let mut chords = vec![Vec::new(); n];
        for (chi, ch) in self.chords.iter().enumerate() {
            chords[ch.comp_a].push(chi);
            if ch.comp_b != ch.comp_a {
                chords[ch.comp_b].push(chi);
            }
        }
        let mut sym_pairs = vec![Vec::new(); n];
        for (si, sp) in self.sym_pairs.iter().enumerate() {
            sym_pairs[sp.comp_a].push(si);
            if sp.comp_b != sp.comp_a {
                sym_pairs[sp.comp_b].push(si);
            }
        }
        let mut soft_proximities = vec![Vec::new(); n];
        for (pi, sp) in self.soft_proximities.iter().enumerate() {
            soft_proximities[sp.anchor_idx].push(pi);
            if sp.target_idx != sp.anchor_idx {
                soft_proximities[sp.target_idx].push(pi);
            }
        }
        let mut chains = vec![Vec::new(); n];
        for (ci, ch) in self.signal_chains.iter().enumerate() {
            let mut seen = BTreeSet::new();
            for &node in &ch.nodes {
                if seen.insert(node) {
                    chains[node].push(ci);
                }
            }
        }
        let mut pour_domains = vec![Vec::new(); n];
        for (di, dom) in self.pour_domains.iter().enumerate() {
            for &ci in dom {
                pour_domains[ci].push(di);
            }
        }
        let mut pour_bridges = vec![Vec::new(); n];
        for (bi, pb) in self.pour_bridges.iter().enumerate() {
            let mut seen = BTreeSet::new();
            if seen.insert(pb.bridge_idx) {
                pour_bridges[pb.bridge_idx].push(bi);
            }
            for &ci in pb.domain_a.iter().chain(pb.domain_b.iter()) {
                if seen.insert(ci) {
                    pour_bridges[ci].push(bi);
                }
            }
        }
        CompIndex {
            nets,
            groups,
            decouples,
            chords,
            sym_pairs,
            soft_proximities,
            chains,
            pour_domains,
            pour_bridges,
        }
    }

    /// Exact local cost delta term using [`SpatialGrid2D`] when provided, or direct scan when `None`.
    /// Satisfies `total_cost(new) - total_cost(old) == local_cost(set, new) - local_cost(set, old)`.
    pub(super) fn local_cost(
        &self,
        index: &CompIndex,
        spatial: Option<&SpatialGrid2D>,
        set: &[usize],
        poses: &[CompPose],
        geoms: &[CompGeomCache],
    ) -> f64 {
        let mut nets = BTreeSet::new();
        let mut groups = BTreeSet::new();
        let mut decs = BTreeSet::new();
        let mut touched_chords = BTreeSet::new();
        let mut touched_sym = BTreeSet::new();
        let mut touched_prox = BTreeSet::new();
        let mut touched_chains = BTreeSet::new();
        let mut touched_domains = BTreeSet::new();
        let mut touched_bridges = BTreeSet::new();
        for &i in set {
            nets.extend(index.nets[i].iter().copied());
            groups.extend(index.groups[i].iter().copied());
            decs.extend(index.decouples[i].iter().copied());
            touched_chords.extend(index.chords[i].iter().copied());
            touched_sym.extend(index.sym_pairs[i].iter().copied());
            touched_prox.extend(index.soft_proximities[i].iter().copied());
            touched_chains.extend(index.chains[i].iter().copied());
            touched_domains.extend(index.pour_domains[i].iter().copied());
            touched_bridges.extend(index.pour_bridges[i].iter().copied());
        }

        let mut cost = 0.0;
        for ni in nets {
            cost += self.net_hpwl(ni, poses, geoms);
        }
        for gi in groups {
            cost += self.group_pull(gi, poses);
        }
        for di in decs {
            cost += self.decouple_cost(di, poses, geoms);
        }
        for si in touched_sym {
            cost += self.sym_pair_cost(si, poses);
        }
        for pi in touched_prox {
            cost += self.soft_proximity_cost(pi, poses, geoms);
        }
        for ci in touched_chains {
            cost += self.signal_chain_cost(ci, poses);
        }
        for di in touched_domains {
            cost += self.pour_domain_cost(di, poses);
        }
        for bi in touched_bridges {
            cost += self.pour_bridge_cost(bi, poses);
        }

        if !touched_chords.is_empty() {
            let mut cross_cnt = 0usize;
            for &c1 in &touched_chords {
                for c2 in 0..self.chords.len() {
                    if c2 == c1 {
                        continue;
                    }
                    if touched_chords.contains(&c2) && c2 < c1 {
                        continue;
                    }
                    if self.chords_cross(c1, c2, poses, geoms) {
                        cross_cnt += 1;
                    }
                }
            }
            cost += CROSSING_PENALTY_WEIGHT * (cross_cnt as f64);
        }

        let mut cand_buf = Vec::new();
        for (k, &i) in set.iter().enumerate() {
            if !poses[i].placed {
                continue;
            }
            cost += self.single_comp_boundary_penalty(i, poses[i], &geoms[i]);

            if let Some(grid) = spatial {
                grid.query_candidates(geoms[i].query_bbox, &mut cand_buf);
                for &j in &cand_buf {
                    if j == i || !poses[j].placed {
                        continue;
                    }
                    if let Some(pos_j) = set.iter().position(|&s| s == j) {
                        if pos_j < k {
                            continue;
                        }
                    }
                    cost +=
                        self.pair_overlap_penalty(i, poses[i], &geoms[i], j, poses[j], &geoms[j]);
                }
            } else {
                for j in 0..self.comps.len() {
                    if j == i || !poses[j].placed {
                        continue;
                    }
                    if let Some(pos_j) = set.iter().position(|&s| s == j) {
                        if pos_j < k {
                            continue;
                        }
                    }
                    cost +=
                        self.pair_overlap_penalty(i, poses[i], &geoms[i], j, poses[j], &geoms[j]);
                }
            }
        }
        // Exact block internal copper cost delta (both when a block moves AND when a non-member moves)
        if !self.unlocked_blocks.is_empty() {
            let mut moved_blocks: BTreeSet<usize> = BTreeSet::new();
            for &i in set {
                if let Some(bi) = self.comps[i].block_idx {
                    moved_blocks.insert(bi);
                }
            }
            for &bi in &moved_blocks {
                cost += self.block_copper_boundary_penalty(bi, poses);
                for j in 0..self.comps.len() {
                    cost += self.block_copper_vs_comp_penalty(bi, j, poses, geoms);
                }
            }
            for bi in 0..self.unlocked_blocks.len() {
                if moved_blocks.contains(&bi) {
                    continue;
                }
                for &i in set {
                    cost += self.block_copper_vs_comp_penalty(bi, i, poses, geoms);
                }
            }
        }
        cost
    }
}

fn polygon_abs_area(poly: &[(f64, f64)]) -> f64 {
    if poly.len() < 3 {
        return 1.0;
    }
    let mut sum = 0.0;
    for i in 0..poly.len() {
        let a = poly[i];
        let b = poly[(i + 1) % poly.len()];
        sum += a.0 * b.1 - b.0 * a.1;
    }
    (0.5 * sum).abs().max(0.01)
}

pub(super) fn compute_board_hpwl(board: &BoardState) -> f64 {
    let mut pad_map: BTreeMap<(String, String), Point2D> = BTreeMap::new();
    let mut ref_pad_map: BTreeMap<(String, String), (String, Point2D)> = BTreeMap::new();
    let mut net_pads: BTreeMap<String, BTreeMap<(String, String), Point2D>> = BTreeMap::new();
    for comp in &board.components {
        for wp in board.component_world_pads(comp) {
            pad_map.insert((comp.path.clone(), wp.pad_number.clone()), wp.center);
            if !comp.refdes.is_empty() {
                ref_pad_map.insert(
                    (comp.refdes.clone(), wp.pad_number.clone()),
                    (comp.path.clone(), wp.center),
                );
            }
            if let Some(net) = wp.net {
                net_pads
                    .entry(net)
                    .or_default()
                    .insert((comp.path.clone(), wp.pad_number.clone()), wp.center);
            }
        }
    }

    let mut total = 0.0;
    for net in &board.nets {
        if net.role == NetRole::Pour {
            continue;
        }
        let mut pts_map = net_pads.remove(&net.name).unwrap_or_default();
        for pref in &net.pads {
            if let Some(&pt) = pad_map.get(&(pref.component_path.clone(), pref.pad_number.clone()))
            {
                pts_map
                    .entry((pref.component_path.clone(), pref.pad_number.clone()))
                    .or_insert(pt);
            } else if let Some((cpath, pt)) =
                ref_pad_map.get(&(pref.component_ref.clone(), pref.pad_number.clone()))
            {
                pts_map
                    .entry((cpath.clone(), pref.pad_number.clone()))
                    .or_insert(*pt);
            }
        }
        if pts_map.len() >= 2 {
            let pts: Vec<Point2D> = pts_map.into_values().collect();
            if let Some(r) = Rect2D::from_points(&pts) {
                total += r.width() + r.height();
            }
        }
    }
    round4(total)
}

fn is_back_eligible_passive(
    board: &BoardState,
    comp: &ComponentInstance,
    pad_count: usize,
    has_thru_hole: bool,
    courtyard_area: f64,
) -> bool {
    if !board.footprints.contains_key(&comp.footprint_id)
        || pad_count != 2
        || has_thru_hole
        || courtyard_area > 12.0
    {
        return false;
    }
    let prefix: String = comp
        .refdes
        .trim()
        .chars()
        .take_while(|c| c.is_ascii_alphabetic())
        .collect::<String>()
        .to_ascii_uppercase();
    if !matches!(prefix.as_str(), "R" | "C" | "L" | "FB" | "RN" | "CB") {
        return false;
    }
    let fp_upper = comp.footprint_id.to_ascii_uppercase();
    if fp_upper.contains("ELEC")
        || fp_upper.contains("THT")
        || fp_upper.contains("SWITCH")
        || fp_upper.contains("CONN")
        || fp_upper.contains("LED")
        || fp_upper.contains("DIODE")
        || fp_upper.contains("XTAL")
        || fp_upper.contains("CRYSTAL")
        || fp_upper.contains("TESTPOINT")
    {
        return false;
    }
    true
}

pub(super) fn build_solver_ctx(
    board: &BoardState,
    cfg: &AutoPlaceConfig,
) -> Result<(SolverCtx, Vec<CompPose>), PlaceError> {
    let patterns = if cfg.component_patterns.is_empty() {
        vec!["*".to_string()]
    } else {
        cfg.component_patterns.clone()
    };
    let selected_paths = board.select_components(&patterns);
    let is_wildcard_all = patterns.len() == 1 && patterns[0].trim() == "*";
    if selected_paths.is_empty() && !is_wildcard_all && !board.components.is_empty() {
        return Err(PlaceError::instance_not_found(&patterns.join(", ")));
    }
    let selected_set: BTreeSet<&str> = selected_paths.iter().map(String::as_str).collect();

    let mut path_to_idx: BTreeMap<String, usize> = BTreeMap::new();
    let mut ref_to_idx: BTreeMap<String, usize> = BTreeMap::new();
    for (idx, comp) in board.components.iter().enumerate() {
        path_to_idx.insert(comp.path.clone(), idx);
        if !comp.refdes.is_empty() {
            ref_to_idx.insert(comp.refdes.clone(), idx);
        }
    }

    // Identify unlocked RelocatableBlocks whose members are all selected, placed, and unlocked.
    // Also identify unlocked blocks whose members are all unplaced (no rigid relative layout yet).
    let mut movable_block_ids: BTreeSet<String> = BTreeSet::new();
    let mut unplaced_unlocked_block_ids: BTreeSet<String> = BTreeSet::new();
    for (bid, blk) in &board.blocks {
        if blk.locked || blk.members.is_empty() {
            continue;
        }
        let all_selected_unlocked = blk.members.iter().all(|m| {
            path_to_idx.get(m).is_some_and(|&ci| {
                let c = &board.components[ci];
                selected_set.contains(c.path.as_str())
                    && !matches!(c.constraint, PlacementConstraint::Locked)
            })
        });
        if !all_selected_unlocked {
            continue;
        }
        let all_placed = blk.members.iter().all(|m| {
            path_to_idx
                .get(m)
                .is_some_and(|&ci| board.components[ci].placement.is_some())
        });
        let none_placed = blk.members.iter().all(|m| {
            path_to_idx
                .get(m)
                .is_some_and(|&ci| board.components[ci].placement.is_none())
        });
        if all_placed && !cfg.only_unplaced {
            movable_block_ids.insert(bid.clone());
        } else if none_placed {
            unplaced_unlocked_block_ids.insert(bid.clone());
        }
    }
    let movable_block_order: BTreeMap<String, usize> = movable_block_ids
        .iter()
        .enumerate()
        .map(|(bi, bid)| (bid.clone(), bi))
        .collect();

    let mut comps = Vec::with_capacity(board.components.len());
    let mut poses = Vec::with_capacity(board.components.len());
    let mut movable_indices = Vec::new();
    let mut total_area = 0.0;

    for (idx, comp) in board.components.iter().enumerate() {
        let (
            local_courtyard,
            local_opp_obstacles,
            local_pads,
            local_pad_thru_hole,
            local_pad_radii,
            local_pad_nets,
            pad_num_to_idx,
            has_thru_hole,
        ) = if let Some(fp) = board.footprints.get(&comp.footprint_id) {
            let lc = fp.local_courtyard_polygon();
            let has_th = fp.pads.iter().any(|p| p.kind != PadKind::Smd);
            let has_explicit_back_crtyd = fp.raw_kicad_mod.as_deref().is_some_and(|raw| {
                raw.contains("\"B.CrtYd\"")
                    || raw.contains(" B.CrtYd)")
                    || raw.contains("\"B.Courtyard\"")
            });
            let mut opp = Vec::new();
            if has_explicit_back_crtyd {
                opp.push(lc.clone());
            } else {
                for p in &fp.pads {
                    let touches_opp_or_drill =
                        p.drill_mm.is_some() || p.layers.iter().any(|l| l == "*.Cu" || l == "B.Cu");
                    if touches_opp_or_drill {
                        let d_mm = p.drill_mm.unwrap_or(0.0);
                        let hw = p.size_w.max(d_mm) * 0.5 + 0.20;
                        let hh = p.size_h.max(d_mm) * 0.5 + 0.20;
                        let rad = p.local_angle_deg.to_radians();
                        let (s, c) = rad.sin_cos();
                        let corners = [(-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh)];
                        opp.push(
                            corners
                                .into_iter()
                                .map(|(dx, dy)| {
                                    (p.local_x + dx * c - dy * s, p.local_y + dx * s + dy * c)
                                })
                                .collect(),
                        );
                    }
                }
            }
            let mut lp = Vec::with_capacity(fp.pads.len());
            let mut lp_th = Vec::with_capacity(fp.pads.len());
            let mut lp_r = Vec::with_capacity(fp.pads.len());
            let mut lp_nets = Vec::with_capacity(fp.pads.len());
            let mut pmap = BTreeMap::new();
            for (pi, p) in fp.pads.iter().enumerate() {
                lp.push((p.local_x, p.local_y));
                lp_th.push(p.kind != PadKind::Smd || p.drill_mm.is_some());
                let d_mm = p.drill_mm.unwrap_or(0.0);
                lp_r.push(0.5 * p.size_w.max(p.size_h).max(d_mm));
                lp_nets.push(comp.net_for_pad(&p.number).map(str::to_string));
                pmap.insert(p.number.clone(), pi);
            }
            (lc, opp, lp, lp_th, lp_r, lp_nets, pmap, has_th)
        } else {
            let lc = vec![(-0.5, -0.5), (0.5, -0.5), (0.5, 0.5), (-0.5, 0.5)];
            let mut lp = Vec::new();
            let mut lp_th = Vec::new();
            let mut lp_r = Vec::new();
            let mut lp_nets = Vec::new();
            let mut pmap = BTreeMap::new();
            for (pi, p) in comp.pads.iter().enumerate() {
                lp.push((0.0, 0.0));
                lp_th.push(false);
                lp_r.push(0.25);
                lp_nets.push(p.net.clone());
                pmap.insert(p.pad_number.clone(), pi);
            }
            (lc, Vec::new(), lp, lp_th, lp_r, lp_nets, pmap, false)
        };

        let courtyard_area = polygon_abs_area(&local_courtyard);
        let approx_radius = (courtyard_area / std::f64::consts::PI).sqrt().max(0.45);
        total_area += courtyard_area;
        let pad_count = local_pads.len().max(comp.pads.len());
        let is_passive_2pin =
            is_back_eligible_passive(board, comp, pad_count, has_thru_hole, courtyard_area);

        let is_locked = matches!(comp.constraint, PlacementConstraint::Locked);
        let skip_placed = cfg.only_unplaced && comp.placement.is_some();
        let block_idx = comp
            .block_id
            .as_ref()
            .and_then(|bid| movable_block_order.get(bid).copied());
        let in_frozen_block = comp.block_id.as_ref().is_some_and(|bid| {
            board.blocks.contains_key(bid)
                && !movable_block_ids.contains(bid)
                && !unplaced_unlocked_block_ids.contains(bid)
        });
        let movable = selected_set.contains(comp.path.as_str())
            && !is_locked
            && !in_frozen_block
            && !skip_placed;

        if movable {
            movable_indices.push(idx);
        }

        let can_flip_side = movable
            && block_idx.is_none()
            && !matches!(comp.constraint, PlacementConstraint::SlideSegment { .. })
            && match cfg.sides {
                SidePolicy::Front => false,
                SidePolicy::PassivesBack => is_passive_2pin,
                SidePolicy::Both => true,
            };

        let pose = if let Some(pl) = comp.placement {
            let slide_t = if let PlacementConstraint::SlideSegment { a, b, .. } = comp.constraint {
                pl.position().project_onto_segment(a, b).1
            } else {
                0.5
            };
            let side = if cfg.sides == SidePolicy::Front
                && movable
                && block_idx.is_none()
                && !matches!(comp.constraint, PlacementConstraint::SlideSegment { .. })
            {
                ComponentSide::Front
            } else {
                pl.side
            };
            CompPose {
                placed: true,
                u: pl.u,
                v: pl.v,
                rot_deg: pl.rot_deg,
                side,
                slide_t,
            }
        } else {
            CompPose {
                placed: false,
                u: 0.0,
                v: 0.0,
                rot_deg: 0.0,
                side: ComponentSide::Front,
                slide_t: 0.5,
            }
        };

        comps.push(CompStatic {
            path: comp.path.clone(),
            hierarchy_prefix: comp.hierarchy_prefix().to_string(),
            constraint: comp.constraint.clone(),
            movable,
            can_flip_side,
            block_id: if block_idx.is_some() {
                comp.block_id.clone()
            } else {
                None
            },
            block_idx,
            pad_count,
            has_thru_hole,
            local_courtyard,
            local_opp_obstacles,
            courtyard_area,
            approx_radius,
            local_pads,
            local_pad_thru_hole,
            local_pad_radii,
            local_pad_nets,
            pad_num_to_idx,
        });
        poses.push(pose);
    }

    let mut unlocked_blocks = Vec::new();
    for bid in &movable_block_ids {
        if let Some(blk) = board.blocks.get(bid) {
            let mut members = Vec::new();
            let mut member_set = BTreeSet::new();
            for m in &blk.members {
                if let Some(&ci) = path_to_idx.get(m) {
                    let p = poses[ci];
                    members.push((ci, p.u, p.v, p.rot_deg, p.side));
                    member_set.insert(ci);
                }
            }
            let local_tracks: Vec<BlockLocalTrack> = board
                .tracks
                .iter()
                .filter(|t| matches!(&t.provenance, Provenance::Block { id } if id == bid))
                .map(|t| BlockLocalTrack {
                    is_front: t.layer == "F.Cu",
                    is_back: t.layer == "B.Cu",
                    width_mm: t.width_mm,
                    rel_start: Point2D::new(t.start.u - blk.anchor.u, t.start.v - blk.anchor.v),
                    rel_end: Point2D::new(t.end.u - blk.anchor.u, t.end.v - blk.anchor.v),
                })
                .collect();
            let local_vias: Vec<BlockLocalVia> = board
                .vias
                .iter()
                .filter(|v| matches!(&v.provenance, Provenance::Block { id } if id == bid))
                .map(|v| BlockLocalVia {
                    diameter_mm: v.diameter_mm,
                    spans_front: board.via_spans_layer(v, "F.Cu"),
                    spans_back: board.via_spans_layer(v, "B.Cu"),
                    rel_at: Point2D::new(v.at.u - blk.anchor.u, v.at.v - blk.anchor.v),
                })
                .collect();
            unlocked_blocks.push(UnlockedBlockSpec {
                id: bid.clone(),
                orig_anchor: blk.anchor,
                orig_rot_deg: blk.rot_deg,
                members,
                member_set,
                local_tracks,
                local_vias,
            });
        }
    }

    // Pre-identify circuit-critical nets & crystal/resonator components for criticality weighting (#25)
    let mut diffpair_nets: BTreeSet<String> = BTreeSet::new();
    for dp in &board.rules.diffpairs {
        diffpair_nets.insert(dp.pos_net.clone());
        diffpair_nets.insert(dp.neg_net.clone());
    }
    let mut max_len_nets: BTreeMap<String, f64> = BTreeMap::new();
    for ml in &board.rules.max_lengths {
        for n in board.select_nets(&ml.nets) {
            max_len_nets
                .entry(n)
                .and_modify(|v| *v = v.min(ml.max_length_mm))
                .or_insert(ml.max_length_mm);
        }
    }
    let mut skew_nets: BTreeSet<String> = BTreeSet::new();
    for sg in &board.rules.skew_groups {
        for n in board.select_nets(&sg.nets) {
            skew_nets.insert(n);
        }
    }
    let is_crystal_comp = |ci: usize| -> bool {
        let comp = &board.components[ci];
        let pc = comps[ci].pad_count;
        if !(2..=4).contains(&pc) {
            return false;
        }
        let pfx: String = comp
            .refdes
            .trim()
            .chars()
            .take_while(|c| c.is_ascii_alphabetic())
            .collect::<String>()
            .to_ascii_uppercase();
        let fp_u = comp.footprint_id.to_ascii_uppercase();
        let mod_u = comp.module_name.to_ascii_uppercase();
        matches!(pfx.as_str(), "Y" | "X" | "XTAL")
            || fp_u.contains("CRYSTAL")
            || fp_u.contains("XTAL")
            || fp_u.contains("RESONATOR")
            || mod_u.contains("CRYSTAL")
            || mod_u.contains("XTAL")
    };
    let crystal_indices: BTreeSet<usize> =
        (0..comps.len()).filter(|&ci| is_crystal_comp(ci)).collect();
    let default_w = board.rules.default_netclass.track_width_mm;

    // Build net bindings & signal chords (capped to keep incremental crossing evaluation sub-microsecond)
    let mut nets = Vec::new();
    let mut net_names_by_idx: Vec<String> = Vec::new();
    let mut chords = Vec::new();
    let mut neighbor_weights: Vec<BTreeMap<usize, f64>> = vec![BTreeMap::new(); comps.len()];
    let mut comp_non_pour_nets: Vec<Vec<(usize, String)>> = vec![Vec::new(); comps.len()];

    for net in &board.nets {
        if net.role == NetRole::Pour {
            continue;
        }
        let mut pad_set: BTreeSet<(usize, usize)> = BTreeSet::new();
        for pref in &net.pads {
            let ci_opt = path_to_idx
                .get(&pref.component_path)
                .or_else(|| ref_to_idx.get(&pref.component_ref))
                .copied();
            if let Some(ci) = ci_opt {
                if let Some(&pi) = comps[ci].pad_num_to_idx.get(&pref.pad_number) {
                    pad_set.insert((ci, pi));
                } else if comps[ci].local_pads.is_empty() {
                    pad_set.insert((ci, 0));
                }
            }
        }
        for (ci, comp) in board.components.iter().enumerate() {
            for binding in &comp.pads {
                if binding.net.as_deref() == Some(net.name.as_str()) {
                    if let Some(&pi) = comps[ci].pad_num_to_idx.get(&binding.pad_number) {
                        pad_set.insert((ci, pi));
                    } else if comps[ci].local_pads.is_empty() {
                        pad_set.insert((ci, 0));
                    }
                }
            }
        }
        if pad_set.len() >= 2 {
            let pads: Vec<(usize, usize)> = pad_set.into_iter().collect();
            let touches_crystal =
                pads.len() <= 4 && pads.iter().any(|&(ci, _)| crystal_indices.contains(&ci));
            let eff_w = board.rules.effective_width(net);
            let hpwl_weight = if touches_crystal {
                5.0
            } else if diffpair_nets.contains(&net.name) {
                4.0
            } else if let Some(&ml) = max_len_nets.get(&net.name) {
                if ml <= 15.0 {
                    4.5
                } else {
                    3.5
                }
            } else if skew_nets.contains(&net.name) {
                2.5
            } else if net.role == NetRole::Power && pads.len() >= 8 {
                0.85
            } else if net.role == NetRole::Power || eff_w > default_w * 1.4 || net.current.is_some()
            {
                2.2
            } else if pads.len() == 2 {
                1.15
            } else {
                1.0
            };

            let weight = 1.0 / ((pads.len() - 1) as f64).max(1.0);
            for i in 0..pads.len() {
                for j in (i + 1)..pads.len() {
                    let a = pads[i].0;
                    let b = pads[j].0;
                    if a != b {
                        *neighbor_weights[a].entry(b).or_insert(0.0) += weight * hpwl_weight;
                        *neighbor_weights[b].entry(a).or_insert(0.0) += weight * hpwl_weight;
                    }
                }
            }
            let net_idx = nets.len();
            let mut seen_c = BTreeSet::new();
            for &(ci, _) in &pads {
                if seen_c.insert(ci) {
                    comp_non_pour_nets[ci].push((net_idx, net.name.clone()));
                }
            }
            if net.role == NetRole::Signal && pads.len() <= 6 && chords.len() < 1200 {
                let all_placed_for_mst = pads.iter().all(|&(ci, _)| poses[ci].placed);
                if all_placed_for_mst && pads.len() > 2 {
                    let pts: Vec<Point2D> = pads
                        .iter()
                        .map(|&(ci, pi)| {
                            let pl = Placement {
                                u: poses[ci].u,
                                v: poses[ci].v,
                                rot_deg: poses[ci].rot_deg,
                                side: poses[ci].side,
                            };
                            let (lx, ly) =
                                comps[ci].local_pads.get(pi).copied().unwrap_or((0.0, 0.0));
                            pl.local_to_board(lx, ly)
                        })
                        .collect();
                    for (ia, ib, _) in mst_edges(&pts) {
                        let (ca, pa) = pads[ia];
                        let (cb, pb) = pads[ib];
                        if ca != cb {
                            chords.push(SignalChord {
                                net_idx,
                                comp_a: ca,
                                pad_a: pa,
                                comp_b: cb,
                                pad_b: pb,
                            });
                        }
                    }
                } else {
                    for k in 0..(pads.len() - 1) {
                        let (ca, pa) = pads[k];
                        let (cb, pb) = pads[k + 1];
                        if ca != cb {
                            chords.push(SignalChord {
                                net_idx,
                                comp_a: ca,
                                pad_a: pa,
                                comp_b: cb,
                                pad_b: pb,
                            });
                        }
                    }
                }
            }
            nets.push(NetBinding {
                pads,
                weight,
                hpwl_weight,
            });
            net_names_by_idx.push(net.name.clone());
        }
    }

    let CircuitConstraints {
        sym_pairs,
        soft_proximities,
        signal_chains,
        pour_domains,
        pour_bridges,
    } = extract_circuit_constraints(
        board,
        &comps,
        &nets,
        &comp_non_pour_nets,
        &crystal_indices,
        &path_to_idx,
        &ref_to_idx,
        &mut neighbor_weights,
    );
    let _ = net_names_by_idx;

    let comp_neighbors: Vec<Vec<(usize, f64)>> = neighbor_weights
        .into_iter()
        .map(|m| m.into_iter().collect())
        .collect();

    let mut mod_map: BTreeMap<String, Vec<usize>> = BTreeMap::new();
    for (idx, cs) in comps.iter().enumerate() {
        if !cs.hierarchy_prefix.is_empty() {
            mod_map
                .entry(cs.hierarchy_prefix.clone())
                .or_default()
                .push(idx);
        }
    }
    let module_groups: Vec<Vec<usize>> = mod_map.into_values().filter(|g| g.len() >= 2).collect();

    let mut decouples = Vec::new();
    for group in &board.nearby_groups {
        let Some(&hub_idx) = path_to_idx
            .get(&group.hub_path)
            .or_else(|| ref_to_idx.get(&group.hub_path))
        else {
            continue;
        };
        let hub_comp = &board.components[hub_idx];
        let limit_mm = group
            .max_distance_mm
            .unwrap_or(board.rules.default_decouple_max_mm);

        for member_id in &group.members {
            let Some(&cap_idx) = path_to_idx
                .get(member_id)
                .or_else(|| ref_to_idx.get(member_id))
            else {
                continue;
            };
            if cap_idx == hub_idx {
                continue;
            }
            let cap_comp = &board.components[cap_idx];
            let (_, hub_nums, cap_nums) =
                resolve_nearby_pad_numbers(board, group, hub_comp, cap_comp);

            let resolve_indices = |ci: usize, nums: &[String]| -> Vec<usize> {
                let mut out: Vec<usize> = nums
                    .iter()
                    .filter_map(|n| comps[ci].pad_num_to_idx.get(n).copied())
                    .collect();
                if out.is_empty() && !comps[ci].local_pads.is_empty() {
                    out.extend(0..comps[ci].local_pads.len());
                }
                out
            };

            decouples.push(DecoupleSpec {
                hub_idx,
                cap_idx,
                hub_pads: resolve_indices(hub_idx, &hub_nums),
                cap_pads: resolve_indices(cap_idx, &cap_nums),
                limit_mm,
            });
        }
    }

    let has_outline = !board.outline.outer.is_empty();
    let (outer_poly, outer_bbox) = if has_outline {
        let poly = board.outline.outer.discretize(0.05);
        let bbox = Rect2D::from_points(&poly).unwrap_or_else(|| Rect2D::new(0.0, 0.0, 60.0, 40.0));
        (poly, bbox)
    } else {
        let span = (total_area.sqrt() * 3.0).max(40.0);
        let mut fixed_pts = Vec::new();
        for p in &poses {
            if p.placed {
                fixed_pts.push(Point2D::new(p.u, p.v));
            }
        }
        let center = Rect2D::from_points(&fixed_pts)
            .map_or_else(|| Point2D::new(span * 0.5, span * 0.5), Rect2D::center);
        let bbox = Rect2D::new(
            center.u - span * 0.5,
            center.v - span * 0.5,
            center.u + span * 0.5,
            center.v + span * 0.5,
        );
        (bbox.to_polygon(), bbox)
    };

    let cutouts: Vec<(Vec<Point2D>, Rect2D)> = board
        .outline
        .cutouts
        .iter()
        .filter_map(|c| {
            let poly = c.discretize(0.05);
            if poly.len() >= 3 {
                let bbox = Rect2D::from_points(&poly)?;
                Some((poly, bbox))
            } else {
                None
            }
        })
        .collect();

    let keepouts: Vec<KeepoutObstacle> = board
        .keepouts
        .iter()
        .filter(|k| k.forbid_footprints && k.polygon.len() >= 3)
        .filter_map(|k| {
            let bbox = Rect2D::from_points(&k.polygon)?;
            Some(KeepoutObstacle {
                polygon: k.polygon.clone(),
                bbox,
                front: k.applies_to_layer("F.Cu"),
                back: k.applies_to_layer("B.Cu"),
            })
        })
        .collect();

    let locked_tracks: Vec<LockedTrackObstacle> = board
        .tracks
        .iter()
        .filter(|t| t.locked && (t.layer == "F.Cu" || t.layer == "B.Cu"))
        .map(|t| {
            let clr = board
                .find_net(&t.net)
                .map(|nd| board.rules.effective_clearance(nd))
                .unwrap_or(board.rules.min_clearance_mm);
            let hw = t.width_mm * 0.5;
            LockedTrackObstacle {
                net: t.net.clone(),
                is_front: t.layer == "F.Cu",
                is_back: t.layer == "B.Cu",
                start: t.start,
                end: t.end,
                half_width_mm: hw,
                clearance_mm: clr,
                bbox: Rect2D::new(t.start.u, t.start.v, t.end.u, t.end.v).expand(hw),
            }
        })
        .collect();

    let locked_vias: Vec<LockedViaObstacle> = board
        .vias
        .iter()
        .filter(|v| v.locked)
        .map(|v| {
            let clr = board
                .find_net(&v.net)
                .map(|nd| board.rules.effective_clearance(nd))
                .unwrap_or(board.rules.min_clearance_mm);
            let r = v.diameter_mm * 0.5;
            LockedViaObstacle {
                net: v.net.clone(),
                spans_front: board.via_spans_layer(v, "F.Cu"),
                spans_back: board.via_spans_layer(v, "B.Cu"),
                at: v.at,
                radius_mm: r,
                clearance_mm: clr,
                bbox: Rect2D::new(v.at.u - r, v.at.v - r, v.at.u + r, v.at.v + r),
            }
        })
        .collect();

    // Build straight corridors for differential pairs whose endpoints are all fixed & placed (#37).
    let mut fixed_dp_corridors: Vec<FixedDiffPairCorridor> = Vec::new();
    for dp in &board.rules.diffpairs {
        let mut comp_pts: BTreeMap<usize, Vec<Point2D>> = BTreeMap::new();
        let mut all_fixed = true;
        for (ci, comp) in comps.iter().enumerate() {
            let hits_dp = comp.local_pad_nets.iter().any(|n| {
                n.as_deref() == Some(dp.pos_net.as_str())
                    || n.as_deref() == Some(dp.neg_net.as_str())
            });
            if !hits_dp {
                continue;
            }
            if comp.movable || !poses[ci].placed {
                all_fixed = false;
                break;
            }
            let pl = board.components[ci].placement.unwrap();
            let mut pts = Vec::new();
            for (pi, net_opt) in comp.local_pad_nets.iter().enumerate() {
                if net_opt.as_deref() == Some(dp.pos_net.as_str())
                    || net_opt.as_deref() == Some(dp.neg_net.as_str())
                {
                    let (lx, ly) = comp.local_pads[pi];
                    pts.push(pl.local_to_board(lx, ly));
                }
            }
            if !pts.is_empty() {
                comp_pts.insert(ci, pts);
            }
        }
        if !all_fixed || comp_pts.len() < 2 {
            continue;
        }
        let centroids: Vec<Point2D> = comp_pts
            .values()
            .map(|pts| {
                let n = pts.len() as f64;
                Point2D::new(
                    pts.iter().map(|p| p.u).sum::<f64>() / n,
                    pts.iter().map(|p| p.v).sum::<f64>() / n,
                )
            })
            .collect();
        // Pick the farthest pair of fixed endpoint centroids as the main corridor axis.
        let mut best_pair = (centroids[0], centroids[1], 0.0_f64);
        for i in 0..centroids.len() {
            for j in (i + 1)..centroids.len() {
                let d = centroids[i].dist(centroids[j]);
                if d > best_pair.2 {
                    best_pair = (centroids[i], centroids[j], d);
                }
            }
        }
        if best_pair.2 > 1.0 {
            let hw = dp.width_mm + 0.5 * dp.gap_mm + board.rules.min_clearance_mm + 0.35;
            let bb = Rect2D::new(best_pair.0.u, best_pair.0.v, best_pair.1.u, best_pair.1.v)
                .expand(hw + 1.0);
            fixed_dp_corridors.push(FixedDiffPairCorridor {
                pos_net: dp.pos_net.clone(),
                neg_net: dp.neg_net.clone(),
                start: best_pair.0,
                end: best_pair.1,
                half_width_mm: hw,
                bbox: bb,
            });
        }
    }

    let default_pitch_mm = (board
        .rules
        .default_netclass
        .track_width_mm
        .max(board.rules.min_track_width_mm)
        + board
            .rules
            .default_netclass
            .clearance_mm
            .max(board.rules.min_clearance_mm))
    .max(0.20);

    Ok((
        SolverCtx {
            comps,
            movable_indices,
            unlocked_blocks,
            nets,
            chords,
            comp_neighbors,
            module_groups,
            decouples,
            sym_pairs,
            soft_proximities,
            signal_chains,
            pour_domains,
            pour_bridges,
            has_outline,
            outer_poly,
            outer_bbox,
            cutouts,
            keepouts,
            locked_tracks,
            locked_vias,
            fixed_dp_corridors,
            channel_margin_mm: cfg.channel_margin_mm.max(0.0),
            crtyd_clearance_mm: board.rules.courtyard_clearance_mm.max(0.0),
            edge_clearance_mm: board.rules.edge_clearance_mm.max(0.0),
            min_clearance_mm: board.rules.min_clearance_mm.max(0.0),
            default_pitch_mm,
            copper_layers: board.stackup.copper_layers.len().max(1),
        },
        poses,
    ))
}
