use crate::auto_place::{AutoPlaceConfig, SidePolicy};
use crate::error::PlaceError;
use crate::validate::resolve_nearby_pad_numbers;
use kinection_model::geom::{
    point_in_polygon, polygon_contained_in, polygons_overlap, segments_properly_cross,
};
use kinection_model::spatial::{offset_polygon_outward, SpatialGrid2D};
use kinection_model::{
    normalize_angle_deg, round4, BoardState, ComponentSide, NetRole, PadKind, Placement,
    PlacementConstraint, Point2D, Rect2D,
};
use std::collections::{BTreeMap, BTreeSet};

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
    pub(super) pad_count: usize,
    pub(super) has_thru_hole: bool,
    pub(super) local_courtyard: Vec<(f64, f64)>,
    pub(super) local_opp_obstacles: Vec<Vec<(f64, f64)>>,
    pub(super) courtyard_area: f64,
    pub(super) approx_radius: f64,
    pub(super) local_pads: Vec<(f64, f64)>,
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

#[derive(Clone)]
pub(super) struct UnlockedBlockSpec {
    pub(super) id: String,
    pub(super) orig_anchor: Point2D,
    pub(super) orig_rot_deg: f64,
    /// `(comp_idx, orig_u, orig_v, orig_rot_deg, orig_side)`
    pub(super) members: Vec<(usize, f64, f64, f64, ComponentSide)>,
}

pub(super) struct CompIndex {
    pub(super) nets: Vec<Vec<usize>>,
    pub(super) groups: Vec<Vec<usize>>,
    pub(super) decouples: Vec<Vec<usize>>,
    pub(super) chords: Vec<Vec<usize>>,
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
    pub(super) has_outline: bool,
    pub(super) outer_poly: Vec<Point2D>,
    pub(super) outer_bbox: Rect2D,
    pub(super) cutouts: Vec<(Vec<Point2D>, Rect2D)>,
    pub(super) keepouts: Vec<KeepoutObstacle>,
    pub(super) channel_margin_mm: f64,
    pub(super) crtyd_clearance_mm: f64,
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
                    let dist_center = geom.true_bbox.center().dist(self.outer_bbox.center()) * 0.05;
                    penalty += 12_000.0 + 6_000.0 * (over_u + over_v + dist_center);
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
        let mask_a = if self.comps[ch.comp_a].has_thru_hole {
            3u8
        } else if poses[ch.comp_a].side == ComponentSide::Front {
            1u8
        } else {
            2u8
        };
        let mask_b = if self.comps[ch.comp_b].has_thru_hole {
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
            (u1 - u0) + (v1 - v0)
        } else {
            0.0
        }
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
        CompIndex {
            nets,
            groups,
            decouples,
            chords,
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
        for &i in set {
            nets.extend(index.nets[i].iter().copied());
            groups.extend(index.groups[i].iter().copied());
            decs.extend(index.decouples[i].iter().copied());
            touched_chords.extend(index.chords[i].iter().copied());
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
    let mut net_pts: BTreeMap<String, Vec<Point2D>> = BTreeMap::new();
    for comp in &board.components {
        for wp in board.component_world_pads(comp) {
            pad_map.insert((comp.path.clone(), wp.pad_number.clone()), wp.center);
            if !comp.refdes.is_empty() {
                pad_map.insert((comp.refdes.clone(), wp.pad_number.clone()), wp.center);
            }
            if let Some(net) = wp.net {
                net_pts.entry(net).or_default().push(wp.center);
            }
        }
    }

    let mut total = 0.0;
    for net in &board.nets {
        if net.role == NetRole::Pour {
            continue;
        }
        let mut pts = net_pts.remove(&net.name).unwrap_or_default();
        if pts.is_empty() {
            for pref in &net.pads {
                if let Some(&pt) = pad_map
                    .get(&(pref.component_path.clone(), pref.pad_number.clone()))
                    .or_else(|| pad_map.get(&(pref.component_ref.clone(), pref.pad_number.clone())))
                {
                    pts.push(pt);
                }
            }
        }
        if pts.len() >= 2 {
            if let Some(r) = Rect2D::from_points(&pts) {
                total += r.width() + r.height();
            }
        }
    }
    round4(total)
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
    let mut movable_block_ids: BTreeSet<String> = BTreeSet::new();
    for (bid, blk) in &board.blocks {
        if blk.locked || blk.members.is_empty() {
            continue;
        }
        let all_ok = blk.members.iter().all(|m| {
            path_to_idx.get(m).is_some_and(|&ci| {
                let c = &board.components[ci];
                selected_set.contains(c.path.as_str())
                    && !matches!(c.constraint, PlacementConstraint::Locked)
                    && !(cfg.only_unplaced && c.placement.is_some())
                    && c.placement.is_some()
            })
        });
        if all_ok {
            movable_block_ids.insert(bid.clone());
        }
    }

    let mut comps = Vec::with_capacity(board.components.len());
    let mut poses = Vec::with_capacity(board.components.len());
    let mut movable_indices = Vec::new();
    let mut total_area = 0.0;

    for (idx, comp) in board.components.iter().enumerate() {
        let (local_courtyard, local_opp_obstacles, local_pads, pad_num_to_idx, has_thru_hole) =
            if let Some(fp) = board.footprints.get(&comp.footprint_id) {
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
                        let touches_opp_or_drill = p.drill_mm.is_some()
                            || p.layers.iter().any(|l| l == "*.Cu" || l == "B.Cu");
                        if touches_opp_or_drill {
                            let hw = p.size_w * 0.5 + 0.20;
                            let hh = p.size_h * 0.5 + 0.20;
                            opp.push(vec![
                                (p.local_x - hw, p.local_y - hh),
                                (p.local_x + hw, p.local_y - hh),
                                (p.local_x + hw, p.local_y + hh),
                                (p.local_x - hw, p.local_y + hh),
                            ]);
                        }
                    }
                }
                let mut lp = Vec::with_capacity(fp.pads.len());
                let mut pmap = BTreeMap::new();
                for (pi, p) in fp.pads.iter().enumerate() {
                    lp.push((p.local_x, p.local_y));
                    pmap.insert(p.number.clone(), pi);
                }
                (lc, opp, lp, pmap, has_th)
            } else {
                let lc = vec![(-0.5, -0.5), (0.5, -0.5), (0.5, 0.5), (-0.5, 0.5)];
                let mut lp = Vec::new();
                let mut pmap = BTreeMap::new();
                for (pi, p) in comp.pads.iter().enumerate() {
                    lp.push((0.0, 0.0));
                    pmap.insert(p.pad_number.clone(), pi);
                }
                (lc, Vec::new(), lp, pmap, false)
            };

        let courtyard_area = polygon_abs_area(&local_courtyard);
        let approx_radius = (courtyard_area / std::f64::consts::PI).sqrt().max(0.45);
        total_area += courtyard_area;
        let pad_count = local_pads.len().max(comp.pads.len());
        let is_passive_2pin = pad_count <= 2 && !has_thru_hole;

        let is_locked = matches!(comp.constraint, PlacementConstraint::Locked);
        let skip_placed = cfg.only_unplaced && comp.placement.is_some();
        let in_frozen_block = comp
            .block_id
            .as_ref()
            .is_some_and(|bid| !movable_block_ids.contains(bid));
        let movable = selected_set.contains(comp.path.as_str())
            && !is_locked
            && !in_frozen_block
            && !skip_placed;

        if movable {
            movable_indices.push(idx);
        }

        let can_flip_side = movable
            && comp.block_id.is_none()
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
            CompPose {
                placed: true,
                u: pl.u,
                v: pl.v,
                rot_deg: pl.rot_deg,
                side: pl.side,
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
            block_id: comp.block_id.clone(),
            pad_count,
            has_thru_hole,
            local_courtyard,
            local_opp_obstacles,
            courtyard_area,
            approx_radius,
            local_pads,
            pad_num_to_idx,
        });
        poses.push(pose);
    }

    let mut unlocked_blocks = Vec::new();
    for bid in &movable_block_ids {
        if let Some(blk) = board.blocks.get(bid) {
            let mut members = Vec::new();
            for m in &blk.members {
                if let Some(&ci) = path_to_idx.get(m) {
                    let p = poses[ci];
                    members.push((ci, p.u, p.v, p.rot_deg, p.side));
                }
            }
            unlocked_blocks.push(UnlockedBlockSpec {
                id: bid.clone(),
                orig_anchor: blk.anchor,
                orig_rot_deg: blk.rot_deg,
                members,
            });
        }
    }

    // Build net bindings & signal chords (capped to keep incremental crossing evaluation sub-microsecond)
    let mut nets = Vec::new();
    let mut chords = Vec::new();
    let mut neighbor_weights: Vec<BTreeMap<usize, f64>> = vec![BTreeMap::new(); comps.len()];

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
                let pi = comps[ci]
                    .pad_num_to_idx
                    .get(&pref.pad_number)
                    .copied()
                    .unwrap_or(0);
                pad_set.insert((ci, pi));
            }
        }
        for (ci, comp) in board.components.iter().enumerate() {
            for binding in &comp.pads {
                if binding.net.as_deref() == Some(net.name.as_str()) {
                    let pi = comps[ci]
                        .pad_num_to_idx
                        .get(&binding.pad_number)
                        .copied()
                        .unwrap_or(0);
                    pad_set.insert((ci, pi));
                }
            }
        }
        if pad_set.len() >= 2 {
            let pads: Vec<(usize, usize)> = pad_set.into_iter().collect();
            let weight = 1.0 / ((pads.len() - 1) as f64).max(1.0);
            for i in 0..pads.len() {
                for j in (i + 1)..pads.len() {
                    let a = pads[i].0;
                    let b = pads[j].0;
                    if a != b {
                        *neighbor_weights[a].entry(b).or_insert(0.0) += weight;
                        *neighbor_weights[b].entry(a).or_insert(0.0) += weight;
                    }
                }
            }
            let net_idx = nets.len();
            if net.role == NetRole::Signal && pads.len() <= 5 && chords.len() < 420 {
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
            nets.push(NetBinding { pads, weight });
        }
    }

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
            has_outline,
            outer_poly,
            outer_bbox,
            cutouts,
            keepouts,
            channel_margin_mm: cfg.channel_margin_mm.max(0.0),
            crtyd_clearance_mm: board.rules.courtyard_clearance_mm.max(0.0),
            default_pitch_mm,
            copper_layers: board.stackup.copper_layers.len().max(1),
        },
        poses,
    ))
}
