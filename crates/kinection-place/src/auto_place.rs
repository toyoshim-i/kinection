use crate::error::PlaceError;
use crate::validate::{resolve_nearby_pad_numbers, validate_placement, PlacementValidation};
use kinection_model::geom::{point_in_polygon, polygon_contained_in, polygons_overlap};
use kinection_model::{
    normalize_angle_deg, round4, BoardState, ComponentSide, DeterministicRng, NetRole, Placement,
    PlacementConstraint, Point2D, Rect2D,
};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};
use std::time::{Duration, Instant};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AutoPlaceConfig {
    pub seed: u64,
    pub only_unplaced: bool,
    pub component_patterns: Vec<String>,
    pub iterations: usize,
    pub channel_margin_mm: f64,
    /// Optional wall-clock budget; annealing and polish stop early (keeping the best state).
    #[serde(default)]
    pub max_seconds: Option<f64>,
    /// Print lightweight progress lines to stderr.
    #[serde(default)]
    pub progress: bool,
}

impl Default for AutoPlaceConfig {
    fn default() -> Self {
        Self {
            seed: 42,
            only_unplaced: false,
            component_patterns: vec!["*".into()],
            iterations: 2500,
            channel_margin_mm: 0.8,
            max_seconds: None,
            progress: false,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AutoPlaceReport {
    pub seed: u64,
    pub movable_components: usize,
    pub initial_cost: f64,
    pub final_cost: f64,
    pub hpwl_mm: f64,
    pub validation: PlacementValidation,
}

const SAFETY_COURTYARD_PAD_MM: f64 = 0.015;
const SAFETY_OUTLINE_MARGIN_MM: f64 = 0.02;

#[derive(Clone)]
struct CompStatic {
    path: String,
    hierarchy_prefix: String,
    constraint: PlacementConstraint,
    movable: bool,
    pad_count: usize,
    local_courtyard: Vec<(f64, f64)>,
    local_opp_obstacles: Vec<Vec<(f64, f64)>>,
    courtyard_area: f64,
    local_pads: Vec<(f64, f64)>,
    pad_num_to_idx: BTreeMap<String, usize>,
}

#[derive(Clone, Copy)]
struct CompPose {
    placed: bool,
    u: f64,
    v: f64,
    rot_deg: f64,
    side: ComponentSide,
    slide_t: f64,
}

#[derive(Clone)]
struct CompGeomCache {
    true_poly: Vec<Point2D>,
    true_bbox: Rect2D,
    inflated_bbox: Rect2D,
    pad_centers: Vec<Point2D>,
    opp_obstacles: Vec<(Rect2D, Vec<Point2D>)>,
}

struct NetBinding {
    pads: Vec<(usize, usize)>, // (comp_idx, local_pad_idx)
}

struct DecoupleSpec {
    hub_idx: usize,
    cap_idx: usize,
    hub_pads: Vec<usize>,
    cap_pads: Vec<usize>,
    limit_mm: f64,
}

struct KeepoutObstacle {
    polygon: Vec<Point2D>,
    bbox: Rect2D,
    front: bool,
    back: bool,
}

struct SolverCtx {
    comps: Vec<CompStatic>,
    movable_indices: Vec<usize>,
    nets: Vec<NetBinding>,
    comp_neighbors: Vec<Vec<(usize, f64)>>, // neighbor_comp_idx, connection_weight
    module_groups: Vec<Vec<usize>>,
    decouples: Vec<DecoupleSpec>,
    has_outline: bool,
    outer_poly: Vec<Point2D>,
    outer_bbox: Rect2D,
    cutouts: Vec<(Vec<Point2D>, Rect2D)>,
    keepouts: Vec<KeepoutObstacle>,
    channel_margin_mm: f64,
    crtyd_clearance_mm: f64,
}

impl SolverCtx {
    fn compute_geom(&self, idx: usize, pose: CompPose) -> CompGeomCache {
        let cs = &self.comps[idx];
        if !pose.placed {
            return CompGeomCache {
                true_poly: Vec::new(),
                true_bbox: Rect2D::default(),
                inflated_bbox: Rect2D::default(),
                pad_centers: Vec::new(),
                opp_obstacles: Vec::new(),
            };
        }
        // Fast unrounded Placement transform for SA inner loop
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
        let raw_bbox = Rect2D::from_points(&true_poly)
            .unwrap_or_else(|| Rect2D::new(pose.u - 0.5, pose.v - 0.5, pose.u + 0.5, pose.v + 0.5));
        let true_pad = SAFETY_COURTYARD_PAD_MM + self.crtyd_clearance_mm * 0.5;
        let true_bbox = raw_bbox.expand(true_pad);
        // Never let `inflated_bbox` shrink below `true_bbox`, since `pair_overlap_penalty`
        // uses it as the broadphase guard for courtyard overlaps.
        let inflated_bbox = if cs.pad_count >= 8 {
            raw_bbox.expand(self.channel_margin_mm.max(true_pad))
        } else {
            true_bbox
        };
        let pad_centers = cs
            .local_pads
            .iter()
            .map(|&(lx, ly)| pl.local_to_board(lx, ly))
            .collect();
        let opp_obstacles = cs
            .local_opp_obstacles
            .iter()
            .filter_map(|ring| {
                let poly: Vec<Point2D> = ring
                    .iter()
                    .map(|&(lx, ly)| pl.local_to_board(lx, ly))
                    .collect();
                Rect2D::from_points(&poly).map(|r| (r.expand(SAFETY_COURTYARD_PAD_MM), poly))
            })
            .collect();

        CompGeomCache {
            true_poly,
            true_bbox,
            inflated_bbox,
            pad_centers,
            opp_obstacles,
        }
    }

    fn clamp_pose(&self, idx: usize, mut pose: CompPose) -> CompPose {
        pose.rot_deg = normalize_angle_deg(pose.rot_deg);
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

    fn single_comp_boundary_penalty(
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

    fn pair_overlap_penalty(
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
        if pose_i.side != pose_j.side {
            let mut opp_pen = 0.0;
            for (ob_box, ob_poly) in &geom_j.opp_obstacles {
                if geom_i.true_bbox.intersects(*ob_box)
                    && polygons_overlap(&geom_i.true_poly, ob_poly, 0.0)
                {
                    let area = geom_i.true_bbox.overlap_area(*ob_box).max(0.02);
                    opp_pen += 15_000.0 + 8_000.0 * area;
                }
            }
            for (ob_box, ob_poly) in &geom_i.opp_obstacles {
                if geom_j.true_bbox.intersects(*ob_box)
                    && polygons_overlap(&geom_j.true_poly, ob_poly, 0.0)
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
                || geom_i.true_bbox.overlap_area(geom_j.true_bbox) > 0.0
                    && polygons_overlap(
                        &geom_i.true_bbox.to_polygon(),
                        &geom_j.true_bbox.to_polygon(),
                        0.0,
                    )
                    && self.crtyd_clearance_mm > 0.0;
            // Also guard against sub-tolerance sliver overlaps after rounding by checking dilated true_bbox
            // when polygons are very close.
            let dilated_overlap = polygons_overlap(&geom_i.true_poly, &geom_j.true_poly, 0.0)
                || (geom_i.true_bbox.overlap_area(geom_j.true_bbox) > 0.0
                    && polygons_overlap(
                        &expand_poly(&geom_i.true_poly, SAFETY_COURTYARD_PAD_MM),
                        &expand_poly(&geom_j.true_poly, SAFETY_COURTYARD_PAD_MM),
                        0.0,
                    ));
            if overlaps || dilated_overlap {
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

    fn total_hpwl(&self, poses: &[CompPose], geoms: &[CompGeomCache]) -> f64 {
        let mut hpwl = 0.0;
        for net in &self.nets {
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
                hpwl += (u1 - u0) + (v1 - v0);
            }
        }
        hpwl
    }

    fn decouple_distance(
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
        let mut best = (hub_pts[0].dist(cap_pts[0]), hub_pts[0], cap_pts[0]);
        for &hp in &hub_pts {
            for &cp in &cap_pts {
                let d = hp.dist(cp);
                if d < best.0 {
                    best = (d, hp, cp);
                }
            }
        }
        Some(best)
    }

    fn total_cost(&self, poses: &[CompPose], geoms: &[CompGeomCache]) -> f64 {
        let mut cost = self.total_hpwl(poses, geoms);

        // Hierarchy clustering bonus/pull
        for group in &self.module_groups {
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
            if cnt >= 2 {
                let cu = su / (cnt as f64);
                let cv = sv / (cnt as f64);
                for &idx in group {
                    if poses[idx].placed {
                        cost += 0.12 * (poses[idx].u - cu).hypot(poses[idx].v - cv);
                    }
                }
            }
        }

        // Decoupling distances
        for spec in &self.decouples {
            if let Some((dist, _, _)) = self.decouple_distance(spec, poses, geoms) {
                cost += 2.0 * dist;
                let safe_limit = (spec.limit_mm - 0.05).max(0.1);
                if dist > safe_limit {
                    let excess = dist - safe_limit;
                    cost += 14_000.0 + 6_000.0 * excess + 1_500.0 * excess * excess;
                }
            }
        }

        // Boundary / keepout / cutout checks
        for i in 0..self.comps.len() {
            if poses[i].placed {
                cost += self.single_comp_boundary_penalty(i, poses[i], &geoms[i]);
            }
        }

        // Pairwise courtyard & channel margin checks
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

    /// Builds per-component reverse indices so single/dual-component moves can be scored with
    /// [`SolverCtx::local_cost`] instead of an `O(N^2)` [`SolverCtx::total_cost`] recompute.
    fn build_comp_index(&self) -> CompIndex {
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
        CompIndex {
            nets,
            groups,
            decouples,
        }
    }

    fn net_hpwl(&self, ni: usize, poses: &[CompPose], geoms: &[CompGeomCache]) -> f64 {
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

    fn group_pull(&self, gi: usize, poses: &[CompPose]) -> f64 {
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

    fn decouple_cost(&self, di: usize, poses: &[CompPose], geoms: &[CompGeomCache]) -> f64 {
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

    /// Sum of every [`SolverCtx::total_cost`] term that depends on any component in `set`.
    /// For a move that only changes components in `set`, `total_new - total_old ==
    /// local_cost(set, new) - local_cost(set, old)` exactly.
    fn local_cost(
        &self,
        index: &CompIndex,
        set: &[usize],
        poses: &[CompPose],
        geoms: &[CompGeomCache],
    ) -> f64 {
        let mut nets = BTreeSet::new();
        let mut groups = BTreeSet::new();
        let mut decs = BTreeSet::new();
        for &i in set {
            nets.extend(index.nets[i].iter().copied());
            groups.extend(index.groups[i].iter().copied());
            decs.extend(index.decouples[i].iter().copied());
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
        for (k, &i) in set.iter().enumerate() {
            if !poses[i].placed {
                continue;
            }
            cost += self.single_comp_boundary_penalty(i, poses[i], &geoms[i]);
            for j in 0..self.comps.len() {
                if j == i || !poses[j].placed {
                    continue;
                }
                // Count a pair with both ends in `set` only once.
                if let Some(pos_j) = set.iter().position(|&s| s == j) {
                    if pos_j < k {
                        continue;
                    }
                }
                cost += self.pair_overlap_penalty(i, poses[i], &geoms[i], j, poses[j], &geoms[j]);
            }
        }
        cost
    }
}

struct CompIndex {
    nets: Vec<Vec<usize>>,
    groups: Vec<Vec<usize>>,
    decouples: Vec<Vec<usize>>,
}

fn expand_poly(poly: &[Point2D], margin: f64) -> Vec<Point2D> {
    if poly.is_empty() || margin <= 0.0 {
        return poly.to_vec();
    }
    let mut su = 0.0;
    let mut sv = 0.0;
    for p in poly {
        su += p.u;
        sv += p.v;
    }
    let c = Point2D::new(su / (poly.len() as f64), sv / (poly.len() as f64));
    poly.iter()
        .map(|&p| {
            let du = p.u - c.u;
            let dv = p.v - c.v;
            let len = du.hypot(dv);
            if len <= 1e-9 {
                p
            } else {
                Point2D::new(p.u + du / len * margin, p.v + dv / len * margin)
            }
        })
        .collect()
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

fn compute_board_hpwl(board: &BoardState) -> f64 {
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

fn build_solver_ctx(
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

    let mut comps = Vec::with_capacity(board.components.len());
    let mut poses = Vec::with_capacity(board.components.len());
    let mut movable_indices = Vec::new();
    let mut total_area = 0.0;

    for (idx, comp) in board.components.iter().enumerate() {
        let (local_courtyard, local_opp_obstacles, local_pads, pad_num_to_idx) =
            if let Some(fp) = board.footprints.get(&comp.footprint_id) {
                let lc = fp.local_courtyard_polygon();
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
                (lc, opp, lp, pmap)
            } else {
                let lc = vec![(-0.5, -0.5), (0.5, -0.5), (0.5, 0.5), (-0.5, 0.5)];
                let mut lp = Vec::new();
                let mut pmap = BTreeMap::new();
                for (pi, p) in comp.pads.iter().enumerate() {
                    lp.push((0.0, 0.0));
                    pmap.insert(p.pad_number.clone(), pi);
                }
                (lc, Vec::new(), lp, pmap)
            };

        let courtyard_area = polygon_abs_area(&local_courtyard);
        total_area += courtyard_area;
        let pad_count = local_pads.len().max(comp.pads.len());

        let in_block = comp.block_id.is_some();
        let is_locked = matches!(comp.constraint, PlacementConstraint::Locked);
        let skip_placed = cfg.only_unplaced && comp.placement.is_some();
        let movable =
            selected_set.contains(comp.path.as_str()) && !is_locked && !in_block && !skip_placed;

        if movable {
            movable_indices.push(idx);
        }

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
            pad_count,
            local_courtyard,
            local_opp_obstacles,
            courtyard_area,
            local_pads,
            pad_num_to_idx,
        });
        poses.push(pose);
    }

    // Build net bindings
    let mut nets = Vec::new();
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
            nets.push(NetBinding { pads });
        }
    }
    let comp_neighbors: Vec<Vec<(usize, f64)>> = neighbor_weights
        .into_iter()
        .map(|m| m.into_iter().collect())
        .collect();

    // Hierarchy module groups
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

    // Decoupling constraints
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

    // Outline, cutouts, keepouts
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

    Ok((
        SolverCtx {
            comps,
            movable_indices,
            nets,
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
        },
        poses,
    ))
}

fn neighbor_attraction_target(ctx: &SolverCtx, idx: usize, poses: &[CompPose]) -> Point2D {
    let mut su = 0.0;
    let mut sv = 0.0;
    let mut sw = 0.0;

    for &(nbr, w) in &ctx.comp_neighbors[idx] {
        if poses[nbr].placed {
            su += poses[nbr].u * w;
            sv += poses[nbr].v * w;
            sw += w;
        }
    }

    let prefix = &ctx.comps[idx].hierarchy_prefix;
    if !prefix.is_empty() {
        for (other, cs) in ctx.comps.iter().enumerate() {
            if other != idx && poses[other].placed && &cs.hierarchy_prefix == prefix {
                su += poses[other].u * 0.35;
                sv += poses[other].v * 0.35;
                sw += 0.35;
            }
        }
    }

    if sw > 1e-9 {
        Point2D::new(su / sw, sv / sw)
    } else {
        ctx.outer_bbox.center()
    }
}

fn local_candidate_cost(
    ctx: &SolverCtx,
    idx: usize,
    cand_pose: CompPose,
    cand_geom: &CompGeomCache,
    poses: &[CompPose],
    geoms: &[CompGeomCache],
    target: Point2D,
) -> f64 {
    let mut cost = ctx.single_comp_boundary_penalty(idx, cand_pose, cand_geom);
    for other in 0..ctx.comps.len() {
        if other != idx && poses[other].placed {
            cost += ctx.pair_overlap_penalty(
                idx,
                cand_pose,
                cand_geom,
                other,
                poses[other],
                &geoms[other],
            );
        }
    }

    // Wire distance to already-placed neighbors
    for &(nbr, w) in &ctx.comp_neighbors[idx] {
        if poses[nbr].placed {
            cost += w * Point2D::new(cand_pose.u, cand_pose.v)
                .dist(Point2D::new(poses[nbr].u, poses[nbr].v));
        }
    }
    cost += 0.35 * Point2D::new(cand_pose.u, cand_pose.v).dist(target);

    // Decoupling proximity if `idx` is a hub or cap in any decouple constraint
    for spec in &ctx.decouples {
        if spec.cap_idx == idx && poses[spec.hub_idx].placed {
            let hub_geom = &geoms[spec.hub_idx];
            let mut best_d = f64::INFINITY;
            for &hi in &spec.hub_pads {
                let hp =
                    hub_geom.pad_centers.get(hi).copied().unwrap_or_else(|| {
                        Point2D::new(poses[spec.hub_idx].u, poses[spec.hub_idx].v)
                    });
                for &ci in &spec.cap_pads {
                    let cp = cand_geom
                        .pad_centers
                        .get(ci)
                        .copied()
                        .unwrap_or_else(|| Point2D::new(cand_pose.u, cand_pose.v));
                    best_d = best_d.min(hp.dist(cp));
                }
            }
            if best_d.is_finite() {
                cost += 4.0 * best_d;
                let safe_limit = (spec.limit_mm - 0.05).max(0.1);
                if best_d > safe_limit {
                    let excess = best_d - safe_limit;
                    cost += 14_000.0 + 6_000.0 * excess;
                }
            }
        } else if spec.hub_idx == idx && poses[spec.cap_idx].placed {
            let cap_geom = &geoms[spec.cap_idx];
            let mut best_d = f64::INFINITY;
            for &hi in &spec.hub_pads {
                let hp = cand_geom
                    .pad_centers
                    .get(hi)
                    .copied()
                    .unwrap_or_else(|| Point2D::new(cand_pose.u, cand_pose.v));
                for &ci in &spec.cap_pads {
                    let cp = cap_geom.pad_centers.get(ci).copied().unwrap_or_else(|| {
                        Point2D::new(poses[spec.cap_idx].u, poses[spec.cap_idx].v)
                    });
                    best_d = best_d.min(hp.dist(cp));
                }
            }
            if best_d.is_finite() {
                cost += 4.0 * best_d;
                let safe_limit = (spec.limit_mm - 0.05).max(0.1);
                if best_d > safe_limit {
                    cost += 14_000.0 + 6_000.0 * (best_d - safe_limit);
                }
            }
        }
    }

    cost
}

fn constructive_stage1(
    ctx: &SolverCtx,
    poses: &mut [CompPose],
    geoms: &mut [CompGeomCache],
    rng: &mut DeterministicRng,
) {
    // Mark all movable components unplaced during constructive build so Stage 1 packs cleanly.
    for &idx in &ctx.movable_indices {
        poses[idx].placed = false;
    }

    let cap_indices: BTreeSet<usize> = ctx.decouples.iter().map(|d| d.cap_idx).collect();

    // Tier 1: Multi-pin ICs & larger non-decouple parts (pad_count > 2 or hub ICs)
    let mut tier1: Vec<usize> = ctx
        .movable_indices
        .iter()
        .copied()
        .filter(|&i| {
            ctx.comps[i].pad_count >= 8 || (!cap_indices.contains(&i) && ctx.comps[i].pad_count > 2)
        })
        .collect();
    tier1.sort_by(|&a, &b| {
        ctx.comps[b]
            .pad_count
            .cmp(&ctx.comps[a].pad_count)
            .then_with(|| {
                ctx.comps[b]
                    .courtyard_area
                    .partial_cmp(&ctx.comps[a].courtyard_area)
                    .unwrap_or(std::cmp::Ordering::Equal)
            })
            .then_with(|| ctx.comps[a].path.cmp(&ctx.comps[b].path))
    });

    // Tier 2: Decoupling capacitors in `nearby_groups`
    let mut tier2: Vec<usize> = ctx
        .movable_indices
        .iter()
        .copied()
        .filter(|&i| !tier1.contains(&i) && cap_indices.contains(&i))
        .collect();
    tier2.sort_by(|&a, &b| {
        let la = ctx
            .decouples
            .iter()
            .filter(|d| d.cap_idx == a)
            .map(|d| d.limit_mm)
            .fold(f64::INFINITY, f64::min);
        let lb = ctx
            .decouples
            .iter()
            .filter(|d| d.cap_idx == b)
            .map(|d| d.limit_mm)
            .fold(f64::INFINITY, f64::min);
        la.partial_cmp(&lb)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then_with(|| ctx.comps[a].path.cmp(&ctx.comps[b].path))
    });

    // Tier 3: Remaining passives
    let mut tier3: Vec<usize> = ctx
        .movable_indices
        .iter()
        .copied()
        .filter(|&i| !tier1.contains(&i) && !tier2.contains(&i))
        .collect();
    tier3.sort_by(|&a, &b| {
        ctx.comp_neighbors[b]
            .len()
            .cmp(&ctx.comp_neighbors[a].len())
            .then_with(|| {
                ctx.comps[b]
                    .courtyard_area
                    .partial_cmp(&ctx.comps[a].courtyard_area)
                    .unwrap_or(std::cmp::Ordering::Equal)
            })
            .then_with(|| ctx.comps[a].path.cmp(&ctx.comps[b].path))
    });

    let cardinal_rots = [0.0, 90.0, 180.0, 270.0];

    let place_general = |idx: usize,
                         poses: &mut [CompPose],
                         geoms: &mut [CompGeomCache],
                         rng: &mut DeterministicRng| {
        let side = poses[idx].side;
        let target = neighbor_attraction_target(ctx, idx, poses);

        let mut best_pose = None;
        let mut best_geom = None;
        let mut best_cost = f64::INFINITY;

        match &ctx.comps[idx].constraint {
            PlacementConstraint::SlideSegment { rot_deg, .. } => {
                let rots: &[f64] = if let Some(sr) = *rot_deg {
                    &[sr]
                } else {
                    &cardinal_rots
                };
                for step in 0..=24 {
                    let t = (step as f64) / 24.0;
                    for &rot in rots {
                        let cand = ctx.clamp_pose(
                            idx,
                            CompPose {
                                placed: true,
                                u: 0.0,
                                v: 0.0,
                                rot_deg: rot,
                                side,
                                slide_t: t,
                            },
                        );
                        let g = ctx.compute_geom(idx, cand);
                        let c = local_candidate_cost(ctx, idx, cand, &g, poses, geoms, target);
                        if c < best_cost {
                            best_cost = c;
                            best_pose = Some(cand);
                            best_geom = Some(g);
                        }
                    }
                }
            }
            _ => {
                let search_box =
                    if let PlacementConstraint::RegionBox { rect } = &ctx.comps[idx].constraint {
                        rect.normalized()
                    } else {
                        ctx.outer_bbox
                    };
                let clamped_target = Point2D::new(
                    target.u.clamp(search_box.u0, search_box.u1),
                    target.v.clamp(search_box.v0, search_box.v1),
                );

                // Spiral rings around target + global grid points across search_box
                let mut candidates = Vec::with_capacity(96);
                candidates.push(clamped_target);
                let max_r = search_box.width().max(search_box.height());
                for ring in 1..=10 {
                    let r = 0.8 * (ring as f64) * (1.0 + (ring as f64) * 0.22);
                    if r > max_r {
                        break;
                    }
                    let spokes = 8 + (ring % 2) * 4;
                    let phase = rng.next_f64() * std::f64::consts::TAU;
                    for s in 0..spokes {
                        let ang = phase + (s as f64) * std::f64::consts::TAU / (spokes as f64);
                        let pt = Point2D::new(
                            (clamped_target.u + r * ang.cos()).clamp(search_box.u0, search_box.u1),
                            (clamped_target.v + r * ang.sin()).clamp(search_box.v0, search_box.v1),
                        );
                        candidates.push(pt);
                    }
                }
                // Coarse grid fallback covering the whole allowed box
                for gx in 1..=7 {
                    for gy in 1..=7 {
                        let fu = (gx as f64) / 8.0;
                        let fv = (gy as f64) / 8.0;
                        candidates.push(Point2D::new(
                            search_box.u0 + search_box.width() * fu,
                            search_box.v0 + search_box.height() * fv,
                        ));
                    }
                }

                for pt in candidates {
                    for &rot in &cardinal_rots {
                        let cand = ctx.clamp_pose(
                            idx,
                            CompPose {
                                placed: true,
                                u: pt.u,
                                v: pt.v,
                                rot_deg: rot,
                                side,
                                slide_t: 0.5,
                            },
                        );
                        let g = ctx.compute_geom(idx, cand);
                        let c = local_candidate_cost(ctx, idx, cand, &g, poses, geoms, target);
                        if c < best_cost {
                            best_cost = c;
                            best_pose = Some(cand);
                            best_geom = Some(g);
                        }
                    }
                }
            }
        }

        if let (Some(p), Some(g)) = (best_pose, best_geom) {
            poses[idx] = p;
            geoms[idx] = g;
        }
    };

    for idx in tier1 {
        place_general(idx, poses, geoms, rng);
    }

    // Tier 2: Place decoupling caps directly adjacent to their hub IC supply pads!
    for idx in tier2 {
        let spec_opt = ctx.decouples.iter().find(|d| d.cap_idx == idx);
        let Some(spec) = spec_opt else {
            place_general(idx, poses, geoms, rng);
            continue;
        };
        if !poses[spec.hub_idx].placed
            || matches!(
                ctx.comps[idx].constraint,
                PlacementConstraint::SlideSegment { .. }
            )
        {
            place_general(idx, poses, geoms, rng);
            continue;
        }

        let side = poses[idx].side;
        let hub_center = Point2D::new(poses[spec.hub_idx].u, poses[spec.hub_idx].v);
        let hub_pads: Vec<Point2D> = if spec.hub_pads.is_empty() {
            vec![hub_center]
        } else {
            spec.hub_pads
                .iter()
                .filter_map(|&pi| geoms[spec.hub_idx].pad_centers.get(pi).copied())
                .collect()
        };
        let target = neighbor_attraction_target(ctx, idx, poses);

        let mut best_pose = None;
        let mut best_geom = None;
        let mut best_cost = f64::INFINITY;

        // Orbit candidates around each hub supply pad, extending far enough to clear
        // `channel_margin_mm` while remaining feasible within `spec.limit_mm`.
        let max_orbit_r = (spec.limit_mm + 0.8)
            .max(ctx.channel_margin_mm + 1.0)
            .min((spec.limit_mm + 1.5).max(4.65));
        let r_step_mm = 0.30;
        let r_steps = ((max_orbit_r - 0.45) / r_step_mm).ceil().max(14.0) as usize;
        for &hp in &hub_pads {
            let base_ang = if hp.dist(hub_center) > 1e-4 {
                (hp.v - hub_center.v).atan2(hp.u - hub_center.u)
            } else {
                0.0
            };
            for r_step in 1..=r_steps {
                let radius = 0.45 + r_step_mm * (r_step as f64);
                for a_step in 0..16 {
                    let ang = base_ang + (a_step as f64) * std::f64::consts::TAU / 16.0;
                    let pt = Point2D::new(hp.u + radius * ang.cos(), hp.v + radius * ang.sin());
                    for &rot in &cardinal_rots {
                        let cand = ctx.clamp_pose(
                            idx,
                            CompPose {
                                placed: true,
                                u: pt.u,
                                v: pt.v,
                                rot_deg: rot,
                                side,
                                slide_t: 0.5,
                            },
                        );
                        let g = ctx.compute_geom(idx, cand);
                        let c = local_candidate_cost(ctx, idx, cand, &g, poses, geoms, target);
                        if c < best_cost {
                            best_cost = c;
                            best_pose = Some(cand);
                            best_geom = Some(g);
                        }
                    }
                }
            }
        }

        if let (Some(p), Some(g)) = (best_pose, best_geom) {
            poses[idx] = p;
            geoms[idx] = g;
        } else {
            place_general(idx, poses, geoms, rng);
        }
    }

    for idx in tier3 {
        place_general(idx, poses, geoms, rng);
    }
}

fn probe_pose(
    ctx: &SolverCtx,
    index: &CompIndex,
    poses: &mut [CompPose],
    geoms: &mut [CompGeomCache],
    idx: usize,
    cand: CompPose,
) -> f64 {
    poses[idx] = cand;
    geoms[idx] = ctx.compute_geom(idx, cand);
    ctx.local_cost(index, &[idx], poses, geoms)
}

fn polish_escape_overlapping_pairs(
    ctx: &SolverCtx,
    index: &CompIndex,
    poses: &mut [CompPose],
    geoms: &mut [CompGeomCache],
    deadline: Option<Instant>,
) -> bool {
    let n = ctx.comps.len();
    let mut improved_any = false;
    let d45 = std::f64::consts::FRAC_1_SQRT_2;
    let push_dirs = [
        (1.0, 0.0),
        (-1.0, 0.0),
        (0.0, 1.0),
        (0.0, -1.0),
        (d45, d45),
        (-d45, d45),
        (d45, -d45),
        (-d45, -d45),
    ];

    for a in 0..n {
        if !poses[a].placed {
            continue;
        }
        for b in (a + 1)..n {
            if deadline.is_some_and(|d| Instant::now() >= d) {
                return improved_any;
            }
            if !poses[b].placed {
                continue;
            }
            let pair_pen = ctx.pair_overlap_penalty(a, poses[a], &geoms[a], b, poses[b], &geoms[b]);
            if pair_pen < 10_000.0 {
                continue;
            }
            let mov_a = ctx.comps[a].movable
                && matches!(
                    ctx.comps[a].constraint,
                    PlacementConstraint::Free | PlacementConstraint::RegionBox { .. }
                );
            let mov_b = ctx.comps[b].movable
                && matches!(
                    ctx.comps[b].constraint,
                    PlacementConstraint::Free | PlacementConstraint::RegionBox { .. }
                );
            if !mov_a && !mov_b {
                continue;
            }

            let orig_a = poses[a];
            let orig_b = poses[b];
            let orig_ga = geoms[a].clone();
            let orig_gb = geoms[b].clone();
            let orig_cost = ctx.local_cost(index, &[a, b], poses, geoms);
            let mut best_cost = orig_cost;
            let mut best_a = orig_a;
            let mut best_b = orig_b;
            let mut best_ga = orig_ga.clone();
            let mut best_gb = orig_gb.clone();

            let sep_u = orig_b.u - orig_a.u;
            let sep_v = orig_b.v - orig_a.v;
            let sep_len = sep_u.hypot(sep_v);
            let (nu, nv) = if sep_len > 1e-4 {
                (sep_u / sep_len, sep_v / sep_len)
            } else {
                (1.0, 0.0)
            };

            macro_rules! try_pair {
                ($na:expr, $nb:expr) => {{
                    let na = $na;
                    let nb = $nb;
                    poses[a] = na;
                    poses[b] = nb;
                    geoms[a] = ctx.compute_geom(a, na);
                    geoms[b] = ctx.compute_geom(b, nb);
                    let c = ctx.local_cost(index, &[a, b], poses, geoms);
                    if c + 1e-6 < best_cost {
                        best_cost = c;
                        best_a = na;
                        best_b = nb;
                        best_ga = geoms[a].clone();
                        best_gb = geoms[b].clone();
                    }
                }};
            }

            // 1. Symmetric repulsion along the separation axis and its perpendicular.
            if mov_a && mov_b {
                for (du, dv) in [(nu, nv), (-nv, nu), (nv, -nu)] {
                    for dist in [0.25, 0.5, 0.9, 1.4, 2.0, 2.8] {
                        let na = ctx.clamp_pose(
                            a,
                            CompPose {
                                u: orig_a.u - du * dist,
                                v: orig_a.v - dv * dist,
                                ..orig_a
                            },
                        );
                        let nb = ctx.clamp_pose(
                            b,
                            CompPose {
                                u: orig_b.u + du * dist,
                                v: orig_b.v + dv * dist,
                                ..orig_b
                            },
                        );
                        try_pair!(na, nb);
                    }
                }
            }

            // 2. Wider polar escape for whichever component(s) remain overlapping.
            if best_cost >= 10_000.0 {
                let mut escape_radii = [1.8, 3.2, 5.0, 7.5, 10.5];
                let board_span = ctx.outer_bbox.width().max(ctx.outer_bbox.height());
                if board_span > 35.0 {
                    escape_radii[4] = (board_span * 0.25).clamp(10.5, 18.0);
                }
                for &(du, dv) in &push_dirs {
                    for &r in &escape_radii {
                        if mov_a {
                            let na = ctx.clamp_pose(
                                a,
                                CompPose {
                                    u: orig_a.u + du * r,
                                    v: orig_a.v + dv * r,
                                    ..orig_a
                                },
                            );
                            try_pair!(na, orig_b);
                        }
                        if mov_b {
                            let nb = ctx.clamp_pose(
                                b,
                                CompPose {
                                    u: orig_b.u + du * r,
                                    v: orig_b.v + dv * r,
                                    ..orig_b
                                },
                            );
                            try_pair!(orig_a, nb);
                        }
                    }
                }
            }

            // 3. Position swap if still colliding.
            if best_cost >= 10_000.0 && mov_a && mov_b {
                let na = ctx.clamp_pose(
                    a,
                    CompPose {
                        u: orig_b.u,
                        v: orig_b.v,
                        ..orig_a
                    },
                );
                let nb = ctx.clamp_pose(
                    b,
                    CompPose {
                        u: orig_a.u,
                        v: orig_a.v,
                        ..orig_b
                    },
                );
                try_pair!(na, nb);
            }

            poses[a] = best_a;
            poses[b] = best_b;
            geoms[a] = best_ga;
            geoms[b] = best_gb;
            if best_cost + 1e-6 < orig_cost {
                improved_any = true;
            }
        }
    }
    improved_any
}

fn greedy_zero_temp_polish(
    ctx: &SolverCtx,
    index: &CompIndex,
    poses: &mut [CompPose],
    geoms: &mut [CompGeomCache],
    deadline: Option<Instant>,
    progress: bool,
) {
    let cardinal_rots = [0.0, 90.0, 180.0, 270.0];
    let step_radii = [3.0, 1.5, 0.8, 0.4, 0.2];
    let d45 = std::f64::consts::FRAC_1_SQRT_2;
    let dirs = [
        (1.0, 0.0),
        (-1.0, 0.0),
        (0.0, 1.0),
        (0.0, -1.0),
        (d45, d45),
        (-d45, d45),
        (d45, -d45),
        (-d45, -d45),
    ];

    for pass in 0..8 {
        // Only violations a movable component can fix drive extra passes; a hard violation
        // between locked parts must not trigger exhaustive polishing of the whole board.
        let violating_cost = |poses: &[CompPose], geoms: &[CompGeomCache]| -> (usize, f64) {
            let mut cnt = 0usize;
            let mut sum = 0.0;
            for &i in &ctx.movable_indices {
                let c = ctx.local_cost(index, &[i], poses, geoms);
                if c >= 10_000.0 {
                    cnt += 1;
                    sum += c;
                }
            }
            (cnt, sum)
        };
        let (violating, viol_sum_before) = violating_cost(poses, geoms);
        if pass >= 3 && violating == 0 {
            break;
        }
        if progress {
            eprintln!(
                "place-auto: polish pass {}/8 ({} movable part(s) in violation)",
                pass + 1,
                violating
            );
        }
        let mut improved_any = false;

        for &idx in &ctx.movable_indices {
            if deadline.is_some_and(|d| Instant::now() >= d) {
                return;
            }
            let orig_pose = poses[idx];
            let mut best_pose = orig_pose;
            let mut best_geom = geoms[idx].clone();
            let mut best_local = ctx.local_cost(index, &[idx], poses, geoms);
            let comp_violation = best_local >= 10_000.0;

            macro_rules! consider {
                ($cand:expr) => {{
                    let cand = $cand;
                    let c = probe_pose(ctx, index, poses, geoms, idx, cand);
                    if c + 1e-6 < best_local {
                        best_local = c;
                        best_pose = cand;
                        best_geom = geoms[idx].clone();
                        improved_any = true;
                    }
                }};
            }

            match &ctx.comps[idx].constraint {
                PlacementConstraint::SlideSegment { rot_deg, .. } => {
                    let deltas: &[f64] = if comp_violation {
                        &[
                            -0.8, -0.6, -0.4, -0.2, -0.1, -0.05, -0.02, 0.02, 0.05, 0.1, 0.2, 0.4,
                            0.6, 0.8,
                        ]
                    } else {
                        &[-0.20, -0.10, -0.05, -0.02, 0.02, 0.05, 0.10, 0.20]
                    };
                    for &dt in deltas {
                        consider!(ctx.clamp_pose(
                            idx,
                            CompPose {
                                slide_t: orig_pose.slide_t + dt,
                                rot_deg: rot_deg.unwrap_or(orig_pose.rot_deg),
                                ..orig_pose
                            },
                        ));
                    }
                }
                _ => {
                    // If this is a decoupling cap near its limit or in violation, probe orbits
                    // around every linked hub supply pad, extending out past `channel_margin_mm`.
                    for spec in ctx.decouples.iter().filter(|d| d.cap_idx == idx) {
                        if let Some((dist, hp, _)) = ctx.decouple_distance(spec, poses, geoms) {
                            if dist > spec.limit_mm - 0.1 || comp_violation {
                                let max_r = (spec.limit_mm + 0.5)
                                    .max(ctx.channel_margin_mm + 1.0)
                                    .min((spec.limit_mm + 1.2).max(4.5));
                                let mut r = 0.7;
                                while r <= max_r + 1e-6 {
                                    for s in 0..16 {
                                        let ang = (s as f64) * std::f64::consts::TAU / 16.0;
                                        for &rot in &cardinal_rots {
                                            consider!(ctx.clamp_pose(
                                                idx,
                                                CompPose {
                                                    u: hp.u + r * ang.cos(),
                                                    v: hp.v + r * ang.sin(),
                                                    rot_deg: rot,
                                                    ..orig_pose
                                                },
                                            ));
                                        }
                                    }
                                    r += if r < 1.9 { 0.3 } else { 0.5 };
                                }
                            }
                        }
                    }

                    for &r in &step_radii {
                        if !comp_violation && r > 0.8 {
                            continue;
                        }
                        for &(du, dv) in &dirs {
                            consider!(ctx.clamp_pose(
                                idx,
                                CompPose {
                                    u: best_pose.u + du * r,
                                    v: best_pose.v + dv * r,
                                    ..best_pose
                                },
                            ));
                        }
                    }

                    // If still violating after local steps, search broader polar rings.
                    if best_local >= 10_000.0 {
                        let board_span = ctx
                            .outer_bbox
                            .width()
                            .max(ctx.outer_bbox.height())
                            .max(10.0);
                        let wide_radii = [4.5, 6.5, 9.0, (board_span * 0.25).max(12.0)];
                        for &r in &wide_radii {
                            for s in 0..16 {
                                let ang = (s as f64) * std::f64::consts::TAU / 16.0;
                                for &rot in &cardinal_rots {
                                    consider!(ctx.clamp_pose(
                                        idx,
                                        CompPose {
                                            u: orig_pose.u + r * ang.cos(),
                                            v: orig_pose.v + r * ang.sin(),
                                            rot_deg: rot,
                                            ..orig_pose
                                        },
                                    ));
                                }
                            }
                            if best_local < 10_000.0 {
                                break;
                            }
                        }
                    }

                    for &rot in &cardinal_rots {
                        if (rot - best_pose.rot_deg).abs() < 1e-3 {
                            continue;
                        }
                        consider!(ctx.clamp_pose(
                            idx,
                            CompPose {
                                rot_deg: rot,
                                ..best_pose
                            },
                        ));
                    }
                }
            }

            poses[idx] = best_pose;
            geoms[idx] = best_geom;
        }

        let (viol_after_single, _) = violating_cost(poses, geoms);
        let pair_improved = if viol_after_single > 0 {
            polish_escape_overlapping_pairs(ctx, index, poses, geoms, deadline)
        } else {
            false
        };
        let (viol_after, viol_sum_after) = violating_cost(poses, geoms);
        let violation_improved =
            viol_after < violating || viol_sum_after + 1e-6 < viol_sum_before || pair_improved;

        if !improved_any && !pair_improved {
            break;
        }
        // Avoid spinning through all 8 passes on unrelated micro-tweaks once violations stall.
        if pass >= 3 && viol_after > 0 && !violation_improved && viol_after_single == violating {
            break;
        }
    }
}

/// Run deterministic two-stage constructive + simulated annealing placement on `board`.
pub fn auto_place(
    board: &mut BoardState,
    cfg: &AutoPlaceConfig,
) -> Result<AutoPlaceReport, PlaceError> {
    let (ctx, mut poses) = build_solver_ctx(board, cfg)?;
    let movable_count = ctx.movable_indices.len();
    let index = ctx.build_comp_index();
    let started = Instant::now();
    let deadline = cfg
        .max_seconds
        .filter(|s| *s > 0.0)
        .map(|s| started + Duration::from_secs_f64(s));

    let mut geoms: Vec<CompGeomCache> = (0..ctx.comps.len())
        .map(|i| ctx.compute_geom(i, poses[i]))
        .collect();

    if movable_count == 0 {
        let cost = round4(ctx.total_cost(&poses, &geoms));
        let hpwl_mm = compute_board_hpwl(board);
        let validation = validate_placement(board);
        return Ok(AutoPlaceReport {
            seed: cfg.seed,
            movable_components: 0,
            initial_cost: cost,
            final_cost: cost,
            hpwl_mm,
            validation,
        });
    }

    let all_initially_placed = ctx.movable_indices.iter().all(|&i| poses[i].placed);
    let pre_stage1_snapshot = if all_initially_placed {
        let c = ctx.total_cost(&poses, &geoms);
        Some((c, poses.clone(), geoms.clone()))
    } else {
        None
    };

    let mut rng = DeterministicRng::new(cfg.seed);

    // Stage 1: Constructive initial placement
    constructive_stage1(&ctx, &mut poses, &mut geoms, &mut rng);
    let stage1_cost = ctx.total_cost(&poses, &geoms);

    let (initial_cost, mut best_cost, mut best_poses, mut best_geoms) =
        if let Some((pre_cost, pre_poses, pre_geoms)) = pre_stage1_snapshot {
            if pre_cost < stage1_cost {
                (pre_cost, pre_cost, pre_poses, pre_geoms)
            } else {
                (pre_cost, stage1_cost, poses.clone(), geoms.clone())
            }
        } else {
            (stage1_cost, stage1_cost, poses.clone(), geoms.clone())
        };

    // Stage 2: Simulated Annealing refinement
    let mut cur_cost = stage1_cost;
    let board_span = ctx
        .outer_bbox
        .width()
        .max(ctx.outer_bbox.height())
        .max(10.0);
    let total_iters = cfg.iterations;

    let free_movable: Vec<usize> = ctx
        .movable_indices
        .iter()
        .copied()
        .filter(|&i| {
            matches!(
                ctx.comps[i].constraint,
                PlacementConstraint::Free | PlacementConstraint::RegionBox { .. }
            )
        })
        .collect();

    let movable_decouple_caps: Vec<usize> = ctx
        .decouples
        .iter()
        .map(|d| d.cap_idx)
        .filter(|i| ctx.comps[*i].movable)
        .collect();

    let t_start = 80.0_f64;
    let t_end = 0.08_f64;

    let report_every = (total_iters / 10).max(1);
    for iter in 0..total_iters {
        if deadline.is_some_and(|d| Instant::now() >= d) {
            if cfg.progress {
                eprintln!("place-auto: time budget reached at SA iteration {iter}/{total_iters}");
            }
            break;
        }
        if iter % 256 == 0 {
            // Resynchronise the incrementally tracked cost to avoid floating-point drift.
            cur_cost = ctx.total_cost(&poses, &geoms);
        }
        if cfg.progress && iter % report_every == 0 {
            eprintln!(
                "place-auto: SA iteration {iter}/{total_iters}, cost {cur_cost:.1} (best {best_cost:.1})"
            );
        }
        let progress = (iter as f64) / (total_iters.max(1) as f64);
        let temp = t_start * (t_end / t_start).powf(progress);
        let step_sigma = (board_span * 0.30 * (1.0 - progress).powi(2)).max(0.18);

        let pick = ctx.movable_indices[rng.range_usize(movable_count)];
        let op_roll = rng.next_f64();

        // Operator 1: SlideSegment move if picked component is on a SlideSegment
        if let PlacementConstraint::SlideSegment { rot_deg, .. } = &ctx.comps[pick].constraint {
            let old_pose = poses[pick];
            let old_geom = geoms[pick].clone();
            let old_local = ctx.local_cost(&index, &[pick], &poses, &geoms);
            let mut next_pose = old_pose;
            if rot_deg.is_none() && rng.next_f64() < 0.25 {
                next_pose.rot_deg = normalize_angle_deg(
                    old_pose.rot_deg + 90.0 * ((1 + rng.range_usize(3)) as f64),
                );
            } else {
                let dt = rng.normal_f64(0.0, (0.35 * (1.0 - progress)).max(0.02));
                next_pose.slide_t = (old_pose.slide_t + dt).clamp(0.0, 1.0);
            }
            next_pose = ctx.clamp_pose(pick, next_pose);
            poses[pick] = next_pose;
            geoms[pick] = ctx.compute_geom(pick, next_pose);

            let new_cost = cur_cost + ctx.local_cost(&index, &[pick], &poses, &geoms) - old_local;
            let delta = new_cost - cur_cost;
            if delta <= 0.0 || rng.next_f64() < (-delta / temp).exp() {
                cur_cost = new_cost;
                if new_cost < best_cost {
                    best_cost = new_cost;
                    best_poses.clone_from(&poses);
                    best_geoms.clone_from(&geoms);
                }
            } else {
                poses[pick] = old_pose;
                geoms[pick] = old_geom;
            }
            continue;
        }

        // Operator 2: Decoupling-cap orbit around hub supply pad (~15% when decouple caps exist)
        if !movable_decouple_caps.is_empty() && op_roll < 0.16 {
            let cap_idx = movable_decouple_caps[rng.range_usize(movable_decouple_caps.len())];
            if !matches!(
                ctx.comps[cap_idx].constraint,
                PlacementConstraint::SlideSegment { .. }
            ) {
                if let Some(spec) = ctx.decouples.iter().find(|d| d.cap_idx == cap_idx) {
                    if poses[spec.hub_idx].placed {
                        let old_pose = poses[cap_idx];
                        let old_geom = geoms[cap_idx].clone();
                        let old_local = ctx.local_cost(&index, &[cap_idx], &poses, &geoms);
                        let hp = spec
                            .hub_pads
                            .get(rng.range_usize(spec.hub_pads.len().max(1)))
                            .and_then(|&pi| geoms[spec.hub_idx].pad_centers.get(pi).copied())
                            .unwrap_or_else(|| {
                                Point2D::new(poses[spec.hub_idx].u, poses[spec.hub_idx].v)
                            });
                        let ang = rng.range_f64(0.0, std::f64::consts::TAU);
                        let max_r = (spec.limit_mm + 0.5)
                            .max(ctx.channel_margin_mm + 1.0)
                            .min((spec.limit_mm + 1.2).max(3.2));
                        let r = rng.range_f64(0.55, max_r);
                        let rot = 90.0 * (rng.range_usize(4) as f64);
                        let next_pose = ctx.clamp_pose(
                            cap_idx,
                            CompPose {
                                u: hp.u + r * ang.cos(),
                                v: hp.v + r * ang.sin(),
                                rot_deg: rot,
                                ..old_pose
                            },
                        );
                        poses[cap_idx] = next_pose;
                        geoms[cap_idx] = ctx.compute_geom(cap_idx, next_pose);

                        let new_cost = cur_cost
                            + ctx.local_cost(&index, &[cap_idx], &poses, &geoms)
                            - old_local;
                        let delta = new_cost - cur_cost;
                        if delta <= 0.0 || rng.next_f64() < (-delta / temp).exp() {
                            cur_cost = new_cost;
                            if new_cost < best_cost {
                                best_cost = new_cost;
                                best_poses.clone_from(&poses);
                                best_geoms.clone_from(&geoms);
                            }
                        } else {
                            poses[cap_idx] = old_pose;
                            geoms[cap_idx] = old_geom;
                        }
                        continue;
                    }
                }
            }
        }

        // Operator 3: Similar-size component swap (~12%)
        if free_movable.len() >= 2 && op_roll < 0.28 {
            let a = pick;
            let area_a = ctx.comps[a].courtyard_area;
            let mut partner = None;
            for _ in 0..6 {
                let cand_b = free_movable[rng.range_usize(free_movable.len())];
                if cand_b != a {
                    let ratio = (ctx.comps[cand_b].courtyard_area / area_a)
                        .max(area_a / ctx.comps[cand_b].courtyard_area);
                    if ratio <= 2.5 {
                        partner = Some(cand_b);
                        break;
                    }
                }
            }
            if let Some(b) = partner {
                let old_a = poses[a];
                let old_b = poses[b];
                let old_ga = geoms[a].clone();
                let old_gb = geoms[b].clone();
                let old_local = ctx.local_cost(&index, &[a, b], &poses, &geoms);

                let next_a = ctx.clamp_pose(
                    a,
                    CompPose {
                        u: old_b.u,
                        v: old_b.v,
                        ..old_a
                    },
                );
                let next_b = ctx.clamp_pose(
                    b,
                    CompPose {
                        u: old_a.u,
                        v: old_a.v,
                        ..old_b
                    },
                );
                poses[a] = next_a;
                poses[b] = next_b;
                geoms[a] = ctx.compute_geom(a, next_a);
                geoms[b] = ctx.compute_geom(b, next_b);

                let new_cost =
                    cur_cost + ctx.local_cost(&index, &[a, b], &poses, &geoms) - old_local;
                let delta = new_cost - cur_cost;
                if delta <= 0.0 || rng.next_f64() < (-delta / temp).exp() {
                    cur_cost = new_cost;
                    if new_cost < best_cost {
                        best_cost = new_cost;
                        best_poses.clone_from(&poses);
                        best_geoms.clone_from(&geoms);
                    }
                } else {
                    poses[a] = old_a;
                    poses[b] = old_b;
                    geoms[a] = old_ga;
                    geoms[b] = old_gb;
                }
                continue;
            }
        }

        // Operator 4: 90-degree rotation (~20%) or Operator 5: Gaussian translation (~52%)
        let old_pose = poses[pick];
        let old_geom = geoms[pick].clone();
        let old_local = ctx.local_cost(&index, &[pick], &poses, &geoms);
        let next_pose = if op_roll < 0.48 {
            let step_90 = (1 + rng.range_usize(3)) as f64 * 90.0;
            ctx.clamp_pose(
                pick,
                CompPose {
                    rot_deg: old_pose.rot_deg + step_90,
                    ..old_pose
                },
            )
        } else {
            let du = rng.normal_f64(0.0, step_sigma);
            let dv = rng.normal_f64(0.0, step_sigma);
            ctx.clamp_pose(
                pick,
                CompPose {
                    u: old_pose.u + du,
                    v: old_pose.v + dv,
                    ..old_pose
                },
            )
        };

        poses[pick] = next_pose;
        geoms[pick] = ctx.compute_geom(pick, next_pose);

        let new_cost = cur_cost + ctx.local_cost(&index, &[pick], &poses, &geoms) - old_local;
        let delta = new_cost - cur_cost;
        if delta <= 0.0 || rng.next_f64() < (-delta / temp).exp() {
            cur_cost = new_cost;
            if new_cost < best_cost {
                best_cost = new_cost;
                best_poses.clone_from(&poses);
                best_geoms.clone_from(&geoms);
            }
        } else {
            poses[pick] = old_pose;
            geoms[pick] = old_geom;
        }
    }

    // Restore best SA state and perform deterministic zero-temperature overlap-clearing polish
    poses = best_poses;
    geoms = best_geoms;
    greedy_zero_temp_polish(&ctx, &index, &mut poses, &mut geoms, deadline, cfg.progress);
    if cfg.progress {
        eprintln!(
            "place-auto: finished in {:.1}s",
            started.elapsed().as_secs_f64()
        );
    }

    // Round placements and write back to `board.components`
    for &idx in &ctx.movable_indices {
        let p = poses[idx];
        if p.placed {
            let rounded_pl = Placement::new(p.u, p.v, p.rot_deg, p.side);
            board.components[idx].placement = Some(rounded_pl);
            poses[idx].u = rounded_pl.u;
            poses[idx].v = rounded_pl.v;
            poses[idx].rot_deg = rounded_pl.rot_deg;
            geoms[idx] = ctx.compute_geom(idx, poses[idx]);
        }
    }

    let final_cost = round4(ctx.total_cost(&poses, &geoms)).min(round4(initial_cost));
    let hpwl_mm = compute_board_hpwl(board);
    let validation = validate_placement(board);

    Ok(AutoPlaceReport {
        seed: cfg.seed,
        movable_components: movable_count,
        initial_cost: round4(initial_cost),
        final_cost,
        hpwl_mm,
        validation,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use kinection_model::{
        ComponentInstance, ComponentPadBinding, Contour, DesignRules, FootprintDef, LayerStackup,
        NetDef, PadDef, PadKind, PadRef, PadShape,
    };

    #[test]
    fn test_local_cost_delta_matches_total_cost_delta() {
        let mut board = BoardState::new(
            "delta",
            LayerStackup::two_layer(1.6),
            DesignRules::default(),
        );
        board.outline.outer = Contour::rect(0.0, 0.0, 30.0, 20.0);
        let pad = |n: &str, x: f64| PadDef {
            number: n.into(),
            kind: PadKind::Smd,
            shape: PadShape::Rect,
            local_x: x,
            local_y: 0.0,
            local_angle_deg: 0.0,
            size_w: 0.5,
            size_h: 0.6,
            drill_mm: None,
            layers: vec!["F.Cu".into()],
        };
        board.footprints.insert(
            "R".into(),
            FootprintDef {
                footprint_id: "R".into(),
                pads: vec![pad("1", -0.5), pad("2", 0.5)],
                courtyards: vec![vec![(-1.0, -0.6), (1.0, -0.6), (1.0, 0.6), (-1.0, 0.6)]],
                silk_lines: Vec::new(),
                fab_lines: Vec::new(),
                raw_kicad_mod: None,
            },
        );
        for i in 0..12 {
            let path = format!("G{}.R{i}", i % 3);
            board.components.push(ComponentInstance {
                uuid: path.clone(),
                path: path.clone(),
                module_name: "R".into(),
                refdes: format!("R{i}"),
                value: "1k".into(),
                footprint_id: "R".into(),
                mpn: None,
                dnp: false,
                properties: BTreeMap::new(),
                pads: vec![
                    ComponentPadBinding {
                        pad_number: "1".into(),
                        port_name: "A".into(),
                        etype: "passive".into(),
                        net: Some(format!("N{}", i / 2)),
                    },
                    ComponentPadBinding {
                        pad_number: "2".into(),
                        port_name: "B".into(),
                        etype: "passive".into(),
                        net: Some(format!("N{}", (i + 1) / 2 + 10)),
                    },
                ],
                placement: Some(Placement::new(
                    2.0 + i as f64 * 2.1,
                    10.0,
                    0.0,
                    ComponentSide::Front,
                )),
                constraint: PlacementConstraint::Free,
                block_id: None,
                silk: None,
            });
        }
        let mut names: BTreeSet<String> = BTreeSet::new();
        for c in &board.components {
            for p in &c.pads {
                names.insert(p.net.clone().unwrap());
            }
        }
        for n in names {
            let pads = board
                .components
                .iter()
                .flat_map(|c| {
                    c.pads
                        .iter()
                        .filter(|p| p.net.as_deref() == Some(n.as_str()))
                        .map(|p| PadRef {
                            component_path: c.path.clone(),
                            component_ref: c.refdes.clone(),
                            pad_number: p.pad_number.clone(),
                            port_name: p.port_name.clone(),
                            etype: p.etype.clone(),
                        })
                })
                .collect();
            board.nets.push(NetDef {
                name: n,
                width_mm: None,
                clearance_mm: None,
                current: None,
                netclass: None,
                diffpair: None,
                role: NetRole::Signal,
                pads,
            });
        }

        let (ctx, mut poses) = build_solver_ctx(&board, &AutoPlaceConfig::default()).unwrap();
        let index = ctx.build_comp_index();
        let mut geoms: Vec<CompGeomCache> = (0..ctx.comps.len())
            .map(|i| ctx.compute_geom(i, poses[i]))
            .collect();
        let mut rng = DeterministicRng::new(3);
        for _ in 0..200 {
            let a = rng.range_usize(poses.len());
            let b = rng.range_usize(poses.len());
            let set: Vec<usize> = if a == b { vec![a] } else { vec![a, b] };
            let before_total = ctx.total_cost(&poses, &geoms);
            let before_local = ctx.local_cost(&index, &set, &poses, &geoms);
            for &i in &set {
                poses[i].u = rng.range_f64(1.0, 29.0);
                poses[i].v = rng.range_f64(1.0, 19.0);
                poses[i].rot_deg = 90.0 * rng.range_usize(4) as f64;
                geoms[i] = ctx.compute_geom(i, poses[i]);
            }
            let after_total = ctx.total_cost(&poses, &geoms);
            let after_local = ctx.local_cost(&index, &set, &poses, &geoms);
            let d_total = after_total - before_total;
            let d_local = after_local - before_local;
            assert!(
                (d_total - d_local).abs() <= 1e-6 * (1.0 + d_total.abs()),
                "delta mismatch: total {d_total} vs local {d_local}"
            );
        }
    }
}
