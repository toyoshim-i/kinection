//! Read-only signal-integrity and copper return-path audit for routed/poured boards.

use kinection_model::geom::{point_in_polygon, point_to_segment_distance, segments_properly_cross};
use kinection_model::{round4, BoardState, NetRole, Point2D, Rect2D, TrackSegment, WorldPad};
use serde::{Deserialize, Serialize};
use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap, HashMap, VecDeque};

const AUDIT_GRID_MM: f64 = 0.35;
const RETURN_RATIO_LIMIT: f64 = 1.5;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ReturnPathEntry {
    pub hub_path: String,
    pub component_path: String,
    pub net: String,
    pub straight_mm: f64,
    pub copper_path_mm: Option<f64>,
    pub ratio: Option<f64>,
    pub flagged: bool,
    pub from_pad: Point2D,
    pub to_pad: Option<Point2D>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DiffPairCrossing {
    pub layer: String,
    pub aggressor_net: String,
    pub width_mm: f64,
    pub at: Point2D,
    pub angle_deg: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ParallelAggressor {
    pub layer: String,
    pub aggressor_net: String,
    pub overlap_mm: f64,
    pub min_dist_mm: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DiffPairAudit {
    pub name: String,
    pub pos_net: String,
    pub neg_net: String,
    pub total_mm: f64,
    pub ref_covered_mm: f64,
    pub ref_coverage_pct: f64,
    pub crossings: Vec<DiffPairCrossing>,
    pub parallel_aggressors: Vec<ParallelAggressor>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PourIslandAlert {
    pub net: String,
    pub layer: String,
    pub area_mm2: f64,
    pub bbox: Rect2D,
    pub trapped_pads: Vec<String>,
    pub trapped_vias: usize,
    pub has_active_items: bool,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Bend90Finding {
    pub net: String,
    pub layer: String,
    pub at: Point2D,
    pub angle_deg: f64,
    pub high_priority: bool,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FootprintCopperViolation {
    pub kind: String,
    pub net: String,
    pub layer: String,
    pub component_path: String,
    pub at: Point2D,
    pub actual_gap_mm: f64,
    pub required_gap_mm: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MaskOpeningViolation {
    pub kind: String,
    pub net: String,
    pub layer: String,
    pub component_path: String,
    pub at: Point2D,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AuditSummary {
    pub flagged_return_paths: usize,
    pub diffpair_crossings: usize,
    pub active_pour_islands: usize,
    pub empty_pour_islands: usize,
    pub bends_90deg: usize,
    pub high_priority_bends_90deg: usize,
    #[serde(default)]
    pub footprint_copper_violations: usize,
    #[serde(default)]
    pub mask_opening_violations: usize,
    #[serde(default)]
    pub outline_errors: usize,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AuditReport {
    pub passed: bool,
    pub return_paths: Vec<ReturnPathEntry>,
    pub diffpairs: Vec<DiffPairAudit>,
    pub pour_islands: Vec<PourIslandAlert>,
    pub bends_90deg: Vec<Bend90Finding>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub footprint_copper_violations: Vec<FootprintCopperViolation>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub mask_opening_violations: Vec<MaskOpeningViolation>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub outline_diagnostics: Vec<kinection_model::Diagnostic>,
    pub summary: AuditSummary,
}

fn is_ground_net(board: &BoardState, name: &str) -> bool {
    let upper = name.to_ascii_uppercase();
    let tail = upper.rsplit('.').next().unwrap_or(&upper);
    let named_gnd = matches!(
        tail,
        "GND" | "AGND" | "DGND" | "PGND" | "VSS" | "VSSA" | "VSSD"
    ) || tail.starts_with("GND")
        || tail.ends_with("_GND");
    named_gnd
        || board
            .find_net(name)
            .is_some_and(|n| n.role == NetRole::Pour && named_gnd)
}

fn is_high_priority_bend_net(board: &BoardState, net: &str) -> bool {
    if board
        .rules
        .diffpairs
        .iter()
        .any(|dp| dp.pos_net == net || dp.neg_net == net)
    {
        return true;
    }
    let upper = net.to_ascii_uppercase();
    ["CLK", "CLOCK", "XIN", "XOUT", "XTAL", "OSC"]
        .iter()
        .any(|kw| upper.contains(kw))
}

struct CopperGrid {
    bbox: Rect2D,
    pitch: f64,
    cols: usize,
    rows: usize,
    layer_idx: HashMap<String, usize>,
    /// `[layer_idx][row * cols + col]` — true where `net` copper (zone fill minus obstacles, or track) exists.
    filled: Vec<Vec<bool>>,
}

impl CopperGrid {
    fn from_board_for_net(
        board: &BoardState,
        net_name: &str,
        all_pads: &[WorldPad],
    ) -> Option<Self> {
        let bbox = board.outline.bbox().or_else(|| {
            let pts: Vec<Point2D> = all_pads.iter().map(|p| p.center).collect();
            Rect2D::from_points(&pts)
        })?;
        let pitch = AUDIT_GRID_MM;
        let max_dim = bbox.width().max(bbox.height());
        let pitch = if max_dim / pitch > 280.0 {
            (max_dim / 280.0).max(pitch)
        } else {
            pitch
        };
        let cols = ((bbox.width() / pitch).ceil() as usize + 1).max(2);
        let rows = ((bbox.height() / pitch).ceil() as usize + 1).max(2);
        let layers = &board.stackup.copper_layers;
        let mut layer_idx = HashMap::new();
        let mut filled = Vec::with_capacity(layers.len());

        let outer_poly = if board.outline.outer.is_empty() {
            Vec::new()
        } else {
            board.outline.outer.discretize(0.1)
        };
        let cutout_polys: Vec<Vec<Point2D>> = board
            .outline
            .cutouts
            .iter()
            .map(|c| c.discretize(0.1))
            .filter(|p| p.len() >= 3)
            .collect();

        for (li, layer) in layers.iter().enumerate() {
            layer_idx.insert(layer.clone(), li);
            let mut grid = vec![false; cols * rows];

            // 1. Mark zone polygons owned by `net_name` on this layer (respecting higher-priority zones & keepouts).
            let own_zones: Vec<_> = board
                .zones
                .iter()
                .filter(|z| z.net == net_name && &z.layer == layer && z.polygon.len() >= 3)
                .collect();
            if !own_zones.is_empty() {
                let other_zones: Vec<_> = board
                    .zones
                    .iter()
                    .filter(|z| z.net != net_name && &z.layer == layer && z.polygon.len() >= 3)
                    .collect();
                for r in 0..rows {
                    let v = bbox.v0 + (r as f64) * pitch;
                    for c in 0..cols {
                        let u = bbox.u0 + (c as f64) * pitch;
                        let pt = Point2D::new(u, v);
                        if outer_poly.len() >= 3 && !point_in_polygon(pt, &outer_poly) {
                            continue;
                        }
                        if cutout_polys.iter().any(|cp| point_in_polygon(pt, cp)) {
                            continue;
                        }
                        let Some(own_pri) = own_zones
                            .iter()
                            .filter(|z| point_in_polygon(pt, &z.polygon))
                            .map(|z| z.priority)
                            .max()
                        else {
                            continue;
                        };
                        if other_zones
                            .iter()
                            .any(|oz| oz.priority >= own_pri && point_in_polygon(pt, &oz.polygon))
                        {
                            continue;
                        }
                        if board.keepouts.iter().any(|ko| {
                            ko.forbid_copperpour
                                && ko.applies_to_layer(layer)
                                && !ko.allows_net(net_name)
                                && ko.polygon.len() >= 3
                                && point_in_polygon(pt, &ko.polygon)
                        }) {
                            continue;
                        }
                        grid[r * cols + c] = true;
                    }
                }

                // Carve other-net tracks, vias, and pads out of poured cells.
                let carve_seg = |grid: &mut [bool], a: Point2D, b: Point2D, rad: f64| {
                    let sb = Rect2D::new(a.u, a.v, b.u, b.v).expand(rad + pitch);
                    let c0 = (((sb.u0 - bbox.u0) / pitch).floor() as isize)
                        .clamp(0, cols as isize - 1) as usize;
                    let c1 = (((sb.u1 - bbox.u0) / pitch).ceil() as isize)
                        .clamp(0, cols as isize - 1) as usize;
                    let r0 = (((sb.v0 - bbox.v0) / pitch).floor() as isize)
                        .clamp(0, rows as isize - 1) as usize;
                    let r1 = (((sb.v1 - bbox.v0) / pitch).ceil() as isize)
                        .clamp(0, rows as isize - 1) as usize;
                    for r in r0..=r1 {
                        let v = bbox.v0 + (r as f64) * pitch;
                        for c in c0..=c1 {
                            if grid[r * cols + c] {
                                let u = bbox.u0 + (c as f64) * pitch;
                                if point_to_segment_distance(Point2D::new(u, v), a, b) <= rad {
                                    grid[r * cols + c] = false;
                                }
                            }
                        }
                    }
                };
                let clr = board.rules.min_clearance_mm;
                for seg in &board.tracks {
                    if seg.net != net_name && &seg.layer == layer {
                        carve_seg(&mut grid, seg.start, seg.end, seg.width_mm * 0.5 + clr);
                    }
                }
                for via in &board.vias {
                    if via.net != net_name && board.via_spans_layer(via, layer) {
                        carve_seg(&mut grid, via.at, via.at, via.diameter_mm * 0.5 + clr);
                    }
                }
                for pad in all_pads {
                    if pad.net.as_deref() == Some(net_name) {
                        continue;
                    }
                    if pad.copper_layers.iter().any(|l| l == layer) {
                        let rad = pad.size_w.min(pad.size_h) * 0.5 + clr;
                        carve_seg(&mut grid, pad.center, pad.center, rad);
                    }
                }
            }

            // 2. Always mark own-net tracks as conductive copper cells on this layer.
            for seg in &board.tracks {
                if seg.net == net_name && &seg.layer == layer {
                    let rad = (seg.width_mm * 0.5).max(pitch * 0.65);
                    let sb = Rect2D::new(seg.start.u, seg.start.v, seg.end.u, seg.end.v)
                        .expand(rad + pitch);
                    let c0 = (((sb.u0 - bbox.u0) / pitch).floor() as isize)
                        .clamp(0, cols as isize - 1) as usize;
                    let c1 = (((sb.u1 - bbox.u0) / pitch).ceil() as isize)
                        .clamp(0, cols as isize - 1) as usize;
                    let r0 = (((sb.v0 - bbox.v0) / pitch).floor() as isize)
                        .clamp(0, rows as isize - 1) as usize;
                    let r1 = (((sb.v1 - bbox.v0) / pitch).ceil() as isize)
                        .clamp(0, rows as isize - 1) as usize;
                    for r in r0..=r1 {
                        let v = bbox.v0 + (r as f64) * pitch;
                        for c in c0..=c1 {
                            let u = bbox.u0 + (c as f64) * pitch;
                            if point_to_segment_distance(Point2D::new(u, v), seg.start, seg.end)
                                <= rad
                            {
                                grid[r * cols + c] = true;
                            }
                        }
                    }
                }
            }

            filled.push(grid);
        }

        Some(Self {
            bbox,
            pitch,
            cols,
            rows,
            layer_idx,
            filled,
        })
    }

    fn cell_of(&self, pt: Point2D) -> (usize, usize) {
        let c = (((pt.u - self.bbox.u0) / self.pitch).round() as isize)
            .clamp(0, self.cols as isize - 1) as usize;
        let r = (((pt.v - self.bbox.v0) / self.pitch).round() as isize)
            .clamp(0, self.rows as isize - 1) as usize;
        (c, r)
    }

    fn nearest_filled(&self, li: usize, pt: Point2D) -> Option<(usize, usize)> {
        let (c0, r0) = self.cell_of(pt);
        for rad in 0..=3isize {
            for dr in -rad..=rad {
                for dc in -rad..=rad {
                    let c = c0 as isize + dc;
                    let r = r0 as isize + dr;
                    if c >= 0 && (c as usize) < self.cols && r >= 0 && (r as usize) < self.rows {
                        let (uc, ur) = (c as usize, r as usize);
                        if self.filled[li][ur * self.cols + uc] {
                            return Some((uc, ur));
                        }
                    }
                }
            }
        }
        None
    }

    fn has_copper_at(&self, layer: &str, pt: Point2D) -> bool {
        let Some(&li) = self.layer_idx.get(layer) else {
            return false;
        };
        let (c, r) = self.cell_of(pt);
        self.filled[li][r * self.cols + c]
    }
}

#[derive(Copy, Clone, PartialEq)]
struct DState {
    dist: f64,
    node: usize,
}
impl Eq for DState {}
impl Ord for DState {
    fn cmp(&self, other: &Self) -> Ordering {
        other.dist.total_cmp(&self.dist)
    }
}
impl PartialOrd for DState {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

/// Analyze GND return-path loops, differential-pair reference-plane integrity, active-pad
/// pour islands, and 90-degree copper corners without modifying `board`.
pub fn audit_board(board: &BoardState) -> AuditReport {
    let all_pads = board.world_pads();

    let mut relevant_nets: BTreeSet<String> = BTreeSet::new();
    for z in &board.zones {
        relevant_nets.insert(z.net.clone());
    }
    for n in &board.nets {
        if is_ground_net(board, &n.name) {
            relevant_nets.insert(n.name.clone());
        }
    }
    let mut grids: BTreeMap<String, CopperGrid> = BTreeMap::new();
    for net in &relevant_nets {
        if let Some(g) = CopperGrid::from_board_for_net(board, net, &all_pads) {
            grids.insert(net.clone(), g);
        }
    }

    let return_paths = audit_return_paths(board, &all_pads, &grids);
    let diffpairs = audit_diffpairs(board, &grids);
    let pour_islands = audit_pour_islands(board, &all_pads, &grids);
    let bends_90deg = audit_90deg_bends(board);
    let footprint_copper_violations = audit_footprint_copper(board);
    let mask_opening_violations = audit_mask_openings(board, &all_pads);
    let outline_diagnostics = board.validate_outline();

    let flagged_return_paths = return_paths.iter().filter(|r| r.flagged).count();
    let diffpair_crossings = diffpairs.iter().map(|d| d.crossings.len()).sum();
    let active_pour_islands = pour_islands.iter().filter(|i| i.has_active_items).count();
    let empty_pour_islands = pour_islands.len().saturating_sub(active_pour_islands);
    let high_priority_bends_90deg = bends_90deg.iter().filter(|b| b.high_priority).count();
    let fp_cu_count = footprint_copper_violations.len();
    let mask_count = mask_opening_violations.len();
    let outline_errors = outline_diagnostics.len();
    let passed = flagged_return_paths == 0
        && diffpair_crossings == 0
        && active_pour_islands == 0
        && high_priority_bends_90deg == 0
        && fp_cu_count == 0
        && mask_count == 0
        && outline_errors == 0;

    AuditReport {
        passed,
        return_paths,
        diffpairs,
        pour_islands,
        footprint_copper_violations,
        mask_opening_violations,
        outline_diagnostics,
        summary: AuditSummary {
            flagged_return_paths,
            diffpair_crossings,
            active_pour_islands,
            empty_pour_islands,
            bends_90deg: bends_90deg.len(),
            high_priority_bends_90deg,
            footprint_copper_violations: fp_cu_count,
            mask_opening_violations: mask_count,
            outline_errors,
        },
        bends_90deg,
    }
}

fn audit_footprint_copper(board: &BoardState) -> Vec<FootprintCopperViolation> {
    let fp_copper = board.world_footprint_copper();
    if fp_copper.is_empty() {
        return Vec::new();
    }
    let mut out = Vec::new();
    for seg in &board.tracks {
        let req_clr = board
            .find_net(&seg.net)
            .map_or(board.rules.min_clearance_mm, |n| {
                board.rules.effective_clearance(n)
            });
        let half_w = seg.width_mm * 0.5;
        let seg_bb = Rect2D::new(seg.start.u, seg.start.v, seg.end.u, seg.end.v)
            .expand(half_w + req_clr + 0.05);
        for gfx in &fp_copper {
            if gfx.layer != seg.layer || gfx.allows_net(&seg.net) || !gfx.bbox.intersects(seg_bb) {
                continue;
            }
            let gap = (gfx.dist_to_segment(seg.start, seg.end) - half_w).max(0.0);
            if gap < req_clr - 1e-4 {
                out.push(FootprintCopperViolation {
                    kind: "track".into(),
                    net: seg.net.clone(),
                    layer: seg.layer.clone(),
                    component_path: gfx.component_path.clone(),
                    at: seg.start.lerp(seg.end, 0.5).round4(),
                    actual_gap_mm: round4(gap),
                    required_gap_mm: round4(req_clr),
                });
            }
        }
    }
    for via in &board.vias {
        let req_clr = board
            .find_net(&via.net)
            .map_or(board.rules.min_clearance_mm, |n| {
                board.rules.effective_clearance(n)
            });
        let vr = via.diameter_mm * 0.5;
        for gfx in &fp_copper {
            if !board.via_spans_layer(via, &gfx.layer)
                || gfx.allows_net(&via.net)
                || !gfx.bbox.expand(vr + req_clr + 0.05).contains(via.at)
            {
                continue;
            }
            let gap = (gfx.dist_to_point(via.at) - vr).max(0.0);
            if gap < req_clr - 1e-4 {
                out.push(FootprintCopperViolation {
                    kind: "via".into(),
                    net: via.net.clone(),
                    layer: gfx.layer.clone(),
                    component_path: gfx.component_path.clone(),
                    at: via.at.round4(),
                    actual_gap_mm: round4(gap),
                    required_gap_mm: round4(req_clr),
                });
            }
        }
    }
    out
}

fn audit_mask_openings(board: &BoardState, all_pads: &[WorldPad]) -> Vec<MaskOpeningViolation> {
    let openings = board.world_mask_openings();
    if openings.is_empty() {
        return Vec::new();
    }
    let mut out = Vec::new();
    for seg in &board.tracks {
        for op in &openings {
            if op.copper_layer != seg.layer {
                continue;
            }
            if op.segment_intrudes_outside_own_pads(
                seg.start,
                seg.end,
                seg.width_mm,
                &seg.net,
                all_pads,
            ) {
                out.push(MaskOpeningViolation {
                    kind: "track".into(),
                    net: seg.net.clone(),
                    layer: seg.layer.clone(),
                    component_path: op.component_path.clone(),
                    at: seg.start.lerp(seg.end, 0.5).round4(),
                });
            }
        }
    }
    for via in &board.vias {
        let vr = via.diameter_mm * 0.5;
        for op in &openings {
            if board.via_spans_layer(via, &op.copper_layer) && op.via_intrudes(via.at, vr) {
                out.push(MaskOpeningViolation {
                    kind: "via".into(),
                    net: via.net.clone(),
                    layer: op.copper_layer.clone(),
                    component_path: op.component_path.clone(),
                    at: via.at.round4(),
                });
            }
        }
    }
    out
}

fn audit_return_paths(
    board: &BoardState,
    all_pads: &[WorldPad],
    grids: &BTreeMap<String, CopperGrid>,
) -> Vec<ReturnPathEntry> {
    let mut results = Vec::new();
    let mut via_links_by_net: HashMap<String, Vec<(usize, usize, usize, usize)>> = HashMap::new();
    for (net, g) in grids {
        let mut links = Vec::new();
        for via in &board.vias {
            if &via.net != net {
                continue;
            }
            let spanned: Vec<usize> = board
                .stackup
                .copper_layers
                .iter()
                .enumerate()
                .filter(|(_, l)| board.via_spans_layer(via, l))
                .map(|(li, _)| li)
                .collect();
            let (c, r) = g.cell_of(via.at);
            for i in 0..spanned.len() {
                for j in (i + 1)..spanned.len() {
                    links.push((spanned[i], spanned[j], c, r));
                }
            }
        }
        via_links_by_net.insert(net.clone(), links);
    }

    // Group nearby_group members by (hub_path, gnd_net) so Dijkstra runs once per hub.
    let mut hub_members: BTreeMap<(String, String), BTreeSet<String>> = BTreeMap::new();
    for group in &board.nearby_groups {
        let Some(hub) = board
            .find_component(&group.hub_path)
            .filter(|c| c.placement.is_some())
        else {
            continue;
        };
        let hub_gnd_nets: BTreeSet<String> = all_pads
            .iter()
            .filter(|p| p.component_path == hub.path)
            .filter_map(|p| p.net.clone())
            .filter(|n| is_ground_net(board, n))
            .collect();
        for gnd_net in hub_gnd_nets {
            let entry = hub_members.entry((hub.path.clone(), gnd_net)).or_default();
            for m in &group.members {
                if let Some(mc) = board.find_component(m).filter(|c| c.placement.is_some()) {
                    if mc.path != hub.path {
                        entry.insert(mc.path.clone());
                    }
                }
            }
        }
    }

    for ((hub_path, gnd_net), members) in hub_members {
        let Some(g) = grids.get(&gnd_net) else {
            continue;
        };
        let hub_pads: Vec<&WorldPad> = all_pads
            .iter()
            .filter(|p| p.component_path == hub_path && p.net.as_deref() == Some(gnd_net.as_str()))
            .collect();
        if hub_pads.is_empty() {
            continue;
        }
        let plane = g.cols * g.rows;
        let n_layers = g.filled.len();
        let mut dist = vec![f64::INFINITY; n_layers * plane];
        let mut heap = BinaryHeap::new();
        for hp in &hub_pads {
            for layer in &hp.copper_layers {
                if let Some(&li) = g.layer_idx.get(layer) {
                    if let Some((c, r)) = g.nearest_filled(li, hp.center) {
                        let node = li * plane + r * g.cols + c;
                        if dist[node] > 0.0 {
                            dist[node] = 0.0;
                            heap.push(DState { dist: 0.0, node });
                        }
                    }
                }
            }
        }
        let via_adj = {
            let mut m: HashMap<usize, Vec<usize>> = HashMap::new();
            if let Some(links) = via_links_by_net.get(&gnd_net) {
                for &(l0, l1, c, r) in links {
                    let a = l0 * plane + r * g.cols + c;
                    let b = l1 * plane + r * g.cols + c;
                    m.entry(a).or_default().push(b);
                    m.entry(b).or_default().push(a);
                }
            }
            m
        };
        let via_cost = board.stackup.thickness_mm.max(0.2);
        while let Some(DState { dist: d, node }) = heap.pop() {
            if d > dist[node] + 1e-9 {
                continue;
            }
            let li = node / plane;
            let rem = node % plane;
            let r = rem / g.cols;
            let c = rem % g.cols;
            for (dc, dr) in [
                (1isize, 0),
                (-1, 0),
                (0, 1),
                (0, -1),
                (1, 1),
                (-1, 1),
                (1, -1),
                (-1, -1),
            ] {
                let nc = c as isize + dc;
                let nr = r as isize + dr;
                if nc < 0 || nc >= g.cols as isize || nr < 0 || nr >= g.rows as isize {
                    continue;
                }
                let idx = nr as usize * g.cols + nc as usize;
                if !g.filled[li][idx] {
                    continue;
                }
                let step = g.pitch
                    * if dc != 0 && dr != 0 {
                        std::f64::consts::SQRT_2
                    } else {
                        1.0
                    };
                let nnode = li * plane + idx;
                let nd = d + step;
                if nd < dist[nnode] {
                    dist[nnode] = nd;
                    heap.push(DState {
                        dist: nd,
                        node: nnode,
                    });
                }
            }
            if let Some(nbrs) = via_adj.get(&node) {
                for &nn in nbrs {
                    let nd = d + via_cost;
                    if nd < dist[nn] {
                        dist[nn] = nd;
                        heap.push(DState { dist: nd, node: nn });
                    }
                }
            }
        }

        for member_path in members {
            let member_pads: Vec<&WorldPad> = all_pads
                .iter()
                .filter(|p| {
                    p.component_path == member_path && p.net.as_deref() == Some(gnd_net.as_str())
                })
                .collect();
            let Some(mp) = member_pads.first() else {
                continue;
            };
            let (straight_mm, best_hp) = hub_pads
                .iter()
                .map(|hp| (mp.center.dist(hp.center), hp.center))
                .min_by(|a, b| a.0.total_cmp(&b.0))
                .unwrap();
            let mut best_path = f64::INFINITY;
            for layer in &mp.copper_layers {
                if let Some(&li) = g.layer_idx.get(layer) {
                    if let Some((c, r)) = g.nearest_filled(li, mp.center) {
                        best_path = best_path.min(dist[li * plane + r * g.cols + c]);
                    }
                }
            }
            let copper_path_mm = best_path.is_finite().then(|| round4(best_path));
            let ratio = copper_path_mm.map(|cp| round4(cp / straight_mm.max(0.5)));
            let flagged = match ratio {
                None => true,
                Some(r) => {
                    r > RETURN_RATIO_LIMIT && copper_path_mm.unwrap_or(0.0) > straight_mm + 2.0
                }
            };
            results.push(ReturnPathEntry {
                hub_path: hub_path.clone(),
                component_path: member_path,
                net: gnd_net.clone(),
                straight_mm: round4(straight_mm),
                copper_path_mm,
                ratio,
                flagged,
                from_pad: mp.center.round4(),
                to_pad: Some(best_hp.round4()),
            });
        }
    }
    results
}

fn segment_intersection_point(a: Point2D, b: Point2D, c: Point2D, d: Point2D) -> Option<Point2D> {
    let r = Point2D::new(b.u - a.u, b.v - a.v);
    let s = Point2D::new(d.u - c.u, d.v - c.v);
    let denom = r.u * s.v - r.v * s.u;
    if denom.abs() <= 1e-9 {
        return None;
    }
    let t = ((c.u - a.u) * s.v - (c.v - a.v) * s.u) / denom;
    Some(Point2D::new(a.u + t * r.u, a.v + t * r.v).round4())
}

fn audit_diffpairs(board: &BoardState, grids: &BTreeMap<String, CopperGrid>) -> Vec<DiffPairAudit> {
    let gnd_nets: Vec<&str> = grids
        .keys()
        .filter(|n| is_ground_net(board, n))
        .map(String::as_str)
        .collect();
    let mut out = Vec::new();

    for dp in &board.rules.diffpairs {
        let dp_segs: Vec<&TrackSegment> = board
            .tracks
            .iter()
            .filter(|t| t.net == dp.pos_net || t.net == dp.neg_net)
            .collect();
        let mut crossings = Vec::new();
        let mut parallel_aggressors = Vec::new();
        let mut total_mm = 0.0;
        let mut ref_covered_mm = 0.0;
        let par_thresh = (3.0 * dp.gap_mm).max(1.0);

        for seg in &dp_segs {
            let len = seg.length_mm();
            if len <= 1e-4 {
                continue;
            }
            total_mm += len;
            let Some(li) = board.stackup.layer_index(&seg.layer) else {
                continue;
            };
            let adj_layers: Vec<&str> = board
                .stackup
                .copper_layers
                .iter()
                .enumerate()
                .filter(|(oi, _)| oi.abs_diff(li) == 1)
                .map(|(_, l)| l.as_str())
                .collect();

            // Sample continuous reference-plane coverage on adjacent layer(s).
            let samples = ((len / 0.25).ceil() as usize).max(1);
            let mut covered = 0usize;
            for k in 0..=samples {
                let pt = seg.start.lerp(seg.end, (k as f64) / (samples as f64));
                let has_ref = adj_layers.iter().any(|adj| {
                    gnd_nets
                        .iter()
                        .any(|gn| grids.get(*gn).is_some_and(|g| g.has_copper_at(adj, pt)))
                });
                if has_ref {
                    covered += 1;
                }
            }
            ref_covered_mm += len * (covered as f64) / ((samples + 1) as f64);

            let v1 = (seg.end.u - seg.start.u, seg.end.v - seg.start.v);
            let l1 = v1.0.hypot(v1.1);
            for other in &board.tracks {
                if other.net == dp.pos_net
                    || other.net == dp.neg_net
                    || is_ground_net(board, &other.net)
                {
                    continue;
                }
                let is_adj = adj_layers.contains(&other.layer.as_str());
                let is_same = other.layer == seg.layer;
                if !is_adj && !is_same {
                    continue;
                }
                let v2 = (other.end.u - other.start.u, other.end.v - other.start.v);
                let l2 = v2.0.hypot(v2.1);
                if l2 <= 1e-4 {
                    continue;
                }
                let cos_a = ((v1.0 * v2.0 + v1.1 * v2.1) / (l1 * l2)).clamp(-1.0, 1.0);
                if is_adj
                    && segments_properly_cross(seg.start, seg.end, other.start, other.end, 1e-6)
                {
                    let at = segment_intersection_point(seg.start, seg.end, other.start, other.end)
                        .unwrap_or_else(|| seg.start.lerp(seg.end, 0.5).round4());
                    let angle_deg = round4(cos_a.abs().acos().to_degrees());
                    crossings.push(DiffPairCrossing {
                        layer: other.layer.clone(),
                        aggressor_net: other.net.clone(),
                        width_mm: other.width_mm,
                        at,
                        angle_deg,
                    });
                } else if cos_a.abs() >= 0.965 {
                    let d = point_to_segment_distance(other.start, seg.start, seg.end)
                        .min(point_to_segment_distance(other.end, seg.start, seg.end))
                        .min(point_to_segment_distance(seg.start, other.start, other.end))
                        .min(point_to_segment_distance(seg.end, other.start, other.end));
                    if d <= par_thresh {
                        let ux = v1.0 / l1;
                        let uy = v1.1 / l1;
                        let p0 = ((other.start.u - seg.start.u) * ux
                            + (other.start.v - seg.start.v) * uy)
                            .clamp(0.0, l1);
                        let p1 = ((other.end.u - seg.start.u) * ux
                            + (other.end.v - seg.start.v) * uy)
                            .clamp(0.0, l1);
                        let overlap = (p1 - p0).abs();
                        if overlap >= 0.5 {
                            parallel_aggressors.push(ParallelAggressor {
                                layer: other.layer.clone(),
                                aggressor_net: other.net.clone(),
                                overlap_mm: round4(overlap),
                                min_dist_mm: round4(d),
                            });
                        }
                    }
                }
            }
        }

        let ref_coverage_pct = if total_mm > 1e-4 {
            round4((ref_covered_mm / total_mm) * 100.0)
        } else {
            100.0
        };
        out.push(DiffPairAudit {
            name: dp.name.clone(),
            pos_net: dp.pos_net.clone(),
            neg_net: dp.neg_net.clone(),
            total_mm: round4(total_mm),
            ref_covered_mm: round4(ref_covered_mm),
            ref_coverage_pct,
            crossings,
            parallel_aggressors,
        });
    }
    out
}

fn audit_pour_islands(
    board: &BoardState,
    all_pads: &[WorldPad],
    grids: &BTreeMap<String, CopperGrid>,
) -> Vec<PourIslandAlert> {
    let mut alerts = Vec::new();
    let zone_nets: BTreeSet<String> = board.zones.iter().map(|z| z.net.clone()).collect();

    for net in zone_nets {
        let Some(g) = grids.get(&net) else {
            continue;
        };
        let cell_area = g.pitch * g.pitch;
        for (li, layer) in board.stackup.copper_layers.iter().enumerate() {
            if !board
                .zones
                .iter()
                .any(|z| z.net == net && &z.layer == layer)
            {
                continue;
            }
            let filled = &g.filled[li];
            let mut visited = vec![false; filled.len()];
            type IslandComp = (usize, Rect2D, Vec<(usize, usize)>);
            let mut comps: Vec<IslandComp> = Vec::new();
            let mut q = VecDeque::new();

            for r in 0..g.rows {
                for c in 0..g.cols {
                    let start = r * g.cols + c;
                    if !filled[start] || visited[start] {
                        continue;
                    }
                    visited[start] = true;
                    q.push_back((c, r));
                    let mut cells = Vec::new();
                    let (mut u0, mut v0, mut u1, mut v1) = (
                        f64::INFINITY,
                        f64::INFINITY,
                        f64::NEG_INFINITY,
                        f64::NEG_INFINITY,
                    );
                    while let Some((cc, cr)) = q.pop_front() {
                        let u = g.bbox.u0 + (cc as f64) * g.pitch;
                        let v = g.bbox.v0 + (cr as f64) * g.pitch;
                        u0 = u0.min(u);
                        v0 = v0.min(v);
                        u1 = u1.max(u);
                        v1 = v1.max(v);
                        cells.push((cc, cr));
                        for (dc, dr) in [(1isize, 0), (-1, 0), (0, 1), (0, -1)] {
                            let nc = cc as isize + dc;
                            let nr = cr as isize + dr;
                            if nc < 0 || nc >= g.cols as isize || nr < 0 || nr >= g.rows as isize {
                                continue;
                            }
                            let ni = nr as usize * g.cols + nc as usize;
                            if filled[ni] && !visited[ni] {
                                visited[ni] = true;
                                q.push_back((nc as usize, nr as usize));
                            }
                        }
                    }
                    comps.push((cells.len(), Rect2D::new(u0, v0, u1, v1).round4(), cells));
                }
            }

            if comps.len() <= 1 {
                continue;
            }
            comps.sort_by(|a, b| b.0.cmp(&a.0));
            // Skip the largest (main) plane; flag every disconnected island.
            for (count, bbox, cells) in comps.into_iter().skip(1) {
                let cell_set: BTreeSet<(usize, usize)> = cells.into_iter().collect();
                let trapped_pads: Vec<String> = all_pads
                    .iter()
                    .filter(|p| {
                        p.net.as_deref() == Some(net.as_str())
                            && p.copper_layers.iter().any(|l| l == layer)
                            && cell_set.contains(&g.cell_of(p.center))
                    })
                    .map(|p| format!("{}.{}", p.component_path, p.pad_number))
                    .collect();
                let trapped_vias = board
                    .vias
                    .iter()
                    .filter(|v| {
                        v.net == net
                            && board.via_spans_layer(v, layer)
                            && cell_set.contains(&g.cell_of(v.at))
                    })
                    .count();
                let has_active_items = !trapped_pads.is_empty() || trapped_vias > 0;
                alerts.push(PourIslandAlert {
                    net: net.clone(),
                    layer: layer.clone(),
                    area_mm2: round4((count as f64) * cell_area),
                    bbox,
                    trapped_pads,
                    trapped_vias,
                    has_active_items,
                });
            }
        }
    }

    alerts.sort_by(|a, b| {
        b.has_active_items
            .cmp(&a.has_active_items)
            .then_with(|| b.area_mm2.total_cmp(&a.area_mm2))
    });
    alerts
}

fn audit_90deg_bends(board: &BoardState) -> Vec<Bend90Finding> {
    // Group track endpoint vectors by quantized (net, layer, u, v).
    type CornerKey = (String, String, i64, i64);
    let mut vertices: BTreeMap<CornerKey, Vec<(f64, f64)>> = BTreeMap::new();
    for seg in &board.tracks {
        let len = seg.length_mm();
        if len <= 1e-4 {
            continue;
        }
        let key_s = (
            seg.net.clone(),
            seg.layer.clone(),
            (seg.start.u * 100.0).round() as i64,
            (seg.start.v * 100.0).round() as i64,
        );
        let key_e = (
            seg.net.clone(),
            seg.layer.clone(),
            (seg.end.u * 100.0).round() as i64,
            (seg.end.v * 100.0).round() as i64,
        );
        let du = (seg.end.u - seg.start.u) / len;
        let dv = (seg.end.v - seg.start.v) / len;
        vertices.entry(key_s).or_default().push((du, dv));
        vertices.entry(key_e).or_default().push((-du, -dv));
    }

    let mut findings = Vec::new();
    for ((net, layer, qu, qv), dirs) in vertices {
        // Only inspect true 2-way corners (skip T-junctions / pad fanout hubs).
        if dirs.len() != 2 {
            continue;
        }
        let dot = (dirs[0].0 * dirs[1].0 + dirs[0].1 * dirs[1].1).clamp(-1.0, 1.0);
        // Flag ~90-degree (or sharper) corners: interior angle <= 99 degrees (`dot >= -0.15`).
        if dot >= -0.15 {
            let angle_deg = round4(dot.acos().to_degrees());
            findings.push(Bend90Finding {
                high_priority: is_high_priority_bend_net(board, &net),
                net,
                layer,
                at: Point2D::new(round4(qu as f64 / 100.0), round4(qv as f64 / 100.0)),
                angle_deg,
            });
        }
    }
    findings.sort_by(|a, b| {
        b.high_priority
            .cmp(&a.high_priority)
            .then_with(|| a.net.cmp(&b.net))
    });
    findings
}

#[cfg(test)]
mod tests {
    use super::*;
    use kinection_model::{
        ComponentInstance, ComponentPadBinding, ComponentSide, Contour, CopperZone, DesignRules,
        DiffPairConstraint, FootprintDef, LayerStackup, NetDef, PadDef, PadKind, PadRef, PadShape,
        Placement, PlacementConstraint, Provenance,
    };

    #[test]
    fn test_audit_detects_diffpair_crossing_and_90deg_clock_bend() {
        let mut board = BoardState::new(
            "audit_test",
            LayerStackup::two_layer(1.6),
            DesignRules::jlcpcb_2layer(),
        );
        board.outline.outer = Contour::rect(0.0, 0.0, 30.0, 20.0);
        board.rules.diffpairs.push(DiffPairConstraint {
            name: "USB_D".into(),
            pos_net: "USB_DP".into(),
            neg_net: "USB_DM".into(),
            width_mm: 0.25,
            gap_mm: 0.20,
            max_skew_mm: 0.5,
            min_width_mm: None,
            max_width_mm: None,
            min_gap_mm: None,
            max_gap_mm: None,
            pad_escape_mm: None,
            max_uncoupled_mm: None,
        });
        board.zones.push(CopperZone {
            id: "z1".into(),
            name: "GND_B".into(),
            net: "GND".into(),
            layer: "B.Cu".into(),
            polygon: Rect2D::new(1.0, 1.0, 29.0, 19.0).to_polygon(),
            priority: 0,
            clearance_mm: 0.25,
            min_thickness_mm: 0.2,
            thermal_gap_mm: 0.3,
            thermal_bridge_width_mm: 0.3,
        });
        // USB_DP on F.Cu crossed by PWR_V3 on B.Cu at (15, 10).
        board.tracks.push(TrackSegment {
            id: "dp".into(),
            net: "USB_DP".into(),
            layer: "F.Cu".into(),
            width_mm: 0.25,
            start: Point2D::new(5.0, 10.0),
            end: Point2D::new(25.0, 10.0),
            provenance: Provenance::Manual,
            locked: false,
        });
        board.tracks.push(TrackSegment {
            id: "cross".into(),
            net: "PWR_V3".into(),
            layer: "B.Cu".into(),
            width_mm: 0.4,
            start: Point2D::new(15.0, 4.0),
            end: Point2D::new(15.0, 16.0),
            provenance: Provenance::Manual,
            locked: false,
        });
        // 90-degree corner on clock net MCU.XIN.
        board.tracks.push(TrackSegment {
            id: "c1".into(),
            net: "MCU.XIN".into(),
            layer: "F.Cu".into(),
            width_mm: 0.2,
            start: Point2D::new(4.0, 4.0),
            end: Point2D::new(10.0, 4.0),
            provenance: Provenance::Manual,
            locked: false,
        });
        board.tracks.push(TrackSegment {
            id: "c2".into(),
            net: "MCU.XIN".into(),
            layer: "F.Cu".into(),
            width_mm: 0.2,
            start: Point2D::new(10.0, 4.0),
            end: Point2D::new(10.0, 8.0),
            provenance: Provenance::Manual,
            locked: false,
        });

        let rep = audit_board(&board);
        assert!(!rep.passed);
        assert_eq!(rep.summary.diffpair_crossings, 1);
        assert_eq!(rep.summary.high_priority_bends_90deg, 1);
        assert!(rep.diffpairs[0].ref_coverage_pct > 50.0);
    }

    #[test]
    fn test_audit_detects_isolated_active_pad_pour_island() {
        let mut board = BoardState::new(
            "island_audit",
            LayerStackup::two_layer(1.6),
            DesignRules::jlcpcb_2layer(),
        );
        board.outline.outer = Contour::rect(0.0, 0.0, 20.0, 20.0);
        board.footprints.insert(
            "FP:P".into(),
            FootprintDef {
                footprint_id: "FP:P".into(),
                pads: vec![PadDef {
                    number: "1".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::Rect,
                    local_x: 0.0,
                    local_y: 0.0,
                    local_angle_deg: 0.0,
                    size_w: 0.6,
                    size_h: 0.6,
                    drill_mm: None,
                    layers: vec!["B.Cu".into()],
                }],
                courtyards: vec![vec![(-0.5, -0.5), (0.5, -0.5), (0.5, 0.5), (-0.5, 0.5)]],
                silk_lines: Vec::new(),
                fab_lines: Vec::new(),
                raw_kicad_mod: None,
                ..Default::default()
            },
        );
        board.components.push(ComponentInstance {
            uuid: "u4".into(),
            path: "U4".into(),
            module_name: "U".into(),
            refdes: "U4".into(),
            value: "FLASH".into(),
            footprint_id: "FP:P".into(),
            mpn: None,
            dnp: false,
            properties: BTreeMap::new(),
            pads: vec![ComponentPadBinding {
                pad_number: "1".into(),
                port_name: "GND".into(),
                etype: "power_in".into(),
                net: Some("GND".into()),
                zone_connect: None,
            }],
            placement: Some(Placement::new(16.0, 10.0, 0.0, ComponentSide::Front)),
            constraint: PlacementConstraint::Locked,
            block_id: None,
            silk: None,
        });
        board.nets.push(NetDef {
            name: "GND".into(),
            width_mm: None,
            clearance_mm: None,
            current: None,
            netclass: None,
            diffpair: None,
            role: NetRole::Pour,
            pads: vec![PadRef {
                component_path: "U4".into(),
                component_ref: "U4".into(),
                pad_number: "1".into(),
                port_name: "GND".into(),
                etype: "power_in".into(),
            }],
            zone_connect: None,
        });
        board.zones.push(CopperZone {
            id: "z2".into(),
            name: "GND_B".into(),
            net: "GND".into(),
            layer: "B.Cu".into(),
            polygon: Rect2D::new(0.5, 0.5, 19.5, 19.5).to_polygon(),
            priority: 0,
            clearance_mm: 0.25,
            min_thickness_mm: 0.2,
            thermal_gap_mm: 0.3,
            thermal_bridge_width_mm: 0.3,
        });
        // Full-height non-GND track slices the B.Cu pour, trapping U4.1 in a smaller right island.
        board.tracks.push(TrackSegment {
            id: "cut".into(),
            net: "SIG".into(),
            layer: "B.Cu".into(),
            width_mm: 0.8,
            start: Point2D::new(12.0, 0.0),
            end: Point2D::new(12.0, 20.0),
            provenance: Provenance::Manual,
            locked: true,
        });

        let rep = audit_board(&board);
        assert_eq!(rep.summary.active_pour_islands, 1, "report: {rep:#?}");
        assert_eq!(rep.pour_islands[0].trapped_pads, vec!["U4.1".to_string()]);
    }

    #[test]
    fn test_audit_detects_net_tie_short_and_mask_opening_intrusion() {
        let mut board = BoardState::new(
            "fp_gfx_audit",
            LayerStackup::two_layer(1.6),
            DesignRules::jlcpcb_2layer(),
        );
        board.outline.outer = Contour::rect(0.0, 0.0, 40.0, 30.0);
        board.footprints.insert(
            "NetTie:NT2".into(),
            FootprintDef {
                footprint_id: "NetTie:NT2".into(),
                pads: vec![
                    PadDef {
                        number: "1".into(),
                        kind: PadKind::Smd,
                        shape: PadShape::Circle,
                        local_x: -2.0,
                        local_y: 0.0,
                        local_angle_deg: 0.0,
                        size_w: 2.0,
                        size_h: 2.0,
                        drill_mm: None,
                        layers: vec!["F.Cu".into()],
                    },
                    PadDef {
                        number: "2".into(),
                        kind: PadKind::Smd,
                        shape: PadShape::Circle,
                        local_x: 2.0,
                        local_y: 0.0,
                        local_angle_deg: 0.0,
                        size_w: 2.0,
                        size_h: 2.0,
                        drill_mm: None,
                        layers: vec!["F.Cu".into()],
                    },
                ],
                copper_graphics: vec![kinection_model::FootprintGraphic {
                    layer: "F.Cu".into(),
                    points: vec![(-2.0, -1.0), (2.0, -1.0), (2.0, 1.0), (-2.0, 1.0)],
                    stroke_width_mm: 0.0,
                    filled: true,
                }],
                net_tie_pad_groups: vec![vec!["1".into(), "2".into()]],
                ..Default::default()
            },
        );
        board.footprints.insert(
            "Edge:Fingers".into(),
            FootprintDef {
                footprint_id: "Edge:Fingers".into(),
                pads: vec![
                    PadDef {
                        number: "1".into(),
                        kind: PadKind::Smd,
                        shape: PadShape::Rect,
                        local_x: -1.5,
                        local_y: 0.0,
                        local_angle_deg: 0.0,
                        size_w: 1.4,
                        size_h: 8.0,
                        drill_mm: None,
                        layers: vec!["F.Cu".into()],
                    },
                    PadDef {
                        number: "2".into(),
                        kind: PadKind::Smd,
                        shape: PadShape::Rect,
                        local_x: 1.5,
                        local_y: 0.0,
                        local_angle_deg: 0.0,
                        size_w: 1.4,
                        size_h: 8.0,
                        drill_mm: None,
                        layers: vec!["F.Cu".into()],
                    },
                ],
                mask_openings: vec![kinection_model::FootprintGraphic {
                    layer: "F.Mask".into(),
                    points: vec![(-3.0, -4.0), (3.0, -4.0), (3.0, 4.0), (-3.0, 4.0)],
                    stroke_width_mm: 0.0,
                    filled: true,
                }],
                ..Default::default()
            },
        );
        board.components.push(ComponentInstance {
            uuid: "nt1".into(),
            path: "NT1".into(),
            module_name: "NetTie".into(),
            refdes: "NT1".into(),
            value: "NetTie".into(),
            footprint_id: "NetTie:NT2".into(),
            mpn: None,
            dnp: false,
            properties: BTreeMap::new(),
            pads: vec![
                ComponentPadBinding {
                    pad_number: "1".into(),
                    port_name: "1".into(),
                    etype: "passive".into(),
                    net: Some("GND".into()),
                    zone_connect: None,
                },
                ComponentPadBinding {
                    pad_number: "2".into(),
                    port_name: "2".into(),
                    etype: "passive".into(),
                    net: Some("AGND".into()),
                    zone_connect: None,
                },
            ],
            placement: Some(Placement::new(10.0, 15.0, 0.0, ComponentSide::Front)),
            constraint: PlacementConstraint::Locked,
            block_id: None,
            silk: None,
        });
        board.components.push(ComponentInstance {
            uuid: "j1".into(),
            path: "J_SLOT".into(),
            module_name: "Edge".into(),
            refdes: "J1".into(),
            value: "Edge".into(),
            footprint_id: "Edge:Fingers".into(),
            mpn: None,
            dnp: false,
            properties: BTreeMap::new(),
            pads: vec![
                ComponentPadBinding {
                    pad_number: "1".into(),
                    port_name: "1".into(),
                    etype: "passive".into(),
                    net: Some("D0".into()),
                    zone_connect: None,
                },
                ComponentPadBinding {
                    pad_number: "2".into(),
                    port_name: "2".into(),
                    etype: "passive".into(),
                    net: Some("D1".into()),
                    zone_connect: None,
                },
            ],
            placement: Some(Placement::new(25.0, 5.0, 0.0, ComponentSide::Front)),
            constraint: PlacementConstraint::Locked,
            block_id: None,
            silk: None,
        });

        // Foreign track crossing NT1 copper bridge + track running down gap between gold fingers
        board.tracks.push(TrackSegment {
            id: "bad_nt".into(),
            net: "MSX_5V".into(),
            layer: "F.Cu".into(),
            width_mm: 0.5,
            start: Point2D::new(10.0, 10.0),
            end: Point2D::new(10.0, 20.0),
            provenance: Provenance::Manual,
            locked: false,
        });
        board.tracks.push(TrackSegment {
            id: "bad_finger_gap".into(),
            net: "D0".into(),
            layer: "F.Cu".into(),
            width_mm: 0.2,
            start: Point2D::new(25.0, 10.0),
            end: Point2D::new(25.0, 5.0),
            provenance: Provenance::Manual,
            locked: false,
        });

        let rep = audit_board(&board);
        assert!(!rep.passed);
        assert_eq!(rep.summary.footprint_copper_violations, 1);
        assert_eq!(rep.summary.mask_opening_violations, 1);
        assert_eq!(rep.footprint_copper_violations[0].component_path, "NT1");
        assert_eq!(rep.mask_opening_violations[0].component_path, "J_SLOT");
    }
}
