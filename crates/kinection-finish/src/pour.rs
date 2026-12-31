use crate::FinishError;
use kinection_model::geom::{
    point_in_polygon, point_to_polygon_boundary_distance, point_to_segment_distance,
    polygon_contained_in, polygon_signed_area, round4, segments_properly_cross, Point2D, Rect2D,
};
use kinection_model::{
    codes, deterministic_uuid, BoardState, CopperZone, Diagnostic, NetRole, PadKind, PadShape,
    Provenance, Via, WorldPad,
};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, HashMap, VecDeque};

const DEFAULT_FLOOD_PITCH_MM: f64 = 0.20;
const MAX_FLOOD_CELLS_PER_LAYER: usize = 650_000;
const ISOLATED_ISLAND_MIN_AREA_MM2: f64 = 1.0;
const MIN_REPORTED_ISLAND_AREA_MM2: f64 = 0.20;
const PAD_TO_STITCH_VIA_GAP_MM: f64 = 0.20;
const TOUCH_TOL_MM: f64 = 0.05;

fn default_min_thermal_spokes() -> usize {
    2
}

/// Configuration for copper pour zone creation, flooded island detection, and stitching vias.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PourConfig {
    pub net: String,
    pub layers: Vec<String>,
    pub polygon: Option<Vec<Point2D>>,
    pub outline_inset_mm: f64,
    pub priority: u32,
    pub clearance_mm: Option<f64>,
    pub min_thickness_mm: f64,
    pub thermal_gap_mm: f64,
    pub thermal_bridge_width_mm: f64,
    pub stitch_pitch_mm: Option<f64>,
    /// Minimum required thermal relief spokes before a pad is flagged as starved (default 2, #41).
    #[serde(default = "default_min_thermal_spokes")]
    pub min_thermal_spokes: usize,
    /// Automatically resolve starved thermal pads: switch to `none` if a track/via already connects
    /// the pad to the net, otherwise `solid` (#41).
    #[serde(default)]
    pub fix_starved: bool,
}

impl Default for PourConfig {
    fn default() -> Self {
        Self {
            net: "GND".into(),
            layers: vec!["F.Cu".into(), "B.Cu".into()],
            polygon: None,
            outline_inset_mm: 0.35,
            priority: 0,
            clearance_mm: None,
            min_thickness_mm: 0.25,
            thermal_gap_mm: 0.40,
            thermal_bridge_width_mm: 0.40,
            stitch_pitch_mm: Some(4.5),
            min_thermal_spokes: 2,
            fix_starved: false,
        }
    }
}

/// A thermal-relief pad with fewer unobstructed spokes than `min_thermal_spokes` (#41).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StarvedThermalPad {
    pub component: String,
    pub refdes: String,
    pub pad: String,
    pub layer: String,
    pub location: Point2D,
    pub spoke_count: usize,
    pub has_track_or_via: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub resolved_to: Option<kinection_model::ZoneConnect>,
}

/// Metrics for a flooded 2D copper pour island on a single layer.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PourIslandInfo {
    pub layer: String,
    pub area_mm2: f64,
    pub centroid: Point2D,
    pub bbox: Rect2D,
    pub connected_to_main: bool,
}

/// Result of [`apply_copper_pour`], including stitch via count, flooded islands, and diagnostics.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PourReport {
    pub net: String,
    pub zones_updated: usize,
    pub stitch_vias_added: usize,
    /// Unlocked stitching vias (any net) removed because they would be filled on < 2 layers.
    #[serde(default)]
    pub stitch_vias_pruned: usize,
    pub islands: Vec<PourIslandInfo>,
    pub isolated_island_count: usize,
    pub unreached_pads: Vec<(String, String, Point2D)>,
    #[serde(default)]
    pub starved_thermals: Vec<StarvedThermalPad>,
    pub diagnostics: Vec<Diagnostic>,
}

/// Creates or updates copper pour zones for `cfg.net`, packs stitching vias across poured layers,
/// and runs 3D flooded connectivity analysis to detect isolated islands and unreached pads.
pub fn apply_copper_pour(
    board: &mut BoardState,
    cfg: &PourConfig,
) -> Result<PourReport, FinishError> {
    if board.find_net(&cfg.net).is_none() {
        return Err(FinishError::NetNotFound {
            net: cfg.net.clone(),
        });
    }

    if cfg.layers.is_empty() {
        return Err(FinishError::InvalidLayer {
            layer: "<empty>".into(),
            available: board.stackup.copper_layers.join(", "),
        });
    }

    let mut target_layers: Vec<String> = Vec::new();
    for layer in &cfg.layers {
        if layer == "*.Cu" {
            for cl in &board.stackup.copper_layers {
                if !target_layers.contains(cl) {
                    target_layers.push(cl.clone());
                }
            }
        } else if board.stackup.copper_layers.contains(layer) {
            if !target_layers.contains(layer) {
                target_layers.push(layer.clone());
            }
        } else {
            return Err(FinishError::InvalidLayer {
                layer: layer.clone(),
                available: board.stackup.copper_layers.join(", "),
            });
        }
    }

    let zone_polygon = match &cfg.polygon {
        Some(poly) => {
            let cleaned = clean_open_polygon(poly);
            if cleaned.len() < 3 || polygon_signed_area(&cleaned).abs() <= 1e-6 {
                return Err(FinishError::InvalidPolygon(
                    "Explicit pour polygon must have at least 3 non-collinear vertices".into(),
                ));
            }
            cleaned.into_iter().map(Point2D::round4).collect()
        }
        None => {
            if board.outline.outer.is_empty() {
                return Err(FinishError::InvalidPolygon(
                    "Board outer outline is empty; define an outline or provide an explicit pour polygon".into(),
                ));
            }
            let outer_poly = board.outline.outer.discretize(0.05);
            inset_polygon(&outer_poly, cfg.outline_inset_mm.max(0.0))?
        }
    };

    // Mark net role as Pour and determine effective clearances & via dimensions.
    {
        let net_mut = board.find_net_mut(&cfg.net).unwrap();
        net_mut.role = NetRole::Pour;
    }
    let net_def = board.find_net(&cfg.net).unwrap();
    let zone_clearance = cfg
        .clearance_mm
        .unwrap_or_else(|| board.rules.effective_clearance(net_def))
        .max(board.rules.min_clearance_mm);
    let (via_diam, via_drill) = board.rules.effective_via(net_def);

    // Create or replace CopperZones for (cfg.net, layer), and prune old unlocked Stitch vias on cfg.net.
    let mut zones_updated = 0usize;
    for layer in &target_layers {
        let new_zone = CopperZone {
            id: deterministic_uuid(&["zone", &cfg.net, layer]),
            name: format!("{}_{}", cfg.net, layer),
            net: cfg.net.clone(),
            layer: layer.clone(),
            priority: cfg.priority,
            clearance_mm: round4(zone_clearance),
            min_thickness_mm: round4(cfg.min_thickness_mm),
            thermal_gap_mm: round4(cfg.thermal_gap_mm),
            thermal_bridge_width_mm: round4(cfg.thermal_bridge_width_mm),
            polygon: zone_polygon.clone(),
        };
        board
            .zones
            .retain(|z| !(z.net == cfg.net && z.layer == *layer));
        board.zones.push(new_zone);
        zones_updated += 1;
    }
    board
        .vias
        .retain(|v| !(v.net == cfg.net && !v.locked && v.provenance == Provenance::Stitch));

    // Collect all active zones for cfg.net across copper stackup order.
    let mut net_zones_by_layer: Vec<(String, Vec<CopperZone>)> = Vec::new();
    for cl in &board.stackup.copper_layers {
        let zs: Vec<CopperZone> = board
            .zones
            .iter()
            .filter(|z| z.net == cfg.net && z.layer == *cl)
            .cloned()
            .collect();
        if !zs.is_empty() {
            net_zones_by_layer.push((cl.clone(), zs));
        }
    }

    // Compute unified flood grid bounding box across all active zones of cfg.net.
    let mut union_bbox: Option<Rect2D> = None;
    for (_, zs) in &net_zones_by_layer {
        for z in zs {
            if let Some(b) = Rect2D::from_points(&z.polygon) {
                union_bbox = Some(union_bbox.map_or(b, |acc| acc.union(b)));
            }
        }
    }

    let Some(grid_bbox) = union_bbox else {
        return Ok(PourReport {
            net: cfg.net.clone(),
            zones_updated,
            stitch_vias_added: 0,
            stitch_vias_pruned: 0,
            islands: Vec::new(),
            isolated_island_count: 0,
            unreached_pads: Vec::new(),
            starved_thermals: Vec::new(),
            diagnostics: Vec::new(),
        });
    };

    let pitch = choose_flood_pitch(grid_bbox);
    let cols = ((grid_bbox.width() / pitch).ceil() as usize).max(1);
    let rows = ((grid_bbox.height() / pitch).ceil() as usize).max(1);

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
        .filter(|p| p.len() >= 3)
        .collect();

    // Cache per-net effective clearance.
    let mut net_clearances: HashMap<String, f64> = HashMap::with_capacity(board.nets.len());
    for n in &board.nets {
        net_clearances.insert(n.name.clone(), board.rules.effective_clearance(n));
    }
    let default_other_clearance = board
        .rules
        .default_netclass
        .clearance_mm
        .max(board.rules.min_clearance_mm);

    let all_pads = board.world_pads();

    // Build 2D flood grid for each poured layer of cfg.net.
    let mut layer_grids: Vec<LayerFloodGrid> = Vec::with_capacity(net_zones_by_layer.len());
    for (layer, zs) in &net_zones_by_layer {
        let grid = build_layer_flood_grid(
            board,
            &cfg.net,
            layer,
            zs,
            grid_bbox,
            pitch,
            cols,
            rows,
            &outer_poly,
            &cutout_polys,
            &all_pads,
            &net_clearances,
            default_other_clearance,
        );
        layer_grids.push(grid);
    }

    // Extract 2D 4-way connected islands per poured layer.
    for lg in &mut layer_grids {
        lg.compute_2d_components();
    }

    // Automatic Stitching Via Packing when stitch_pitch_mm is Some(stitch_pitch) and >= 2 layers have pours.
    let mut stitch_vias_added = 0usize;
    if let Some(stitch_pitch) = cfg.stitch_pitch_mm {
        if stitch_pitch > 0.0 && layer_grids.len() >= 2 && board.stackup.copper_layers.len() >= 2 {
            stitch_vias_added = pack_stitch_vias(
                board,
                &cfg.net,
                stitch_pitch,
                via_diam,
                via_drill,
                zone_clearance,
                &layer_grids,
                grid_bbox,
                pitch,
                cols,
                rows,
                &outer_poly,
                &cutout_polys,
                &all_pads,
                &net_clearances,
                default_other_clearance,
            );
        }
    }

    // Drop stitching vias (this net's and earlier pours') that cannot be anchored on two layers,
    // e.g. when this pour overrides part of a lower-priority plane.
    let own_stitch_before = board
        .vias
        .iter()
        .filter(|v| v.net == cfg.net && v.provenance == Provenance::Stitch && !v.locked)
        .count();
    let stitch_vias_pruned = prune_unanchored_stitch_vias(board);
    let own_stitch_after = board
        .vias
        .iter()
        .filter(|v| v.net == cfg.net && v.provenance == Provenance::Stitch && !v.locked)
        .count();
    stitch_vias_added = stitch_vias_added.saturating_sub(own_stitch_before - own_stitch_after);

    // Run 3D Connected-Components across:
    //   [0 .. N_islands)                         = 2D flooded pour islands across all poured layers
    //   [N_islands .. N_islands + N_pads)        = placed WorldPads of cfg.net
    //   [.. + N_segs)                            = TrackSegments of cfg.net
    //   [.. + N_vias)                            = Vias of cfg.net (including newly added Stitch vias)
    let mut island_records: Vec<(usize, usize, RawIsland2D)> = Vec::new(); // (layer_grid_idx, comp_idx, raw)
    let mut comp_to_global_island: Vec<Vec<usize>> = Vec::with_capacity(layer_grids.len());
    for (lgi, lg) in layer_grids.iter().enumerate() {
        let mut mapping = Vec::with_capacity(lg.components.len());
        for (ci, raw) in lg.components.iter().enumerate() {
            let gid = island_records.len();
            island_records.push((lgi, ci, raw.clone()));
            mapping.push(gid);
        }
        comp_to_global_island.push(mapping);
    }

    let net_pads: Vec<WorldPad> = all_pads
        .iter()
        .filter(|p| p.net.as_deref() == Some(cfg.net.as_str()))
        .cloned()
        .collect();
    let net_segs: Vec<&kinection_model::TrackSegment> =
        board.tracks.iter().filter(|s| s.net == cfg.net).collect();
    let net_vias: Vec<&Via> = board.vias.iter().filter(|v| v.net == cfg.net).collect();

    let n_isl = island_records.len();
    let n_pad = net_pads.len();
    let n_seg = net_segs.len();
    let n_via = net_vias.len();
    let mut uf = DisjointSet::new(n_isl + n_pad + n_seg + n_via);

    let pad_base = n_isl;
    let seg_base = pad_base + n_pad;
    let via_base = seg_base + n_seg;

    // 1. Link flood cells <-> same-net pads, tracks, and vias on each poured layer.
    for (lgi, lg) in layer_grids.iter().enumerate() {
        let layer_name = &lg.layer;

        // Pads touching flood cells on this layer.
        for (pi, pad) in net_pads.iter().enumerate() {
            if !pad.copper_layers.contains(layer_name) {
                continue;
            }
            let pad_search = pad.bbox().expand(pitch);
            let (ix0, iy0, ix1, iy1) = grid_index_window(grid_bbox, pitch, cols, rows, pad_search);
            for gy in iy0..=iy1 {
                for gx in ix0..=ix1 {
                    let cid = lg.comp_id[gy * cols + gx];
                    if cid != u32::MAX {
                        let pt = cell_center(grid_bbox, pitch, gx, gy);
                        if pad.touches_point_on_layer(pt, layer_name, pitch * 0.85) {
                            let gid = comp_to_global_island[lgi][cid as usize];
                            uf.union(gid, pad_base + pi);
                        }
                    }
                }
            }
        }

        // Same-net track segments touching flood cells on this layer.
        for (si, seg) in net_segs.iter().enumerate() {
            if &seg.layer != layer_name {
                continue;
            }
            let reach = seg.width_mm * 0.5 + pitch * 0.85;
            let seg_box = Rect2D::new(seg.start.u, seg.start.v, seg.end.u, seg.end.v).expand(reach);
            let (ix0, iy0, ix1, iy1) = grid_index_window(grid_bbox, pitch, cols, rows, seg_box);
            for gy in iy0..=iy1 {
                for gx in ix0..=ix1 {
                    let cid = lg.comp_id[gy * cols + gx];
                    if cid != u32::MAX {
                        let pt = cell_center(grid_bbox, pitch, gx, gy);
                        if point_to_segment_distance(pt, seg.start, seg.end) <= reach {
                            let gid = comp_to_global_island[lgi][cid as usize];
                            uf.union(gid, seg_base + si);
                        }
                    }
                }
            }
        }

        // Same-net vias (fanout, manual, auto, block, stitch) touching flood cells on this layer.
        for (vi, via) in net_vias.iter().enumerate() {
            if !board.via_spans_layer(via, layer_name) {
                continue;
            }
            let reach = via.diameter_mm * 0.5 + pitch * 0.85;
            let via_box = Rect2D::new(via.at.u, via.at.v, via.at.u, via.at.v).expand(reach);
            let (ix0, iy0, ix1, iy1) = grid_index_window(grid_bbox, pitch, cols, rows, via_box);
            for gy in iy0..=iy1 {
                for gx in ix0..=ix1 {
                    let cid = lg.comp_id[gy * cols + gx];
                    if cid != u32::MAX {
                        let pt = cell_center(grid_bbox, pitch, gx, gy);
                        if pt.dist(via.at) <= reach {
                            let gid = comp_to_global_island[lgi][cid as usize];
                            uf.union(gid, via_base + vi);
                        }
                    }
                }
            }
        }
    }

    // 2. Link discrete same-net copper items (pads <-> pads, pads <-> tracks, pads <-> vias, tracks <-> tracks, tracks <-> vias, vias <-> vias).
    for (pi, pad) in net_pads.iter().enumerate() {
        for (pj, other_pad) in net_pads.iter().enumerate().skip(pi + 1) {
            if pad.overlaps_copper(other_pad) {
                uf.union(pad_base + pi, pad_base + pj);
            }
        }
        for (si, seg) in net_segs.iter().enumerate() {
            if pad.touches_point_on_layer(seg.start, &seg.layer, seg.width_mm * 0.5 + TOUCH_TOL_MM)
                || pad.touches_point_on_layer(
                    seg.end,
                    &seg.layer,
                    seg.width_mm * 0.5 + TOUCH_TOL_MM,
                )
                || (pad.copper_layers.contains(&seg.layer)
                    && point_to_segment_distance(pad.center, seg.start, seg.end)
                        <= pad.size_w.min(pad.size_h) * 0.5 + seg.width_mm * 0.5 + TOUCH_TOL_MM)
            {
                uf.union(pad_base + pi, seg_base + si);
            }
        }
        for (vi, via) in net_vias.iter().enumerate() {
            let shares_layer = pad
                .copper_layers
                .iter()
                .any(|l| board.via_spans_layer(via, l));
            if shares_layer
                && pad.center.dist(via.at)
                    <= pad.size_w.max(pad.size_h) * 0.5 + via.diameter_mm * 0.5 + TOUCH_TOL_MM
            {
                uf.union(pad_base + pi, via_base + vi);
            }
        }
    }

    for i in 0..n_seg {
        for j in (i + 1)..n_seg {
            if net_segs[i].layer == net_segs[j].layer {
                let tol = (net_segs[i].width_mm + net_segs[j].width_mm) * 0.5 + TOUCH_TOL_MM;
                if point_to_segment_distance(net_segs[i].start, net_segs[j].start, net_segs[j].end)
                    <= tol
                    || point_to_segment_distance(
                        net_segs[i].end,
                        net_segs[j].start,
                        net_segs[j].end,
                    ) <= tol
                    || point_to_segment_distance(
                        net_segs[j].start,
                        net_segs[i].start,
                        net_segs[i].end,
                    ) <= tol
                    || point_to_segment_distance(
                        net_segs[j].end,
                        net_segs[i].start,
                        net_segs[i].end,
                    ) <= tol
                {
                    uf.union(seg_base + i, seg_base + j);
                }
            }
        }
    }

    for (vi, via) in net_vias.iter().enumerate() {
        for (si, seg) in net_segs.iter().enumerate() {
            if board.via_spans_layer(via, &seg.layer) {
                let tol = via.diameter_mm * 0.5 + seg.width_mm * 0.5 + TOUCH_TOL_MM;
                if point_to_segment_distance(via.at, seg.start, seg.end) <= tol {
                    uf.union(via_base + vi, seg_base + si);
                }
            }
        }
        for (vj, other_via) in net_vias.iter().enumerate().skip(vi + 1) {
            if via.at.dist(other_via.at)
                <= (via.diameter_mm + other_via.diameter_mm) * 0.5 + TOUCH_TOL_MM
            {
                uf.union(via_base + vi, via_base + vj);
            }
        }
    }

    // Identify primary main 3D connected component (largest total flooded area, tie-broken by pad count).
    let mut root_stats: BTreeMap<usize, (f64, usize)> = BTreeMap::new(); // root -> (area_mm2, pad_count)
    for (gid, (_, _, raw)) in island_records.iter().enumerate() {
        let root = uf.find(gid);
        root_stats.entry(root).or_insert((0.0, 0)).0 += raw.area_mm2;
    }
    for pi in 0..n_pad {
        let root = uf.find(pad_base + pi);
        if let Some(entry) = root_stats.get_mut(&root) {
            entry.1 += 1;
        }
    }

    let main_root: Option<usize> = root_stats
        .iter()
        .max_by(|(ra, (area_a, pads_a)), (rb, (area_b, pads_b))| {
            let score_a = *area_a + (*pads_a as f64) * 0.5;
            let score_b = *area_b + (*pads_b as f64) * 0.5;
            score_a
                .partial_cmp(&score_b)
                .unwrap_or(std::cmp::Ordering::Equal)
                .then_with(|| rb.cmp(ra))
        })
        .map(|(&root, _)| root);

    // Build PourIslandInfo list and emit diagnostics for disconnected islands with area_mm2 >= 1.0.
    let mut islands: Vec<PourIslandInfo> = Vec::new();
    let mut isolated_island_count = 0usize;
    let mut diagnostics: Vec<Diagnostic> = Vec::new();

    for (gid, (lgi, _, raw)) in island_records.iter().enumerate() {
        let connected = main_root.is_some_and(|mr| uf.find(gid) == mr);
        if raw.area_mm2 < MIN_REPORTED_ISLAND_AREA_MM2 && connected {
            continue;
        }
        let layer_name = layer_grids[*lgi].layer.clone();
        if !connected && raw.area_mm2 >= ISOLATED_ISLAND_MIN_AREA_MM2 {
            isolated_island_count += 1;
            diagnostics.push(
                Diagnostic::warning(
                    codes::POUR_ISLAND_ISOLATED,
                    format!(
                        "Isolated '{}' copper pour island ({:.2} mm^2) on {} lacks stitching or return path to main plane",
                        cfg.net, raw.area_mm2, layer_name
                    ),
                )
                .with_location(raw.centroid)
                .with_region(raw.bbox)
                .with_layer(layer_name.clone())
                .with_nets([cfg.net.clone()]),
            );
        }
        if raw.area_mm2 >= MIN_REPORTED_ISLAND_AREA_MM2 || !connected {
            islands.push(PourIslandInfo {
                layer: layer_name,
                area_mm2: round4(raw.area_mm2),
                centroid: raw.centroid.round4(),
                bbox: raw.bbox.round4(),
                connected_to_main: connected,
            });
        }
    }

    // Check if every placed pad of cfg.net on a poured layer (or connected via fanout) reaches main_root.
    let poured_layer_names: Vec<&str> = layer_grids.iter().map(|g| g.layer.as_str()).collect();
    let mut unreached_pads: Vec<(String, String, Point2D)> = Vec::new();
    for (pi, pad) in net_pads.iter().enumerate() {
        let on_poured_layer = pad
            .copper_layers
            .iter()
            .any(|l| poured_layer_names.contains(&l.as_str()));
        let has_fanout_link = (0..n_seg).any(|si| uf.find(pad_base + pi) == uf.find(seg_base + si))
            || (0..n_via).any(|vi| uf.find(pad_base + pi) == uf.find(via_base + vi));

        if !on_poured_layer && !has_fanout_link {
            continue;
        }

        let reaches_main = main_root.is_some_and(|mr| uf.find(pad_base + pi) == mr);
        if !reaches_main {
            let loc = pad.center.round4();
            unreached_pads.push((pad.component_path.clone(), pad.pad_number.clone(), loc));
            diagnostics.push(
                Diagnostic::warning(
                    codes::POUR_ISLAND_ISOLATED,
                    format!(
                        "Pad {}.{} on net '{}' is isolated from the main copper pour",
                        pad.component_path, pad.pad_number, cfg.net
                    ),
                )
                .with_location(loc)
                .with_instances([pad.component_path.clone()])
                .with_nets([cfg.net.clone()]),
            );
        }
    }

    // Detect thermal-relief pads with fewer than `cfg.min_thermal_spokes` unobstructed spokes (#41).
    let min_spokes = cfg.min_thermal_spokes.max(1);
    let mut starved_thermals: Vec<StarvedThermalPad> = Vec::new();
    let mut fix_updates: Vec<(String, String, kinection_model::ZoneConnect)> = Vec::new();

    for pad in &net_pads {
        let Some(comp) = board.find_component(&pad.component_path) else {
            continue;
        };
        let eff_zc = board.effective_pad_zone_connect(comp, &pad.pad_number);
        if matches!(
            eff_zc,
            Some(kinection_model::ZoneConnect::None | kinection_model::ZoneConnect::Solid)
        ) {
            continue;
        }
        let has_track_or_via = net_segs.iter().any(|seg| {
            pad.touches_point_on_layer(seg.start, &seg.layer, seg.width_mm * 0.5 + TOUCH_TOL_MM)
                || pad.touches_point_on_layer(
                    seg.end,
                    &seg.layer,
                    seg.width_mm * 0.5 + TOUCH_TOL_MM,
                )
                || (pad.copper_layers.contains(&seg.layer)
                    && point_to_segment_distance(pad.center, seg.start, seg.end)
                        <= pad.size_w.min(pad.size_h) * 0.5 + seg.width_mm * 0.5 + TOUCH_TOL_MM)
        }) || net_vias.iter().any(|via| {
            pad.copper_layers
                .iter()
                .any(|l| board.via_spans_layer(via, l))
                && pad.center.dist(via.at)
                    <= pad.size_w.max(pad.size_h) * 0.5 + via.diameter_mm * 0.5 + TOUCH_TOL_MM
        });

        let pad_bb = pad.bbox();
        let half_u = pad_bb.width() * 0.5;
        let half_v = pad_bb.height() * 0.5;
        let reach_u = half_u + cfg.thermal_gap_mm + 0.15;
        let reach_v = half_v + cfg.thermal_gap_mm + 0.15;

        for lg in &layer_grids {
            if !pad.copper_layers.contains(&lg.layer) {
                continue;
            }
            if !lg.grid_bbox.contains(pad.center) {
                continue;
            }
            let dirs = [
                (reach_u, 0.0),
                (-reach_u, 0.0),
                (0.0, reach_v),
                (0.0, -reach_v),
            ];
            let mut spokes = 0usize;
            for (du, dv) in dirs {
                let probe = Point2D::new(pad.center.u + du, pad.center.v + dv);
                if lg.is_point_filled(probe) {
                    spokes += 1;
                }
            }
            // Flag pads with 1..(min_spokes) spokes (starved thermal). Pads with 0 spokes are
            // either completely outside copper or already caught by `unreached_pads`.
            if spokes > 0 && spokes < min_spokes {
                let resolved = if cfg.fix_starved {
                    let target = if has_track_or_via {
                        kinection_model::ZoneConnect::None
                    } else {
                        kinection_model::ZoneConnect::Solid
                    };
                    fix_updates.push((pad.component_path.clone(), pad.pad_number.clone(), target));
                    Some(target)
                } else {
                    None
                };
                starved_thermals.push(StarvedThermalPad {
                    component: pad.component_path.clone(),
                    refdes: pad.component_ref.clone(),
                    pad: pad.pad_number.clone(),
                    layer: lg.layer.clone(),
                    location: pad.center.round4(),
                    spoke_count: spokes,
                    has_track_or_via,
                    resolved_to: resolved,
                });
            }
        }
    }

    for (comp_path, pad_num, zc) in fix_updates {
        if let Some(comp) = board.find_component_mut(&comp_path) {
            if let Some(binding) = comp.pads.iter_mut().find(|p| p.pad_number == pad_num) {
                binding.zone_connect = Some(zc);
            }
        }
    }

    Ok(PourReport {
        net: cfg.net.clone(),
        zones_updated,
        stitch_vias_added,
        stitch_vias_pruned,
        islands,
        isolated_island_count,
        unreached_pads,
        starved_thermals,
        diagnostics,
    })
}

// ---------------------------------------------------------------------------
// Polygon Inward Offsetting (Rectangular, Convex, Rounded, and Concave)
// ---------------------------------------------------------------------------

fn clean_open_polygon(pts: &[Point2D]) -> Vec<Point2D> {
    let mut out: Vec<Point2D> = Vec::with_capacity(pts.len());
    for &p in pts {
        if out.last().is_none_or(|last| last.dist(p) > 1e-5) {
            out.push(p);
        }
    }
    if out.len() >= 2 && out.first().unwrap().dist(*out.last().unwrap()) <= 1e-5 {
        out.pop();
    }
    // Remove strictly collinear intermediate vertices.
    let mut simplified: Vec<Point2D> = Vec::with_capacity(out.len());
    let n = out.len();
    if n < 3 {
        return out;
    }
    for i in 0..n {
        let prev = out[(i + n - 1) % n];
        let curr = out[i];
        let next = out[(i + 1) % n];
        let v1 = (curr.u - prev.u, curr.v - prev.v);
        let v2 = (next.u - curr.u, next.v - curr.v);
        let l1 = v1.0.hypot(v1.1);
        let l2 = v2.0.hypot(v2.1);
        if l1 <= 1e-6 || l2 <= 1e-6 {
            continue;
        }
        let cross = (v1.0 * v2.1 - v1.1 * v2.0) / (l1 * l2);
        let dot = (v1.0 * v2.0 + v1.1 * v2.1) / (l1 * l2);
        if cross.abs() <= 1e-5 && dot > 0.0 {
            continue;
        }
        simplified.push(curr);
    }
    simplified
}

fn inset_polygon(outer_raw: &[Point2D], inset_mm: f64) -> Result<Vec<Point2D>, FinishError> {
    let mut outer = clean_open_polygon(outer_raw);
    if outer.len() < 3 || polygon_signed_area(&outer).abs() <= 1e-6 {
        return Err(FinishError::InvalidPolygon(
            "Board outer outline has fewer than 3 non-collinear vertices".into(),
        ));
    }
    if polygon_signed_area(&outer) < 0.0 {
        outer.reverse();
    }
    if inset_mm <= 1e-6 {
        return Ok(outer.into_iter().map(Point2D::round4).collect());
    }

    // Attempt 1: exact analytical inward edge-offsetting (with collapsed-arc pruning),
    // first at exact `inset_mm` (preserves exact decimal coords on orthogonal edges),
    // then with a tiny `2e-4 mm` safety pad in case `round4` shaved an angled edge.
    for extra in [0.0, 2e-4] {
        if let Some(cand) = analytical_inward_offset(&outer, inset_mm + extra) {
            let rounded: Vec<Point2D> = cand.into_iter().map(Point2D::round4).collect();
            let cleaned = clean_open_polygon(&rounded);
            if cleaned.len() >= 3
                && polygon_signed_area(&cleaned) > 1e-6
                && !polygon_has_self_intersection(&cleaned)
                && polygon_contained_in(&cleaned, &outer, inset_mm)
            {
                return Ok(cleaned);
            }
        }
    }

    // Attempt 2: fallback signed-distance grid erosion contour extraction for pinched concave contours.
    if let Some(fallback) = grid_inset_fallback(&outer, inset_mm) {
        if polygon_contained_in(&fallback, &outer, inset_mm) {
            return Ok(fallback);
        }
    }

    Err(FinishError::InvalidPolygon(format!(
        "Board outline collapses when inset inward by {inset_mm:.3} mm"
    )))
}

#[derive(Clone, Copy)]
struct OffsetLine {
    p0: Point2D,
    dir_u: f64,
    dir_v: f64,
}

fn analytical_inward_offset(ccw_outer: &[Point2D], d: f64) -> Option<Vec<Point2D>> {
    let mut lines: Vec<OffsetLine> = Vec::with_capacity(ccw_outer.len());
    let n = ccw_outer.len();
    for i in 0..n {
        let a = ccw_outer[i];
        let b = ccw_outer[(i + 1) % n];
        let du = b.u - a.u;
        let dv = b.v - a.v;
        let len = du.hypot(dv);
        if len <= 1e-6 {
            continue;
        }
        let tu = du / len;
        let tv = dv / len;
        // CCW inward normal is (-tv, tu).
        let nu = -tv;
        let nv = tu;
        lines.push(OffsetLine {
            p0: Point2D::new(a.u + nu * d, a.v + nv * d),
            dir_u: tu,
            dir_v: tv,
        });
    }

    // Iteratively prune collapsed offset edges (e.g., discretized corner fillets with radius < d).
    loop {
        if lines.len() < 3 {
            return None;
        }
        let m = lines.len();
        let mut verts = Vec::with_capacity(m);
        for i in 0..m {
            let prev = lines[(i + m - 1) % m];
            let curr = lines[i];
            verts.push(intersect_offset_lines(prev, curr, d)?);
        }

        let mut remove_idx: Option<usize> = None;
        for i in 0..m {
            let v_start = verts[i];
            let v_end = verts[(i + 1) % m];
            let seg_dot =
                (v_end.u - v_start.u) * lines[i].dir_u + (v_end.v - v_start.v) * lines[i].dir_v;
            if seg_dot <= -1e-5 {
                remove_idx = Some(i);
                break;
            }
        }
        if let Some(idx) = remove_idx {
            lines.remove(idx);
        } else {
            return Some(verts);
        }
    }
}

fn intersect_offset_lines(l1: OffsetLine, l2: OffsetLine, d: f64) -> Option<Point2D> {
    let denom = l1.dir_u * l2.dir_v - l1.dir_v * l2.dir_u;
    if denom.abs() <= 1e-7 {
        return Some(l2.p0);
    }
    let dx = l2.p0.u - l1.p0.u;
    let dy = l2.p0.v - l1.p0.v;
    let t = (dx * l2.dir_v - dy * l2.dir_u) / denom;
    let pt = Point2D::new(l1.p0.u + t * l1.dir_u, l1.p0.v + t * l1.dir_v);
    // Guard against extreme miter spikes on ultra-acute angles.
    if pt.dist(l2.p0) > 8.0 * d.max(1.0) {
        return None;
    }
    Some(pt)
}

fn polygon_has_self_intersection(poly: &[Point2D]) -> bool {
    let n = poly.len();
    if n < 4 {
        return false;
    }
    for i in 0..n {
        let a0 = poly[i];
        let a1 = poly[(i + 1) % n];
        for j in (i + 2)..n {
            if i == 0 && j == n - 1 {
                continue;
            }
            let b0 = poly[j];
            let b1 = poly[(j + 1) % n];
            if segments_properly_cross(a0, a1, b0, b1, 1e-6) {
                return true;
            }
        }
    }
    false
}

fn grid_inset_fallback(outer: &[Point2D], inset_mm: f64) -> Option<Vec<Point2D>> {
    let bbox = Rect2D::from_points(outer)?;
    let max_span = bbox.width().max(bbox.height());
    let h = (max_span / 240.0).clamp(0.05, 0.25);
    let cols = ((bbox.width() / h).ceil() as usize).max(2);
    let rows = ((bbox.height() / h).ceil() as usize).max(2);
    // Pad threshold by half-diagonal of a cell so every cell corner is >= inset_mm inside outer.
    let req = inset_mm + h * std::f64::consts::FRAC_1_SQRT_2 + 2e-3;

    let mut mask = vec![false; cols * rows];
    fill_polygon_scanline(&mut mask, true, outer, bbox, h, cols, rows);
    for gy in 0..rows {
        for gx in 0..cols {
            let idx = gy * cols + gx;
            if mask[idx] {
                let pt = cell_center(bbox, h, gx, gy);
                if point_to_polygon_boundary_distance(pt, outer) < req {
                    mask[idx] = false;
                }
            }
        }
    }

    // Keep largest 4-connected component of `mask`.
    let mut comp = vec![u32::MAX; cols * rows];
    let mut best_id = None;
    let mut best_cnt = 0usize;
    let mut next_id = 0u32;
    let mut q = VecDeque::new();
    for i in 0..(cols * rows) {
        if mask[i] && comp[i] == u32::MAX {
            comp[i] = next_id;
            q.push_back(i);
            let mut cnt = 0usize;
            while let Some(cur) = q.pop_front() {
                cnt += 1;
                let cx = cur % cols;
                let cy = cur / cols;
                for (nx, ny) in neighbors4(cx, cy, cols, rows) {
                    let ni = ny * cols + nx;
                    if mask[ni] && comp[ni] == u32::MAX {
                        comp[ni] = next_id;
                        q.push_back(ni);
                    }
                }
            }
            if cnt > best_cnt {
                best_cnt = cnt;
                best_id = Some(next_id);
            }
            next_id += 1;
        }
    }
    let keep = best_id?;
    if best_cnt == 0 {
        return None;
    }

    // Trace outer boundary loop along grid cell corners (cols+1 x rows+1).
    let mut adj: HashMap<(usize, usize), Vec<(usize, usize)>> = HashMap::new();
    for gy in 0..rows {
        for gx in 0..cols {
            if comp[gy * cols + gx] != keep {
                continue;
            }
            // Cell covers [gx..gx+1] x [gy..gy+1]; CCW directed boundary edges where neighbor isn't `keep`.
            if gy == 0 || comp[(gy - 1) * cols + gx] != keep {
                adj.entry((gx, gy)).or_default().push((gx + 1, gy));
            }
            if gx + 1 == cols || comp[gy * cols + gx + 1] != keep {
                adj.entry((gx + 1, gy)).or_default().push((gx + 1, gy + 1));
            }
            if gy + 1 == rows || comp[(gy + 1) * cols + gx] != keep {
                adj.entry((gx + 1, gy + 1)).or_default().push((gx, gy + 1));
            }
            if gx == 0 || comp[gy * cols + gx - 1] != keep {
                adj.entry((gx, gy + 1)).or_default().push((gx, gy));
            }
        }
    }

    let start = *adj.keys().min()?;
    let mut loop_pts: Vec<Point2D> = Vec::new();
    let mut curr = start;
    for _ in 0..=(adj.len() * 2 + 4) {
        loop_pts.push(
            Point2D::new(bbox.u0 + (curr.0 as f64) * h, bbox.v0 + (curr.1 as f64) * h).round4(),
        );
        let nexts = adj.get_mut(&curr)?;
        if nexts.is_empty() {
            break;
        }
        curr = nexts.pop().unwrap();
        if curr == start {
            break;
        }
    }
    let cleaned = clean_open_polygon(&loop_pts);
    if cleaned.len() >= 3 {
        Some(cleaned)
    } else {
        None
    }
}

// ---------------------------------------------------------------------------
// 2D Flood Grid & Connected Components
// ---------------------------------------------------------------------------

#[derive(Clone)]
struct RawIsland2D {
    area_mm2: f64,
    centroid: Point2D,
    bbox: Rect2D,
    sample_cells: Vec<(usize, usize)>,
}

struct LayerFloodGrid {
    layer: String,
    grid_bbox: Rect2D,
    pitch: f64,
    cols: usize,
    rows: usize,
    valid: Vec<bool>,
    comp_id: Vec<u32>,
    components: Vec<RawIsland2D>,
}

impl LayerFloodGrid {
    fn is_point_filled(&self, pt: Point2D) -> bool {
        if !self.grid_bbox.contains(pt) || self.cols == 0 || self.rows == 0 {
            return false;
        }
        let ix = ((pt.u - self.grid_bbox.u0) / self.pitch).floor() as isize;
        let iy = ((pt.v - self.grid_bbox.v0) / self.pitch).floor() as isize;
        if ix < 0 || iy < 0 || (ix as usize) >= self.cols || (iy as usize) >= self.rows {
            return false;
        }
        self.valid[(iy as usize) * self.cols + (ix as usize)]
    }

    fn compute_2d_components(&mut self) {
        let total = self.cols * self.rows;
        self.comp_id.fill(u32::MAX);
        self.components.clear();

        let cell_area = self.pitch * self.pitch;
        let half_p = self.pitch * 0.5;
        let mut queue: VecDeque<usize> = VecDeque::new();

        for start_idx in 0..total {
            if !self.valid[start_idx] || self.comp_id[start_idx] != u32::MAX {
                continue;
            }
            let cid = self.components.len() as u32;
            self.comp_id[start_idx] = cid;
            queue.push_back(start_idx);

            let mut count = 0usize;
            let mut sum_u = 0.0;
            let mut sum_v = 0.0;
            let mut u0 = f64::INFINITY;
            let mut v0 = f64::INFINITY;
            let mut u1 = f64::NEG_INFINITY;
            let mut v1 = f64::NEG_INFINITY;
            let mut samples = Vec::new();

            while let Some(idx) = queue.pop_front() {
                let gx = idx % self.cols;
                let gy = idx / self.cols;
                let pt = cell_center(self.grid_bbox, self.pitch, gx, gy);
                count += 1;
                sum_u += pt.u;
                sum_v += pt.v;
                u0 = u0.min(pt.u - half_p);
                v0 = v0.min(pt.v - half_p);
                u1 = u1.max(pt.u + half_p);
                v1 = v1.max(pt.v + half_p);
                if count <= 64 || count.is_multiple_of(8) {
                    samples.push((gx, gy));
                }

                for (nx, ny) in neighbors4(gx, gy, self.cols, self.rows) {
                    let nidx = ny * self.cols + nx;
                    if self.valid[nidx] && self.comp_id[nidx] == u32::MAX {
                        self.comp_id[nidx] = cid;
                        queue.push_back(nidx);
                    }
                }
            }

            let centroid = Point2D::new(sum_u / (count as f64), sum_v / (count as f64));
            self.components.push(RawIsland2D {
                area_mm2: (count as f64) * cell_area,
                centroid,
                bbox: Rect2D::new(u0, v0, u1, v1),
                sample_cells: samples,
            });
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn build_layer_flood_grid(
    board: &BoardState,
    pour_net: &str,
    layer: &str,
    zones: &[CopperZone],
    grid_bbox: Rect2D,
    pitch: f64,
    cols: usize,
    rows: usize,
    outer_poly: &[Point2D],
    cutout_polys: &[Vec<Point2D>],
    all_pads: &[WorldPad],
    net_clearances: &HashMap<String, f64>,
    default_other_clearance: f64,
) -> LayerFloodGrid {
    let mut valid = vec![false; cols * rows];

    let mut zone_clearance = board.rules.min_clearance_mm;
    let mut own_priority = 0u32;
    for z in zones {
        zone_clearance = zone_clearance.max(z.clearance_mm);
        own_priority = own_priority.max(z.priority);
        fill_polygon_scanline(&mut valid, true, &z.polygon, grid_bbox, pitch, cols, rows);
    }

    // Exclude other-net zones on this layer that fill at the same or higher priority (e.g. an
    // `AGND` island inside a `GND` plane) plus their clearance, mirroring KiCad's fill order.
    for oz in &board.zones {
        if oz.net == pour_net || oz.layer != layer || oz.priority < own_priority {
            continue;
        }
        if oz.polygon.len() < 3 {
            continue;
        }
        fill_polygon_scanline(&mut valid, false, &oz.polygon, grid_bbox, pitch, cols, rows);
        let clr = zone_clearance.max(oz.clearance_mm);
        for i in 0..oz.polygon.len() {
            let a = oz.polygon[i];
            let b = oz.polygon[(i + 1) % oz.polygon.len()];
            stamp_segment_exclusion(&mut valid, grid_bbox, pitch, cols, rows, a, b, clr);
        }
    }

    // Clip to board outer outline if present.
    if outer_poly.len() >= 3 {
        let mut inside_outer = vec![false; cols * rows];
        fill_polygon_scanline(
            &mut inside_outer,
            true,
            outer_poly,
            grid_bbox,
            pitch,
            cols,
            rows,
        );
        for (v, &in_out) in valid.iter_mut().zip(inside_outer.iter()) {
            if !in_out {
                *v = false;
            }
        }
    }

    // Exclude internal cutouts expanded by edge_clearance_mm.
    let edge_clr = board.rules.edge_clearance_mm;
    for cut in cutout_polys {
        fill_polygon_scanline(&mut valid, false, cut, grid_bbox, pitch, cols, rows);
        if edge_clr > 0.0 {
            for i in 0..cut.len() {
                let a = cut[i];
                let b = cut[(i + 1) % cut.len()];
                stamp_segment_exclusion(&mut valid, grid_bbox, pitch, cols, rows, a, b, edge_clr);
            }
        }
    }

    // Exclude forbid_copperpour keepouts on this layer (unless this pour net is allowlisted).
    for ko in &board.keepouts {
        if ko.forbid_copperpour
            && ko.applies_to_layer(layer)
            && !ko.allows_net(pour_net)
            && ko.polygon.len() >= 3
        {
            fill_polygon_scanline(&mut valid, false, &ko.polygon, grid_bbox, pitch, cols, rows);
        }
    }

    // Exclude other-net (or unconnected / NPTH) pads on this layer.
    for pad in all_pads {
        if pad.kind == PadKind::NpThruHole {
            let r = pad.drill_mm.unwrap_or_else(|| pad.size_w.max(pad.size_h)) * 0.5 + edge_clr;
            stamp_circle_exclusion(&mut valid, grid_bbox, pitch, cols, rows, pad.center, r);
            continue;
        }
        if !pad.copper_layers.iter().any(|l| l == layer) {
            continue;
        }
        if pad.net.as_deref() == Some(pour_net) {
            continue;
        }
        let item_clr = pad
            .net
            .as_deref()
            .and_then(|n| net_clearances.get(n).copied())
            .unwrap_or(default_other_clearance);
        let clr = zone_clearance.max(item_clr);
        stamp_pad_exclusion(&mut valid, grid_bbox, pitch, cols, rows, pad, clr);
    }

    // Exclude other-net tracks on this layer.
    for seg in &board.tracks {
        if seg.layer != layer || seg.net == pour_net {
            continue;
        }
        let item_clr = net_clearances
            .get(&seg.net)
            .copied()
            .unwrap_or(default_other_clearance);
        let excl = zone_clearance.max(item_clr) + seg.width_mm * 0.5;
        stamp_segment_exclusion(
            &mut valid, grid_bbox, pitch, cols, rows, seg.start, seg.end, excl,
        );
    }

    // Exclude other-net vias spanning this layer.
    for via in &board.vias {
        if via.net == pour_net || !board.via_spans_layer(via, layer) {
            continue;
        }
        let item_clr = net_clearances
            .get(&via.net)
            .copied()
            .unwrap_or(default_other_clearance);
        let excl = zone_clearance.max(item_clr) + via.diameter_mm * 0.5;
        stamp_circle_exclusion(&mut valid, grid_bbox, pitch, cols, rows, via.at, excl);
    }

    // Exclude non-pad footprint copper graphics (e.g. NetTie bridges, printed antennas) on this layer
    // unless `pour_net` is explicitly allowed via `net_tie_pad_groups`.
    for gfx in board.world_footprint_copper() {
        if gfx.layer != layer || gfx.allows_net(pour_net) {
            continue;
        }
        let excl = zone_clearance + gfx.stroke_width_mm * 0.5;
        if gfx.filled && gfx.points.len() >= 3 {
            fill_polygon_scanline(&mut valid, false, &gfx.points, grid_bbox, pitch, cols, rows);
        }
        let n = gfx.points.len();
        let edge_count = if gfx.filled && n >= 3 {
            n
        } else {
            n.saturating_sub(1)
        };
        for i in 0..edge_count {
            stamp_segment_exclusion(
                &mut valid,
                grid_bbox,
                pitch,
                cols,
                rows,
                gfx.points[i],
                gfx.points[(i + 1) % n],
                excl,
            );
        }
    }

    LayerFloodGrid {
        layer: layer.to_string(),
        grid_bbox,
        pitch,
        cols,
        rows,
        valid,
        comp_id: vec![u32::MAX; cols * rows],
        components: Vec::new(),
    }
}

// ---------------------------------------------------------------------------
// Stitching Via Packer
// ---------------------------------------------------------------------------

#[allow(clippy::too_many_arguments)]
fn pack_stitch_vias(
    board: &mut BoardState,
    pour_net: &str,
    stitch_pitch_mm: f64,
    via_diam: f64,
    via_drill: f64,
    zone_clearance: f64,
    layer_grids: &[LayerFloodGrid],
    grid_bbox: Rect2D,
    pitch: f64,
    cols: usize,
    rows: usize,
    outer_poly: &[Point2D],
    cutout_polys: &[Vec<Point2D>],
    all_pads: &[WorldPad],
    net_clearances: &HashMap<String, f64>,
    default_other_clearance: f64,
) -> usize {
    let via_r = via_diam * 0.5;
    let first_layer = board.stackup.copper_layers.first().unwrap().clone();
    let last_layer = board.stackup.copper_layers.last().unwrap().clone();
    let min_same_net_via_dist = stitch_pitch_mm
        .max(via_drill + board.rules.min_hole_to_hole_mm)
        .max(via_diam);

    // Pre-build a boolean mask of cells eligible for a stitch via across ALL layers.
    let mut eligible = vec![true; cols * rows];

    // 1. The via must be embedded in solid fill on ALL poured layers: the distance from the cell
    //    to the nearest unfillable cell must cover the via radius plus one zone minimum-thickness
    //    band, otherwise KiCad's fill removes the sliver and the via dangles on that layer.
    let min_thickness = board
        .zones
        .iter()
        .filter(|z| z.net == pour_net)
        .map(|z| z.min_thickness_mm)
        .fold(0.0_f64, f64::max);
    let required_fill_radius = via_r + min_thickness;
    for lg in layer_grids {
        let dist = chamfer_distance_to_invalid(&lg.valid, cols, rows, pitch);
        for (elig, &d) in eligible.iter_mut().zip(dist.iter()) {
            if d + 1e-9 < required_fill_radius {
                *elig = false;
            }
        }
    }

    // 2. Inside outer outline by `edge_clearance_mm + via_r` and outside cutouts by `edge_clearance_mm + via_r`.
    let edge_via_clr = board.rules.edge_clearance_mm + via_r;
    if outer_poly.len() >= 3 {
        for i in 0..outer_poly.len() {
            let a = outer_poly[i];
            let b = outer_poly[(i + 1) % outer_poly.len()];
            stamp_segment_exclusion(
                &mut eligible,
                grid_bbox,
                pitch,
                cols,
                rows,
                a,
                b,
                edge_via_clr,
            );
        }
    }
    for cut in cutout_polys {
        fill_polygon_scanline(&mut eligible, false, cut, grid_bbox, pitch, cols, rows);
        for i in 0..cut.len() {
            let a = cut[i];
            let b = cut[(i + 1) % cut.len()];
            stamp_segment_exclusion(
                &mut eligible,
                grid_bbox,
                pitch,
                cols,
                rows,
                a,
                b,
                edge_via_clr,
            );
        }
    }

    // 3. NOT inside `forbid_vias` keepouts (unless this pour net is allowlisted).
    for ko in &board.keepouts {
        if ko.forbid_vias && !ko.allows_net(pour_net) && ko.polygon.len() >= 3 {
            fill_polygon_scanline(
                &mut eligible,
                false,
                &ko.polygon,
                grid_bbox,
                pitch,
                cols,
                rows,
            );
            for i in 0..ko.polygon.len() {
                let a = ko.polygon[i];
                let b = ko.polygon[(i + 1) % ko.polygon.len()];
                stamp_segment_exclusion(&mut eligible, grid_bbox, pitch, cols, rows, a, b, via_r);
            }
        }
    }

    // 4. Clear of ALL pads (`>= via_r + 0.20 mm` — never via-in-pad, and full clearance to other-net pads & drills).
    for pad in all_pads {
        let other_clr = if pad.net.as_deref() == Some(pour_net) {
            PAD_TO_STITCH_VIA_GAP_MM
        } else {
            let item_clr = pad
                .net
                .as_deref()
                .and_then(|n| net_clearances.get(n).copied())
                .unwrap_or(default_other_clearance);
            zone_clearance.max(item_clr).max(PAD_TO_STITCH_VIA_GAP_MM)
        };
        stamp_pad_exclusion(
            &mut eligible,
            grid_bbox,
            pitch,
            cols,
            rows,
            pad,
            via_r + other_clr,
        );
        if let Some(drill) = pad.drill_mm {
            let hole_excl = (drill + via_drill) * 0.5 + board.rules.min_hole_to_hole_mm;
            stamp_circle_exclusion(
                &mut eligible,
                grid_bbox,
                pitch,
                cols,
                rows,
                pad.center,
                hole_excl,
            );
        }
    }

    // 6. Clear of non-pad footprint copper graphics (unless allowed by `net_tie_pad_groups`)
    //    and non-pad solder-mask openings (gold-finger windows, etc.).
    for gfx in board.world_footprint_copper() {
        if gfx.allows_net(pour_net) {
            continue;
        }
        let excl = via_r + zone_clearance.max(default_other_clearance) + gfx.stroke_width_mm * 0.5;
        if gfx.filled && gfx.points.len() >= 3 {
            fill_polygon_scanline(
                &mut eligible,
                false,
                &gfx.points,
                grid_bbox,
                pitch,
                cols,
                rows,
            );
        }
        let n = gfx.points.len();
        let edge_count = if gfx.filled && n >= 3 {
            n
        } else {
            n.saturating_sub(1)
        };
        for i in 0..edge_count {
            stamp_segment_exclusion(
                &mut eligible,
                grid_bbox,
                pitch,
                cols,
                rows,
                gfx.points[i],
                gfx.points[(i + 1) % n],
                excl,
            );
        }
    }
    for opening in board.world_mask_openings() {
        let margin = if opening.filled && opening.bbox.width().max(opening.bbox.height()) >= 3.0 {
            1.0_f64.max(via_r + 0.25)
        } else {
            via_r + 0.25
        };
        if opening.filled && opening.points.len() >= 3 {
            fill_polygon_scanline(
                &mut eligible,
                false,
                &opening.points,
                grid_bbox,
                pitch,
                cols,
                rows,
            );
        }
        let n = opening.points.len();
        let edge_count = if opening.filled && n >= 3 {
            n
        } else {
            n.saturating_sub(1)
        };
        for i in 0..edge_count {
            stamp_segment_exclusion(
                &mut eligible,
                grid_bbox,
                pitch,
                cols,
                rows,
                opening.points[i],
                opening.points[(i + 1) % n],
                margin,
            );
        }
    }

    // 5. Clear of ALL other-net tracks and vias across ALL copper layers (`>= via_r + clearance + track_r`).
    for seg in &board.tracks {
        if seg.net == pour_net {
            continue;
        }
        let item_clr = net_clearances
            .get(&seg.net)
            .copied()
            .unwrap_or(default_other_clearance);
        let excl = via_r + zone_clearance.max(item_clr) + seg.width_mm * 0.5;
        stamp_segment_exclusion(
            &mut eligible,
            grid_bbox,
            pitch,
            cols,
            rows,
            seg.start,
            seg.end,
            excl,
        );
    }

    let mut same_net_via_pts: Vec<Point2D> = Vec::new();
    for via in &board.vias {
        if via.net == pour_net {
            same_net_via_pts.push(via.at);
        } else {
            let item_clr = net_clearances
                .get(&via.net)
                .copied()
                .unwrap_or(default_other_clearance);
            let copper_excl = via_r + zone_clearance.max(item_clr) + via.diameter_mm * 0.5;
            let hole_excl = (via_drill + via.drill_mm) * 0.5 + board.rules.min_hole_to_hole_mm;
            stamp_circle_exclusion(
                &mut eligible,
                grid_bbox,
                pitch,
                cols,
                rows,
                via.at,
                copper_excl.max(hole_excl),
            );
        }
    }

    let mut added = 0usize;
    let mut try_place_at = |gx: usize, gy: usize, board: &mut BoardState| -> bool {
        let idx = gy * cols + gx;
        if !eligible[idx] {
            return false;
        }
        let pt = cell_center(grid_bbox, pitch, gx, gy);
        if same_net_via_pts
            .iter()
            .any(|v| v.dist(pt) < min_same_net_via_dist - 1e-6)
        {
            return false;
        }
        let pos = pt.round4();
        let id = deterministic_uuid(&[
            "stitch",
            pour_net,
            &format!("{:.4}", pos.u),
            &format!("{:.4}", pos.v),
        ]);
        board.vias.push(Via {
            id,
            net: pour_net.to_string(),
            at: pos,
            diameter_mm: round4(via_diam),
            drill_mm: round4(via_drill),
            layers: (first_layer.clone(), last_layer.clone()),
            provenance: Provenance::Stitch,
            locked: false,
        });
        same_net_via_pts.push(pos);
        added += 1;
        true
    };

    // Pass 1: Island-aware seed pass — ensure every non-trivial 2D island (>= 1.0 mm^2) gets at least
    // one stitch via near its centroid if any eligible overlap spot exists.
    for lg in layer_grids {
        for comp in &lg.components {
            if comp.area_mm2 < ISOLATED_ISLAND_MIN_AREA_MM2 {
                continue;
            }
            let mut candidates = comp.sample_cells.clone();
            candidates.sort_by(|&(ax, ay), &(bx, by)| {
                let pa = cell_center(grid_bbox, pitch, ax, ay);
                let pb = cell_center(grid_bbox, pitch, bx, by);
                pa.dist_sq(comp.centroid)
                    .partial_cmp(&pb.dist_sq(comp.centroid))
                    .unwrap_or(std::cmp::Ordering::Equal)
            });
            for (gx, gy) in candidates {
                if try_place_at(gx, gy, board) {
                    break;
                }
            }
        }
    }

    // Pass 2: Uniform grid scan across the entire pour bbox to pack stitch vias at `stitch_pitch_mm`.
    let step_cells = ((stitch_pitch_mm / pitch).ceil() as usize).max(1);
    let offset = (step_cells / 2).min(cols.min(rows).saturating_sub(1));
    let mut gy = offset;
    while gy < rows {
        let mut gx = offset;
        while gx < cols {
            if !try_place_at(gx, gy, board) {
                // Local neighborhood search within +/- quarter pitch if exact lattice node hit a track.
                let search_r = (step_cells / 3).clamp(1, 5);
                'local: for dy in 0..=search_r {
                    for dx in 0..=search_r {
                        for &(sx, sy) in &[
                            (gx.saturating_add(dx), gy.saturating_add(dy)),
                            (gx.saturating_sub(dx), gy.saturating_add(dy)),
                            (gx.saturating_add(dx), gy.saturating_sub(dy)),
                            (gx.saturating_sub(dx), gy.saturating_sub(dy)),
                        ] {
                            if sx < cols && sy < rows && try_place_at(sx, sy, board) {
                                break 'local;
                            }
                        }
                    }
                }
            }
            gx += step_cells;
        }
        gy += step_cells;
    }

    added
}

// ---------------------------------------------------------------------------
// Fast Grid Stamping & Scanline Helpers
// ---------------------------------------------------------------------------

/// Two-pass 8-neighbour chamfer distance transform: for every cell, the approximate Euclidean
/// distance (mm) from the cell center to the nearest invalid cell (or grid border).
fn chamfer_distance_to_invalid(valid: &[bool], cols: usize, rows: usize, pitch: f64) -> Vec<f64> {
    let ortho = pitch;
    let diag = pitch * std::f64::consts::SQRT_2;
    let mut d: Vec<f64> = valid
        .iter()
        .map(|&v| if v { f64::INFINITY } else { 0.0 })
        .collect();
    // Forward pass.
    for gy in 0..rows {
        for gx in 0..cols {
            let idx = gy * cols + gx;
            if d[idx] == 0.0 {
                continue;
            }
            let mut best = d[idx];
            // Grid border counts as unfillable at half a cell beyond the edge.
            if gx == 0 || gy == 0 || gx + 1 == cols || gy + 1 == rows {
                best = best.min(pitch * 0.5);
            }
            if gx > 0 {
                best = best.min(d[idx - 1] + ortho);
            }
            if gy > 0 {
                best = best.min(d[idx - cols] + ortho);
                if gx > 0 {
                    best = best.min(d[idx - cols - 1] + diag);
                }
                if gx + 1 < cols {
                    best = best.min(d[idx - cols + 1] + diag);
                }
            }
            d[idx] = best;
        }
    }
    // Backward pass.
    for gy in (0..rows).rev() {
        for gx in (0..cols).rev() {
            let idx = gy * cols + gx;
            if d[idx] == 0.0 {
                continue;
            }
            let mut best = d[idx];
            if gx + 1 < cols {
                best = best.min(d[idx + 1] + ortho);
            }
            if gy + 1 < rows {
                best = best.min(d[idx + cols] + ortho);
                if gx + 1 < cols {
                    best = best.min(d[idx + cols + 1] + diag);
                }
                if gx > 0 {
                    best = best.min(d[idx + cols - 1] + diag);
                }
            }
            d[idx] = best;
        }
    }
    d
}

/// Returns true when the via at `at` (radius `via_r`) on `layer` sits in fill of a zone owned by
/// `net`, i.e. inside one of its zones and not overridden by an equal/higher-priority other-net
/// zone or a `forbid_copperpour` keepout on that layer.
fn stitch_via_fillable_on_layer(
    board: &BoardState,
    net: &str,
    at: Point2D,
    via_r: f64,
    layer: &str,
) -> bool {
    let own: Vec<&CopperZone> = board
        .zones
        .iter()
        .filter(|z| z.net == net && z.layer == layer && z.polygon.len() >= 3)
        .filter(|z| point_in_polygon(at, &z.polygon))
        .collect();
    let Some(own_priority) = own.iter().map(|z| z.priority).max() else {
        return false;
    };
    let own_clr = own.iter().map(|z| z.clearance_mm).fold(0.0_f64, f64::max);
    for oz in &board.zones {
        if oz.net == net || oz.layer != layer || oz.priority < own_priority || oz.polygon.len() < 3
        {
            continue;
        }
        let reach = via_r + own_clr.max(oz.clearance_mm);
        if point_in_polygon(at, &oz.polygon) || polygon_edge_distance(at, &oz.polygon) < reach {
            return false;
        }
    }
    for ko in &board.keepouts {
        if ko.forbid_copperpour
            && ko.applies_to_layer(layer)
            && !ko.allows_net(net)
            && ko.polygon.len() >= 3
            && (point_in_polygon(at, &ko.polygon) || polygon_edge_distance(at, &ko.polygon) < via_r)
        {
            return false;
        }
    }
    true
}

fn polygon_edge_distance(pt: Point2D, poly: &[Point2D]) -> f64 {
    let mut best = f64::INFINITY;
    for i in 0..poly.len() {
        let a = poly[i];
        let b = poly[(i + 1) % poly.len()];
        best = best.min(point_to_segment_distance(pt, a, b));
    }
    best
}

/// Removes unlocked stitching vias (of any net) that would be filled on fewer than two copper
/// layers, e.g. after a later higher-priority pour (`AGND`) overrides part of a `GND` plane.
/// Such vias are reported by KiCad DRC as `via_dangling`.
pub fn prune_unanchored_stitch_vias(board: &mut BoardState) -> usize {
    let layers = board.stackup.copper_layers.clone();
    let mut doomed: Vec<String> = Vec::new();
    for via in &board.vias {
        if via.locked || via.provenance != Provenance::Stitch {
            continue;
        }
        let via_r = via.diameter_mm * 0.5;
        let anchored = layers
            .iter()
            .filter(|l| board.via_spans_layer(via, l))
            .filter(|l| stitch_via_fillable_on_layer(board, &via.net, via.at, via_r, l))
            .count();
        if anchored < 2 {
            doomed.push(via.id.clone());
        }
    }
    if doomed.is_empty() {
        return 0;
    }
    let before = board.vias.len();
    board.vias.retain(|v| !doomed.contains(&v.id));
    before - board.vias.len()
}

fn choose_flood_pitch(bbox: Rect2D) -> f64 {
    let area = bbox.area().max(1.0);
    let est_cells = area / (DEFAULT_FLOOD_PITCH_MM * DEFAULT_FLOOD_PITCH_MM);
    if est_cells <= MAX_FLOOD_CELLS_PER_LAYER as f64 {
        DEFAULT_FLOOD_PITCH_MM
    } else {
        (area / (MAX_FLOOD_CELLS_PER_LAYER as f64)).sqrt()
    }
}

#[inline]
fn cell_center(grid_bbox: Rect2D, pitch: f64, gx: usize, gy: usize) -> Point2D {
    Point2D::new(
        grid_bbox.u0 + (gx as f64 + 0.5) * pitch,
        grid_bbox.v0 + (gy as f64 + 0.5) * pitch,
    )
}

#[inline]
fn neighbors4(
    gx: usize,
    gy: usize,
    cols: usize,
    rows: usize,
) -> impl Iterator<Item = (usize, usize)> {
    let mut out = [(0usize, 0usize); 4];
    let mut len = 0usize;
    if gx > 0 {
        out[len] = (gx - 1, gy);
        len += 1;
    }
    if gx + 1 < cols {
        out[len] = (gx + 1, gy);
        len += 1;
    }
    if gy > 0 {
        out[len] = (gx, gy - 1);
        len += 1;
    }
    if gy + 1 < rows {
        out[len] = (gx, gy + 1);
        len += 1;
    }
    out.into_iter().take(len)
}

fn grid_index_window(
    grid_bbox: Rect2D,
    pitch: f64,
    cols: usize,
    rows: usize,
    sub: Rect2D,
) -> (usize, usize, usize, usize) {
    let ix0 = (((sub.u0 - grid_bbox.u0) / pitch).floor().max(0.0) as usize).min(cols - 1);
    let iy0 = (((sub.v0 - grid_bbox.v0) / pitch).floor().max(0.0) as usize).min(rows - 1);
    let ix1 = (((sub.u1 - grid_bbox.u0) / pitch).ceil().max(0.0) as usize).min(cols - 1);
    let iy1 = (((sub.v1 - grid_bbox.v0) / pitch).ceil().max(0.0) as usize).min(rows - 1);
    (ix0, iy0, ix1.max(ix0), iy1.max(iy0))
}

fn fill_polygon_scanline(
    grid: &mut [bool],
    value: bool,
    poly: &[Point2D],
    grid_bbox: Rect2D,
    pitch: f64,
    cols: usize,
    rows: usize,
) {
    if poly.len() < 3 {
        return;
    }
    let Some(pb) = Rect2D::from_points(poly) else {
        return;
    };
    if !pb.intersects(grid_bbox) {
        return;
    }
    let (_, iy0, _, iy1) = grid_index_window(grid_bbox, pitch, cols, rows, pb);
    let mut crossings: Vec<f64> = Vec::with_capacity(poly.len());
    let n = poly.len();

    for gy in iy0..=iy1 {
        let v = grid_bbox.v0 + (gy as f64 + 0.5) * pitch;
        crossings.clear();
        let mut j = n - 1;
        for i in 0..n {
            let pi = poly[i];
            let pj = poly[j];
            if (pi.v > v) != (pj.v > v) {
                let u_int = (pj.u - pi.u) * (v - pi.v) / (pj.v - pi.v) + pi.u;
                crossings.push(u_int);
            }
            j = i;
        }
        crossings.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        for pair in crossings.chunks_exact(2) {
            let u_start = pair[0];
            let u_end = pair[1];
            // Cell center u = grid_bbox.u0 + (gx + 0.5) * pitch lies inside [u_start, u_end].
            let gx0_f = ((u_start - grid_bbox.u0) / pitch - 0.5).ceil();
            let gx1_f = ((u_end - grid_bbox.u0) / pitch - 0.5).floor();
            if gx1_f < 0.0 || gx0_f >= cols as f64 {
                continue;
            }
            let gx0 = (gx0_f.max(0.0) as usize).min(cols - 1);
            let gx1 = (gx1_f.max(0.0) as usize).min(cols - 1);
            if gx0 <= gx1 {
                let row_off = gy * cols;
                for cell in &mut grid[(row_off + gx0)..=(row_off + gx1)] {
                    *cell = value;
                }
            }
        }
    }
}

fn stamp_circle_exclusion(
    grid: &mut [bool],
    grid_bbox: Rect2D,
    pitch: f64,
    cols: usize,
    rows: usize,
    center: Point2D,
    radius: f64,
) {
    let sub = Rect2D::new(center.u, center.v, center.u, center.v).expand(radius + pitch);
    if !sub.intersects(grid_bbox) {
        return;
    }
    let (ix0, iy0, ix1, iy1) = grid_index_window(grid_bbox, pitch, cols, rows, sub);
    let r2 = radius * radius;
    for gy in iy0..=iy1 {
        let row_off = gy * cols;
        for gx in ix0..=ix1 {
            if grid[row_off + gx] {
                let pt = cell_center(grid_bbox, pitch, gx, gy);
                if pt.dist_sq(center) < r2 {
                    grid[row_off + gx] = false;
                }
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn stamp_segment_exclusion(
    grid: &mut [bool],
    grid_bbox: Rect2D,
    pitch: f64,
    cols: usize,
    rows: usize,
    a: Point2D,
    b: Point2D,
    radius: f64,
) {
    let sub = Rect2D::new(a.u, a.v, b.u, b.v).expand(radius + pitch);
    if !sub.intersects(grid_bbox) {
        return;
    }
    let (ix0, iy0, ix1, iy1) = grid_index_window(grid_bbox, pitch, cols, rows, sub);
    // Ensure thin diagonal segments cannot leak across 4-connected neighbors when radius is very small.
    let eff_r = radius.max(pitch * 0.71);
    for gy in iy0..=iy1 {
        let row_off = gy * cols;
        for gx in ix0..=ix1 {
            if grid[row_off + gx] {
                let pt = cell_center(grid_bbox, pitch, gx, gy);
                if point_to_segment_distance(pt, a, b) < eff_r {
                    grid[row_off + gx] = false;
                }
            }
        }
    }
}

fn stamp_pad_exclusion(
    grid: &mut [bool],
    grid_bbox: Rect2D,
    pitch: f64,
    cols: usize,
    rows: usize,
    pad: &WorldPad,
    clearance: f64,
) {
    let sub = pad.bbox().expand(clearance + pitch);
    if !sub.intersects(grid_bbox) {
        return;
    }
    let (ix0, iy0, ix1, iy1) = grid_index_window(grid_bbox, pitch, cols, rows, sub);
    let hw = pad.size_w * 0.5;
    let hh = pad.size_h * 0.5;
    for gy in iy0..=iy1 {
        let row_off = gy * cols;
        for gx in ix0..=ix1 {
            if !grid[row_off + gx] {
                continue;
            }
            let pt = cell_center(grid_bbox, pitch, gx, gy);
            let rot = pt.rotate_around(pad.center, -pad.angle_deg);
            let dx = (rot.u - pad.center.u).abs();
            let dy = (rot.v - pad.center.v).abs();
            let dist = match pad.shape {
                PadShape::Circle => (dx.hypot(dy) - hw.min(hh)).max(0.0),
                _ => (dx - hw).max(0.0).hypot((dy - hh).max(0.0)),
            };
            if dist < clearance {
                grid[row_off + gx] = false;
            }
        }
    }
}

struct DisjointSet {
    parent: Vec<usize>,
}

impl DisjointSet {
    fn new(n: usize) -> Self {
        Self {
            parent: (0..n).collect(),
        }
    }

    fn find(&mut self, mut x: usize) -> usize {
        while self.parent[x] != x {
            self.parent[x] = self.parent[self.parent[x]];
            x = self.parent[x];
        }
        x
    }

    fn union(&mut self, a: usize, b: usize) {
        let ra = self.find(a);
        let rb = self.find(b);
        if ra != rb {
            self.parent[rb] = ra;
        }
    }
}
