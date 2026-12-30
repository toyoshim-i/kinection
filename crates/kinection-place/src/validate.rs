use kinection_model::geom::{
    point_in_polygon, point_to_segment_distance, polygon_contained_in, polygon_to_polygon_distance,
    polygons_overlap, segment_to_segment_distance, segments_intersect,
};
use kinection_model::{
    codes, round4, BoardState, ComponentInstance, ComponentSide, Diagnostic, NearbyConstraint,
    NetRole, PlacementConstraint, Point2D, Provenance, Rect2D, WorldPad,
};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DecoupleMeasurement {
    pub hub_path: String,
    pub cap_path: String,
    pub net: String,
    pub measured_mm: f64,
    pub limit_mm: f64,
    pub hub_pad_pos: Point2D,
    pub cap_pad_pos: Point2D,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OverlapPair {
    pub instance_a: String,
    pub instance_b: String,
    pub side: ComponentSide,
    pub region: Rect2D,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PlacementValidation {
    pub unplaced_components: Vec<String>,
    pub overlaps: Vec<OverlapPair>,
    pub out_of_outline: Vec<String>,
    pub keepout_violations: Vec<(String, String)>,
    pub decouple_measurements: Vec<DecoupleMeasurement>,
    pub decouple_violations: Vec<DecoupleMeasurement>,
    pub diagnostics: Vec<Diagnostic>,
}

impl PlacementValidation {
    pub fn is_clean(&self) -> bool {
        self.overlaps.is_empty()
            && self.out_of_outline.is_empty()
            && self.keepout_violations.is_empty()
            && self.decouple_violations.is_empty()
    }

    pub fn diagnostics_for_instances(&self, instance_paths: &[String]) -> Vec<Diagnostic> {
        let wanted: BTreeSet<&str> = instance_paths.iter().map(String::as_str).collect();
        self.diagnostics
            .iter()
            .filter(|d| {
                d.instances
                    .iter()
                    .any(|inst| wanted.contains(inst.as_str()))
            })
            .cloned()
            .collect()
    }
}

/// Compute a placed component's courtyard polygon in Board Frame `(u, v)`, synthesizing
/// a fallback rectangle if the footprint definition is missing from `board.footprints`.
pub(crate) fn effective_world_courtyard(
    board: &BoardState,
    comp: &ComponentInstance,
) -> Option<Vec<Point2D>> {
    if let Some(poly) = board.component_world_courtyard(comp) {
        if poly.len() >= 3 {
            return Some(poly);
        }
    }
    let pl = comp.placement?;
    let local = [(-0.5, -0.5), (0.5, -0.5), (0.5, 0.5), (-0.5, 0.5)];
    Some(
        local
            .into_iter()
            .map(|(lx, ly)| pl.local_to_board(lx, ly))
            .collect(),
    )
}

fn is_ground_like(net_name: &str) -> bool {
    let upper = net_name.to_ascii_uppercase();
    let tail = upper.rsplit('.').next().unwrap_or(&upper);
    matches!(
        tail,
        "GND" | "AGND" | "DGND" | "PGND" | "VSS" | "VSSA" | "VSSD"
    ) || tail.starts_with("GND")
        || tail.ends_with("_GND")
}

/// Collect `(net_name -> pad_numbers)` for a component from both component pad bindings and `board.nets`.
pub(crate) fn component_net_pads_map(
    board: &BoardState,
    comp: &ComponentInstance,
) -> BTreeMap<String, Vec<String>> {
    let mut map: BTreeMap<String, Vec<String>> = BTreeMap::new();
    for binding in &comp.pads {
        if let Some(net) = &binding.net {
            let entry = map.entry(net.clone()).or_default();
            if !entry.contains(&binding.pad_number) {
                entry.push(binding.pad_number.clone());
            }
        }
    }
    for net in &board.nets {
        for pref in &net.pads {
            if pref.component_path == comp.path
                || (!comp.refdes.is_empty() && pref.component_ref == comp.refdes)
            {
                let entry = map.entry(net.name.clone()).or_default();
                if !entry.contains(&pref.pad_number) {
                    entry.push(pref.pad_number.clone());
                }
            }
        }
    }
    map
}

/// Resolve `(net_name, hub_pad_numbers, cap_pad_numbers)` for a `(hub, member)` pair in a `NearbyConstraint`.
pub(crate) fn resolve_nearby_pad_numbers(
    board: &BoardState,
    group: &NearbyConstraint,
    hub_comp: &ComponentInstance,
    cap_comp: &ComponentInstance,
) -> (String, Vec<String>, Vec<String>) {
    let hub_map = component_net_pads_map(board, hub_comp);
    let cap_map = component_net_pads_map(board, cap_comp);

    // 1. Explicit pad list on NearbyConstraint, if both hub and cap pads are specified.
    let explicit_hub: Vec<String> = group
        .pads
        .iter()
        .filter(|p| {
            p.component_path == hub_comp.path
                || (!hub_comp.refdes.is_empty() && p.component_ref == hub_comp.refdes)
        })
        .map(|p| p.pad_number.clone())
        .collect();
    let explicit_cap: Vec<String> = group
        .pads
        .iter()
        .filter(|p| {
            p.component_path == cap_comp.path
                || (!cap_comp.refdes.is_empty() && p.component_ref == cap_comp.refdes)
        })
        .map(|p| p.pad_number.clone())
        .collect();
    if !explicit_hub.is_empty() && !explicit_cap.is_empty() {
        let inferred_net = cap_comp
            .net_for_pad(&explicit_cap[0])
            .or_else(|| hub_comp.net_for_pad(&explicit_hub[0]))
            .unwrap_or(&group.hub_wire)
            .to_string();
        return (inferred_net, explicit_hub, explicit_cap);
    }

    // 2. Direct match on `group.hub_wire`.
    if let (Some(hp), Some(cp)) = (hub_map.get(&group.hub_wire), cap_map.get(&group.hub_wire)) {
        if !hp.is_empty() && !cp.is_empty() {
            return (group.hub_wire.clone(), hp.clone(), cp.clone());
        }
    }

    // 3. Shared net between `hub_comp` and `cap_comp` (handles hierarchical net name joins).
    let wire_upper = group.hub_wire.to_ascii_uppercase();
    let wire_is_gnd = is_ground_like(&group.hub_wire);
    let mut best_shared: Option<(i32, String)> = None;
    for net_name in cap_map.keys() {
        let Some(hp) = hub_map.get(net_name) else {
            continue;
        };
        if hp.is_empty() || cap_map[net_name].is_empty() {
            continue;
        }
        let net_upper = net_name.to_ascii_uppercase();
        let net_is_gnd = is_ground_like(net_name);
        let name_matches = !wire_upper.is_empty()
            && (net_upper.ends_with(&format!(".{wire_upper}"))
                || wire_upper.ends_with(&format!(".{net_upper}"))
                || net_upper.contains(&wire_upper)
                || wire_upper.contains(&net_upper));
        let net_role = board.find_net(net_name).map_or(NetRole::Signal, |n| n.role);

        let score = if name_matches && (wire_is_gnd == net_is_gnd) {
            4
        } else if !net_is_gnd && net_role == NetRole::Power {
            3
        } else if !net_is_gnd && net_role != NetRole::Pour {
            2
        } else {
            1
        };
        match &best_shared {
            None => best_shared = Some((score, net_name.clone())),
            Some((best_s, _)) if score > *best_s => {
                best_shared = Some((score, net_name.clone()));
            }
            _ => {}
        }
    }
    if let Some((_, shared_net)) = best_shared {
        return (
            shared_net.clone(),
            hub_map[&shared_net].clone(),
            cap_map[&shared_net].clone(),
        );
    }

    // 4. Fallback: closest pads (preferring hub_wire or non-ground pads if available).
    let fallback_pads =
        |comp: &ComponentInstance, map: &BTreeMap<String, Vec<String>>| -> Vec<String> {
            if let Some(p) = map.get(&group.hub_wire) {
                if !p.is_empty() {
                    return p.clone();
                }
            }
            let mut non_gnd = Vec::new();
            for (net_name, pads) in map {
                if !is_ground_like(net_name) {
                    for p in pads {
                        if !non_gnd.contains(p) {
                            non_gnd.push(p.clone());
                        }
                    }
                }
            }
            if !non_gnd.is_empty() {
                return non_gnd;
            }
            if let Some(fp) = board.footprints.get(&comp.footprint_id) {
                return fp.pads.iter().map(|p| p.number.clone()).collect();
            }
            comp.pads.iter().map(|p| p.pad_number.clone()).collect()
        };

    (
        group.hub_wire.clone(),
        fallback_pads(hub_comp, &hub_map),
        fallback_pads(cap_comp, &cap_map),
    )
}

fn filter_pads_by_numbers<'a>(
    all_pads: &'a [WorldPad],
    wanted_numbers: &[String],
) -> Vec<&'a WorldPad> {
    if wanted_numbers.is_empty() {
        return all_pads.iter().collect();
    }
    let matched: Vec<&WorldPad> = all_pads
        .iter()
        .filter(|p| wanted_numbers.iter().any(|n| n == &p.pad_number))
        .collect();
    if matched.is_empty() {
        all_pads.iter().collect()
    } else {
        matched
    }
}

/// Validate all component placements against courtyards, board outline/cutouts, keepouts, and
/// `nearby_groups` decoupling capacitor proximity limits.
pub fn validate_placement(board: &BoardState) -> PlacementValidation {
    let mut unplaced_components = Vec::new();
    let mut overlaps = Vec::new();
    let mut out_of_outline = Vec::new();
    let mut keepout_violations = Vec::new();
    let mut decouple_measurements = Vec::new();
    let mut decouple_violations = Vec::new();
    let mut diagnostics = Vec::new();

    struct PlacedEntry<'a> {
        comp: &'a ComponentInstance,
        side: ComponentSide,
        pos: Point2D,
        courtyard: Vec<Point2D>,
        bbox: Rect2D,
        opp_obstacles: Vec<(Rect2D, Vec<Point2D>)>,
    }

    let mut placed: Vec<PlacedEntry<'_>> = Vec::new();
    for comp in &board.components {
        let Some(pl) = comp.placement else {
            unplaced_components.push(comp.path.clone());
            continue;
        };
        let courtyard = effective_world_courtyard(board, comp).unwrap_or_default();
        let bbox = Rect2D::from_points(&courtyard)
            .unwrap_or_else(|| Rect2D::new(pl.u - 0.5, pl.v - 0.5, pl.u + 0.5, pl.v + 0.5));
        let opp_obstacles = board
            .component_opposite_side_obstacles(comp, pl.side.flipped())
            .into_iter()
            .filter_map(|poly| Rect2D::from_points(&poly).map(|r| (r, poly)))
            .collect();
        placed.push(PlacedEntry {
            comp,
            side: pl.side,
            pos: pl.position(),
            courtyard,
            bbox,
            opp_obstacles,
        });
    }
    placed.sort_by(|a, b| a.comp.path.cmp(&b.comp.path));
    unplaced_components.sort();

    // 1. Same-side courtyard overlaps AND opposite-side double-sided/THT footprint overlaps
    let crtyd_clr = board.rules.courtyard_clearance_mm;
    for i in 0..placed.len() {
        for j in (i + 1)..placed.len() {
            let mut hit_info: Option<(ComponentSide, Rect2D)> = None;
            if placed[i].side == placed[j].side {
                if placed[i].bbox.dist_to_rect(placed[j].bbox) <= crtyd_clr.max(0.0) + 1e-3 {
                    let is_overlapping =
                        polygons_overlap(&placed[i].courtyard, &placed[j].courtyard, 1e-3)
                            || (crtyd_clr > 1e-6
                                && polygon_to_polygon_distance(
                                    &placed[i].courtyard,
                                    &placed[j].courtyard,
                                ) < crtyd_clr - 1e-3);
                    if is_overlapping {
                        let region = placed[i]
                            .bbox
                            .overlap_rect(placed[j].bbox)
                            .unwrap_or_else(|| placed[i].bbox.union(placed[j].bbox))
                            .round4();
                        hit_info = Some((placed[i].side, region));
                    }
                }
            } else {
                // Check `placed[i]` on `placed[i].side` against `placed[j]`'s opposite-side obstacles
                for (ob_box, ob_poly) in &placed[j].opp_obstacles {
                    if placed[i].bbox.dist_to_rect(*ob_box) <= crtyd_clr.max(0.0) + 1e-3
                        && polygons_overlap(&placed[i].courtyard, ob_poly, 1e-3)
                    {
                        let region = placed[i]
                            .bbox
                            .overlap_rect(*ob_box)
                            .unwrap_or(*ob_box)
                            .round4();
                        hit_info = Some((placed[i].side, region));
                        break;
                    }
                }
                // Check `placed[j]` on `placed[j].side` against `placed[i]`'s opposite-side obstacles
                if hit_info.is_none() {
                    for (ob_box, ob_poly) in &placed[i].opp_obstacles {
                        if placed[j].bbox.dist_to_rect(*ob_box) <= crtyd_clr.max(0.0) + 1e-3
                            && polygons_overlap(&placed[j].courtyard, ob_poly, 1e-3)
                        {
                            let region = placed[j]
                                .bbox
                                .overlap_rect(*ob_box)
                                .unwrap_or(*ob_box)
                                .round4();
                            hit_info = Some((placed[j].side, region));
                            break;
                        }
                    }
                }
            }

            if let Some((side, region)) = hit_info {
                let a_path = placed[i].comp.path.clone();
                let b_path = placed[j].comp.path.clone();
                overlaps.push(OverlapPair {
                    instance_a: a_path.clone(),
                    instance_b: b_path.clone(),
                    side,
                    region,
                });
                diagnostics.push(
                    Diagnostic::error(
                        codes::COURTYARD_OVERLAP,
                        format!(
                            "Courtyard overlap between '{}' ({}) and '{}' ({}) on {}",
                            a_path,
                            placed[i].comp.refdes,
                            b_path,
                            placed[j].comp.refdes,
                            side.primary_copper_layer()
                        ),
                    )
                    .with_region(region)
                    .with_layer(side.primary_copper_layer())
                    .with_instances([a_path, b_path]),
                );
            }
        }
    }

    // 2. Board outline & internal cutout checks
    if !board.outline.outer.is_empty() {
        let outer_poly = board.outline.outer.discretize(0.05);
        let cutout_polys: Vec<Vec<Point2D>> = board
            .outline
            .cutouts
            .iter()
            .map(|c| c.discretize(0.05))
            .filter(|p| p.len() >= 3)
            .collect();

        if outer_poly.len() >= 3 {
            for entry in &placed {
                let hits_cutout = cutout_polys
                    .iter()
                    .any(|cut| polygons_overlap(&entry.courtyard, cut, 1e-3));

                let inside_outer = match entry.comp.constraint {
                    PlacementConstraint::Locked => {
                        let anchor_in = point_in_polygon(entry.pos, &outer_poly);
                        if anchor_in {
                            true
                        } else {
                            let pads = board.component_world_pads(entry.comp);
                            !pads.is_empty() && {
                                let in_cnt = pads
                                    .iter()
                                    .filter(|p| point_in_polygon(p.center, &outer_poly))
                                    .count();
                                in_cnt * 2 >= pads.len()
                            }
                        }
                    }
                    PlacementConstraint::SlideSegment { .. } => {
                        polygon_contained_in(&entry.courtyard, &outer_poly, 0.0) || {
                            let anchor_in = point_in_polygon(entry.pos, &outer_poly);
                            let pads = board.component_world_pads(entry.comp);
                            anchor_in
                                && pads.iter().all(|p| point_in_polygon(p.center, &outer_poly))
                        }
                    }
                    _ => polygon_contained_in(&entry.courtyard, &outer_poly, 0.0),
                };

                if !inside_outer || hits_cutout {
                    let reason = if hits_cutout {
                        "collides with an internal board cutout"
                    } else {
                        "extends outside the board outline"
                    };
                    out_of_outline.push(entry.comp.path.clone());
                    diagnostics.push(
                        Diagnostic::error(
                            codes::OUT_OF_OUTLINE,
                            format!(
                                "Component '{}' ({}) {}",
                                entry.comp.path, entry.comp.refdes, reason
                            ),
                        )
                        .with_location(entry.pos)
                        .with_region(entry.bbox)
                        .with_layer(entry.side.primary_copper_layer())
                        .with_instances([entry.comp.path.clone()]),
                    );
                }
            }
        }
    }

    // 3. Keepout checks
    for entry in &placed {
        let comp_layer = entry.side.primary_copper_layer();
        for keepout in &board.keepouts {
            if !keepout.forbid_footprints || !keepout.applies_to_layer(comp_layer) {
                continue;
            }
            if polygons_overlap(&entry.courtyard, &keepout.polygon, 1e-3) {
                keepout_violations.push((entry.comp.path.clone(), keepout.name.clone()));
                diagnostics.push(
                    Diagnostic::error(
                        codes::KEEPOUT_VIOLATION,
                        format!(
                            "Component '{}' ({}) intrudes into footprint keepout '{}'",
                            entry.comp.path, entry.comp.refdes, keepout.name
                        ),
                    )
                    .with_location(entry.pos)
                    .with_region(entry.bbox)
                    .with_layer(comp_layer)
                    .with_instances([entry.comp.path.clone()]),
                );
            }
        }
    }

    // 3b. Validate captured RelocatableBlock internal copper (tracks & vias) against
    // board outline/cutouts, keepouts, and non-member component pads/vias/courtyards.
    if !board.blocks.is_empty() {
        let outer_poly = if !board.outline.outer.is_empty() {
            board.outline.outer.discretize(0.05)
        } else {
            Vec::new()
        };
        let cutout_polys: Vec<Vec<Point2D>> = board
            .outline
            .cutouts
            .iter()
            .map(|c| c.discretize(0.05))
            .filter(|p| p.len() >= 3)
            .collect();
        let all_world_pads = board.world_pads();
        let edge_clr = board.rules.edge_clearance_mm.max(0.0);
        let base_clr = board.rules.min_clearance_mm.max(0.0);

        let point_to_poly_edge_dist = |pt: Point2D, poly: &[Point2D]| -> f64 {
            let mut best = f64::INFINITY;
            for i in 0..poly.len() {
                let e0 = poly[i];
                let e1 = poly[(i + 1) % poly.len()];
                best = best.min(point_to_segment_distance(pt, e0, e1));
            }
            best
        };

        let segment_hits_polygon = |a: Point2D, b: Point2D, poly: &[Point2D], tol: f64| -> bool {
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
                let e0 = poly[i];
                let e1 = poly[(i + 1) % poly.len()];
                if segments_intersect(a, b, e0, e1)
                    || segment_to_segment_distance(a, b, e0, e1) < tol
                {
                    return true;
                }
            }
            false
        };

        let mut block_oob_seen: BTreeSet<String> = BTreeSet::new();
        let mut block_ko_seen: BTreeSet<(String, String)> = BTreeSet::new();
        let mut block_ov_seen: BTreeSet<(String, String)> = BTreeSet::new();

        for seg in &board.tracks {
            let Provenance::Block { id: bid } = &seg.provenance else {
                continue;
            };
            let Some(blk) = board.blocks.get(bid) else {
                continue;
            };
            let member_set: BTreeSet<&str> = blk.members.iter().map(String::as_str).collect();
            let block_label = format!("block:{bid}");
            let seg_rad = seg.width_mm * 0.5;
            let seg_bbox = Rect2D::new(seg.start.u, seg.start.v, seg.end.u, seg.end.v)
                .expand(seg_rad + base_clr)
                .round4();
            let seg_clr = board
                .find_net(&seg.net)
                .map_or(base_clr, |n| board.rules.effective_clearance(n));

            // Outline & cutouts
            if outer_poly.len() >= 3 && !block_oob_seen.contains(bid) {
                let inside_ok = point_in_polygon(seg.start, &outer_poly)
                    && point_in_polygon(seg.end, &outer_poly)
                    && point_in_polygon(seg.start.lerp(seg.end, 0.5), &outer_poly)
                    && !outer_poly.iter().enumerate().any(|(i, &e0)| {
                        let e1 = outer_poly[(i + 1) % outer_poly.len()];
                        segment_to_segment_distance(seg.start, seg.end, e0, e1)
                            < seg_rad + edge_clr - 1e-3
                    });
                let hits_cut = cutout_polys.iter().any(|cut| {
                    segment_hits_polygon(seg.start, seg.end, cut, seg_rad + edge_clr - 1e-3)
                });
                if !inside_ok || hits_cut {
                    block_oob_seen.insert(bid.clone());
                    out_of_outline.push(block_label.clone());
                    let mut insts = blk.members.clone();
                    insts.push(block_label.clone());
                    diagnostics.push(
                        Diagnostic::error(
                            codes::OUT_OF_OUTLINE,
                            format!(
                                "Block '{bid}' internal track '{}' ({}) violates board outline/cutout clearance",
                                seg.id, seg.net
                            ),
                        )
                        .with_location(seg.start.lerp(seg.end, 0.5))
                        .with_region(seg_bbox)
                        .with_layer(seg.layer.clone())
                        .with_instances(insts)
                        .with_nets([seg.net.clone()]),
                    );
                }
            }

            // Track keepouts
            for ko in &board.keepouts {
                if !ko.forbid_tracks
                    || !ko.applies_to_layer(&seg.layer)
                    || ko.allow_nets.iter().any(|n| n == &seg.net)
                    || block_ko_seen.contains(&(bid.clone(), ko.name.clone()))
                {
                    continue;
                }
                if segment_hits_polygon(seg.start, seg.end, &ko.polygon, seg_rad - 1e-3) {
                    block_ko_seen.insert((bid.clone(), ko.name.clone()));
                    keepout_violations.push((block_label.clone(), ko.name.clone()));
                    let mut insts = blk.members.clone();
                    insts.push(block_label.clone());
                    diagnostics.push(
                        Diagnostic::error(
                            codes::KEEPOUT_VIOLATION,
                            format!(
                                "Block '{bid}' internal track '{}' ({}) intrudes into keepout '{}'",
                                seg.id, seg.net, ko.name
                            ),
                        )
                        .with_location(seg.start.lerp(seg.end, 0.5))
                        .with_region(seg_bbox)
                        .with_layer(seg.layer.clone())
                        .with_instances(insts)
                        .with_nets([seg.net.clone()]),
                    );
                }
            }

            // Non-member component pads on the same copper layer
            for pad in &all_world_pads {
                if member_set.contains(pad.component_path.as_str())
                    || pad.net.as_deref() == Some(seg.net.as_str())
                    || !pad.copper_layers.contains(&seg.layer)
                    || block_ov_seen.contains(&(bid.clone(), pad.component_path.clone()))
                {
                    continue;
                }
                let pad_clr = pad
                    .net
                    .as_deref()
                    .and_then(|n| board.find_net(n))
                    .map_or(base_clr, |n| board.rules.effective_clearance(n));
                let req = seg_rad + seg_clr.max(pad_clr);
                if pad.dist_to_segment(seg.start, seg.end) < req - 1e-3 {
                    block_ov_seen.insert((bid.clone(), pad.component_path.clone()));
                    let side = if seg.layer == "B.Cu" {
                        ComponentSide::Back
                    } else {
                        ComponentSide::Front
                    };
                    let region = seg_bbox.union(pad.bbox()).round4();
                    overlaps.push(OverlapPair {
                        instance_a: block_label.clone(),
                        instance_b: pad.component_path.clone(),
                        side,
                        region,
                    });
                    let mut insts = blk.members.clone();
                    insts.push(block_label.clone());
                    insts.push(pad.component_path.clone());
                    diagnostics.push(
                        Diagnostic::error(
                            codes::COURTYARD_OVERLAP,
                            format!(
                                "Block '{bid}' internal track '{}' ({}) collides with '{}' pad '{}' on {}",
                                seg.id, seg.net, pad.component_path, pad.pad_number, seg.layer
                            ),
                        )
                        .with_location(pad.center)
                        .with_region(region)
                        .with_layer(seg.layer.clone())
                        .with_instances(insts)
                        .with_nets([seg.net.clone()]),
                    );
                }
            }
        }

        for via in &board.vias {
            let Provenance::Block { id: bid } = &via.provenance else {
                continue;
            };
            let Some(blk) = board.blocks.get(bid) else {
                continue;
            };
            let member_set: BTreeSet<&str> = blk.members.iter().map(String::as_str).collect();
            let block_label = format!("block:{bid}");
            let via_rad = via.diameter_mm * 0.5;
            let via_bbox = Rect2D::new(
                via.at.u - via_rad,
                via.at.v - via_rad,
                via.at.u + via_rad,
                via.at.v + via_rad,
            )
            .round4();
            let via_clr = board
                .find_net(&via.net)
                .map_or(base_clr, |n| board.rules.effective_clearance(n));

            if outer_poly.len() >= 3 && !block_oob_seen.contains(bid) {
                let inside_ok = point_in_polygon(via.at, &outer_poly)
                    && point_to_poly_edge_dist(via.at, &outer_poly) >= via_rad + edge_clr - 1e-3;
                let hits_cut = cutout_polys.iter().any(|cut| {
                    point_in_polygon(via.at, cut)
                        || point_to_poly_edge_dist(via.at, cut) < via_rad + edge_clr - 1e-3
                });
                if !inside_ok || hits_cut {
                    block_oob_seen.insert(bid.clone());
                    out_of_outline.push(block_label.clone());
                    let mut insts = blk.members.clone();
                    insts.push(block_label.clone());
                    diagnostics.push(
                        Diagnostic::error(
                            codes::OUT_OF_OUTLINE,
                            format!(
                                "Block '{bid}' internal via '{}' ({}) violates board outline/cutout clearance",
                                via.id, via.net
                            ),
                        )
                        .with_location(via.at)
                        .with_region(via_bbox)
                        .with_instances(insts)
                        .with_nets([via.net.clone()]),
                    );
                }
            }

            for ko in &board.keepouts {
                if !ko.forbid_vias
                    || ko.allow_nets.iter().any(|n| n == &via.net)
                    || block_ko_seen.contains(&(bid.clone(), ko.name.clone()))
                {
                    continue;
                }
                let layer_applies = board
                    .stackup
                    .copper_layers
                    .iter()
                    .any(|l| board.via_spans_layer(via, l) && ko.applies_to_layer(l));
                if !layer_applies || ko.polygon.len() < 3 {
                    continue;
                }
                if point_in_polygon(via.at, &ko.polygon)
                    || point_to_poly_edge_dist(via.at, &ko.polygon) < via_rad - 1e-3
                {
                    block_ko_seen.insert((bid.clone(), ko.name.clone()));
                    keepout_violations.push((block_label.clone(), ko.name.clone()));
                    let mut insts = blk.members.clone();
                    insts.push(block_label.clone());
                    diagnostics.push(
                        Diagnostic::error(
                            codes::KEEPOUT_VIOLATION,
                            format!(
                                "Block '{bid}' internal via '{}' ({}) intrudes into keepout '{}'",
                                via.id, via.net, ko.name
                            ),
                        )
                        .with_location(via.at)
                        .with_region(via_bbox)
                        .with_instances(insts)
                        .with_nets([via.net.clone()]),
                    );
                }
            }

            // Non-member pads on any layer spanned by this via
            for pad in &all_world_pads {
                if member_set.contains(pad.component_path.as_str())
                    || pad.net.as_deref() == Some(via.net.as_str())
                    || block_ov_seen.contains(&(bid.clone(), pad.component_path.clone()))
                {
                    continue;
                }
                let shared_layer = pad
                    .copper_layers
                    .iter()
                    .find(|l| board.via_spans_layer(via, l));
                let Some(layer_name) = shared_layer else {
                    continue;
                };
                let pad_clr = pad
                    .net
                    .as_deref()
                    .and_then(|n| board.find_net(n))
                    .map_or(base_clr, |n| board.rules.effective_clearance(n));
                let req = via_rad + via_clr.max(pad_clr);
                if pad.dist_to_point(via.at) < req - 1e-3 {
                    block_ov_seen.insert((bid.clone(), pad.component_path.clone()));
                    let side = if layer_name == "B.Cu" {
                        ComponentSide::Back
                    } else {
                        ComponentSide::Front
                    };
                    let region = via_bbox.union(pad.bbox()).round4();
                    overlaps.push(OverlapPair {
                        instance_a: block_label.clone(),
                        instance_b: pad.component_path.clone(),
                        side,
                        region,
                    });
                    let mut insts = blk.members.clone();
                    insts.push(block_label.clone());
                    insts.push(pad.component_path.clone());
                    diagnostics.push(
                        Diagnostic::error(
                            codes::COURTYARD_OVERLAP,
                            format!(
                                "Block '{bid}' internal via '{}' ({}) collides with '{}' pad '{}' on {}",
                                via.id, via.net, pad.component_path, pad.pad_number, layer_name
                            ),
                        )
                        .with_location(via.at)
                        .with_region(region)
                        .with_layer(layer_name.clone())
                        .with_instances(insts)
                        .with_nets([via.net.clone()]),
                    );
                }
            }
        }
    }

    // 4. Decoupling proximity checks (`board.nearby_groups`)
    for group in &board.nearby_groups {
        let Some(hub_comp) = board.find_component(&group.hub_path) else {
            continue;
        };
        let Some(hub_pl) = hub_comp.placement else {
            continue;
        };
        let all_hub_pads = board.component_world_pads(hub_comp);
        let limit_mm = round4(
            group
                .max_distance_mm
                .unwrap_or(board.rules.default_decouple_max_mm),
        );

        for member_id in &group.members {
            let Some(cap_comp) = board.find_component(member_id) else {
                continue;
            };
            let Some(cap_pl) = cap_comp.placement else {
                continue;
            };
            let all_cap_pads = board.component_world_pads(cap_comp);

            let (net_name, hub_nums, cap_nums) =
                resolve_nearby_pad_numbers(board, group, hub_comp, cap_comp);
            let hub_cands = filter_pads_by_numbers(&all_hub_pads, &hub_nums);
            let cap_cands = filter_pads_by_numbers(&all_cap_pads, &cap_nums);

            let (best_hub_pos, best_cap_pos, best_dist) =
                if !hub_cands.is_empty() && !cap_cands.is_empty() {
                    let mut best = (
                        hub_cands[0].center,
                        cap_cands[0].center,
                        hub_cands[0].center.dist(cap_cands[0].center),
                    );
                    for hp in &hub_cands {
                        for cp in &cap_cands {
                            let d = hp.center.dist(cp.center);
                            if d < best.2 {
                                best = (hp.center, cp.center, d);
                            }
                        }
                    }
                    best
                } else {
                    let hp = hub_cands
                        .first()
                        .map_or_else(|| hub_pl.position(), |p| p.center);
                    let cp = cap_cands
                        .first()
                        .map_or_else(|| cap_pl.position(), |p| p.center);
                    (hp, cp, hp.dist(cp))
                };

            let measured_mm = round4(best_dist);
            let measurement = DecoupleMeasurement {
                hub_path: hub_comp.path.clone(),
                cap_path: cap_comp.path.clone(),
                net: net_name.clone(),
                measured_mm,
                limit_mm,
                hub_pad_pos: best_hub_pos.round4(),
                cap_pad_pos: best_cap_pos.round4(),
            };
            if measured_mm > limit_mm + 1e-6 {
                decouple_violations.push(measurement.clone());
                diagnostics.push(
                    Diagnostic::warning(
                        codes::DECOUPLE_DISTANCE_EXCEEDED,
                        format!(
                            "Decoupling component '{}' pad on net '{}' is {:.2} mm from hub '{}' pad (max {:.2} mm)",
                            cap_comp.path, net_name, measured_mm, hub_comp.path, limit_mm
                        ),
                    )
                    .with_location(measurement.cap_pad_pos)
                    .with_instances([hub_comp.path.clone(), cap_comp.path.clone()])
                    .with_nets([net_name])
                    .with_details(serde_json::json!({
                        "hub_path": hub_comp.path,
                        "cap_path": cap_comp.path,
                        "measured_mm": measured_mm,
                        "limit_mm": limit_mm,
                        "hub_pad_pos": measurement.hub_pad_pos,
                        "cap_pad_pos": measurement.cap_pad_pos,
                    })),
                );
            }
            decouple_measurements.push(measurement);
        }
    }

    PlacementValidation {
        unplaced_components,
        overlaps,
        out_of_outline,
        keepout_violations,
        decouple_measurements,
        decouple_violations,
        diagnostics,
    }
}
