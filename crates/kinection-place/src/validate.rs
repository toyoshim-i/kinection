use kinection_model::geom::{
    point_in_polygon, polygon_contained_in, polygon_to_polygon_distance, polygons_overlap,
};
use kinection_model::{
    codes, round4, BoardState, ComponentInstance, ComponentSide, Diagnostic, NearbyConstraint,
    NetRole, PlacementConstraint, Point2D, Rect2D, WorldPad,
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
