use crate::FinishError;
use kinection_model::geom::{
    normalize_angle_deg, oriented_rect_polygon, point_in_polygon,
    point_to_polygon_boundary_distance, polygon_contained_in, polygon_to_polygon_distance,
    polygons_overlap, round4, Point2D, Rect2D,
};
use kinection_model::{BoardState, ComponentSide, PadKind, SilkOverride, WorldPad};
use serde::{Deserialize, Serialize};

const SILK_CHAR_WIDTH_MM: f64 = 0.8;
const SILK_PAD_MARGIN_MM: f64 = 0.3;
const SILK_HEIGHT_MM: f64 = 1.1;
const SILK_OUTLINE_CLEARANCE_MM: f64 = 0.20;
const SILK_COPPER_CLEARANCE_MM: f64 = 0.15;
const SILK_VIA_CLEARANCE_MM: f64 = 0.12;
const SILK_LABEL_CLEARANCE_MM: f64 = 0.10;

/// Options controlling [`auto_place_silkscreen_with_options`].
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct SilkOptions {
    pub overwrite_existing: bool,
    /// Hide labels that cannot be placed collision-free after all search rings.
    pub hide_unresolved: bool,
}

/// Summary of automatic Reference Designator placement produced by [`auto_place_silkscreen`].
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct SilkReport {
    pub placed_count: usize,
    pub collision_free_count: usize,
    pub unresolved_count: usize,
    #[serde(default)]
    pub unresolved_refs: Vec<String>,
}

/// Estimates the local `(width_mm, height_mm)` bounding box of a RefDes silkscreen string
/// at the default 1.0 mm text height.
#[inline]
pub fn estimate_refdes_box_size(refdes: &str) -> (f64, f64) {
    estimate_refdes_box_size_for_height(refdes, 1.0)
}

/// Estimates the local `(width_mm, height_mm)` bounding box of a RefDes silkscreen string
/// scaled to a specific text height `text_size_mm` (#42).
#[inline]
pub fn estimate_refdes_box_size_for_height(refdes: &str, text_size_mm: f64) -> (f64, f64) {
    let scale = (text_size_mm / 1.0).clamp(0.5, 3.0);
    let w = (refdes.chars().count() as f64) * (SILK_CHAR_WIDTH_MM * scale)
        + (SILK_PAD_MARGIN_MM * scale);
    (w, SILK_HEIGHT_MM * scale)
}

/// Manually sets or hides a component's Reference Designator silkscreen override.
pub fn set_silkscreen(
    board: &mut BoardState,
    target: &str,
    du: f64,
    dv: f64,
    rot_deg: f64,
    hidden: bool,
) -> Result<(), FinishError> {
    set_silkscreen_with_size(board, target, du, dv, rot_deg, hidden, None)
}

/// Manually sets or hides a component's Reference Designator silkscreen override with optional text size (#42).
pub fn set_silkscreen_with_size(
    board: &mut BoardState,
    target: &str,
    du: f64,
    dv: f64,
    rot_deg: f64,
    hidden: bool,
    size_mm: Option<f64>,
) -> Result<(), FinishError> {
    let Some(comp) = board.find_component_mut(target) else {
        return Err(FinishError::InstanceNotFound {
            target: target.to_string(),
        });
    };
    comp.silk = Some(SilkOverride {
        du: round4(du),
        dv: round4(dv),
        rot_deg: normalize_angle_deg(rot_deg),
        hidden,
        size_mm: size_mm.map(|s| round4(s.clamp(0.4, 5.0))),
    });
    Ok(())
}

/// Automatically positions Reference Designator silkscreen labels outside component courtyards
/// while avoiding board edges, cutouts, bare copper pads, vias, and neighboring RefDes boxes.
pub fn auto_place_silkscreen(board: &mut BoardState, overwrite_existing: bool) -> SilkReport {
    auto_place_silkscreen_with_options(
        board,
        SilkOptions {
            overwrite_existing,
            hide_unresolved: false,
        },
    )
}

/// Automatically positions Reference Designator silkscreen labels using multi-ring search offsets.
pub fn auto_place_silkscreen_with_options(board: &mut BoardState, opts: SilkOptions) -> SilkReport {
    let overwrite_existing = opts.overwrite_existing;
    let mut report = SilkReport::default();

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

    let all_pads = board.world_pads();

    // Precompute expanded bare-copper pad polygons per side, plus NPTH holes on both sides.
    let front_pad_polys = collect_side_pad_obstacles(&all_pads, ComponentSide::Front);
    let back_pad_polys = collect_side_pad_obstacles(&all_pads, ComponentSide::Back);

    // Precompute all placed component courtyards per side for soft tie-breaking.
    let mut courtyards_by_idx: Vec<Option<(ComponentSide, Rect2D, Vec<Point2D>)>> =
        Vec::with_capacity(board.components.len());
    for comp in &board.components {
        if let Some(pl) = comp.placement {
            let cy_poly = board
                .component_world_courtyard(comp)
                .unwrap_or_else(|| fallback_courtyard_for_component(board, comp));
            let cy_bbox = Rect2D::from_points(&cy_poly)
                .unwrap_or_else(|| Rect2D::new(pl.u - 0.5, pl.v - 0.5, pl.u + 0.5, pl.v + 0.5));
            courtyards_by_idx.push(Some((pl.side, cy_bbox, cy_poly)));
        } else {
            courtyards_by_idx.push(None);
        }
    }

    let mut placed_front_boxes: Vec<(Rect2D, Vec<Point2D>)> = Vec::new();
    let mut placed_back_boxes: Vec<(Rect2D, Vec<Point2D>)> = Vec::new();

    // Register pre-existing silkscreen labels when `overwrite_existing` is false.
    if !overwrite_existing {
        for comp in &board.components {
            let (Some(pl), Some(silk)) = (comp.placement, comp.silk) else {
                continue;
            };
            if silk.hidden || comp.refdes.trim().is_empty() {
                continue;
            }
            let (w, h) =
                estimate_refdes_box_size_for_height(&comp.refdes, silk.size_mm.unwrap_or(1.0));
            let center = Point2D::new(pl.u + silk.du, pl.v + silk.dv);
            let poly = oriented_rect_polygon(center, w, h, silk.rot_deg);
            if let Some(bbox) = Rect2D::from_points(&poly) {
                match pl.side {
                    ComponentSide::Front => placed_front_boxes.push((bbox, poly)),
                    ComponentSide::Back => placed_back_boxes.push((bbox, poly)),
                }
            }
        }
    }

    let work_indices: Vec<usize> = (0..board.components.len())
        .filter(|&idx| {
            let comp = &board.components[idx];
            comp.placement.is_some()
                && !comp.refdes.trim().is_empty()
                && (overwrite_existing || comp.silk.is_none())
        })
        .collect();

    // Precompute all statically conflict-free candidates per component using both courtyard-aligned
    // offsets and a 0.2 mm grid search up to 3.0 mm from the courtyard (#42). Then place components
    // in most-constrained-first order (fewest clean non-courtyard-overlapping candidates first) so
    // tightly packed regions claim scarce gaps before less-constrained neighbors.
    type SilkRank = (u8, u8, i64, u8, i64);
    struct StaticCandidate {
        silk: SilkOverride,
        bbox: Rect2D,
        poly: Vec<Point2D>,
        rank: SilkRank,
        overlaps_other_cy: bool,
    }
    struct CompSearchPlan {
        comp_idx: usize,
        clean_candidates: Vec<StaticCandidate>,
        strict_count: usize,
        fallback: Option<(SilkOverride, Rect2D, Vec<Point2D>, f64)>,
    }

    const GRID_STEP_MM: f64 = 0.20;
    const MAX_SEARCH_DIST_MM: f64 = 3.0;
    let rotations = [0.0_f64, 90.0_f64];

    let mut plans: Vec<CompSearchPlan> = Vec::with_capacity(work_indices.len());

    for &comp_idx in &work_indices {
        let pl = board.components[comp_idx].placement.unwrap();
        let refdes = &board.components[comp_idx].refdes;
        let (label_w, label_h) = estimate_refdes_box_size(refdes);
        let (_, cy_bbox, _) = courtyards_by_idx[comp_idx].as_ref().unwrap();
        let cy_center = cy_bbox.center();

        let side_pads = match pl.side {
            ComponentSide::Front => &front_pad_polys,
            ComponentSide::Back => &back_pad_polys,
        };
        let side_cu = pl.side.primary_copper_layer();
        let fixed_boxes = match pl.side {
            ComponentSide::Front => &placed_front_boxes,
            ComponentSide::Back => &placed_back_boxes,
        };

        let max_half = label_w.max(label_h) * 0.5;
        let search_u0 = cy_bbox.u0 - MAX_SEARCH_DIST_MM - max_half;
        let search_u1 = cy_bbox.u1 + MAX_SEARCH_DIST_MM + max_half;
        let search_v0 = cy_bbox.v0 - MAX_SEARCH_DIST_MM - max_half;
        let search_v1 = cy_bbox.v1 + MAX_SEARCH_DIST_MM + max_half;
        let search_bbox = Rect2D::new(search_u0, search_v0, search_u1, search_v1)
            .expand(SILK_COPPER_CLEARANCE_MM.max(SILK_LABEL_CLEARANCE_MM) + 0.5);

        // Pre-filter static obstacles to this component's search window for fast evaluation.
        let local_pads: Vec<&(Rect2D, Vec<Point2D>)> = side_pads
            .iter()
            .filter(|(pb, _)| pb.intersects(search_bbox))
            .collect();
        let local_vias: Vec<(Point2D, f64)> = board
            .vias
            .iter()
            .filter(|v| board.via_spans_layer(v, side_cu))
            .filter_map(|v| {
                let excl_r = v.diameter_mm * 0.5 + SILK_VIA_CLEARANCE_MM;
                (search_bbox.dist_to_point(v.at) <= excl_r).then_some((v.at, excl_r))
            })
            .collect();
        let local_fixed: Vec<&(Rect2D, Vec<Point2D>)> = fixed_boxes
            .iter()
            .filter(|(fb, _)| fb.expand(SILK_LABEL_CLEARANCE_MM).intersects(search_bbox))
            .collect();
        let local_other_cys: Vec<(Rect2D, &Vec<Point2D>, Point2D)> = courtyards_by_idx
            .iter()
            .enumerate()
            .filter_map(|(other_idx, entry)| {
                if other_idx == comp_idx {
                    return None;
                }
                let (other_side, other_rect, other_poly) = entry.as_ref()?;
                if *other_side == pl.side
                    && other_rect
                        .expand(MAX_SEARCH_DIST_MM)
                        .intersects(search_bbox)
                {
                    Some((*other_rect, other_poly, other_rect.center()))
                } else {
                    None
                }
            })
            .collect();

        // Build candidate centers on a 0.2 mm grid within MAX_SEARCH_DIST_MM of the courtyard.
        let gx0 = ((cy_bbox.u0 - MAX_SEARCH_DIST_MM) / GRID_STEP_MM).floor() as i32;
        let gx1 = ((cy_bbox.u1 + MAX_SEARCH_DIST_MM) / GRID_STEP_MM).ceil() as i32;
        let gy0 = ((cy_bbox.v0 - MAX_SEARCH_DIST_MM) / GRID_STEP_MM).floor() as i32;
        let gy1 = ((cy_bbox.v1 + MAX_SEARCH_DIST_MM) / GRID_STEP_MM).ceil() as i32;

        let mut clean_candidates: Vec<StaticCandidate> = Vec::new();
        let mut best_fallback: Option<(SilkOverride, Rect2D, Vec<Point2D>, f64)> = None;

        for gx in gx0..=gx1 {
            let cu = (gx as f64) * GRID_STEP_MM;
            for gy in gy0..=gy1 {
                let cv = (gy as f64) * GRID_STEP_MM;
                let world_center = Point2D::new(cu, cv);
                let edge_dist = cy_bbox.dist_to_point(world_center);
                if edge_dist > MAX_SEARCH_DIST_MM + 1e-6 {
                    continue;
                }

                let du = round4(cu - pl.u);
                let dv = round4(cv - pl.v);
                let snapped_center = Point2D::new(pl.u + du, pl.v + dv);

                // Natural orientation preference: horizontal above/below courtyard, vertical left/right.
                let dx_cy = (snapped_center.u - cy_center.u).abs();
                let dy_cy = (snapped_center.v - cy_center.v).abs();
                let prefer_vertical = dx_cy > dy_cy + 1e-3;

                let own_dist = snapped_center.dist(cy_center);
                let closer_to_neighbor = local_other_cys
                    .iter()
                    .any(|(_, _, other_c)| snapped_center.dist(*other_c) + 0.05 < own_dist);

                for &rot_deg in &rotations {
                    let orient_pref: u8 = if prefer_vertical {
                        u8::from((rot_deg - 90.0).abs() >= 1e-3)
                    } else {
                        u8::from(rot_deg.abs() >= 1e-3)
                    };

                    let box_poly = oriented_rect_polygon(snapped_center, label_w, label_h, rot_deg);
                    let Some(box_bbox) = Rect2D::from_points(&box_poly) else {
                        continue;
                    };

                    let penalty = evaluate_silk_static_penalty(
                        &box_poly,
                        box_bbox,
                        snapped_center,
                        &outer_poly,
                        &cutout_polys,
                        &local_pads,
                        &local_vias,
                        &local_fixed,
                    );

                    let silk = SilkOverride {
                        du,
                        dv,
                        rot_deg,
                        hidden: false,
                        size_mm: None,
                    };

                    if penalty == 0.0 {
                        let overlaps_other_cy =
                            local_other_cys.iter().any(|(other_rect, other_poly, _)| {
                                box_bbox.intersects(*other_rect)
                                    && polygons_overlap(&box_poly, other_poly, 1e-4)
                            });

                        // Prefer candidates outside the component's own courtyard slightly over inside,
                        // while prioritizing zero overlap with neighboring courtyards and proximity.
                        let dist_rank = (edge_dist * 1000.0).round() as i64;
                        let center_rank = (own_dist * 10_000.0).round() as i64;
                        let rank: SilkRank = (
                            u8::from(overlaps_other_cy),
                            u8::from(closer_to_neighbor),
                            dist_rank,
                            orient_pref,
                            center_rank,
                        );
                        clean_candidates.push(StaticCandidate {
                            silk,
                            bbox: box_bbox,
                            poly: box_poly,
                            rank,
                            overlaps_other_cy,
                        });
                    } else {
                        let total_pen = penalty + own_dist * 0.05;
                        let is_better = match &best_fallback {
                            None => true,
                            Some((_, _, _, best_pen)) => total_pen < *best_pen,
                        };
                        if is_better {
                            best_fallback = Some((silk, box_bbox, box_poly, total_pen));
                        }
                    }
                }
            }
        }

        clean_candidates.sort_by_key(|c| c.rank);
        let strict_count = clean_candidates
            .iter()
            .filter(|c| !c.overlaps_other_cy)
            .count();

        plans.push(CompSearchPlan {
            comp_idx,
            clean_candidates,
            strict_count,
            fallback: best_fallback,
        });
    }

    // Most-constrained-first ordering: fewest strict (non-courtyard-overlapping) candidates first,
    // then fewest total clean candidates, then smaller courtyard area, then component path.
    plans.sort_by(|a, b| {
        let a_key = if a.strict_count > 0 {
            (0u8, a.strict_count)
        } else {
            (1u8, a.clean_candidates.len())
        };
        let b_key = if b.strict_count > 0 {
            (0u8, b.strict_count)
        } else {
            (1u8, b.clean_candidates.len())
        };
        let area_a = courtyards_by_idx[a.comp_idx]
            .as_ref()
            .map_or(0.0, |(_, r, _)| r.area());
        let area_b = courtyards_by_idx[b.comp_idx]
            .as_ref()
            .map_or(0.0, |(_, r, _)| r.area());
        a_key
            .cmp(&b_key)
            .then_with(|| {
                area_a
                    .partial_cmp(&area_b)
                    .unwrap_or(std::cmp::Ordering::Equal)
            })
            .then_with(|| {
                board.components[a.comp_idx]
                    .path
                    .cmp(&board.components[b.comp_idx].path)
            })
    });

    for plan in plans {
        let comp_idx = plan.comp_idx;
        let pl = board.components[comp_idx].placement.unwrap();

        let existing_boxes = match pl.side {
            ComponentSide::Front => &placed_front_boxes,
            ComponentSide::Back => &placed_back_boxes,
        };

        let chosen = plan
            .clean_candidates
            .into_iter()
            .find(|cand| !overlaps_existing_labels(&cand.poly, cand.bbox, existing_boxes));

        report.placed_count += 1;
        if let Some(cand) = chosen {
            board.components[comp_idx].silk = Some(cand.silk);
            match pl.side {
                ComponentSide::Front => placed_front_boxes.push((cand.bbox, cand.poly)),
                ComponentSide::Back => placed_back_boxes.push((cand.bbox, cand.poly)),
            }
            report.collision_free_count += 1;
        } else {
            // Fallback passes at smaller text heights (0.8 mm, then 0.7 mm) before giving up (#42).
            let refdes = board.components[comp_idx].refdes.clone();
            let (_, cy_bbox, _) = courtyards_by_idx[comp_idx].as_ref().unwrap();
            let cy_center = cy_bbox.center();
            let side_pads = match pl.side {
                ComponentSide::Front => &front_pad_polys,
                ComponentSide::Back => &back_pad_polys,
            };
            let side_cu = pl.side.primary_copper_layer();

            let mut shrunk_placed: Option<(SilkOverride, Rect2D, Vec<Point2D>)> = None;
            for &try_size in &[0.8_f64, 0.7_f64] {
                let (lw, lh) = estimate_refdes_box_size_for_height(&refdes, try_size);
                let max_half = lw.max(lh) * 0.5;
                let search_bbox = Rect2D::new(
                    cy_bbox.u0 - MAX_SEARCH_DIST_MM - max_half,
                    cy_bbox.v0 - MAX_SEARCH_DIST_MM - max_half,
                    cy_bbox.u1 + MAX_SEARCH_DIST_MM + max_half,
                    cy_bbox.v1 + MAX_SEARCH_DIST_MM + max_half,
                )
                .expand(SILK_COPPER_CLEARANCE_MM.max(SILK_LABEL_CLEARANCE_MM) + 0.5);
                let local_pads: Vec<&(Rect2D, Vec<Point2D>)> = side_pads
                    .iter()
                    .filter(|(pb, _)| pb.intersects(search_bbox))
                    .collect();
                let local_vias: Vec<(Point2D, f64)> = board
                    .vias
                    .iter()
                    .filter(|v| board.via_spans_layer(v, side_cu))
                    .filter_map(|v| {
                        let excl_r = v.diameter_mm * 0.5 + SILK_VIA_CLEARANCE_MM;
                        (search_bbox.dist_to_point(v.at) <= excl_r).then_some((v.at, excl_r))
                    })
                    .collect();
                let local_other_cys: Vec<(Rect2D, &Vec<Point2D>, Point2D)> = courtyards_by_idx
                    .iter()
                    .enumerate()
                    .filter_map(|(other_idx, entry)| {
                        if other_idx == comp_idx {
                            return None;
                        }
                        let (other_side, other_rect, other_poly) = entry.as_ref()?;
                        if *other_side == pl.side
                            && other_rect
                                .expand(MAX_SEARCH_DIST_MM)
                                .intersects(search_bbox)
                        {
                            Some((*other_rect, other_poly, other_rect.center()))
                        } else {
                            None
                        }
                    })
                    .collect();

                let gx0 = ((cy_bbox.u0 - MAX_SEARCH_DIST_MM) / GRID_STEP_MM).floor() as i32;
                let gx1 = ((cy_bbox.u1 + MAX_SEARCH_DIST_MM) / GRID_STEP_MM).ceil() as i32;
                let gy0 = ((cy_bbox.v0 - MAX_SEARCH_DIST_MM) / GRID_STEP_MM).floor() as i32;
                let gy1 = ((cy_bbox.v1 + MAX_SEARCH_DIST_MM) / GRID_STEP_MM).ceil() as i32;

                let mut best_small: Option<(SilkOverride, Rect2D, Vec<Point2D>, SilkRank)> = None;
                for gx in gx0..=gx1 {
                    let cu = (gx as f64) * GRID_STEP_MM;
                    for gy in gy0..=gy1 {
                        let cv = (gy as f64) * GRID_STEP_MM;
                        let world_center = Point2D::new(cu, cv);
                        let edge_dist = cy_bbox.dist_to_point(world_center);
                        if edge_dist > MAX_SEARCH_DIST_MM + 1e-6 {
                            continue;
                        }
                        let du = round4(cu - pl.u);
                        let dv = round4(cv - pl.v);
                        let snapped_center = Point2D::new(pl.u + du, pl.v + dv);
                        let own_dist = snapped_center.dist(cy_center);
                        let closer_to_neighbor = local_other_cys
                            .iter()
                            .any(|(_, _, oc)| snapped_center.dist(*oc) + 0.05 < own_dist);
                        let prefer_vertical = (snapped_center.u - cy_center.u).abs()
                            > (snapped_center.v - cy_center.v).abs() + 1e-3;
                        for &rot_deg in &rotations {
                            let orient_pref: u8 = if prefer_vertical {
                                u8::from((rot_deg - 90.0).abs() >= 1e-3)
                            } else {
                                u8::from(rot_deg.abs() >= 1e-3)
                            };
                            let box_poly = oriented_rect_polygon(snapped_center, lw, lh, rot_deg);
                            let Some(box_bbox) = Rect2D::from_points(&box_poly) else {
                                continue;
                            };
                            if evaluate_silk_static_penalty(
                                &box_poly,
                                box_bbox,
                                snapped_center,
                                &outer_poly,
                                &cutout_polys,
                                &local_pads,
                                &local_vias,
                                &[],
                            ) > 0.0
                                || overlaps_existing_labels(&box_poly, box_bbox, existing_boxes)
                            {
                                continue;
                            }
                            let overlaps_other_cy =
                                local_other_cys.iter().any(|(other_rect, other_poly, _)| {
                                    box_bbox.intersects(*other_rect)
                                        && polygons_overlap(&box_poly, other_poly, 1e-4)
                                });
                            let rank: SilkRank = (
                                u8::from(overlaps_other_cy),
                                u8::from(closer_to_neighbor),
                                (edge_dist * 1000.0).round() as i64,
                                orient_pref,
                                (own_dist * 10_000.0).round() as i64,
                            );
                            if best_small.as_ref().is_none_or(|b| rank < b.3) {
                                best_small = Some((
                                    SilkOverride {
                                        du,
                                        dv,
                                        rot_deg,
                                        hidden: false,
                                        size_mm: Some(try_size),
                                    },
                                    box_bbox,
                                    box_poly,
                                    rank,
                                ));
                            }
                        }
                    }
                }
                if let Some((silk, bbox, poly, _)) = best_small {
                    shrunk_placed = Some((silk, bbox, poly));
                    break;
                }
            }

            if let Some((silk, bbox, poly)) = shrunk_placed {
                board.components[comp_idx].silk = Some(silk);
                match pl.side {
                    ComponentSide::Front => placed_front_boxes.push((bbox, poly)),
                    ComponentSide::Back => placed_back_boxes.push((bbox, poly)),
                }
                report.collision_free_count += 1;
            } else if let Some((mut silk, bbox, poly, _)) = plan.fallback {
                if opts.hide_unresolved {
                    silk.hidden = true;
                } else {
                    match pl.side {
                        ComponentSide::Front => placed_front_boxes.push((bbox, poly)),
                        ComponentSide::Back => placed_back_boxes.push((bbox, poly)),
                    }
                }
                board.components[comp_idx].silk = Some(silk);
                report.unresolved_count += 1;
                report.unresolved_refs.push(refdes);
            } else {
                board.components[comp_idx].silk = Some(SilkOverride {
                    du: 0.0,
                    dv: round4(SILK_HEIGHT_MM),
                    rot_deg: 0.0,
                    hidden: opts.hide_unresolved,
                    size_mm: None,
                });
                report.unresolved_count += 1;
                report.unresolved_refs.push(refdes);
            }
        }
    }

    report
}

fn overlaps_existing_labels(
    box_poly: &[Point2D],
    box_bbox: Rect2D,
    existing_boxes: &[(Rect2D, Vec<Point2D>)],
) -> bool {
    let expanded = box_bbox.expand(SILK_LABEL_CLEARANCE_MM);
    for (ex_bbox, existing) in existing_boxes {
        if expanded.intersects(*ex_bbox)
            && (polygons_overlap(box_poly, existing, 1e-4)
                || polygon_to_polygon_distance(box_poly, existing) < SILK_LABEL_CLEARANCE_MM)
        {
            return true;
        }
    }
    false
}

#[allow(clippy::too_many_arguments)]
fn evaluate_silk_static_penalty(
    box_poly: &[Point2D],
    box_bbox: Rect2D,
    center: Point2D,
    outer_poly: &[Point2D],
    cutout_polys: &[Vec<Point2D>],
    local_pads: &[&(Rect2D, Vec<Point2D>)],
    local_vias: &[(Point2D, f64)],
    local_fixed: &[&(Rect2D, Vec<Point2D>)],
) -> f64 {
    let mut penalty = 0.0;

    // 1. Inside board outer outline and clear of cutouts.
    if outer_poly.len() >= 3
        && !polygon_contained_in(box_poly, outer_poly, SILK_OUTLINE_CLEARANCE_MM)
    {
        penalty += 1_000.0;
    }
    for cut in cutout_polys {
        if point_in_polygon(center, cut)
            || polygons_overlap(box_poly, cut, 1e-4)
            || polygon_to_polygon_distance(box_poly, cut) < SILK_OUTLINE_CLEARANCE_MM
        {
            penalty += 1_000.0;
        }
    }

    // 2. Bare copper pads on component's side (expanded by SILK_COPPER_CLEARANCE_MM).
    for (pad_bbox, pad_poly) in local_pads {
        if box_bbox.intersects(*pad_bbox) && polygons_overlap(box_poly, pad_poly, 1e-4) {
            penalty += 400.0;
        }
    }

    // 3. Vias touching component's side.
    for &(via_at, excl_r) in local_vias {
        if box_bbox.dist_to_point(via_at) <= excl_r
            && (point_in_polygon(via_at, box_poly)
                || point_to_polygon_boundary_distance(via_at, box_poly) < excl_r)
        {
            penalty += 250.0;
        }
    }

    // 4. Pre-existing fixed RefDes boxes on the same side.
    let expanded = box_bbox.expand(SILK_LABEL_CLEARANCE_MM);
    for (ex_bbox, existing) in local_fixed {
        if expanded.intersects(*ex_bbox)
            && (polygons_overlap(box_poly, existing, 1e-4)
                || polygon_to_polygon_distance(box_poly, existing) < SILK_LABEL_CLEARANCE_MM)
        {
            penalty += 300.0;
        }
    }

    penalty
}

fn collect_side_pad_obstacles(
    pads: &[WorldPad],
    side: ComponentSide,
) -> Vec<(Rect2D, Vec<Point2D>)> {
    let side_cu = side.primary_copper_layer();
    let mut out = Vec::new();
    for pad in pads {
        let on_side =
            pad.kind == PadKind::NpThruHole || pad.copper_layers.iter().any(|l| l == side_cu);
        if !on_side {
            continue;
        }
        let w = pad.size_w.max(pad.drill_mm.unwrap_or(0.0)) + 2.0 * SILK_COPPER_CLEARANCE_MM;
        let h = pad.size_h.max(pad.drill_mm.unwrap_or(0.0)) + 2.0 * SILK_COPPER_CLEARANCE_MM;
        let poly = oriented_rect_polygon(pad.center, w, h, pad.angle_deg);
        if let Some(bbox) = Rect2D::from_points(&poly) {
            out.push((bbox, poly));
        }
    }
    out
}

fn fallback_courtyard_for_component(
    board: &BoardState,
    comp: &kinection_model::ComponentInstance,
) -> Vec<Point2D> {
    let pads = board.component_world_pads(comp);
    if !pads.is_empty() {
        let mut rect = pads[0].bbox();
        for p in &pads[1..] {
            rect = rect.union(p.bbox());
        }
        return rect.expand(0.25).to_polygon();
    }
    let pos = comp
        .placement
        .map_or_else(Point2D::default, kinection_model::Placement::position);
    Rect2D::new(pos.u - 0.5, pos.v - 0.5, pos.u + 0.5, pos.v + 0.5).to_polygon()
}
