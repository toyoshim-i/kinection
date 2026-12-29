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
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct SilkReport {
    pub placed_count: usize,
    pub collision_free_count: usize,
    pub unresolved_count: usize,
}

/// Estimates the local `(width_mm, height_mm)` bounding box of a RefDes silkscreen string.
#[inline]
pub fn estimate_refdes_box_size(refdes: &str) -> (f64, f64) {
    let w = (refdes.chars().count() as f64) * SILK_CHAR_WIDTH_MM + SILK_PAD_MARGIN_MM;
    (w, SILK_HEIGHT_MM)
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

    let mut placed_front_boxes: Vec<Vec<Point2D>> = Vec::new();
    let mut placed_back_boxes: Vec<Vec<Point2D>> = Vec::new();

    // Register pre-existing silkscreen labels when `overwrite_existing` is false.
    if !overwrite_existing {
        for comp in &board.components {
            let (Some(pl), Some(silk)) = (comp.placement, comp.silk) else {
                continue;
            };
            if silk.hidden || comp.refdes.trim().is_empty() {
                continue;
            }
            let (w, h) = estimate_refdes_box_size(&comp.refdes);
            let center = Point2D::new(pl.u + silk.du, pl.v + silk.dv);
            let poly = oriented_rect_polygon(center, w, h, silk.rot_deg);
            match pl.side {
                ComponentSide::Front => placed_front_boxes.push(poly),
                ComponentSide::Back => placed_back_boxes.push(poly),
            }
        }
    }

    // Deterministic ordering: smaller courtyards first so tightly packed passives claim close spots
    // cleanly, tie-broken by component path.
    let mut work_indices: Vec<usize> = (0..board.components.len())
        .filter(|&idx| {
            let comp = &board.components[idx];
            comp.placement.is_some()
                && !comp.refdes.trim().is_empty()
                && (overwrite_existing || comp.silk.is_none())
        })
        .collect();
    work_indices.sort_by(|&a, &b| {
        let area_a = courtyards_by_idx[a]
            .as_ref()
            .map_or(0.0, |(_, r, _)| r.area());
        let area_b = courtyards_by_idx[b]
            .as_ref()
            .map_or(0.0, |(_, r, _)| r.area());
        area_a
            .partial_cmp(&area_b)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then_with(|| board.components[a].path.cmp(&board.components[b].path))
    });

    #[derive(Clone, Copy)]
    enum Cardinal {
        North,
        South,
        West,
        East,
    }

    let distance_steps = [0.35_f64, 0.75_f64, 1.25_f64, 1.85_f64, 2.55_f64];
    let cardinals = [
        Cardinal::North,
        Cardinal::South,
        Cardinal::West,
        Cardinal::East,
    ];
    let rotations = [0.0_f64, 90.0_f64];

    for comp_idx in work_indices {
        let pl = board.components[comp_idx].placement.unwrap();
        let refdes = board.components[comp_idx].refdes.clone();
        let (label_w, label_h) = estimate_refdes_box_size(&refdes);
        let (_, cy_bbox, _) = courtyards_by_idx[comp_idx].as_ref().unwrap();
        let cy_center = cy_bbox.center();

        let side_pads = match pl.side {
            ComponentSide::Front => &front_pad_polys,
            ComponentSide::Back => &back_pad_polys,
        };
        let side_cu = pl.side.primary_copper_layer();

        // Build candidate list: 2 distance steps x 4 directions x 2 rotations (plus lateral offsets on wide footprints).
        type SilkRank = (u8, usize, u8, i64);
        let mut best_clean: Option<(SilkOverride, Vec<Point2D>, SilkRank)> = None;
        let mut best_fallback: Option<(SilkOverride, Vec<Point2D>, f64)> = None;

        for (step_idx, &step_mm) in distance_steps.iter().enumerate() {
            for &dir in &cardinals {
                for &rot_deg in &rotations {
                    // Effective axis-aligned half-extents of the label at 0° or 90°.
                    let (half_u, half_v) = if (rot_deg - 90.0).abs() < 1e-3 {
                        (label_h * 0.5, label_w * 0.5)
                    } else {
                        (label_w * 0.5, label_h * 0.5)
                    };

                    // Natural orientation preference: horizontal on N/S, vertical on W/E.
                    let orient_pref: u8 = match dir {
                        Cardinal::North | Cardinal::South => {
                            if rot_deg.abs() < 1e-3 {
                                0
                            } else {
                                1
                            }
                        }
                        Cardinal::West | Cardinal::East => {
                            if (rot_deg - 90.0).abs() < 1e-3 {
                                0
                            } else {
                                1
                            }
                        }
                    };

                    // Primary centered position along the courtyard edge, plus quarter-span shifts
                    // for large multi-pin footprints so nearby crowded centers can slide along the edge.
                    let span_along = match dir {
                        Cardinal::North | Cardinal::South => cy_bbox.width(),
                        Cardinal::West | Cardinal::East => cy_bbox.height(),
                    };
                    let shifts: &[f64] = if span_along >= 3.5 {
                        &[0.0, -0.3 * span_along, 0.3 * span_along]
                    } else if span_along >= 1.8 {
                        &[0.0, -0.35 * span_along, 0.35 * span_along]
                    } else {
                        &[0.0]
                    };

                    for &shift in shifts {
                        let cand_center = match dir {
                            Cardinal::North => {
                                Point2D::new(cy_center.u + shift, cy_bbox.v1 + step_mm + half_v)
                            }
                            Cardinal::South => {
                                Point2D::new(cy_center.u + shift, cy_bbox.v0 - step_mm - half_v)
                            }
                            Cardinal::West => {
                                Point2D::new(cy_bbox.u0 - step_mm - half_u, cy_center.v + shift)
                            }
                            Cardinal::East => {
                                Point2D::new(cy_bbox.u1 + step_mm + half_u, cy_center.v + shift)
                            }
                        };

                        let du = round4(cand_center.u - pl.u);
                        let dv = round4(cand_center.v - pl.v);
                        let world_center = Point2D::new(pl.u + du, pl.v + dv);
                        let box_poly =
                            oriented_rect_polygon(world_center, label_w, label_h, rot_deg);

                        let existing_boxes = match pl.side {
                            ComponentSide::Front => &placed_front_boxes,
                            ComponentSide::Back => &placed_back_boxes,
                        };

                        let penalty = evaluate_silk_candidate(
                            &box_poly,
                            world_center,
                            &outer_poly,
                            &cutout_polys,
                            side_pads,
                            &board.vias,
                            board,
                            side_cu,
                            existing_boxes,
                        );

                        let silk = SilkOverride {
                            du,
                            dv,
                            rot_deg,
                            hidden: false,
                        };

                        if penalty == 0.0 {
                            // Soft check: does this candidate overlap another component's courtyard on the same side?
                            let box_bbox = Rect2D::from_points(&box_poly).unwrap();
                            let overlaps_other_cy =
                                courtyards_by_idx
                                    .iter()
                                    .enumerate()
                                    .any(|(other_idx, entry)| {
                                        if other_idx == comp_idx {
                                            return false;
                                        }
                                        let Some((other_side, other_rect, other_poly)) = entry
                                        else {
                                            return false;
                                        };
                                        *other_side == pl.side
                                            && box_bbox.intersects(*other_rect)
                                            && polygons_overlap(&box_poly, other_poly, 1e-4)
                                    });

                            let dist_rank =
                                (world_center.dist(pl.position()) * 10_000.0).round() as i64;
                            let rank = (
                                u8::from(overlaps_other_cy),
                                step_idx,
                                orient_pref,
                                dist_rank,
                            );

                            let is_better = match &best_clean {
                                None => true,
                                Some((_, _, best_rank)) => rank < *best_rank,
                            };
                            if is_better {
                                best_clean = Some((silk, box_poly, rank));
                            }
                        } else {
                            let total_pen = penalty + world_center.dist(pl.position()) * 0.05;
                            let is_better = match &best_fallback {
                                None => true,
                                Some((_, _, best_pen)) => total_pen < *best_pen,
                            };
                            if is_better {
                                best_fallback = Some((silk, box_poly, total_pen));
                            }
                        }
                    }
                }
            }
        }

        report.placed_count += 1;
        if let Some((silk, poly, _)) = best_clean {
            board.components[comp_idx].silk = Some(silk);
            match pl.side {
                ComponentSide::Front => placed_front_boxes.push(poly),
                ComponentSide::Back => placed_back_boxes.push(poly),
            }
            report.collision_free_count += 1;
        } else if let Some((mut silk, poly, _)) = best_fallback {
            if opts.hide_unresolved {
                silk.hidden = true;
            } else {
                match pl.side {
                    ComponentSide::Front => placed_front_boxes.push(poly),
                    ComponentSide::Back => placed_back_boxes.push(poly),
                }
            }
            board.components[comp_idx].silk = Some(silk);
            report.unresolved_count += 1;
        } else {
            board.components[comp_idx].silk = Some(SilkOverride {
                du: 0.0,
                dv: round4(SILK_HEIGHT_MM),
                rot_deg: 0.0,
                hidden: opts.hide_unresolved,
            });
            report.unresolved_count += 1;
        }
    }

    report
}

#[allow(clippy::too_many_arguments)]
fn evaluate_silk_candidate(
    box_poly: &[Point2D],
    center: Point2D,
    outer_poly: &[Point2D],
    cutout_polys: &[Vec<Point2D>],
    side_pads: &[(Rect2D, Vec<Point2D>)],
    vias: &[kinection_model::Via],
    board: &BoardState,
    side_cu: &str,
    existing_boxes: &[Vec<Point2D>],
) -> f64 {
    let mut penalty = 0.0;
    let Some(box_bbox) = Rect2D::from_points(box_poly) else {
        return 1_000_000.0;
    };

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
    for (pad_bbox, pad_poly) in side_pads {
        if box_bbox.intersects(*pad_bbox) && polygons_overlap(box_poly, pad_poly, 1e-4) {
            penalty += 400.0;
        }
    }

    // 3. Vias touching component's side.
    for via in vias {
        if !board.via_spans_layer(via, side_cu) {
            continue;
        }
        let excl_r = via.diameter_mm * 0.5 + SILK_VIA_CLEARANCE_MM;
        if box_bbox.dist_to_point(via.at) <= excl_r
            && (point_in_polygon(via.at, box_poly)
                || point_to_polygon_boundary_distance(via.at, box_poly) < excl_r)
        {
            penalty += 250.0;
        }
    }

    // 4. Already-placed RefDes boxes on the same side.
    for existing in existing_boxes {
        if let Some(ex_bbox) = Rect2D::from_points(existing) {
            if box_bbox.expand(SILK_LABEL_CLEARANCE_MM).intersects(ex_bbox)
                && (polygons_overlap(box_poly, existing, 1e-4)
                    || polygon_to_polygon_distance(box_poly, existing) < SILK_LABEL_CLEARANCE_MM)
            {
                penalty += 300.0;
            }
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
