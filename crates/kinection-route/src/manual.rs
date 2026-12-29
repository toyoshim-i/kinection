use crate::RouteError;
use crate::geom_util::{
    CachedOutline, build_net_clearance_map, circle_hits_keepout, dist_point_to_pad,
    dist_segment_to_pad, keepout_forbids_track, keepout_forbids_via, octilinearize_polyline,
    segment_hits_keepout,
};
use kinection_model::geom::{point_to_segment_distance, segment_to_segment_distance};
use kinection_model::{
    BoardState, Diagnostic, Point2D, Provenance, Rect2D, TrackSegment, Via, codes,
    deterministic_uuid, round4,
};
use serde::{Deserialize, Serialize};
use std::collections::BTreeSet;

/// Outcome of a clearance-checked manual route or differential-pair insertion.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ManualRouteOutcome {
    pub committed: bool,
    pub created_ids: Vec<String>,
    pub diagnostics: Vec<Diagnostic>,
}

/// Specification for manual single-net octilinear track and via insertion.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ManualRouteSpec {
    pub net: String,
    pub layer: String,
    pub width_mm: Option<f64>,
    pub waypoints: Vec<Point2D>,
    pub vias: Vec<(Point2D, String, String)>,
    pub provenance: Provenance,
    pub locked: bool,
}

/// Specification for coupled differential-pair octilinear track insertion along a centerline.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DiffPairManualSpec {
    pub pos_net: String,
    pub neg_net: String,
    pub layer: String,
    pub centerline: Vec<Point2D>,
    pub width_mm: Option<f64>,
    pub gap_mm: Option<f64>,
    pub provenance: Provenance,
    pub locked: bool,
}

/// Add octilinear track segments and vias from a `ManualRouteSpec`, returning created item UUIDs.
pub fn add_manual_route(
    board: &mut BoardState,
    spec: &ManualRouteSpec,
) -> Result<Vec<String>, RouteError> {
    let outcome = add_manual_route_checked(board, spec, true)?;
    Ok(outcome.created_ids)
}

/// Add octilinear track segments and vias from a `ManualRouteSpec` with immediate clearance
/// checking against outline, keepouts, pads, and existing copper. Unless `force` is true, any
/// clearance violation rejects the edit without mutating `board`.
pub fn add_manual_route_checked(
    board: &mut BoardState,
    spec: &ManualRouteSpec,
    force: bool,
) -> Result<ManualRouteOutcome, RouteError> {
    let Some(net_def) = board.find_net(&spec.net).cloned() else {
        return Err(RouteError::net_not_found(&spec.net));
    };
    if board.stackup.layer_index(&spec.layer).is_none() {
        return Err(RouteError::invalid_layer(
            &spec.layer,
            &board.stackup.copper_layers,
        ));
    }
    for (_, l0, l1) in &spec.vias {
        if board.stackup.layer_index(l0).is_none() {
            return Err(RouteError::invalid_layer(l0, &board.stackup.copper_layers));
        }
        if board.stackup.layer_index(l1).is_none() {
            return Err(RouteError::invalid_layer(l1, &board.stackup.copper_layers));
        }
    }

    let width_mm = round4(
        spec.width_mm
            .unwrap_or_else(|| board.rules.effective_width(&net_def))
            .max(board.rules.min_track_width_mm),
    );
    let (via_diam, via_drill) = board.rules.effective_via(&net_def);

    let mut used_ids: BTreeSet<String> = board
        .tracks
        .iter()
        .map(|t| t.id.clone())
        .chain(board.vias.iter().map(|v| v.id.clone()))
        .collect();
    let mut created_ids = Vec::new();
    let mut new_tracks = Vec::new();
    let mut new_vias = Vec::new();

    let pts = octilinearize_polyline(&spec.waypoints);
    for w in pts.windows(2) {
        let a = w[0].round4();
        let b = w[1].round4();
        if a.dist(b) <= 1e-6 {
            continue;
        }
        let id = unique_deterministic_uuid(
            &mut used_ids,
            &[
                "manual",
                "track",
                &spec.net,
                &spec.layer,
                &format!("{:.4},{:.4}->{:.4},{:.4}", a.u, a.v, b.u, b.v),
            ],
        );
        new_tracks.push(TrackSegment {
            id: id.clone(),
            net: spec.net.clone(),
            layer: spec.layer.clone(),
            width_mm,
            start: a,
            end: b,
            provenance: spec.provenance.clone(),
            locked: spec.locked,
        });
        created_ids.push(id);
    }

    for (pt, l0, l1) in &spec.vias {
        let at = pt.round4();
        let id = unique_deterministic_uuid(
            &mut used_ids,
            &[
                "manual",
                "via",
                &spec.net,
                l0,
                l1,
                &format!("{:.4},{:.4}", at.u, at.v),
            ],
        );
        new_vias.push(Via {
            id: id.clone(),
            net: spec.net.clone(),
            at,
            diameter_mm: round4(via_diam),
            drill_mm: round4(via_drill),
            layers: (l0.clone(), l1.clone()),
            provenance: spec.provenance.clone(),
            locked: spec.locked,
        });
        created_ids.push(id);
    }

    let diagnostics = check_manual_copper_clearance(board, &new_tracks, &new_vias);
    if !diagnostics.is_empty() && !force {
        return Ok(ManualRouteOutcome {
            committed: false,
            created_ids: Vec::new(),
            diagnostics,
        });
    }

    board.tracks.extend(new_tracks);
    board.vias.extend(new_vias);
    Ok(ManualRouteOutcome {
        committed: true,
        created_ids,
        diagnostics,
    })
}

/// Add coupled octilinear differential-pair tracks offset perpendicular to `spec.centerline`
/// by `±(width + gap) * 0.5` with exact miter intersections at bends.
pub fn add_manual_diffpair(
    board: &mut BoardState,
    spec: &DiffPairManualSpec,
) -> Result<Vec<String>, RouteError> {
    let outcome = add_manual_diffpair_checked(board, spec, true)?;
    Ok(outcome.created_ids)
}

/// Add coupled differential-pair tracks with immediate clearance checking against outline,
/// keepouts, pads, and existing copper. Rejects without mutating `board` unless `force` is true.
pub fn add_manual_diffpair_checked(
    board: &mut BoardState,
    spec: &DiffPairManualSpec,
    force: bool,
) -> Result<ManualRouteOutcome, RouteError> {
    if spec.pos_net == spec.neg_net {
        return Err(RouteError::InvalidArgument(
            "Differential pair positive and negative nets must be distinct".into(),
        ));
    }
    let Some(pos_def) = board.find_net(&spec.pos_net).cloned() else {
        return Err(RouteError::net_not_found(&spec.pos_net));
    };
    let Some(neg_def) = board.find_net(&spec.neg_net).cloned() else {
        return Err(RouteError::net_not_found(&spec.neg_net));
    };
    if board.stackup.layer_index(&spec.layer).is_none() {
        return Err(RouteError::invalid_layer(
            &spec.layer,
            &board.stackup.copper_layers,
        ));
    }

    let dp_rule = board.rules.diffpairs.iter().find(|dp| {
        (dp.pos_net == spec.pos_net && dp.neg_net == spec.neg_net)
            || (dp.pos_net == spec.neg_net && dp.neg_net == spec.pos_net)
    });
    let nc = board.rules.netclass_for(pos_def.netclass.as_deref());

    let default_w = dp_rule
        .map(|d| d.width_mm)
        .or(nc.diff_pair_width_mm)
        .unwrap_or_else(|| board.rules.effective_width(&pos_def));
    let default_gap = dp_rule
        .map(|d| d.gap_mm)
        .or(nc.diff_pair_gap_mm)
        .unwrap_or_else(|| {
            board
                .rules
                .effective_clearance(&pos_def)
                .max(board.rules.effective_clearance(&neg_def))
        });

    let width_mm = round4(
        spec.width_mm
            .unwrap_or(default_w)
            .max(board.rules.min_track_width_mm),
    );
    let gap_mm = round4(
        spec.gap_mm
            .unwrap_or(default_gap)
            .max(board.rules.min_clearance_mm),
    );

    let center_pts = octilinearize_polyline(&spec.centerline);
    if center_pts.len() < 2 {
        return Ok(ManualRouteOutcome {
            committed: true,
            created_ids: Vec::new(),
            diagnostics: Vec::new(),
        });
    }

    let half_pitch = (width_mm + gap_mm) * 0.5;
    let pos_pts = offset_octilinear_polyline(&center_pts, half_pitch)?;
    let neg_pts = offset_octilinear_polyline(&center_pts, -half_pitch)?;

    let mut used_ids: BTreeSet<String> = board
        .tracks
        .iter()
        .map(|t| t.id.clone())
        .chain(board.vias.iter().map(|v| v.id.clone()))
        .collect();
    let mut created_ids = Vec::new();
    let mut new_tracks = Vec::new();

    for (net_name, pts) in [(&spec.pos_net, &pos_pts), (&spec.neg_net, &neg_pts)] {
        for w in pts.windows(2) {
            let a = w[0].round4();
            let b = w[1].round4();
            if a.dist(b) <= 1e-6 {
                continue;
            }
            let id = unique_deterministic_uuid(
                &mut used_ids,
                &[
                    "diffpair",
                    net_name,
                    &spec.layer,
                    &format!("{:.4},{:.4}->{:.4},{:.4}", a.u, a.v, b.u, b.v),
                ],
            );
            new_tracks.push(TrackSegment {
                id: id.clone(),
                net: net_name.clone(),
                layer: spec.layer.clone(),
                width_mm,
                start: a,
                end: b,
                provenance: spec.provenance.clone(),
                locked: spec.locked,
            });
            created_ids.push(id);
        }
    }

    let diagnostics = check_manual_copper_clearance(board, &new_tracks, &[]);
    if !diagnostics.is_empty() && !force {
        return Ok(ManualRouteOutcome {
            committed: false,
            created_ids: Vec::new(),
            diagnostics,
        });
    }

    board.tracks.extend(new_tracks);
    Ok(ManualRouteOutcome {
        committed: true,
        created_ids,
        diagnostics,
    })
}

/// Immediately check proposed manual tracks and vias for board-edge, keepout, pad, track, and
/// via clearance violations against existing board geometry.
pub fn check_manual_copper_clearance(
    board: &BoardState,
    new_tracks: &[TrackSegment],
    new_vias: &[Via],
) -> Vec<Diagnostic> {
    let outline = CachedOutline::from_board_outline(&board.outline);
    let all_pads = board.world_pads();
    let net_clr_map = build_net_clearance_map(board);
    let tol = 1e-4;
    let mut diags = Vec::new();

    for seg in new_tracks {
        let half_w = seg.width_mm * 0.5;
        let mid = seg.start.lerp(seg.end, 0.5).round4();
        let net_clr = net_clr_map
            .get(&seg.net)
            .copied()
            .unwrap_or(board.rules.min_clearance_mm);

        if !outline.segment_inside(seg.start, seg.end, half_w, board.rules.edge_clearance_mm) {
            diags.push(
                Diagnostic::error(
                    codes::OUT_OF_OUTLINE,
                    format!(
                        "Manual track '{}' on {} violates board edge/cutout clearance ({:.3} mm)",
                        seg.net, seg.layer, board.rules.edge_clearance_mm
                    ),
                )
                .with_location(mid)
                .with_layer(&seg.layer)
                .with_nets([&seg.net]),
            );
        }
        for kz in &board.keepouts {
            if keepout_forbids_track(kz, &seg.layer)
                && segment_hits_keepout(seg.start, seg.end, half_w, &kz.polygon)
            {
                diags.push(
                    Diagnostic::error(
                        codes::KEEPOUT_VIOLATION,
                        format!(
                            "Manual track '{}' on {} enters track keepout '{}'",
                            seg.net, seg.layer, kz.name
                        ),
                    )
                    .with_location(mid)
                    .with_layer(&seg.layer)
                    .with_nets([&seg.net]),
                );
            }
        }
        for pad in &all_pads {
            if pad.net.as_deref() == Some(seg.net.as_str()) {
                continue;
            }
            let other_clr = pad
                .net
                .as_deref()
                .and_then(|n| net_clr_map.get(n).copied())
                .unwrap_or(board.rules.min_clearance_mm);
            let req_clr = net_clr.max(other_clr);
            if pad.copper_layers.iter().any(|l| l == &seg.layer) {
                let d = dist_segment_to_pad(seg.start, seg.end, pad);
                let actual = d - half_w;
                if actual < req_clr - tol {
                    diags.push(
                        Diagnostic::error(
                            codes::KICAD_DRC_VIOLATION,
                            format!(
                                "Manual track '{}' on {} violates clearance to pad {}.{} [{}] (actual {:.3} mm < required {:.3} mm)",
                                seg.net,
                                seg.layer,
                                pad.component_path,
                                pad.pad_number,
                                pad.net.as_deref().unwrap_or("unconnected"),
                                actual.max(0.0),
                                req_clr
                            ),
                        )
                        .with_location(pad.center.round4())
                        .with_layer(&seg.layer)
                        .with_instances([&pad.component_path])
                        .with_nets([&seg.net]),
                    );
                }
            } else if let Some(drill) = pad.drill_mm {
                let actual = point_to_segment_distance(pad.center, seg.start, seg.end)
                    - half_w
                    - drill * 0.5;
                if actual < req_clr - tol {
                    diags.push(
                        Diagnostic::error(
                            codes::KICAD_DRC_VIOLATION,
                            format!(
                                "Manual track '{}' on {} violates drill clearance to {}.{} (actual {:.3} mm < required {:.3} mm)",
                                seg.net,
                                seg.layer,
                                pad.component_path,
                                pad.pad_number,
                                actual.max(0.0),
                                req_clr
                            ),
                        )
                        .with_location(pad.center.round4())
                        .with_layer(&seg.layer)
                        .with_instances([&pad.component_path])
                        .with_nets([&seg.net]),
                    );
                }
            }
        }
        for other in &board.tracks {
            if other.net == seg.net || other.layer != seg.layer {
                continue;
            }
            let other_clr = net_clr_map
                .get(&other.net)
                .copied()
                .unwrap_or(board.rules.min_clearance_mm);
            let req_clr = net_clr.max(other_clr);
            let actual =
                segment_to_segment_distance(seg.start, seg.end, other.start, other.end)
                    - half_w
                    - other.width_mm * 0.5;
            if actual < req_clr - tol {
                diags.push(
                    Diagnostic::error(
                        codes::KICAD_DRC_VIOLATION,
                        format!(
                            "Manual track '{}' on {} violates clearance to track '{}' (actual {:.3} mm < required {:.3} mm)",
                            seg.net,
                            seg.layer,
                            other.net,
                            actual.max(0.0),
                            req_clr
                        ),
                    )
                    .with_location(mid)
                    .with_layer(&seg.layer)
                    .with_nets([seg.net.clone(), other.net.clone()]),
                );
            }
        }
        for via in &board.vias {
            if via.net == seg.net || !board.via_spans_layer(via, &seg.layer) {
                continue;
            }
            let other_clr = net_clr_map
                .get(&via.net)
                .copied()
                .unwrap_or(board.rules.min_clearance_mm);
            let req_clr = net_clr.max(other_clr);
            let actual = point_to_segment_distance(via.at, seg.start, seg.end)
                - half_w
                - via.diameter_mm * 0.5;
            if actual < req_clr - tol {
                diags.push(
                    Diagnostic::error(
                        codes::KICAD_DRC_VIOLATION,
                        format!(
                            "Manual track '{}' on {} violates clearance to via '{}' (actual {:.3} mm < required {:.3} mm)",
                            seg.net,
                            seg.layer,
                            via.net,
                            actual.max(0.0),
                            req_clr
                        ),
                    )
                    .with_location(via.at.round4())
                    .with_layer(&seg.layer)
                    .with_nets([seg.net.clone(), via.net.clone()]),
                );
            }
        }
    }

    for via in new_vias {
        let via_r = via.diameter_mm * 0.5;
        let drill_r = via.drill_mm * 0.5;
        let net_clr = net_clr_map
            .get(&via.net)
            .copied()
            .unwrap_or(board.rules.min_clearance_mm);

        if !outline.circle_inside(via.at, via_r, board.rules.edge_clearance_mm) {
            diags.push(
                Diagnostic::error(
                    codes::OUT_OF_OUTLINE,
                    format!(
                        "Manual via '{}' violates board edge/cutout clearance ({:.3} mm)",
                        via.net, board.rules.edge_clearance_mm
                    ),
                )
                .with_location(via.at.round4())
                .with_nets([&via.net]),
            );
        }
        for kz in &board.keepouts {
            if keepout_forbids_via(kz, &board.stackup.copper_layers)
                && circle_hits_keepout(via.at, via_r, &kz.polygon)
            {
                diags.push(
                    Diagnostic::error(
                        codes::KEEPOUT_VIOLATION,
                        format!("Manual via '{}' enters via keepout '{}'", via.net, kz.name),
                    )
                    .with_location(via.at.round4())
                    .with_nets([&via.net]),
                );
            }
        }
        for pad in &all_pads {
            if pad.net.as_deref() == Some(via.net.as_str()) {
                continue;
            }
            let other_clr = pad
                .net
                .as_deref()
                .and_then(|n| net_clr_map.get(n).copied())
                .unwrap_or(board.rules.min_clearance_mm);
            let req_clr = net_clr.max(other_clr);
            let cu_actual = dist_point_to_pad(via.at, pad) - via_r;
            let hole_viol = pad.drill_mm.is_some_and(|dr| {
                via.at.dist(pad.center) - drill_r - dr * 0.5 < board.rules.min_hole_to_hole_mm - tol
            });
            if cu_actual < req_clr - tol || hole_viol {
                diags.push(
                    Diagnostic::error(
                        codes::KICAD_DRC_VIOLATION,
                        format!(
                            "Manual via '{}' violates clearance to pad {}.{} [{}] (actual {:.3} mm < required {:.3} mm)",
                            via.net,
                            pad.component_path,
                            pad.pad_number,
                            pad.net.as_deref().unwrap_or("unconnected"),
                            cu_actual.max(0.0),
                            req_clr
                        ),
                    )
                    .with_location(via.at.round4())
                    .with_instances([&pad.component_path])
                    .with_nets([&via.net]),
                );
            }
        }
        for other in &board.tracks {
            if other.net == via.net || !board.via_spans_layer(via, &other.layer) {
                continue;
            }
            let other_clr = net_clr_map
                .get(&other.net)
                .copied()
                .unwrap_or(board.rules.min_clearance_mm);
            let req_clr = net_clr.max(other_clr);
            let actual = point_to_segment_distance(via.at, other.start, other.end)
                - via_r
                - other.width_mm * 0.5;
            if actual < req_clr - tol {
                diags.push(
                    Diagnostic::error(
                        codes::KICAD_DRC_VIOLATION,
                        format!(
                            "Manual via '{}' violates clearance to track '{}' on {} (actual {:.3} mm < required {:.3} mm)",
                            via.net,
                            other.net,
                            other.layer,
                            actual.max(0.0),
                            req_clr
                        ),
                    )
                    .with_location(via.at.round4())
                    .with_layer(&other.layer)
                    .with_nets([via.net.clone(), other.net.clone()]),
                );
            }
        }
        for other in &board.vias {
            if other.net == via.net {
                continue;
            }
            let other_clr = net_clr_map
                .get(&other.net)
                .copied()
                .unwrap_or(board.rules.min_clearance_mm);
            let req_clr = net_clr.max(other_clr);
            let d = via.at.dist(other.at);
            let cu_actual = d - via_r - other.diameter_mm * 0.5;
            let hole_actual = d - drill_r - other.drill_mm * 0.5;
            if cu_actual < req_clr - tol || hole_actual < board.rules.min_hole_to_hole_mm - tol {
                diags.push(
                    Diagnostic::error(
                        codes::KICAD_DRC_VIOLATION,
                        format!(
                            "Manual via '{}' violates clearance to via '{}' (copper gap {:.3} mm, hole gap {:.3} mm)",
                            via.net,
                            other.net,
                            cu_actual.max(0.0),
                            hole_actual.max(0.0)
                        ),
                    )
                    .with_location(via.at.round4())
                    .with_nets([via.net.clone(), other.net.clone()]),
                );
            }
        }
    }

    diags
}

/// Compute exact mitered parallel offset of a strictly octilinear polyline.
pub(crate) fn offset_octilinear_polyline(
    center_pts: &[Point2D],
    signed_offset: f64,
) -> Result<Vec<Point2D>, RouteError> {
    let m = center_pts.len() - 1;
    let mut tangents: Vec<(f64, f64)> = Vec::with_capacity(m);
    let mut normals: Vec<(f64, f64)> = Vec::with_capacity(m);

    for i in 0..m {
        let du = center_pts[i + 1].u - center_pts[i].u;
        let dv = center_pts[i + 1].v - center_pts[i].v;
        let len = du.hypot(dv);
        let tu = du / len;
        let tv = dv / len;
        tangents.push((tu, tv));
        normals.push((-tv, tu));
    }

    let mut out = Vec::with_capacity(center_pts.len());
    out.push(Point2D::new(
        center_pts[0].u + signed_offset * normals[0].0,
        center_pts[0].v + signed_offset * normals[0].1,
    ));

    for i in 1..m {
        let n0 = normals[i - 1];
        let n1 = normals[i];
        let denom = 1.0 + n0.0 * n1.0 + n0.1 * n1.1;
        if denom <= 1e-4 {
            return Err(RouteError::InvalidArgument(
                "Differential pair centerline contains a 180-degree reversal".into(),
            ));
        }
        let scale = signed_offset / denom;
        let mu = scale * (n0.0 + n1.0);
        let mv = scale * (n0.1 + n1.1);
        out.push(Point2D::new(center_pts[i].u + mu, center_pts[i].v + mv));
    }

    let last_n = normals[m - 1];
    out.push(Point2D::new(
        center_pts[m].u + signed_offset * last_n.0,
        center_pts[m].v + signed_offset * last_n.1,
    ));

    // Verify no segment folded backwards due to a centerline step shorter than the miter offset.
    for i in 0..m {
        let du = out[i + 1].u - out[i].u;
        let dv = out[i + 1].v - out[i].v;
        if du * tangents[i].0 + dv * tangents[i].1 <= 1e-5 {
            return Err(RouteError::InvalidArgument(format!(
                "Differential pair centerline segment {i} is too short for miter offset {:.3} mm",
                signed_offset.abs()
            )));
        }
    }

    Ok(out)
}

/// Remove tracks and vias matching `net_patterns`, optional `provenance_prefix`, optional `region`,
/// and `include_locked`, returning `(tracks_removed, vias_removed)`.
pub fn clear_routes(
    board: &mut BoardState,
    net_patterns: &[String],
    provenance_prefix: Option<&str>,
    region: Option<Rect2D>,
    include_locked: bool,
) -> (usize, usize) {
    let match_all_nets =
        net_patterns.is_empty() || net_patterns.iter().any(|p| p.trim() == "*");
    let selected_nets: BTreeSet<String> = if match_all_nets {
        BTreeSet::new()
    } else {
        let mut s: BTreeSet<String> = board.select_nets(net_patterns).into_iter().collect();
        for pat in net_patterns {
            let trimmed = pat.trim();
            if !trimmed.is_empty() && !trimmed.contains('*') && !trimmed.contains("..") {
                s.insert(trimmed.to_string());
            }
        }
        s
    };

    let prefix = provenance_prefix.map(str::trim).filter(|p| !p.is_empty());

    let tracks_before = board.tracks.len();
    board.tracks.retain(|seg| {
        if !include_locked && seg.locked {
            return true;
        }
        if !match_all_nets && !selected_nets.contains(&seg.net) {
            return true;
        }
        if let Some(pfx) = prefix {
            if !seg.provenance.tag_string().starts_with(pfx) {
                return true;
            }
        }
        if let Some(rect) = region {
            if !rect.intersects_segment(seg.start, seg.end) {
                return true;
            }
        }
        false
    });
    let tracks_removed = tracks_before - board.tracks.len();

    let vias_before = board.vias.len();
    board.vias.retain(|via| {
        if !include_locked && via.locked {
            return true;
        }
        if !match_all_nets && !selected_nets.contains(&via.net) {
            return true;
        }
        if let Some(pfx) = prefix {
            if !via.provenance.tag_string().starts_with(pfx) {
                return true;
            }
        }
        if let Some(rect) = region {
            if !rect.contains(via.at) {
                return true;
            }
        }
        false
    });
    let vias_removed = vias_before - board.vias.len();

    (tracks_removed, vias_removed)
}

/// Lock or unlock tracks and vias matching `net_patterns`, optional `provenance_prefix`, and
/// optional `region`, returning `(tracks_updated, vias_updated)`.
pub fn set_routes_locked(
    board: &mut BoardState,
    net_patterns: &[String],
    provenance_prefix: Option<&str>,
    region: Option<Rect2D>,
    locked: bool,
) -> (usize, usize) {
    let match_all_nets =
        net_patterns.is_empty() || net_patterns.iter().any(|p| p.trim() == "*");
    let selected_nets: BTreeSet<String> = if match_all_nets {
        BTreeSet::new()
    } else {
        let mut s: BTreeSet<String> = board.select_nets(net_patterns).into_iter().collect();
        for pat in net_patterns {
            let trimmed = pat.trim();
            if !trimmed.is_empty() && !trimmed.contains('*') && !trimmed.contains("..") {
                s.insert(trimmed.to_string());
            }
        }
        s
    };

    let prefix = provenance_prefix.map(str::trim).filter(|p| !p.is_empty());

    let mut tracks_updated = 0usize;
    for seg in &mut board.tracks {
        if !match_all_nets && !selected_nets.contains(&seg.net) {
            continue;
        }
        if let Some(pfx) = prefix {
            if !seg.provenance.tag_string().starts_with(pfx) {
                continue;
            }
        }
        if let Some(rect) = region {
            if !rect.intersects_segment(seg.start, seg.end) {
                continue;
            }
        }
        if seg.locked != locked {
            seg.locked = locked;
            tracks_updated += 1;
        }
    }

    let mut vias_updated = 0usize;
    for via in &mut board.vias {
        if !match_all_nets && !selected_nets.contains(&via.net) {
            continue;
        }
        if let Some(pfx) = prefix {
            if !via.provenance.tag_string().starts_with(pfx) {
                continue;
            }
        }
        if let Some(rect) = region {
            if !rect.contains(via.at) {
                continue;
            }
        }
        if via.locked != locked {
            via.locked = locked;
            vias_updated += 1;
        }
    }

    (tracks_updated, vias_updated)
}

fn unique_deterministic_uuid(used: &mut BTreeSet<String>, base_parts: &[&str]) -> String {
    let candidate = deterministic_uuid(base_parts);
    if used.insert(candidate.clone()) {
        return candidate;
    }
    let mut salt = 1usize;
    loop {
        let salt_s = salt.to_string();
        let mut extended = Vec::with_capacity(base_parts.len() + 1);
        extended.extend_from_slice(base_parts);
        extended.push(&salt_s);
        let next = deterministic_uuid(&extended);
        if used.insert(next.clone()) {
            return next;
        }
        salt += 1;
    }
}
