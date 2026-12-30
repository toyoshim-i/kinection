use crate::geom_util::{
    build_net_clearance_map, circle_hits_keepout, dist_point_to_pad, dist_segment_to_pad,
    is_track_segment_clean, keepout_forbids_via, octilinearize_polyline, CachedOutline,
};
use crate::RouteError;
use kinection_model::geom::{point_to_segment_distance, segment_to_segment_distance};
use kinection_model::{
    codes, deterministic_uuid, round4, BoardState, Diagnostic, NetRole, PadKind, Point2D,
    Provenance, TrackSegment, Via, WorldPad,
};
use serde::{Deserialize, Serialize};
use std::collections::BTreeSet;
use std::f64::consts::FRAC_1_SQRT_2;

/// Configuration for automatic SMD pour/plane pad escape stub and via generation.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FanoutConfig {
    pub net_patterns: Vec<String>,
    /// Optional component path/refdes glob patterns (empty = all placed non-DNP components).
    #[serde(default)]
    pub component_patterns: Vec<String>,
    pub stub_width_mm: f64,
    pub via_diameter_mm: Option<f64>,
    pub via_drill_mm: Option<f64>,
    pub via_pitch_mm: f64,
    pub prefer_under_body: bool,
    /// Fan out fine-pitch SMD rows (signals and power/pour) into staggered outward via rows.
    #[serde(default)]
    pub stagger: bool,
}

impl Default for FanoutConfig {
    fn default() -> Self {
        Self {
            net_patterns: Vec::new(),
            component_patterns: Vec::new(),
            stub_width_mm: 0.30,
            via_diameter_mm: None,
            via_drill_mm: None,
            via_pitch_mm: 0.85,
            prefer_under_body: true,
            stagger: false,
        }
    }
}

/// Summary of generated fanout stubs, vias, and any unescaped pads.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FanoutReport {
    pub nets: Vec<String>,
    pub stubs_created: usize,
    pub vias_created: usize,
    pub unescaped_pads: Vec<(String, String)>,
    pub diagnostics: Vec<Diagnostic>,
}

/// Generate escape stubs and through-hole vias for SMD pads on target pour/plane nets.
pub fn generate_fanout(
    board: &mut BoardState,
    cfg: &FanoutConfig,
) -> Result<FanoutReport, RouteError> {
    let selected_comp_paths: Option<BTreeSet<String>> = if cfg.component_patterns.is_empty() {
        None
    } else {
        let matched = board.select_components(&cfg.component_patterns);
        if matched.is_empty() {
            return Err(RouteError::InvalidArgument(format!(
                "No components matched pattern(s): {}",
                cfg.component_patterns.join(",")
            )));
        }
        Some(matched.into_iter().collect())
    };

    if cfg.stagger {
        return generate_staggered_fanout(board, cfg, selected_comp_paths.as_ref());
    }

    let target_nets: Vec<String> = if cfg.net_patterns.is_empty() {
        board
            .nets
            .iter()
            .filter(|n| n.role == NetRole::Pour)
            .map(|n| n.name.clone())
            .collect()
    } else {
        let selected = board.select_nets(&cfg.net_patterns);
        if selected.is_empty() {
            return Err(RouteError::net_not_found(cfg.net_patterns.join(",")));
        }
        selected
    };

    let target_set: BTreeSet<String> = target_nets.iter().cloned().collect();

    // Replace existing unlocked Fanout copper on target nets when running board-wide.
    if selected_comp_paths.is_none() {
        board.tracks.retain(|t| {
            !(target_set.contains(&t.net) && !t.locked && t.provenance == Provenance::Fanout)
        });
        board.vias.retain(|v| {
            !(target_set.contains(&v.net) && !v.locked && v.provenance == Provenance::Fanout)
        });
    }

    if target_nets.is_empty() {
        return Ok(FanoutReport {
            nets: Vec::new(),
            stubs_created: 0,
            vias_created: 0,
            unescaped_pads: Vec::new(),
            diagnostics: Vec::new(),
        });
    }

    let first_layer = board
        .stackup
        .copper_layers
        .first()
        .cloned()
        .unwrap_or_else(|| "F.Cu".into());
    let last_layer = board
        .stackup
        .copper_layers
        .last()
        .cloned()
        .unwrap_or_else(|| "B.Cu".into());
    let total_copper_layers = board.stackup.copper_layers.len();

    let outline = CachedOutline::from_board_outline(&board.outline);
    let all_pads = board.world_pads();
    let net_clr_map = build_net_clearance_map(board);

    let mut comp_indices: Vec<usize> = (0..board.components.len())
        .filter(|&i| {
            !board.components[i].dnp
                && board.components[i].placement.is_some()
                && selected_comp_paths
                    .as_ref()
                    .is_none_or(|set| set.contains(&board.components[i].path))
        })
        .collect();
    comp_indices.sort_by(|&a, &b| board.components[a].path.cmp(&board.components[b].path));

    let mut stubs_created = 0usize;
    let mut vias_created = 0usize;
    let mut unescaped_pads: Vec<(String, String)> = Vec::new();
    let mut diagnostics: Vec<Diagnostic> = Vec::new();

    for comp_idx in comp_indices {
        let comp = board.components[comp_idx].clone();
        let comp_pads = board.component_world_pads(&comp);
        if comp_pads.is_empty() {
            continue;
        }
        let total_comp_pads = comp_pads.len();
        let body_center =
            compute_component_body_center(&comp_pads, comp.placement.unwrap().position());

        for net_name in &target_nets {
            let Some(net_def) = board.find_net(net_name).cloned() else {
                continue;
            };
            let (def_via_d, def_via_drill) = board.rules.effective_via(&net_def);
            let via_diam = cfg
                .via_diameter_mm
                .unwrap_or(def_via_d)
                .max(board.rules.min_via_diameter_mm);
            let via_drill = cfg
                .via_drill_mm
                .unwrap_or(def_via_drill)
                .max(board.rules.min_via_drill_mm);
            let via_r = via_diam * 0.5;
            let stub_w = cfg.stub_width_mm.max(board.rules.min_track_width_mm);
            let net_clr = board.rules.effective_clearance(&net_def);

            let same_net_pads: Vec<WorldPad> = comp_pads
                .iter()
                .filter(|p| p.net.as_deref() == Some(net_name.as_str()))
                .cloned()
                .collect();
            if same_net_pads.is_empty() {
                continue;
            }

            // Cluster adjacent same-net pads (`dist < 1.4 mm`) on this component that are not
            // separated by an intervening other-net pad.
            let clusters = cluster_component_pads(
                board,
                &outline,
                &all_pads,
                &net_clr_map,
                net_name,
                net_clr,
                stub_w,
                &same_net_pads,
            );

            for cluster in clusters {
                // Skip clusters that already include a through-hole / `*.Cu` pad, touch an existing
                // thermal via, or are already electrically routed via tracks to a same-net via (#28).
                let has_thru_or_via = cluster.iter().any(|p| {
                    p.kind == PadKind::ThruHole
                        || p.copper_layers.len() >= total_copper_layers
                        || board.vias.iter().any(|v| {
                            v.net == *net_name
                                && p.copper_layers.iter().any(|l| board.via_spans_layer(v, l))
                                && p.center.dist(v.at)
                                    <= p.size_w.max(p.size_h) * 0.5 + via_r + 0.05
                        })
                }) || cluster_reaches_existing_via(board, net_name, &cluster);
                if has_thru_or_via {
                    continue;
                }

                // Only SMD pads with at least one copper layer can be escaped.
                let smd_pads: Vec<&WorldPad> = cluster
                    .iter()
                    .filter(|p| !p.copper_layers.is_empty())
                    .collect();
                if smd_pads.is_empty() {
                    continue;
                }

                let use_inward = cfg.prefer_under_body && total_comp_pads >= 8;
                let mut found: Option<(usize, Point2D, String)> = None;

                'pad_search: for (pi, anchor_pad) in smd_pads.iter().enumerate() {
                    let stub_layer = anchor_pad.copper_layers[0].clone();
                    let start = anchor_pad.center.round4();
                    let to_center = Point2D::new(body_center.u - start.u, body_center.v - start.v);
                    let pref_vec = if to_center.u.hypot(to_center.v) > 1e-4 {
                        if use_inward {
                            to_center
                        } else {
                            Point2D::new(-to_center.u, -to_center.v)
                        }
                    } else {
                        Point2D::new(1.0, 0.0)
                    };

                    let (preferred_dirs, fallback_dirs) = ordered_octilinear_tiers(pref_vec);
                    for tier in [&preferred_dirs, &fallback_dirs] {
                        if tier.is_empty() {
                            continue;
                        }
                        for step_idx in 5..=35 {
                            let radius = (step_idx as f64) * 0.10;
                            for &(ux, uy) in tier {
                                let via_pt = octilinear_endpoint(start, ux, uy, radius);
                                if is_fanout_candidate_valid(
                                    board,
                                    &outline,
                                    &all_pads,
                                    &net_clr_map,
                                    net_name,
                                    net_clr,
                                    &stub_layer,
                                    start,
                                    via_pt,
                                    stub_w,
                                    via_diam,
                                    via_drill,
                                    cfg.via_pitch_mm,
                                ) {
                                    found = Some((pi, via_pt, stub_layer));
                                    break 'pad_search;
                                }
                            }
                        }
                    }
                }

                if let Some((anchor_idx, via_pt, stub_layer)) = found {
                    let anchor_pad = smd_pads[anchor_idx];
                    let start = anchor_pad.center.round4();

                    let stub_id = deterministic_uuid(&[
                        "fanout",
                        "stub",
                        net_name,
                        &anchor_pad.component_path,
                        &anchor_pad.pad_number,
                    ]);
                    board.tracks.push(TrackSegment {
                        id: stub_id,
                        net: net_name.clone(),
                        layer: stub_layer.clone(),
                        width_mm: round4(stub_w),
                        start,
                        end: via_pt,
                        provenance: Provenance::Fanout,
                        locked: false,
                    });
                    stubs_created += 1;

                    let via_id = deterministic_uuid(&[
                        "fanout",
                        "via",
                        net_name,
                        &anchor_pad.component_path,
                        &anchor_pad.pad_number,
                    ]);
                    board.vias.push(Via {
                        id: via_id,
                        net: net_name.clone(),
                        at: via_pt,
                        diameter_mm: round4(via_diam),
                        drill_mm: round4(via_drill),
                        layers: (first_layer.clone(), last_layer.clone()),
                        provenance: Provenance::Fanout,
                        locked: false,
                    });
                    vias_created += 1;

                    // Connect any other pads in the same adjacent cluster to the anchor pad
                    // using octilinear strap segments so every pad in the cluster reaches the via.
                    for (oi, other_pad) in smd_pads.iter().enumerate() {
                        if oi == anchor_idx || !other_pad.copper_layers.contains(&stub_layer) {
                            continue;
                        }
                        let pts = octilinearize_polyline(&[other_pad.center, start]);
                        let all_ok = pts.windows(2).all(|w| {
                            is_track_segment_clean(
                                board,
                                &outline,
                                &all_pads,
                                &net_clr_map,
                                net_name,
                                net_clr,
                                &stub_layer,
                                w[0],
                                w[1],
                                stub_w,
                            )
                        });
                        if all_ok {
                            for (si, w) in pts.windows(2).enumerate() {
                                let strap_id = deterministic_uuid(&[
                                    "fanout",
                                    "strap",
                                    net_name,
                                    &other_pad.component_path,
                                    &other_pad.pad_number,
                                    &si.to_string(),
                                ]);
                                board.tracks.push(TrackSegment {
                                    id: strap_id,
                                    net: net_name.clone(),
                                    layer: stub_layer.clone(),
                                    width_mm: round4(stub_w),
                                    start: w[0],
                                    end: w[1],
                                    provenance: Provenance::Fanout,
                                    locked: false,
                                });
                                stubs_created += 1;
                            }
                        }
                    }
                } else {
                    for p in smd_pads {
                        unescaped_pads.push((p.component_path.clone(), p.pad_number.clone()));
                        diagnostics.push(
                            Diagnostic::warning(
                                codes::ROUTE_INFEASIBLE,
                                format!(
                                    "Could not place clearance-clean fanout via for pad {}.{} on net '{}'",
                                    p.component_path, p.pad_number, net_name
                                ),
                            )
                            .with_location(p.center)
                            .with_instances([p.component_path.clone()])
                            .with_nets([net_name.clone()]),
                        );
                    }
                }
            }
        }
    }

    Ok(FanoutReport {
        nets: target_nets,
        stubs_created,
        vias_created,
        unescaped_pads,
        diagnostics,
    })
}

/// Staggered signal/power/pour fanout along fine-pitch SMD rows (e.g. 0.40 mm QFN/QFP).
/// Pads along each edge are ordered monotonically and escape straight outward into staggered
/// via rows (`row 0`, `row 1`, `row 2`, ...) so adjacent pins keep clean clearance.
fn generate_staggered_fanout(
    board: &mut BoardState,
    cfg: &FanoutConfig,
    selected_comp_paths: Option<&BTreeSet<String>>,
) -> Result<FanoutReport, RouteError> {
    let explicit_nets: Option<BTreeSet<String>> = if cfg.net_patterns.is_empty() {
        None
    } else {
        let selected = board.select_nets(&cfg.net_patterns);
        if selected.is_empty() {
            return Err(RouteError::net_not_found(cfg.net_patterns.join(",")));
        }
        Some(selected.into_iter().collect())
    };

    let first_layer = board
        .stackup
        .copper_layers
        .first()
        .cloned()
        .unwrap_or_else(|| "F.Cu".into());
    let last_layer = board
        .stackup
        .copper_layers
        .last()
        .cloned()
        .unwrap_or_else(|| "B.Cu".into());
    let total_copper_layers = board.stackup.copper_layers.len();

    let outline = CachedOutline::from_board_outline(&board.outline);
    let all_pads = board.world_pads();
    let net_clr_map = build_net_clearance_map(board);

    let mut comp_indices: Vec<usize> = (0..board.components.len())
        .filter(|&i| {
            !board.components[i].dnp
                && board.components[i].placement.is_some()
                && selected_comp_paths.is_none_or(|set| set.contains(&board.components[i].path))
        })
        .collect();
    comp_indices.sort_by(|&a, &b| board.components[a].path.cmp(&board.components[b].path));

    let mut touched_nets: BTreeSet<String> = BTreeSet::new();
    let mut stubs_created = 0usize;
    let mut vias_created = 0usize;
    let mut unescaped_pads: Vec<(String, String)> = Vec::new();
    let mut diagnostics: Vec<Diagnostic> = Vec::new();

    for comp_idx in comp_indices {
        let comp = board.components[comp_idx].clone();
        let comp_pads = board.component_world_pads(&comp);
        if comp_pads.is_empty() {
            continue;
        }
        let body_center =
            compute_component_body_center(&comp_pads, comp.placement.unwrap().position());

        // Partition SMD pads into edge rows keyed by `(layer, quantized outward axis)`.
        let mut rows: std::collections::BTreeMap<(String, i32, i32), Vec<(f64, WorldPad)>> =
            std::collections::BTreeMap::new();
        for pad in &comp_pads {
            if pad.kind != PadKind::Smd
                || pad.copper_layers.is_empty()
                || pad.copper_layers.len() >= total_copper_layers
            {
                continue;
            }
            let Some(net_name) = pad.net.as_deref() else {
                continue;
            };
            if explicit_nets
                .as_ref()
                .is_some_and(|s| !s.contains(net_name))
            {
                continue;
            }
            let rad = pad.angle_deg.to_radians();
            let (sn, cs) = rad.sin_cos();
            let mut axis = if pad.size_w >= pad.size_h {
                (cs, sn)
            } else {
                (-sn, cs)
            };
            if (pad.center.u - body_center.u) * axis.0 + (pad.center.v - body_center.v) * axis.1
                < 0.0
            {
                axis = (-axis.0, -axis.1);
            }
            let key_u = axis.0.round() as i32;
            let key_v = axis.1.round() as i32;
            let along = -axis.1 * pad.center.u + axis.0 * pad.center.v;
            rows.entry((pad.copper_layers[0].clone(), key_u, key_v))
                .or_default()
                .push((along, pad.clone()));
        }

        for ((stub_layer, key_u, key_v), mut row) in rows {
            row.sort_by(|a, b| {
                a.0.total_cmp(&b.0)
                    .then_with(|| a.1.pad_number.cmp(&b.1.pad_number))
            });
            // Alternate fine-pitch pins outward/inward (when under-body vias are allowed) so each
            // side only carries half the pins at 2x pitch, avoiding via-to-neighbor-stub collisions.
            let allow_inward = cfg.prefer_under_body && row.len() >= 4;
            let mut ordered: Vec<(usize, f64, WorldPad)> = row
                .into_iter()
                .enumerate()
                .map(|(i, (along, pad))| (i, along, pad))
                .collect();
            // Place inner-row pins before outer-row pins on each side so long stubs never cross
            // ahead of a closer via site.
            ordered.sort_by_key(|(i, _, _)| {
                let side_group = if allow_inward { i % 2 } else { 0 };
                let depth_rank = if allow_inward { (i / 2) % 2 } else { i % 3 };
                (depth_rank, side_group, *i)
            });

            for (row_idx, _, pad) in ordered {
                let Some(net_name) = pad.net.clone() else {
                    continue;
                };
                let Some(net_def) = board.find_net(&net_name).cloned() else {
                    continue;
                };
                let (def_via_d, def_via_drill) = board.rules.effective_via(&net_def);
                let via_diam = cfg
                    .via_diameter_mm
                    .unwrap_or(def_via_d)
                    .max(board.rules.min_via_diameter_mm);
                let via_drill = cfg
                    .via_drill_mm
                    .unwrap_or(def_via_drill)
                    .max(board.rules.min_via_drill_mm);
                let via_r = via_diam * 0.5;
                let net_clr = board.rules.effective_clearance(&net_def);
                let stub_w = cfg
                    .stub_width_mm
                    .min(board.rules.effective_width(&net_def))
                    .min(pad.size_w.min(pad.size_h))
                    .max(board.rules.min_track_width_mm);

                // Skip pads already anchored to a same-net via or track on this layer.
                let already_escaped = board.vias.iter().any(|v| {
                    v.net == net_name
                        && board.via_spans_layer(v, &stub_layer)
                        && v.at.dist(pad.center) <= pad.size_w.max(pad.size_h) * 0.5 + via_r + 0.05
                }) || board.tracks.iter().any(|t| {
                    t.net == net_name
                        && t.layer == stub_layer
                        && (pad.touches_point_on_layer(
                            t.start,
                            &stub_layer,
                            t.width_mm * 0.5 + 0.05,
                        ) || pad.touches_point_on_layer(
                            t.end,
                            &stub_layer,
                            t.width_mm * 0.5 + 0.05,
                        ))
                });
                if already_escaped {
                    continue;
                }

                let start = pad.center.round4();
                let rad = pad.angle_deg.to_radians();
                let (sn, cs) = rad.sin_cos();
                let (mut out_u, mut out_v, half_len) = if pad.size_w >= pad.size_h {
                    (cs, sn, pad.size_w * 0.5)
                } else {
                    (-sn, cs, pad.size_h * 0.5)
                };
                if (start.u - body_center.u) * out_u + (start.v - body_center.v) * out_v < 0.0 {
                    out_u = -out_u;
                    out_v = -out_v;
                }
                let prefer_in = allow_inward && (row_idx % 2 == 1);
                let dirs: Vec<(f64, f64)> = if prefer_in {
                    vec![(-out_u, -out_v), (out_u, out_v)]
                } else if allow_inward {
                    vec![(out_u, out_v), (-out_u, -out_v)]
                } else {
                    vec![(out_u, out_v)]
                };
                let depth_phase = if allow_inward {
                    (row_idx / 2) % 2
                } else {
                    row_idx % 3
                };
                let n_rows = if allow_inward { 2usize } else { 3usize };
                let row_pitch = (cfg.via_pitch_mm * 0.92).max(via_diam + net_clr + 0.15);

                let mut chosen: Option<Point2D> = None;
                let (lat_u, lat_v) = (-out_v, out_u);
                'dir_search: for (du, dv) in &dirs {
                    let mut dist_order: Vec<f64> = Vec::with_capacity(10);
                    for k in 0..n_rows {
                        let r_idx = (depth_phase + k) % n_rows;
                        dist_order.push(half_len + via_r + 0.30 + (r_idx as f64) * row_pitch);
                    }
                    for extra in 0..6usize {
                        dist_order
                            .push(half_len + via_r + 0.30 + ((n_rows + extra) as f64) * row_pitch);
                    }
                    for dist in dist_order {
                        let cand =
                            Point2D::new(round4(start.u + du * dist), round4(start.v + dv * dist));
                        if is_fanout_candidate_valid(
                            board,
                            &outline,
                            &all_pads,
                            &net_clr_map,
                            &net_name,
                            net_clr,
                            &stub_layer,
                            start,
                            cand,
                            stub_w,
                            via_diam,
                            via_drill,
                            cfg.via_pitch_mm,
                        ) {
                            chosen = Some(cand);
                            break 'dir_search;
                        }
                    }
                }
                // Fallback: slight octilinear jog past the pad mouth (both sides)
                if chosen.is_none() && (key_u != 0 || key_v != 0) {
                    let knee = half_len + 0.45;
                    'jog_search: for (du, dv) in &dirs {
                        for side in [-1.0_f64, 1.0_f64] {
                            for lat in [0.20, 0.40, 0.60, 0.80] {
                                let cand = Point2D::new(
                                    round4(start.u + du * (knee + lat) + lat_u * side * lat),
                                    round4(start.v + dv * (knee + lat) + lat_v * side * lat),
                                );
                                let pts = octilinearize_polyline(&[start, cand]);
                                let ok = pts.windows(2).all(|w| {
                                    is_track_segment_clean(
                                        board,
                                        &outline,
                                        &all_pads,
                                        &net_clr_map,
                                        &net_name,
                                        net_clr,
                                        &stub_layer,
                                        w[0],
                                        w[1],
                                        stub_w,
                                    )
                                }) && is_fanout_candidate_valid(
                                    board,
                                    &outline,
                                    &all_pads,
                                    &net_clr_map,
                                    &net_name,
                                    net_clr,
                                    &stub_layer,
                                    pts[pts.len().saturating_sub(2)],
                                    cand,
                                    stub_w,
                                    via_diam,
                                    via_drill,
                                    cfg.via_pitch_mm,
                                );
                                if ok {
                                    chosen = Some(cand);
                                    break 'jog_search;
                                }
                            }
                        }
                    }
                }

                if let Some(via_pt) = chosen {
                    touched_nets.insert(net_name.clone());
                    let pts = octilinearize_polyline(&[start, via_pt]);
                    for (si, w) in pts.windows(2).enumerate() {
                        if w[0].dist(w[1]) <= 1e-5 {
                            continue;
                        }
                        let stub_id = deterministic_uuid(&[
                            "fanout",
                            "stagger_stub",
                            &net_name,
                            &pad.component_path,
                            &pad.pad_number,
                            &si.to_string(),
                        ]);
                        board.tracks.push(TrackSegment {
                            id: stub_id,
                            net: net_name.clone(),
                            layer: stub_layer.clone(),
                            width_mm: round4(stub_w),
                            start: w[0],
                            end: w[1],
                            provenance: Provenance::Fanout,
                            locked: false,
                        });
                        stubs_created += 1;
                    }
                    let via_id = deterministic_uuid(&[
                        "fanout",
                        "stagger_via",
                        &net_name,
                        &pad.component_path,
                        &pad.pad_number,
                    ]);
                    board.vias.push(Via {
                        id: via_id,
                        net: net_name.clone(),
                        at: via_pt,
                        diameter_mm: round4(via_diam),
                        drill_mm: round4(via_drill),
                        layers: (first_layer.clone(), last_layer.clone()),
                        provenance: Provenance::Fanout,
                        locked: false,
                    });
                    vias_created += 1;
                } else {
                    unescaped_pads.push((pad.component_path.clone(), pad.pad_number.clone()));
                    diagnostics.push(
                        Diagnostic::warning(
                            codes::ROUTE_INFEASIBLE,
                            format!(
                                "Could not place staggered fanout via for pad {}.{} on net '{}'",
                                pad.component_path, pad.pad_number, net_name
                            ),
                        )
                        .with_location(pad.center)
                        .with_instances([pad.component_path.clone()])
                        .with_nets([net_name]),
                    );
                }
            }
        }
    }

    Ok(FanoutReport {
        nets: touched_nets.into_iter().collect(),
        stubs_created,
        vias_created,
        unescaped_pads,
        diagnostics,
    })
}

fn compute_component_body_center(pads: &[WorldPad], fallback: Point2D) -> Point2D {
    let mut u0 = f64::INFINITY;
    let mut u1 = f64::NEG_INFINITY;
    let mut v0 = f64::INFINITY;
    let mut v1 = f64::NEG_INFINITY;
    for p in pads {
        u0 = u0.min(p.center.u);
        u1 = u1.max(p.center.u);
        v0 = v0.min(p.center.v);
        v1 = v1.max(p.center.v);
    }
    if u0.is_finite() {
        Point2D::new((u0 + u1) * 0.5, (v0 + v1) * 0.5)
    } else {
        fallback
    }
}

#[allow(clippy::too_many_arguments)]
fn cluster_component_pads(
    board: &BoardState,
    outline: &CachedOutline,
    all_pads: &[WorldPad],
    net_clr_map: &std::collections::HashMap<String, f64>,
    net_name: &str,
    net_clr: f64,
    stub_w: f64,
    pads: &[WorldPad],
) -> Vec<Vec<WorldPad>> {
    let n = pads.len();
    let mut parent: Vec<usize> = (0..n).collect();
    fn find(parent: &mut [usize], mut x: usize) -> usize {
        while parent[x] != x {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        x
    }

    for i in 0..n {
        for j in (i + 1)..n {
            if pads[i].overlaps_copper(&pads[j]) {
                let ri = find(&mut parent, i);
                let rj = find(&mut parent, j);
                if ri != rj {
                    parent[rj] = ri;
                }
                continue;
            }
            if pads[i].center.dist(pads[j].center) >= 1.4 {
                continue;
            }
            // Share layers and verify no intervening other-net obstacle prevents linking them
            let shared_layer = pads[i]
                .copper_layers
                .iter()
                .find(|l| pads[j].copper_layers.contains(l));
            let Some(layer) = shared_layer else {
                continue;
            };
            let pts = octilinearize_polyline(&[pads[i].center, pads[j].center]);
            let can_strap = pts.windows(2).all(|w| {
                is_track_segment_clean(
                    board,
                    outline,
                    all_pads,
                    net_clr_map,
                    net_name,
                    net_clr,
                    layer,
                    w[0],
                    w[1],
                    stub_w,
                )
            });
            if can_strap {
                let ri = find(&mut parent, i);
                let rj = find(&mut parent, j);
                if ri != rj {
                    parent[rj] = ri;
                }
            }
        }
    }

    let mut groups: std::collections::BTreeMap<usize, Vec<WorldPad>> =
        std::collections::BTreeMap::new();
    for (i, pad) in pads.iter().enumerate() {
        let r = find(&mut parent, i);
        groups.entry(r).or_default().push(pad.clone());
    }
    let mut out: Vec<Vec<WorldPad>> = groups.into_values().collect();
    for g in &mut out {
        g.sort_by(|a, b| a.pad_number.cmp(&b.pad_number));
    }
    out.sort_by(|a, b| a[0].pad_number.cmp(&b[0].pad_number));
    out
}

/// Returns true if any pad in `cluster` is already electrically connected through existing
/// same-net tracks to at least one existing same-net via spanning multiple copper layers.
fn cluster_reaches_existing_via(board: &BoardState, net_name: &str, cluster: &[WorldPad]) -> bool {
    let net_vias: Vec<&Via> = board.vias.iter().filter(|v| v.net == net_name).collect();
    if net_vias.is_empty() {
        return false;
    }
    let net_segs: Vec<&TrackSegment> = board.tracks.iter().filter(|t| t.net == net_name).collect();
    if net_segs.is_empty() {
        return false;
    }
    let touch_tol = 0.05;
    let mut visited = vec![false; net_segs.len()];
    let mut queue: Vec<usize> = Vec::new();
    for (si, seg) in net_segs.iter().enumerate() {
        let touches_cluster = cluster.iter().any(|p| {
            p.copper_layers.contains(&seg.layer)
                && p.dist_to_segment(seg.start, seg.end) <= seg.width_mm * 0.5 + touch_tol
        });
        if touches_cluster {
            visited[si] = true;
            queue.push(si);
        }
    }
    let mut head = 0usize;
    while head < queue.len() {
        let si = queue[head];
        head += 1;
        let seg = net_segs[si];
        let hits_via = net_vias.iter().any(|v| {
            board.via_spans_layer(v, &seg.layer)
                && point_to_segment_distance(v.at, seg.start, seg.end)
                    <= v.diameter_mm * 0.5 + seg.width_mm * 0.5 + touch_tol
        });
        if hits_via {
            return true;
        }
        for (oi, other) in net_segs.iter().enumerate() {
            if visited[oi] || other.layer != seg.layer {
                continue;
            }
            let tol = (seg.width_mm + other.width_mm) * 0.5 + touch_tol;
            if segment_to_segment_distance(seg.start, seg.end, other.start, other.end) <= tol {
                visited[oi] = true;
                queue.push(oi);
            }
        }
    }
    false
}

type DirPairList = Vec<(i32, i32)>;

/// Partition the 8 octilinear directions (`0, 45, 90, 135, 180, 225, 270, 315` deg)
/// into preferred hemisphere (`dot >= -0.05`) and fallback hemisphere, sorted by alignment.
fn ordered_octilinear_tiers(pref: Point2D) -> (DirPairList, DirPairList) {
    const DIRS: [(i32, i32); 8] = [
        (1, 0),
        (1, 1),
        (0, 1),
        (-1, 1),
        (-1, 0),
        (-1, -1),
        (0, -1),
        (1, -1),
    ];
    let plen = pref.u.hypot(pref.v).max(1e-9);
    let mut scored: Vec<((i32, i32), f64)> = DIRS
        .into_iter()
        .map(|(dx, dy)| {
            let dlen = ((dx * dx + dy * dy) as f64).sqrt();
            let dot = (dx as f64 * pref.u + dy as f64 * pref.v) / (dlen * plen);
            ((dx, dy), dot)
        })
        .collect();
    scored.sort_by(|a, b| b.1.partial_cmp(&a.1).unwrap_or(std::cmp::Ordering::Equal));

    let mut preferred = Vec::new();
    let mut fallback = Vec::new();
    for (dir, dot) in scored {
        if dot >= -0.05 {
            preferred.push(dir);
        } else {
            fallback.push(dir);
        }
    }
    (preferred, fallback)
}

fn octilinear_endpoint(start: Point2D, dx: i32, dy: i32, radius: f64) -> Point2D {
    if dx != 0 && dy != 0 {
        let step = round4(radius * FRAC_1_SQRT_2);
        Point2D::new(
            round4(start.u + (dx as f64) * step),
            round4(start.v + (dy as f64) * step),
        )
    } else {
        let step = round4(radius);
        Point2D::new(
            round4(start.u + (dx as f64) * step),
            round4(start.v + (dy as f64) * step),
        )
    }
}

#[allow(clippy::too_many_arguments)]
fn is_fanout_candidate_valid(
    board: &BoardState,
    outline: &CachedOutline,
    all_pads: &[WorldPad],
    net_clr_map: &std::collections::HashMap<String, f64>,
    net_name: &str,
    net_clr: f64,
    stub_layer: &str,
    start: Point2D,
    via_pt: Point2D,
    stub_w: f64,
    via_diam: f64,
    via_drill: f64,
    via_pitch_mm: f64,
) -> bool {
    let via_r = via_diam * 0.5;
    let drill_r = via_drill * 0.5;

    // 1. Outline & edge clearance for via and stub
    if !outline.circle_inside(via_pt, via_r, board.rules.edge_clearance_mm) {
        return false;
    }
    if !is_track_segment_clean(
        board,
        outline,
        all_pads,
        net_clr_map,
        net_name,
        net_clr,
        stub_layer,
        start,
        via_pt,
        stub_w,
    ) {
        return false;
    }

    // 2. Via keepouts, footprint copper graphics (NetTies, etc.), and solder-mask openings
    for kz in &board.keepouts {
        if keepout_forbids_via(kz, &board.stackup.copper_layers, net_name)
            && circle_hits_keepout(via_pt, via_r, &kz.polygon)
        {
            return false;
        }
    }
    for gfx in board.world_footprint_copper() {
        if !gfx.allows_net(net_name) && gfx.dist_to_point(via_pt) < via_r + net_clr - 1e-5 {
            return false;
        }
    }
    for op in board.world_mask_openings() {
        if op.via_intrudes(via_pt, via_r) {
            return false;
        }
    }

    // 3. Anti-wicking separation off own pads (`>= via_r + 0.10 mm`, satisfying `>= via_r + 0.08 mm`)
    //    AND full clearance across all copper layers against all other-net pads.
    let anti_wick_dist = via_r + 0.10;
    for pad in all_pads {
        if pad.net.as_deref() == Some(net_name) {
            if !pad.copper_layers.is_empty()
                && dist_point_to_pad(via_pt, pad) < anti_wick_dist - 1e-5
            {
                return false;
            }
            if let Some(d) = pad.drill_mm {
                if via_pt.dist(pad.center)
                    < drill_r + d * 0.5 + board.rules.min_hole_to_hole_mm - 1e-5
                {
                    return false;
                }
            }
        } else {
            let other_clr = pad
                .net
                .as_deref()
                .and_then(|n| net_clr_map.get(n).copied())
                .unwrap_or(board.rules.min_clearance_mm);
            let req_cu = via_r + net_clr.max(other_clr);
            if !pad.copper_layers.is_empty() && dist_point_to_pad(via_pt, pad) < req_cu - 1e-5 {
                return false;
            }
            if let Some(d) = pad.drill_mm {
                let req_hole = drill_r + d * 0.5 + board.rules.min_hole_to_hole_mm;
                if via_pt.dist(pad.center) < req_hole - 1e-5 {
                    return false;
                }
            }
            if pad.copper_layers.iter().any(|l| l == stub_layer)
                && dist_segment_to_pad(start, via_pt, pad)
                    < stub_w * 0.5 + net_clr.max(other_clr) - 1e-5
            {
                return false;
            }
        }
    }

    // 4. Via clearance against all other-net tracks across ALL copper layers
    for seg in &board.tracks {
        if seg.net == net_name {
            continue;
        }
        let other_clr = net_clr_map
            .get(&seg.net)
            .copied()
            .unwrap_or(board.rules.min_clearance_mm);
        let req = via_r + seg.width_mm * 0.5 + net_clr.max(other_clr);
        if point_to_segment_distance(via_pt, seg.start, seg.end) < req - 1e-5 {
            return false;
        }
    }

    // 5. Via pitch against ALL existing vias + copper/drill clearance against other-net vias
    for v in &board.vias {
        let d = via_pt.dist(v.at);
        let req_hole = drill_r + v.drill_mm * 0.5 + board.rules.min_hole_to_hole_mm;
        if d < via_pitch_mm.max(req_hole) - 1e-5 {
            return false;
        }
        if v.net != net_name {
            let other_clr = net_clr_map
                .get(&v.net)
                .copied()
                .unwrap_or(board.rules.min_clearance_mm);
            let req_cu = via_r + v.diameter_mm * 0.5 + net_clr.max(other_clr);
            if d < req_cu - 1e-5 {
                return false;
            }
        }
    }

    true
}
