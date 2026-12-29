use crate::geom_util::{
    build_net_clearance_map, circle_hits_keepout, dist_point_to_pad, dist_segment_to_pad,
    is_track_segment_clean, keepout_forbids_via, octilinearize_polyline, CachedOutline,
};
use crate::RouteError;
use kinection_model::geom::point_to_segment_distance;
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
    pub stub_width_mm: f64,
    pub via_diameter_mm: Option<f64>,
    pub via_drill_mm: Option<f64>,
    pub via_pitch_mm: f64,
    pub prefer_under_body: bool,
}

impl Default for FanoutConfig {
    fn default() -> Self {
        Self {
            net_patterns: Vec::new(),
            stub_width_mm: 0.30,
            via_diameter_mm: None,
            via_drill_mm: None,
            via_pitch_mm: 0.85,
            prefer_under_body: true,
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

    // Replace existing unlocked Fanout copper on target nets.
    board.tracks.retain(|t| {
        !(target_set.contains(&t.net) && !t.locked && t.provenance == Provenance::Fanout)
    });
    board.vias.retain(|v| {
        !(target_set.contains(&v.net) && !v.locked && v.provenance == Provenance::Fanout)
    });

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
        .filter(|&i| !board.components[i].dnp && board.components[i].placement.is_some())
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
                // Skip clusters that already include a through-hole / `*.Cu` pad or touch an existing thermal via.
                let has_thru_or_via = cluster.iter().any(|p| {
                    p.kind == PadKind::ThruHole
                        || p.copper_layers.len() >= total_copper_layers
                        || board.vias.iter().any(|v| {
                            v.net == *net_name
                                && p.copper_layers.iter().any(|l| board.via_spans_layer(v, l))
                                && p.center.dist(v.at)
                                    <= p.size_w.max(p.size_h) * 0.5 + via_r + 0.05
                        })
                });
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

    // 2. Via keepouts across all copper layers
    for kz in &board.keepouts {
        if keepout_forbids_via(kz, &board.stackup.copper_layers)
            && circle_hits_keepout(via_pt, via_r, &kz.polygon)
        {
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
