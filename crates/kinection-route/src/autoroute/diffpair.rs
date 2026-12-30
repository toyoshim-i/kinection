use super::embed::{
    emit_segments_into, synthesize_octilinear_run, two_octilinear_bridges, ContinuousRouteEnv,
};
use super::portal_graph::{
    build_board_portal_graph, build_job_topo_mask, is_via_site_allowed_for_job,
    search_topological_branch, PadMouthLane, PortalCongestion, TopoEndpointSeed,
};
use super::{AutoRouteConfig, RouteJob, RoutedSolution};
use crate::geom_util::{
    build_net_clearance_map, coalesce_collinear_octilinear, copper_sets_conflict,
    is_track_segment_clean, octilinearize_polyline, CachedOutline,
};
use crate::manual::offset_octilinear_polyline;
use kinection_model::{
    codes, deterministic_uuid, round4, BoardState, Diagnostic, DiffPairConstraint, Point2D,
    Provenance, Rect2D, RoutingCorridor, TrackSegment, Via, WorldPad,
};
use std::collections::{BTreeSet, HashMap};
use std::time::Instant;

#[derive(Default)]
pub(super) struct DiffPairRouteOutcome {
    pub(super) routed_nets: BTreeSet<String>,
    pub(super) failed_strict_nets: BTreeSet<String>,
    pub(super) diagnostics: Vec<Diagnostic>,
}

/// Route coupled differential pairs (`board.rules.diffpairs`) using the gridless CDT topological
/// and continuous octilinear engine, supporting both single-layer coupled trunks and multi-layer
/// coupled twin-via transitions plus pad-entry/trunk phase matching and skew/coupling enforcement.
pub(super) fn route_coupled_diffpairs(
    board: &mut BoardState,
    selected_set: &BTreeSet<String>,
    cfg: &AutoRouteConfig,
    deadline: Option<Instant>,
) -> DiffPairRouteOutcome {
    let mut outcome = DiffPairRouteOutcome::default();
    if board.rules.diffpairs.is_empty() {
        return outcome;
    }

    let outline = CachedOutline::from_board_outline(&board.outline);
    let net_clr_map = build_net_clearance_map(board);
    let provenance = Provenance::Auto {
        group: format!("{}:diffpair", cfg.group_name),
        phase: cfg.phase,
    };

    let diffpairs: Vec<DiffPairConstraint> = board.rules.diffpairs.clone();
    for dp in &diffpairs {
        if deadline.is_some_and(|d| Instant::now() >= d) {
            break;
        }
        if !selected_set.contains(&dp.pos_net) || !selected_set.contains(&dp.neg_net) {
            continue;
        }
        let pos_conn = board.net_connectivity(&dp.pos_net);
        let neg_conn = board.net_connectivity(&dp.neg_net);
        if pos_conn.is_fully_routed() && neg_conn.is_fully_routed() {
            continue;
        }
        if pos_conn.pad_clusters.len() < 2 || neg_conn.pad_clusters.len() < 2 {
            continue;
        }

        if try_route_one_coupled_diffpair(board, &outline, &net_clr_map, dp, cfg, &provenance) {
            outcome.routed_nets.insert(dp.pos_net.clone());
            outcome.routed_nets.insert(dp.neg_net.clone());
            let p_len = board.net_connectivity(&dp.pos_net).total_routed_length_mm;
            let n_len = board.net_connectivity(&dp.neg_net).total_routed_length_mm;
            let skew = (p_len - n_len).abs();
            if dp.max_skew_mm > 0.0 && skew > dp.max_skew_mm + 1e-3 {
                outcome.diagnostics.push(
                    Diagnostic::warning(
                        codes::DIFFPAIR_SKEW_EXCEEDED,
                        format!(
                            "Differential pair '{}' routed coupled with intra-pair skew {:.3} mm exceeding max_skew {:.3} mm (P={:.3} mm, N={:.3} mm)",
                            dp.name, skew, dp.max_skew_mm, p_len, n_len
                        ),
                    )
                    .with_nets([dp.pos_net.clone(), dp.neg_net.clone()]),
                );
            }
        } else if dp.max_uncoupled_mm.is_some_and(|m| m <= 1e-4) {
            outcome.failed_strict_nets.insert(dp.pos_net.clone());
            outcome.failed_strict_nets.insert(dp.neg_net.clone());
            outcome.diagnostics.push(
                Diagnostic::error(
                    codes::ROUTE_INFEASIBLE,
                    format!(
                        "Differential pair '{}' could not be routed coupled and max_uncoupled_mm = 0 forbids uncoupled single-net fallback",
                        dp.name
                    ),
                )
                .with_nets([dp.pos_net.clone(), dp.neg_net.clone()]),
            );
        }
    }

    outcome
}

fn try_route_one_coupled_diffpair(
    board: &mut BoardState,
    outline: &CachedOutline,
    net_clr_map: &HashMap<String, f64>,
    dp: &DiffPairConstraint,
    cfg: &AutoRouteConfig,
    provenance: &Provenance,
) -> bool {
    let all_pads = board.world_pads();
    let pos_pads: Vec<WorldPad> = all_pads
        .iter()
        .filter(|p| p.net.as_deref() == Some(dp.pos_net.as_str()))
        .cloned()
        .collect();
    let neg_pads: Vec<WorldPad> = all_pads
        .iter()
        .filter(|p| p.net.as_deref() == Some(dp.neg_net.as_str()))
        .cloned()
        .collect();
    if pos_pads.len() < 2 || neg_pads.len() < 2 {
        return false;
    }

    let mut pairs: Vec<(WorldPad, WorldPad)> = Vec::new();
    for pp in &pos_pads {
        if let Some(np) = neg_pads
            .iter()
            .filter(|np| np.component_path == pp.component_path && np.center.dist(pp.center) <= 4.0)
            .min_by(|a, b| {
                a.center
                    .dist(pp.center)
                    .total_cmp(&b.center.dist(pp.center))
            })
        {
            pairs.push((pp.clone(), np.clone()));
        }
    }
    if pairs.len() < 2 {
        for pp in &pos_pads {
            if let Some(np) = neg_pads
                .iter()
                .filter(|np| np.center.dist(pp.center) <= 4.5)
                .min_by(|a, b| {
                    a.center
                        .dist(pp.center)
                        .total_cmp(&b.center.dist(pp.center))
                })
            {
                if !pairs.iter().any(|(ep, _)| ep.center.dist(pp.center) < 0.05) {
                    pairs.push((pp.clone(), np.clone()));
                }
            }
        }
    }
    if pairs.len() < 2 {
        return false;
    }

    let mut best_pair_indices: Option<(usize, usize, f64)> = None;
    for i in 0..pairs.len() {
        for j in (i + 1)..pairs.len() {
            if pairs[i].0.component_path == pairs[j].0.component_path
                && pairs[i].0.pad_number != pairs[j].0.pad_number
                && pairs[i].0.center.dist(pairs[j].0.center) < 2.5
            {
                continue;
            }
            let mid_i = pairs[i].0.center.lerp(pairs[i].1.center, 0.5);
            let mid_j = pairs[j].0.center.lerp(pairs[j].1.center, 0.5);
            let d = mid_i.dist(mid_j);
            if d > 0.5 && best_pair_indices.is_none_or(|b| d > b.2) {
                best_pair_indices = Some((i, j, d));
            }
        }
    }
    let Some((ia, ib, _)) = best_pair_indices else {
        return false;
    };
    let (pos_a, neg_a) = (&pairs[ia].0, &pairs[ia].1);
    let (pos_b, neg_b) = (&pairs[ib].0, &pairs[ib].1);

    let width_mm = dp.width_mm.max(board.rules.min_track_width_mm);
    let gap_mm = dp.gap_mm.max(board.rules.min_clearance_mm);
    let min_gap = dp
        .min_gap_mm
        .unwrap_or(gap_mm)
        .max(board.rules.min_clearance_mm);
    let half_pitch = (width_mm + gap_mm) * 0.5;
    let bundle_width = 2.0 * width_mm + gap_mm + 0.02;

    let (Some(pos_def), Some(neg_def)) = (board.find_net(&dp.pos_net), board.find_net(&dp.neg_net))
    else {
        return false;
    };
    let ext_clr = board
        .rules
        .effective_clearance(pos_def)
        .max(board.rules.effective_clearance(neg_def));
    let (via_diam, via_drill) = board.rules.effective_via(pos_def);
    let pad_escape = dp.pad_escape_mm.unwrap_or(2.0).clamp(0.9, 2.0);

    // Map BOTH `pos_net` and `neg_net` to friendly owner ID `1`
    let mut dp_id_map: HashMap<String, i32> = HashMap::with_capacity(board.nets.len());
    for (idx, net) in board.nets.iter().enumerate() {
        if net.name == dp.pos_net || net.name == dp.neg_net {
            dp_id_map.insert(net.name.clone(), 1);
        } else {
            dp_id_map.insert(net.name.clone(), (idx + 2) as i32);
        }
    }

    // Create a clean view of fixed tracks/vias excluding `pos_net` and `neg_net` so our bundle
    // centerline treats both diffpair members as friendly!
    let fixed_tracks: Vec<TrackSegment> = board
        .tracks
        .iter()
        .filter(|t| t.net != dp.pos_net && t.net != dp.neg_net)
        .cloned()
        .collect();
    let fixed_vias: Vec<Via> = board
        .vias
        .iter()
        .filter(|v| v.net != dp.pos_net && v.net != dp.neg_net)
        .cloned()
        .collect();
    // Friendly view of `all_pads` labelling both `pos_net` and `neg_net` under composite name `dp.name`
    let bundle_net_name = format!("__dp_{}", dp.name);
    let friendly_pads: Vec<WorldPad> = all_pads
        .iter()
        .map(|p| {
            let mut cl = p.clone();
            if cl.net.as_deref() == Some(dp.pos_net.as_str())
                || cl.net.as_deref() == Some(dp.neg_net.as_str())
            {
                cl.net = Some(bundle_net_name.clone());
            }
            cl
        })
        .collect();
    let mut friendly_id_map = dp_id_map;
    friendly_id_map.insert(bundle_net_name.clone(), 1);

    let pgraph = build_board_portal_graph(
        board,
        outline,
        &friendly_pads,
        net_clr_map,
        &friendly_id_map,
    );
    let env = ContinuousRouteEnv::new(
        board,
        &pgraph,
        outline,
        &friendly_pads,
        net_clr_map,
        &fixed_tracks,
        &fixed_vias,
    );
    let corr = board
        .corridor_for_net(&dp.pos_net)
        .or_else(|| board.corridor_for_net(&dp.neg_net));

    let own_bundle_pads: Vec<WorldPad> = friendly_pads
        .iter()
        .filter(|p| p.net.as_deref() == Some(bundle_net_name.as_str()))
        .cloned()
        .collect();

    let mask = build_job_topo_mask(
        board,
        &pgraph,
        outline,
        &friendly_pads,
        net_clr_map,
        &fixed_tracks,
        &fixed_vias,
        &bundle_net_name,
        1,
        &own_bundle_pads,
        bundle_width,
        ext_clr,
        via_diam,
        via_drill,
        corr,
        cfg.default_via_cost,
        false,
    );

    let dummy_job = RouteJob {
        net: bundle_net_name.clone(),
        net_id: 1,
        nominal_width_mm: bundle_width,
        width_mm: bundle_width,
        clearance_mm: ext_clr,
        via_diam_mm: via_diam,
        via_drill_mm: via_drill,
        portal_pitch_mm: (bundle_width + ext_clr) as f32,
        skew_slack_mm: 0.0,
        mask: mask.clone(),
        clusters: Vec::new(),
        pads: own_bundle_pads,
    };
    let dummy_jobs = [dummy_job];
    let dummy_sols: [Option<RoutedSolution>; 1] = [None];
    let empty_cong = PortalCongestion::new(&pgraph);

    let mid_a = pos_a.center.lerp(neg_a.center, 0.5);
    let mid_b = pos_b.center.lerp(neg_b.center, 0.5);

    let mut layer_order: Vec<usize> = (0..pgraph.layers.len()).collect();
    layer_order.sort_by(|&a, &b| {
        let ca = corr
            .and_then(|c| c.layer_costs.get(&pgraph.layers[a].layer_name).copied())
            .unwrap_or(1.0 + (a as f64) * 0.2);
        let cb = corr
            .and_then(|c| c.layer_costs.get(&pgraph.layers[b].layer_name).copied())
            .unwrap_or(1.0 + (b as f64) * 0.2);
        let ba = if ca < 0.0 { 999.0 } else { ca };
        let bb = if cb < 0.0 { 999.0 } else { cb };
        ba.total_cmp(&bb)
    });

    let min_entry_w = dp
        .min_width_mm
        .unwrap_or(width_mm)
        .max(board.rules.min_track_width_mm);

    // Returns `(all_seeds, pos_perp_seeds, neg_perp_seeds)` so opposite-chirality launch pairs
    // can be attempted when co-oriented horizontal footprints invert P/N ordering on same-side arrival.
    let collect_launch_seeds = |li: usize,
                                mid: Point2D,
                                pa: &WorldPad,
                                na: &WorldPad,
                                max_axis_dot: f64|
     -> (
        Vec<TopoEndpointSeed>,
        Vec<TopoEndpointSeed>,
        Vec<TopoEndpointSeed>,
    ) {
        let mut all_out = Vec::new();
        let mut pos_out = Vec::new();
        let mut neg_out = Vec::new();
        let pair_pitch = pa.center.dist(na.center);
        let p_vec = (na.center.u - pa.center.u, na.center.v - pa.center.v);
        let p_len = p_vec.0.hypot(p_vec.1).max(1e-6);
        let pair_unit = (p_vec.0 / p_len, p_vec.1 / p_len);
        // Prefer outward broadside direction away from component center!
        let mut perp = (-pair_unit.1, pair_unit.0);
        if let Some(comp) = board.find_component(&pa.component_path) {
            if let Some(pl) = comp.placement {
                let to_mid = (mid.u - pl.u, mid.v - pl.v);
                if to_mid.0 * perp.0 + to_mid.1 * perp.1 < 0.0 {
                    perp = (-perp.0, -perp.1);
                }
            }
        }
        let pad_proj_along = |pad: &WorldPad, dir: (f64, f64)| -> f64 {
            let (ew, eh) = pad.effective_size();
            let rad = pad.angle_deg.to_radians();
            let (s, c) = rad.sin_cos();
            let pu = (c * dir.0 + s * dir.1).abs();
            let pv = (-s * dir.0 + c * dir.1).abs();
            ew * 0.5 * pu + eh * 0.5 * pv
        };
        let broadside_pad_ext = pad_proj_along(pa, perp).max(pad_proj_along(na, perp));
        let r_clear = (broadside_pad_ext + half_pitch + width_mm * 0.5 + ext_clr + 0.08)
            .min(pad_escape - 0.12);
        let ideal: f64 = if pair_pitch <= 0.65 { 0.82 } else { 0.58 };
        let d45 = std::f64::consts::FRAC_1_SQRT_2;
        let cand_dirs = [
            perp,
            (-perp.0, -perp.1),
            (1.0, 0.0),
            (-1.0, 0.0),
            (0.0, 1.0),
            (0.0, -1.0),
            (d45, d45),
            (-d45, d45),
            (d45, -d45),
            (-d45, -d45),
        ];
        for r in [
            r_clear.max(ideal),
            ideal,
            (r_clear + 0.35).min(pad_escape - 0.10),
            (ideal - 0.18).max(0.22),
            (pad_escape * 0.78).max(0.92),
        ] {
            for &(du, dv) in &cand_dirs {
                // Prevent end-fire launches along the pair axis that force P/N stubs to cross over each other!
                if (du * pair_unit.0 + dv * pair_unit.1).abs() > max_axis_dot {
                    continue;
                }
                let pt = Point2D::new(mid.u + du * r, mid.v + dv * r).round4();
                if pt.dist(pa.center) > pad_escape - 0.05 || pt.dist(na.center) > pad_escape - 0.05
                {
                    continue;
                }
                if all_out
                    .iter()
                    .any(|s: &TopoEndpointSeed| s.launch_pt.dist_sq(pt) < 0.04 * 0.04)
                {
                    continue;
                }
                if !env.is_point_fixed_clean(
                    &bundle_net_name,
                    ext_clr,
                    li,
                    bundle_width,
                    corr,
                    &dummy_jobs[0].pads,
                    pt,
                ) {
                    continue;
                }
                if let Some(ti) = pgraph.layers[li].mesh.locate_triangle(pt) {
                    let seed = TopoEndpointSeed {
                        layer: li,
                        tri_idx: ti,
                        exact_anchor: pt,
                        launch_pt: pt,
                        escape_width: None,
                    };
                    if (pt.u - mid.u) * perp.0 + (pt.v - mid.v) * perp.1 >= 0.0 {
                        pos_out.push(seed.clone());
                    } else {
                        neg_out.push(seed.clone());
                    }
                    all_out.push(seed);
                }
            }
        }
        (all_out, pos_out, neg_out)
    };

    // Pass 1: Single-layer coupled routing across candidate layers (broadside first, then angled;
    // tries combined seeds first, then opposite-chirality broadside halves to eliminate X-crossings!)
    for max_axis_dot in [0.42, 0.76] {
        for &li in &layer_order {
            let lname = &pgraph.layers[li].layer_name;
            let both_ends_on_layer = pos_a.copper_layers.contains(lname)
                && neg_a.copper_layers.contains(lname)
                && pos_b.copper_layers.contains(lname)
                && neg_b.copper_layers.contains(lname);
            if !both_ends_on_layer && 2.0 * half_pitch < via_diam + min_gap - 1e-4 {
                continue;
            }
            if corr.is_some_and(|c| {
                c.layer_costs.get(lname).is_some_and(|&v| v < 0.0) && c.regions.is_empty()
            }) {
                continue;
            }
            let (starts_all, starts_pos, starts_neg) =
                collect_launch_seeds(li, mid_a, pos_a, neg_a, max_axis_dot);
            let (targets_all, targets_pos, targets_neg) =
                collect_launch_seeds(li, mid_b, pos_b, neg_b, max_axis_dot);
            if starts_all.is_empty() || targets_all.is_empty() {
                continue;
            }

            let mut single_mask = mask.clone();
            single_mask.via_allowed.fill(false);
            let target_bb = Rect2D::new(mid_b.u, mid_b.v, mid_b.u, mid_b.v).expand(pad_escape);

            let seed_pairs: [(&[TopoEndpointSeed], &[TopoEndpointSeed]); 5] = [
                (&starts_all, &targets_all),
                (&starts_pos, &targets_neg),
                (&starts_neg, &targets_pos),
                (&starts_pos, &targets_pos),
                (&starts_neg, &targets_neg),
            ];
            for (s_slice, t_slice) in seed_pairs {
                if s_slice.is_empty() || t_slice.is_empty() {
                    continue;
                }
                let rbs = if let Some(br) = search_topological_branch(
                    &pgraph,
                    &single_mask,
                    &empty_cong,
                    1,
                    bundle_width,
                    (bundle_width + ext_clr) as f32,
                    s_slice,
                    t_slice,
                    target_bb,
                    0.0,
                ) {
                    super::sketch::compute_run_rubber_band(
                        &pgraph,
                        &empty_cong,
                        0,
                        1,
                        bundle_width,
                        ext_clr,
                        bundle_width + ext_clr,
                        &br.runs[0],
                    )
                } else {
                    vec![s_slice[0].launch_pt, t_slice[0].launch_pt]
                };

                let Some(raw_center) = synthesize_octilinear_run(
                    &env,
                    &dummy_jobs,
                    &dummy_sols,
                    0,
                    li,
                    corr,
                    &rbs,
                    cfg,
                    0.0,
                    true,
                ) else {
                    continue;
                };

                let centerline = smooth_centerline_for_offset(
                    &raw_center,
                    (half_pitch * 2.2).max(0.36),
                    pos_a.center,
                    neg_a.center,
                    pos_b.center,
                    neg_b.center,
                    pad_escape,
                    pad_escape,
                );
                let mut cand_centerlines: Vec<Vec<Point2D>> = Vec::with_capacity(2);
                if centerline.len() >= 2 {
                    cand_centerlines.push(centerline);
                }
                if let Some(broadside_cl) = build_broadside_aligned_centerline(
                    mid_a,
                    pos_a,
                    neg_a,
                    mid_b,
                    pos_b,
                    neg_b,
                    s_slice[0].launch_pt,
                    t_slice[0].launch_pt,
                    half_pitch,
                    width_mm,
                    ext_clr,
                    pad_escape,
                ) {
                    cand_centerlines.push(broadside_cl);
                }
                for cand_cl in &cand_centerlines {
                    if let Some((pt, pv, nt, nv)) = materialize_and_verify_single_layer_dp(
                        board,
                        outline,
                        &all_pads,
                        net_clr_map,
                        &pgraph.mouth_lanes,
                        &fixed_tracks,
                        &fixed_vias,
                        corr,
                        dp,
                        lname,
                        width_mm,
                        min_entry_w,
                        half_pitch,
                        min_gap,
                        ext_clr,
                        via_diam,
                        via_drill,
                        pos_a,
                        pos_b,
                        neg_a,
                        neg_b,
                        cand_cl,
                        provenance,
                        cfg.lock_routed,
                    ) {
                        board.tracks.extend(pt);
                        board.vias.extend(pv);
                        board.tracks.extend(nt);
                        board.vias.extend(nv);
                        return true;
                    }
                }
            }
        }
    }

    // Pass 2: Multi-layer coupled differential pair with symmetric twin-via transitions!
    let mut multi_mask = mask.clone();
    for (vsi, vs) in pgraph.via_sites.iter().enumerate() {
        if multi_mask.via_allowed[vsi] && (vs.pt.dist(mid_a) < 2.3 || vs.pt.dist(mid_b) < 2.3) {
            multi_mask.via_allowed[vsi] = false;
        }
    }
    for max_axis_dot in [0.42, 0.76] {
        let mut all_starts = Vec::new();
        let mut pos_starts = Vec::new();
        let mut neg_starts = Vec::new();
        let mut all_targets = Vec::new();
        let mut pos_targets = Vec::new();
        let mut neg_targets = Vec::new();
        for &li in &layer_order {
            let lname = &pgraph.layers[li].layer_name;
            if pos_a.copper_layers.contains(lname) && neg_a.copper_layers.contains(lname) {
                let (sa, sp, sn) = collect_launch_seeds(li, mid_a, pos_a, neg_a, max_axis_dot);
                all_starts.extend(sa);
                pos_starts.extend(sp);
                neg_starts.extend(sn);
            }
            if pos_b.copper_layers.contains(lname) && neg_b.copper_layers.contains(lname) {
                let (ta, tp, tn) = collect_launch_seeds(li, mid_b, pos_b, neg_b, max_axis_dot);
                all_targets.extend(ta);
                pos_targets.extend(tp);
                neg_targets.extend(tn);
            }
        }
        let target_bb = Rect2D::new(mid_b.u, mid_b.v, mid_b.u, mid_b.v).expand(pad_escape);
        let seed_pairs: [(&[TopoEndpointSeed], &[TopoEndpointSeed]); 3] = [
            (&all_starts, &all_targets),
            (&pos_starts, &neg_targets),
            (&neg_starts, &pos_targets),
        ];
        for (s_slice, t_slice) in seed_pairs {
            if s_slice.is_empty() || t_slice.is_empty() {
                continue;
            }
            if let Some(br) = search_topological_branch(
                &pgraph,
                &multi_mask,
                &empty_cong,
                1,
                bundle_width,
                (bundle_width + ext_clr) as f32,
                s_slice,
                t_slice,
                target_bb,
                0.0,
            ) {
                if !br.vias.is_empty() {
                    if let Some((pt, pv, nt, nv)) = materialize_multilayer_twin_via_dp(
                        &env,
                        &empty_cong,
                        &dummy_jobs,
                        &dummy_sols,
                        outline,
                        &all_pads,
                        net_clr_map,
                        dp,
                        width_mm,
                        min_entry_w,
                        half_pitch,
                        min_gap,
                        ext_clr,
                        via_diam,
                        via_drill,
                        pad_escape,
                        pos_a,
                        pos_b,
                        neg_a,
                        neg_b,
                        corr,
                        &br,
                        cfg,
                        provenance,
                    ) {
                        board.tracks.extend(pt);
                        board.vias.extend(pv);
                        board.tracks.extend(nt);
                        board.vias.extend(nv);
                        return true;
                    }
                }
            }
        }
    }

    false
}

#[allow(clippy::too_many_arguments)]
fn materialize_multilayer_twin_via_dp(
    env: &ContinuousRouteEnv<'_>,
    cong: &PortalCongestion,
    dummy_jobs: &[RouteJob],
    dummy_sols: &[Option<RoutedSolution>],
    outline: &CachedOutline,
    all_pads: &[WorldPad],
    net_clr_map: &HashMap<String, f64>,
    dp: &DiffPairConstraint,
    width_mm: f64,
    min_entry_w: f64,
    half_pitch: f64,
    min_gap: f64,
    ext_clr: f64,
    via_diam: f64,
    via_drill: f64,
    pad_escape: f64,
    pos_a: &WorldPad,
    pos_b: &WorldPad,
    neg_a: &WorldPad,
    neg_b: &WorldPad,
    corr: Option<&kinection_model::RoutingCorridor>,
    br: &super::portal_graph::TopoBranch,
    cfg: &AutoRouteConfig,
    provenance: &Provenance,
) -> Option<DiffPairCopper> {
    let board = env.board;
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

    let via_half_pitch = ((via_diam + min_gap.max(board.rules.min_clearance_mm)) * 0.5 + 0.05)
        .max(half_pitch + 0.25);

    // 1. Resolve clean twin-via center coordinates on BOTH incoming and outgoing layers first
    //    so keepout boundaries (such as an F.Cu-only barrier) never clip one of the twin vias!
    let mut resolved_vcenters: Vec<Point2D> = Vec::with_capacity(br.vias.len());
    let d45 = std::f64::consts::FRAC_1_SQRT_2;
    let dirs8 = [
        (1.0, 0.0),
        (-1.0, 0.0),
        (0.0, 1.0),
        (0.0, -1.0),
        (d45, d45),
        (-d45, d45),
        (d45, -d45),
        (-d45, -d45),
    ];
    for &(_, raw_vc) in &br.vias {
        let req_rad = via_half_pitch + via_diam * 0.5;
        let mut picked = None;
        'search_vc: for r in [0.0, 0.45, 0.90, 1.35, 1.85] {
            let n_dirs = if r == 0.0 { 1 } else { 8 };
            for &(du, dv) in dirs8.iter().take(n_dirs) {
                let cand = Point2D::new(raw_vc.u + du * r, raw_vc.v + dv * r).round4();
                // Check ALL copper layers (including inner In1.Cu/In2.Cu on 4-layer boards!)
                // because through-hole twin vias traverse the entire stackup.
                let all_layers_clean = (0..env.pgraph.layers.len()).all(|li| {
                    env.is_point_fixed_clean(
                        &dummy_jobs[0].net,
                        ext_clr,
                        li,
                        req_rad * 2.0,
                        corr,
                        &dummy_jobs[0].pads,
                        cand,
                    )
                });
                if !all_layers_clean {
                    continue;
                }
                picked = Some(cand);
                break 'search_vc;
            }
        }
        resolved_vcenters.push(picked?);
    }

    // 2. Embed each planar run's centerline between resolved twin-via centers and offset ±half_pitch
    let mut run_trunks: Vec<(String, Vec<Point2D>, Vec<Point2D>)> =
        Vec::with_capacity(br.runs.len());
    for (ri, orig_run) in br.runs.iter().enumerate() {
        let mut run = orig_run.clone();
        if ri > 0 {
            run.start_anchor = resolved_vcenters[ri - 1];
            run.start_launch = resolved_vcenters[ri - 1];
        }
        if ri < resolved_vcenters.len() {
            run.end_anchor = resolved_vcenters[ri];
            run.end_launch = resolved_vcenters[ri];
        }
        let rbs = super::sketch::compute_run_rubber_band(
            env.pgraph,
            cong,
            0,
            1,
            dummy_jobs[0].width_mm,
            ext_clr,
            dummy_jobs[0].portal_pitch_mm as f64,
            &run,
        );
        let raw_c = synthesize_octilinear_run(
            env, dummy_jobs, dummy_sols, 0, run.layer, corr, &rbs, cfg, 0.0, true,
        )?;
        let start_esc = if ri == 0 { pad_escape } else { 0.0 };
        let end_esc = if ri + 1 == br.runs.len() {
            pad_escape
        } else {
            0.0
        };
        let mut smooth_c = smooth_centerline_for_offset(
            &raw_c,
            (half_pitch * 2.1).max(0.35),
            if ri == 0 {
                pos_a.center
            } else {
                run.start_launch
            },
            if ri == 0 {
                neg_a.center
            } else {
                run.start_launch
            },
            if ri + 1 == br.runs.len() {
                pos_b.center
            } else {
                run.end_launch
            },
            if ri + 1 == br.runs.len() {
                neg_b.center
            } else {
                run.end_launch
            },
            start_esc,
            end_esc,
        );
        if smooth_c.len() < 2 {
            return None;
        }
        let (off_p, off_m) = match (
            offset_octilinear_polyline(&smooth_c, half_pitch),
            offset_octilinear_polyline(&smooth_c, -half_pitch),
        ) {
            (Ok(p), Ok(m)) => (p, m),
            _ => {
                // Fallback: clean 1-bend direct octilinear bridge between run endpoints
                let [b0, b1] = two_octilinear_bridges(run.start_launch, run.end_launch);
                let direct = if b0.windows(2).all(|w| {
                    w[0].dist(w[1]) <= 1e-6
                        || env.is_segment_fixed_clean(
                            &dummy_jobs[0].net,
                            ext_clr,
                            run.layer,
                            dummy_jobs[0].width_mm,
                            corr,
                            &dummy_jobs[0].pads,
                            w[0],
                            w[1],
                        )
                }) {
                    b0
                } else {
                    b1
                };
                smooth_c = coalesce_collinear_octilinear(&direct);
                (
                    offset_octilinear_polyline(&smooth_c, half_pitch).ok()?,
                    offset_octilinear_polyline(&smooth_c, -half_pitch).ok()?,
                )
            }
        };
        run_trunks.push((
            env.pgraph.layers[run.layer].layer_name.clone(),
            off_p,
            off_m,
        ));
    }

    // Orient first run's polarity to match `(pos_a, neg_a)`, and propagate non-crossing polarity through twin vias!
    let mut pos_tracks = Vec::new();
    let mut pos_vias = Vec::new();
    let mut neg_tracks = Vec::new();
    let mut neg_vias = Vec::new();
    let mut p_cnt = 0usize;
    let mut n_cnt = 0usize;

    let (_, ref f_plus, ref f_minus) = run_trunks[0];
    let swap_first = f_minus[0].dist(pos_a.center) + f_plus[0].dist(neg_a.center)
        < f_plus[0].dist(pos_a.center) + f_minus[0].dist(neg_a.center);
    let mut ordered_runs: Vec<(String, Vec<Point2D>, Vec<Point2D>)> =
        Vec::with_capacity(run_trunks.len());
    for (ri, (lname, op, om)) in run_trunks.into_iter().enumerate() {
        if ri == 0 {
            if swap_first {
                ordered_runs.push((lname, om, op));
            } else {
                ordered_runs.push((lname, op, om));
            }
        } else {
            let prev_p_end = *ordered_runs[ri - 1].1.last().unwrap();
            let prev_n_end = *ordered_runs[ri - 1].2.last().unwrap();
            if om[0].dist(prev_p_end) + op[0].dist(prev_n_end)
                < op[0].dist(prev_p_end) + om[0].dist(prev_n_end)
            {
                ordered_runs.push((lname, om, op));
            } else {
                ordered_runs.push((lname, op, om));
            }
        }
    }

    // Trim 0.58 mm off coupled trunk ends adjacent to each twin-via transition so the narrower
    // coupled tracks fan cleanly outward into the wider twin-via pitch without brushing sibling vias!
    let trim_end = |pts: &mut Vec<Point2D>, cut_mm: f64| {
        let mut rem = cut_mm;
        while pts.len() >= 2 && rem > 1e-4 {
            let n = pts.len();
            let seg_l = pts[n - 2].dist(pts[n - 1]);
            if seg_l <= rem + 1e-4 && n > 2 {
                pts.pop();
                rem -= seg_l;
            } else {
                let keep = ((seg_l - rem) / seg_l.max(1e-6)).clamp(0.20, 1.0);
                pts[n - 1] = pts[n - 2].lerp(pts[n - 1], keep).round4();
                break;
            }
        }
    };
    let trim_start = |pts: &mut Vec<Point2D>, cut_mm: f64| {
        let mut rem = cut_mm;
        while pts.len() >= 2 && rem > 1e-4 {
            let seg_l = pts[0].dist(pts[1]);
            if seg_l <= rem + 1e-4 && pts.len() > 2 {
                pts.remove(0);
                rem -= seg_l;
            } else {
                let drop = (rem / seg_l.max(1e-6)).clamp(0.0, 0.80);
                pts[0] = pts[0].lerp(pts[1], drop).round4();
                break;
            }
        }
    };

    // Compute unit bisector normals at each transition BEFORE trimming so twin vias align cleanly
    // between incoming and outgoing trunk normals!
    let mut via_normals: Vec<(f64, f64)> = Vec::with_capacity(resolved_vcenters.len());
    for vi in 0..resolved_vcenters.len() {
        let p_in = *ordered_runs[vi].1.last().unwrap();
        let n_in = *ordered_runs[vi].2.last().unwrap();
        let s_in = (p_in.u - n_in.u, p_in.v - n_in.v);
        let l_in = s_in.0.hypot(s_in.1).max(1e-6);

        let p_out = ordered_runs[vi + 1].1[0];
        let n_out = ordered_runs[vi + 1].2[0];
        let s_out = (p_out.u - n_out.u, p_out.v - n_out.v);
        let l_out = s_out.0.hypot(s_out.1).max(1e-6);

        let bx = s_in.0 / l_in + s_out.0 / l_out;
        let by = s_in.1 / l_in + s_out.1 / l_out;
        let bl = bx.hypot(by);
        if bl > 1e-4 {
            via_normals.push((bx / bl, by / bl));
        } else {
            via_normals.push((s_in.0 / l_in, s_in.1 / l_in));
        }
    }

    let fan_trim = (via_half_pitch + 0.18).max(0.58);
    for vi in 0..resolved_vcenters.len() {
        trim_end(&mut ordered_runs[vi].1, fan_trim);
        trim_end(&mut ordered_runs[vi].2, fan_trim);
        trim_start(&mut ordered_runs[vi + 1].1, fan_trim);
        trim_start(&mut ordered_runs[vi + 1].2, fan_trim);
    }

    // 3. Place twin vias at each resolved transition `(ri -> ri + 1)`
    for (vi, &v_center) in resolved_vcenters.iter().enumerate() {
        let p_end = *ordered_runs[vi].1.last().unwrap();
        let n_end = *ordered_runs[vi].2.last().unwrap();
        let (nu, nv) = via_normals[vi];

        let vp = Point2D::new(
            v_center.u + nu * via_half_pitch,
            v_center.v + nv * via_half_pitch,
        )
        .round4();
        let vn = Point2D::new(
            v_center.u - nu * via_half_pitch,
            v_center.v - nv * via_half_pitch,
        )
        .round4();
        let hole_req = via_drill + board.rules.min_hole_to_hole_mm;
        if vp.dist(vn) < (via_diam + min_gap).max(hole_req) - 1e-4 {
            return None;
        }
        if !is_via_site_allowed_for_job(
            board,
            outline,
            env.all_pads,
            net_clr_map,
            &env.pgraph.mouth_lanes,
            env.fixed_tracks,
            env.fixed_vias,
            &dummy_jobs[0].net,
            1,
            width_mm,
            ext_clr,
            via_diam,
            via_drill,
            corr,
            vp,
            false,
        ) || !is_via_site_allowed_for_job(
            board,
            outline,
            env.all_pads,
            net_clr_map,
            &env.pgraph.mouth_lanes,
            env.fixed_tracks,
            env.fixed_vias,
            &dummy_jobs[0].net,
            1,
            width_mm,
            ext_clr,
            via_diam,
            via_drill,
            corr,
            vn,
            false,
        ) {
            return None;
        }

        pos_vias.push(Via {
            id: deterministic_uuid(&[
                "dp_via",
                &dp.pos_net,
                &vi.to_string(),
                &format!("{:.4},{:.4}", vp.u, vp.v),
            ]),
            net: dp.pos_net.clone(),
            at: vp,
            diameter_mm: round4(via_diam),
            drill_mm: round4(via_drill),
            layers: (first_layer.clone(), last_layer.clone()),
            provenance: provenance.clone(),
            locked: cfg.lock_routed,
        });
        neg_vias.push(Via {
            id: deterministic_uuid(&[
                "dp_via",
                &dp.neg_net,
                &vi.to_string(),
                &format!("{:.4},{:.4}", vn.u, vn.v),
            ]),
            net: dp.neg_net.clone(),
            at: vn,
            diameter_mm: round4(via_diam),
            drill_mm: round4(via_drill),
            layers: (first_layer.clone(), last_layer.clone()),
            provenance: provenance.clone(),
            locked: cfg.lock_routed,
        });

        // Bridge run endpoints into the twin vias on both incoming and outgoing layers,
        // choosing the octilinear elbow bowing AWAY from the sibling twin via!
        let pick_outward = |a: Point2D, b: Point2D, avoid: Point2D| -> Vec<Point2D> {
            let [c0, c1] = two_octilinear_bridges(a, b);
            let d0 = c0
                .windows(2)
                .map(|w| kinection_model::geom::point_to_segment_distance(avoid, w[0], w[1]))
                .fold(f64::INFINITY, f64::min);
            let d1 = c1
                .windows(2)
                .map(|w| kinection_model::geom::point_to_segment_distance(avoid, w[0], w[1]))
                .fold(f64::INFINITY, f64::min);
            if d1 > d0 + 1e-5 {
                c1
            } else {
                c0
            }
        };
        let l_in = &ordered_runs[vi].0;
        let l_out = &ordered_runs[vi + 1].0;
        let p_next_start = ordered_runs[vi + 1].1[0];
        let n_next_start = ordered_runs[vi + 1].2[0];
        emit_segments_into(
            &dp.pos_net,
            l_in,
            width_mm,
            provenance,
            cfg.lock_routed,
            &pick_outward(p_end, vp, vn),
            &mut p_cnt,
            &mut pos_tracks,
        );
        emit_segments_into(
            &dp.pos_net,
            l_out,
            width_mm,
            provenance,
            cfg.lock_routed,
            &pick_outward(vp, p_next_start, vn),
            &mut p_cnt,
            &mut pos_tracks,
        );
        emit_segments_into(
            &dp.neg_net,
            l_in,
            width_mm,
            provenance,
            cfg.lock_routed,
            &pick_outward(n_end, vn, vp),
            &mut n_cnt,
            &mut neg_tracks,
        );
        emit_segments_into(
            &dp.neg_net,
            l_out,
            width_mm,
            provenance,
            cfg.lock_routed,
            &pick_outward(vn, n_next_start, vp),
            &mut n_cnt,
            &mut neg_tracks,
        );
    }

    for (lname, p_pts, n_pts) in &ordered_runs {
        emit_segments_into(
            &dp.pos_net,
            lname,
            width_mm,
            provenance,
            cfg.lock_routed,
            p_pts,
            &mut p_cnt,
            &mut pos_tracks,
        );
        emit_segments_into(
            &dp.neg_net,
            lname,
            width_mm,
            provenance,
            cfg.lock_routed,
            n_pts,
            &mut n_cnt,
            &mut neg_tracks,
        );
    }

    let first_l = &ordered_runs[0].0;
    let last_l = &ordered_runs.last().unwrap().0;
    let p_start = ordered_runs[0].1[0];
    let n_start = ordered_runs[0].2[0];
    let p_last = *ordered_runs.last().unwrap().1.last().unwrap();
    let n_last = *ordered_runs.last().unwrap().2.last().unwrap();

    if !attach_dp_pad(
        board,
        outline,
        all_pads,
        net_clr_map,
        &env.pgraph.mouth_lanes,
        env.fixed_tracks,
        env.fixed_vias,
        corr,
        &dp.pos_net,
        pos_a,
        p_start,
        neg_a.center,
        n_start,
        first_l,
        true,
        width_mm,
        min_entry_w,
        ext_clr,
        min_gap,
        via_diam,
        via_drill,
        provenance,
        cfg.lock_routed,
        &neg_tracks,
        &neg_vias,
        &mut pos_tracks,
        &mut pos_vias,
        &mut p_cnt,
    ) || !attach_dp_pad(
        board,
        outline,
        all_pads,
        net_clr_map,
        &env.pgraph.mouth_lanes,
        env.fixed_tracks,
        env.fixed_vias,
        corr,
        &dp.pos_net,
        pos_b,
        p_last,
        neg_b.center,
        n_last,
        last_l,
        false,
        width_mm,
        min_entry_w,
        ext_clr,
        min_gap,
        via_diam,
        via_drill,
        provenance,
        cfg.lock_routed,
        &neg_tracks,
        &neg_vias,
        &mut pos_tracks,
        &mut pos_vias,
        &mut p_cnt,
    ) || !attach_dp_pad(
        board,
        outline,
        all_pads,
        net_clr_map,
        &env.pgraph.mouth_lanes,
        env.fixed_tracks,
        env.fixed_vias,
        corr,
        &dp.neg_net,
        neg_a,
        n_start,
        pos_a.center,
        p_start,
        first_l,
        true,
        width_mm,
        min_entry_w,
        ext_clr,
        min_gap,
        via_diam,
        via_drill,
        provenance,
        cfg.lock_routed,
        &pos_tracks,
        &pos_vias,
        &mut neg_tracks,
        &mut neg_vias,
        &mut n_cnt,
    ) || !attach_dp_pad(
        board,
        outline,
        all_pads,
        net_clr_map,
        &env.pgraph.mouth_lanes,
        env.fixed_tracks,
        env.fixed_vias,
        corr,
        &dp.neg_net,
        neg_b,
        n_last,
        pos_b.center,
        p_last,
        last_l,
        false,
        width_mm,
        min_entry_w,
        ext_clr,
        min_gap,
        via_diam,
        via_drill,
        provenance,
        cfg.lock_routed,
        &pos_tracks,
        &pos_vias,
        &mut neg_tracks,
        &mut neg_vias,
        &mut n_cnt,
    ) {
        return None;
    }

    try_phase_match_diffpair(
        board,
        outline,
        all_pads,
        net_clr_map,
        dp,
        ext_clr,
        min_gap,
        provenance,
        cfg.lock_routed,
        &mut pos_tracks,
        &pos_vias,
        &mut neg_tracks,
        &neg_vias,
        &mut p_cnt,
        &mut n_cnt,
    );

    verify_dp_copper(
        board,
        outline,
        all_pads,
        net_clr_map,
        &env.pgraph.mouth_lanes,
        env.fixed_tracks,
        env.fixed_vias,
        corr,
        ext_clr,
        min_gap,
        pos_tracks,
        pos_vias,
        neg_tracks,
        neg_vias,
    )
}

#[allow(clippy::too_many_arguments)]
fn smooth_centerline_for_offset(
    pts: &[Point2D],
    min_seg_len: f64,
    pos_a: Point2D,
    neg_a: Point2D,
    pos_b: Point2D,
    neg_b: Point2D,
    start_escape: f64,
    end_escape: f64,
) -> Vec<Point2D> {
    let mut cur = coalesce_collinear_octilinear(pts);
    for _ in 0..24 {
        if cur.len() <= 2 {
            break;
        }
        if cur[0].dist(cur[1]) < min_seg_len {
            if start_escape > 0.0
                && cur[1].dist(pos_a) <= start_escape
                && cur[1].dist(neg_a) <= start_escape
            {
                cur.remove(0);
                continue;
            } else {
                let rep = octilinearize_polyline(&[cur[0], cur[2]]);
                let improved = rep.windows(2).all(|w| w[0].dist(w[1]) >= min_seg_len);
                if improved {
                    cur.splice(0..=2, rep);
                    cur = coalesce_collinear_octilinear(&cur);
                    continue;
                }
            }
        }
        let n = cur.len();
        if cur[n - 2].dist(cur[n - 1]) < min_seg_len {
            if end_escape > 0.0
                && cur[n - 2].dist(pos_b) <= end_escape
                && cur[n - 2].dist(neg_b) <= end_escape
            {
                cur.pop();
                continue;
            } else {
                let rep = octilinearize_polyline(&[cur[n - 3], cur[n - 1]]);
                let improved = rep.windows(2).all(|w| w[0].dist(w[1]) >= min_seg_len);
                if improved {
                    cur.splice((n - 3)..n, rep);
                    cur = coalesce_collinear_octilinear(&cur);
                    continue;
                }
            }
        }
        let mut changed = false;
        for i in 1..(cur.len() - 2) {
            if cur[i].dist(cur[i + 1]) < min_seg_len {
                let rep = octilinearize_polyline(&[cur[i - 1], cur[i + 2]]);
                cur.splice((i - 1)..=(i + 2), rep);
                cur = coalesce_collinear_octilinear(&cur);
                changed = true;
                break;
            }
        }
        if !changed {
            break;
        }
    }
    cur
}

type DiffPairCopper = (Vec<TrackSegment>, Vec<Via>, Vec<TrackSegment>, Vec<Via>);

#[allow(clippy::too_many_arguments)]
fn materialize_and_verify_single_layer_dp(
    board: &BoardState,
    outline: &CachedOutline,
    all_pads: &[WorldPad],
    net_clr_map: &HashMap<String, f64>,
    mouth_lanes: &[PadMouthLane],
    fixed_tracks: &[TrackSegment],
    fixed_vias: &[Via],
    corr: Option<&RoutingCorridor>,
    dp: &DiffPairConstraint,
    trunk_layer: &str,
    width_mm: f64,
    min_entry_w: f64,
    half_pitch: f64,
    min_gap: f64,
    ext_clr: f64,
    via_diam: f64,
    via_drill: f64,
    pos_a: &WorldPad,
    pos_b: &WorldPad,
    neg_a: &WorldPad,
    neg_b: &WorldPad,
    centerline: &[Point2D],
    provenance: &Provenance,
    locked: bool,
) -> Option<DiffPairCopper> {
    let off_plus = offset_octilinear_polyline(centerline, half_pitch).ok()?;
    let off_minus = offset_octilinear_polyline(centerline, -half_pitch).ok()?;

    let d_direct = off_plus[0].dist(pos_a.center) + off_minus[0].dist(neg_a.center);
    let d_swapped = off_minus[0].dist(pos_a.center) + off_plus[0].dist(neg_a.center);
    let polarities: [(&[Point2D], &[Point2D]); 2] = if d_direct <= d_swapped {
        [(&off_plus, &off_minus), (&off_minus, &off_plus)]
    } else {
        [(&off_minus, &off_plus), (&off_plus, &off_minus)]
    };

    for (pos_trunk, neg_trunk) in polarities {
        let mut pos_tracks = Vec::new();
        let mut pos_vias = Vec::new();
        let mut neg_tracks = Vec::new();
        let mut neg_vias = Vec::new();
        let mut p_cnt = 0usize;
        let mut n_cnt = 0usize;

        emit_segments_into(
            &dp.pos_net,
            trunk_layer,
            width_mm,
            provenance,
            locked,
            pos_trunk,
            &mut p_cnt,
            &mut pos_tracks,
        );
        emit_segments_into(
            &dp.neg_net,
            trunk_layer,
            width_mm,
            provenance,
            locked,
            neg_trunk,
            &mut n_cnt,
            &mut neg_tracks,
        );

        let req_internal = min_gap.max(board.rules.min_clearance_mm);
        if copper_sets_conflict(
            board,
            &pos_tracks,
            &pos_vias,
            req_internal - 1e-3,
            &neg_tracks,
            &neg_vias,
            req_internal - 1e-3,
        ) {
            continue;
        }

        let Some(&p_last) = pos_trunk.last() else {
            continue;
        };
        let Some(&n_last) = neg_trunk.last() else {
            continue;
        };
        if !attach_dp_pad(
            board,
            outline,
            all_pads,
            net_clr_map,
            mouth_lanes,
            fixed_tracks,
            fixed_vias,
            corr,
            &dp.pos_net,
            pos_a,
            pos_trunk[0],
            neg_a.center,
            neg_trunk[0],
            trunk_layer,
            true,
            width_mm,
            min_entry_w,
            ext_clr,
            min_gap,
            via_diam,
            via_drill,
            provenance,
            locked,
            &neg_tracks,
            &neg_vias,
            &mut pos_tracks,
            &mut pos_vias,
            &mut p_cnt,
        ) || !attach_dp_pad(
            board,
            outline,
            all_pads,
            net_clr_map,
            mouth_lanes,
            fixed_tracks,
            fixed_vias,
            corr,
            &dp.pos_net,
            pos_b,
            p_last,
            neg_b.center,
            n_last,
            trunk_layer,
            false,
            width_mm,
            min_entry_w,
            ext_clr,
            min_gap,
            via_diam,
            via_drill,
            provenance,
            locked,
            &neg_tracks,
            &neg_vias,
            &mut pos_tracks,
            &mut pos_vias,
            &mut p_cnt,
        ) || !attach_dp_pad(
            board,
            outline,
            all_pads,
            net_clr_map,
            mouth_lanes,
            fixed_tracks,
            fixed_vias,
            corr,
            &dp.neg_net,
            neg_a,
            neg_trunk[0],
            pos_a.center,
            pos_trunk[0],
            trunk_layer,
            true,
            width_mm,
            min_entry_w,
            ext_clr,
            min_gap,
            via_diam,
            via_drill,
            provenance,
            locked,
            &pos_tracks,
            &pos_vias,
            &mut neg_tracks,
            &mut neg_vias,
            &mut n_cnt,
        ) || !attach_dp_pad(
            board,
            outline,
            all_pads,
            net_clr_map,
            mouth_lanes,
            fixed_tracks,
            fixed_vias,
            corr,
            &dp.neg_net,
            neg_b,
            n_last,
            pos_b.center,
            p_last,
            trunk_layer,
            false,
            width_mm,
            min_entry_w,
            ext_clr,
            min_gap,
            via_diam,
            via_drill,
            provenance,
            locked,
            &pos_tracks,
            &pos_vias,
            &mut neg_tracks,
            &mut neg_vias,
            &mut n_cnt,
        ) {
            continue;
        }

        try_phase_match_diffpair(
            board,
            outline,
            all_pads,
            net_clr_map,
            dp,
            ext_clr,
            min_gap,
            provenance,
            locked,
            &mut pos_tracks,
            &pos_vias,
            &mut neg_tracks,
            &neg_vias,
            &mut p_cnt,
            &mut n_cnt,
        );

        if let Some(verified) = verify_dp_copper(
            board,
            outline,
            all_pads,
            net_clr_map,
            mouth_lanes,
            fixed_tracks,
            fixed_vias,
            corr,
            ext_clr,
            min_gap,
            pos_tracks,
            pos_vias,
            neg_tracks,
            neg_vias,
        ) {
            return Some(verified);
        }
    }
    None
}

/// Build a 45°-chamfered broadside-aligned S-curve centerline that exits `(pos_a, neg_a)` along
/// its perpendicular launch direction and enters `(pos_b, neg_b)` along its target broadside axis.
/// This prevents 45° diagonal arrival crossings on identically oriented co-planar footprints.
#[allow(clippy::too_many_arguments)]
fn build_broadside_aligned_centerline(
    mid_a: Point2D,
    pos_a: &WorldPad,
    neg_a: &WorldPad,
    mid_b: Point2D,
    pos_b: &WorldPad,
    neg_b: &WorldPad,
    s_launch: Point2D,
    t_launch: Point2D,
    half_pitch: f64,
    width_mm: f64,
    ext_clr: f64,
    pad_escape: f64,
) -> Option<Vec<Point2D>> {
    let snap_cardinal = |dx: f64, dy: f64| -> Option<(f64, f64)> {
        if dx.hypot(dy) < 1e-4 {
            return None;
        }
        if dx.abs() >= dy.abs() {
            Some((dx.signum(), 0.0))
        } else {
            Some((0.0, dy.signum()))
        }
    };
    let na = snap_cardinal(s_launch.u - mid_a.u, s_launch.v - mid_a.v)?;
    let nb = snap_cardinal(t_launch.u - mid_b.u, t_launch.v - mid_b.v)?;

    let pad_ext = |p: &WorldPad, d: (f64, f64)| -> f64 {
        let (ew, eh) = p.effective_size();
        let rad = p.angle_deg.to_radians();
        let (s, c) = rad.sin_cos();
        ew * 0.5 * (c * d.0 + s * d.1).abs() + eh * 0.5 * (-s * d.0 + c * d.1).abs()
    };
    let r_in_a = (pad_ext(pos_a, na).max(pad_ext(neg_a, na)) + 0.30).min(pad_escape - 0.15);
    let r_in_b = (pad_ext(pos_b, nb).max(pad_ext(neg_b, nb)) + 0.30).min(pad_escape - 0.15);
    let lead = (half_pitch * 2.5 + width_mm * 0.5 + ext_clr).max(0.65);

    let s_in = Point2D::new(mid_a.u + na.0 * r_in_a, mid_a.v + na.1 * r_in_a).round4();
    let s_out = Point2D::new(s_in.u + na.0 * lead, s_in.v + na.1 * lead).round4();
    let t_in = Point2D::new(mid_b.u + nb.0 * r_in_b, mid_b.v + nb.1 * r_in_b).round4();
    let t_out = Point2D::new(t_in.u + nb.0 * lead, t_in.v + nb.1 * lead).round4();

    let du = t_out.u - s_out.u;
    let dv = t_out.v - s_out.v;
    let mut raw = vec![s_in, s_out];
    if du.abs() > dv.abs() + 0.5 {
        let diag = dv.abs();
        let h_each = (du.abs() - diag) * 0.5;
        let m1 = Point2D::new(s_out.u + du.signum() * h_each, s_out.v).round4();
        let m2 = Point2D::new(t_out.u - du.signum() * h_each, t_out.v).round4();
        raw.push(m1);
        raw.push(m2);
    } else if dv.abs() > du.abs() + 0.5 {
        let diag = du.abs();
        let v_each = (dv.abs() - diag) * 0.5;
        let m1 = Point2D::new(s_out.u, s_out.v + dv.signum() * v_each).round4();
        let m2 = Point2D::new(t_out.u, t_out.v - dv.signum() * v_each).round4();
        raw.push(m1);
        raw.push(m2);
    } else {
        let bridge = octilinearize_polyline(&[s_out, t_out]);
        raw.extend(bridge.into_iter().skip(1).take(1));
    }
    raw.push(t_out);
    raw.push(t_in);
    let collapsed = coalesce_collinear_octilinear(&raw);

    // Chamfer any 90° corners by `chamf` so offset polylines stay 100% 45°-octilinear with zero miter collapse!
    let chamf = (half_pitch * 1.45).clamp(0.24, lead * 0.45);
    let mut out: Vec<Point2D> = Vec::with_capacity(collapsed.len() + 4);
    for i in 0..collapsed.len() {
        if i == 0 || i + 1 == collapsed.len() {
            out.push(collapsed[i]);
            continue;
        }
        let prev = collapsed[i - 1];
        let curr = collapsed[i];
        let next = collapsed[i + 1];
        let l1 = prev.dist(curr);
        let l2 = curr.dist(next);
        if l1 <= 1e-4 || l2 <= 1e-4 {
            continue;
        }
        let u1 = ((curr.u - prev.u) / l1, (curr.v - prev.v) / l1);
        let u2 = ((next.u - curr.u) / l2, (next.v - curr.v) / l2);
        let dot = u1.0 * u2.0 + u1.1 * u2.1;
        if dot.abs() < 0.15 {
            let c = chamf.min(l1 * 0.44).min(l2 * 0.44);
            if c >= 0.12 {
                out.push(Point2D::new(curr.u - u1.0 * c, curr.v - u1.1 * c).round4());
                out.push(Point2D::new(curr.u + u2.0 * c, curr.v + u2.1 * c).round4());
                continue;
            }
        }
        out.push(curr);
    }
    let final_cl = coalesce_collinear_octilinear(&out);
    if final_cl.len() >= 2 {
        Some(final_cl)
    } else {
        None
    }
}

/// Insert up to 3 DRC-verified outward-bowing 45° trapezoidal phase-matching bumps on the shorter
/// diffpair member whenever intra-pair length skew exceeds `dp.max_skew_mm`.
#[allow(clippy::too_many_arguments)]
fn try_phase_match_diffpair(
    board: &BoardState,
    outline: &CachedOutline,
    all_pads: &[WorldPad],
    net_clr_map: &HashMap<String, f64>,
    dp: &DiffPairConstraint,
    ext_clr: f64,
    min_gap: f64,
    provenance: &Provenance,
    locked: bool,
    pos_tracks: &mut Vec<TrackSegment>,
    pos_vias: &[Via],
    neg_tracks: &mut Vec<TrackSegment>,
    neg_vias: &[Via],
    p_cnt: &mut usize,
    n_cnt: &mut usize,
) {
    if dp.max_skew_mm <= 0.0 {
        return;
    }
    let via_h = board.stackup.thickness_mm.max(0.0);
    let total_len = |tr: &[TrackSegment], vs: &[Via]| -> f64 {
        tr.iter().map(TrackSegment::length_mm).sum::<f64>() + (vs.len() as f64) * via_h
    };
    let req_internal = min_gap.max(board.rules.min_clearance_mm);
    let k_extra = 2.0 * (std::f64::consts::SQRT_2 - 1.0); // 0.828427 per mm of 45° bump amplitude

    for _round in 0..3 {
        let lp = total_len(pos_tracks, pos_vias);
        let ln = total_len(neg_tracks, neg_vias);
        let skew = (lp - ln).abs();
        if skew <= dp.max_skew_mm - 1e-3 {
            break;
        }
        let bump_pos = lp < ln;
        let (short_tracks, short_vias, long_tracks, long_vias, net_name, cnt) = if bump_pos {
            (
                pos_tracks as &mut Vec<TrackSegment>,
                pos_vias,
                neg_tracks as &[TrackSegment],
                neg_vias,
                &dp.pos_net,
                p_cnt as &mut usize,
            )
        } else {
            (
                neg_tracks as &mut Vec<TrackSegment>,
                neg_vias,
                pos_tracks as &[TrackSegment],
                pos_vias,
                &dp.neg_net,
                n_cnt as &mut usize,
            )
        };

        // Rank candidate straight segments (longest first, >= 1.1 mm)
        let mut cands: Vec<(usize, f64)> = short_tracks
            .iter()
            .enumerate()
            .map(|(i, s)| (i, s.length_mm()))
            .filter(|&(_, l)| l >= 1.1)
            .collect();
        cands.sort_by(|a, b| b.1.total_cmp(&a.1));

        let mut applied = false;
        'seg_loop: for (seg_idx, seg_len) in cands {
            let seg = short_tracks[seg_idx].clone();
            let dir_u = (seg.end.u - seg.start.u) / seg_len;
            let dir_v = (seg.end.v - seg.start.v) / seg_len;
            // Only bump horizontal or vertical segments so 45° ramps remain strictly octilinear!
            if dir_u.abs() > 1e-3 && dir_v.abs() > 1e-3 {
                continue;
            }
            let nu = -dir_v;
            let nv = dir_u;
            let mid = seg.start.lerp(seg.end, 0.5);

            // Prefer bowing AWAY from the sibling trace!
            let sibling_dist = |sign: f64| -> f64 {
                let probe = Point2D::new(mid.u + sign * nu * 0.5, mid.v + sign * nv * 0.5);
                long_tracks
                    .iter()
                    .filter(|s| s.layer == seg.layer)
                    .map(|s| {
                        kinection_model::geom::point_to_segment_distance(probe, s.start, s.end)
                    })
                    .fold(f64::INFINITY, f64::min)
            };
            let signs = if sibling_dist(1.0) >= sibling_dist(-1.0) {
                [1.0_f64, -1.0_f64]
            } else {
                [-1.0_f64, 1.0_f64]
            };

            let max_amp = ((seg_len - 0.36) * 0.44).min(1.5);
            let target_amp = (skew / k_extra).clamp(0.16, max_amp);
            if max_amp < 0.16 {
                continue;
            }

            for sign in signs {
                for scale in [1.0, 0.72, 0.48] {
                    let amp = (target_amp * scale).min(max_amp);
                    if amp < 0.15 {
                        continue;
                    }
                    let flat = (seg_len - 2.0 * amp - 0.30).clamp(0.12, 0.45);
                    let total_span = 2.0 * amp + flat;
                    if total_span >= seg_len - 0.14 {
                        continue;
                    }
                    let s0 = 0.5 * (seg_len - total_span);
                    let p0 =
                        Point2D::new(seg.start.u + dir_u * s0, seg.start.v + dir_v * s0).round4();
                    let p1 = Point2D::new(
                        p0.u + dir_u * amp + sign * nu * amp,
                        p0.v + dir_v * amp + sign * nv * amp,
                    )
                    .round4();
                    let p2 = Point2D::new(p1.u + dir_u * flat, p1.v + dir_v * flat).round4();
                    let p3 = Point2D::new(
                        p2.u + dir_u * amp - sign * nu * amp,
                        p2.v + dir_v * amp - sign * nv * amp,
                    )
                    .round4();
                    let pts = [seg.start, p0, p1, p2, p3, seg.end];
                    let fixed_ok = pts.windows(2).all(|w| {
                        w[0].dist(w[1]) <= 1e-5
                            || is_track_segment_clean(
                                board,
                                outline,
                                all_pads,
                                net_clr_map,
                                net_name,
                                ext_clr,
                                &seg.layer,
                                w[0],
                                w[1],
                                seg.width_mm,
                            )
                    });
                    if !fixed_ok {
                        continue;
                    }
                    let mut bump_segs = Vec::new();
                    let mut trial_cnt = *cnt;
                    emit_segments_into(
                        net_name,
                        &seg.layer,
                        seg.width_mm,
                        provenance,
                        locked,
                        &pts,
                        &mut trial_cnt,
                        &mut bump_segs,
                    );
                    if copper_sets_conflict(
                        board,
                        &bump_segs,
                        short_vias,
                        req_internal,
                        long_tracks,
                        long_vias,
                        req_internal,
                    ) {
                        continue;
                    }
                    // Also check bump segments don't self-conflict or collide with any other segment of same net?
                    // (Same-net overlap is electrically legal, though verify we didn't fold onto non-adjacent own segments)
                    short_tracks.splice(seg_idx..=seg_idx, bump_segs);
                    *cnt = trial_cnt;
                    applied = true;
                    break 'seg_loop;
                }
            }
        }
        if !applied {
            break;
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn attach_dp_pad(
    board: &BoardState,
    outline: &CachedOutline,
    all_pads: &[WorldPad],
    net_clr_map: &HashMap<String, f64>,
    mouth_lanes: &[PadMouthLane],
    fixed_tracks: &[TrackSegment],
    fixed_vias: &[Via],
    corr: Option<&RoutingCorridor>,
    net_name: &str,
    pad: &WorldPad,
    trunk_ep: Point2D,
    sibling_pad_pt: Point2D,
    sibling_ep: Point2D,
    trunk_layer: &str,
    is_start: bool,
    width_mm: f64,
    min_entry_w: f64,
    ext_clr: f64,
    min_gap: f64,
    via_diam: f64,
    via_drill: f64,
    provenance: &Provenance,
    locked: bool,
    sibling_tracks: &[TrackSegment],
    sibling_vias: &[Via],
    tracks_out: &mut Vec<TrackSegment>,
    vias_out: &mut Vec<Via>,
    cnt: &mut usize,
) -> bool {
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

    let pad_layer = if pad.copper_layers.iter().any(|l| l == trunk_layer) {
        trunk_layer.to_string()
    } else if let Some(first_cu) = pad.copper_layers.first() {
        first_cu.clone()
    } else {
        return false;
    };

    let req_internal = min_gap.max(board.rules.min_clearance_mm);
    let mut added_via: Option<Via> = None;
    if pad_layer != trunk_layer {
        if !is_via_site_allowed_for_job(
            board,
            outline,
            all_pads,
            net_clr_map,
            mouth_lanes,
            fixed_tracks,
            fixed_vias,
            net_name,
            0,
            width_mm,
            ext_clr,
            via_diam,
            via_drill,
            corr,
            trunk_ep.round4(),
            false,
        ) {
            return false;
        }
        let v = Via {
            id: deterministic_uuid(&[
                "dp_via",
                net_name,
                &format!("{:.4},{:.4}", trunk_ep.u, trunk_ep.v),
            ]),
            net: net_name.to_string(),
            at: trunk_ep.round4(),
            diameter_mm: round4(via_diam),
            drill_mm: round4(via_drill),
            layers: (first_layer, last_layer),
            provenance: provenance.clone(),
            locked,
        };
        if copper_sets_conflict(
            board,
            &[],
            std::slice::from_ref(&v),
            req_internal,
            sibling_tracks,
            sibling_vias,
            req_internal,
        ) {
            return false;
        }
        added_via = Some(v);
    }

    if pad.center.dist(trunk_ep) <= 1e-4 {
        if let Some(v) = added_via {
            vias_out.push(v);
        }
        return true;
    }

    let (a, b) = if is_start {
        (pad.center.round4(), trunk_ep.round4())
    } else {
        (trunk_ep.round4(), pad.center.round4())
    };
    let cand_a = octilinearize_polyline(&[a, b]);
    let cand_b = {
        let mut rev = octilinearize_polyline(&[b, a]);
        rev.reverse();
        rev
    };
    let sibling_mid = sibling_pad_pt.lerp(sibling_ep, 0.5);
    let score_outward = |pts: &[Point2D]| -> f64 {
        pts.windows(2)
            .map(|w| {
                kinection_model::geom::point_to_segment_distance(sibling_pad_pt, w[0], w[1])
                    .min(kinection_model::geom::point_to_segment_distance(
                        sibling_ep, w[0], w[1],
                    ))
                    .min(kinection_model::geom::point_to_segment_distance(
                        sibling_mid,
                        w[0],
                        w[1],
                    ))
            })
            .fold(f64::INFINITY, f64::min)
    };
    let ordered_cands = if score_outward(&cand_b) > score_outward(&cand_a) + 1e-5 {
        [&cand_b, &cand_a]
    } else {
        [&cand_a, &cand_b]
    };

    let mut try_ws = vec![width_mm];
    if min_entry_w + 1e-4 < width_mm {
        try_ws.push(min_entry_w);
    }
    for w_stub in try_ws {
        for pts in ordered_cands {
            let ok = pts.windows(2).all(|w| {
                w[0].dist(w[1]) <= 1e-5
                    || is_track_segment_clean(
                        board,
                        outline,
                        all_pads,
                        net_clr_map,
                        net_name,
                        ext_clr,
                        &pad_layer,
                        w[0],
                        w[1],
                        w_stub,
                    )
            });
            if !ok {
                continue;
            }
            let mut trial_segs = Vec::new();
            let mut trial_cnt = *cnt;
            emit_segments_into(
                net_name,
                &pad_layer,
                w_stub,
                provenance,
                locked,
                pts,
                &mut trial_cnt,
                &mut trial_segs,
            );
            let via_slice = added_via.as_slice();
            if copper_sets_conflict(
                board,
                &trial_segs,
                via_slice,
                req_internal,
                sibling_tracks,
                sibling_vias,
                req_internal,
            ) {
                continue;
            }
            if let Some(v) = added_via {
                vias_out.push(v);
            }
            *cnt = trial_cnt;
            tracks_out.extend(trial_segs);
            return true;
        }
    }
    false
}

#[allow(clippy::too_many_arguments)]
fn verify_dp_copper(
    board: &BoardState,
    outline: &CachedOutline,
    all_pads: &[WorldPad],
    net_clr_map: &HashMap<String, f64>,
    mouth_lanes: &[PadMouthLane],
    fixed_tracks: &[TrackSegment],
    fixed_vias: &[Via],
    corr: Option<&RoutingCorridor>,
    ext_clr: f64,
    min_gap: f64,
    pos_tracks: Vec<TrackSegment>,
    pos_vias: Vec<Via>,
    neg_tracks: Vec<TrackSegment>,
    neg_vias: Vec<Via>,
) -> Option<DiffPairCopper> {
    for seg in pos_tracks.iter().chain(neg_tracks.iter()) {
        if !is_track_segment_clean(
            board,
            outline,
            all_pads,
            net_clr_map,
            &seg.net,
            ext_clr,
            &seg.layer,
            seg.start,
            seg.end,
            seg.width_mm,
        ) {
            return None;
        }
    }
    for via in pos_vias.iter().chain(neg_vias.iter()) {
        if !is_via_site_allowed_for_job(
            board,
            outline,
            all_pads,
            net_clr_map,
            mouth_lanes,
            fixed_tracks,
            fixed_vias,
            &via.net,
            0,
            board.rules.min_track_width_mm,
            ext_clr,
            via.diameter_mm,
            via.drill_mm,
            corr,
            via.at,
            false,
        ) {
            return None;
        }
    }
    let req_internal = min_gap.max(board.rules.min_clearance_mm);
    if copper_sets_conflict(
        board,
        &pos_tracks,
        &pos_vias,
        req_internal,
        &neg_tracks,
        &neg_vias,
        req_internal,
    ) {
        return None;
    }
    Some((pos_tracks, pos_vias, neg_tracks, neg_vias))
}
