mod escape;

use self::escape::{
    attach_dp_pad, attach_extra_dp_sibling_pads, build_broadside_aligned_centerlines,
    materialize_and_verify_single_layer_dp, smooth_centerline_for_offset, try_phase_match_diffpair,
    verify_dp_copper, wrap_centerline_broadside, DiffPairCopper,
};
use super::embed::{
    emit_segments_into, synthesize_octilinear_run, two_octilinear_bridges, ContinuousRouteEnv,
};
use super::portal_graph::{
    build_board_portal_graph, build_job_topo_mask, is_via_site_allowed_for_job,
    search_topological_branch, PortalCongestion, TopoEndpointSeed,
};
use super::{AutoRouteConfig, RouteJob, RoutedSolution};
use crate::geom_util::{build_net_clearance_map, coalesce_collinear_octilinear, CachedOutline};
use crate::manual::offset_octilinear_polyline;
use kinection_model::{
    codes, deterministic_uuid, round4, BoardState, Diagnostic, DiffPairConstraint, Point2D,
    Provenance, Rect2D, TrackSegment, Via, WorldPad,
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

        match try_route_one_coupled_diffpair(
            board,
            &outline,
            &net_clr_map,
            dp,
            cfg,
            &provenance,
            deadline,
        ) {
            Ok(()) => {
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
            }
            Err(reason) => {
                if dp.max_uncoupled_mm.is_some_and(|m| m <= 1e-4) {
                    outcome.failed_strict_nets.insert(dp.pos_net.clone());
                    outcome.failed_strict_nets.insert(dp.neg_net.clone());
                    outcome.diagnostics.push(
                        Diagnostic::error(
                            codes::ROUTE_INFEASIBLE,
                            format!(
                                "Differential pair '{}' could not be routed coupled ({reason}) and max_uncoupled_mm = 0 forbids uncoupled single-net fallback",
                                dp.name
                            ),
                        )
                        .with_nets([dp.pos_net.clone(), dp.neg_net.clone()]),
                    );
                }
            }
        }
    }

    outcome
}

struct DiffPairEndpointGroup {
    pos_pads: Vec<WorldPad>,
    neg_pads: Vec<WorldPad>,
    center: Point2D,
}

/// Cluster all pads of `(pos_net, neg_net)` into endpoint groups (supporting both same-component
/// multi-pad receptacles like USB-C and cross-component paired series resistors like R8/R9).
fn collect_diffpair_endpoint_groups(
    pos_pads: &[WorldPad],
    neg_pads: &[WorldPad],
) -> Vec<DiffPairEndpointGroup> {
    let mut all_ep: Vec<(bool, WorldPad)> = Vec::with_capacity(pos_pads.len() + neg_pads.len());
    for p in pos_pads {
        all_ep.push((true, p.clone()));
    }
    for n in neg_pads {
        all_ep.push((false, n.clone()));
    }
    let n_all = all_ep.len();
    let mut visited = vec![false; n_all];
    let mut groups: Vec<DiffPairEndpointGroup> = Vec::new();

    for i in 0..n_all {
        if visited[i] {
            continue;
        }
        visited[i] = true;
        let mut comp_pos: Vec<WorldPad> = Vec::new();
        let mut comp_neg: Vec<WorldPad> = Vec::new();
        let mut q = vec![i];
        let mut head = 0usize;
        while head < q.len() {
            let cur = q[head];
            head += 1;
            let (is_p, ref pad) = all_ep[cur];
            if is_p {
                comp_pos.push(pad.clone());
            } else {
                comp_neg.push(pad.clone());
            }
            for j in 0..n_all {
                if visited[j] {
                    continue;
                }
                let op = &all_ep[j].1;
                let same_comp = op.component_path == pad.component_path;
                let thresh = if same_comp { 4.2 } else { 4.5 };
                if op.center.dist(pad.center) <= thresh {
                    visited[j] = true;
                    q.push(j);
                }
            }
        }
        if comp_pos.is_empty() || comp_neg.is_empty() {
            continue;
        }
        let mut sum_u = 0.0;
        let mut sum_v = 0.0;
        let cnt = (comp_pos.len() + comp_neg.len()) as f64;
        for p in comp_pos.iter().chain(comp_neg.iter()) {
            sum_u += p.center.u;
            sum_v += p.center.v;
        }
        groups.push(DiffPairEndpointGroup {
            pos_pads: comp_pos,
            neg_pads: comp_neg,
            center: Point2D::new(sum_u / cnt, sum_v / cnt),
        });
    }
    groups
}

/// Choose the cleanest non-crossing `(pos_a, neg_a)` and `(pos_b, neg_b)` pair from two endpoint
/// groups (preferring tight pad pitch + positive chirality alignment `(pos_a - neg_a) · (pos_b - neg_b) > 0`
/// so interleaved multi-pad receptacles like USB-C pick the matching-polarity adjacent pair!).
fn pick_chirality_matched_primary_pairs(
    ep_a: &DiffPairEndpointGroup,
    ep_b: &DiffPairEndpointGroup,
) -> (
    WorldPad,
    WorldPad,
    Vec<WorldPad>,
    Vec<WorldPad>,
    WorldPad,
    WorldPad,
) {
    let mut best: Option<(usize, usize, usize, usize, f64)> = None;
    for (pa_i, pa) in ep_a.pos_pads.iter().enumerate() {
        for (na_i, na) in ep_a.neg_pads.iter().enumerate() {
            let da = pa.center.dist(na.center);
            let va = (pa.center.u - na.center.u, pa.center.v - na.center.v);
            let la = va.0.hypot(va.1).max(1e-6);
            let ua = (va.0 / la, va.1 / la);
            for (pb_i, pb) in ep_b.pos_pads.iter().enumerate() {
                for (nb_i, nb) in ep_b.neg_pads.iter().enumerate() {
                    let db = pb.center.dist(nb.center);
                    let vb = (pb.center.u - nb.center.u, pb.center.v - nb.center.v);
                    let lb = vb.0.hypot(vb.1).max(1e-6);
                    let ub = (vb.0 / lb, vb.1 / lb);
                    // Chirality alignment: +1.0 when both pairs have identical P->N orientation
                    let align = ua.0 * ub.0 + ua.1 * ub.1;
                    let score = da + db - align * 0.85;
                    if best.is_none_or(|b| score < b.4) {
                        best = Some((pa_i, na_i, pb_i, nb_i, score));
                    }
                }
            }
        }
    }
    let (pa_i, na_i, pb_i, nb_i, _) = best.unwrap();
    let pos_a = ep_a.pos_pads[pa_i].clone();
    let neg_a = ep_a.neg_pads[na_i].clone();
    let pos_b = ep_b.pos_pads[pb_i].clone();
    let neg_b = ep_b.neg_pads[nb_i].clone();
    let mut extra_pos = Vec::new();
    for (i, p) in ep_a.pos_pads.iter().enumerate() {
        if i != pa_i {
            extra_pos.push(p.clone());
        }
    }
    for (i, p) in ep_b.pos_pads.iter().enumerate() {
        if i != pb_i {
            extra_pos.push(p.clone());
        }
    }
    let mut extra_neg = Vec::new();
    for (i, p) in ep_a.neg_pads.iter().enumerate() {
        if i != na_i {
            extra_neg.push(p.clone());
        }
    }
    for (i, p) in ep_b.neg_pads.iter().enumerate() {
        if i != nb_i {
            extra_neg.push(p.clone());
        }
    }
    (pos_a, neg_a, extra_pos, extra_neg, pos_b, neg_b)
}

fn try_route_one_coupled_diffpair(
    board: &mut BoardState,
    outline: &CachedOutline,
    net_clr_map: &HashMap<String, f64>,
    dp: &DiffPairConstraint,
    cfg: &AutoRouteConfig,
    provenance: &Provenance,
    deadline: Option<Instant>,
) -> Result<(), String> {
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
        return Err(format!(
            "insufficient placed pads ({} pos, {} neg)",
            pos_pads.len(),
            neg_pads.len()
        ));
    }

    let endpoints = collect_diffpair_endpoint_groups(&pos_pads, &neg_pads);
    if endpoints.len() < 2 {
        return Err(format!(
            "could not form 2 paired P/N endpoint groups (found {})",
            endpoints.len()
        ));
    }

    let mut best_pair_indices: Option<(usize, usize, f64)> = None;
    for i in 0..endpoints.len() {
        for j in (i + 1)..endpoints.len() {
            let d = endpoints[i].center.dist(endpoints[j].center);
            if d > 0.5 && best_pair_indices.is_none_or(|b| d > b.2) {
                best_pair_indices = Some((i, j, d));
            }
        }
    }
    let Some((ia, ib, _)) = best_pair_indices else {
        return Err("paired endpoints are coincident (< 0.5 mm apart)".into());
    };
    let (pos_a_val, neg_a_val, extra_pos_all, extra_neg_all, pos_b_val, neg_b_val) =
        pick_chirality_matched_primary_pairs(&endpoints[ia], &endpoints[ib]);
    let (pos_a, neg_a) = (&pos_a_val, &neg_a_val);
    let (pos_b, neg_b) = (&pos_b_val, &neg_b_val);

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
        return Err("diffpair net definition missing from board".into());
    };
    let ext_clr = board
        .rules
        .effective_clearance(pos_def)
        .max(board.rules.effective_clearance(neg_def));
    let (via_diam, via_drill) = board.rules.effective_via(pos_def);
    let pad_escape = dp.pad_escape_mm.unwrap_or(2.0).clamp(0.9, 6.0);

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
        priority_tier: 0,
        nominal_width_mm: bundle_width,
        min_width_mm: bundle_width,
        width_mm: bundle_width,
        clearance_mm: ext_clr,
        via_diam_mm: via_diam,
        via_drill_mm: via_drill,
        portal_pitch_mm: (bundle_width + ext_clr) as f32,
        skew_slack_mm: 0.0,
        mask: mask.clone(),
        clusters: Vec::new(),
        pad_clusters: Vec::new(),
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
                        is_steiner_tap: false,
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

    let mut stage_has_starts_a = false;
    let mut stage_has_targets_b = false;
    let mut stage_trunk_found = false;
    let mut stage_primary_attached = false;

    // Pass 1: Single-layer coupled routing across candidate layers (broadside first, then angled;
    // tries combined seeds first, then opposite-chirality broadside halves to eliminate X-crossings!)
    for max_axis_dot in [0.42, 0.76] {
        if deadline.is_some_and(|d| Instant::now() >= d) {
            break;
        }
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
            if !starts_all.is_empty() {
                stage_has_starts_a = true;
            }
            if !targets_all.is_empty() {
                stage_has_targets_b = true;
            }
            if starts_all.is_empty() || targets_all.is_empty() {
                continue;
            }

            let mut single_mask = mask.clone();
            single_mask.via_allowed.fill(false);
            let target_bb = Rect2D::new(mid_b.u, mid_b.v, mid_b.u, mid_b.v).expand(pad_escape);

            let mut seed_pairs: Vec<(&[TopoEndpointSeed], &[TopoEndpointSeed])> =
                vec![(&starts_all, &targets_all)];
            for &(s_sl, t_sl) in &[
                (starts_pos.as_slice(), targets_neg.as_slice()),
                (starts_neg.as_slice(), targets_pos.as_slice()),
                (starts_pos.as_slice(), targets_pos.as_slice()),
                (starts_neg.as_slice(), targets_neg.as_slice()),
            ] {
                if s_sl.is_empty() || t_sl.is_empty() {
                    continue;
                }
                if s_sl.len() == starts_all.len() && t_sl.len() == targets_all.len() {
                    continue;
                }
                seed_pairs.push((s_sl, t_sl));
            }
            for (s_slice, t_slice) in seed_pairs {
                if deadline.is_some_and(|d| Instant::now() >= d) {
                    break;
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

                let mut cand_centerlines: Vec<Vec<Point2D>> = Vec::with_capacity(5);
                if let Some(raw_center) = synthesize_octilinear_run(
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
                ) {
                    stage_trunk_found = true;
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
                    if centerline.len() >= 2 {
                        cand_centerlines.push(centerline);
                    }
                    if let Some(wrapped) = wrap_centerline_broadside(
                        &raw_center,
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
                        cand_centerlines.push(wrapped);
                    }
                }
                cand_centerlines.extend(build_broadside_aligned_centerlines(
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
                ));

                for cand_cl in &cand_centerlines {
                    if let Some((mut pt, pv, mut nt, nv)) = materialize_and_verify_single_layer_dp(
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
                        stage_primary_attached = true;
                        let extra_ok = attach_extra_dp_sibling_pads(
                            board,
                            outline,
                            &all_pads,
                            net_clr_map,
                            dp,
                            lname,
                            min_entry_w,
                            ext_clr,
                            min_gap,
                            pos_a,
                            pos_b,
                            neg_a,
                            neg_b,
                            &extra_pos_all,
                            &extra_neg_all,
                            provenance,
                            cfg.lock_routed,
                            &mut pt,
                            &pv,
                            &mut nt,
                            &nv,
                        );
                        if extra_ok {
                            board.tracks.extend(pt);
                            board.vias.extend(pv);
                            board.tracks.extend(nt);
                            board.vias.extend(nv);
                            return Ok(());
                        }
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
        if deadline.is_some_and(|d| Instant::now() >= d) {
            break;
        }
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
                    if let Some((mut pt, pv, mut nt, nv)) = materialize_multilayer_twin_via_dp(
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
                        stage_primary_attached = true;
                        let last_l = pt
                            .last()
                            .map(|t| t.layer.as_str())
                            .unwrap_or("F.Cu")
                            .to_string();
                        if attach_extra_dp_sibling_pads(
                            board,
                            outline,
                            &all_pads,
                            net_clr_map,
                            dp,
                            &last_l,
                            min_entry_w,
                            ext_clr,
                            min_gap,
                            pos_a,
                            pos_b,
                            neg_a,
                            neg_b,
                            &extra_pos_all,
                            &extra_neg_all,
                            provenance,
                            cfg.lock_routed,
                            &mut pt,
                            &pv,
                            &mut nt,
                            &nv,
                        ) {
                            board.tracks.extend(pt);
                            board.vias.extend(pv);
                            board.tracks.extend(nt);
                            board.vias.extend(nv);
                            return Ok(());
                        }
                    }
                }
            }
        }
    }

    let stage_msg = if !stage_has_starts_a {
        format!(
            "no obstacle-free launch seed at endpoint A ({:.2}, {:.2}) [{}.{} / {}.{}]",
            mid_a.u,
            mid_a.v,
            pos_a.component_path,
            pos_a.pad_number,
            neg_a.component_path,
            neg_a.pad_number
        )
    } else if !stage_has_targets_b {
        format!(
            "no obstacle-free launch seed at endpoint B ({:.2}, {:.2}) [{}.{} / {}.{}]",
            mid_b.u,
            mid_b.v,
            pos_b.component_path,
            pos_b.pad_number,
            neg_b.component_path,
            neg_b.pad_number
        )
    } else if !stage_trunk_found {
        format!(
            "coupled trunk infeasible between A ({:.2}, {:.2}) and B ({:.2}, {:.2})",
            mid_a.u, mid_a.v, mid_b.u, mid_b.v
        )
    } else if !stage_primary_attached {
        format!(
            "pad escape/attachment failed between A ({:.2}, {:.2}) and B ({:.2}, {:.2})",
            mid_a.u, mid_a.v, mid_b.u, mid_b.v
        )
    } else {
        format!(
            "secondary same-net pad bridge failed at multi-pad endpoint near ({:.2}, {:.2}) / ({:.2}, {:.2})",
            mid_a.u, mid_a.v, mid_b.u, mid_b.v
        )
    };
    Err(stage_msg)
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
