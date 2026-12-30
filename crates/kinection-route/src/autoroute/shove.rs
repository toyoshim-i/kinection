use super::embed::{
    compute_copper_bbox, embed_job_branches, emit_segments_into, synthesize_octilinear_run,
    two_octilinear_bridges, ContinuousRouteEnv,
};
use super::portal_graph::{is_via_site_allowed_for_job, PortalCongestion};
use super::{route_job_topological, AutoRouteConfig, RouteJob, RoutedSolution};
use crate::geom_util::copper_sets_conflict;
use kinection_model::geom::{point_to_segment_distance, segment_to_segment_distance};
use kinection_model::{deterministic_uuid, Point2D, Provenance, TrackSegment, Via};
use std::collections::BTreeSet;
use std::time::Instant;

/// Continuous Geometric Push-and-Shove (PNS):
/// When `job_idx` cannot route conflict-free directly because 1..K unlocked peer solutions sit
/// across its corridor or pad escape, first generate `job_idx`'s taut fixed-clean route, then
/// push conflicting unlocked peers aside (first via fast lateral normal segment sliding, and if
/// topology requires wrapping around a new vertex/via, via recursive walkaround re-embedding up to
/// `cfg.shove_depth`), committing atomically iff every pushed net remains 100% DRC-clean!
#[allow(clippy::too_many_arguments)]
pub(super) fn try_push_and_shove_route(
    env: &ContinuousRouteEnv<'_>,
    congestion: &mut PortalCongestion,
    jobs: &[RouteJob],
    solutions: &mut [Option<RoutedSolution>],
    job_idx: usize,
    cfg: &AutoRouteConfig,
    provenance: &Provenance,
) -> bool {
    if cfg.shove_depth == 0 {
        return false;
    }

    // 1. Obtain `job_idx`'s desired route ignoring (or gently penalizing) unlocked peer copper
    let Some(branches) = route_job_topological(env.pgraph, congestion, &jobs[job_idx], 0.6) else {
        return false;
    };
    let Some(desired_sol) = embed_job_branches(
        env, congestion, jobs, solutions, job_idx, &branches, cfg, provenance, 0.6, false,
    ) else {
        return false;
    };

    // Identify unlocked peer solutions conflicting with `desired_sol`
    let victims = find_conflicting_peers(env.board, jobs, solutions, job_idx, &desired_sol);
    if victims.is_empty() {
        congestion.stamp_branches(
            env.pgraph,
            job_idx,
            jobs[job_idx].portal_pitch_mm,
            &desired_sol.branches,
        );
        solutions[job_idx] = Some(desired_sol);
        return true;
    }
    if victims.len() > 4 {
        return false;
    }

    // Transactional snapshot of `solutions` and `congestion`
    let backup_solutions = solutions.to_vec();
    let backup_congestion = congestion.clone();

    if let Some(old) = solutions[job_idx].take() {
        congestion.unstamp_branches(job_idx, &old.branches);
    }
    congestion.stamp_branches(
        env.pgraph,
        job_idx,
        jobs[job_idx].portal_pitch_mm,
        &desired_sol.branches,
    );
    solutions[job_idx] = Some(desired_sol);

    let mut frozen = BTreeSet::new();
    frozen.insert(job_idx);

    let ok = shove_victims_recursive(
        env,
        congestion,
        jobs,
        solutions,
        &victims,
        &mut frozen,
        cfg.shove_depth,
        cfg,
        provenance,
    );

    if ok {
        true
    } else {
        solutions.clone_from_slice(&backup_solutions);
        *congestion = backup_congestion;
        false
    }
}

fn find_conflicting_peers(
    board: &kinection_model::BoardState,
    jobs: &[RouteJob],
    solutions: &[Option<RoutedSolution>],
    self_idx: usize,
    cand: &RoutedSolution,
) -> Vec<usize> {
    let mut out = Vec::new();
    for (pj, sol_opt) in solutions.iter().enumerate() {
        if pj == self_idx {
            continue;
        }
        let Some(psol) = sol_opt else {
            continue;
        };
        if !cand.bbox.expand(1.0).intersects(psol.bbox) {
            continue;
        }
        if copper_sets_conflict(
            board,
            &cand.tracks,
            &cand.vias,
            jobs[self_idx].clearance_mm,
            &psol.tracks,
            &psol.vias,
            jobs[pj].clearance_mm,
        ) {
            out.push(pj);
        }
    }
    out
}

#[allow(clippy::too_many_arguments)]
fn shove_victims_recursive(
    env: &ContinuousRouteEnv<'_>,
    congestion: &mut PortalCongestion,
    jobs: &[RouteJob],
    solutions: &mut [Option<RoutedSolution>],
    victims: &[usize],
    frozen: &mut BTreeSet<usize>,
    depth_rem: usize,
    cfg: &AutoRouteConfig,
    provenance: &Provenance,
) -> bool {
    if depth_rem == 0 {
        return false;
    }

    for &vj in victims {
        if frozen.contains(&vj) {
            return false;
        }
        // First try fast continuous victim-via nudge and/or lateral segment slide on `solutions[vj]`!
        let nudged_via =
            try_continuous_via_nudge(env, jobs, solutions, vj, provenance, cfg.lock_routed);
        let slid_seg =
            try_lateral_segment_slide(env, jobs, solutions, vj, provenance, cfg.lock_routed);
        if nudged_via || slid_seg {
            let next_victims = find_conflicting_peers(
                env.board,
                jobs,
                solutions,
                vj,
                solutions[vj].as_ref().unwrap(),
            );
            if next_victims.is_empty() {
                continue;
            }
            if !next_victims.iter().any(|nv| frozen.contains(nv)) {
                frozen.insert(vj);
                let sub_ok = shove_victims_recursive(
                    env,
                    congestion,
                    jobs,
                    solutions,
                    &next_victims,
                    frozen,
                    depth_rem - 1,
                    cfg,
                    provenance,
                );
                frozen.remove(&vj);
                if sub_ok {
                    continue;
                }
            }
        }

        // Second: Walkaround re-embed `vj` strictly avoiding all `frozen` solutions (and ideally all peers)!
        if let Some(old_v) = solutions[vj].take() {
            congestion.unstamp_branches(vj, &old_v.branches);
        }
        let Some(v_branches) = route_job_topological(env.pgraph, congestion, &jobs[vj], 6.0) else {
            return false;
        };

        // Conflict-free single-level walkaround against ALL peers (multi-hop domino shoving
        // uses fast O(1) geometric `try_lateral_segment_slide` above to avoid exponential A* branching!)
        if let Some(clean_sol) = embed_job_branches(
            env,
            congestion,
            jobs,
            solutions,
            vj,
            &v_branches,
            cfg,
            provenance,
            8.0,
            true,
        ) {
            congestion.stamp_branches(
                env.pgraph,
                vj,
                jobs[vj].portal_pitch_mm,
                &clean_sol.branches,
            );
            solutions[vj] = Some(clean_sol);
            continue;
        }

        return false;
    }

    true
}

/// Fast continuous via Push-and-Shove: nudges unlocked victim vias away from encroaching
/// aggressor tracks/vias and re-bridges every incident track cleanly with 45° octilinear segments.
fn try_continuous_via_nudge(
    env: &ContinuousRouteEnv<'_>,
    jobs: &[RouteJob],
    solutions: &mut [Option<RoutedSolution>],
    vj: usize,
    provenance: &Provenance,
    locked: bool,
) -> bool {
    let Some(orig_sol) = solutions[vj].clone() else {
        return false;
    };
    if orig_sol.vias.is_empty() {
        return false;
    }
    let v_job = &jobs[vj];
    let corr = env.board.corridor_for_net(&v_job.net);

    let mut agg_tracks: Vec<(TrackSegment, f64)> = Vec::new();
    let mut agg_vias: Vec<(Via, f64)> = Vec::new();
    for (oj, o_opt) in solutions.iter().enumerate() {
        if oj == vj {
            continue;
        }
        if let Some(osol) = o_opt {
            if osol.bbox.expand(1.2).intersects(orig_sol.bbox) {
                for t in &osol.tracks {
                    agg_tracks.push((t.clone(), jobs[oj].clearance_mm));
                }
                for v in &osol.vias {
                    agg_vias.push((v.clone(), jobs[oj].clearance_mm));
                }
            }
        }
    }
    if agg_tracks.is_empty() && agg_vias.is_empty() {
        return false;
    }

    let d45 = std::f64::consts::FRAC_1_SQRT_2;
    let base_dirs = [
        (1.0, 0.0),
        (-1.0, 0.0),
        (0.0, 1.0),
        (0.0, -1.0),
        (d45, d45),
        (-d45, d45),
        (d45, -d45),
        (-d45, -d45),
    ];

    let mut new_vias = orig_sol.vias.clone();
    let mut new_tracks = orig_sol.tracks.clone();
    let mut any_nudged = false;
    let mut seg_cnt = new_tracks.len() + 100;

    for via in &mut new_vias {
        let orig_pt = via.at;
        // Never nudge a via that anchors an explicit T-tap junction of a multi-terminal branch (#29)!
        if orig_sol
            .tap_points
            .iter()
            .any(|(_, tp)| tp.dist(orig_pt) <= 0.05)
        {
            return false;
        }
        let vr = via.diameter_mm * 0.5;
        let dr = via.drill_mm * 0.5;

        let mut worst_deficit = 0.0_f64;
        let mut push_vec = (1.0_f64, 0.0_f64);

        for (at, a_clr) in &agg_tracks {
            if !env.board.via_spans_layer(via, &at.layer) {
                continue;
            }
            let req = vr + at.width_mm * 0.5 + v_job.clearance_mm.max(*a_clr);
            let (proj, _) = orig_pt.project_onto_segment(at.start, at.end);
            let dist = orig_pt.dist(proj);
            if dist < req - 1e-4 {
                let def = req - dist + 0.04;
                if def > worst_deficit {
                    worst_deficit = def;
                    let du = orig_pt.u - proj.u;
                    let dv = orig_pt.v - proj.v;
                    let dl = du.hypot(dv);
                    if dl > 1e-5 {
                        push_vec = (du / dl, dv / dl);
                    } else {
                        let sl = at.start.dist(at.end).max(1e-6);
                        push_vec = (-(at.end.v - at.start.v) / sl, (at.end.u - at.start.u) / sl);
                    }
                }
            }
        }
        for (av, a_clr) in &agg_vias {
            let req_cu = vr + av.diameter_mm * 0.5 + v_job.clearance_mm.max(*a_clr);
            let req_hole = dr + av.drill_mm * 0.5 + env.board.rules.min_hole_to_hole_mm;
            let req = req_cu.max(req_hole);
            let dist = orig_pt.dist(av.at);
            if dist < req - 1e-4 {
                let def = req - dist + 0.04;
                if def > worst_deficit {
                    worst_deficit = def;
                    let du = orig_pt.u - av.at.u;
                    let dv = orig_pt.v - av.at.v;
                    let dl = du.hypot(dv);
                    if dl > 1e-5 {
                        push_vec = (du / dl, dv / dl);
                    }
                }
            }
        }

        if worst_deficit <= 0.0 {
            continue;
        }

        // Order candidate nudge directions prioritizing away from aggressor
        let mut dirs = Vec::with_capacity(11);
        dirs.push(push_vec);
        dirs.push((
            push_vec.0 * d45 - push_vec.1 * d45,
            push_vec.0 * d45 + push_vec.1 * d45,
        ));
        dirs.push((
            push_vec.0 * d45 + push_vec.1 * d45,
            -push_vec.0 * d45 + push_vec.1 * d45,
        ));
        dirs.extend_from_slice(&base_dirs);

        let mut nudged_this = false;
        'cand_via: for extra in [0.04, 0.25, 0.55, 0.90] {
            let r = worst_deficit + extra;
            for &(du, dv) in &dirs {
                let cand_pt = Point2D::new(orig_pt.u + du * r, orig_pt.v + dv * r).round4();
                if !is_via_site_allowed_for_job(
                    env.board,
                    env.outline,
                    env.all_pads,
                    env.net_clr_map,
                    &env.pgraph.mouth_lanes,
                    env.fixed_tracks,
                    env.fixed_vias,
                    &v_job.net,
                    v_job.net_id,
                    v_job.width_mm,
                    v_job.clearance_mm,
                    via.diameter_mm,
                    via.drill_mm,
                    corr,
                    cand_pt,
                    false,
                ) {
                    continue;
                }
                // Check cand_pt clears all current aggressors
                let clears_agg = agg_tracks.iter().all(|(at, a_clr)| {
                    !env.board.via_spans_layer(via, &at.layer)
                        || point_to_segment_distance(cand_pt, at.start, at.end)
                            >= vr + at.width_mm * 0.5 + v_job.clearance_mm.max(*a_clr) - 1e-4
                }) && agg_vias.iter().all(|(av, a_clr)| {
                    let req = (vr + av.diameter_mm * 0.5 + v_job.clearance_mm.max(*a_clr))
                        .max(dr + av.drill_mm * 0.5 + env.board.rules.min_hole_to_hole_mm);
                    cand_pt.dist(av.at) >= req - 1e-4
                });
                if !clears_agg {
                    continue;
                }

                // Re-bridge every track segment incident to `orig_pt` cleanly onto `cand_pt`!
                let mut rebuilt: Vec<TrackSegment> = Vec::with_capacity(new_tracks.len() + 4);
                let mut trial_cnt = seg_cnt;
                let mut all_ok = true;
                for seg in &new_tracks {
                    let hits_start = seg.start.dist(orig_pt) < 1e-3;
                    let hits_end = seg.end.dist(orig_pt) < 1e-3;
                    if !hits_start && !hits_end {
                        rebuilt.push(seg.clone());
                        continue;
                    }
                    let Some(li) = env
                        .pgraph
                        .layers
                        .iter()
                        .position(|l| l.layer_name == seg.layer)
                    else {
                        all_ok = false;
                        break;
                    };
                    let (p_from, p_to) = if hits_start && hits_end {
                        (cand_pt, cand_pt)
                    } else if hits_start {
                        (cand_pt, seg.end)
                    } else {
                        (seg.start, cand_pt)
                    };
                    let [b0, b1] = two_octilinear_bridges(p_from, p_to);
                    let mut picked_bridge = None;
                    for br in [&b0, &b1] {
                        let ok = br.windows(2).all(|w| {
                            w[0].dist(w[1]) <= 1e-6
                                || (env.is_segment_fixed_clean(
                                    &v_job.net,
                                    v_job.clearance_mm,
                                    li,
                                    seg.width_mm,
                                    corr,
                                    &v_job.pads,
                                    w[0],
                                    w[1],
                                ) && !env.pgraph.mouth_lanes.iter().any(|lane| {
                                    lane.net_id != v_job.net_id
                                        && lane.segment_crosses_lane_with_width(
                                            w[0],
                                            w[1],
                                            li,
                                            seg.width_mm,
                                        )
                                }))
                        });
                        if ok {
                            picked_bridge = Some(br);
                            break;
                        }
                    }
                    if let Some(br) = picked_bridge {
                        emit_segments_into(
                            &v_job.net,
                            &seg.layer,
                            seg.width_mm,
                            provenance,
                            locked,
                            br,
                            &mut trial_cnt,
                            &mut rebuilt,
                        );
                    } else {
                        all_ok = false;
                        break;
                    }
                }

                if all_ok {
                    via.at = cand_pt;
                    via.id = deterministic_uuid(&[
                        "auto_via_nudge",
                        &v_job.net,
                        &format!("{:.4},{:.4}", cand_pt.u, cand_pt.v),
                    ]);
                    new_tracks = rebuilt;
                    seg_cnt = trial_cnt;
                    any_nudged = true;
                    nudged_this = true;
                    break 'cand_via;
                }
            }
        }
        if !nudged_this {
            return false;
        }
    }

    if !any_nudged {
        return false;
    }

    let bbox = compute_copper_bbox(&new_tracks, &new_vias);
    solutions[vj] = Some(RoutedSolution {
        branches: orig_sol.branches,
        tracks: new_tracks,
        vias: new_vias,
        tap_points: orig_sol.tap_points,
        bbox,
    });
    true
}

/// Fast geometric lateral slide: shifts encroached interior octilinear segments of `vj` along their
/// normal by the exact clearance deficit and re-bridges their endpoints with $45^\circ$ octilinear bevels.
fn try_lateral_segment_slide(
    env: &ContinuousRouteEnv<'_>,
    jobs: &[RouteJob],
    solutions: &mut [Option<RoutedSolution>],
    vj: usize,
    provenance: &Provenance,
    locked: bool,
) -> bool {
    let Some(orig_sol) = solutions[vj].clone() else {
        return false;
    };
    let v_job = &jobs[vj];
    let corr = env.board.corridor_for_net(&v_job.net);

    // Collect interfering track segments AND vias from all other active solutions
    let mut aggressors: Vec<(TrackSegment, f64)> = Vec::new();
    let mut agg_vias: Vec<(Via, f64)> = Vec::new();
    for (oj, o_opt) in solutions.iter().enumerate() {
        if oj == vj {
            continue;
        }
        if let Some(osol) = o_opt {
            if osol.bbox.expand(1.0).intersects(orig_sol.bbox) {
                for t in &osol.tracks {
                    aggressors.push((t.clone(), jobs[oj].clearance_mm));
                }
                for v in &osol.vias {
                    agg_vias.push((v.clone(), jobs[oj].clearance_mm));
                }
            }
        }
    }
    if aggressors.is_empty() && agg_vias.is_empty() {
        return false;
    }

    let mut new_tracks: Vec<TrackSegment> = Vec::with_capacity(orig_sol.tracks.len() + 8);
    let mut seg_cnt = 0usize;
    let mut any_shifted = false;

    for seg in &orig_sol.tracks {
        // Protect segments anchored at an explicit T-tap junction so lateral sliding never detaches a T-branch (#29)!
        if orig_sol.tap_points.iter().any(|(tl, tp)| {
            tl == &seg.layer && point_to_segment_distance(*tp, seg.start, seg.end) <= 0.05
        }) {
            new_tracks.push(seg.clone());
            continue;
        }
        let Some(li) = env
            .pgraph
            .layers
            .iter()
            .position(|l| l.layer_name == seg.layer)
        else {
            new_tracks.push(seg.clone());
            continue;
        };

        // Check if `seg` conflicts with any aggressor on `seg.layer` and track the conflicting interval `[t_min, t_max]` along `seg`!
        let mut worst_deficit = 0.0_f64;
        let mut push_sign = 1.0_f64;
        let mut t_conflict_lo = 1.0_f64;
        let mut t_conflict_hi = 0.0_f64;
        let len = seg.start.dist(seg.end);
        if len < 0.25 {
            new_tracks.push(seg.clone());
            continue;
        }
        let dir_u = (seg.end.u - seg.start.u) / len;
        let dir_v = (seg.end.v - seg.start.v) / len;
        let nu = -dir_v;
        let nv = dir_u;

        for (agg, agg_clr) in &aggressors {
            if agg.layer != seg.layer {
                continue;
            }
            let req = (seg.width_mm + agg.width_mm) * 0.5 + v_job.clearance_mm.max(*agg_clr);
            let dist = segment_to_segment_distance(seg.start, seg.end, agg.start, agg.end);
            if dist < req - 1e-4 {
                let (_, ta) = agg.start.project_onto_segment(seg.start, seg.end);
                let (_, tb) = agg.end.project_onto_segment(seg.start, seg.end);
                let margin_t = ((req + 0.35) / len).min(0.45);
                t_conflict_lo = t_conflict_lo.min((ta.min(tb) - margin_t).max(0.0));
                t_conflict_hi = t_conflict_hi.max((ta.max(tb) + margin_t).min(1.0));

                let def = (req - dist) + 0.015;
                if def > worst_deficit {
                    worst_deficit = def;
                    let mid_s = seg.start.lerp(seg.end, 0.5 * (ta + tb));
                    let mid_a = agg.start.lerp(agg.end, 0.5);
                    let dot = (mid_s.u - mid_a.u) * nu + (mid_s.v - mid_a.v) * nv;
                    push_sign = if dot >= 0.0 { 1.0 } else { -1.0 };
                }
            }
        }
        for (av, agg_clr) in &agg_vias {
            if !env.board.via_spans_layer(av, &seg.layer) {
                continue;
            }
            let req = (seg.width_mm + av.diameter_mm) * 0.5 + v_job.clearance_mm.max(*agg_clr);
            let (proj, tv) = av.at.project_onto_segment(seg.start, seg.end);
            let dist = av.at.dist(proj);
            if dist < req - 1e-4 {
                let margin_t = ((req + 0.35) / len).min(0.45);
                t_conflict_lo = t_conflict_lo.min((tv - margin_t).max(0.0));
                t_conflict_hi = t_conflict_hi.max((tv + margin_t).min(1.0));

                let def = (req - dist) + 0.015;
                if def > worst_deficit {
                    worst_deficit = def;
                    let dot = (proj.u - av.at.u) * nu + (proj.v - av.at.v) * nv;
                    push_sign = if dot >= 0.0 { 1.0 } else { -1.0 };
                }
            }
        }

        if worst_deficit <= 0.0 {
            new_tracks.push(seg.clone());
            continue;
        }

        let start_pinned = v_job.pads.iter().any(|p| p.center.dist(seg.start) < 0.05)
            || orig_sol.vias.iter().any(|v| v.at.dist(seg.start) < 0.05);
        let end_pinned = v_job.pads.iter().any(|p| p.center.dist(seg.end) < 0.05)
            || orig_sol.vias.iter().any(|v| v.at.dist(seg.end) < 0.05);

        let mut shifted_ok = false;
        // Try localized sub-span jog `[t_conflict_lo .. t_conflict_hi]` first (preserving endpoints!),
        // then full-segment shift fallback!
        for localized in [true, false] {
            for sign in [push_sign, -push_sign] {
                let shift = worst_deficit;
                let (d_a, d_b) = if localized {
                    let min_end = if start_pinned { shift + 0.25 } else { 0.0 };
                    let max_end = if end_pinned {
                        (len - shift - 0.25).max(min_end)
                    } else {
                        len
                    };
                    let da = (t_conflict_lo * len).max(min_end);
                    let db = (t_conflict_hi * len).min(max_end);
                    if db <= da + 0.15 {
                        continue;
                    }
                    (da, db)
                } else {
                    let trim_a = if start_pinned {
                        (shift * 1.15).min(len * 0.35)
                    } else {
                        0.0
                    };
                    let trim_b = if end_pinned {
                        (shift * 1.15).min(len * 0.35)
                    } else {
                        0.0
                    };
                    if trim_a + trim_b >= len * 0.85 {
                        continue;
                    }
                    (trim_a, len - trim_b)
                };

                let pre_pt = Point2D::new(
                    seg.start.u + dir_u * (d_a - shift).max(0.0),
                    seg.start.v + dir_v * (d_a - shift).max(0.0),
                );
                let s0 = Point2D::new(
                    seg.start.u + dir_u * d_a + sign * nu * shift,
                    seg.start.v + dir_v * d_a + sign * nv * shift,
                );
                let s1 = Point2D::new(
                    seg.start.u + dir_u * d_b + sign * nu * shift,
                    seg.start.v + dir_v * d_b + sign * nv * shift,
                );
                let post_pt = Point2D::new(
                    seg.start.u + dir_u * (d_b + shift).min(len),
                    seg.start.v + dir_v * (d_b + shift).min(len),
                );

                let mut chain: Vec<Point2D> = vec![seg.start];
                if pre_pt.dist(seg.start) > 1e-4 {
                    chain.push(pre_pt.round4());
                }
                let ramp_up = &two_octilinear_bridges(*chain.last().unwrap(), s0)[0];
                chain.extend_from_slice(&ramp_up[1..]);
                chain.push(s1.round4());
                let ramp_dn = &two_octilinear_bridges(s1, post_pt)[0];
                chain.extend_from_slice(&ramp_dn[1..]);
                if post_pt.dist(seg.end) > 1e-4 {
                    chain.push(seg.end);
                }

                let all_fixed_ok = chain.windows(2).all(|w| {
                    w[0].dist(w[1]) <= 1e-6
                        || (env.is_segment_fixed_clean(
                            &v_job.net,
                            v_job.clearance_mm,
                            li,
                            seg.width_mm,
                            corr,
                            &v_job.pads,
                            w[0],
                            w[1],
                        ) && !env.pgraph.mouth_lanes.iter().any(|lane| {
                            lane.net_id != v_job.net_id
                                && lane.segment_crosses_lane_with_width(
                                    w[0],
                                    w[1],
                                    li,
                                    seg.width_mm,
                                )
                        }))
                });
                if all_fixed_ok {
                    emit_segments_into(
                        &v_job.net,
                        &seg.layer,
                        seg.width_mm,
                        provenance,
                        locked,
                        &chain,
                        &mut seg_cnt,
                        &mut new_tracks,
                    );
                    any_shifted = true;
                    shifted_ok = true;
                    break;
                }
            }
            if shifted_ok {
                break;
            }
        }

        if !shifted_ok {
            return false;
        }
    }

    if !any_shifted {
        return false;
    }

    let bbox = compute_copper_bbox(&new_tracks, &orig_sol.vias);
    solutions[vj] = Some(RoutedSolution {
        branches: orig_sol.branches,
        tracks: new_tracks,
        vias: orig_sol.vias,
        tap_points: orig_sol.tap_points,
        bbox,
    });
    true
}

/// Post-route continuous compaction: eliminates redundant `Layer A -> Via -> Layer B -> Via -> Layer A`
/// detours when a clean same-layer octilinear route on `Layer A` exists at lower total cost.
pub(super) fn prune_redundant_via_detours(
    env: &ContinuousRouteEnv<'_>,
    jobs: &[RouteJob],
    solutions: &mut [Option<RoutedSolution>],
    committed: &[usize],
    cfg: &AutoRouteConfig,
    provenance: &Provenance,
    deadline: Option<Instant>,
) {
    for &ji in committed {
        if deadline.is_some_and(|d| Instant::now() >= d) {
            break;
        }
        let Some(cur_sol) = solutions[ji].clone() else {
            continue;
        };
        if cur_sol.vias.len() < 2 {
            continue;
        }
        let job = &jobs[ji];
        let corr = env.board.corridor_for_net(&job.net);

        let mut improved_branches = cur_sol.branches.clone();
        let mut any_pruned = false;

        for br in &mut improved_branches {
            if br.runs.len() == 3 && br.vias.len() == 2 && br.runs[0].layer == br.runs[2].layer {
                let l_main = br.runs[0].layer;
                let lname = &env.pgraph.layers[l_main].layer_name;
                if corr.is_some_and(|c| {
                    c.layer_costs.get(lname).is_some_and(|&v| v < 0.0) && c.regions.is_empty()
                }) {
                    continue;
                }
                let old_detour_len = br.runs[0].start_launch.dist(br.runs[0].end_launch)
                    + br.runs[1].start_launch.dist(br.runs[1].end_launch)
                    + br.runs[2].start_launch.dist(br.runs[2].end_launch)
                    + 2.0 * cfg.default_via_cost;

                let direct_rbs = [br.runs[0].start_launch, br.runs[2].end_launch];
                if let Some(direct_pts) = synthesize_octilinear_run(
                    env,
                    jobs,
                    solutions,
                    ji,
                    l_main,
                    corr,
                    &direct_rbs,
                    cfg,
                    1.0,
                    true,
                ) {
                    let direct_len: f64 =
                        direct_pts.windows(2).map(|w| w[0].dist(w[1])).sum::<f64>()
                            * corr
                                .and_then(|c| c.layer_costs.get(lname).copied())
                                .filter(|&v| v > 0.0)
                                .unwrap_or(1.0);
                    if direct_len + 0.2 < old_detour_len {
                        let merged = super::portal_graph::PlanarTopoRun {
                            layer: l_main,
                            start_anchor: br.runs[0].start_anchor,
                            start_launch: br.runs[0].start_launch,
                            start_escape_width: br.runs[0].start_escape_width,
                            start_is_tap: br.runs[0].start_is_tap,
                            end_anchor: br.runs[2].end_anchor,
                            end_launch: br.runs[2].end_launch,
                            end_escape_width: br.runs[2].end_escape_width,
                            tri_chain: Vec::new(),
                            portal_chain: Vec::new(),
                        };
                        br.runs = vec![merged];
                        br.vias.clear();
                        any_pruned = true;
                    }
                }
            }
        }

        if any_pruned {
            let empty_cong = PortalCongestion::new(env.pgraph);
            if let Some(rebuilt) = embed_job_branches(
                env,
                &empty_cong,
                jobs,
                solutions,
                ji,
                &improved_branches,
                cfg,
                provenance,
                1.0,
                true,
            ) {
                solutions[ji] = Some(rebuilt);
            }
        }
    }
}
