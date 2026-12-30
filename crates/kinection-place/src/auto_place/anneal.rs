use super::cluster::{apply_block_pose, transform_ic_subsystem, MacroUnit};
use super::cost::{CompGeomCache, CompIndex, CompPose, RudyGrid, SolverCtx};
use kinection_model::spatial::SpatialGrid2D;
use kinection_model::{
    normalize_angle_deg, ComponentSide, DeterministicRng, PlacementConstraint, Point2D,
};
use std::time::Instant;

#[inline]
fn apply_pose_sync(
    ctx: &SolverCtx,
    spatial: &mut SpatialGrid2D,
    poses: &mut [CompPose],
    geoms: &mut [CompGeomCache],
    idx: usize,
    pose: CompPose,
) {
    poses[idx] = pose;
    geoms[idx] = ctx.compute_geom(idx, pose);
    if pose.placed {
        spatial.insert_or_update(idx, geoms[idx].query_bbox);
    } else {
        spatial.remove(idx);
    }
}

#[inline]
fn restore_pose_sync(
    spatial: &mut SpatialGrid2D,
    poses: &mut [CompPose],
    geoms: &mut [CompGeomCache],
    idx: usize,
    old_pose: CompPose,
    old_geom: CompGeomCache,
) {
    poses[idx] = old_pose;
    if old_pose.placed {
        spatial.insert_or_update(idx, old_geom.query_bbox);
    } else {
        spatial.remove(idx);
    }
    geoms[idx] = old_geom;
}

#[allow(clippy::too_many_arguments)]
pub(super) fn run_simulated_annealing(
    ctx: &SolverCtx,
    index: &CompIndex,
    macros: &[MacroUnit],
    poses: &mut Vec<CompPose>,
    geoms: &mut Vec<CompGeomCache>,
    block_states: &mut Vec<(Point2D, f64)>,
    best_cost: &mut f64,
    best_poses: &mut Vec<CompPose>,
    best_geoms: &mut Vec<CompGeomCache>,
    best_block_states: &mut Vec<(Point2D, f64)>,
    total_iters: usize,
    deadline: Option<Instant>,
    progress_log: bool,
    rng: &mut DeterministicRng,
) {
    let mut spatial = ctx.build_spatial_grid(poses, geoms);
    let mut rudy = RudyGrid::new(ctx.outer_bbox);
    rudy.refresh(ctx, poses, geoms);

    let mut cur_cost = ctx.total_cost(poses, geoms);
    let board_span = ctx
        .outer_bbox
        .width()
        .max(ctx.outer_bbox.height())
        .max(10.0);

    // Individual-move pool excludes rigid block members so blocks only move rigidly!
    let single_movable: Vec<usize> = ctx
        .movable_indices
        .iter()
        .copied()
        .filter(|&i| ctx.comps[i].block_id.is_none())
        .collect();

    let free_movable: Vec<usize> = single_movable
        .iter()
        .copied()
        .filter(|&i| {
            matches!(
                ctx.comps[i].constraint,
                PlacementConstraint::Free | PlacementConstraint::RegionBox { .. }
            )
        })
        .collect();

    let flippable_movable: Vec<usize> = single_movable
        .iter()
        .copied()
        .filter(|&i| ctx.comps[i].can_flip_side)
        .collect();

    let movable_decouple_caps: Vec<usize> = ctx
        .decouples
        .iter()
        .map(|d| d.cap_idx)
        .filter(|&i| ctx.comps[i].movable && ctx.comps[i].block_id.is_none())
        .collect();

    let compound_macros: Vec<usize> = macros
        .iter()
        .enumerate()
        .filter_map(|(mi, m)| match m {
            MacroUnit::RigidBlock { .. } | MacroUnit::IcSubsystem { .. } => Some(mi),
            MacroUnit::Single { .. } => None,
        })
        .collect();
    let rigid_block_macros: Vec<usize> = macros
        .iter()
        .enumerate()
        .filter_map(|(mi, m)| match m {
            MacroUnit::RigidBlock { .. } => Some(mi),
            _ => None,
        })
        .collect();

    let t_start = 85.0_f64;
    let t_end = 0.08_f64;
    let report_every = (total_iters / 10).max(1);

    for iter in 0..total_iters {
        if deadline.is_some_and(|d| Instant::now() >= d) {
            if progress_log {
                eprintln!("place-auto: time budget reached at SA iteration {iter}/{total_iters}");
            }
            break;
        }
        if iter % 256 == 0 {
            cur_cost = ctx.total_cost(poses, geoms);
            rudy.refresh(ctx, poses, geoms);
        }
        if progress_log && iter % report_every == 0 {
            eprintln!(
                "place-auto: SA iteration {iter}/{total_iters}, cost {cur_cost:.1} (best {best_cost:.1})"
            );
        }

        let progress = (iter as f64) / (total_iters.max(1) as f64);
        let temp = t_start * (t_end / t_start).powf(progress);
        let step_sigma = (board_span * 0.30 * (1.0 - progress).powi(2)).max(0.18);
        let op_roll = rng.next_f64();

        // Operator 0: Compound Macro / RigidBlock move
        // (`IcSubsystem` active in early/mid SA; `RigidBlock` active across the full schedule!)
        let active_macro_pool: &[usize] = if progress < 0.65 {
            &compound_macros
        } else {
            &rigid_block_macros
        };
        let allow_macro_op =
            !active_macro_pool.is_empty() && (single_movable.is_empty() || op_roll < 0.16);
        if allow_macro_op {
            let mi = active_macro_pool[rng.range_usize(active_macro_pool.len())];
            let members = macros[mi].member_indices(ctx);
            let saved: Vec<(usize, CompPose, CompGeomCache)> = members
                .iter()
                .map(|&ci| (ci, poses[ci], geoms[ci].clone()))
                .collect();
            let old_rudy: f64 = members
                .iter()
                .map(|&ci| rudy.sample_bbox_penalty(geoms[ci].true_bbox))
                .sum();
            let old_local = ctx.local_cost(index, Some(&spatial), &members, poses, geoms);

            let mut block_backup: Option<(usize, (Point2D, f64))> = None;
            match &macros[mi] {
                MacroUnit::RigidBlock { block_idx, .. } => {
                    let bi = *block_idx;
                    let (old_anc, old_drot) = block_states[bi];
                    block_backup = Some((bi, (old_anc, old_drot)));
                    let (cand_anc, new_drot) = if rng.next_f64() < 0.35 {
                        let drot = normalize_angle_deg(
                            old_drot + 90.0 * ((1 + rng.range_usize(3)) as f64),
                        );
                        (old_anc, drot)
                    } else {
                        let du = rng.normal_f64(0.0, step_sigma);
                        let dv = rng.normal_f64(0.0, step_sigma);
                        (Point2D::new(old_anc.u + du, old_anc.v + dv), old_drot)
                    };
                    let clamped_anc = apply_block_pose(
                        ctx,
                        &ctx.unlocked_blocks[bi],
                        cand_anc,
                        new_drot,
                        poses,
                        geoms,
                    );
                    block_states[bi] = (clamped_anc, new_drot);
                }
                MacroUnit::IcSubsystem {
                    hub_idx,
                    satellites,
                    ..
                } => {
                    let hi = *hub_idx;
                    let (nu, nv, drot) = if rng.next_f64() < 0.40 {
                        (
                            poses[hi].u,
                            poses[hi].v,
                            90.0 * ((1 + rng.range_usize(3)) as f64),
                        )
                    } else {
                        (
                            poses[hi].u + rng.normal_f64(0.0, step_sigma),
                            poses[hi].v + rng.normal_f64(0.0, step_sigma),
                            0.0,
                        )
                    };
                    transform_ic_subsystem(
                        ctx,
                        hi,
                        satellites,
                        Point2D::new(nu, nv),
                        drot,
                        poses,
                        geoms,
                    );
                }
                MacroUnit::Single { .. } => {}
            }

            for &ci in &members {
                if poses[ci].placed {
                    spatial.insert_or_update(ci, geoms[ci].query_bbox);
                }
            }

            let new_rudy: f64 = members
                .iter()
                .map(|&ci| rudy.sample_bbox_penalty(geoms[ci].true_bbox))
                .sum();
            let new_local = ctx.local_cost(index, Some(&spatial), &members, poses, geoms);
            let new_cost = cur_cost + new_local - old_local;
            let eff_delta = (new_cost - cur_cost) + (new_rudy - old_rudy);
            if eff_delta <= 0.0 || rng.next_f64() < (-eff_delta / temp).exp() {
                cur_cost = new_cost;
                if new_cost < *best_cost {
                    *best_cost = new_cost;
                    best_poses.clone_from(poses);
                    best_geoms.clone_from(geoms);
                    best_block_states.clone_from(block_states);
                }
            } else {
                if let Some((bi, old_bs)) = block_backup {
                    block_states[bi] = old_bs;
                }
                for (ci, op, og) in saved {
                    restore_pose_sync(&mut spatial, poses, geoms, ci, op, og);
                }
            }
            continue;
        }

        if single_movable.is_empty() {
            continue;
        }
        let pick = single_movable[rng.range_usize(single_movable.len())];

        // Operator 1: SlideSegment move
        if let PlacementConstraint::SlideSegment { rot_deg, .. } = &ctx.comps[pick].constraint {
            let old_pose = poses[pick];
            let old_geom = geoms[pick].clone();
            let old_local = ctx.local_cost(index, Some(&spatial), &[pick], poses, geoms);
            let mut next_pose = old_pose;
            if rot_deg.is_none() && rng.next_f64() < 0.25 {
                next_pose.rot_deg = normalize_angle_deg(
                    old_pose.rot_deg + 90.0 * ((1 + rng.range_usize(3)) as f64),
                );
            } else {
                let dt = rng.normal_f64(0.0, (0.35 * (1.0 - progress)).max(0.02));
                next_pose.slide_t = (old_pose.slide_t + dt).clamp(0.0, 1.0);
            }
            next_pose = ctx.clamp_pose(pick, next_pose);
            apply_pose_sync(ctx, &mut spatial, poses, geoms, pick, next_pose);

            let new_cost =
                cur_cost + ctx.local_cost(index, Some(&spatial), &[pick], poses, geoms) - old_local;
            let delta = new_cost - cur_cost;
            if delta <= 0.0 || rng.next_f64() < (-delta / temp).exp() {
                cur_cost = new_cost;
                if new_cost < *best_cost {
                    *best_cost = new_cost;
                    best_poses.clone_from(poses);
                    best_geoms.clone_from(geoms);
                    best_block_states.clone_from(block_states);
                }
            } else {
                restore_pose_sync(&mut spatial, poses, geoms, pick, old_pose, old_geom);
            }
            continue;
        }

        // Operator 2: Decoupling-cap orbit around hub supply pad
        if !movable_decouple_caps.is_empty() && op_roll < 0.30 {
            let cap_idx = movable_decouple_caps[rng.range_usize(movable_decouple_caps.len())];
            if !matches!(
                ctx.comps[cap_idx].constraint,
                PlacementConstraint::SlideSegment { .. }
            ) {
                if let Some(spec) = ctx.decouples.iter().find(|d| d.cap_idx == cap_idx) {
                    if poses[spec.hub_idx].placed {
                        let old_pose = poses[cap_idx];
                        let old_geom = geoms[cap_idx].clone();
                        let old_local =
                            ctx.local_cost(index, Some(&spatial), &[cap_idx], poses, geoms);
                        let hp = spec
                            .hub_pads
                            .get(rng.range_usize(spec.hub_pads.len().max(1)))
                            .and_then(|&pi| geoms[spec.hub_idx].pad_centers.get(pi).copied())
                            .unwrap_or_else(|| {
                                Point2D::new(poses[spec.hub_idx].u, poses[spec.hub_idx].v)
                            });
                        let ang = rng.range_f64(0.0, std::f64::consts::TAU);
                        let new_side = if ctx.comps[cap_idx].can_flip_side && rng.next_f64() < 0.35
                        {
                            match old_pose.side {
                                ComponentSide::Front => ComponentSide::Back,
                                ComponentSide::Back => ComponentSide::Front,
                            }
                        } else {
                            old_pose.side
                        };
                        let min_r = if new_side != poses[spec.hub_idx].side {
                            0.10
                        } else {
                            0.55
                        };
                        let max_r = (spec.limit_mm * 0.88).clamp(0.7, 3.6);
                        let r = rng.range_f64(min_r, max_r);
                        let rot = 90.0 * (rng.range_usize(4) as f64);
                        let next_pose = ctx.clamp_pose(
                            cap_idx,
                            CompPose {
                                u: hp.u + r * ang.cos(),
                                v: hp.v + r * ang.sin(),
                                rot_deg: rot,
                                side: new_side,
                                ..old_pose
                            },
                        );
                        apply_pose_sync(ctx, &mut spatial, poses, geoms, cap_idx, next_pose);

                        let new_cost = cur_cost
                            + ctx.local_cost(index, Some(&spatial), &[cap_idx], poses, geoms)
                            - old_local;
                        let delta = new_cost - cur_cost;
                        if delta <= 0.0 || rng.next_f64() < (-delta / temp).exp() {
                            cur_cost = new_cost;
                            if new_cost < *best_cost {
                                *best_cost = new_cost;
                                best_poses.clone_from(poses);
                                best_geoms.clone_from(geoms);
                                best_block_states.clone_from(block_states);
                            }
                        } else {
                            restore_pose_sync(
                                &mut spatial,
                                poses,
                                geoms,
                                cap_idx,
                                old_pose,
                                old_geom,
                            );
                        }
                        continue;
                    }
                }
            }
        }

        // Operator 2b: Symmetric diffpair passive pair snapping / joint translation (#25)
        if !ctx.sym_pairs.is_empty() && (0.30..0.35).contains(&op_roll) {
            let sp = &ctx.sym_pairs[rng.range_usize(ctx.sym_pairs.len())];
            let (a, b) = (sp.comp_a, sp.comp_b);
            let mov_a = ctx.comps[a].movable
                && ctx.comps[a].block_id.is_none()
                && matches!(
                    ctx.comps[a].constraint,
                    PlacementConstraint::Free | PlacementConstraint::RegionBox { .. }
                );
            let mov_b = ctx.comps[b].movable
                && ctx.comps[b].block_id.is_none()
                && matches!(
                    ctx.comps[b].constraint,
                    PlacementConstraint::Free | PlacementConstraint::RegionBox { .. }
                );
            if mov_a && mov_b && poses[a].placed && poses[b].placed {
                let old_a = poses[a];
                let old_b = poses[b];
                let old_ga = geoms[a].clone();
                let old_gb = geoms[b].clone();
                let old_local = ctx.local_cost(index, Some(&spatial), &[a, b], poses, geoms);

                let (next_a, next_b) = if rng.next_f64() < 0.55 {
                    // Snap `b` side-by-side next to `a` with matching rotation & perpendicular pitch
                    let rad = old_a.rot_deg.to_radians();
                    let (sn, cs) = rad.sin_cos();
                    let sign = if rng.next_f64() < 0.5 { 1.0 } else { -1.0 };
                    let (du, dv) = if rng.next_f64() < 0.5 {
                        (
                            -sn * sp.ideal_pitch_mm * sign,
                            cs * sp.ideal_pitch_mm * sign,
                        )
                    } else {
                        (cs * sp.ideal_pitch_mm * sign, sn * sp.ideal_pitch_mm * sign)
                    };
                    let nb = ctx.clamp_pose(
                        b,
                        CompPose {
                            u: old_a.u + du,
                            v: old_a.v + dv,
                            rot_deg: old_a.rot_deg,
                            side: old_a.side,
                            ..old_b
                        },
                    );
                    (old_a, nb)
                } else {
                    // Translate both together preserving relative offset
                    let du = rng.normal_f64(0.0, step_sigma * 0.7);
                    let dv = rng.normal_f64(0.0, step_sigma * 0.7);
                    let na = ctx.clamp_pose(
                        a,
                        CompPose {
                            u: old_a.u + du,
                            v: old_a.v + dv,
                            ..old_a
                        },
                    );
                    let nb = ctx.clamp_pose(
                        b,
                        CompPose {
                            u: old_b.u + du,
                            v: old_b.v + dv,
                            ..old_b
                        },
                    );
                    (na, nb)
                };

                apply_pose_sync(ctx, &mut spatial, poses, geoms, a, next_a);
                apply_pose_sync(ctx, &mut spatial, poses, geoms, b, next_b);

                let new_cost = cur_cost
                    + ctx.local_cost(index, Some(&spatial), &[a, b], poses, geoms)
                    - old_local;
                let delta = new_cost - cur_cost;
                if delta <= 0.0 || rng.next_f64() < (-delta / temp).exp() {
                    cur_cost = new_cost;
                    if new_cost < *best_cost {
                        *best_cost = new_cost;
                        best_poses.clone_from(poses);
                        best_geoms.clone_from(geoms);
                        best_block_states.clone_from(block_states);
                    }
                } else {
                    restore_pose_sync(&mut spatial, poses, geoms, a, old_a, old_ga);
                    restore_pose_sync(&mut spatial, poses, geoms, b, old_b, old_gb);
                }
                continue;
            }
        }

        // Operator 3: Similar-size component swap
        if free_movable.len() >= 2 && op_roll < 0.42 {
            let a = pick;
            let area_a = ctx.comps[a].courtyard_area;
            let mut partner = None;
            for _ in 0..6 {
                let cand_b = free_movable[rng.range_usize(free_movable.len())];
                if cand_b != a {
                    let ratio = (ctx.comps[cand_b].courtyard_area / area_a)
                        .max(area_a / ctx.comps[cand_b].courtyard_area);
                    if ratio <= 2.5 {
                        partner = Some(cand_b);
                        break;
                    }
                }
            }
            if let Some(b) = partner {
                let old_a = poses[a];
                let old_b = poses[b];
                let old_ga = geoms[a].clone();
                let old_gb = geoms[b].clone();
                let old_local = ctx.local_cost(index, Some(&spatial), &[a, b], poses, geoms);

                let next_a = ctx.clamp_pose(
                    a,
                    CompPose {
                        u: old_b.u,
                        v: old_b.v,
                        ..old_a
                    },
                );
                let next_b = ctx.clamp_pose(
                    b,
                    CompPose {
                        u: old_a.u,
                        v: old_a.v,
                        ..old_b
                    },
                );
                apply_pose_sync(ctx, &mut spatial, poses, geoms, a, next_a);
                apply_pose_sync(ctx, &mut spatial, poses, geoms, b, next_b);

                let new_cost = cur_cost
                    + ctx.local_cost(index, Some(&spatial), &[a, b], poses, geoms)
                    - old_local;
                let delta = new_cost - cur_cost;
                if delta <= 0.0 || rng.next_f64() < (-delta / temp).exp() {
                    cur_cost = new_cost;
                    if new_cost < *best_cost {
                        *best_cost = new_cost;
                        best_poses.clone_from(poses);
                        best_geoms.clone_from(geoms);
                        best_block_states.clone_from(block_states);
                    }
                } else {
                    restore_pose_sync(&mut spatial, poses, geoms, a, old_a, old_ga);
                    restore_pose_sync(&mut spatial, poses, geoms, b, old_b, old_gb);
                }
                continue;
            }
        }

        // Operator 4: Side flip (when enabled), 90-deg rotation, or Gaussian translation with RUDY guidance
        let flip_pick = if !flippable_movable.is_empty() && op_roll < 0.48 {
            Some(flippable_movable[rng.range_usize(flippable_movable.len())])
        } else {
            None
        };
        let target_idx = flip_pick.unwrap_or(pick);
        let old_pose = poses[target_idx];
        let old_geom = geoms[target_idx].clone();
        let old_rudy = rudy.sample_bbox_penalty(old_geom.true_bbox);
        let old_local = ctx.local_cost(index, Some(&spatial), &[target_idx], poses, geoms);

        let next_pose = if flip_pick.is_some() {
            ctx.clamp_pose(
                target_idx,
                CompPose {
                    side: match old_pose.side {
                        ComponentSide::Front => ComponentSide::Back,
                        ComponentSide::Back => ComponentSide::Front,
                    },
                    ..old_pose
                },
            )
        } else if op_roll < 0.64 {
            let step_90 = (1 + rng.range_usize(3)) as f64 * 90.0;
            ctx.clamp_pose(
                target_idx,
                CompPose {
                    rot_deg: old_pose.rot_deg + step_90,
                    ..old_pose
                },
            )
        } else {
            let du = rng.normal_f64(0.0, step_sigma);
            let dv = rng.normal_f64(0.0, step_sigma);
            ctx.clamp_pose(
                target_idx,
                CompPose {
                    u: old_pose.u + du,
                    v: old_pose.v + dv,
                    ..old_pose
                },
            )
        };

        apply_pose_sync(ctx, &mut spatial, poses, geoms, target_idx, next_pose);
        let new_rudy = rudy.sample_bbox_penalty(geoms[target_idx].true_bbox);
        let new_cost = cur_cost
            + ctx.local_cost(index, Some(&spatial), &[target_idx], poses, geoms)
            - old_local;
        let eff_delta = (new_cost - cur_cost) + (new_rudy - old_rudy);
        if eff_delta <= 0.0 || rng.next_f64() < (-eff_delta / temp).exp() {
            cur_cost = new_cost;
            if new_cost < *best_cost {
                *best_cost = new_cost;
                best_poses.clone_from(poses);
                best_geoms.clone_from(geoms);
                best_block_states.clone_from(block_states);
            }
        } else {
            restore_pose_sync(&mut spatial, poses, geoms, target_idx, old_pose, old_geom);
        }
    }
}

fn resolve_colliding_pairs(
    ctx: &SolverCtx,
    index: &CompIndex,
    spatial: &mut SpatialGrid2D,
    poses: &mut [CompPose],
    geoms: &mut [CompGeomCache],
    deadline: Option<Instant>,
) -> bool {
    let d45 = std::f64::consts::FRAC_1_SQRT_2;
    let push_dirs = [
        (1.0, 0.0),
        (-1.0, 0.0),
        (0.0, 1.0),
        (0.0, -1.0),
        (d45, d45),
        (-d45, d45),
        (d45, -d45),
        (-d45, -d45),
    ];

    let mut improved_any = false;
    let mut cand_buf = Vec::new();
    for a in 0..ctx.comps.len() {
        if !poses[a].placed {
            continue;
        }
        if deadline.is_some_and(|d| Instant::now() >= d) {
            return improved_any;
        }
        spatial.query_candidates(geoms[a].query_bbox, &mut cand_buf);
        for b in cand_buf.clone() {
            if b <= a || !poses[b].placed {
                continue;
            }
            if ctx.pair_overlap_penalty(a, poses[a], &geoms[a], b, poses[b], &geoms[b]) < 10_000.0 {
                continue;
            }

            let mov_a = ctx.comps[a].movable
                && ctx.comps[a].block_id.is_none()
                && matches!(
                    ctx.comps[a].constraint,
                    PlacementConstraint::Free | PlacementConstraint::RegionBox { .. }
                );
            let mov_b = ctx.comps[b].movable
                && ctx.comps[b].block_id.is_none()
                && matches!(
                    ctx.comps[b].constraint,
                    PlacementConstraint::Free | PlacementConstraint::RegionBox { .. }
                );
            if !mov_a && !mov_b {
                continue;
            }

            let orig_a = poses[a];
            let orig_b = poses[b];
            let orig_ga = geoms[a].clone();
            let orig_gb = geoms[b].clone();
            let orig_cost = ctx.local_cost(index, Some(spatial), &[a, b], poses, geoms);
            let mut best_cost = orig_cost;
            let mut best_a = orig_a;
            let mut best_b = orig_b;
            let mut best_ga = orig_ga.clone();
            let mut best_gb = orig_gb.clone();

            let sep_u = orig_b.u - orig_a.u;
            let sep_v = orig_b.v - orig_a.v;
            let sep_len = sep_u.hypot(sep_v);
            let (nu, nv) = if sep_len > 1e-4 {
                (sep_u / sep_len, sep_v / sep_len)
            } else {
                (1.0, 0.0)
            };

            macro_rules! try_pair {
                ($na:expr, $nb:expr) => {{
                    let na = $na;
                    let nb = $nb;
                    apply_pose_sync(ctx, spatial, poses, geoms, a, na);
                    apply_pose_sync(ctx, spatial, poses, geoms, b, nb);
                    let c = ctx.local_cost(index, Some(spatial), &[a, b], poses, geoms);
                    if c + 1e-6 < best_cost {
                        best_cost = c;
                        best_a = na;
                        best_b = nb;
                        best_ga = geoms[a].clone();
                        best_gb = geoms[b].clone();
                    }
                }};
            }

            if mov_a && mov_b {
                for (du, dv) in [(nu, nv), (-nv, nu), (nv, -nu)] {
                    for dist in [0.25, 0.5, 0.9, 1.4, 2.0, 2.8] {
                        let na = ctx.clamp_pose(
                            a,
                            CompPose {
                                u: orig_a.u - du * dist,
                                v: orig_a.v - dv * dist,
                                ..orig_a
                            },
                        );
                        let nb = ctx.clamp_pose(
                            b,
                            CompPose {
                                u: orig_b.u + du * dist,
                                v: orig_b.v + dv * dist,
                                ..orig_b
                            },
                        );
                        try_pair!(na, nb);
                    }
                }
            }

            if best_cost >= 10_000.0 {
                let mut escape_radii = [1.8, 3.2, 5.0, 7.5, 10.5];
                let board_span = ctx.outer_bbox.width().max(ctx.outer_bbox.height());
                if board_span > 35.0 {
                    escape_radii[4] = (board_span * 0.25).clamp(10.5, 18.0);
                }
                for &(du, dv) in &push_dirs {
                    for &r in &escape_radii {
                        if mov_a {
                            let na = ctx.clamp_pose(
                                a,
                                CompPose {
                                    u: orig_a.u + du * r,
                                    v: orig_a.v + dv * r,
                                    ..orig_a
                                },
                            );
                            try_pair!(na, orig_b);
                        }
                        if mov_b {
                            let nb = ctx.clamp_pose(
                                b,
                                CompPose {
                                    u: orig_b.u + du * r,
                                    v: orig_b.v + dv * r,
                                    ..orig_b
                                },
                            );
                            try_pair!(orig_a, nb);
                        }
                    }
                }
            }

            if best_cost >= 10_000.0 && mov_a && mov_b {
                let na = ctx.clamp_pose(
                    a,
                    CompPose {
                        u: orig_b.u,
                        v: orig_b.v,
                        ..orig_a
                    },
                );
                let nb = ctx.clamp_pose(
                    b,
                    CompPose {
                        u: orig_a.u,
                        v: orig_a.v,
                        ..orig_b
                    },
                );
                try_pair!(na, nb);
            }

            restore_pose_sync(spatial, poses, geoms, a, best_a, best_ga);
            restore_pose_sync(spatial, poses, geoms, b, best_b, best_gb);
            if best_cost + 1e-6 < orig_cost {
                improved_any = true;
            }
        }
    }
    improved_any
}

pub(super) fn greedy_zero_temp_polish(
    ctx: &SolverCtx,
    index: &CompIndex,
    poses: &mut [CompPose],
    geoms: &mut [CompGeomCache],
    block_states: &mut [(Point2D, f64)],
    deadline: Option<Instant>,
    progress: bool,
) {
    let mut spatial = ctx.build_spatial_grid(poses, geoms);
    let cardinal_rots = [0.0, 90.0, 180.0, 270.0];
    let step_radii = [3.0, 1.5, 0.8, 0.4, 0.2];
    let d45 = std::f64::consts::FRAC_1_SQRT_2;
    let dirs = [
        (1.0, 0.0),
        (-1.0, 0.0),
        (0.0, 1.0),
        (0.0, -1.0),
        (d45, d45),
        (-d45, d45),
        (d45, -d45),
        (-d45, -d45),
    ];

    let single_movable: Vec<usize> = ctx
        .movable_indices
        .iter()
        .copied()
        .filter(|&i| ctx.comps[i].block_id.is_none())
        .collect();

    for pass in 0..8 {
        let mut violating = 0usize;
        let mut viol_sum_before = 0.0;
        for &i in &single_movable {
            let c = ctx.local_cost(index, Some(&spatial), &[i], poses, geoms);
            if c >= 10_000.0 {
                violating += 1;
                viol_sum_before += c;
            }
        }
        for blk in &ctx.unlocked_blocks {
            let members: Vec<usize> = blk.members.iter().map(|m| m.0).collect();
            let c = ctx.local_cost(index, Some(&spatial), &members, poses, geoms);
            if c >= 10_000.0 {
                violating += 1;
                viol_sum_before += c;
            }
        }
        if pass >= 3 && violating == 0 {
            break;
        }
        if progress {
            eprintln!(
                "place-auto: polish pass {}/8 ({} movable unit(s) in violation)",
                pass + 1,
                violating
            );
        }
        let mut improved_any = false;

        // Polish unlocked RigidBlocks rigidly so block courtyards & internal copper legalize cleanly!
        for (bi, blk) in ctx.unlocked_blocks.iter().enumerate() {
            if deadline.is_some_and(|d| Instant::now() >= d) {
                return;
            }
            let members: Vec<usize> = blk.members.iter().map(|m| m.0).collect();
            let (orig_anc, orig_drot) = block_states[bi];
            let mut best_anc = orig_anc;
            let mut best_drot = orig_drot;
            let mut best_local = ctx.local_cost(index, Some(&spatial), &members, poses, geoms);
            let blk_violation = best_local >= 10_000.0;
            let radii: &[f64] = if blk_violation {
                &[8.0, 5.0, 3.0, 1.5, 0.8, 0.4]
            } else {
                &[1.5, 0.8, 0.4, 0.2]
            };
            for &r in radii {
                for &(du, dv) in &dirs {
                    let cand_anc = Point2D::new(best_anc.u + du * r, best_anc.v + dv * r);
                    let clamped = apply_block_pose(ctx, blk, cand_anc, best_drot, poses, geoms);
                    for &ci in &members {
                        spatial.insert_or_update(ci, geoms[ci].query_bbox);
                    }
                    let c = ctx.local_cost(index, Some(&spatial), &members, poses, geoms);
                    if c + 1e-6 < best_local {
                        best_local = c;
                        best_anc = clamped;
                        improved_any = true;
                    }
                }
            }
            for &drot in &cardinal_rots {
                if (drot - best_drot).abs() < 1e-3 {
                    continue;
                }
                let clamped = apply_block_pose(ctx, blk, best_anc, drot, poses, geoms);
                for &ci in &members {
                    spatial.insert_or_update(ci, geoms[ci].query_bbox);
                }
                let c = ctx.local_cost(index, Some(&spatial), &members, poses, geoms);
                if c + 1e-6 < best_local {
                    best_local = c;
                    best_anc = clamped;
                    best_drot = drot;
                    improved_any = true;
                }
            }
            let final_anc = apply_block_pose(ctx, blk, best_anc, best_drot, poses, geoms);
            for &ci in &members {
                spatial.insert_or_update(ci, geoms[ci].query_bbox);
            }
            block_states[bi] = (final_anc, best_drot);
        }

        for &idx in &single_movable {
            if deadline.is_some_and(|d| Instant::now() >= d) {
                return;
            }
            let orig_pose = poses[idx];
            let mut best_pose = orig_pose;
            let mut best_geom = geoms[idx].clone();
            let mut best_local = ctx.local_cost(index, Some(&spatial), &[idx], poses, geoms);
            let comp_violation = best_local >= 10_000.0;

            macro_rules! consider {
                ($cand:expr) => {{
                    let cand = $cand;
                    apply_pose_sync(ctx, &mut spatial, poses, geoms, idx, cand);
                    let c = ctx.local_cost(index, Some(&spatial), &[idx], poses, geoms);
                    if c + 1e-6 < best_local {
                        best_local = c;
                        best_pose = cand;
                        best_geom = geoms[idx].clone();
                        improved_any = true;
                    }
                }};
            }

            match &ctx.comps[idx].constraint {
                PlacementConstraint::SlideSegment { rot_deg, .. } => {
                    let deltas: &[f64] = if comp_violation {
                        &[
                            -0.8, -0.6, -0.4, -0.2, -0.1, -0.05, -0.02, 0.02, 0.05, 0.1, 0.2, 0.4,
                            0.6, 0.8,
                        ]
                    } else {
                        &[-0.20, -0.10, -0.05, -0.02, 0.02, 0.05, 0.10, 0.20]
                    };
                    for &dt in deltas {
                        consider!(ctx.clamp_pose(
                            idx,
                            CompPose {
                                slide_t: orig_pose.slide_t + dt,
                                rot_deg: rot_deg.unwrap_or(orig_pose.rot_deg),
                                ..orig_pose
                            },
                        ));
                    }
                }
                _ => {
                    if comp_violation && ctx.comps[idx].can_flip_side {
                        consider!(ctx.clamp_pose(
                            idx,
                            CompPose {
                                side: match orig_pose.side {
                                    ComponentSide::Front => ComponentSide::Back,
                                    ComponentSide::Back => ComponentSide::Front,
                                },
                                ..orig_pose
                            },
                        ));
                    }

                    for spec in ctx.decouples.iter().filter(|d| d.cap_idx == idx) {
                        if let Some((dist, hp, _)) = ctx.decouple_distance(spec, poses, geoms) {
                            if dist > spec.limit_mm - 0.1 || comp_violation {
                                let max_r = (spec.limit_mm + 0.5)
                                    .max(ctx.channel_margin_mm + 1.0)
                                    .min((spec.limit_mm + 1.2).max(4.5));
                                let mut r = 0.7;
                                while r <= max_r + 1e-6 {
                                    for s in 0..16 {
                                        let ang = (s as f64) * std::f64::consts::TAU / 16.0;
                                        for &rot in &cardinal_rots {
                                            consider!(ctx.clamp_pose(
                                                idx,
                                                CompPose {
                                                    u: hp.u + r * ang.cos(),
                                                    v: hp.v + r * ang.sin(),
                                                    rot_deg: rot,
                                                    ..best_pose
                                                },
                                            ));
                                        }
                                    }
                                    r += 0.40;
                                }
                            }
                        }
                    }

                    let escape_radii: &[f64] = if comp_violation {
                        &[6.5, 4.5, 3.0, 1.5, 0.8, 0.4, 0.2]
                    } else {
                        &step_radii
                    };
                    for &r in escape_radii {
                        if !comp_violation && r > 0.8 {
                            continue;
                        }
                        for &(du, dv) in &dirs {
                            consider!(ctx.clamp_pose(
                                idx,
                                CompPose {
                                    u: best_pose.u + du * r,
                                    v: best_pose.v + dv * r,
                                    ..best_pose
                                },
                            ));
                        }
                    }

                    for &rot in &cardinal_rots {
                        if (rot - best_pose.rot_deg).abs() < 1e-3 {
                            continue;
                        }
                        consider!(ctx.clamp_pose(
                            idx,
                            CompPose {
                                rot_deg: rot,
                                ..best_pose
                            },
                        ));
                    }
                }
            }

            restore_pose_sync(&mut spatial, poses, geoms, idx, best_pose, best_geom);
        }

        if violating > 0 {
            if resolve_colliding_pairs(ctx, index, &mut spatial, poses, geoms, deadline) {
                improved_any = true;
            }
            let mut viol_sum_after = 0.0;
            for &i in &single_movable {
                let c = ctx.local_cost(index, Some(&spatial), &[i], poses, geoms);
                if c >= 10_000.0 {
                    viol_sum_after += c;
                }
            }
            for blk in &ctx.unlocked_blocks {
                let members: Vec<usize> = blk.members.iter().map(|m| m.0).collect();
                let c = ctx.local_cost(index, Some(&spatial), &members, poses, geoms);
                if c >= 10_000.0 {
                    viol_sum_after += c;
                }
            }
            if !improved_any || (viol_sum_before - viol_sum_after).abs() < 1e-3 {
                break;
            }
        } else if !improved_any {
            break;
        }
    }
}
