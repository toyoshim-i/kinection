use super::cluster::{
    apply_block_pose, local_candidate_cost, neighbor_attraction_target,
    place_satellites_around_hub, MacroUnit,
};
use super::cost::{CompGeomCache, CompIndex, CompPose, SolverCtx};
use kinection_model::{
    normalize_angle_deg, ComponentSide, DeterministicRng, PlacementConstraint, Point2D,
};
use std::time::Instant;

/// Continuous Nesterov analytical global placement with pin-orientation torque (`r x F`),
/// smooth macro + bin density repulsion, and cardinal orientation uncrossing.
#[allow(clippy::too_many_arguments)]
pub(super) fn analytical_global_stage(
    ctx: &SolverCtx,
    index: &CompIndex,
    macros: &[MacroUnit],
    poses: &mut [CompPose],
    geoms: &mut [CompGeomCache],
    deadline: Option<Instant>,
    rng: &mut DeterministicRng,
) {
    let m_count = macros.len();
    if m_count == 0 {
        return;
    }

    // Map every component to `(Option<macro_idx>, local_offset_x, local_offset_y)` for macro pin torque!
    let mut comp_to_macro: Vec<Option<usize>> = vec![None; ctx.comps.len()];
    for (mi, mu) in macros.iter().enumerate() {
        for ci in mu.member_indices(ctx) {
            comp_to_macro[ci] = Some(mi);
        }
    }

    let center = ctx.outer_bbox.center();
    let span_u = ctx.outer_bbox.width().max(10.0);
    let span_v = ctx.outer_bbox.height().max(10.0);

    // Run 2 deterministic multi-start trajectories and keep the lower-cost discretized layout.
    let mut best_trial: Option<(f64, Vec<CompPose>, Vec<CompGeomCache>)> = None;

    for trial in 0..2 {
        if trial > 0 && deadline.is_some_and(|d| Instant::now() >= d) {
            break;
        }
        let mut trial_poses = poses.to_vec();
        let mut trial_geoms = geoms.to_vec();

        // Mark all movable components temporarily placed at analytical centers
        let mut mu_u = vec![0.0; m_count];
        let mut mu_v = vec![0.0; m_count];
        let mut mu_theta = vec![0.0; m_count]; // radians

        for (mi, mu) in macros.iter().enumerate() {
            let jitter_u = rng.normal_f64(0.0, span_u * (0.08 + 0.07 * (trial as f64)));
            let jitter_v = rng.normal_f64(0.0, span_v * (0.08 + 0.07 * (trial as f64)));
            let (base_pt, init_rot) = match *mu {
                MacroUnit::RigidBlock { block_idx, .. } => {
                    let blk = &ctx.unlocked_blocks[block_idx];
                    let pt = if trial == 0 {
                        Point2D::new(
                            blk.orig_anchor.u + jitter_u * 0.35,
                            blk.orig_anchor.v + jitter_v * 0.35,
                        )
                    } else {
                        Point2D::new(center.u + jitter_u, center.v + jitter_v)
                    };
                    let rot = if trial == 0 {
                        blk.orig_rot_deg.to_radians()
                    } else {
                        rng.range_f64(0.0, std::f64::consts::TAU)
                    };
                    (pt, rot)
                }
                _ => {
                    let p_ci = mu.primary_comp(ctx);
                    let rot = if let PlacementConstraint::SlideSegment {
                        rot_deg: Some(sr), ..
                    } = ctx.comps[p_ci].constraint
                    {
                        sr.to_radians()
                    } else if trial == 0 && poses[p_ci].placed {
                        poses[p_ci].rot_deg.to_radians()
                    } else {
                        rng.range_f64(0.0, std::f64::consts::TAU)
                    };
                    let pt = if trial == 0 && poses[p_ci].placed {
                        Point2D::new(
                            poses[p_ci].u + jitter_u * 0.4,
                            poses[p_ci].v + jitter_v * 0.4,
                        )
                    } else {
                        Point2D::new(center.u + jitter_u, center.v + jitter_v)
                    };
                    (pt, rot)
                }
            };
            let clamped = clamp_macro_center(ctx, mu, base_pt);
            mu_u[mi] = clamped.u;
            mu_v[mi] = clamped.v;
            mu_theta[mi] = init_rot;
        }

        run_nesterov_pin_torque(
            ctx,
            macros,
            &comp_to_macro,
            &trial_poses,
            &trial_geoms,
            &mut mu_u,
            &mut mu_v,
            &mut mu_theta,
            deadline,
        );

        // Materialize macro poses from continuous solution & pack sequentially without hard overlaps
        materialize_analytical_solution(
            ctx,
            index,
            macros,
            &mu_u,
            &mu_v,
            &mu_theta,
            &mut trial_poses,
            &mut trial_geoms,
            deadline,
            rng,
        );

        let score = ctx.total_cost(&trial_poses, &trial_geoms);
        if best_trial.as_ref().is_none_or(|(bs, _, _)| score < *bs) {
            best_trial = Some((score, trial_poses, trial_geoms));
        }
    }

    if let Some((_, bp, bg)) = best_trial {
        poses.copy_from_slice(&bp);
        geoms.clone_from_slice(&bg);
    }
}

fn clamp_macro_center(ctx: &SolverCtx, mu: &MacroUnit, pt: Point2D) -> Point2D {
    let r = mu
        .approx_radius()
        .min(ctx.outer_bbox.width().min(ctx.outer_bbox.height()) * 0.35);
    match *mu {
        MacroUnit::RigidBlock { .. } => Point2D::new(
            pt.u.clamp(ctx.outer_bbox.u0 + r, ctx.outer_bbox.u1 - r),
            pt.v.clamp(ctx.outer_bbox.v0 + r, ctx.outer_bbox.v1 - r),
        ),
        MacroUnit::IcSubsystem { hub_idx: ci, .. } | MacroUnit::Single { comp_idx: ci, .. } => {
            match &ctx.comps[ci].constraint {
                PlacementConstraint::SlideSegment { a, b, .. } => pt.project_onto_segment(*a, *b).0,
                PlacementConstraint::RegionBox { rect } => {
                    let nb = rect.normalized();
                    Point2D::new(pt.u.clamp(nb.u0, nb.u1), pt.v.clamp(nb.v0, nb.v1))
                }
                _ => Point2D::new(
                    pt.u.clamp(ctx.outer_bbox.u0 + r, ctx.outer_bbox.u1 - r),
                    pt.v.clamp(ctx.outer_bbox.v0 + r, ctx.outer_bbox.v1 - r),
                ),
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn run_nesterov_pin_torque(
    ctx: &SolverCtx,
    macros: &[MacroUnit],
    comp_to_macro: &[Option<usize>],
    fixed_poses: &[CompPose],
    fixed_geoms: &[CompGeomCache],
    mu_u: &mut [f64],
    mu_v: &mut [f64],
    mu_theta: &mut [f64],
    deadline: Option<Instant>,
) {
    let m_count = macros.len();
    let mut prev_u = mu_u.to_vec();
    let mut prev_v = mu_v.to_vec();
    let mut prev_th = mu_theta.to_vec();

    // True Nesterov lookahead points `y_k = x_k + beta * (x_k - x_{k-1})`.
    let mut look_u = vec![0.0; m_count];
    let mut look_v = vec![0.0; m_count];
    let mut look_th = vec![0.0; m_count];

    let mut grad_u = vec![0.0; m_count];
    let mut grad_v = vec![0.0; m_count];
    let mut grad_th = vec![0.0; m_count];

    let fixed_rot_flags: Vec<bool> = macros
        .iter()
        .map(|mu| match *mu {
            MacroUnit::IcSubsystem { hub_idx: ci, .. } | MacroUnit::Single { comp_idx: ci, .. } => {
                matches!(
                    ctx.comps[ci].constraint,
                    PlacementConstraint::SlideSegment {
                        rot_deg: Some(_),
                        ..
                    }
                )
            }
            MacroUnit::RigidBlock { .. } => false,
        })
        .collect();

    // Coarse bin-density grid to relieve macro crowding smoothly across the board
    let bin_cell = 6.0_f64;
    let bin_cols = ((ctx.outer_bbox.width() / bin_cell).ceil() as usize).clamp(2, 32);
    let bin_rows = ((ctx.outer_bbox.height() / bin_cell).ceil() as usize).clamp(2, 32);
    let bin_w = (ctx.outer_bbox.width() / (bin_cols as f64)).max(1.0);
    let bin_h = (ctx.outer_bbox.height() / (bin_rows as f64)).max(1.0);
    let bin_cap = 0.72 * bin_w * bin_h;
    let mut bin_area = vec![0.0; bin_cols * bin_rows];

    // Collect fixed obstacle repulsive discs `(center, radius)`
    let mut fixed_discs: Vec<(Point2D, f64)> = Vec::new();
    for (ci, cs) in ctx.comps.iter().enumerate() {
        if comp_to_macro[ci].is_none() && fixed_poses[ci].placed {
            fixed_discs.push((
                Point2D::new(fixed_poses[ci].u, fixed_poses[ci].v),
                cs.approx_radius,
            ));
        }
    }

    let gamma = 2.8_f64;
    let inv_gamma = 1.0 / gamma;
    let steps = 72usize;

    let mut exp_pos_u: Vec<f64> = Vec::with_capacity(32);
    let mut exp_neg_u: Vec<f64> = Vec::with_capacity(32);
    let mut exp_pos_v: Vec<f64> = Vec::with_capacity(32);
    let mut exp_neg_v: Vec<f64> = Vec::with_capacity(32);
    let mut pin_pts: Vec<(Option<usize>, Point2D, f64, f64)> = Vec::with_capacity(32);

    for step in 0..steps {
        if step % 8 == 0 && deadline.is_some_and(|d| Instant::now() >= d) {
            break;
        }
        let progress = (step as f64) / ((steps - 1).max(1) as f64);
        let momentum = 0.68 * (1.0 - 0.35 * progress);
        let lr_pos = (0.45 * (1.0 - 0.65 * progress)).max(0.08);
        let lr_rot = (0.045 * (1.0 - 0.50 * progress)).max(0.008);
        let density_lambda = 0.12 * (45.0_f64).powf(progress);

        for i in 0..m_count {
            let cand = Point2D::new(
                mu_u[i] + momentum * (mu_u[i] - prev_u[i]),
                mu_v[i] + momentum * (mu_v[i] - prev_v[i]),
            );
            let proj = clamp_macro_center(ctx, &macros[i], cand);
            look_u[i] = proj.u;
            look_v[i] = proj.v;
            look_th[i] = if fixed_rot_flags[i] {
                mu_theta[i]
            } else {
                mu_theta[i] + momentum * (mu_theta[i] - prev_th[i])
            };
        }

        grad_u.fill(0.0);
        grad_v.fill(0.0);
        grad_th.fill(0.0);

        // 1. Weighted-Average (WA) smooth wirelength gradient + exact rotational pin torque at lookahead `y_k`!
        for net in &ctx.nets {
            if net.pads.len() > 24 {
                continue;
            }
            pin_pts.clear();
            let mut max_u = f64::NEG_INFINITY;
            let mut min_u = f64::INFINITY;
            let mut max_v = f64::NEG_INFINITY;
            let mut min_v = f64::INFINITY;

            for &(ci, pi) in &net.pads {
                if let Some(mi) = comp_to_macro[ci] {
                    // Check `RigidBlock` BEFORE `ci == p_ci` so ALL block members transform around `orig_anchor`!
                    let (du, dv) = if let MacroUnit::RigidBlock { block_idx, .. } = macros[mi] {
                        let blk = &ctx.unlocked_blocks[block_idx];
                        let orig_pt = fixed_geoms[ci]
                            .pad_centers
                            .get(pi)
                            .copied()
                            .unwrap_or_else(|| Point2D::new(fixed_poses[ci].u, fixed_poses[ci].v));
                        let rel_x = orig_pt.u - blk.orig_anchor.u;
                        let rel_y = orig_pt.v - blk.orig_anchor.v;
                        let dth = look_th[mi] - blk.orig_rot_deg.to_radians();
                        let (s, c) = dth.sin_cos();
                        (rel_x * c - rel_y * s, rel_x * s + rel_y * c)
                    } else if ci == macros[mi].primary_comp(ctx) {
                        let &(lx, ly) = ctx.comps[ci].local_pads.get(pi).unwrap_or(&(0.0, 0.0));
                        let ly_eff = if fixed_poses[ci].side == ComponentSide::Back {
                            -ly
                        } else {
                            ly
                        };
                        let (s, c) = look_th[mi].sin_cos();
                        // Matches `Placement::local_to_board` (KiCad -Y inverted to +V):
                        // dx = lx*cos + ly_eff*sin, dy = lx*sin - ly_eff*cos
                        (lx * c + ly_eff * s, lx * s - ly_eff * c)
                    } else {
                        (0.0, 0.0)
                    };
                    let pt = Point2D::new(look_u[mi] + du, look_v[mi] + dv);
                    min_u = min_u.min(pt.u);
                    max_u = max_u.max(pt.u);
                    min_v = min_v.min(pt.v);
                    max_v = max_v.max(pt.v);
                    pin_pts.push((Some(mi), pt, du, dv));
                } else if fixed_poses[ci].placed {
                    let pt = fixed_geoms[ci]
                        .pad_centers
                        .get(pi)
                        .copied()
                        .unwrap_or_else(|| Point2D::new(fixed_poses[ci].u, fixed_poses[ci].v));
                    min_u = min_u.min(pt.u);
                    max_u = max_u.max(pt.u);
                    min_v = min_v.min(pt.v);
                    max_v = max_v.max(pt.v);
                    pin_pts.push((None, pt, 0.0, 0.0));
                }
            }

            if pin_pts.len() < 2 {
                continue;
            }

            exp_pos_u.clear();
            exp_neg_u.clear();
            exp_pos_v.clear();
            exp_neg_v.clear();

            let mut sum_ep_u = 0.0;
            let mut sum_uep_u = 0.0;
            let mut sum_en_u = 0.0;
            let mut sum_uen_u = 0.0;

            let mut sum_ep_v = 0.0;
            let mut sum_vep_v = 0.0;
            let mut sum_en_v = 0.0;
            let mut sum_ven_v = 0.0;

            for &(_, pt, _, _) in &pin_pts {
                let epu = ((pt.u - max_u) * inv_gamma).exp();
                let enu = ((min_u - pt.u) * inv_gamma).exp();
                let epv = ((pt.v - max_v) * inv_gamma).exp();
                let env = ((min_v - pt.v) * inv_gamma).exp();

                exp_pos_u.push(epu);
                exp_neg_u.push(enu);
                exp_pos_v.push(epv);
                exp_neg_v.push(env);

                sum_ep_u += epu;
                sum_uep_u += pt.u * epu;
                sum_en_u += enu;
                sum_uen_u += pt.u * enu;

                sum_ep_v += epv;
                sum_vep_v += pt.v * epv;
                sum_en_v += env;
                sum_ven_v += pt.v * env;
            }

            let w_net = (net.weight * net.hpwl_weight * 1.15).clamp(0.25, 6.0);
            for (k, &(mi_opt, pt, du, dv)) in pin_pts.iter().enumerate() {
                let Some(mi) = mi_opt else {
                    continue;
                };
                let epu = exp_pos_u[k];
                let enu = exp_neg_u[k];
                let d_wa_du = ((1.0 + pt.u * inv_gamma) * epu * sum_ep_u
                    - sum_uep_u * inv_gamma * epu)
                    / (sum_ep_u * sum_ep_u)
                    - ((1.0 - pt.u * inv_gamma) * enu * sum_en_u + sum_uen_u * inv_gamma * enu)
                        / (sum_en_u * sum_en_u);

                let epv = exp_pos_v[k];
                let env = exp_neg_v[k];
                let d_wa_dv = ((1.0 + pt.v * inv_gamma) * epv * sum_ep_v
                    - sum_vep_v * inv_gamma * epv)
                    / (sum_ep_v * sum_ep_v)
                    - ((1.0 - pt.v * inv_gamma) * env * sum_en_v + sum_ven_v * inv_gamma * env)
                        / (sum_en_v * sum_en_v);

                let gu = w_net * d_wa_du;
                let gv = w_net * d_wa_dv;
                grad_u[mi] += gu;
                grad_v[mi] += gv;
                if !fixed_rot_flags[mi] {
                    // Exact 2D torque: d(u)/d(theta) = -dv, d(v)/d(theta) = +du
                    grad_th[mi] += -dv * gu + du * gv;
                }
            }
        }

        // 1b. Circuit-function attraction springs: symmetric diffpair passives, crystal clusters, and split pour domains (#25)
        for sp in &ctx.sym_pairs {
            let pa = comp_to_macro[sp.comp_a]
                .map(|m| Point2D::new(look_u[m], look_v[m]))
                .or_else(|| {
                    fixed_poses[sp.comp_a]
                        .placed
                        .then(|| Point2D::new(fixed_poses[sp.comp_a].u, fixed_poses[sp.comp_a].v))
                });
            let pb = comp_to_macro[sp.comp_b]
                .map(|m| Point2D::new(look_u[m], look_v[m]))
                .or_else(|| {
                    fixed_poses[sp.comp_b]
                        .placed
                        .then(|| Point2D::new(fixed_poses[sp.comp_b].u, fixed_poses[sp.comp_b].v))
                });
            if let (Some(a), Some(b)) = (pa, pb) {
                let du = a.u - b.u;
                let dv = a.v - b.v;
                let d = du.hypot(dv);
                if d > sp.ideal_pitch_mm {
                    let pull = 2.4 * (d - sp.ideal_pitch_mm).min(12.0) / d;
                    if let Some(ma) = comp_to_macro[sp.comp_a] {
                        grad_u[ma] += du * pull;
                        grad_v[ma] += dv * pull;
                    }
                    if let Some(mb) = comp_to_macro[sp.comp_b] {
                        grad_u[mb] -= du * pull;
                        grad_v[mb] -= dv * pull;
                    }
                }
            }
        }
        for dom in &ctx.pour_domains {
            let mut su = 0.0;
            let mut sv = 0.0;
            let mut cnt = 0usize;
            for &ci in dom {
                if let Some(m) = comp_to_macro[ci] {
                    su += look_u[m];
                    sv += look_v[m];
                    cnt += 1;
                } else if fixed_poses[ci].placed {
                    su += fixed_poses[ci].u;
                    sv += fixed_poses[ci].v;
                    cnt += 1;
                }
            }
            if cnt >= 2 {
                let cu = su / (cnt as f64);
                let cv = sv / (cnt as f64);
                for &ci in dom {
                    if let Some(m) = comp_to_macro[ci] {
                        let du = look_u[m] - cu;
                        let dv = look_v[m] - cv;
                        let d = du.hypot(dv);
                        if d > 0.5 {
                            grad_u[m] += 0.55 * du / d;
                            grad_v[m] += 0.55 * dv / d;
                        }
                    }
                }
            }
        }

        // 2. Smooth macro-to-macro, macro-to-fixed, and bin-density repulsive gradient
        bin_area.fill(0.0);
        for &(fp, fr) in &fixed_discs {
            let ix = (((fp.u - ctx.outer_bbox.u0) / bin_w).floor() as isize)
                .clamp(0, bin_cols as isize - 1) as usize;
            let iy = (((fp.v - ctx.outer_bbox.v0) / bin_h).floor() as isize)
                .clamp(0, bin_rows as isize - 1) as usize;
            bin_area[iy * bin_cols + ix] += std::f64::consts::PI * fr * fr;
        }
        for i in 0..m_count {
            let ri = macros[i].approx_radius();
            let ix = (((look_u[i] - ctx.outer_bbox.u0) / bin_w).floor() as isize)
                .clamp(0, bin_cols as isize - 1) as usize;
            let iy = (((look_v[i] - ctx.outer_bbox.v0) / bin_h).floor() as isize)
                .clamp(0, bin_rows as isize - 1) as usize;
            bin_area[iy * bin_cols + ix] += std::f64::consts::PI * ri * ri;

            for j in (i + 1)..m_count {
                let r_sum = ri + macros[j].approx_radius() + 0.35;
                let du = look_u[i] - look_u[j];
                let dv = look_v[i] - look_v[j];
                let d = du.hypot(dv);
                if d < r_sum {
                    let overlap = r_sum - d;
                    let (nu, nv) = if d > 1e-4 {
                        (du / d, dv / d)
                    } else {
                        let ang = ((i * 7 + j * 13) as f64) * 0.7;
                        (ang.cos(), ang.sin())
                    };
                    let f = density_lambda * overlap;
                    grad_u[i] -= nu * f;
                    grad_v[i] -= nv * f;
                    grad_u[j] += nu * f;
                    grad_v[j] += nv * f;
                }
            }
            for &(fp, fr) in &fixed_discs {
                let r_sum = ri + fr + 0.35;
                let du = look_u[i] - fp.u;
                let dv = look_v[i] - fp.v;
                let d = du.hypot(dv);
                if d < r_sum {
                    let overlap = r_sum - d;
                    let (nu, nv) = if d > 1e-4 {
                        (du / d, dv / d)
                    } else {
                        (0.0, 1.0)
                    };
                    let f = density_lambda * 1.4 * overlap;
                    grad_u[i] -= nu * f;
                    grad_v[i] -= nv * f;
                }
            }
        }

        // Bin-density gradient pushes macros from over-filled bins toward lower-density neighbors
        let bin_weight = (0.04 * density_lambda / bin_cap).min(0.6);
        for i in 0..m_count {
            let ix = (((look_u[i] - ctx.outer_bbox.u0) / bin_w).floor() as isize)
                .clamp(0, bin_cols as isize - 1) as usize;
            let iy = (((look_v[i] - ctx.outer_bbox.v0) / bin_h).floor() as isize)
                .clamp(0, bin_rows as isize - 1) as usize;
            let cur_over = (bin_area[iy * bin_cols + ix] - bin_cap).max(0.0);
            if cur_over <= 0.0 {
                continue;
            }
            let left = if ix > 0 {
                bin_area[iy * bin_cols + (ix - 1)]
            } else {
                bin_area[iy * bin_cols + ix]
            };
            let right = if ix + 1 < bin_cols {
                bin_area[iy * bin_cols + (ix + 1)]
            } else {
                bin_area[iy * bin_cols + ix]
            };
            let down = if iy > 0 {
                bin_area[(iy - 1) * bin_cols + ix]
            } else {
                bin_area[iy * bin_cols + ix]
            };
            let up = if iy + 1 < bin_rows {
                bin_area[(iy + 1) * bin_cols + ix]
            } else {
                bin_area[iy * bin_cols + ix]
            };
            grad_u[i] += bin_weight * (right - left);
            grad_v[i] += bin_weight * (up - down);
        }

        // 3. True Nesterov accelerated gradient update: x_{k+1} = proj(y_k - lr * grad(y_k))
        for i in 0..m_count {
            prev_u[i] = mu_u[i];
            prev_v[i] = mu_v[i];
            prev_th[i] = mu_theta[i];

            let step_u = (lr_pos * grad_u[i]).clamp(-3.5, 3.5);
            let step_v = (lr_pos * grad_v[i]).clamp(-3.5, 3.5);
            let step_th = if fixed_rot_flags[i] {
                0.0
            } else {
                (lr_rot * grad_th[i]).clamp(-0.35, 0.35)
            };

            let cand = Point2D::new(look_u[i] - step_u, look_v[i] - step_v);
            let proj = clamp_macro_center(ctx, &macros[i], cand);
            mu_u[i] = proj.u;
            mu_v[i] = proj.v;
            mu_theta[i] = look_th[i] - step_th;
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn materialize_analytical_solution(
    ctx: &SolverCtx,
    index: &CompIndex,
    macros: &[MacroUnit],
    mu_u: &[f64],
    mu_v: &[f64],
    mu_theta: &[f64],
    poses: &mut [CompPose],
    geoms: &mut [CompGeomCache],
    deadline: Option<Instant>,
    rng: &mut DeterministicRng,
) {
    // Mark all movable components unplaced before sequential collision-free unpacking around analytical hints
    for &idx in &ctx.movable_indices {
        poses[idx].placed = false;
    }

    // Order largest/highest-pin macros first so big ICs & blocks claim their analytical basins cleanly
    let mut order: Vec<usize> = (0..macros.len()).collect();
    order.sort_by(|&a, &b| {
        let ca = macros[a].primary_comp(ctx);
        let cb = macros[b].primary_comp(ctx);
        let pa = match &macros[a] {
            MacroUnit::RigidBlock { .. } => 10_000 + ctx.comps[ca].pad_count,
            MacroUnit::IcSubsystem { hub_idx, .. } => 1_000 + ctx.comps[*hub_idx].pad_count,
            MacroUnit::Single { comp_idx, .. } => ctx.comps[*comp_idx].pad_count,
        };
        let pb = match &macros[b] {
            MacroUnit::RigidBlock { .. } => 10_000 + ctx.comps[cb].pad_count,
            MacroUnit::IcSubsystem { hub_idx, .. } => 1_000 + ctx.comps[*hub_idx].pad_count,
            MacroUnit::Single { comp_idx, .. } => ctx.comps[*comp_idx].pad_count,
        };
        pb.cmp(&pa)
            .then_with(|| {
                macros[b]
                    .approx_radius()
                    .total_cmp(&macros[a].approx_radius())
            })
            .then_with(|| ctx.comps[ca].path.cmp(&ctx.comps[cb].path))
    });

    let cardinal_rots = [0.0, 90.0, 180.0, 270.0];

    for &mi in &order {
        let hint_pt = Point2D::new(mu_u[mi], mu_v[mi]);
        let hint_deg = normalize_angle_deg(mu_theta[mi].to_degrees());

        match &macros[mi] {
            MacroUnit::RigidBlock { block_idx, .. } => {
                let blk = &ctx.unlocked_blocks[*block_idx];
                let members: Vec<usize> = blk.members.iter().map(|m| m.0).collect();
                let mut best_state: Option<(f64, Point2D, f64)> = None;

                let mut cands = vec![hint_pt];
                for ring in 1..=7 {
                    let r = 1.8 * (ring as f64);
                    for s in 0..8 {
                        let ang = (s as f64) * std::f64::consts::TAU / 8.0;
                        cands.push(Point2D::new(
                            hint_pt.u + r * ang.cos(),
                            hint_pt.v + r * ang.sin(),
                        ));
                    }
                }
                for pt in cands {
                    for &drot in &cardinal_rots {
                        let clamped = apply_block_pose(ctx, blk, pt, drot, poses, geoms);
                        let c = ctx.local_cost(index, None, &members, poses, geoms)
                            + 0.25 * clamped.dist(hint_pt);
                        if best_state.as_ref().is_none_or(|b| c < b.0) {
                            best_state = Some((c, clamped, drot));
                        }
                    }
                }
                if let Some((_, bpt, bdrot)) = best_state {
                    let _ = apply_block_pose(ctx, blk, bpt, bdrot, poses, geoms);
                }
            }
            MacroUnit::IcSubsystem { hub_idx, .. }
            | MacroUnit::Single {
                comp_idx: hub_idx, ..
            } => {
                let idx = *hub_idx;
                place_single_near_hint(ctx, idx, hint_pt, hint_deg, poses, geoms, rng);
            }
        }
    }

    // Coordinate-descent orientation pass over placed multi-pin ICs & RigidBlocks (now that all
    // peers are placed!) so paired bus ICs & blocks settle into zero-crossing facing orientations!
    for _pass in 0..2 {
        if deadline.is_some_and(|d| Instant::now() >= d) {
            break;
        }
        for &mi in &order {
            match &macros[mi] {
                MacroUnit::RigidBlock { block_idx, .. } => {
                    let blk = &ctx.unlocked_blocks[*block_idx];
                    let Some((cur_anc, cur_drot)) = ctx.block_pose_from_members(*block_idx, poses)
                    else {
                        continue;
                    };
                    let members: Vec<usize> = blk.members.iter().map(|m| m.0).collect();
                    let mut best_drot = cur_drot;
                    let mut best_c = ctx.local_cost(index, None, &members, poses, geoms);
                    for &drot in &cardinal_rots {
                        let _ = apply_block_pose(ctx, blk, cur_anc, drot, poses, geoms);
                        let c = ctx.local_cost(index, None, &members, poses, geoms);
                        if c + 1e-6 < best_c {
                            best_c = c;
                            best_drot = drot;
                        }
                    }
                    let _ = apply_block_pose(ctx, blk, cur_anc, best_drot, poses, geoms);
                }
                MacroUnit::IcSubsystem { hub_idx: idx, .. }
                | MacroUnit::Single { comp_idx: idx, .. } => {
                    let idx = *idx;
                    if ctx.comps[idx].pad_count < 4
                        || matches!(
                            ctx.comps[idx].constraint,
                            PlacementConstraint::SlideSegment {
                                rot_deg: Some(_),
                                ..
                            }
                        )
                    {
                        continue;
                    }
                    let cur_p = poses[idx];
                    let mut best_rot = cur_p.rot_deg;
                    let mut best_c = ctx.local_cost(index, None, &[idx], poses, geoms);
                    for &rot in &cardinal_rots {
                        let cand = ctx.clamp_pose(
                            idx,
                            CompPose {
                                rot_deg: rot,
                                ..cur_p
                            },
                        );
                        poses[idx] = cand;
                        geoms[idx] = ctx.compute_geom(idx, cand);
                        let c = ctx.local_cost(index, None, &[idx], poses, geoms);
                        if c + 1e-6 < best_c {
                            best_c = c;
                            best_rot = rot;
                        }
                    }
                    let chosen = ctx.clamp_pose(
                        idx,
                        CompPose {
                            rot_deg: best_rot,
                            ..cur_p
                        },
                    );
                    poses[idx] = chosen;
                    geoms[idx] = ctx.compute_geom(idx, chosen);
                }
            }
        }
    }

    // Finally unpack satellite decoupling capacitors & dedicated passives around their oriented hub ICs!
    for &mi in &order {
        if let MacroUnit::IcSubsystem {
            hub_idx,
            satellites,
            ..
        } = &macros[mi]
        {
            place_satellites_around_hub(ctx, *hub_idx, satellites, poses, geoms, deadline, rng);
        }
    }
}

fn place_single_near_hint(
    ctx: &SolverCtx,
    idx: usize,
    hint_pt: Point2D,
    hint_deg: f64,
    poses: &mut [CompPose],
    geoms: &mut [CompGeomCache],
    rng: &mut DeterministicRng,
) {
    let cardinal_rots = [0.0, 90.0, 180.0, 270.0];
    let attr = neighbor_attraction_target(ctx, idx, poses);
    let blend_target = hint_pt.lerp(attr, 0.35);
    let sides: &[ComponentSide] = if ctx.comps[idx].can_flip_side {
        &[ComponentSide::Front, ComponentSide::Back]
    } else {
        std::slice::from_ref(&poses[idx].side)
    };

    let mut best_pose = None;
    let mut best_geom = None;
    let mut best_cost = f64::INFINITY;

    match &ctx.comps[idx].constraint {
        PlacementConstraint::SlideSegment { rot_deg, .. } => {
            let rots: &[f64] = if let Some(sr) = rot_deg {
                std::slice::from_ref(sr)
            } else {
                &cardinal_rots
            };
            for step in 0..=28 {
                let t = (step as f64) / 28.0;
                for &rot in rots {
                    let cand = ctx.clamp_pose(
                        idx,
                        CompPose {
                            placed: true,
                            u: 0.0,
                            v: 0.0,
                            rot_deg: rot,
                            side: poses[idx].side,
                            slide_t: t,
                        },
                    );
                    let g = ctx.compute_geom(idx, cand);
                    let c = local_candidate_cost(ctx, idx, cand, &g, poses, geoms, blend_target);
                    if c < best_cost {
                        best_cost = c;
                        best_pose = Some(cand);
                        best_geom = Some(g);
                    }
                }
            }
        }
        _ => {
            let search_box =
                if let PlacementConstraint::RegionBox { rect } = &ctx.comps[idx].constraint {
                    rect.normalized()
                } else {
                    ctx.outer_bbox
                };
            let center = Point2D::new(
                blend_target.u.clamp(search_box.u0, search_box.u1),
                blend_target.v.clamp(search_box.v0, search_box.v1),
            );
            let mut candidates = Vec::with_capacity(96);
            candidates.push(Point2D::new(
                hint_pt.u.clamp(search_box.u0, search_box.u1),
                hint_pt.v.clamp(search_box.v0, search_box.v1),
            ));
            candidates.push(center);
            let max_r = search_box.width().max(search_box.height());
            for ring in 1..=9 {
                let r = 0.85 * (ring as f64) * (1.0 + (ring as f64) * 0.24);
                if r > max_r {
                    break;
                }
                let spokes = 8 + (ring % 2) * 4;
                let phase = rng.next_f64() * std::f64::consts::TAU;
                for s in 0..spokes {
                    let ang = phase + (s as f64) * std::f64::consts::TAU / (spokes as f64);
                    candidates.push(Point2D::new(
                        (center.u + r * ang.cos()).clamp(search_box.u0, search_box.u1),
                        (center.v + r * ang.sin()).clamp(search_box.v0, search_box.v1),
                    ));
                }
            }
            for gx in 1..=6 {
                for gy in 1..=6 {
                    candidates.push(Point2D::new(
                        search_box.u0 + search_box.width() * ((gx as f64) / 7.0),
                        search_box.v0 + search_box.height() * ((gy as f64) / 7.0),
                    ));
                }
            }

            for &side in sides {
                for &pt in &candidates {
                    for &rot in &cardinal_rots {
                        let ang_diff = (rot - hint_deg).rem_euclid(360.0);
                        let ang_bias = ang_diff.min(360.0 - ang_diff) * 0.004;
                        let side_bias = if side == ComponentSide::Back {
                            0.35
                        } else {
                            0.0
                        };
                        let cand = ctx.clamp_pose(
                            idx,
                            CompPose {
                                placed: true,
                                u: pt.u,
                                v: pt.v,
                                rot_deg: rot,
                                side,
                                slide_t: 0.5,
                            },
                        );
                        let g = ctx.compute_geom(idx, cand);
                        let c =
                            local_candidate_cost(ctx, idx, cand, &g, poses, geoms, blend_target)
                                + ang_bias
                                + side_bias;
                        if c < best_cost {
                            best_cost = c;
                            best_pose = Some(cand);
                            best_geom = Some(g);
                        }
                    }
                }
            }
        }
    }

    if let (Some(p), Some(g)) = (best_pose, best_geom) {
        poses[idx] = p;
        geoms[idx] = g;
    }
}
