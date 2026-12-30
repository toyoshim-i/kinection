use super::cost::{CompGeomCache, CompPose, SolverCtx, UnlockedBlockSpec};
use kinection_model::{
    normalize_angle_deg, ComponentSide, DeterministicRng, PlacementConstraint, Point2D,
};
use std::collections::BTreeSet;
use std::time::Instant;

/// Hierarchical macro representation unifying unlocked `RelocatableBlock`s,
/// auto-clustered IC + decoupling-cap subsystems, and standalone movable components.
#[derive(Clone)]
pub(super) enum MacroUnit {
    /// Unlocked user-defined `RelocatableBlock` moving rigidly with its internal copper.
    RigidBlock {
        block_idx: usize,
        approx_radius: f64,
    },
    /// Movable multi-pin IC (`hub_idx`) together with its movable decoupling caps / local satellites.
    IcSubsystem {
        hub_idx: usize,
        satellites: Vec<usize>,
        approx_radius: f64,
    },
    /// Standalone movable component (connector, passive, etc.).
    Single { comp_idx: usize, approx_radius: f64 },
}

impl MacroUnit {
    pub(super) fn primary_comp(&self, ctx: &SolverCtx) -> usize {
        match *self {
            Self::RigidBlock { block_idx, .. } => ctx.unlocked_blocks[block_idx].members[0].0,
            Self::IcSubsystem { hub_idx, .. } => hub_idx,
            Self::Single { comp_idx, .. } => comp_idx,
        }
    }

    pub(super) fn member_indices(&self, ctx: &SolverCtx) -> Vec<usize> {
        match self {
            Self::RigidBlock { block_idx, .. } => ctx.unlocked_blocks[*block_idx]
                .members
                .iter()
                .map(|m| m.0)
                .collect(),
            Self::IcSubsystem {
                hub_idx,
                satellites,
                ..
            } => {
                let mut v = Vec::with_capacity(1 + satellites.len());
                v.push(*hub_idx);
                v.extend(satellites.iter().copied());
                v
            }
            Self::Single { comp_idx, .. } => vec![*comp_idx],
        }
    }

    pub(super) fn approx_radius(&self) -> f64 {
        match *self {
            Self::RigidBlock { approx_radius, .. }
            | Self::IcSubsystem { approx_radius, .. }
            | Self::Single { approx_radius, .. } => approx_radius,
        }
    }
}

pub(super) fn build_macro_units(ctx: &SolverCtx) -> Vec<MacroUnit> {
    let mut assigned: BTreeSet<usize> = BTreeSet::new();
    let mut units: Vec<MacroUnit> = Vec::new();

    // 1. Unlocked RelocatableBlocks
    for (bi, blk) in ctx.unlocked_blocks.iter().enumerate() {
        let mut area_sum = 0.0;
        for &(ci, _, _, _, _) in &blk.members {
            assigned.insert(ci);
            area_sum += ctx.comps[ci].courtyard_area;
        }
        let rad = ((area_sum * 1.4) / std::f64::consts::PI).sqrt().max(2.0);
        units.push(MacroUnit::RigidBlock {
            block_idx: bi,
            approx_radius: rad,
        });
    }

    // 2. Auto-cluster movable hub ICs (`pad_count >= 6` or decouple hub) with their movable decoupling caps
    let mut hub_candidates: Vec<usize> = ctx
        .movable_indices
        .iter()
        .copied()
        .filter(|&i| {
            !assigned.contains(&i)
                && !matches!(
                    ctx.comps[i].constraint,
                    PlacementConstraint::SlideSegment { .. }
                )
                && (ctx.comps[i].pad_count >= 6 || ctx.decouples.iter().any(|d| d.hub_idx == i))
        })
        .collect();
    hub_candidates.sort_by(|&a, &b| {
        ctx.comps[b]
            .pad_count
            .cmp(&ctx.comps[a].pad_count)
            .then_with(|| {
                ctx.comps[b]
                    .courtyard_area
                    .total_cmp(&ctx.comps[a].courtyard_area)
            })
            .then_with(|| ctx.comps[a].path.cmp(&ctx.comps[b].path))
    });

    for hub_idx in hub_candidates {
        if assigned.contains(&hub_idx) {
            continue;
        }
        assigned.insert(hub_idx);
        let mut sats = Vec::new();
        let mut sat_area = 0.0;
        for d in &ctx.decouples {
            if d.hub_idx == hub_idx
                && ctx.comps[d.cap_idx].movable
                && !assigned.contains(&d.cap_idx)
                && matches!(
                    ctx.comps[d.cap_idx].constraint,
                    PlacementConstraint::Free | PlacementConstraint::RegionBox { .. }
                )
            {
                assigned.insert(d.cap_idx);
                sat_area += ctx.comps[d.cap_idx].courtyard_area;
                sats.push(d.cap_idx);
            }
        }
        // Pull in crystal/load-cap sub-cluster satellites attached to this hub IC (#25)
        for sp in &ctx.soft_proximities {
            if sp.anchor_idx == hub_idx
                && ctx.comps[sp.target_idx].movable
                && !assigned.contains(&sp.target_idx)
                && matches!(
                    ctx.comps[sp.target_idx].constraint,
                    PlacementConstraint::Free | PlacementConstraint::RegionBox { .. }
                )
            {
                assigned.insert(sp.target_idx);
                sat_area += ctx.comps[sp.target_idx].courtyard_area;
                sats.push(sp.target_idx);
                for sp2 in &ctx.soft_proximities {
                    if sp2.anchor_idx == sp.target_idx
                        && ctx.comps[sp2.target_idx].movable
                        && !assigned.contains(&sp2.target_idx)
                        && matches!(
                            ctx.comps[sp2.target_idx].constraint,
                            PlacementConstraint::Free | PlacementConstraint::RegionBox { .. }
                        )
                    {
                        assigned.insert(sp2.target_idx);
                        sat_area += ctx.comps[sp2.target_idx].courtyard_area;
                        sats.push(sp2.target_idx);
                    }
                }
            }
        }
        // Also cluster dedicated 2-pin passives connected exclusively to this hub IC.
        for &ci in &ctx.movable_indices {
            if sats.len() >= 28 {
                break;
            }
            if assigned.contains(&ci)
                || ctx.comps[ci].pad_count != 2
                || ctx.comps[ci].has_thru_hole
                || ctx.comps[ci].courtyard_area > 12.0
                || !matches!(
                    ctx.comps[ci].constraint,
                    PlacementConstraint::Free | PlacementConstraint::RegionBox { .. }
                )
            {
                continue;
            }
            let nbrs = &ctx.comp_neighbors[ci];
            if nbrs.len() == 1 && nbrs[0].0 == hub_idx {
                assigned.insert(ci);
                sat_area += ctx.comps[ci].courtyard_area;
                sats.push(ci);
            }
        }
        let eff_area =
            ctx.comps[hub_idx].courtyard_area + sat_area * 0.85 + ctx.channel_margin_mm * 3.0;
        let rad = (eff_area / std::f64::consts::PI)
            .sqrt()
            .max(ctx.comps[hub_idx].approx_radius + ctx.channel_margin_mm * 0.6);
        if sats.is_empty() {
            units.push(MacroUnit::Single {
                comp_idx: hub_idx,
                approx_radius: rad,
            });
        } else {
            units.push(MacroUnit::IcSubsystem {
                hub_idx,
                satellites: sats,
                approx_radius: rad,
            });
        }
    }

    // 3. Remaining standalone movable parts
    for &ci in &ctx.movable_indices {
        if assigned.insert(ci) {
            units.push(MacroUnit::Single {
                comp_idx: ci,
                approx_radius: ctx.comps[ci].approx_radius,
            });
        }
    }

    units
}

/// Transform all member poses of an unlocked `RelocatableBlock` to `(new_anchor, delta_rot_deg)`
/// relative to its original `orig_anchor` and `orig_rot_deg`, returning the clamped anchor actually applied.
pub(super) fn apply_block_pose(
    ctx: &SolverCtx,
    blk: &UnlockedBlockSpec,
    new_anchor: Point2D,
    delta_rot_deg: f64,
    poses: &mut [CompPose],
    geoms: &mut [CompGeomCache],
) -> Point2D {
    let margin_u = 1.0_f64.min(ctx.outer_bbox.width() * 0.25);
    let margin_v = 1.0_f64.min(ctx.outer_bbox.height() * 0.25);
    let clamped_anchor = Point2D::new(
        new_anchor
            .u
            .clamp(ctx.outer_bbox.u0 + margin_u, ctx.outer_bbox.u1 - margin_u),
        new_anchor
            .v
            .clamp(ctx.outer_bbox.v0 + margin_v, ctx.outer_bbox.v1 - margin_v),
    );
    for &(ci, orig_u, orig_v, orig_rot, orig_side) in &blk.members {
        let rotated = Point2D::new(orig_u, orig_v).rotate_around(blk.orig_anchor, delta_rot_deg);
        let p = CompPose {
            placed: true,
            u: rotated.u + (clamped_anchor.u - blk.orig_anchor.u),
            v: rotated.v + (clamped_anchor.v - blk.orig_anchor.v),
            rot_deg: normalize_angle_deg(orig_rot + delta_rot_deg),
            side: orig_side,
            slide_t: 0.5,
        };
        poses[ci] = p;
        geoms[ci] = ctx.compute_geom(ci, p);
    }
    clamped_anchor
}

/// Rigidly translate and rotate an `IcSubsystem` (hub + placed satellites) around the hub center.
pub(super) fn transform_ic_subsystem(
    ctx: &SolverCtx,
    hub_idx: usize,
    satellites: &[usize],
    new_hub: Point2D,
    delta_rot_deg: f64,
    poses: &mut [CompPose],
    geoms: &mut [CompGeomCache],
) {
    let old_hub = poses[hub_idx];
    let old_center = Point2D::new(old_hub.u, old_hub.v);
    let next_hub = ctx.clamp_pose(
        hub_idx,
        CompPose {
            placed: true,
            u: new_hub.u,
            v: new_hub.v,
            rot_deg: old_hub.rot_deg + delta_rot_deg,
            ..old_hub
        },
    );
    let du = next_hub.u - old_hub.u;
    let dv = next_hub.v - old_hub.v;
    let actual_drot = next_hub.rot_deg - old_hub.rot_deg;

    poses[hub_idx] = next_hub;
    geoms[hub_idx] = ctx.compute_geom(hub_idx, next_hub);

    for &si in satellites {
        if !poses[si].placed {
            continue;
        }
        let old_s = poses[si];
        let rot_pt = Point2D::new(old_s.u, old_s.v).rotate_around(old_center, actual_drot);
        let next_s = ctx.clamp_pose(
            si,
            CompPose {
                u: rot_pt.u + du,
                v: rot_pt.v + dv,
                rot_deg: old_s.rot_deg + actual_drot,
                ..old_s
            },
        );
        poses[si] = next_s;
        geoms[si] = ctx.compute_geom(si, next_s);
    }
}

pub(super) fn neighbor_attraction_target(
    ctx: &SolverCtx,
    idx: usize,
    poses: &[CompPose],
) -> Point2D {
    let mut su = 0.0;
    let mut sv = 0.0;
    let mut sw = 0.0;

    for &(nbr, w) in &ctx.comp_neighbors[idx] {
        if poses[nbr].placed {
            su += poses[nbr].u * w;
            sv += poses[nbr].v * w;
            sw += w;
        }
    }

    let prefix = &ctx.comps[idx].hierarchy_prefix;
    if !prefix.is_empty() {
        for (other, cs) in ctx.comps.iter().enumerate() {
            if other != idx && poses[other].placed && &cs.hierarchy_prefix == prefix {
                su += poses[other].u * 0.35;
                sv += poses[other].v * 0.35;
                sw += 0.35;
            }
        }
    }

    if sw > 1e-9 {
        Point2D::new(su / sw, sv / sw)
    } else {
        ctx.outer_bbox.center()
    }
}

pub(super) fn local_candidate_cost(
    ctx: &SolverCtx,
    idx: usize,
    cand_pose: CompPose,
    cand_geom: &CompGeomCache,
    poses: &[CompPose],
    geoms: &[CompGeomCache],
    target: Point2D,
) -> f64 {
    let mut cost = ctx.single_comp_boundary_penalty(idx, cand_pose, cand_geom);
    for other in 0..ctx.comps.len() {
        if other != idx && poses[other].placed {
            cost += ctx.pair_overlap_penalty(
                idx,
                cand_pose,
                cand_geom,
                other,
                poses[other],
                &geoms[other],
            );
        }
    }

    for &(nbr, w) in &ctx.comp_neighbors[idx] {
        if poses[nbr].placed {
            cost += w * Point2D::new(cand_pose.u, cand_pose.v)
                .dist(Point2D::new(poses[nbr].u, poses[nbr].v));
        }
    }
    cost += 0.30 * Point2D::new(cand_pose.u, cand_pose.v).dist(target);

    for spec in &ctx.decouples {
        if spec.cap_idx == idx && poses[spec.hub_idx].placed {
            let hub_geom = &geoms[spec.hub_idx];
            let mut best_d = f64::INFINITY;
            for &hi in &spec.hub_pads {
                let hp =
                    hub_geom.pad_centers.get(hi).copied().unwrap_or_else(|| {
                        Point2D::new(poses[spec.hub_idx].u, poses[spec.hub_idx].v)
                    });
                for &ci in &spec.cap_pads {
                    let cp = cand_geom
                        .pad_centers
                        .get(ci)
                        .copied()
                        .unwrap_or_else(|| Point2D::new(cand_pose.u, cand_pose.v));
                    best_d = best_d.min(hp.dist(cp));
                }
            }
            if best_d.is_finite() {
                let z_extra = if poses[spec.hub_idx].side != cand_pose.side {
                    0.35
                } else {
                    0.0
                };
                let eff_d = best_d + z_extra;
                cost += 3.5 * eff_d;
                let safe_limit = (spec.limit_mm - 0.05).max(0.1);
                if eff_d > safe_limit {
                    let excess = eff_d - safe_limit;
                    cost += 14_000.0 + 6_000.0 * excess;
                }
            }
        }
    }

    for sp in &ctx.sym_pairs {
        let partner = if sp.comp_a == idx {
            Some(sp.comp_b)
        } else if sp.comp_b == idx {
            Some(sp.comp_a)
        } else {
            None
        };
        if let Some(p_idx) = partner {
            if poses[p_idx].placed {
                let d = (cand_pose.u - poses[p_idx].u).hypot(cand_pose.v - poses[p_idx].v);
                let over = (d - sp.ideal_pitch_mm).max(0.0);
                let drot = (cand_pose.rot_deg - poses[p_idx].rot_deg).rem_euclid(180.0);
                let rdiff = drot.min(180.0 - drot);
                let side_pen = if cand_pose.side != poses[p_idx].side {
                    15.0
                } else {
                    0.0
                };
                cost += 8.0 * over + 1.4 * over * over.min(15.0) + 0.12 * rdiff + side_pen;
            }
        }
    }

    for sp in &ctx.soft_proximities {
        if sp.target_idx == idx && poses[sp.anchor_idx].placed {
            let ag = &geoms[sp.anchor_idx];
            let mut best_d = f64::INFINITY;
            for &ap in &sp.anchor_pads {
                let a_pt = ag.pad_centers.get(ap).copied().unwrap_or_else(|| {
                    Point2D::new(poses[sp.anchor_idx].u, poses[sp.anchor_idx].v)
                });
                for &tp in &sp.target_pads {
                    let t_pt = cand_geom
                        .pad_centers
                        .get(tp)
                        .copied()
                        .unwrap_or_else(|| Point2D::new(cand_pose.u, cand_pose.v));
                    best_d = best_d.min(a_pt.dist(t_pt));
                }
            }
            if best_d.is_finite() {
                if poses[sp.anchor_idx].side != cand_pose.side {
                    best_d += 0.35;
                }
                let over = (best_d - sp.ideal_max_mm).max(0.0);
                cost += sp.weight * best_d + 3.5 * over * over.min(18.0);
            }
        }
    }

    for pb in &ctx.pour_bridges {
        if pb.bridge_idx == idx {
            let avg = |list: &[usize]| -> Option<Point2D> {
                let mut su = 0.0;
                let mut sv = 0.0;
                let mut cnt = 0usize;
                for &ci in list {
                    if poses[ci].placed {
                        su += poses[ci].u;
                        sv += poses[ci].v;
                        cnt += 1;
                    }
                }
                (cnt > 0).then(|| Point2D::new(su / (cnt as f64), sv / (cnt as f64)))
            };
            if let (Some(ca), Some(cb)) = (avg(&pb.domain_a), avg(&pb.domain_b)) {
                cost += 2.5 * Point2D::new(cand_pose.u, cand_pose.v).dist(cb.lerp(ca, 0.30));
            }
        }
    }

    cost
}

/// Place decoupling capacitors and dedicated 2-pin satellites around `hub_idx` respecting
/// `channel_margin_mm`, `limit_mm`, back-side availability (`can_flip_side`), and wall-clock budget.
pub(super) fn place_satellites_around_hub(
    ctx: &SolverCtx,
    hub_idx: usize,
    satellites: &[usize],
    poses: &mut [CompPose],
    geoms: &mut [CompGeomCache],
    deadline: Option<Instant>,
    _rng: &mut DeterministicRng,
) {
    if !poses[hub_idx].placed || satellites.is_empty() {
        return;
    }
    for &si in satellites {
        poses[si].placed = false;
    }

    let mut ordered = satellites.to_vec();
    ordered.sort_by(|&a, &b| {
        let la = ctx
            .decouples
            .iter()
            .filter(|d| d.cap_idx == a)
            .map(|d| d.limit_mm)
            .fold(f64::INFINITY, f64::min);
        let lb = ctx
            .decouples
            .iter()
            .filter(|d| d.cap_idx == b)
            .map(|d| d.limit_mm)
            .fold(f64::INFINITY, f64::min);
        la.total_cmp(&lb)
            .then_with(|| ctx.comps[a].path.cmp(&ctx.comps[b].path))
    });

    let cardinal_rots = [0.0, 90.0, 180.0, 270.0];
    let hub_center = Point2D::new(poses[hub_idx].u, poses[hub_idx].v);

    for (sat_ord, cap_idx) in ordered.into_iter().enumerate() {
        let mut hub_pads: Vec<Point2D> = if let Some(spec) = ctx
            .decouples
            .iter()
            .find(|d| d.hub_idx == hub_idx && d.cap_idx == cap_idx)
        {
            if spec.hub_pads.is_empty() {
                vec![hub_center]
            } else {
                spec.hub_pads
                    .iter()
                    .filter_map(|&pi| geoms[hub_idx].pad_centers.get(pi).copied())
                    .collect()
            }
        } else {
            // Dedicated 2-pin passive (e.g. crystal / pull-up): find connected pad(s) on `hub_idx`.
            let mut pts = Vec::new();
            for net in &ctx.nets {
                let touches_cap = net.pads.iter().any(|&(ci, _)| ci == cap_idx);
                if touches_cap {
                    for &(ci, pi) in &net.pads {
                        if ci == hub_idx {
                            if let Some(&pt) = geoms[hub_idx].pad_centers.get(pi) {
                                pts.push(pt);
                            }
                        }
                    }
                }
            }
            if pts.is_empty() {
                vec![hub_center]
            } else {
                pts
            }
        };

        // Bound multi-pin supply rail probes to at most 6 well-spread distinct hub pads so
        // 20-pin VDD rails stay fast and spread caps cleanly around the perimeter.
        if hub_pads.len() > 6 {
            let stride = hub_pads.len() as f64 / 6.0;
            let offset = sat_ord % hub_pads.len();
            let mut sampled = Vec::with_capacity(6);
            for k in 0..6 {
                let idx = (offset + ((k as f64) * stride).floor() as usize) % hub_pads.len();
                let pt = hub_pads[idx];
                if !sampled.iter().any(|&p: &Point2D| p.dist(pt) < 0.3) {
                    sampled.push(pt);
                }
            }
            if !sampled.is_empty() {
                hub_pads = sampled;
            }
        }

        let target = neighbor_attraction_target(ctx, cap_idx, poses);
        let sides: &[ComponentSide] = if ctx.comps[cap_idx].can_flip_side {
            &[ComponentSide::Back, ComponentSide::Front]
        } else {
            std::slice::from_ref(&poses[cap_idx].side)
        };

        let mut best_pose = None;
        let mut best_geom = None;
        let mut best_cost = f64::INFINITY;
        let budget_expired = deadline.is_some_and(|d| Instant::now() >= d);

        'probe: for &side in sides {
            for &hp in &hub_pads {
                let base_ang = if hp.dist(hub_center) > 1e-4 {
                    (hp.v - hub_center.v).atan2(hp.u - hub_center.u)
                } else {
                    0.0
                };
                // On opposite side of an SMD IC, probe directly under/near the pad first!
                let start_step = if side != poses[hub_idx].side { 0 } else { 1 };
                let max_step = if budget_expired { 4 } else { 11 };
                for r_step in start_step..=max_step {
                    let radius = if r_step == 0 {
                        0.15
                    } else {
                        0.50 + 0.42 * (r_step as f64)
                    };
                    let spokes = if r_step == 0 {
                        4
                    } else if budget_expired {
                        6
                    } else {
                        12
                    };
                    for a_step in 0..spokes {
                        let ang =
                            base_ang + (a_step as f64) * std::f64::consts::TAU / (spokes as f64);
                        let pt = Point2D::new(hp.u + radius * ang.cos(), hp.v + radius * ang.sin());
                        for &rot in &cardinal_rots {
                            let cand = ctx.clamp_pose(
                                cap_idx,
                                CompPose {
                                    placed: true,
                                    u: pt.u,
                                    v: pt.v,
                                    rot_deg: rot,
                                    side,
                                    slide_t: 0.5,
                                },
                            );
                            let g = ctx.compute_geom(cap_idx, cand);
                            let c =
                                local_candidate_cost(ctx, cap_idx, cand, &g, poses, geoms, target);
                            if c < best_cost {
                                best_cost = c;
                                best_pose = Some(cand);
                                best_geom = Some(g);
                            }
                        }
                    }
                    if best_cost < 10_000.0 && deadline.is_some_and(|d| Instant::now() >= d) {
                        break 'probe;
                    }
                }
            }
        }

        if let (Some(p), Some(g)) = (best_pose, best_geom) {
            poses[cap_idx] = p;
            geoms[cap_idx] = g;
        }
    }
}
