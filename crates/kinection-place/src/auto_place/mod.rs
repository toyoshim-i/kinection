mod analytical;
mod anneal;
mod cluster;
mod cost;
#[cfg(test)]
mod tests;

use self::analytical::analytical_global_stage;
use self::anneal::{greedy_zero_temp_polish, run_simulated_annealing};
use self::cluster::build_macro_units;
use self::cost::{build_solver_ctx, compute_board_hpwl};
use crate::blocks::move_block;
use crate::error::PlaceError;
use crate::estimate::estimate_routing_capacity;
use crate::validate::{validate_placement, PlacementValidation};
use kinection_model::{round4, BoardState, DeterministicRng, Placement, Point2D};
use serde::{Deserialize, Serialize};
use std::collections::BTreeSet;
use std::time::{Duration, Instant};

/// Controls whether `auto_place` may flip movable components onto `B.Cu`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum SidePolicy {
    /// Single-sided default: keep newly placed movable components on `F.Cu`.
    #[default]
    Front,
    /// Keep ICs/connectors on their current side (`F.Cu`), while allowing 2-pin SMD passives
    /// and decoupling capacitors to use `B.Cu` (including opposite SMD IC pads).
    PassivesBack,
    /// Allow all movable non-slide components to explore both `F.Cu` and `B.Cu`.
    Both,
}

impl SidePolicy {
    pub fn parse_arg(raw: &str) -> Result<Self, String> {
        match raw.trim().to_ascii_lowercase().as_str() {
            "front" | "f" | "f.cu" => Ok(Self::Front),
            "passives-back" | "passives_back" | "passive-back" => Ok(Self::PassivesBack),
            "both" | "all" | "double" => Ok(Self::Both),
            other => Err(format!(
                "Invalid --sides '{other}': expected 'front', 'passives-back', or 'both'"
            )),
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AutoPlaceConfig {
    pub seed: u64,
    pub only_unplaced: bool,
    pub component_patterns: Vec<String>,
    pub iterations: usize,
    pub channel_margin_mm: f64,
    #[serde(default)]
    pub sides: SidePolicy,
    /// Optional wall-clock budget; annealing and polish stop early (keeping the best state).
    #[serde(default)]
    pub max_seconds: Option<f64>,
    /// Print lightweight progress lines to stderr.
    #[serde(default)]
    pub progress: bool,
}

impl Default for AutoPlaceConfig {
    fn default() -> Self {
        Self {
            seed: 42,
            only_unplaced: false,
            component_patterns: vec!["*".into()],
            iterations: 2500,
            channel_margin_mm: 0.8,
            sides: SidePolicy::Front,
            max_seconds: None,
            progress: false,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AutoPlaceReport {
    pub seed: u64,
    pub movable_components: usize,
    pub initial_cost: f64,
    pub final_cost: f64,
    pub hpwl_mm: f64,
    pub ratsnest_crossings: usize,
    pub deficit_cuts: usize,
    pub validation: PlacementValidation,
}

/// Run deterministic three-stage placement:
/// 1. Subcircuit macro clustering + Nesterov analytical global placement with pin-orientation torque,
/// 2. Spatial-grid accelerated multi-granularity Simulated Annealing (macro + single-part + RUDY + crossings),
/// 3. Pairwise overlap repulsion + zero-temperature legalization polish.
pub fn auto_place(
    board: &mut BoardState,
    cfg: &AutoPlaceConfig,
) -> Result<AutoPlaceReport, PlaceError> {
    let (ctx, mut poses) = build_solver_ctx(board, cfg)?;
    let movable_count = ctx.movable_indices.len();
    let index = ctx.build_comp_index();
    let started = Instant::now();
    let deadline = cfg
        .max_seconds
        .filter(|s| *s > 0.0)
        .map(|s| started + Duration::from_secs_f64(s));

    let mut geoms: Vec<_> = (0..ctx.comps.len())
        .map(|i| ctx.compute_geom(i, poses[i]))
        .collect();

    if movable_count == 0 {
        let cost = round4(ctx.total_cost(&poses, &geoms));
        let hpwl_mm = compute_board_hpwl(board);
        let est = estimate_routing_capacity(board);
        return Ok(AutoPlaceReport {
            seed: cfg.seed,
            movable_components: 0,
            initial_cost: cost,
            final_cost: cost,
            hpwl_mm,
            ratsnest_crossings: est.ratsnest_crossings,
            deficit_cuts: est.deficit_cuts,
            validation: est.validation,
        });
    }

    let all_initially_placed = ctx.movable_indices.iter().all(|&i| poses[i].placed);
    let orig_block_states: Vec<(Point2D, f64)> = ctx
        .unlocked_blocks
        .iter()
        .map(|b| (b.orig_anchor, 0.0))
        .collect();

    let pre_stage1_snapshot = if all_initially_placed {
        let c = ctx.total_cost(&poses, &geoms);
        Some((c, poses.clone(), geoms.clone(), orig_block_states.clone()))
    } else {
        None
    };

    let macros = build_macro_units(&ctx);
    let mut rng = DeterministicRng::new(cfg.seed);

    // Stage 1: Analytical pin-torque global solve + macro/satellite discretization
    analytical_global_stage(&ctx, &index, &macros, &mut poses, &mut geoms, &mut rng);

    // Reconstruct each unlocked block's `(new_anchor, delta_rot)` from Stage 1 member poses
    let mut block_states: Vec<(Point2D, f64)> = ctx
        .unlocked_blocks
        .iter()
        .map(|blk| {
            let (ci, orig_u, orig_v, orig_rot, _) = blk.members[0];
            let drot = poses[ci].rot_deg - orig_rot;
            let rot_orig = Point2D::new(orig_u, orig_v).rotate_around(blk.orig_anchor, drot);
            let new_anc = Point2D::new(
                blk.orig_anchor.u + (poses[ci].u - rot_orig.u),
                blk.orig_anchor.v + (poses[ci].v - rot_orig.v),
            );
            (new_anc, drot)
        })
        .collect();

    let stage1_cost = ctx.total_cost(&poses, &geoms);
    let (initial_cost, mut best_cost, mut best_poses, mut best_geoms, mut best_block_states) =
        if let Some((pre_cost, pre_poses, pre_geoms, pre_bs)) = pre_stage1_snapshot {
            if pre_cost < stage1_cost {
                (pre_cost, pre_cost, pre_poses, pre_geoms, pre_bs)
            } else {
                (
                    pre_cost,
                    stage1_cost,
                    poses.clone(),
                    geoms.clone(),
                    block_states.clone(),
                )
            }
        } else {
            (
                stage1_cost,
                stage1_cost,
                poses.clone(),
                geoms.clone(),
                block_states.clone(),
            )
        };

    // Stage 2: Spatial-grid accelerated multi-granularity Simulated Annealing
    run_simulated_annealing(
        &ctx,
        &index,
        &macros,
        &mut poses,
        &mut geoms,
        &mut block_states,
        &mut best_cost,
        &mut best_poses,
        &mut best_geoms,
        &mut best_block_states,
        cfg.iterations,
        deadline,
        cfg.progress,
        &mut rng,
    );

    // Stage 3: Restore best SA state and perform overlap-clearing legalization polish
    poses = best_poses;
    geoms = best_geoms;
    greedy_zero_temp_polish(&ctx, &index, &mut poses, &mut geoms, deadline, cfg.progress);
    if cfg.progress {
        eprintln!(
            "place-auto: finished in {:.2}s",
            started.elapsed().as_secs_f64()
        );
    }

    // Write back unlocked RelocatableBlocks rigidly via `move_block` so internal copper transforms atomically!
    let mut block_member_indices = BTreeSet::new();
    for (bi, blk) in ctx.unlocked_blocks.iter().enumerate() {
        for &(ci, _, _, _, _) in &blk.members {
            block_member_indices.insert(ci);
        }
        let (target_anc, delta_rot) = best_block_states[bi];
        if target_anc.dist(blk.orig_anchor) > 1e-4 || delta_rot.abs() > 1e-4 {
            let _ = move_block(board, &blk.id, target_anc.round4(), round4(delta_rot));
        }
    }

    // Round placements and write back non-block movable components
    for &idx in &ctx.movable_indices {
        if block_member_indices.contains(&idx) {
            if let Some(pl) = board.components[idx].placement {
                poses[idx].u = pl.u;
                poses[idx].v = pl.v;
                poses[idx].rot_deg = pl.rot_deg;
                poses[idx].side = pl.side;
                geoms[idx] = ctx.compute_geom(idx, poses[idx]);
            }
            continue;
        }
        let p = poses[idx];
        if p.placed {
            let rounded_pl = Placement::new(p.u, p.v, p.rot_deg, p.side);
            board.components[idx].placement = Some(rounded_pl);
            poses[idx].u = rounded_pl.u;
            poses[idx].v = rounded_pl.v;
            poses[idx].rot_deg = rounded_pl.rot_deg;
            geoms[idx] = ctx.compute_geom(idx, poses[idx]);
        }
    }

    let final_cost = round4(ctx.total_cost(&poses, &geoms)).min(round4(initial_cost));
    let hpwl_mm = compute_board_hpwl(board);
    let est = estimate_routing_capacity(board);
    let validation = validate_placement(board);

    Ok(AutoPlaceReport {
        seed: cfg.seed,
        movable_components: movable_count,
        initial_cost: round4(initial_cost),
        final_cost,
        hpwl_mm,
        ratsnest_crossings: est.ratsnest_crossings,
        deficit_cuts: est.deficit_cuts,
        validation,
    })
}
