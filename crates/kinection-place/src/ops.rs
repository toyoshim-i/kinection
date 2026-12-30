use crate::error::PlaceError;
use crate::validate::validate_placement;
use kinection_model::{
    normalize_angle_deg, BoardState, ComponentSide, Diagnostic, Placement, PlacementConstraint,
    Point2D, Provenance,
};

const SLIDE_TOLERANCE_MM: f64 = 0.02;

fn angle_diff_deg(a: f64, b: f64) -> f64 {
    let diff = (normalize_angle_deg(a) - normalize_angle_deg(b)).abs();
    diff.min(360.0 - diff)
}

/// Authoritatively set a component's placement and optional placement constraint, returning
/// any local placement validation diagnostics involving that component.
pub fn set_placement(
    board: &mut BoardState,
    target: &str,
    placement: Placement,
    constraint: Option<PlacementConstraint>,
) -> Result<Vec<Diagnostic>, PlaceError> {
    let (_, diags) =
        set_placements_batch(board, &[(target.to_string(), Some(placement), constraint)])?;
    Ok(diags)
}

/// Atomically apply a batch of placement and/or constraint updates, running placement validation
/// once after every component in the batch has moved (avoiding false transient overlaps when
/// swapping two components in one command).
pub fn set_placements_batch(
    board: &mut BoardState,
    items: &[(String, Option<Placement>, Option<PlacementConstraint>)],
) -> Result<(Vec<String>, Vec<Diagnostic>), PlaceError> {
    if items.is_empty() {
        return Err(PlaceError::invalid_argument(
            "set_placements_batch requires at least one target component",
        ));
    }

    let mut trial = board.clone();
    let mut affected = Vec::with_capacity(items.len());
    let mut constraint_updated = std::collections::BTreeSet::new();
    for (target, placement_opt, constraint_opt) in items {
        let comp = trial
            .find_component_mut(target)
            .ok_or_else(|| PlaceError::instance_not_found(target))?;
        if let Some(pl) = placement_opt {
            comp.placement = Some(Placement::new(pl.u, pl.v, pl.rot_deg, pl.side));
        }
        if let Some(c) = constraint_opt {
            comp.constraint = c.clone();
            constraint_updated.insert(comp.path.clone());
        }
        if !affected.contains(&comp.path) {
            affected.push(comp.path.clone());
        }
    }

    // Keep RelocatableBlock::locked synchronized when member constraints are batch-updated.
    if !constraint_updated.is_empty() {
        let lock_map: std::collections::BTreeMap<String, bool> = trial
            .components
            .iter()
            .map(|c| {
                (
                    c.path.clone(),
                    matches!(c.constraint, PlacementConstraint::Locked),
                )
            })
            .collect();
        for blk in trial.blocks.values_mut() {
            if blk.members.is_empty() || !blk.members.iter().any(|m| constraint_updated.contains(m))
            {
                continue;
            }
            if blk
                .members
                .iter()
                .all(|m| lock_map.get(m).copied().unwrap_or(false))
            {
                blk.locked = true;
            } else if blk.members.iter().any(|m| {
                constraint_updated.contains(m) && !lock_map.get(m).copied().unwrap_or(false)
            }) {
                blk.locked = false;
            }
        }
    }

    *board = trial;
    let validation = validate_placement(board);
    let diags = validation.diagnostics_for_instances(&affected);
    Ok((affected, diags))
}

/// Move, rotate, or flip a component while enforcing `Locked`, `SlideSegment`, and `RegionBox` constraints.
pub fn move_component(
    board: &mut BoardState,
    target: &str,
    new_pos: Point2D,
    new_rot_deg: Option<f64>,
    flip_side: bool,
    force_unlock: bool,
) -> Result<Vec<Diagnostic>, PlaceError> {
    let (comp_path, final_placement, detach_block) = {
        let comp = board
            .find_component(target)
            .ok_or_else(|| PlaceError::instance_not_found(target))?;
        let cur_pl = comp.placement;

        // Enforce RelocatableBlock lock and protect captured rigid internal copper from accidental
        // single-member tearing unless `force_unlock` is explicitly passed.
        let mut detach_block: Option<String> = None;
        if let Some(bid) = comp.block_id.as_deref() {
            if let Some(blk) = board.blocks.get(bid) {
                let has_captured_copper = board
                    .tracks
                    .iter()
                    .any(|t| matches!(&t.provenance, Provenance::Block { id } if id == bid))
                    || board
                        .vias
                        .iter()
                        .any(|v| matches!(&v.provenance, Provenance::Block { id } if id == bid));
                if (blk.locked || has_captured_copper) && !force_unlock {
                    return Err(PlaceError::anchor_locked(
                        &comp.path,
                        cur_pl.map(Placement::position),
                    ));
                }
                if has_captured_copper && force_unlock {
                    detach_block = Some(bid.to_string());
                }
            }
        }

        let side = if flip_side {
            cur_pl.map_or(ComponentSide::Back, |p| p.side.flipped())
        } else {
            cur_pl.map_or(ComponentSide::Front, |p| p.side)
        };
        let mut rot = new_rot_deg.unwrap_or_else(|| cur_pl.map_or(0.0, |p| p.rot_deg));
        let mut pos = new_pos;

        match &comp.constraint {
            PlacementConstraint::Free => {}
            PlacementConstraint::Locked => {
                if !force_unlock {
                    return Err(PlaceError::anchor_locked(
                        &comp.path,
                        cur_pl.map(Placement::position),
                    ));
                }
            }
            PlacementConstraint::SlideSegment {
                a,
                b,
                rot_deg: locked_rot,
            } => {
                let (proj, _) = pos.project_onto_segment(*a, *b);
                let dist = pos.dist(proj);
                if dist > SLIDE_TOLERANCE_MM {
                    return Err(PlaceError::edge_slide_violation(
                        &comp.path,
                        format!(
                            "Requested position ({:.4}, {:.4}) is {:.4} mm from SlideSegment [({:.4}, {:.4}) -> ({:.4}, {:.4})] (tolerance {:.2} mm)",
                            pos.u, pos.v, dist, a.u, a.v, b.u, b.v, SLIDE_TOLERANCE_MM
                        ),
                        Some(pos),
                    ));
                }
                pos = proj;
                if let Some(sr) = *locked_rot {
                    if let Some(req_r) = new_rot_deg {
                        if angle_diff_deg(req_r, sr) > 1e-3 {
                            return Err(PlaceError::edge_slide_violation(
                                &comp.path,
                                format!(
                                    "Requested rotation {:.2}° violates SlideSegment fixed rotation {:.2}° on '{}'",
                                    normalize_angle_deg(req_r),
                                    normalize_angle_deg(sr),
                                    comp.path
                                ),
                                Some(pos),
                            ));
                        }
                    }
                    rot = sr;
                }
            }
            PlacementConstraint::RegionBox { rect } => {
                let norm = rect.normalized();
                if !norm.contains(pos) {
                    return Err(PlaceError::edge_slide_violation(
                        &comp.path,
                        format!(
                            "Requested position ({:.4}, {:.4}) falls outside RegionBox [{:.4}, {:.4} .. {:.4}, {:.4}] on '{}'",
                            pos.u, pos.v, norm.u0, norm.v0, norm.u1, norm.v1, comp.path
                        ),
                        Some(pos),
                    ));
                }
            }
        }

        (
            comp.path.clone(),
            Placement::new(pos.u, pos.v, rot, side),
            detach_block,
        )
    };

    if let Some(comp) = board.find_component_mut(&comp_path) {
        comp.placement = Some(final_placement);
        if detach_block.is_some() {
            comp.block_id = None;
        }
    }
    if let Some(bid) = detach_block {
        let mut emptied = false;
        if let Some(blk) = board.blocks.get_mut(&bid) {
            blk.members.retain(|m| m != &comp_path);
            emptied = blk.members.is_empty();
        }
        if emptied {
            board.blocks.remove(&bid);
            for seg in &mut board.tracks {
                if matches!(&seg.provenance, Provenance::Block { id } if id == &bid) {
                    seg.provenance = Provenance::Manual;
                }
            }
            for via in &mut board.vias {
                if matches!(&via.provenance, Provenance::Block { id } if id == &bid) {
                    via.provenance = Provenance::Manual;
                }
            }
        }
    }

    let validation = validate_placement(board);
    Ok(validation.diagnostics_for_instances(&[comp_path]))
}

/// Shift and/or rotate an already-placed component by relative deltas `(du, dv, drot_deg)`.
pub fn nudge_component(
    board: &mut BoardState,
    target: &str,
    du: f64,
    dv: f64,
    drot_deg: f64,
    force_unlock: bool,
) -> Result<Vec<Diagnostic>, PlaceError> {
    let (comp_path, cur_pl, is_locked) = {
        let comp = board
            .find_component(target)
            .ok_or_else(|| PlaceError::instance_not_found(target))?;
        let block_locked = comp
            .block_id
            .as_deref()
            .and_then(|bid| board.blocks.get(bid))
            .is_some_and(|blk| blk.locked);
        (
            comp.path.clone(),
            comp.placement,
            matches!(comp.constraint, PlacementConstraint::Locked) || block_locked,
        )
    };

    if is_locked && !force_unlock {
        return Err(PlaceError::anchor_locked(
            &comp_path,
            cur_pl.map(Placement::position),
        ));
    }

    let pl = cur_pl.ok_or_else(|| {
        PlaceError::invalid_argument(format!(
            "Cannot nudge unplaced component '{comp_path}'; place it first with set_placement"
        ))
    })?;

    let new_pos = Point2D::new(pl.u + du, pl.v + dv);
    let new_rot = if drot_deg.abs() > 1e-9 {
        Some(normalize_angle_deg(pl.rot_deg + drot_deg))
    } else {
        None
    };

    move_component(board, &comp_path, new_pos, new_rot, false, force_unlock)
}

/// Place or align an ordered sequence of components along `start + i * step` with optional fixed rotation.
pub fn align_components(
    board: &mut BoardState,
    targets: &[String],
    start: Point2D,
    step: Point2D,
    rot_deg: Option<f64>,
) -> Result<Vec<Diagnostic>, PlaceError> {
    if targets.is_empty() {
        return Err(PlaceError::invalid_argument(
            "align_components requires at least one target component",
        ));
    }

    let mut resolved_paths: Vec<String> = Vec::new();
    for target in targets {
        let t = target.trim();
        if t.contains('*') {
            let matched = board.select_components(&[t.to_string()]);
            if matched.is_empty() {
                return Err(PlaceError::instance_not_found(t));
            }
            for p in matched {
                if !resolved_paths.contains(&p) {
                    resolved_paths.push(p);
                }
            }
        } else {
            let comp = board
                .find_component(t)
                .ok_or_else(|| PlaceError::instance_not_found(t))?;
            if !resolved_paths.contains(&comp.path) {
                resolved_paths.push(comp.path.clone());
            }
        }
    }

    // Execute atomically on a working copy so constraint errors never leave partial mutations.
    let mut trial = board.clone();
    for (idx, path) in resolved_paths.iter().enumerate() {
        let pos = Point2D::new(
            start.u + step.u * (idx as f64),
            start.v + step.v * (idx as f64),
        );
        move_component(&mut trial, path, pos, rot_deg, false, false)?;
    }

    *board = trial;
    let validation = validate_placement(board);
    Ok(validation.diagnostics_for_instances(&resolved_paths))
}

/// Lock or unlock all components (and/or blocks) matching `patterns`, returning affected paths.
pub fn set_lock(
    board: &mut BoardState,
    patterns: &[String],
    locked: bool,
) -> Result<Vec<String>, PlaceError> {
    if patterns.is_empty() {
        return Err(PlaceError::invalid_argument(
            "set_lock requires at least one component pattern",
        ));
    }
    let mut matched_blocks = Vec::new();
    for pat in patterns {
        let trimmed = pat.trim();
        let blk_key = trimmed.strip_prefix("block:").unwrap_or(trimmed);
        if let Some(blk) = board.blocks.get_mut(blk_key) {
            blk.locked = locked;
            matched_blocks.extend(blk.members.iter().cloned());
        }
    }
    let mut matched = board.select_components(patterns);
    for m in matched_blocks {
        if !matched.contains(&m) {
            matched.push(m);
        }
    }
    matched.sort();
    if matched.is_empty() {
        return Err(PlaceError::instance_not_found(&patterns.join(", ")));
    }

    for path in &matched {
        if let Some(comp) = board.find_component_mut(path) {
            if locked {
                comp.constraint = PlacementConstraint::Locked;
            } else if matches!(comp.constraint, PlacementConstraint::Locked) {
                comp.constraint = PlacementConstraint::Free;
            }
        }
    }

    // Sync block lock state when all members of a block are locked/unlocked together.
    let matched_set: std::collections::BTreeSet<&str> =
        matched.iter().map(String::as_str).collect();
    for blk in board.blocks.values_mut() {
        if !blk.members.is_empty() && blk.members.iter().all(|m| matched_set.contains(m.as_str())) {
            blk.locked = locked;
        }
    }

    Ok(matched)
}
