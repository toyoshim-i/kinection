use crate::error::PlaceError;
use crate::validate::{
    component_net_pads_map, effective_world_courtyard, validate_placement,
};
use kinection_model::{
    BoardState, Diagnostic, NetRole, Placement, Point2D, Provenance, Rect2D, RelocatableBlock,
    normalize_angle_deg,
};
use serde::{Deserialize, Serialize};
use std::collections::BTreeSet;

const INTERNAL_COPPER_CAPTURE_MARGIN_MM: f64 = 1.0;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BlockMoveReport {
    pub block_id: String,
    pub anchor: Point2D,
    pub rot_deg: f64,
    pub moved_members: Vec<String>,
    pub transformed_tracks: usize,
    pub transformed_vias: usize,
    pub boundary_nets: Vec<String>,
    pub diagnostics: Vec<Diagnostic>,
}

/// Define or redefine a relocatable physical block over `member_patterns`, optionally capturing
/// internal copper tracks and vias belonging to member nets inside the block's expanded envelope.
pub fn define_block(
    board: &mut BoardState,
    block_id: &str,
    member_patterns: &[String],
    anchor: Option<Point2D>,
    capture_internal_copper: bool,
) -> Result<RelocatableBlock, PlaceError> {
    let block_id = block_id.trim();
    if block_id.is_empty() {
        return Err(PlaceError::invalid_argument(
            "Block ID must not be empty",
        ));
    }
    if member_patterns.is_empty() {
        return Err(PlaceError::invalid_argument(
            "define_block requires at least one member pattern",
        ));
    }

    let mut members = board.select_components(member_patterns);
    if members.is_empty() {
        return Err(PlaceError::instance_not_found(&member_patterns.join(", ")));
    }
    members.sort();
    members.dedup();
    let member_set: BTreeSet<&str> = members.iter().map(String::as_str).collect();

    // Detach any old memberships if redefining this block or moving members from another block.
    if board.blocks.remove(block_id).is_some() {
        for comp in &mut board.components {
            if comp.block_id.as_deref() == Some(block_id) && !member_set.contains(comp.path.as_str())
            {
                comp.block_id = None;
            }
        }
    }
    for other_block in board.blocks.values_mut() {
        other_block
            .members
            .retain(|m| !member_set.contains(m.as_str()));
    }

    // Compute default anchor as centroid of placed members (or (0, 0) if none placed).
    let resolved_anchor = match anchor {
        Some(pt) => pt.round4(),
        None => {
            let mut sum_u = 0.0;
            let mut sum_v = 0.0;
            let mut count = 0usize;
            for path in &members {
                if let Some(comp) = board.find_component(path) {
                    if let Some(pl) = comp.placement {
                        sum_u += pl.u;
                        sum_v += pl.v;
                        count += 1;
                    }
                }
            }
            if count > 0 {
                Point2D::new(sum_u / (count as f64), sum_v / (count as f64)).round4()
            } else {
                Point2D::new(0.0, 0.0)
            }
        }
    };

    // Compute expanded bounding box and member-connected nets before mutating tracks/vias.
    let mut envelope: Option<Rect2D> = None;
    let mut member_nets: BTreeSet<String> = BTreeSet::new();
    for path in &members {
        if let Some(comp) = board.find_component(path) {
            for net_name in component_net_pads_map(board, comp).into_keys() {
                member_nets.insert(net_name);
            }
            if let Some(poly) = effective_world_courtyard(board, comp) {
                if let Some(r) = Rect2D::from_points(&poly) {
                    envelope = Some(envelope.map_or(r, |acc| acc.union(r)));
                }
            }
            for pad in board.component_world_pads(comp) {
                let pb = pad.bbox();
                envelope = Some(envelope.map_or(pb, |acc| acc.union(pb)));
                if let Some(net) = pad.net {
                    member_nets.insert(net);
                }
            }
        }
    }

    for path in &members {
        if let Some(comp) = board.find_component_mut(path) {
            comp.block_id = Some(block_id.to_string());
        }
    }

    if capture_internal_copper {
        if let Some(bbox) = envelope.map(|r| r.expand(INTERNAL_COPPER_CAPTURE_MARGIN_MM)) {
            let prov = Provenance::Block {
                id: block_id.to_string(),
            };
            for seg in &mut board.tracks {
                if member_nets.contains(&seg.net)
                    && bbox.contains(seg.start)
                    && bbox.contains(seg.end)
                {
                    seg.provenance = prov.clone();
                    seg.locked = true;
                }
            }
            for via in &mut board.vias {
                if member_nets.contains(&via.net) && bbox.contains(via.at) {
                    via.provenance = prov.clone();
                    via.locked = true;
                }
            }
        }
    }

    let block = RelocatableBlock {
        id: block_id.to_string(),
        anchor: resolved_anchor,
        rot_deg: 0.0,
        members,
        copper_tag: format!("block:{block_id}"),
    };
    board.blocks.insert(block_id.to_string(), block.clone());
    Ok(block)
}

fn transform_rigid_point(
    pt: Point2D,
    old_anchor: Point2D,
    new_anchor: Point2D,
    delta_rot_deg: f64,
) -> Point2D {
    let rotated = pt.rotate_around(old_anchor, delta_rot_deg);
    Point2D::new(
        rotated.u + (new_anchor.u - old_anchor.u),
        rotated.v + (new_anchor.v - old_anchor.v),
    )
    .round4()
}

/// Compute all non-Pour nets connecting at least one pad inside `member_set` and at least one pad outside.
pub(crate) fn compute_boundary_nets(
    board: &BoardState,
    member_set: &BTreeSet<String>,
) -> Vec<String> {
    // Build net -> (has_inside, has_outside) across both `board.nets` and `comp.pads`.
    let mut boundary = BTreeSet::new();

    for net in &board.nets {
        if net.role == NetRole::Pour {
            continue;
        }
        let mut has_inside = false;
        let mut has_outside = false;

        for pref in &net.pads {
            let comp_path = if !pref.component_path.is_empty() {
                Some(pref.component_path.as_str())
            } else {
                board
                    .find_component(&pref.component_ref)
                    .map(|c| c.path.as_str())
            };
            if let Some(cp) = comp_path {
                if member_set.contains(cp) {
                    has_inside = true;
                } else {
                    has_outside = true;
                }
            }
        }

        for comp in &board.components {
            let in_block = member_set.contains(&comp.path);
            if (in_block && has_inside) || (!in_block && has_outside) {
                continue;
            }
            if comp
                .pads
                .iter()
                .any(|p| p.net.as_deref() == Some(net.name.as_str()))
            {
                if in_block {
                    has_inside = true;
                } else {
                    has_outside = true;
                }
            }
        }

        if has_inside && has_outside {
            boundary.insert(net.name.clone());
        }
    }

    boundary.into_iter().collect()
}

/// Rigidly rotate a block around its current anchor by `delta_rot_deg` and translate its anchor
/// to `new_anchor`, moving all placed member components and block-tagged copper together.
pub fn move_block(
    board: &mut BoardState,
    block_id: &str,
    new_anchor: Point2D,
    delta_rot_deg: f64,
) -> Result<BlockMoveReport, PlaceError> {
    let block = board
        .blocks
        .get(block_id)
        .cloned()
        .ok_or_else(|| {
            PlaceError::invalid_argument(format!("Relocatable block '{block_id}' was not found"))
        })?;

    let old_anchor = block.anchor;
    let target_anchor = new_anchor.round4();
    let new_block_rot = normalize_angle_deg(block.rot_deg + delta_rot_deg);
    let member_set: BTreeSet<String> = block.members.iter().cloned().collect();

    let mut moved_members = Vec::new();
    for comp in &mut board.components {
        if !member_set.contains(&comp.path) {
            continue;
        }
        if let Some(pl) = comp.placement {
            let next_pos =
                transform_rigid_point(pl.position(), old_anchor, target_anchor, delta_rot_deg);
            let next_rot = normalize_angle_deg(pl.rot_deg + delta_rot_deg);
            comp.placement = Some(Placement::new(next_pos.u, next_pos.v, next_rot, pl.side));
            moved_members.push(comp.path.clone());
        }
    }
    moved_members.sort();

    let mut transformed_tracks = 0usize;
    for seg in &mut board.tracks {
        if matches!(&seg.provenance, Provenance::Block { id } if id == block_id) {
            seg.start = transform_rigid_point(seg.start, old_anchor, target_anchor, delta_rot_deg);
            seg.end = transform_rigid_point(seg.end, old_anchor, target_anchor, delta_rot_deg);
            transformed_tracks += 1;
        }
    }

    let mut transformed_vias = 0usize;
    for via in &mut board.vias {
        if matches!(&via.provenance, Provenance::Block { id } if id == block_id) {
            via.at = transform_rigid_point(via.at, old_anchor, target_anchor, delta_rot_deg);
            transformed_vias += 1;
        }
    }

    if let Some(b) = board.blocks.get_mut(block_id) {
        b.anchor = target_anchor;
        b.rot_deg = new_block_rot;
    }

    let boundary_nets = compute_boundary_nets(board, &member_set);
    let validation = validate_placement(board);
    let diagnostics = validation.diagnostics_for_instances(&block.members);

    Ok(BlockMoveReport {
        block_id: block_id.to_string(),
        anchor: target_anchor,
        rot_deg: new_block_rot,
        moved_members,
        transformed_tracks,
        transformed_vias,
        boundary_nets,
        diagnostics,
    })
}

/// Remove a relocatable block definition, detaching member components and converting its
/// block-tagged copper back to `Provenance::Manual`.
pub fn dissolve_block(board: &mut BoardState, block_id: &str) -> Result<(), PlaceError> {
    if board.blocks.remove(block_id).is_none() {
        return Err(PlaceError::invalid_argument(format!(
            "Relocatable block '{block_id}' was not found"
        )));
    }
    for comp in &mut board.components {
        if comp.block_id.as_deref() == Some(block_id) {
            comp.block_id = None;
        }
    }
    for seg in &mut board.tracks {
        if matches!(&seg.provenance, Provenance::Block { id } if id == block_id) {
            seg.provenance = Provenance::Manual;
        }
    }
    for via in &mut board.vias {
        if matches!(&via.provenance, Provenance::Block { id } if id == block_id) {
            via.provenance = Provenance::Manual;
        }
    }
    Ok(())
}
