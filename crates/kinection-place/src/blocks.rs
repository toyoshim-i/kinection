use crate::error::PlaceError;
use crate::validate::{component_net_pads_map, effective_world_courtyard, validate_placement};
use kinection_model::geom::{point_to_segment_distance, segment_to_segment_distance};
use kinection_model::{
    normalize_angle_deg, BoardState, Diagnostic, NetRole, Placement, PlacementConstraint, Point2D,
    Provenance, Rect2D, RelocatableBlock, WorldPad,
};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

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
        return Err(PlaceError::invalid_argument("Block ID must not be empty"));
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

    // Detach any old memberships & copper if redefining this block or moving members from another block.
    if board.blocks.remove(block_id).is_some() {
        for comp in &mut board.components {
            if comp.block_id.as_deref() == Some(block_id)
                && !member_set.contains(comp.path.as_str())
            {
                comp.block_id = None;
            }
        }
        revert_block_copper(board, block_id);
    }
    let mut emptied_blocks = Vec::new();
    for (other_id, other_block) in &mut board.blocks {
        other_block
            .members
            .retain(|m| !member_set.contains(m.as_str()));
        if other_block.members.is_empty() {
            emptied_blocks.push(other_id.clone());
        }
    }
    for empty_id in emptied_blocks {
        board.blocks.remove(&empty_id);
        revert_block_copper(board, &empty_id);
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
            capture_connected_internal_copper(board, block_id, &member_set, &member_nets, bbox);
        }
    }

    let all_locked = !members.is_empty()
        && members.iter().all(|m| {
            board
                .find_component(m)
                .is_some_and(|c| matches!(c.constraint, PlacementConstraint::Locked))
        });

    let block = RelocatableBlock {
        id: block_id.to_string(),
        anchor: resolved_anchor,
        rot_deg: 0.0,
        members,
        copper_tag: format!("block:{block_id}"),
        locked: all_locked,
    };
    board.blocks.insert(block_id.to_string(), block.clone());
    Ok(block)
}

fn revert_block_copper(board: &mut BoardState, block_id: &str) {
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
}

/// Capture only in-bbox connected copper islands that touch at least one member pad AND do not
/// exit the block envelope or touch non-member pads (preventing hijacking passing power/GND trunks).
fn capture_connected_internal_copper(
    board: &mut BoardState,
    block_id: &str,
    member_set: &BTreeSet<&str>,
    member_nets: &BTreeSet<String>,
    bbox: Rect2D,
) {
    const TOUCH_TOL_MM: f64 = 0.025;
    let all_pads = board.world_pads();
    let mut member_pads_by_net: BTreeMap<String, Vec<&WorldPad>> = BTreeMap::new();
    let mut external_pads_by_net: BTreeMap<String, Vec<&WorldPad>> = BTreeMap::new();
    for pad in &all_pads {
        let Some(net) = &pad.net else {
            continue;
        };
        if !member_nets.contains(net) {
            continue;
        }
        if member_set.contains(pad.component_path.as_str()) {
            member_pads_by_net.entry(net.clone()).or_default().push(pad);
        } else {
            external_pads_by_net
                .entry(net.clone())
                .or_default()
                .push(pad);
        }
    }

    let mut in_tracks_by_net: BTreeMap<String, Vec<usize>> = BTreeMap::new();
    let mut out_tracks_by_net: BTreeMap<String, Vec<usize>> = BTreeMap::new();
    for (ti, seg) in board.tracks.iter().enumerate() {
        if !member_nets.contains(&seg.net) {
            continue;
        }
        if bbox.contains(seg.start) && bbox.contains(seg.end) {
            in_tracks_by_net
                .entry(seg.net.clone())
                .or_default()
                .push(ti);
        } else {
            out_tracks_by_net
                .entry(seg.net.clone())
                .or_default()
                .push(ti);
        }
    }

    let mut in_vias_by_net: BTreeMap<String, Vec<usize>> = BTreeMap::new();
    let mut out_vias_by_net: BTreeMap<String, Vec<usize>> = BTreeMap::new();
    for (vi, via) in board.vias.iter().enumerate() {
        if !member_nets.contains(&via.net) {
            continue;
        }
        if bbox.contains(via.at) {
            in_vias_by_net.entry(via.net.clone()).or_default().push(vi);
        } else {
            out_vias_by_net.entry(via.net.clone()).or_default().push(vi);
        }
    }

    let mut capture_tracks: Vec<usize> = Vec::new();
    let mut capture_vias: Vec<usize> = Vec::new();

    for net in member_nets {
        let in_t = in_tracks_by_net.get(net).map(Vec::as_slice).unwrap_or(&[]);
        let in_v = in_vias_by_net.get(net).map(Vec::as_slice).unwrap_or(&[]);
        let n_nodes = in_t.len() + in_v.len();
        if n_nodes == 0 {
            continue;
        }
        let out_t = out_tracks_by_net.get(net).map(Vec::as_slice).unwrap_or(&[]);
        let out_v = out_vias_by_net.get(net).map(Vec::as_slice).unwrap_or(&[]);
        let mem_pads = member_pads_by_net
            .get(net)
            .map(Vec::as_slice)
            .unwrap_or(&[]);
        let ext_pads = external_pads_by_net
            .get(net)
            .map(Vec::as_slice)
            .unwrap_or(&[]);

        let mut parent: Vec<usize> = (0..n_nodes).collect();
        let find = |parent: &mut [usize], mut x: usize| -> usize {
            while parent[x] != x {
                parent[x] = parent[parent[x]];
                x = parent[x];
            }
            x
        };
        let unite = |parent: &mut [usize], a: usize, b: usize| {
            let ra = find(parent, a);
            let rb = find(parent, b);
            if ra != rb {
                parent[rb] = ra;
            }
        };

        // Connect in-bbox track-track pairs
        for (i, &ti_a) in in_t.iter().enumerate() {
            let sa = &board.tracks[ti_a];
            for (j, &ti_b) in in_t.iter().enumerate().skip(i + 1) {
                let sb = &board.tracks[ti_b];
                if sa.layer == sb.layer
                    && segment_to_segment_distance(sa.start, sa.end, sb.start, sb.end)
                        <= 0.5 * (sa.width_mm + sb.width_mm) + TOUCH_TOL_MM
                {
                    unite(&mut parent, i, j);
                }
            }
        }
        // Connect in-bbox track-via pairs
        for (i, &ti) in in_t.iter().enumerate() {
            let seg = &board.tracks[ti];
            for (j, &vi) in in_v.iter().enumerate() {
                let via = &board.vias[vi];
                if board.via_spans_layer(via, &seg.layer)
                    && point_to_segment_distance(via.at, seg.start, seg.end)
                        <= 0.5 * (seg.width_mm + via.diameter_mm) + TOUCH_TOL_MM
                {
                    unite(&mut parent, i, in_t.len() + j);
                }
            }
        }
        // Connect in-bbox via-via pairs
        for (i, &vi_a) in in_v.iter().enumerate() {
            let va = &board.vias[vi_a];
            for (j, &vi_b) in in_v.iter().enumerate().skip(i + 1) {
                let vb = &board.vias[vi_b];
                let shares_layer = board
                    .stackup
                    .copper_layers
                    .iter()
                    .any(|l| board.via_spans_layer(va, l) && board.via_spans_layer(vb, l));
                if shares_layer
                    && va.at.dist(vb.at) <= 0.5 * (va.diameter_mm + vb.diameter_mm) + TOUCH_TOL_MM
                {
                    unite(&mut parent, in_t.len() + i, in_t.len() + j);
                }
            }
        }

        let mut comp_touches_member: BTreeMap<usize, bool> = BTreeMap::new();
        let mut comp_exits_or_external: BTreeMap<usize, bool> = BTreeMap::new();

        for (i, &ti) in in_t.iter().enumerate() {
            let root = find(&mut parent, i);
            let seg = &board.tracks[ti];
            let seg_tol = seg.width_mm * 0.5 + TOUCH_TOL_MM;
            if mem_pads.iter().any(|p| {
                p.copper_layers.contains(&seg.layer)
                    && p.dist_to_segment(seg.start, seg.end) <= seg_tol
            }) {
                comp_touches_member.insert(root, true);
            }
            let hits_ext_pad = ext_pads.iter().any(|p| {
                p.copper_layers.contains(&seg.layer)
                    && p.dist_to_segment(seg.start, seg.end) <= seg_tol
            });
            let hits_out_track = out_t.iter().any(|&oti| {
                let oseg = &board.tracks[oti];
                oseg.layer == seg.layer
                    && segment_to_segment_distance(seg.start, seg.end, oseg.start, oseg.end)
                        <= 0.5 * (seg.width_mm + oseg.width_mm) + TOUCH_TOL_MM
            });
            let hits_out_via = out_v.iter().any(|&ovi| {
                let ovia = &board.vias[ovi];
                board.via_spans_layer(ovia, &seg.layer)
                    && point_to_segment_distance(ovia.at, seg.start, seg.end)
                        <= 0.5 * (seg.width_mm + ovia.diameter_mm) + TOUCH_TOL_MM
            });
            if hits_ext_pad || hits_out_track || hits_out_via {
                comp_exits_or_external.insert(root, true);
            }
        }

        for (j, &vi) in in_v.iter().enumerate() {
            let root = find(&mut parent, in_t.len() + j);
            let via = &board.vias[vi];
            let via_tol = via.diameter_mm * 0.5 + TOUCH_TOL_MM;
            if mem_pads.iter().any(|p| {
                p.copper_layers
                    .iter()
                    .any(|l| board.via_spans_layer(via, l))
                    && p.dist_to_point(via.at) <= via_tol
            }) {
                comp_touches_member.insert(root, true);
            }
            let hits_ext_pad = ext_pads.iter().any(|p| {
                p.copper_layers
                    .iter()
                    .any(|l| board.via_spans_layer(via, l))
                    && p.dist_to_point(via.at) <= via_tol
            });
            let hits_out_track = out_t.iter().any(|&oti| {
                let oseg = &board.tracks[oti];
                board.via_spans_layer(via, &oseg.layer)
                    && point_to_segment_distance(via.at, oseg.start, oseg.end)
                        <= 0.5 * (oseg.width_mm + via.diameter_mm) + TOUCH_TOL_MM
            });
            let hits_out_via = out_v.iter().any(|&ovi| {
                let ovia = &board.vias[ovi];
                let shares_layer = board
                    .stackup
                    .copper_layers
                    .iter()
                    .any(|l| board.via_spans_layer(via, l) && board.via_spans_layer(ovia, l));
                shares_layer
                    && via.at.dist(ovia.at)
                        <= 0.5 * (via.diameter_mm + ovia.diameter_mm) + TOUCH_TOL_MM
            });
            if hits_ext_pad || hits_out_track || hits_out_via {
                comp_exits_or_external.insert(root, true);
            }
        }

        for (i, &ti) in in_t.iter().enumerate() {
            let root = find(&mut parent, i);
            if comp_touches_member.get(&root).copied().unwrap_or(false)
                && !comp_exits_or_external.get(&root).copied().unwrap_or(false)
            {
                capture_tracks.push(ti);
            }
        }
        for (j, &vi) in in_v.iter().enumerate() {
            let root = find(&mut parent, in_t.len() + j);
            if comp_touches_member.get(&root).copied().unwrap_or(false)
                && !comp_exits_or_external.get(&root).copied().unwrap_or(false)
            {
                capture_vias.push(vi);
            }
        }
    }

    let prov = Provenance::Block {
        id: block_id.to_string(),
    };
    for ti in capture_tracks {
        board.tracks[ti].provenance = prov.clone();
        board.tracks[ti].locked = true;
    }
    for vi in capture_vias {
        board.vias[vi].provenance = prov.clone();
        board.vias[vi].locked = true;
    }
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
    let block = board.blocks.get(block_id).cloned().ok_or_else(|| {
        PlaceError::invalid_argument(format!("Relocatable block '{block_id}' was not found"))
    })?;

    if block.locked {
        return Err(PlaceError::anchor_locked(
            &format!("block:{block_id}"),
            Some(block.anchor),
        ));
    }
    for member_path in &block.members {
        if let Some(comp) = board.find_component(member_path) {
            if matches!(comp.constraint, PlacementConstraint::Locked) {
                return Err(PlaceError::anchor_locked(
                    &comp.path,
                    comp.placement.map(Placement::position),
                ));
            }
        }
    }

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
