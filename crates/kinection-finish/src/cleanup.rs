use kinection_model::geom::{point_in_polygon, point_to_segment_distance};
use kinection_model::{BoardState, WorldPad};
use serde::{Deserialize, Serialize};
use std::collections::BTreeSet;

const ZERO_LENGTH_EPS_MM: f64 = 1e-4;
const TOUCH_TOL_MM: f64 = 0.05;

/// Summary of copper items pruned by [`cleanup_copper`].
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct CleanupReport {
    pub dangling_segments_removed: usize,
    pub zero_length_removed: usize,
    pub orphan_vias_removed: usize,
    /// Unlocked stitching vias that would be filled on fewer than two layers.
    #[serde(default)]
    pub dangling_stitch_vias_removed: usize,
}

/// Prunes unlocked zero-length track segments, iteratively removes unlocked degree-1
/// dangling track stubs until fixed point, and removes unlocked orphan vias.
pub fn cleanup_copper(board: &mut BoardState) -> CleanupReport {
    let mut report = CleanupReport::default();

    // 1. Remove unlocked zero-length (< 1e-4 mm) TrackSegments.
    let before_zero = board.tracks.len();
    board
        .tracks
        .retain(|seg| seg.locked || seg.length_mm() >= ZERO_LENGTH_EPS_MM);
    report.zero_length_removed = before_zero - board.tracks.len();

    // 2. Iteratively remove unlocked degree-1 dangling TrackSegments until fixed point.
    loop {
        let active_nets: BTreeSet<String> = board
            .tracks
            .iter()
            .filter(|s| !s.locked)
            .map(|s| s.net.clone())
            .collect();

        if active_nets.is_empty() {
            break;
        }

        let mut to_remove: BTreeSet<String> = BTreeSet::new();
        for net_name in &active_nets {
            if board.find_net(net_name).is_some() {
                let conn = board.net_connectivity(net_name);
                for id in conn.dangling_segment_ids {
                    to_remove.insert(id);
                }
            }
        }

        if to_remove.is_empty() {
            break;
        }

        let before = board.tracks.len();
        board
            .tracks
            .retain(|seg| seg.locked || !to_remove.contains(&seg.id));
        let removed_now = before - board.tracks.len();
        if removed_now == 0 {
            break;
        }
        report.dangling_segments_removed += removed_now;
    }

    // 3. Remove unlocked orphan Vias touching zero pads, zero remaining tracks, and zero copper zones.
    let world_pads = board.world_pads();
    let mut orphan_ids: BTreeSet<String> = BTreeSet::new();
    for via in &board.vias {
        if via.locked {
            continue;
        }
        if !via_touches_same_net_copper(board, via, &world_pads) {
            orphan_ids.insert(via.id.clone());
        }
    }

    if !orphan_ids.is_empty() {
        let before_vias = board.vias.len();
        board
            .vias
            .retain(|v| v.locked || !orphan_ids.contains(&v.id));
        report.orphan_vias_removed = before_vias - board.vias.len();
    }

    report.dangling_stitch_vias_removed = crate::pour::prune_unanchored_stitch_vias(board);
    report
}

fn via_touches_same_net_copper(
    board: &BoardState,
    via: &kinection_model::Via,
    world_pads: &[WorldPad],
) -> bool {
    let via_r = via.diameter_mm * 0.5;

    // Check pads of the same net.
    for pad in world_pads {
        if pad.net.as_deref() != Some(via.net.as_str()) {
            continue;
        }
        let shares_layer = pad
            .copper_layers
            .iter()
            .any(|l| board.via_spans_layer(via, l));
        if !shares_layer {
            continue;
        }
        let touches_shape = pad
            .copper_layers
            .iter()
            .any(|l| pad.touches_point_on_layer(via.at, l, via_r + TOUCH_TOL_MM));
        let touches_radius =
            pad.center.dist(via.at) <= pad.size_w.max(pad.size_h) * 0.5 + via_r + TOUCH_TOL_MM;
        if touches_shape || touches_radius {
            return true;
        }
    }

    // Check remaining track segments of the same net.
    for seg in &board.tracks {
        if seg.net != via.net || !board.via_spans_layer(via, &seg.layer) {
            continue;
        }
        let tol = via_r + seg.width_mm * 0.5 + TOUCH_TOL_MM;
        if point_to_segment_distance(via.at, seg.start, seg.end) <= tol {
            return true;
        }
    }

    // Check copper zones of the same net.
    for zone in &board.zones {
        if zone.net != via.net || !board.via_spans_layer(via, &zone.layer) {
            continue;
        }
        if point_in_polygon(via.at, &zone.polygon) {
            return true;
        }
    }

    false
}
