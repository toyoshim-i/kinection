use super::grid::{GridSpec, ObstacleBucket};
use super::{RouteJob, RoutedSolution};
use crate::geom_util::{
    coalesce_collinear_octilinear, dist_point_to_pad, is_track_segment_clean,
    octilinearize_polyline, CachedOutline,
};
use kinection_model::geom::point_to_segment_distance;
use kinection_model::{
    deterministic_uuid, round4, BoardState, Point2D, Provenance, Rect2D, TrackSegment, Via,
    WorldPad,
};
use std::collections::{BTreeSet, HashMap};

#[derive(Debug, Clone)]
pub(super) struct TerminalSeed {
    pub(super) layer: usize,
    pub(super) ix: usize,
    pub(super) iy: usize,
    pub(super) exact_anchor: Point2D,
    pub(super) escape_via_pt: Option<(Point2D, f64)>,
}

#[derive(Debug, Clone)]
pub(super) struct TerminalCluster {
    pub(super) seeds: Vec<TerminalSeed>,
    pub(super) bbox: Rect2D,
    /// True for a preserved locked/manual copper component not yet touching any pad.
    pub(super) is_trunk_only: bool,
}

#[allow(clippy::too_many_arguments)]
pub(super) fn build_terminal_clusters(
    board: &BoardState,
    grid: &GridSpec,
    outline: &CachedOutline,
    all_pads: &[WorldPad],
    net_clr_map: &HashMap<String, f64>,
    bucket: &ObstacleBucket,
    net_name: &str,
    net_id: i32,
    clearance_mm: f64,
    neck_width_mm: f64,
    track_width_mm: f64,
    pad_clusters: &[Vec<WorldPad>],
) -> Vec<TerminalCluster> {
    let plane = grid.gw * grid.gh;
    let allowed = |li: usize, ix: usize, iy: usize| -> bool {
        let v = bucket.track_owner[li * plane + iy * grid.gw + ix];
        v == 0 || v == net_id
    };

    let net_segs: Vec<&TrackSegment> = board.tracks.iter().filter(|s| s.net == net_name).collect();
    let net_vias: Vec<&Via> = board.vias.iter().filter(|v| v.net == net_name).collect();
    let touch_tol = 0.05;
    let mut attached_segs = vec![false; net_segs.len()];
    let mut attached_vias = vec![false; net_vias.len()];

    let seed_point = |li: usize,
                      ep: Point2D,
                      seen: &mut BTreeSet<(usize, usize, usize)>,
                      seeds: &mut Vec<TerminalSeed>| {
        let ep_r = ep.round4();
        let (gx, gy) = grid.to_grid(ep_r);
        for dy in -1..=1 {
            for dx in -1..=1 {
                let nx = gx + dx;
                let ny = gy + dy;
                if nx >= 0
                    && (nx as usize) < grid.gw
                    && ny >= 0
                    && (ny as usize) < grid.gh
                    && allowed(li, nx as usize, ny as usize)
                    && grid.grid_to_point(nx as usize, ny as usize).dist(ep_r) <= grid.res * 0.9
                    && seen.insert((li, nx as usize, ny as usize))
                {
                    seeds.push(TerminalSeed {
                        layer: li,
                        ix: nx as usize,
                        iy: ny as usize,
                        exact_anchor: ep_r,
                        escape_via_pt: None,
                    });
                }
            }
        }
    };

    let seed_copper_component = |start_segs: Vec<usize>,
                                 start_vias: Vec<usize>,
                                 attached_segs: &mut [bool],
                                 attached_vias: &mut [bool],
                                 seen: &mut BTreeSet<(usize, usize, usize)>,
                                 seeds: &mut Vec<TerminalSeed>,
                                 pts_for_bbox: &mut Vec<Point2D>| {
        let mut queue_segs = start_segs;
        let mut queue_vias = start_vias;
        while !queue_segs.is_empty() || !queue_vias.is_empty() {
            while let Some(si) = queue_segs.pop() {
                let seg = net_segs[si];
                pts_for_bbox.push(seg.start);
                pts_for_bbox.push(seg.end);
                if let Some(li) = grid.layers.iter().position(|l| l == &seg.layer) {
                    let len = seg.length_mm();
                    let steps = ((len / grid.res.max(0.05)).ceil() as usize).max(1);
                    for k in 0..=steps {
                        let pt = seg.start.lerp(seg.end, (k as f64) / (steps as f64));
                        seed_point(li, pt, seen, seeds);
                    }
                }
                for (sj, other) in net_segs.iter().enumerate() {
                    if attached_segs[sj] || other.layer != seg.layer {
                        continue;
                    }
                    let tol = (seg.width_mm + other.width_mm) * 0.5 + touch_tol;
                    if point_to_segment_distance(seg.start, other.start, other.end) <= tol
                        || point_to_segment_distance(seg.end, other.start, other.end) <= tol
                        || point_to_segment_distance(other.start, seg.start, seg.end) <= tol
                        || point_to_segment_distance(other.end, seg.start, seg.end) <= tol
                    {
                        attached_segs[sj] = true;
                        queue_segs.push(sj);
                    }
                }
                for (vi, via) in net_vias.iter().enumerate() {
                    if attached_vias[vi] || !board.via_spans_layer(via, &seg.layer) {
                        continue;
                    }
                    let tol = via.diameter_mm * 0.5 + seg.width_mm * 0.5 + touch_tol;
                    if point_to_segment_distance(via.at, seg.start, seg.end) <= tol {
                        attached_vias[vi] = true;
                        queue_vias.push(vi);
                    }
                }
            }
            while let Some(vi) = queue_vias.pop() {
                let via = net_vias[vi];
                pts_for_bbox.push(via.at);
                for (li, lname) in grid.layers.iter().enumerate() {
                    if board.via_spans_layer(via, lname) {
                        seed_point(li, via.at, seen, seeds);
                    }
                }
                for (si, seg) in net_segs.iter().enumerate() {
                    if attached_segs[si] || !board.via_spans_layer(via, &seg.layer) {
                        continue;
                    }
                    let tol = via.diameter_mm * 0.5 + seg.width_mm * 0.5 + touch_tol;
                    if point_to_segment_distance(via.at, seg.start, seg.end) <= tol {
                        attached_segs[si] = true;
                        queue_segs.push(si);
                    }
                }
                for (vj, other) in net_vias.iter().enumerate() {
                    if !attached_vias[vj]
                        && via.at.dist(other.at)
                            <= (via.diameter_mm + other.diameter_mm) * 0.5 + touch_tol
                    {
                        attached_vias[vj] = true;
                        queue_vias.push(vj);
                    }
                }
            }
        }
    };

    let mut out = Vec::with_capacity(pad_clusters.len());

    for cluster_pads in pad_clusters {
        let mut seeds: Vec<TerminalSeed> = Vec::new();
        let mut seen: BTreeSet<(usize, usize, usize)> = BTreeSet::new();
        let mut pts_for_bbox = Vec::new();
        let mut init_segs = Vec::new();
        let mut init_vias = Vec::new();

        for pad in cluster_pads {
            pts_for_bbox.push(pad.center);
            let layer_indices: Vec<usize> = pad
                .copper_layers
                .iter()
                .filter_map(|l| grid.layers.iter().position(|gl| gl == l))
                .collect();

            let min_pad_dim = pad.size_w.min(pad.size_h);
            let is_fine_pitch_pad = min_pad_dim <= 0.34;

            let pb = pad.bbox().expand(grid.res);
            let (x0, y0, x1, y1) = grid.window_for_bbox(pb, 0.0);
            // Wide nets (e.g. 1.0 mm Power5V) must not enter a pad at full width when that stub
            // would violate clearance to neighbouring other-net pads (SOT-23 0.95 mm pitch);
            // such pads fall back to necked-down pad-axis escape seeds instead.
            let check_entry_width = track_width_mm > neck_width_mm + 1e-4;
            let wide_entry_clean = |li: usize, gp: Point2D| -> bool {
                !check_entry_width
                    || is_track_segment_clean(
                        board,
                        outline,
                        all_pads,
                        net_clr_map,
                        net_name,
                        clearance_mm,
                        &grid.layers[li],
                        pad.center.round4(),
                        gp,
                        track_width_mm,
                    )
            };
            for &li in &layer_indices {
                let mut best_for_pad: Option<(f64, usize, usize)> = None;
                let mut pad_direct_count = 0usize;
                let mut needs_neckdown = false;
                for iy in y0..y1 {
                    for ix in x0..x1 {
                        if !allowed(li, ix, iy) {
                            continue;
                        }
                        let gp = grid.grid_to_point(ix, iy);
                        // For narrow fine-pitch pads (e.g. 0.40 mm QFN-80 with 0.22 mm width), only
                        // accept direct in-pad grid cells that lie within 0.025 mm of the pad's narrow
                        // centerline; off-grid pads instead use exact continuous axis escape seeds below!
                        if is_fine_pitch_pad && lateral_offset_from_pad_axis(gp, pad) > 0.025 {
                            continue;
                        }
                        let d_pad = dist_point_to_pad(gp, pad);
                        if d_pad <= grid.res * 0.85 {
                            if !wide_entry_clean(li, gp.round4()) {
                                needs_neckdown = true;
                                continue;
                            }
                            if d_pad <= 1e-4 && seen.insert((li, ix, iy)) {
                                seeds.push(TerminalSeed {
                                    layer: li,
                                    ix,
                                    iy,
                                    exact_anchor: pad.center,
                                    escape_via_pt: None,
                                });
                                pad_direct_count += 1;
                            }
                            let dc = gp.dist(pad.center);
                            if best_for_pad.is_none_or(|b| dc < b.0) {
                                best_for_pad = Some((dc, ix, iy));
                            }
                        }
                    }
                }
                if let Some((_, bix, biy)) = best_for_pad {
                    if seen.insert((li, bix, biy)) {
                        seeds.push(TerminalSeed {
                            layer: li,
                            ix: bix,
                            iy: biy,
                            exact_anchor: pad.center,
                            escape_via_pt: None,
                        });
                        pad_direct_count += 1;
                    }
                }

                // If direct grid seeds inside the pad are absent or fine-pitch/wide-trace neckdown
                // is needed, generate exact continuous pad-axis escape seeds out to clean grid cells!
                if pad_direct_count == 0 || is_fine_pitch_pad || needs_neckdown {
                    add_pad_axis_escape_seeds(
                        board,
                        grid,
                        outline,
                        all_pads,
                        net_clr_map,
                        bucket,
                        net_name,
                        net_id,
                        clearance_mm,
                        neck_width_mm,
                        track_width_mm,
                        pad,
                        li,
                        &mut seen,
                        &mut seeds,
                    );
                }
            }

            for (si, seg) in net_segs.iter().enumerate() {
                if !attached_segs[si]
                    && (pad.touches_point_on_layer(
                        seg.start,
                        &seg.layer,
                        seg.width_mm * 0.5 + touch_tol,
                    ) || pad.touches_point_on_layer(
                        seg.end,
                        &seg.layer,
                        seg.width_mm * 0.5 + touch_tol,
                    ) || (pad.copper_layers.contains(&seg.layer)
                        && point_to_segment_distance(pad.center, seg.start, seg.end)
                            <= pad.size_w.min(pad.size_h) * 0.5 + seg.width_mm * 0.5 + touch_tol))
                {
                    attached_segs[si] = true;
                    init_segs.push(si);
                }
            }
            for (vi, via) in net_vias.iter().enumerate() {
                if !attached_vias[vi]
                    && (pad.copper_layers.contains(&via.layers.0)
                        || pad.copper_layers.contains(&via.layers.1))
                    && pad.center.dist(via.at)
                        <= pad.size_w.max(pad.size_h) * 0.5 + via.diameter_mm * 0.5 + touch_tol
                {
                    attached_vias[vi] = true;
                    init_vias.push(vi);
                }
            }
        }

        // Seed every track/via connected to this pad cluster so autorouting can tap directly
        // into existing locked trunks, rings, and stub tips instead of re-routing from pads.
        seed_copper_component(
            init_segs,
            init_vias,
            &mut attached_segs,
            &mut attached_vias,
            &mut seen,
            &mut seeds,
            &mut pts_for_bbox,
        );

        let bbox =
            Rect2D::from_points(&pts_for_bbox).unwrap_or_else(|| Rect2D::new(0.0, 0.0, 1.0, 1.0));
        out.push(TerminalCluster {
            seeds,
            bbox,
            is_trunk_only: false,
        });
    }

    // Also expose any disconnected preserved (locked/manual) trunk components as Steiner
    // attachment targets so pads can tap straight into a pre-laid highway or bus spine.
    for si in 0..net_segs.len() {
        if attached_segs[si] {
            continue;
        }
        attached_segs[si] = true;
        let mut seeds = Vec::new();
        let mut seen = BTreeSet::new();
        let mut pts_for_bbox = Vec::new();
        seed_copper_component(
            vec![si],
            Vec::new(),
            &mut attached_segs,
            &mut attached_vias,
            &mut seen,
            &mut seeds,
            &mut pts_for_bbox,
        );
        if !seeds.is_empty() {
            if let Some(bbox) = Rect2D::from_points(&pts_for_bbox) {
                out.push(TerminalCluster {
                    seeds,
                    bbox,
                    is_trunk_only: true,
                });
            }
        }
    }
    for vi in 0..net_vias.len() {
        if attached_vias[vi] {
            continue;
        }
        attached_vias[vi] = true;
        let mut seeds = Vec::new();
        let mut seen = BTreeSet::new();
        let mut pts_for_bbox = Vec::new();
        seed_copper_component(
            Vec::new(),
            vec![vi],
            &mut attached_segs,
            &mut attached_vias,
            &mut seen,
            &mut seeds,
            &mut pts_for_bbox,
        );
        if !seeds.is_empty() {
            if let Some(bbox) = Rect2D::from_points(&pts_for_bbox) {
                out.push(TerminalCluster {
                    seeds,
                    bbox,
                    is_trunk_only: true,
                });
            }
        }
    }
    out
}

/// Lateral distance from `pt` to the major axis of `pad`.
pub(super) fn lateral_offset_from_pad_axis(pt: Point2D, pad: &WorldPad) -> f64 {
    let loc = if pad.angle_deg.abs() <= 1e-6 {
        pt
    } else {
        pt.rotate_around(pad.center, -pad.angle_deg)
    };
    if pad.size_w >= pad.size_h {
        (loc.v - pad.center.v).abs()
    } else {
        (loc.u - pad.center.u).abs()
    }
}

#[allow(clippy::too_many_arguments)]
pub(super) fn add_pad_axis_escape_seeds(
    board: &BoardState,
    grid: &GridSpec,
    outline: &CachedOutline,
    all_pads: &[WorldPad],
    net_clr_map: &HashMap<String, f64>,
    bucket: &ObstacleBucket,
    net_name: &str,
    net_id: i32,
    clearance_mm: f64,
    neck_width_mm: f64,
    track_width_mm: f64,
    pad: &WorldPad,
    li: usize,
    seen: &mut BTreeSet<(usize, usize, usize)>,
    seeds: &mut Vec<TerminalSeed>,
) {
    let plane = grid.gw * grid.gh;
    let allowed = |ix: usize, iy: usize| -> bool {
        let v = bucket.track_owner[li * plane + iy * grid.gw + ix];
        v == 0 || v == net_id
    };
    let layer_name = &grid.layers[li];

    // Candidate neck widths: nominal neck_width_mm first, then board.rules.min_track_width_mm
    let min_rule_w = board.rules.min_track_width_mm;
    let mut try_widths: Vec<f64> = Vec::new();
    // Wide nets first try the widest pad-entry stub that still clears neighbouring pads
    // (bounded by the pad's narrow dimension), stepping down to the signal neck width.
    let widest_entry = track_width_mm.min(pad.size_w.min(pad.size_h));
    if widest_entry > neck_width_mm + 0.05 {
        try_widths.push(round4(widest_entry));
        let mid = round4(0.5 * (widest_entry + neck_width_mm));
        if mid > neck_width_mm + 0.05 {
            try_widths.push(mid);
        }
    }
    try_widths.push(neck_width_mm.max(min_rule_w));
    if min_rule_w + 1e-4 < neck_width_mm.max(min_rule_w) {
        try_widths.push(min_rule_w);
    }

    // Build major-axis directions (and minor-axis fallback for square/round pads)
    let rad = pad.angle_deg.to_radians();
    let (s, c) = rad.sin_cos();
    let (maj_dir, half_len) = if pad.size_w >= pad.size_h {
        ((c, s), pad.size_w * 0.5)
    } else {
        ((-s, c), pad.size_h * 0.5)
    };
    let mut dirs = vec![maj_dir, (-maj_dir.0, -maj_dir.1)];
    if (pad.size_w - pad.size_h).abs() <= 0.15 {
        let min_dir = (-maj_dir.1, maj_dir.0);
        dirs.push(min_dir);
        dirs.push((-min_dir.0, -min_dir.1));
    }

    for &w_esc in &try_widths {
        let mut added_for_width = 0usize;
        for &(du, dv) in &dirs {
            let mut added_for_dir = 0usize;
            for step in 0..8 {
                let dist = half_len + 0.25 + (step as f64) * 0.18;
                let probe_pt = Point2D::new(pad.center.u + du * dist, pad.center.v + dv * dist);
                let (gx, gy) = grid.to_grid(probe_pt);

                for oy in -1..=1 {
                    for ox in -1..=1 {
                        let nx = gx + ox;
                        let ny = gy + oy;
                        if nx < 0 || (nx as usize) >= grid.gw || ny < 0 || (ny as usize) >= grid.gh
                        {
                            continue;
                        }
                        let ux = nx as usize;
                        let uy = ny as usize;
                        if !allowed(ux, uy) || seen.contains(&(li, ux, uy)) {
                            continue;
                        }
                        let gp = grid.grid_to_point(ux, uy).round4();

                        // Construct exact octilinear knee `esc_pt` along the pad's continuous axis
                        // so `pad.center -> esc_pt` exits straight between neighbor pads and
                        // `esc_pt -> gp` makes a clean 45-degree step onto the grid outside the pads!
                        let esc_pt = if du.abs() > 0.99 && dv.abs() < 1e-3 {
                            let lat = (gp.v - pad.center.v).abs();
                            let eu = gp.u - du.signum() * lat;
                            if (eu - pad.center.u) * du.signum() < half_len + 0.08 {
                                continue;
                            }
                            Point2D::new(round4(eu), round4(pad.center.v))
                        } else if dv.abs() > 0.99 && du.abs() < 1e-3 {
                            let lat = (gp.u - pad.center.u).abs();
                            let ev = gp.v - dv.signum() * lat;
                            if (ev - pad.center.v) * dv.signum() < half_len + 0.08 {
                                continue;
                            }
                            Point2D::new(round4(pad.center.u), round4(ev))
                        } else {
                            probe_pt.round4()
                        };

                        let seg1 = octilinearize_polyline(&[pad.center.round4(), esc_pt]);
                        let seg2 = octilinearize_polyline(&[esc_pt, gp]);
                        let clean = seg1.windows(2).chain(seg2.windows(2)).all(|seg_w| {
                            seg_w[0].dist(seg_w[1]) <= 1e-5
                                || is_track_segment_clean(
                                    board,
                                    outline,
                                    all_pads,
                                    net_clr_map,
                                    net_name,
                                    clearance_mm,
                                    layer_name,
                                    seg_w[0],
                                    seg_w[1],
                                    w_esc,
                                )
                        });

                        if clean && seen.insert((li, ux, uy)) {
                            seeds.push(TerminalSeed {
                                layer: li,
                                ix: ux,
                                iy: uy,
                                exact_anchor: pad.center.round4(),
                                escape_via_pt: Some((esc_pt, w_esc)),
                            });
                            added_for_dir += 1;
                            added_for_width += 1;
                            if added_for_dir >= 2 {
                                break;
                            }
                        }
                    }
                    if added_for_dir >= 2 {
                        break;
                    }
                }
                if added_for_dir >= 2 {
                    break;
                }
            }
        }
        if added_for_width > 0 {
            break;
        }
    }
}

pub(super) fn materialize_solution_copper(
    grid: &GridSpec,
    job: &RouteJob,
    provenance: &Provenance,
    locked: bool,
    sol: &mut RoutedSolution,
) {
    sol.tracks.clear();
    sol.vias.clear();

    let first_layer = grid
        .layers
        .first()
        .cloned()
        .unwrap_or_else(|| "F.Cu".into());
    let last_layer = grid.layers.last().cloned().unwrap_or_else(|| "B.Cu".into());
    let mut seg_counter = 0usize;
    let mut via_counter = 0usize;

    for sp in &sol.subpaths {
        if sp.nodes.is_empty() {
            continue;
        }
        let first_layer_idx = sp.nodes[0].0;
        let first_gp = grid.grid_to_point(sp.nodes[0].1, sp.nodes[0].2).round4();

        if let Some((esc_pt, neck_w)) = sp.start_escape {
            let p1 = octilinearize_polyline(&[sp.start_anchor.round4(), esc_pt]);
            let p2 = octilinearize_polyline(&[esc_pt, first_gp]);
            emit_simplified_segments(
                &job.net,
                &grid.layers[first_layer_idx],
                neck_w,
                provenance,
                locked,
                &p1,
                &mut seg_counter,
                &mut sol.tracks,
            );
            emit_simplified_segments(
                &job.net,
                &grid.layers[first_layer_idx],
                neck_w,
                provenance,
                locked,
                &p2,
                &mut seg_counter,
                &mut sol.tracks,
            );
        }

        let mut run_layer = first_layer_idx;
        let mut run_pts: Vec<Point2D> = Vec::new();
        if sp.start_escape.is_none() && sp.start_anchor.dist(first_gp) > 1e-4 {
            let entry = octilinearize_polyline(&[sp.start_anchor.round4(), first_gp]);
            run_pts.extend(entry);
        } else {
            run_pts.push(first_gp);
        }

        for &(l, ix, iy) in &sp.nodes[1..] {
            let gp = grid.grid_to_point(ix, iy).round4();
            if l == run_layer {
                run_pts.push(gp);
            } else {
                emit_simplified_segments(
                    &job.net,
                    &grid.layers[run_layer],
                    job.width_mm,
                    provenance,
                    locked,
                    &run_pts,
                    &mut seg_counter,
                    &mut sol.tracks,
                );
                via_counter += 1;
                sol.vias.push(Via {
                    id: deterministic_uuid(&[
                        "auto_via",
                        &job.net,
                        &via_counter.to_string(),
                        &format!("{:.4},{:.4}", gp.u, gp.v),
                    ]),
                    net: job.net.clone(),
                    at: gp,
                    diameter_mm: round4(job.via_diam_mm),
                    drill_mm: round4(job.via_drill_mm),
                    layers: (first_layer.clone(), last_layer.clone()),
                    provenance: provenance.clone(),
                    locked,
                });
                run_layer = l;
                run_pts.clear();
                run_pts.push(gp);
            }
        }

        let last_gp = *run_pts.last().unwrap();
        if sp.end_escape.is_none() && sp.end_anchor.dist(last_gp) > 1e-4 {
            let exit = octilinearize_polyline(&[last_gp, sp.end_anchor.round4()]);
            run_pts.extend(exit.into_iter().skip(1));
        }
        emit_simplified_segments(
            &job.net,
            &grid.layers[run_layer],
            job.width_mm,
            provenance,
            locked,
            &run_pts,
            &mut seg_counter,
            &mut sol.tracks,
        );

        if let Some((esc_pt, neck_w)) = sp.end_escape {
            let p1 = octilinearize_polyline(&[last_gp, esc_pt]);
            let p2 = octilinearize_polyline(&[esc_pt, sp.end_anchor.round4()]);
            emit_simplified_segments(
                &job.net,
                &grid.layers[run_layer],
                neck_w,
                provenance,
                locked,
                &p1,
                &mut seg_counter,
                &mut sol.tracks,
            );
            emit_simplified_segments(
                &job.net,
                &grid.layers[run_layer],
                neck_w,
                provenance,
                locked,
                &p2,
                &mut seg_counter,
                &mut sol.tracks,
            );
        }
    }
}

#[allow(clippy::too_many_arguments)]
pub(super) fn emit_simplified_segments(
    net: &str,
    layer: &str,
    width_mm: f64,
    provenance: &Provenance,
    locked: bool,
    pts: &[Point2D],
    counter: &mut usize,
    out: &mut Vec<TrackSegment>,
) {
    let clean = coalesce_collinear_octilinear(pts);
    for pair in clean.windows(2) {
        let a = pair[0].round4();
        let b = pair[1].round4();
        if a.dist(b) <= 1e-5 {
            continue;
        }
        *counter += 1;
        out.push(TrackSegment {
            id: deterministic_uuid(&[
                "auto_seg",
                net,
                layer,
                &counter.to_string(),
                &format!("{:.4},{:.4}->{:.4},{:.4}", a.u, a.v, b.u, b.v),
            ]),
            net: net.to_string(),
            layer: layer.to_string(),
            width_mm: round4(width_mm),
            start: a,
            end: b,
            provenance: provenance.clone(),
            locked,
        });
    }
}

/// Post-widen open trunk segments of wide power/netclass jobs that fell back to narrower width
/// so they still achieve maximum safe copper width up to `nominal_width_mm`.
pub(super) fn widen_committed_power_trunks(
    board: &mut BoardState,
    outline: &CachedOutline,
    all_pads: &[WorldPad],
    net_clr_map: &HashMap<String, f64>,
    jobs: &[RouteJob],
    committed_indices: &[usize],
) {
    for &ji in committed_indices {
        let job = &jobs[ji];
        if job.nominal_width_mm <= job.width_mm + 1e-4 {
            continue;
        }
        let nom = job.nominal_width_mm;
        let cur = job.width_mm;
        let candidates = [
            nom,
            round4(cur + (nom - cur) * 0.75),
            round4(cur + (nom - cur) * 0.50),
            round4(cur + (nom - cur) * 0.25),
        ];

        for idx in 0..board.tracks.len() {
            if board.tracks[idx].net != job.net
                || board.tracks[idx].locked
                || !board.tracks[idx].provenance.is_auto()
                || board.tracks[idx].width_mm >= nom - 1e-4
                || board.tracks[idx].length_mm() < 0.35
            {
                continue;
            }
            let seg_layer = board.tracks[idx].layer.clone();
            let a = board.tracks[idx].start;
            let b = board.tracks[idx].end;

            for &cand_w in &candidates {
                if cand_w <= board.tracks[idx].width_mm + 1e-4 {
                    continue;
                }
                if is_track_segment_clean(
                    board,
                    outline,
                    all_pads,
                    net_clr_map,
                    &job.net,
                    job.clearance_mm,
                    &seg_layer,
                    a,
                    b,
                    cand_w,
                ) {
                    board.tracks[idx].width_mm = round4(cand_w);
                    break;
                }
            }
        }
    }
}
