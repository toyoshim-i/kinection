use super::portal_graph::{BoardPortalGraph, TopoEndpointSeed};
use crate::geom_util::{
    dist_point_to_pad, is_track_segment_clean, octilinearize_polyline, CachedOutline,
};
use kinection_model::geom::point_to_segment_distance;
use kinection_model::{
    round4, BoardState, Point2D, Rect2D, RoutingCorridor, TrackSegment, Via, WorldPad,
};
use std::collections::{BTreeSet, HashMap};

#[derive(Debug, Clone)]
pub(super) struct TerminalCluster {
    pub(super) seeds: Vec<TopoEndpointSeed>,
    pub(super) bbox: Rect2D,
    /// True for a preserved locked/manual floating copper trunk not yet touching any pad.
    pub(super) is_trunk_only: bool,
}

#[allow(clippy::too_many_arguments)]
pub(super) fn build_gridless_terminal_clusters(
    board: &BoardState,
    pgraph: &BoardPortalGraph,
    outline: &CachedOutline,
    all_pads: &[WorldPad],
    net_clr_map: &HashMap<String, f64>,
    net_name: &str,
    clearance_mm: f64,
    neck_width_mm: f64,
    track_width_mm: f64,
    pad_clusters: &[Vec<WorldPad>],
) -> Vec<TerminalCluster> {
    let net_segs: Vec<&TrackSegment> = board.tracks.iter().filter(|s| s.net == net_name).collect();
    let net_vias: Vec<&Via> = board.vias.iter().filter(|v| v.net == net_name).collect();
    let touch_tol = 0.05;
    let mut attached_segs = vec![false; net_segs.len()];
    let mut attached_vias = vec![false; net_vias.len()];

    let push_seed = |li: usize,
                     exact_anchor: Point2D,
                     launch_pt: Point2D,
                     escape_width: Option<f64>,
                     seen: &mut BTreeSet<(usize, usize, i64, i64)>,
                     seeds: &mut Vec<TopoEndpointSeed>| {
        let lp = launch_pt.round4();
        let mesh = &pgraph.layers[li].mesh;
        let ku = (lp.u * 1000.0).round() as i64;
        let kv = (lp.v * 1000.0).round() as i64;
        let mut pushed_any = false;
        // When `lp` sits on or very near a CDT vertex (such as `pad.center`, `via.at`, or `seg.start`),
        // seed EVERY incident triangle sharing that vertex so sliver or single-side triangles never
        // seal off valid departure directions!
        for (ti, tri) in mesh.triangles.iter().enumerate() {
            let touches_vtx = tri
                .v
                .iter()
                .any(|&vi| mesh.vertices[vi].pt.dist_sq(lp) <= 0.025 * 0.025);
            if touches_vtx && seen.insert((li, ti, ku, kv)) {
                seeds.push(TopoEndpointSeed {
                    layer: li,
                    tri_idx: ti,
                    exact_anchor: exact_anchor.round4(),
                    launch_pt: lp,
                    escape_width,
                    is_steiner_tap: false,
                });
                pushed_any = true;
            }
        }
        if !pushed_any {
            if let Some(ti) = mesh.locate_triangle(lp) {
                if seen.insert((li, ti, ku, kv)) {
                    seeds.push(TopoEndpointSeed {
                        layer: li,
                        tri_idx: ti,
                        exact_anchor: exact_anchor.round4(),
                        launch_pt: lp,
                        escape_width,
                        is_steiner_tap: false,
                    });
                }
            }
        }
    };

    let seed_copper_component = |start_segs: Vec<usize>,
                                 start_vias: Vec<usize>,
                                 attached_segs: &mut [bool],
                                 attached_vias: &mut [bool],
                                 seen: &mut BTreeSet<(usize, usize, i64, i64)>,
                                 seeds: &mut Vec<TopoEndpointSeed>,
                                 pts_for_bbox: &mut Vec<Point2D>| {
        let mut q_segs = start_segs;
        let mut q_vias = start_vias;
        for &si in &q_segs {
            attached_segs[si] = true;
        }
        for &vi in &q_vias {
            attached_vias[vi] = true;
        }

        let mut head_s = 0usize;
        let mut head_v = 0usize;
        while head_s < q_segs.len() || head_v < q_vias.len() {
            while head_s < q_segs.len() {
                let si = q_segs[head_s];
                head_s += 1;
                let seg = net_segs[si];
                for (oj, other) in net_segs.iter().enumerate() {
                    if !attached_segs[oj]
                        && other.layer == seg.layer
                        && (point_to_segment_distance(other.start, seg.start, seg.end) <= touch_tol
                            || point_to_segment_distance(other.end, seg.start, seg.end)
                                <= touch_tol
                            || point_to_segment_distance(seg.start, other.start, other.end)
                                <= touch_tol
                            || point_to_segment_distance(seg.end, other.start, other.end)
                                <= touch_tol)
                    {
                        attached_segs[oj] = true;
                        q_segs.push(oj);
                    }
                }
                for (vj, via) in net_vias.iter().enumerate() {
                    if !attached_vias[vj]
                        && board.via_spans_layer(via, &seg.layer)
                        && point_to_segment_distance(via.at, seg.start, seg.end)
                            <= via.diameter_mm * 0.5 + seg.width_mm * 0.5 + touch_tol
                    {
                        attached_vias[vj] = true;
                        q_vias.push(vj);
                    }
                }
            }
            while head_v < q_vias.len() {
                let vi = q_vias[head_v];
                head_v += 1;
                let via = net_vias[vi];
                for (sj, seg) in net_segs.iter().enumerate() {
                    if !attached_segs[sj]
                        && board.via_spans_layer(via, &seg.layer)
                        && point_to_segment_distance(via.at, seg.start, seg.end)
                            <= via.diameter_mm * 0.5 + seg.width_mm * 0.5 + touch_tol
                    {
                        attached_segs[sj] = true;
                        q_segs.push(sj);
                    }
                }
            }
        }

        // Sample exact continuous tap points along every segment & spanned via layer!
        for &si in &q_segs {
            let seg = net_segs[si];
            let Some(li) = pgraph.layers.iter().position(|l| l.layer_name == seg.layer) else {
                continue;
            };
            let len = seg.start.dist(seg.end);
            let steps = ((len / 1.0).ceil() as usize).clamp(1, 64);
            for k in 0..=steps {
                let pt = seg.start.lerp(seg.end, (k as f64) / (steps as f64));
                pts_for_bbox.push(pt);
                push_seed(li, pt, pt, None, seen, seeds);
            }
        }
        for &vi in &q_vias {
            let via = net_vias[vi];
            pts_for_bbox.push(via.at);
            for (li, lg) in pgraph.layers.iter().enumerate() {
                if board.via_spans_layer(via, &lg.layer_name) {
                    push_seed(li, via.at, via.at, None, seen, seeds);
                }
            }
        }
    };

    let corr = board.corridor_for_net(net_name);
    let mut out = Vec::with_capacity(pad_clusters.len() + 2);

    for cluster_pads in pad_clusters {
        let mut seeds: Vec<TopoEndpointSeed> = Vec::new();
        let mut seen: BTreeSet<(usize, usize, i64, i64)> = BTreeSet::new();
        let mut pts_for_bbox = Vec::new();

        for pad in cluster_pads {
            pts_for_bbox.push(pad.center);
            let layer_indices: Vec<usize> = pad
                .copper_layers
                .iter()
                .filter_map(|l| pgraph.layers.iter().position(|gl| &gl.layer_name == l))
                .collect();

            let min_pad_dim = pad.size_w.min(pad.size_h);
            let neighbor_pitch = all_pads
                .iter()
                .filter(|o| {
                    o.component_path == pad.component_path
                        && o.pad_number != pad.pad_number
                        && o.copper_layers
                            .iter()
                            .any(|l| pad.copper_layers.contains(l))
                })
                .map(|o| o.center.dist(pad.center))
                .filter(|d| *d > 1e-3)
                .fold(f64::INFINITY, f64::min);
            let is_fine_pitch_pad = neighbor_pitch <= 0.66;
            let check_wide_entry =
                track_width_mm > neck_width_mm + 1e-4 || track_width_mm > min_pad_dim + 1e-4;
            let pad_outside_corridor = |lname: &str| -> bool {
                corr.is_some_and(|c| c.cell_cost(lname, pad.center) < 0.0)
            };

            for &li in &layer_indices {
                let lname = &pgraph.layers[li].layer_name;
                // Check if full `track_width_mm` can depart directly from `pad.center` without
                // encroaching on adjacent other-net pads (e.g. SOT-23-5 0.95 mm pitch!).
                let direct_full_width_ok = !is_fine_pitch_pad && !pad_outside_corridor(lname) && {
                    if !check_wide_entry {
                        true
                    } else {
                        let probe_r = pad.size_w.max(pad.size_h) * 0.5 + 0.35;
                        [(1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)]
                            .iter()
                            .all(|&(du, dv)| {
                                let p_out = Point2D::new(
                                    pad.center.u + du * probe_r,
                                    pad.center.v + dv * probe_r,
                                );
                                is_track_segment_clean(
                                    board,
                                    outline,
                                    all_pads,
                                    net_clr_map,
                                    net_name,
                                    clearance_mm,
                                    lname,
                                    pad.center,
                                    p_out,
                                    track_width_mm,
                                )
                            })
                    }
                };

                // When a pad sits inside a non-pad solder-mask opening (e.g., edge-connector gold
                // fingers), emit axis-aligned exit seeds stepping cleanly out the pad's inner end
                // beyond the mask opening so tracks never enter sideways through inter-finger gaps!
                let active_mask_op = pgraph.mask_openings.iter().find(|op| {
                    &op.copper_layer == lname
                        && op.component_path == pad.component_path
                        && op.dist_to_point(pad.center) <= 0.05
                });
                if let Some(op) = active_mask_op {
                    let rad = pad.angle_deg.to_radians();
                    let (sn, cs) = rad.sin_cos();
                    let (long_axis, half_long) = if pad.size_w >= pad.size_h {
                        ((cs, sn), pad.size_w * 0.5)
                    } else {
                        ((-sn, cs), pad.size_h * 0.5)
                    };
                    let mut emitted_mask_exit = false;
                    for sign in [1.0_f64, -1.0_f64] {
                        let du = long_axis.0 * sign;
                        let dv = long_axis.1 * sign;
                        for extra in [0.22, 0.45, 0.75] {
                            let exit_pt = Point2D::new(
                                pad.center.u + du * (half_long + extra),
                                pad.center.v + dv * (half_long + extra),
                            )
                            .round4();
                            if op.dist_to_point(exit_pt) >= track_width_mm * 0.5 + 0.02
                                && is_track_segment_clean(
                                    board,
                                    outline,
                                    all_pads,
                                    net_clr_map,
                                    net_name,
                                    clearance_mm,
                                    lname,
                                    pad.center,
                                    exit_pt,
                                    track_width_mm,
                                )
                            {
                                push_seed(
                                    li,
                                    pad.center,
                                    exit_pt,
                                    Some(track_width_mm),
                                    &mut seen,
                                    &mut seeds,
                                );
                                emitted_mask_exit = true;
                                break;
                            }
                        }
                    }
                    if emitted_mask_exit {
                        continue;
                    }
                }

                if direct_full_width_ok {
                    push_seed(li, pad.center, pad.center, None, &mut seen, &mut seeds);
                }
                if !direct_full_width_ok || neighbor_pitch <= 1.40 {
                    add_continuous_pad_axis_seeds(
                        board,
                        pgraph,
                        outline,
                        all_pads,
                        net_clr_map,
                        net_name,
                        clearance_mm,
                        neck_width_mm,
                        track_width_mm,
                        corr,
                        is_fine_pitch_pad,
                        pad,
                        li,
                        &mut seen,
                        &mut seeds,
                    );
                }
            }

            // Trace any preserved copper connected to this pad!
            let mut init_s = Vec::new();
            let mut init_v = Vec::new();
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
                    ))
                {
                    init_s.push(si);
                }
            }
            for (vi, via) in net_vias.iter().enumerate() {
                if !attached_vias[vi]
                    && pad
                        .copper_layers
                        .iter()
                        .any(|l| board.via_spans_layer(via, l))
                    && pad.center.dist(via.at)
                        <= pad.size_w.max(pad.size_h) * 0.5 + via.diameter_mm * 0.5 + touch_tol
                {
                    init_v.push(vi);
                }
            }
            if !init_s.is_empty() || !init_v.is_empty() {
                seed_copper_component(
                    init_s,
                    init_v,
                    &mut attached_segs,
                    &mut attached_vias,
                    &mut seen,
                    &mut seeds,
                    &mut pts_for_bbox,
                );
            }
        }

        let bbox =
            Rect2D::from_points(&pts_for_bbox).unwrap_or_else(|| Rect2D::new(0.0, 0.0, 1.0, 1.0));
        out.push(TerminalCluster {
            seeds,
            bbox,
            is_trunk_only: false,
        });
    }

    // Expose floating preserved locked/manual copper spines as optional Steiner attachment clusters!
    for si in 0..net_segs.len() {
        if attached_segs[si] {
            continue;
        }
        let mut seeds = Vec::new();
        let mut seen = BTreeSet::new();
        let mut pts = Vec::new();
        seed_copper_component(
            vec![si],
            Vec::new(),
            &mut attached_segs,
            &mut attached_vias,
            &mut seen,
            &mut seeds,
            &mut pts,
        );
        if !seeds.is_empty() {
            let bbox = Rect2D::from_points(&pts).unwrap_or_else(|| Rect2D::new(0.0, 0.0, 1.0, 1.0));
            out.push(TerminalCluster {
                seeds,
                bbox,
                is_trunk_only: true,
            });
        }
    }

    out
}

#[allow(clippy::too_many_arguments)]
fn add_continuous_pad_axis_seeds(
    board: &BoardState,
    pgraph: &BoardPortalGraph,
    outline: &CachedOutline,
    all_pads: &[WorldPad],
    net_clr_map: &HashMap<String, f64>,
    net_name: &str,
    clearance_mm: f64,
    neck_width_mm: f64,
    track_width_mm: f64,
    corridor: Option<&RoutingCorridor>,
    is_fine_pitch_pad: bool,
    pad: &WorldPad,
    li: usize,
    seen: &mut BTreeSet<(usize, usize, i64, i64)>,
    seeds: &mut Vec<TopoEndpointSeed>,
) {
    let lname = &pgraph.layers[li].layer_name;
    let min_rule_w = board.rules.min_track_width_mm;

    let mut try_widths: Vec<f64> = Vec::new();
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

    let rad = pad.angle_deg.to_radians();
    let (s, c) = rad.sin_cos();
    let (maj_dir, half_len) = if pad.size_w >= pad.size_h {
        ((c, s), pad.size_w * 0.5)
    } else {
        ((-s, c), pad.size_h * 0.5)
    };

    // Order outward direction (away from component center) first!
    let mut dirs = vec![maj_dir, (-maj_dir.0, -maj_dir.1)];
    if let Some(comp) = board.find_component(&pad.component_path) {
        if let Some(pl) = comp.placement {
            let to_pad = (pad.center.u - pl.u, pad.center.v - pl.v);
            if to_pad.0 * dirs[0].0 + to_pad.1 * dirs[0].1 < 0.0 {
                dirs.swap(0, 1);
            }
        }
    }
    if (pad.size_w - pad.size_h).abs() <= 0.15 {
        let min_dir = (-maj_dir.1, maj_dir.0);
        dirs.push(min_dir);
        dirs.push((-min_dir.0, -min_dir.1));
    }
    // If the pad itself sits just outside a corridor region boundary, also allow 45-degree
    // step-in directions into the nearby allowed corridor region!
    if corridor.is_some_and(|cr| cr.cell_cost(lname, pad.center) < 0.0) {
        let d45 = std::f64::consts::FRAC_1_SQRT_2;
        for diag in [
            (d45, d45),
            (-d45, d45),
            (d45, -d45),
            (-d45, -d45),
            (0.0, -1.0),
            (0.0, 1.0),
        ] {
            dirs.push(diag);
        }
    }

    let steps: &[f64] = if is_fine_pitch_pad {
        &[0.24, 0.58, 0.92, 1.26]
    } else {
        &[0.32, 0.64, 0.98, 1.30]
    };
    let max_per_dir = if is_fine_pitch_pad { 4 } else { 2 };

    // Evaluate escape widths independently per departure direction so an easy front-side launch
    // at wide width never suppresses a narrower back-side escape needed to clear fixed tracks (#38).
    for &(du, dv) in &dirs {
        for &w_esc in &try_widths {
            let mut added_dir = 0usize;
            for &step in steps {
                let dist = half_len + step;
                let launch =
                    Point2D::new(pad.center.u + du * dist, pad.center.v + dv * dist).round4();
                if let Some(cr) = corridor {
                    if cr.cell_cost(lname, launch) < 0.0 && dist_point_to_pad(launch, pad) > 0.44 {
                        continue;
                    }
                }
                let segs = octilinearize_polyline(&[pad.center.round4(), launch]);
                let clean = segs.windows(2).all(|w| {
                    w[0].dist(w[1]) <= 1e-5
                        || is_track_segment_clean(
                            board,
                            outline,
                            all_pads,
                            net_clr_map,
                            net_name,
                            clearance_mm,
                            lname,
                            w[0],
                            w[1],
                            w_esc,
                        )
                });
                if clean {
                    if let Some(ti) = pgraph.layers[li].mesh.locate_triangle(launch) {
                        let key = (
                            li,
                            ti,
                            (launch.u * 1000.0).round() as i64,
                            (launch.v * 1000.0).round() as i64,
                        );
                        if seen.insert(key) {
                            seeds.push(TopoEndpointSeed {
                                layer: li,
                                tri_idx: ti,
                                exact_anchor: pad.center.round4(),
                                launch_pt: launch,
                                escape_width: Some(w_esc),
                                is_steiner_tap: false,
                            });
                            added_dir += 1;
                            if added_dir >= max_per_dir {
                                break;
                            }
                        }
                    }
                }
            }
            if added_dir > 0 {
                break;
            }
        }
    }
}
