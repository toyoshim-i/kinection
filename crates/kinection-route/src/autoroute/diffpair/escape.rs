use super::super::embed::emit_segments_into;
use super::super::portal_graph::{is_via_site_allowed_for_job, PadMouthLane};
use crate::geom_util::{
    coalesce_collinear_octilinear, copper_sets_conflict, dist_segment_to_pad,
    is_track_segment_clean, octilinearize_polyline, CachedOutline,
};
use crate::manual::offset_octilinear_polyline;
use kinection_model::{
    deterministic_uuid, round4, BoardState, DiffPairConstraint, Point2D, Provenance,
    RoutingCorridor, TrackSegment, Via, WorldPad,
};
use std::collections::HashMap;

#[allow(clippy::too_many_arguments)]
pub(super) fn smooth_centerline_for_offset(
    pts: &[Point2D],
    min_seg_len: f64,
    pos_a: Point2D,
    neg_a: Point2D,
    pos_b: Point2D,
    neg_b: Point2D,
    start_escape: f64,
    end_escape: f64,
) -> Vec<Point2D> {
    let mut cur = coalesce_collinear_octilinear(pts);
    for _ in 0..24 {
        if cur.len() <= 2 {
            break;
        }
        if cur[0].dist(cur[1]) < min_seg_len {
            if start_escape > 0.0
                && cur[1].dist(pos_a) <= start_escape
                && cur[1].dist(neg_a) <= start_escape
            {
                cur.remove(0);
                continue;
            } else {
                let rep = octilinearize_polyline(&[cur[0], cur[2]]);
                let improved = rep.windows(2).all(|w| w[0].dist(w[1]) >= min_seg_len);
                if improved {
                    cur.splice(0..=2, rep);
                    cur = coalesce_collinear_octilinear(&cur);
                    continue;
                }
            }
        }
        let n = cur.len();
        if cur[n - 2].dist(cur[n - 1]) < min_seg_len {
            if end_escape > 0.0
                && cur[n - 2].dist(pos_b) <= end_escape
                && cur[n - 2].dist(neg_b) <= end_escape
            {
                cur.pop();
                continue;
            } else {
                let rep = octilinearize_polyline(&[cur[n - 3], cur[n - 1]]);
                let improved = rep.windows(2).all(|w| w[0].dist(w[1]) >= min_seg_len);
                if improved {
                    cur.splice((n - 3)..n, rep);
                    cur = coalesce_collinear_octilinear(&cur);
                    continue;
                }
            }
        }
        let mut changed = false;
        for i in 1..(cur.len() - 2) {
            if cur[i].dist(cur[i + 1]) < min_seg_len {
                let rep = octilinearize_polyline(&[cur[i - 1], cur[i + 2]]);
                cur.splice((i - 1)..=(i + 2), rep);
                cur = coalesce_collinear_octilinear(&cur);
                changed = true;
                break;
            }
        }
        if !changed {
            break;
        }
    }
    cur
}

pub(super) type DiffPairCopper = (Vec<TrackSegment>, Vec<Via>, Vec<TrackSegment>, Vec<Via>);

#[allow(clippy::too_many_arguments)]
pub(super) fn materialize_and_verify_single_layer_dp(
    board: &BoardState,
    outline: &CachedOutline,
    all_pads: &[WorldPad],
    net_clr_map: &HashMap<String, f64>,
    mouth_lanes: &[PadMouthLane],
    fixed_tracks: &[TrackSegment],
    fixed_vias: &[Via],
    corr: Option<&RoutingCorridor>,
    dp: &DiffPairConstraint,
    trunk_layer: &str,
    width_mm: f64,
    min_entry_w: f64,
    half_pitch: f64,
    min_gap: f64,
    ext_clr: f64,
    via_diam: f64,
    via_drill: f64,
    pos_a: &WorldPad,
    pos_b: &WorldPad,
    neg_a: &WorldPad,
    neg_b: &WorldPad,
    centerline: &[Point2D],
    provenance: &Provenance,
    locked: bool,
) -> Option<DiffPairCopper> {
    let off_plus = offset_octilinear_polyline(centerline, half_pitch).ok()?;
    let off_minus = offset_octilinear_polyline(centerline, -half_pitch).ok()?;

    let d_direct = off_plus[0].dist(pos_a.center) + off_minus[0].dist(neg_a.center);
    let d_swapped = off_minus[0].dist(pos_a.center) + off_plus[0].dist(neg_a.center);
    let polarities: [(&[Point2D], &[Point2D]); 2] = if d_direct <= d_swapped {
        [(&off_plus, &off_minus), (&off_minus, &off_plus)]
    } else {
        [(&off_minus, &off_plus), (&off_plus, &off_minus)]
    };

    for (pos_trunk, neg_trunk) in polarities {
        let mut pos_tracks = Vec::new();
        let mut pos_vias = Vec::new();
        let mut neg_tracks = Vec::new();
        let mut neg_vias = Vec::new();
        let mut p_cnt = 0usize;
        let mut n_cnt = 0usize;

        emit_segments_into(
            &dp.pos_net,
            trunk_layer,
            width_mm,
            provenance,
            locked,
            pos_trunk,
            &mut p_cnt,
            &mut pos_tracks,
        );
        emit_segments_into(
            &dp.neg_net,
            trunk_layer,
            width_mm,
            provenance,
            locked,
            neg_trunk,
            &mut n_cnt,
            &mut neg_tracks,
        );

        let req_internal = min_gap.max(board.rules.min_clearance_mm);
        if copper_sets_conflict(
            board,
            &pos_tracks,
            &pos_vias,
            req_internal - 1e-3,
            &neg_tracks,
            &neg_vias,
            req_internal - 1e-3,
        ) {
            continue;
        }

        let Some(&p_last) = pos_trunk.last() else {
            continue;
        };
        let Some(&n_last) = neg_trunk.last() else {
            continue;
        };
        if !attach_dp_pad(
            board,
            outline,
            all_pads,
            net_clr_map,
            mouth_lanes,
            fixed_tracks,
            fixed_vias,
            corr,
            &dp.pos_net,
            pos_a,
            pos_trunk[0],
            neg_a.center,
            neg_trunk[0],
            trunk_layer,
            true,
            width_mm,
            min_entry_w,
            ext_clr,
            min_gap,
            via_diam,
            via_drill,
            provenance,
            locked,
            &neg_tracks,
            &neg_vias,
            &mut pos_tracks,
            &mut pos_vias,
            &mut p_cnt,
        ) || !attach_dp_pad(
            board,
            outline,
            all_pads,
            net_clr_map,
            mouth_lanes,
            fixed_tracks,
            fixed_vias,
            corr,
            &dp.pos_net,
            pos_b,
            p_last,
            neg_b.center,
            n_last,
            trunk_layer,
            false,
            width_mm,
            min_entry_w,
            ext_clr,
            min_gap,
            via_diam,
            via_drill,
            provenance,
            locked,
            &neg_tracks,
            &neg_vias,
            &mut pos_tracks,
            &mut pos_vias,
            &mut p_cnt,
        ) || !attach_dp_pad(
            board,
            outline,
            all_pads,
            net_clr_map,
            mouth_lanes,
            fixed_tracks,
            fixed_vias,
            corr,
            &dp.neg_net,
            neg_a,
            neg_trunk[0],
            pos_a.center,
            pos_trunk[0],
            trunk_layer,
            true,
            width_mm,
            min_entry_w,
            ext_clr,
            min_gap,
            via_diam,
            via_drill,
            provenance,
            locked,
            &pos_tracks,
            &pos_vias,
            &mut neg_tracks,
            &mut neg_vias,
            &mut n_cnt,
        ) || !attach_dp_pad(
            board,
            outline,
            all_pads,
            net_clr_map,
            mouth_lanes,
            fixed_tracks,
            fixed_vias,
            corr,
            &dp.neg_net,
            neg_b,
            n_last,
            pos_b.center,
            p_last,
            trunk_layer,
            false,
            width_mm,
            min_entry_w,
            ext_clr,
            min_gap,
            via_diam,
            via_drill,
            provenance,
            locked,
            &pos_tracks,
            &pos_vias,
            &mut neg_tracks,
            &mut neg_vias,
            &mut n_cnt,
        ) {
            continue;
        }

        try_phase_match_diffpair(
            board,
            outline,
            all_pads,
            net_clr_map,
            dp,
            ext_clr,
            min_gap,
            provenance,
            locked,
            &mut pos_tracks,
            &pos_vias,
            &mut neg_tracks,
            &neg_vias,
            &mut p_cnt,
            &mut n_cnt,
        );

        if let Some(verified) = verify_dp_copper(
            board,
            outline,
            all_pads,
            net_clr_map,
            mouth_lanes,
            fixed_tracks,
            fixed_vias,
            corr,
            ext_clr,
            min_gap,
            pos_tracks,
            pos_vias,
            neg_tracks,
            neg_vias,
        ) {
            return Some(verified);
        }
    }
    None
}

fn chamfer_centerline_90s(pts: &[Point2D], chamf: f64) -> Option<Vec<Point2D>> {
    let collapsed = coalesce_collinear_octilinear(pts);
    let mut out: Vec<Point2D> = Vec::with_capacity(collapsed.len() + 6);
    for i in 0..collapsed.len() {
        if i == 0 || i + 1 == collapsed.len() {
            out.push(collapsed[i]);
            continue;
        }
        let prev = collapsed[i - 1];
        let curr = collapsed[i];
        let next = collapsed[i + 1];
        let l1 = prev.dist(curr);
        let l2 = curr.dist(next);
        if l1 <= 1e-4 || l2 <= 1e-4 {
            continue;
        }
        let u1 = ((curr.u - prev.u) / l1, (curr.v - prev.v) / l1);
        let u2 = ((next.u - curr.u) / l2, (next.v - curr.v) / l2);
        let dot = u1.0 * u2.0 + u1.1 * u2.1;
        if dot.abs() < 0.15 {
            let c = chamf.min(l1 * 0.44).min(l2 * 0.44);
            if c >= 0.12 {
                out.push(Point2D::new(curr.u - u1.0 * c, curr.v - u1.1 * c).round4());
                out.push(Point2D::new(curr.u + u2.0 * c, curr.v + u2.1 * c).round4());
                continue;
            }
        }
        out.push(curr);
    }
    let final_cl = coalesce_collinear_octilinear(&out);
    (final_cl.len() >= 2).then_some(final_cl)
}

fn snap_cardinal_dir(dx: f64, dy: f64) -> Option<(f64, f64)> {
    if dx.hypot(dy) < 1e-4 {
        return None;
    }
    if dx.abs() >= dy.abs() {
        Some((dx.signum(), 0.0))
    } else {
        Some((0.0, dy.signum()))
    }
}

fn pad_extent_along(p: &WorldPad, d: (f64, f64)) -> f64 {
    let (ew, eh) = p.effective_size();
    let rad = p.angle_deg.to_radians();
    let (s, c) = rad.sin_cos();
    ew * 0.5 * (c * d.0 + s * d.1).abs() + eh * 0.5 * (-s * d.0 + c * d.1).abs()
}

/// Wrap an obstacle-avoiding `raw_center` polyline with strictly broadside lead-in/lead-out
/// segments (`s_in -> s_out` and `t_out -> t_in`) and 45° corner chamfers so fine-pitch QFN
/// rows and wide stacked series resistors never receive 45° diagonal end-entry stubs (#26).
#[allow(clippy::too_many_arguments)]
pub(super) fn wrap_centerline_broadside(
    raw_center: &[Point2D],
    mid_a: Point2D,
    pos_a: &WorldPad,
    neg_a: &WorldPad,
    mid_b: Point2D,
    pos_b: &WorldPad,
    neg_b: &WorldPad,
    s_launch: Point2D,
    t_launch: Point2D,
    half_pitch: f64,
    width_mm: f64,
    ext_clr: f64,
    pad_escape: f64,
) -> Option<Vec<Point2D>> {
    if raw_center.len() < 2 {
        return None;
    }
    let na = snap_cardinal_dir(s_launch.u - mid_a.u, s_launch.v - mid_a.v)?;
    let nb = snap_cardinal_dir(t_launch.u - mid_b.u, t_launch.v - mid_b.v)?;
    let r_in_a = (pad_extent_along(pos_a, na).max(pad_extent_along(neg_a, na)) + 0.25)
        .min((pad_escape - 0.15).max(0.45));
    let r_in_b = (pad_extent_along(pos_b, nb).max(pad_extent_along(neg_b, nb)) + 0.25)
        .min((pad_escape - 0.15).max(0.45));
    let lead = (half_pitch * 2.4 + width_mm * 0.5 + ext_clr).max(0.60);
    let s_in = Point2D::new(mid_a.u + na.0 * r_in_a, mid_a.v + na.1 * r_in_a).round4();
    let s_out = Point2D::new(s_in.u + na.0 * lead, s_in.v + na.1 * lead).round4();
    let t_in = Point2D::new(mid_b.u + nb.0 * r_in_b, mid_b.v + nb.1 * r_in_b).round4();
    let t_out = Point2D::new(t_in.u + nb.0 * lead, t_in.v + nb.1 * lead).round4();

    let mut raw = vec![s_in, s_out];
    for p in octilinearize_polyline(&[s_out, raw_center[0]])
        .into_iter()
        .skip(1)
    {
        raw.push(p);
    }
    for &p in raw_center.iter().skip(1) {
        raw.push(p);
    }
    let last_rc = *raw_center.last().unwrap();
    for p in octilinearize_polyline(&[last_rc, t_out])
        .into_iter()
        .skip(1)
    {
        raw.push(p);
    }
    raw.push(t_in);
    let chamf = (half_pitch * 1.45).clamp(0.24, lead * 0.45);
    chamfer_centerline_90s(&raw, chamf)
}

/// Build 45°-chamfered broadside-aligned S-curve AND same-side U-channel centerlines that exit
/// `(pos_a, neg_a)` along its perpendicular launch direction and enter `(pos_b, neg_b)` along its
/// target broadside axis. Handles both opposite-chirality horizontal pairs and same-direction
/// QFN-to-stacked-resistor launches (#26).
#[allow(clippy::too_many_arguments)]
pub(super) fn build_broadside_aligned_centerlines(
    mid_a: Point2D,
    pos_a: &WorldPad,
    neg_a: &WorldPad,
    mid_b: Point2D,
    pos_b: &WorldPad,
    neg_b: &WorldPad,
    s_launch: Point2D,
    t_launch: Point2D,
    half_pitch: f64,
    width_mm: f64,
    ext_clr: f64,
    pad_escape: f64,
) -> Vec<Vec<Point2D>> {
    let mut results = Vec::new();
    let Some(na) = snap_cardinal_dir(s_launch.u - mid_a.u, s_launch.v - mid_a.v) else {
        return results;
    };
    let Some(nb) = snap_cardinal_dir(t_launch.u - mid_b.u, t_launch.v - mid_b.v) else {
        return results;
    };

    let r_in_a = (pad_extent_along(pos_a, na).max(pad_extent_along(neg_a, na)) + 0.28)
        .min((pad_escape - 0.15).max(0.45));
    let r_in_b = (pad_extent_along(pos_b, nb).max(pad_extent_along(neg_b, nb)) + 0.28)
        .min((pad_escape - 0.15).max(0.45));
    let lead = (half_pitch * 2.5 + width_mm * 0.5 + ext_clr).max(0.65);

    let s_in = Point2D::new(mid_a.u + na.0 * r_in_a, mid_a.v + na.1 * r_in_a).round4();
    let s_out = Point2D::new(s_in.u + na.0 * lead, s_in.v + na.1 * lead).round4();
    let t_in = Point2D::new(mid_b.u + nb.0 * r_in_b, mid_b.v + nb.1 * r_in_b).round4();
    let t_out = Point2D::new(t_in.u + nb.0 * lead, t_in.v + nb.1 * lead).round4();
    let chamf = (half_pitch * 1.45).clamp(0.24, lead * 0.45);

    // 1. Outward same-direction U-channel (e.g. West-facing QFN pads -> West-facing stacked resistors!)
    if (na.0 - nb.0).abs() < 1e-3 && (na.1 - nb.1).abs() < 1e-3 {
        for extra_clear in [0.45, 1.05, 1.85] {
            let (c1, c2) = if na.0.abs() > 0.5 {
                let u_wall = if na.0 < 0.0 {
                    s_out.u.min(t_out.u) - extra_clear
                } else {
                    s_out.u.max(t_out.u) + extra_clear
                };
                (
                    Point2D::new(u_wall, s_out.v).round4(),
                    Point2D::new(u_wall, t_out.v).round4(),
                )
            } else {
                let v_wall = if na.1 < 0.0 {
                    s_out.v.min(t_out.v) - extra_clear
                } else {
                    s_out.v.max(t_out.v) + extra_clear
                };
                (
                    Point2D::new(s_out.u, v_wall).round4(),
                    Point2D::new(t_out.u, v_wall).round4(),
                )
            };
            if let Some(cl) = chamfer_centerline_90s(&[s_in, s_out, c1, c2, t_out, t_in], chamf) {
                results.push(cl);
            }
        }
    }

    // 2. Centered 45° S-curve connecting s_out -> t_out
    let du = t_out.u - s_out.u;
    let dv = t_out.v - s_out.v;
    let mut raw = vec![s_in, s_out];
    if du.abs() > dv.abs() + 0.5 {
        let diag = dv.abs();
        let h_each = (du.abs() - diag) * 0.5;
        let m1 = Point2D::new(s_out.u + du.signum() * h_each, s_out.v).round4();
        let m2 = Point2D::new(t_out.u - du.signum() * h_each, t_out.v).round4();
        raw.push(m1);
        raw.push(m2);
    } else if dv.abs() > du.abs() + 0.5 {
        let diag = du.abs();
        let v_each = (dv.abs() - diag) * 0.5;
        let m1 = Point2D::new(s_out.u, s_out.v + dv.signum() * v_each).round4();
        let m2 = Point2D::new(t_out.u, t_out.v - dv.signum() * v_each).round4();
        raw.push(m1);
        raw.push(m2);
    } else {
        let bridge = octilinearize_polyline(&[s_out, t_out]);
        raw.extend(bridge.into_iter().skip(1).take(1));
    }
    raw.push(t_out);
    raw.push(t_in);
    if let Some(cl) = chamfer_centerline_90s(&raw, chamf) {
        results.push(cl);
    }
    results
}

/// Insert up to 3 DRC-verified outward-bowing 45° trapezoidal phase-matching bumps on the shorter
/// diffpair member whenever intra-pair length skew exceeds `dp.max_skew_mm`.
#[allow(clippy::too_many_arguments)]
pub(super) fn try_phase_match_diffpair(
    board: &BoardState,
    outline: &CachedOutline,
    all_pads: &[WorldPad],
    net_clr_map: &HashMap<String, f64>,
    dp: &DiffPairConstraint,
    ext_clr: f64,
    min_gap: f64,
    provenance: &Provenance,
    locked: bool,
    pos_tracks: &mut Vec<TrackSegment>,
    pos_vias: &[Via],
    neg_tracks: &mut Vec<TrackSegment>,
    neg_vias: &[Via],
    p_cnt: &mut usize,
    n_cnt: &mut usize,
) {
    if dp.max_skew_mm <= 0.0 {
        return;
    }
    let via_h = board.stackup.thickness_mm.max(0.0);
    let total_len = |tr: &[TrackSegment], vs: &[Via]| -> f64 {
        tr.iter().map(TrackSegment::length_mm).sum::<f64>() + (vs.len() as f64) * via_h
    };
    let req_internal = min_gap.max(board.rules.min_clearance_mm);
    let k_extra = 2.0 * (std::f64::consts::SQRT_2 - 1.0); // 0.828427 per mm of 45° bump amplitude

    for _round in 0..3 {
        let lp = total_len(pos_tracks, pos_vias);
        let ln = total_len(neg_tracks, neg_vias);
        let skew = (lp - ln).abs();
        if skew <= dp.max_skew_mm - 1e-3 {
            break;
        }
        let bump_pos = lp < ln;
        let (short_tracks, short_vias, long_tracks, long_vias, net_name, cnt) = if bump_pos {
            (
                pos_tracks as &mut Vec<TrackSegment>,
                pos_vias,
                neg_tracks as &[TrackSegment],
                neg_vias,
                &dp.pos_net,
                p_cnt as &mut usize,
            )
        } else {
            (
                neg_tracks as &mut Vec<TrackSegment>,
                neg_vias,
                pos_tracks as &[TrackSegment],
                pos_vias,
                &dp.neg_net,
                n_cnt as &mut usize,
            )
        };

        // Rank candidate straight segments (longest first, >= 1.1 mm)
        let mut cands: Vec<(usize, f64)> = short_tracks
            .iter()
            .enumerate()
            .map(|(i, s)| (i, s.length_mm()))
            .filter(|&(_, l)| l >= 1.1)
            .collect();
        cands.sort_by(|a, b| b.1.total_cmp(&a.1));

        let mut applied = false;
        'seg_loop: for (seg_idx, seg_len) in cands {
            let seg = short_tracks[seg_idx].clone();
            let dir_u = (seg.end.u - seg.start.u) / seg_len;
            let dir_v = (seg.end.v - seg.start.v) / seg_len;
            // Only bump horizontal or vertical segments so 45° ramps remain strictly octilinear!
            if dir_u.abs() > 1e-3 && dir_v.abs() > 1e-3 {
                continue;
            }
            let nu = -dir_v;
            let nv = dir_u;
            let mid = seg.start.lerp(seg.end, 0.5);

            // Prefer bowing AWAY from the sibling trace!
            let sibling_dist = |sign: f64| -> f64 {
                let probe = Point2D::new(mid.u + sign * nu * 0.5, mid.v + sign * nv * 0.5);
                long_tracks
                    .iter()
                    .filter(|s| s.layer == seg.layer)
                    .map(|s| {
                        kinection_model::geom::point_to_segment_distance(probe, s.start, s.end)
                    })
                    .fold(f64::INFINITY, f64::min)
            };
            let signs = if sibling_dist(1.0) >= sibling_dist(-1.0) {
                [1.0_f64, -1.0_f64]
            } else {
                [-1.0_f64, 1.0_f64]
            };

            let max_amp = ((seg_len - 0.36) * 0.44).min(1.5);
            let target_amp = (skew / k_extra).clamp(0.16, max_amp);
            if max_amp < 0.16 {
                continue;
            }

            for sign in signs {
                for scale in [1.0, 0.72, 0.48] {
                    let amp = (target_amp * scale).min(max_amp);
                    if amp < 0.15 {
                        continue;
                    }
                    let flat = (seg_len - 2.0 * amp - 0.30).clamp(0.12, 0.45);
                    let total_span = 2.0 * amp + flat;
                    if total_span >= seg_len - 0.14 {
                        continue;
                    }
                    let s0 = 0.5 * (seg_len - total_span);
                    let p0 =
                        Point2D::new(seg.start.u + dir_u * s0, seg.start.v + dir_v * s0).round4();
                    let p1 = Point2D::new(
                        p0.u + dir_u * amp + sign * nu * amp,
                        p0.v + dir_v * amp + sign * nv * amp,
                    )
                    .round4();
                    let p2 = Point2D::new(p1.u + dir_u * flat, p1.v + dir_v * flat).round4();
                    let p3 = Point2D::new(
                        p2.u + dir_u * amp - sign * nu * amp,
                        p2.v + dir_v * amp - sign * nv * amp,
                    )
                    .round4();
                    let pts = [seg.start, p0, p1, p2, p3, seg.end];
                    let fixed_ok = pts.windows(2).all(|w| {
                        w[0].dist(w[1]) <= 1e-5
                            || is_track_segment_clean(
                                board,
                                outline,
                                all_pads,
                                net_clr_map,
                                net_name,
                                ext_clr,
                                &seg.layer,
                                w[0],
                                w[1],
                                seg.width_mm,
                            )
                    });
                    if !fixed_ok {
                        continue;
                    }
                    let mut bump_segs = Vec::new();
                    let mut trial_cnt = *cnt;
                    emit_segments_into(
                        net_name,
                        &seg.layer,
                        seg.width_mm,
                        provenance,
                        locked,
                        &pts,
                        &mut trial_cnt,
                        &mut bump_segs,
                    );
                    if copper_sets_conflict(
                        board,
                        &bump_segs,
                        short_vias,
                        req_internal,
                        long_tracks,
                        long_vias,
                        req_internal,
                    ) {
                        continue;
                    }
                    // Also check bump segments don't self-conflict or collide with any other segment of same net?
                    // (Same-net overlap is electrically legal, though verify we didn't fold onto non-adjacent own segments)
                    short_tracks.splice(seg_idx..=seg_idx, bump_segs);
                    *cnt = trial_cnt;
                    applied = true;
                    break 'seg_loop;
                }
            }
        }
        if !applied {
            break;
        }
    }
}

#[allow(clippy::too_many_arguments)]
pub(super) fn attach_dp_pad(
    board: &BoardState,
    outline: &CachedOutline,
    all_pads: &[WorldPad],
    net_clr_map: &HashMap<String, f64>,
    mouth_lanes: &[PadMouthLane],
    fixed_tracks: &[TrackSegment],
    fixed_vias: &[Via],
    corr: Option<&RoutingCorridor>,
    net_name: &str,
    pad: &WorldPad,
    trunk_ep: Point2D,
    sibling_pad_pt: Point2D,
    sibling_ep: Point2D,
    trunk_layer: &str,
    is_start: bool,
    width_mm: f64,
    min_entry_w: f64,
    ext_clr: f64,
    min_gap: f64,
    via_diam: f64,
    via_drill: f64,
    provenance: &Provenance,
    locked: bool,
    sibling_tracks: &[TrackSegment],
    sibling_vias: &[Via],
    tracks_out: &mut Vec<TrackSegment>,
    vias_out: &mut Vec<Via>,
    cnt: &mut usize,
) -> bool {
    let first_layer = board
        .stackup
        .copper_layers
        .first()
        .cloned()
        .unwrap_or_else(|| "F.Cu".into());
    let last_layer = board
        .stackup
        .copper_layers
        .last()
        .cloned()
        .unwrap_or_else(|| "B.Cu".into());

    let pad_layer = if pad.copper_layers.iter().any(|l| l == trunk_layer) {
        trunk_layer.to_string()
    } else if let Some(first_cu) = pad.copper_layers.first() {
        first_cu.clone()
    } else {
        return false;
    };

    let req_internal = min_gap.max(board.rules.min_clearance_mm);
    let mut added_via: Option<Via> = None;
    if pad_layer != trunk_layer {
        if !is_via_site_allowed_for_job(
            board,
            outline,
            all_pads,
            net_clr_map,
            mouth_lanes,
            fixed_tracks,
            fixed_vias,
            net_name,
            0,
            width_mm,
            ext_clr,
            via_diam,
            via_drill,
            corr,
            trunk_ep.round4(),
            false,
        ) {
            return false;
        }
        let v = Via {
            id: deterministic_uuid(&[
                "dp_via",
                net_name,
                &format!("{:.4},{:.4}", trunk_ep.u, trunk_ep.v),
            ]),
            net: net_name.to_string(),
            at: trunk_ep.round4(),
            diameter_mm: round4(via_diam),
            drill_mm: round4(via_drill),
            layers: (first_layer, last_layer),
            provenance: provenance.clone(),
            locked,
        };
        if copper_sets_conflict(
            board,
            &[],
            std::slice::from_ref(&v),
            req_internal,
            sibling_tracks,
            sibling_vias,
            req_internal,
        ) {
            return false;
        }
        added_via = Some(v);
    }

    if pad.center.dist(trunk_ep) <= 1e-4 {
        if let Some(v) = added_via {
            vias_out.push(v);
        }
        return true;
    }

    let (a, b) = if is_start {
        (pad.center.round4(), trunk_ep.round4())
    } else {
        (trunk_ep.round4(), pad.center.round4())
    };
    let cand_a = octilinearize_polyline(&[a, b]);
    let cand_b = {
        let mut rev = octilinearize_polyline(&[b, a]);
        rev.reverse();
        rev
    };
    let sibling_mid = sibling_pad_pt.lerp(sibling_ep, 0.5);
    let score_outward = |pts: &[Point2D]| -> f64 {
        pts.windows(2)
            .map(|w| {
                kinection_model::geom::point_to_segment_distance(sibling_pad_pt, w[0], w[1])
                    .min(kinection_model::geom::point_to_segment_distance(
                        sibling_ep, w[0], w[1],
                    ))
                    .min(kinection_model::geom::point_to_segment_distance(
                        sibling_mid,
                        w[0],
                        w[1],
                    ))
            })
            .fold(f64::INFINITY, f64::min)
    };
    let mut ordered_cands: Vec<Vec<Point2D>> = Vec::with_capacity(4);
    // Add a straight-out pad-axis escape candidate first for fine-pitch pads so stubs clear
    // adjacent pins before turning 45° toward `trunk_ep` (#26)!
    let rad = pad.angle_deg.to_radians();
    let (sn, cs) = rad.sin_cos();
    let (mut pad_axis, half_long) = if pad.size_w >= pad.size_h {
        ((cs, sn), pad.size_w * 0.5)
    } else {
        ((-sn, cs), pad.size_h * 0.5)
    };
    let to_ep = (trunk_ep.u - pad.center.u, trunk_ep.v - pad.center.v);
    if to_ep.0 * pad_axis.0 + to_ep.1 * pad_axis.1 < 0.0 {
        pad_axis = (-pad_axis.0, -pad_axis.1);
    }
    let tip_exit = Point2D::new(
        pad.center.u + pad_axis.0 * (half_long + 0.22),
        pad.center.v + pad_axis.1 * (half_long + 0.22),
    )
    .round4();
    if tip_exit.dist(trunk_ep) < pad.center.dist(trunk_ep) {
        let mut via_tip = if is_start {
            let mut v = vec![pad.center.round4(), tip_exit];
            v.extend(
                octilinearize_polyline(&[tip_exit, trunk_ep.round4()])
                    .into_iter()
                    .skip(1),
            );
            v
        } else {
            let mut v = octilinearize_polyline(&[trunk_ep.round4(), tip_exit]);
            v.push(pad.center.round4());
            v
        };
        via_tip = coalesce_collinear_octilinear(&via_tip);
        ordered_cands.push(via_tip);
    }
    if score_outward(&cand_b) > score_outward(&cand_a) + 1e-5 {
        ordered_cands.push(cand_b);
        ordered_cands.push(cand_a);
    } else {
        ordered_cands.push(cand_a);
        ordered_cands.push(cand_b);
    }

    let mut try_ws = vec![width_mm];
    if min_entry_w + 1e-4 < width_mm {
        try_ws.push(min_entry_w);
    }
    if board.rules.min_track_width_mm + 1e-4 < min_entry_w {
        try_ws.push(board.rules.min_track_width_mm);
    }
    let escape_clr = board.rules.min_clearance_mm.min(req_internal);
    let mut try_clrs = vec![req_internal];
    if escape_clr + 1e-4 < req_internal {
        try_clrs.push(escape_clr);
    }
    for req_clr in try_clrs {
        for &w_stub in &try_ws {
            for pts in &ordered_cands {
                let ok = pts.windows(2).all(|w| {
                    w[0].dist(w[1]) <= 1e-5
                        || is_track_segment_clean(
                            board,
                            outline,
                            all_pads,
                            net_clr_map,
                            net_name,
                            ext_clr,
                            &pad_layer,
                            w[0],
                            w[1],
                            w_stub,
                        )
                });
                if !ok {
                    continue;
                }
                let mut trial_segs = Vec::new();
                let mut trial_cnt = *cnt;
                emit_segments_into(
                    net_name,
                    &pad_layer,
                    w_stub,
                    provenance,
                    locked,
                    pts,
                    &mut trial_cnt,
                    &mut trial_segs,
                );
                let via_slice = added_via.as_slice();
                if copper_sets_conflict(
                    board,
                    &trial_segs,
                    via_slice,
                    req_clr,
                    sibling_tracks,
                    sibling_vias,
                    req_clr,
                ) {
                    continue;
                }
                if let Some(v) = added_via {
                    vias_out.push(v);
                }
                *cnt = trial_cnt;
                tracks_out.extend(trial_segs);
                return true;
            }
        }
    }
    false
}

/// Connect redundant same-net sibling pads at multi-pad diffpair endpoints (such as interleaved
/// USB-C `D+/D-` pad pairs A6/B6 and A7/B7) using short 45°-chamfered U-bridges around the front
/// or back of the pad column inside `pad_escape_mm` with zero vias (#26).
#[allow(clippy::too_many_arguments)]
pub(super) fn attach_extra_dp_sibling_pads(
    board: &BoardState,
    outline: &CachedOutline,
    all_pads: &[WorldPad],
    net_clr_map: &HashMap<String, f64>,
    dp: &DiffPairConstraint,
    fallback_layer: &str,
    min_entry_w: f64,
    ext_clr: f64,
    min_gap: f64,
    pos_a: &WorldPad,
    pos_b: &WorldPad,
    neg_a: &WorldPad,
    neg_b: &WorldPad,
    extra_pos: &[WorldPad],
    extra_neg: &[WorldPad],
    provenance: &Provenance,
    locked: bool,
    pos_tracks: &mut Vec<TrackSegment>,
    pos_vias: &[Via],
    neg_tracks: &mut Vec<TrackSegment>,
    neg_vias: &[Via],
) -> bool {
    if extra_pos.is_empty() && extra_neg.is_empty() {
        return true;
    }
    let stub_w = min_entry_w
        .min(dp.width_mm)
        .max(board.rules.min_track_width_mm);
    let req_internal = min_gap.max(board.rules.min_clearance_mm);
    let p_cnt = pos_tracks.len() + 500;
    let n_cnt = neg_tracks.len() + 500;

    let route_one_extra = |net_name: &str,
                           sib_net_name: &str,
                           ep: &WorldPad,
                           primaries: [&WorldPad; 2],
                           own_tracks: &[TrackSegment],
                           own_vias: &[Via],
                           sib_tracks: &[TrackSegment],
                           sib_vias: &[Via],
                           prefer_side: Option<usize>,
                           cnt: usize|
     -> Option<(Vec<TrackSegment>, usize)> {
        let anchor = if ep.center.dist(primaries[0].center) <= ep.center.dist(primaries[1].center) {
            primaries[0]
        } else {
            primaries[1]
        };
        let layer = ep
            .copper_layers
            .iter()
            .find(|l| anchor.copper_layers.contains(l))
            .map(String::as_str)
            .unwrap_or(fallback_layer);

        let dv = (ep.center.u - anchor.center.u, ep.center.v - anchor.center.v);
        let dl = dv.0.hypot(dv.1).max(1e-6);
        let axis = (dv.0 / dl, dv.1 / dl);
        let perp_l = (-axis.1, axis.0);
        let perp_r = (axis.1, -axis.0);
        let base_ext = pad_extent_along(ep, perp_l)
            .max(pad_extent_along(anchor, perp_l))
            .max(0.25);

        let perp_order: [(f64, f64); 2] = match prefer_side {
            Some(1) => [perp_r, perp_l],
            _ => [perp_l, perp_r],
        };

        // Allow intra-pair gap clearance against the sibling net's own pads while keeping full
        // `ext_clr` against all unrelated nets (#35).
        let mut sibling_aware_clr_map = net_clr_map.clone();
        sibling_aware_clr_map.insert(sib_net_name.to_string(), req_internal.min(ext_clr));
        let pad_check_clr = req_internal.min(ext_clr);

        let mut cand_paths: Vec<Vec<Point2D>> = Vec::new();
        // Direct octilinear first (if unblocked)
        cand_paths.push(octilinearize_polyline(&[anchor.center, ep.center]));
        // Front and back U-bridges around the pad column with tight-to-wide standoffs and
        // compact chamfers so diagonal corners do not clip adjacent long SMD pads (#35).
        for perp in perp_order {
            for standoff in [0.30, 0.42, 0.56, 0.74, 0.96, 1.25, 1.60] {
                let r = base_ext + standoff;
                let p1 = Point2D::new(anchor.center.u + perp.0 * r, anchor.center.v + perp.1 * r)
                    .round4();
                let p2 = Point2D::new(ep.center.u + perp.0 * r, ep.center.v + perp.1 * r).round4();
                for chamfer in [0.10_f64, 0.16, (standoff * 0.45).clamp(0.12, 0.35)] {
                    if let Some(cl) = chamfer_centerline_90s(
                        &[anchor.center.round4(), p1, p2, ep.center.round4()],
                        chamfer,
                    ) {
                        cand_paths.push(cl);
                    }
                }
            }
        }
        // Also allow tapping directly off an already-embedded same-net escape segment near `anchor`
        // (e.g., front-side pad escape trunk) with a short 45° elbow into `ep` (#35).
        for seg in own_tracks {
            if seg.layer != layer {
                continue;
            }
            for &tap in &[seg.start, seg.end, seg.start.lerp(seg.end, 0.5)] {
                let d_anc = tap.dist(anchor.center);
                if d_anc < base_ext * 0.5 || d_anc > 2.2 {
                    continue;
                }
                for pts in [
                    octilinearize_polyline(&[tap, ep.center]),
                    vec![
                        tap.round4(),
                        Point2D::new(tap.u, ep.center.v).round4(),
                        ep.center.round4(),
                    ],
                    vec![
                        tap.round4(),
                        Point2D::new(ep.center.u, tap.v).round4(),
                        ep.center.round4(),
                    ],
                ] {
                    if pts.len() == 3 {
                        if let Some(cl) = chamfer_centerline_90s(&pts, 0.20) {
                            cand_paths.push(cl);
                        }
                    } else {
                        cand_paths.push(pts);
                    }
                }
            }
        }

        let try_ws = if board.rules.min_track_width_mm + 1e-4 < stub_w {
            vec![stub_w, board.rules.min_track_width_mm]
        } else {
            vec![stub_w]
        };
        let eff_internal_clr = req_internal.max(board.rules.min_clearance_mm);
        for w in try_ws {
            for pts in &cand_paths {
                let fixed_ok = pts.windows(2).all(|seg| {
                    if seg[0].dist(seg[1]) <= 1e-5 {
                        return true;
                    }
                    // Check full `ext_clr` against non-sibling obstacles, and `eff_internal_clr`
                    // against sibling-net pads inside the pad-escape region.
                    let clean_sib = is_track_segment_clean(
                        board,
                        outline,
                        all_pads,
                        &sibling_aware_clr_map,
                        net_name,
                        pad_check_clr,
                        layer,
                        seg[0],
                        seg[1],
                        w,
                    );
                    if !clean_sib {
                        return false;
                    }
                    // Verify full `ext_clr` against every pad that is neither own net nor sibling net.
                    let half_w = w * 0.5;
                    all_pads.iter().all(|pad| {
                        let pnet = pad.net.as_deref();
                        if pnet == Some(net_name)
                            || pnet == Some(sib_net_name)
                            || !pad.copper_layers.iter().any(|l| l == layer)
                        {
                            return true;
                        }
                        let p_clr = pnet
                            .and_then(|n| net_clr_map.get(n).copied())
                            .unwrap_or(board.rules.min_clearance_mm);
                        dist_segment_to_pad(seg[0], seg[1], pad)
                            >= half_w + ext_clr.max(p_clr) - 1e-4
                    })
                });
                if !fixed_ok {
                    continue;
                }
                let mut trial_segs = Vec::new();
                let mut trial_cnt = cnt;
                emit_segments_into(
                    net_name,
                    layer,
                    w,
                    provenance,
                    locked,
                    pts,
                    &mut trial_cnt,
                    &mut trial_segs,
                );
                if copper_sets_conflict(
                    board,
                    &trial_segs,
                    own_vias,
                    eff_internal_clr,
                    sib_tracks,
                    sib_vias,
                    eff_internal_clr,
                ) {
                    continue;
                }
                return Some((trial_segs, trial_cnt));
            }
        }
        None
    };

    // Try both side-preference assignments (0=perp_l first, 1=perp_r first) and both net orders
    // so the first sibling bridge does not greedily block the opposite polarity's only corridor (#35).
    for (pos_first, pref_p, pref_n) in [
        (true, Some(0), Some(1)),
        (true, Some(1), Some(0)),
        (false, Some(0), Some(1)),
        (false, Some(1), Some(0)),
        (true, Some(0), Some(0)),
        (true, Some(1), Some(1)),
    ] {
        let mut trial_pos = pos_tracks.clone();
        let mut trial_neg = neg_tracks.clone();
        let mut tp_cnt = p_cnt;
        let mut tn_cnt = n_cnt;
        let mut ok = true;

        let route_pos =
            |tp: &mut Vec<TrackSegment>, tn: &[TrackSegment], cnt: &mut usize| -> bool {
                for ep in extra_pos {
                    if let Some((segs, next_cnt)) = route_one_extra(
                        &dp.pos_net,
                        &dp.neg_net,
                        ep,
                        [pos_a, pos_b],
                        tp,
                        pos_vias,
                        tn,
                        neg_vias,
                        pref_p,
                        *cnt,
                    ) {
                        tp.extend(segs);
                        *cnt = next_cnt;
                    } else {
                        return false;
                    }
                }
                true
            };
        let route_neg =
            |tn: &mut Vec<TrackSegment>, tp: &[TrackSegment], cnt: &mut usize| -> bool {
                for ep in extra_neg {
                    if let Some((segs, next_cnt)) = route_one_extra(
                        &dp.neg_net,
                        &dp.pos_net,
                        ep,
                        [neg_a, neg_b],
                        tn,
                        neg_vias,
                        tp,
                        pos_vias,
                        pref_n,
                        *cnt,
                    ) {
                        tn.extend(segs);
                        *cnt = next_cnt;
                    } else {
                        return false;
                    }
                }
                true
            };

        if pos_first {
            if !route_pos(&mut trial_pos, &trial_neg, &mut tp_cnt)
                || !route_neg(&mut trial_neg, &trial_pos, &mut tn_cnt)
            {
                ok = false;
            }
        } else if !route_neg(&mut trial_neg, &trial_pos, &mut tn_cnt)
            || !route_pos(&mut trial_pos, &trial_neg, &mut tp_cnt)
        {
            ok = false;
        }

        if ok {
            *pos_tracks = trial_pos;
            *neg_tracks = trial_neg;
            return true;
        }
    }
    false
}

#[allow(clippy::too_many_arguments)]
pub(super) fn verify_dp_copper(
    board: &BoardState,
    outline: &CachedOutline,
    all_pads: &[WorldPad],
    net_clr_map: &HashMap<String, f64>,
    mouth_lanes: &[PadMouthLane],
    fixed_tracks: &[TrackSegment],
    fixed_vias: &[Via],
    corr: Option<&RoutingCorridor>,
    ext_clr: f64,
    min_gap: f64,
    pos_tracks: Vec<TrackSegment>,
    pos_vias: Vec<Via>,
    neg_tracks: Vec<TrackSegment>,
    neg_vias: Vec<Via>,
) -> Option<DiffPairCopper> {
    for seg in pos_tracks.iter().chain(neg_tracks.iter()) {
        if !is_track_segment_clean(
            board,
            outline,
            all_pads,
            net_clr_map,
            &seg.net,
            ext_clr,
            &seg.layer,
            seg.start,
            seg.end,
            seg.width_mm,
        ) {
            return None;
        }
    }
    for via in pos_vias.iter().chain(neg_vias.iter()) {
        if !is_via_site_allowed_for_job(
            board,
            outline,
            all_pads,
            net_clr_map,
            mouth_lanes,
            fixed_tracks,
            fixed_vias,
            &via.net,
            0,
            board.rules.min_track_width_mm,
            ext_clr,
            via.diameter_mm,
            via.drill_mm,
            corr,
            via.at,
            false,
        ) {
            return None;
        }
    }
    let req_internal = min_gap.max(board.rules.min_clearance_mm);
    if copper_sets_conflict(
        board,
        &pos_tracks,
        &pos_vias,
        req_internal,
        &neg_tracks,
        &neg_vias,
        req_internal,
    ) {
        return None;
    }
    Some((pos_tracks, pos_vias, neg_tracks, neg_vias))
}
