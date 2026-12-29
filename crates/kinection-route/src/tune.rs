use crate::geom_util::{build_net_clearance_map, is_track_segment_clean, CachedOutline};
use crate::RouteError;
use kinection_model::geom::{point_to_segment_distance, segment_to_segment_distance};
use kinection_model::{
    codes, deterministic_uuid, is_octilinear, round4, BoardState, Diagnostic, Point2D,
    TrackSegment, WorldPad,
};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeSet, HashMap};
use std::f64::consts::SQRT_2;

/// Configuration for serpentine/trombone length tuning across nets or skew groups.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TuneConfig {
    pub net_patterns: Vec<String>,
    pub skew_group: Option<String>,
    pub target_length_mm: Option<f64>,
    pub max_amplitude_mm: f64,
    pub pitch_mm: f64,
    /// Minimum edge-to-edge gap between opposing meander legs, in multiples of track width
    /// (3W by default to limit self-coupling).
    #[serde(default = "default_min_gap_factor")]
    pub min_gap_factor: f64,
    /// Match every net to the target exactly instead of stopping inside the skew band.
    #[serde(default)]
    pub exact: bool,
}

fn default_min_gap_factor() -> f64 {
    3.0
}

/// Maximum tooth height-to-width ratio before the required delay is spread over more teeth.
const MAX_TOOTH_ASPECT: f64 = 1.0;

impl Default for TuneConfig {
    fn default() -> Self {
        Self {
            net_patterns: Vec::new(),
            skew_group: None,
            target_length_mm: None,
            max_amplitude_mm: 3.0,
            pitch_mm: 0.60,
            min_gap_factor: default_min_gap_factor(),
            exact: false,
        }
    }
}

/// Before/after routed length measurement for a tuned net.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct NetLengthEntry {
    pub net: String,
    pub before_mm: f64,
    pub after_mm: f64,
    pub target_mm: f64,
}

/// Report returned by `tune_lengths`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TuneReport {
    pub entries: Vec<NetLengthEntry>,
    pub max_skew_after_mm: f64,
    pub diagnostics: Vec<Diagnostic>,
}

/// Insert clean octilinear serpentine/trombone meanders along straight unlocked track segments
/// to match routed net lengths to `target_length_mm` (or the longest net in the group),
/// then check `max_lengths`, `skew_groups`, and `diffpairs` constraints.
pub fn tune_lengths(board: &mut BoardState, cfg: &TuneConfig) -> Result<TuneReport, RouteError> {
    let target_nets: Vec<String> = if let Some(sg_name) = &cfg.skew_group {
        let Some(sg) = board
            .rules
            .skew_groups
            .iter()
            .find(|g| &g.name == sg_name)
            .cloned()
        else {
            return Err(RouteError::InvalidArgument(format!(
                "Skew group '{sg_name}' not found in board.rules.skew_groups"
            )));
        };
        let nets = board.select_nets(&sg.nets);
        if nets.is_empty() {
            return Err(RouteError::net_not_found(sg.nets.join(",")));
        }
        nets
    } else {
        let nets = board.select_nets(&cfg.net_patterns);
        if nets.is_empty() {
            return Err(RouteError::net_not_found(cfg.net_patterns.join(",")));
        }
        nets
    };

    // First coalesce any collinear unlocked segments on the target nets so straight runs are maximal.
    for net_name in &target_nets {
        coalesce_unlocked_net_segments(board, net_name);
    }

    let before_lengths: Vec<f64> = target_nets
        .iter()
        .map(|n| board.net_connectivity(n).total_routed_length_mm)
        .collect();

    let max_before = before_lengths.iter().copied().fold(0.0_f64, f64::max);

    // Skew tolerance band: unless `exact`, nets already within the governing skew group's
    // `max_skew_mm` of the longest net are left untouched, and short nets are tuned only to the
    // middle of the band rather than all the way to the longest net.
    let band_skew = if cfg.exact || cfg.target_length_mm.is_some() {
        None
    } else {
        governing_skew_mm(board, &target_nets, cfg.skew_group.as_deref())
    };
    let (target_mm, accept_from_mm, min_ok_mm) = match band_skew {
        Some(skew) if skew > 0.0 => {
            let t = round4(max_before - 0.5 * skew);
            let min_ok = round4((max_before - skew + 0.005).min(t));
            (t, round4(max_before - 0.85 * skew), Some(min_ok))
        }
        _ => {
            let t = round4(cfg.target_length_mm.unwrap_or(max_before));
            (t, t - 0.005, None)
        }
    };
    let mut diagnostics_extra: Vec<Diagnostic> = Vec::new();

    let outline = CachedOutline::from_board_outline(&board.outline);
    let all_pads = board.world_pads();
    let net_clr_map = build_net_clearance_map(board);

    let tol = 0.005;
    for (ni, net_name) in target_nets.iter().enumerate() {
        let mut current_len = before_lengths[ni];
        if current_len >= accept_from_mm {
            continue;
        }
        let Some(net_def) = board.find_net(net_name).cloned() else {
            continue;
        };
        let net_clr = board.rules.effective_clearance(&net_def);

        // Try inserting meanders on the net's longest straight unlocked segments until delta is met.
        let mut tried_ids: BTreeSet<String> = BTreeSet::new();
        let mut rejected_ids: Vec<String> = Vec::new();
        while current_len < target_mm - tol {
            let needed = target_mm - current_len;

            // Find longest eligible unlocked straight segment not yet meandered
            let candidate_idx = board
                .tracks
                .iter()
                .enumerate()
                .filter(|(_, s)| {
                    s.net == *net_name
                        && !s.locked
                        && !tried_ids.contains(&s.id)
                        && s.length_mm() >= 0.8
                        && s.is_octilinear()
                })
                .max_by(|(_, a), (_, b)| {
                    a.length_mm()
                        .partial_cmp(&b.length_mm())
                        .unwrap_or(std::cmp::Ordering::Equal)
                })
                .map(|(idx, _)| idx);

            let Some(seg_idx) = candidate_idx else {
                let locked_any = board.tracks.iter().any(|t| t.net == *net_name && t.locked);
                let unlocked_any = board.tracks.iter().any(|t| t.net == *net_name && !t.locked);
                if locked_any && !unlocked_any {
                    diagnostics_extra.push(
                        Diagnostic::warning(
                            codes::LENGTH_LIMIT_EXCEEDED,
                            format!(
                                "Net '{net_name}' could not be tuned: all of its track segments are locked (run 'route-unlock' first); length {current_len:.3} mm vs target {target_mm:.3} mm"
                            ),
                        )
                        .with_nets([net_name.clone()]),
                    );
                }
                break;
            };
            let orig_seg = board.tracks[seg_idx].clone();
            tried_ids.insert(orig_seg.id.clone());

            if let Some(replacement_pts) = build_clean_meander_for_segment(
                board,
                &outline,
                &all_pads,
                &net_clr_map,
                &orig_seg,
                seg_idx,
                net_clr,
                needed,
                cfg.max_amplitude_mm,
                cfg.pitch_mm,
                cfg.min_gap_factor,
            ) {
                let new_segs = points_to_meander_segments(&orig_seg, &replacement_pts);
                for ns in &new_segs {
                    tried_ids.insert(ns.id.clone());
                }
                board.tracks.splice(seg_idx..=seg_idx, new_segs);
                current_len = board.net_connectivity(net_name).total_routed_length_mm;
            } else {
                rejected_ids.push(orig_seg.id);
            }
        }

        // Fallback: if the mid-band target could not fit on remaining short/constrained segments
        // and the net still violates `max_skew_mm`, retry those untouched segments with just the
        // minimum delta needed to clear the skew floor so a gentler V-jog can succeed.
        if let Some(min_ok) = min_ok_mm {
            let mut fallback_remaining: BTreeSet<String> = rejected_ids.into_iter().collect();
            while current_len < min_ok - 0.001 && !fallback_remaining.is_empty() {
                let needed = min_ok - current_len;
                let Some(seg_idx) = board
                    .tracks
                    .iter()
                    .enumerate()
                    .filter(|(_, s)| {
                        s.net == *net_name
                            && !s.locked
                            && fallback_remaining.contains(&s.id)
                            && s.length_mm() >= 0.8
                            && s.is_octilinear()
                    })
                    .max_by(|(_, a), (_, b)| {
                        a.length_mm()
                            .partial_cmp(&b.length_mm())
                            .unwrap_or(std::cmp::Ordering::Equal)
                    })
                    .map(|(idx, _)| idx)
                else {
                    break;
                };
                let orig_seg = board.tracks[seg_idx].clone();
                fallback_remaining.remove(&orig_seg.id);

                if let Some(replacement_pts) = build_clean_meander_for_segment(
                    board,
                    &outline,
                    &all_pads,
                    &net_clr_map,
                    &orig_seg,
                    seg_idx,
                    net_clr,
                    needed,
                    cfg.max_amplitude_mm,
                    cfg.pitch_mm,
                    cfg.min_gap_factor,
                ) {
                    let new_segs = points_to_meander_segments(&orig_seg, &replacement_pts);
                    board.tracks.splice(seg_idx..=seg_idx, new_segs);
                    current_len = board.net_connectivity(net_name).total_routed_length_mm;
                }
            }
        }
    }

    let mut entries = Vec::with_capacity(target_nets.len());
    for (ni, net_name) in target_nets.iter().enumerate() {
        let after_mm = board.net_connectivity(net_name).total_routed_length_mm;
        entries.push(NetLengthEntry {
            net: net_name.clone(),
            before_mm: round4(before_lengths[ni]),
            after_mm: round4(after_mm),
            target_mm,
        });
    }

    let max_skew_after_mm = if entries.len() >= 2 {
        let min_a = entries
            .iter()
            .map(|e| e.after_mm)
            .fold(f64::INFINITY, f64::min);
        let max_a = entries
            .iter()
            .map(|e| e.after_mm)
            .fold(f64::NEG_INFINITY, f64::max);
        round4((max_a - min_a).max(0.0))
    } else {
        0.0
    };

    let mut diagnostics = collect_length_and_skew_diagnostics(board, &target_nets, cfg);
    diagnostics.extend(diagnostics_extra);

    Ok(TuneReport {
        entries,
        max_skew_after_mm,
        diagnostics,
    })
}

/// `max_skew_mm` of the skew group governing `nets`: the explicitly requested group, or the
/// single board skew group that contains every target net.
fn governing_skew_mm(board: &BoardState, nets: &[String], explicit: Option<&str>) -> Option<f64> {
    if let Some(name) = explicit {
        return board
            .rules
            .skew_groups
            .iter()
            .find(|g| g.name == name)
            .map(|g| g.max_skew_mm);
    }
    board
        .rules
        .skew_groups
        .iter()
        .filter(|g| {
            let members = board.select_nets(&g.nets);
            nets.iter().all(|n| members.contains(n))
        })
        .map(|g| g.max_skew_mm)
        .reduce(f64::min)
}

fn coalesce_unlocked_net_segments(board: &mut BoardState, net_name: &str) {
    loop {
        let mut merge_pair: Option<(usize, usize, Point2D, Point2D)> = None;
        'outer: for i in 0..board.tracks.len() {
            let a = &board.tracks[i];
            if a.net != net_name || a.locked {
                continue;
            }
            for j in (i + 1)..board.tracks.len() {
                let b = &board.tracks[j];
                if b.net != net_name
                    || b.locked
                    || a.layer != b.layer
                    || (a.width_mm - b.width_mm).abs() > 1e-4
                    || a.provenance != b.provenance
                {
                    continue;
                }
                let candidates = [
                    (a.end.dist(b.start) <= 1e-4, a.start, b.end, a.end),
                    (a.end.dist(b.end) <= 1e-4, a.start, b.start, a.end),
                    (a.start.dist(b.start) <= 1e-4, b.end, a.end, a.start),
                    (a.start.dist(b.end) <= 1e-4, b.start, a.end, a.start),
                ];
                for (connected, p0, p2, joint) in candidates {
                    if !connected {
                        continue;
                    }
                    // Do not merge across a same-net T-junction or via at `joint`
                    let has_via_at_joint = board
                        .vias
                        .iter()
                        .any(|v| v.net == net_name && v.at.dist(joint) <= 1e-3);
                    if has_via_at_joint {
                        continue;
                    }
                    let v1 = Point2D::new(joint.u - p0.u, joint.v - p0.v);
                    let v2 = Point2D::new(p2.u - joint.u, p2.v - joint.v);
                    let l1 = v1.u.hypot(v1.v);
                    let l2 = v2.u.hypot(v2.v);
                    if l1 <= 1e-6 || l2 <= 1e-6 {
                        continue;
                    }
                    let cross = (v1.u * v2.v - v1.v * v2.u).abs() / (l1 * l2);
                    let dot = (v1.u * v2.u + v1.v * v2.v) / (l1 * l2);
                    if cross <= 1e-4 && dot > 0.999 && is_octilinear(p0, p2, 1e-3) {
                        merge_pair = Some((i, j, p0, p2));
                        break 'outer;
                    }
                }
            }
        }

        if let Some((i, j, p0, p2)) = merge_pair {
            board.tracks[i].start = p0.round4();
            board.tracks[i].end = p2.round4();
            board.tracks.remove(j);
        } else {
            break;
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn build_clean_meander_for_segment(
    board: &BoardState,
    outline: &CachedOutline,
    all_pads: &[WorldPad],
    net_clr_map: &HashMap<String, f64>,
    seg: &TrackSegment,
    seg_idx: usize,
    net_clr: f64,
    needed_delta: f64,
    max_amplitude_mm: f64,
    pitch_cfg_mm: f64,
    min_gap_factor: f64,
) -> Option<Vec<Point2D>> {
    let total_len = seg.length_mm();
    let base_margin = if total_len > 6.0 {
        1.50
    } else {
        (0.25_f64).min(total_len * 0.12)
    };
    let end_margin = base_margin;
    let usable_span = total_len - 2.0 * end_margin;
    if usable_span < 0.30 {
        return None;
    }

    let tu = (seg.end.u - seg.start.u) / total_len;
    let tv = (seg.end.v - seg.start.v) / total_len;
    let nu = -tv;
    let nv = tu;

    let to_world = |s: f64, y: f64| -> Point2D {
        Point2D::new(
            round4(seg.start.u + s * tu + y * nu),
            round4(seg.start.v + s * tv + y * nv),
        )
    };

    // Minimum centerline separation between opposing meander legs: at least `min_gap_factor`
    // track widths of copper-to-copper gap (3W default) to limit self-coupling.
    let min_leg_sep =
        (seg.width_mm * (1.0 + min_gap_factor.max(0.0))).max(seg.width_mm + net_clr + 0.04);
    let tooth_half_pitch = pitch_cfg_mm.max(min_leg_sep);

    // Probe both lateral sides (+1.0 and -1.0) and also try smaller amplitudes to pick the cleanest fit
    let mut best_pts: Option<(f64, Vec<Point2D>)> = None;

    for side in [1.0_f64, -1.0_f64] {
        // Case 1: Small delta -> single 45-degree trapezoid bump
        // `(s0, 0) -> (s0 + h, side*h) -> (s0 + h + f, side*h) -> (s0 + 2h + f, 0)`.
        // Every corner turns 45 degrees (no 90-degree apex); added length is `2 * (SQRT_2 - 1) * h`.
        let h_vjog = needed_delta / (2.0 * (SQRT_2 - 1.0));
        let flat = min_leg_sep;
        if h_vjog > 0.002
            && h_vjog <= max_amplitude_mm.min(1.5)
            && 2.0 * h_vjog + flat <= usable_span
        {
            let s0 = end_margin + (usable_span - 2.0 * h_vjog - flat) * 0.5;
            let pts = vec![
                seg.start.round4(),
                to_world(s0, 0.0),
                to_world(s0 + h_vjog, side * h_vjog),
                to_world(s0 + h_vjog + flat, side * h_vjog),
                to_world(s0 + 2.0 * h_vjog + flat, 0.0),
                seg.end.round4(),
            ];
            if validate_meander_polyline(
                board,
                outline,
                all_pads,
                net_clr_map,
                seg,
                seg_idx,
                net_clr,
                &pts,
            ) {
                return Some(pts);
            } else {
                let _ = h_vjog;
            }
        }

        // Case 2: Multi-tooth 45°-chamfered trombone waves
        // Tooth geometry:
        // Chamfer `c`, tooth axial width `w_tooth = max(tooth_half_pitch, min_leg_sep + 2*c, 4*c)`,
        // gap between teeth `g_sep = max(tooth_half_pitch, min_leg_sep - 2*c)`.
        // 45-degree chamfered teeth only: unchamfered 90-degree hairpins are never generated.
        let c_nom = (0.15_f64).min(min_leg_sep * 0.35).max(seg.width_mm * 0.5);
        for &c in &[c_nom] {
            let w_tooth = tooth_half_pitch
                .max(min_leg_sep + 2.0 * c)
                .max(4.0 * c + 0.05);
            let g_sep = (min_leg_sep - 2.0 * c)
                .max(0.08)
                .max(tooth_half_pitch - 2.0 * c);
            let k_max = ((usable_span + g_sep) / (w_tooth + g_sep)).floor() as usize;
            if k_max == 0 {
                continue;
            }

            // Find maximum clean amplitude on this side (stepping down from max_amplitude_mm)
            let mut max_clean_h = 0.0_f64;
            let steps = 20usize;
            for step in (1..=steps).rev() {
                let h_try = max_amplitude_mm * (step as f64 / steps as f64);
                if h_try < 2.0 * c + 0.02 {
                    continue;
                }
                let probe_pts = build_trombone_points(
                    seg.start,
                    seg.end,
                    &to_world,
                    end_margin,
                    usable_span,
                    k_max,
                    w_tooth,
                    g_sep,
                    c,
                    h_try,
                    side,
                );
                if validate_meander_polyline(
                    board,
                    outline,
                    all_pads,
                    net_clr_map,
                    seg,
                    seg_idx,
                    net_clr,
                    &probe_pts,
                ) {
                    max_clean_h = h_try;
                    break;
                }
            }

            if max_clean_h < 2.0 * c + 0.02 {
                continue;
            }

            let max_per_tooth = 2.0 * max_clean_h - 4.0 * (2.0 - SQRT_2) * c;
            if max_per_tooth <= 1e-4 {
                continue;
            }

            // Pick the smallest tooth count that supplies `needed_delta` while keeping each tooth's
            // height within MAX_TOOTH_ASPECT x its width, spreading delay over gentler waves.
            let k_min = ((needed_delta / max_per_tooth).ceil() as usize).clamp(1, k_max);
            let h_cap = (MAX_TOOTH_ASPECT * w_tooth).max(2.0 * c + 0.05);
            let mut k_needed = k_max;
            for k in k_min..=k_max {
                let dpt = needed_delta / (k as f64);
                let h = (dpt + 4.0 * (2.0 - SQRT_2) * c) * 0.5;
                if h <= h_cap {
                    k_needed = k;
                    break;
                }
            }
            let delta_per_tooth = (needed_delta / (k_needed as f64)).min(max_per_tooth);
            let h_exact = (delta_per_tooth + 4.0 * (2.0 - SQRT_2) * c) * 0.5;
            if h_exact < 2.0 * c + 0.005 {
                continue;
            }

            let candidate_pts = build_trombone_points(
                seg.start,
                seg.end,
                &to_world,
                end_margin,
                usable_span,
                k_needed,
                w_tooth,
                g_sep,
                c,
                h_exact,
                side,
            );
            if validate_meander_polyline(
                board,
                outline,
                all_pads,
                net_clr_map,
                seg,
                seg_idx,
                net_clr,
                &candidate_pts,
            ) {
                let added = polyline_length(&candidate_pts) - total_len;
                if added > 1e-3 {
                    let err = (added - needed_delta).abs();
                    if err <= 0.01 {
                        return Some(candidate_pts);
                    }
                    if best_pts
                        .as_ref()
                        .is_none_or(|(best_added, _)| added > *best_added)
                    {
                        best_pts = Some((added, candidate_pts));
                    }
                }
            }
        }
    }

    best_pts.map(|(_, pts)| pts)
}

#[allow(clippy::too_many_arguments)]
fn build_trombone_points(
    seg_start: Point2D,
    seg_end: Point2D,
    to_world: &dyn Fn(f64, f64) -> Point2D,
    end_margin: f64,
    usable_span: f64,
    k_teeth: usize,
    w_tooth: f64,
    g_sep: f64,
    c: f64,
    h: f64,
    side: f64,
) -> Vec<Point2D> {
    let total_train = (k_teeth as f64) * w_tooth + ((k_teeth - 1) as f64) * g_sep;
    let s_base = end_margin + (usable_span - total_train).max(0.0) * 0.5;

    let mut pts = Vec::with_capacity(k_teeth * 7 + 4);
    pts.push(seg_start.round4());

    for idx in 0..k_teeth {
        let s = s_base + (idx as f64) * (w_tooth + g_sep);
        push_if_distinct(&mut pts, to_world(s, 0.0));
        if c > 1e-5 {
            push_if_distinct(&mut pts, to_world(s + c, side * c));
            push_if_distinct(&mut pts, to_world(s + c, side * (h - c)));
            push_if_distinct(&mut pts, to_world(s + 2.0 * c, side * h));
            push_if_distinct(&mut pts, to_world(s + w_tooth - 2.0 * c, side * h));
            push_if_distinct(&mut pts, to_world(s + w_tooth - c, side * (h - c)));
            push_if_distinct(&mut pts, to_world(s + w_tooth - c, side * c));
        } else {
            push_if_distinct(&mut pts, to_world(s, side * h));
            push_if_distinct(&mut pts, to_world(s + w_tooth, side * h));
        }
        push_if_distinct(&mut pts, to_world(s + w_tooth, 0.0));
    }

    push_if_distinct(&mut pts, seg_end.round4());
    pts
}

fn push_if_distinct(pts: &mut Vec<Point2D>, pt: Point2D) {
    if pts.last().is_none_or(|last| last.dist(pt) > 1e-5) {
        pts.push(pt);
    }
}

fn polyline_length(pts: &[Point2D]) -> f64 {
    pts.windows(2).map(|w| w[0].dist(w[1])).sum()
}

#[allow(clippy::too_many_arguments)]
fn validate_meander_polyline(
    board: &BoardState,
    outline: &CachedOutline,
    all_pads: &[WorldPad],
    net_clr_map: &HashMap<String, f64>,
    orig_seg: &TrackSegment,
    orig_seg_idx: usize,
    net_clr: f64,
    pts: &[Point2D],
) -> bool {
    if pts.len() < 2 {
        return false;
    }
    let self_req = orig_seg.width_mm + net_clr;

    for (i, w) in pts.windows(2).enumerate() {
        let a = w[0];
        let b = w[1];
        if a.dist(b) <= 1e-5 {
            continue;
        }
        if !is_octilinear(a, b, 1e-3) {
            return false;
        }
        if !is_track_segment_clean(
            board,
            outline,
            all_pads,
            net_clr_map,
            &orig_seg.net,
            net_clr,
            &orig_seg.layer,
            a,
            b,
            orig_seg.width_mm,
        ) {
            return false;
        }

        // Non-adjacent self-clearance within the meander polyline
        if i >= 2 {
            for j in 0..(i - 1) {
                let p0 = pts[j];
                let p1 = pts[j + 1];
                // Immediate 2-step 45° corner neighbors `(j = i - 2)` across a short chamfer `c`
                // can have `c * sqrt(2)` or `2 * c` separation if turning 90°; check true opposing legs:
                if i == j + 2 {
                    let v0 = Point2D::new(p1.u - p0.u, p1.v - p0.v);
                    let v2 = Point2D::new(b.u - a.u, b.v - a.v);
                    // Only flag if antiparallel (folding back within self_req)
                    if v0.u * v2.u + v0.v * v2.v < -1e-6
                        && segment_to_segment_distance(a, b, p0, p1) < self_req - 1e-4
                    {
                        return false;
                    }
                } else if segment_to_segment_distance(a, b, p0, p1) < self_req - 1e-4 {
                    return false;
                }
            }
        }

        // Avoid folding newly displaced meander legs over OTHER existing segments of the same net.
        // Sub-segments lying strictly on `orig_seg` itself (the unchanged lead-in/lead-out tails)
        // cannot introduce any new proximity to existing same-net corners/chamfers.
        let on_orig_seg = point_to_segment_distance(a, orig_seg.start, orig_seg.end) < 1e-4
            && point_to_segment_distance(b, orig_seg.start, orig_seg.end) < 1e-4;
        if !on_orig_seg {
            for (idx, other) in board.tracks.iter().enumerate() {
                if idx == orig_seg_idx || other.net != orig_seg.net || other.layer != orig_seg.layer
                {
                    continue;
                }
                if segment_to_segment_distance(a, b, other.start, other.end)
                    < (orig_seg.width_mm + other.width_mm) * 0.5 + net_clr - 1e-4
                {
                    return false;
                }
            }
        }
    }

    true
}

fn points_to_meander_segments(orig: &TrackSegment, pts: &[Point2D]) -> Vec<TrackSegment> {
    let mut out = Vec::with_capacity(pts.len().saturating_sub(1));
    for (idx, w) in pts.windows(2).enumerate() {
        if w[0].dist(w[1]) <= 1e-5 {
            continue;
        }
        let id = deterministic_uuid(&[
            "tune",
            &orig.net,
            &orig.id,
            &idx.to_string(),
            &format!("{:.4},{:.4}->{:.4},{:.4}", w[0].u, w[0].v, w[1].u, w[1].v),
        ]);
        out.push(TrackSegment {
            id,
            net: orig.net.clone(),
            layer: orig.layer.clone(),
            width_mm: orig.width_mm,
            start: w[0].round4(),
            end: w[1].round4(),
            provenance: orig.provenance.clone(),
            locked: orig.locked,
        });
    }
    out
}

fn collect_length_and_skew_diagnostics(
    board: &BoardState,
    tuned_nets: &[String],
    cfg: &TuneConfig,
) -> Vec<Diagnostic> {
    let tuned_set: BTreeSet<&str> = tuned_nets.iter().map(String::as_str).collect();
    let mut diags = Vec::new();

    // 1.Check `board.rules.max_lengths`
    for ml in &board.rules.max_lengths {
        let group_nets = board.select_nets(&ml.nets);
        for net_name in group_nets {
            if !tuned_set.contains(net_name.as_str()) {
                continue;
            }
            let len = board.net_connectivity(&net_name).total_routed_length_mm;
            if ml.max_length_mm > 0.0
                && ml.max_length_mm < 100_000.0
                && len > ml.max_length_mm + 1e-4
            {
                diags.push(
                    Diagnostic::error(
                        codes::LENGTH_LIMIT_EXCEEDED,
                        format!(
                            "Net '{net_name}' routed length {len:.3} mm exceeds max_length '{}' limit {:.3} mm",
                            ml.name, ml.max_length_mm
                        ),
                    )
                    .with_nets([net_name.clone()]),
                );
            }
            if let Some(min_mm) = ml.min_length_mm {
                if len + 1e-4 < min_mm {
                    diags.push(
                        Diagnostic::error(
                            codes::LENGTH_LIMIT_EXCEEDED,
                            format!(
                                "Net '{net_name}' routed length {len:.3} mm is below min_length '{}' limit {:.3} mm",
                                ml.name, min_mm
                            ),
                        )
                        .with_nets([net_name]),
                    );
                }
            }
        }
    }

    // 2. Check `board.rules.skew_groups`
    for sg in &board.rules.skew_groups {
        let sg_nets = board.select_nets(&sg.nets);
        let relevant = cfg.skew_group.as_deref() == Some(sg.name.as_str())
            || sg_nets.iter().any(|n| tuned_set.contains(n.as_str()));
        if !relevant || sg_nets.len() < 2 {
            continue;
        }
        let lengths: Vec<f64> = sg_nets
            .iter()
            .map(|n| board.net_connectivity(n).total_routed_length_mm)
            .collect();
        let min_l = lengths.iter().copied().fold(f64::INFINITY, f64::min);
        let max_l = lengths.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        let skew = max_l - min_l;
        if skew > sg.max_skew_mm + 1e-4 {
            diags.push(
                Diagnostic::error(
                    codes::LENGTH_LIMIT_EXCEEDED,
                    format!(
                        "Skew group '{}' spread {skew:.3} mm exceeds max_skew_mm {:.3} mm",
                        sg.name, sg.max_skew_mm
                    ),
                )
                .with_nets(sg_nets),
            );
        }
    }

    // 3. Check `board.rules.diffpairs`
    for dp in &board.rules.diffpairs {
        if !tuned_set.contains(dp.pos_net.as_str()) && !tuned_set.contains(dp.neg_net.as_str()) {
            continue;
        }
        let lp = board.net_connectivity(&dp.pos_net).total_routed_length_mm;
        let ln = board.net_connectivity(&dp.neg_net).total_routed_length_mm;
        let skew = (lp - ln).abs();
        if skew > dp.max_skew_mm + 1e-4 {
            diags.push(
                Diagnostic::error(
                    codes::DIFFPAIR_SKEW_EXCEEDED,
                    format!(
                        "Differential pair '{}' ({}/{}) skew {skew:.3} mm exceeds max_skew_mm {:.3} mm",
                        dp.name, dp.pos_net, dp.neg_net, dp.max_skew_mm
                    ),
                )
                .with_nets([dp.pos_net.clone(), dp.neg_net.clone()]),
            );
        }
    }

    diags
}
