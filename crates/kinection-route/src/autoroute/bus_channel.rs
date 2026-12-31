//! Global 2-layer orthogonal channel ordering stage for fine-pitch permuted buses (#31).
//!
//! Detects groups of `>= 4` two-terminal signal nets departing from a fine-pitch SMD pin row
//! toward an opposing target bank across a shared channel, computes a collision-free 45-degree
//! trombone fanout apron on `F.Cu`, solves the Vertical Constraint Graph (VCG) + Left-Edge
//! horizontal trunk packing on `B.Cu`, and verifies every generated track and via against fixed
//! obstacles and peer solutions before seeding PathFinder negotiation.

use super::embed::ContinuousRouteEnv;
use super::portal_graph::is_via_site_allowed_for_job;
use super::{AutoRouteConfig, RouteJob, RoutedSolution};
use crate::geom_util::{coalesce_collinear_octilinear, copper_sets_conflict};
use kinection_model::{
    deterministic_uuid, round4, PadKind, Point2D, Provenance, Rect2D, TrackSegment, Via, WorldPad,
};
use std::collections::{BTreeMap, BTreeSet};

#[derive(Clone)]
struct BusNetItem {
    job_idx: usize,
    src_pad: WorldPad,
    tgt_pad: WorldPad,
    xs: f64,
    ys: f64,
    xt: f64,
    yt: f64,
}

/// Detect fine-pitch permuted buses among unrouted 2-terminal jobs and pre-seed conflict-free
/// 2-layer channel solutions into `solutions`. Returns the number of bus nets cleanly seeded.
pub(super) fn pre_route_permuted_bus_channels(
    env: &ContinuousRouteEnv<'_>,
    jobs: &[RouteJob],
    solutions: &mut [Option<RoutedSolution>],
    fixed_infeasible: &[bool],
    cfg: &AutoRouteConfig,
    provenance: &Provenance,
) -> usize {
    if env.pgraph.layers.len() < 2 || jobs.len() < 4 {
        return 0;
    }
    let f_idx = 0usize;
    let b_idx = 1usize;
    let f_name = &env.pgraph.layers[f_idx].layer_name;
    let b_name = &env.pgraph.layers[b_idx].layer_name;

    // 1. Identify fine-pitch SMD pads (`<= 0.85 mm` pitch) and their cardinal outward row normals.
    let mut pad_outward: BTreeMap<(String, String), ((f64, f64), f64)> = BTreeMap::new();
    for pad in env.all_pads {
        if pad.kind != PadKind::Smd || !pad.copper_layers.contains(f_name) {
            continue;
        }
        let pitch = env
            .all_pads
            .iter()
            .filter(|o| {
                o.component_path == pad.component_path
                    && o.pad_number != pad.pad_number
                    && o.kind == PadKind::Smd
                    && o.copper_layers.contains(f_name)
            })
            .map(|o| o.center.dist(pad.center))
            .filter(|&d| d > 1e-3)
            .fold(f64::INFINITY, f64::min);
        if !pitch.is_finite() || pitch > 0.85 + 1e-6 {
            continue;
        }
        let Some(comp) = env.board.find_component(&pad.component_path) else {
            continue;
        };
        let Some(pl) = comp.placement else {
            continue;
        };
        let rad = pad.angle_deg.to_radians();
        let (sn, cs) = rad.sin_cos();
        let mut axis = if pad.size_w >= pad.size_h {
            (cs, sn)
        } else {
            (-sn, cs)
        };
        let to_pad = (pad.center.u - pl.u, pad.center.v - pl.v);
        if to_pad.0 * axis.0 + to_pad.1 * axis.1 < 0.0 {
            axis = (-axis.0, -axis.1);
        }
        // Require strictly cardinal outward axis (`±U` or `±V`) so local channel stays octilinear!
        let snapped = if axis.0.abs() >= 0.96 {
            (axis.0.signum(), 0.0)
        } else if axis.1.abs() >= 0.96 {
            (0.0, axis.1.signum())
        } else {
            continue;
        };
        pad_outward.insert(
            (pad.component_path.clone(), pad.pad_number.clone()),
            (snapped, pitch),
        );
    }

    // 2. Group unrouted 2-pad signal jobs sharing `(source_component, cardinal_axis)` with forward targets.
    type GroupKey = (String, i8, i8);
    type GroupEntry = (usize, WorldPad, WorldPad, (f64, f64));
    let mut groups: BTreeMap<GroupKey, Vec<GroupEntry>> = BTreeMap::new();

    for (ji, job) in jobs.iter().enumerate() {
        if solutions[ji].is_some()
            || fixed_infeasible[ji]
            || job.pad_clusters.len() != 2
            || job.pads.len() != 2
            || job.skew_slack_mm > 0.0
        {
            continue;
        }
        // Skip nets with an explicit layer-forbidding corridor (let PathFinder respect the user corridor).
        if env.board.corridor_for_net(&job.net).is_some() {
            continue;
        }
        let p0 = &job.pads[0];
        let p1 = &job.pads[1];
        if !p0.copper_layers.contains(f_name) || !p1.copper_layers.contains(f_name) {
            continue;
        }
        if p0.component_path == p1.component_path {
            continue;
        }

        // Prefer the finer-pitch endpoint as source row when both endpoints are fine-pitch.
        let mut best_src: Option<(WorldPad, WorldPad, (f64, f64), f64)> = None;
        for (src, tgt) in [(p0, p1), (p1, p0)] {
            if let Some(&(n_hat, pitch)) =
                pad_outward.get(&(src.component_path.clone(), src.pad_number.clone()))
            {
                let forward = (tgt.center.u - src.center.u) * n_hat.0
                    + (tgt.center.v - src.center.v) * n_hat.1;
                if forward >= 3.5 && best_src.as_ref().is_none_or(|b| pitch + 1e-4 < b.3) {
                    best_src = Some((src.clone(), tgt.clone(), n_hat, pitch));
                }
            }
        }
        if let Some((src, tgt, n_hat, _)) = best_src {
            let key = (
                src.component_path.clone(),
                n_hat.0.round() as i8,
                n_hat.1.round() as i8,
            );
            groups.entry(key).or_default().push((ji, src, tgt, n_hat));
        }
    }

    let mut total_seeded = 0usize;

    for ((_src_comp, nx_i, ny_i), raw_items) in groups {
        if raw_items.len() < 4 {
            continue;
        }
        let n_hat = (nx_i as f64, ny_i as f64);
        let u_hat = (-n_hat.1, n_hat.0);

        // Anchor local channel frame `(x, y)` at mean source pin position
        let inv_n = 1.0 / (raw_items.len() as f64);
        let origin = Point2D::new(
            raw_items.iter().map(|it| it.1.center.u).sum::<f64>() * inv_n,
            raw_items.iter().map(|it| it.1.center.v).sum::<f64>() * inv_n,
        );
        let to_local = |pt: Point2D| -> (f64, f64) {
            let du = pt.u - origin.u;
            let dv = pt.v - origin.v;
            (du * u_hat.0 + dv * u_hat.1, du * n_hat.0 + dv * n_hat.1)
        };
        let to_world = |x: f64, y: f64| -> Point2D {
            Point2D::new(
                origin.u + x * u_hat.0 + y * n_hat.0,
                origin.v + x * u_hat.1 + y * n_hat.1,
            )
            .round4()
        };

        let mut items: Vec<BusNetItem> = raw_items
            .into_iter()
            .map(|(job_idx, src_pad, tgt_pad, _)| {
                let (xs, ys) = to_local(src_pad.center);
                let (xt, yt) = to_local(tgt_pad.center);
                BusNetItem {
                    job_idx,
                    src_pad,
                    tgt_pad,
                    xs,
                    ys,
                    xt,
                    yt,
                }
            })
            .collect();

        // Keep only coherent single-row source pins (`ys` span <= 0.35 mm)
        let ys_min = items.iter().map(|it| it.ys).fold(f64::INFINITY, f64::min);
        let ys_max = items
            .iter()
            .map(|it| it.ys)
            .fold(f64::NEG_INFINITY, f64::max);
        if ys_max - ys_min > 0.35 {
            continue;
        }

        // Require at least 1 permutation crossing among endpoints so monotonic planar buses
        // stay on F.Cu with 0 vias via River-Routing rather than introducing unnecessary vias!
        items.sort_by(|a, b| {
            a.xs.total_cmp(&b.xs)
                .then_with(|| a.job_idx.cmp(&b.job_idx))
        });
        let mut has_crossing = false;
        'cross_chk: for a in 0..items.len() {
            for b in (a + 1)..items.len() {
                if items[a].xt > items[b].xt + 0.05 {
                    has_crossing = true;
                    break 'cross_chk;
                }
            }
        }
        if !has_crossing {
            continue;
        }

        let k_len = items.len();
        let max_w = items
            .iter()
            .map(|it| jobs[it.job_idx].width_mm)
            .fold(0.0_f64, f64::max);
        let max_clr = items
            .iter()
            .map(|it| jobs[it.job_idx].clearance_mm)
            .fold(0.0_f64, f64::max);
        let max_via_d = items
            .iter()
            .map(|it| jobs[it.job_idx].via_diam_mm)
            .fold(0.0_f64, f64::max);

        let col_pitch = (max_via_d * 0.5 + max_w * 0.5 + max_clr + 0.08)
            .max((max_w + max_clr + 0.06) * std::f64::consts::SQRT_2);
        let row_pitch = (max_via_d + max_clr + 0.10).max(max_w + max_clr + 0.10);
        let via_guard = max_via_d + max_clr + 0.12;

        // Compute target column coordinates (`tgt_col_x`)
        let mut tgt_order: Vec<usize> = (0..k_len).collect();
        tgt_order.sort_by(|&a, &b| items[a].xt.total_cmp(&items[b].xt));
        let min_tgt_gap = tgt_order
            .windows(2)
            .map(|w| items[w[1]].xt - items[w[0]].xt)
            .fold(f64::INFINITY, f64::min);
        let mut tgt_col_x = vec![0.0; k_len];
        let mut max_dx_tgt = 0.0_f64;
        if min_tgt_gap >= col_pitch - 1e-4 {
            for k in 0..k_len {
                tgt_col_x[k] = items[k].xt;
            }
        } else {
            let mid_xt = items.iter().map(|it| it.xt).sum::<f64>() / (k_len as f64);
            for (rank, &k) in tgt_order.iter().enumerate() {
                let cx = mid_xt + ((rank as f64) - ((k_len - 1) as f64) * 0.5) * col_pitch;
                tgt_col_x[k] = cx;
                max_dx_tgt = max_dx_tgt.max((cx - items[k].xt).abs());
            }
        }

        // Compute source column coordinates (`src_col_x`), testing 3 small shifts to minimize VCG edges!
        let min_src_gap = items
            .windows(2)
            .map(|w| w[1].xs - w[0].xs)
            .fold(f64::INFINITY, f64::min);
        let mid_xs = items.iter().map(|it| it.xs).sum::<f64>() / (k_len as f64);

        let build_src_cols = |shift: f64| -> Vec<f64> {
            if min_src_gap >= col_pitch - 1e-4 && shift.abs() < 1e-6 {
                items.iter().map(|it| it.xs).collect()
            } else {
                (0..k_len)
                    .map(|rank| {
                        mid_xs + shift + ((rank as f64) - ((k_len - 1) as f64) * 0.5) * col_pitch
                    })
                    .collect()
            }
        };

        let count_vcg_conflicts = |scols: &[f64]| -> usize {
            let mut cnt = 0usize;
            for (a, &sx) in scols.iter().enumerate().take(k_len) {
                for (b, &tx) in tgt_col_x.iter().enumerate().take(k_len) {
                    if a != b && (sx - tx).abs() < col_pitch - 1e-4 {
                        cnt += 1;
                    }
                }
            }
            cnt
        };

        let shifts: &[f64] = if min_src_gap >= col_pitch - 1e-4 {
            &[0.0]
        } else {
            &[0.0, 0.5 * col_pitch, -0.5 * col_pitch]
        };
        let src_col_x = shifts
            .iter()
            .map(|&s| build_src_cols(s))
            .min_by_key(|sc| count_vcg_conflicts(sc))
            .unwrap();
        let max_dx_src = (0..k_len)
            .map(|k| (src_col_x[k] - items[k].xs).abs())
            .fold(0.0_f64, f64::max);

        let pad_half_along = |p: &WorldPad| -> f64 {
            let (ew, eh) = p.effective_size();
            if n_hat.0.abs() > 0.5 {
                ew * 0.5
            } else {
                eh * 0.5
            }
        };
        let src_pad_ext = items
            .iter()
            .map(|it| pad_half_along(&it.src_pad))
            .fold(0.35_f64, f64::max);
        let tgt_pad_ext = items
            .iter()
            .map(|it| pad_half_along(&it.tgt_pad))
            .fold(0.35_f64, f64::max);

        let fan_y_start = ys_max + src_pad_ext + 0.28;
        let y_fan_end = if max_dx_src > 1e-4 {
            fan_y_start + max_dx_src + 0.28
        } else {
            fan_y_start
        };
        let yt_min = items.iter().map(|it| it.yt).fold(f64::INFINITY, f64::min);
        let tgt_y_enter = yt_min - tgt_pad_ext - 0.28;
        let y_tgt_fan = if max_dx_tgt > 1e-4 {
            tgt_y_enter - max_dx_tgt - 0.28
        } else {
            tgt_y_enter
        };

        let y_chan_lo = y_fan_end + max_via_d * 0.5 + 0.22;
        let y_chan_hi = y_tgt_fan - max_via_d * 0.5 - 0.22;
        if y_chan_hi < y_chan_lo {
            continue;
        }

        // 3. Build Vertical Constraint Graph (VCG): `a -> b` (`row[a] < row[b]`) whenever
        //    `a`'s source F.Cu column overlaps `b`'s target F.Cu column!
        let mut adj: Vec<Vec<usize>> = vec![Vec::new(); k_len];
        let mut in_deg = vec![0usize; k_len];
        let mut preds: Vec<Vec<usize>> = vec![Vec::new(); k_len];
        for a in 0..k_len {
            for b in 0..k_len {
                if a != b && (src_col_x[a] - tgt_col_x[b]).abs() < col_pitch - 1e-4 {
                    adj[a].push(b);
                    preds[b].push(a);
                    in_deg[b] += 1;
                }
            }
        }

        // Kahn's topological sort with textbook dogleg cycle breaking:
        // Whenever a VCG cycle blocks progress (`min in_deg > 0`), mark one cycle node `k_break`
        // as `dogleg[k_break] = true`. A dogleg net climbs vertically on an outboard bypass column
        // outside all bus columns and returns to `tgt_col_x[k_break]` on a top row strictly above
        // every source via, eliminating ALL incoming VCG edges into `k_break` cleanly!
        let mut topo_order: Vec<usize> = Vec::with_capacity(k_len);
        let mut placed_topo = vec![false; k_len];
        let mut dogleg = vec![false; k_len];
        let all_x_min = src_col_x
            .iter()
            .chain(tgt_col_x.iter())
            .copied()
            .fold(f64::INFINITY, f64::min);
        let all_x_max = src_col_x
            .iter()
            .chain(tgt_col_x.iter())
            .copied()
            .fold(f64::NEG_INFINITY, f64::max);

        while topo_order.len() < k_len {
            let zero_pick = (0..k_len)
                .filter(|&k| !placed_topo[k] && in_deg[k] == 0)
                .min_by(|&a, &b| {
                    src_col_x[a]
                        .min(tgt_col_x[a])
                        .total_cmp(&src_col_x[b].min(tgt_col_x[b]))
                        .then_with(|| a.cmp(&b))
                });
            let pick = if let Some(k) = zero_pick {
                k
            } else {
                // Break VCG cycle: pick unplaced node closest to outer bus edge (min bypass jog)
                let k_break = (0..k_len)
                    .filter(|&k| !placed_topo[k])
                    .min_by(|&a, &b| {
                        let edge_da = (src_col_x[a] - all_x_min)
                            .abs()
                            .min((all_x_max - src_col_x[a]).abs());
                        let edge_db = (src_col_x[b] - all_x_min)
                            .abs()
                            .min((all_x_max - src_col_x[b]).abs());
                        in_deg[a]
                            .cmp(&in_deg[b])
                            .then_with(|| edge_da.total_cmp(&edge_db))
                            .then_with(|| a.cmp(&b))
                    })
                    .unwrap();
                dogleg[k_break] = true;
                in_deg[k_break] = 0;
                k_break
            };
            placed_topo[pick] = true;
            topo_order.push(pick);
            for &nxt in &adj[pick] {
                if !placed_topo[nxt] {
                    in_deg[nxt] = in_deg[nxt].saturating_sub(1);
                }
            }
        }

        // Assign distinct outboard F.Cu bypass columns for any cycle-breaking dogleg nets
        let mut bypass_x = vec![0.0; k_len];
        let mut left_bypass_cnt = 0usize;
        let mut right_bypass_cnt = 0usize;
        for &k in &topo_order {
            if !dogleg[k] {
                continue;
            }
            let d_left = (src_col_x[k] - all_x_min).abs();
            let d_right = (all_x_max - src_col_x[k]).abs();
            if d_left <= d_right {
                left_bypass_cnt += 1;
                bypass_x[k] = all_x_min - (left_bypass_cnt as f64) * col_pitch;
            } else {
                right_bypass_cnt += 1;
                bypass_x[k] = all_x_max + (right_bypass_cnt as f64) * col_pitch;
            }
        }

        // 4. Left-Edge row packing respecting acyclic VCG topological order!
        let mut row_of = vec![0usize; k_len];
        let mut row_hi_of = vec![0usize; k_len];
        let mut row_intervals: Vec<Vec<(f64, f64)>> = Vec::new();
        for &k in &topo_order {
            let min_row = if dogleg[k] {
                0
            } else {
                preds[k].iter().map(|&p| row_of[p] + 1).max().unwrap_or(0)
            };
            let end_x = if dogleg[k] { bypass_x[k] } else { tgt_col_x[k] };
            let x_lo = src_col_x[k].min(end_x) - via_guard;
            let x_hi = src_col_x[k].max(end_x) + via_guard;
            let mut chosen_r = min_row;
            loop {
                while row_intervals.len() <= chosen_r {
                    row_intervals.push(Vec::new());
                }
                let overlaps = row_intervals[chosen_r]
                    .iter()
                    .any(|&(a, b)| !(x_hi <= a + 1e-4 || x_lo >= b - 1e-4));
                if !overlaps {
                    row_intervals[chosen_r].push((x_lo, x_hi));
                    row_of[k] = chosen_r;
                    break;
                }
                chosen_r += 1;
            }
        }

        // Place dogleg return trunks strictly above ALL source rows (`base_rows..`)
        let base_rows = row_intervals.len().max(1);
        for &k in &topo_order {
            if !dogleg[k] {
                continue;
            }
            let x_lo = bypass_x[k].min(tgt_col_x[k]) - via_guard;
            let x_hi = bypass_x[k].max(tgt_col_x[k]) + via_guard;
            let mut chosen_r = base_rows;
            loop {
                while row_intervals.len() <= chosen_r {
                    row_intervals.push(Vec::new());
                }
                let overlaps = row_intervals[chosen_r]
                    .iter()
                    .any(|&(a, b)| !(x_hi <= a + 1e-4 || x_lo >= b - 1e-4));
                if !overlaps {
                    row_intervals[chosen_r].push((x_lo, x_hi));
                    row_hi_of[k] = chosen_r;
                    break;
                }
                chosen_r += 1;
            }
        }

        let num_rows = row_intervals.len().max(1);
        let needed_span = ((num_rows - 1) as f64) * row_pitch;
        if needed_span > y_chan_hi - y_chan_lo + 1e-4 {
            continue;
        }
        let y_base = 0.5 * (y_chan_lo + y_chan_hi) - 0.5 * needed_span;

        // 5. Synthesize exact octilinear copper & verify EVERY track and via against fixed obstacles + peers!
        let mut candidate_sols: Vec<(usize, RoutedSolution)> = Vec::new();
        let mut accepted_ids: BTreeSet<usize> = BTreeSet::new();

        for (k, item) in items.iter().enumerate() {
            let ji = item.job_idx;
            let job = &jobs[ji];
            let ry = y_base + (row_of[k] as f64) * row_pitch;
            let scx = src_col_x[k];
            let tcx = tgt_col_x[k];
            let straight_fcu =
                !dogleg[k] && (scx - tcx).abs() <= 0.05 && preds[k].is_empty() && adj[k].is_empty();

            let mut fcu_polylines: Vec<Vec<Point2D>> = Vec::new();
            let mut bcu_polylines: Vec<Vec<Point2D>> = Vec::new();
            let mut via_pts: Vec<Point2D> = Vec::new();

            if straight_fcu {
                let mut pts = vec![item.src_pad.center.round4()];
                if (scx - item.xs).abs() > 1e-4 {
                    let y_bend = y_fan_end - (scx - item.xs).abs();
                    pts.push(to_world(item.xs, y_bend));
                    pts.push(to_world(scx, y_fan_end));
                }
                if (tcx - item.xt).abs() > 1e-4 {
                    let y_bend_t = y_tgt_fan + (tcx - item.xt).abs();
                    pts.push(to_world(tcx, y_tgt_fan));
                    pts.push(to_world(item.xt, y_bend_t));
                }
                pts.push(item.tgt_pad.center.round4());
                fcu_polylines.push(coalesce_collinear_octilinear(&pts));
            } else if dogleg[k] {
                let bx = bypass_x[k];
                let ry_hi = y_base + (row_hi_of[k] as f64) * row_pitch;

                // Source F.Cu -> via at `(scx, ry)`
                let mut s_pts = vec![item.src_pad.center.round4()];
                let dx_s = (scx - item.xs).abs();
                if dx_s > 1e-4 {
                    let y_bend = y_fan_end - dx_s;
                    s_pts.push(to_world(item.xs, y_bend));
                    s_pts.push(to_world(scx, y_fan_end));
                }
                let v0 = to_world(scx, ry);
                s_pts.push(v0);
                fcu_polylines.push(coalesce_collinear_octilinear(&s_pts));

                // Lower B.Cu horizontal trunk `(scx, ry) -> (bx, ry)`
                let v1 = to_world(bx, ry);
                bcu_polylines.push(vec![v0, v1]);

                // Outboard F.Cu vertical climb `(bx, ry) -> (bx, ry_hi)`
                let v2 = to_world(bx, ry_hi);
                fcu_polylines.push(vec![v1, v2]);

                // Top B.Cu horizontal return `(bx, ry_hi) -> (tcx, ry_hi)`
                let v3 = to_world(tcx, ry_hi);
                bcu_polylines.push(vec![v2, v3]);

                // Target via `(tcx, ry_hi)` -> Target F.Cu polyline
                let mut t_pts = vec![v3];
                let dx_t = (tcx - item.xt).abs();
                if dx_t > 1e-4 {
                    let y_bend_t = y_tgt_fan + dx_t;
                    t_pts.push(to_world(tcx, y_tgt_fan));
                    t_pts.push(to_world(item.xt, y_bend_t));
                }
                t_pts.push(item.tgt_pad.center.round4());
                fcu_polylines.push(coalesce_collinear_octilinear(&t_pts));

                via_pts.extend([v0, v1, v2, v3]);
            } else {
                // Source F.Cu polyline -> source via at `(scx, ry)`
                let mut s_pts = vec![item.src_pad.center.round4()];
                let dx_s = (scx - item.xs).abs();
                if dx_s > 1e-4 {
                    let y_bend = y_fan_end - dx_s;
                    s_pts.push(to_world(item.xs, y_bend));
                    s_pts.push(to_world(scx, y_fan_end));
                }
                let v_src = to_world(scx, ry);
                s_pts.push(v_src);
                fcu_polylines.push(coalesce_collinear_octilinear(&s_pts));

                // Horizontal B.Cu trunk `(scx, ry) -> (tcx, ry)`
                let v_tgt = to_world(tcx, ry);
                bcu_polylines.push(vec![v_src, v_tgt]);

                // Target via `(tcx, ry)` -> Target F.Cu polyline
                let mut t_pts = vec![v_tgt];
                let dx_t = (tcx - item.xt).abs();
                if dx_t > 1e-4 {
                    let y_bend_t = y_tgt_fan + dx_t;
                    t_pts.push(to_world(tcx, y_tgt_fan));
                    t_pts.push(to_world(item.xt, y_bend_t));
                }
                t_pts.push(item.tgt_pad.center.round4());
                fcu_polylines.push(coalesce_collinear_octilinear(&t_pts));

                via_pts.push(v_src);
                via_pts.push(v_tgt);
            }

            let corr = env.board.corridor_for_net(&job.net);
            let mut valid = true;
            for pt in &via_pts {
                if !is_via_site_allowed_for_job(
                    env.board,
                    env.outline,
                    env.all_pads,
                    env.net_clr_map,
                    &[],
                    env.fixed_tracks,
                    env.fixed_vias,
                    &job.net,
                    job.net_id,
                    job.width_mm,
                    job.clearance_mm,
                    job.via_diam_mm,
                    job.via_drill_mm,
                    corr,
                    *pt,
                    false,
                ) {
                    valid = false;
                    break;
                }
            }
            if !valid {
                continue;
            }

            let mut tracks: Vec<TrackSegment> = Vec::new();
            let mut seg_counter = 0usize;
            for (layer_idx, layer_name, polys) in [
                (f_idx, f_name, &fcu_polylines),
                (b_idx, b_name, &bcu_polylines),
            ] {
                for poly in polys {
                    for w in poly.windows(2) {
                        if w[0].dist(w[1]) <= 1e-5 {
                            continue;
                        }
                        if !env.is_segment_fixed_clean(
                            &job.net,
                            job.clearance_mm,
                            layer_idx,
                            job.width_mm,
                            corr,
                            &job.pads,
                            w[0],
                            w[1],
                        ) {
                            valid = false;
                            break;
                        }
                        seg_counter += 1;
                        tracks.push(TrackSegment {
                            id: deterministic_uuid(&[
                                "bus_chan_seg",
                                &job.net,
                                layer_name,
                                &seg_counter.to_string(),
                                &format!(
                                    "{:.4},{:.4}->{:.4},{:.4}",
                                    w[0].u, w[0].v, w[1].u, w[1].v
                                ),
                            ]),
                            net: job.net.clone(),
                            layer: layer_name.clone(),
                            width_mm: round4(job.width_mm),
                            start: w[0],
                            end: w[1],
                            provenance: provenance.clone(),
                            locked: cfg.lock_routed,
                        });
                    }
                    if !valid {
                        break;
                    }
                }
                if !valid {
                    break;
                }
            }
            if !valid || tracks.is_empty() {
                continue;
            }

            let vias: Vec<Via> = via_pts
                .into_iter()
                .enumerate()
                .map(|(vi, at)| Via {
                    id: deterministic_uuid(&[
                        "bus_chan_via",
                        &job.net,
                        &vi.to_string(),
                        &format!("{:.4},{:.4}", at.u, at.v),
                    ]),
                    net: job.net.clone(),
                    at,
                    diameter_mm: round4(job.via_diam_mm),
                    drill_mm: round4(job.via_drill_mm),
                    layers: (f_name.clone(), b_name.clone()),
                    provenance: provenance.clone(),
                    locked: cfg.lock_routed,
                })
                .collect();

            // Verify zero conflict against existing `solutions` and already-accepted bus nets!
            let peer_conflict = candidate_sols.iter().any(|(other_ji, other_sol)| {
                copper_sets_conflict(
                    env.board,
                    &tracks,
                    &vias,
                    job.clearance_mm,
                    &other_sol.tracks,
                    &other_sol.vias,
                    jobs[*other_ji].clearance_mm,
                )
            }) || solutions.iter().enumerate().any(|(other_ji, opt)| {
                let Some(other_sol) = opt else {
                    return false;
                };
                other_ji != ji
                    && copper_sets_conflict(
                        env.board,
                        &tracks,
                        &vias,
                        job.clearance_mm,
                        &other_sol.tracks,
                        &other_sol.vias,
                        jobs[other_ji].clearance_mm,
                    )
            });
            if peer_conflict {
                continue;
            }

            let mut bbox = Rect2D::new(
                tracks[0].start.u,
                tracks[0].start.v,
                tracks[0].end.u,
                tracks[0].end.v,
            );
            for t in &tracks {
                bbox = bbox.union(Rect2D::new(t.start.u, t.start.v, t.end.u, t.end.v));
            }
            for v in &vias {
                bbox =
                    bbox.union(Rect2D::new(v.at.u, v.at.v, v.at.u, v.at.v).expand(v.diameter_mm));
            }

            accepted_ids.insert(ji);
            candidate_sols.push((
                ji,
                RoutedSolution {
                    branches: Vec::new(),
                    tracks,
                    vias,
                    tap_points: Vec::new(),
                    bbox,
                },
            ));
        }

        if candidate_sols.len() >= 2 {
            total_seeded += candidate_sols.len();
            for (ji, sol) in candidate_sols {
                solutions[ji] = Some(sol);
            }
        }
    }

    total_seeded
}

/// Fast single-layer River Routing pre-stage for crossing-free parallel buses (#34).
///
/// Detects groups of `>= 3` two-terminal signal nets connecting the same pair of component pin
/// rows in matching (non-crossing) order on a shared copper layer, routes each net with parallel
/// 45-degree chamfered offsets, and seeds every conflict-free member before iterative PathFinder.
pub(super) fn pre_route_river_bundles(
    env: &ContinuousRouteEnv<'_>,
    jobs: &[RouteJob],
    solutions: &mut [Option<RoutedSolution>],
    fixed_infeasible: &[bool],
    cfg: &AutoRouteConfig,
    provenance: &Provenance,
    deadline: Option<std::time::Instant>,
) -> usize {
    if jobs.len() < 3 {
        return 0;
    }

    type RiverKey = (String, String, String);
    struct RiverItem {
        job_idx: usize,
        src: WorldPad,
        tgt: WorldPad,
    }

    let mut groups: BTreeMap<RiverKey, Vec<RiverItem>> = BTreeMap::new();
    for (ji, job) in jobs.iter().enumerate() {
        if solutions[ji].is_some()
            || fixed_infeasible[ji]
            || job.pad_clusters.len() != 2
            || job.pads.len() != 2
            || job.skew_slack_mm > 0.0
        {
            continue;
        }
        if env.board.corridor_for_net(&job.net).is_some() {
            continue;
        }
        let p0 = &job.pads[0];
        let p1 = &job.pads[1];
        if p0.component_path == p1.component_path {
            continue;
        }
        let Some(shared_layer) = env
            .pgraph
            .layers
            .iter()
            .map(|lg| &lg.layer_name)
            .find(|l| p0.copper_layers.contains(l) && p1.copper_layers.contains(l))
        else {
            continue;
        };
        let (src, tgt) = if p0.component_path <= p1.component_path {
            (p0.clone(), p1.clone())
        } else {
            (p1.clone(), p0.clone())
        };
        groups
            .entry((
                src.component_path.clone(),
                tgt.component_path.clone(),
                shared_layer.clone(),
            ))
            .or_default()
            .push(RiverItem {
                job_idx: ji,
                src,
                tgt,
            });
    }

    let mut total_seeded = 0usize;
    for ((_, _, layer), mut items) in groups {
        if deadline.is_some_and(|d| std::time::Instant::now() >= d) {
            break;
        }
        if items.len() < 3 {
            continue;
        }

        // Determine dominant pin-row axis for source and target banks.
        let src_u_span = items
            .iter()
            .map(|it| it.src.center.u)
            .fold(f64::NEG_INFINITY, f64::max)
            - items
                .iter()
                .map(|it| it.src.center.u)
                .fold(f64::INFINITY, f64::min);
        let src_v_span = items
            .iter()
            .map(|it| it.src.center.v)
            .fold(f64::NEG_INFINITY, f64::max)
            - items
                .iter()
                .map(|it| it.src.center.v)
                .fold(f64::INFINITY, f64::min);
        let src_is_horiz = src_u_span >= src_v_span;

        // Sort along the source pin row.
        items.sort_by(|a, b| {
            let ka = if src_is_horiz {
                a.src.center.u
            } else {
                a.src.center.v
            };
            let kb = if src_is_horiz {
                b.src.center.u
            } else {
                b.src.center.v
            };
            ka.total_cmp(&kb).then_with(|| a.job_idx.cmp(&b.job_idx))
        });

        // Verify strictly non-crossing chords (river-routable order).
        let mut has_crossing = false;
        for i in 0..items.len() {
            for j in (i + 1)..items.len() {
                if kinection_model::geom::segments_properly_cross(
                    items[i].src.center,
                    items[i].tgt.center,
                    items[j].src.center,
                    items[j].tgt.center,
                    1e-3,
                ) {
                    has_crossing = true;
                    break;
                }
            }
            if has_crossing {
                break;
            }
        }
        if has_crossing {
            continue;
        }

        let avg_du: f64 = items
            .iter()
            .map(|it| it.tgt.center.u - it.src.center.u)
            .sum::<f64>()
            / (items.len() as f64);
        let avg_dv: f64 = items
            .iter()
            .map(|it| it.tgt.center.v - it.src.center.v)
            .sum::<f64>()
            / (items.len() as f64);
        let travel_horiz = avg_du.abs() >= avg_dv.abs();

        let pitch = items
            .iter()
            .map(|it| jobs[it.job_idx].width_mm + jobs[it.job_idx].clearance_mm)
            .fold(0.0_f64, f64::max)
            + 0.03;

        let n = items.len();
        let mut bundle_sols: Vec<(usize, RoutedSolution)> = Vec::new();

        for (rank, it) in items.iter().enumerate() {
            if deadline.is_some_and(|d| std::time::Instant::now() >= d) {
                break;
            }
            let ji = it.job_idx;
            let job = &jobs[ji];
            let s = it.src.center.round4();
            let t = it.tgt.center.round4();
            let w = job.width_mm;
            let clr = job.clearance_mm;

            // Build candidate single-layer 45-degree river paths staggered by rank so parallel
            // bends nest cleanly without crossing each other.
            let mut candidates: Vec<Vec<Point2D>> = Vec::with_capacity(4);
            let frac_a = (0.30 + 0.40 * ((rank as f64) / ((n.saturating_sub(1)).max(1) as f64)))
                .clamp(0.15, 0.85);
            let frac_b = (1.0 - frac_a).clamp(0.15, 0.85);

            for frac in [frac_a, frac_b, 0.50] {
                if travel_horiz {
                    let du = t.u - s.u;
                    let dv = t.v - s.v;
                    let diag = dv.abs();
                    if du.abs() >= diag + 0.15 {
                        let sign_u = du.signum();
                        let lead = (du.abs() - diag) * frac;
                        let p1 = Point2D::new(s.u + sign_u * lead, s.v).round4();
                        let p2 = Point2D::new(p1.u + sign_u * diag, t.v).round4();
                        candidates.push(coalesce_collinear_octilinear(&[s, p1, p2, t]));
                    }
                } else {
                    let du = t.u - s.u;
                    let dv = t.v - s.v;
                    let diag = du.abs();
                    if dv.abs() >= diag + 0.15 {
                        let sign_v = dv.signum();
                        let lead = (dv.abs() - diag) * frac;
                        let p1 = Point2D::new(s.u, s.v + sign_v * lead).round4();
                        let p2 = Point2D::new(t.u, p1.v + sign_v * diag).round4();
                        candidates.push(coalesce_collinear_octilinear(&[s, p1, p2, t]));
                    }
                }
            }
            // Also try a staggered L-bend with 45-degree corner using rank-based pitch offset.
            let offset = ((rank as f64) - 0.5 * ((n - 1) as f64)) * pitch;
            if travel_horiz {
                let mid_u = round4(0.5 * (s.u + t.u) + offset);
                let raw = vec![s, Point2D::new(mid_u, s.v), Point2D::new(mid_u, t.v), t];
                candidates.push(coalesce_collinear_octilinear(&raw));
            } else {
                let mid_v = round4(0.5 * (s.v + t.v) + offset);
                let raw = vec![s, Point2D::new(s.u, mid_v), Point2D::new(t.u, mid_v), t];
                candidates.push(coalesce_collinear_octilinear(&raw));
            }

            for pts in candidates {
                if pts.len() < 2 {
                    continue;
                }
                let fixed_ok = pts.windows(2).all(|seg| {
                    seg[0].dist(seg[1]) <= 1e-5
                        || crate::geom_util::is_track_segment_clean(
                            env.board,
                            env.outline,
                            env.all_pads,
                            env.net_clr_map,
                            &job.net,
                            clr,
                            &layer,
                            seg[0],
                            seg[1],
                            w,
                        )
                });
                if !fixed_ok {
                    continue;
                }
                let mut tracks = Vec::with_capacity(pts.len() - 1);
                for (si, seg) in pts.windows(2).enumerate() {
                    if seg[0].dist(seg[1]) <= 1e-5 {
                        continue;
                    }
                    tracks.push(TrackSegment {
                        id: deterministic_uuid(&[
                            "river_seg",
                            &job.net,
                            &layer,
                            &si.to_string(),
                            &format!("{:.4},{:.4}", seg[0].u, seg[0].v),
                        ]),
                        net: job.net.clone(),
                        layer: layer.clone(),
                        width_mm: round4(w),
                        start: seg[0],
                        end: seg[1],
                        provenance: provenance.clone(),
                        locked: cfg.lock_routed,
                    });
                }
                if tracks.is_empty() {
                    continue;
                }
                let conflicts_bundle = bundle_sols.iter().any(|(other_ji, other_sol)| {
                    copper_sets_conflict(
                        env.board,
                        &tracks,
                        &[],
                        clr,
                        &other_sol.tracks,
                        &other_sol.vias,
                        jobs[*other_ji].clearance_mm,
                    )
                });
                if conflicts_bundle {
                    continue;
                }
                let conflicts_existing = solutions.iter().enumerate().any(|(other_ji, opt)| {
                    let Some(other_sol) = opt else {
                        return false;
                    };
                    copper_sets_conflict(
                        env.board,
                        &tracks,
                        &[],
                        clr,
                        &other_sol.tracks,
                        &other_sol.vias,
                        jobs[other_ji].clearance_mm,
                    )
                });
                if conflicts_existing {
                    continue;
                }
                let mut bbox = Rect2D::new(
                    tracks[0].start.u,
                    tracks[0].start.v,
                    tracks[0].end.u,
                    tracks[0].end.v,
                );
                for tr in &tracks {
                    bbox = bbox.union(
                        Rect2D::new(tr.start.u, tr.start.v, tr.end.u, tr.end.v)
                            .expand(tr.width_mm * 0.5),
                    );
                }
                bundle_sols.push((
                    ji,
                    RoutedSolution {
                        branches: Vec::new(),
                        tracks,
                        vias: Vec::new(),
                        tap_points: Vec::new(),
                        bbox,
                    },
                ));
                break;
            }
        }

        if bundle_sols.len() >= 2 {
            total_seeded += bundle_sols.len();
            for (ji, sol) in bundle_sols {
                solutions[ji] = Some(sol);
            }
        }
    }

    total_seeded
}
