use super::portal_graph::{
    local_portal_crossing_t, BoardPortalGraph, PlanarTopoRun, PortalCongestion,
};
use kinection_model::cdt::funnel_shortest_path;
use kinection_model::Point2D;

/// Convert a topological CDT triangle/portal corridor (`PlanarTopoRun`) into an exact taut
/// continuous rubber-band waypoint chain using portal clearance insets, ordered sibling lane
/// slot allocation, and the $O(k)$ Funnel Algorithm.
#[allow(clippy::too_many_arguments)]
pub(super) fn compute_run_rubber_band(
    pgraph: &BoardPortalGraph,
    congestion: &PortalCongestion,
    job_idx: usize,
    net_id: i32,
    width_mm: f64,
    clearance_mm: f64,
    portal_pitch_mm: f64,
    run: &PlanarTopoRun,
) -> Vec<Point2D> {
    if run.portal_chain.is_empty() || run.tri_chain.len() < 2 {
        return if run.start_launch.dist(run.end_launch) <= 1e-6 {
            vec![run.start_launch]
        } else {
            vec![run.start_launch, run.end_launch]
        };
    }

    let lg = &pgraph.layers[run.layer];
    let half_w = width_mm * 0.5;

    let mut oriented_gates: Vec<(Point2D, Point2D)> = Vec::with_capacity(run.portal_chain.len());

    for (step_k, &p_idx) in run.portal_chain.iter().enumerate() {
        let from_tri = run.tri_chain[step_k];
        let Some((raw_left, raw_right)) = lg.mesh.oriented_portal_endpoints(p_idx, from_tri) else {
            continue;
        };
        let portal = &lg.mesh.portals[p_idx];
        let p0 = lg.mesh.vertices[portal.v0].pt;
        let len = raw_right.dist(raw_left);
        if len <= 1e-5 {
            oriented_gates.push((raw_left, raw_right));
            continue;
        }

        // Match `raw_right` and `raw_left` to `portal.v0` / `portal.v1` to look up exact obstacle insets!
        let right_is_v0 = raw_right.dist_sq(p0) <= raw_left.dist_sq(p0);
        let (end_right, end_left) = if right_is_v0 {
            (&lg.portal_ends[p_idx].0, &lg.portal_ends[p_idx].1)
        } else {
            (&lg.portal_ends[p_idx].1, &lg.portal_ends[p_idx].0)
        };

        let dir_u = (raw_left.u - raw_right.u) / len;
        let dir_v = (raw_left.v - raw_right.v) / len;
        let margin_r = match end_right {
            Some(e) if e.owner_net_id != net_id => {
                let obs_in = e.directional_inset_mm(dir_u, dir_v);
                let clr = if e.is_outline {
                    0.0
                } else {
                    clearance_mm.max(e.clearance_mm)
                };
                (obs_in + clr + half_w + 0.015).min(len * 0.48)
            }
            _ => 0.0,
        };
        let margin_l = match end_left {
            Some(e) if e.owner_net_id != net_id => {
                let obs_in = e.directional_inset_mm(dir_u, dir_v);
                let clr = if e.is_outline {
                    0.0
                } else {
                    clearance_mm.max(e.clearance_mm)
                };
                (obs_in + clr + half_w + 0.015).min(len * 0.48)
            }
            _ => 0.0,
        };

        let mut t_r = (margin_r / len).clamp(0.0, 0.49);
        let mut t_l = (1.0 - margin_l / len).clamp(t_r + 0.01, 1.0);

        // Non-crossing sibling lane partitioning across this CDT portal (River Routing!):
        let occ = &congestion.portal_occ[run.layer][p_idx];
        if !occ.is_empty() {
            let own_proj_v0_v1 = local_portal_crossing_t(lg, run, step_k);
            let own_t = if right_is_v0 {
                own_proj_v0_v1 as f32
            } else {
                1.0 - (own_proj_v0_v1 as f32)
            };

            let mut lanes: Vec<(usize, f32, f32)> = Vec::with_capacity(occ.len() + 1);
            let mut has_self = false;
            for &(j_id, pitch, raw_t) in occ {
                let oriented_t = if right_is_v0 { raw_t } else { 1.0 - raw_t };
                if j_id == job_idx {
                    has_self = true;
                    lanes.push((j_id, pitch.max(portal_pitch_mm as f32), own_t));
                } else {
                    lanes.push((j_id, pitch, oriented_t));
                }
            }
            if !has_self {
                lanes.push((job_idx, portal_pitch_mm as f32, own_t));
            }
            if lanes.len() >= 2 {
                lanes.sort_by(|a, b| a.2.total_cmp(&b.2).then_with(|| a.0.cmp(&b.0)));
                if let Some(rank) = lanes.iter().position(|x| x.0 == job_idx) {
                    let total_pitch: f64 = lanes.iter().map(|x| x.1 as f64).sum();
                    let span = (t_l - t_r).max(0.02);
                    if total_pitch > 1e-4 {
                        // Keep the bus compact around its natural crossing center rather than
                        // spreading sibling lanes all the way out to distant board borders!
                        let avail_mm = span * len;
                        let bundle_mm = (total_pitch * 1.45).min(avail_mm);
                        let bundle_span = (bundle_mm / len).clamp(0.02_f64.min(span), span);
                        let lo_c = t_r + bundle_span * 0.5;
                        let hi_c = (t_l - bundle_span * 0.5).max(lo_c);
                        let mean_t = (lanes.iter().map(|x| x.2 as f64).sum::<f64>()
                            / (lanes.len() as f64))
                            .clamp(lo_c, hi_c);
                        let b_r =
                            (mean_t - bundle_span * 0.5).clamp(t_r, (t_l - bundle_span).max(t_r));

                        let mut acc_before = 0.0;
                        for item in &lanes[..rank] {
                            acc_before += item.1 as f64;
                        }
                        let my_share = (lanes[rank].1 as f64) / total_pitch;
                        let frac0 = acc_before / total_pitch;
                        let sub_r = b_r + bundle_span * frac0;
                        let sub_l = (sub_r + bundle_span * my_share).min(t_l);
                        t_r = sub_r;
                        t_l = sub_l.max(t_r + 0.005);
                    }
                }
            }
        }

        let gate_right = raw_right.lerp(raw_left, t_r);
        let gate_left = raw_right.lerp(raw_left, t_l);
        oriented_gates.push((gate_left, gate_right));
    }

    funnel_shortest_path(run.start_launch, run.end_launch, &oriented_gates)
}
