use super::{
    append_diagnostics, load_board, maybe_render_preview, parse_csv_list, parse_csv_or_all,
    parse_opt_rect, parse_point, parse_polyline, parse_rect_or_wh, route_err_result, save_board,
    CommandResult,
};
use kinection_finish::HighlightBox;
use kinection_model::{BoardState, LayerRegionCost, Provenance, RoutingCorridor};
use kinection_route::{
    add_manual_diffpair_checked, add_manual_route_checked, auto_route, clear_routes,
    generate_fanout, set_routes_locked, tune_lengths, AutoRouteConfig, DiffPairManualSpec,
    FanoutConfig, ManualRouteOutcome, ManualRouteSpec, TuneConfig,
};
use std::collections::BTreeMap;
use std::path::Path;

pub fn cmd_fanout(
    board_path: &Path,
    nets: &[String],
    components: &[String],
    stub_width: f64,
    via_pitch: f64,
    prefer_under_body: bool,
    stagger: bool,
    want_render: bool,
) -> CommandResult {
    let mut board = try_cmd!(load_board(board_path));
    let cfg = FanoutConfig {
        net_patterns: parse_csv_list(nets),
        component_patterns: parse_csv_list(components),
        stub_width_mm: stub_width,
        via_diameter_mm: None,
        via_drill_mm: None,
        via_pitch_mm: via_pitch,
        prefer_under_body,
        stagger,
    };
    match generate_fanout(&mut board, &cfg) {
        Ok(rep) => {
            try_cmd!(save_board(&mut board, board_path));
            let img = maybe_render_preview(&board, want_render, Vec::new(), None);
            CommandResult::ok(
                format!(
                    "Generated fanout for {:?}: {} stubs, {} vias ({} unescaped)",
                    rep.nets,
                    rep.stubs_created,
                    rep.vias_created,
                    rep.unescaped_pads.len()
                ),
                serde_json::to_value(&rep).unwrap_or(serde_json::Value::Null),
            )
            .with_image(img)
        }
        Err(e) => CommandResult::err(e.to_string()),
    }
}

pub fn cmd_corridor(
    board_path: &Path,
    name: &str,
    remove: bool,
    nets: &[String],
    layer_cost: Option<&str>,
    via_cost: f64,
    regions: &[String],
    via_regions: &[String],
) -> CommandResult {
    let mut board = try_cmd!(load_board(board_path));
    if remove {
        board.corridors.remove(name);
        try_cmd!(save_board(&mut board, board_path));
        return CommandResult::ok(
            format!("Removed corridor '{name}'"),
            serde_json::json!({ "removed": name }),
        );
    }
    let net_patterns = parse_csv_list(nets);
    if net_patterns.is_empty() {
        return CommandResult::err("Corridor requires --nets <patterns>");
    }
    let mut layer_costs = BTreeMap::new();
    if let Some(lc_str) = layer_cost {
        for kv in lc_str.split(',').map(str::trim).filter(|s| !s.is_empty()) {
            let Some((l, c_str)) = kv.split_once('=') else {
                return CommandResult::err(format!("Expected 'Layer=cost' in '{kv}'"));
            };
            let Ok(c) = c_str.trim().parse::<f64>() else {
                return CommandResult::err(format!("Invalid layer cost in '{kv}'"));
            };
            layer_costs.insert(l.trim().to_string(), c);
        }
    }
    let mut parsed_regions = Vec::new();
    for reg_str in regions {
        let parts: Vec<&str> = reg_str.split(':').collect();
        if parts.len() != 3 {
            return CommandResult::err(format!(
                "Expected 'Layer:u0,v0,u1,v1:cost' in --region, got '{reg_str}'"
            ));
        }
        let rect = try_cmd!(parse_rect_or_wh(parts[1]).map_err(CommandResult::err));
        let Ok(cost) = parts[2].parse::<f64>() else {
            return CommandResult::err(format!("Invalid cost in --region '{reg_str}'"));
        };
        parsed_regions.push(LayerRegionCost {
            layer: parts[0].trim().to_string(),
            rect,
            cost,
        });
    }
    let mut parsed_via_regions = Vec::new();
    for vr in via_regions {
        parsed_via_regions.push(try_cmd!(parse_rect_or_wh(vr).map_err(CommandResult::err)));
    }

    let corr = RoutingCorridor {
        name: name.to_string(),
        net_patterns,
        layer_costs,
        via_cost,
        regions: parsed_regions,
        via_regions: parsed_via_regions,
    };
    board.corridors.insert(name.to_string(), corr.clone());
    try_cmd!(save_board(&mut board, board_path));
    CommandResult::ok(
        format!("Configured routing corridor '{name}'"),
        serde_json::json!({ "corridor": corr }),
    )
}

fn finish_manual_route(
    board: &mut BoardState,
    board_path: &Path,
    outcome: ManualRouteOutcome,
    net_label: Option<&str>,
    want_render: bool,
    mcp_mode: bool,
) -> CommandResult {
    if !outcome.committed {
        let mut msg = match net_label {
            Some(net_name) => format!(
                "Manual route on '{}' rejected: {} clearance violation(s) detected (pass --force to commit anyway)",
                net_name,
                outcome.diagnostics.len()
            ),
            None => format!(
                "Manual diffpair rejected: {} clearance violation(s) detected (pass --force to commit anyway)",
                outcome.diagnostics.len()
            ),
        };
        append_diagnostics(&mut msg, &outcome.diagnostics, mcp_mode);
        let payload = match net_label {
            Some(net_name) => serde_json::json!({
                "net": net_name,
                "committed": false,
                "diagnostics": outcome.diagnostics,
            }),
            None => serde_json::json!({
                "committed": false,
                "diagnostics": outcome.diagnostics,
            }),
        };
        return CommandResult::err_structured(msg, payload);
    }

    try_cmd!(save_board(board, board_path));
    let img = maybe_render_preview(board, want_render, Vec::new(), None);
    let mut msg = match net_label {
        Some(net_name) => format!(
            "Added {} manual copper item(s) on '{}'",
            outcome.created_ids.len(),
            net_name
        ),
        None => format!(
            "Added {} differential-pair track segments",
            outcome.created_ids.len()
        ),
    };
    append_diagnostics(&mut msg, &outcome.diagnostics, mcp_mode);
    let payload = match net_label {
        Some(net_name) => serde_json::json!({
            "net": net_name,
            "created_ids": outcome.created_ids,
            "diagnostics": outcome.diagnostics,
        }),
        None => serde_json::json!({
            "created_ids": outcome.created_ids,
            "diagnostics": outcome.diagnostics,
        }),
    };
    CommandResult::ok(msg, payload).with_image(img)
}

pub fn cmd_route_manual(
    board_path: &Path,
    net: Option<&str>,
    diffpair: Option<&str>,
    layer: &str,
    points: Option<&str>,
    vias_str: Option<&str>,
    width: Option<f64>,
    gap: Option<f64>,
    block_id: Option<&str>,
    lock: bool,
    force: bool,
    want_render: bool,
    mcp_mode: bool,
) -> CommandResult {
    let mut board = try_cmd!(load_board(board_path));
    let waypoints = match points {
        Some(ps) if !ps.trim().is_empty() => {
            try_cmd!(parse_polyline(ps).map_err(CommandResult::err))
        }
        _ => Vec::new(),
    };
    if waypoints.is_empty() && vias_str.is_none_or(|s| s.trim().is_empty()) {
        return CommandResult::err("Specify --points <polyline> and/or --vias <positions>");
    }
    if diffpair.is_some() && waypoints.is_empty() {
        return CommandResult::err("Differential pair routing requires --points <centerline>");
    }
    let provenance = match block_id {
        Some(id) => Provenance::Block { id: id.to_string() },
        None => Provenance::Manual,
    };

    if let Some(dp) = diffpair {
        let Some((pos_net, neg_net)) = dp.split_once(',') else {
            return CommandResult::err("Expected --diffpair 'POS_NET,NEG_NET'");
        };
        let spec = DiffPairManualSpec {
            pos_net: pos_net.trim().to_string(),
            neg_net: neg_net.trim().to_string(),
            layer: layer.to_string(),
            centerline: waypoints,
            width_mm: width,
            gap_mm: gap,
            provenance,
            locked: lock,
        };
        match add_manual_diffpair_checked(&mut board, &spec, force) {
            Ok(outcome) => {
                finish_manual_route(&mut board, board_path, outcome, None, want_render, mcp_mode)
            }
            Err(e) => CommandResult::err(e.to_string()),
        }
    } else if let Some(net_name) = net {
        let mut vias = Vec::new();
        if let Some(vs) = vias_str {
            let l_first = board
                .stackup
                .copper_layers
                .first()
                .cloned()
                .unwrap_or_else(|| "F.Cu".into());
            let l_last = board
                .stackup
                .copper_layers
                .last()
                .cloned()
                .unwrap_or_else(|| "B.Cu".into());
            for tok in vs.split(';').map(str::trim).filter(|t| !t.is_empty()) {
                let pt = try_cmd!(parse_point(tok).map_err(CommandResult::err));
                vias.push((pt, l_first.clone(), l_last.clone()));
            }
        }
        let spec = ManualRouteSpec {
            net: net_name.to_string(),
            layer: layer.to_string(),
            width_mm: width,
            waypoints,
            vias,
            provenance,
            locked: lock,
        };
        match add_manual_route_checked(&mut board, &spec, force) {
            Ok(outcome) => finish_manual_route(
                &mut board,
                board_path,
                outcome,
                Some(net_name),
                want_render,
                mcp_mode,
            ),
            Err(e) => CommandResult::err(e.to_string()),
        }
    } else {
        CommandResult::err("Specify --net <NET> or --diffpair <POS,NEG>")
    }
}

pub fn cmd_route_tune(
    board_path: &Path,
    nets: &[String],
    skew_group: Option<String>,
    target_length: Option<f64>,
    max_amplitude: f64,
    pitch: f64,
    min_gap_factor: f64,
    exact: bool,
    want_render: bool,
    mcp_mode: bool,
) -> CommandResult {
    let mut board = try_cmd!(load_board(board_path));
    let cfg = TuneConfig {
        net_patterns: parse_csv_list(nets),
        skew_group,
        target_length_mm: target_length,
        max_amplitude_mm: max_amplitude,
        pitch_mm: pitch,
        min_gap_factor,
        exact,
    };
    match tune_lengths(&mut board, &cfg) {
        Ok(rep) => {
            try_cmd!(save_board(&mut board, board_path));
            let img = maybe_render_preview(&board, want_render, Vec::new(), None);
            let mut msg = format!(
                "Tuned {} net(s) (max skew after: {:.3} mm)",
                rep.entries.len(),
                rep.max_skew_after_mm
            );
            append_diagnostics(&mut msg, &rep.diagnostics, mcp_mode);
            CommandResult::ok(
                msg,
                serde_json::to_value(&rep).unwrap_or(serde_json::Value::Null),
            )
            .with_image(img)
        }
        Err(e) => CommandResult::err(e.to_string()),
    }
}

#[allow(clippy::too_many_arguments)]
pub fn cmd_route_auto(
    board_path: &Path,
    nets: &[String],
    group: &str,
    phase: u32,
    iters: usize,
    via_cost: f64,
    shove_depth: usize,
    max_seconds: Option<f64>,
    ripup_unlocked: bool,
    lock: bool,
    out_path: Option<&Path>,
    want_render: bool,
    mcp_mode: bool,
) -> CommandResult {
    let mut board = try_cmd!(load_board(board_path));
    let cfg = AutoRouteConfig {
        net_patterns: parse_csv_or_all(nets),
        group_name: group.to_string(),
        phase,
        max_iters: iters,
        default_via_cost: via_cost,
        shove_depth,
        max_seconds,
        ripup_unlocked,
        lock_routed: lock,
        progress: !mcp_mode,
        ..Default::default()
    };
    match auto_route(&mut board, &cfg) {
        Ok(rep) => {
            let dst = out_path.unwrap_or(board_path);
            try_cmd!(save_board(&mut board, dst));
            let highlights = rep
                .bottleneck
                .as_ref()
                .map(|bn| {
                    vec![HighlightBox {
                        rect: bn.region,
                        label: format!(
                            "bottleneck {}: {}/{}",
                            bn.layer, bn.requested_tracks, bn.estimated_capacity
                        ),
                        color_hex: "#e11d48".into(),
                    }]
                })
                .unwrap_or_default();
            let img = maybe_render_preview(&board, want_render, highlights, None);

            let mut msg = format!(
                "Route status: {:?} ({} routed, {} unrouted [{} timeout, {} infeasible, {} partial], {} iter) -> {}",
                rep.status,
                rep.routed.len(),
                rep.unrouted.len(),
                rep.timeout.len(),
                rep.infeasible.len(),
                rep.partial.len(),
                rep.iterations_used,
                dst.display()
            );
            append_diagnostics(&mut msg, &rep.diagnostics, mcp_mode);
            CommandResult::ok(
                msg,
                serde_json::to_value(&rep).unwrap_or(serde_json::Value::Null),
            )
            .with_image(img)
        }
        Err(e) => route_err_result(e, mcp_mode),
    }
}

pub fn cmd_route_clear(
    board_path: &Path,
    nets: &[String],
    provenance: Option<&str>,
    region: Option<&str>,
    include_locked: bool,
) -> CommandResult {
    let mut board = try_cmd!(load_board(board_path));
    let pats = parse_csv_or_all(nets);
    let reg = try_cmd!(parse_opt_rect(region));
    let (tracks_removed, vias_removed) =
        clear_routes(&mut board, &pats, provenance, reg, include_locked);
    try_cmd!(save_board(&mut board, board_path));
    CommandResult::ok(
        format!("Cleared {tracks_removed} track segment(s) and {vias_removed} via(s)"),
        serde_json::json!({
            "tracks_removed": tracks_removed,
            "vias_removed": vias_removed,
        }),
    )
}

pub fn cmd_route_lock(
    board_path: &Path,
    nets: &[String],
    provenance: Option<&str>,
    region: Option<&str>,
    locked: bool,
) -> CommandResult {
    let mut board = try_cmd!(load_board(board_path));
    let pats = parse_csv_or_all(nets);
    let reg = try_cmd!(parse_opt_rect(region));
    let (tracks_updated, vias_updated) =
        set_routes_locked(&mut board, &pats, provenance, reg, locked);
    try_cmd!(save_board(&mut board, board_path));
    let verb = if locked { "Locked" } else { "Unlocked" };
    CommandResult::ok(
        format!("{verb} {tracks_updated} track segment(s) and {vias_updated} via(s)"),
        serde_json::json!({
            "locked": locked,
            "tracks_updated": tracks_updated,
            "vias_updated": vias_updated,
        }),
    )
}
