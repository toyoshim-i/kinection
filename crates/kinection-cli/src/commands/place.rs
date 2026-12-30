use super::{
    append_diagnostics, load_board, maybe_render_preview, parse_csv_list, parse_csv_or_all,
    parse_point, parse_rect_or_wh, place_err_result, save_board, CommandResult,
};
use kinection_finish::HighlightBox;
use kinection_model::{
    compare_states, list_snapshots, load_snapshot, save_snapshot, ComponentSide, Placement,
    PlacementConstraint, Point2D,
};
use kinection_place::{
    align_components, auto_place, define_block, dissolve_block, estimate_routing_capacity,
    move_block, move_component, nudge_component, set_lock, set_placements_batch, AutoPlaceConfig,
    SidePolicy,
};
use std::path::Path;

fn parse_slide_constraint(sl: &str) -> Result<PlacementConstraint, String> {
    let parts: Vec<&str> = sl.split(',').map(str::trim).collect();
    if parts.len() != 4 && parts.len() != 5 {
        return Err("Expected --slide 'u0,v0,u1,v1[,rot_deg]'".into());
    }
    let u0 = parts[0]
        .parse::<f64>()
        .map_err(|_| "Invalid u0 in --slide")?;
    let v0 = parts[1]
        .parse::<f64>()
        .map_err(|_| "Invalid v0 in --slide")?;
    let u1 = parts[2]
        .parse::<f64>()
        .map_err(|_| "Invalid u1 in --slide")?;
    let v1 = parts[3]
        .parse::<f64>()
        .map_err(|_| "Invalid v1 in --slide")?;
    let rot_deg = if parts.len() == 5 {
        Some(
            parts[4]
                .parse::<f64>()
                .map_err(|_| "Invalid rot_deg in --slide")?,
        )
    } else {
        None
    };
    Ok(PlacementConstraint::SlideSegment {
        a: Point2D::new(u0, v0),
        b: Point2D::new(u1, v1),
        rot_deg,
    })
}

fn parse_placement_rhs(spec: &str, rhs: &str) -> Result<Placement, String> {
    let fields: Vec<&str> = rhs.split(',').map(str::trim).collect();
    if fields.len() < 2 || fields.len() > 4 {
        return Err(format!("Expected 'u,v[,rot[,front|back]]' in '{spec}'"));
    }
    let u = fields[0]
        .parse::<f64>()
        .map_err(|_| format!("Invalid u in '{spec}'"))?;
    let v = fields[1]
        .parse::<f64>()
        .map_err(|_| format!("Invalid v in '{spec}'"))?;
    let rot = if fields.len() >= 3 {
        fields[2]
            .parse::<f64>()
            .map_err(|_| format!("Invalid rotation in '{spec}'"))?
    } else {
        0.0
    };
    let side = if fields.len() == 4 {
        match fields[3].to_ascii_lowercase().as_str() {
            "back" | "b" | "b.cu" => ComponentSide::Back,
            _ => ComponentSide::Front,
        }
    } else {
        ComponentSide::Front
    };
    Ok(Placement::new(u, v, rot, side))
}

pub fn cmd_place_set(
    board_path: &Path,
    specs: &[String],
    lock: bool,
    free: bool,
    slide: Option<&str>,
    region: Option<&str>,
    want_render: bool,
    mcp_mode: bool,
) -> CommandResult {
    let mut board = try_cmd!(load_board(board_path));

    let constraint = if lock {
        Some(PlacementConstraint::Locked)
    } else if free {
        Some(PlacementConstraint::Free)
    } else if let Some(sl) = slide {
        Some(try_cmd!(
            parse_slide_constraint(sl).map_err(CommandResult::err)
        ))
    } else if let Some(rg) = region {
        let rect = try_cmd!(parse_rect_or_wh(rg).map_err(CommandResult::err));
        Some(PlacementConstraint::RegionBox { rect })
    } else {
        None
    };

    let mut batch: Vec<(String, Option<Placement>, Option<PlacementConstraint>)> = Vec::new();
    for spec in specs {
        if let Some((target, rhs)) = spec.split_once('=') {
            let placement = try_cmd!(parse_placement_rhs(spec, rhs).map_err(CommandResult::err));
            batch.push((
                target.trim().to_string(),
                Some(placement),
                constraint.clone(),
            ));
        } else {
            // Coordinate-free constraint update (supports wildcards such as `AUD_*` with `--region`).
            if constraint.is_none() {
                return CommandResult::err(format!(
                    "Expected 'path=u,v[,rot[,front|back]]' (or pass a constraint flag such as --region/--lock/--free/--slide), got '{spec}'"
                ));
            }
            let pats = parse_csv_list(std::slice::from_ref(spec));
            let matched = board.select_components(&pats);
            if matched.is_empty() {
                return place_err_result(
                    kinection_place::PlaceError::instance_not_found(spec.trim()),
                    mcp_mode,
                );
            }
            for path in matched {
                batch.push((path, None, constraint.clone()));
            }
        }
    }

    let (updated, all_diags) = match set_placements_batch(&mut board, &batch) {
        Ok(res) => res,
        Err(e) => return place_err_result(e, mcp_mode),
    };

    try_cmd!(save_board(&mut board, board_path));
    let img = maybe_render_preview(&board, want_render, Vec::new(), None);
    let mut msg = format!(
        "Updated {} component(s): {}",
        updated.len(),
        updated.join(", ")
    );
    append_diagnostics(&mut msg, &all_diags, mcp_mode);
    CommandResult::ok(
        msg,
        serde_json::json!({
            "placed": updated,
            "diagnostics": all_diags,
        }),
    )
    .with_image(img)
}

pub fn cmd_place_move(
    board_path: &Path,
    target: &str,
    to: Option<&str>,
    by: Option<&str>,
    rot: Option<f64>,
    flip: bool,
    force: bool,
    want_render: bool,
    mcp_mode: bool,
) -> CommandResult {
    let mut board = try_cmd!(load_board(board_path));
    let res = if let Some(to_str) = to {
        let pt = try_cmd!(parse_point(to_str).map_err(CommandResult::err));
        move_component(&mut board, target, pt, rot, flip, force)
    } else if let Some(by_str) = by {
        let d = try_cmd!(parse_point(by_str).map_err(CommandResult::err));
        if flip {
            let cur = board
                .find_component(target)
                .and_then(|c| c.placement)
                .map(|p| Point2D::new(p.u + d.u, p.v + d.v))
                .unwrap_or(d);
            move_component(&mut board, target, cur, rot, true, force)
        } else {
            nudge_component(&mut board, target, d.u, d.v, rot.unwrap_or(0.0), force)
        }
    } else if rot.is_some() || flip {
        let Some(cur) = board
            .find_component(target)
            .and_then(|c| c.placement)
            .map(Placement::position)
        else {
            return CommandResult::err(format!("Component '{target}' is not yet placed"));
        };
        move_component(&mut board, target, cur, rot, flip, force)
    } else {
        return CommandResult::err("Specify --to u,v, --by du,dv, --rot deg, or --flip");
    };

    match res {
        Ok(diags) => {
            try_cmd!(save_board(&mut board, board_path));
            let pl = board.find_component(target).and_then(|c| c.placement);
            let img = maybe_render_preview(&board, want_render, Vec::new(), None);
            let mut msg = format!("Moved '{target}' to {pl:?}");
            append_diagnostics(&mut msg, &diags, mcp_mode);
            CommandResult::ok(
                msg,
                serde_json::json!({
                    "target": target,
                    "placement": pl,
                    "diagnostics": diags,
                }),
            )
            .with_image(img)
        }
        Err(e) => place_err_result(e, mcp_mode),
    }
}

pub fn cmd_place_align(
    board_path: &Path,
    targets: &[String],
    start: &str,
    step: &str,
    rot: Option<f64>,
    want_render: bool,
    mcp_mode: bool,
) -> CommandResult {
    let mut board = try_cmd!(load_board(board_path));
    let start_pt = try_cmd!(parse_point(start).map_err(CommandResult::err));
    let step_pt = try_cmd!(parse_point(step).map_err(CommandResult::err));
    let list = parse_csv_list(targets);
    match align_components(&mut board, &list, start_pt, step_pt, rot) {
        Ok(diags) => {
            try_cmd!(save_board(&mut board, board_path));
            let img = maybe_render_preview(&board, want_render, Vec::new(), None);
            let mut msg = format!("Aligned components matching {:?}", list);
            append_diagnostics(&mut msg, &diags, mcp_mode);
            CommandResult::ok(
                msg,
                serde_json::json!({ "targets": list, "diagnostics": diags }),
            )
            .with_image(img)
        }
        Err(e) => place_err_result(e, mcp_mode),
    }
}

pub fn cmd_place_block(
    board_path: &Path,
    block_id: &str,
    define_patterns: &[String],
    anchor: Option<&str>,
    capture_copper: bool,
    move_to: Option<&str>,
    rotate_by: f64,
    dissolve: bool,
    want_render: bool,
    mcp_mode: bool,
) -> CommandResult {
    let mut board = try_cmd!(load_board(board_path));
    if dissolve {
        if let Err(e) = dissolve_block(&mut board, block_id) {
            return CommandResult::err(e.to_string());
        }
        try_cmd!(save_board(&mut board, board_path));
        return CommandResult::ok(
            format!("Dissolved block '{block_id}'"),
            serde_json::json!({ "dissolved": block_id }),
        );
    }

    let pats = parse_csv_list(define_patterns);
    if !pats.is_empty() {
        let anc = try_cmd!(anchor
            .map(parse_point)
            .transpose()
            .map_err(CommandResult::err));
        if let Err(e) = define_block(&mut board, block_id, &pats, anc, capture_copper) {
            return CommandResult::err(e.to_string());
        }
    }

    if move_to.is_some() || rotate_by.abs() > 1e-6 {
        let new_anchor = if let Some(ms) = move_to {
            try_cmd!(parse_point(ms).map_err(CommandResult::err))
        } else if let Some(b) = board.blocks.get(block_id) {
            b.anchor
        } else {
            return CommandResult::err(format!("Block '{block_id}' does not exist"));
        };

        match move_block(&mut board, block_id, new_anchor, rotate_by) {
            Ok(report) => {
                try_cmd!(save_board(&mut board, board_path));
                let img = maybe_render_preview(&board, want_render, Vec::new(), None);
                let mut msg = format!(
                    "Moved block '{}': {} members, {} tracks, {} vias; boundary nets needing review: {:?}",
                    report.block_id,
                    report.moved_members.len(),
                    report.transformed_tracks,
                    report.transformed_vias,
                    report.boundary_nets
                );
                append_diagnostics(&mut msg, &report.diagnostics, mcp_mode);
                return CommandResult::ok(
                    msg,
                    serde_json::to_value(&report).unwrap_or(serde_json::Value::Null),
                )
                .with_image(img);
            }
            Err(e) => return CommandResult::err(e.to_string()),
        }
    }

    try_cmd!(save_board(&mut board, board_path));
    let blk = board.blocks.get(block_id).cloned();
    CommandResult::ok(
        format!("Defined block '{block_id}'"),
        serde_json::json!({ "block": blk }),
    )
}

pub fn cmd_place_lock(board_path: &Path, patterns: &[String], unlock: bool) -> CommandResult {
    let mut board = try_cmd!(load_board(board_path));
    let pats = parse_csv_list(patterns);
    match set_lock(&mut board, &pats, !unlock) {
        Ok(affected) => {
            try_cmd!(save_board(&mut board, board_path));
            let verb = if unlock { "Unlocked" } else { "Locked" };
            CommandResult::ok(
                format!("{verb} {} component(s)", affected.len()),
                serde_json::json!({ "locked": !unlock, "components": affected }),
            )
        }
        Err(e) => CommandResult::err(e.to_string()),
    }
}

#[allow(clippy::too_many_arguments)]
pub fn cmd_place_auto(
    board_path: &Path,
    seed: u64,
    only_unplaced: bool,
    patterns: &[String],
    iterations: usize,
    channel_margin: f64,
    sides: &str,
    max_seconds: Option<f64>,
    out_path: Option<&Path>,
    want_render: bool,
    mcp_mode: bool,
) -> CommandResult {
    let mut board = try_cmd!(load_board(board_path));
    let side_policy = try_cmd!(SidePolicy::parse_arg(sides).map_err(CommandResult::err));
    let cfg = AutoPlaceConfig {
        seed,
        only_unplaced,
        component_patterns: parse_csv_or_all(patterns),
        iterations,
        channel_margin_mm: channel_margin,
        sides: side_policy,
        max_seconds,
        progress: !mcp_mode,
    };
    match auto_place(&mut board, &cfg) {
        Ok(report) => {
            let dst = out_path.unwrap_or(board_path);
            try_cmd!(save_board(&mut board, dst));
            let img = maybe_render_preview(&board, want_render, Vec::new(), None);
            let mut msg = format!(
                "Auto-placed {} movable component(s) (seed {}, HPWL {:.1} mm, crossings: {}, deficit cuts: {}, overlaps: {}, decouple violations: {}) -> {}",
                report.movable_components,
                report.seed,
                report.hpwl_mm,
                report.ratsnest_crossings,
                report.deficit_cuts,
                report.validation.overlaps.len(),
                report.validation.decouple_violations.len(),
                dst.display()
            );
            append_diagnostics(&mut msg, &report.validation.diagnostics, mcp_mode);
            CommandResult::ok(
                msg,
                serde_json::to_value(&report).unwrap_or(serde_json::Value::Null),
            )
            .with_image(img)
        }
        Err(e) => CommandResult::err(e.to_string()),
    }
}

pub fn cmd_estimate(board_path: &Path, want_render: bool, mcp_mode: bool) -> CommandResult {
    let board = try_cmd!(load_board(board_path));
    let report = estimate_routing_capacity(&board);
    let highlights: Vec<HighlightBox> = report
        .bottleneck_cuts
        .iter()
        .filter(|c| c.requested_tracks > c.total_estimated_capacity)
        .map(|c| HighlightBox {
            rect: c.region,
            label: format!(
                "{}/{} tracks",
                c.requested_tracks, c.total_estimated_capacity
            ),
            color_hex: "#e11d48".into(),
        })
        .collect();
    let img = maybe_render_preview(&board, want_render, highlights, None);

    let mut msg = format!(
        "Capacity estimate: score {:.1}, MST ratsnest {:.1} mm, {} crossing(s), {} cuts evaluated, {} deficit cut(s), {} pin-swap hint(s)",
        report.placement_score,
        report.total_ratsnest_mst_mm,
        report.ratsnest_crossings,
        report.evaluated_cuts,
        report.deficit_cuts,
        report.pin_swap_hints.len()
    );
    append_diagnostics(&mut msg, &report.diagnostics, mcp_mode);
    CommandResult::ok(
        msg,
        serde_json::to_value(&report).unwrap_or(serde_json::Value::Null),
    )
    .with_image(img)
}

pub fn cmd_snapshot(
    board_path: &Path,
    save_name: Option<&str>,
    restore_name: Option<&str>,
    list_flag: bool,
    compare_spec: Option<&str>,
) -> CommandResult {
    if let Some(name) = save_name {
        let mut board = try_cmd!(load_board(board_path));
        match save_snapshot(board_path, name, &mut board) {
            Ok(p) => CommandResult::ok(
                format!("Saved snapshot '{name}' at {}", p.display()),
                serde_json::json!({ "saved": name, "path": p }),
            ),
            Err(e) => CommandResult::err(e.to_string()),
        }
    } else if let Some(name) = restore_name {
        let mut snap = try_cmd!(
            load_snapshot(board_path, name).map_err(|e| CommandResult::err(e.to_string()))
        );
        try_cmd!(save_board(&mut snap, board_path));
        CommandResult::ok(
            format!("Restored board from snapshot '{name}'"),
            serde_json::json!({ "restored": name }),
        )
    } else if let Some(spec) = compare_spec {
        let (base_name, base_state, target_name, target_state) =
            if let Some((a, b)) = spec.split_once("..") {
                let sa = try_cmd!(load_snapshot(board_path, a.trim())
                    .map_err(|e| CommandResult::err(e.to_string())));
                let sb = try_cmd!(load_snapshot(board_path, b.trim())
                    .map_err(|e| CommandResult::err(e.to_string())));
                (a.trim().to_string(), sa, b.trim().to_string(), sb)
            } else {
                let sa = try_cmd!(load_snapshot(board_path, spec.trim())
                    .map_err(|e| CommandResult::err(e.to_string())));
                let cur = try_cmd!(load_board(board_path));
                (spec.trim().to_string(), sa, "current".to_string(), cur)
            };
        let diff = compare_states(&base_name, &base_state, &target_name, &target_state);
        CommandResult::ok(
            format!(
                "Snapshot diff {} -> {}: {} moved components, unrouted {} -> {}, track length delta {:+.2} mm, via delta {:+}",
                diff.base_name,
                diff.target_name,
                diff.moved_components.len(),
                diff.base_metrics.unrouted_nets.len(),
                diff.target_metrics.unrouted_nets.len(),
                diff.track_length_delta_mm,
                diff.via_count_delta
            ),
            serde_json::to_value(&diff).unwrap_or(serde_json::Value::Null),
        )
    } else {
        let _ = list_flag;
        match list_snapshots(board_path) {
            Ok(names) => CommandResult::ok(
                format!(
                    "Available snapshots ({}): {}",
                    names.len(),
                    names.join(", ")
                ),
                serde_json::json!({ "snapshots": names }),
            ),
            Err(e) => CommandResult::err(e.to_string()),
        }
    }
}
