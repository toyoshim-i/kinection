use super::{
    append_diagnostics, load_board, maybe_render_preview, parse_csv_list, parse_opt_rect,
    parse_polyline, parse_rect_or_wh, save_board, CommandResult,
};
use kinection_finish::{
    apply_copper_pour, audit_board, auto_place_silkscreen_with_options, cleanup_copper,
    render_board, set_silkscreen, set_silkscreen_with_size, HighlightBox, PourConfig,
    RenderOptions, SilkOptions,
};
use kinection_kicad::{
    export_gerbers_and_fab, export_kicad_pro_and_dru, refill_kicad_zones, run_kicad_drc,
    write_kicad_pcb,
};
use kinection_model::{summarize_metrics, Rect2D, ZoneConnect};
use kinection_place::validate_placement;
use std::fs;
use std::path::Path;

#[allow(clippy::too_many_arguments)]
pub fn cmd_pour(
    board_path: &Path,
    net: &str,
    layers: &[String],
    polygon: Option<&str>,
    inset: f64,
    priority: u32,
    clearance: Option<f64>,
    stitch_pitch: Option<f64>,
    no_stitch: bool,
    pad_connects: &[String],
    net_connects: &[String],
    fix_starved: bool,
    want_render: bool,
    mcp_mode: bool,
) -> CommandResult {
    let mut board = try_cmd!(load_board(board_path));

    // Apply any explicit per-net or per-pad zone connection overrides (#41).
    for spec in net_connects {
        let Some((target_net, mode_str)) = spec.split_once('=') else {
            return CommandResult::err(format!(
                "Expected --net-connect 'NET=solid|thermal|none', got '{spec}'"
            ));
        };
        let zc = try_cmd!(ZoneConnect::parse_str(mode_str).map_err(CommandResult::err));
        let Some(nd) = board.nets.iter_mut().find(|n| n.name == target_net.trim()) else {
            return CommandResult::err(format!("Net '{}' not found", target_net.trim()));
        };
        nd.zone_connect = Some(zc);
    }
    for spec in pad_connects {
        let Some((lhs, mode_str)) = spec.split_once('=') else {
            return CommandResult::err(format!(
                "Expected --pad-connect 'REF.PAD=solid|thermal|none', got '{spec}'"
            ));
        };
        let Some((comp_key, pad_num)) = lhs.rsplit_once('.') else {
            return CommandResult::err(format!(
                "Expected 'REF.PAD' on left side of --pad-connect, got '{lhs}'"
            ));
        };
        let zc = try_cmd!(ZoneConnect::parse_str(mode_str).map_err(CommandResult::err));
        let Some(comp) = board.find_component_mut(comp_key.trim()) else {
            return CommandResult::err(format!("Component '{}' not found", comp_key.trim()));
        };
        let Some(binding) = comp
            .pads
            .iter_mut()
            .find(|p| p.pad_number == pad_num.trim())
        else {
            return CommandResult::err(format!(
                "Pad '{}' not found on component '{}'",
                pad_num.trim(),
                comp_key.trim()
            ));
        };
        binding.zone_connect = Some(zc);
    }

    let layer_list = {
        let l = parse_csv_list(layers);
        if l.is_empty() {
            vec!["F.Cu".into(), "B.Cu".into()]
        } else {
            l
        }
    };
    let poly = match polygon {
        Some(ps) => {
            let p = try_cmd!(parse_polyline(ps).map_err(CommandResult::err));
            if p.len() < 3 {
                return CommandResult::err("Pour polygon needs >= 3 vertices");
            }
            Some(p)
        }
        None => None,
    };
    let cfg = PourConfig {
        net: net.to_string(),
        layers: layer_list,
        polygon: poly,
        outline_inset_mm: inset,
        priority,
        clearance_mm: clearance,
        stitch_pitch_mm: if no_stitch {
            None
        } else {
            Some(stitch_pitch.unwrap_or(4.5))
        },
        fix_starved,
        ..Default::default()
    };
    match apply_copper_pour(&mut board, &cfg) {
        Ok(rep) => {
            try_cmd!(save_board(&mut board, board_path));
            let img = maybe_render_preview(&board, want_render, Vec::new(), None);
            let mut msg = format!(
                "Applied '{}' pour: {} zone(s), {} stitch via(s) ({} unanchored pruned), {} isolated island(s), {} unreached pad(s), {} starved thermal pad(s)",
                rep.net,
                rep.zones_updated,
                rep.stitch_vias_added,
                rep.stitch_vias_pruned,
                rep.isolated_island_count,
                rep.unreached_pads.len(),
                rep.starved_thermals.len()
            );
            for st in &rep.starved_thermals {
                let res_note = match st.resolved_to {
                    Some(zc) => format!(" -> set zone_connect={zc:?}"),
                    None => String::new(),
                };
                msg.push_str(&format!(
                    "\n  starved thermal: {}.{} on {} ({} spoke(s), track/via={}{} at ({:.2}, {:.2}))",
                    st.refdes,
                    st.pad,
                    st.layer,
                    st.spoke_count,
                    st.has_track_or_via,
                    res_note,
                    st.location.u,
                    st.location.v
                ));
            }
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

pub fn cmd_cleanup(board_path: &Path) -> CommandResult {
    let mut board = try_cmd!(load_board(board_path));
    let rep = cleanup_copper(&mut board);
    try_cmd!(save_board(&mut board, board_path));
    CommandResult::ok(
        format!(
            "Cleaned copper: {} dangling stub(s), {} zero-length segment(s), {} orphan via(s), {} single-layer stitch via(s) removed",
            rep.dangling_segments_removed,
            rep.zero_length_removed,
            rep.orphan_vias_removed,
            rep.dangling_stitch_vias_removed
        ),
        serde_json::to_value(rep).unwrap_or(serde_json::Value::Null),
    )
}

pub fn cmd_silk(
    board_path: &Path,
    auto_mode: bool,
    overwrite: bool,
    hide_unresolved: bool,
    set_spec: Option<&str>,
    size_mm: Option<f64>,
    hide_target: Option<&str>,
) -> CommandResult {
    let mut board = try_cmd!(load_board(board_path));
    if let Some(target) = hide_target {
        if let Err(e) = set_silkscreen(&mut board, target, 0.0, 0.0, 0.0, true) {
            return CommandResult::err(e.to_string());
        }
    }
    if let Some(spec) = set_spec {
        let Some((target, rhs)) = spec.split_once('=') else {
            return CommandResult::err("Expected --set 'path=du,dv[,rot]'");
        };
        let parts: Vec<&str> = rhs.split(',').map(str::trim).collect();
        if parts.len() != 2 && parts.len() != 3 {
            return CommandResult::err("Expected 'du,dv[,rot]' in --set");
        }
        let Ok(du) = parts[0].parse::<f64>() else {
            return CommandResult::err("Invalid du in --set");
        };
        let Ok(dv) = parts[1].parse::<f64>() else {
            return CommandResult::err("Invalid dv in --set");
        };
        let rot = if parts.len() == 3 {
            match parts[2].parse::<f64>() {
                Ok(r) => r,
                Err(_) => return CommandResult::err("Invalid rot in --set"),
            }
        } else {
            0.0
        };
        if let Err(e) =
            set_silkscreen_with_size(&mut board, target.trim(), du, dv, rot, false, size_mm)
        {
            return CommandResult::err(e.to_string());
        }
    }
    let rep = if auto_mode || (set_spec.is_none() && hide_target.is_none()) {
        Some(auto_place_silkscreen_with_options(
            &mut board,
            SilkOptions {
                overwrite_existing: overwrite,
                hide_unresolved,
            },
        ))
    } else {
        None
    };
    try_cmd!(save_board(&mut board, board_path));
    CommandResult::ok(
        match &rep {
            Some(r) if !r.unresolved_refs.is_empty() => format!(
                "Placed {} silkscreen label(s) ({} collision-free, {} unresolved: {})",
                r.placed_count,
                r.collision_free_count,
                r.unresolved_count,
                r.unresolved_refs.join(", ")
            ),
            Some(r) => format!(
                "Placed {} silkscreen label(s) ({} collision-free, {} unresolved)",
                r.placed_count, r.collision_free_count, r.unresolved_count
            ),
            None => "Updated silkscreen override".to_string(),
        },
        serde_json::json!({ "auto_report": rep }),
    )
}

pub fn cmd_audit(board_path: &Path) -> CommandResult {
    let board = try_cmd!(load_board(board_path));
    let report = audit_board(&board);
    let summary = &report.summary;
    let msg = format!(
        "SI audit: {} ({} flagged return path(s), {} diffpair crossing(s), {} active pour island(s), {} 90-deg bend(s) [{} high-priority], {} footprint-copper violation(s), {} mask-opening violation(s), {} outline error(s))",
        if report.passed { "PASSED" } else { "ISSUES FOUND" },
        summary.flagged_return_paths,
        summary.diffpair_crossings,
        summary.active_pour_islands,
        summary.bends_90deg,
        summary.high_priority_bends_90deg,
        summary.footprint_copper_violations,
        summary.mask_opening_violations,
        summary.outline_errors
    );
    CommandResult::ok(
        msg,
        serde_json::to_value(&report).unwrap_or(serde_json::Value::Null),
    )
}

pub fn cmd_inspect(board_path: &Path) -> CommandResult {
    let board = try_cmd!(load_board(board_path));
    let metrics = summarize_metrics(&board);
    let placement_val = validate_placement(&board);
    let mut net_lengths = Vec::new();
    for net in &board.nets {
        let conn = board.net_connectivity(&net.name);
        if conn.track_length_mm > 0.0
            || conn.via_count > 0
            || net.pads.len() >= 2
            || conn.total_pads >= 2
        {
            net_lengths.push(serde_json::json!({
                "net": net.name,
                "role": net.role,
                "routed": conn.is_fully_routed(),
                "length_mm": conn.total_routed_length_mm,
                "vias": conn.via_count,
                "clusters": conn.pad_clusters.len(),
            }));
        }
    }
    let components: Vec<serde_json::Value> = board
        .components
        .iter()
        .map(|c| {
            serde_json::json!({
                "path": c.path,
                "refdes": c.refdes,
                "footprint": c.footprint_id,
                "placement": c.placement,
                "constraint": c.constraint,
                "block_id": c.block_id,
            })
        })
        .collect();

    let outline_diagnostics = board.validate_outline();
    let mut summary = format!(
        "Board '{}': {}/{} placed, {}/{} signal/power nets routed, {:.1} mm tracks, {} vias, {} overlaps",
        board.project_name,
        metrics.placed_components,
        metrics.total_components,
        metrics.fully_routed_nets,
        metrics.signal_power_nets,
        metrics.total_track_length_mm,
        metrics.total_vias,
        placement_val.overlaps.len()
    );
    if !outline_diagnostics.is_empty() {
        summary.push_str(&format!(", {} outline error(s)", outline_diagnostics.len()));
        append_diagnostics(&mut summary, &outline_diagnostics, false);
    }
    CommandResult::ok(
        summary,
        serde_json::json!({
            "project_name": board.project_name,
            "stackup": board.stackup,
            "outline_bbox": board.outline.bbox(),
            "outline_diagnostics": outline_diagnostics,
            "metrics": metrics,
            "placement_validation": placement_val,
            "blocks": board.blocks.keys().collect::<Vec<_>>(),
            "corridors": board.corridors.keys().collect::<Vec<_>>(),
            "components": components,
            "nets": net_lengths,
        }),
    )
}

pub fn cmd_render(
    board_path: &Path,
    output: Option<&Path>,
    svg_output: Option<&Path>,
    zoom: Option<&str>,
    width_px: u32,
    height_px: u32,
    layers: &[String],
    only_nets: &[String],
    hide_ratsnest: &[String],
    no_ratsnest: bool,
    no_grid: bool,
    mirror_back: bool,
    highlights_raw: &[String],
    return_mcp_image: bool,
) -> CommandResult {
    let board = try_cmd!(load_board(board_path));
    let zoom_rect = try_cmd!(parse_opt_rect(zoom));
    let mut highlights = Vec::new();
    for h in highlights_raw {
        let (rect_s, label) = h.split_once(':').unwrap_or((h.as_str(), "focus"));
        let rect = try_cmd!(parse_rect_or_wh(rect_s).map_err(CommandResult::err));
        highlights.push(HighlightBox {
            rect,
            label: label.to_string(),
            color_hex: "#e11d48".into(),
        });
    }
    let hide_rn = {
        let list = parse_csv_list(hide_ratsnest);
        if list.is_empty() {
            vec!["GND".into(), "AGND".into()]
        } else {
            list
        }
    };
    let opts = RenderOptions {
        width_px,
        height_px,
        zoom: zoom_rect,
        layers: parse_csv_list(layers),
        only_nets: parse_csv_list(only_nets),
        hide_ratsnest_nets: hide_rn,
        show_ratsnest: !no_ratsnest,
        show_grid: !no_grid,
        show_courtyards: true,
        show_labels: true,
        mirror_back,
        highlights,
    };
    let rendered =
        try_cmd!(render_board(&board, &opts).map_err(|e| CommandResult::err(e.to_string())));

    let mut written = Vec::new();
    if let Some(out) = output {
        if let Some(p) = out.parent() {
            if !p.as_os_str().is_empty() {
                let _ = fs::create_dir_all(p);
            }
        }
        let is_svg = out
            .extension()
            .and_then(|e| e.to_str())
            .is_some_and(|e| e.eq_ignore_ascii_case("svg"));
        let res = if is_svg {
            fs::write(out, &rendered.svg)
        } else {
            fs::write(out, &rendered.png_bytes)
        };
        if let Err(e) = res {
            return CommandResult::err(format!("Failed to write '{}': {e}", out.display()));
        }
        written.push(out.display().to_string());
    }
    if let Some(svg_out) = svg_output {
        if let Some(p) = svg_out.parent() {
            if !p.as_os_str().is_empty() {
                let _ = fs::create_dir_all(p);
            }
        }
        if let Err(e) = fs::write(svg_out, &rendered.svg) {
            return CommandResult::err(format!("Failed to write '{}': {e}", svg_out.display()));
        }
        written.push(svg_out.display().to_string());
    }

    let img = if return_mcp_image {
        Some(rendered.png_base64())
    } else {
        None
    };

    CommandResult::ok(
        format!(
            "Rendered board view [{:.1}, {:.1} .. {:.1}, {:.1}] ({}x{} px){}",
            rendered.view_rect.u0,
            rendered.view_rect.v0,
            rendered.view_rect.u1,
            rendered.view_rect.v1,
            rendered.width_px,
            rendered.height_px,
            if written.is_empty() {
                String::new()
            } else {
                format!(" -> {}", written.join(", "))
            }
        ),
        serde_json::json!({
            "width_px": rendered.width_px,
            "height_px": rendered.height_px,
            "view_rect": rendered.view_rect,
            "files": written,
        }),
    )
    .with_image(img)
}

pub fn cmd_export_kicad(
    board_path: &Path,
    output: &Path,
    write_rules: bool,
    no_refill_zones: bool,
) -> CommandResult {
    let board = try_cmd!(load_board(board_path));
    if let Err(e) = write_kicad_pcb(&board, output) {
        return CommandResult::err(e.to_string());
    }
    let mut written = vec![output.display().to_string()];
    if write_rules {
        match export_kicad_pro_and_dru(&board) {
            Ok((pro, dru)) => {
                let pro_p = output.with_extension("kicad_pro");
                let dru_p = output.with_extension("kicad_dru");
                if let Err(e) = fs::write(&pro_p, pro) {
                    return CommandResult::err(format!("Failed writing .kicad_pro: {e}"));
                }
                if let Err(e) = fs::write(&dru_p, dru) {
                    return CommandResult::err(format!("Failed writing .kicad_dru: {e}"));
                }
                written.push(pro_p.display().to_string());
                written.push(dru_p.display().to_string());
            }
            Err(e) => return CommandResult::err(e.to_string()),
        }
    }

    let mut zones_refilled = false;
    let mut note = String::new();
    if !board.zones.is_empty() {
        if no_refill_zones {
            note = " (zones unfilled; run 'kicad-cli pcb drc --refill-zones --save-board' before Gerber export or DRC)".into();
        } else {
            match refill_kicad_zones(&board, output) {
                Ok(true) => {
                    zones_refilled = true;
                    note = " (copper zones refilled)".into();
                }
                Ok(false) => {
                    note = " (warning: kicad-cli unavailable, copper zones are unfilled; run 'kicad-cli pcb drc --refill-zones --save-board' before Gerber export or DRC)".into();
                }
                Err(e) => {
                    note =
                        format!(" (warning: zone refill failed: {e}; copper zones are unfilled)");
                }
            }
        }
    }

    CommandResult::ok(
        format!("Exported KiCad output: {}{note}", written.join(", ")),
        serde_json::json!({ "files": written, "zones_refilled": zones_refilled }),
    )
}

pub fn cmd_drc(
    board_path: &Path,
    kicad_pcb: Option<&Path>,
    refill_zones: bool,
    export_fab: Option<&Path>,
    want_render: bool,
    mcp_mode: bool,
) -> CommandResult {
    let board = try_cmd!(load_board(board_path));
    let default_pcb = board_path.with_extension("kicad_pcb");
    let pcb_path = kicad_pcb.unwrap_or(&default_pcb);
    if let Err(e) = write_kicad_pcb(&board, pcb_path) {
        return CommandResult::err(e.to_string());
    }

    let report = try_cmd!(run_kicad_drc(&board, pcb_path, refill_zones)
        .map_err(|e| CommandResult::err(e.to_string())));

    let mut fab_files = Vec::new();
    if report.passed {
        if let Some(fab_dir) = export_fab {
            match export_gerbers_and_fab(pcb_path, fab_dir) {
                Ok(files) => {
                    fab_files = files.into_iter().map(|p| p.display().to_string()).collect();
                }
                Err(e) => return CommandResult::err(e.to_string()),
            }
        }
    }

    let highlights: Vec<HighlightBox> = report
        .diagnostics
        .iter()
        .filter_map(|d| {
            let r = d.region.or_else(|| {
                d.location
                    .map(|p| Rect2D::new(p.u - 1.5, p.v - 1.5, p.u + 1.5, p.v + 1.5))
            })?;
            Some(HighlightBox {
                rect: r,
                label: "DRC".into(),
                color_hex: "#dc2626".into(),
            })
        })
        .collect();
    let img = maybe_render_preview(&board, want_render, highlights, None);

    let mut msg = format!(
        "KiCad DRC on {}: {} ({} violation(s), {} unconnected)",
        pcb_path.display(),
        if report.passed { "PASSED" } else { "FAILED" },
        report.violation_count,
        report.unconnected_count
    );
    append_diagnostics(&mut msg, &report.diagnostics, mcp_mode);
    let payload = serde_json::json!({
        "passed": report.passed,
        "pcb_path": pcb_path,
        "violation_count": report.violation_count,
        "unconnected_count": report.unconnected_count,
        "diagnostics": report.diagnostics,
        "fab_files": fab_files,
    });
    if report.passed {
        CommandResult::ok(msg, payload).with_image(img)
    } else {
        CommandResult::err_structured(msg, payload).with_image(img)
    }
}
