use super::{
    load_board, parse_csv_list, parse_polyline, parse_rect_or_wh, save_board, CommandResult,
};
use kinection_kicad::{sync_board_from_ir, sync_board_from_netlist, FootprintSearchConfig};
use kinection_model::{
    BoardFrame, BoardState, Contour, CornerStyle, DesignRules, KeepoutZone, LayerStackup, Point2D,
};
use std::fs;
use std::path::{Path, PathBuf};

pub fn cmd_init(
    board_path: &Path,
    name: &str,
    layers: usize,
    thickness: f64,
    origin_x: f64,
    origin_y: f64,
    preset: Option<&str>,
    overwrite: bool,
) -> CommandResult {
    if board_path.exists() && !overwrite {
        return CommandResult::err(format!(
            "Board file '{}' already exists (pass --overwrite to replace)",
            board_path.display()
        ));
    }
    let stackup = try_cmd!(LayerStackup::from_layer_count(layers, thickness)
        .map_err(|e| CommandResult::err(e.to_string())));
    let rules = match preset.unwrap_or(if layers == 4 {
        "jlcpcb-4layer"
    } else {
        "jlcpcb-2layer"
    }) {
        "jlcpcb-4layer" => DesignRules::jlcpcb_4layer(),
        _ => DesignRules::jlcpcb_2layer(),
    };
    let mut state = BoardState::new(name, stackup, rules);
    state.frame = BoardFrame { origin_x, origin_y };
    try_cmd!(save_board(&mut state, board_path));
    CommandResult::ok(
        format!(
            "Initialized {} ({}-layer, {:.2} mm) at {}",
            name,
            layers,
            thickness,
            board_path.display()
        ),
        serde_json::json!({
            "board": board_path,
            "project_name": name,
            "layers": layers,
            "thickness_mm": thickness,
        }),
    )
}

fn parse_corner_override(spec: &str) -> Result<(Vec<usize>, CornerStyle), String> {
    let Some((which_raw, style_raw)) = spec.split_once(':') else {
        return Err(format!(
            "Expected --corner '<bl|br|tr|tl|sw|se|ne|nw|all>:<fillet=R|chamfer=D|sharp>', got '{spec}'"
        ));
    };
    let indices = match which_raw.trim().to_ascii_lowercase().as_str() {
        "bl" | "sw" | "bottom-left" => vec![0],
        "br" | "se" | "bottom-right" => vec![1],
        "tr" | "ne" | "top-right" => vec![2],
        "tl" | "nw" | "top-left" => vec![3],
        "all" | "*" => vec![0, 1, 2, 3],
        other => {
            return Err(format!(
                "Unknown corner '{other}' in '{spec}' (use bl, br, tr, tl, sw, se, ne, nw, or all)"
            ));
        }
    };
    let st = style_raw.trim().to_ascii_lowercase();
    let style = if st == "sharp" || st == "none" || st == "0" {
        CornerStyle::Sharp
    } else if let Some(v) = st
        .strip_prefix("fillet=")
        .or_else(|| st.strip_prefix("radius="))
    {
        let r = v
            .trim()
            .parse::<f64>()
            .map_err(|_| format!("Invalid fillet radius in '{spec}'"))?;
        if r < 0.0 {
            return Err(format!("Negative fillet radius in '{spec}'"));
        }
        CornerStyle::Fillet { radius_mm: r }
    } else if let Some(v) = st.strip_prefix("chamfer=") {
        let d = v
            .trim()
            .parse::<f64>()
            .map_err(|_| format!("Invalid chamfer size in '{spec}'"))?;
        if d < 0.0 {
            return Err(format!("Negative chamfer size in '{spec}'"));
        }
        CornerStyle::Chamfer { size_mm: d }
    } else {
        return Err(format!(
            "Invalid corner style '{style_raw}' in '{spec}' (use fillet=R, chamfer=D, or sharp)"
        ));
    };
    Ok((indices, style))
}

fn parse_cutout_circle(spec: &str) -> Result<Contour, String> {
    let parts: Vec<&str> = spec.split(',').map(str::trim).collect();
    if parts.len() != 3 {
        return Err(format!("Expected --cutout-circle 'u,v,r', got '{spec}'"));
    }
    let u = parts[0]
        .parse::<f64>()
        .map_err(|_| format!("Invalid u in --cutout-circle '{spec}'"))?;
    let v = parts[1]
        .parse::<f64>()
        .map_err(|_| format!("Invalid v in --cutout-circle '{spec}'"))?;
    let r = parts[2]
        .parse::<f64>()
        .map_err(|_| format!("Invalid radius in --cutout-circle '{spec}'"))?;
    if r <= 0.0 {
        return Err(format!("Circle cutout radius must be > 0 in '{spec}'"));
    }
    Ok(Contour::circle(Point2D::new(u, v), r))
}

fn parse_cutout_slot(spec: &str) -> Result<Contour, String> {
    let parts: Vec<&str> = spec.split(',').map(str::trim).collect();
    if parts.len() != 5 {
        return Err(format!(
            "Expected --cutout-slot 'u0,v0,u1,v1,width', got '{spec}'"
        ));
    }
    let u0 = parts[0]
        .parse::<f64>()
        .map_err(|_| format!("Invalid u0 in --cutout-slot '{spec}'"))?;
    let v0 = parts[1]
        .parse::<f64>()
        .map_err(|_| format!("Invalid v0 in --cutout-slot '{spec}'"))?;
    let u1 = parts[2]
        .parse::<f64>()
        .map_err(|_| format!("Invalid u1 in --cutout-slot '{spec}'"))?;
    let v1 = parts[3]
        .parse::<f64>()
        .map_err(|_| format!("Invalid v1 in --cutout-slot '{spec}'"))?;
    let width = parts[4]
        .parse::<f64>()
        .map_err(|_| format!("Invalid width in --cutout-slot '{spec}'"))?;
    if width <= 0.0 {
        return Err(format!("Slot cutout width must be > 0 in '{spec}'"));
    }
    Ok(Contour::slot(
        Point2D::new(u0, v0),
        Point2D::new(u1, v1),
        width,
    ))
}

pub fn cmd_outline(
    board_path: &Path,
    from_kicad: Option<&Path>,
    rect: Option<&str>,
    radius: Option<f64>,
    chamfer: Option<f64>,
    corner_specs: &[String],
    polygon: Option<&str>,
    cutout_rects: &[String],
    cutout_circles: &[String],
    cutout_slots: &[String],
    cutout_polys: &[String],
    clear_cutouts: bool,
) -> CommandResult {
    let mut board = try_cmd!(load_board(board_path));
    if let Some(pcb_path) = from_kicad {
        let imported = try_cmd!(kinection_kicad::import_outline_from_kicad_pcb(
            pcb_path,
            &board.frame
        )
        .map_err(|e| CommandResult::err(e.to_string())));
        board.outline.outer = imported.outer;
        // Replace existing cutouts with those from the imported KiCad PCB so repeated
        // `--from-kicad` updates after mechanical changes do not duplicate cutouts (#36).
        board.outline.cutouts = imported.cutouts;
    } else if clear_cutouts {
        board.outline.cutouts.clear();
    }
    if let Some(r_str) = rect {
        let r = try_cmd!(parse_rect_or_wh(r_str).map_err(CommandResult::err));
        let base_corner = if let Some(rad) = radius.filter(|&x| x > 0.0) {
            CornerStyle::Fillet { radius_mm: rad }
        } else if let Some(ch) = chamfer.filter(|&x| x > 0.0) {
            CornerStyle::Chamfer { size_mm: ch }
        } else {
            CornerStyle::Sharp
        };
        let mut corners = [base_corner; 4];
        for cs in corner_specs {
            let (idxs, style) = try_cmd!(parse_corner_override(cs).map_err(CommandResult::err));
            for idx in idxs {
                corners[idx] = style;
            }
        }
        board.outline.outer = Contour::rect_with_corners(r.u0, r.v0, r.u1, r.v1, corners);
    } else if let Some(p_str) = polygon {
        let pts = try_cmd!(parse_polyline(p_str).map_err(CommandResult::err));
        if pts.len() < 3 {
            return CommandResult::err("Outline polygon requires at least 3 vertices");
        }
        board.outline.outer = Contour::from_polygon(&pts);
    }
    for cr in cutout_rects {
        let r = try_cmd!(parse_rect_or_wh(cr).map_err(CommandResult::err));
        board
            .outline
            .cutouts
            .push(Contour::rect(r.u0, r.v0, r.u1, r.v1));
    }
    for cc in cutout_circles {
        let c = try_cmd!(parse_cutout_circle(cc).map_err(CommandResult::err));
        board.outline.cutouts.push(c);
    }
    for cs in cutout_slots {
        let c = try_cmd!(parse_cutout_slot(cs).map_err(CommandResult::err));
        board.outline.cutouts.push(c);
    }
    for cp in cutout_polys {
        let pts = try_cmd!(parse_polyline(cp).map_err(CommandResult::err));
        if pts.len() < 3 {
            return CommandResult::err("Cutout polygon requires at least 3 vertices");
        }
        board.outline.cutouts.push(Contour::from_polygon(&pts));
    }
    try_cmd!(save_board(&mut board, board_path));
    let bbox = board.outline.bbox();
    CommandResult::ok(
        format!(
            "Updated board outline (bbox: {:?}, cutouts: {})",
            bbox,
            board.outline.cutouts.len()
        ),
        serde_json::json!({
            "bbox": bbox,
            "cutout_count": board.outline.cutouts.len(),
        }),
    )
}

pub fn cmd_keepout(
    board_path: &Path,
    add_name: Option<&str>,
    remove_name: Option<&str>,
    rect: Option<&str>,
    polygon: Option<&str>,
    layers: &[String],
    forbid: &[String],
    router_only: bool,
    allow_nets: &[String],
) -> CommandResult {
    let mut board = try_cmd!(load_board(board_path));
    if let Some(rm) = remove_name {
        board.keepouts.retain(|k| k.name != rm);
    }
    if let Some(name) = add_name {
        let poly = if let Some(rs) = rect {
            try_cmd!(parse_rect_or_wh(rs).map_err(CommandResult::err)).to_polygon()
        } else if let Some(ps) = polygon {
            let p = try_cmd!(parse_polyline(ps).map_err(CommandResult::err));
            if p.len() < 3 {
                return CommandResult::err("Keepout polygon needs >= 3 vertices");
            }
            p
        } else {
            return CommandResult::err("--add requires --rect or --polygon");
        };
        let layer_list = {
            let l = parse_csv_list(layers);
            if l.is_empty() {
                vec!["*.Cu".into()]
            } else {
                l
            }
        };
        let forbid_tokens = parse_csv_list(forbid);
        let kz = KeepoutZone {
            name: name.to_string(),
            layers: layer_list,
            polygon: poly,
            forbid_footprints: forbid_tokens.is_empty()
                || forbid_tokens
                    .iter()
                    .any(|f| f == "footprints" || f == "all"),
            forbid_tracks: forbid_tokens.iter().any(|f| f == "tracks" || f == "all"),
            forbid_vias: forbid_tokens.iter().any(|f| f == "vias" || f == "all"),
            forbid_copperpour: forbid_tokens
                .iter()
                .any(|f| f == "copperpour" || f == "pours" || f == "all"),
            router_only,
            allow_nets: parse_csv_list(allow_nets),
        };
        board.keepouts.retain(|k| k.name != name);
        board.keepouts.push(kz);
    }
    try_cmd!(save_board(&mut board, board_path));
    CommandResult::ok(
        format!("Board now has {} keepout zone(s)", board.keepouts.len()),
        serde_json::json!({ "keepouts": board.keepouts }),
    )
}

pub fn cmd_sync(
    board_path: &Path,
    ir_path: Option<&Path>,
    netlist_path: Option<&Path>,
    kinema_toml_path: Option<&Path>,
    fp_lib_table: Option<PathBuf>,
    kicad_footprint_dir: Option<PathBuf>,
    search_paths: Vec<PathBuf>,
    mcp_mode: bool,
) -> CommandResult {
    let mut board = if board_path.exists() {
        try_cmd!(load_board(board_path))
    } else {
        BoardState::new(
            "kinection_board",
            LayerStackup::two_layer(1.6),
            DesignRules::jlcpcb_2layer(),
        )
    };

    let toml_content = match kinema_toml_path {
        Some(p) => Some(try_cmd!(fs::read_to_string(p).map_err(|e| {
            CommandResult::err(format!("Failed to read '{}': {e}", p.display()))
        }))),
        None => {
            let default_toml = Path::new("kinema.toml");
            if default_toml.exists() {
                fs::read_to_string(default_toml).ok()
            } else {
                None
            }
        }
    };

    let parent_or_dot = |p: &Path| -> PathBuf {
        match p.parent() {
            Some(par) if !par.as_os_str().is_empty() => par.to_path_buf(),
            _ => PathBuf::from("."),
        }
    };
    let project_dir = Some(if let Some(kp) = kinema_toml_path {
        parent_or_dot(kp)
    } else if Path::new("kinema.toml").exists() {
        PathBuf::from(".")
    } else if let Some(irp) = ir_path {
        parent_or_dot(irp)
    } else {
        parent_or_dot(board_path)
    });

    let search = FootprintSearchConfig {
        project_dir,
        fp_lib_table,
        kicad_config_dir: None,
        kicad_footprint_dir,
        search_paths,
    };

    let sync_res = if let Some(irp) = ir_path {
        let raw = try_cmd!(fs::read_to_string(irp).map_err(|e| {
            CommandResult::err(format!("Failed to read IR '{}': {e}", irp.display()))
        }));
        sync_board_from_ir(&mut board, &raw, toml_content.as_deref(), &search)
    } else if let Some(np) = netlist_path {
        let raw = try_cmd!(fs::read_to_string(np).map_err(|e| {
            CommandResult::err(format!("Failed to read netlist '{}': {e}", np.display()))
        }));
        sync_board_from_netlist(&mut board, &raw, toml_content.as_deref(), &search)
    } else {
        return CommandResult::err("Specify --ir <ir.json> or --netlist <board.net>");
    };

    match sync_res {
        Ok(report) => {
            try_cmd!(save_board(&mut board, board_path));
            let summary = format!(
                "Synchronized '{}': {} components (+{} added, ~{} updated, -{} removed), {} nets",
                report.top_module,
                report.total_components,
                report.added_components.len(),
                report.updated_components.len(),
                report.removed_components.len(),
                report.total_nets
            );
            CommandResult::ok(
                summary,
                serde_json::to_value(&report).unwrap_or(serde_json::Value::Null),
            )
        }
        Err(e) => {
            let diags = e.diagnostics();
            if !diags.is_empty() {
                let lines: Vec<String> = diags
                    .iter()
                    .map(|d| d.format_agent_line(mcp_mode))
                    .collect();
                CommandResult::err_structured(
                    lines.join("\n"),
                    serde_json::json!({ "error": e.to_string(), "diagnostics": diags }),
                )
            } else {
                CommandResult::err(e.to_string())
            }
        }
    }
}
