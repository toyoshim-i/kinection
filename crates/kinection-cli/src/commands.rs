#![allow(clippy::too_many_arguments)]

use agent_man::mcp::ToolResult;
use kinection_finish::{
    HighlightBox, PourConfig, RenderOptions, apply_copper_pour, auto_place_silkscreen,
    cleanup_copper, render_board, set_silkscreen,
};
use kinection_kicad::{
    FootprintSearchConfig, export_gerbers_and_fab, export_kicad_pro_and_dru, run_kicad_drc,
    sync_board_from_ir, sync_board_from_netlist, write_kicad_pcb,
};
use kinection_model::{
    BoardFrame, BoardState, ComponentSide, Contour, CornerStyle, DesignRules, KeepoutZone,
    LayerRegionCost, LayerStackup, Placement, PlacementConstraint, Point2D, Provenance, Rect2D,
    RoutingCorridor, compare_states, list_snapshots, load_snapshot, save_snapshot,
    summarize_metrics,
};
use kinection_place::{
    AutoPlaceConfig, align_components, auto_place, define_block, dissolve_block,
    estimate_routing_capacity, move_block, move_component, nudge_component, set_lock,
    set_placements_batch, validate_placement,
};
use kinection_route::{
    AutoRouteConfig, DiffPairManualSpec, FanoutConfig, ManualRouteSpec, TuneConfig,
    add_manual_diffpair_checked, add_manual_route_checked, auto_route, clear_routes,
    generate_fanout, set_routes_locked, tune_lengths,
};
use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::ExitCode;

pub struct CommandResult {
    pub text: String,
    pub structured: Option<serde_json::Value>,
    pub image_png_base64: Option<String>,
    pub is_error: bool,
}

impl CommandResult {
    pub fn ok(text: impl Into<String>, structured: serde_json::Value) -> Self {
        Self {
            text: text.into(),
            structured: Some(structured),
            image_png_base64: None,
            is_error: false,
        }
    }

    pub fn text_only(text: impl Into<String>) -> Self {
        Self {
            text: text.into(),
            structured: None,
            image_png_base64: None,
            is_error: false,
        }
    }

    pub fn err(msg: impl Into<String>) -> Self {
        Self {
            text: msg.into(),
            structured: None,
            image_png_base64: None,
            is_error: true,
        }
    }

    pub fn err_structured(msg: impl Into<String>, structured: serde_json::Value) -> Self {
        Self {
            text: msg.into(),
            structured: Some(structured),
            image_png_base64: None,
            is_error: true,
        }
    }

    pub fn with_image(mut self, png_base64: Option<String>) -> Self {
        self.image_png_base64 = png_base64;
        self
    }

    pub fn print_cli(&self, json_output: bool) {
        if json_output {
            if let Some(st) = &self.structured {
                let s = serde_json::to_string_pretty(st).unwrap_or_else(|_| self.text.clone());
                if self.is_error {
                    eprintln!("{s}");
                } else {
                    println!("{s}");
                }
                return;
            }
        }
        if self.is_error {
            eprintln!("{}", self.text.trim_end());
        } else {
            println!("{}", self.text.trim_end());
        }
    }

    pub fn exit_code(&self) -> ExitCode {
        if self.is_error {
            ExitCode::from(1)
        } else {
            ExitCode::SUCCESS
        }
    }

    pub fn to_tool_result(&self) -> ToolResult {
        let mut res = if let Some(b64) = &self.image_png_base64 {
            ToolResult::text_and_image(self.text.clone(), b64.clone(), "image/png")
        } else {
            ToolResult::text(self.text.clone())
        };
        if let Some(st) = &self.structured {
            res = res.with_structured(st.clone());
        }
        if self.is_error {
            res = res.as_error();
        }
        res
    }
}

pub fn parse_csv_list(items: &[String]) -> Vec<String> {
    items
        .iter()
        .flat_map(|s| s.split(','))
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(str::to_string)
        .collect()
}

pub fn parse_point(s: &str) -> Result<Point2D, String> {
    let parts: Vec<&str> = s.split(',').map(str::trim).collect();
    if parts.len() != 2 {
        return Err(format!("Expected 'u,v' coordinate, got '{s}'"));
    }
    let u = parts[0]
        .parse::<f64>()
        .map_err(|_| format!("Invalid u coordinate in '{s}'"))?;
    let v = parts[1]
        .parse::<f64>()
        .map_err(|_| format!("Invalid v coordinate in '{s}'"))?;
    Ok(Point2D::new(u, v))
}

pub fn parse_rect_or_wh(s: &str) -> Result<Rect2D, String> {
    let parts: Vec<&str> = s.split(',').map(str::trim).collect();
    match parts.len() {
        2 => {
            let w = parts[0]
                .parse::<f64>()
                .map_err(|_| format!("Invalid width in '{s}'"))?;
            let h = parts[1]
                .parse::<f64>()
                .map_err(|_| format!("Invalid height in '{s}'"))?;
            Ok(Rect2D::new(0.0, 0.0, w, h))
        }
        4 => {
            let u0 = parts[0]
                .parse::<f64>()
                .map_err(|_| format!("Invalid u0 in '{s}'"))?;
            let v0 = parts[1]
                .parse::<f64>()
                .map_err(|_| format!("Invalid v0 in '{s}'"))?;
            let u1 = parts[2]
                .parse::<f64>()
                .map_err(|_| format!("Invalid u1 in '{s}'"))?;
            let v1 = parts[3]
                .parse::<f64>()
                .map_err(|_| format!("Invalid v1 in '{s}'"))?;
            Ok(Rect2D::new(u0, v0, u1, v1))
        }
        _ => Err(format!(
            "Expected 'w,h' or 'u0,v0,u1,v1' rectangle, got '{s}'"
        )),
    }
}

pub fn parse_polyline(s: &str) -> Result<Vec<Point2D>, String> {
    let mut pts = Vec::new();
    for tok in s.split(';').map(str::trim).filter(|t| !t.is_empty()) {
        pts.push(parse_point(tok)?);
    }
    if pts.len() < 2 {
        return Err(format!(
            "Expected at least 2 semicolon-separated 'u,v' points in '{s}'"
        ));
    }
    Ok(pts)
}

fn maybe_render_preview(
    board: &BoardState,
    want_render: bool,
    highlights: Vec<HighlightBox>,
    zoom: Option<Rect2D>,
) -> Option<String> {
    if !want_render {
        return None;
    }
    let opts = RenderOptions {
        width_px: 1000,
        height_px: 720,
        zoom,
        highlights,
        ..Default::default()
    };
    render_board(board, &opts).ok().map(|r| r.png_base64())
}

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
    let stackup = match LayerStackup::from_layer_count(layers, thickness) {
        Ok(s) => s,
        Err(e) => return CommandResult::err(e.to_string()),
    };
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
    if let Err(e) = state.save_to_path(board_path) {
        return CommandResult::err(e.to_string());
    }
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
    } else if let Some(v) = st.strip_prefix("fillet=").or_else(|| st.strip_prefix("radius=")) {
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
        return Err(format!(
            "Expected --cutout-circle 'u,v,r', got '{spec}'"
        ));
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
    Ok(Contour::slot(Point2D::new(u0, v0), Point2D::new(u1, v1), width))
}

#[allow(clippy::too_many_arguments)]
pub fn cmd_outline(
    board_path: &Path,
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
    let mut board = match BoardState::load_from_path(board_path) {
        Ok(b) => b,
        Err(e) => return CommandResult::err(e.to_string()),
    };
    if clear_cutouts {
        board.outline.cutouts.clear();
    }
    if let Some(r_str) = rect {
        let r = match parse_rect_or_wh(r_str) {
            Ok(r) => r,
            Err(e) => return CommandResult::err(e),
        };
        let base_corner = if let Some(rad) = radius.filter(|&x| x > 0.0) {
            CornerStyle::Fillet { radius_mm: rad }
        } else if let Some(ch) = chamfer.filter(|&x| x > 0.0) {
            CornerStyle::Chamfer { size_mm: ch }
        } else {
            CornerStyle::Sharp
        };
        let mut corners = [base_corner; 4];
        for cs in corner_specs {
            match parse_corner_override(cs) {
                Ok((idxs, style)) => {
                    for idx in idxs {
                        corners[idx] = style;
                    }
                }
                Err(e) => return CommandResult::err(e),
            }
        }
        board.outline.outer = Contour::rect_with_corners(r.u0, r.v0, r.u1, r.v1, corners);
    } else if let Some(p_str) = polygon {
        let pts = match parse_polyline(p_str) {
            Ok(p) if p.len() >= 3 => p,
            Ok(_) => return CommandResult::err("Outline polygon requires at least 3 vertices"),
            Err(e) => return CommandResult::err(e),
        };
        board.outline.outer = Contour::from_polygon(&pts);
    }
    for cr in cutout_rects {
        match parse_rect_or_wh(cr) {
            Ok(r) => board
                .outline
                .cutouts
                .push(Contour::rect(r.u0, r.v0, r.u1, r.v1)),
            Err(e) => return CommandResult::err(e),
        }
    }
    for cc in cutout_circles {
        match parse_cutout_circle(cc) {
            Ok(c) => board.outline.cutouts.push(c),
            Err(e) => return CommandResult::err(e),
        }
    }
    for cs in cutout_slots {
        match parse_cutout_slot(cs) {
            Ok(c) => board.outline.cutouts.push(c),
            Err(e) => return CommandResult::err(e),
        }
    }
    for cp in cutout_polys {
        match parse_polyline(cp) {
            Ok(pts) if pts.len() >= 3 => board.outline.cutouts.push(Contour::from_polygon(&pts)),
            Ok(_) => return CommandResult::err("Cutout polygon requires at least 3 vertices"),
            Err(e) => return CommandResult::err(e),
        }
    }
    if let Err(e) = board.save_to_path(board_path) {
        return CommandResult::err(e.to_string());
    }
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
) -> CommandResult {
    let mut board = match BoardState::load_from_path(board_path) {
        Ok(b) => b,
        Err(e) => return CommandResult::err(e.to_string()),
    };
    if let Some(rm) = remove_name {
        board.keepouts.retain(|k| k.name != rm);
    }
    if let Some(name) = add_name {
        let poly = if let Some(rs) = rect {
            match parse_rect_or_wh(rs) {
                Ok(r) => r.to_polygon(),
                Err(e) => return CommandResult::err(e),
            }
        } else if let Some(ps) = polygon {
            match parse_polyline(ps) {
                Ok(p) if p.len() >= 3 => p,
                Ok(_) => return CommandResult::err("Keepout polygon needs >= 3 vertices"),
                Err(e) => return CommandResult::err(e),
            }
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
                || forbid_tokens.iter().any(|f| f == "footprints" || f == "all"),
            forbid_tracks: forbid_tokens.iter().any(|f| f == "tracks" || f == "all"),
            forbid_vias: forbid_tokens.iter().any(|f| f == "vias" || f == "all"),
            forbid_copperpour: forbid_tokens
                .iter()
                .any(|f| f == "copperpour" || f == "pours" || f == "all"),
        };
        board.keepouts.retain(|k| k.name != name);
        board.keepouts.push(kz);
    }
    if let Err(e) = board.save_to_path(board_path) {
        return CommandResult::err(e.to_string());
    }
    CommandResult::ok(
        format!("Board now has {} keepout zone(s)", board.keepouts.len()),
        serde_json::json!({ "keepouts": board.keepouts }),
    )
}

#[allow(clippy::too_many_arguments)]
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
        match BoardState::load_from_path(board_path) {
            Ok(b) => b,
            Err(e) => return CommandResult::err(e.to_string()),
        }
    } else {
        BoardState::new(
            "kinection_board",
            LayerStackup::two_layer(1.6),
            DesignRules::jlcpcb_2layer(),
        )
    };

    let toml_content = match kinema_toml_path {
        Some(p) => match fs::read_to_string(p) {
            Ok(s) => Some(s),
            Err(e) => {
                return CommandResult::err(format!("Failed to read '{}': {e}", p.display()));
            }
        },
        None => {
            let default_toml = Path::new("kinema.toml");
            if default_toml.exists() {
                fs::read_to_string(default_toml).ok()
            } else {
                None
            }
        }
    };

    let project_dir = kinema_toml_path
        .and_then(|p| p.parent())
        .or_else(|| ir_path.and_then(|p| p.parent()))
        .or_else(|| board_path.parent())
        .filter(|p| !p.as_os_str().is_empty())
        .map(Path::to_path_buf);

    let search = FootprintSearchConfig {
        project_dir,
        fp_lib_table,
        kicad_config_dir: None,
        kicad_footprint_dir,
        search_paths,
    };

    let sync_res = if let Some(irp) = ir_path {
        let raw = match fs::read_to_string(irp) {
            Ok(s) => s,
            Err(e) => {
                return CommandResult::err(format!("Failed to read IR '{}': {e}", irp.display()));
            }
        };
        sync_board_from_ir(&mut board, &raw, toml_content.as_deref(), &search)
    } else if let Some(np) = netlist_path {
        let raw = match fs::read_to_string(np) {
            Ok(s) => s,
            Err(e) => {
                return CommandResult::err(format!(
                    "Failed to read netlist '{}': {e}",
                    np.display()
                ));
            }
        };
        sync_board_from_netlist(&mut board, &raw, toml_content.as_deref(), &search)
    } else {
        return CommandResult::err("Specify --ir <ir.json> or --netlist <board.net>");
    };

    match sync_res {
        Ok(report) => {
            if let Err(e) = board.save_to_path(board_path) {
                return CommandResult::err(e.to_string());
            }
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
    let mut board = match BoardState::load_from_path(board_path) {
        Ok(b) => b,
        Err(e) => return CommandResult::err(e.to_string()),
    };

    let constraint = if lock {
        Some(PlacementConstraint::Locked)
    } else if free {
        Some(PlacementConstraint::Free)
    } else if let Some(sl) = slide {
        let parts: Vec<&str> = sl.split(',').map(str::trim).collect();
        if parts.len() != 4 && parts.len() != 5 {
            return CommandResult::err(
                "Expected --slide 'u0,v0,u1,v1[,rot_deg]'",
            );
        }
        let Ok(u0) = parts[0].parse::<f64>() else {
            return CommandResult::err("Invalid u0 in --slide");
        };
        let Ok(v0) = parts[1].parse::<f64>() else {
            return CommandResult::err("Invalid v0 in --slide");
        };
        let Ok(u1) = parts[2].parse::<f64>() else {
            return CommandResult::err("Invalid u1 in --slide");
        };
        let Ok(v1) = parts[3].parse::<f64>() else {
            return CommandResult::err("Invalid v1 in --slide");
        };
        let rot_deg = if parts.len() == 5 {
            match parts[4].parse::<f64>() {
                Ok(r) => Some(r),
                Err(_) => return CommandResult::err("Invalid rot_deg in --slide"),
            }
        } else {
            None
        };
        Some(PlacementConstraint::SlideSegment {
            a: Point2D::new(u0, v0),
            b: Point2D::new(u1, v1),
            rot_deg,
        })
    } else if let Some(rg) = region {
        match parse_rect_or_wh(rg) {
            Ok(rect) => Some(PlacementConstraint::RegionBox { rect }),
            Err(e) => return CommandResult::err(e),
        }
    } else {
        None
    };

    let mut batch: Vec<(String, Option<Placement>, Option<PlacementConstraint>)> = Vec::new();
    for spec in specs {
        if let Some((target, rhs)) = spec.split_once('=') {
            let fields: Vec<&str> = rhs.split(',').map(str::trim).collect();
            if fields.len() < 2 || fields.len() > 4 {
                return CommandResult::err(format!(
                    "Expected 'u,v[,rot[,front|back]]' in '{spec}'"
                ));
            }
            let Ok(u) = fields[0].parse::<f64>() else {
                return CommandResult::err(format!("Invalid u in '{spec}'"));
            };
            let Ok(v) = fields[1].parse::<f64>() else {
                return CommandResult::err(format!("Invalid v in '{spec}'"));
            };
            let rot = if fields.len() >= 3 {
                match fields[2].parse::<f64>() {
                    Ok(r) => r,
                    Err(_) => return CommandResult::err(format!("Invalid rotation in '{spec}'")),
                }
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
            batch.push((
                target.trim().to_string(),
                Some(Placement::new(u, v, rot, side)),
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
                let err = kinection_place::PlaceError::instance_not_found(spec.trim());
                if let Some(d) = err.diagnostic() {
                    return CommandResult::err_structured(
                        d.format_agent_line(mcp_mode),
                        serde_json::json!({ "diagnostic": d }),
                    );
                }
                return CommandResult::err(err.to_string());
            }
            for path in matched {
                batch.push((path, None, constraint.clone()));
            }
        }
    }

    let (updated, all_diags) = match set_placements_batch(&mut board, &batch) {
        Ok(res) => res,
        Err(e) => {
            if let Some(d) = e.diagnostic() {
                return CommandResult::err_structured(
                    d.format_agent_line(mcp_mode),
                    serde_json::json!({ "diagnostic": d }),
                );
            }
            return CommandResult::err(e.to_string());
        }
    };

    if let Err(e) = board.save_to_path(board_path) {
        return CommandResult::err(e.to_string());
    }
    let img = maybe_render_preview(&board, want_render, Vec::new(), None);
    let mut msg = format!("Updated {} component(s): {}", updated.len(), updated.join(", "));
    for d in &all_diags {
        msg.push('\n');
        msg.push_str(&d.format_agent_line(mcp_mode));
    }
    CommandResult::ok(
        msg,
        serde_json::json!({
            "placed": updated,
            "diagnostics": all_diags,
        }),
    )
    .with_image(img)
}

#[allow(clippy::too_many_arguments)]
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
    let mut board = match BoardState::load_from_path(board_path) {
        Ok(b) => b,
        Err(e) => return CommandResult::err(e.to_string()),
    };
    let res = if let Some(to_str) = to {
        let pt = match parse_point(to_str) {
            Ok(p) => p,
            Err(e) => return CommandResult::err(e),
        };
        move_component(&mut board, target, pt, rot, flip, force)
    } else if let Some(by_str) = by {
        let d = match parse_point(by_str) {
            Ok(p) => p,
            Err(e) => return CommandResult::err(e),
        };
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
            .map(|p| p.position())
        else {
            return CommandResult::err(format!("Component '{target}' is not yet placed"));
        };
        move_component(&mut board, target, cur, rot, flip, force)
    } else {
        return CommandResult::err("Specify --to u,v, --by du,dv, --rot deg, or --flip");
    };

    match res {
        Ok(diags) => {
            if let Err(e) = board.save_to_path(board_path) {
                return CommandResult::err(e.to_string());
            }
            let pl = board.find_component(target).and_then(|c| c.placement);
            let img = maybe_render_preview(&board, want_render, Vec::new(), None);
            let mut msg = format!("Moved '{target}' to {pl:?}");
            for d in &diags {
                msg.push('\n');
                msg.push_str(&d.format_agent_line(mcp_mode));
            }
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
        Err(e) => {
            if let Some(d) = e.diagnostic() {
                CommandResult::err_structured(
                    d.format_agent_line(mcp_mode),
                    serde_json::json!({ "diagnostic": d }),
                )
            } else {
                CommandResult::err(e.to_string())
            }
        }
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
    let mut board = match BoardState::load_from_path(board_path) {
        Ok(b) => b,
        Err(e) => return CommandResult::err(e.to_string()),
    };
    let start_pt = match parse_point(start) {
        Ok(p) => p,
        Err(e) => return CommandResult::err(e),
    };
    let step_pt = match parse_point(step) {
        Ok(p) => p,
        Err(e) => return CommandResult::err(e),
    };
    let list = parse_csv_list(targets);
    match align_components(&mut board, &list, start_pt, step_pt, rot) {
        Ok(diags) => {
            if let Err(e) = board.save_to_path(board_path) {
                return CommandResult::err(e.to_string());
            }
            let img = maybe_render_preview(&board, want_render, Vec::new(), None);
            let mut msg = format!("Aligned components matching {:?}", list);
            for d in &diags {
                msg.push('\n');
                msg.push_str(&d.format_agent_line(mcp_mode));
            }
            CommandResult::ok(msg, serde_json::json!({ "targets": list, "diagnostics": diags }))
                .with_image(img)
        }
        Err(e) => {
            if let Some(d) = e.diagnostic() {
                CommandResult::err_structured(
                    d.format_agent_line(mcp_mode),
                    serde_json::json!({ "diagnostic": d }),
                )
            } else {
                CommandResult::err(e.to_string())
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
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
    let mut board = match BoardState::load_from_path(board_path) {
        Ok(b) => b,
        Err(e) => return CommandResult::err(e.to_string()),
    };
    if dissolve {
        if let Err(e) = dissolve_block(&mut board, block_id) {
            return CommandResult::err(e.to_string());
        }
        if let Err(e) = board.save_to_path(board_path) {
            return CommandResult::err(e.to_string());
        }
        return CommandResult::ok(
            format!("Dissolved block '{block_id}'"),
            serde_json::json!({ "dissolved": block_id }),
        );
    }

    let pats = parse_csv_list(define_patterns);
    if !pats.is_empty() {
        let anc = match anchor {
            Some(a) => match parse_point(a) {
                Ok(p) => Some(p),
                Err(e) => return CommandResult::err(e),
            },
            None => None,
        };
        if let Err(e) = define_block(&mut board, block_id, &pats, anc, capture_copper) {
            return CommandResult::err(e.to_string());
        }
    }

    if move_to.is_some() || rotate_by.abs() > 1e-6 {
        let new_anchor = if let Some(ms) = move_to {
            match parse_point(ms) {
                Ok(p) => p,
                Err(e) => return CommandResult::err(e),
            }
        } else if let Some(b) = board.blocks.get(block_id) {
            b.anchor
        } else {
            return CommandResult::err(format!("Block '{block_id}' does not exist"));
        };

        match move_block(&mut board, block_id, new_anchor, rotate_by) {
            Ok(report) => {
                if let Err(e) = board.save_to_path(board_path) {
                    return CommandResult::err(e.to_string());
                }
                let img = maybe_render_preview(&board, want_render, Vec::new(), None);
                let mut msg = format!(
                    "Moved block '{}': {} members, {} tracks, {} vias; boundary nets needing review: {:?}",
                    report.block_id,
                    report.moved_members.len(),
                    report.transformed_tracks,
                    report.transformed_vias,
                    report.boundary_nets
                );
                for d in &report.diagnostics {
                    msg.push('\n');
                    msg.push_str(&d.format_agent_line(mcp_mode));
                }
                return CommandResult::ok(
                    msg,
                    serde_json::to_value(&report).unwrap_or(serde_json::Value::Null),
                )
                .with_image(img);
            }
            Err(e) => return CommandResult::err(e.to_string()),
        }
    }

    if let Err(e) = board.save_to_path(board_path) {
        return CommandResult::err(e.to_string());
    }
    let blk = board.blocks.get(block_id).cloned();
    CommandResult::ok(
        format!("Defined block '{block_id}'"),
        serde_json::json!({ "block": blk }),
    )
}

pub fn cmd_place_lock(board_path: &Path, patterns: &[String], unlock: bool) -> CommandResult {
    let mut board = match BoardState::load_from_path(board_path) {
        Ok(b) => b,
        Err(e) => return CommandResult::err(e.to_string()),
    };
    let pats = parse_csv_list(patterns);
    match set_lock(&mut board, &pats, !unlock) {
        Ok(affected) => {
            if let Err(e) = board.save_to_path(board_path) {
                return CommandResult::err(e.to_string());
            }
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
    max_seconds: Option<f64>,
    out_path: Option<&Path>,
    want_render: bool,
    mcp_mode: bool,
) -> CommandResult {
    let mut board = match BoardState::load_from_path(board_path) {
        Ok(b) => b,
        Err(e) => return CommandResult::err(e.to_string()),
    };
    let pats = {
        let p = parse_csv_list(patterns);
        if p.is_empty() {
            vec!["*".into()]
        } else {
            p
        }
    };
    let cfg = AutoPlaceConfig {
        seed,
        only_unplaced,
        component_patterns: pats,
        iterations,
        channel_margin_mm: channel_margin,
        max_seconds,
        progress: !mcp_mode,
    };
    match auto_place(&mut board, &cfg) {
        Ok(report) => {
            let dst = out_path.unwrap_or(board_path);
            if let Err(e) = board.save_to_path(dst) {
                return CommandResult::err(e.to_string());
            }
            let img = maybe_render_preview(&board, want_render, Vec::new(), None);
            let mut msg = format!(
                "Auto-placed {} movable component(s) (seed {}, HPWL {:.1} mm, overlaps: {}, decouple violations: {}) -> {}",
                report.movable_components,
                report.seed,
                report.hpwl_mm,
                report.validation.overlaps.len(),
                report.validation.decouple_violations.len(),
                dst.display()
            );
            for d in &report.validation.diagnostics {
                msg.push('\n');
                msg.push_str(&d.format_agent_line(mcp_mode));
            }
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
    let board = match BoardState::load_from_path(board_path) {
        Ok(b) => b,
        Err(e) => return CommandResult::err(e.to_string()),
    };
    let report = estimate_routing_capacity(&board);
    let highlights: Vec<HighlightBox> = report
        .bottleneck_cuts
        .iter()
        .filter(|c| c.requested_tracks > c.total_estimated_capacity)
        .map(|c| HighlightBox {
            rect: c.region,
            label: format!("{}/{} tracks", c.requested_tracks, c.total_estimated_capacity),
            color_hex: "#e11d48".into(),
        })
        .collect();
    let img = maybe_render_preview(&board, want_render, highlights, None);

    let mut msg = format!(
        "Capacity estimate: score {:.1}, MST ratsnest {:.1} mm, {} cuts evaluated, {} deficit cut(s)",
        report.placement_score,
        report.total_ratsnest_mst_mm,
        report.evaluated_cuts,
        report.deficit_cuts
    );
    for d in &report.diagnostics {
        msg.push('\n');
        msg.push_str(&d.format_agent_line(mcp_mode));
    }
    CommandResult::ok(
        msg,
        serde_json::to_value(&report).unwrap_or(serde_json::Value::Null),
    )
    .with_image(img)
}

pub fn cmd_fanout(
    board_path: &Path,
    nets: &[String],
    stub_width: f64,
    via_pitch: f64,
    prefer_under_body: bool,
    want_render: bool,
) -> CommandResult {
    let mut board = match BoardState::load_from_path(board_path) {
        Ok(b) => b,
        Err(e) => return CommandResult::err(e.to_string()),
    };
    let cfg = FanoutConfig {
        net_patterns: parse_csv_list(nets),
        stub_width_mm: stub_width,
        via_diameter_mm: None,
        via_drill_mm: None,
        via_pitch_mm: via_pitch,
        prefer_under_body,
    };
    match generate_fanout(&mut board, &cfg) {
        Ok(rep) => {
            if let Err(e) = board.save_to_path(board_path) {
                return CommandResult::err(e.to_string());
            }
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
    let mut board = match BoardState::load_from_path(board_path) {
        Ok(b) => b,
        Err(e) => return CommandResult::err(e.to_string()),
    };
    if remove {
        board.corridors.remove(name);
        if let Err(e) = board.save_to_path(board_path) {
            return CommandResult::err(e.to_string());
        }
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
        let rect = match parse_rect_or_wh(parts[1]) {
            Ok(r) => r,
            Err(e) => return CommandResult::err(e),
        };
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
        match parse_rect_or_wh(vr) {
            Ok(r) => parsed_via_regions.push(r),
            Err(e) => return CommandResult::err(e),
        }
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
    if let Err(e) = board.save_to_path(board_path) {
        return CommandResult::err(e.to_string());
    }
    CommandResult::ok(
        format!("Configured routing corridor '{name}'"),
        serde_json::json!({ "corridor": corr }),
    )
}

#[allow(clippy::too_many_arguments)]
pub fn cmd_route_manual(
    board_path: &Path,
    net: Option<&str>,
    diffpair: Option<&str>,
    layer: &str,
    points: &str,
    vias_str: Option<&str>,
    width: Option<f64>,
    gap: Option<f64>,
    block_id: Option<&str>,
    lock: bool,
    force: bool,
    want_render: bool,
    mcp_mode: bool,
) -> CommandResult {
    let mut board = match BoardState::load_from_path(board_path) {
        Ok(b) => b,
        Err(e) => return CommandResult::err(e.to_string()),
    };
    let waypoints = match parse_polyline(points) {
        Ok(p) => p,
        Err(e) => return CommandResult::err(e),
    };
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
            Ok(outcome) if !outcome.committed => {
                let mut msg = format!(
                    "Manual diffpair rejected: {} clearance violation(s) detected (pass --force to commit anyway)",
                    outcome.diagnostics.len()
                );
                for d in &outcome.diagnostics {
                    msg.push('\n');
                    msg.push_str(&d.format_agent_line(mcp_mode));
                }
                CommandResult::err_structured(
                    msg,
                    serde_json::json!({
                        "committed": false,
                        "diagnostics": outcome.diagnostics,
                    }),
                )
            }
            Ok(outcome) => {
                if let Err(e) = board.save_to_path(board_path) {
                    return CommandResult::err(e.to_string());
                }
                let img = maybe_render_preview(&board, want_render, Vec::new(), None);
                let mut msg = format!(
                    "Added {} differential-pair track segments",
                    outcome.created_ids.len()
                );
                for d in &outcome.diagnostics {
                    msg.push('\n');
                    msg.push_str(&d.format_agent_line(mcp_mode));
                }
                CommandResult::ok(
                    msg,
                    serde_json::json!({
                        "created_ids": outcome.created_ids,
                        "diagnostics": outcome.diagnostics,
                    }),
                )
                .with_image(img)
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
                let pt = match parse_point(tok) {
                    Ok(p) => p,
                    Err(e) => return CommandResult::err(e),
                };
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
            Ok(outcome) if !outcome.committed => {
                let mut msg = format!(
                    "Manual route on '{}' rejected: {} clearance violation(s) detected (pass --force to commit anyway)",
                    net_name,
                    outcome.diagnostics.len()
                );
                for d in &outcome.diagnostics {
                    msg.push('\n');
                    msg.push_str(&d.format_agent_line(mcp_mode));
                }
                CommandResult::err_structured(
                    msg,
                    serde_json::json!({
                        "net": net_name,
                        "committed": false,
                        "diagnostics": outcome.diagnostics,
                    }),
                )
            }
            Ok(outcome) => {
                if let Err(e) = board.save_to_path(board_path) {
                    return CommandResult::err(e.to_string());
                }
                let img = maybe_render_preview(&board, want_render, Vec::new(), None);
                let mut msg = format!(
                    "Added {} manual copper item(s) on '{}'",
                    outcome.created_ids.len(),
                    net_name
                );
                for d in &outcome.diagnostics {
                    msg.push('\n');
                    msg.push_str(&d.format_agent_line(mcp_mode));
                }
                CommandResult::ok(
                    msg,
                    serde_json::json!({
                        "net": net_name,
                        "created_ids": outcome.created_ids,
                        "diagnostics": outcome.diagnostics,
                    }),
                )
                .with_image(img)
            }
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
    let mut board = match BoardState::load_from_path(board_path) {
        Ok(b) => b,
        Err(e) => return CommandResult::err(e.to_string()),
    };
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
            if let Err(e) = board.save_to_path(board_path) {
                return CommandResult::err(e.to_string());
            }
            let img = maybe_render_preview(&board, want_render, Vec::new(), None);
            let mut msg = format!(
                "Tuned {} net(s) (max skew after: {:.3} mm)",
                rep.entries.len(),
                rep.max_skew_after_mm
            );
            for d in &rep.diagnostics {
                msg.push('\n');
                msg.push_str(&d.format_agent_line(mcp_mode));
            }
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
    grid: f64,
    iters: usize,
    window: f64,
    via_cost: f64,
    ripup_unlocked: bool,
    lock: bool,
    out_path: Option<&Path>,
    want_render: bool,
    mcp_mode: bool,
) -> CommandResult {
    let mut board = match BoardState::load_from_path(board_path) {
        Ok(b) => b,
        Err(e) => return CommandResult::err(e.to_string()),
    };
    let pats = {
        let p = parse_csv_list(nets);
        if p.is_empty() {
            vec!["*".into()]
        } else {
            p
        }
    };
    let cfg = AutoRouteConfig {
        net_patterns: pats,
        group_name: group.to_string(),
        phase,
        grid_res_mm: grid,
        max_iters: iters,
        window_margin_mm: window,
        default_via_cost: via_cost,
        ripup_unlocked,
        lock_routed: lock,
        progress: !mcp_mode,
        ..Default::default()
    };
    match auto_route(&mut board, &cfg) {
        Ok(rep) => {
            let dst = out_path.unwrap_or(board_path);
            if let Err(e) = board.save_to_path(dst) {
                return CommandResult::err(e.to_string());
            }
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
            for d in &rep.diagnostics {
                msg.push('\n');
                msg.push_str(&d.format_agent_line(mcp_mode));
            }
            CommandResult::ok(
                msg,
                serde_json::to_value(&rep).unwrap_or(serde_json::Value::Null),
            )
            .with_image(img)
        }
        Err(e) => {
            if let Some(d) = e.diagnostic() {
                CommandResult::err_structured(
                    d.format_agent_line(mcp_mode),
                    serde_json::json!({ "diagnostic": d }),
                )
            } else {
                CommandResult::err(e.to_string())
            }
        }
    }
}

pub fn cmd_route_clear(
    board_path: &Path,
    nets: &[String],
    provenance: Option<&str>,
    region: Option<&str>,
    include_locked: bool,
) -> CommandResult {
    let mut board = match BoardState::load_from_path(board_path) {
        Ok(b) => b,
        Err(e) => return CommandResult::err(e.to_string()),
    };
    let pats = {
        let p = parse_csv_list(nets);
        if p.is_empty() {
            vec!["*".into()]
        } else {
            p
        }
    };
    let reg = match region {
        Some(rs) => match parse_rect_or_wh(rs) {
            Ok(r) => Some(r),
            Err(e) => return CommandResult::err(e),
        },
        None => None,
    };
    let (tracks_removed, vias_removed) =
        clear_routes(&mut board, &pats, provenance, reg, include_locked);
    if let Err(e) = board.save_to_path(board_path) {
        return CommandResult::err(e.to_string());
    }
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
    let mut board = match BoardState::load_from_path(board_path) {
        Ok(b) => b,
        Err(e) => return CommandResult::err(e.to_string()),
    };
    let pats = {
        let p = parse_csv_list(nets);
        if p.is_empty() {
            vec!["*".into()]
        } else {
            p
        }
    };
    let reg = match region {
        Some(rs) => match parse_rect_or_wh(rs) {
            Ok(r) => Some(r),
            Err(e) => return CommandResult::err(e),
        },
        None => None,
    };
    let (tracks_updated, vias_updated) = set_routes_locked(&mut board, &pats, provenance, reg, locked);
    if let Err(e) = board.save_to_path(board_path) {
        return CommandResult::err(e.to_string());
    }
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
    want_render: bool,
    mcp_mode: bool,
) -> CommandResult {
    let mut board = match BoardState::load_from_path(board_path) {
        Ok(b) => b,
        Err(e) => return CommandResult::err(e.to_string()),
    };
    let layer_list = {
        let l = parse_csv_list(layers);
        if l.is_empty() {
            vec!["F.Cu".into(), "B.Cu".into()]
        } else {
            l
        }
    };
    let poly = match polygon {
        Some(ps) => match parse_polyline(ps) {
            Ok(p) if p.len() >= 3 => Some(p),
            Ok(_) => return CommandResult::err("Pour polygon needs >= 3 vertices"),
            Err(e) => return CommandResult::err(e),
        },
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
        ..Default::default()
    };
    match apply_copper_pour(&mut board, &cfg) {
        Ok(rep) => {
            if let Err(e) = board.save_to_path(board_path) {
                return CommandResult::err(e.to_string());
            }
            let img = maybe_render_preview(&board, want_render, Vec::new(), None);
            let mut msg = format!(
                "Applied '{}' pour: {} zone(s), {} stitch via(s) ({} unanchored pruned), {} isolated island(s), {} unreached pad(s)",
                rep.net,
                rep.zones_updated,
                rep.stitch_vias_added,
                rep.stitch_vias_pruned,
                rep.isolated_island_count,
                rep.unreached_pads.len()
            );
            for d in &rep.diagnostics {
                msg.push('\n');
                msg.push_str(&d.format_agent_line(mcp_mode));
            }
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
    let mut board = match BoardState::load_from_path(board_path) {
        Ok(b) => b,
        Err(e) => return CommandResult::err(e.to_string()),
    };
    let rep = cleanup_copper(&mut board);
    if let Err(e) = board.save_to_path(board_path) {
        return CommandResult::err(e.to_string());
    }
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
    set_spec: Option<&str>,
    hide_target: Option<&str>,
) -> CommandResult {
    let mut board = match BoardState::load_from_path(board_path) {
        Ok(b) => b,
        Err(e) => return CommandResult::err(e.to_string()),
    };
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
        if let Err(e) = set_silkscreen(&mut board, target.trim(), du, dv, rot, false) {
            return CommandResult::err(e.to_string());
        }
    }
    let rep = if auto_mode || (set_spec.is_none() && hide_target.is_none()) {
        Some(auto_place_silkscreen(&mut board, overwrite))
    } else {
        None
    };
    if let Err(e) = board.save_to_path(board_path) {
        return CommandResult::err(e.to_string());
    }
    CommandResult::ok(
        match &rep {
            Some(r) => format!(
                "Placed {} silkscreen label(s) ({} collision-free, {} unresolved)",
                r.placed_count, r.collision_free_count, r.unresolved_count
            ),
            None => "Updated silkscreen override".to_string(),
        },
        serde_json::json!({ "auto_report": rep }),
    )
}

pub fn cmd_inspect(board_path: &Path) -> CommandResult {
    let board = match BoardState::load_from_path(board_path) {
        Ok(b) => b,
        Err(e) => return CommandResult::err(e.to_string()),
    };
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

    let summary = format!(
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
    CommandResult::ok(
        summary,
        serde_json::json!({
            "project_name": board.project_name,
            "stackup": board.stackup,
            "outline_bbox": board.outline.bbox(),
            "metrics": metrics,
            "placement_validation": placement_val,
            "blocks": board.blocks.keys().collect::<Vec<_>>(),
            "corridors": board.corridors.keys().collect::<Vec<_>>(),
            "components": components,
            "nets": net_lengths,
        }),
    )
}

#[allow(clippy::too_many_arguments)]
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
    highlights_raw: &[String],
    return_mcp_image: bool,
) -> CommandResult {
    let board = match BoardState::load_from_path(board_path) {
        Ok(b) => b,
        Err(e) => return CommandResult::err(e.to_string()),
    };
    let zoom_rect = match zoom {
        Some(zs) => match parse_rect_or_wh(zs) {
            Ok(r) => Some(r),
            Err(e) => return CommandResult::err(e),
        },
        None => None,
    };
    let mut highlights = Vec::new();
    for h in highlights_raw {
        let (rect_s, label) = h.split_once(':').unwrap_or((h.as_str(), "focus"));
        match parse_rect_or_wh(rect_s) {
            Ok(rect) => highlights.push(HighlightBox {
                rect,
                label: label.to_string(),
                color_hex: "#e11d48".into(),
            }),
            Err(e) => return CommandResult::err(e),
        }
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
        highlights,
    };
    let rendered = match render_board(&board, &opts) {
        Ok(r) => r,
        Err(e) => return CommandResult::err(e.to_string()),
    };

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

pub fn cmd_snapshot(
    board_path: &Path,
    save_name: Option<&str>,
    restore_name: Option<&str>,
    list_flag: bool,
    compare_spec: Option<&str>,
) -> CommandResult {
    if let Some(name) = save_name {
        let mut board = match BoardState::load_from_path(board_path) {
            Ok(b) => b,
            Err(e) => return CommandResult::err(e.to_string()),
        };
        match save_snapshot(board_path, name, &mut board) {
            Ok(p) => CommandResult::ok(
                format!("Saved snapshot '{name}' at {}", p.display()),
                serde_json::json!({ "saved": name, "path": p }),
            ),
            Err(e) => CommandResult::err(e.to_string()),
        }
    } else if let Some(name) = restore_name {
        let mut snap = match load_snapshot(board_path, name) {
            Ok(s) => s,
            Err(e) => return CommandResult::err(e.to_string()),
        };
        if let Err(e) = snap.save_to_path(board_path) {
            return CommandResult::err(e.to_string());
        }
        CommandResult::ok(
            format!("Restored board from snapshot '{name}'"),
            serde_json::json!({ "restored": name }),
        )
    } else if let Some(spec) = compare_spec {
        let (base_name, base_state, target_name, target_state) =
            if let Some((a, b)) = spec.split_once("..") {
                let sa = match load_snapshot(board_path, a.trim()) {
                    Ok(s) => s,
                    Err(e) => return CommandResult::err(e.to_string()),
                };
                let sb = match load_snapshot(board_path, b.trim()) {
                    Ok(s) => s,
                    Err(e) => return CommandResult::err(e.to_string()),
                };
                (a.trim().to_string(), sa, b.trim().to_string(), sb)
            } else {
                let sa = match load_snapshot(board_path, spec.trim()) {
                    Ok(s) => s,
                    Err(e) => return CommandResult::err(e.to_string()),
                };
                let cur = match BoardState::load_from_path(board_path) {
                    Ok(b) => b,
                    Err(e) => return CommandResult::err(e.to_string()),
                };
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
                format!("Available snapshots ({}): {}", names.len(), names.join(", ")),
                serde_json::json!({ "snapshots": names }),
            ),
            Err(e) => CommandResult::err(e.to_string()),
        }
    }
}

pub fn cmd_export_kicad(
    board_path: &Path,
    output: &Path,
    write_rules: bool,
) -> CommandResult {
    let board = match BoardState::load_from_path(board_path) {
        Ok(b) => b,
        Err(e) => return CommandResult::err(e.to_string()),
    };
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
    CommandResult::ok(
        format!("Exported KiCad output: {}", written.join(", ")),
        serde_json::json!({ "files": written }),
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
    let board = match BoardState::load_from_path(board_path) {
        Ok(b) => b,
        Err(e) => return CommandResult::err(e.to_string()),
    };
    let default_pcb = board_path.with_extension("kicad_pcb");
    let pcb_path = kicad_pcb.unwrap_or(&default_pcb);
    if let Err(e) = write_kicad_pcb(&board, pcb_path) {
        return CommandResult::err(e.to_string());
    }

    let report = match run_kicad_drc(&board, pcb_path, refill_zones) {
        Ok(r) => r,
        Err(e) => return CommandResult::err(e.to_string()),
    };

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
    for d in &report.diagnostics {
        msg.push('\n');
        msg.push_str(&d.format_agent_line(mcp_mode));
    }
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
