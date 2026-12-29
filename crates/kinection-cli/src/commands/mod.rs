#![allow(clippy::too_many_arguments)]

macro_rules! try_cmd {
    ($expr:expr) => {
        match $expr {
            Ok(v) => v,
            Err(res) => return res,
        }
    };
}

mod board;
mod finish;
mod place;
mod route;

pub use board::{cmd_init, cmd_keepout, cmd_outline, cmd_sync};
pub use finish::{
    cmd_audit, cmd_cleanup, cmd_drc, cmd_export_kicad, cmd_inspect, cmd_pour, cmd_render, cmd_silk,
};
pub use place::{
    cmd_estimate, cmd_place_align, cmd_place_auto, cmd_place_block, cmd_place_lock, cmd_place_move,
    cmd_place_set, cmd_snapshot,
};
pub use route::{
    cmd_corridor, cmd_fanout, cmd_route_auto, cmd_route_clear, cmd_route_lock, cmd_route_manual,
    cmd_route_tune,
};

use agent_man::mcp::ToolResult;
use kinection_finish::{render_board, HighlightBox, RenderOptions};
use kinection_model::{BoardState, Diagnostic, Point2D, Rect2D};
use std::path::Path;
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

pub(super) fn parse_csv_or_all(items: &[String]) -> Vec<String> {
    let list = parse_csv_list(items);
    if list.is_empty() {
        vec!["*".into()]
    } else {
        list
    }
}

pub(super) fn parse_opt_rect(spec: Option<&str>) -> Result<Option<Rect2D>, CommandResult> {
    spec.map(parse_rect_or_wh)
        .transpose()
        .map_err(CommandResult::err)
}

pub(super) fn load_board(board_path: &Path) -> Result<BoardState, CommandResult> {
    BoardState::load_from_path(board_path).map_err(|e| CommandResult::err(e.to_string()))
}

pub(super) fn save_board(board: &mut BoardState, board_path: &Path) -> Result<(), CommandResult> {
    board
        .save_to_path(board_path)
        .map_err(|e| CommandResult::err(e.to_string()))
}

pub(super) fn append_diagnostics(msg: &mut String, diags: &[Diagnostic], mcp_mode: bool) {
    for d in diags {
        msg.push('\n');
        msg.push_str(&d.format_agent_line(mcp_mode));
    }
}

pub(super) fn place_err_result(err: kinection_place::PlaceError, mcp_mode: bool) -> CommandResult {
    if let Some(d) = err.diagnostic() {
        CommandResult::err_structured(
            d.format_agent_line(mcp_mode),
            serde_json::json!({ "diagnostic": d }),
        )
    } else {
        CommandResult::err(err.to_string())
    }
}

pub(super) fn route_err_result(err: kinection_route::RouteError, mcp_mode: bool) -> CommandResult {
    if let Some(d) = err.diagnostic() {
        CommandResult::err_structured(
            d.format_agent_line(mcp_mode),
            serde_json::json!({ "diagnostic": d }),
        )
    } else {
        CommandResult::err(err.to_string())
    }
}

pub(super) fn maybe_render_preview(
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
