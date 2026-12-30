use crate::jobs::JobRecord;
use kinection_model::geom::mst_edges;
use kinection_model::{
    round4, summarize_metrics, BoardFrame, BoardMetrics, BoardState, CopperZone, Diagnostic,
    KeepoutZone, LayerStackup, NetRole, Placement, PlacementConstraint, Point2D, Rect2D,
    RoutingCorridor, Severity, WorldPad,
};
use kinection_place::{estimate_routing_capacity, ChannelCut, PinSwapHint};
use serde::{Deserialize, Serialize};
use std::collections::BTreeSet;
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, RwLock};
use std::thread;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct UiTrack {
    pub id: String,
    pub net: String,
    pub layer: String,
    pub width_mm: f64,
    pub start: Point2D,
    pub end: Point2D,
    pub provenance: String,
    pub locked: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct UiVia {
    pub id: String,
    pub net: String,
    pub at: Point2D,
    pub diameter_mm: f64,
    pub drill_mm: f64,
    pub layers: (String, String),
    pub provenance: String,
    pub locked: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct UiComponent {
    pub path: String,
    pub refdes: String,
    pub module_name: String,
    pub value: String,
    pub footprint_id: String,
    pub mpn: Option<String>,
    pub dnp: bool,
    pub placement: Option<Placement>,
    pub constraint: String,
    pub locked: bool,
    pub block_id: Option<String>,
    pub pad_count: usize,
    pub courtyard: Vec<Point2D>,
    pub silk_pos: Option<Point2D>,
    pub silk_hidden: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct UiNetSummary {
    pub name: String,
    pub role: NetRole,
    pub width_mm: f64,
    pub clearance_mm: f64,
    pub netclass: Option<String>,
    pub diffpair: Option<String>,
    pub total_pads: usize,
    pub placed_pads: usize,
    pub clusters: usize,
    pub fully_routed: bool,
    pub track_length_mm: f64,
    pub via_count: usize,
    pub total_routed_length_mm: f64,
    pub dangling_segments: usize,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct UiRatsnestEdge {
    pub net: String,
    pub role: NetRole,
    pub a: Point2D,
    pub b: Point2D,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct UiEstimateSummary {
    pub total_ratsnest_mst_mm: f64,
    pub total_hpwl_mm: f64,
    pub unplaced_components: usize,
    pub evaluated_cuts: usize,
    pub deficit_cuts: usize,
    pub ratsnest_crossings: usize,
    pub placement_score: f64,
    pub bottleneck_cuts: Vec<ChannelCut>,
    pub pin_swap_hints: Vec<PinSwapHint>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct UiBoardData {
    pub project_name: String,
    pub frame: BoardFrame,
    pub stackup: LayerStackup,
    pub rules_preset: Option<String>,
    pub min_clearance_mm: f64,
    pub min_track_width_mm: f64,
    pub edge_clearance_mm: f64,
    pub bbox: Rect2D,
    pub outer_contour: Vec<Point2D>,
    pub cutouts: Vec<Vec<Point2D>>,
    pub keepouts: Vec<KeepoutZone>,
    pub corridors: Vec<RoutingCorridor>,
    pub zones: Vec<CopperZone>,
    pub tracks: Vec<UiTrack>,
    pub vias: Vec<UiVia>,
    pub pads: Vec<WorldPad>,
    pub components: Vec<UiComponent>,
    pub nets: Vec<UiNetSummary>,
    pub ratsnest: Vec<UiRatsnestEdge>,
    pub metrics: BoardMetrics,
    pub estimate: UiEstimateSummary,
    pub diagnostics: Vec<Diagnostic>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct UiStateResponse {
    pub board_path: String,
    pub exists: bool,
    pub load_error: Option<String>,
    pub revision: u64,
    pub updated_at_ms: u64,
    pub board: Option<UiBoardData>,
    pub active_job: Option<JobRecord>,
    pub job_history: Vec<JobRecord>,
}

pub struct CachedBoardSnapshot {
    pub exists: bool,
    pub load_error: Option<String>,
    pub revision: u64,
    pub updated_at_ms: u64,
    pub fingerprint: Option<u64>,
    pub raw_board: Option<BoardState>,
    pub ui_board: Option<UiBoardData>,
    pub recent_job_diagnostics: Vec<Diagnostic>,
}

impl Default for CachedBoardSnapshot {
    fn default() -> Self {
        Self {
            exists: false,
            load_error: None,
            revision: 0,
            updated_at_ms: now_epoch_ms(),
            fingerprint: None,
            raw_board: None,
            ui_board: None,
            recent_job_diagnostics: Vec::new(),
        }
    }
}

pub fn now_epoch_ms() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_millis() as u64)
        .unwrap_or(0)
}

/// Fast deterministic 64-bit FNV-1a content hash so sub-millisecond edits are never missed.
pub fn fnv1a_hash(bytes: &[u8]) -> u64 {
    let mut h: u64 = 0xcbf29ce484222325;
    for &b in bytes {
        h ^= u64::from(b);
        h = h.wrapping_mul(0x100000001b3);
    }
    h
}

pub fn format_constraint(c: &PlacementConstraint) -> (String, bool) {
    match c {
        PlacementConstraint::Free => ("free".into(), false),
        PlacementConstraint::Locked => ("locked".into(), true),
        PlacementConstraint::SlideSegment { a, b, rot_deg } => {
            let rot_s = rot_deg
                .map(|r| format!(", rot={r:.1}°"))
                .unwrap_or_default();
            (
                format!(
                    "slide ({:.2},{:.2})..({:.2},{:.2}){rot_s}",
                    a.u, a.v, b.u, b.v
                ),
                false,
            )
        }
        PlacementConstraint::RegionBox { rect } => (
            format!(
                "region [{:.2},{:.2}..{:.2},{:.2}]",
                rect.u0, rect.v0, rect.u1, rect.v1
            ),
            false,
        ),
    }
}

pub fn build_ui_board_data(board: &BoardState, extra_diags: &[Diagnostic]) -> UiBoardData {
    let outer_contour = board.outline.outer.discretize(0.08);
    let cutouts: Vec<Vec<Point2D>> = board
        .outline
        .cutouts
        .iter()
        .map(|c| c.discretize(0.08))
        .filter(|p| p.len() >= 3)
        .collect();

    let pads = board.world_pads();

    let mut components = Vec::with_capacity(board.components.len());
    for comp in &board.components {
        let courtyard = board.component_world_courtyard(comp).unwrap_or_default();
        let (constraint, locked) = format_constraint(&comp.constraint);
        let silk_hidden = comp.silk.is_some_and(|s| s.hidden);
        let silk_pos = comp.placement.map(|pl| {
            if let Some(silk) = comp.silk {
                Point2D::new(round4(pl.u + silk.du), round4(pl.v + silk.dv))
            } else if let Some(bb) = Rect2D::from_points(&courtyard) {
                Point2D::new(round4(pl.u), round4(bb.v1 + 0.55))
            } else {
                Point2D::new(round4(pl.u), round4(pl.v + 1.0))
            }
        });
        let pad_count = board
            .footprints
            .get(&comp.footprint_id)
            .map_or(comp.pads.len(), |fp| fp.pads.len());
        components.push(UiComponent {
            path: comp.path.clone(),
            refdes: comp.refdes.clone(),
            module_name: comp.module_name.clone(),
            value: comp.value.clone(),
            footprint_id: comp.footprint_id.clone(),
            mpn: comp.mpn.clone(),
            dnp: comp.dnp,
            placement: comp.placement,
            constraint,
            locked,
            block_id: comp.block_id.clone(),
            pad_count,
            courtyard,
            silk_pos,
            silk_hidden,
        });
    }

    let tracks: Vec<UiTrack> = board
        .tracks
        .iter()
        .map(|t| UiTrack {
            id: t.id.clone(),
            net: t.net.clone(),
            layer: t.layer.clone(),
            width_mm: t.width_mm,
            start: t.start,
            end: t.end,
            provenance: t.provenance.tag_string(),
            locked: t.locked,
        })
        .collect();

    let vias: Vec<UiVia> = board
        .vias
        .iter()
        .map(|v| UiVia {
            id: v.id.clone(),
            net: v.net.clone(),
            at: v.at,
            diameter_mm: v.diameter_mm,
            drill_mm: v.drill_mm,
            layers: v.layers.clone(),
            provenance: v.provenance.tag_string(),
            locked: v.locked,
        })
        .collect();

    let mut nets = Vec::with_capacity(board.nets.len());
    let mut ratsnest = Vec::new();

    for net_def in &board.nets {
        let conn = board.net_connectivity(&net_def.name);
        let fully_routed = conn.is_fully_routed();
        if conn.pad_clusters.len() >= 2 {
            let anchors: Vec<Point2D> = conn
                .pad_clusters
                .iter()
                .filter_map(|cl| cl.first().map(|wp| wp.center))
                .collect();
            for (ia, ib, _) in mst_edges(&anchors) {
                ratsnest.push(UiRatsnestEdge {
                    net: net_def.name.clone(),
                    role: net_def.role,
                    a: anchors[ia],
                    b: anchors[ib],
                });
            }
        }
        nets.push(UiNetSummary {
            name: net_def.name.clone(),
            role: net_def.role,
            width_mm: round4(board.rules.effective_width(net_def)),
            clearance_mm: round4(board.rules.effective_clearance(net_def)),
            netclass: net_def.netclass.clone(),
            diffpair: net_def.diffpair.clone(),
            total_pads: conn.total_pads,
            placed_pads: conn.placed_pads,
            clusters: conn.pad_clusters.len(),
            fully_routed,
            track_length_mm: conn.track_length_mm,
            via_count: conn.via_count,
            total_routed_length_mm: conn.total_routed_length_mm,
            dangling_segments: conn.dangling_segment_ids.len(),
        });
    }

    let metrics = summarize_metrics(board);
    let cap = estimate_routing_capacity(board);

    let mut diagnostics = cap.diagnostics.clone();
    let mut seen_keys: BTreeSet<String> = diagnostics.iter().map(diag_dedup_key).collect();
    for d in extra_diags {
        let k = diag_dedup_key(d);
        if seen_keys.insert(k) {
            diagnostics.push(d.clone());
        }
    }

    let bbox = compute_board_bbox(&outer_contour, &components, &pads, &tracks, &board.zones);

    UiBoardData {
        project_name: board.project_name.clone(),
        frame: board.frame,
        stackup: board.stackup.clone(),
        rules_preset: board.rules.preset.clone(),
        min_clearance_mm: board.rules.min_clearance_mm,
        min_track_width_mm: board.rules.min_track_width_mm,
        edge_clearance_mm: board.rules.edge_clearance_mm,
        bbox,
        outer_contour,
        cutouts,
        keepouts: board.keepouts.clone(),
        corridors: board.corridors.values().cloned().collect(),
        zones: board.zones.clone(),
        tracks,
        vias,
        pads,
        components,
        nets,
        ratsnest,
        metrics,
        estimate: UiEstimateSummary {
            total_ratsnest_mst_mm: cap.total_ratsnest_mst_mm,
            total_hpwl_mm: cap.total_hpwl_mm,
            unplaced_components: cap.unplaced_components,
            evaluated_cuts: cap.evaluated_cuts,
            deficit_cuts: cap.deficit_cuts,
            ratsnest_crossings: cap.ratsnest_crossings,
            placement_score: cap.placement_score,
            bottleneck_cuts: cap.bottleneck_cuts,
            pin_swap_hints: cap.pin_swap_hints,
        },
        diagnostics,
    }
}

fn diag_dedup_key(d: &Diagnostic) -> String {
    format!(
        "{}:{}:{}:{:?}:{:?}",
        d.severity.as_str(),
        d.code,
        d.message,
        d.location,
        d.region
    )
}

fn compute_board_bbox(
    outer_contour: &[Point2D],
    components: &[UiComponent],
    pads: &[WorldPad],
    tracks: &[UiTrack],
    zones: &[CopperZone],
) -> Rect2D {
    let mut pts: Vec<Point2D> = Vec::new();
    pts.extend_from_slice(outer_contour);
    for c in components {
        pts.extend_from_slice(&c.courtyard);
        if let Some(pl) = c.placement {
            pts.push(Point2D::new(pl.u, pl.v));
        }
    }
    for p in pads {
        let bb = p.bbox();
        pts.push(Point2D::new(bb.u0, bb.v0));
        pts.push(Point2D::new(bb.u1, bb.v1));
    }
    for t in tracks {
        pts.push(t.start);
        pts.push(t.end);
    }
    for z in zones {
        pts.extend_from_slice(&z.polygon);
    }
    Rect2D::from_points(&pts)
        .map(|r| {
            if r.width() < 1.0 || r.height() < 1.0 {
                r.expand(10.0)
            } else {
                r
            }
        })
        .unwrap_or_else(|| Rect2D::new(0.0, 0.0, 80.0, 60.0))
}

/// Reloads `board_path` if its content fingerprint changed.
/// Returns `Some(new_revision)` when state changed.
pub fn refresh_board_from_disk(
    board_path: &Path,
    cache: &RwLock<CachedBoardSnapshot>,
    force: bool,
) -> Option<u64> {
    if !board_path.exists() {
        let mut guard = cache.write().ok()?;
        if guard.exists || guard.revision == 0 || force {
            guard.exists = false;
            guard.load_error = None;
            guard.fingerprint = None;
            guard.raw_board = None;
            guard.ui_board = None;
            guard.revision += 1;
            guard.updated_at_ms = now_epoch_ms();
            return Some(guard.revision);
        }
        return None;
    }

    // Read bytes; retry once after 40ms if caught mid-write.
    let mut raw_bytes = match fs::read(board_path) {
        Ok(b) => b,
        Err(e) => {
            let mut guard = cache.write().ok()?;
            let err_msg = format!("Failed to read '{}': {e}", board_path.display());
            if guard.load_error.as_deref() != Some(err_msg.as_str()) || force {
                guard.exists = true;
                guard.load_error = Some(err_msg);
                guard.revision += 1;
                guard.updated_at_ms = now_epoch_ms();
                return Some(guard.revision);
            }
            return None;
        }
    };

    let mut fp = fnv1a_hash(&raw_bytes);
    if !force {
        if let Ok(guard) = cache.read() {
            if guard.exists && guard.fingerprint == Some(fp) {
                return None;
            }
        }
    }

    let mut parsed: Result<BoardState, serde_json::Error> = serde_json::from_slice(&raw_bytes);
    if parsed.is_err() {
        thread::sleep(Duration::from_millis(45));
        if let Ok(retry_bytes) = fs::read(board_path) {
            fp = fnv1a_hash(&retry_bytes);
            raw_bytes = retry_bytes;
            parsed = serde_json::from_slice(&raw_bytes);
        }
    }

    let mut guard = cache.write().ok()?;
    match parsed {
        Ok(board) => {
            let ui_data = build_ui_board_data(&board, &guard.recent_job_diagnostics);
            guard.exists = true;
            guard.load_error = None;
            guard.fingerprint = Some(fp);
            guard.raw_board = Some(board);
            guard.ui_board = Some(ui_data);
            guard.revision += 1;
            guard.updated_at_ms = now_epoch_ms();
            Some(guard.revision)
        }
        Err(e) => {
            let err_msg = format!("JSON parse error in '{}': {e}", board_path.display());
            if guard.load_error.as_deref() != Some(err_msg.as_str()) || force {
                guard.exists = true;
                guard.load_error = Some(err_msg);
                guard.fingerprint = Some(fp);
                guard.revision += 1;
                guard.updated_at_ms = now_epoch_ms();
                return Some(guard.revision);
            }
            None
        }
    }
}

pub fn update_recent_job_diagnostics(
    cache: &RwLock<CachedBoardSnapshot>,
    job_diags: Vec<Diagnostic>,
) -> Option<u64> {
    let mut guard = cache.write().ok()?;
    guard.recent_job_diagnostics = job_diags;
    if let Some(raw) = guard.raw_board.clone() {
        guard.ui_board = Some(build_ui_board_data(&raw, &guard.recent_job_diagnostics));
        guard.revision += 1;
        guard.updated_at_ms = now_epoch_ms();
        return Some(guard.revision);
    }
    None
}

/// Parses formatted diagnostic lines emitted by `kinection` CLI commands (`error[code]: msg ...`).
pub fn parse_diagnostics_from_cli_output(output: &str) -> Vec<Diagnostic> {
    let mut out = Vec::new();
    for raw_line in output.lines() {
        let line = raw_line.trim();
        let (severity, rest) = if let Some(r) = line.strip_prefix("error[") {
            (Severity::Error, r)
        } else if let Some(r) = line.strip_prefix("warning[") {
            (Severity::Warning, r)
        } else if let Some(r) = line.strip_prefix("info[") {
            (Severity::Info, r)
        } else {
            continue;
        };
        let Some((code, after_code)) = rest.split_once("]: ") else {
            continue;
        };
        let body = after_code
            .split(" (Help: ")
            .next()
            .unwrap_or(after_code)
            .trim();

        let (body_no_layer, layer) = extract_trailing_layer(body);
        let (msg, location, region) = extract_trailing_spatial(body_no_layer);

        let mut d = match severity {
            Severity::Error => Diagnostic::error(code.trim(), msg.trim()),
            Severity::Warning => Diagnostic::warning(code.trim(), msg.trim()),
            Severity::Info => Diagnostic::info(code.trim(), msg.trim()),
        };
        if let Some(pt) = location {
            d = d.with_location(pt);
        }
        if let Some(rect) = region {
            d = d.with_region(rect);
        }
        if let Some(l) = layer {
            d = d.with_layer(l);
        }
        out.push(d);
    }
    out
}

fn extract_trailing_layer(s: &str) -> (&str, Option<String>) {
    if let Some((prefix, layer_cand)) = s.rsplit_once(" on ") {
        let lc = layer_cand.trim();
        if !lc.is_empty()
            && !lc.contains(' ')
            && (lc.ends_with(".Cu")
                || lc.ends_with(".SilkS")
                || lc.ends_with(".CrtYd")
                || lc == "Edge.Cuts")
        {
            return (prefix, Some(lc.to_string()));
        }
    }
    (s, None)
}

fn extract_trailing_spatial(s: &str) -> (&str, Option<Point2D>, Option<Rect2D>) {
    if let Some((prefix, coords)) = s.rsplit_once(" at (") {
        if let Some(inner) = coords.strip_suffix(')') {
            if let Some((u_s, v_s)) = inner.split_once(',') {
                if let (Ok(u), Ok(v)) = (u_s.trim().parse::<f64>(), v_s.trim().parse::<f64>()) {
                    return (prefix, Some(Point2D::new(u, v)), None);
                }
            }
        }
    }
    if let Some((prefix, rect_s)) = s.rsplit_once(" in [") {
        if let Some(inner) = rect_s.strip_suffix(']') {
            if let Some((p0, p1)) = inner.split_once("..") {
                if let (Some((u0s, v0s)), Some((u1s, v1s))) =
                    (p0.split_once(','), p1.split_once(','))
                {
                    if let (Ok(u0), Ok(v0), Ok(u1), Ok(v1)) = (
                        u0s.trim().parse::<f64>(),
                        v0s.trim().parse::<f64>(),
                        u1s.trim().parse::<f64>(),
                        v1s.trim().parse::<f64>(),
                    ) {
                        return (prefix, None, Some(Rect2D::new(u0, v0, u1, v1)));
                    }
                }
            }
        }
    }
    (s, None, None)
}

pub fn spawn_board_watcher<F>(
    board_path: PathBuf,
    cache: Arc<RwLock<CachedBoardSnapshot>>,
    poll_interval: Duration,
    shutdown: Arc<AtomicBool>,
    on_change: F,
) -> thread::JoinHandle<()>
where
    F: Fn(u64) + Send + 'static,
{
    thread::spawn(move || {
        while !shutdown.load(Ordering::Relaxed) {
            if let Some(rev) = refresh_board_from_disk(&board_path, &cache, false) {
                on_change(rev);
            }
            thread::sleep(poll_interval);
        }
    })
}
