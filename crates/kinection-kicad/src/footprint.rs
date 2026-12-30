//! KiCad `fp-lib-table` footprint lookup and `.kicad_mod` physical parser.

use crate::sexpr::{parse_sexpr, Sexpr};
use crate::KicadError;
use kinection_model::codes;
use kinection_model::geom::{discretize_arc, normalize_angle_deg, round4, Point2D};
use kinection_model::{Diagnostic, FootprintDef, FootprintLine, PadDef, PadKind, PadShape};
use std::f64::consts::PI;
use std::fs;
use std::path::{Path, PathBuf};

const SYSTEM_FOOTPRINT_DIRS: &[&str] = &[
    "/usr/share/kicad/footprints",
    "/usr/local/share/kicad/footprints",
];

const FOOTPRINT_ENV_VARS: &[&str] = &[
    "KICAD_FOOTPRINT_DIR",
    "KICAD10_FOOTPRINT_DIR",
    "KICAD9_FOOTPRINT_DIR",
    "KISYSMOD",
];

#[derive(Debug, Clone, Default)]
pub struct FootprintSearchConfig {
    pub project_dir: Option<PathBuf>,
    pub fp_lib_table: Option<PathBuf>,
    pub kicad_config_dir: Option<PathBuf>,
    pub kicad_footprint_dir: Option<PathBuf>,
    pub search_paths: Vec<PathBuf>,
}

/// Resolve `Library:FootprintName` to an on-disk `.kicad_mod` path and parse it into [`FootprintDef`].
pub fn resolve_footprint(
    footprint_id: &str,
    cfg: &FootprintSearchConfig,
) -> Result<FootprintDef, KicadError> {
    let path = resolve_footprint_path(footprint_id, cfg)?;
    let content =
        fs::read_to_string(&path).map_err(|e| KicadError::io(path.display().to_string(), e))?;
    parse_kicad_mod(footprint_id, &content)
}

/// Resolve `Library:FootprintName` to an existing `.kicad_mod` file path on disk.
pub fn resolve_footprint_path(
    footprint_id: &str,
    cfg: &FootprintSearchConfig,
) -> Result<PathBuf, KicadError> {
    let trimmed = footprint_id.trim();
    if trimmed.is_empty() {
        let diag = Diagnostic::error(
            codes::FOOTPRINT_NOT_FOUND,
            "Component has an empty footprint identifier",
        );
        return Err(KicadError::FootprintResolution {
            diagnostics: vec![diag],
        });
    }

    let (lib_opt, fp_name) = match trimmed.split_once(':') {
        Some((lib, name)) if !lib.trim().is_empty() && !name.trim().is_empty() => {
            (Some(lib.trim()), name.trim())
        }
        Some(_) => {
            let diag = Diagnostic::error(
                codes::FOOTPRINT_NOT_FOUND,
                format!(
                    "Malformed footprint identifier '{trimmed}' (expected 'Library:FootprintName')"
                ),
            );
            return Err(KicadError::FootprintResolution {
                diagnostics: vec![diag],
            });
        }
        None => (None, trimmed),
    };

    let mod_filename = format!("{fp_name}.kicad_mod");
    let mut searched: Vec<String> = Vec::new();
    let mut searched_tables: Vec<String> = Vec::new();
    let mut searched_dirs: Vec<String> = Vec::new();

    // 1. Explicit `cfg.fp_lib_table` and project `fp-lib-table`
    if let Some(lib_name) = lib_opt {
        let mut table_candidates: Vec<PathBuf> = Vec::new();
        if let Some(explicit_table) = &cfg.fp_lib_table {
            table_candidates.push(explicit_table.clone());
        }
        if let Some(proj_dir) = &cfg.project_dir {
            let proj_table = proj_dir.join("fp-lib-table");
            if !table_candidates.contains(&proj_table) {
                table_candidates.push(proj_table);
            }
        }
        for global_table in candidate_global_fp_lib_tables(cfg) {
            if !table_candidates.contains(&global_table) {
                table_candidates.push(global_table);
            }
        }

        for table_path in table_candidates {
            searched_tables.push(table_path.display().to_string());
            if !table_path.is_file() {
                continue;
            }
            if let Ok(uris) = lookup_uris_in_fp_lib_table(&table_path, lib_name) {
                for raw_uri in uris {
                    let expanded = expand_kicad_uri(&raw_uri, &table_path, cfg);
                    let candidate = expanded.join(&mod_filename);
                    if candidate.is_file() {
                        return Ok(candidate);
                    }
                    searched.push(candidate.display().to_string());
                }
            }
        }
    }

    // 2. Explicit `search_paths`
    for dir in &cfg.search_paths {
        searched_dirs.push(dir.display().to_string());
        if let Some(found) = check_dir_for_footprint(dir, lib_opt, &mod_filename, &mut searched) {
            return Ok(found);
        }
    }

    // 3. Explicit `cfg.kicad_footprint_dir`
    if let Some(fp_dir) = &cfg.kicad_footprint_dir {
        searched_dirs.push(fp_dir.display().to_string());
        if let Some(found) = check_dir_for_footprint(fp_dir, lib_opt, &mod_filename, &mut searched)
        {
            return Ok(found);
        }
    }

    // 4. Environment variables (`KICAD_FOOTPRINT_DIR`, `KICAD10_FOOTPRINT_DIR`, `KICAD9_FOOTPRINT_DIR`, `KISYSMOD`)
    for var in FOOTPRINT_ENV_VARS {
        if let Ok(val) = std::env::var(var) {
            let trimmed_val = val.trim();
            if !trimmed_val.is_empty() {
                let env_dir = PathBuf::from(trimmed_val);
                searched_dirs.push(env_dir.display().to_string());
                if let Some(found) =
                    check_dir_for_footprint(&env_dir, lib_opt, &mod_filename, &mut searched)
                {
                    return Ok(found);
                }
            }
        }
    }

    // 5. System fallback `/usr/share/kicad/footprints`
    for sys_str in SYSTEM_FOOTPRINT_DIRS {
        let sys_dir = Path::new(sys_str);
        if sys_dir.is_dir() {
            searched_dirs.push(sys_dir.display().to_string());
            if let Some(found) =
                check_dir_for_footprint(sys_dir, lib_opt, &mod_filename, &mut searched)
            {
                return Ok(found);
            }
        }
    }

    let tables_desc = if searched_tables.is_empty() {
        "none".to_string()
    } else {
        searched_tables.join(", ")
    };
    let dirs_desc = if searched_dirs.is_empty() {
        "none".to_string()
    } else {
        searched_dirs.join(", ")
    };
    let diag = Diagnostic::error(
        codes::FOOTPRINT_NOT_FOUND,
        format!(
            "Footprint '{trimmed}' could not be resolved via fp-lib-table [{tables_desc}] or search dirs [{dirs_desc}]"
        ),
    )
    .with_details(serde_json::json!({
        "footprint_id": trimmed,
        "searched_tables": searched_tables,
        "searched_dirs": searched_dirs,
        "searched_candidates": searched,
    }));
    Err(KicadError::FootprintResolution {
        diagnostics: vec![diag],
    })
}

fn check_dir_for_footprint(
    dir: &Path,
    lib_opt: Option<&str>,
    mod_filename: &str,
    searched: &mut Vec<String>,
) -> Option<PathBuf> {
    if let Some(lib) = lib_opt {
        let pretty_name = format!("{lib}.pretty");
        // Check `<dir>/<Library>.pretty/<FootprintName>.kicad_mod`
        let c1 = dir.join(&pretty_name).join(mod_filename);
        if c1.is_file() {
            return Some(c1);
        }
        searched.push(c1.display().to_string());

        // Check `<dir>/<FootprintName>.kicad_mod` if `<dir>` is already `<Library>.pretty` or `<Library>`
        let dir_name = dir.file_name().and_then(|s| s.to_str()).unwrap_or("");
        if dir_name == pretty_name || dir_name == lib {
            let c2 = dir.join(mod_filename);
            if c2.is_file() {
                return Some(c2);
            }
            searched.push(c2.display().to_string());
        }

        // Also check `<dir>/<Library>/<FootprintName>.kicad_mod`
        let c3 = dir.join(lib).join(mod_filename);
        if c3.is_file() {
            return Some(c3);
        }
    } else {
        let c = dir.join(mod_filename);
        if c.is_file() {
            return Some(c);
        }
        searched.push(c.display().to_string());
    }
    None
}

fn candidate_global_fp_lib_tables(cfg: &FootprintSearchConfig) -> Vec<PathBuf> {
    let mut roots: Vec<PathBuf> = Vec::new();
    if let Some(cdir) = &cfg.kicad_config_dir {
        roots.push(cdir.clone());
    }
    if let Ok(xdg) = std::env::var("XDG_CONFIG_HOME") {
        if !xdg.trim().is_empty() {
            roots.push(PathBuf::from(xdg).join("kicad"));
        }
    } else if let Ok(home) = std::env::var("HOME") {
        if !home.trim().is_empty() {
            roots.push(PathBuf::from(home).join(".config").join("kicad"));
        }
    }

    let mut out = Vec::new();
    for root in roots {
        out.push(root.join("fp-lib-table"));
        for ver in ["10.0", "9.99", "9.0", "8.0"] {
            out.push(root.join(ver).join("fp-lib-table"));
        }
    }
    out
}

fn lookup_uris_in_fp_lib_table(
    table_path: &Path,
    lib_name: &str,
) -> Result<Vec<String>, KicadError> {
    let raw = fs::read_to_string(table_path)
        .map_err(|e| KicadError::io(table_path.display().to_string(), e))?;
    let ast = parse_sexpr(&raw)?;
    if !ast.is_tagged("fp_lib_table") {
        return Ok(Vec::new());
    }
    let mut uris = Vec::new();
    for lib_node in ast.children_tagged("lib") {
        if lib_node.find_child("disabled").is_some() {
            continue;
        }
        if lib_node.child_str("name") == Some(lib_name) {
            if let Some(uri) = lib_node.child_str("uri") {
                uris.push(uri.to_string());
            }
        }
    }
    Ok(uris)
}

fn default_footprint_base_dir(cfg: &FootprintSearchConfig) -> PathBuf {
    if let Some(dir) = &cfg.kicad_footprint_dir {
        return dir.clone();
    }
    for var in FOOTPRINT_ENV_VARS {
        if let Ok(val) = std::env::var(var) {
            if !val.trim().is_empty() {
                return PathBuf::from(val);
            }
        }
    }
    for sys_str in SYSTEM_FOOTPRINT_DIRS {
        let p = Path::new(sys_str);
        if p.is_dir() {
            return p.to_path_buf();
        }
    }
    PathBuf::from(SYSTEM_FOOTPRINT_DIRS[0])
}

fn expand_kicad_uri(raw_uri: &str, table_path: &Path, cfg: &FootprintSearchConfig) -> PathBuf {
    let stripped = raw_uri.strip_prefix("file://").unwrap_or(raw_uri);
    let proj_base = cfg
        .project_dir
        .as_deref()
        .or_else(|| table_path.parent())
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or_else(|| Path::new("."));

    let mut expanded = String::with_capacity(stripped.len());
    let mut rest = stripped;
    while let Some(open) = rest.find("${") {
        expanded.push_str(&rest[..open]);
        let after_open = &rest[open + 2..];
        if let Some(close) = after_open.find('}') {
            let var_name = &after_open[..close];
            let replacement = if var_name == "KIPRJMOD" {
                proj_base.to_string_lossy().into_owned()
            } else if matches!(
                var_name,
                "KICAD_FOOTPRINT_DIR"
                    | "KICAD10_FOOTPRINT_DIR"
                    | "KICAD9_FOOTPRINT_DIR"
                    | "KICAD8_FOOTPRINT_DIR"
                    | "KICAD7_FOOTPRINT_DIR"
                    | "KICAD6_FOOTPRINT_DIR"
                    | "KISYSMOD"
            ) {
                if let Some(dir) = &cfg.kicad_footprint_dir {
                    dir.to_string_lossy().into_owned()
                } else if let Ok(v) = std::env::var(var_name) {
                    if !v.trim().is_empty() {
                        v
                    } else {
                        default_footprint_base_dir(cfg)
                            .to_string_lossy()
                            .into_owned()
                    }
                } else {
                    default_footprint_base_dir(cfg)
                        .to_string_lossy()
                        .into_owned()
                }
            } else {
                std::env::var(var_name).unwrap_or_default()
            };
            expanded.push_str(&replacement);
            rest = &after_open[close + 1..];
        } else {
            expanded.push_str(&rest[open..]);
            rest = "";
            break;
        }
    }
    expanded.push_str(rest);

    let path = PathBuf::from(&expanded);
    if path.is_relative() {
        proj_base.join(path)
    } else {
        path
    }
}

/// Parse a `.kicad_mod` footprint definition into [`FootprintDef`].
pub fn parse_kicad_mod(footprint_id: &str, content: &str) -> Result<FootprintDef, KicadError> {
    let ast = parse_sexpr(content)?;
    if !matches!(ast.head(), Some("footprint" | "module")) {
        return Err(KicadError::Sexpr(format!(
            "expected '(footprint ...)' or '(module ...)' in '{footprint_id}', got '{:?}'",
            ast.head()
        )));
    }

    let mut pads: Vec<PadDef> = Vec::new();
    let mut courtyard_rings: Vec<Vec<(f64, f64)>> = Vec::new();
    let mut courtyard_segments: Vec<((f64, f64), (f64, f64))> = Vec::new();
    let mut silk_lines: Vec<FootprintLine> = Vec::new();
    let mut fab_lines: Vec<FootprintLine> = Vec::new();
    let mut copper_graphics: Vec<kinection_model::FootprintGraphic> = Vec::new();
    let mut mask_openings: Vec<kinection_model::FootprintGraphic> = Vec::new();
    let mut net_tie_pad_groups: Vec<Vec<String>> = Vec::new();

    for child in ast.as_list().unwrap_or(&[]).iter().skip(1) {
        let Some(tag) = child.head() else {
            continue;
        };
        match tag {
            "net_tie_pad_groups" => {
                for tok in child.as_list().unwrap_or(&[]).iter().skip(1) {
                    if let Some(s) = tok.as_atom() {
                        let grp: Vec<String> = s
                            .split(',')
                            .map(str::trim)
                            .filter(|p| !p.is_empty())
                            .map(str::to_string)
                            .collect();
                        if !grp.is_empty() {
                            net_tie_pad_groups.push(grp);
                        }
                    }
                }
            }
            "pad" => {
                if let Some(pad) = parse_pad_node(child) {
                    pads.push(pad);
                }
            }
            "fp_line" => {
                let Some(layer) = child.child_str("layer").map(normalize_layer_name) else {
                    continue;
                };
                let (Some((x0, y0)), Some((x1, y1))) =
                    (child.child_xy("start"), child.child_xy("end"))
                else {
                    continue;
                };
                let w = extract_stroke_width(child);
                if is_copper_layer(&layer) {
                    copper_graphics.push(kinection_model::FootprintGraphic {
                        layer: layer.clone(),
                        points: vec![(round4(x0), round4(y0)), (round4(x1), round4(y1))],
                        stroke_width_mm: w,
                        filled: false,
                    });
                } else if is_mask_layer(&layer) {
                    mask_openings.push(kinection_model::FootprintGraphic {
                        layer: layer.clone(),
                        points: vec![(round4(x0), round4(y0)), (round4(x1), round4(y1))],
                        stroke_width_mm: w,
                        filled: false,
                    });
                }
                push_graphic_segment(
                    &layer,
                    (x0, y0),
                    (x1, y1),
                    w,
                    &mut courtyard_segments,
                    &mut silk_lines,
                    &mut fab_lines,
                );
            }
            "fp_rect" => {
                let Some(layer) = child.child_str("layer").map(normalize_layer_name) else {
                    continue;
                };
                let (Some((x0, y0)), Some((x1, y1))) =
                    (child.child_xy("start"), child.child_xy("end"))
                else {
                    continue;
                };
                let w = extract_stroke_width(child);
                let filled = extract_graphic_filled(child, false);
                let min_x = x0.min(x1);
                let max_x = x0.max(x1);
                let min_y = y0.min(y1);
                let max_y = y0.max(y1);
                let corners = [
                    (round4(min_x), round4(min_y)),
                    (round4(max_x), round4(min_y)),
                    (round4(max_x), round4(max_y)),
                    (round4(min_x), round4(max_y)),
                ];
                if is_copper_layer(&layer) && max_x > min_x && max_y > min_y {
                    copper_graphics.push(kinection_model::FootprintGraphic {
                        layer: layer.clone(),
                        points: corners.to_vec(),
                        stroke_width_mm: w,
                        filled,
                    });
                } else if is_mask_layer(&layer) && max_x > min_x && max_y > min_y {
                    mask_openings.push(kinection_model::FootprintGraphic {
                        layer: layer.clone(),
                        points: corners.to_vec(),
                        stroke_width_mm: w,
                        filled,
                    });
                }
                if is_courtyard_layer(&layer) {
                    if max_x > min_x && max_y > min_y {
                        courtyard_rings.push(corners.to_vec());
                    }
                } else {
                    for i in 0..4 {
                        push_graphic_segment(
                            &layer,
                            corners[i],
                            corners[(i + 1) % 4],
                            w,
                            &mut courtyard_segments,
                            &mut silk_lines,
                            &mut fab_lines,
                        );
                    }
                }
            }
            "fp_poly" => {
                let Some(layer) = child.child_str("layer").map(normalize_layer_name) else {
                    continue;
                };
                let w = extract_stroke_width(child);
                let filled = extract_graphic_filled(child, true);
                let pts = extract_pts_list(child);
                if pts.len() >= 3 && is_copper_layer(&layer) {
                    copper_graphics.push(kinection_model::FootprintGraphic {
                        layer: layer.clone(),
                        points: pts.clone(),
                        stroke_width_mm: w,
                        filled,
                    });
                } else if pts.len() >= 3 && is_mask_layer(&layer) {
                    mask_openings.push(kinection_model::FootprintGraphic {
                        layer: layer.clone(),
                        points: pts.clone(),
                        stroke_width_mm: w,
                        filled,
                    });
                }
                if pts.len() >= 3 && is_courtyard_layer(&layer) {
                    courtyard_rings.push(pts);
                } else if pts.len() >= 2 {
                    for i in 0..pts.len() {
                        push_graphic_segment(
                            &layer,
                            pts[i],
                            pts[(i + 1) % pts.len()],
                            w,
                            &mut courtyard_segments,
                            &mut silk_lines,
                            &mut fab_lines,
                        );
                    }
                }
            }
            "fp_circle" => {
                let Some(layer) = child.child_str("layer").map(normalize_layer_name) else {
                    continue;
                };
                let (Some((cx, cy)), Some((ex, ey))) =
                    (child.child_xy("center"), child.child_xy("end"))
                else {
                    continue;
                };
                let r = (ex - cx).hypot(ey - cy);
                if r <= 1e-6 {
                    continue;
                }
                let w = extract_stroke_width(child);
                let filled = extract_graphic_filled(child, false);
                let steps = 24usize;
                let mut ring = Vec::with_capacity(steps);
                for i in 0..steps {
                    let ang = 2.0 * PI * (i as f64) / (steps as f64);
                    ring.push((round4(cx + r * ang.cos()), round4(cy + r * ang.sin())));
                }
                if is_copper_layer(&layer) {
                    copper_graphics.push(kinection_model::FootprintGraphic {
                        layer: layer.clone(),
                        points: ring.clone(),
                        stroke_width_mm: w,
                        filled,
                    });
                } else if is_mask_layer(&layer) {
                    mask_openings.push(kinection_model::FootprintGraphic {
                        layer: layer.clone(),
                        points: ring.clone(),
                        stroke_width_mm: w,
                        filled,
                    });
                }
                if is_courtyard_layer(&layer) {
                    courtyard_rings.push(ring);
                } else {
                    for i in 0..steps {
                        push_graphic_segment(
                            &layer,
                            ring[i],
                            ring[(i + 1) % steps],
                            w,
                            &mut courtyard_segments,
                            &mut silk_lines,
                            &mut fab_lines,
                        );
                    }
                }
            }
            "fp_arc" => {
                let Some(layer) = child.child_str("layer").map(normalize_layer_name) else {
                    continue;
                };
                let (Some((xs, ys)), Some((xm, ym)), Some((xe, ye))) = (
                    child.child_xy("start"),
                    child.child_xy("mid"),
                    child.child_xy("end"),
                ) else {
                    continue;
                };
                let w = extract_stroke_width(child);
                let arc_pts = discretize_arc(
                    Point2D::new(xs, ys),
                    Point2D::new(xm, ym),
                    Point2D::new(xe, ye),
                    0.05,
                );
                let local_arc: Vec<(f64, f64)> =
                    arc_pts.iter().map(|p| (round4(p.u), round4(p.v))).collect();
                if local_arc.len() >= 2 && is_copper_layer(&layer) {
                    copper_graphics.push(kinection_model::FootprintGraphic {
                        layer: layer.clone(),
                        points: local_arc.clone(),
                        stroke_width_mm: w,
                        filled: false,
                    });
                } else if local_arc.len() >= 2 && is_mask_layer(&layer) {
                    mask_openings.push(kinection_model::FootprintGraphic {
                        layer: layer.clone(),
                        points: local_arc.clone(),
                        stroke_width_mm: w,
                        filled: false,
                    });
                }
                for pair in arc_pts.windows(2) {
                    push_graphic_segment(
                        &layer,
                        (round4(pair[0].u), round4(pair[0].v)),
                        (round4(pair[1].u), round4(pair[1].v)),
                        w,
                        &mut courtyard_segments,
                        &mut silk_lines,
                        &mut fab_lines,
                    );
                }
            }
            _ => {}
        }
    }

    if !courtyard_segments.is_empty() {
        let mut stitched = stitch_courtyard_segments(&courtyard_segments);
        courtyard_rings.append(&mut stitched);
    }

    Ok(FootprintDef {
        footprint_id: footprint_id.to_string(),
        pads,
        courtyards: courtyard_rings,
        silk_lines,
        fab_lines,
        copper_graphics,
        mask_openings,
        net_tie_pad_groups,
        raw_kicad_mod: Some(content.to_string()),
    })
}

fn is_copper_layer(layer: &str) -> bool {
    layer.ends_with(".Cu")
}

fn is_mask_layer(layer: &str) -> bool {
    matches!(layer, "F.Mask" | "B.Mask" | "*.Mask")
}

fn extract_graphic_filled(node: &Sexpr, default_filled: bool) -> bool {
    match node.child_str("fill") {
        Some("yes" | "solid" | "true") => true,
        Some("no" | "none" | "false") => false,
        _ => default_filled,
    }
}

fn normalize_layer_name(raw: &str) -> String {
    match raw {
        "F.Silkscreen" => "F.SilkS".to_string(),
        "B.Silkscreen" => "B.SilkS".to_string(),
        "F.Courtyard" => "F.CrtYd".to_string(),
        "B.Courtyard" => "B.CrtYd".to_string(),
        other => other.to_string(),
    }
}

fn is_courtyard_layer(layer: &str) -> bool {
    matches!(layer, "F.CrtYd" | "B.CrtYd")
}

fn is_silk_layer(layer: &str) -> bool {
    matches!(layer, "F.SilkS" | "B.SilkS")
}

fn is_fab_layer(layer: &str) -> bool {
    matches!(layer, "F.Fab" | "B.Fab")
}

fn extract_stroke_width(node: &Sexpr) -> f64 {
    if let Some(stroke) = node.find_child("stroke") {
        if let Some(w) = stroke.child_f64("width") {
            return round4(w);
        }
    }
    node.child_f64("width").map(round4).unwrap_or(0.1)
}

fn extract_pts_list(node: &Sexpr) -> Vec<(f64, f64)> {
    let Some(pts_node) = node.find_child("pts") else {
        return Vec::new();
    };
    let mut out = Vec::new();
    for item in pts_node.as_list().unwrap_or(&[]).iter().skip(1) {
        match item.head() {
            Some("xy") => {
                let list = item.as_list().unwrap_or(&[]);
                if let (Some(x), Some(y)) = (
                    list.get(1).and_then(Sexpr::as_f64),
                    list.get(2).and_then(Sexpr::as_f64),
                ) {
                    push_dedup_xy(&mut out, (round4(x), round4(y)));
                }
            }
            Some("arc") => {
                if let (Some((xs, ys)), Some((xm, ym)), Some((xe, ye))) = (
                    item.child_xy("start"),
                    item.child_xy("mid"),
                    item.child_xy("end"),
                ) {
                    for p in discretize_arc(
                        Point2D::new(xs, ys),
                        Point2D::new(xm, ym),
                        Point2D::new(xe, ye),
                        0.05,
                    ) {
                        push_dedup_xy(&mut out, (round4(p.u), round4(p.v)));
                    }
                }
            }
            _ => {}
        }
    }
    if out.len() >= 2 {
        let first = out[0];
        let last = *out.last().unwrap();
        if (first.0 - last.0).hypot(first.1 - last.1) < 1e-5 {
            out.pop();
        }
    }
    out
}

fn push_dedup_xy(pts: &mut Vec<(f64, f64)>, pt: (f64, f64)) {
    if pts
        .last()
        .is_none_or(|&(lx, ly)| (lx - pt.0).hypot(ly - pt.1) >= 1e-5)
    {
        pts.push(pt);
    }
}

type LocalSeg = ((f64, f64), (f64, f64));

fn push_graphic_segment(
    layer: &str,
    a: (f64, f64),
    b: (f64, f64),
    width: f64,
    courtyard_segments: &mut Vec<LocalSeg>,
    silk_lines: &mut Vec<FootprintLine>,
    fab_lines: &mut Vec<FootprintLine>,
) {
    if (a.0 - b.0).hypot(a.1 - b.1) < 1e-6 {
        return;
    }
    if is_courtyard_layer(layer) {
        courtyard_segments.push(((round4(a.0), round4(a.1)), (round4(b.0), round4(b.1))));
    } else if is_silk_layer(layer) {
        silk_lines.push(FootprintLine {
            layer: layer.to_string(),
            start_x: round4(a.0),
            start_y: round4(a.1),
            end_x: round4(b.0),
            end_y: round4(b.1),
            width,
        });
    } else if is_fab_layer(layer) {
        fab_lines.push(FootprintLine {
            layer: layer.to_string(),
            start_x: round4(a.0),
            start_y: round4(a.1),
            end_x: round4(b.0),
            end_y: round4(b.1),
            width,
        });
    }
}

fn stitch_courtyard_segments(segments: &[LocalSeg]) -> Vec<Vec<(f64, f64)>> {
    const SNAP_TOL: f64 = 1.5e-2;
    let mut used = vec![false; segments.len()];
    let mut closed_rings: Vec<Vec<(f64, f64)>> = Vec::new();
    let mut open_pts: Vec<(f64, f64)> = Vec::new();

    for start_idx in 0..segments.len() {
        if used[start_idx] {
            continue;
        }
        used[start_idx] = true;
        let mut chain = vec![segments[start_idx].0, segments[start_idx].1];

        loop {
            let head = chain[0];
            let tail = *chain.last().unwrap();
            if chain.len() >= 4 && (head.0 - tail.0).hypot(head.1 - tail.1) <= SNAP_TOL {
                chain.pop();
                break;
            }

            let mut best_match: Option<(usize, bool, bool, f64)> = None;
            // (seg_idx, attach_to_tail, reverse_seg, dist)
            for (idx, &(a, b)) in segments.iter().enumerate() {
                if used[idx] {
                    continue;
                }
                let d_tail_a = (tail.0 - a.0).hypot(tail.1 - a.1);
                let d_tail_b = (tail.0 - b.0).hypot(tail.1 - b.1);
                let d_head_b = (head.0 - b.0).hypot(head.1 - b.1);
                let d_head_a = (head.0 - a.0).hypot(head.1 - a.1);

                for (attach_tail, rev, d) in [
                    (true, false, d_tail_a),
                    (true, true, d_tail_b),
                    (false, false, d_head_b),
                    (false, true, d_head_a),
                ] {
                    if d <= SNAP_TOL && best_match.is_none_or(|(_, _, _, bd)| d < bd) {
                        best_match = Some((idx, attach_tail, rev, d));
                    }
                }
            }

            let Some((idx, attach_tail, rev, _)) = best_match else {
                break;
            };
            used[idx] = true;
            let (a, b) = segments[idx];
            if attach_tail {
                let next_pt = if rev { a } else { b };
                chain.push(next_pt);
            } else {
                let prev_pt = if rev { b } else { a };
                chain.insert(0, prev_pt);
            }
        }

        let head = chain[0];
        let tail = *chain.last().unwrap();
        if chain.len() >= 3 && (head.0 - tail.0).hypot(head.1 - tail.1) <= SNAP_TOL {
            if (head.0 - tail.0).hypot(head.1 - tail.1) <= SNAP_TOL && chain.len() >= 4 {
                chain.pop();
            }
            closed_rings.push(chain);
        } else {
            open_pts.extend(chain);
        }
    }

    if closed_rings.is_empty() && open_pts.len() >= 2 {
        let min_x = open_pts.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
        let max_x = open_pts
            .iter()
            .map(|p| p.0)
            .fold(f64::NEG_INFINITY, f64::max);
        let min_y = open_pts.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
        let max_y = open_pts
            .iter()
            .map(|p| p.1)
            .fold(f64::NEG_INFINITY, f64::max);
        if max_x > min_x && max_y > min_y {
            closed_rings.push(vec![
                (round4(min_x), round4(min_y)),
                (round4(max_x), round4(min_y)),
                (round4(max_x), round4(max_y)),
                (round4(min_x), round4(max_y)),
            ]);
        }
    }

    closed_rings
}

fn parse_pad_node(node: &Sexpr) -> Option<PadDef> {
    let items = node.as_list()?;
    // `(pad "<num>" <smd|thru_hole|np_thru_hole|connect> <circle|rect|roundrect|oval|trapezoid|custom> ...)`
    let number = items.get(1)?.as_atom()?.to_string();
    let raw_kind = items.get(2)?.as_atom()?;
    let raw_shape = items.get(3)?.as_atom()?;

    let kind = match raw_kind {
        "smd" | "connect" => PadKind::Smd,
        "thru_hole" => PadKind::ThruHole,
        "np_thru_hole" => PadKind::NpThruHole,
        _ => PadKind::Smd,
    };

    let shape = match raw_shape {
        "circle" => PadShape::Circle,
        "rect" => PadShape::Rect,
        "roundrect" => PadShape::RoundRect,
        "oval" => PadShape::Oval,
        "trapezoid" | "custom" => PadShape::Custom,
        _ => PadShape::Rect,
    };

    let mut local_x = 0.0;
    let mut local_y = 0.0;
    let mut local_angle_deg = 0.0;
    if let Some(at_node) = node.find_child("at") {
        if let Some(at_items) = at_node.as_list() {
            local_x = at_items.get(1).and_then(Sexpr::as_f64).unwrap_or(0.0);
            local_y = at_items.get(2).and_then(Sexpr::as_f64).unwrap_or(0.0);
            local_angle_deg =
                normalize_angle_deg(at_items.get(3).and_then(Sexpr::as_f64).unwrap_or(0.0));
        }
    }

    let (mut size_w, mut size_h) = node.child_xy("size").unwrap_or((0.0, 0.0));
    if raw_shape == "trapezoid" {
        if let Some((dw, dh)) = node.child_xy("rect_delta") {
            size_w += dw.abs();
            size_h += dh.abs();
        }
    }

    // Drill: `(drill 0.8)` or `(drill oval 0.8 1.2)` or `(drill 0.8 (offset ...))`
    let drill_mm = node.find_child("drill").and_then(|drill_node| {
        let mut max_d: Option<f64> = None;
        for tok in drill_node.as_list().unwrap_or(&[]).iter().skip(1) {
            if let Some(val) = tok.as_f64() {
                if val > 0.0 {
                    max_d = Some(max_d.map_or(val, |cur| cur.max(val)));
                }
            }
        }
        max_d.map(round4)
    });

    let mut layers = Vec::new();
    if let Some(layers_node) = node.find_child("layers") {
        for tok in layers_node.as_list().unwrap_or(&[]).iter().skip(1) {
            if let Some(l) = tok.as_atom() {
                layers.push(normalize_layer_name(l));
            }
        }
    }

    // Expand `size_w` and `size_h` for `custom` pads to enclose all `(primitives ...)`
    if shape == PadShape::Custom || node.find_child("primitives").is_some() {
        if let Some(prims) = node.find_child("primitives") {
            let (prim_half_w, prim_half_h) = compute_primitives_half_extents(prims);
            size_w = size_w.max(prim_half_w * 2.0);
            size_h = size_h.max(prim_half_h * 2.0);
        }
    }

    Some(PadDef {
        number,
        kind,
        shape,
        local_x: round4(local_x),
        local_y: round4(local_y),
        local_angle_deg,
        size_w: round4(size_w),
        size_h: round4(size_h),
        drill_mm,
        layers,
    })
}

fn compute_primitives_half_extents(prims_node: &Sexpr) -> (f64, f64) {
    let mut max_x = 0.0_f64;
    let mut max_y = 0.0_f64;

    for prim in prims_node.as_list().unwrap_or(&[]).iter().skip(1) {
        let half_stroke = extract_stroke_width(prim) * 0.5;
        let has_explicit_width =
            prim.find_child("width").is_some() || prim.find_child("stroke").is_some();
        let margin = if has_explicit_width { half_stroke } else { 0.0 };

        match prim.head() {
            Some("gr_poly") => {
                for (x, y) in extract_pts_list(prim) {
                    max_x = max_x.max(x.abs() + margin);
                    max_y = max_y.max(y.abs() + margin);
                }
            }
            Some("gr_line" | "gr_rect") => {
                if let Some((x0, y0)) = prim.child_xy("start") {
                    max_x = max_x.max(x0.abs() + margin);
                    max_y = max_y.max(y0.abs() + margin);
                }
                if let Some((x1, y1)) = prim.child_xy("end") {
                    max_x = max_x.max(x1.abs() + margin);
                    max_y = max_y.max(y1.abs() + margin);
                }
            }
            Some("gr_circle") => {
                if let (Some((cx, cy)), Some((ex, ey))) =
                    (prim.child_xy("center"), prim.child_xy("end"))
                {
                    let r = (ex - cx).hypot(ey - cy);
                    max_x = max_x.max(cx.abs() + r + margin);
                    max_y = max_y.max(cy.abs() + r + margin);
                }
            }
            Some("gr_arc") => {
                if let (Some((xs, ys)), Some((xm, ym)), Some((xe, ye))) = (
                    prim.child_xy("start"),
                    prim.child_xy("mid"),
                    prim.child_xy("end"),
                ) {
                    for p in discretize_arc(
                        Point2D::new(xs, ys),
                        Point2D::new(xm, ym),
                        Point2D::new(xe, ye),
                        0.05,
                    ) {
                        max_x = max_x.max(p.u.abs() + margin);
                        max_y = max_y.max(p.v.abs() + margin);
                    }
                }
            }
            _ => {}
        }
    }

    (max_x, max_y)
}

#[cfg(test)]
mod tests {
    use super::*;
    use tempfile::TempDir;

    #[test]
    fn test_resolve_system_footprints_and_custom_pads() {
        let cfg = FootprintSearchConfig::default();
        let r0402 = resolve_footprint("Resistor_SMD:R_0402_1005Metric", &cfg)
            .expect("resolve system R_0402");
        assert_eq!(r0402.pads.len(), 2);
        assert_eq!(r0402.pads[0].number, "1");
        assert_eq!(r0402.pads[0].kind, PadKind::Smd);
        assert_eq!(r0402.pads[0].shape, PadShape::RoundRect);
        assert!(!r0402.courtyards.is_empty());
        assert!(!r0402.fab_lines.is_empty());
        assert!(r0402.raw_kicad_mod.is_some());

        let soic8 = resolve_footprint("Package_SO:SOIC-8_3.9x4.9mm_P1.27mm", &cfg)
            .expect("resolve system SOIC-8");
        assert_eq!(soic8.pads.len(), 8);
        assert!(!soic8.courtyards.is_empty());
        assert!(!soic8.silk_lines.is_empty());

        let jumper = resolve_footprint(
            "Jumper:SolderJumper-2_P1.3mm_Open_TrianglePad1.0x1.5mm",
            &cfg,
        )
        .expect("resolve custom-pad solder jumper");
        assert_eq!(jumper.pads.len(), 2);
        assert_eq!(jumper.pads[0].shape, PadShape::Custom);
        assert!(jumper.pads[0].size_w >= 1.9);
        assert!(jumper.pads[0].size_h >= 1.4);
    }

    #[test]
    fn test_custom_fp_lib_table_with_kiprjmod() {
        let tmp = TempDir::new().unwrap();
        let lib_dir = tmp.path().join("footprints").join("MyCustom.pretty");
        fs::create_dir_all(&lib_dir).unwrap();
        let kicad_mod = r#"(footprint "TestPart"
            (layer "F.Cu")
            (fp_line (start -1 -1) (end 1 -1) (layer "F.CrtYd") (width 0.05))
            (fp_line (start 1 1) (end -1 1) (layer "F.CrtYd") (width 0.05))
            (fp_line (start 1 -1) (end 1 1) (layer "F.CrtYd") (width 0.05))
            (fp_line (start -1 1) (end -1 -1) (layer "F.CrtYd") (width 0.05))
            (pad "" np_thru_hole circle (at 0 0) (size 1.0 1.0) (drill 1.0) (layers "*.Cu" "*.Mask"))
            (pad "1" thru_hole oval (at 0.5 0 90) (size 1.2 1.6) (drill oval 0.6 0.9) (layers "*.Cu" "*.Mask"))
        )"#;
        fs::write(lib_dir.join("TestPart.kicad_mod"), kicad_mod).unwrap();

        let table = r#"(fp_lib_table
            (version 7)
            (lib (name "MyCustom") (type "KiCad") (uri "${KIPRJMOD}/footprints/MyCustom.pretty") (options "") (descr ""))
        )"#;
        fs::write(tmp.path().join("fp-lib-table"), table).unwrap();

        let cfg = FootprintSearchConfig {
            project_dir: Some(tmp.path().to_path_buf()),
            ..Default::default()
        };
        let fp = resolve_footprint("MyCustom:TestPart", &cfg).expect("resolve via ${KIPRJMOD}");
        assert_eq!(fp.pads.len(), 2);
        assert_eq!(fp.pads[0].kind, PadKind::NpThruHole);
        assert_eq!(fp.pads[0].number, "");
        assert_eq!(fp.pads[1].kind, PadKind::ThruHole);
        assert_eq!(fp.pads[1].drill_mm, Some(0.9));
        assert_eq!(fp.courtyards.len(), 1);
        assert_eq!(fp.courtyards[0].len(), 4);
    }

    #[test]
    fn test_kiprjmod_expands_relative_to_cwd_for_bare_table_filename() {
        // Issue #7: `Path::new("fp-lib-table").parent()` is `Some("")`, which must not anchor
        // `${KIPRJMOD}` at the filesystem root.
        let cfg = FootprintSearchConfig::default();
        let p = expand_kicad_uri("${KIPRJMOD}/../lib.pretty", Path::new("fp-lib-table"), &cfg);
        assert_eq!(p, PathBuf::from("./../lib.pretty"));
        assert!(!p.starts_with("/"));
    }

    #[test]
    fn test_parse_net_tie_copper_graphics_and_mask_openings() {
        let net_tie_mod = r#"(footprint "NetTie-2_SMD_Pad2.0mm"
            (layer "F.Cu")
            (net_tie_pad_groups "1,2")
            (fp_poly
                (pts (xy -2.0 -1.0) (xy 2.0 -1.0) (xy 2.0 1.0) (xy -2.0 1.0))
                (stroke (width 0.0) (type solid))
                (fill solid)
                (layer "F.Cu")
            )
            (fp_rect (start -4.0 -4.0) (end 4.0 4.0) (stroke (width 0.0) (type solid)) (fill yes) (layer "F.Mask"))
            (pad "1" smd circle (at -2.0 0) (size 2.0 2.0) (layers "F.Cu"))
            (pad "2" smd circle (at 2.0 0) (size 2.0 2.0) (layers "F.Cu"))
        )"#;
        let fp = parse_kicad_mod("NetTie:NetTie-2_SMD_Pad2.0mm", net_tie_mod).unwrap();
        assert_eq!(
            fp.net_tie_pad_groups,
            vec![vec!["1".to_string(), "2".to_string()]]
        );
        assert_eq!(fp.copper_graphics.len(), 1);
        assert!(fp.copper_graphics[0].filled);
        assert_eq!(fp.copper_graphics[0].layer, "F.Cu");
        assert_eq!(fp.mask_openings.len(), 1);
        assert!(fp.mask_openings[0].filled);
        assert_eq!(fp.mask_openings[0].layer, "F.Mask");

        // Missing footprint diagnostic lists searched tables and directories
        let cfg = FootprintSearchConfig {
            project_dir: Some(PathBuf::from("/nonexistent/proj")),
            search_paths: vec![PathBuf::from("/nonexistent/lib")],
            ..Default::default()
        };
        let err = resolve_footprint_path("CustomLib:MissingPart", &cfg).unwrap_err();
        let diags = err.diagnostics();
        assert_eq!(diags.len(), 1);
        assert!(diags[0].message.contains("fp-lib-table"));
        let details = diags[0].details.as_ref().unwrap();
        assert!(details["searched_tables"]
            .as_array()
            .unwrap()
            .iter()
            .any(|v| v
                .as_str()
                .unwrap()
                .contains("/nonexistent/proj/fp-lib-table")));
        assert!(details["searched_dirs"]
            .as_array()
            .unwrap()
            .iter()
            .any(|v| v.as_str().unwrap().contains("/nonexistent/lib")));
    }
}
