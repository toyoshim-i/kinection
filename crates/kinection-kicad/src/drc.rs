//! Headless `kicad-cli` DRC runner and Gerber/drill/position fabrication exporter.

use crate::export::{export_kicad_pro_and_dru, kicad_uuid_for, pad_instance_uuid};
use crate::KicadError;
use kinection_model::codes;
use kinection_model::geom::{Point2D, Rect2D};
use kinection_model::{BoardState, Diagnostic};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeSet, HashMap};
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;
use uuid::Uuid;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DrcReport {
    pub passed: bool,
    pub violation_count: usize,
    pub unconnected_count: usize,
    pub diagnostics: Vec<Diagnostic>,
}

#[derive(Debug, Deserialize)]
struct KicadDrcJson {
    #[serde(default)]
    violations: Vec<KicadDrcViolation>,
    #[serde(default)]
    unconnected_items: Vec<KicadDrcViolation>,
}

#[derive(Debug, Deserialize)]
struct KicadDrcViolation {
    #[serde(default, rename = "type")]
    violation_type: String,
    #[serde(default)]
    severity: String,
    #[serde(default)]
    description: String,
    #[serde(default)]
    items: Vec<KicadDrcItem>,
}

#[derive(Debug, Deserialize)]
struct KicadDrcItem {
    #[serde(default)]
    description: String,
    #[serde(default)]
    pos: Option<KicadDrcPos>,
    #[serde(default)]
    uuid: Option<String>,
}

#[derive(Debug, Clone, Copy, Deserialize)]
struct KicadDrcPos {
    x: f64,
    y: f64,
}

#[derive(Debug, Default, Clone)]
struct UuidProvenance {
    instance: Option<String>,
    net: Option<String>,
    layer: Option<String>,
    is_zone: bool,
}

/// Build a sanitized `kicad-cli` command that strips AppImage environment overrides
/// (`APPDIR`, `APPIMAGE`, `/tmp/.mount_*` in `LD_LIBRARY_PATH`) so KiCad's wxStandardPaths
/// always locates system `_pcbnew.kiface` cleanly even when invoked from an AppImage host.
fn kicad_cli_command() -> Command {
    let mut cmd = Command::new("kicad-cli");
    cmd.env_remove("APPDIR")
        .env_remove("APPIMAGE")
        .env_remove("ARGV0")
        .env_remove("OWD");
    if let Ok(ld_path) = std::env::var("LD_LIBRARY_PATH") {
        let filtered: Vec<&str> = ld_path
            .split(':')
            .filter(|p| !p.is_empty() && !p.starts_with("/tmp/.mount_"))
            .collect();
        if filtered.is_empty() {
            cmd.env_remove("LD_LIBRARY_PATH");
        } else {
            cmd.env("LD_LIBRARY_PATH", filtered.join(":"));
        }
    }
    cmd
}

fn cleanup_kicad_lock_files(pcb_path: &Path) {
    let parent = pcb_path.parent().unwrap_or_else(|| Path::new("."));
    let Some(stem) = pcb_path.file_stem().and_then(|s| s.to_str()) else {
        return;
    };
    for ext in ["kicad_pro", "kicad_pcb"] {
        let lck = parent.join(format!("~{stem}.{ext}.lck"));
        if lck.exists() {
            let _ = fs::remove_file(lck);
        }
    }
}

/// Refill copper zones in `pcb_path` in place using `kicad-cli pcb drc --refill-zones --save-board`.
/// Returns `Ok(false)` when `kicad-cli` is not installed on `PATH`.
pub fn refill_kicad_zones(board: &BoardState, pcb_path: &Path) -> Result<bool, KicadError> {
    if !pcb_path.is_file() {
        return Err(KicadError::KicadCli(format!(
            "PCB file '{}' does not exist",
            pcb_path.display()
        )));
    }
    let tmp_report_path =
        std::env::temp_dir().join(format!("kinection-refill-{}.json", Uuid::new_v4()));
    let pro_path = pcb_path.with_extension("kicad_pro");
    let dru_path = pcb_path.with_extension("kicad_dru");
    let mut created_temp_pro = false;
    let mut created_temp_dru = false;
    if !pro_path.exists() {
        if let Ok((pro_json, dru_text)) = export_kicad_pro_and_dru(board) {
            if fs::write(&pro_path, pro_json).is_ok() {
                created_temp_pro = true;
            }
            let has_custom_dru = !board.rules.diffpairs.is_empty()
                || !board.rules.max_lengths.is_empty()
                || !board.rules.skew_groups.is_empty();
            if has_custom_dru && !dru_path.exists() && fs::write(&dru_path, dru_text).is_ok() {
                created_temp_dru = true;
            }
        }
    }

    let output = kicad_cli_command()
        .args([
            "pcb",
            "drc",
            "--format",
            "json",
            "--units",
            "mm",
            "--refill-zones",
            "--save-board",
            "-o",
        ])
        .arg(&tmp_report_path)
        .arg(pcb_path)
        .output();

    if created_temp_pro {
        let _ = fs::remove_file(&pro_path);
    }
    if created_temp_dru {
        let _ = fs::remove_file(&dru_path);
    }
    let _ = fs::remove_file(&tmp_report_path);
    cleanup_kicad_lock_files(pcb_path);

    match output {
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(false),
        Err(e) => Err(KicadError::KicadCli(format!(
            "failed to invoke 'kicad-cli pcb drc --refill-zones': {e}"
        ))),
        Ok(out) => {
            if out.status.success() {
                Ok(true)
            } else {
                let stderr = String::from_utf8_lossy(&out.stderr);
                let stdout = String::from_utf8_lossy(&out.stdout);
                Err(KicadError::KicadCli(format!(
                    "'kicad-cli pcb drc --refill-zones --save-board' exited with {}: {} {}",
                    out.status,
                    stdout.trim(),
                    stderr.trim()
                )))
            }
        }
    }
}

/// Run `kicad-cli pcb drc` on `pcb_path` and map all violations and unconnected items
/// back to Board Frame `(u, v)` coordinates, component paths, nets, and layers.
pub fn run_kicad_drc(
    board: &BoardState,
    pcb_path: &Path,
    refill_zones: bool,
) -> Result<DrcReport, KicadError> {
    if !pcb_path.is_file() {
        return Err(KicadError::KicadCli(format!(
            "PCB file '{}' does not exist",
            pcb_path.display()
        )));
    }

    let tmp_report_path =
        std::env::temp_dir().join(format!("kinection-drc-{}.json", Uuid::new_v4()));

    // If `<stem>.kicad_pro` is not present alongside `pcb_path`, temporarily materialize
    // `.kicad_pro` (and `.kicad_dru` if custom constraints exist) from `board.rules` so
    // `kicad-cli pcb drc` enforces `board.rules` clearance, width, edge, and netclass limits.
    let pro_path = pcb_path.with_extension("kicad_pro");
    let dru_path = pcb_path.with_extension("kicad_dru");
    let mut created_temp_pro = false;
    let mut created_temp_dru = false;
    if !pro_path.exists() {
        if let Ok((pro_json, dru_text)) = export_kicad_pro_and_dru(board) {
            if fs::write(&pro_path, pro_json).is_ok() {
                created_temp_pro = true;
            }
            let has_custom_dru = !board.rules.diffpairs.is_empty()
                || !board.rules.max_lengths.is_empty()
                || !board.rules.skew_groups.is_empty();
            if has_custom_dru && !dru_path.exists() && fs::write(&dru_path, dru_text).is_ok() {
                created_temp_dru = true;
            }
        }
    }

    let mut cmd = kicad_cli_command();
    cmd.args([
        "pcb",
        "drc",
        "--format",
        "json",
        "--units",
        "mm",
        "--severity-error",
    ]);
    if refill_zones {
        cmd.args(["--refill-zones", "--save-board"]);
    }
    cmd.arg("-o").arg(&tmp_report_path).arg(pcb_path);

    let output = cmd.output();
    if created_temp_pro {
        let _ = fs::remove_file(&pro_path);
    }
    if created_temp_dru {
        let _ = fs::remove_file(&dru_path);
    }
    if refill_zones {
        cleanup_kicad_lock_files(pcb_path);
    }
    let output = output
        .map_err(|e| KicadError::KicadCli(format!("failed to invoke 'kicad-cli pcb drc': {e}")))?;

    if !tmp_report_path.is_file() {
        let stderr = String::from_utf8_lossy(&output.stderr);
        let stdout = String::from_utf8_lossy(&output.stdout);
        return Err(KicadError::KicadCli(format!(
            "'kicad-cli pcb drc' exited with {} without producing JSON report: {} {}",
            output.status,
            stdout.trim(),
            stderr.trim()
        )));
    }

    let raw_json = fs::read_to_string(&tmp_report_path)
        .map_err(|e| KicadError::io(tmp_report_path.display().to_string(), e));
    let _ = fs::remove_file(&tmp_report_path);
    let raw_json = raw_json?;

    let parsed: KicadDrcJson = serde_json::from_str(&raw_json)?;
    let uuid_lookup = build_uuid_lookup(board);

    let violation_count = parsed.violations.len();
    let unconnected_count = parsed.unconnected_items.len();

    let mut diagnostics = Vec::with_capacity(violation_count + unconnected_count);
    for v in &parsed.violations {
        diagnostics.push(convert_drc_violation(board, v, &uuid_lookup, false));
    }
    for u in &parsed.unconnected_items {
        diagnostics.push(convert_drc_violation(board, u, &uuid_lookup, true));
    }

    Ok(DrcReport {
        passed: violation_count == 0 && unconnected_count == 0,
        violation_count,
        unconnected_count,
        diagnostics,
    })
}

fn build_uuid_lookup(board: &BoardState) -> HashMap<String, UuidProvenance> {
    let mut map = HashMap::new();

    for comp in &board.components {
        let prov = UuidProvenance {
            instance: Some(comp.path.clone()),
            net: None,
            layer: comp
                .placement
                .map(|p| p.side.primary_copper_layer().to_string()),
            is_zone: false,
        };
        map.insert(comp.uuid.clone(), prov.clone());
        map.insert(kicad_uuid_for("comp", &comp.uuid), prov);

        if let Some(fp) = board.footprints.get(&comp.footprint_id) {
            for (pad_idx, pad) in fp.pads.iter().enumerate() {
                let p_uuid = pad_instance_uuid(&comp.uuid, &pad.number, pad_idx);
                let pad_net = comp.net_for_pad(&pad.number).map(str::to_string);
                map.insert(
                    p_uuid,
                    UuidProvenance {
                        instance: Some(comp.path.clone()),
                        net: pad_net,
                        layer: None,
                        is_zone: false,
                    },
                );
            }
        }
    }

    for seg in &board.tracks {
        let prov = UuidProvenance {
            instance: None,
            net: Some(seg.net.clone()),
            layer: Some(seg.layer.clone()),
            is_zone: false,
        };
        map.insert(seg.id.clone(), prov.clone());
        map.insert(kicad_uuid_for("track", &seg.id), prov);
    }

    for via in &board.vias {
        let prov = UuidProvenance {
            instance: None,
            net: Some(via.net.clone()),
            layer: None,
            is_zone: false,
        };
        map.insert(via.id.clone(), prov.clone());
        map.insert(kicad_uuid_for("via", &via.id), prov);
    }

    for zone in &board.zones {
        let prov = UuidProvenance {
            instance: None,
            net: Some(zone.net.clone()),
            layer: Some(zone.layer.clone()),
            is_zone: true,
        };
        map.insert(zone.id.clone(), prov.clone());
        map.insert(kicad_uuid_for("zone", &zone.id), prov);
    }

    map
}

fn is_zone_drc_item(item: &KicadDrcItem, uuid_lookup: &HashMap<String, UuidProvenance>) -> bool {
    if let Some(uid) = &item.uuid {
        if let Some(prov) = uuid_lookup.get(uid) {
            if prov.is_zone {
                return true;
            }
        }
    }
    let desc = item.description.trim_start();
    let lower = desc.to_ascii_lowercase();
    lower.starts_with("zone ")
        || lower.starts_with("zone[")
        || lower.starts_with("filled zone")
        || lower.starts_with("rule area")
}

fn convert_drc_violation(
    board: &BoardState,
    v: &KicadDrcViolation,
    uuid_lookup: &HashMap<String, UuidProvenance>,
    is_unconnected: bool,
) -> Diagnostic {
    let mut uv_points: Vec<Point2D> = Vec::new();
    let mut non_zone_uv_points: Vec<Point2D> = Vec::new();
    let mut instances_set: BTreeSet<String> = BTreeSet::new();
    let mut nets_set: BTreeSet<String> = BTreeSet::new();
    let mut detected_layer: Option<String> = None;
    let mut item_details: Vec<serde_json::Value> = Vec::with_capacity(v.items.len());

    for item in &v.items {
        let uv = item.pos.map(|p| board.frame.from_kicad(p.x, p.y));
        if let Some(pt) = uv {
            uv_points.push(pt);
            if !is_zone_drc_item(item, uuid_lookup) {
                non_zone_uv_points.push(pt);
            }
        }

        if let Some(uid) = &item.uuid {
            if let Some(prov) = uuid_lookup.get(uid) {
                if let Some(inst) = &prov.instance {
                    instances_set.insert(inst.clone());
                }
                if let Some(net) = &prov.net {
                    if !net.is_empty() {
                        nets_set.insert(net.clone());
                    }
                }
                if detected_layer.is_none() {
                    detected_layer = prov.layer.clone();
                }
            }
        }

        parse_kicad_item_description(
            board,
            &item.description,
            &mut instances_set,
            &mut nets_set,
            &mut detected_layer,
        );

        item_details.push(serde_json::json!({
            "description": item.description,
            "uuid": item.uuid,
            "pos_uv": uv,
        }));
    }

    let drc_type = if v.violation_type.is_empty() {
        if is_unconnected {
            "unconnected_items"
        } else {
            "drc_error"
        }
    } else {
        v.violation_type.as_str()
    };

    let item_summary: Vec<&str> = v
        .items
        .iter()
        .map(|i| i.description.as_str())
        .filter(|s| !s.is_empty())
        .collect();
    let message = if item_summary.is_empty() {
        format!("[{drc_type}] {}", v.description)
    } else {
        format!(
            "[{drc_type}] {}: {}",
            v.description,
            item_summary.join(" <-> ")
        )
    };

    let mut diag = Diagnostic::error(codes::KICAD_DRC_VIOLATION, message);
    // Exclude zone corner positions from the midpoint when another concrete item (pad, track, via)
    // is present, since KiCad reports a zone's anchor corner rather than the violation site (#40).
    let loc_points = if !non_zone_uv_points.is_empty() {
        &non_zone_uv_points
    } else {
        &uv_points
    };
    if !loc_points.is_empty() {
        let mut max_pair_dist = 0.0_f64;
        for i in 0..loc_points.len() {
            for j in (i + 1)..loc_points.len() {
                max_pair_dist = max_pair_dist.max(loc_points[i].dist(loc_points[j]));
            }
        }
        // For far-apart multi-item violations (such as `unconnected_items` or items > 5 mm apart),
        // report the exact item positions in `locations` instead of a single midpoint in empty space (#40).
        if loc_points.len() >= 2 && (is_unconnected || max_pair_dist > 5.0) {
            diag = diag.with_locations(loc_points.iter().copied());
        } else {
            let sum_u: f64 = loc_points.iter().map(|p| p.u).sum();
            let sum_v: f64 = loc_points.iter().map(|p| p.v).sum();
            let n = loc_points.len() as f64;
            diag = diag.with_location(Point2D::new(sum_u / n, sum_v / n));
        }
        if loc_points.len() >= 2 {
            if let Some(rect) = Rect2D::from_points(loc_points) {
                if rect.width() > 1e-4 || rect.height() > 1e-4 {
                    diag = diag.with_region(rect);
                }
            }
        }
    }
    if let Some(layer) = detected_layer {
        diag = diag.with_layer(layer);
    }
    if !instances_set.is_empty() {
        diag = diag.with_instances(instances_set);
    }
    if !nets_set.is_empty() {
        diag = diag.with_nets(nets_set);
    }
    diag.with_details(serde_json::json!({
        "drc_type": drc_type,
        "severity": if v.severity.is_empty() { "error" } else { &v.severity },
        "is_unconnected": is_unconnected,
        "items": item_details,
    }))
}

fn parse_kicad_item_description(
    board: &BoardState,
    desc: &str,
    instances: &mut BTreeSet<String>,
    nets: &mut BTreeSet<String>,
    layer: &mut Option<String>,
) {
    // Extract `[<net_name>]`
    if let Some(open) = desc.find('[') {
        if let Some(rel_close) = desc[open + 1..].find(']') {
            let net_candidate = desc[open + 1..open + 1 + rel_close].trim();
            if !net_candidate.is_empty() && net_candidate != "<no net>" {
                nets.insert(net_candidate.to_string());
            }
        }
    }

    // Extract `" of <RefDes>"` (e.g. `"SMD pad 1 [SIG] of R1"`)
    if let Some(of_pos) = desc.rfind(" of ") {
        let ref_token = desc[of_pos + 4..]
            .split(|c: char| c.is_whitespace() || c == ',' || c == ')')
            .next()
            .unwrap_or("")
            .trim();
        if !ref_token.is_empty() {
            if let Some(comp) = board.find_component(ref_token) {
                instances.insert(comp.path.clone());
            } else {
                instances.insert(ref_token.to_string());
            }
        }
    } else if let Some(rest) = desc.strip_prefix("Footprint ") {
        let ref_token = rest
            .split(|c: char| c.is_whitespace() || c == ',')
            .next()
            .unwrap_or("")
            .trim();
        if !ref_token.is_empty() {
            if let Some(comp) = board.find_component(ref_token) {
                instances.insert(comp.path.clone());
            } else {
                instances.insert(ref_token.to_string());
            }
        }
    }

    // Extract `" on <Layer>"` (e.g. `"Track [SIG] on F.Cu, length 5.0000 mm"`)
    if layer.is_none() {
        if let Some(on_pos) = desc.find(" on ") {
            let layer_token = desc[on_pos + 4..]
                .split(|c: char| c.is_whitespace() || c == ',')
                .next()
                .unwrap_or("")
                .trim();
            if layer_token.contains('.') {
                *layer = Some(layer_token.to_string());
            }
        }
    }
}

/// Export Gerber layers, Excellon drill files, and CSV component placement (CPL/POS) files
/// for `pcb_path` into `out_dir` via `kicad-cli`, returning all generated file paths.
pub fn export_gerbers_and_fab(pcb_path: &Path, out_dir: &Path) -> Result<Vec<PathBuf>, KicadError> {
    if !pcb_path.is_file() {
        return Err(KicadError::KicadCli(format!(
            "PCB file '{}' does not exist",
            pcb_path.display()
        )));
    }
    fs::create_dir_all(out_dir).map_err(|e| KicadError::io(out_dir.display().to_string(), e))?;

    let mut out_dir_arg = out_dir.as_os_str().to_os_string();
    out_dir_arg.push(std::path::MAIN_SEPARATOR_STR);

    // 1. Gerbers
    run_checked_cli(
        kicad_cli_command()
            .args(["pcb", "export", "gerbers", "-o"])
            .arg(&out_dir_arg)
            .arg(pcb_path),
        "kicad-cli pcb export gerbers",
    )?;

    // 2. Excellon drill
    run_checked_cli(
        kicad_cli_command()
            .args(["pcb", "export", "drill", "--excellon-units", "mm", "-o"])
            .arg(&out_dir_arg)
            .arg(pcb_path),
        "kicad-cli pcb export drill",
    )?;

    // 3. Component position CSV
    let stem = pcb_path
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("board");
    let pos_path = out_dir.join(format!("{stem}-pos.csv"));
    run_checked_cli(
        kicad_cli_command()
            .args([
                "pcb",
                "export",
                "pos",
                "--format",
                "csv",
                "--units",
                "mm",
                "--exclude-dnp",
                "-o",
            ])
            .arg(&pos_path)
            .arg(pcb_path),
        "kicad-cli pcb export pos",
    )?;

    let mut files: Vec<PathBuf> = Vec::new();
    for entry in
        fs::read_dir(out_dir).map_err(|e| KicadError::io(out_dir.display().to_string(), e))?
    {
        let entry = entry.map_err(|e| KicadError::io(out_dir.display().to_string(), e))?;
        let p = entry.path();
        if p.is_file() {
            files.push(p);
        }
    }
    files.sort();
    Ok(files)
}

fn run_checked_cli(cmd: &mut Command, label: &str) -> Result<(), KicadError> {
    let output = cmd
        .output()
        .map_err(|e| KicadError::KicadCli(format!("failed to invoke '{label}': {e}")))?;
    if !output.status.success() {
        let stderr = String::from_utf8_lossy(&output.stderr);
        let stdout = String::from_utf8_lossy(&output.stdout);
        return Err(KicadError::KicadCli(format!(
            "'{label}' failed with {}: {} {}",
            output.status,
            stdout.trim(),
            stderr.trim()
        )));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use kinection_model::{BoardState, CopperZone, DesignRules, LayerStackup};

    #[test]
    fn test_convert_drc_violation_excludes_zone_corner_from_midpoint() {
        let mut board = BoardState::new(
            "drc-zone-loc-test",
            LayerStackup::default(),
            DesignRules::default(),
        );
        let zone = CopperZone {
            id: "zone-gnd-1".to_string(),
            name: "GND_F".to_string(),
            net: "GND".to_string(),
            layer: "F.Cu".to_string(),
            priority: 0,
            clearance_mm: 0.25,
            min_thickness_mm: 0.2,
            thermal_gap_mm: 0.3,
            thermal_bridge_width_mm: 0.3,
            polygon: vec![
                Point2D::new(0.0, 0.0),
                Point2D::new(100.0, 0.0),
                Point2D::new(100.0, 80.0),
                Point2D::new(0.0, 80.0),
            ],
        };
        board.zones.push(zone);
        let lookup = build_uuid_lookup(&board);

        let pad_uv = Point2D::new(75.85, 49.62);
        let zone_corner_uv = Point2D::new(0.35, 11.04);
        let (pad_x, pad_y) = board.frame.to_kicad(pad_uv);
        let (zone_x, zone_y) = board.frame.to_kicad(zone_corner_uv);

        let violation = KicadDrcViolation {
            violation_type: "starved_thermal".to_string(),
            severity: "error".to_string(),
            description: "Thermal relief connection to zone incomplete".to_string(),
            items: vec![
                KicadDrcItem {
                    description: "SMD pad A1 [GND] of J1".to_string(),
                    pos: Some(KicadDrcPos { x: pad_x, y: pad_y }),
                    uuid: Some("pad-uuid-a1".to_string()),
                },
                KicadDrcItem {
                    description: "Zone [GND] on F.Cu".to_string(),
                    pos: Some(KicadDrcPos {
                        x: zone_x,
                        y: zone_y,
                    }),
                    uuid: Some(kicad_uuid_for("zone", "zone-gnd-1")),
                },
            ],
        };

        let diag = convert_drc_violation(&board, &violation, &lookup, false);
        let loc = diag.location.expect("location should be populated");
        assert!(
            (loc.u - pad_uv.u).abs() < 1e-4 && (loc.v - pad_uv.v).abs() < 1e-4,
            "expected pad location {:?}, got {:?}",
            pad_uv,
            loc
        );
        assert!(
            diag.region.is_none(),
            "single concrete pad item should not emit a zone-corner bounding region"
        );
    }

    #[test]
    fn test_convert_drc_violation_uses_locations_for_far_unconnected_items() {
        let board = BoardState::new(
            "drc-unconnected-locs-test",
            LayerStackup::default(),
            DesignRules::default(),
        );
        let lookup = build_uuid_lookup(&board);
        let p1 = Point2D::new(10.0, 20.0);
        let p2 = Point2D::new(50.0, 60.0);
        let (x1, y1) = board.frame.to_kicad(p1);
        let (x2, y2) = board.frame.to_kicad(p2);

        let violation = KicadDrcViolation {
            violation_type: "unconnected_items".to_string(),
            severity: "error".to_string(),
            description: "Missing connection between items".to_string(),
            items: vec![
                KicadDrcItem {
                    description: "SMD pad 1 [SIG] of R1".to_string(),
                    pos: Some(KicadDrcPos { x: x1, y: y1 }),
                    uuid: None,
                },
                KicadDrcItem {
                    description: "SMD pad 2 [SIG] of R2".to_string(),
                    pos: Some(KicadDrcPos { x: x2, y: y2 }),
                    uuid: None,
                },
            ],
        };

        let diag = convert_drc_violation(&board, &violation, &lookup, true);
        assert!(
            diag.location.is_none(),
            "far unconnected items should omit empty-space midpoint"
        );
        assert_eq!(diag.locations.len(), 2);
        assert!((diag.locations[0].u - 10.0).abs() < 1e-4);
        assert!((diag.locations[1].u - 50.0).abs() < 1e-4);
    }
}
