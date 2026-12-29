use crate::board::{BoardState, ModelError, NetRole};
use crate::geom::round4;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BoardMetrics {
    pub total_components: usize,
    pub placed_components: usize,
    pub signal_power_nets: usize,
    pub fully_routed_nets: usize,
    pub unrouted_nets: Vec<String>,
    pub total_track_length_mm: f64,
    pub total_vias: usize,
    pub zone_count: usize,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ComponentDelta {
    pub path: String,
    pub before: Option<(f64, f64, f64)>,
    pub after: Option<(f64, f64, f64)>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SnapshotComparison {
    pub base_name: String,
    pub target_name: String,
    pub base_metrics: BoardMetrics,
    pub target_metrics: BoardMetrics,
    pub moved_components: Vec<ComponentDelta>,
    pub newly_routed_nets: Vec<String>,
    pub newly_unrouted_nets: Vec<String>,
    pub track_length_delta_mm: f64,
    pub via_count_delta: isize,
}

pub fn summarize_metrics(state: &BoardState) -> BoardMetrics {
    let total_components = state.components.len();
    let placed_components = state
        .components
        .iter()
        .filter(|c| c.placement.is_some())
        .count();

    let mut signal_power_nets = 0usize;
    let mut fully_routed_nets = 0usize;
    let mut unrouted_nets = Vec::new();
    for net in &state.nets {
        if net.role == NetRole::Pour {
            continue;
        }
        let conn = state.net_connectivity(&net.name);
        if net.pads.len() < 2 && conn.total_pads < 2 {
            continue;
        }
        if net.pads.len() < 2
            && conn.is_fully_routed()
            && conn.track_length_mm == 0.0
            && conn.via_count == 0
        {
            continue;
        }
        signal_power_nets += 1;
        if conn.is_fully_routed() {
            fully_routed_nets += 1;
        } else {
            unrouted_nets.push(net.name.clone());
        }
    }

    let total_track_length_mm = round4(
        state
            .tracks
            .iter()
            .map(super::board::TrackSegment::length_mm)
            .sum(),
    );
    BoardMetrics {
        total_components,
        placed_components,
        signal_power_nets,
        fully_routed_nets,
        unrouted_nets,
        total_track_length_mm,
        total_vias: state.vias.len(),
        zone_count: state.zones.len(),
    }
}

pub fn snapshot_dir(board_path: &Path) -> PathBuf {
    let parent = board_path
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or_else(|| Path::new("."));
    parent.join(".kinection").join("snapshots")
}

pub fn snapshot_file_path(board_path: &Path, name: &str) -> Result<PathBuf, ModelError> {
    if name.is_empty()
        || !name
            .chars()
            .all(|c| c.is_ascii_alphanumeric() || c == '-' || c == '_')
    {
        return Err(ModelError::InvalidArgument(format!(
            "Invalid snapshot name '{name}': use ASCII letters, digits, '-' or '_'"
        )));
    }
    Ok(snapshot_dir(board_path).join(format!("{name}.json")))
}

pub fn save_snapshot(
    board_path: &Path,
    name: &str,
    state: &mut BoardState,
) -> Result<PathBuf, ModelError> {
    let dst = snapshot_file_path(board_path, name)?;
    state.save_to_path(&dst)?;
    Ok(dst)
}

pub fn load_snapshot(board_path: &Path, name: &str) -> Result<BoardState, ModelError> {
    let src = snapshot_file_path(board_path, name)?;
    BoardState::load_from_path(&src)
}

pub fn list_snapshots(board_path: &Path) -> Result<Vec<String>, ModelError> {
    let dir = snapshot_dir(board_path);
    if !dir.exists() {
        return Ok(Vec::new());
    }
    let mut names = Vec::new();
    let entries = fs::read_dir(&dir).map_err(|e| ModelError::Io(dir.display().to_string(), e))?;
    for entry in entries {
        let entry = entry.map_err(|e| ModelError::Io(dir.display().to_string(), e))?;
        let path = entry.path();
        if path.extension().and_then(|s| s.to_str()) == Some("json") {
            if let Some(stem) = path.file_stem().and_then(|s| s.to_str()) {
                names.push(stem.to_string());
            }
        }
    }
    names.sort();
    Ok(names)
}

pub fn compare_states(
    base_name: &str,
    base: &BoardState,
    target_name: &str,
    target: &BoardState,
) -> SnapshotComparison {
    let base_metrics = summarize_metrics(base);
    let target_metrics = summarize_metrics(target);

    let base_pos: BTreeMap<&str, Option<(f64, f64, f64)>> = base
        .components
        .iter()
        .map(|c| {
            (
                c.path.as_str(),
                c.placement.map(|p| (p.u, p.v, p.rot_deg)),
            )
        })
        .collect();

    let mut moved_components = Vec::new();
    for comp in &target.components {
        let after = comp.placement.map(|p| (p.u, p.v, p.rot_deg));
        let before = base_pos.get(comp.path.as_str()).copied().flatten();
        let changed = match (before, after) {
            (None, None) => false,
            (Some(a), Some(b)) => {
                (a.0 - b.0).abs() > 1e-4 || (a.1 - b.1).abs() > 1e-4 || (a.2 - b.2).abs() > 1e-4
            }
            _ => true,
        };
        if changed {
            moved_components.push(ComponentDelta {
                path: comp.path.clone(),
                before,
                after,
            });
        }
    }

    let newly_routed_nets: Vec<String> = base_metrics
        .unrouted_nets
        .iter()
        .filter(|n| !target_metrics.unrouted_nets.contains(n))
        .cloned()
        .collect();
    let newly_unrouted_nets: Vec<String> = target_metrics
        .unrouted_nets
        .iter()
        .filter(|n| !base_metrics.unrouted_nets.contains(n))
        .cloned()
        .collect();

    let track_length_delta_mm = round4(
        target_metrics.total_track_length_mm - base_metrics.total_track_length_mm,
    );
    let via_count_delta = target_metrics.total_vias as isize - base_metrics.total_vias as isize;

    SnapshotComparison {
        base_name: base_name.to_string(),
        target_name: target_name.to_string(),
        base_metrics,
        target_metrics,
        moved_components,
        newly_routed_nets,
        newly_unrouted_nets,
        track_length_delta_mm,
        via_count_delta,
    }
}
