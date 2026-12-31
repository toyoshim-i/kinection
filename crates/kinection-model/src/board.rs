use crate::geom::{
    is_octilinear, normalize_angle_deg, oriented_rect_polygon, point_in_polygon,
    point_to_segment_distance, polygon_signed_area, polygon_to_polygon_distance, round4,
    segment_to_segment_distance, BoardFrame, Contour, Point2D, Rect2D,
};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::path::Path;
use thiserror::Error;
use uuid::Uuid;

pub const KINECTION_SCHEMA_VERSION: u32 = 1;

/// Fixed UUID v5 namespace for deterministic Kinection identifiers.
pub const KINECTION_UUID_NAMESPACE: Uuid = Uuid::from_bytes([
    0x6b, 0x69, 0x6e, 0x65, 0x63, 0x74, 0x69, 0x6f, 0x6e, 0x2d, 0x70, 0x63, 0x62, 0x2d, 0x76, 0x31,
]);

pub fn deterministic_uuid(parts: &[&str]) -> String {
    let joined = parts.join("/");
    Uuid::new_v5(&KINECTION_UUID_NAMESPACE, joined.as_bytes()).to_string()
}

#[derive(Debug, Error)]
pub enum ModelError {
    #[error("I/O error on '{0}': {1}")]
    Io(String, std::io::Error),
    #[error("JSON serialization error: {0}")]
    Json(#[from] serde_json::Error),
    #[error("Unsupported board schema version {0} (expected {KINECTION_SCHEMA_VERSION})")]
    UnsupportedVersion(u32),
    #[error("{0}")]
    InvalidArgument(String),
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LayerStackup {
    pub copper_layers: Vec<String>,
    pub thickness_mm: f64,
}

impl Default for LayerStackup {
    fn default() -> Self {
        Self::two_layer(1.6)
    }
}

impl LayerStackup {
    pub fn two_layer(thickness_mm: f64) -> Self {
        Self {
            copper_layers: vec!["F.Cu".into(), "B.Cu".into()],
            thickness_mm,
        }
    }

    pub fn four_layer(thickness_mm: f64) -> Self {
        Self {
            copper_layers: vec![
                "F.Cu".into(),
                "In1.Cu".into(),
                "In2.Cu".into(),
                "B.Cu".into(),
            ],
            thickness_mm,
        }
    }

    pub fn from_layer_count(count: usize, thickness_mm: f64) -> Result<Self, ModelError> {
        match count {
            2 => Ok(Self::two_layer(thickness_mm)),
            4 => Ok(Self::four_layer(thickness_mm)),
            other => Err(ModelError::InvalidArgument(format!(
                "Unsupported copper layer count {other}: supported values are 2 and 4"
            ))),
        }
    }

    pub fn layer_index(&self, name: &str) -> Option<usize> {
        self.copper_layers.iter().position(|l| l == name)
    }

    pub fn is_copper_layer(&self, name: &str) -> bool {
        name == "*.Cu" || self.copper_layers.iter().any(|l| l == name)
    }

    pub fn expand_pad_layers(&self, pad_layers: &[String]) -> Vec<String> {
        let mut out = Vec::new();
        for l in pad_layers {
            if l == "*.Cu" {
                for cl in &self.copper_layers {
                    if !out.contains(cl) {
                        out.push(cl.clone());
                    }
                }
            } else if self.copper_layers.contains(l) && !out.contains(l) {
                out.push(l.clone());
            }
        }
        out
    }
}

#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct BoardOutline {
    pub outer: Contour,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub cutouts: Vec<Contour>,
}

impl BoardOutline {
    pub fn bbox(&self) -> Option<Rect2D> {
        self.outer.bbox()
    }

    pub fn contains_point(&self, pt: Point2D) -> bool {
        if self.outer.is_empty() {
            return true;
        }
        let outer_poly = self.outer.discretize(0.05);
        if !point_in_polygon(pt, &outer_poly) {
            return false;
        }
        for cut in &self.cutouts {
            let cut_poly = cut.discretize(0.05);
            if cut_poly.len() >= 3 && point_in_polygon(pt, &cut_poly) {
                return false;
            }
        }
        true
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct KeepoutZone {
    pub name: String,
    pub layers: Vec<String>,
    pub polygon: Vec<Point2D>,
    pub forbid_footprints: bool,
    pub forbid_tracks: bool,
    pub forbid_vias: bool,
    pub forbid_copperpour: bool,
    /// When true, enforce only inside Kinection (router/fanout/pour/placement) and omit from KiCad export.
    #[serde(default)]
    pub router_only: bool,
    /// Optional net names or patterns (`MCU.*`, `BUS[*]`) exempt from track/via/copperpour restrictions.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub allow_nets: Vec<String>,
}

impl KeepoutZone {
    pub fn applies_to_layer(&self, layer: &str) -> bool {
        self.layers.is_empty()
            || self
                .layers
                .iter()
                .any(|l| l == layer || l == "*.Cu" || (layer == "*.Cu" && l.ends_with(".Cu")))
    }

    /// True if `net_name` matches any pattern in `allow_nets`.
    pub fn allows_net(&self, net_name: &str) -> bool {
        self.allow_nets
            .iter()
            .any(|pat| net_matches_pattern(net_name, pat))
    }

    /// True when this keepout must be omitted from KiCad `.kicad_pcb` export because it is
    /// router-only or net-scoped (KiCad native keepouts cannot express net allowlists).
    pub fn omits_kicad_export(&self) -> bool {
        self.router_only || !self.allow_nets.is_empty()
    }
}

/// Match a single net name against a Kinection selector pattern (`*`, `BUS[*]`, `BUS[lo..hi]`,
/// `PREFIX*`, or exact match).
pub fn net_matches_pattern(net_name: &str, pattern: &str) -> bool {
    let pat = pattern.trim();
    if pat.is_empty() {
        return false;
    }
    if pat == "*" {
        return true;
    }
    if let Some((base, inside)) = parse_bracket_pattern(pat) {
        if let Some((nb, idx_s)) = parse_bracket_pattern(net_name) {
            if nb == base {
                if inside == "*" {
                    return idx_s.parse::<i64>().is_ok();
                }
                if let (Some((lo, hi)), Ok(idx)) = (parse_index_range(inside), idx_s.parse::<i64>())
                {
                    let (min_i, max_i) = if lo <= hi { (lo, hi) } else { (hi, lo) };
                    return idx >= min_i && idx <= max_i;
                }
            }
        }
        return false;
    }
    if let Some(prefix) = pat.strip_suffix('*') {
        return net_name.starts_with(prefix);
    }
    net_name == pat
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NetclassRule {
    pub clearance_mm: f64,
    pub track_width_mm: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_width_mm: Option<f64>,
    pub via_diameter_mm: f64,
    pub via_drill_mm: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub diff_pair_width_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub diff_pair_gap_mm: Option<f64>,
}

impl Default for NetclassRule {
    fn default() -> Self {
        Self {
            clearance_mm: 0.15,
            track_width_mm: 0.20,
            min_width_mm: None,
            via_diameter_mm: 0.60,
            via_drill_mm: 0.30,
            diff_pair_width_mm: Some(0.20),
            diff_pair_gap_mm: Some(0.20),
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DiffPairConstraint {
    pub name: String,
    pub pos_net: String,
    pub neg_net: String,
    pub width_mm: f64,
    pub gap_mm: f64,
    pub max_skew_mm: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_width_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_width_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_gap_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_gap_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pad_escape_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_uncoupled_mm: Option<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MaxLengthConstraint {
    pub name: String,
    pub nets: Vec<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_length_mm: Option<f64>,
    pub max_length_mm: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SkewGroupConstraint {
    pub name: String,
    pub nets: Vec<String>,
    pub max_skew_mm: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DesignRules {
    pub preset: Option<String>,
    pub min_clearance_mm: f64,
    pub min_track_width_mm: f64,
    pub min_via_diameter_mm: f64,
    pub min_via_drill_mm: f64,
    pub min_hole_to_hole_mm: f64,
    pub edge_clearance_mm: f64,
    pub courtyard_clearance_mm: f64,
    pub default_decouple_max_mm: f64,
    pub default_netclass: NetclassRule,
    #[serde(default)]
    pub netclasses: BTreeMap<String, NetclassRule>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub diffpairs: Vec<DiffPairConstraint>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub max_lengths: Vec<MaxLengthConstraint>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub skew_groups: Vec<SkewGroupConstraint>,
}

impl Default for DesignRules {
    fn default() -> Self {
        Self::jlcpcb_2layer()
    }
}

impl DesignRules {
    pub fn jlcpcb_2layer() -> Self {
        Self {
            preset: Some("jlcpcb-2layer".into()),
            min_clearance_mm: 0.127,
            min_track_width_mm: 0.127,
            min_via_diameter_mm: 0.45,
            min_via_drill_mm: 0.20,
            min_hole_to_hole_mm: 0.25,
            edge_clearance_mm: 0.30,
            courtyard_clearance_mm: 0.0,
            default_decouple_max_mm: 4.5,
            default_netclass: NetclassRule {
                clearance_mm: 0.15,
                track_width_mm: 0.20,
                min_width_mm: None,
                via_diameter_mm: 0.60,
                via_drill_mm: 0.30,
                diff_pair_width_mm: Some(0.20),
                diff_pair_gap_mm: Some(0.20),
            },
            netclasses: BTreeMap::new(),
            diffpairs: Vec::new(),
            max_lengths: Vec::new(),
            skew_groups: Vec::new(),
        }
    }

    pub fn jlcpcb_4layer() -> Self {
        Self {
            preset: Some("jlcpcb-4layer".into()),
            min_clearance_mm: 0.10,
            min_track_width_mm: 0.10,
            min_via_diameter_mm: 0.45,
            min_via_drill_mm: 0.20,
            min_hole_to_hole_mm: 0.25,
            edge_clearance_mm: 0.25,
            courtyard_clearance_mm: 0.0,
            default_decouple_max_mm: 4.0,
            default_netclass: NetclassRule {
                clearance_mm: 0.127,
                track_width_mm: 0.15,
                min_width_mm: None,
                via_diameter_mm: 0.45,
                via_drill_mm: 0.20,
                diff_pair_width_mm: Some(0.15),
                diff_pair_gap_mm: Some(0.15),
            },
            netclasses: BTreeMap::new(),
            diffpairs: Vec::new(),
            max_lengths: Vec::new(),
            skew_groups: Vec::new(),
        }
    }

    pub fn oshpark_2layer() -> Self {
        Self {
            preset: Some("oshpark-2layer".into()),
            min_clearance_mm: 0.1524,
            min_track_width_mm: 0.1524,
            min_via_diameter_mm: 0.6858,
            min_via_drill_mm: 0.254,
            min_hole_to_hole_mm: 0.254,
            edge_clearance_mm: 0.381,
            courtyard_clearance_mm: 0.0,
            default_decouple_max_mm: 4.5,
            default_netclass: NetclassRule {
                clearance_mm: 0.1524,
                track_width_mm: 0.1524,
                min_width_mm: None,
                via_diameter_mm: 0.6858,
                via_drill_mm: 0.254,
                diff_pair_width_mm: Some(0.1524),
                diff_pair_gap_mm: Some(0.1524),
            },
            netclasses: BTreeMap::new(),
            diffpairs: Vec::new(),
            max_lengths: Vec::new(),
            skew_groups: Vec::new(),
        }
    }

    pub fn oshpark_4layer() -> Self {
        Self {
            preset: Some("oshpark-4layer".into()),
            min_clearance_mm: 0.127,
            min_track_width_mm: 0.127,
            min_via_diameter_mm: 0.4572,
            min_via_drill_mm: 0.254,
            min_hole_to_hole_mm: 0.254,
            edge_clearance_mm: 0.381,
            courtyard_clearance_mm: 0.0,
            default_decouple_max_mm: 4.0,
            default_netclass: NetclassRule {
                clearance_mm: 0.127,
                track_width_mm: 0.127,
                min_width_mm: None,
                via_diameter_mm: 0.4572,
                via_drill_mm: 0.254,
                diff_pair_width_mm: Some(0.127),
                diff_pair_gap_mm: Some(0.127),
            },
            netclasses: BTreeMap::new(),
            diffpairs: Vec::new(),
            max_lengths: Vec::new(),
            skew_groups: Vec::new(),
        }
    }

    pub fn netclass_for(&self, netclass: Option<&str>) -> &NetclassRule {
        netclass
            .and_then(|nc| self.netclasses.get(nc))
            .unwrap_or(&self.default_netclass)
    }

    pub fn effective_width(&self, net: &NetDef) -> f64 {
        net.width_mm
            .unwrap_or_else(|| self.netclass_for(net.netclass.as_deref()).track_width_mm)
            .max(self.min_track_width_mm)
    }

    /// Minimum permitted fallback/neckdown track width for `net`, respecting any netclass
    /// `min_width_mm` override and the board manufacturing floor `min_track_width_mm`.
    pub fn effective_min_width(&self, net: &NetDef) -> f64 {
        let nc = self.netclass_for(net.netclass.as_deref());
        nc.min_width_mm
            .unwrap_or(self.min_track_width_mm)
            .max(self.min_track_width_mm)
            .min(self.effective_width(net))
    }

    pub fn effective_clearance(&self, net: &NetDef) -> f64 {
        net.clearance_mm
            .unwrap_or_else(|| self.netclass_for(net.netclass.as_deref()).clearance_mm)
            .max(self.min_clearance_mm)
    }

    pub fn effective_via(&self, net: &NetDef) -> (f64, f64) {
        let nc = self.netclass_for(net.netclass.as_deref());
        (
            nc.via_diameter_mm.max(self.min_via_diameter_mm),
            nc.via_drill_mm.max(self.min_via_drill_mm),
        )
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PadKind {
    Smd,
    ThruHole,
    NpThruHole,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PadShape {
    Circle,
    Rect,
    RoundRect,
    Oval,
    Custom,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PadDef {
    pub number: String,
    pub kind: PadKind,
    pub shape: PadShape,
    /// Local KiCad coordinates `(lx, ly)` where `+lx` is right, `+ly` is down.
    pub local_x: f64,
    pub local_y: f64,
    pub local_angle_deg: f64,
    pub size_w: f64,
    pub size_h: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub drill_mm: Option<f64>,
    pub layers: Vec<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FootprintLine {
    pub layer: String,
    pub start_x: f64,
    pub start_y: f64,
    pub end_x: f64,
    pub end_y: f64,
    pub width: f64,
}

/// Graphic primitive extracted from a `.kicad_mod` footprint (`*.Cu` copper graphics such as
/// net-tie bridges, printed antennas, or thermal shapes, or `*.Mask` non-pad solder-mask openings).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FootprintGraphic {
    pub layer: String,
    pub points: Vec<(f64, f64)>,
    #[serde(default)]
    pub stroke_width_mm: f64,
    #[serde(default)]
    pub filled: bool,
}

#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct FootprintDef {
    pub footprint_id: String,
    pub pads: Vec<PadDef>,
    /// Closed polygon rings in KiCad local `(lx, ly)` coordinates from `F.CrtYd`/`B.CrtYd`.
    #[serde(default)]
    pub courtyards: Vec<Vec<(f64, f64)>>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub silk_lines: Vec<FootprintLine>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub fab_lines: Vec<FootprintLine>,
    /// Non-pad copper graphics (`fp_poly`/`fp_line`/`fp_rect`/`fp_circle`/`fp_arc` on `*.Cu`).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub copper_graphics: Vec<FootprintGraphic>,
    /// Non-pad solder-mask openings (`fp_rect`/`fp_poly`/`fp_circle`/`fp_line` on `*.Mask`).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub mask_openings: Vec<FootprintGraphic>,
    /// KiCad `net_tie_pad_groups` listing pad numbers deliberately shorted by copper graphics.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub net_tie_pad_groups: Vec<Vec<String>>,
    /// Raw `.kicad_mod` source preserved for lossless `.kicad_pcb` emission.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub raw_kicad_mod: Option<String>,
}

impl FootprintDef {
    /// Local bounding box `(min_x, min_y, max_x, max_y)` in `(lx, ly)` space.
    pub fn local_courtyard_polygon(&self) -> Vec<(f64, f64)> {
        if let Some(best) = self
            .courtyards
            .iter()
            .filter(|c| c.len() >= 3)
            .max_by(|a, b| {
                let pa: Vec<Point2D> = a.iter().map(|&(x, y)| Point2D::new(x, y)).collect();
                let pb: Vec<Point2D> = b.iter().map(|&(x, y)| Point2D::new(x, y)).collect();
                polygon_signed_area(&pa)
                    .abs()
                    .total_cmp(&polygon_signed_area(&pb).abs())
                    .then_with(|| a.len().cmp(&b.len()))
            })
        {
            let mut ring = best.clone();
            if ring.len() >= 2 {
                let first = ring[0];
                let last = *ring.last().unwrap();
                if (first.0 - last.0).hypot(first.1 - last.1) < 1e-5 {
                    ring.pop();
                }
            }
            if ring.len() >= 3 {
                return ring;
            }
        }
        // Fallback if `.kicad_mod` has split lines or no explicit CrtYd ring:
        let mut pts: Vec<(f64, f64)> = Vec::new();
        for ring in &self.courtyards {
            pts.extend(ring.iter().copied());
        }
        if pts.len() >= 3 {
            let min_x = pts.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
            let max_x = pts.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
            let min_y = pts.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
            let max_y = pts.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
            if max_x > min_x && max_y > min_y {
                return vec![
                    (min_x, min_y),
                    (max_x, min_y),
                    (max_x, max_y),
                    (min_x, max_y),
                ];
            }
        }
        // Synthesize from pads + fab lines with 0.25 mm margin
        let mut min_x = f64::INFINITY;
        let mut max_x = f64::NEG_INFINITY;
        let mut min_y = f64::INFINITY;
        let mut max_y = f64::NEG_INFINITY;
        for pad in &self.pads {
            let r = pad.size_w.max(pad.size_h) * 0.5;
            min_x = min_x.min(pad.local_x - r);
            max_x = max_x.max(pad.local_x + r);
            min_y = min_y.min(pad.local_y - r);
            max_y = max_y.max(pad.local_y + r);
        }
        for line in &self.fab_lines {
            min_x = min_x.min(line.start_x.min(line.end_x));
            max_x = max_x.max(line.start_x.max(line.end_x));
            min_y = min_y.min(line.start_y.min(line.end_y));
            max_y = max_y.max(line.start_y.max(line.end_y));
        }
        if !min_x.is_finite() {
            min_x = -0.5;
            max_x = 0.5;
            min_y = -0.5;
            max_y = 0.5;
        }
        let m = 0.25;
        vec![
            (min_x - m, min_y - m),
            (max_x + m, min_y - m),
            (max_x + m, max_y + m),
            (min_x - m, max_y + m),
        ]
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum ComponentSide {
    #[default]
    Front,
    Back,
}

impl ComponentSide {
    pub fn primary_copper_layer(self) -> &'static str {
        match self {
            Self::Front => "F.Cu",
            Self::Back => "B.Cu",
        }
    }

    pub fn flipped(self) -> Self {
        match self {
            Self::Front => Self::Back,
            Self::Back => Self::Front,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Placement {
    pub u: f64,
    pub v: f64,
    pub rot_deg: f64,
    #[serde(default)]
    pub side: ComponentSide,
}

impl Placement {
    pub fn new(u: f64, v: f64, rot_deg: f64, side: ComponentSide) -> Self {
        Self {
            u: round4(u),
            v: round4(v),
            rot_deg: normalize_angle_deg(rot_deg),
            side,
        }
    }

    pub fn position(self) -> Point2D {
        Point2D::new(self.u, self.v)
    }

    /// Transform a `.kicad_mod` local coordinate `(lx, ly)` into Board Frame `(u, v)`.
    pub fn local_to_board(self, lx: f64, ly: f64) -> Point2D {
        let ly_eff = match self.side {
            ComponentSide::Front => ly,
            ComponentSide::Back => -ly,
        };
        let rad = self.rot_deg.to_radians();
        let (s, c) = rad.sin_cos();
        let du = lx * c + ly_eff * s;
        let dv = lx * s - ly_eff * c;
        Point2D::new(self.u + du, self.v + dv)
    }

    /// Transform a Board Frame `(u, v)` point back into `.kicad_mod` local `(lx, ly)`.
    pub fn board_to_local(self, pt: Point2D) -> (f64, f64) {
        let du = pt.u - self.u;
        let dv = pt.v - self.v;
        let rad = self.rot_deg.to_radians();
        let (s, c) = rad.sin_cos();
        let lx = du * c + dv * s;
        let ly_eff = du * s - dv * c;
        let ly = match self.side {
            ComponentSide::Front => ly_eff,
            ComponentSide::Back => -ly_eff,
        };
        (lx, ly)
    }

    /// Compute absolute CCW pad/text angle in KiCad `.kicad_pcb` and `(u, v)` world space.
    pub fn world_pad_angle_deg(self, local_pad_angle_deg: f64) -> f64 {
        let eff = match self.side {
            ComponentSide::Front => local_pad_angle_deg,
            ComponentSide::Back => -local_pad_angle_deg,
        };
        normalize_angle_deg(eff + self.rot_deg)
    }

    pub fn map_layer(self, layer: &str) -> String {
        match self.side {
            ComponentSide::Front => layer.to_string(),
            ComponentSide::Back => {
                if let Some(rest) = layer.strip_prefix("F.") {
                    format!("B.{rest}")
                } else if let Some(rest) = layer.strip_prefix("B.") {
                    format!("F.{rest}")
                } else {
                    layer.to_string()
                }
            }
        }
    }
}

#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum PlacementConstraint {
    #[default]
    Free,
    Locked,
    SlideSegment {
        a: Point2D,
        b: Point2D,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        rot_deg: Option<f64>,
    },
    RegionBox {
        rect: Rect2D,
    },
}

/// Explicit copper zone connection override for a pad or net (#41).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ZoneConnect {
    None,
    Thermal,
    Solid,
}

impl ZoneConnect {
    /// KiCad `.kicad_pcb` integer code for `(zone_connect <n>)`.
    #[inline]
    pub fn kicad_code(self) -> u8 {
        match self {
            Self::None => 0,
            Self::Thermal => 1,
            Self::Solid => 2,
        }
    }

    pub fn parse_str(s: &str) -> Result<Self, String> {
        match s.trim().to_ascii_lowercase().as_str() {
            "none" | "0" => Ok(Self::None),
            "thermal" | "1" => Ok(Self::Thermal),
            "solid" | "2" => Ok(Self::Solid),
            other => Err(format!(
                "Invalid zone connection '{other}' (expected 'none', 'thermal', or 'solid')"
            )),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct SilkOverride {
    /// Offset from component `(u, v)` center in Board Frame millimeters.
    pub du: f64,
    pub dv: f64,
    pub rot_deg: f64,
    #[serde(default)]
    pub hidden: bool,
    /// Optional explicit RefDes text height in mm (defaults to footprint/standard 1.0 mm) (#42).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub size_mm: Option<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ComponentPadBinding {
    pub pad_number: String,
    pub port_name: String,
    pub etype: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub net: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub zone_connect: Option<ZoneConnect>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ComponentInstance {
    pub uuid: String,
    pub path: String,
    pub module_name: String,
    pub refdes: String,
    pub value: String,
    pub footprint_id: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mpn: Option<String>,
    #[serde(default)]
    pub dnp: bool,
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub properties: BTreeMap<String, String>,
    #[serde(default)]
    pub pads: Vec<ComponentPadBinding>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub placement: Option<Placement>,
    #[serde(default)]
    pub constraint: PlacementConstraint,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub block_id: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub silk: Option<SilkOverride>,
}

impl ComponentInstance {
    pub fn hierarchy_prefix(&self) -> &str {
        self.path.rsplit_once('.').map_or("", |(prefix, _)| prefix)
    }

    pub fn net_for_pad(&self, pad_number: &str) -> Option<&str> {
        self.pads
            .iter()
            .find(|p| p.pad_number == pad_number)
            .and_then(|p| p.net.as_deref())
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RelocatableBlock {
    pub id: String,
    pub anchor: Point2D,
    pub rot_deg: f64,
    pub members: Vec<String>,
    pub copper_tag: String,
    #[serde(default)]
    pub locked: bool,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PadRef {
    pub component_path: String,
    pub component_ref: String,
    pub pad_number: String,
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub port_name: String,
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub etype: String,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum NetRole {
    #[default]
    Signal,
    Power,
    Pour,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NetDef {
    pub name: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub width_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub clearance_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub current: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub netclass: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub diffpair: Option<String>,
    #[serde(default)]
    pub role: NetRole,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub zone_connect: Option<ZoneConnect>,
    pub pads: Vec<PadRef>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NearbyConstraint {
    pub hub_wire: String,
    pub hub_path: String,
    pub members: Vec<String>,
    pub pads: Vec<PadRef>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_distance_mm: Option<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LayerRegionCost {
    pub layer: String,
    pub rect: Rect2D,
    /// `< 0.0` blocks this layer in `rect`; `> 0.0` multiplies step cost in `rect`.
    pub cost: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RoutingCorridor {
    pub name: String,
    /// Net patterns (`CHR[*]`, `G[16..24]`, `MCU.*`, exact net names).
    pub net_patterns: Vec<String>,
    /// Per-layer default step multiplier (`< 0.0` means layer is forbidden outside `regions`).
    #[serde(default)]
    pub layer_costs: BTreeMap<String, f64>,
    pub via_cost: f64,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub regions: Vec<LayerRegionCost>,
    /// If non-empty, vias for matching nets are permitted only inside one of these boxes.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub via_regions: Vec<Rect2D>,
}

impl RoutingCorridor {
    pub fn cell_cost(&self, layer: &str, pt: Point2D) -> f64 {
        let mut cost = self.layer_costs.get(layer).copied().unwrap_or(1.0);
        for reg in &self.regions {
            if reg.layer == layer && reg.rect.contains(pt) {
                cost = reg.cost;
            }
        }
        cost
    }

    pub fn allows_via_at(&self, pt: Point2D) -> bool {
        self.via_regions.is_empty() || self.via_regions.iter().any(|r| r.contains(pt))
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum Provenance {
    Manual,
    Fanout,
    Block { id: String },
    Auto { group: String, phase: u32 },
    Stitch,
}

impl Provenance {
    pub fn tag_string(&self) -> String {
        match self {
            Self::Manual => "manual".into(),
            Self::Fanout => "fanout".into(),
            Self::Block { id } => format!("block:{id}"),
            Self::Auto { group, phase } => format!("auto:{group}:{phase}"),
            Self::Stitch => "stitch".into(),
        }
    }

    pub fn is_auto(&self) -> bool {
        matches!(self, Self::Auto { .. })
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TrackSegment {
    pub id: String,
    pub net: String,
    pub layer: String,
    pub width_mm: f64,
    pub start: Point2D,
    pub end: Point2D,
    pub provenance: Provenance,
    #[serde(default)]
    pub locked: bool,
}

impl TrackSegment {
    pub fn length_mm(&self) -> f64 {
        self.start.dist(self.end)
    }

    pub fn is_octilinear(&self) -> bool {
        is_octilinear(self.start, self.end, 1e-3)
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Via {
    pub id: String,
    pub net: String,
    pub at: Point2D,
    pub diameter_mm: f64,
    pub drill_mm: f64,
    pub layers: (String, String),
    pub provenance: Provenance,
    #[serde(default)]
    pub locked: bool,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CopperZone {
    pub id: String,
    pub name: String,
    pub net: String,
    pub layer: String,
    pub priority: u32,
    pub clearance_mm: f64,
    pub min_thickness_mm: f64,
    pub thermal_gap_mm: f64,
    pub thermal_bridge_width_mm: f64,
    pub polygon: Vec<Point2D>,
}

/// Resolved physical pad in Board Frame `(u, v)`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct WorldPad {
    pub component_path: String,
    pub component_ref: String,
    pub pad_number: String,
    pub kind: PadKind,
    pub shape: PadShape,
    pub center: Point2D,
    pub size_w: f64,
    pub size_h: f64,
    pub angle_deg: f64,
    pub drill_mm: Option<f64>,
    pub copper_layers: Vec<String>,
    pub net: Option<String>,
}

impl WorldPad {
    #[inline]
    pub fn effective_size(&self) -> (f64, f64) {
        let d = self.drill_mm.unwrap_or(0.0);
        (self.size_w.max(d), self.size_h.max(d))
    }

    pub fn polygon(&self) -> Vec<Point2D> {
        let (w, h) = self.effective_size();
        oriented_rect_polygon(self.center, w, h, self.angle_deg)
    }

    pub fn bbox(&self) -> Rect2D {
        let (w, h) = self.effective_size();
        Rect2D::from_points(&self.polygon()).unwrap_or_else(|| {
            Rect2D::new(
                self.center.u - w * 0.5,
                self.center.v - h * 0.5,
                self.center.u + w * 0.5,
                self.center.v + h * 0.5,
            )
        })
    }

    /// Exact Euclidean distance from `pt` to this pad's physical copper/hole shape (0.0 if inside),
    /// handling rotated `Circle`, stadium `Oval`, `RoundRect` (25% corner radius), and `Rect`/`Custom`.
    #[inline]
    pub fn dist_to_point(&self, pt: Point2D) -> f64 {
        let loc = if self.angle_deg.abs() <= 1e-6 {
            pt
        } else {
            pt.rotate_around(self.center, -self.angle_deg)
        };
        let (w, h) = self.effective_size();
        let dx = (loc.u - self.center.u).abs();
        let dy = (loc.v - self.center.v).abs();
        match self.shape {
            PadShape::Circle => {
                let r = w.min(h) * 0.5;
                (dx.hypot(dy) - r).max(0.0)
            }
            PadShape::Oval => {
                let r = w.min(h) * 0.5;
                let core_hw = (w * 0.5 - r).max(0.0);
                let core_hh = (h * 0.5 - r).max(0.0);
                let ex = (dx - core_hw).max(0.0);
                let ey = (dy - core_hh).max(0.0);
                (ex.hypot(ey) - r).max(0.0)
            }
            PadShape::RoundRect => {
                let r = w.min(h) * 0.25;
                let core_hw = (w * 0.5 - r).max(0.0);
                let core_hh = (h * 0.5 - r).max(0.0);
                let ex = (dx - core_hw).max(0.0);
                let ey = (dy - core_hh).max(0.0);
                (ex.hypot(ey) - r).max(0.0)
            }
            PadShape::Rect | PadShape::Custom => {
                let ex = (dx - w * 0.5).max(0.0);
                let ey = (dy - h * 0.5).max(0.0);
                ex.hypot(ey)
            }
        }
    }

    /// Exact Euclidean distance from segment `(a..b)` to this pad's physical shape (0.0 if intersecting).
    pub fn dist_to_segment(&self, a: Point2D, b: Point2D) -> f64 {
        let (al, bl) = if self.angle_deg.abs() <= 1e-6 {
            (a, b)
        } else {
            (
                a.rotate_around(self.center, -self.angle_deg),
                b.rotate_around(self.center, -self.angle_deg),
            )
        };
        let (w, h) = self.effective_size();
        let dist_seg_to_rect = |hw: f64, hh: f64| -> f64 {
            let rect = Rect2D::new(
                self.center.u - hw,
                self.center.v - hh,
                self.center.u + hw,
                self.center.v + hh,
            );
            if rect.intersects_segment(al, bl) {
                return 0.0;
            }
            let corners = [
                Point2D::new(rect.u0, rect.v0),
                Point2D::new(rect.u1, rect.v0),
                Point2D::new(rect.u1, rect.v1),
                Point2D::new(rect.u0, rect.v1),
            ];
            let mut best = rect.dist_to_point(al).min(rect.dist_to_point(bl));
            for c in corners {
                best = best.min(point_to_segment_distance(c, al, bl));
            }
            best
        };
        match self.shape {
            PadShape::Circle => {
                let r = w.min(h) * 0.5;
                (point_to_segment_distance(self.center, al, bl) - r).max(0.0)
            }
            PadShape::Oval => {
                let r = w.min(h) * 0.5;
                let core_hw = (w * 0.5 - r).max(0.0);
                let core_hh = (h * 0.5 - r).max(0.0);
                let (s0, s1) = if core_hw >= core_hh {
                    (
                        Point2D::new(self.center.u - core_hw, self.center.v),
                        Point2D::new(self.center.u + core_hw, self.center.v),
                    )
                } else {
                    (
                        Point2D::new(self.center.u, self.center.v - core_hh),
                        Point2D::new(self.center.u, self.center.v + core_hh),
                    )
                };
                (segment_to_segment_distance(al, bl, s0, s1) - r).max(0.0)
            }
            PadShape::RoundRect => {
                let r = w.min(h) * 0.25;
                let core_hw = (w * 0.5 - r).max(0.0);
                let core_hh = (h * 0.5 - r).max(0.0);
                (dist_seg_to_rect(core_hw, core_hh) - r).max(0.0)
            }
            PadShape::Rect | PadShape::Custom => dist_seg_to_rect(w * 0.5, h * 0.5),
        }
    }

    pub fn touches_point_on_layer(&self, pt: Point2D, layer: &str, extra_tol: f64) -> bool {
        if !self.copper_layers.iter().any(|l| l == layer) {
            return false;
        }
        self.dist_to_point(pt) <= extra_tol
    }

    pub fn overlaps_copper(&self, other: &Self) -> bool {
        let Some(layer) = self
            .copper_layers
            .iter()
            .find(|l| other.copper_layers.contains(l))
        else {
            return false;
        };
        if self.bbox().dist_to_rect(other.bbox()) > 1e-3 {
            return false;
        }
        match (self.shape, other.shape) {
            (PadShape::Circle, PadShape::Circle) => {
                let (w1, h1) = self.effective_size();
                let (w2, h2) = other.effective_size();
                let r1 = w1.min(h1) * 0.5;
                let r2 = w2.min(h2) * 0.5;
                self.center.dist(other.center) <= r1 + r2 + 1e-3
            }
            (PadShape::Circle, _) => {
                let (w1, h1) = self.effective_size();
                let r1 = w1.min(h1) * 0.5;
                other.touches_point_on_layer(self.center, layer, r1 + 1e-3)
            }
            (_, PadShape::Circle) => {
                let (w2, h2) = other.effective_size();
                let r2 = w2.min(h2) * 0.5;
                self.touches_point_on_layer(other.center, layer, r2 + 1e-3)
            }
            _ => polygon_to_polygon_distance(&self.polygon(), &other.polygon()) <= 1e-3,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NetConnectivity {
    pub net: String,
    pub total_pads: usize,
    pub placed_pads: usize,
    pub pad_clusters: Vec<Vec<WorldPad>>,
    pub track_length_mm: f64,
    pub via_count: usize,
    pub total_routed_length_mm: f64,
    pub dangling_segment_ids: Vec<String>,
}

impl NetConnectivity {
    pub fn is_fully_routed(&self) -> bool {
        self.total_pads <= 1
            || (self.placed_pads == self.total_pads && self.pad_clusters.len() <= 1)
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BoardState {
    pub version: u32,
    pub project_name: String,
    pub frame: BoardFrame,
    pub stackup: LayerStackup,
    pub outline: BoardOutline,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub keepouts: Vec<KeepoutZone>,
    pub rules: DesignRules,
    #[serde(default)]
    pub footprints: BTreeMap<String, FootprintDef>,
    #[serde(default)]
    pub components: Vec<ComponentInstance>,
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub blocks: BTreeMap<String, RelocatableBlock>,
    #[serde(default)]
    pub nets: Vec<NetDef>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub nearby_groups: Vec<NearbyConstraint>,
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub corridors: BTreeMap<String, RoutingCorridor>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub tracks: Vec<TrackSegment>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub vias: Vec<Via>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub zones: Vec<CopperZone>,
}

impl BoardState {
    pub fn new(project_name: impl Into<String>, stackup: LayerStackup, rules: DesignRules) -> Self {
        Self {
            version: KINECTION_SCHEMA_VERSION,
            project_name: project_name.into(),
            frame: BoardFrame::default(),
            stackup,
            outline: BoardOutline::default(),
            keepouts: Vec::new(),
            rules,
            footprints: BTreeMap::new(),
            components: Vec::new(),
            blocks: BTreeMap::new(),
            nets: Vec::new(),
            nearby_groups: Vec::new(),
            corridors: BTreeMap::new(),
            tracks: Vec::new(),
            vias: Vec::new(),
            zones: Vec::new(),
        }
    }

    pub fn canonicalize(&mut self) {
        self.components.sort_by(|a, b| a.path.cmp(&b.path));
        for comp in &mut self.components {
            comp.pads.sort_by(|a, b| a.pad_number.cmp(&b.pad_number));
            if let Some(pl) = &mut comp.placement {
                pl.u = round4(pl.u);
                pl.v = round4(pl.v);
                pl.rot_deg = normalize_angle_deg(pl.rot_deg);
            }
        }
        self.nets.sort_by(|a, b| a.name.cmp(&b.name));
        for seg in &mut self.tracks {
            seg.start = seg.start.round4();
            seg.end = seg.end.round4();
            seg.width_mm = round4(seg.width_mm);
        }
        for via in &mut self.vias {
            via.at = via.at.round4();
            via.diameter_mm = round4(via.diameter_mm);
            via.drill_mm = round4(via.drill_mm);
        }
        for blk in self.blocks.values_mut() {
            blk.anchor = blk.anchor.round4();
            blk.rot_deg = normalize_angle_deg(blk.rot_deg);
            blk.members.sort();
            blk.members.dedup();
        }
    }

    pub fn save_to_path(&mut self, path: &Path) -> Result<(), ModelError> {
        self.canonicalize();
        if let Some(parent) = path.parent() {
            if !parent.as_os_str().is_empty() {
                fs::create_dir_all(parent)
                    .map_err(|e| ModelError::Io(parent.display().to_string(), e))?;
            }
        }
        let mut json = serde_json::to_string_pretty(self)?;
        json.push('\n');
        fs::write(path, json).map_err(|e| ModelError::Io(path.display().to_string(), e))
    }

    pub fn load_from_path(path: &Path) -> Result<Self, ModelError> {
        let raw =
            fs::read_to_string(path).map_err(|e| ModelError::Io(path.display().to_string(), e))?;
        let state: Self = serde_json::from_str(&raw)?;
        if state.version != KINECTION_SCHEMA_VERSION {
            return Err(ModelError::UnsupportedVersion(state.version));
        }
        Ok(state)
    }

    pub fn find_component(&self, path_or_ref: &str) -> Option<&ComponentInstance> {
        self.components
            .iter()
            .find(|c| c.path == path_or_ref)
            .or_else(|| self.components.iter().find(|c| c.refdes == path_or_ref))
    }

    pub fn find_component_mut(&mut self, path_or_ref: &str) -> Option<&mut ComponentInstance> {
        if let Some(idx) = self.components.iter().position(|c| c.path == path_or_ref) {
            return Some(&mut self.components[idx]);
        }
        if let Some(idx) = self.components.iter().position(|c| c.refdes == path_or_ref) {
            return Some(&mut self.components[idx]);
        }
        None
    }

    pub fn find_net(&self, name: &str) -> Option<&NetDef> {
        self.nets.iter().find(|n| n.name == name)
    }

    pub fn find_net_mut(&mut self, name: &str) -> Option<&mut NetDef> {
        self.nets.iter_mut().find(|n| n.name == name)
    }

    /// Match net names against patterns supporting:
    /// - `*` (all nets)
    /// - bus slice `BUS[0..7]` or `BUS[0..=7]` (inclusive range, preserving ascending index order!)
    /// - bus wildcard `BUS[*]` (sorted numerically by bus index)
    /// - prefix wildcard `MCU.*`
    /// - exact net name
    pub fn select_nets(&self, patterns: &[String]) -> Vec<String> {
        let existing: BTreeSet<&str> = self.nets.iter().map(|n| n.name.as_str()).collect();
        let mut out: Vec<String> = Vec::new();
        let mut seen: BTreeSet<String> = BTreeSet::new();

        for pat in patterns {
            let pat = pat.trim();
            if pat.is_empty() {
                continue;
            }
            if pat == "*" {
                for net in &self.nets {
                    if seen.insert(net.name.clone()) {
                        out.push(net.name.clone());
                    }
                }
                continue;
            }
            if let Some((base, inside)) = parse_bracket_pattern(pat) {
                if inside == "*" {
                    let mut indexed: Vec<(i64, String)> = Vec::new();
                    for net in &self.nets {
                        if let Some((nb, idx_s)) = parse_bracket_pattern(&net.name) {
                            if nb == base {
                                if let Ok(idx) = idx_s.parse::<i64>() {
                                    indexed.push((idx, net.name.clone()));
                                }
                            }
                        }
                    }
                    indexed.sort_by(|a, b| a.0.cmp(&b.0).then_with(|| a.1.cmp(&b.1)));
                    for (_, name) in indexed {
                        if seen.insert(name.clone()) {
                            out.push(name);
                        }
                    }
                    continue;
                }
                if let Some((lo, hi)) = parse_index_range(inside) {
                    let step: i64 = if lo <= hi { 1 } else { -1 };
                    let mut i = lo;
                    loop {
                        let candidate = format!("{base}[{i}]");
                        if existing.contains(candidate.as_str()) && seen.insert(candidate.clone()) {
                            out.push(candidate);
                        }
                        if i == hi {
                            break;
                        }
                        i += step;
                    }
                    continue;
                }
            }
            if let Some(prefix) = pat.strip_suffix('*') {
                for net in &self.nets {
                    if net.name.starts_with(prefix) && seen.insert(net.name.clone()) {
                        out.push(net.name.clone());
                    }
                }
                continue;
            }
            if existing.contains(pat) && seen.insert(pat.to_string()) {
                out.push(pat.to_string());
            }
        }
        out
    }

    pub fn select_components(&self, patterns: &[String]) -> Vec<String> {
        let mut out = Vec::new();
        let mut seen = BTreeSet::new();
        for pat in patterns {
            let pat = pat.trim();
            if pat.is_empty() {
                continue;
            }
            if pat == "*" {
                for comp in &self.components {
                    if seen.insert(comp.path.clone()) {
                        out.push(comp.path.clone());
                    }
                }
            } else if let Some(prefix) = pat.strip_suffix('*') {
                for comp in &self.components {
                    if comp.path.starts_with(prefix) && seen.insert(comp.path.clone()) {
                        out.push(comp.path.clone());
                    }
                }
            } else if let Some(comp) = self.find_component(pat) {
                if seen.insert(comp.path.clone()) {
                    out.push(comp.path.clone());
                }
            }
        }
        out
    }

    pub fn corridor_for_net(&self, net_name: &str) -> Option<&RoutingCorridor> {
        self.corridors.values().find(|corr| {
            self.select_nets(&corr.net_patterns)
                .iter()
                .any(|n| n == net_name)
        })
    }

    pub fn component_world_pads(&self, comp: &ComponentInstance) -> Vec<WorldPad> {
        let Some(pl) = comp.placement else {
            return Vec::new();
        };
        let Some(fp) = self.footprints.get(&comp.footprint_id) else {
            return Vec::new();
        };
        let mut out = Vec::with_capacity(fp.pads.len());
        for pad in &fp.pads {
            let center = pl.local_to_board(pad.local_x, pad.local_y);
            let mapped_layers: Vec<String> = pad.layers.iter().map(|l| pl.map_layer(l)).collect();
            let copper_layers = self.stackup.expand_pad_layers(&mapped_layers);
            // Exclude non-copper, non-drilled apertures (e.g. `F.Paste` split stencil pads on QFN EP).
            if copper_layers.is_empty() && pad.drill_mm.is_none() {
                continue;
            }
            let net = if copper_layers.is_empty() {
                None
            } else {
                comp.net_for_pad(&pad.number).map(str::to_string)
            };
            out.push(WorldPad {
                component_path: comp.path.clone(),
                component_ref: comp.refdes.clone(),
                pad_number: pad.number.clone(),
                kind: pad.kind,
                shape: pad.shape,
                center,
                size_w: pad.size_w,
                size_h: pad.size_h,
                angle_deg: pl.world_pad_angle_deg(pad.local_angle_deg),
                drill_mm: pad.drill_mm,
                copper_layers,
                net,
            });
        }
        out
    }
}

/// World-space non-pad copper graphic from a placed footprint (e.g. NetTie bridge, printed
/// antenna, copper logo, or thermal shape). Foreign nets must maintain full copper clearance.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct WorldFootprintCopper {
    pub component_path: String,
    pub component_ref: String,
    pub layer: String,
    pub points: Vec<Point2D>,
    pub stroke_width_mm: f64,
    pub filled: bool,
    pub bbox: Rect2D,
    /// Nets explicitly permitted to touch this copper (derived from `net_tie_pad_groups`).
    pub allowed_nets: BTreeSet<String>,
}

impl WorldFootprintCopper {
    pub fn allows_net(&self, net_name: &str) -> bool {
        self.allowed_nets.contains(net_name)
    }

    pub fn dist_to_point(&self, pt: Point2D) -> f64 {
        let half_s = self.stroke_width_mm * 0.5;
        if self.points.is_empty() {
            return f64::INFINITY;
        }
        if self.points.len() == 1 {
            return (pt.dist(self.points[0]) - half_s).max(0.0);
        }
        if self.filled && self.points.len() >= 3 && point_in_polygon(pt, &self.points) {
            return 0.0;
        }
        let n = self.points.len();
        let edge_count = if self.filled && n >= 3 { n } else { n - 1 };
        let mut best = f64::INFINITY;
        for i in 0..edge_count {
            let p0 = self.points[i];
            let p1 = self.points[(i + 1) % n];
            best = best.min(point_to_segment_distance(pt, p0, p1));
        }
        (best - half_s).max(0.0)
    }

    pub fn dist_to_segment(&self, a: Point2D, b: Point2D) -> f64 {
        let half_s = self.stroke_width_mm * 0.5;
        if self.points.is_empty() {
            return f64::INFINITY;
        }
        if self.points.len() == 1 {
            return (point_to_segment_distance(self.points[0], a, b) - half_s).max(0.0);
        }
        if self.filled
            && self.points.len() >= 3
            && (point_in_polygon(a, &self.points)
                || point_in_polygon(b, &self.points)
                || point_in_polygon(a.lerp(b, 0.5), &self.points))
        {
            return 0.0;
        }
        let n = self.points.len();
        let edge_count = if self.filled && n >= 3 { n } else { n - 1 };
        let mut best = f64::INFINITY;
        for i in 0..edge_count {
            let p0 = self.points[i];
            let p1 = self.points[(i + 1) % n];
            best = best.min(segment_to_segment_distance(a, b, p0, p1));
            if best <= half_s {
                return 0.0;
            }
        }
        (best - half_s).max(0.0)
    }
}

/// World-space non-pad solder-mask opening from a placed footprint (e.g. gold-finger mask window).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct WorldMaskOpening {
    pub component_path: String,
    pub component_ref: String,
    /// Corresponding copper layer exposed by this opening (`"F.Cu"` for `F.Mask`, `"B.Cu"` for `B.Mask`).
    pub copper_layer: String,
    pub points: Vec<Point2D>,
    pub stroke_width_mm: f64,
    pub filled: bool,
    pub bbox: Rect2D,
}

impl WorldMaskOpening {
    pub fn dist_to_point(&self, pt: Point2D) -> f64 {
        let half_s = self.stroke_width_mm * 0.5;
        if self.points.is_empty() {
            return f64::INFINITY;
        }
        if self.filled && self.points.len() >= 3 && point_in_polygon(pt, &self.points) {
            return 0.0;
        }
        let n = self.points.len();
        let edge_count = if self.filled && n >= 3 {
            n
        } else {
            n.saturating_sub(1)
        };
        let mut best = f64::INFINITY;
        for i in 0..edge_count {
            best = best.min(point_to_segment_distance(
                pt,
                self.points[i],
                self.points[(i + 1) % n],
            ));
        }
        (best - half_s).max(0.0)
    }

    pub fn dist_to_boundary(&self, pt: Point2D) -> f64 {
        let n = self.points.len();
        if n < 2 {
            return f64::INFINITY;
        }
        let edge_count = if self.filled && n >= 3 { n } else { n - 1 };
        let mut best = f64::INFINITY;
        for i in 0..edge_count {
            best = best.min(point_to_segment_distance(
                pt,
                self.points[i],
                self.points[(i + 1) % n],
            ));
        }
        best
    }

    /// True if a via centered at `pt` (radius `via_r`) encroaches on this solder-mask opening.
    /// Large openings (e.g. edge-connector gold-finger windows) keep vias >= 1.0 mm away.
    pub fn via_intrudes(&self, pt: Point2D, via_r: f64) -> bool {
        let margin = if self.filled && self.bbox.width().max(self.bbox.height()) >= 3.0 {
            1.0_f64.max(via_r + 0.25)
        } else {
            via_r + 0.25
        };
        if !self.bbox.expand(margin + 0.05).contains(pt) {
            return false;
        }
        self.dist_to_point(pt) < margin - 1e-4
    }

    /// True if track segment `(a, b)` of `net_name` (width `width_mm`) on `self.copper_layer`
    /// exposes copper inside this solder-mask opening outside the net's own pads on this component.
    pub fn segment_intrudes_outside_own_pads(
        &self,
        a: Point2D,
        b: Point2D,
        width_mm: f64,
        net_name: &str,
        all_pads: &[WorldPad],
    ) -> bool {
        let half_w = width_mm * 0.5;
        let seg_bb = Rect2D::new(a.u, a.v, b.u, b.v).expand(half_w + 0.05);
        if !self.bbox.intersects(seg_bb) {
            return false;
        }
        let own_comp_pads: Vec<&WorldPad> = all_pads
            .iter()
            .filter(|p| {
                p.component_path == self.component_path
                    && p.net.as_deref() == Some(net_name)
                    && p.copper_layers.iter().any(|l| l == &self.copper_layer)
            })
            .collect();

        let seg_len = a.dist(b);
        let steps = ((seg_len / 0.15).ceil() as usize).clamp(4, 256);
        for k in 0..=steps {
            let t = (k as f64) / (steps as f64);
            let pt = a.lerp(b, t);
            if self.dist_to_point(pt) >= half_w - 1e-4 {
                continue;
            }
            // Point exposes bare copper inside this solder-mask opening.
            // Legal ONLY if sitting on top of an own-net pad of this component, or crossing a
            // narrow (<= 0.18 mm) solder-mask expansion lip directly into that own pad!
            let min_own_pad_dist = own_comp_pads
                .iter()
                .map(|p| p.dist_to_point(pt))
                .fold(f64::INFINITY, f64::min);
            if min_own_pad_dist <= 0.02 {
                continue;
            }
            if min_own_pad_dist <= 0.18 && self.dist_to_boundary(pt) <= 0.20 {
                continue;
            }
            return true;
        }
        false
    }
}

impl BoardState {
    /// Collect all non-pad footprint copper graphics in world `(u, v)` coordinates across placed
    /// components, annotating `allowed_nets` from `net_tie_pad_groups` where present.
    pub fn world_footprint_copper(&self) -> Vec<WorldFootprintCopper> {
        let mut out = Vec::new();
        for comp in &self.components {
            if comp.dnp {
                continue;
            }
            let Some(pl) = comp.placement else {
                continue;
            };
            let Some(fp) = self.footprints.get(&comp.footprint_id) else {
                continue;
            };
            if fp.copper_graphics.is_empty() {
                continue;
            }
            let comp_pads = self.component_world_pads(comp);
            let mut pad_net_by_num: BTreeMap<&str, &str> = BTreeMap::new();
            for b in &comp.pads {
                if let Some(n) = b.net.as_deref() {
                    pad_net_by_num.insert(b.pad_number.as_str(), n);
                }
            }

            for gfx in &fp.copper_graphics {
                if gfx.points.is_empty() {
                    continue;
                }
                let mapped_layer = pl.map_layer(&gfx.layer);
                let expand_layers: Vec<String> = if mapped_layer == "*.Cu" {
                    self.stackup.copper_layers.clone()
                } else {
                    vec![mapped_layer]
                };
                let world_pts: Vec<Point2D> = gfx
                    .points
                    .iter()
                    .map(|&(lx, ly)| pl.local_to_board(lx, ly))
                    .collect();
                let Some(raw_bb) = Rect2D::from_points(&world_pts) else {
                    continue;
                };
                let bbox = raw_bb.expand(gfx.stroke_width_mm * 0.5);

                for layer in expand_layers {
                    let mut allowed_nets = BTreeSet::new();
                    if !fp.net_tie_pad_groups.is_empty() {
                        let trial = WorldFootprintCopper {
                            component_path: comp.path.clone(),
                            component_ref: comp.refdes.clone(),
                            layer: layer.clone(),
                            points: world_pts.clone(),
                            stroke_width_mm: gfx.stroke_width_mm,
                            filled: gfx.filled,
                            bbox,
                            allowed_nets: BTreeSet::new(),
                        };
                        for group in &fp.net_tie_pad_groups {
                            let touches_group = fp.net_tie_pad_groups.len() == 1
                                || group.iter().any(|pnum| {
                                    comp_pads.iter().any(|wp| {
                                        wp.pad_number == *pnum
                                            && wp.copper_layers.iter().any(|l| l == &layer)
                                            && trial.dist_to_point(wp.center)
                                                <= wp.size_w.max(wp.size_h) * 0.5 + 0.15
                                    })
                                });
                            if touches_group {
                                for pnum in group {
                                    if let Some(&net) = pad_net_by_num.get(pnum.as_str()) {
                                        allowed_nets.insert(net.to_string());
                                    }
                                }
                            }
                        }
                    }
                    out.push(WorldFootprintCopper {
                        component_path: comp.path.clone(),
                        component_ref: comp.refdes.clone(),
                        layer,
                        points: world_pts.clone(),
                        stroke_width_mm: gfx.stroke_width_mm,
                        filled: gfx.filled,
                        bbox,
                        allowed_nets,
                    });
                }
            }
        }
        out
    }

    /// Collect all non-pad footprint solder-mask openings (`F.Mask`/`B.Mask`/`*.Mask`) in world
    /// `(u, v)` coordinates across placed components.
    pub fn world_mask_openings(&self) -> Vec<WorldMaskOpening> {
        let mut out = Vec::new();
        for comp in &self.components {
            if comp.dnp {
                continue;
            }
            let Some(pl) = comp.placement else {
                continue;
            };
            let Some(fp) = self.footprints.get(&comp.footprint_id) else {
                continue;
            };
            if fp.mask_openings.is_empty() {
                continue;
            }
            for gfx in &fp.mask_openings {
                if gfx.points.is_empty() {
                    continue;
                }
                let mapped_layer = pl.map_layer(&gfx.layer);
                let cu_layers: Vec<&str> = match mapped_layer.as_str() {
                    "F.Mask" => vec!["F.Cu"],
                    "B.Mask" => vec!["B.Cu"],
                    "*.Mask" => vec!["F.Cu", "B.Cu"],
                    _ => continue,
                };
                let world_pts: Vec<Point2D> = gfx
                    .points
                    .iter()
                    .map(|&(lx, ly)| pl.local_to_board(lx, ly))
                    .collect();
                let Some(raw_bb) = Rect2D::from_points(&world_pts) else {
                    continue;
                };
                let bbox = raw_bb.expand(gfx.stroke_width_mm * 0.5);
                for cu_l in cu_layers {
                    out.push(WorldMaskOpening {
                        component_path: comp.path.clone(),
                        component_ref: comp.refdes.clone(),
                        copper_layer: cu_l.to_string(),
                        points: world_pts.clone(),
                        stroke_width_mm: gfx.stroke_width_mm,
                        filled: gfx.filled,
                        bbox,
                    });
                }
            }
        }
        out
    }

    pub fn world_pads(&self) -> Vec<WorldPad> {
        let mut out = Vec::new();
        for comp in &self.components {
            out.extend(self.component_world_pads(comp));
        }
        out
    }

    pub fn component_world_courtyard(&self, comp: &ComponentInstance) -> Option<Vec<Point2D>> {
        let pl = comp.placement?;
        let fp = self.footprints.get(&comp.footprint_id)?;
        let local_poly = fp.local_courtyard_polygon();
        Some(
            local_poly
                .into_iter()
                .map(|(lx, ly)| pl.local_to_board(lx, ly))
                .collect(),
        )
    }

    /// Physical obstacle polygons occupied by `comp` on the opposite side (`query_side != comp.placement.side`),
    /// such as explicit `B.CrtYd` on double-sided edge connectors or through-hole / opposite-layer copper pads.
    pub fn component_opposite_side_obstacles(
        &self,
        comp: &ComponentInstance,
        query_side: ComponentSide,
    ) -> Vec<Vec<Point2D>> {
        let Some(pl) = comp.placement else {
            return Vec::new();
        };
        if pl.side == query_side {
            return self.component_world_courtyard(comp).into_iter().collect();
        }
        let Some(fp) = self.footprints.get(&comp.footprint_id) else {
            return Vec::new();
        };

        // If raw `.kicad_mod` explicitly defines a back-side courtyard (`B.CrtYd` / `B.Courtyard`),
        // enforce the full courtyard polygon on the opposite side as well (e.g. Famicom/MSX edge fingers).
        let has_explicit_back_crtyd = fp.raw_kicad_mod.as_deref().is_some_and(|raw| {
            raw.contains("\"B.CrtYd\"")
                || raw.contains(" B.CrtYd)")
                || raw.contains("\"B.Courtyard\"")
        });
        if has_explicit_back_crtyd {
            if let Some(poly) = self.component_world_courtyard(comp) {
                if poly.len() >= 3 {
                    return vec![poly];
                }
            }
        }

        // Otherwise protect individual opposite-side copper pads and through-board drill holes
        // (allowing opposite-side SMD passives outside THT pins, e.g. under QFN outer pins).
        let target_cu = query_side.primary_copper_layer();
        let mut obstacles = Vec::new();
        for wp in self.component_world_pads(comp) {
            if wp.drill_mm.is_some() || wp.copper_layers.iter().any(|l| l == target_cu) {
                obstacles.push(wp.bbox().expand(0.20).to_polygon());
            }
        }
        obstacles
    }

    /// Analyze copper connectivity for a single net across pads, tracks, vias, and copper zones.
    /// Effective zone connection override for a component pad (pad override takes precedence over
    /// net-level override; returns `None` to inherit footprint/zone default) (#41).
    pub fn effective_pad_zone_connect(
        &self,
        comp: &ComponentInstance,
        pad_number: &str,
    ) -> Option<ZoneConnect> {
        let binding = comp.pads.iter().find(|p| p.pad_number == pad_number);
        if let Some(zc) = binding.and_then(|b| b.zone_connect) {
            return Some(zc);
        }
        let net_name = binding.and_then(|b| b.net.as_deref())?;
        self.find_net(net_name).and_then(|n| n.zone_connect)
    }

    /// Validate board outline and internal cutouts for duplicate or overlapping cutouts (#36).
    pub fn validate_outline(&self) -> Vec<crate::Diagnostic> {
        let mut diags = Vec::new();
        let cutouts = &self.outline.cutouts;
        if cutouts.len() < 2 {
            return diags;
        }
        let polys: Vec<(usize, Vec<Point2D>, Rect2D)> = cutouts
            .iter()
            .enumerate()
            .filter_map(|(i, c)| {
                let poly = c.discretize(0.05);
                if poly.len() < 3 {
                    return None;
                }
                let bbox = Rect2D::from_points(&poly)?;
                Some((i, poly, bbox))
            })
            .collect();

        for a in 0..polys.len() {
            for b in (a + 1)..polys.len() {
                let (ia, ref pa, ba) = polys[a];
                let (ib, ref pb, bb) = polys[b];
                if !ba.expand(1e-3).intersects(bb) {
                    continue;
                }
                if crate::geom::polygons_overlap(pa, pb, 1e-4)
                    || crate::geom::polygon_to_polygon_distance(pa, pb) < 1e-3
                {
                    let region = ba.union(bb);
                    diags.push(
                        crate::Diagnostic::error(
                            crate::codes::OUTLINE_INVALID,
                            format!(
                                "Board outline cutouts #{ia} and #{ib} overlap or duplicate each other (use `outline --clear-cutouts` or re-import with `outline --from-kicad`)"
                            ),
                        )
                        .with_location(region.center())
                        .with_region(region)
                        .with_details(serde_json::json!({
                            "cutout_a": ia,
                            "cutout_b": ib,
                        })),
                    );
                }
            }
        }
        diags
    }

    pub fn net_connectivity(&self, net_name: &str) -> NetConnectivity {
        let Some(net_def) = self.find_net(net_name) else {
            return NetConnectivity {
                net: net_name.to_string(),
                total_pads: 0,
                placed_pads: 0,
                pad_clusters: Vec::new(),
                track_length_mm: 0.0,
                via_count: 0,
                total_routed_length_mm: 0.0,
                dangling_segment_ids: Vec::new(),
            };
        };

        let mut net_pads: Vec<WorldPad> = Vec::new();
        for comp in &self.components {
            for wp in self.component_world_pads(comp) {
                if wp.net.as_deref() == Some(net_name) {
                    net_pads.push(wp);
                }
            }
        }
        let placed_pads = net_pads.len();
        let mut total_pads = 0usize;
        let mut seen_pad_refs: BTreeSet<(&str, &str)> = BTreeSet::new();
        for pr in &net_def.pads {
            if !seen_pad_refs.insert((pr.component_path.as_str(), pr.pad_number.as_str())) {
                continue;
            }
            let comp_opt = self
                .find_component(&pr.component_path)
                .or_else(|| self.find_component(&pr.component_ref));
            match comp_opt {
                Some(comp) if comp.placement.is_some() => {
                    let count = net_pads
                        .iter()
                        .filter(|wp| {
                            wp.component_path == comp.path && wp.pad_number == pr.pad_number
                        })
                        .count();
                    total_pads += count.max(1);
                }
                Some(comp) => {
                    let fp_copper_count = self
                        .footprints
                        .get(&comp.footprint_id)
                        .map(|fp| {
                            fp.pads
                                .iter()
                                .filter(|p| {
                                    p.number == pr.pad_number
                                        && p.layers
                                            .iter()
                                            .any(|l| l == "*.Cu" || l.ends_with(".Cu"))
                                })
                                .count()
                        })
                        .unwrap_or(0);
                    total_pads += fp_copper_count.max(1);
                }
                None => {
                    total_pads += 1;
                }
            }
        }
        total_pads = total_pads.max(placed_pads);

        let segs: Vec<&TrackSegment> = self.tracks.iter().filter(|s| s.net == net_name).collect();
        let vias: Vec<&Via> = self.vias.iter().filter(|v| v.net == net_name).collect();
        let zones: Vec<&CopperZone> = self.zones.iter().filter(|z| z.net == net_name).collect();

        // Union-Find over:
        // [0 .. P) = net_pads
        // [P .. P + S) = segs
        // [P + S .. P + S + V) = vias
        // [P + S + V .. P + S + V + Z) = zones
        let p_len = net_pads.len();
        let s_len = segs.len();
        let v_len = vias.len();
        let z_len = zones.len();
        let total_nodes = p_len + s_len + v_len + z_len;
        let mut uf = DisjointSet::new(total_nodes);

        let touch_tol = 0.05;

        // 0. Pads <-> Pads (direct physical copper overlap, e.g. QFN exposed pad + embedded thermal vias)
        for i in 0..p_len {
            for j in (i + 1)..p_len {
                if net_pads[i].overlaps_copper(&net_pads[j]) {
                    uf.union(i, j);
                }
            }
        }

        // 1. Pads <-> Segments & Pads <-> Vias & Pads <-> Zones
        for (pi, pad) in net_pads.iter().enumerate() {
            for (si, seg) in segs.iter().enumerate() {
                if pad.copper_layers.contains(&seg.layer)
                    && pad.dist_to_segment(seg.start, seg.end) <= seg.width_mm * 0.5 + touch_tol
                {
                    uf.union(pi, p_len + si);
                }
            }
            for (vi, via) in vias.iter().enumerate() {
                if pad
                    .copper_layers
                    .iter()
                    .any(|l| self.via_spans_layer(via, l))
                    && pad.dist_to_point(via.at) <= via.diameter_mm * 0.5 + touch_tol
                {
                    uf.union(pi, p_len + s_len + vi);
                }
            }
            for (zi, zone) in zones.iter().enumerate() {
                if pad.copper_layers.contains(&zone.layer)
                    && point_in_polygon(pad.center, &zone.polygon)
                {
                    uf.union(pi, p_len + s_len + v_len + zi);
                }
            }
        }

        // 2. Segments <-> Segments (same layer, touching endpoints, T-junctions, or X-crossings)
        for i in 0..s_len {
            for j in (i + 1)..s_len {
                if segs[i].layer == segs[j].layer {
                    let tol = (segs[i].width_mm + segs[j].width_mm) * 0.5 + touch_tol;
                    if segment_to_segment_distance(
                        segs[i].start,
                        segs[i].end,
                        segs[j].start,
                        segs[j].end,
                    ) <= tol
                    {
                        uf.union(p_len + i, p_len + j);
                    }
                }
            }
        }

        // 3. Vias <-> Segments & Vias <-> Zones & Vias <-> Vias
        for (vi, via) in vias.iter().enumerate() {
            let v_node = p_len + s_len + vi;
            for (si, seg) in segs.iter().enumerate() {
                if self.via_spans_layer(via, &seg.layer) {
                    let tol = via.diameter_mm * 0.5 + seg.width_mm * 0.5 + touch_tol;
                    if point_to_segment_distance(via.at, seg.start, seg.end) <= tol {
                        uf.union(v_node, p_len + si);
                    }
                }
            }
            for (zi, zone) in zones.iter().enumerate() {
                if self.via_spans_layer(via, &zone.layer) && point_in_polygon(via.at, &zone.polygon)
                {
                    uf.union(v_node, p_len + s_len + v_len + zi);
                }
            }
            for (vj, other_via) in vias.iter().enumerate().skip(vi + 1) {
                if via.at.dist(other_via.at)
                    <= (via.diameter_mm + other_via.diameter_mm) * 0.5 + touch_tol
                {
                    uf.union(v_node, p_len + s_len + vj);
                }
            }
        }

        // 4. Segments <-> Zones
        for (si, seg) in segs.iter().enumerate() {
            for (zi, zone) in zones.iter().enumerate() {
                if seg.layer == zone.layer
                    && (point_in_polygon(seg.start, &zone.polygon)
                        || point_in_polygon(seg.end, &zone.polygon))
                {
                    uf.union(p_len + si, p_len + s_len + v_len + zi);
                }
            }
        }

        // Group placed pads by connected component deterministically (including duplicate pad numbers)
        let mut clusters_map: BTreeMap<usize, Vec<WorldPad>> = BTreeMap::new();
        for (pi, pad) in net_pads.iter().enumerate() {
            let root = uf.find(pi);
            clusters_map.entry(root).or_default().push(pad.clone());
        }
        let mut pad_clusters: Vec<Vec<WorldPad>> = clusters_map.into_values().collect();
        for cl in &mut pad_clusters {
            cl.sort_by(|a, b| {
                a.component_path
                    .cmp(&b.component_path)
                    .then_with(|| a.pad_number.cmp(&b.pad_number))
                    .then_with(|| a.center.u.total_cmp(&b.center.u))
                    .then_with(|| a.center.v.total_cmp(&b.center.v))
            });
        }
        pad_clusters.sort_by(|a, b| {
            a[0].component_path
                .cmp(&b[0].component_path)
                .then_with(|| a[0].pad_number.cmp(&b[0].pad_number))
                .then_with(|| a[0].center.u.total_cmp(&b[0].center.u))
                .then_with(|| a[0].center.v.total_cmp(&b[0].center.v))
        });

        // Dangling segments: endpoint touches neither another segment, nor a pad, nor a via, nor a zone
        let mut dangling_segment_ids = Vec::new();
        for (si, seg) in segs.iter().enumerate() {
            let mut endpoints_anchored = [false, false];
            for (ei, &ep) in [seg.start, seg.end].iter().enumerate() {
                if net_pads.iter().any(|p| {
                    p.touches_point_on_layer(ep, &seg.layer, seg.width_mm * 0.5 + touch_tol)
                }) {
                    endpoints_anchored[ei] = true;
                    continue;
                }
                if vias.iter().any(|v| {
                    self.via_spans_layer(v, &seg.layer)
                        && v.at.dist(ep) <= v.diameter_mm * 0.5 + seg.width_mm * 0.5 + touch_tol
                }) {
                    endpoints_anchored[ei] = true;
                    continue;
                }
                if zones
                    .iter()
                    .any(|z| z.layer == seg.layer && point_in_polygon(ep, &z.polygon))
                {
                    endpoints_anchored[ei] = true;
                    continue;
                }
                if segs.iter().enumerate().any(|(sj, other)| {
                    sj != si
                        && other.layer == seg.layer
                        && point_to_segment_distance(ep, other.start, other.end)
                            <= (seg.width_mm + other.width_mm) * 0.5 + touch_tol
                }) {
                    endpoints_anchored[ei] = true;
                }
            }
            if !endpoints_anchored[0] || !endpoints_anchored[1] {
                dangling_segment_ids.push(seg.id.clone());
            }
        }

        let track_length_mm: f64 = segs.iter().map(|s| s.length_mm()).sum();
        let via_count = vias.len();
        let total_routed_length_mm =
            round4(track_length_mm + (via_count as f64) * self.stackup.thickness_mm);

        NetConnectivity {
            net: net_name.to_string(),
            total_pads,
            placed_pads,
            pad_clusters,
            track_length_mm: round4(track_length_mm),
            via_count,
            total_routed_length_mm,
            dangling_segment_ids,
        }
    }

    pub fn via_spans_layer(&self, via: &Via, layer: &str) -> bool {
        let Some(i0) = self.stackup.layer_index(&via.layers.0) else {
            return via.layers.0 == layer || via.layers.1 == layer;
        };
        let Some(i1) = self.stackup.layer_index(&via.layers.1) else {
            return via.layers.0 == layer || via.layers.1 == layer;
        };
        let Some(il) = self.stackup.layer_index(layer) else {
            return false;
        };
        let lo = i0.min(i1);
        let hi = i0.max(i1);
        il >= lo && il <= hi
    }
}

fn parse_bracket_pattern(s: &str) -> Option<(&str, &str)> {
    let open = s.rfind('[')?;
    let close = s.strip_suffix(']')?;
    if open >= close.len() {
        return None;
    }
    Some((&s[..open], &close[open + 1..]))
}

fn parse_index_range(inside: &str) -> Option<(i64, i64)> {
    if let Some((a, b)) = inside.split_once("..=") {
        Some((a.trim().parse().ok()?, b.trim().parse().ok()?))
    } else if let Some((a, b)) = inside.split_once("..") {
        Some((a.trim().parse().ok()?, b.trim().parse().ok()?))
    } else {
        None
    }
}

struct DisjointSet {
    parent: Vec<usize>,
}

impl DisjointSet {
    fn new(n: usize) -> Self {
        Self {
            parent: (0..n).collect(),
        }
    }

    fn find(&mut self, mut x: usize) -> usize {
        while self.parent[x] != x {
            self.parent[x] = self.parent[self.parent[x]];
            x = self.parent[x];
        }
        x
    }

    fn union(&mut self, a: usize, b: usize) {
        let ra = self.find(a);
        let rb = self.find(b);
        if ra != rb {
            self.parent[rb] = ra;
        }
    }
}
