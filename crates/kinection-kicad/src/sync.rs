//! Incremental UUID-matched synchronization from Kinema `FlatNetlistIR` JSON,
//! `kinema.toml`, and fallback KiCad `.net` S-expression netlists.

use crate::footprint::{resolve_footprint, FootprintSearchConfig};
use crate::sexpr::{parse_sexpr, Sexpr};
use crate::KicadError;
use kinection_model::geom::{point_to_segment_distance, round4};
use kinection_model::{
    deterministic_uuid, BoardState, ComponentInstance, ComponentPadBinding, DesignRules,
    Diagnostic, DiffPairConstraint, FootprintDef, MaxLengthConstraint, NearbyConstraint, NetDef,
    NetRole, NetclassRule, PadRef, PlacementConstraint, SkewGroupConstraint,
};
use serde::de::{self, Deserializer, MapAccess, SeqAccess, Visitor};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::fmt;
use std::path::PathBuf;

fn default_top_module() -> String {
    "top".to_string()
}

/// Kinema `FlatNetlistIR` top-level JSON structure (`kinema ir --json`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct KinemaIr {
    #[serde(default = "default_top_module")]
    pub top_module: String,
    #[serde(default)]
    pub components: Vec<FlatComponent>,
    #[serde(default)]
    pub nets: Vec<FlatNet>,
    #[serde(default)]
    pub nearby_groups: Vec<NearbyGroup>,
    #[serde(default)]
    pub join_nodes: Vec<serde_json::Value>,
    #[serde(default)]
    pub diffpairs: Vec<IrDiffPair>,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct IrDiffPair {
    pub name: String,
    #[serde(alias = "pos_net")]
    pub positive_net: String,
    #[serde(alias = "neg_net")]
    pub negative_net: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FlatComponent {
    pub path: String,
    #[serde(default)]
    pub module_name: String,
    #[serde(default)]
    pub identity_key: Option<String>,
    #[serde(default)]
    pub uuid: String,
    pub refdes: String,
    #[serde(default)]
    pub prefix: Option<String>,
    #[serde(alias = "footprint_id")]
    pub footprint: String,
    #[serde(default)]
    pub mpn: Option<String>,
    #[serde(default, deserialize_with = "deserialize_opt_string_or_num")]
    pub value: Option<String>,
    #[serde(default)]
    pub dnp: bool,
    #[serde(default, deserialize_with = "deserialize_string_map")]
    pub properties: BTreeMap<String, String>,
    #[serde(default, deserialize_with = "deserialize_component_pads")]
    pub pads: Vec<FlatComponentPad>,
}

impl FlatComponent {
    /// Resolve display/equivalence value matching Kinema's `value.or(mpn).unwrap_or(module_name)`.
    pub fn resolved_value(&self) -> String {
        self.value
            .clone()
            .or_else(|| self.mpn.clone())
            .unwrap_or_else(|| {
                if !self.module_name.is_empty() {
                    self.module_name.clone()
                } else {
                    self.refdes.clone()
                }
            })
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct FlatComponentPad {
    #[serde(alias = "number", alias = "pad", alias = "pin")]
    pub pad_number: String,
    #[serde(default, alias = "port", alias = "name", alias = "pinfunction")]
    pub port_name: String,
    #[serde(
        default = "default_etype",
        alias = "pintype",
        alias = "electrical_type"
    )]
    pub etype: String,
    #[serde(default, alias = "net_name", alias = "wire")]
    pub net: Option<String>,
    #[serde(default)]
    pub decouple_required: bool,
}

fn default_etype() -> String {
    "passive".to_string()
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct FlatPadRef {
    #[serde(default, alias = "path", alias = "instance_path", alias = "component")]
    pub component_path: String,
    #[serde(default, alias = "refdes", alias = "ref")]
    pub component_ref: String,
    #[serde(alias = "pad", alias = "number", alias = "pin")]
    pub pad_number: String,
    #[serde(default, alias = "port", alias = "pinfunction")]
    pub port_name: String,
    #[serde(default, alias = "pintype", alias = "electrical_type")]
    pub etype: String,
    #[serde(default)]
    pub decouple_required: bool,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FlatNet {
    pub name: String,
    #[serde(default, deserialize_with = "deserialize_pad_refs")]
    pub pads: Vec<FlatPadRef>,
    #[serde(
        default,
        alias = "width_mm",
        deserialize_with = "deserialize_opt_string_or_num"
    )]
    pub width: Option<String>,
    #[serde(default, deserialize_with = "deserialize_opt_string_or_num")]
    pub current: Option<String>,
    #[serde(default)]
    pub netclass: Option<String>,
    #[serde(default, deserialize_with = "deserialize_opt_diffpair")]
    pub diffpair: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NearbyGroup {
    #[serde(default)]
    pub hub_wire: String,
    #[serde(default)]
    pub hub_path: String,
    #[serde(
        default,
        alias = "max_distance_mm",
        deserialize_with = "deserialize_opt_string_or_num"
    )]
    pub max_distance: Option<String>,
    #[serde(default)]
    pub members: Vec<String>,
    #[serde(default, deserialize_with = "deserialize_pad_refs")]
    pub pads: Vec<FlatPadRef>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SyncReport {
    pub top_module: String,
    pub added_components: Vec<String>,
    pub updated_components: Vec<String>,
    pub removed_components: Vec<String>,
    pub total_components: usize,
    pub total_nets: usize,
    pub stale_copper_nets: Vec<String>,
    pub diagnostics: Vec<Diagnostic>,
}

fn deserialize_string_map<'de, D>(deserializer: D) -> Result<BTreeMap<String, String>, D::Error>
where
    D: Deserializer<'de>,
{
    let raw: Option<BTreeMap<String, serde_json::Value>> = Option::deserialize(deserializer)?;
    let mut out = BTreeMap::new();
    for (k, v) in raw.unwrap_or_default() {
        let s = match v {
            serde_json::Value::Null => continue,
            serde_json::Value::String(s) => s,
            serde_json::Value::Bool(b) => b.to_string(),
            serde_json::Value::Number(n) => n.to_string(),
            other => other.to_string(),
        };
        out.insert(k, s);
    }
    Ok(out)
}

fn deserialize_opt_string_or_num<'de, D>(deserializer: D) -> Result<Option<String>, D::Error>
where
    D: Deserializer<'de>,
{
    let val: Option<serde_json::Value> = Option::deserialize(deserializer)?;
    match val {
        None | Some(serde_json::Value::Null) => Ok(None),
        Some(serde_json::Value::String(s)) => {
            let t = s.trim();
            if t.is_empty() {
                Ok(None)
            } else {
                Ok(Some(t.to_string()))
            }
        }
        Some(serde_json::Value::Number(n)) => Ok(Some(n.to_string())),
        Some(other) => Err(de::Error::custom(format!(
            "expected string or number, got {other}"
        ))),
    }
}

fn deserialize_opt_diffpair<'de, D>(deserializer: D) -> Result<Option<String>, D::Error>
where
    D: Deserializer<'de>,
{
    let val: Option<serde_json::Value> = Option::deserialize(deserializer)?;
    match val {
        None | Some(serde_json::Value::Null) => Ok(None),
        Some(serde_json::Value::Bool(false)) => Ok(None),
        Some(serde_json::Value::Bool(true)) => Ok(Some("true".to_string())),
        Some(serde_json::Value::String(s)) => {
            let t = s.trim();
            if t.is_empty() {
                Ok(None)
            } else {
                Ok(Some(t.to_string()))
            }
        }
        Some(serde_json::Value::Object(map)) => {
            for key in ["group", "name", "pair", "partner"] {
                if let Some(serde_json::Value::String(s)) = map.get(key) {
                    if !s.trim().is_empty() {
                        return Ok(Some(s.trim().to_string()));
                    }
                }
            }
            Ok(Some("true".to_string()))
        }
        Some(other) => Err(de::Error::custom(format!(
            "invalid diffpair attribute: {other}"
        ))),
    }
}

fn deserialize_component_pads<'de, D>(deserializer: D) -> Result<Vec<FlatComponentPad>, D::Error>
where
    D: Deserializer<'de>,
{
    struct PadsVisitor;

    impl<'de> Visitor<'de> for PadsVisitor {
        type Value = Vec<FlatComponentPad>;

        fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
            f.write_str("a sequence or map of component pads")
        }

        fn visit_unit<E>(self) -> Result<Self::Value, E> {
            Ok(Vec::new())
        }

        fn visit_none<E>(self) -> Result<Self::Value, E> {
            Ok(Vec::new())
        }

        fn visit_seq<A>(self, mut seq: A) -> Result<Self::Value, A::Error>
        where
            A: SeqAccess<'de>,
        {
            let mut out = Vec::new();
            while let Some(pad) = seq.next_element::<FlatComponentPad>()? {
                out.push(pad);
            }
            Ok(out)
        }

        fn visit_map<M>(self, mut map: M) -> Result<Self::Value, M::Error>
        where
            M: MapAccess<'de>,
        {
            let mut out = Vec::new();
            while let Some((pad_number, val)) = map.next_entry::<String, serde_json::Value>()? {
                match val {
                    serde_json::Value::Null => {
                        out.push(FlatComponentPad {
                            pad_number,
                            port_name: String::new(),
                            etype: default_etype(),
                            net: None,
                            decouple_required: false,
                        });
                    }
                    serde_json::Value::String(net_str) => {
                        out.push(FlatComponentPad {
                            pad_number,
                            port_name: String::new(),
                            etype: default_etype(),
                            net: if net_str.is_empty() {
                                None
                            } else {
                                Some(net_str)
                            },
                            decouple_required: false,
                        });
                    }
                    serde_json::Value::Object(mut obj) => {
                        obj.entry("pad_number")
                            .or_insert_with(|| serde_json::Value::String(pad_number.clone()));
                        let parsed: FlatComponentPad =
                            serde_json::from_value(serde_json::Value::Object(obj))
                                .map_err(de::Error::custom)?;
                        out.push(parsed);
                    }
                    other => {
                        return Err(de::Error::custom(format!(
                            "unexpected pad map value: {other}"
                        )));
                    }
                }
            }
            Ok(out)
        }
    }

    deserializer.deserialize_any(PadsVisitor)
}

fn deserialize_pad_refs<'de, D>(deserializer: D) -> Result<Vec<FlatPadRef>, D::Error>
where
    D: Deserializer<'de>,
{
    let raw: Option<Vec<serde_json::Value>> = Option::deserialize(deserializer)?;
    let mut out = Vec::new();
    for item in raw.unwrap_or_default() {
        match item {
            serde_json::Value::String(s) => {
                // Support shorthand `"PATH:PAD"` or `"PATH.PAD"`
                let (comp, pad) = s
                    .split_once(':')
                    .or_else(|| s.rsplit_once('.'))
                    .ok_or_else(|| {
                        de::Error::custom(format!(
                            "expected 'component.pad' or object pad ref, got '{s}'"
                        ))
                    })?;
                out.push(FlatPadRef {
                    component_path: comp.to_string(),
                    component_ref: String::new(),
                    pad_number: pad.to_string(),
                    port_name: String::new(),
                    etype: String::new(),
                    decouple_required: false,
                });
            }
            obj @ serde_json::Value::Object(_) => {
                let pr: FlatPadRef = serde_json::from_value(obj).map_err(de::Error::custom)?;
                out.push(pr);
            }
            other => {
                return Err(de::Error::custom(format!("invalid pad ref: {other}")));
            }
        }
    }
    Ok(out)
}

/// Parse a physical length value with optional unit (`"0.15mm"`, `"150um"`, `"6mil"`, `"0.1in"`, `"0.15"`) into `f64` mm.
pub fn parse_unit_mm(raw: &str) -> Result<f64, KicadError> {
    let s = raw.trim();
    if s.is_empty() {
        return Err(KicadError::InvalidValue("empty length string".to_string()));
    }

    // Split numeric prefix from unit suffix
    let split_idx = s
        .find(|c: char| {
            !(c.is_ascii_digit() || c == '.' || c == '-' || c == '+' || c == 'e' || c == 'E')
        })
        .unwrap_or(s.len());

    // Guard against scientific notation ambiguity only if `'e'` is followed by non-digit/sign
    let (num_part, unit_part) = if split_idx > 0
        && matches!(s.as_bytes().get(split_idx - 1), Some(b'e' | b'E'))
        && !s[split_idx..]
            .chars()
            .next()
            .is_some_and(|c| c.is_ascii_digit() || c == '+' || c == '-')
    {
        (&s[..split_idx - 1], &s[split_idx - 1..])
    } else {
        (&s[..split_idx], &s[split_idx..])
    };

    let val: f64 = num_part.trim().parse().map_err(|_| {
        KicadError::InvalidValue(format!("invalid numeric value in length '{raw}'"))
    })?;
    if !val.is_finite() || val < 0.0 {
        return Err(KicadError::InvalidValue(format!(
            "length must be finite and non-negative, got '{raw}'"
        )));
    }

    let unit = unit_part.trim().to_ascii_lowercase();
    let mm = match unit.as_str() {
        "" | "mm" => val,
        "um" | "µm" | "μm" => val * 1e-3,
        "nm" => val * 1e-6,
        "cm" => val * 10.0,
        "m" => val * 1000.0,
        "mil" | "mils" | "th" => val * 0.0254,
        "in" | "inch" | "inches" => val * 25.4,
        _ => {
            return Err(KicadError::InvalidValue(format!(
                "unsupported length unit '{unit}' in '{raw}' (expected mm, um, mil, in, cm)"
            )));
        }
    };
    Ok(round4(mm))
}

fn toml_val_to_mm(v: &toml::Value, field: &str) -> Result<f64, KicadError> {
    match v {
        toml::Value::Float(f) => {
            if !f.is_finite() || *f < 0.0 {
                return Err(KicadError::InvalidValue(format!(
                    "field '{field}' must be non-negative finite number"
                )));
            }
            Ok(round4(*f))
        }
        toml::Value::Integer(i) => {
            if *i < 0 {
                return Err(KicadError::InvalidValue(format!(
                    "field '{field}' must be non-negative"
                )));
            }
            Ok(round4(*i as f64))
        }
        toml::Value::String(s) => parse_unit_mm(s),
        other => Err(KicadError::InvalidValue(format!(
            "expected length string or number for '{field}', got {other}"
        ))),
    }
}

fn get_opt_mm(
    table: &toml::map::Map<String, toml::Value>,
    keys: &[&str],
) -> Result<Option<f64>, KicadError> {
    for &key in keys {
        if let Some(val) = table.get(key) {
            return Ok(Some(toml_val_to_mm(val, key)?));
        }
    }
    Ok(None)
}

#[derive(Debug, Clone)]
struct PendingLengthRule {
    name: String,
    netclass: Option<String>,
    nets: Vec<String>,
    exclude: Vec<String>,
    min_mm: Option<f64>,
    max_mm: Option<f64>,
}

#[derive(Debug, Clone)]
struct PendingSkewRule {
    name: String,
    netclass: Option<String>,
    nets: Vec<String>,
    exclude: Vec<String>,
    max_mm: f64,
}

#[derive(Debug, Clone)]
struct PendingDiffPairRule {
    name: String,
    pairs: Vec<String>,
    min_width_mm: Option<f64>,
    max_width_mm: Option<f64>,
    min_gap_mm: Option<f64>,
    max_gap_mm: Option<f64>,
    max_skew_mm: Option<f64>,
    pad_escape_mm: Option<f64>,
    max_uncoupled_mm: Option<f64>,
}

#[derive(Debug, Clone)]
struct ParsedKinemaToml {
    project_name: Option<String>,
    search: FootprintSearchConfig,
    rules_override: Option<DesignRules>,
    pending_lengths: Vec<PendingLengthRule>,
    pending_skews: Vec<PendingSkewRule>,
    pending_diffpairs: Vec<PendingDiffPairRule>,
}

/// Parse `kinema.toml` and apply `[project]`, `[rules]`, `[netclass.<name>]` to `board` and `[kicad]` to `search`.
pub fn apply_kinema_toml(
    board: &mut BoardState,
    toml_str: &str,
    search: &FootprintSearchConfig,
) -> Result<FootprintSearchConfig, KicadError> {
    let parsed = parse_kinema_toml_internal(&board.rules, toml_str, search)?;
    if let Some(name) = parsed.project_name {
        if board.project_name.is_empty() || board.project_name == "default" {
            board.project_name = name;
        }
    }
    if let Some(rules) = parsed.rules_override {
        board.rules = rules;
    }
    let known_dps: Vec<IrDiffPair> = board
        .rules
        .diffpairs
        .iter()
        .map(|d| IrDiffPair {
            name: d.name.clone(),
            positive_net: d.pos_net.clone(),
            negative_net: d.neg_net.clone(),
        })
        .collect();
    apply_pending_toml_rules(
        &board.nets,
        &known_dps,
        &parsed.pending_lengths,
        &parsed.pending_skews,
        &parsed.pending_diffpairs,
        &mut board.rules,
    );
    Ok(parsed.search)
}

fn parse_kinema_toml_internal(
    current_rules: &DesignRules,
    toml_str: &str,
    base_search: &FootprintSearchConfig,
) -> Result<ParsedKinemaToml, KicadError> {
    let doc: toml::Value = toml::from_str(toml_str)?;
    let root = doc.as_table().ok_or_else(|| {
        KicadError::InvalidValue("kinema.toml root must be a TOML table".to_string())
    })?;

    let project_name = root
        .get("project")
        .and_then(toml::Value::as_table)
        .and_then(|t| t.get("name").or_else(|| t.get("top")))
        .and_then(toml::Value::as_str)
        .map(str::to_string);

    let mut search = base_search.clone();
    if let Some(kicad_tbl) = root.get("kicad").and_then(toml::Value::as_table) {
        let resolve_rel = |p: &str| -> PathBuf {
            let pb = PathBuf::from(p);
            if pb.is_relative() {
                if let Some(proj) = &search.project_dir {
                    return proj.join(pb);
                }
            }
            pb
        };

        if search.fp_lib_table.is_none() {
            if let Some(s) = kicad_tbl.get("fp_lib_table").and_then(toml::Value::as_str) {
                if !s.trim().is_empty() {
                    search.fp_lib_table = Some(resolve_rel(s.trim()));
                }
            }
        }
        if search.kicad_config_dir.is_none() {
            if let Some(s) = kicad_tbl
                .get("kicad_config_dir")
                .or_else(|| kicad_tbl.get("config_dir"))
                .and_then(toml::Value::as_str)
            {
                if !s.trim().is_empty() {
                    search.kicad_config_dir = Some(resolve_rel(s.trim()));
                }
            }
        }
        if search.kicad_footprint_dir.is_none() {
            if let Some(s) = kicad_tbl
                .get("kicad_footprint_dir")
                .or_else(|| kicad_tbl.get("footprint_dir"))
                .and_then(toml::Value::as_str)
            {
                if !s.trim().is_empty() {
                    search.kicad_footprint_dir = Some(resolve_rel(s.trim()));
                }
            }
        }
        for key in ["search_paths", "footprint_paths", "library_paths"] {
            if let Some(arr) = kicad_tbl.get(key).and_then(toml::Value::as_array) {
                for entry in arr {
                    if let Some(s) = entry.as_str() {
                        if !s.trim().is_empty() {
                            let p = resolve_rel(s.trim());
                            if !search.search_paths.contains(&p) {
                                search.search_paths.push(p);
                            }
                        }
                    }
                }
            }
        }
    }

    let has_rules = root.contains_key("rules")
        || root.contains_key("netclass")
        || root.contains_key("netclasses");

    let mut pending_lengths: Vec<PendingLengthRule> = Vec::new();
    let mut pending_skews: Vec<PendingSkewRule> = Vec::new();
    let mut pending_diffpairs: Vec<PendingDiffPairRule> = Vec::new();

    let rules_override = if has_rules {
        let mut rules = current_rules.clone();

        if let Some(rt) = root.get("rules").and_then(toml::Value::as_table) {
            if let Some(preset) = rt.get("preset").and_then(toml::Value::as_str) {
                let saved_nc = rules.netclasses.clone();
                let saved_dp = rules.diffpairs.clone();
                let saved_ml = rules.max_lengths.clone();
                let saved_sg = rules.skew_groups.clone();
                rules = match preset.trim() {
                    "jlcpcb-2layer" => DesignRules::jlcpcb_2layer(),
                    "jlcpcb-4layer" => DesignRules::jlcpcb_4layer(),
                    "oshpark-2layer" => DesignRules::oshpark_2layer(),
                    "oshpark-4layer" => DesignRules::oshpark_4layer(),
                    other => {
                        let mut r = rules;
                        r.preset = Some(other.to_string());
                        r
                    }
                };
                rules.netclasses = saved_nc;
                rules.diffpairs = saved_dp;
                rules.max_lengths = saved_ml;
                rules.skew_groups = saved_sg;
            }

            if let Some(v) = get_opt_mm(rt, &["min_clearance", "min_clearance_mm"])? {
                rules.min_clearance_mm = v;
            }
            if let Some(v) = get_opt_mm(rt, &["min_track_width", "min_track_width_mm"])? {
                rules.min_track_width_mm = v;
            }
            if let Some(v) = get_opt_mm(
                rt,
                &["min_via_diameter", "min_via_diameter_mm", "min_via_size"],
            )? {
                rules.min_via_diameter_mm = v;
            }
            if let Some(v) = get_opt_mm(rt, &["min_via_drill", "min_via_drill_mm"])? {
                rules.min_via_drill_mm = v;
            }
            if let Some(v) = get_opt_mm(rt, &["min_hole_to_hole", "min_hole_to_hole_mm"])? {
                rules.min_hole_to_hole_mm = v;
            }
            if let Some(v) = get_opt_mm(
                rt,
                &[
                    "min_copper_edge_clearance",
                    "min_copper_edge_clearance_mm",
                    "edge_clearance",
                    "edge_clearance_mm",
                ],
            )? {
                rules.edge_clearance_mm = v;
            }
            if let Some(v) = get_opt_mm(rt, &["courtyard_clearance", "courtyard_clearance_mm"])? {
                rules.courtyard_clearance_mm = v;
            }
            if let Some(v) = get_opt_mm(
                rt,
                &[
                    "default_decouple_max",
                    "default_decouple_max_mm",
                    "decouple_max_distance",
                ],
            )? {
                rules.default_decouple_max_mm = v;
            }

            // Default netclass fields inside `[rules]`, `[rules.default]`, or `[rules.default_netclass]`
            apply_netclass_table(rt, &mut rules.default_netclass, true)?;
            if let Some(dnc) = rt.get("default").and_then(toml::Value::as_table) {
                apply_netclass_table(dnc, &mut rules.default_netclass, false)?;
            }
            if let Some(dnc) = rt.get("default_netclass").and_then(toml::Value::as_table) {
                apply_netclass_table(dnc, &mut rules.default_netclass, false)?;
            }

            // Kinema `[rules.length.<name>]` subtables
            if let Some(len_map) = rt.get("length").and_then(toml::Value::as_table) {
                for (rname, rval) in len_map {
                    let Some(t) = rval.as_table() else {
                        continue;
                    };
                    let netclass = t
                        .get("netclass")
                        .and_then(toml::Value::as_str)
                        .map(|s| s.trim().to_string())
                        .filter(|s| !s.is_empty());
                    let nets = get_str_list(t, "nets");
                    let exclude = get_str_list(t, "exclude");
                    let min_mm = get_opt_mm(t, &["min", "min_length", "min_length_mm"])?;
                    let max_mm = get_opt_mm(t, &["max", "max_length", "max_length_mm"])?;
                    if min_mm.is_some() || max_mm.is_some() {
                        pending_lengths.push(PendingLengthRule {
                            name: rname.clone(),
                            netclass,
                            nets,
                            exclude,
                            min_mm,
                            max_mm,
                        });
                    }
                }
            }

            // Kinema `[rules.skew.<name>]` subtables
            if let Some(skew_map) = rt.get("skew").and_then(toml::Value::as_table) {
                for (rname, rval) in skew_map {
                    let Some(t) = rval.as_table() else {
                        continue;
                    };
                    let netclass = t
                        .get("netclass")
                        .and_then(toml::Value::as_str)
                        .map(|s| s.trim().to_string())
                        .filter(|s| !s.is_empty());
                    let nets = get_str_list(t, "nets");
                    let exclude = get_str_list(t, "exclude");
                    if let Some(max_mm) = get_opt_mm(t, &["max", "max_skew", "max_skew_mm"])? {
                        pending_skews.push(PendingSkewRule {
                            name: rname.clone(),
                            netclass,
                            nets,
                            exclude,
                            max_mm,
                        });
                    }
                }
            }

            // Kinema `[rules.diffpair.<name>]` subtables
            if let Some(dp_map) = rt.get("diffpair").and_then(toml::Value::as_table) {
                for (rname, rval) in dp_map {
                    let Some(t) = rval.as_table() else {
                        continue;
                    };
                    let mut pairs = get_str_list(t, "pairs");
                    if let Some(single) = t.get("pair").and_then(toml::Value::as_str) {
                        let st = single.trim();
                        if !st.is_empty() && !pairs.iter().any(|p| p == st) {
                            pairs.insert(0, st.to_string());
                        }
                    }
                    pending_diffpairs.push(PendingDiffPairRule {
                        name: rname.clone(),
                        pairs,
                        min_width_mm: get_opt_mm(t, &["min_width", "min_width_mm"])?,
                        max_width_mm: get_opt_mm(t, &["max_width", "max_width_mm"])?,
                        min_gap_mm: get_opt_mm(t, &["min_gap", "min_gap_mm"])?,
                        max_gap_mm: get_opt_mm(t, &["max_gap", "max_gap_mm"])?,
                        max_skew_mm: get_opt_mm(t, &["max_skew", "max_skew_mm", "max"])?,
                        pad_escape_mm: get_opt_mm(t, &["pad_escape", "pad_escape_mm"])?,
                        max_uncoupled_mm: get_opt_mm(t, &["max_uncoupled", "max_uncoupled_mm"])?,
                    });
                }
            }

            // Optional legacy physical net constraint arrays in `[rules]`
            if let Some(arr) = rt.get("max_lengths").and_then(toml::Value::as_array) {
                for item in arr {
                    if let Some(t) = item.as_table() {
                        if let (Some(name), Some(nets), Some(max_len)) = (
                            t.get("name").and_then(toml::Value::as_str),
                            t.get("nets").and_then(toml::Value::as_array),
                            get_opt_mm(t, &["max_length", "max_length_mm", "max"])?,
                        ) {
                            let net_list: Vec<String> = nets
                                .iter()
                                .filter_map(toml::Value::as_str)
                                .map(str::to_string)
                                .collect();
                            let min_len = get_opt_mm(t, &["min_length", "min_length_mm", "min"])?;
                            rules.max_lengths.retain(|m| m.name != name);
                            rules.max_lengths.push(MaxLengthConstraint {
                                name: name.to_string(),
                                nets: net_list,
                                min_length_mm: min_len,
                                max_length_mm: max_len,
                            });
                        }
                    }
                }
            }
            if let Some(arr) = rt.get("skew_groups").and_then(toml::Value::as_array) {
                for item in arr {
                    if let Some(t) = item.as_table() {
                        if let (Some(name), Some(nets), Some(max_skew)) = (
                            t.get("name").and_then(toml::Value::as_str),
                            t.get("nets").and_then(toml::Value::as_array),
                            get_opt_mm(t, &["max_skew", "max_skew_mm", "max"])?,
                        ) {
                            let net_list: Vec<String> = nets
                                .iter()
                                .filter_map(toml::Value::as_str)
                                .map(str::to_string)
                                .collect();
                            rules.skew_groups.retain(|s| s.name != name);
                            rules.skew_groups.push(SkewGroupConstraint {
                                name: name.to_string(),
                                nets: net_list,
                                max_skew_mm: max_skew,
                            });
                        }
                    }
                }
            }
        }

        for section_key in ["netclass", "netclasses"] {
            if let Some(nc_map) = root.get(section_key).and_then(toml::Value::as_table) {
                for (nc_name, nc_val) in nc_map {
                    let Some(nc_tbl) = nc_val.as_table() else {
                        continue;
                    };
                    if nc_name.eq_ignore_ascii_case("default") {
                        apply_netclass_table(nc_tbl, &mut rules.default_netclass, false)?;
                    } else {
                        let mut nc_rule = rules
                            .netclasses
                            .get(nc_name)
                            .cloned()
                            .unwrap_or_else(|| rules.default_netclass.clone());
                        apply_netclass_table(nc_tbl, &mut nc_rule, false)?;
                        rules.netclasses.insert(nc_name.clone(), nc_rule);
                    }
                }
            }
        }

        Some(rules)
    } else {
        None
    };

    Ok(ParsedKinemaToml {
        project_name,
        search,
        rules_override,
        pending_lengths,
        pending_skews,
        pending_diffpairs,
    })
}

fn get_str_list(tbl: &toml::map::Map<String, toml::Value>, key: &str) -> Vec<String> {
    tbl.get(key)
        .and_then(toml::Value::as_array)
        .map(|arr| {
            arr.iter()
                .filter_map(toml::Value::as_str)
                .map(str::trim)
                .filter(|s| !s.is_empty())
                .map(str::to_string)
                .collect()
        })
        .unwrap_or_default()
}

fn apply_netclass_table(
    tbl: &toml::map::Map<String, toml::Value>,
    rule: &mut NetclassRule,
    prefixed_only_fallback: bool,
) -> Result<(), KicadError> {
    let clearance_keys: &[&str] = if prefixed_only_fallback {
        &[
            "default_clearance",
            "default_clearance_mm",
            "clearance",
            "clearance_mm",
        ]
    } else {
        &["clearance", "clearance_mm"]
    };
    let width_keys: &[&str] = if prefixed_only_fallback {
        &[
            "default_track_width",
            "default_track_width_mm",
            "track_width",
            "track_width_mm",
            "width",
        ]
    } else {
        &["track_width", "track_width_mm", "width"]
    };
    let via_d_keys: &[&str] = if prefixed_only_fallback {
        &[
            "default_via_diameter",
            "default_via_diameter_mm",
            "via_diameter",
            "via_diameter_mm",
            "via_size",
        ]
    } else {
        &["via_diameter", "via_diameter_mm", "via_size"]
    };
    let via_dr_keys: &[&str] = if prefixed_only_fallback {
        &[
            "default_via_drill",
            "default_via_drill_mm",
            "via_drill",
            "via_drill_mm",
        ]
    } else {
        &["via_drill", "via_drill_mm"]
    };

    if let Some(v) = get_opt_mm(tbl, clearance_keys)? {
        rule.clearance_mm = v;
    }
    if let Some(v) = get_opt_mm(tbl, width_keys)? {
        rule.track_width_mm = v;
    }
    if let Some(v) = get_opt_mm(
        tbl,
        &[
            "min_width",
            "min_width_mm",
            "min_track_width",
            "min_track_width_mm",
        ],
    )? {
        rule.min_width_mm = Some(v);
    }
    if let Some(v) = get_opt_mm(tbl, via_d_keys)? {
        rule.via_diameter_mm = v;
    }
    if let Some(v) = get_opt_mm(tbl, via_dr_keys)? {
        rule.via_drill_mm = v;
    }
    if let Some(v) = get_opt_mm(tbl, &["diff_pair_width", "diff_pair_width_mm"])? {
        rule.diff_pair_width_mm = Some(v);
    }
    if let Some(v) = get_opt_mm(tbl, &["diff_pair_gap", "diff_pair_gap_mm"])? {
        rule.diff_pair_gap_mm = Some(v);
    }
    Ok(())
}

/// Parse a fallback KiCad `.net` S-expression netlist into [`KinemaIr`].
pub fn parse_kicad_netlist(net_content: &str) -> Result<KinemaIr, KicadError> {
    let ast = parse_sexpr(net_content)?;
    if !ast.is_tagged("export") {
        return Err(KicadError::Sexpr(format!(
            "expected KiCad netlist '(export ...)', found '{:?}'",
            ast.head()
        )));
    }

    let top_module = ast
        .find_child("design")
        .and_then(|d| d.child_str("source"))
        .and_then(|src| {
            std::path::Path::new(src)
                .file_stem()
                .and_then(|s| s.to_str())
        })
        .filter(|s| !s.is_empty())
        .unwrap_or("top")
        .to_string();

    let mut components: Vec<FlatComponent> = Vec::new();
    let mut comp_idx_by_ref: HashMap<String, usize> = HashMap::new();

    if let Some(comps_node) = ast.find_child("components") {
        for comp_node in comps_node.children_tagged("comp") {
            let Some(refdes) = comp_node.child_str("ref").map(str::to_string) else {
                continue;
            };
            let value = comp_node
                .child_str("value")
                .map(str::trim)
                .filter(|s| !s.is_empty())
                .map(str::to_string);
            let footprint = comp_node.child_str("footprint").unwrap_or("").to_string();

            let uuid = comp_node
                .find_child("tstamps")
                .and_then(Sexpr::as_list)
                .and_then(|items| {
                    let parts: Vec<&str> =
                        items.iter().skip(1).filter_map(Sexpr::as_atom).collect();
                    if parts.is_empty() {
                        None
                    } else {
                        let joined = parts.join("/");
                        let trimmed = joined.trim_matches('/');
                        if trimmed.is_empty() {
                            None
                        } else {
                            Some(
                                trimmed
                                    .rsplit_once('/')
                                    .map_or(trimmed, |(_, last)| last)
                                    .to_string(),
                            )
                        }
                    }
                })
                .unwrap_or_else(|| deterministic_uuid(&["kicad-net-comp", &refdes]));

            let module_name = comp_node
                .find_child("libsource")
                .and_then(|ls| ls.child_str("part"))
                .unwrap_or(&refdes)
                .to_string();

            let mut mpn: Option<String> = None;
            let mut dnp = comp_node.find_child("dnp").is_some();
            let mut custom_path: Option<String> = None;
            let mut sheet_name: Option<String> = None;
            let mut properties: BTreeMap<String, String> = BTreeMap::new();

            if let Some(fields_node) = comp_node.find_child("fields") {
                for field in fields_node.children_tagged("field") {
                    let Some(fname) = field.child_str("name") else {
                        continue;
                    };
                    let fval = field
                        .as_list()
                        .and_then(|l| l.last())
                        .and_then(Sexpr::as_atom)
                        .unwrap_or("");
                    record_netlist_property(
                        fname,
                        fval,
                        &mut mpn,
                        &mut dnp,
                        &mut custom_path,
                        &mut sheet_name,
                        &mut properties,
                    );
                }
            }

            for prop in comp_node.children_tagged("property") {
                let Some(pname) = prop.child_str("name") else {
                    continue;
                };
                let pval = prop.child_str("value").unwrap_or("");
                record_netlist_property(
                    pname,
                    pval,
                    &mut mpn,
                    &mut dnp,
                    &mut custom_path,
                    &mut sheet_name,
                    &mut properties,
                );
            }

            let path = if let Some(cp) = custom_path {
                cp
            } else if let Some(sn) = sheet_name {
                let clean = sn.trim_matches('/').replace('/', ".");
                if clean.is_empty() || clean.eq_ignore_ascii_case("root") {
                    refdes.clone()
                } else {
                    format!("{clean}.{refdes}")
                }
            } else {
                refdes.clone()
            };

            let prefix: String = refdes
                .chars()
                .take_while(char::is_ascii_alphabetic)
                .collect();

            let idx = components.len();
            comp_idx_by_ref.insert(refdes.clone(), idx);
            components.push(FlatComponent {
                path,
                module_name,
                identity_key: None,
                uuid,
                refdes,
                prefix: if prefix.is_empty() {
                    None
                } else {
                    Some(prefix)
                },
                footprint,
                mpn,
                value,
                dnp,
                properties,
                pads: Vec::new(),
            });
        }
    }

    let mut nets: Vec<FlatNet> = Vec::new();
    if let Some(nets_node) = ast.find_child("nets") {
        for net_node in nets_node.children_tagged("net") {
            let Some(name) = net_node.child_str("name") else {
                continue;
            };
            if name.is_empty() {
                continue;
            }
            let netclass = net_node
                .child_str("class")
                .filter(|c| !c.is_empty() && !c.eq_ignore_ascii_case("default"))
                .map(str::to_string);

            let mut net_pads: Vec<FlatPadRef> = Vec::new();
            for node in net_node.children_tagged("node") {
                let (Some(cref), Some(pin)) = (node.child_str("ref"), node.child_str("pin")) else {
                    continue;
                };
                let port_name = node.child_str("pinfunction").unwrap_or("").to_string();
                let etype = node.child_str("pintype").unwrap_or("passive").to_string();
                let comp_path = comp_idx_by_ref
                    .get(cref)
                    .map(|&i| components[i].path.clone())
                    .unwrap_or_else(|| cref.to_string());

                net_pads.push(FlatPadRef {
                    component_path: comp_path,
                    component_ref: cref.to_string(),
                    pad_number: pin.to_string(),
                    port_name,
                    etype,
                    decouple_required: false,
                });
            }

            // Skip single-node `unconnected-(...)` dummy nets emitted by KiCad
            if name.starts_with("unconnected-(") && net_pads.len() <= 1 {
                continue;
            }

            for pr in &net_pads {
                if let Some(&cidx) = comp_idx_by_ref.get(&pr.component_ref) {
                    components[cidx].pads.push(FlatComponentPad {
                        pad_number: pr.pad_number.clone(),
                        port_name: pr.port_name.clone(),
                        etype: if pr.etype.is_empty() {
                            default_etype()
                        } else {
                            pr.etype.clone()
                        },
                        net: Some(name.to_string()),
                        decouple_required: false,
                    });
                }
            }

            nets.push(FlatNet {
                name: name.to_string(),
                pads: net_pads,
                width: None,
                current: None,
                netclass,
                diffpair: None,
            });
        }
    }

    Ok(KinemaIr {
        top_module,
        components,
        nets,
        nearby_groups: Vec::new(),
        join_nodes: Vec::new(),
        diffpairs: Vec::new(),
    })
}

fn record_netlist_property(
    name: &str,
    val: &str,
    mpn: &mut Option<String>,
    dnp: &mut bool,
    custom_path: &mut Option<String>,
    sheet_name: &mut Option<String>,
    properties: &mut BTreeMap<String, String>,
) {
    let trimmed = val.trim();
    if name.eq_ignore_ascii_case("mpn") {
        if !trimmed.is_empty() {
            *mpn = Some(trimmed.to_string());
        }
    } else if name.eq_ignore_ascii_case("dnp") {
        if matches!(
            trimmed.to_ascii_lowercase().as_str(),
            "1" | "true" | "yes" | "dnp"
        ) {
            *dnp = true;
        }
    } else if matches!(name, "KinemaPath" | "kinema_path") {
        if !trimmed.is_empty() {
            *custom_path = Some(trimmed.to_string());
        }
    } else if name == "Sheetname" {
        if !trimmed.is_empty() {
            *sheet_name = Some(trimmed.to_string());
        }
    } else if !matches!(
        name,
        "Sheetfile" | "ki_description" | "ki_keywords" | "ki_fp_filters"
    ) && !trimmed.is_empty()
    {
        properties.insert(name.to_string(), trimmed.to_string());
    }
}

/// Synchronize `board` directly from a KiCad `.net` netlist S-expression and optional `kinema.toml`.
pub fn sync_board_from_netlist(
    board: &mut BoardState,
    net_content: &str,
    kinema_toml: Option<&str>,
    search: &FootprintSearchConfig,
) -> Result<SyncReport, KicadError> {
    let ir = parse_kicad_netlist(net_content)?;
    sync_board_with_parsed_ir(board, ir, kinema_toml, search)
}

/// Synchronize `board` directly from Kinema `FlatNetlistIR` JSON and optional `kinema.toml`.
pub fn sync_board_from_ir(
    board: &mut BoardState,
    ir_json: &str,
    kinema_toml: Option<&str>,
    search: &FootprintSearchConfig,
) -> Result<SyncReport, KicadError> {
    let ir: KinemaIr = serde_json::from_str(ir_json)?;
    sync_board_with_parsed_ir(board, ir, kinema_toml, search)
}

fn sync_board_with_parsed_ir(
    board: &mut BoardState,
    ir: KinemaIr,
    kinema_toml: Option<&str>,
    search: &FootprintSearchConfig,
) -> Result<SyncReport, KicadError> {
    // 1. Parse optional `kinema.toml` into staging struct BEFORE mutating `board`.
    let staged_toml = match kinema_toml {
        Some(toml_str) if !toml_str.trim().is_empty() => {
            Some(parse_kinema_toml_internal(&board.rules, toml_str, search)?)
        }
        _ => None,
    };

    let effective_search = staged_toml.as_ref().map(|s| &s.search).unwrap_or(search);

    // 2. Atomically resolve every unique footprint in the IR BEFORE mutating `board`.
    let mut instances_by_fp: BTreeMap<String, Vec<String>> = BTreeMap::new();
    for comp in &ir.components {
        instances_by_fp
            .entry(comp.footprint.trim().to_string())
            .or_default()
            .push(comp.path.clone());
    }

    let mut resolved_footprints: BTreeMap<String, FootprintDef> = BTreeMap::new();
    let mut missing_diagnostics: Vec<Diagnostic> = Vec::new();

    for (fp_id, inst_paths) in &instances_by_fp {
        match resolve_footprint(fp_id, effective_search) {
            Ok(fp_def) => {
                resolved_footprints.insert(fp_id.clone(), fp_def);
            }
            Err(KicadError::FootprintResolution { diagnostics }) => {
                // Allow cached `board.footprints` as fallback ONLY if `search` has no matching file on disk.
                if !fp_id.is_empty() {
                    if let Some(cached) = board.footprints.get(fp_id) {
                        resolved_footprints.insert(fp_id.clone(), cached.clone());
                        continue;
                    }
                }
                for diag in diagnostics {
                    missing_diagnostics.push(diag.with_instances(inst_paths.clone()));
                }
            }
            Err(other) => return Err(other),
        }
    }

    if !missing_diagnostics.is_empty() {
        return Err(KicadError::FootprintResolution {
            diagnostics: missing_diagnostics,
        });
    }

    // 3. All footprints resolved! Now commit `kinema.toml` rules and resolved footprints.
    let mut pending_lengths = Vec::new();
    let mut pending_skews = Vec::new();
    let mut pending_diffpairs = Vec::new();
    if let Some(parsed) = staged_toml {
        if let Some(name) = parsed.project_name {
            if board.project_name.is_empty() || board.project_name == "default" {
                board.project_name = name;
            }
        }
        if let Some(rules) = parsed.rules_override {
            board.rules = rules;
        }
        pending_lengths = parsed.pending_lengths;
        pending_skews = parsed.pending_skews;
        pending_diffpairs = parsed.pending_diffpairs;
    } else if (board.project_name.is_empty() || board.project_name == "default")
        && !ir.top_module.is_empty()
    {
        board.project_name = ir.top_module.clone();
    }

    // Build lookup tables for components in the new IR (`path <-> refdes`).
    let mut path_by_refdes: HashMap<String, String> = HashMap::new();
    let mut refdes_by_path: HashMap<String, String> = HashMap::new();
    for comp in &ir.components {
        path_by_refdes.insert(comp.refdes.clone(), comp.path.clone());
        refdes_by_path.insert(comp.path.clone(), comp.refdes.clone());
    }

    // Normalize pad references in nets and build complete per-component pad bindings.
    // Key: `(component_path, pad_number)` -> `ComponentPadBinding`
    let mut comp_pads_map: HashMap<String, BTreeMap<String, ComponentPadBinding>> = HashMap::new();
    for comp in &ir.components {
        let entry = comp_pads_map.entry(comp.path.clone()).or_default();
        for p in &comp.pads {
            if p.pad_number.is_empty() {
                continue;
            }
            entry.insert(
                p.pad_number.clone(),
                ComponentPadBinding {
                    pad_number: p.pad_number.clone(),
                    port_name: p.port_name.clone(),
                    etype: if p.etype.is_empty() {
                        default_etype()
                    } else {
                        p.etype.clone()
                    },
                    net: p.net.clone(),
                    zone_connect: None,
                },
            );
        }
    }

    let resolve_pad_ref = |pr: &FlatPadRef| -> PadRef {
        let comp_path = if !pr.component_path.is_empty() {
            pr.component_path.clone()
        } else {
            path_by_refdes
                .get(&pr.component_ref)
                .cloned()
                .unwrap_or_else(|| pr.component_ref.clone())
        };
        let comp_ref = if !pr.component_ref.is_empty() {
            pr.component_ref.clone()
        } else {
            refdes_by_path
                .get(&comp_path)
                .cloned()
                .unwrap_or_else(|| comp_path.clone())
        };
        PadRef {
            component_path: comp_path,
            component_ref: comp_ref,
            pad_number: pr.pad_number.clone(),
            port_name: pr.port_name.clone(),
            etype: pr.etype.clone(),
        }
    };

    let mut parsed_nets_temp: Vec<(FlatNet, Vec<PadRef>, Option<f64>)> =
        Vec::with_capacity(ir.nets.len());
    for flat_net in &ir.nets {
        let width_mm = match &flat_net.width {
            Some(w_str) => Some(parse_unit_mm(w_str)?),
            None => None,
        };
        let mut net_pad_refs = Vec::with_capacity(flat_net.pads.len());
        for raw_pr in &flat_net.pads {
            let mut pr = resolve_pad_ref(raw_pr);
            if let Some(comp_map) = comp_pads_map.get_mut(&pr.component_path) {
                let binding =
                    comp_map
                        .entry(pr.pad_number.clone())
                        .or_insert_with(|| ComponentPadBinding {
                            pad_number: pr.pad_number.clone(),
                            port_name: pr.port_name.clone(),
                            etype: if pr.etype.is_empty() {
                                default_etype()
                            } else {
                                pr.etype.clone()
                            },
                            net: Some(flat_net.name.clone()),
                            zone_connect: None,
                        });
                binding.net = Some(flat_net.name.clone());
                if binding.port_name.is_empty() && !pr.port_name.is_empty() {
                    binding.port_name = pr.port_name.clone();
                } else if pr.port_name.is_empty() && !binding.port_name.is_empty() {
                    pr.port_name = binding.port_name.clone();
                }
                if (binding.etype.is_empty() || binding.etype == "passive") && !pr.etype.is_empty()
                {
                    binding.etype = pr.etype.clone();
                } else if pr.etype.is_empty() && !binding.etype.is_empty() {
                    pr.etype = binding.etype.clone();
                }
            }
            net_pad_refs.push(pr);
        }
        parsed_nets_temp.push((flat_net.clone(), net_pad_refs, width_mm));
    }

    // Precompute old world pads BEFORE updating `board.footprints` & `board.components`
    // so we can accurately detect unlocked copper touching pads whose footprint or net changed!
    let mut old_world_pads_by_uuid: HashMap<String, Vec<kinection_model::WorldPad>> =
        HashMap::new();
    for old_comp in &board.components {
        old_world_pads_by_uuid.insert(old_comp.uuid.clone(), board.component_world_pads(old_comp));
    }

    // Update footprint cache
    for (fp_id, fp_def) in resolved_footprints {
        board.footprints.insert(fp_id, fp_def);
    }

    // 4. Match components by `uuid`
    let mut old_by_uuid: HashMap<String, ComponentInstance> = board
        .components
        .drain(..)
        .map(|c| (c.uuid.clone(), c))
        .collect();

    let mut added_components: Vec<String> = Vec::new();
    let mut updated_components: Vec<String> = Vec::new();
    let mut removed_components: Vec<String> = Vec::new();
    let mut stale_copper_nets: BTreeSet<String> = BTreeSet::new();
    let mut renamed_paths: HashMap<String, String> = HashMap::new();
    let diagnostics: Vec<Diagnostic> = Vec::new();

    let touch_tol = 0.05;
    let mut new_components: Vec<ComponentInstance> = Vec::with_capacity(ir.components.len());

    for flat_comp in &ir.components {
        let comp_uuid = if flat_comp.uuid.trim().is_empty() {
            deterministic_uuid(&["ir-comp", &flat_comp.path])
        } else {
            flat_comp.uuid.trim().to_string()
        };
        let fp_id = flat_comp.footprint.trim().to_string();
        let resolved_val = flat_comp.resolved_value();
        let pads: Vec<ComponentPadBinding> = comp_pads_map
            .remove(&flat_comp.path)
            .map(|m| m.into_values().collect())
            .unwrap_or_default();

        if let Some(old_comp) = old_by_uuid.remove(&comp_uuid) {
            if old_comp.path != flat_comp.path {
                renamed_paths.insert(old_comp.path.clone(), flat_comp.path.clone());
            }

            let fp_changed = old_comp.footprint_id != fp_id;
            let mut old_pads_sorted = old_comp.pads.clone();
            old_pads_sorted.sort_by(|a, b| a.pad_number.cmp(&b.pad_number));

            let metadata_changed = old_comp.path != flat_comp.path
                || old_comp.module_name != flat_comp.module_name
                || old_comp.refdes != flat_comp.refdes
                || old_comp.value != resolved_val
                || fp_changed
                || old_comp.mpn != flat_comp.mpn
                || old_comp.dnp != flat_comp.dnp
                || old_comp.properties != flat_comp.properties
                || old_pads_sorted != pads;

            if metadata_changed {
                updated_components.push(flat_comp.path.clone());
            }

            // Detect stale unlocked copper if `footprint_id` changed or pad net assignment changed
            if let Some(old_wps) = old_world_pads_by_uuid.get(&comp_uuid) {
                for wp in old_wps {
                    if wp.pad_number.is_empty() {
                        continue;
                    }
                    let new_pad_net = pads
                        .iter()
                        .find(|p| p.pad_number == wp.pad_number)
                        .and_then(|p| p.net.as_deref());
                    let old_pad_net = old_comp.net_for_pad(&wp.pad_number);

                    if fp_changed || old_pad_net != new_pad_net {
                        let mut pad_touched_by_unlocked = false;
                        for seg in &board.tracks {
                            if seg.locked {
                                continue;
                            }
                            let hit = wp.touches_point_on_layer(
                                seg.start,
                                &seg.layer,
                                seg.width_mm * 0.5 + touch_tol,
                            ) || wp.touches_point_on_layer(
                                seg.end,
                                &seg.layer,
                                seg.width_mm * 0.5 + touch_tol,
                            ) || (wp.copper_layers.contains(&seg.layer)
                                && point_to_segment_distance(wp.center, seg.start, seg.end)
                                    <= wp.size_w.min(wp.size_h) * 0.5
                                        + seg.width_mm * 0.5
                                        + touch_tol);
                            if hit {
                                pad_touched_by_unlocked = true;
                                stale_copper_nets.insert(seg.net.clone());
                            }
                        }
                        for via in &board.vias {
                            if via.locked {
                                continue;
                            }
                            let hit = (wp.copper_layers.contains(&via.layers.0)
                                || wp.copper_layers.contains(&via.layers.1))
                                && wp.center.dist(via.at)
                                    <= wp.size_w.max(wp.size_h) * 0.5
                                        + via.diameter_mm * 0.5
                                        + touch_tol;
                            if hit {
                                pad_touched_by_unlocked = true;
                                stale_copper_nets.insert(via.net.clone());
                            }
                        }
                        if pad_touched_by_unlocked {
                            if let Some(on) = old_pad_net {
                                stale_copper_nets.insert(on.to_string());
                            }
                            if let Some(nn) = new_pad_net {
                                stale_copper_nets.insert(nn.to_string());
                            }
                        }
                    }
                }
            }

            new_components.push(ComponentInstance {
                uuid: comp_uuid,
                path: flat_comp.path.clone(),
                module_name: flat_comp.module_name.clone(),
                refdes: flat_comp.refdes.clone(),
                value: resolved_val,
                footprint_id: fp_id,
                mpn: flat_comp.mpn.clone(),
                dnp: flat_comp.dnp,
                properties: flat_comp.properties.clone(),
                pads,
                placement: old_comp.placement,
                constraint: old_comp.constraint,
                block_id: old_comp.block_id,
                silk: old_comp.silk,
            });
        } else {
            added_components.push(flat_comp.path.clone());
            new_components.push(ComponentInstance {
                uuid: comp_uuid,
                path: flat_comp.path.clone(),
                module_name: flat_comp.module_name.clone(),
                refdes: flat_comp.refdes.clone(),
                value: resolved_val,
                footprint_id: fp_id,
                mpn: flat_comp.mpn.clone(),
                dnp: flat_comp.dnp,
                properties: flat_comp.properties.clone(),
                pads,
                placement: None,
                constraint: PlacementConstraint::Free,
                block_id: None,
                silk: None,
            });
        }
    }

    let mut deleted_paths: BTreeSet<String> = BTreeSet::new();
    for (_, removed) in old_by_uuid {
        deleted_paths.insert(removed.path.clone());
        removed_components.push(removed.path);
    }

    board.components = new_components;

    // Update `board.blocks`: rename any moved paths and prune deleted component paths
    for block in board.blocks.values_mut() {
        for member in &mut block.members {
            if let Some(new_path) = renamed_paths.get(member) {
                *member = new_path.clone();
            }
        }
        block.members.retain(|m| !deleted_paths.contains(m));
    }

    // 5. Build `board.nets` preserving existing `NetRole` & `clearance_mm` overrides
    let old_nets_by_name: HashMap<String, NetDef> =
        board.nets.drain(..).map(|n| (n.name.clone(), n)).collect();

    let mut new_net_names: BTreeSet<String> = BTreeSet::new();
    let mut new_nets: Vec<NetDef> = Vec::with_capacity(parsed_nets_temp.len());

    for (flat_net, pad_refs, width_mm) in parsed_nets_temp {
        new_net_names.insert(flat_net.name.clone());
        let old_net = old_nets_by_name.get(&flat_net.name);
        let role = if let Some(prev) = old_net {
            prev.role
        } else {
            infer_net_role(
                &flat_net.name,
                width_mm,
                flat_net.netclass.as_deref(),
                &pad_refs,
                &board.rules,
            )
        };
        let clearance_mm = old_net.and_then(|prev| prev.clearance_mm);

        new_nets.push(NetDef {
            name: flat_net.name,
            width_mm,
            clearance_mm,
            current: flat_net.current,
            netclass: flat_net.netclass,
            diffpair: flat_net.diffpair,
            role,
            pads: pad_refs,
            zone_connect: None,
        });
    }

    board.nets = new_nets;

    // Remove unlocked tracks and vias on nets that no longer exist
    board
        .tracks
        .retain(|t| t.locked || new_net_names.contains(&t.net));
    board
        .vias
        .retain(|v| v.locked || new_net_names.contains(&v.net));

    // Auto-populate `board.rules.diffpairs` from explicit `ir.diffpairs` and net `diffpair` attributes,
    // then resolve `[rules.length.*]`, `[rules.skew.*]`, and `[rules.diffpair.*]` from `kinema.toml`.
    seed_diffpairs_from_ir(&ir.diffpairs, &board.nets, &mut board.rules);
    auto_populate_diffpairs(&board.nets, &mut board.rules);
    apply_pending_toml_rules(
        &board.nets,
        &ir.diffpairs,
        &pending_lengths,
        &pending_skews,
        &pending_diffpairs,
        &mut board.rules,
    );

    // 6. Populate `board.nearby_groups` preserving existing `max_distance_mm` overrides and
    //    normalizing Kinema wire-hub `NearbyGroup`s (`hub_path == top_module`) into pin-anchored constraints.
    let old_nearby_distances: HashMap<(String, String), Option<f64>> = board
        .nearby_groups
        .drain(..)
        .map(|g| ((g.hub_path, g.hub_wire), g.max_distance_mm))
        .collect();

    let default_decouple = board.rules.default_decouple_max_mm;
    let known_comp_paths: BTreeSet<&str> =
        board.components.iter().map(|c| c.path.as_str()).collect();
    let mut normalized_nearby: Vec<NearbyConstraint> = Vec::new();

    for ng in &ir.nearby_groups {
        let parsed_ir_max = match &ng.max_distance {
            Some(s) => Some(parse_unit_mm(s)?),
            None => None,
        };
        let hub_is_comp = known_comp_paths.contains(ng.hub_path.as_str())
            || board.find_component(&ng.hub_path).is_some();
        let members_are_comps = !ng.members.is_empty()
            && ng.members.iter().any(|m| {
                known_comp_paths.contains(m.as_str()) || board.find_component(m).is_some()
            });

        if hub_is_comp && members_are_comps {
            let max_distance_mm = parsed_ir_max
                .or_else(|| {
                    old_nearby_distances
                        .get(&(ng.hub_path.clone(), ng.hub_wire.clone()))
                        .copied()
                        .flatten()
                })
                .or(Some(default_decouple));
            normalized_nearby.push(NearbyConstraint {
                hub_wire: ng.hub_wire.clone(),
                hub_path: ng.hub_path.clone(),
                members: ng.members.clone(),
                pads: ng.pads.iter().map(&resolve_pad_ref).collect(),
                max_distance_mm,
            });
            continue;
        }

        let mut emitted_wire_hub = false;
        let resolved_pads: Vec<(PadRef, bool)> = ng
            .pads
            .iter()
            .map(|p| (resolve_pad_ref(p), p.decouple_required))
            .filter(|(pr, _)| known_comp_paths.contains(pr.component_path.as_str()))
            .collect();

        if resolved_pads.len() >= 2 {
            let mut anchor_indices: Vec<usize> = resolved_pads
                .iter()
                .enumerate()
                .filter(|(_, (_, req))| *req)
                .map(|(i, _)| i)
                .collect();
            if anchor_indices.is_empty() {
                anchor_indices = resolved_pads
                    .iter()
                    .enumerate()
                    .filter(|(_, (pr, _))| matches!(pr.etype.as_str(), "power_in" | "power_out"))
                    .map(|(i, _)| i)
                    .collect();
            }
            if anchor_indices.is_empty() {
                anchor_indices.push(0);
            }

            let non_anchor_pads: Vec<PadRef> = resolved_pads
                .iter()
                .enumerate()
                .filter(|(i, _)| !anchor_indices.contains(i))
                .map(|(_, (pr, _))| pr.clone())
                .collect();

            // Group anchor pads by hub component path so each hub IC gets an explicit pin-anchored constraint
            let mut anchors_by_comp: BTreeMap<String, Vec<PadRef>> = BTreeMap::new();
            for &ai in &anchor_indices {
                let pr = &resolved_pads[ai].0;
                anchors_by_comp
                    .entry(pr.component_path.clone())
                    .or_default()
                    .push(pr.clone());
            }

            for (hub_comp_path, hub_pads) in anchors_by_comp {
                let mut member_paths: Vec<String> = Vec::new();
                let mut group_pads: Vec<PadRef> = hub_pads;
                for np in &non_anchor_pads {
                    if np.component_path != hub_comp_path {
                        if !member_paths.contains(&np.component_path) {
                            member_paths.push(np.component_path.clone());
                        }
                        group_pads.push(np.clone());
                    }
                }
                if member_paths.is_empty() {
                    continue;
                }
                let max_distance_mm = parsed_ir_max
                    .or_else(|| {
                        old_nearby_distances
                            .get(&(hub_comp_path.clone(), ng.hub_wire.clone()))
                            .copied()
                            .flatten()
                    })
                    .or_else(|| {
                        old_nearby_distances
                            .get(&(ng.hub_path.clone(), ng.hub_wire.clone()))
                            .copied()
                            .flatten()
                    })
                    .or(Some(default_decouple));
                normalized_nearby.push(NearbyConstraint {
                    hub_wire: ng.hub_wire.clone(),
                    hub_path: hub_comp_path,
                    members: member_paths,
                    pads: group_pads,
                    max_distance_mm,
                });
                emitted_wire_hub = true;
            }
        }

        if !emitted_wire_hub {
            let max_distance_mm = parsed_ir_max
                .or_else(|| {
                    old_nearby_distances
                        .get(&(ng.hub_path.clone(), ng.hub_wire.clone()))
                        .copied()
                        .flatten()
                })
                .or(Some(default_decouple));
            normalized_nearby.push(NearbyConstraint {
                hub_wire: ng.hub_wire.clone(),
                hub_path: ng.hub_path.clone(),
                members: ng.members.clone(),
                pads: ng.pads.iter().map(&resolve_pad_ref).collect(),
                max_distance_mm,
            });
        }
    }
    board.nearby_groups = normalized_nearby;

    board.canonicalize();

    added_components.sort();
    updated_components.sort();
    removed_components.sort();
    let stale_copper_nets: Vec<String> = stale_copper_nets.into_iter().collect();

    Ok(SyncReport {
        top_module: ir.top_module,
        added_components,
        updated_components,
        removed_components,
        total_components: board.components.len(),
        total_nets: board.nets.len(),
        stale_copper_nets,
        diagnostics,
    })
}

fn infer_net_role(
    net_name: &str,
    width_mm: Option<f64>,
    netclass: Option<&str>,
    pads: &[PadRef],
    rules: &DesignRules,
) -> NetRole {
    let upper = net_name.trim().to_ascii_uppercase();
    let leaf = upper
        .rsplit_once(['.', '/'])
        .map_or(upper.as_str(), |(_, tail)| tail);
    let stripped = leaf.trim_start_matches('+');

    if matches!(upper.as_str(), "GND" | "AGND" | "PGND" | "DGND")
        || matches!(leaf, "GND" | "AGND" | "PGND" | "DGND")
    {
        return NetRole::Pour;
    }

    let default_width = rules.netclass_for(netclass).track_width_mm;
    if width_mm.is_some_and(|w| w > default_width + 1e-6) {
        return NetRole::Power;
    }

    if pads
        .iter()
        .any(|p| matches!(p.etype.as_str(), "power_in" | "power_out"))
    {
        return NetRole::Power;
    }

    if stripped.starts_with("VCC")
        || stripped.starts_with("VDD")
        || stripped.starts_with("VBUS")
        || stripped.starts_with("V3_")
        || stripped.starts_with("V5_")
        || upper.contains("5V")
        || upper.contains("3V3")
    {
        return NetRole::Power;
    }

    NetRole::Signal
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum DiffPolarity {
    Pos,
    Neg,
}

fn split_diffpair_stem_and_polarity(s: &str) -> Option<(String, DiffPolarity)> {
    let trimmed = s.trim();
    let upper = trimmed.to_ascii_uppercase();
    for (suffix, pol) in [
        ("_DP", DiffPolarity::Pos),
        ("_DM", DiffPolarity::Neg),
        ("_DN", DiffPolarity::Neg),
        ("_POS", DiffPolarity::Pos),
        ("_NEG", DiffPolarity::Neg),
        ("_P", DiffPolarity::Pos),
        ("_N", DiffPolarity::Neg),
        ("+", DiffPolarity::Pos),
        ("-", DiffPolarity::Neg),
    ] {
        if upper.ends_with(suffix) && trimmed.len() > suffix.len() {
            let stem = trimmed[..trimmed.len() - suffix.len()]
                .trim_end_matches('_')
                .to_string();
            if !stem.is_empty() {
                return Some((stem, pol));
            }
        }
    }
    None
}

fn order_pos_neg_nets(net_a: &str, attr_a: &str, net_b: &str, attr_b: &str) -> (String, String) {
    let pol_a = split_diffpair_stem_and_polarity(net_a)
        .map(|(_, p)| p)
        .or_else(|| split_diffpair_stem_and_polarity(attr_a).map(|(_, p)| p))
        .or_else(|| match attr_a.trim().to_ascii_uppercase().as_str() {
            "P" | "+" | "POS" | "DP" => Some(DiffPolarity::Pos),
            "N" | "-" | "NEG" | "DM" | "DN" => Some(DiffPolarity::Neg),
            _ => None,
        });
    let pol_b = split_diffpair_stem_and_polarity(net_b)
        .map(|(_, p)| p)
        .or_else(|| split_diffpair_stem_and_polarity(attr_b).map(|(_, p)| p))
        .or_else(|| match attr_b.trim().to_ascii_uppercase().as_str() {
            "P" | "+" | "POS" | "DP" => Some(DiffPolarity::Pos),
            "N" | "-" | "NEG" | "DM" | "DN" => Some(DiffPolarity::Neg),
            _ => None,
        });

    match (pol_a, pol_b) {
        (Some(DiffPolarity::Neg), _) | (_, Some(DiffPolarity::Pos))
            if pol_a != Some(DiffPolarity::Pos) =>
        {
            (net_b.to_string(), net_a.to_string())
        }
        (Some(DiffPolarity::Pos), _) | (_, Some(DiffPolarity::Neg)) => {
            (net_a.to_string(), net_b.to_string())
        }
        _ => {
            if net_a <= net_b {
                (net_a.to_string(), net_b.to_string())
            } else {
                (net_b.to_string(), net_a.to_string())
            }
        }
    }
}

fn auto_populate_diffpairs(nets: &[NetDef], rules: &mut DesignRules) {
    let nets_by_name: HashMap<&str, &NetDef> = nets.iter().map(|n| (n.name.as_str(), n)).collect();
    let mut paired_nets: BTreeSet<String> = BTreeSet::new();
    for existing in &rules.diffpairs {
        paired_nets.insert(existing.pos_net.clone());
        paired_nets.insert(existing.neg_net.clone());
    }

    let mut candidate_pairs: Vec<(String, String, String)> = Vec::new(); // (group_name, pos_net, neg_net)

    // Pass 1: Partner net name directly in `net.diffpair` (e.g. `USB_P` -> `diffpair: "USB_N"`)
    for net in nets {
        if paired_nets.contains(&net.name) {
            continue;
        }
        let Some(dp_attr) = net.diffpair.as_deref() else {
            continue;
        };
        if dp_attr != net.name {
            if let Some(partner) = nets_by_name.get(dp_attr) {
                if !paired_nets.contains(&partner.name) {
                    let (pos, neg) = order_pos_neg_nets(
                        &net.name,
                        dp_attr,
                        &partner.name,
                        partner.diffpair.as_deref().unwrap_or(""),
                    );
                    let group_name = split_diffpair_stem_and_polarity(&pos)
                        .map(|(s, _)| s)
                        .unwrap_or_else(|| format!("{pos}_{neg}"));
                    paired_nets.insert(pos.clone());
                    paired_nets.insert(neg.clone());
                    candidate_pairs.push((group_name, pos, neg));
                }
            }
        }
    }

    // Pass 2: Shared `diffpair` group name (e.g. both `USB_DP` and `USB_DM` have `diffpair: "USB"`)
    let mut by_exact_attr: BTreeMap<&str, Vec<&NetDef>> = BTreeMap::new();
    for net in nets {
        if paired_nets.contains(&net.name) {
            continue;
        }
        if let Some(dp_attr) = net.diffpair.as_deref() {
            if !matches!(
                dp_attr.trim().to_ascii_lowercase().as_str(),
                "true" | "yes" | "1" | "p" | "n" | "+" | "-" | "pos" | "neg"
            ) {
                by_exact_attr.entry(dp_attr).or_default().push(net);
            }
        }
    }
    for (group_attr, group_nets) in by_exact_attr {
        if group_nets.len() == 2 {
            let a = group_nets[0];
            let b = group_nets[1];
            let (pos, neg) = order_pos_neg_nets(&a.name, group_attr, &b.name, group_attr);
            paired_nets.insert(pos.clone());
            paired_nets.insert(neg.clone());
            candidate_pairs.push((group_attr.to_string(), pos, neg));
        }
    }

    // Pass 3: Complementary `_P`/`_N` (`+`/`-`, `_DP`/`_DM`) stems on `diffpair` attribute OR net name
    let mut by_stem: BTreeMap<String, Vec<(&NetDef, DiffPolarity)>> = BTreeMap::new();
    for net in nets {
        if paired_nets.contains(&net.name) {
            continue;
        }
        let Some(dp_attr) = net.diffpair.as_deref() else {
            continue;
        };
        if let Some((stem, pol)) = split_diffpair_stem_and_polarity(dp_attr)
            .or_else(|| split_diffpair_stem_and_polarity(&net.name))
        {
            by_stem.entry(stem).or_default().push((net, pol));
        }
    }
    for (stem, members) in by_stem {
        let pos_opt = members.iter().find(|(_, p)| *p == DiffPolarity::Pos);
        let neg_opt = members.iter().find(|(_, p)| *p == DiffPolarity::Neg);
        if let (Some((pos_net, _)), Some((neg_net, _))) = (pos_opt, neg_opt) {
            if pos_net.name != neg_net.name {
                paired_nets.insert(pos_net.name.clone());
                paired_nets.insert(neg_net.name.clone());
                candidate_pairs.push((stem, pos_net.name.clone(), neg_net.name.clone()));
            }
        }
    }

    for (group_name, pos_net, neg_net) in candidate_pairs {
        let nc = nets_by_name
            .get(pos_net.as_str())
            .and_then(|n| n.netclass.as_deref());
        let nc_rule = rules.netclass_for(nc);
        let width_mm = nets_by_name
            .get(pos_net.as_str())
            .and_then(|n| n.width_mm)
            .or(nc_rule.diff_pair_width_mm)
            .unwrap_or(nc_rule.track_width_mm);
        let gap_mm = nc_rule.diff_pair_gap_mm.unwrap_or(nc_rule.clearance_mm);

        rules.diffpairs.push(DiffPairConstraint {
            name: group_name,
            pos_net,
            neg_net,
            width_mm: round4(width_mm),
            gap_mm: round4(gap_mm),
            max_skew_mm: 0.5,
            min_width_mm: None,
            max_width_mm: None,
            min_gap_mm: None,
            max_gap_mm: None,
            pad_escape_mm: None,
            max_uncoupled_mm: None,
        });
    }
}

fn seed_diffpairs_from_ir(ir_dps: &[IrDiffPair], nets: &[NetDef], rules: &mut DesignRules) {
    let nets_by_name: HashMap<&str, &NetDef> = nets.iter().map(|n| (n.name.as_str(), n)).collect();
    for dp in ir_dps {
        if let Some(existing) = rules.diffpairs.iter_mut().find(|e| {
            (e.pos_net == dp.positive_net && e.neg_net == dp.negative_net)
                || (e.pos_net == dp.negative_net && e.neg_net == dp.positive_net)
                || e.name == dp.name
        }) {
            existing.name = dp.name.clone();
            existing.pos_net = dp.positive_net.clone();
            existing.neg_net = dp.negative_net.clone();
            continue;
        }
        let nc = nets_by_name
            .get(dp.positive_net.as_str())
            .and_then(|n| n.netclass.as_deref());
        let nc_rule = rules.netclass_for(nc);
        let width_mm = nets_by_name
            .get(dp.positive_net.as_str())
            .and_then(|n| n.width_mm)
            .or(nc_rule.diff_pair_width_mm)
            .unwrap_or(nc_rule.track_width_mm);
        let gap_mm = nc_rule.diff_pair_gap_mm.unwrap_or(nc_rule.clearance_mm);
        rules.diffpairs.push(DiffPairConstraint {
            name: dp.name.clone(),
            pos_net: dp.positive_net.clone(),
            neg_net: dp.negative_net.clone(),
            width_mm: round4(width_mm),
            gap_mm: round4(gap_mm),
            max_skew_mm: 0.5,
            min_width_mm: None,
            max_width_mm: None,
            min_gap_mm: None,
            max_gap_mm: None,
            pad_escape_mm: None,
            max_uncoupled_mm: None,
        });
    }
}

/// Strip a differential polarity suffix (`_P`, `_N`, `P`, `N`, `+`, `-`) from a net name.
fn diffpair_net_stem(net: &str) -> &str {
    for suf in ["_P", "_N", "_p", "_n", "+", "-"] {
        if let Some(s) = net.strip_suffix(suf) {
            return s;
        }
    }
    net
}

/// Returns true when a `kinema.toml` `pair`/`pairs` selector (possibly hierarchically scoped,
/// e.g. `MCU.RP_USB_D`) refers to the diffpair `name` whose nets are `pos_net`/`neg_net`.
///
/// Kinema IR emits unscoped diffpair names (`RP_USB_D`) with scoped nets (`MCU.RP_USB_D_P`),
/// while `kinema.toml` may scope the selector by module path, so match in both directions and
/// against the scoped net stem.
fn diffpair_matches_selector(name: &str, pos_net: &str, neg_net: &str, sel: &str) -> bool {
    let sel = sel.trim();
    if sel.is_empty() {
        return false;
    }
    if name == sel || name.ends_with(&format!(".{sel}")) {
        return true;
    }
    if let Some(scope) = sel.strip_suffix(&format!(".{name}")) {
        let prefix = format!("{scope}.");
        if pos_net.starts_with(&prefix) || neg_net.starts_with(&prefix) {
            return true;
        }
    }
    let pos_stem = diffpair_net_stem(pos_net);
    let neg_stem = diffpair_net_stem(neg_net);
    pos_stem == sel || (neg_stem == sel && pos_stem == neg_stem)
}

fn apply_pending_toml_rules(
    nets: &[NetDef],
    ir_dps: &[IrDiffPair],
    pending_lengths: &[PendingLengthRule],
    pending_skews: &[PendingSkewRule],
    pending_diffpairs: &[PendingDiffPairRule],
    rules: &mut DesignRules,
) {
    let select_by_class_and_list =
        |netclass: &Option<String>, explicit: &[String], exclude: &[String]| -> Vec<String> {
            let ex_set: BTreeSet<&str> = exclude.iter().map(String::as_str).collect();
            let mut sel = BTreeSet::new();
            if let Some(nc) = netclass {
                for n in nets {
                    if n.netclass.as_deref() == Some(nc.as_str()) {
                        sel.insert(n.name.clone());
                    }
                }
            }
            for en in explicit {
                sel.insert(en.clone());
            }
            for ex in ex_set {
                sel.remove(ex);
            }
            sel.into_iter().collect()
        };

    for pl in pending_lengths {
        let selected = select_by_class_and_list(&pl.netclass, &pl.nets, &pl.exclude);
        let target_nets = if !selected.is_empty() {
            selected
        } else {
            pl.nets.clone()
        };
        if target_nets.is_empty() {
            continue;
        }
        rules.max_lengths.retain(|m| m.name != pl.name);
        rules.max_lengths.push(MaxLengthConstraint {
            name: pl.name.clone(),
            nets: target_nets,
            min_length_mm: pl.min_mm,
            max_length_mm: pl.max_mm.unwrap_or(1_000_000.0),
        });
    }

    for ps in pending_skews {
        let selected = select_by_class_and_list(&ps.netclass, &ps.nets, &ps.exclude);
        let target_nets = if !selected.is_empty() {
            selected
        } else {
            ps.nets.clone()
        };
        if target_nets.is_empty() {
            continue;
        }
        rules.skew_groups.retain(|s| s.name != ps.name);
        rules.skew_groups.push(SkewGroupConstraint {
            name: ps.name.clone(),
            nets: target_nets,
            max_skew_mm: ps.max_mm,
        });
    }

    for pd in pending_diffpairs {
        let target_pairs: Vec<String> = if pd.pairs.is_empty() {
            vec![pd.name.clone()]
        } else {
            pd.pairs.clone()
        };
        for pair_sel in target_pairs {
            // Find matching DiffPairConstraint by name, IR diffpair name, or stem match
            let ir_match = ir_dps.iter().find(|d| {
                diffpair_matches_selector(&d.name, &d.positive_net, &d.negative_net, &pair_sel)
            });
            let mut idx_opt = rules.diffpairs.iter().position(|dp| {
                diffpair_matches_selector(&dp.name, &dp.pos_net, &dp.neg_net, &pair_sel)
                    || ir_match.is_some_and(|im| {
                        dp.pos_net == im.positive_net && dp.neg_net == im.negative_net
                    })
            });

            if idx_opt.is_none() {
                if let Some(im) = ir_match {
                    let w = rules.default_netclass.track_width_mm;
                    let g = rules
                        .default_netclass
                        .diff_pair_gap_mm
                        .unwrap_or(rules.default_netclass.clearance_mm);
                    rules.diffpairs.push(DiffPairConstraint {
                        name: im.name.clone(),
                        pos_net: im.positive_net.clone(),
                        neg_net: im.negative_net.clone(),
                        width_mm: w,
                        gap_mm: g,
                        max_skew_mm: 0.5,
                        min_width_mm: None,
                        max_width_mm: None,
                        min_gap_mm: None,
                        max_gap_mm: None,
                        pad_escape_mm: None,
                        max_uncoupled_mm: None,
                    });
                    idx_opt = Some(rules.diffpairs.len() - 1);
                }
            }

            if let Some(idx) = idx_opt {
                let dp = &mut rules.diffpairs[idx];
                if let Some(lo) = pd.min_width_mm {
                    dp.min_width_mm = Some(lo);
                    if dp.width_mm < lo {
                        dp.width_mm = round4(lo);
                    }
                }
                if let Some(hi) = pd.max_width_mm {
                    dp.max_width_mm = Some(hi);
                    if dp.width_mm > hi {
                        dp.width_mm = round4(hi);
                    }
                }
                if let Some(lo) = pd.min_gap_mm {
                    dp.min_gap_mm = Some(lo);
                    if dp.gap_mm < lo {
                        dp.gap_mm = round4(lo);
                    }
                }
                if let Some(hi) = pd.max_gap_mm {
                    dp.max_gap_mm = Some(hi);
                    if dp.gap_mm > hi {
                        dp.gap_mm = round4(hi);
                    }
                }
                if let Some(sk) = pd.max_skew_mm {
                    dp.max_skew_mm = round4(sk);
                }
                if let Some(pe) = pd.pad_escape_mm {
                    dp.pad_escape_mm = Some(pe);
                }
                if let Some(mu) = pd.max_uncoupled_mm {
                    dp.max_uncoupled_mm = Some(mu);
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_scoped_diffpair_selector_matches_unscoped_ir_name() {
        // Issue #8: kinema.toml `pair = "MCU.RP_USB_D"` vs IR name "RP_USB_D" with scoped nets.
        assert!(diffpair_matches_selector(
            "RP_USB_D",
            "MCU.RP_USB_D_P",
            "MCU.RP_USB_D_N",
            "MCU.RP_USB_D"
        ));
        assert!(diffpair_matches_selector(
            "RP_USB_D",
            "MCU.RP_USB_D_P",
            "MCU.RP_USB_D_N",
            "RP_USB_D"
        ));
        assert!(diffpair_matches_selector(
            "MCU.RP_USB_D",
            "MCU.RP_USB_D_P",
            "MCU.RP_USB_D_N",
            "RP_USB_D"
        ));
        // Wrong scope must not match.
        assert!(!diffpair_matches_selector(
            "RP_USB_D",
            "MCU.RP_USB_D_P",
            "MCU.RP_USB_D_N",
            "HUB.RP_USB_D"
        ));

        let nets: Vec<NetDef> = Vec::new();
        let ir = vec![IrDiffPair {
            name: "RP_USB_D".into(),
            positive_net: "MCU.RP_USB_D_P".into(),
            negative_net: "MCU.RP_USB_D_N".into(),
        }];
        let mut rules = DesignRules::jlcpcb_2layer();
        seed_diffpairs_from_ir(&ir, &nets, &mut rules);
        let pending = vec![PendingDiffPairRule {
            name: "usb".into(),
            pairs: vec!["MCU.RP_USB_D".into()],
            min_width_mm: None,
            max_width_mm: None,
            min_gap_mm: Some(0.17),
            max_gap_mm: None,
            max_skew_mm: Some(0.1),
            pad_escape_mm: None,
            max_uncoupled_mm: None,
        }];
        apply_pending_toml_rules(&nets, &ir, &[], &[], &pending, &mut rules);
        assert_eq!(rules.diffpairs.len(), 1);
        assert!((rules.diffpairs[0].max_skew_mm - 0.1).abs() < 1e-9);
        assert_eq!(rules.diffpairs[0].min_gap_mm, Some(0.17));
    }
    #[test]
    fn test_parse_unit_mm_conversions() {
        assert_eq!(parse_unit_mm("0.15mm").unwrap(), 0.15);
        assert_eq!(parse_unit_mm("150um").unwrap(), 0.15);
        assert_eq!(parse_unit_mm("6mil").unwrap(), 0.1524);
        assert_eq!(parse_unit_mm("0.1in").unwrap(), 2.54);
        assert_eq!(parse_unit_mm("0.2").unwrap(), 0.2);
        assert!(parse_unit_mm("-0.1mm").is_err());
        assert!(parse_unit_mm("10foo").is_err());
    }

    #[test]
    fn test_parse_kicad_netlist_fallback() {
        let net = r#"(export (version "E")
            (design (source "/tmp/demo_top.kicad_sch"))
            (components
                (comp (ref "R1")
                    (value "1k")
                    (footprint "Resistor_SMD:R_0402_1005Metric")
                    (property (name "MPN") (value "RC0402-1K"))
                    (tstamps "11111111-2222-3333-4444-555555555555")
                )
                (comp (ref "R2")
                    (value "1k")
                    (footprint "Resistor_SMD:R_0402_1005Metric")
                    (property (name "dnp") (value "true"))
                    (tstamps "66666666-7777-8888-9999-aaaaaaaaaaaa")
                )
            )
            (nets
                (net (code "1") (name "GND")
                    (node (ref "R1") (pin "2") (pinfunction "2") (pintype "passive"))
                    (node (ref "R2") (pin "2") (pinfunction "2") (pintype "passive"))
                )
                (net (code "2") (name "VCC_3V3") (class "Power")
                    (node (ref "R1") (pin "1") (pinfunction "1") (pintype "power_in"))
                )
                (net (code "3") (name "unconnected-(R2-Pad1)")
                    (node (ref "R2") (pin "1") (pinfunction "1") (pintype "passive"))
                )
            )
        )"#;

        let ir = parse_kicad_netlist(net).expect("parse kicad .net");
        assert_eq!(ir.top_module, "demo_top");
        assert_eq!(ir.components.len(), 2);
        assert_eq!(ir.components[0].mpn.as_deref(), Some("RC0402-1K"));
        assert!(ir.components[1].dnp);
        assert_eq!(ir.nets.len(), 2);
        assert_eq!(ir.nets[1].netclass.as_deref(), Some("Power"));
    }
}
