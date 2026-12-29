//! KiCad adapter crate for Kinection.
//!
//! Provides:
//! - [`sexpr`]: Complete KiCad S-expression parser and deterministic formatter.
//! - [`footprint`]: `fp-lib-table` resolution and `.kicad_mod` physical footprint parser.
//! - [`sync`]: Incremental UUID-matched synchronization from Kinema `FlatNetlistIR` JSON,
//!   `kinema.toml`, and fallback KiCad `.net` netlists.
//! - [`export`]: Deterministic KiCad 9/10 `.kicad_pcb`, `.kicad_pro`, and `.kicad_dru` exporter.
//! - [`drc`]: Headless `kicad-cli` DRC runner (mapping violations back to Board Frame `(u, v)`)
//!   and Gerber/drill/position fabrication exporter.

pub mod drc;
pub mod export;
pub mod footprint;
pub mod outline_import;
pub mod sexpr;
pub mod sync;

use kinection_model::Diagnostic;
use thiserror::Error;

pub use drc::{export_gerbers_and_fab, refill_kicad_zones, run_kicad_drc, DrcReport};
pub use export::{export_kicad_pcb, export_kicad_pro_and_dru, write_kicad_pcb};
pub use footprint::{
    parse_kicad_mod, resolve_footprint, resolve_footprint_path, FootprintSearchConfig,
};
pub use outline_import::import_outline_from_kicad_pcb;
pub use sexpr::{fmt_f64, format_sexpr, format_sexpr_compact, parse_sexpr, parse_sexprs, Sexpr};
pub use sync::{
    apply_kinema_toml, parse_kicad_netlist, parse_unit_mm, sync_board_from_ir,
    sync_board_from_netlist, FlatComponent, FlatComponentPad, FlatNet, FlatPadRef, KinemaIr,
    NearbyGroup, SyncReport,
};

#[derive(Debug, Error)]
pub enum KicadError {
    #[error("I/O error on '{path}': {source}")]
    Io {
        path: String,
        #[source]
        source: std::io::Error,
    },
    #[error("JSON parse/serialize error: {0}")]
    Json(#[from] serde_json::Error),
    #[error("TOML parse error: {0}")]
    Toml(#[from] toml::de::Error),
    #[error("S-expression parse error: {0}")]
    Sexpr(String),
    #[error("Invalid configuration or unit value: {0}")]
    InvalidValue(String),
    #[error("Footprint resolution failed ({} missing)", diagnostics.len())]
    FootprintResolution { diagnostics: Vec<Diagnostic> },
    #[error("kicad-cli execution failed: {0}")]
    KicadCli(String),
}

impl KicadError {
    pub fn io(path: impl Into<String>, source: std::io::Error) -> Self {
        Self::Io {
            path: path.into(),
            source,
        }
    }

    pub fn diagnostics(&self) -> &[Diagnostic] {
        match self {
            Self::FootprintResolution { diagnostics } => diagnostics,
            _ => &[],
        }
    }
}
