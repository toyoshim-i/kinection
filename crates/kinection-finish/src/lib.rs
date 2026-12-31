//! Copper pours, flooded island analysis & stitching vias, dangling copper cleanup,
//! collision-free silkscreen layout, and pure-Rust SVG/PNG rendering.

pub mod audit;
pub mod cleanup;
pub mod pour;
pub mod render;
pub mod silk;

pub use audit::{
    audit_board, AuditReport, AuditSummary, Bend90Finding, DiffPairAudit, DiffPairCrossing,
    ParallelAggressor, PourIslandAlert, ReturnPathEntry,
};
pub use cleanup::{cleanup_copper, CleanupReport};
pub use pour::{
    apply_copper_pour, prune_unanchored_stitch_vias, PourConfig, PourIslandInfo, PourReport,
    StarvedThermalPad,
};
pub use render::{render_board, HighlightBox, RenderOptions, RenderedBoard};
pub use silk::{
    auto_place_silkscreen, auto_place_silkscreen_with_options, set_silkscreen,
    set_silkscreen_with_size, SilkOptions, SilkReport,
};

use kinection_model::{codes, Diagnostic};
use thiserror::Error;

/// Structured errors returned by finishing, silkscreen, and rendering operations.
#[derive(Debug, Error)]
pub enum FinishError {
    #[error("[{}] Net '{net}' does not exist in BoardState", codes::NET_NOT_FOUND)]
    NetNotFound { net: String },

    #[error(
        "[{}] Component instance or RefDes '{target}' does not exist in BoardState",
        codes::INSTANCE_NOT_FOUND
    )]
    InstanceNotFound { target: String },

    #[error("Copper layer '{layer}' is not present in board stackup ({available})")]
    InvalidLayer { layer: String, available: String },

    #[error("Invalid pour polygon or board outline: {0}")]
    InvalidPolygon(String),

    #[error("Invalid render options: {0}")]
    InvalidRender(String),

    #[error("PNG encoding error: {0}")]
    PngEncode(#[from] png::EncodingError),

    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),
}

impl FinishError {
    /// Returns the canonical diagnostic rule code associated with this error, if applicable.
    pub fn code(&self) -> Option<&'static str> {
        match self {
            Self::NetNotFound { .. } => Some(codes::NET_NOT_FOUND),
            Self::InstanceNotFound { .. } => Some(codes::INSTANCE_NOT_FOUND),
            _ => None,
        }
    }

    /// Converts rule-backed errors into a structured [`Diagnostic`].
    pub fn to_diagnostic(&self) -> Option<Diagnostic> {
        match self {
            Self::NetNotFound { net } => {
                Some(Diagnostic::error(codes::NET_NOT_FOUND, self.to_string()).with_nets([net]))
            }
            Self::InstanceNotFound { target } => Some(
                Diagnostic::error(codes::INSTANCE_NOT_FOUND, self.to_string())
                    .with_instances([target]),
            ),
            _ => None,
        }
    }
}
