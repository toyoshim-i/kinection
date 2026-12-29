//! Fanout, manual/tuned routing, and steerable PathFinder router for Kinection.

pub mod autoroute;
pub mod fanout;
pub(crate) mod geom_util;
pub mod manual;
pub mod tune;

pub use autoroute::{
    PartialNetInfo, UnreachablePad,
    AutoRouteConfig, AutoRouteReport, BottleneckInfo, NetRouteSummary, RouteStatus, auto_route,
};
pub use fanout::{FanoutConfig, FanoutReport, generate_fanout};
pub use manual::{
    DiffPairManualSpec, ManualRouteOutcome, ManualRouteSpec, add_manual_diffpair,
    add_manual_diffpair_checked, add_manual_route, add_manual_route_checked,
    check_manual_copper_clearance, clear_routes, set_routes_locked,
};
pub use tune::{NetLengthEntry, TuneConfig, TuneReport, tune_lengths};

use kinection_model::{Diagnostic, codes};
use thiserror::Error;

/// Structured routing error returned by `kinection-route` operations.
#[derive(Debug, Clone, PartialEq, Error)]
pub enum RouteError {
    #[error("{message}")]
    Diagnostic {
        message: String,
        diagnostic: Box<Diagnostic>,
    },
    #[error("Invalid copper layer '{layer}' (available copper layers: {available})")]
    InvalidLayer { layer: String, available: String },
    #[error("Invalid routing argument: {0}")]
    InvalidArgument(String),
}

impl RouteError {
    pub fn with_diagnostic(diagnostic: Diagnostic) -> Self {
        Self::Diagnostic {
            message: diagnostic.message.clone(),
            diagnostic: Box::new(diagnostic),
        }
    }

    pub fn net_not_found(pattern: impl Into<String>) -> Self {
        let pat = pattern.into();
        let msg = format!("Net or selector '{pat}' matched zero nets in BoardState");
        let diag = Diagnostic::error(codes::NET_NOT_FOUND, msg.clone()).with_nets([pat]);
        Self::with_diagnostic(diag)
    }

    pub fn invalid_layer(layer: impl Into<String>, copper_layers: &[String]) -> Self {
        Self::InvalidLayer {
            layer: layer.into(),
            available: copper_layers.join(", "),
        }
    }

    pub fn diagnostic(&self) -> Option<&Diagnostic> {
        match self {
            Self::Diagnostic { diagnostic, .. } => Some(diagnostic),
            _ => None,
        }
    }
}
