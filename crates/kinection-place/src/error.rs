use kinection_model::{codes, Diagnostic, Point2D};
use thiserror::Error;

/// Structured placement and block manipulation error.
#[derive(Debug, Clone, PartialEq, Error)]
pub enum PlaceError {
    #[error("{message}")]
    Diagnostic {
        message: String,
        diagnostic: Box<Diagnostic>,
    },
    #[error("{0}")]
    InvalidArgument(String),
}

impl PlaceError {
    pub fn from_diagnostic(diagnostic: Diagnostic) -> Self {
        Self::Diagnostic {
            message: diagnostic.message.clone(),
            diagnostic: Box::new(diagnostic),
        }
    }

    pub fn invalid_argument(msg: impl Into<String>) -> Self {
        Self::InvalidArgument(msg.into())
    }

    pub fn instance_not_found(target: &str) -> Self {
        let diag = Diagnostic::error(
            codes::INSTANCE_NOT_FOUND,
            format!("Component instance '{target}' was not found in BoardState"),
        )
        .with_instances([target.to_string()]);
        Self::from_diagnostic(diag)
    }

    pub fn anchor_locked(path: &str, loc: Option<Point2D>) -> Self {
        let mut diag = Diagnostic::error(
            codes::ANCHOR_LOCKED,
            format!("Component '{path}' is locked and cannot be moved without force_unlock"),
        )
        .with_instances([path.to_string()]);
        if let Some(pt) = loc {
            diag = diag.with_location(pt);
        }
        Self::from_diagnostic(diag)
    }

    pub fn edge_slide_violation(
        path: &str,
        message: impl Into<String>,
        loc: Option<Point2D>,
    ) -> Self {
        let mut diag = Diagnostic::error(codes::EDGE_SLIDE_VIOLATION, message)
            .with_instances([path.to_string()]);
        if let Some(pt) = loc {
            diag = diag.with_location(pt);
        }
        Self::from_diagnostic(diag)
    }

    pub fn diagnostic(&self) -> Option<&Diagnostic> {
        match self {
            Self::Diagnostic { diagnostic, .. } => Some(diagnostic),
            Self::InvalidArgument(_) => None,
        }
    }

    pub fn code(&self) -> Option<&str> {
        self.diagnostic().map(|d| d.code.as_str())
    }
}
