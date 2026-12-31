use crate::geom::{Point2D, Rect2D};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Severity {
    Error,
    Warning,
    Info,
}

impl Severity {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Error => "error",
            Self::Warning => "warning",
            Self::Info => "info",
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Diagnostic {
    pub code: String,
    pub severity: Severity,
    pub message: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub location: Option<Point2D>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub locations: Vec<Point2D>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub region: Option<Rect2D>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub layer: Option<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub instances: Vec<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub nets: Vec<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub details: Option<serde_json::Value>,
}

impl Diagnostic {
    pub fn error(code: impl Into<String>, message: impl Into<String>) -> Self {
        Self {
            code: code.into(),
            severity: Severity::Error,
            message: message.into(),
            location: None,
            locations: Vec::new(),
            region: None,
            layer: None,
            instances: Vec::new(),
            nets: Vec::new(),
            details: None,
        }
    }

    pub fn warning(code: impl Into<String>, message: impl Into<String>) -> Self {
        Self {
            code: code.into(),
            severity: Severity::Warning,
            message: message.into(),
            location: None,
            locations: Vec::new(),
            region: None,
            layer: None,
            instances: Vec::new(),
            nets: Vec::new(),
            details: None,
        }
    }

    pub fn info(code: impl Into<String>, message: impl Into<String>) -> Self {
        Self {
            code: code.into(),
            severity: Severity::Info,
            message: message.into(),
            location: None,
            locations: Vec::new(),
            region: None,
            layer: None,
            instances: Vec::new(),
            nets: Vec::new(),
            details: None,
        }
    }

    pub fn with_location(mut self, pt: Point2D) -> Self {
        self.location = Some(pt.round4());
        self
    }

    pub fn with_locations<I>(mut self, pts: I) -> Self
    where
        I: IntoIterator<Item = Point2D>,
    {
        self.locations = pts.into_iter().map(Point2D::round4).collect();
        self
    }

    pub fn with_region(mut self, rect: Rect2D) -> Self {
        self.region = Some(rect.normalized().round4());
        self
    }

    pub fn with_layer(mut self, layer: impl Into<String>) -> Self {
        self.layer = Some(layer.into());
        self
    }

    pub fn with_instances<I, S>(mut self, instances: I) -> Self
    where
        I: IntoIterator<Item = S>,
        S: Into<String>,
    {
        self.instances = instances.into_iter().map(Into::into).collect();
        self
    }

    pub fn with_nets<I, S>(mut self, nets: I) -> Self
    where
        I: IntoIterator<Item = S>,
        S: Into<String>,
    {
        self.nets = nets.into_iter().map(Into::into).collect();
        self
    }

    pub fn with_details(mut self, details: serde_json::Value) -> Self {
        self.details = Some(details);
        self
    }

    pub fn format_agent_line(&self, mcp_hint: bool) -> String {
        let mut line = format!(
            "{}[{}]: {}",
            self.severity.as_str(),
            self.code,
            self.message
        );
        if !self.locations.is_empty() {
            let pts: Vec<String> = self
                .locations
                .iter()
                .map(|p| format!("({:.2}, {:.2})", p.u, p.v))
                .collect();
            line.push_str(&format!(" at {}", pts.join(" <-> ")));
        } else if let Some(loc) = self.location {
            line.push_str(&format!(" at ({:.2}, {:.2})", loc.u, loc.v));
        } else if let Some(reg) = self.region {
            line.push_str(&format!(
                " in [{:.2}, {:.2} .. {:.2}, {:.2}]",
                reg.u0, reg.v0, reg.u1, reg.v1
            ));
        }
        if let Some(layer) = &self.layer {
            line.push_str(&format!(" on {layer}"));
        }
        if mcp_hint {
            line.push_str(&format!(
                " (Help: call tool 'doc_read {{\"id\": \"{}\"}}')",
                self.code
            ));
        } else {
            line.push_str(&format!(" (Help: run 'kinection explain {}')", self.code));
        }
        line
    }
}
