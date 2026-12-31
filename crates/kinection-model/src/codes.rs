//! Canonical diagnostic rule codes emitted by Kinection.
//!
//! Every code listed in [`ALL`] has a matching documentation page in `docs/rules/<code>.md`
//! accessible via `kinection explain <code>` or MCP `doc_read`.

pub const FOOTPRINT_NOT_FOUND: &str = "footprint-not-found";
pub const INSTANCE_NOT_FOUND: &str = "instance-not-found";
pub const NET_NOT_FOUND: &str = "net-not-found";
pub const ANCHOR_LOCKED: &str = "anchor-locked";
pub const EDGE_SLIDE_VIOLATION: &str = "edge-slide-violation";
pub const COURTYARD_OVERLAP: &str = "courtyard-overlap";
pub const OUT_OF_OUTLINE: &str = "out-of-outline";
pub const OUTLINE_INVALID: &str = "outline-invalid";
pub const KEEPOUT_VIOLATION: &str = "keepout-violation";
pub const DECOUPLE_DISTANCE_EXCEEDED: &str = "decouple-distance-exceeded";
pub const CHANNEL_CAPACITY_DEFICIT: &str = "channel-capacity-deficit";
pub const ROUTE_INFEASIBLE: &str = "route-infeasible";
pub const ROUTE_TIMEOUT: &str = "route-timeout";
pub const DIFFPAIR_SKEW_EXCEEDED: &str = "diffpair-skew-exceeded";
pub const LENGTH_LIMIT_EXCEEDED: &str = "length-limit-exceeded";
pub const POUR_ISLAND_ISOLATED: &str = "pour-island-isolated";
pub const KICAD_DRC_VIOLATION: &str = "kicad-drc-violation";

pub const ALL: &[&str] = &[
    FOOTPRINT_NOT_FOUND,
    INSTANCE_NOT_FOUND,
    NET_NOT_FOUND,
    ANCHOR_LOCKED,
    EDGE_SLIDE_VIOLATION,
    COURTYARD_OVERLAP,
    OUT_OF_OUTLINE,
    OUTLINE_INVALID,
    KEEPOUT_VIOLATION,
    DECOUPLE_DISTANCE_EXCEEDED,
    CHANNEL_CAPACITY_DEFICIT,
    ROUTE_INFEASIBLE,
    ROUTE_TIMEOUT,
    DIFFPAIR_SKEW_EXCEEDED,
    LENGTH_LIMIT_EXCEEDED,
    POUR_ISLAND_ISOLATED,
    KICAD_DRC_VIOLATION,
];
