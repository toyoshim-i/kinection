//! Placement exploration, relocatable physical blocks, seeded simulated-annealing auto-placement,
//! and pre-route channel capacity estimator for Kinection.

pub mod auto_place;
pub mod blocks;
pub mod error;
pub mod estimate;
pub mod ops;
pub mod validate;

pub use auto_place::{AutoPlaceConfig, AutoPlaceReport, auto_place};
pub use blocks::{BlockMoveReport, define_block, dissolve_block, move_block};
pub use error::PlaceError;
pub use estimate::{CapacityEstimateReport, ChannelCut, estimate_routing_capacity};
pub use ops::{
    align_components, move_component, nudge_component, set_lock, set_placement,
    set_placements_batch,
};
pub use validate::{DecoupleMeasurement, OverlapPair, PlacementValidation, validate_placement};
