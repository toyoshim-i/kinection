//! Placement exploration, relocatable physical blocks, seeded simulated-annealing auto-placement,
//! and pre-route channel capacity estimator for Kinection.

pub mod auto_place;
pub mod blocks;
pub mod error;
pub mod estimate;
pub mod ops;
pub mod validate;

pub use auto_place::{auto_place, AutoPlaceConfig, AutoPlaceReport, SidePolicy};
pub use blocks::{define_block, dissolve_block, move_block, BlockMoveReport};
pub use error::PlaceError;
pub use estimate::{estimate_routing_capacity, CapacityEstimateReport, ChannelCut, PinSwapHint};
pub use ops::{
    align_components, move_component, nudge_component, set_lock, set_placement,
    set_placements_batch,
};
pub use validate::{validate_placement, DecoupleMeasurement, OverlapPair, PlacementValidation};
