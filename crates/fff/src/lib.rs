//! Planar FFF (fused-filament fabrication) slicing.
//!
//! A triangle mesh is cut into layers ([`slice`]), each layer's islands get walls, skins and
//! infill, and everything is put in print order. The output is feature-tagged paths per layer
//! with no machine knowledge: speeds, temperatures, retraction and G-code are added by the
//! caller (the CLI builds an IR program from it). Every number comes from [`SliceSettings`],
//! which has no defaults.
//!
//! Clean room: written from public descriptions of how slicers behave. No slicer source was
//! read or copied.

#![deny(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::unimplemented, clippy::todo, clippy::unreachable)]

pub mod comb;
mod error;
pub mod extrusion;
mod gyroid;
mod plan;
pub mod poly;
mod program;
pub mod region;
pub mod scan;
mod settings;
pub mod slice;
mod support;
pub mod wave;

pub use error::{FffError, Result};
pub use extrusion::{
    AppliedExtrusion, CardSource, ExtrusionProgram, ExtrusionType, ExtrusionTypeSet, LegacyBridge, LegacySources, Retraction, TYPE_COUNT, TypeCard,
    TypeMotion, TypeUsage, apply_cards, layer_count, migrate_legacy, refuse_unwired_combining, resolve_copies, usage_for_job, validate_cards,
};
pub use plan::{PathKind, PrintLayer, PrintPath, SliceWarning, SlicedPrint, WaveSummary, plan_layers, slice};
pub use program::{
    ALL_KINDS, BridgeParams, Cooling, FanPlan, OverhangSpeed, PrintParams, Speeds, SupportSpeeds, Temps, WAVE_END, WAVE_FRONT, WAVE_START,
    WaveParams, build_program, feature_of, filament_area, filament_per_mm, verify_options, width_of,
};
pub use settings::{
    Bridges, Brim, GapFill, InfillPattern, MAX_LAYERS, MAX_WAVE_FRONTS, Seam, Skirt, SliceSettings, Support, SupportPattern, TopFill, Wave, Widths,
    bead_area, bead_spacing, gap_bead_width,
};
pub use slice::{Island, WeldedMesh};
