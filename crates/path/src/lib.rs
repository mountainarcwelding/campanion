//! Machine-neutral 2D toolpaths.
//!
//! Moves carry geometry and a feed class. They are not G-code and they do not name a controller.
//! Profiles, pockets, facing, drilling, engraving, laser rasters and chamfers build those moves. A profile either offsets the
//! contour here (computed compensation, through [`campanion_geom`]) or leaves the path on the
//! contour and records a left/right flag for a later IR. Ordering links those features.
//! Depth passes repeat a closed contour downward. A profile with tabs may also repeat an open contour.

#![deny(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::unimplemented, clippy::todo, clippy::unreachable)]

mod chamfer;
mod check;
mod curve;
mod depth;
mod dither;
mod drill;
mod engrave;
mod face;
mod fill;
mod laser;
mod order;
mod pocket;
mod profile;
mod timing;
mod tool;
mod toolpath;

pub use chamfer::{Chamfer, ChamferOp};
pub use depth::{DepthEntry, DepthPlan, DepthTabs, check_onion_cuts, check_onion_levels, depth_toolpath, onion_cut_heights, pass_depths};
pub use dither::{DitherMode, dither};
pub use drill::{DrillCycle, DrillHit, DrillOp, Drilling};
pub use engrave::{Engrave, EngraveOp};
pub use face::{Face, FaceOp};
pub use fill::{FillPath, FillSpec, FillStyle, plan_vector_fill};
pub use laser::{
    GreyImage, GreyMap, MAX_RASTER_DIM, MAX_RASTER_PIXELS, MAX_RASTER_SEGMENTS, RasterLine, RasterSegment, RasterSpec, plan_raster, unoffset,
};
pub use order::{Feature, OrderedCuts, link_features, order_and_link};
pub use pocket::{Pocket, PocketOp, PocketStrategy, RingOrder};
pub use profile::{
    CutDirection, DEFAULT_CLEARANCE_MM, DEFAULT_RETRACT_MM, Lead, MIN_SMALL_HOLE_LEAD_FRACTION, Profile, ProfileOp, ProfileSide, StartPoint, Tab,
    TabLayout, TabSpec, apply_start_point, default_kerf_lead, fit_leads,
};
pub use timing::{ProcessTiming, apply_timing};
pub use tool::{Compensation, ControllerSide, CutterSense, Tool, check_cutter_sense};
pub use toolpath::{CutKind, Move, Point3, ProcessEvent, Toolpath};

/// Crate version from the package manifest.
pub const VERSION: &str = env!("CARGO_PKG_VERSION");

/// Result type for path operations.
pub type Result<T> = std::result::Result<T, PathError>;

/// Errors from path operations.
#[derive(Debug, thiserror::Error, PartialEq, Eq)]
pub enum PathError {
    /// The requested operation is not supported yet.
    #[error("not supported yet: {0}")]
    NotSupported(String),
    /// The caller supplied invalid input.
    #[error("invalid input: {0}")]
    InvalidInput(String),
    /// A geometry error from [`campanion_geom`].
    #[error(transparent)]
    Geom(#[from] campanion_geom::GeomError),
}

#[cfg(test)]
mod tests {
    use super::PathError;

    #[test]
    fn path_error_display() {
        assert_eq!(PathError::NotSupported("splines".into()).to_string(), "not supported yet: splines");
        assert_eq!(PathError::InvalidInput("empty".into()).to_string(), "invalid input: empty");
        let geom = campanion_geom::GeomError::InvalidInput("nan".into());
        assert_eq!(PathError::from(geom).to_string(), "invalid input: nan");
    }
}
