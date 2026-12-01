//! `campanion-job/1`: a source part, a tool table and layer operations.
//!
//! Lengths and feeds in a loaded [`JobFile`] are millimetres and millimetres per minute.
//! The file's `units` field says whether those numbers were written as millimetres or inches.
//! The optional job-level `heights` object carries a clearance (safe) height and a retract
//! height. Omitted heights are 5 mm and 2 mm. Explicit heights scale with `units`. The retract
//! height is at most the clearance height, and both values are finite.
//! A tool may set optional `name`, the same short string the profile document accepts. Omitted,
//! the IR tool has no name. Empty names are rejected.
//! Tool, feed and timing objects are parsed by the same functions as the profile job in `job`.
//! Timing defaults match `campanion-path`: pierce delay runs with the process on, post delay
//! runs with the process off, and both delays are zero when the file omits them.
//! A kerf-tool operation (laser or torch) may set `power`, an IR fraction in `0..=1`.
//! `grbl_laser` scales that onto `S0`..`S1000`. Omitted, the post writes `S0` (beam off) instead of full power. A diameter tool and a laser raster reject the field.
//! A kerf profile may set `abrasive`. When true, `campanion run` writes an `Other` process named
//! `abrasive` after the pierce sequence and turns it off before the jet. The `waterjet` post
//! emits that as `M64` / `M65`. Omitted, no abrasive events are written. A kerf profile may also
//! set `preheat`. When true, `campanion run` writes named `Other` processes `preheat` and
//! `cutting_oxygen` around the pierce dwell: preheat on, dwell, cutting oxygen on, then cutting
//! oxygen off and preheat off before the torch. `min_preheat` is required with `preheat` and is
//! the shortest allowed pierce delay, in seconds. A shorter delay is refused. A kerf profile may also
//! set `pierce_type`: `stationary`, `wiggle`, or `low_pressure`. That name is stored on the
//! process parameters and posted as a comment; no dialect-specific pierce codes are invented.
//! Both fields are rejected on a diameter tool and on every non-profile operation.
//! Each operation may set `entry`. Omitted, it is a plunge. A ramp stores `angle_deg` from the
//! XY plane as radians on [`DepthEntry::Ramp`]. A helix stores a unit-scaled `radius` and the
//! same angle; one turn drops `2π r tan(angle)` millimetres, which is [`DepthEntry::Helix`]'s
//! pitch. The angle is in `(0, 90]` degrees. The radius is positive and at most 1e6 mm.
//! `campanion run` sizes the first ramp or helix from the retract height when that height is
//! above the stock, so the posted descent stays within the angle.
//! A profile may set `lead_in` and `lead_out`: `none`, `line`, `perpendicular`, or `arc`.
//! Lengths scale with `units`. Omitted, a kerf tool uses an arc of one kerf radius and a
//! diameter tool uses none. On a closed inside path, leads that would leave the waste shrink
//! to at least a quarter of the kerf or are dropped. Leads are refused with a ramp or helix entry.
//! A profile may set `direction`: `climb` (the default), `conventional`, or `auto` (`auto` is
//! climb after the side is known). `side` may be `auto`: a closed contour contained by an odd
//! number of other selected closed contours is an inside cut, otherwise outside. A profile may
//! set `compensation`: `computed` (the default), `controller_left`, or `controller_right`.
//! Controller compensation does not offset the path; the post writes G41/G42 when it supports
//! `cutter_comp`. Controller compensation is refused with a non-zero `stock_to_leave.wall`.
//!
//! A STEP source, a path ending in `.step` or `.stp` in any case, must include `face`: a
//! point `[x, y, z]` on the planar face to cut. Those coordinates are millimetres in model
//! space and are never multiplied by `units`. The face outline and its holes are the 2D
//! geometry. Every other source must leave `face` out.
//!
//! The source hash is FNV-1a 64 of the part file's bytes. It is a change-detection checksum,
//! not a cryptographic hash. See `docs/job-file.md`.
//!
//! Optional `stock` is a box in the part frame. Optional `stock_model` selects the in-process
//! Z-dexel used by `campanion run`. When both are omitted the model stays off, so an existing
//! job posts the same bytes.
//!
//! An STL source, a path ending in `.stl` in any case, is a triangle mesh. Its hash is those
//! raw bytes. A mesh job may only contain `surface`, `rough`, `waterline` and `rotary_finish`
//! operations, and those kinds are rejected on every other source. A surface rasters the mesh. It requires exactly one of
//! `stepover` and `scallop_height`. `scallop_height` is a flat-floor cusp height; the run turns
//! it into an XY stepover and caps that stepover at the tool diameter. On a slope the real
//! cusp is larger for the same XY stepover, because raster spacing is measured in XY.
//! `sample_step` defaults to half of the stepover that is used. `angle_deg` is 0 or 90,
//! `margin` grows the mesh XY bounds, and `floor_z` defaults to the mesh minimum Z.
//! `stock_to_leave` on a surface is one length that raises every cutter-location Z. That is an
//! axial offset, not a 3D rest offset. `layers`, `depth`, `step_down` and `side` are rejected.
//! An optional `tool_axis` on a surface needs a ball and a kinematics file. Lengths in that
//! object scale with `units`; the angles do not. See `docs/job-file.md`.
//!
//! `rough` is Z-level roughing. `step_down` is required. `stepover` defaults to 0.4 times the
//! tool diameter. `margin` defaults to the tool radius and grows the mesh XY bounds into the
//! stock rectangle. `top_z` defaults to the mesh maximum Z and `floor_z` to the minimum.
//! `grid` defaults to the minimum of `stepover / 4` and 0.5 mm. `stock_to_leave` is one length;
//! omitted, it is 0.5 mm, which is not scaled again when the file is in inches. `entry` is the
//! same object a 2D operation uses. Omitted, it is a plunge. Keys that belong to other kinds
//! are rejected.
//!
//! `waterline` finishes steep walls. `step_down` is required. `margin` defaults to the tool
//! radius. `top_z` and `floor_z` default as they do for a rough, and the depth plan is the same.
//! `grid` defaults to the minimum of `step_down` and 0.25 mm. That 0.25 mm cap is not scaled
//! again when the file is in inches. `min_slope_deg` defaults to 0 and is not scaled. Zero keeps
//! every closed loop. A positive value keeps only the portions at least that steep, and a cut
//! portion is an open polyline. `stock_to_leave` is one axial length, default 0, added to every
//! cutter-location Z. Entry is a plunge.
//!
//! A tool may set `shape`: `"flat"` (the default), `"ball"`, or `{"bull": corner_radius}`.
//! A pocket may set `start_depth`, a non-negative distance below stock Z0, less than `depth`.
//! Area and wall-finishing passes cover only the remaining interval. The caller asserts that
//! the pocket was already cleared above it. Retract heights and entry-angle limits stay unchanged.
//! Every other operation rejects the field. See `docs/job-file.md`.
//!
//! A shape other than flat is only used by a surface, rough, waterline or rotary finish operation.
//! Two-dimensional operations keep the flat diameter offset.
//! A tool may set `speed`, a spindle speed in rpm: positive, finite, and at most 100000. An
//! operation may set `speed` too; the operation value wins. Omitted, there is no speed. Speed is
//! not scaled by `units`. `campanion run` copies the resolved speed onto process-on. When the
//! chosen post's spindle-on template uses `{speed}` and a spindle operation has none, `run` fails
//! and names the operation. Consecutive toolpaths that share a tool get one tool-change event;
//! the first toolpath, and each later toolpath whose tool differs, get a change.
//!
//! A face clears the bounding box of its layers. `angle_deg` is 0 or 90 and is stored as
//! radians. `margin` grows that box on every side. `stepover` defaults to three quarters of
//! the tool diameter. A kerf tool cannot face. `stock_to_leave` and `finish` stay on profiles
//! and pockets.
//!
//! A chamfer follows each closed contour with a V-bit. `side` is `outside` or `inside`
//! (`on` is rejected). `width` and `v_angle_deg` are required. `v_angle_deg` is the included
//! angle in degrees and is stored as radians. `tip_diameter` and `tip_clearance` default to 0.
//! `tip_diameter` is strictly less than the tool diameter. The tip depth is
//! `width / tan(v_angle / 2) + tip_clearance`; `depth()` and `step_down()` return that value.
//! `depth` and `step_down` in the file are rejected on a chamfer. A surface rejects both.
//! A rough requires `step_down` and rejects `depth`. Every other kind requires both.
//! The chamfer keys are rejected on every other kind. A kerf tool cannot chamfer.
//!
//! A wrap lays the selected layer contours onto a cylinder about the job rotary axis.
//! `diameter` is the cylinder surface diameter. `depth` is a positive distance below that
//! surface and `step_down` is the maximum pass thickness. Drawing X is `u` along the axis,
//! plus optional `u_offset`. Drawing Y is `v`, the arc length around the surface, plus
//! optional `v_offset`. Both offsets default to 0 and may be negative. `index_deg` is
//! rejected: the angle follows `v`. A wrap without `rotary` is an error that names the
//! operation. See `docs/job-file.md`.
//!
//! `rotary_finish` is a continuous 4-axis finish around the job rotary axis. It needs that
//! setup and an STL source. `u_min` and `u_max` limit the pass along the axis and default to
//! the mesh extent. `angle_step_deg` is the rotary step in degrees, not scaled by `units`.
//! `stepover` is the same step measured in millimetres at the largest radius; when both are
//! set, `stepover` is used. When neither is set, the stepover is the flat-floor scallop for
//! the job chord tolerance, capped at the tool diameter, which needs a ball or bull nose.
//! `sample_step` is the spacing along the axis. Omitted, the run uses `min(0.25, chord * 10)`.
//! `direction` is `zigzag` (the default) or `one_way`. `index_deg` is rejected. A kerf tool
//! is rejected. See `docs/job-file.md`.
//!
//! An optional top-level `rotary` object is a 4th-axis table: `axis` `"a"` or `"b"`, `center`
//! `[x, y, z]` (scaled by `units`), `direction` `"positive"` or `"negative"`, and optional
//! `limits` `{min_deg, max_deg}` in degrees (not scaled). An operation may set `index_deg`,
//! a finite angle in degrees, also not scaled. `index_deg` without `rotary` is an error that
//! names the operation. With a setup and no `index_deg`, the operation runs at 0°. See
//! `docs/job-file.md`.
//!
//! An optional top-level `kinematics` path, relative to the job file, loads a kinematics JSON
//! file. `solution` is `nearest` (the default), `first_positive` or `first_negative`. An
//! operation may set `plane` (`origin`, `normal`, optional `x_dir`). `origin` scales with
//! `units`; the directions are normalised. A plane needs kinematics, and kinematics cannot be
//! combined with `rotary`. A 2D operation with `plane` is planned in that view and mapped
//! into the part frame. `surface`, `rough` and `waterline` reject `plane`. See `docs/job-file.md`.
//!
//! A mill tool may set `assembly`: stickout, flute, shank, a holder stack and an optional head.
//! Top-level `fixtures` are STL meshes or axis-aligned boxes in the part frame. Top-level
//! `collision` sets the clearance, sample step and axis-angle step used when `campanion run`
//! checks the assembly against the finished part and the fixtures. A kerf tool cannot carry an
//! assembly. See `docs/job-file.md`.
//!
//! A diameter tool may set `cutter_sense`: `"upcut"`, `"downcut"`, or `"compression"`.
//! `"compression"` requires `upcut_length`, a positive length in `units` at the tip. Omitted,
//! compensation stays the flat diameter offset. Sense does not change that offset.
//! Optional `sheet` is the router sheet in the XY plane, origin at (0, 0), size `width` by
//! `height`. Optional `nest` packs rectangles on that sheet: a gap, a margin, clamp keep-outs,
//! and parts. A part is an explicit width and height, the contours of named operations, or the
//! bounds of a DXF or SVG. Absent `sheet` and `nest`, a job is unchanged. See `docs/job-file.md`.

use std::fmt;
use std::fs::File;
use std::io::Read;
use std::path::{Component, Path, PathBuf};

use campanion_geom::Tolerance;
use campanion_ir::{
    CutterSense as IrCutterSense, Feeds, FiveAxisSetup, Kinematics, ProcessParams, RotaryAxisKind, RotaryDirection, RotaryLimits, RotarySetup,
    SolutionPolicy, Tool as IrTool, ToolPose, Vec3,
};
use campanion_path::{Compensation, CutDirection, CutterSense, DepthEntry, DepthPlan, Lead, ProfileSide, TabLayout, TabSpec, Tool as PathTool};
use serde_json::{Map, Number, Value};

use crate::error::{CliError, MAX_JSON_BYTES};
use crate::job::{
    as_bool, as_f64, as_str, as_u32, check_keys, object, optional, parse_compensation, parse_feeds, parse_lead, parse_params, parse_side, parse_tabs,
    parse_tool, require, required_name, set_pierce_type,
};

/// On-disk tag this build reads. Minor tags are not accepted: unknown fields already fail the load.
pub const FORMAT_TAG: &str = "campanion-job/1";

/// Current job file format. `campanion-job/1` files are still loaded and migrated in memory.
pub const FORMAT_TAG_V2: &str = "campanion-job/2";

/// Highest major version this build reads.
pub const FORMAT_MAJOR: u32 = 2;

/// Default chord tolerance for curve fitting in job files; the geometry engine's 1e-6 mm
/// default would turn every curve into thousands of tiny arcs.
pub const DEFAULT_JOB_CHORD_MM: f64 = 0.01;

/// FNV-1a 64 offset basis.
const FNV_OFFSET: u64 = 0xcbf29ce484222325;
/// FNV-1a 64 prime.
const FNV_PRIME: u64 = 0x0000_0100_0000_01b3;

const MM_PER_INCH: f64 = 25.4;
const MAX_MM: f64 = 1.0e6;
/// Default clearance (safe height), in millimetres. Shared with [`campanion_path::ProfileOp`].
pub(crate) const DEFAULT_CLEARANCE_MM: f64 = campanion_path::DEFAULT_CLEARANCE_MM;
/// Default retract height, in millimetres. Shared with [`campanion_path::ProfileOp`].
pub(crate) const DEFAULT_RETRACT_MM: f64 = campanion_path::DEFAULT_RETRACT_MM;
/// Face stepover when the file omits it, as a fraction of the tool diameter.
const FACE_STEPOVER_OF_DIAMETER: f64 = 0.75;
/// Roughing stepover when the file omits it, as a fraction of the tool diameter.
const ROUGH_STEPOVER_OF_DIAMETER: f64 = 0.4;
/// Stock left by a rough when the file omits `stock_to_leave`, in millimetres.
const DEFAULT_ROUGH_STOCK_MM: f64 = 0.5;
/// Upper bound of the default roughing sample grid, in millimetres.
const DEFAULT_ROUGH_GRID_MM: f64 = 0.5;
/// Upper bound of the default waterline sample grid, in millimetres. Not scaled for inches.
const DEFAULT_WATERLINE_GRID_MM: f64 = 0.25;
const MAX_FEED_MM_PER_MIN: f64 = 1.0e9;
const MAX_DELAY_S: f64 = 1.0e6;
/// Spindle speed ceiling, in rpm. The same cap a live-tool rpm uses.
const MAX_SPINDLE_RPM: f64 = 100_000.0;
const MAX_TOOLS: usize = 256;
const MAX_OPERATIONS: usize = 1_024;
const MAX_LAYERS: usize = 64;
const MAX_SOURCE_PATH: usize = 4_096;
const MAX_FIXTURES: usize = 64;
const MAX_NEST_PARTS: usize = 256;
const MAX_KEEP_OUTS: usize = 64;
const MAX_HOLDER_SEGMENTS: usize = 32;
const DEFAULT_COLLISION_SAMPLE_MM: f64 = 1.0;
const DEFAULT_COLLISION_ANGLE_DEG: f64 = 1.0;

/// A job file could not be read or did not match `campanion-job/1`.
#[derive(Debug, PartialEq, Eq)]
pub enum JobFileError {
    /// Opening or reading the file failed.
    Io {
        /// Path that was opened.
        path: String,
        /// Filesystem error text.
        message: String,
    },
    /// The file is larger than [`MAX_JSON_BYTES`].
    TooLarge {
        /// Path that was opened.
        path: String,
    },
    /// The bytes are not JSON.
    Json {
        /// Parser message, without a `json:` prefix.
        message: String,
    },
    /// A field is missing, the wrong type, or out of range. The text starts with `invalid input:`.
    Invalid {
        /// Display text.
        message: String,
    },
    /// `format` is not a `campanion-job/<major>` tag.
    UnknownFormat {
        /// Tag from the file.
        tag: String,
    },
    /// `format` is `campanion-job/<major>` for some other major.
    UnsupportedVersion {
        /// Major version in the file.
        found: u32,
        /// Major version this build reads.
        supported: u32,
    },
}

impl JobFileError {
    fn io(path: &Path, err: std::io::Error) -> Self {
        Self::Io { path: path.display().to_string(), message: err.to_string() }
    }

    pub(crate) fn invalid(message: impl fmt::Display) -> Self {
        Self::Invalid { message: format!("invalid input: {message}") }
    }
}

impl fmt::Display for JobFileError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io { path, message } => write!(f, "{path}: {message}"),
            Self::TooLarge { path } => write!(f, "{path} is larger than {MAX_JSON_BYTES} bytes"),
            Self::Json { message } => write!(f, "json: {message}"),
            Self::Invalid { message } => f.write_str(message),
            Self::UnknownFormat { tag } => write!(f, "unrecognised format tag `{tag}`"),
            Self::UnsupportedVersion { found, supported } => {
                write!(f, "unsupported job major version {found}; this build reads major {supported}")
            }
        }
    }
}

impl std::error::Error for JobFileError {}

/// Length unit of the on-disk numbers. Loaded values are millimetres.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Units {
    /// One file unit is one millimetre.
    Millimetre,
    /// One file unit is one inch (25.4 mm).
    Inch,
}

impl Units {
    /// Millimetres per file unit.
    pub fn mm_per_unit(self) -> f64 {
        match self {
            Self::Millimetre => 1.0,
            Self::Inch => MM_PER_INCH,
        }
    }
}

impl fmt::Display for Units {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Millimetre => "mm",
            Self::Inch => "inch",
        })
    }
}

/// Part file the job was built from. `path` is relative to the job file, or absolute.
///
/// [`Self::face`] is set for a STEP part: a point on the planar face whose outline and holes
/// become the 2D geometry. The point is millimetres in model coordinates and is never scaled
/// by the job's units.
#[derive(Clone, Debug, PartialEq)]
pub struct Source {
    path: String,
    hash: String,
    face: Option<[f64; 3]>,
}

// `parse_face` only stores finite coordinates, so equality is an equivalence.
impl Eq for Source {}

impl Source {
    /// Relative path as written in the file.
    pub fn path(&self) -> &str {
        &self.path
    }

    /// Lowercase 16-digit hex FNV-1a 64 of the part bytes.
    pub fn hash(&self) -> &str {
        &self.hash
    }

    /// Point on the planar face to cut, in millimetres and model coordinates.
    ///
    /// Present only on a STEP source. The outline and holes of that face become the 2D geometry.
    /// The point is never scaled by the job's `units`.
    pub fn face(&self) -> Option<[f64; 3]> {
        self.face
    }

    /// True when the path extension is `step` or `stp`, ignoring ASCII case.
    pub fn is_step(&self) -> bool {
        path_is_step(&self.path)
    }

    /// True when the path extension is `stl`, ignoring ASCII case.
    pub fn is_stl(&self) -> bool {
        path_is_stl(&self.path)
    }
}

fn path_extension_is(path: &str, extension: &str) -> bool {
    Path::new(path).extension().and_then(|extension| extension.to_str()).is_some_and(|text| text.eq_ignore_ascii_case(extension))
}

fn path_is_step(path: &str) -> bool {
    path_extension_is(path, "step") || path_extension_is(path, "stp")
}

fn path_is_stl(path: &str) -> bool {
    path_extension_is(path, "stl")
}

/// Rotating-cutter profile. Flat is the default and the only shape a 2D operation uses.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ToolShape {
    /// Flat end mill. The bottom is a disk of the tool radius at the tip.
    Flat,
    /// Ball nose. The sphere radius is the tool radius.
    Ball,
    /// Bull nose. `corner_radius` lies in `(0, tool radius)`.
    Bull {
        /// Toroidal corner radius, in millimetres.
        corner_radius: f64,
    },
}

impl ToolShape {
    /// True for [`Self::Flat`], including a tool that omits `shape`.
    pub fn is_flat(self) -> bool {
        matches!(self, Self::Flat)
    }
}

/// One cylinder in a holder stack, millimetres, stacked from the holder face toward the spindle.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HolderSegment {
    diameter: f64,
    length: f64,
}

impl HolderSegment {
    pub(crate) fn new(diameter: f64, length: f64) -> Self {
        Self { diameter, length }
    }

    pub fn diameter(self) -> f64 {
        self.diameter
    }

    pub fn length(self) -> f64 {
        self.length
    }
}

/// Mill tool envelope from the tip toward the spindle. Lengths are millimetres.
#[derive(Clone, Debug, PartialEq)]
pub struct ToolAssembly {
    stickout: f64,
    flute_length: f64,
    shank_diameter: f64,
    holder: Vec<HolderSegment>,
    head: Option<HolderSegment>,
}

impl ToolAssembly {
    pub(crate) fn new(stickout: f64, flute_length: f64, shank_diameter: f64, holder: Vec<HolderSegment>, head: Option<HolderSegment>) -> Self {
        Self { stickout, flute_length, shank_diameter, holder, head }
    }

    /// Tip to holder face.
    pub fn stickout(&self) -> f64 {
        self.stickout
    }

    /// Cutter body length from the tip. At most [`Self::stickout`].
    pub fn flute_length(&self) -> f64 {
        self.flute_length
    }

    /// Shank diameter. Zero is a degenerate cylinder along the axis.
    pub fn shank_diameter(&self) -> f64 {
        self.shank_diameter
    }

    /// Holder segments, first at the holder face.
    pub fn holder(&self) -> &[HolderSegment] {
        &self.holder
    }

    /// Spindle-head cylinder stacked on the last holder segment.
    pub fn head(&self) -> Option<HolderSegment> {
        self.head
    }
}

/// Axis-aligned stock box in the part frame, millimetres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StockBounds {
    min: Vec3,
    max: Vec3,
}

impl StockBounds {
    /// Minimum corner.
    pub fn min(self) -> Vec3 {
        self.min
    }

    /// Maximum corner.
    pub fn max(self) -> Vec3 {
        self.max
    }
}

/// In-process Z-dexel options. Lengths are millimetres.
///
/// `cell` and `enabled` are `None` when the file omits them. The default cell is the smallest
/// tool radius divided by 4, clamped to 0.05 mm and 2 mm. The default enabled flag is true only
/// when the file sets [`StockBounds`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StockModelOptions {
    cell: Option<f64>,
    enabled: Option<bool>,
}

impl StockModelOptions {
    /// Explicit cell size. `None` selects the default.
    pub fn cell(self) -> Option<f64> {
        self.cell
    }

    /// Explicit on/off flag. `None` follows whether `stock` is set.
    pub fn enabled(self) -> Option<bool> {
        self.enabled
    }
}

/// Router sheet in the XY plane, millimetres. The origin is (0, 0). The sheet is `[0, width]` by `[0, height]`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sheet {
    width: f64,
    height: f64,
}

impl Sheet {
    /// A rectangular sheet, millimetres. Width and height must be greater than zero.
    #[must_use]
    pub fn new(width: f64, height: f64) -> Option<Self> {
        if width.is_finite() && height.is_finite() && width > 0.0 && height > 0.0 { Some(Self { width, height }) } else { None }
    }

    /// Sheet size along X, millimetres.
    pub fn width(self) -> f64 {
        self.width
    }

    /// Sheet size along Y, millimetres.
    pub fn height(self) -> f64 {
        self.height
    }
}

/// How a nest part's rectangle is measured. The packer uses the axis-aligned bounds, not the contour.
#[derive(Clone, Debug, PartialEq)]
pub enum NestPartGeom {
    /// Rectangle `[0, width]` by `[0, height]` in the part frame. Nothing is cut for this part.
    Rectangle {
        /// Width along X before rotation, millimetres.
        width: f64,
        /// Height along Y before rotation, millimetres.
        height: f64,
    },
    /// Union of these operations' layer contours on the job drawing. Those operations are moved onto the sheet.
    Operations {
        /// Operation names, in file order.
        names: Vec<String>,
    },
    /// Bounds of a DXF or SVG. `layers` is `None` for every layer. This part reserves space and is not cut.
    Source {
        /// Path relative to the job file, or absolute.
        path: String,
        /// FNV-1a 64 of the drawing bytes.
        hash: String,
        /// Layers to measure. `None` measures every contour.
        layers: Option<Vec<String>>,
    },
}

/// One rectangle on the sheet.
#[derive(Clone, Debug, PartialEq)]
pub struct NestPart {
    name: String,
    geom: NestPartGeom,
    /// Degrees. 90 tries 0° and 90°. 0 and 180 try 0° only.
    rotation_step_deg: f64,
}

impl NestPart {
    pub fn name(&self) -> &str {
        &self.name
    }

    pub fn geom(&self) -> &NestPartGeom {
        &self.geom
    }

    /// File value. The packer turns it into [`crate::nest::rotation_angles`].
    pub fn rotation_step_deg(&self) -> f64 {
        self.rotation_step_deg
    }
}

/// Clamp rectangle in the sheet frame, millimetres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NestKeepOut {
    min_x: f64,
    min_y: f64,
    max_x: f64,
    max_y: f64,
}

impl NestKeepOut {
    pub fn min_x(self) -> f64 {
        self.min_x
    }

    pub fn min_y(self) -> f64 {
        self.min_y
    }

    pub fn max_x(self) -> f64 {
        self.max_x
    }

    pub fn max_y(self) -> f64 {
        self.max_y
    }
}

/// How outlines are packed. `Rect` is the axis-aligned packer. `Contour` uses the closed
/// outlines and does not claim an optimal yield.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NestShape {
    /// Axis-aligned rectangles.
    Rect,
    /// Closed contours. Open geometry falls back to its rectangle.
    Contour,
}

/// Part spacing and clamp rectangles for one sheet.
///
/// Lengths are millimetres. `tool_radius` is `None` when the file omits it; the run then uses
/// half the largest tool diameter or kerf.
#[derive(Clone, Debug, PartialEq)]
pub struct Nest {
    shape: NestShape,
    gap: f64,
    margin: f64,
    tool_radius: Option<f64>,
    keep_out: Vec<NestKeepOut>,
    parts: Vec<NestPart>,
}

impl Nest {
    /// `rect` when the file omits `shape`.
    pub fn shape(&self) -> NestShape {
        self.shape
    }

    /// Minimum space between parts, millimetres.
    pub fn gap(&self) -> f64 {
        self.gap
    }

    /// Inset from the sheet edge, millimetres.
    pub fn margin(&self) -> f64 {
        self.margin
    }

    /// Explicit cutter radius for keep-out clearance. `None` selects the largest tool.
    pub fn tool_radius(&self) -> Option<f64> {
        self.tool_radius
    }

    pub fn keep_outs(&self) -> &[NestKeepOut] {
        &self.keep_out
    }

    pub fn parts(&self) -> &[NestPart] {
        &self.parts
    }
}

/// Job-level collision sampling. Lengths are millimetres, the angle is degrees.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CollisionSettings {
    clearance: f64,
    sample_step: f64,
    max_angle_step_deg: f64,
}

impl CollisionSettings {
    pub(crate) fn new(clearance: f64, sample_step: f64, max_angle_step_deg: f64) -> Self {
        Self { clearance, sample_step, max_angle_step_deg }
    }

    /// Default: clearance 0, sample step 1 mm, axis step 1°.
    pub fn default_values() -> Self {
        Self { clearance: 0.0, sample_step: DEFAULT_COLLISION_SAMPLE_MM, max_angle_step_deg: DEFAULT_COLLISION_ANGLE_DEG }
    }

    pub fn clearance(self) -> f64 {
        self.clearance
    }

    pub fn sample_step(self) -> f64 {
        self.sample_step
    }

    pub fn max_angle_step_deg(self) -> f64 {
        self.max_angle_step_deg
    }
}

/// An STL fixture or a solid box, in the part frame.
#[derive(Clone, Debug, PartialEq)]
pub enum FixtureKind {
    /// Triangle mesh. `path` is relative to the job file, or absolute. `hash` is FNV-1a 64 of the raw bytes.
    Stl { path: String, hash: String },
    /// Axis-aligned box. Coordinates are millimetres.
    Box { min: Vec3, max: Vec3 },
}

/// Named obstacle in the part frame.
#[derive(Clone, Debug, PartialEq)]
pub struct Fixture {
    name: String,
    kind: FixtureKind,
}

impl Fixture {
    pub fn name(&self) -> &str {
        &self.name
    }

    pub fn kind(&self) -> &FixtureKind {
        &self.kind
    }
}

/// One cutter. `id` matches [`IrTool::id`].
#[derive(Clone, Debug, PartialEq)]
pub struct JobTool {
    id: u32,
    path_tool: PathTool,
    ir: IrTool,
    shape: ToolShape,
    /// Spindle speed in rpm. `None` when the file omits `tools[].speed`.
    speed: Option<f64>,
    assembly: Option<ToolAssembly>,
    /// Wire diameter in millimetres when the tool is a wire. `None` for other tools.
    wire: Option<f64>,
    /// Operator's approximate tool length, millimetres, for a tool-length probe. Never defaulted.
    approx_length: Option<f64>,
    /// Id of the machine-profile crib tool this tool links to (`tools[].crib`, v2 only).
    crib: Option<String>,
}

impl JobTool {
    pub fn id(&self) -> u32 {
        self.id
    }

    /// Operator's approximate tool length in millimetres, when entered. A probe tool change
    /// starts its probe this far (plus the setter clearance) above the setter.
    pub fn approx_length(&self) -> Option<f64> {
        self.approx_length
    }

    /// Id of the machine-profile crib tool this tool links to, when the file set `crib`.
    pub fn crib(&self) -> Option<&str> {
        self.crib.as_deref()
    }

    /// Diameter or kerf, in millimetres, as `campanion-path` stores it.
    pub fn path_tool(&self) -> PathTool {
        self.path_tool
    }

    /// The same cutter as an IR tool.
    pub fn ir(&self) -> &IrTool {
        &self.ir
    }

    /// Rotating-cutter diameter in millimetres. `None` for a kerf tool.
    pub fn diameter(&self) -> Option<f64> {
        self.ir.diameter()
    }

    /// Cutter profile. Omitted `shape` is [`ToolShape::Flat`]. A 2D operation ignores this.
    pub fn shape(&self) -> ToolShape {
        self.shape
    }

    /// Spindle speed in rpm. `None` when the file omits `speed`.
    pub fn speed(&self) -> Option<f64> {
        self.speed
    }

    /// Holder and head envelope. `None` when the file omits `assembly`.
    pub fn assembly(&self) -> Option<&ToolAssembly> {
        self.assembly.as_ref()
    }

    /// Wire diameter in millimetres. `None` when the tool is not a wire.
    pub fn wire_diameter(&self) -> Option<f64> {
        self.wire
    }

    /// True when the tool was declared with `wire`.
    pub fn is_wire(&self) -> bool {
        self.wire.is_some()
    }

    /// Router flute helix. `None` when the file omits `cutter_sense`.
    pub fn cutter_sense(&self) -> Option<CutterSense> {
        self.path_tool.cutter_sense()
    }

    /// Upcut length at the tip, millimetres. `None` unless the sense is compression.
    pub fn upcut_length(&self) -> Option<f64> {
        self.path_tool.upcut_length()
    }
}

/// Profile side in a job file, including `auto`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JobProfileSide {
    /// Offset into the interior.
    Inside,
    /// Offset away from the interior.
    Outside,
    /// Follow the contour with no offset.
    On,
    /// Infer inside or outside from which selected contours contain this one.
    Auto,
}

impl JobProfileSide {
    /// Fixed side when the file did not say `auto`.
    pub fn fixed(self) -> Option<ProfileSide> {
        match self {
            Self::Inside => Some(ProfileSide::Inside),
            Self::Outside => Some(ProfileSide::Outside),
            Self::On => Some(ProfileSide::On),
            Self::Auto => None,
        }
    }
}

/// What an operation asks the path engine to do. Geometry comes from the source layers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OperationKind {
    /// Profile. `side` may also be `auto`, which the runner resolves from containment.
    Profile {
        /// Inside, outside, on the contour, or auto.
        side: JobProfileSide,
    },
    /// Clear the interior of the layers.
    Pocket,
    /// Drill circles and points on the layers.
    Drill,
    /// Follow the layers on the line.
    Engrave,
    /// Clear a rectangle around the layers. No side.
    Face,
    /// Chamfer a closed contour with a V-bit. `side` is outside or inside. `On` is rejected.
    Chamfer {
        /// Inside or outside the contour.
        side: ProfileSide,
    },
    /// Parallel finish over an STL mesh. No layers and no side.
    Surface,
    /// Z-level roughing over an STL mesh. No layers and no side. `entry` defaults to a plunge.
    Rough,
    /// Waterline finish of steep walls on an STL mesh. No layers and no side. Entry is a plunge.
    Waterline,
    /// Wrap the layer contours onto a cylinder about the job rotary axis. No side.
    Wrap,
    /// Continuous rotary finish around the job rotary axis. No layers and no side.
    RotaryFinish,
    /// Raster a bitmap beside the job with per-move laser power. No layers and no side.
    LaserRaster,
    /// Fill closed contours with hatch lines, inward offsets, or both. A laser or torch kerf.
    LaserFill,
}

/// How consecutive rotary-finish passes are joined.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RotaryTravel {
    /// Alternate direction. The angle changes at the shared end of the two passes.
    Zigzag,
    /// Every pass runs from low `u` to high `u`. The angle changes on the safe retract.
    OneWay,
}

/// Axis window and angular step for a [`OperationKind::RotaryFinish`].
///
/// Lengths are millimetres. `angle_step_deg` is degrees and is not scaled by the file units.
/// `None` on either field means the run fills it in: the mesh extent for `u`, and the stepover
/// or the scallop rule for the angle.
#[derive(Clone, Copy, Debug, PartialEq)]
struct RotaryFinishGeom {
    u_min: Option<f64>,
    u_max: Option<f64>,
    angle_step_deg: Option<f64>,
    travel: RotaryTravel,
}

/// Placement and scan parameters for a [`OperationKind::LaserRaster`]. Lengths are millimetres.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct LaserRasterGeom {
    image: String,
    origin: (f64, f64),
    width: f64,
    height: f64,
    angle: f64,
    step: Option<f64>,
    overscan: f64,
    scanning_offset: f64,
    map: campanion_path::GreyMap,
    dither: Option<campanion_path::DitherMode>,
}

/// How a laser fill covers a closed shape.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum FillStyle {
    /// Parallel lines.
    Hatch,
    /// Inward offsets of the boundary.
    Offset,
    /// Offset rings and a hatch of the same region.
    Both,
}

/// Hatch and offset parameters for a [`OperationKind::LaserFill`]. Lengths are millimetres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct LaserFillGeom {
    style: FillStyle,
    step: f64,
    /// Radians from +X. Used by hatch and by both.
    angle: f64,
}

impl LaserRasterGeom {
    pub(crate) fn image(&self) -> &str {
        &self.image
    }

    pub(crate) fn origin(&self) -> (f64, f64) {
        self.origin
    }

    pub(crate) fn width(&self) -> f64 {
        self.width
    }

    pub(crate) fn height(&self) -> f64 {
        self.height
    }

    pub(crate) fn angle(&self) -> f64 {
        self.angle
    }

    pub(crate) fn step(&self) -> Option<f64> {
        self.step
    }

    pub(crate) fn overscan(&self) -> f64 {
        self.overscan
    }

    pub(crate) fn scanning_offset(&self) -> f64 {
        self.scanning_offset
    }

    pub(crate) fn map(&self) -> &campanion_path::GreyMap {
        &self.map
    }

    /// Binary dither. `None` keeps grayscale.
    pub(crate) fn dither(&self) -> Option<&campanion_path::DitherMode> {
        self.dither.as_ref()
    }
}

impl LaserFillGeom {
    pub(crate) fn style(self) -> FillStyle {
        self.style
    }

    pub(crate) fn step(self) -> f64 {
        self.step
    }

    pub(crate) fn angle(self) -> f64 {
        self.angle
    }
}

/// Cylinder and flat-frame offsets for a [`OperationKind::Wrap`]. Lengths are millimetres.
#[derive(Clone, Copy, Debug, PartialEq)]
struct WrapGeom {
    diameter: f64,
    u_offset: f64,
    v_offset: f64,
}

/// Stock left by a roughing pass, in millimetres. Zero means cut to the contour and to `depth`.
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct StockToLeave {
    wall: f64,
    floor: f64,
}

impl StockToLeave {
    /// Radial stock left on walls, in millimetres.
    pub fn wall(self) -> f64 {
        self.wall
    }

    /// Axial stock left above the floor, in millimetres.
    pub fn floor(self) -> f64 {
        self.floor
    }
}

/// Finishing pass after roughing. `step_down` is millimetres; `floor` is a pocket-only floor pass.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Finish {
    step_down: f64,
    floor: bool,
}

impl Finish {
    /// Maximum thickness of one finishing pass, in millimetres.
    pub fn step_down(self) -> f64 {
        self.step_down
    }

    /// When true, a pocket also finishes the floor.
    pub fn floor(self) -> bool {
        self.floor
    }
}

/// One layer operation. Depths, heights and feeds are millimetres after loading.
///
/// `depth` and `step_down` are a positive distance downward. They must form a legal
/// `campanion-path` depth plan (at most 1024 passes, each within 1e6 mm). A chamfer omits
/// both in the file. The stored values are then the tip depth
/// `width / tan(v_angle / 2) + tip_clearance`, and both accessors return that distance.
/// Heights on [`Self::params`] are absolute Z. [`Self::entry`] is how each pass is entered.
/// An omitted entry is a plunge. [`Self::stock_to_leave`] is millimetres of material
/// left by roughing; an omitted [`Self::finish`] means no finishing pass.
/// [`Self::face_angle`] and [`Self::margin`] describe a face or a mesh operation.
/// A rough or a waterline stores its margin (the file value, or the tool radius when omitted).
/// Other kinds store 0. [`Self::width`], [`Self::v_angle`], [`Self::tip_diameter`] and
/// [`Self::tip_clearance`] describe a chamfer. Other kinds store 0.
/// [`Self::top_z`] and [`Self::grid`] describe a rough or a waterline. Other kinds store `None`.
/// [`Self::min_slope_deg`] describes a waterline. Other kinds store 0.
/// [`Self::dwell`] is the pause at the bottom of a drill, in seconds. Other kinds store `None`.
/// On a drill, [`Self::step_down`] is the peck depth: when it is less than [`Self::depth`] the
/// drill pecks, and otherwise the drill feeds to depth in one move.
/// [`Self::onion_skin`] is the thickness left until the last depth pass. `None` means the file
/// omitted it, and the depth plan is unchanged.
/// [`Self::start_depth`] is an already-cleared pocket depth; the other kinds store 0.
/// [`Self::index_deg`] is the machine A/B angle for this operation, in degrees. `None` means the
/// file omitted it. A job with a rotary setup then runs the operation at 0°. A wrap rejects
/// `index_deg`. [`Self::cylinder_diameter`] is set only on a wrap. [`Self::u_offset`] and
/// [`Self::v_offset`] are 0 on every other kind.
/// [`Self::speed`] is the operation spindle speed in rpm. `None` means the file omitted
/// `operations[].speed`; [`Self::resolved_speed`] then uses the tool's speed.
/// [`Self::plane`] is the tilted work plane. `None` means the file omitted `plane`.
/// [`Self::tabs`] is set on a profile that leaves bridges. Other kinds store `None`.
/// Requested lead and taper on a kerf profile, in degrees.
///
/// `lead_deg` is the tilt along travel, toward the feed when positive.
/// `requested_taper_deg` is the tilt across the wall, toward the waste when positive
/// (oxy-fuel bevel uses this). When a cited chart remaps taper, [`Self::head_taper_deg`]
/// is the head angle and the requested value is unchanged. The core never supplies a chart.
/// Head travel limits come from the kinematics file the job names, not from this object.
#[derive(Clone, Debug, PartialEq)]
pub struct KerfTilt {
    lead_deg: f64,
    requested_taper_deg: f64,
    head_taper_deg: f64,
    chart_path: Option<String>,
    chart_reference: Option<String>,
}

impl KerfTilt {
    /// Tilt along travel, in degrees. Positive is toward the feed. Not scaled by `units`.
    pub fn lead_deg(&self) -> f64 {
        self.lead_deg
    }

    /// Requested taper (or bevel) across the wall, in degrees, as the job named it.
    pub fn requested_taper_deg(&self) -> f64 {
        self.requested_taper_deg
    }

    /// Head taper after an optional cited chart. Equal to the requested value when no chart is set.
    pub fn head_taper_deg(&self) -> f64 {
        self.head_taper_deg
    }

    /// Citation from the optional chart file. `None` when the job did not name a chart.
    pub fn chart_reference(&self) -> Option<&str> {
        self.chart_reference.as_deref()
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Operation {
    name: String,
    kind: OperationKind,
    layers: Vec<String>,
    tool_id: u32,
    depth: f64,
    /// Already-cleared depth below the stock surface. Zero except on pockets.
    start_depth: f64,
    step_down: f64,
    /// Thickness left until the last depth pass, in millimetres. `None` when the file omits `onion_skin`.
    onion_skin: Option<f64>,
    /// Pause at the bottom of a drill, in seconds. `None` except on a drill that sets `dwell`.
    dwell: Option<f64>,
    stepover: Option<f64>,
    /// Flat-floor scallop height in millimetres. `None` except on a surface that sets it instead of `stepover`.
    scallop_height: Option<f64>,
    /// Spacing of the regular surface samples, in millimetres. `None` except on a surface.
    sample_step: Option<f64>,
    /// Tip floor for a surface, or the deepest roughing level, in millimetres.
    /// `None` means the mesh minimum Z. Other kinds store `None`.
    floor_z: Option<f64>,
    /// Top of the roughing stock, in millimetres. `None` means the mesh maximum Z.
    /// Other kinds store `None`.
    top_z: Option<f64>,
    /// Roughing or waterline sample grid, in millimetres. `None` except on those kinds.
    /// An omitted rough grid is `min(stepover / 4, 0.5 mm)`. An omitted waterline grid is
    /// `min(step_down, 0.25 mm)`.
    grid: Option<f64>,
    /// Minimum slope kept by a waterline, in degrees from horizontal. Other kinds store `0`.
    min_slope_deg: f64,
    face_angle: f64,
    margin: f64,
    width: f64,
    v_angle: f64,
    tip_diameter: f64,
    tip_clearance: f64,
    stock_to_leave: StockToLeave,
    finish: Option<Finish>,
    entry: DepthEntry,
    feeds: Feeds,
    params: ProcessParams,
    /// Machine A/B index in degrees. `None` when the file omits `index_deg`.
    index_deg: Option<f64>,
    /// Cylinder diameter and flat-frame offsets. `None` except on a wrap.
    wrap_geom: Option<WrapGeom>,
    /// Axis window, angle step and travel. `None` except on a rotary finish.
    rotary_geom: Option<RotaryFinishGeom>,
    /// Tilted work plane. `None` when the file omits `plane`.
    plane: Option<WorkPlane>,
    /// Spindle speed in rpm. `None` when the file omits `operations[].speed`.
    speed: Option<f64>,
    /// Bridges on a profile. `None` when the file omits `tabs`, and on every other kind.
    tabs: Option<TabSpec>,
    /// Lead-in on a profile. `None` when the file omits `lead_in` (the runner then applies the default).
    lead_in: Option<Lead>,
    /// Lead-out on a profile. `None` when the file omits `lead_out`.
    lead_out: Option<Lead>,
    /// Travel direction on a profile. Other kinds store climb (unused).
    cut_direction: CutDirection,
    /// Kerf or cutter compensation on a profile. Other kinds store computed (unused).
    compensation: Compensation,
    /// Continuous tool axis. `None` except on a surface that sets `tool_axis`.
    tool_axis: Option<ToolAxis>,
    /// Raster placement. `None` except on a laser raster.
    raster: Option<LaserRasterGeom>,
    /// Vector fill. `None` except on a laser fill.
    fill: Option<LaserFillGeom>,
    /// Named abrasive auxiliary on a kerf profile. False when the file omits `abrasive`.
    abrasive: bool,
    /// Named preheat and cutting-oxygen auxiliaries on a kerf profile. False when omitted.
    preheat: bool,
    /// Shortest allowed pierce delay, in seconds, when `preheat` is true.
    min_preheat: Option<f64>,
    /// Spark gap for the first pass of a wire profile, in millimetres.
    spark_gap: Option<f64>,
    /// Supplied start hole for a wire profile, millimetres.
    start_hole: Option<(f64, f64)>,
    /// Later wire passes, each with its own spark gap, toward the finish.
    skims: Vec<WireSkim>,
    /// Flood flush on a wire profile. False when omitted.
    flush: bool,
    /// Lead and taper on a kerf profile. `None` when the file omits `tilt`.
    tilt: Option<KerfTilt>,
}

/// One skim pass on a wire profile. `spark_gap` is required; feeds and power are optional.
#[derive(Clone, Debug, PartialEq)]
pub struct WireSkim {
    spark_gap: f64,
    cut_feed: Option<f64>,
    power: Option<f64>,
}

impl WireSkim {
    /// Spark gap for this pass, millimetres.
    pub fn spark_gap(&self) -> f64 {
        self.spark_gap
    }

    /// Optional cut feed for this pass, millimetres per minute.
    pub fn cut_feed(&self) -> Option<f64> {
        self.cut_feed
    }

    /// Optional process power for this pass, an IR fraction in `0..=1`.
    pub fn power(&self) -> Option<f64> {
        self.power
    }
}

/// How a surface aims the tool, then clamps it toward +Z.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum ToolAxisMode {
    /// Lead about the side direction, then tilt about the feed.
    LeadTilt {
        /// Degrees, positive toward the feed. Not scaled by `units`.
        lead_deg: f64,
        /// Degrees, right-handed about the feed. Not scaled by `units`.
        tilt_deg: f64,
    },
    /// From the ball centre toward `point`.
    TowardPoint {
        /// Target, millimetres.
        point: Vec3,
    },
    /// From `point` through the ball centre.
    AwayFromPoint {
        /// Target, millimetres.
        point: Vec3,
    },
    /// From the ball centre toward the closest point of `curve`.
    TowardCurve {
        /// Polyline, at least two points, millimetres.
        curve: Vec<Vec3>,
    },
}

/// Tool-axis strategy for one surface. `max_tilt_deg` is in `(0, 90)`.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct ToolAxis {
    mode: ToolAxisMode,
    max_tilt_deg: f64,
}

impl ToolAxis {
    pub(crate) fn new(mode: ToolAxisMode, max_tilt_deg: f64) -> Self {
        Self { mode, max_tilt_deg }
    }

    pub(crate) fn mode(&self) -> &ToolAxisMode {
        &self.mode
    }

    /// Largest angle from +Z, in degrees.
    pub(crate) fn max_tilt_deg(&self) -> f64 {
        self.max_tilt_deg
    }
}

/// Work plane for one indexed 3+2 operation.
///
/// `origin` is millimetres in the part frame. `normal` and `x_dir` are unit directions.
/// View +X is `x_dir`, view +Z is `normal`, and the view origin is `origin`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WorkPlane {
    origin: Vec3,
    normal: Vec3,
    x_dir: Vec3,
}

impl WorkPlane {
    /// Unit `normal` and an in-plane unit `x_dir`.
    pub(crate) fn new(origin: Vec3, normal: Vec3, x_dir: Vec3) -> Self {
        Self { origin, normal, x_dir }
    }

    /// Plane origin, millimetres, part frame.
    pub fn origin(self) -> Vec3 {
        self.origin
    }

    /// Unit plane normal. In the part frame this is the tool axis.
    pub fn normal(self) -> Vec3 {
        self.normal
    }

    /// Unit view +X, lying in the plane.
    pub fn x_dir(self) -> Vec3 {
        self.x_dir
    }
}

impl Operation {
    pub fn name(&self) -> &str {
        &self.name
    }

    pub(crate) fn set_power_fraction(&mut self, power: f64) -> Result<(), JobFileError> {
        self.params = self.params.clone().power(Some(power)).map_err(|err| JobFileError::Invalid { message: err.to_string() })?;
        Ok(())
    }

    pub fn kind(&self) -> OperationKind {
        self.kind
    }

    /// Raster placement. `None` except on a laser raster.
    pub(crate) fn raster(&self) -> Option<&LaserRasterGeom> {
        self.raster.as_ref()
    }

    /// Vector fill parameters. `None` except on a laser fill.
    pub(crate) fn fill(&self) -> Option<LaserFillGeom> {
        self.fill
    }

    /// Layer names in the source part. Unique within this operation, case-sensitive.
    pub fn layers(&self) -> &[String] {
        &self.layers
    }

    pub fn tool_id(&self) -> u32 {
        self.tool_id
    }

    /// Total depth downward from the stock surface, in millimetres.
    ///
    /// A chamfer has no file `depth`. This is the tip depth
    /// `width / tan(v_angle / 2) + tip_clearance`.
    pub fn depth(&self) -> f64 {
        self.depth
    }

    /// Already-cleared pocket depth below the stock surface, in millimetres.
    /// Zero when omitted. The final depth remains measured from the stock surface.
    pub fn start_depth(&self) -> f64 {
        self.start_depth
    }

    /// Maximum thickness of one depth pass, in millimetres.
    ///
    /// A chamfer cuts the tip depth in one pass, so this matches [`Self::depth`].
    /// On a drill this is the peck depth. When it is less than [`Self::depth`] the drill pecks,
    /// and otherwise the drill feeds to depth in one move.
    pub fn step_down(&self) -> f64 {
        self.step_down
    }

    /// Thickness left until the last depth pass, in millimetres.
    ///
    /// `None` when the file omits `onion_skin`. Earlier passes then follow the ordinary depth
    /// plan. When set, those passes stop this far short of [`Self::depth`] and only the last
    /// pass reaches that depth.
    pub fn onion_skin(&self) -> Option<f64> {
        self.onion_skin
    }

    /// Pause at the bottom of a drilled hole, in seconds.
    ///
    /// `None` when the file omits `dwell`, and on every kind other than a drill. Not scaled by
    /// the file's `units`.
    pub fn dwell(&self) -> Option<f64> {
        self.dwell
    }

    /// Chamfer width, in millimetres. The horizontal leg of the bevel. Other operations store `0`.
    pub fn width(&self) -> f64 {
        self.width
    }

    /// Included angle of the V-bit, in radians. Other operations store `0`.
    pub fn v_angle(&self) -> f64 {
        self.v_angle
    }

    /// Flat tip diameter of the V-bit, in millimetres. Other operations store `0`.
    pub fn tip_diameter(&self) -> f64 {
        self.tip_diameter
    }

    /// How far the V-bit tip sits below the bevel, in millimetres. Other operations store `0`.
    pub fn tip_clearance(&self) -> f64 {
        self.tip_clearance
    }

    /// Radial stepover in millimetres.
    ///
    /// `None` when a pocket omits it, and when a surface sets [`Self::scallop_height`] instead.
    /// A face always has one: the file value, or three quarters of the tool diameter when the
    /// file omits it. A surface that sets `stepover` stores that value.
    pub fn stepover(&self) -> Option<f64> {
        self.stepover
    }

    /// Flat-floor scallop height in millimetres.
    ///
    /// `Some` only on a surface that sets `scallop_height` instead of `stepover`. The run turns
    /// this into an XY stepover. Raster spacing is measured in XY, so on a slope the real cusp
    /// is larger than this flat-floor value for the same stepover.
    pub fn scallop_height(&self) -> Option<f64> {
        self.scallop_height
    }

    /// Facing direction in radians from +X. `0` or `π/2`. Other operations store `0`.
    pub fn face_angle(&self) -> f64 {
        self.face_angle
    }

    /// Extra material around the geometry bounding box, in millimetres, on every side.
    ///
    /// A face, a surface, a rough, or a waterline sets this. A rough or a waterline that omits
    /// it stores the tool radius. Other operations store `0`.
    pub fn margin(&self) -> f64 {
        self.margin
    }

    /// Maximum gap between regular surface samples, in millimetres.
    ///
    /// `None` except on a surface. An omitted file value is half of the stepover. When the
    /// surface sets [`Self::scallop_height`] and omits `sample_step`, this stays `None` and the
    /// run uses half of the stepover resolved from that height, after the tool-diameter cap.
    pub fn sample_step(&self) -> Option<f64> {
        self.sample_step
    }

    /// Surface tip floor, or the deepest roughing or waterline level, in millimetres.
    /// `None` means the mesh minimum Z when the job runs.
    pub fn floor_z(&self) -> Option<f64> {
        self.floor_z
    }

    /// Top of the roughing or waterline stock, in millimetres. `None` means the mesh maximum Z when the job runs.
    pub fn top_z(&self) -> Option<f64> {
        self.top_z
    }

    /// Roughing or waterline sample grid, in millimetres. `None` except on those kinds.
    pub fn grid(&self) -> Option<f64> {
        self.grid
    }

    /// Minimum slope kept by a waterline, in degrees from horizontal. Other kinds return `0`.
    pub fn min_slope_deg(&self) -> f64 {
        self.min_slope_deg
    }

    /// Stock left by roughing, in millimetres. Omitted fields are zero.
    pub fn stock_to_leave(&self) -> StockToLeave {
        self.stock_to_leave
    }

    /// Finishing pass. `None` when the file omits `finish`.
    pub fn finish(&self) -> Option<Finish> {
        self.finish
    }

    /// How the tool enters each depth pass. An omitted `entry` object is [`DepthEntry::Plunge`].
    pub fn entry(&self) -> DepthEntry {
        self.entry
    }

    /// Bridges left along a profile. `None` when the file omits `tabs`, and on every other kind.
    ///
    /// Lengths are millimetres. A positive height is a bridge of that thickness. `None` or 0
    /// inside the spec is a full-depth tab.
    pub fn tabs(&self) -> Option<TabSpec> {
        self.tabs
    }

    /// Lead-in when the file set `lead_in`. `None` means the runner should apply the default.
    pub fn lead_in(&self) -> Option<Lead> {
        self.lead_in
    }

    /// Lead-out when the file set `lead_out`. `None` means the runner should apply the default.
    pub fn lead_out(&self) -> Option<Lead> {
        self.lead_out
    }

    /// Climb, conventional, or auto (auto is stored as climb). Default climb.
    pub fn cut_direction(&self) -> CutDirection {
        self.cut_direction
    }

    /// Computed or controller compensation. Default computed.
    pub fn compensation(&self) -> Compensation {
        self.compensation
    }

    /// Cut feed, and an optional plunge feed. `plunge` of `None` means "use the cut feed".
    pub fn feeds(&self) -> Feeds {
        self.feeds
    }

    /// Pierce and post delays, their toggles, and any pierce or cut height.
    pub fn params(&self) -> &ProcessParams {
        &self.params
    }

    /// True when the profile asked for the abrasive auxiliary.
    pub fn abrasive(&self) -> bool {
        self.abrasive
    }

    /// True when the profile asked for the preheat and cutting-oxygen auxiliaries.
    pub fn preheat(&self) -> bool {
        self.preheat
    }

    /// Shortest allowed pierce delay, in seconds, when [`Self::preheat`] is true.
    pub fn min_preheat(&self) -> Option<f64> {
        self.min_preheat
    }

    /// Spark gap on the first wire pass, millimetres.
    pub fn spark_gap(&self) -> Option<f64> {
        self.spark_gap
    }

    /// Start hole for a wire profile, millimetres.
    pub fn start_hole(&self) -> Option<(f64, f64)> {
        self.start_hole
    }

    /// Skim passes after the first wire pass.
    pub fn skims(&self) -> &[WireSkim] {
        &self.skims
    }

    /// True when the wire profile asked for flood flush.
    pub fn flush(&self) -> bool {
        self.flush
    }

    /// Requested lead and taper on a kerf profile. `None` when the file omits `tilt`.
    pub fn tilt(&self) -> Option<&KerfTilt> {
        self.tilt.as_ref()
    }

    /// Machine A/B index in degrees. `None` when the file omits `index_deg`.
    ///
    /// The number is not scaled by `units`. A job with a rotary setup and no index runs at 0°.
    pub fn index_deg(&self) -> Option<f64> {
        self.index_deg
    }

    /// Cylinder surface diameter in millimetres. `Some` only on a wrap.
    pub fn cylinder_diameter(&self) -> Option<f64> {
        self.wrap_geom.map(|geom| geom.diameter)
    }

    /// Added to drawing X to make the flat-frame `u`, in millimetres. `0` except on a wrap.
    pub fn u_offset(&self) -> f64 {
        match self.wrap_geom {
            Some(geom) => geom.u_offset,
            None => 0.0,
        }
    }

    /// Added to drawing Y to make the flat-frame `v`, in millimetres. `0` except on a wrap.
    pub fn v_offset(&self) -> f64 {
        match self.wrap_geom {
            Some(geom) => geom.v_offset,
            None => 0.0,
        }
    }

    /// Low end of a rotary finish along the axis, in millimetres. `None` except when the file sets `u_min`.
    pub fn u_min(&self) -> Option<f64> {
        self.rotary_geom.and_then(|geom| geom.u_min)
    }

    /// High end of a rotary finish along the axis, in millimetres. `None` except when the file sets `u_max`.
    pub fn u_max(&self) -> Option<f64> {
        self.rotary_geom.and_then(|geom| geom.u_max)
    }

    /// Rotary step in degrees. `None` except when a rotary finish sets `angle_step_deg`.
    ///
    /// Not scaled by `units`. When this and [`Self::stepover`] are both set, the run uses the stepover.
    pub fn angle_step_deg(&self) -> Option<f64> {
        self.rotary_geom.and_then(|geom| geom.angle_step_deg)
    }

    /// How a rotary finish joins passes. `None` on every other kind.
    pub fn rotary_travel(&self) -> Option<RotaryTravel> {
        self.rotary_geom.map(|geom| geom.travel)
    }

    /// Tilted work plane. `None` when the file omits `plane`.
    pub fn plane(&self) -> Option<WorkPlane> {
        self.plane
    }

    /// Continuous tool axis. `None` when the file omits `tool_axis`, and on every kind other than a surface.
    pub(crate) fn tool_axis(&self) -> Option<&ToolAxis> {
        self.tool_axis.as_ref()
    }

    /// Spindle speed in rpm from the operation. `None` when the file omits `operations[].speed`.
    pub fn speed(&self) -> Option<f64> {
        self.speed
    }

    /// Operation speed if the file sets one, otherwise the tool's speed.
    pub fn resolved_speed(&self, tool: &JobTool) -> Option<f64> {
        self.speed.or(tool.speed())
    }

    /// [`Self::params`] with [`Self::resolved_speed`] copied onto `speed` when it is set.
    pub fn params_with_speed(&self, tool: &JobTool) -> Result<ProcessParams, campanion_ir::IrError> {
        match self.resolved_speed(tool) {
            Some(rpm) => self.params.clone().speed(Some(rpm)),
            None => Ok(self.params.clone()),
        }
    }
}

/// A loaded `campanion-job/1` file.
///
/// [`Self::clearance`] and [`Self::retract`] are millimetres. They come from the optional
/// job-level `heights` object. An omitted clearance is 5 mm and an omitted retract is 2 mm.
/// Rigid placement of the source drawing, millimetres and degrees.
///
/// Rotation is applied about the drawing bounds centre, counter-clockwise, then the drawing
/// is translated by [`Self::x`], [`Self::y`]. Omitted `placement` in a job file is identity.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Placement {
    x: f64,
    y: f64,
    rotate_deg: f64,
    mirror: bool,
    scale: f64,
}

impl Placement {
    /// No rotation and no translation.
    #[must_use]
    pub fn identity() -> Self {
        Self { x: 0.0, y: 0.0, rotate_deg: 0.0, mirror: false, scale: 1.0 }
    }

    /// Build a placement. `scale` of `1` leaves the size unchanged.
    #[must_use]
    pub fn new(x: f64, y: f64, rotate_deg: f64, mirror: bool, scale: f64) -> Self {
        let scale = if scale.is_finite() && scale != 0.0 { scale } else { 1.0 };
        Self { x, y, rotate_deg, mirror, scale }
    }

    /// Translate this placement by `dx`, `dy` millimetres.
    #[must_use]
    pub fn translated(self, dx: f64, dy: f64) -> Self {
        Self { x: self.x + dx, y: self.y + dy, ..self }
    }

    /// True when this placement does not move the drawing.
    #[must_use]
    pub fn is_identity(self) -> bool {
        self.x == 0.0 && self.y == 0.0 && self.rotate_deg == 0.0 && !self.mirror && self.scale == 1.0
    }

    /// Translation along X, millimetres.
    #[must_use]
    pub fn x(self) -> f64 {
        self.x
    }

    /// Translation along Y, millimetres.
    #[must_use]
    pub fn y(self) -> f64 {
        self.y
    }

    /// Rotation, degrees, counter-clockwise about the drawing bounds centre.
    #[must_use]
    pub fn rotate_deg(self) -> f64 {
        self.rotate_deg
    }

    /// True when the part is mirrored about the Y axis through its bounds centre.
    #[must_use]
    pub fn mirror(self) -> bool {
        self.mirror
    }

    /// Uniform scale about the bounds centre. `1` leaves the size unchanged.
    #[must_use]
    pub fn scale(self) -> f64 {
        self.scale
    }
}

/// [`Self::rotary`] is the 4th-axis table, when the file has one.
/// [`Self::five_axis`] is the kinematics file and solution policy, when the file has one.
#[derive(Clone, Debug, PartialEq)]
pub struct JobFile {
    path: PathBuf,
    format: String,
    source: Source,
    units: Units,
    tolerance: Tolerance,
    tools: Vec<JobTool>,
    operations: Vec<Operation>,
    clearance: f64,
    retract: f64,
    rotary: Option<RotarySetup>,
    five_axis: Option<FiveAxisSetup>,
    fixtures: Vec<Fixture>,
    collision: CollisionSettings,
    stock: Option<StockBounds>,
    stock_model: StockModelOptions,
    sheet: Option<Sheet>,
    nest: Option<Nest>,
    placement: Option<Placement>,
    machine: Option<crate::profiles::JobMachineRef>,
    parts: Vec<crate::job_parts::JobPart>,
    job_type: Option<crate::profiles::JobType>,
    cut_order: Vec<String>,
    cut_blocks: Vec<Vec<String>>,
    contour_overrides: Vec<crate::job_parts::ContourOverride>,
    operation_extras: Vec<(String, crate::job_parts::OperationExtras)>,
    setup_hooks: crate::job_setup::SetupHooks,
}

impl JobFile {
    /// Path passed to [`load`]. Not canonicalised.
    pub fn path(&self) -> &Path {
        &self.path
    }

    pub fn format(&self) -> &str {
        &self.format
    }

    /// Parts in file order. A v1 job is migrated to a single part with one instance.
    pub fn parts(&self) -> &[crate::job_parts::JobPart] {
        &self.parts
    }

    /// Stored job type, when the file set `type`.
    pub fn job_type(&self) -> Option<crate::profiles::JobType> {
        self.job_type
    }

    /// Explicit operation order. Empty means file order.
    pub fn cut_order(&self) -> &[String] {
        &self.cut_order
    }

    /// Cut-order blocks: each nested array in `cut_order`. A block runs on one head.
    pub fn cut_blocks(&self) -> &[Vec<String>] {
        &self.cut_blocks
    }

    /// Per-contour kerf/lead/direction overrides.
    pub fn contour_overrides(&self) -> &[crate::job_parts::ContourOverride] {
        &self.contour_overrides
    }

    /// v2 operation extras (selector, real-unit power, passes, override marks).
    pub fn operation_extras(&self, name: &str) -> Option<&crate::job_parts::OperationExtras> {
        self.operation_extras.iter().find(|item| item.0 == name).map(|item| &item.1)
    }

    /// True when the job has more than one part or more than one instance.
    #[must_use]
    pub fn is_multi_part(&self) -> bool {
        self.parts.len() > 1 || self.parts.iter().any(|part| part.instances.len() > 1)
    }

    /// A single-instance view of this job for one placed copy, with operations that apply
    /// to that part, in cut order when one was stored.
    pub(crate) fn for_instance(
        &self,
        part: &crate::job_parts::JobPart,
        instance: &crate::job_parts::JobInstance,
        max_power: Option<f64>,
    ) -> Result<Self, JobFileError> {
        let mut job = self.clone();
        job.source = part.source.clone();
        job.placement = Some(instance.placement);
        job.parts = crate::job_parts::migrate_v1_parts(part.source.clone(), Some(instance.placement));
        let mut operations: Vec<Operation> = self
            .operations
            .iter()
            .filter(|op| {
                crate::job_parts::selector_includes_part(
                    self.operation_extras(op.name()).and_then(|extra| extra.selector.as_ref()),
                    &part.id,
                    op.layers(),
                )
            })
            .cloned()
            .collect();
        if !self.cut_order.is_empty() {
            operations.sort_by_key(|op| self.cut_order.iter().position(|name| name == op.name()).unwrap_or(usize::MAX));
        }
        let mut expanded = Vec::new();
        for mut op in operations {
            if let Some(power) = self.operation_extras(op.name()).and_then(|extra| extra.power) {
                let fraction = power.to_fraction(max_power).map_err(JobFileError::invalid)?;
                op.set_power_fraction(fraction)?;
            }
            let passes = self.operation_extras(op.name()).and_then(|extra| extra.passes).unwrap_or(1);
            expanded.push(op.clone());
            for n in 2..=passes {
                let mut repeat = op.clone();
                repeat.name = format!("{}#{n}", op.name());
                expanded.push(repeat);
            }
        }
        job.operations = expanded;
        job.cut_order = Vec::new();
        job.cut_blocks = Vec::new();
        Ok(job)
    }

    pub fn source(&self) -> &Source {
        &self.source
    }

    /// Unit the file was written in. Numeric fields on this value are already millimetres.
    pub fn units(&self) -> Units {
        self.units
    }

    pub fn tolerance(&self) -> Tolerance {
        self.tolerance
    }

    /// Safe height in millimetres. The default is 5 mm when the file omits `heights.clearance`.
    /// An explicit value is converted from the file's `units`.
    pub fn clearance(&self) -> f64 {
        self.clearance
    }

    /// Retract height in millimetres. The default is 2 mm when the file omits `heights.retract`.
    /// An explicit value is converted from the file's `units`. The loaded value is at most [`Self::clearance`].
    pub fn retract(&self) -> f64 {
        self.retract
    }

    pub fn tools(&self) -> &[JobTool] {
        &self.tools
    }

    pub fn operations(&self) -> &[Operation] {
        &self.operations
    }

    /// The tool with this id, if the file defines it.
    pub fn tool(&self, id: u32) -> Option<&JobTool> {
        self.tools.iter().find(|tool| tool.id() == id)
    }

    /// Fourth-axis table. `None` when the file omits `rotary`. Centre coordinates are millimetres.
    pub fn rotary(&self) -> Option<RotarySetup> {
        self.rotary
    }

    /// Five-axis kinematics and solution policy. `None` when the file omits `kinematics`.
    pub fn five_axis(&self) -> Option<&FiveAxisSetup> {
        self.five_axis.as_ref()
    }

    /// Fixtures in the part frame. Empty when the file omits `fixtures`.
    pub fn fixtures(&self) -> &[Fixture] {
        &self.fixtures
    }

    /// Collision sampling. Defaults apply when the file omits `collision`.
    pub fn collision(&self) -> CollisionSettings {
        self.collision
    }

    /// Explicit stock box in the part frame. `None` when the file omits `stock`.
    pub fn stock(&self) -> Option<StockBounds> {
        self.stock
    }

    /// In-process stock model options. The cell and the enabled flag are `None` when omitted.
    pub fn stock_model(&self) -> StockModelOptions {
        self.stock_model
    }

    /// True when `run` should build the Z-dexel.
    ///
    /// An omitted `enabled` is true when [`Self::stock`] is set, and false otherwise.
    pub fn stock_model_enabled(&self) -> bool {
        self.stock_model.enabled.unwrap_or(self.stock.is_some())
    }

    /// True when any mill tool carries an assembly envelope.
    pub fn has_assembly(&self) -> bool {
        self.tools.iter().any(|tool| tool.assembly.is_some())
    }

    /// Router sheet. `None` when the file omits `sheet`.
    pub fn sheet(&self) -> Option<Sheet> {
        self.sheet
    }

    /// Nesting setup. `None` when the file omits `nest`. Present only together with [`Self::sheet`].
    pub fn nest(&self) -> Option<&Nest> {
        self.nest.as_ref()
    }

    /// Rigid placement of the source drawing. `None` when the file omits `placement`.
    ///
    /// Lengths are millimetres. `rotate_deg` is counter-clockwise about the drawing bounds centre,
    /// then the drawing is translated by `x`, `y`.
    pub fn placement(&self) -> Option<Placement> {
        self.placement
    }

    /// User machine profile reference. `None` when the file omits `machine`.
    ///
    /// This is not the lathe `machine.model` block.
    pub fn machine(&self) -> Option<&crate::profiles::JobMachineRef> {
        self.machine.as_ref()
    }

    /// Optional Setup hooks (`z_zero`, datum, start-from, job origin, order rules).
    pub fn setup_hooks(&self) -> &crate::job_setup::SetupHooks {
        &self.setup_hooks
    }

    /// Reorder operations in place. Used when `order_rules` apply and `cut_order` is empty.
    pub(crate) fn sort_operations_by_key<K, F>(&mut self, key: F)
    where
        K: Ord,
        F: FnMut(&Operation) -> K,
    {
        self.operations.sort_by_key(key);
    }

    /// Drop operations that do not apply to a given instance (no matching geometry).
    pub(crate) fn retain_operations<F>(&mut self, keep: F)
    where
        F: FnMut(&Operation) -> bool,
    {
        self.operations.retain(keep);
    }

    /// Translate every placement by `dx`, `dy` millimetres (used when a datum is applied).
    pub(crate) fn shift_placements(&mut self, dx: f64, dy: f64) {
        if let Some(placement) = self.placement {
            self.placement = Some(placement.translated(dx, dy));
        }
        for part in &mut self.parts {
            for instance in &mut part.instances {
                instance.placement = instance.placement.translated(dx, dy);
            }
        }
    }
}

struct Body {
    format: String,
    source: Source,
    units: Units,
    tolerance: Tolerance,
    tools: Vec<JobTool>,
    operations: Vec<Operation>,
    clearance: f64,
    retract: f64,
    rotary: Option<RotarySetup>,
    five_axis: Option<FiveAxisSetup>,
    fixtures: Vec<Fixture>,
    collision: CollisionSettings,
    stock: Option<StockBounds>,
    stock_model: StockModelOptions,
    sheet: Option<Sheet>,
    nest: Option<Nest>,
    placement: Option<Placement>,
    machine: Option<crate::profiles::JobMachineRef>,
    parts: Vec<crate::job_parts::JobPart>,
    job_type: Option<crate::profiles::JobType>,
    cut_order: Vec<String>,
    cut_blocks: Vec<Vec<String>>,
    contour_overrides: Vec<crate::job_parts::ContourOverride>,
    operation_extras: Vec<(String, crate::job_parts::OperationExtras)>,
    setup_hooks: crate::job_setup::SetupHooks,
}

/// Read a `campanion-job/1` file. Lengths in the result are millimetres.
pub fn load(path: &Path) -> Result<JobFile, JobFileError> {
    let text = read_text(path)?;
    parse(&text, path)
}

/// Parse a `campanion-job/1` document. Lengths in the result are millimetres.
///
/// `path` is stored on the result and is used to resolve a relative source path. The text is not
/// read from that path.
pub fn parse(text: &str, path: &Path) -> Result<JobFile, JobFileError> {
    let body = parse_text(text, path)?;
    Ok(JobFile {
        path: path.to_path_buf(),
        format: body.format,
        source: body.source,
        units: body.units,
        tolerance: body.tolerance,
        tools: body.tools,
        operations: body.operations,
        clearance: body.clearance,
        retract: body.retract,
        rotary: body.rotary,
        five_axis: body.five_axis,
        fixtures: body.fixtures,
        collision: body.collision,
        stock: body.stock,
        stock_model: body.stock_model,
        sheet: body.sheet,
        nest: body.nest,
        placement: body.placement,
        machine: body.machine,
        parts: body.parts,
        job_type: body.job_type,
        cut_order: body.cut_order,
        cut_blocks: body.cut_blocks,
        contour_overrides: body.contour_overrides,
        operation_extras: body.operation_extras,
        setup_hooks: body.setup_hooks,
    })
}

/// FNV-1a 64 of `bytes`, as 16 lowercase hex digits.
///
/// Change detection only. This is not a cryptographic hash and it is not an integrity check.
#[must_use]
pub fn hash_bytes(bytes: &[u8]) -> String {
    let mut hash = FNV_OFFSET;
    for byte in bytes {
        hash ^= u64::from(*byte);
        hash = hash.wrapping_mul(FNV_PRIME);
    }
    format!("{hash:016x}")
}

/// True when [`hash_bytes`] of `bytes` is not the hash stored on `job`.
#[must_use]
pub fn source_changed(job: &JobFile, bytes: &[u8]) -> bool {
    hash_bytes(bytes) != job.source.hash
}

/// Copy of `job` whose source hash is [`hash_bytes`] of `bytes`. The file on disk is not written.
#[must_use]
pub fn with_updated_hash(job: &JobFile, bytes: &[u8]) -> JobFile {
    let mut updated = job.clone();
    let digest = hash_bytes(bytes);
    updated.source.hash = digest.clone();
    if let Some(part) = updated.parts.first_mut() {
        part.source.hash = digest;
    }
    updated
}

/// Resolved source path: an absolute `source.path` is used as written; a relative path is
/// joined to the job-file directory. `.` and `..` are folded lexically.
/// The filesystem is not consulted, so a missing part still yields a path.
#[must_use]
pub fn source_path(job: &JobFile) -> PathBuf {
    join_job_path(job, &job.source.path)
}

/// Job-file directory joined with a relative path, or the path itself when it is absolute.
/// Same folding as [`source_path`].
#[must_use]
pub fn join_job_path(job: &JobFile, path: &str) -> PathBuf {
    let joined = match job.path.parent() {
        Some(dir) => dir.join(path),
        None => PathBuf::from(path),
    };
    fold_dots(&joined)
}

fn read_text(path: &Path) -> Result<String, JobFileError> {
    let file = File::open(path).map_err(|err| JobFileError::io(path, err))?;
    if let Ok(meta) = file.metadata()
        && meta.len() > MAX_JSON_BYTES as u64
    {
        return Err(JobFileError::TooLarge { path: path.display().to_string() });
    }
    let mut bytes = Vec::new();
    file.take(MAX_JSON_BYTES as u64 + 1).read_to_end(&mut bytes).map_err(|err| JobFileError::io(path, err))?;
    if bytes.len() > MAX_JSON_BYTES {
        return Err(JobFileError::TooLarge { path: path.display().to_string() });
    }
    String::from_utf8(bytes).map_err(|_| JobFileError::invalid(format!("{} is not valid UTF-8", path.display())))
}

fn parse_text(text: &str, job_path: &Path) -> Result<Body, JobFileError> {
    let value: Value = serde_json::from_str(text).map_err(|err| JobFileError::Json { message: err.to_string() })?;
    let map = object(&value, "job").map_err(from_cli)?;
    let tag = match optional(map, "format") {
        Some(value) => as_str(value, "format tag").map_err(from_cli)?,
        None => return Err(JobFileError::invalid("missing format tag")),
    };
    let major = check_format(tag)?;
    let is_v2 = major >= 2;
    let mut keys = vec![
        "format",
        "source",
        "units",
        "tolerance",
        "heights",
        "tools",
        "operations",
        "rotary",
        "kinematics",
        "solution",
        "fixtures",
        "collision",
        "stock",
        "stock_model",
        "sheet",
        "nest",
        "placement",
        "machine",
    ];
    if is_v2 {
        keys.extend(["type", "parts", "cut_order", "contour_overrides"]);
        keys.extend(crate::job_setup::JOB_HOOK_KEYS);
    }
    check_keys(map, &keys, "job").map_err(from_cli)?;
    let units = parse_units(require(map, "units").map_err(from_cli)?)?;
    let scale = units.mm_per_unit();
    let (source, parts, placement_from_parts) = parse_source_and_parts(map, scale, is_v2)?;
    let tolerance = parse_tolerance(optional(map, "tolerance"), scale)?;
    let (clearance, retract) = parse_heights(optional(map, "heights"), scale)?;
    let rotary = parse_rotary(optional(map, "rotary"), scale)?;
    let kinematics = match optional(map, "kinematics") {
        Some(value) => Some(load_kinematics(job_path, value)?),
        None => None,
    };
    let solution_set = optional(map, "solution").is_some();
    let policy = parse_solution(optional(map, "solution"))?;
    if solution_set && kinematics.is_none() {
        return Err(JobFileError::invalid("solution needs a kinematics file"));
    }
    if kinematics.is_some() && rotary.is_some() {
        return Err(JobFileError::invalid("kinematics and rotary cannot be combined"));
    }
    let mut tools = parse_tools(require(map, "tools").map_err(from_cli)?, scale)?;
    let mut operations = parse_operations(require(map, "operations").map_err(from_cli)?, scale, &tools)?;
    resolve_tilt_charts(job_path, &mut operations)?;
    if rotary.is_none()
        && let Some(operation) = operations.iter().find(|operation| operation.index_deg().is_some())
    {
        return Err(JobFileError::invalid(format!("operation `{}`: index_deg needs a rotary setup", operation.name())));
    }
    if rotary.is_none()
        && let Some(operation) = operations.iter().find(|operation| matches!(operation.kind(), OperationKind::Wrap))
    {
        return Err(JobFileError::invalid(format!("operation `{}`: wrap needs a rotary setup", operation.name())));
    }
    if rotary.is_none()
        && let Some(operation) = operations.iter().find(|operation| matches!(operation.kind(), OperationKind::RotaryFinish))
    {
        return Err(JobFileError::invalid(format!("operation `{}`: rotary finish needs a rotary setup", operation.name())));
    }
    if let Some(operation) = operations.iter().find(|operation| operation.plane().is_some())
        && kinematics.is_none()
    {
        return Err(JobFileError::invalid(format!("operation `{}`: plane needs a kinematics file", operation.name())));
    }
    if let Some(operation) = operations.iter().find(|operation| operation.tool_axis().is_some())
        && kinematics.is_none()
    {
        return Err(JobFileError::invalid(format!("operation `{}`: tool_axis needs a kinematics file", operation.name())));
    }
    if let Some(operation) = operations.iter().find(|operation| operation.tilt().is_some()) {
        if kinematics.is_none() {
            return Err(JobFileError::invalid(format!("operation `{}`: tilt needs a kinematics file", operation.name())));
        }
        if operation.plane().is_some() {
            return Err(JobFileError::invalid(format!("operation `{}`: tilt cannot be combined with plane", operation.name())));
        }
        if operation.index_deg().is_some() {
            return Err(JobFileError::invalid(format!("operation `{}`: tilt cannot be combined with index_deg", operation.name())));
        }
        if operation.tool_axis().is_some() {
            return Err(JobFileError::invalid(format!("operation `{}`: tilt cannot be combined with tool_axis", operation.name())));
        }
    }
    if let Some(kinematics) = &kinematics {
        for operation in &operations {
            check_reachable(kinematics, policy, operation)?;
        }
    }
    resolve_ir_shapes(&mut tools, &operations)?;
    check_mesh_source(&source, &operations, &tools)?;
    for part in &parts {
        if part.source.path() != source.path() || part.source.hash() != source.hash() {
            check_mesh_source(&part.source, &operations, &tools)?;
        }
    }
    let fixtures = parse_fixtures(optional(map, "fixtures"), scale)?;
    let collision = parse_collision(optional(map, "collision"), scale)?;
    let stock = parse_stock(optional(map, "stock"), scale)?;
    let stock_model = parse_stock_model(optional(map, "stock_model"), scale)?;
    let sheet = parse_sheet(optional(map, "sheet"), scale)?;
    let nest = parse_nest(optional(map, "nest"), scale, &operations)?;
    if nest.is_some() && sheet.is_none() {
        return Err(JobFileError::invalid("nest needs a sheet"));
    }
    if nest.is_some() && rotary.is_some() {
        return Err(JobFileError::invalid("nest cannot be combined with rotary"));
    }
    if nest.is_some() && kinematics.is_some() {
        return Err(JobFileError::invalid("nest cannot be combined with kinematics"));
    }
    if nest.is_some() && source.is_stl() {
        return Err(JobFileError::invalid("nest is not valid on an STL source"));
    }
    let placement = if is_v2 {
        if optional(map, "placement").is_some() {
            return Err(JobFileError::invalid("campanion-job/2 stores placement on each part instance, not at the job root"));
        }
        placement_from_parts
    } else {
        let placement = parse_placement(optional(map, "placement"), scale)?;
        if placement.is_some() && source.is_stl() {
            return Err(JobFileError::invalid("placement is only supported on DXF, SVG and STEP sources"));
        }
        placement
    };
    let parts = if is_v2 { parts } else { crate::job_parts::migrate_v1_parts(source.clone(), placement) };
    let job_type = match optional(map, "type") {
        Some(value) => Some(crate::job_parts::parse_job_type(value)?),
        None => None,
    };
    let op_names: Vec<String> = operations.iter().map(|op| op.name().to_string()).collect();
    let (cut_order, cut_blocks) = match optional(map, "cut_order") {
        Some(value) => crate::job_parts::parse_cut_order(value, &op_names)?,
        None => (Vec::new(), Vec::new()),
    };
    let contour_overrides = match optional(map, "contour_overrides") {
        Some(value) => crate::job_parts::parse_contour_overrides(value)?,
        None => Vec::new(),
    };
    let operation_extras = if is_v2 { parse_operation_extras_array(require(map, "operations").map_err(from_cli)?, scale)? } else { Vec::new() };
    if is_v2 {
        refuse_multi_head(map)?;
    } else {
        refuse_v2_head_keys(map)?;
    }
    let machine = match optional(map, "machine") {
        Some(value) => Some(crate::profiles::parse_job_machine_ref(value).map_err(JobFileError::invalid)?),
        None => None,
    };
    let five_axis = kinematics.map(|kinematics| FiveAxisSetup { kinematics, policy });
    let stock_height = stock.map(|bounds| bounds.max().z() - bounds.min().z());
    let setup_hooks = if is_v2 { crate::job_setup::parse_setup_hooks(map, scale, stock_height)? } else { crate::job_setup::SetupHooks::default() };
    Ok(Body {
        format: tag.to_string(),
        source,
        units,
        tolerance,
        tools,
        operations,
        clearance,
        retract,
        rotary,
        five_axis,
        fixtures,
        collision,
        stock,
        stock_model,
        sheet,
        nest,
        placement,
        machine,
        parts,
        job_type,
        cut_order,
        cut_blocks,
        contour_overrides,
        operation_extras,
        setup_hooks,
    })
}

/// An STL part only accepts `surface`, `rough`, `waterline` and `rotary_finish`. Each only accepts an STL part.
/// A non-flat tool shape is rejected when a 2D operation uses that tool.
fn check_mesh_source(source: &Source, operations: &[Operation], tools: &[JobTool]) -> Result<(), JobFileError> {
    let stl = source.is_stl();
    for operation in operations {
        let mesh_op = is_mesh_op(operation.kind());
        if stl && !mesh_op {
            return Err(JobFileError::invalid("an STL source only allows surface, rough, waterline or rotary_finish operations"));
        }
        if matches!(operation.kind(), OperationKind::Surface) && !stl {
            return Err(JobFileError::invalid("surface is only valid on an STL source"));
        }
        if matches!(operation.kind(), OperationKind::Rough) && !stl {
            return Err(JobFileError::invalid("rough is only valid on an STL source"));
        }
        if matches!(operation.kind(), OperationKind::Waterline) && !stl {
            return Err(JobFileError::invalid("waterline is only valid on an STL source"));
        }
        if matches!(operation.kind(), OperationKind::RotaryFinish) && !stl {
            return Err(JobFileError::invalid("rotary finish is only valid on an STL source"));
        }
        if matches!(operation.kind(), OperationKind::LaserRaster) && stl {
            return Err(JobFileError::invalid("laser raster is not valid on an STL source"));
        }
    }
    for tool in tools {
        if tool.shape().is_flat() {
            continue;
        }
        let used_on_flat_work = operations.iter().any(|operation| operation.tool_id() == tool.id() && !is_mesh_op(operation.kind()));
        if used_on_flat_work {
            return Err(JobFileError::invalid(format!(
                "tool {} shape is only valid on a surface, rough or waterline operation, or a rotary finish",
                tool.id()
            )));
        }
    }
    Ok(())
}

fn is_mesh_op(kind: OperationKind) -> bool {
    matches!(kind, OperationKind::Surface | OperationKind::Rough | OperationKind::Waterline | OperationKind::RotaryFinish)
}

fn check_format(tag: &str) -> Result<u32, JobFileError> {
    let Some(rest) = tag.strip_prefix("campanion-job/") else {
        return Err(JobFileError::UnknownFormat { tag: tag.to_string() });
    };
    if rest.is_empty() || !rest.bytes().all(|byte| byte.is_ascii_digit()) || (rest.len() > 1 && rest.starts_with('0')) {
        return Err(JobFileError::UnknownFormat { tag: tag.to_string() });
    }
    let Ok(major) = rest.parse::<u32>() else {
        return Err(JobFileError::UnknownFormat { tag: tag.to_string() });
    };
    if major == 1 || major == 2 { Ok(major) } else { Err(JobFileError::UnsupportedVersion { found: major, supported: FORMAT_MAJOR }) }
}

fn parse_placement(value: Option<&Value>, scale: f64) -> Result<Option<Placement>, JobFileError> {
    let Some(value) = value else {
        return Ok(None);
    };
    let map = object(value, "placement").map_err(from_cli)?;
    check_keys(map, &["x", "y", "rotate_deg"], "placement").map_err(from_cli)?;
    let x = optional_scaled(map, "x", scale)?;
    let y = optional_scaled(map, "y", scale)?;
    let rotate_deg = match optional(map, "rotate_deg") {
        Some(value) => as_f64(value, "placement rotate_deg").map_err(from_cli)?,
        None => 0.0,
    };
    if ![x, y, rotate_deg].into_iter().all(f64::is_finite) {
        return Err(JobFileError::invalid("placement values must be finite"));
    }
    if x.abs() > MAX_MM || y.abs() > MAX_MM {
        return Err(JobFileError::invalid(format!("placement is outside ±{MAX_MM} mm")));
    }
    if rotate_deg.abs() > 1.0e6 {
        return Err(JobFileError::invalid("placement rotate_deg is outside ±1e6 degrees"));
    }
    Ok(Some(Placement { x, y, rotate_deg, mirror: false, scale: 1.0 }))
}

/// Placement used on a v2 part instance: may include `mirror` and `scale`.
pub(crate) fn parse_placement_value(value: Option<&Value>, scale: f64) -> Result<Option<Placement>, JobFileError> {
    let Some(value) = value else {
        return Ok(None);
    };
    let map = object(value, "placement").map_err(from_cli)?;
    check_keys(map, &["x", "y", "rotate_deg", "mirror", "scale"], "placement").map_err(from_cli)?;
    let x = optional_scaled(map, "x", scale)?;
    let y = optional_scaled(map, "y", scale)?;
    let rotate_deg = match optional(map, "rotate_deg") {
        Some(value) => as_f64(value, "placement rotate_deg").map_err(from_cli)?,
        None => 0.0,
    };
    let mirror = match optional(map, "mirror") {
        Some(value) => crate::job::as_bool(value, "placement mirror").map_err(from_cli)?,
        None => false,
    };
    let scale_factor = match optional(map, "scale") {
        Some(value) => as_f64(value, "placement scale").map_err(from_cli)?,
        None => 1.0,
    };
    if ![x, y, rotate_deg, scale_factor].into_iter().all(f64::is_finite) {
        return Err(JobFileError::invalid("placement values must be finite"));
    }
    if x.abs() > MAX_MM || y.abs() > MAX_MM {
        return Err(JobFileError::invalid(format!("placement is outside ±{MAX_MM} mm")));
    }
    if rotate_deg.abs() > 1.0e6 {
        return Err(JobFileError::invalid("placement rotate_deg is outside ±1e6 degrees"));
    }
    if scale_factor <= 0.0 || scale_factor > 1.0e6 {
        return Err(JobFileError::invalid("placement scale must be greater than zero and at most 1e6"));
    }
    Ok(Some(Placement { x, y, rotate_deg, mirror, scale: scale_factor }))
}

pub(crate) fn parse_source_for_parts(value: &Value) -> Result<Source, JobFileError> {
    parse_source(value)
}

fn parse_source_and_parts(
    map: &serde_json::Map<String, Value>,
    scale: f64,
    is_v2: bool,
) -> Result<(Source, Vec<crate::job_parts::JobPart>, Option<Placement>), JobFileError> {
    if is_v2 {
        if optional(map, "source").is_some() {
            return Err(JobFileError::invalid("campanion-job/2 uses parts[].source, not a top-level source"));
        }
        let parts = crate::job_parts::parse_parts(require(map, "parts").map_err(from_cli)?, scale)?;
        let source = parts[0].source.clone();
        let placement = parts.first().and_then(|part| part.instances.first()).map(|instance| instance.placement);
        return Ok((source, parts, placement));
    }
    let source = parse_source(require(map, "source").map_err(from_cli)?)?;
    Ok((source, Vec::new(), None))
}

fn refuse_multi_head(map: &serde_json::Map<String, Value>) -> Result<(), JobFileError> {
    let Some(machine) = optional(map, "machine") else {
        return Ok(());
    };
    let machine = object(machine, "machine").map_err(from_cli)?;
    if optional(machine, "heads").is_some() {
        return Err(JobFileError::invalid("only a single head is supported now; use machine.head, not machine.heads"));
    }
    Ok(())
}

/// Op-level `head` and tool `crib` are campanion-job/2 keys.
fn refuse_v2_head_keys(map: &serde_json::Map<String, Value>) -> Result<(), JobFileError> {
    for (key, field, what) in [("operations", "head", "operations[].head"), ("tools", "crib", "tools[].crib")] {
        if let Some(items) = optional(map, key).and_then(Value::as_array)
            && items.iter().any(|item| item.get(field).is_some())
        {
            return Err(JobFileError::invalid(format!("{what} needs a campanion-job/2 file")));
        }
    }
    Ok(())
}

fn parse_operation_extras_array(value: &Value, scale: f64) -> Result<Vec<(String, crate::job_parts::OperationExtras)>, JobFileError> {
    let Some(items) = value.as_array() else {
        return Ok(Vec::new());
    };
    let mut extras = Vec::new();
    for (index, item) in items.iter().enumerate() {
        let what = format!("operations[{index}]");
        let Ok(map) = object(item, &what) else {
            continue;
        };
        let Ok(name) = as_str(require(map, "name").map_err(from_cli)?, "name") else {
            continue;
        };
        let mut extra = crate::job_parts::OperationExtras::default();
        if let Some(value) = optional(map, "selector") {
            extra.selector = Some(crate::job_parts::parse_selector(value, &format!("{what}.selector"))?);
        }
        if let Some(value) = optional(map, "passes") {
            let number = as_f64(value, &format!("{what}.passes")).map_err(from_cli)?;
            if !number.is_finite() || number < 1.0 || number.fract() != 0.0 || number > 1_000.0 {
                return Err(JobFileError::invalid(format!("{what}.passes must be a whole number in 1..=1000")));
            }
            extra.passes = Some(number as u32);
        }
        if let Some(value) = optional(map, "overrides") {
            extra.overrides = crate::job_parts::parse_overrides(value, &format!("{what}.overrides"))?;
        }
        if let Some(value) = optional(map, "power") {
            if value.is_object() {
                extra.power = Some(parse_job_power_object(value, &format!("{what}.power"))?);
            } else {
                return Err(JobFileError::invalid(format!("{what}.power must be an object with unit and value, not a 0..=1 fraction")));
            }
        }
        if let Some(value) = optional(map, "small_hole") {
            extra.small_hole = Some(crate::job_parts::parse_small_hole(value, &format!("{what}.small_hole"), scale)?);
        }
        if let Some(value) = optional(map, "head") {
            let head = as_str(value, &format!("{what}.head")).map_err(from_cli)?;
            if head.trim().is_empty() {
                return Err(JobFileError::invalid(format!("{what}.head is empty")));
            }
            extra.head = Some(head.to_string());
        }
        if extra.selector.is_some()
            || extra.power.is_some()
            || extra.passes.is_some()
            || !extra.overrides.names.is_empty()
            || extra.small_hole.is_some()
            || extra.head.is_some()
        {
            extras.push((name.to_string(), extra));
        }
    }
    Ok(extras)
}

fn parse_job_power_object(value: &Value, what: &str) -> Result<crate::profiles::PowerValue, JobFileError> {
    let map = object(value, what).map_err(from_cli)?;
    check_keys(map, &["unit", "value"], what).map_err(from_cli)?;
    let unit_text = as_str(require(map, "unit").map_err(from_cli)?, &format!("{what}.unit")).map_err(from_cli)?;
    let unit = match unit_text {
        "percent" | "%" => crate::profiles::PowerUnit::Percent,
        "w" | "W" | "watts" => crate::profiles::PowerUnit::Watts,
        other => return Err(JobFileError::invalid(format!("{what}.unit must be percent or w, not `{other}`"))),
    };
    let number = as_f64(require(map, "value").map_err(from_cli)?, &format!("{what}.value")).map_err(from_cli)?;
    let power = crate::profiles::PowerValue { unit, value: number };
    if unit == crate::profiles::PowerUnit::Percent {
        power.to_fraction(None).map_err(JobFileError::invalid)?;
    } else if !number.is_finite() || number < 0.0 {
        return Err(JobFileError::invalid(format!("{what}.value must be a finite number that is not negative")));
    }
    Ok(power)
}

fn optional_scaled(map: &serde_json::Map<String, Value>, key: &str, scale: f64) -> Result<f64, JobFileError> {
    match optional(map, key) {
        Some(value) => {
            let number = as_f64(value, key).map_err(from_cli)?;
            if !number.is_finite() {
                return Err(JobFileError::invalid(format!("{key} must be finite")));
            }
            Ok(number * scale)
        }
        None => Ok(0.0),
    }
}

fn parse_source(value: &Value) -> Result<Source, JobFileError> {
    let map = object(value, "source").map_err(from_cli)?;
    check_keys(map, &["path", "hash", "face"], "source").map_err(from_cli)?;
    let path_value = require(map, "path").map_err(from_cli)?;
    let Some(path) = path_value.as_str() else {
        return Err(JobFileError::invalid("source path must be a string"));
    };
    check_source_path(path)?;
    let hash_text = as_str(require(map, "hash").map_err(from_cli)?, "source hash").map_err(from_cli)?;
    // `face` is model millimetres, not a file-unit length, so it is not multiplied by the job scale.
    let face = parse_source_face(path, optional(map, "face"))?;
    Ok(Source { path: path.to_string(), hash: normalize_hash(hash_text)?, face })
}

fn parse_source_face(path: &str, face: Option<&Value>) -> Result<Option<[f64; 3]>, JobFileError> {
    if path_is_step(path) {
        let Some(value) = face else {
            return Err(JobFileError::invalid("a STEP source needs `face`: a point [x, y, z] in mm on the planar face to cut"));
        };
        return Ok(Some(parse_face(value)?));
    }
    if face.is_some() {
        return Err(JobFileError::invalid("`face` only applies to STEP sources"));
    }
    Ok(None)
}

fn parse_face(value: &Value) -> Result<[f64; 3], JobFileError> {
    let Some(list) = value.as_array() else {
        return Err(JobFileError::invalid("face must be an array of 3 numbers"));
    };
    if list.len() != 3 {
        return Err(JobFileError::invalid("face must be exactly 3 numbers"));
    }
    let mut point = [0.0; 3];
    for (slot, item) in point.iter_mut().zip(list.iter()) {
        let number = as_f64(item, "face").map_err(from_cli)?;
        if !number.is_finite() {
            return Err(JobFileError::invalid("face must be finite"));
        }
        if number.abs() > MAX_MM {
            return Err(JobFileError::invalid(format!("face is outside ±{MAX_MM} mm")));
        }
        *slot = number;
    }
    Ok(point)
}

fn check_source_path(text: &str) -> Result<(), JobFileError> {
    if text.is_empty() || text.len() > MAX_SOURCE_PATH {
        return Err(JobFileError::invalid(format!("source path must be 1 to {MAX_SOURCE_PATH} bytes")));
    }
    if text.bytes().any(|byte| byte < 0x20 || byte == 0x7f) {
        return Err(JobFileError::invalid("source path has a control character"));
    }
    let path = Path::new(text);
    let mut named = false;
    for component in path.components() {
        match component {
            Component::Normal(_) => named = true,
            Component::CurDir | Component::ParentDir | Component::RootDir | Component::Prefix(_) => {}
        }
    }
    if !named {
        return Err(JobFileError::invalid("source path must name a file"));
    }
    Ok(())
}

fn normalize_hash(text: &str) -> Result<String, JobFileError> {
    if text.len() != 16 || !text.bytes().all(|byte| byte.is_ascii_hexdigit()) {
        return Err(JobFileError::invalid("source hash must be 16 hex digits"));
    }
    Ok(text.to_ascii_lowercase())
}

fn parse_units(value: &Value) -> Result<Units, JobFileError> {
    match as_str(value, "units").map_err(from_cli)? {
        "mm" => Ok(Units::Millimetre),
        "inch" => Ok(Units::Inch),
        other => Err(JobFileError::invalid(format!("unknown units `{other}`"))),
    }
}

fn parse_tolerance(value: Option<&Value>, scale: f64) -> Result<Tolerance, JobFileError> {
    // Chord defaults are already millimetres. Only an explicit `chord` is multiplied by `scale`.
    let Some(value) = value else {
        return Tolerance::with_chord(Tolerance::DEFAULT_LINEAR_MM, Tolerance::DEFAULT_ANGULAR_RAD, DEFAULT_JOB_CHORD_MM)
            .map_err(|err| JobFileError::Invalid { message: err.to_string() });
    };
    let map = object(value, "tolerance").map_err(from_cli)?;
    check_keys(map, &["linear", "angular", "chord"], "tolerance").map_err(from_cli)?;
    let linear = match optional(map, "linear") {
        Some(value) => cap_under(scale_f64(value, scale, "linear tolerance")?, MAX_MM, "linear tolerance")?,
        None => Tolerance::DEFAULT_LINEAR_MM,
    };
    let angular = match optional(map, "angular") {
        Some(value) => cap_under(as_f64(value, "angular tolerance").map_err(from_cli)?, MAX_MM, "angular tolerance")?,
        None => Tolerance::DEFAULT_ANGULAR_RAD,
    };
    let chord = match optional(map, "chord") {
        Some(value) => cap_under(scale_f64(value, scale, "chord tolerance")?, MAX_MM, "chord tolerance")?,
        None => DEFAULT_JOB_CHORD_MM,
    };
    Tolerance::with_chord(linear, angular, chord).map_err(|err| JobFileError::Invalid { message: err.to_string() })
}

/// `heights` is optional. Each omitted field keeps its millimetre default, which is already in
/// internal units, so only an explicit number is multiplied by `scale`.
fn parse_heights(value: Option<&Value>, scale: f64) -> Result<(f64, f64), JobFileError> {
    let (mut clearance, mut retract) = (DEFAULT_CLEARANCE_MM, DEFAULT_RETRACT_MM);
    if let Some(value) = value {
        let map = object(value, "heights").map_err(from_cli)?;
        check_keys(map, &["clearance", "retract"], "heights").map_err(from_cli)?;
        if let Some(value) = optional(map, "clearance") {
            clearance = scale_f64(value, scale, "clearance")?;
        }
        if let Some(value) = optional(map, "retract") {
            retract = scale_f64(value, scale, "retract")?;
        }
    }
    clearance = finite_height(clearance, "clearance")?;
    retract = finite_height(retract, "retract")?;
    if retract > clearance {
        return Err(JobFileError::invalid("retract is above clearance"));
    }
    Ok((clearance, retract))
}

fn parse_tools(value: &Value, scale: f64) -> Result<Vec<JobTool>, JobFileError> {
    let list = array(value, "tools", MAX_TOOLS)?;
    let mut tools: Vec<JobTool> = Vec::with_capacity(list.len());
    for (index, item) in list.iter().enumerate() {
        let tool = parse_tool_value(item, scale).map_err(|err| at_index("tool", index, err))?;
        if tools.iter().any(|existing| existing.id() == tool.id()) {
            return Err(JobFileError::invalid(format!("tool {index}: tool id {} is repeated", tool.id())));
        }
        tools.push(tool);
    }
    Ok(tools)
}

fn parse_tool_value(value: &Value, scale: f64) -> Result<JobTool, JobFileError> {
    let map = object(value, "tool").map_err(from_cli)?;
    check_keys(
        map,
        &["id", "name", "diameter", "kerf", "wire", "shape", "speed", "assembly", "cutter_sense", "upcut_length", "approx_length", "crib"],
        "tool",
    )
    .map_err(from_cli)?;
    let mut scaled = map.clone();
    scaled.remove("shape");
    scaled.remove("speed");
    scaled.remove("assembly");
    scaled.remove("cutter_sense");
    scaled.remove("upcut_length");
    scaled.remove("approx_length");
    scaled.remove("crib");
    scale_key(&mut scaled, "diameter", scale)?;
    scale_key(&mut scaled, "kerf", scale)?;
    scale_key(&mut scaled, "wire", scale)?;
    if optional(&scaled, "wire").is_some() {
        if optional(&scaled, "diameter").is_some() || optional(&scaled, "kerf").is_some() {
            return Err(JobFileError::invalid("tool has both a wire and a diameter or kerf"));
        }
        if optional(map, "shape").is_some() {
            return Err(JobFileError::invalid("shape is not valid on a wire tool"));
        }
        if optional(map, "assembly").is_some() {
            return Err(JobFileError::invalid("assembly is not valid on a wire tool"));
        }
        if optional(map, "cutter_sense").is_some() || optional(map, "upcut_length").is_some() {
            return Err(JobFileError::invalid("cutter_sense is not valid on a wire tool"));
        }
        let wire = scaled.remove("wire").ok_or_else(|| JobFileError::invalid("wire tool"))?;
        scaled.insert("kerf".into(), wire);
    }
    let parsed = parse_tool(&Value::Object(scaled)).map_err(from_cli)?;
    parsed.path_tool().compensation_distance().map_err(|err| JobFileError::Invalid { message: err.to_string() })?;
    let shape = parse_tool_shape(optional(map, "shape"), parsed.ir().diameter(), scale)?;
    let speed = parse_rpm(optional(map, "speed"))?;
    let assembly = parse_assembly(optional(map, "assembly"), parsed.ir().diameter(), scale)?;
    let (cutter_sense, upcut_length) =
        parse_cutter_sense(optional(map, "cutter_sense"), optional(map, "upcut_length"), parsed.ir().diameter(), assembly.as_ref(), scale)?;
    let path_tool =
        parsed.path_tool().with_cutter_sense(cutter_sense, upcut_length).map_err(|err| JobFileError::Invalid { message: err.to_string() })?;
    let ir = parsed
        .ir()
        .clone()
        .with_cutter_sense(cutter_sense.map(ir_cutter_sense), upcut_length)
        .map_err(|err| JobFileError::Invalid { message: err.to_string() })?;
    let ir =
        if optional(map, "shape").is_some() { ir.with_shape(ir_shape(shape)).map_err(|err| JobFileError::invalid(err.to_string()))? } else { ir };
    let wire = optional(map, "wire").map(|value| as_f64(value, "wire").map_err(from_cli)).transpose()?.map(|value| value * scale);
    let approx_length = match optional(map, "approx_length") {
        Some(value) => Some(positive_length(value, scale, "approx_length")?),
        None => None,
    };
    let crib = match optional(map, "crib") {
        Some(value) => {
            let text = as_str(value, "crib").map_err(from_cli)?;
            if text.trim().is_empty() {
                return Err(JobFileError::invalid("tool crib is empty"));
            }
            Some(text.to_string())
        }
        None => None,
    };
    Ok(JobTool { id: parsed.ir().id(), path_tool, ir, shape, speed, assembly, wire, approx_length, crib })
}

/// Resolve one physical cutter per tool ID before planning or writing any output.
fn resolve_ir_shapes(tools: &mut [JobTool], operations: &[Operation]) -> Result<(), JobFileError> {
    for tool in tools {
        let mut vbit: Option<(campanion_ir::ToolShape, &str)> = None;
        for op in operations.iter().filter(|op| op.tool_id() == tool.id() && matches!(op.kind(), OperationKind::Chamfer { .. })) {
            let shape = campanion_ir::ToolShape::VBit { angle: op.v_angle(), tip_diameter: op.tip_diameter() };
            if tool.ir.shape().is_some() {
                return Err(JobFileError::invalid(format!(
                    "tool {} has an explicit shape conflicting with V-bit geometry in operation `{}`",
                    tool.id(),
                    op.name()
                )));
            }
            if let Some((previous, name)) = vbit
                && previous != shape
            {
                return Err(JobFileError::invalid(format!(
                    "tool {} has conflicting V-bit geometry in operations `{name}` and `{}`; use separate tool IDs",
                    tool.id(),
                    op.name()
                )));
            }
            vbit = Some((shape, op.name()));
        }
        if tool.diameter().is_some() {
            let shape = vbit.map(|(shape, _)| shape).unwrap_or_else(|| ir_shape(tool.shape()));
            tool.ir = tool.ir.clone().with_shape(shape).map_err(|err| JobFileError::invalid(err.to_string()))?;
        }
    }
    Ok(())
}

fn ir_shape(shape: ToolShape) -> campanion_ir::ToolShape {
    match shape {
        ToolShape::Flat => campanion_ir::ToolShape::Flat {},
        ToolShape::Ball => campanion_ir::ToolShape::Ball {},
        ToolShape::Bull { corner_radius } => campanion_ir::ToolShape::Bull { corner_radius },
    }
}

fn ir_cutter_sense(sense: CutterSense) -> IrCutterSense {
    match sense {
        CutterSense::Upcut => IrCutterSense::Upcut,
        CutterSense::Downcut => IrCutterSense::Downcut,
        CutterSense::Compression => IrCutterSense::Compression,
    }
}

/// `"upcut"`, `"downcut"`, or `"compression"`. `upcut_length` is a length in file units.
fn parse_cutter_sense(
    sense_value: Option<&Value>,
    length_value: Option<&Value>,
    diameter: Option<f64>,
    assembly: Option<&ToolAssembly>,
    scale: f64,
) -> Result<(Option<CutterSense>, Option<f64>), JobFileError> {
    if sense_value.is_none() && length_value.is_none() {
        return Ok((None, None));
    }
    let Some(diameter) = diameter else {
        return Err(JobFileError::invalid("cutter_sense is only valid on a diameter tool"));
    };
    let Some(sense_value) = sense_value else {
        return Err(JobFileError::invalid("upcut_length is only valid with compression"));
    };
    let sense = match as_str(sense_value, "cutter_sense").map_err(from_cli)? {
        "upcut" => CutterSense::Upcut,
        "downcut" => CutterSense::Downcut,
        "compression" => CutterSense::Compression,
        other => return Err(JobFileError::invalid(format!("unknown cutter_sense `{other}`"))),
    };
    let upcut_length = match length_value {
        Some(value) => Some(positive_length(value, scale, "upcut_length")?),
        None => None,
    };
    let stickout = assembly.map(ToolAssembly::stickout);
    let flute_length = assembly.map(ToolAssembly::flute_length);
    campanion_path::check_cutter_sense(Some(diameter), stickout, flute_length, Some(sense), upcut_length)
        .map_err(|err| JobFileError::Invalid { message: err.to_string() })?;
    Ok((Some(sense), upcut_length))
}

/// `"flat"`, `"ball"`, or `{"bull": corner_radius}`. The corner radius is a length in file units.
fn parse_tool_shape(value: Option<&Value>, diameter: Option<f64>, scale: f64) -> Result<ToolShape, JobFileError> {
    let Some(value) = value else {
        return Ok(ToolShape::Flat);
    };
    let Some(diameter) = diameter else {
        return Err(JobFileError::invalid("shape is only valid on a diameter tool"));
    };
    let radius = diameter * 0.5;
    if let Some(text) = value.as_str() {
        return match text {
            "flat" => Ok(ToolShape::Flat),
            "ball" => Ok(ToolShape::Ball),
            other => Err(JobFileError::invalid(format!("unknown tool shape `{other}`"))),
        };
    }
    if !value.is_object() {
        return Err(JobFileError::invalid("tool shape must be \"flat\", \"ball\" or {\"bull\": corner_radius}"));
    }
    let map = object(value, "shape").map_err(from_cli)?;
    check_keys(map, &["bull"], "shape").map_err(from_cli)?;
    let Some(corner_value) = optional(map, "bull") else {
        return Err(JobFileError::invalid("tool shape object needs a bull corner radius"));
    };
    let corner = positive_length(corner_value, scale, "bull corner radius")?;
    if corner >= radius {
        return Err(JobFileError::invalid("bull corner radius must be less than the tool radius"));
    }
    Ok(ToolShape::Bull { corner_radius: corner })
}

fn parse_assembly(value: Option<&Value>, diameter: Option<f64>, scale: f64) -> Result<Option<ToolAssembly>, JobFileError> {
    let Some(value) = value else {
        return Ok(None);
    };
    let Some(tool_diameter) = diameter else {
        return Err(JobFileError::invalid("assembly is not valid on a kerf tool"));
    };
    let map = object(value, "assembly").map_err(from_cli)?;
    check_keys(map, &["stickout", "flute_length", "shank_diameter", "holder", "head"], "assembly").map_err(from_cli)?;
    let stickout = positive_length(require(map, "stickout").map_err(from_cli)?, scale, "stickout")?;
    let flute_length = match optional(map, "flute_length") {
        Some(value) => positive_length(value, scale, "flute_length")?,
        None => stickout,
    };
    if flute_length > stickout {
        return Err(JobFileError::invalid("flute_length must be at most stickout"));
    }
    let shank_diameter = match optional(map, "shank_diameter") {
        Some(value) => cap_under(non_negative_length(value, scale, "shank_diameter")?, MAX_MM, "shank_diameter")?,
        None => tool_diameter,
    };
    let holder_value = require(map, "holder").map_err(from_cli)?;
    let holder = parse_holder_stack(holder_value, scale)?;
    let head = match optional(map, "head") {
        Some(value) => Some(parse_holder_segment(value, scale, "head")?),
        None => None,
    };
    Ok(Some(ToolAssembly { stickout, flute_length, shank_diameter, holder, head }))
}

fn parse_holder_stack(value: &Value, scale: f64) -> Result<Vec<HolderSegment>, JobFileError> {
    let list = array(value, "holder", MAX_HOLDER_SEGMENTS)?;
    if list.is_empty() {
        return Err(JobFileError::invalid("holder needs at least one segment"));
    }
    let mut holder = Vec::with_capacity(list.len());
    for (index, item) in list.iter().enumerate() {
        let segment = parse_holder_segment(item, scale, "holder").map_err(|err| at_index("holder", index, err))?;
        holder.push(segment);
    }
    Ok(holder)
}

fn parse_holder_segment(value: &Value, scale: f64, what: &str) -> Result<HolderSegment, JobFileError> {
    let map = object(value, what).map_err(from_cli)?;
    check_keys(map, &["diameter", "length"], what).map_err(from_cli)?;
    let diameter = positive_length(require(map, "diameter").map_err(from_cli)?, scale, &format!("{what} diameter"))?;
    let length = positive_length(require(map, "length").map_err(from_cli)?, scale, &format!("{what} length"))?;
    Ok(HolderSegment { diameter, length })
}

fn parse_fixtures(value: Option<&Value>, scale: f64) -> Result<Vec<Fixture>, JobFileError> {
    let Some(value) = value else {
        return Ok(Vec::new());
    };
    let list = array(value, "fixtures", MAX_FIXTURES)?;
    let mut fixtures = Vec::with_capacity(list.len());
    for (index, item) in list.iter().enumerate() {
        let fixture = parse_fixture(item, scale).map_err(|err| at_index("fixture", index, err))?;
        if fixtures.iter().any(|existing: &Fixture| existing.name == fixture.name) {
            return Err(JobFileError::invalid(format!("fixture name `{}` is repeated", fixture.name)));
        }
        fixtures.push(fixture);
    }
    Ok(fixtures)
}

fn parse_fixture(value: &Value, scale: f64) -> Result<Fixture, JobFileError> {
    let map = object(value, "fixture").map_err(from_cli)?;
    check_keys(map, &["name", "path", "hash", "box"], "fixture").map_err(from_cli)?;
    let name = required_name(as_str(require(map, "name").map_err(from_cli)?, "fixture name").map_err(from_cli)?, "fixture name").map_err(from_cli)?;
    let has_mesh = optional(map, "path").is_some() || optional(map, "hash").is_some();
    let has_box = optional(map, "box").is_some();
    if has_mesh && has_box {
        return Err(JobFileError::invalid("fixture cannot have both a mesh and a box"));
    }
    let kind = if has_box {
        parse_fixture_box(require(map, "box").map_err(from_cli)?, scale)?
    } else if has_mesh {
        parse_fixture_stl(map)?
    } else {
        return Err(JobFileError::invalid("fixture needs a mesh (path and hash) or a box"));
    };
    Ok(Fixture { name, kind })
}

fn parse_fixture_stl(map: &Map<String, Value>) -> Result<FixtureKind, JobFileError> {
    let path_value = require(map, "path").map_err(from_cli)?;
    let Some(path) = path_value.as_str() else {
        return Err(JobFileError::invalid("fixture path must be a string"));
    };
    check_source_path(path)?;
    if !path_is_stl(path) {
        return Err(JobFileError::invalid("fixture path must be an STL file"));
    }
    let hash_text = as_str(require(map, "hash").map_err(from_cli)?, "fixture hash").map_err(from_cli)?;
    Ok(FixtureKind::Stl { path: path.to_string(), hash: normalize_hash(hash_text)? })
}

fn parse_fixture_box(value: &Value, scale: f64) -> Result<FixtureKind, JobFileError> {
    let map = object(value, "box").map_err(from_cli)?;
    check_keys(map, &["min", "max"], "box").map_err(from_cli)?;
    let min = parse_box_corner(require(map, "min").map_err(from_cli)?, scale, "box min")?;
    let max = parse_box_corner(require(map, "max").map_err(from_cli)?, scale, "box max")?;
    if max.x() < min.x() || max.y() < min.y() || max.z() < min.z() {
        return Err(JobFileError::invalid("fixture box max must be at least min"));
    }
    Ok(FixtureKind::Box { min, max })
}

fn parse_box_corner(value: &Value, scale: f64, what: &str) -> Result<Vec3, JobFileError> {
    let list = array(value, what, 3)?;
    if list.len() != 3 {
        return Err(JobFileError::invalid(format!("{what} must be exactly 3 numbers")));
    }
    let mut coords = [0.0; 3];
    for (slot, item) in coords.iter_mut().zip(list.iter()) {
        let scaled = scale_f64(item, scale, what)?;
        *slot = finite_height(scaled, what)?;
    }
    Vec3::new(coords[0], coords[1], coords[2]).map_err(|err| JobFileError::Invalid { message: err.to_string() })
}

fn parse_collision(value: Option<&Value>, scale: f64) -> Result<CollisionSettings, JobFileError> {
    let mut settings = CollisionSettings::default_values();
    let Some(value) = value else {
        return Ok(settings);
    };
    let map = object(value, "collision").map_err(from_cli)?;
    check_keys(map, &["clearance", "sample_step", "max_angle_step_deg"], "collision").map_err(from_cli)?;
    if let Some(value) = optional(map, "clearance") {
        settings.clearance = cap_under(non_negative_length(value, scale, "collision clearance")?, MAX_MM, "collision clearance")?;
    }
    if let Some(value) = optional(map, "sample_step") {
        settings.sample_step = positive_length(value, scale, "collision sample_step")?;
    }
    if let Some(value) = optional(map, "max_angle_step_deg") {
        let degrees = as_f64(value, "max_angle_step_deg").map_err(from_cli)?;
        if !(degrees > 0.0 && degrees <= 180.0) {
            return Err(JobFileError::invalid("collision max_angle_step_deg must be in (0, 180]"));
        }
        settings.max_angle_step_deg = degrees;
    }
    Ok(settings)
}

fn parse_stock(value: Option<&Value>, scale: f64) -> Result<Option<StockBounds>, JobFileError> {
    let Some(value) = value else {
        return Ok(None);
    };
    let map = object(value, "stock").map_err(from_cli)?;
    check_keys(map, &["box"], "stock").map_err(from_cli)?;
    let boxed = object(require(map, "box").map_err(from_cli)?, "stock box").map_err(from_cli)?;
    check_keys(boxed, &["min", "max"], "stock box").map_err(from_cli)?;
    let min = parse_box_corner(require(boxed, "min").map_err(from_cli)?, scale, "stock box min")?;
    let max = parse_box_corner(require(boxed, "max").map_err(from_cli)?, scale, "stock box max")?;
    if !(max.x() > min.x() && max.y() > min.y() && max.z() > min.z()) {
        return Err(JobFileError::invalid("stock box max must be greater than min"));
    }
    Ok(Some(StockBounds { min, max }))
}

fn parse_stock_model(value: Option<&Value>, scale: f64) -> Result<StockModelOptions, JobFileError> {
    let Some(value) = value else {
        return Ok(StockModelOptions { cell: None, enabled: None });
    };
    let map = object(value, "stock_model").map_err(from_cli)?;
    check_keys(map, &["cell", "enabled"], "stock_model").map_err(from_cli)?;
    let cell = match optional(map, "cell") {
        Some(value) => Some(positive_length(value, scale, "stock_model.cell")?),
        None => None,
    };
    let enabled = match optional(map, "enabled") {
        Some(value) => Some(as_bool(value, "stock_model.enabled").map_err(from_cli)?),
        None => None,
    };
    Ok(StockModelOptions { cell, enabled })
}

fn parse_sheet(value: Option<&Value>, scale: f64) -> Result<Option<Sheet>, JobFileError> {
    let Some(value) = value else {
        return Ok(None);
    };
    let map = object(value, "sheet").map_err(from_cli)?;
    check_keys(map, &["width", "height"], "sheet").map_err(from_cli)?;
    let width = positive_length(require(map, "width").map_err(from_cli)?, scale, "sheet width")?;
    let height = positive_length(require(map, "height").map_err(from_cli)?, scale, "sheet height")?;
    Ok(Some(Sheet { width, height }))
}

fn parse_nest(value: Option<&Value>, scale: f64, operations: &[Operation]) -> Result<Option<Nest>, JobFileError> {
    let Some(value) = value else {
        return Ok(None);
    };
    let map = object(value, "nest").map_err(from_cli)?;
    check_keys(map, &["shape", "gap", "margin", "tool_radius", "keep_out", "parts"], "nest").map_err(from_cli)?;
    let shape = match optional(map, "shape") {
        None => NestShape::Rect,
        Some(value) => match as_str(value, "nest shape").map_err(from_cli)? {
            "rect" => NestShape::Rect,
            "contour" => NestShape::Contour,
            other => return Err(JobFileError::invalid(format!("unknown nest shape `{other}`"))),
        },
    };
    let gap = match optional(map, "gap") {
        Some(value) => cap_under(non_negative_length(value, scale, "nest gap")?, MAX_MM, "nest gap")?,
        None => 0.0,
    };
    let margin = match optional(map, "margin") {
        Some(value) => cap_under(non_negative_length(value, scale, "nest margin")?, MAX_MM, "nest margin")?,
        None => 0.0,
    };
    let tool_radius = match optional(map, "tool_radius") {
        Some(value) => Some(cap_under(non_negative_length(value, scale, "nest tool_radius")?, MAX_MM, "nest tool_radius")?),
        None => None,
    };
    let keep_out = parse_keep_outs(optional(map, "keep_out"), scale)?;
    let parts = parse_nest_parts(optional(map, "parts"), scale, operations)?;
    Ok(Some(Nest { shape, gap, margin, tool_radius, keep_out, parts }))
}

fn parse_keep_outs(value: Option<&Value>, scale: f64) -> Result<Vec<NestKeepOut>, JobFileError> {
    let Some(value) = value else {
        return Ok(Vec::new());
    };
    let list = array(value, "keep_out", MAX_KEEP_OUTS)?;
    let mut keep_out = Vec::with_capacity(list.len());
    for (index, item) in list.iter().enumerate() {
        let rect = parse_keep_out(item, scale).map_err(|err| at_index("keep-out", index, err))?;
        keep_out.push(rect);
    }
    Ok(keep_out)
}

fn parse_keep_out(value: &Value, scale: f64) -> Result<NestKeepOut, JobFileError> {
    let map = object(value, "keep-out").map_err(from_cli)?;
    check_keys(map, &["min", "max"], "keep-out").map_err(from_cli)?;
    let (min_x, min_y) = parse_xy(require(map, "min").map_err(from_cli)?, scale, "keep-out min")?;
    let (max_x, max_y) = parse_xy(require(map, "max").map_err(from_cli)?, scale, "keep-out max")?;
    if !(max_x > min_x && max_y > min_y) {
        return Err(JobFileError::invalid("keep-out max must be greater than min"));
    }
    Ok(NestKeepOut { min_x, min_y, max_x, max_y })
}

fn parse_xy(value: &Value, scale: f64, what: &str) -> Result<(f64, f64), JobFileError> {
    let list = array(value, what, 2)?;
    if list.len() != 2 {
        return Err(JobFileError::invalid(format!("{what} must be exactly 2 numbers")));
    }
    let Some(x_value) = list.first() else {
        return Err(JobFileError::invalid(format!("{what} must be exactly 2 numbers")));
    };
    let Some(y_value) = list.get(1) else {
        return Err(JobFileError::invalid(format!("{what} must be exactly 2 numbers")));
    };
    let x = finite_height(scale_f64(x_value, scale, what)?, what)?;
    let y = finite_height(scale_f64(y_value, scale, what)?, what)?;
    Ok((x, y))
}

fn parse_nest_parts(value: Option<&Value>, scale: f64, operations: &[Operation]) -> Result<Vec<NestPart>, JobFileError> {
    let Some(value) = value else {
        return Ok(Vec::new());
    };
    let list = array(value, "nest parts", MAX_NEST_PARTS)?;
    let mut parts = Vec::with_capacity(list.len());
    let mut used_operations: Vec<String> = Vec::new();
    for (index, item) in list.iter().enumerate() {
        let part = parse_nest_part(item, scale, operations, &mut used_operations).map_err(|err| at_index("nest part", index, err))?;
        if parts.iter().any(|existing: &NestPart| existing.name == part.name) {
            return Err(JobFileError::invalid(format!("nest part name `{}` is repeated", part.name)));
        }
        parts.push(part);
    }
    Ok(parts)
}

fn parse_nest_part(value: &Value, scale: f64, operations: &[Operation], used_operations: &mut Vec<String>) -> Result<NestPart, JobFileError> {
    let map = object(value, "nest part").map_err(from_cli)?;
    check_keys(map, &["name", "source", "hash", "layers", "operations", "width", "height", "rotation_step_deg"], "nest part").map_err(from_cli)?;
    let name =
        required_name(as_str(require(map, "name").map_err(from_cli)?, "nest part name").map_err(from_cli)?, "nest part name").map_err(from_cli)?;
    let rotation_step_deg = parse_rotation_step(optional(map, "rotation_step_deg"))?;
    let has_size = map.contains_key("width") || map.contains_key("height");
    let has_operations = map.contains_key("operations");
    let has_source = map.contains_key("source") || map.contains_key("hash");
    let modes = usize::from(has_size) + usize::from(has_operations) + usize::from(has_source);
    if modes != 1 {
        return Err(JobFileError::invalid(format!("nest part `{name}` needs a source, operations, or width and height")));
    }
    if map.contains_key("layers") && !has_source {
        return Err(JobFileError::invalid(format!("nest part `{name}`: layers need a source")));
    }
    let geom = if has_size {
        let width = positive_length(require(map, "width").map_err(from_cli)?, scale, "nest part width")?;
        let height = positive_length(require(map, "height").map_err(from_cli)?, scale, "nest part height")?;
        NestPartGeom::Rectangle { width, height }
    } else if has_operations {
        let names = parse_name_list(require(map, "operations").map_err(from_cli)?, "operations")?;
        for op_name in &names {
            let Some(operation) = operations.iter().find(|operation| operation.name() == op_name) else {
                return Err(JobFileError::invalid(format!("nest part `{name}`: unknown operation `{op_name}`")));
            };
            if is_mesh_op(operation.kind()) {
                return Err(JobFileError::invalid(format!("nest part `{name}`: operation `{op_name}` has no layer geometry")));
            }
            if used_operations.iter().any(|existing| existing == op_name) {
                return Err(JobFileError::invalid(format!("nest part `{name}`: operation `{op_name}` is already nested")));
            }
            used_operations.push(op_name.clone());
        }
        NestPartGeom::Operations { names }
    } else {
        let path_value = require(map, "source").map_err(from_cli)?;
        let Some(path) = path_value.as_str() else {
            return Err(JobFileError::invalid(format!("nest part `{name}`: source must be a string")));
        };
        check_source_path(path)?;
        let hash_text = as_str(require(map, "hash").map_err(from_cli)?, "nest part hash").map_err(from_cli)?;
        let layers = match optional(map, "layers") {
            Some(value) => Some(parse_name_list(value, "layers")?),
            None => None,
        };
        NestPartGeom::Source { path: path.to_string(), hash: normalize_hash(hash_text)?, layers }
    };
    Ok(NestPart { name, geom, rotation_step_deg })
}

fn parse_rotation_step(value: Option<&Value>) -> Result<f64, JobFileError> {
    let Some(value) = value else {
        return Ok(90.0);
    };
    let degrees = as_f64(value, "rotation_step_deg").map_err(from_cli)?;
    if degrees == 0.0 || degrees == 90.0 || degrees == 180.0 {
        Ok(degrees)
    } else {
        Err(JobFileError::invalid("rotation_step_deg must be 0, 90 or 180"))
    }
}

fn parse_name_list(value: &Value, what: &str) -> Result<Vec<String>, JobFileError> {
    let list = array(value, what, MAX_LAYERS)?;
    if list.is_empty() {
        return Err(JobFileError::invalid(format!("{what} must not be empty")));
    }
    let mut names = Vec::with_capacity(list.len());
    for item in list {
        let text = as_str(item, what).map_err(from_cli)?;
        let name = required_name(text, what).map_err(from_cli)?;
        if names.iter().any(|existing| existing == &name) {
            return Err(JobFileError::invalid(format!("{what} `{name}` is repeated")));
        }
        names.push(name);
    }
    Ok(names)
}

fn parse_operations(value: &Value, scale: f64, tools: &[JobTool]) -> Result<Vec<Operation>, JobFileError> {
    let list = array(value, "operations", MAX_OPERATIONS)?;
    let mut operations: Vec<Operation> = Vec::with_capacity(list.len());
    for (index, item) in list.iter().enumerate() {
        let operation = parse_operation(item, scale, tools).map_err(|err| at_index("operation", index, err))?;
        if operations.iter().any(|existing| existing.name() == operation.name()) {
            return Err(JobFileError::invalid(format!("operation {index}: name `{}` is repeated", operation.name())));
        }
        operations.push(operation);
    }
    Ok(operations)
}

fn parse_operation(value: &Value, scale: f64, tools: &[JobTool]) -> Result<Operation, JobFileError> {
    let map = object(value, "operation").map_err(from_cli)?;
    check_keys(
        map,
        &[
            "name",
            "type",
            "layers",
            "side",
            "tool_id",
            "depth",
            "start_depth",
            "dwell",
            "step_down",
            "onion_skin",
            "stepover",
            "scallop_height",
            "sample_step",
            "angle_deg",
            "margin",
            "floor_z",
            "top_z",
            "grid",
            "min_slope_deg",
            "width",
            "v_angle_deg",
            "tip_diameter",
            "tip_clearance",
            "stock_to_leave",
            "finish",
            "entry",
            "feeds",
            "cut_height",
            "pierce_height",
            "timing",
            "power",
            "index_deg",
            "diameter",
            "u_offset",
            "v_offset",
            "u_min",
            "u_max",
            "angle_step_deg",
            "direction",
            "plane",
            "speed",
            "tabs",
            "lead_in",
            "lead_out",
            "compensation",
            "tool_axis",
            "image",
            "origin",
            "height",
            "pixel_size",
            "step",
            "overscan",
            "scanning_offset",
            "grey_map",
            "dither",
            "fill",
            "abrasive",
            "preheat",
            "min_preheat",
            "spark_gap",
            "start_hole",
            "skims",
            "flush",
            "tilt",
            "pierce_type",
            "selector",
            "passes",
            "overrides",
            "small_hole",
            "head",
        ],
        "operation",
    )
    .map_err(from_cli)?;
    let name_value = require(map, "name").map_err(from_cli)?;
    let name = required_name(as_str(name_value, "operation name").map_err(from_cli)?, "operation name").map_err(from_cli)?;
    let index_deg = parse_index_deg(optional(map, "index_deg"))?;
    let speed = parse_rpm(optional(map, "speed"))?;
    let kind = parse_kind(map)?;
    if optional(map, "start_depth").is_some() && !matches!(kind, OperationKind::Pocket) {
        return Err(op_invalid(&name, "start_depth is only valid on a pocket"));
    }
    if optional(map, "tabs").is_some() && !matches!(kind, OperationKind::Profile { .. }) {
        return Err(op_invalid(&name, "tabs is only valid on a profile"));
    }
    if (optional(map, "lead_in").is_some() || optional(map, "lead_out").is_some()) && !matches!(kind, OperationKind::Profile { .. }) {
        return Err(op_invalid(&name, "leads are only valid on a profile"));
    }
    if optional(map, "compensation").is_some() && !matches!(kind, OperationKind::Profile { .. }) {
        return Err(op_invalid(&name, "compensation is only valid on a profile"));
    }
    if optional(map, "tool_axis").is_some() && !matches!(kind, OperationKind::Surface) {
        return Err(JobFileError::invalid("tool_axis is only valid on a surface"));
    }
    if optional(map, "tilt").is_some() && !matches!(kind, OperationKind::Profile { .. }) {
        return Err(op_invalid(&name, "tilt is only valid on a kerf profile"));
    }
    let dwell = parse_dwell(optional(map, "dwell"), kind)?;
    let plane = take_plane(&name, map, &kind, index_deg.is_some(), scale)?;
    if matches!(kind, OperationKind::Surface) {
        return Ok(attach_plane(with_speed(with_index(finish_surface(name, map, scale, tools)?, index_deg), speed), plane));
    }
    if matches!(kind, OperationKind::Rough) {
        return Ok(attach_plane(with_speed(with_index(finish_rough(name, map, scale, tools)?, index_deg), speed), plane));
    }
    if matches!(kind, OperationKind::Waterline) {
        return Ok(attach_plane(with_speed(with_index(finish_waterline(name, map, scale, tools)?, index_deg), speed), plane));
    }
    if matches!(kind, OperationKind::Wrap) {
        return Ok(attach_plane(with_speed(finish_wrap(name, map, scale, tools)?, speed), plane));
    }
    if matches!(kind, OperationKind::RotaryFinish) {
        return Ok(attach_plane(with_speed(finish_rotary(name, map, scale, tools)?, speed), plane));
    }
    if matches!(kind, OperationKind::LaserRaster) {
        return Ok(attach_plane(with_speed(with_index(finish_laser_raster(name, map, scale, tools)?, index_deg), speed), plane));
    }
    if matches!(kind, OperationKind::LaserFill) {
        return Ok(attach_plane(with_speed(with_index(finish_laser_fill(name, map, scale, tools)?, index_deg), speed), plane));
    }
    for key in ["image", "origin", "height", "pixel_size", "step", "overscan", "scanning_offset", "grey_map", "dither"] {
        if optional(map, key).is_some() {
            return Err(JobFileError::invalid(format!("{key} is only valid on a laser raster")));
        }
    }
    if optional(map, "fill").is_some() {
        return Err(JobFileError::invalid("fill is only valid on a laser fill"));
    }
    if optional(map, "sample_step").is_some() {
        return Err(JobFileError::invalid("sample_step is only valid on a surface"));
    }
    if optional(map, "scallop_height").is_some() {
        return Err(JobFileError::invalid("scallop_height is only valid on a surface"));
    }
    if optional(map, "floor_z").is_some() {
        return Err(JobFileError::invalid("floor_z is only valid on a surface, a rough or a waterline"));
    }
    if optional(map, "top_z").is_some() {
        return Err(JobFileError::invalid("top_z is only valid on a rough or a waterline"));
    }
    if optional(map, "grid").is_some() {
        return Err(JobFileError::invalid("grid is only valid on a rough or a waterline"));
    }
    if optional(map, "min_slope_deg").is_some() {
        return Err(JobFileError::invalid("min_slope_deg is only valid on a waterline"));
    }
    if optional(map, "diameter").is_some() {
        return Err(JobFileError::invalid("diameter is only valid on a wrap"));
    }
    if optional(map, "u_offset").is_some() {
        return Err(JobFileError::invalid("u_offset is only valid on a wrap"));
    }
    if optional(map, "v_offset").is_some() {
        return Err(JobFileError::invalid("v_offset is only valid on a wrap"));
    }
    for key in ["u_min", "u_max", "angle_step_deg"] {
        if optional(map, key).is_some() {
            return Err(JobFileError::invalid(format!("{key} is only valid on a rotary finish")));
        }
    }
    if optional(map, "direction").is_some() && !matches!(kind, OperationKind::Profile { .. }) {
        return Err(JobFileError::invalid("direction is only valid on a profile or a rotary finish"));
    }
    reject_chamfer_cut_keys(map, kind)?;
    let layers = parse_operation_layers(map)?;
    let tool_id = as_u32(require(map, "tool_id").map_err(from_cli)?, "tool_id").map_err(from_cli)?;
    let tool = tools.iter().find(|tool| tool.id() == tool_id).ok_or_else(|| JobFileError::invalid(format!("unknown tool {tool_id}")))?;
    let chamfer = parse_chamfer(map, kind, tool, scale)?;
    let (depth, step_down, start_depth) = parse_depth_and_step(map, kind, scale, chamfer.tip_depth)?;
    let stepover = parse_stepover(optional(map, "stepover"), kind, tool, scale)?;
    let face_angle = parse_face_angle(optional(map, "angle_deg"), kind)?;
    let margin = parse_margin(optional(map, "margin"), kind, scale)?;
    let stock_to_leave = parse_stock_to_leave(optional(map, "stock_to_leave"), kind, depth, scale)?;
    if start_depth > 0.0 && start_depth >= depth - stock_to_leave.floor() {
        return Err(JobFileError::invalid("start_depth must be less than depth - stock_to_leave floor"));
    }
    let finish = parse_finish(optional(map, "finish"), kind, depth, start_depth, scale)?;
    let entry = parse_entry(optional(map, "entry"), scale)?;
    let feeds = parse_operation_feeds(require(map, "feeds").map_err(from_cli)?, scale)?;
    let params = parse_timing(map, scale, tool, kind)?;
    let abrasive = parse_abrasive(optional(map, "abrasive"), &name, &kind, tool)?;
    let (preheat, min_preheat) = parse_preheat(map, &name, &kind, tool, abrasive)?;
    if preheat && !params.pierce_process_on_during_delay() {
        return Err(op_invalid(&name, "preheat requires pierce_process_on_during_delay"));
    }
    if let Some(min) = min_preheat
        && params.pierce_delay_s() + 1e-12 < min
    {
        return Err(op_invalid(&name, "preheat delay is shorter than min_preheat"));
    }
    let (spark_gap, start_hole, skims, flush) = parse_wire_profile(map, &name, &kind, tool, abrasive, preheat, scale)?;
    let tilt = parse_kerf_tilt(map, &name, &kind, tool, index_deg.is_some())?;
    let tabs = if matches!(kind, OperationKind::Profile { .. }) { parse_profile_tabs(optional(map, "tabs"), depth, scale)? } else { None };
    let (lead_in, lead_out) = if matches!(kind, OperationKind::Profile { .. }) {
        (parse_profile_lead(optional(map, "lead_in"), scale)?, parse_profile_lead(optional(map, "lead_out"), scale)?)
    } else {
        (None, None)
    };
    let cut_direction = parse_profile_direction(optional(map, "direction"), kind)?;
    let compensation = parse_profile_compensation(optional(map, "compensation"), kind)?;
    if !matches!(compensation, Compensation::Computed) && stock_to_leave.wall() != 0.0 {
        return Err(op_invalid(&name, "controller compensation cannot be combined with stock_to_leave.wall"));
    }
    let onion_skin = parse_onion_skin(map, kind, depth, step_down, finish.as_ref(), start_depth, scale)?;
    if tool.is_wire() {
        check_wire_operation(&name, depth, step_down, &stock_to_leave, finish.as_ref(), entry, &params, compensation, onion_skin.is_some())?;
    }
    Ok(Operation {
        name,
        kind,
        layers,
        tool_id,
        depth,
        start_depth,
        step_down,
        onion_skin,
        dwell,
        stepover,
        scallop_height: None,
        sample_step: None,
        floor_z: None,
        top_z: None,
        grid: None,
        min_slope_deg: 0.0,
        face_angle,
        margin,
        width: chamfer.width,
        v_angle: chamfer.v_angle,
        tip_diameter: chamfer.tip_diameter,
        tip_clearance: chamfer.tip_clearance,
        stock_to_leave,
        finish,
        entry,
        feeds,
        params,
        index_deg,
        wrap_geom: None,
        rotary_geom: None,
        plane,
        speed,
        tabs,
        lead_in,
        lead_out,
        cut_direction,
        compensation,
        tool_axis: None,
        raster: None,
        fill: None,
        abrasive,
        preheat,
        min_preheat,
        spark_gap,
        start_hole,
        skims,
        flush,
        tilt,
    })
}

/// Keys a surface does not accept. `side` is already rejected by [`parse_kind`].
fn reject_surface_foreign_keys(map: &Map<String, Value>) -> Result<(), JobFileError> {
    for key in [
        "layers",
        "depth",
        "step_down",
        "onion_skin",
        "top_z",
        "grid",
        "min_slope_deg",
        "width",
        "v_angle_deg",
        "tip_diameter",
        "tip_clearance",
        "finish",
        "entry",
        "cut_height",
        "pierce_height",
        "timing",
        "power",
        "diameter",
        "u_offset",
        "v_offset",
        "u_min",
        "u_max",
        "angle_step_deg",
        "direction",
    ] {
        if optional(map, key).is_some() {
            return Err(JobFileError::invalid(format!("{key} is not valid on a surface")));
        }
    }
    Ok(())
}

/// Exactly one of `stepover` and `scallop_height`. Lengths are millimetres after scaling.
///
/// An explicit stepover larger than the tool diameter is rejected. A scallop height is stored
/// as given; the run derives the stepover and caps it at the diameter.
fn surface_spacing(
    stepover: Option<&Value>,
    scallop_height: Option<&Value>,
    diameter: f64,
    scale: f64,
) -> Result<(Option<f64>, Option<f64>), JobFileError> {
    match (stepover, scallop_height) {
        (None, None) => Err(JobFileError::invalid("surface needs a stepover or a scallop_height")),
        (Some(_), Some(_)) => Err(JobFileError::invalid("surface takes stepover or scallop_height, not both")),
        (Some(value), None) => {
            let stepover = positive_length(value, scale, "stepover")?;
            if stepover > diameter {
                return Err(JobFileError::invalid("stepover is larger than the tool diameter"));
            }
            Ok((Some(stepover), None))
        }
        (None, Some(value)) => Ok((None, Some(positive_length(value, scale, "scallop_height")?))),
    }
}

/// Parallel finish. Depth stays 0: the mesh and `floor_z` decide the tip height.
fn finish_surface(name: String, map: &Map<String, Value>, scale: f64, tools: &[JobTool]) -> Result<Operation, JobFileError> {
    reject_surface_foreign_keys(map)?;
    let tool_id = as_u32(require(map, "tool_id").map_err(from_cli)?, "tool_id").map_err(from_cli)?;
    let tool = tools.iter().find(|tool| tool.id() == tool_id).ok_or_else(|| JobFileError::invalid(format!("unknown tool {tool_id}")))?;
    let Some(diameter) = tool.diameter() else {
        return Err(JobFileError::invalid("surface is not valid with a kerf tool"));
    };
    let (stepover, scallop_height) = surface_spacing(optional(map, "stepover"), optional(map, "scallop_height"), diameter, scale)?;
    let sample_step = match optional(map, "sample_step") {
        Some(value) => Some(positive_length(value, scale, "sample_step")?),
        // Half of a known stepover. A scallop height is resolved when the job runs, and the
        // sample gap is then half of that capped stepover.
        None => stepover.map(|stepover| stepover * 0.5),
    };
    let face_angle = parse_face_angle(optional(map, "angle_deg"), OperationKind::Surface)?;
    let margin = parse_margin(optional(map, "margin"), OperationKind::Surface, scale)?;
    let floor_z = match optional(map, "floor_z") {
        Some(value) => Some(finite_height(scale_f64(value, scale, "floor_z")?, "floor_z")?),
        None => None,
    };
    let stock_to_leave = parse_stock_to_leave(optional(map, "stock_to_leave"), OperationKind::Surface, 0.0, scale)?;
    let feeds = parse_operation_feeds(require(map, "feeds").map_err(from_cli)?, scale)?;
    let params = parse_params(None).map_err(from_cli)?;
    let tool_axis = match optional(map, "tool_axis") {
        Some(value) => {
            if !matches!(tool.shape(), ToolShape::Ball) {
                return Err(op_invalid(&name, "tool_axis needs a ball tool"));
            }
            Some(parse_tool_axis(&name, value, scale)?)
        }
        None => None,
    };
    Ok(Operation {
        name,
        kind: OperationKind::Surface,
        layers: Vec::new(),
        tool_id,
        depth: 0.0,
        start_depth: 0.0,
        step_down: 0.0,
        onion_skin: None,
        dwell: None,
        stepover,
        scallop_height,
        sample_step,
        floor_z,
        top_z: None,
        grid: None,
        min_slope_deg: 0.0,
        face_angle,
        margin,
        width: 0.0,
        v_angle: 0.0,
        tip_diameter: 0.0,
        tip_clearance: 0.0,
        stock_to_leave,
        finish: None,
        entry: DepthEntry::Plunge,
        feeds,
        params,
        index_deg: None,
        wrap_geom: None,
        rotary_geom: None,
        plane: None,
        speed: None,
        tabs: None,
        lead_in: None,
        lead_out: None,
        cut_direction: CutDirection::Climb,
        compensation: Compensation::Computed,
        tool_axis,
        raster: None,
        fill: None,
        abrasive: false,
        preheat: false,
        min_preheat: None,
        spark_gap: None,
        start_hole: None,
        skims: Vec::new(),
        flush: false,
        tilt: None,
    })
}

/// `mode` plus the fields that mode reads. Angles are not scaled. `point` and `curve` are.
fn parse_tool_axis(name: &str, value: &Value, scale: f64) -> Result<ToolAxis, JobFileError> {
    let map = object(value, "tool_axis").map_err(|err| named_field(name, from_cli(err)))?;
    let mode_name = match optional(map, "mode").and_then(Value::as_str) {
        Some(text) => text,
        None => {
            return Err(op_invalid(name, "tool_axis mode must be \"lead_tilt\", \"toward_point\", \"away_from_point\" or \"toward_curve\""));
        }
    };
    let mode = match mode_name {
        "lead_tilt" => {
            check_keys(map, &["mode", "lead_deg", "tilt_deg", "max_tilt_deg"], "tool_axis").map_err(|err| named_field(name, from_cli(err)))?;
            ToolAxisMode::LeadTilt { lead_deg: tool_axis_deg(name, map, "lead_deg")?, tilt_deg: tool_axis_deg(name, map, "tilt_deg")? }
        }
        "toward_point" => {
            check_keys(map, &["mode", "point", "max_tilt_deg"], "tool_axis").map_err(|err| named_field(name, from_cli(err)))?;
            let point = tool_axis_point(name, tool_axis_required(name, map, "point")?, scale)?;
            ToolAxisMode::TowardPoint { point }
        }
        "away_from_point" => {
            check_keys(map, &["mode", "point", "max_tilt_deg"], "tool_axis").map_err(|err| named_field(name, from_cli(err)))?;
            let point = tool_axis_point(name, tool_axis_required(name, map, "point")?, scale)?;
            ToolAxisMode::AwayFromPoint { point }
        }
        "toward_curve" => {
            check_keys(map, &["mode", "curve", "max_tilt_deg"], "tool_axis").map_err(|err| named_field(name, from_cli(err)))?;
            ToolAxisMode::TowardCurve { curve: tool_axis_curve(name, tool_axis_required(name, map, "curve")?, scale)? }
        }
        _ => {
            return Err(op_invalid(name, "tool_axis mode must be \"lead_tilt\", \"toward_point\", \"away_from_point\" or \"toward_curve\""));
        }
    };
    let max_tilt_deg = match optional(map, "max_tilt_deg") {
        Some(value) => {
            let degrees = value.as_f64().filter(|degrees| degrees.is_finite());
            match degrees {
                Some(degrees) if degrees > 0.0 && degrees < 90.0 => degrees,
                _ => return Err(op_invalid(name, "tool_axis max_tilt_deg must be in (0, 90)")),
            }
        }
        None => 60.0,
    };
    Ok(ToolAxis { mode, max_tilt_deg })
}

fn tool_axis_required<'a>(name: &str, map: &'a Map<String, Value>, key: &str) -> Result<&'a Value, JobFileError> {
    optional(map, key).ok_or_else(|| op_invalid(name, format!("missing tool_axis {key}")))
}

fn tool_axis_deg(name: &str, map: &Map<String, Value>, key: &str) -> Result<f64, JobFileError> {
    let value = tool_axis_required(name, map, key)?;
    match value.as_f64() {
        Some(degrees) if degrees.is_finite() => Ok(degrees),
        _ => Err(op_invalid(name, format!("tool_axis {key} must be finite"))),
    }
}

fn tool_axis_point(name: &str, value: &Value, scale: f64) -> Result<Vec3, JobFileError> {
    let Some(list) = value.as_array() else {
        return Err(op_invalid(name, "tool_axis point must be exactly 3 numbers"));
    };
    if list.len() != 3 {
        return Err(op_invalid(name, "tool_axis point must be exactly 3 numbers"));
    }
    let mut coords = [0.0; 3];
    for (slot, item) in coords.iter_mut().zip(list.iter()) {
        let Some(number) = item.as_f64() else {
            return Err(op_invalid(name, "tool_axis point must be exactly 3 numbers"));
        };
        let scaled = number * scale;
        if !scaled.is_finite() {
            return Err(op_invalid(name, "tool_axis point must be finite"));
        }
        *slot = scaled;
    }
    Vec3::new(coords[0], coords[1], coords[2]).map_err(|err| op_invalid(name, err))
}

fn tool_axis_curve(name: &str, value: &Value, scale: f64) -> Result<Vec<Vec3>, JobFileError> {
    let Some(list) = value.as_array() else {
        return Err(op_invalid(name, "tool_axis curve needs at least 2 points"));
    };
    if list.len() < 2 {
        return Err(op_invalid(name, "tool_axis curve needs at least 2 points"));
    }
    if list.len() > 10_000 {
        return Err(op_invalid(name, format!("too many tool_axis curve points: {} > 10000", list.len())));
    }
    let mut curve = Vec::with_capacity(list.len());
    for item in list {
        let Some(point) = item.as_array() else {
            return Err(op_invalid(name, "tool_axis curve point must be exactly 3 numbers"));
        };
        if point.len() != 3 {
            return Err(op_invalid(name, "tool_axis curve point must be exactly 3 numbers"));
        }
        let mut coords = [0.0; 3];
        for (slot, coord) in coords.iter_mut().zip(point.iter()) {
            let Some(number) = coord.as_f64() else {
                return Err(op_invalid(name, "tool_axis curve point must be exactly 3 numbers"));
            };
            let scaled = number * scale;
            if !scaled.is_finite() {
                return Err(op_invalid(name, "tool_axis curve point must be finite"));
            }
            *slot = scaled;
        }
        curve.push(Vec3::new(coords[0], coords[1], coords[2]).map_err(|err| op_invalid(name, err))?);
    }
    Ok(curve)
}

/// Keys a rough does not accept. `side` is already rejected by [`parse_kind`].
fn reject_rough_foreign_keys(map: &Map<String, Value>) -> Result<(), JobFileError> {
    for key in [
        "layers",
        "depth",
        "onion_skin",
        "scallop_height",
        "sample_step",
        "angle_deg",
        "min_slope_deg",
        "width",
        "v_angle_deg",
        "tip_diameter",
        "tip_clearance",
        "finish",
        "cut_height",
        "pierce_height",
        "timing",
        "power",
        "diameter",
        "u_offset",
        "v_offset",
        "u_min",
        "u_max",
        "angle_step_deg",
        "direction",
    ] {
        if optional(map, key).is_some() {
            return Err(JobFileError::invalid(format!("{key} is not valid on a rough")));
        }
    }
    Ok(())
}

/// Z-level rough. `depth` stays 0: `top_z` and `floor_z` are absolute and default to the mesh.
/// `entry` uses the same parser as a 2D operation. Omitted, it is a plunge.
fn finish_rough(name: String, map: &Map<String, Value>, scale: f64, tools: &[JobTool]) -> Result<Operation, JobFileError> {
    reject_rough_foreign_keys(map)?;
    let tool_id = as_u32(require(map, "tool_id").map_err(from_cli)?, "tool_id").map_err(from_cli)?;
    let tool = tools.iter().find(|tool| tool.id() == tool_id).ok_or_else(|| JobFileError::invalid(format!("unknown tool {tool_id}")))?;
    let Some(diameter) = tool.diameter() else {
        return Err(JobFileError::invalid("rough is not valid with a kerf tool"));
    };
    let stepover = match optional(map, "stepover") {
        Some(value) => {
            let stepover = positive_length(value, scale, "stepover")?;
            if stepover > diameter {
                return Err(JobFileError::invalid("stepover is larger than the tool diameter"));
            }
            stepover
        }
        None => diameter * ROUGH_STEPOVER_OF_DIAMETER,
    };
    let Some(step_value) = optional(map, "step_down") else {
        return Err(JobFileError::invalid("rough needs a step_down"));
    };
    let step_down = positive_length(step_value, scale, "step_down")?;
    let margin = match optional(map, "margin") {
        Some(value) => cap_under(non_negative_length(value, scale, "margin")?, MAX_MM, "margin")?,
        None => diameter * 0.5,
    };
    let floor_z = match optional(map, "floor_z") {
        Some(value) => Some(finite_height(scale_f64(value, scale, "floor_z")?, "floor_z")?),
        None => None,
    };
    let top_z = match optional(map, "top_z") {
        Some(value) => Some(finite_height(scale_f64(value, scale, "top_z")?, "top_z")?),
        None => None,
    };
    if let (Some(top), Some(floor)) = (top_z, floor_z)
        && top <= floor
    {
        return Err(JobFileError::invalid("top_z must be above floor_z"));
    }
    let grid = match optional(map, "grid") {
        Some(value) => positive_length(value, scale, "grid")?,
        None => (stepover * 0.25).min(DEFAULT_ROUGH_GRID_MM),
    };
    let stock = match optional(map, "stock_to_leave") {
        Some(value) => {
            if !value.is_number() {
                return Err(JobFileError::invalid("rough stock_to_leave must be a number"));
            }
            cap_under(non_negative_length(value, scale, "stock_to_leave")?, MAX_MM, "stock_to_leave")?
        }
        None => DEFAULT_ROUGH_STOCK_MM,
    };
    let entry = parse_entry(optional(map, "entry"), scale)?;
    let feeds = parse_operation_feeds(require(map, "feeds").map_err(from_cli)?, scale)?;
    let params = parse_params(None).map_err(from_cli)?;
    Ok(Operation {
        name,
        kind: OperationKind::Rough,
        layers: Vec::new(),
        tool_id,
        depth: 0.0,
        start_depth: 0.0,
        step_down,
        onion_skin: None,
        dwell: None,
        stepover: Some(stepover),
        scallop_height: None,
        sample_step: None,
        floor_z,
        top_z,
        grid: Some(grid),
        min_slope_deg: 0.0,
        face_angle: 0.0,
        margin,
        width: 0.0,
        v_angle: 0.0,
        tip_diameter: 0.0,
        tip_clearance: 0.0,
        stock_to_leave: StockToLeave { wall: 0.0, floor: stock },
        finish: None,
        entry,
        feeds,
        params,
        index_deg: None,
        wrap_geom: None,
        rotary_geom: None,
        plane: None,
        speed: None,
        tabs: None,
        lead_in: None,
        lead_out: None,
        cut_direction: CutDirection::Climb,
        compensation: Compensation::Computed,
        tool_axis: None,
        raster: None,
        fill: None,
        abrasive: false,
        preheat: false,
        min_preheat: None,
        spark_gap: None,
        start_hole: None,
        skims: Vec::new(),
        flush: false,
        tilt: None,
    })
}

/// Keys a waterline does not accept. `side` is already rejected by [`parse_kind`].
fn reject_waterline_foreign_keys(map: &Map<String, Value>) -> Result<(), JobFileError> {
    for key in [
        "layers",
        "depth",
        "onion_skin",
        "stepover",
        "scallop_height",
        "sample_step",
        "angle_deg",
        "width",
        "v_angle_deg",
        "tip_diameter",
        "tip_clearance",
        "finish",
        "entry",
        "cut_height",
        "pierce_height",
        "timing",
        "power",
        "diameter",
        "u_offset",
        "v_offset",
        "u_min",
        "u_max",
        "angle_step_deg",
        "direction",
    ] {
        if optional(map, key).is_some() {
            return Err(JobFileError::invalid(format!("{key} is not valid on a waterline")));
        }
    }
    Ok(())
}

/// Steep-wall waterline. `depth` stays 0. Axial stock defaults to 0 and is added to cut Z at run time.
fn finish_waterline(name: String, map: &Map<String, Value>, scale: f64, tools: &[JobTool]) -> Result<Operation, JobFileError> {
    reject_waterline_foreign_keys(map)?;
    let tool_id = as_u32(require(map, "tool_id").map_err(from_cli)?, "tool_id").map_err(from_cli)?;
    let tool = tools.iter().find(|tool| tool.id() == tool_id).ok_or_else(|| JobFileError::invalid(format!("unknown tool {tool_id}")))?;
    let Some(diameter) = tool.diameter() else {
        return Err(JobFileError::invalid("waterline is not valid with a kerf tool"));
    };
    let Some(step_value) = optional(map, "step_down") else {
        return Err(JobFileError::invalid("waterline needs a step_down"));
    };
    let step_down = positive_length(step_value, scale, "step_down")?;
    let margin = match optional(map, "margin") {
        Some(value) => cap_under(non_negative_length(value, scale, "margin")?, MAX_MM, "margin")?,
        None => diameter * 0.5,
    };
    let floor_z = match optional(map, "floor_z") {
        Some(value) => Some(finite_height(scale_f64(value, scale, "floor_z")?, "floor_z")?),
        None => None,
    };
    let top_z = match optional(map, "top_z") {
        Some(value) => Some(finite_height(scale_f64(value, scale, "top_z")?, "top_z")?),
        None => None,
    };
    if let (Some(top), Some(floor)) = (top_z, floor_z)
        && top <= floor
    {
        return Err(JobFileError::invalid("top_z must be above floor_z"));
    }
    let grid = match optional(map, "grid") {
        Some(value) => positive_length(value, scale, "grid")?,
        None => step_down.min(DEFAULT_WATERLINE_GRID_MM),
    };
    let min_slope_deg = match optional(map, "min_slope_deg") {
        Some(value) => {
            let degrees = as_f64(value, "min_slope_deg").map_err(from_cli)?;
            if !(0.0..=90.0).contains(&degrees) {
                return Err(JobFileError::invalid("min_slope_deg must lie in [0, 90]"));
            }
            degrees
        }
        None => 0.0,
    };
    let stock = match optional(map, "stock_to_leave") {
        Some(value) => {
            if !value.is_number() {
                return Err(JobFileError::invalid("waterline stock_to_leave must be a number"));
            }
            cap_under(non_negative_length(value, scale, "stock_to_leave")?, MAX_MM, "stock_to_leave")?
        }
        None => 0.0,
    };
    let feeds = parse_operation_feeds(require(map, "feeds").map_err(from_cli)?, scale)?;
    let params = parse_params(None).map_err(from_cli)?;
    Ok(Operation {
        name,
        kind: OperationKind::Waterline,
        layers: Vec::new(),
        tool_id,
        depth: 0.0,
        start_depth: 0.0,
        step_down,
        onion_skin: None,
        dwell: None,
        stepover: None,
        scallop_height: None,
        sample_step: None,
        floor_z,
        top_z,
        grid: Some(grid),
        min_slope_deg,
        face_angle: 0.0,
        margin,
        width: 0.0,
        v_angle: 0.0,
        tip_diameter: 0.0,
        tip_clearance: 0.0,
        stock_to_leave: StockToLeave { wall: 0.0, floor: stock },
        finish: None,
        entry: DepthEntry::Plunge,
        feeds,
        params,
        index_deg: None,
        wrap_geom: None,
        rotary_geom: None,
        plane: None,
        speed: None,
        tabs: None,
        lead_in: None,
        lead_out: None,
        cut_direction: CutDirection::Climb,
        compensation: Compensation::Computed,
        tool_axis: None,
        raster: None,
        fill: None,
        abrasive: false,
        preheat: false,
        min_preheat: None,
        spark_gap: None,
        start_hole: None,
        skims: Vec::new(),
        flush: false,
        tilt: None,
    })
}

/// Keys a wrap does not accept. `side` is already rejected by [`parse_kind`].
fn reject_wrap_foreign_keys(map: &Map<String, Value>) -> Result<(), JobFileError> {
    for key in [
        "stepover",
        "scallop_height",
        "sample_step",
        "angle_deg",
        "margin",
        "floor_z",
        "top_z",
        "grid",
        "min_slope_deg",
        "width",
        "v_angle_deg",
        "tip_diameter",
        "tip_clearance",
        "stock_to_leave",
        "finish",
        "entry",
        "cut_height",
        "pierce_height",
        "timing",
        "power",
        "index_deg",
        "u_min",
        "u_max",
        "angle_step_deg",
        "direction",
    ] {
        if optional(map, key).is_some() {
            return Err(JobFileError::invalid(format!("{key} is not valid on a wrap")));
        }
    }
    Ok(())
}

/// Wrap onto a cylinder. `depth` is below the surface. Offsets default to 0 and may be negative.
fn finish_wrap(name: String, map: &Map<String, Value>, scale: f64, tools: &[JobTool]) -> Result<Operation, JobFileError> {
    reject_wrap_foreign_keys(map)?;
    let layers = parse_operation_layers(map)?;
    let tool_id = as_u32(require(map, "tool_id").map_err(from_cli)?, "tool_id").map_err(from_cli)?;
    if !tools.iter().any(|tool| tool.id() == tool_id) {
        return Err(JobFileError::invalid(format!("unknown tool {tool_id}")));
    }
    let (depth, step_down, _) = parse_depth_and_step(map, OperationKind::Wrap, scale, None)?;
    let onion_skin = parse_onion_skin(map, OperationKind::Wrap, depth, step_down, None, 0.0, scale)?;
    let Some(diameter_value) = optional(map, "diameter") else {
        return Err(JobFileError::invalid("wrap needs a diameter"));
    };
    let diameter = positive_length(diameter_value, scale, "diameter")?;
    let u_offset = match optional(map, "u_offset") {
        Some(value) => finite_height(scale_f64(value, scale, "u_offset")?, "u_offset")?,
        None => 0.0,
    };
    let v_offset = match optional(map, "v_offset") {
        Some(value) => finite_height(scale_f64(value, scale, "v_offset")?, "v_offset")?,
        None => 0.0,
    };
    let feeds = parse_operation_feeds(require(map, "feeds").map_err(from_cli)?, scale)?;
    let params = parse_params(None).map_err(from_cli)?;
    Ok(Operation {
        name,
        kind: OperationKind::Wrap,
        layers,
        tool_id,
        depth,
        start_depth: 0.0,
        step_down,
        onion_skin,
        dwell: None,
        stepover: None,
        scallop_height: None,
        sample_step: None,
        floor_z: None,
        top_z: None,
        grid: None,
        min_slope_deg: 0.0,
        face_angle: 0.0,
        margin: 0.0,
        width: 0.0,
        v_angle: 0.0,
        tip_diameter: 0.0,
        tip_clearance: 0.0,
        stock_to_leave: StockToLeave::default(),
        finish: None,
        entry: DepthEntry::Plunge,
        feeds,
        params,
        index_deg: None,
        wrap_geom: Some(WrapGeom { diameter, u_offset, v_offset }),
        rotary_geom: None,
        plane: None,
        speed: None,
        tabs: None,
        lead_in: None,
        lead_out: None,
        cut_direction: CutDirection::Climb,
        compensation: Compensation::Computed,
        tool_axis: None,
        raster: None,
        fill: None,
        abrasive: false,
        preheat: false,
        min_preheat: None,
        spark_gap: None,
        start_hole: None,
        skims: Vec::new(),
        flush: false,
        tilt: None,
    })
}

/// Keys a rotary finish does not accept. `side` is already rejected by [`parse_kind`].
fn reject_rotary_foreign_keys(map: &Map<String, Value>) -> Result<(), JobFileError> {
    for key in [
        "layers",
        "depth",
        "step_down",
        "onion_skin",
        "scallop_height",
        "angle_deg",
        "margin",
        "floor_z",
        "top_z",
        "grid",
        "min_slope_deg",
        "width",
        "v_angle_deg",
        "tip_diameter",
        "tip_clearance",
        "stock_to_leave",
        "finish",
        "entry",
        "cut_height",
        "pierce_height",
        "timing",
        "power",
        "index_deg",
        "diameter",
        "u_offset",
        "v_offset",
    ] {
        if optional(map, key).is_some() {
            return Err(JobFileError::invalid(format!("{key} is not valid on a rotary finish")));
        }
    }
    Ok(())
}

/// Continuous rotary finish. `u_step` stays `None` when the file omits `sample_step`.
fn finish_rotary(name: String, map: &Map<String, Value>, scale: f64, tools: &[JobTool]) -> Result<Operation, JobFileError> {
    reject_rotary_foreign_keys(map)?;
    let tool_id = as_u32(require(map, "tool_id").map_err(from_cli)?, "tool_id").map_err(from_cli)?;
    let tool = tools.iter().find(|tool| tool.id() == tool_id).ok_or_else(|| JobFileError::invalid(format!("unknown tool {tool_id}")))?;
    if tool.diameter().is_none() {
        return Err(JobFileError::invalid("rotary finish is not valid with a kerf tool"));
    }
    let stepover = match optional(map, "stepover") {
        Some(value) => Some(positive_length(value, scale, "stepover")?),
        None => None,
    };
    let sample_step = match optional(map, "sample_step") {
        Some(value) => Some(positive_length(value, scale, "sample_step")?),
        None => None,
    };
    let u_min = match optional(map, "u_min") {
        Some(value) => Some(finite_height(scale_f64(value, scale, "u_min")?, "u_min")?),
        None => None,
    };
    let u_max = match optional(map, "u_max") {
        Some(value) => Some(finite_height(scale_f64(value, scale, "u_max")?, "u_max")?),
        None => None,
    };
    if let (Some(low), Some(high)) = (u_min, u_max)
        && low > high
    {
        return Err(JobFileError::invalid("u_min is greater than u_max"));
    }
    let angle_step_deg = match optional(map, "angle_step_deg") {
        Some(value) => {
            let degrees = as_f64(value, "angle_step_deg").map_err(from_cli)?;
            if !(degrees.is_finite() && degrees > 0.0 && degrees <= 360.0) {
                return Err(JobFileError::invalid("angle_step_deg must be greater than 0 and at most 360"));
            }
            Some(degrees)
        }
        None => None,
    };
    let travel = match optional(map, "direction") {
        None => RotaryTravel::Zigzag,
        Some(value) => match as_str(value, "direction").map_err(from_cli)? {
            "zigzag" => RotaryTravel::Zigzag,
            "one_way" => RotaryTravel::OneWay,
            _ => return Err(JobFileError::invalid("direction must be \"zigzag\" or \"one_way\"")),
        },
    };
    let feeds = parse_operation_feeds(require(map, "feeds").map_err(from_cli)?, scale)?;
    let params = parse_params(None).map_err(from_cli)?;
    Ok(Operation {
        name,
        kind: OperationKind::RotaryFinish,
        layers: Vec::new(),
        tool_id,
        depth: 0.0,
        start_depth: 0.0,
        step_down: 0.0,
        onion_skin: None,
        dwell: None,
        stepover,
        scallop_height: None,
        sample_step,
        floor_z: None,
        top_z: None,
        grid: None,
        min_slope_deg: 0.0,
        face_angle: 0.0,
        margin: 0.0,
        width: 0.0,
        v_angle: 0.0,
        tip_diameter: 0.0,
        tip_clearance: 0.0,
        stock_to_leave: StockToLeave::default(),
        finish: None,
        entry: DepthEntry::Plunge,
        feeds,
        params,
        index_deg: None,
        wrap_geom: None,
        rotary_geom: Some(RotaryFinishGeom { u_min, u_max, angle_step_deg, travel }),
        plane: None,
        speed: None,
        tabs: None,
        lead_in: None,
        lead_out: None,
        cut_direction: CutDirection::Climb,
        compensation: Compensation::Computed,
        tool_axis: None,
        raster: None,
        fill: None,
        abrasive: false,
        preheat: false,
        min_preheat: None,
        spark_gap: None,
        start_hole: None,
        skims: Vec::new(),
        flush: false,
        tilt: None,
    })
}

/// Keys a laser raster does not accept. `side` is already rejected by [`parse_kind`].
fn reject_laser_raster_foreign_keys(map: &Map<String, Value>) -> Result<(), JobFileError> {
    for key in [
        "layers",
        "depth",
        "start_depth",
        "power",
        "step_down",
        "onion_skin",
        "stepover",
        "scallop_height",
        "sample_step",
        "margin",
        "floor_z",
        "top_z",
        "grid",
        "min_slope_deg",
        "v_angle_deg",
        "tip_diameter",
        "tip_clearance",
        "stock_to_leave",
        "finish",
        "entry",
        "dwell",
        "diameter",
        "u_offset",
        "v_offset",
        "u_min",
        "u_max",
        "angle_step_deg",
        "direction",
        "tabs",
        "tool_axis",
        "pixel_size",
        "fill",
    ] {
        if optional(map, key).is_some() {
            return Err(JobFileError::invalid(format!("{key} is not valid on a laser raster")));
        }
    }
    Ok(())
}

fn finish_laser_raster(name: String, map: &Map<String, Value>, scale: f64, tools: &[JobTool]) -> Result<Operation, JobFileError> {
    reject_laser_raster_foreign_keys(map)?;
    let tool_id = as_u32(require(map, "tool_id").map_err(from_cli)?, "tool_id").map_err(from_cli)?;
    let Some(tool) = tools.iter().find(|tool| tool.id() == tool_id) else {
        return Err(JobFileError::invalid(format!("unknown tool {tool_id}")));
    };
    let image = as_str(require(map, "image").map_err(from_cli)?, "image").map_err(from_cli)?;
    check_source_path(image)?;
    if !raster_image_extension(image) {
        return Err(JobFileError::invalid("laser raster image must be a .pgm, .png, .jpg or .jpeg file"));
    }
    let origin = parse_xy(require(map, "origin").map_err(from_cli)?, scale, "origin")?;
    let width = positive_length(require(map, "width").map_err(from_cli)?, scale, "width")?;
    let height = positive_length(require(map, "height").map_err(from_cli)?, scale, "height")?;
    let angle = match optional(map, "angle_deg") {
        Some(value) => {
            let degrees = as_f64(value, "angle_deg").map_err(from_cli)?;
            if !degrees.is_finite() {
                return Err(JobFileError::invalid("angle_deg must be finite"));
            }
            degrees.to_radians()
        }
        None => 0.0,
    };
    let step = match optional(map, "step") {
        Some(value) => Some(positive_length(value, scale, "step")?),
        None => None,
    };
    let overscan = match optional(map, "overscan") {
        Some(value) => non_negative_length(value, scale, "overscan")?,
        None => 0.0,
    };
    let scanning_offset = match optional(map, "scanning_offset") {
        Some(value) => {
            let value = scale_f64(value, scale, "scanning_offset")?;
            if !value.is_finite() {
                return Err(JobFileError::invalid("scanning_offset must be finite"));
            }
            value
        }
        None => 0.0,
    };
    let map_kind = parse_grey_map(optional(map, "grey_map"))?;
    let dither = parse_dither(optional(map, "dither"))?;
    let feeds = parse_operation_feeds(require(map, "feeds").map_err(from_cli)?, scale)?;
    let params = parse_timing(map, scale, tool, OperationKind::LaserRaster)?;
    Ok(Operation {
        name,
        kind: OperationKind::LaserRaster,
        layers: Vec::new(),
        tool_id,
        depth: 0.0,
        start_depth: 0.0,
        step_down: 0.0,
        onion_skin: None,
        dwell: None,
        stepover: None,
        scallop_height: None,
        sample_step: None,
        floor_z: None,
        top_z: None,
        grid: None,
        min_slope_deg: 0.0,
        face_angle: angle,
        margin: 0.0,
        width,
        v_angle: 0.0,
        tip_diameter: 0.0,
        tip_clearance: 0.0,
        stock_to_leave: StockToLeave::default(),
        finish: None,
        entry: DepthEntry::Plunge,
        feeds,
        params,
        index_deg: None,
        wrap_geom: None,
        rotary_geom: None,
        plane: None,
        speed: None,
        tabs: None,
        lead_in: None,
        lead_out: None,
        cut_direction: CutDirection::Climb,
        compensation: Compensation::Computed,
        tool_axis: None,
        raster: Some(LaserRasterGeom {
            image: image.to_string(),
            origin,
            width,
            height,
            angle,
            step,
            overscan,
            scanning_offset,
            map: map_kind,
            dither,
        }),
        fill: None,
        abrasive: false,
        preheat: false,
        min_preheat: None,
        spark_gap: None,
        start_hole: None,
        skims: Vec::new(),
        flush: false,
        tilt: None,
    })
}

fn parse_grey_map(value: Option<&Value>) -> Result<campanion_path::GreyMap, JobFileError> {
    let Some(value) = value else {
        return Ok(campanion_path::GreyMap::Linear);
    };
    if let Some(text) = value.as_str() {
        return match text {
            "linear" => Ok(campanion_path::GreyMap::Linear),
            _ => Err(JobFileError::invalid("grey_map must be \"linear\" or an object")),
        };
    }
    let map = object(value, "grey_map").map_err(from_cli)?;
    let kind = as_str(require(map, "type").map_err(from_cli)?, "grey_map type").map_err(from_cli)?;
    match kind {
        "linear" => {
            check_keys(map, &["type"], "grey_map").map_err(from_cli)?;
            Ok(campanion_path::GreyMap::Linear)
        }
        "gamma" => {
            check_keys(map, &["type", "gamma"], "grey_map").map_err(from_cli)?;
            let gamma = as_f64(require(map, "gamma").map_err(from_cli)?, "gamma").map_err(from_cli)?;
            if !(gamma.is_finite() && gamma > 0.0) {
                return Err(JobFileError::invalid("grey map gamma must be positive"));
            }
            Ok(campanion_path::GreyMap::Gamma { gamma })
        }
        "table" => {
            check_keys(map, &["type", "values"], "grey_map").map_err(from_cli)?;
            let list = array(require(map, "values").map_err(from_cli)?, "grey_map values", 4096)?;
            if list.len() < 2 {
                return Err(JobFileError::invalid("grey map table needs at least two values"));
            }
            let mut values = Vec::with_capacity(list.len());
            for item in list {
                let value = as_f64(item, "grey map table value").map_err(from_cli)?;
                if !value.is_finite() || !(0.0..=1.0).contains(&value) {
                    return Err(JobFileError::invalid("grey map table values must be in 0..=1"));
                }
                values.push(value);
            }
            Ok(campanion_path::GreyMap::Table { values })
        }
        other => Err(JobFileError::invalid(format!("unknown grey_map type `{other}`"))),
    }
}

fn raster_image_extension(path: &str) -> bool {
    let lower = path.to_ascii_lowercase();
    lower.ends_with(".pgm") || lower.ends_with(".png") || lower.ends_with(".jpg") || lower.ends_with(".jpeg")
}

fn parse_dither(value: Option<&Value>) -> Result<Option<campanion_path::DitherMode>, JobFileError> {
    let Some(value) = value else {
        return Ok(None);
    };
    if let Some(text) = value.as_str() {
        return match text {
            "bayer" => Ok(Some(campanion_path::DitherMode::Bayer)),
            "floyd_steinberg" => Ok(Some(campanion_path::DitherMode::FloydSteinberg)),
            "atkinson" => Ok(Some(campanion_path::DitherMode::Atkinson)),
            "threshold" => Err(JobFileError::invalid("dither threshold needs a threshold in 0..=1")),
            _ => Err(JobFileError::invalid("dither must be bayer, floyd_steinberg, atkinson, or a threshold object")),
        };
    }
    let map = object(value, "dither").map_err(from_cli)?;
    let kind = as_str(require(map, "type").map_err(from_cli)?, "dither type").map_err(from_cli)?;
    match kind {
        "threshold" => {
            check_keys(map, &["type", "threshold"], "dither").map_err(from_cli)?;
            let level = as_f64(require(map, "threshold").map_err(from_cli)?, "dither threshold").map_err(from_cli)?;
            if !level.is_finite() || !(0.0..=1.0).contains(&level) {
                return Err(JobFileError::invalid("dither threshold must be in 0..=1"));
            }
            Ok(Some(campanion_path::DitherMode::Threshold { level }))
        }
        "bayer" | "floyd_steinberg" | "atkinson" => {
            Err(JobFileError::invalid(format!("dither `{kind}` does not take extra fields; write it as a string")))
        }
        other => Err(JobFileError::invalid(format!("unknown dither type `{other}`"))),
    }
}

fn reject_laser_fill_foreign_keys(map: &Map<String, Value>) -> Result<(), JobFileError> {
    for key in [
        "depth",
        "start_depth",
        "step_down",
        "onion_skin",
        "stepover",
        "scallop_height",
        "sample_step",
        "margin",
        "floor_z",
        "top_z",
        "grid",
        "min_slope_deg",
        "v_angle_deg",
        "tip_diameter",
        "tip_clearance",
        "stock_to_leave",
        "finish",
        "entry",
        "dwell",
        "diameter",
        "u_offset",
        "v_offset",
        "u_min",
        "u_max",
        "angle_step_deg",
        "angle_deg",
        "direction",
        "tabs",
        "tool_axis",
        "pixel_size",
        "image",
        "origin",
        "width",
        "height",
        "step",
        "overscan",
        "scanning_offset",
        "grey_map",
        "dither",
    ] {
        if optional(map, key).is_some() {
            return Err(JobFileError::invalid(format!("{key} is not valid on a laser fill")));
        }
    }
    Ok(())
}

fn finish_laser_fill(name: String, map: &Map<String, Value>, scale: f64, tools: &[JobTool]) -> Result<Operation, JobFileError> {
    reject_laser_fill_foreign_keys(map)?;
    let tool_id = as_u32(require(map, "tool_id").map_err(from_cli)?, "tool_id").map_err(from_cli)?;
    let Some(tool) = tools.iter().find(|tool| tool.id() == tool_id) else {
        return Err(JobFileError::invalid(format!("unknown tool {tool_id}")));
    };
    if tool.diameter().is_some() || tool.is_wire() {
        return Err(JobFileError::invalid("laser fill needs a kerf tool"));
    }
    let layers = parse_layers(require(map, "layers").map_err(from_cli)?)?;
    let fill = parse_fill(require(map, "fill").map_err(from_cli)?, scale)?;
    let feeds = parse_operation_feeds(require(map, "feeds").map_err(from_cli)?, scale)?;
    let params = parse_timing(map, scale, tool, OperationKind::LaserFill)?;
    if params.power_value().is_none() {
        return Err(JobFileError::invalid("laser fill needs power"));
    }
    Ok(Operation {
        name,
        kind: OperationKind::LaserFill,
        layers,
        tool_id,
        depth: 0.0,
        start_depth: 0.0,
        step_down: 0.0,
        onion_skin: None,
        dwell: None,
        stepover: None,
        scallop_height: None,
        sample_step: None,
        floor_z: None,
        top_z: None,
        grid: None,
        min_slope_deg: 0.0,
        face_angle: fill.angle,
        margin: 0.0,
        width: 0.0,
        v_angle: 0.0,
        tip_diameter: 0.0,
        tip_clearance: 0.0,
        stock_to_leave: StockToLeave::default(),
        finish: None,
        entry: DepthEntry::Plunge,
        feeds,
        params,
        index_deg: None,
        wrap_geom: None,
        rotary_geom: None,
        plane: None,
        speed: None,
        tabs: None,
        lead_in: None,
        lead_out: None,
        cut_direction: CutDirection::Climb,
        compensation: Compensation::Computed,
        tool_axis: None,
        raster: None,
        fill: Some(fill),
        abrasive: false,
        preheat: false,
        min_preheat: None,
        spark_gap: None,
        start_hole: None,
        skims: Vec::new(),
        flush: false,
        tilt: None,
    })
}

fn parse_fill(value: &Value, scale: f64) -> Result<LaserFillGeom, JobFileError> {
    let map = object(value, "fill").map_err(from_cli)?;
    let style_text = as_str(require(map, "style").map_err(from_cli)?, "fill style").map_err(from_cli)?;
    let style = match style_text {
        "hatch" => FillStyle::Hatch,
        "offset" => FillStyle::Offset,
        "both" => FillStyle::Both,
        other => return Err(JobFileError::invalid(format!("unknown fill style `{other}`"))),
    };
    if matches!(style, FillStyle::Offset) {
        check_keys(map, &["style", "step"], "fill").map_err(from_cli)?;
    } else {
        check_keys(map, &["style", "step", "angle_deg"], "fill").map_err(from_cli)?;
    }
    let step = positive_length(require(map, "step").map_err(from_cli)?, scale, "fill step")?;
    let angle = match optional(map, "angle_deg") {
        Some(value) => {
            let degrees = as_f64(value, "fill angle_deg").map_err(from_cli)?;
            if !degrees.is_finite() {
                return Err(JobFileError::invalid("fill angle_deg must be finite"));
            }
            degrees.to_radians()
        }
        None => 0.0,
    };
    Ok(LaserFillGeom { style, step, angle })
}

fn with_index(mut operation: Operation, index_deg: Option<f64>) -> Operation {
    operation.index_deg = index_deg;
    operation
}

fn with_speed(mut operation: Operation, speed: Option<f64>) -> Operation {
    operation.speed = speed;
    operation
}

/// Spindle rpm. Omitted is `None`. The number is not scaled by `units`.
fn parse_rpm(value: Option<&Value>) -> Result<Option<f64>, JobFileError> {
    let Some(value) = value else {
        return Ok(None);
    };
    let rpm = as_f64(value, "speed").map_err(from_cli)?;
    if !(rpm > 0.0 && rpm <= MAX_SPINDLE_RPM) {
        return Err(JobFileError::invalid("speed must be positive and at most 100000"));
    }
    Ok(Some(rpm))
}

/// `index_deg` is a finite number of degrees. It is not scaled by `units`.
fn parse_index_deg(value: Option<&Value>) -> Result<Option<f64>, JobFileError> {
    let Some(value) = value else {
        return Ok(None);
    };
    Ok(Some(as_f64(value, "index_deg").map_err(from_cli)?))
}

/// Fourth-axis table. Lengths in `center` are scaled. Angles are degrees and are not scaled.
fn parse_rotary(value: Option<&Value>, scale: f64) -> Result<Option<RotarySetup>, JobFileError> {
    let Some(value) = value else {
        return Ok(None);
    };
    let map = object(value, "rotary").map_err(from_cli)?;
    check_keys(map, &["axis", "center", "direction", "limits"], "rotary").map_err(from_cli)?;
    let axis_text = as_str(require(map, "axis").map_err(from_cli)?, "rotary axis").map_err(from_cli)?;
    let axis = match axis_text {
        "a" => RotaryAxisKind::A,
        "b" => RotaryAxisKind::B,
        _ => return Err(JobFileError::invalid("rotary axis must be \"a\" or \"b\"")),
    };
    let direction_text = as_str(require(map, "direction").map_err(from_cli)?, "rotary direction").map_err(from_cli)?;
    let direction = match direction_text {
        "positive" => RotaryDirection::Positive,
        "negative" => RotaryDirection::Negative,
        _ => return Err(JobFileError::invalid("rotary direction must be \"positive\" or \"negative\"")),
    };
    let center = parse_rotary_center(require(map, "center").map_err(from_cli)?, scale)?;
    let limits = match optional(map, "limits") {
        Some(value) => Some(parse_rotary_limits(value)?),
        None => None,
    };
    RotarySetup::new(axis, center, direction, limits).map(Some).map_err(|err| JobFileError::Invalid { message: err.to_string() })
}

fn parse_rotary_center(value: &Value, scale: f64) -> Result<Vec3, JobFileError> {
    let list = array(value, "rotary center", 3)?;
    if list.len() != 3 {
        return Err(JobFileError::invalid("rotary center must be exactly 3 numbers"));
    }
    let mut coords = [0.0; 3];
    for (slot, item) in coords.iter_mut().zip(list) {
        *slot = finite_height(scale_f64(item, scale, "rotary center")?, "rotary center")?;
    }
    Vec3::new(coords[0], coords[1], coords[2]).map_err(|err| JobFileError::Invalid { message: err.to_string() })
}

fn parse_rotary_limits(value: &Value) -> Result<RotaryLimits, JobFileError> {
    let map = object(value, "rotary limits").map_err(from_cli)?;
    check_keys(map, &["min_deg", "max_deg"], "rotary limits").map_err(from_cli)?;
    let min_deg = as_f64(require(map, "min_deg").map_err(from_cli)?, "rotary limit minimum").map_err(from_cli)?;
    let max_deg = as_f64(require(map, "max_deg").map_err(from_cli)?, "rotary limit maximum").map_err(from_cli)?;
    RotaryLimits::new(min_deg, max_deg).map_err(|err| JobFileError::Invalid { message: err.to_string() })
}

/// Chamfer numbers after scaling. `tip_depth` is `width / tan(v_angle / 2) + tip_clearance`.
/// Other kinds store zeros and a `tip_depth` of `None`.
struct ChamferFields {
    width: f64,
    v_angle: f64,
    tip_diameter: f64,
    tip_clearance: f64,
    tip_depth: Option<f64>,
}

fn parse_chamfer(map: &Map<String, Value>, kind: OperationKind, tool: &JobTool, scale: f64) -> Result<ChamferFields, JobFileError> {
    let width = optional(map, "width");
    let angle = optional(map, "v_angle_deg");
    let tip = optional(map, "tip_diameter");
    let clearance = optional(map, "tip_clearance");
    if !matches!(kind, OperationKind::Chamfer { .. }) {
        if width.is_some() {
            return Err(JobFileError::invalid("width is only valid on a chamfer"));
        }
        if angle.is_some() {
            return Err(JobFileError::invalid("v_angle_deg is only valid on a chamfer"));
        }
        if tip.is_some() {
            return Err(JobFileError::invalid("tip_diameter is only valid on a chamfer"));
        }
        if clearance.is_some() {
            return Err(JobFileError::invalid("tip_clearance is only valid on a chamfer"));
        }
        return Ok(ChamferFields { width: 0.0, v_angle: 0.0, tip_diameter: 0.0, tip_clearance: 0.0, tip_depth: None });
    }
    let Some(width_value) = width else {
        return Err(JobFileError::invalid("chamfer needs a width"));
    };
    let width = positive_length(width_value, scale, "width")?;
    let Some(angle_value) = angle else {
        return Err(JobFileError::invalid("chamfer needs a v_angle_deg"));
    };
    let degrees = as_f64(angle_value, "v_angle_deg").map_err(from_cli)?;
    if !(degrees > 0.0 && degrees < 180.0) {
        return Err(JobFileError::invalid("v_angle_deg must be greater than 0 and less than 180"));
    }
    let v_angle = degrees.to_radians();
    let tip_diameter = match tip {
        Some(value) => non_negative_length(value, scale, "tip_diameter")?,
        None => 0.0,
    };
    let tip_diameter = cap_under(tip_diameter, MAX_MM, "tip_diameter")?;
    let tip_clearance = match clearance {
        Some(value) => non_negative_length(value, scale, "tip_clearance")?,
        None => 0.0,
    };
    let tip_clearance = cap_under(tip_clearance, MAX_MM, "tip_clearance")?;
    let Some(diameter) = tool.diameter() else {
        return Err(JobFileError::invalid("chamfer is not valid with a kerf tool"));
    };
    if tip_diameter >= diameter {
        return Err(JobFileError::invalid("tip_diameter must be less than the tool diameter"));
    }
    let tip_depth = chamfer_tip_depth(width, v_angle, tip_clearance)?;
    Ok(ChamferFields { width, v_angle, tip_diameter, tip_clearance, tip_depth: Some(tip_depth) })
}

/// `width / tan(a / 2) + clearance`, in millimetres. `angle_rad` is the included angle.
fn chamfer_tip_depth(width: f64, angle_rad: f64, clearance: f64) -> Result<f64, JobFileError> {
    let tan_half = (angle_rad * 0.5).tan();
    if !tan_half.is_finite() || tan_half <= 0.0 {
        return Err(JobFileError::invalid("v_angle_deg does not produce a finite tip depth"));
    }
    let depth = width / tan_half + clearance;
    if !depth.is_finite() || !(depth > 0.0) {
        return Err(JobFileError::invalid("chamfer tip depth must be finite and positive"));
    }
    cap_under(depth, MAX_MM, "chamfer tip depth")
}

/// A chamfer takes its depth from the V-bit geometry, so a file `depth` or `step_down` is an error.
fn reject_chamfer_cut_keys(map: &Map<String, Value>, kind: OperationKind) -> Result<(), JobFileError> {
    if !matches!(kind, OperationKind::Chamfer { .. }) {
        return Ok(());
    }
    if optional(map, "depth").is_some() {
        return Err(JobFileError::invalid("depth is not valid on a chamfer; the depth follows from the geometry"));
    }
    if optional(map, "step_down").is_some() {
        return Err(JobFileError::invalid("step_down is not valid on a chamfer; the depth follows from the geometry"));
    }
    Ok(())
}

/// File `depth` and `step_down` for every kind except chamfer. A chamfer stores the derived
/// tip depth as a single pass. [`reject_chamfer_cut_keys`] has already rejected those keys.
fn parse_depth_and_step(map: &Map<String, Value>, kind: OperationKind, scale: f64, tip_depth: Option<f64>) -> Result<(f64, f64, f64), JobFileError> {
    if matches!(kind, OperationKind::Chamfer { .. }) {
        reject_chamfer_cut_keys(map, kind)?;
        let Some(depth) = tip_depth else {
            return Err(JobFileError::invalid("chamfer tip depth is missing"));
        };
        check_depth(depth, depth)?;
        return Ok((depth, depth, 0.0));
    }
    let depth = scale_f64(require(map, "depth").map_err(from_cli)?, scale, "depth")?;
    let step_down = scale_f64(require(map, "step_down").map_err(from_cli)?, scale, "step_down")?;
    // Check the absolute depth bound independently; the pass limit applies only to
    // the remaining pocket interval, not to material the caller says is already clear.
    check_depth(depth, depth)?;
    let start_depth = match optional(map, "start_depth") {
        Some(value) => non_negative_length(value, scale, "start_depth")?,
        None => 0.0,
    };
    if start_depth >= depth {
        return Err(JobFileError::invalid("start_depth must be less than depth"));
    }
    check_depth(depth - start_depth, step_down)?;
    Ok((depth, step_down, start_depth))
}

fn positive_length(value: &Value, scale: f64, what: &str) -> Result<f64, JobFileError> {
    let length = scale_f64(value, scale, what)?;
    if !(length > 0.0) {
        return Err(JobFileError::invalid(format!("{what} must be greater than 0")));
    }
    cap_under(length, MAX_MM, what)
}

fn parse_stepover(value: Option<&Value>, kind: OperationKind, tool: &JobTool, scale: f64) -> Result<Option<f64>, JobFileError> {
    if matches!(kind, OperationKind::Face) && tool.diameter().is_none() {
        return Err(JobFileError::invalid("face is not valid with a kerf tool"));
    }
    let Some(value) = value else {
        return default_stepover(kind, tool);
    };
    if !matches!(kind, OperationKind::Pocket | OperationKind::Face) {
        return Err(JobFileError::invalid("stepover is only valid on a pocket or a face"));
    }
    let Some(diameter) = tool.diameter() else {
        return Err(JobFileError::invalid("stepover is not valid with a kerf tool"));
    };
    let stepover = scale_f64(value, scale, "stepover")?;
    if !(stepover > 0.0) {
        return Err(JobFileError::invalid("stepover must be greater than 0"));
    }
    if stepover > diameter {
        return Err(JobFileError::invalid("stepover is larger than the tool diameter"));
    }
    Ok(Some(stepover))
}

/// A face that omits `stepover` uses three quarters of the tool diameter. Any other kind stores none.
fn default_stepover(kind: OperationKind, tool: &JobTool) -> Result<Option<f64>, JobFileError> {
    if !matches!(kind, OperationKind::Face) {
        return Ok(None);
    }
    let Some(diameter) = tool.diameter() else {
        return Err(JobFileError::invalid("face is not valid with a kerf tool"));
    };
    Ok(Some(diameter * FACE_STEPOVER_OF_DIAMETER))
}

/// Facing direction. Only `0` and `90` degrees are accepted, and the value is stored as radians.
fn parse_face_angle(value: Option<&Value>, kind: OperationKind) -> Result<f64, JobFileError> {
    let Some(value) = value else {
        return Ok(0.0);
    };
    if !matches!(kind, OperationKind::Face | OperationKind::Surface) {
        return Err(JobFileError::invalid("angle_deg is only valid on a face or a surface"));
    }
    let degrees = as_f64(value, "angle_deg").map_err(from_cli)?;
    if degrees == 0.0 {
        Ok(0.0)
    } else if degrees == 90.0 {
        Ok(std::f64::consts::FRAC_PI_2)
    } else {
        Err(JobFileError::invalid("angle_deg must be 0 or 90"))
    }
}

/// Seconds at the bottom of a drill. Absent is `None`. Not scaled by `units`.
fn parse_dwell(value: Option<&Value>, kind: OperationKind) -> Result<Option<f64>, JobFileError> {
    let Some(value) = value else {
        return Ok(None);
    };
    if !matches!(kind, OperationKind::Drill) {
        return Err(JobFileError::invalid("dwell is only valid on a drill"));
    }
    let Some(seconds) = value.as_f64() else {
        return Err(JobFileError::invalid("dwell must be a number"));
    };
    if !(seconds.is_finite() && (0.0..=3600.0).contains(&seconds)) {
        return Err(JobFileError::invalid("dwell must be between 0 and 3600 seconds"));
    }
    Ok(Some(seconds))
}

/// Extra stock around the faced bounding box. A length in file units, at least 0.
fn parse_margin(value: Option<&Value>, kind: OperationKind, scale: f64) -> Result<f64, JobFileError> {
    let Some(value) = value else {
        return Ok(0.0);
    };
    if !matches!(kind, OperationKind::Face | OperationKind::Surface) {
        return Err(JobFileError::invalid("margin is only valid on a face or a surface"));
    }
    let margin = non_negative_length(value, scale, "margin")?;
    cap_under(margin, MAX_MM, "margin")
}

fn parse_stock_to_leave(value: Option<&Value>, kind: OperationKind, depth: f64, scale: f64) -> Result<StockToLeave, JobFileError> {
    let Some(value) = value else {
        return Ok(StockToLeave::default());
    };
    if matches!(kind, OperationKind::Surface) {
        if !value.is_number() {
            return Err(JobFileError::invalid("surface stock_to_leave must be a number"));
        }
        let axial = non_negative_length(value, scale, "stock_to_leave")?;
        let axial = cap_under(axial, MAX_MM, "stock_to_leave")?;
        return Ok(StockToLeave { wall: 0.0, floor: axial });
    }
    if !matches!(kind, OperationKind::Profile { .. } | OperationKind::Pocket) {
        return Err(JobFileError::invalid("stock_to_leave is only valid on a profile or pocket or a surface"));
    }
    let map = object(value, "stock_to_leave").map_err(from_cli)?;
    check_keys(map, &["wall", "floor"], "stock_to_leave").map_err(from_cli)?;
    let wall = match optional(map, "wall") {
        Some(value) => non_negative_length(value, scale, "stock_to_leave wall")?,
        None => 0.0,
    };
    let floor = match optional(map, "floor") {
        Some(value) => non_negative_length(value, scale, "stock_to_leave floor")?,
        None => 0.0,
    };
    if floor >= depth {
        return Err(JobFileError::invalid("stock_to_leave floor must be less than depth"));
    }
    Ok(StockToLeave { wall, floor })
}

fn non_negative_length(value: &Value, scale: f64, what: &str) -> Result<f64, JobFileError> {
    let length = scale_f64(value, scale, what)?;
    if length < 0.0 {
        return Err(JobFileError::invalid(format!("{what} must be at least 0")));
    }
    Ok(length)
}

fn parse_finish(value: Option<&Value>, kind: OperationKind, depth: f64, start_depth: f64, scale: f64) -> Result<Option<Finish>, JobFileError> {
    let Some(value) = value else {
        return Ok(None);
    };
    if !matches!(kind, OperationKind::Profile { .. } | OperationKind::Pocket) {
        return Err(JobFileError::invalid("finish is only valid on a profile or pocket"));
    }
    let map = object(value, "finish").map_err(from_cli)?;
    check_keys(map, &["step_down", "floor"], "finish").map_err(from_cli)?;
    if matches!(kind, OperationKind::Profile { .. }) && optional(map, "floor").is_some() {
        return Err(JobFileError::invalid("finish floor is only valid on a pocket"));
    }
    let step_down = match optional(map, "step_down") {
        Some(value) => {
            let step_down = scale_f64(value, scale, "finish step_down")?;
            if !(step_down > 0.0) {
                return Err(JobFileError::invalid("finish step_down must be positive"));
            }
            check_depth(depth - start_depth, step_down)?;
            step_down
        }
        None => depth,
    };
    let floor = match optional(map, "floor") {
        Some(value) => as_bool(value, "floor").map_err(from_cli)?,
        None => true,
    };
    Ok(Some(Finish { step_down, floor }))
}

/// Same object as a profile document. Lengths scale with `units`. `count` does not.
///
/// `height` must be >= 0 and less than `depth`. Zero is a full-depth tab. Width and spacing
/// use the profile-document checks: width positive, spacing positive and greater than the width.
fn parse_profile_tabs(value: Option<&Value>, depth: f64, scale: f64) -> Result<Option<TabSpec>, JobFileError> {
    let Some(spec) = parse_tabs(value).map_err(from_cli)? else {
        return Ok(None);
    };
    let width = scaled_tab_length(spec.width(), scale, "tab width")?;
    if !(width > 0.0) {
        return Err(JobFileError::invalid("tab width must be positive"));
    }
    cap_under(width, MAX_MM, "tab width")?;
    let mut built = match spec.layout() {
        TabLayout::Count(count) => TabSpec::count(count, width),
        TabLayout::Spacing(spacing) => {
            let spacing = scaled_tab_length(spacing, scale, "tab spacing")?;
            if !(spacing > 0.0) {
                return Err(JobFileError::invalid("tab spacing must be positive"));
            }
            cap_under(spacing, MAX_MM, "tab spacing")?;
            if spacing <= width {
                return Err(JobFileError::invalid("tab spacing must be greater than the tab width"));
            }
            TabSpec::spacing(spacing, width)
        }
    };
    if let Some(height) = spec.tab_height() {
        let height = scaled_tab_length(height, scale, "tab height")?;
        if height < 0.0 {
            return Err(JobFileError::invalid("tab height must be >= 0"));
        }
        cap_under(height, MAX_MM, "tab height")?;
        if height >= depth {
            return Err(JobFileError::invalid("tab height must be less than depth"));
        }
        built = built.height(height);
    }
    Ok(Some(built))
}

fn scaled_tab_length(value: f64, scale: f64, what: &str) -> Result<f64, JobFileError> {
    let scaled = value * scale;
    if scaled.is_finite() { Ok(scaled) } else { Err(JobFileError::invalid(format!("{what} must be finite"))) }
}

fn parse_profile_lead(value: Option<&Value>, scale: f64) -> Result<Option<Lead>, JobFileError> {
    let Some(value) = value else {
        return Ok(None);
    };
    Ok(Some(scale_lead(parse_lead(Some(value)).map_err(from_cli)?, scale)?))
}

fn scale_lead(lead: Lead, scale: f64) -> Result<Lead, JobFileError> {
    match lead {
        Lead::None => Ok(Lead::None),
        Lead::Line { length } => Ok(Lead::Line { length: scale_lead_length(length, scale, "lead length")? }),
        Lead::Perpendicular { length } => Ok(Lead::Perpendicular { length: scale_lead_length(length, scale, "lead length")? }),
        Lead::Arc { radius } => Ok(Lead::Arc { radius: scale_lead_length(radius, scale, "lead radius")? }),
        Lead::FromPoint { x, y } => Ok(Lead::FromPoint { x: x * scale, y: y * scale }),
    }
}

fn scale_lead_length(value: f64, scale: f64, what: &str) -> Result<f64, JobFileError> {
    let scaled = scaled_tab_length(value, scale, what)?;
    if !(scaled > 0.0) {
        return Err(JobFileError::invalid(format!("{what} must be positive")));
    }
    cap_under(scaled, MAX_MM, what)
}

/// `entry` is optional. Lengths scale with the file units. Angles stay in degrees until they
/// are stored as radians. A helix pitch is the drop of one turn at that angle.
fn parse_entry(value: Option<&Value>, scale: f64) -> Result<DepthEntry, JobFileError> {
    let Some(value) = value else {
        return Ok(DepthEntry::Plunge);
    };
    let map = object(value, "entry").map_err(from_cli)?;
    let kind = as_str(require(map, "type").map_err(from_cli)?, "entry type").map_err(from_cli)?;
    match kind {
        "plunge" => {
            check_keys(map, &["type"], "entry").map_err(from_cli)?;
            Ok(DepthEntry::Plunge)
        }
        "ramp" => {
            check_keys(map, &["type", "angle_deg"], "entry").map_err(from_cli)?;
            let max_angle = parse_angle_deg(require(map, "angle_deg").map_err(from_cli)?)?;
            Ok(DepthEntry::Ramp { max_angle })
        }
        "helix" => {
            check_keys(map, &["type", "radius", "angle_deg"], "entry").map_err(from_cli)?;
            let radius = parse_helix_radius(require(map, "radius").map_err(from_cli)?, scale)?;
            let angle = parse_angle_deg(require(map, "angle_deg").map_err(from_cli)?)?;
            let pitch = helix_pitch(radius, angle)?;
            Ok(DepthEntry::Helix { radius, pitch })
        }
        other => Err(JobFileError::invalid(format!("unknown entry type `{other}`"))),
    }
}

/// Degrees from the XY plane, in `(0, 90]`, returned as radians.
fn parse_angle_deg(value: &Value) -> Result<f64, JobFileError> {
    let degrees = as_f64(value, "angle_deg").map_err(from_cli)?;
    if !(degrees > 0.0 && degrees <= 90.0) {
        return Err(JobFileError::invalid("angle_deg must be greater than 0 and at most 90"));
    }
    Ok(degrees.to_radians())
}

fn parse_helix_radius(value: &Value, scale: f64) -> Result<f64, JobFileError> {
    let radius = scale_f64(value, scale, "helix radius")?;
    if radius <= 0.0 {
        return Err(JobFileError::invalid("helix radius must be positive"));
    }
    cap_under(radius, MAX_MM, "helix radius")
}

/// Drop of one full turn, in millimetres. `angle_rad` is from the XY plane, so
/// `pitch = 2π r tan(angle)`.
fn helix_pitch(radius: f64, angle_rad: f64) -> Result<f64, JobFileError> {
    let pitch = radius * std::f64::consts::TAU * angle_rad.tan();
    if !pitch.is_finite() || pitch <= 0.0 {
        return Err(JobFileError::invalid("helix pitch must be finite and positive"));
    }
    cap_under(pitch, MAX_MM, "helix pitch")
}

fn parse_kind(map: &Map<String, Value>) -> Result<OperationKind, JobFileError> {
    let kind = as_str(require(map, "type").map_err(from_cli)?, "operation type").map_err(from_cli)?;
    let side = optional(map, "side");
    match kind {
        "profile" => {
            let Some(side) = side else {
                return Err(JobFileError::invalid("profile needs a side"));
            };
            Ok(OperationKind::Profile { side: parse_job_profile_side(as_str(side, "side").map_err(from_cli)?)? })
        }
        "pocket" => {
            reject_side(side)?;
            Ok(OperationKind::Pocket)
        }
        "drill" => {
            reject_side(side)?;
            Ok(OperationKind::Drill)
        }
        "engrave" => {
            reject_side(side)?;
            Ok(OperationKind::Engrave)
        }
        "face" => {
            reject_side(side)?;
            Ok(OperationKind::Face)
        }
        "surface" => {
            reject_side(side)?;
            Ok(OperationKind::Surface)
        }
        "rough" => {
            reject_side(side)?;
            Ok(OperationKind::Rough)
        }
        "waterline" => {
            reject_side(side)?;
            Ok(OperationKind::Waterline)
        }
        "wrap" => {
            reject_side(side)?;
            Ok(OperationKind::Wrap)
        }
        "rotary_finish" => {
            reject_side(side)?;
            Ok(OperationKind::RotaryFinish)
        }
        "laser_raster" => {
            reject_side(side)?;
            Ok(OperationKind::LaserRaster)
        }
        "laser_fill" => {
            reject_side(side)?;
            Ok(OperationKind::LaserFill)
        }
        "chamfer" => {
            let Some(side) = side else {
                return Err(JobFileError::invalid("chamfer needs a side"));
            };
            let side = parse_side(as_str(side, "side").map_err(from_cli)?).map_err(from_cli)?;
            if matches!(side, ProfileSide::On) {
                return Err(JobFileError::invalid("chamfer side must be outside or inside"));
            }
            Ok(OperationKind::Chamfer { side })
        }
        other => Err(JobFileError::invalid(format!("unknown operation type `{other}`"))),
    }
}

fn reject_side(side: Option<&Value>) -> Result<(), JobFileError> {
    if side.is_some() { Err(JobFileError::invalid("side is only valid on a profile or a chamfer")) } else { Ok(()) }
}

pub(crate) fn parse_job_profile_side(text: &str) -> Result<JobProfileSide, JobFileError> {
    match text {
        "inside" => Ok(JobProfileSide::Inside),
        "outside" => Ok(JobProfileSide::Outside),
        "on" => Ok(JobProfileSide::On),
        "auto" => Ok(JobProfileSide::Auto),
        _ => Err(JobFileError::invalid(format!("unknown profile side `{text}`"))),
    }
}

fn parse_profile_direction(value: Option<&Value>, kind: OperationKind) -> Result<CutDirection, JobFileError> {
    let Some(value) = value else {
        return Ok(CutDirection::Climb);
    };
    if !matches!(kind, OperationKind::Profile { .. }) {
        return Err(JobFileError::invalid("direction is only valid on a profile or a rotary finish"));
    }
    match as_str(value, "direction").map_err(from_cli)? {
        "climb" | "auto" => Ok(CutDirection::Climb),
        "conventional" => Ok(CutDirection::Conventional),
        other => Err(JobFileError::invalid(format!("unknown direction `{other}`; a profile takes auto, climb, or conventional"))),
    }
}

fn parse_profile_compensation(value: Option<&Value>, kind: OperationKind) -> Result<Compensation, JobFileError> {
    let Some(value) = value else {
        return Ok(Compensation::Computed);
    };
    if !matches!(kind, OperationKind::Profile { .. }) {
        return Err(JobFileError::invalid("compensation is only valid on a profile"));
    }
    let (compensation, _) = parse_compensation(value).map_err(from_cli)?;
    Ok(compensation)
}

fn parse_operation_layers(map: &Map<String, Value>) -> Result<Vec<String>, JobFileError> {
    match optional(map, "layers") {
        Some(value) => parse_layers(value),
        None if optional(map, "selector").is_some() => Ok(Vec::new()),
        None => Err(JobFileError::invalid("operation needs layers, or a selector")),
    }
}

fn parse_layers(value: &Value) -> Result<Vec<String>, JobFileError> {
    let list = array(value, "layers", MAX_LAYERS)?;
    if list.is_empty() {
        return Err(JobFileError::invalid("operation needs at least one layer"));
    }
    let mut layers = Vec::with_capacity(list.len());
    for item in list {
        let name = required_name(as_str(item, "layer").map_err(from_cli)?, "layer").map_err(from_cli)?;
        if layers.iter().any(|existing| existing == &name) {
            return Err(JobFileError::invalid(format!("layer `{name}` is repeated")));
        }
        layers.push(name);
    }
    Ok(layers)
}

fn parse_operation_feeds(value: &Value, scale: f64) -> Result<Feeds, JobFileError> {
    let map = object(value, "feeds").map_err(from_cli)?;
    check_keys(map, &["cut", "plunge"], "feeds").map_err(from_cli)?;
    let cut = cap_feed(scale_f64(require(map, "cut").map_err(from_cli)?, scale, "cut feed")?)?;
    let plunge = match optional(map, "plunge") {
        Some(value) => Some(cap_feed(scale_f64(value, scale, "plunge feed")?)?),
        None => None,
    };
    let plunge_only = match plunge {
        Some(plunge) => {
            let mut feeds = Map::new();
            feeds.insert("plunge".to_string(), number_value(plunge, "plunge feed")?);
            Some(Value::Object(feeds))
        }
        None => None,
    };
    parse_feeds(plunge_only.as_ref(), cut).map_err(from_cli)
}

fn parse_timing(op: &Map<String, Value>, scale: f64, tool: &JobTool, kind: OperationKind) -> Result<ProcessParams, JobFileError> {
    let mut params = Map::new();
    if let Some(timing) = optional(op, "timing") {
        let timing = object(timing, "timing").map_err(from_cli)?;
        check_keys(timing, &["pierce_delay", "post_delay", "pierce_process_on_during_delay", "post_process_on_during_delay"], "timing")
            .map_err(from_cli)?;
        copy_delay(&mut params, timing, "pierce_delay", "pierce_delay_s")?;
        copy_delay(&mut params, timing, "post_delay", "post_delay_s")?;
        copy_toggle(&mut params, timing, "pierce_process_on_during_delay")?;
        copy_toggle(&mut params, timing, "post_process_on_during_delay")?;
    }
    copy_height(&mut params, op, "pierce_height", scale)?;
    copy_height(&mut params, op, "cut_height", scale)?;
    let value = if params.is_empty() { None } else { Some(Value::Object(params)) };
    // `parse_params` fills the same defaults as `ProcessTiming::new`: pierce on, post off, delays 0.
    let mut parsed = parse_params(value.as_ref()).map_err(from_cli)?;
    parsed = apply_operation_power(op, tool, kind, parsed)?;
    parsed = apply_pierce_type(op, tool, kind, parsed)?;
    Ok(parsed)
}

fn parse_abrasive(value: Option<&Value>, name: &str, kind: &OperationKind, tool: &JobTool) -> Result<bool, JobFileError> {
    let Some(value) = value else {
        return Ok(false);
    };
    if !matches!(kind, OperationKind::Profile { .. }) {
        return Err(op_invalid(name, "abrasive is only valid on a profile"));
    }
    if tool.diameter().is_some() {
        return Err(op_invalid(name, "abrasive is only valid on a kerf tool"));
    }
    if tool.is_wire() {
        return Err(op_invalid(name, "a wire profile cannot be combined with abrasive or preheat"));
    }
    as_bool(value, "abrasive").map_err(from_cli)
}

fn parse_preheat(
    map: &Map<String, Value>,
    name: &str,
    kind: &OperationKind,
    tool: &JobTool,
    abrasive: bool,
) -> Result<(bool, Option<f64>), JobFileError> {
    let preheat = match optional(map, "preheat") {
        Some(value) => {
            if !matches!(kind, OperationKind::Profile { .. }) {
                return Err(op_invalid(name, "preheat is only valid on a profile"));
            }
            if tool.diameter().is_some() {
                return Err(op_invalid(name, "preheat is only valid on a kerf tool"));
            }
            if tool.is_wire() {
                return Err(op_invalid(name, "a wire profile cannot be combined with abrasive or preheat"));
            }
            as_bool(value, "preheat").map_err(from_cli)?
        }
        None => false,
    };
    let min_preheat = match optional(map, "min_preheat") {
        Some(value) => {
            if !preheat {
                return Err(op_invalid(name, "min_preheat is only valid with preheat"));
            }
            Some(parse_min_preheat(value)?)
        }
        None if preheat => return Err(op_invalid(name, "min_preheat is required when preheat is true")),
        None => None,
    };
    if preheat && abrasive {
        return Err(op_invalid(name, "preheat cannot be combined with abrasive"));
    }
    Ok((preheat, min_preheat))
}

fn parse_min_preheat(value: &Value) -> Result<f64, JobFileError> {
    let seconds = as_f64(value, "min_preheat").map_err(from_cli)?;
    if seconds < 0.0 {
        return Err(JobFileError::invalid("min_preheat must be at least 0"));
    }
    if seconds > MAX_DELAY_S {
        return Err(JobFileError::invalid(format!("min_preheat is larger than {MAX_DELAY_S} s")));
    }
    Ok(seconds)
}

fn parse_wire_profile(
    map: &Map<String, Value>,
    name: &str,
    kind: &OperationKind,
    tool: &JobTool,
    abrasive: bool,
    preheat: bool,
    scale: f64,
) -> Result<(Option<f64>, Option<(f64, f64)>, Vec<WireSkim>, bool), JobFileError> {
    let has_wire_keys = optional(map, "spark_gap").is_some()
        || optional(map, "start_hole").is_some()
        || optional(map, "skims").is_some()
        || optional(map, "flush").is_some();
    if !tool.is_wire() {
        if has_wire_keys {
            return Err(op_invalid(name, "spark_gap, start_hole, skims and flush are only valid on a wire tool"));
        }
        return Ok((None, None, Vec::new(), false));
    }
    if !matches!(kind, OperationKind::Profile { .. }) {
        return Err(op_invalid(name, "a wire tool is only valid on a profile"));
    }
    if abrasive || preheat {
        return Err(op_invalid(name, "a wire profile cannot be combined with abrasive or preheat"));
    }
    if optional(map, "lead_in").is_some() || optional(map, "lead_out").is_some() {
        return Err(op_invalid(name, "a wire profile uses start_hole as the lead, not lead_in or lead_out"));
    }
    if optional(map, "pierce_type").is_some() {
        return Err(op_invalid(name, "pierce_type is not valid on a wire profile"));
    }
    let Some(gap_value) = optional(map, "spark_gap") else {
        return Err(op_invalid(name, "spark_gap is required on a wire profile"));
    };
    let spark_gap = parse_spark_gap(gap_value, scale, "spark_gap")?;
    let start_hole = match optional(map, "start_hole") {
        Some(value) => Some(parse_start_hole(value, scale)?),
        None => return Err(op_invalid(name, "start_hole is required on a wire profile")),
    };
    let skims = parse_skims(optional(map, "skims"), spark_gap, scale)?;
    if let Some(spec) = optional(map, "tabs") {
        refuse_multiple_wire_tabs(spec, name)?;
    }
    let flush = match optional(map, "flush") {
        Some(value) => as_bool(value, "flush").map_err(from_cli)?,
        None => false,
    };
    Ok((Some(spark_gap), start_hole, skims, flush))
}

fn parse_kerf_tilt(
    map: &Map<String, Value>,
    name: &str,
    kind: &OperationKind,
    tool: &JobTool,
    has_index: bool,
) -> Result<Option<KerfTilt>, JobFileError> {
    let Some(value) = optional(map, "tilt") else {
        return Ok(None);
    };
    if !matches!(kind, OperationKind::Profile { .. }) {
        return Err(op_invalid(name, "tilt is only valid on a kerf profile"));
    }
    if tool.is_wire() {
        return Err(op_invalid(name, "tilt is not valid on a wire tool"));
    }
    if tool.diameter().is_some() {
        return Err(op_invalid(name, "tilt is only valid on a kerf tool"));
    }
    if has_index {
        return Err(op_invalid(name, "tilt cannot be combined with index_deg"));
    }
    let tilt_map = object(value, "tilt").map_err(from_cli)?;
    check_keys(tilt_map, &["lead_deg", "taper_deg", "chart"], "tilt").map_err(from_cli)?;
    if optional(tilt_map, "lead_deg").is_none() && optional(tilt_map, "taper_deg").is_none() {
        return Err(op_invalid(name, "tilt needs lead_deg or taper_deg"));
    }
    let lead_deg = parse_tilt_angle(optional(tilt_map, "lead_deg"), "lead_deg")?;
    let taper_deg = parse_tilt_angle(optional(tilt_map, "taper_deg"), "taper_deg")?;
    let chart_path = match optional(tilt_map, "chart") {
        Some(value) => {
            let path = as_str(value, "tilt.chart").map_err(from_cli)?;
            if path.is_empty() {
                return Err(op_invalid(name, "tilt.chart: path is empty"));
            }
            Some(path.to_string())
        }
        None => None,
    };
    Ok(Some(KerfTilt { lead_deg, requested_taper_deg: taper_deg, head_taper_deg: taper_deg, chart_path, chart_reference: None }))
}

fn parse_tilt_angle(value: Option<&Value>, what: &str) -> Result<f64, JobFileError> {
    let Some(value) = value else {
        return Ok(0.0);
    };
    let degrees = as_f64(value, what).map_err(from_cli)?;
    if !degrees.is_finite() || degrees <= -90.0 || degrees >= 90.0 {
        return Err(JobFileError::invalid(format!("{what} must be in (-90, 90) degrees")));
    }
    Ok(degrees)
}

fn resolve_tilt_charts(job_path: &Path, operations: &mut [Operation]) -> Result<(), JobFileError> {
    for operation in operations {
        let Some(tilt) = operation.tilt.as_mut() else {
            continue;
        };
        let Some(relative) = tilt.chart_path.clone() else {
            continue;
        };
        let chart = load_tilt_chart(job_path, &relative)?;
        tilt.head_taper_deg = remap_taper(tilt.requested_taper_deg, &chart)?;
        tilt.chart_reference = Some(chart.reference);
    }
    Ok(())
}

struct TiltChart {
    reference: String,
    /// Sorted unique (`requested_deg`, `head_deg`) pairs from the cited file.
    entries: Vec<(f64, f64)>,
}

fn load_tilt_chart(job_path: &Path, relative: &str) -> Result<TiltChart, JobFileError> {
    let dir = job_path.parent().unwrap_or(Path::new(""));
    let path = dir.join(relative);
    let text = read_tilt_chart(&path)?;
    let value: Value = serde_json::from_str(&text).map_err(|err| JobFileError::invalid(format!("tilt.chart: {err}")))?;
    let map = object(&value, "tilt.chart").map_err(from_cli)?;
    check_keys(map, &["reference", "taper"], "tilt.chart").map_err(from_cli)?;
    let Some(reference_value) = optional(map, "reference") else {
        return Err(JobFileError::invalid("tilt.chart: a measured chart needs a citation in `reference`"));
    };
    let reference = as_str(reference_value, "tilt.chart.reference").map_err(from_cli)?.trim();
    if reference.is_empty() {
        return Err(JobFileError::invalid("tilt.chart: a measured chart needs a citation in `reference`"));
    }
    let taper_value = require(map, "taper").map_err(from_cli)?;
    let list = taper_value.as_array().ok_or_else(|| JobFileError::invalid("tilt.chart: taper must be an array"))?;
    if list.is_empty() {
        return Err(JobFileError::invalid("tilt.chart: taper needs at least one cited entry"));
    }
    if list.len() > 4096 {
        return Err(JobFileError::invalid("tilt.chart: taper has too many entries"));
    }
    let mut entries = Vec::new();
    for (index, item) in list.iter().enumerate() {
        let entry = object(item, &format!("tilt.chart.taper[{index}]")).map_err(from_cli)?;
        check_keys(entry, &["requested_deg", "head_deg"], "tilt.chart.taper entry").map_err(from_cli)?;
        let requested = as_f64(require(entry, "requested_deg").map_err(from_cli)?, "requested_deg").map_err(from_cli)?;
        let head = as_f64(require(entry, "head_deg").map_err(from_cli)?, "head_deg").map_err(from_cli)?;
        if !requested.is_finite() {
            return Err(JobFileError::invalid(format!("tilt.chart: taper[{index}].requested_deg must be finite")));
        }
        if !head.is_finite() || head <= -90.0 || head >= 90.0 {
            return Err(JobFileError::invalid(format!("tilt.chart: taper[{index}].head_deg must be in (-90, 90) degrees")));
        }
        entries.push((requested, head));
    }
    entries.sort_by(|left, right| left.0.partial_cmp(&right.0).unwrap_or(std::cmp::Ordering::Equal));
    for pair in entries.windows(2) {
        if (pair[1].0 - pair[0].0).abs() <= 1e-12 {
            return Err(JobFileError::invalid("tilt.chart: requested_deg values must be unique"));
        }
    }
    Ok(TiltChart { reference: reference.to_string(), entries })
}

fn read_tilt_chart(path: &Path) -> Result<String, JobFileError> {
    let file = File::open(path).map_err(|err| JobFileError::invalid(format!("tilt.chart: {}: {err}", path.display())))?;
    if let Ok(meta) = file.metadata()
        && meta.len() > MAX_JSON_BYTES as u64
    {
        return Err(JobFileError::invalid(format!("tilt.chart: {} is larger than {MAX_JSON_BYTES} bytes", path.display())));
    }
    let mut bytes = Vec::new();
    file.take(MAX_JSON_BYTES as u64 + 1)
        .read_to_end(&mut bytes)
        .map_err(|err| JobFileError::invalid(format!("tilt.chart: {}: {err}", path.display())))?;
    if bytes.len() > MAX_JSON_BYTES {
        return Err(JobFileError::invalid(format!("tilt.chart: {} is larger than {MAX_JSON_BYTES} bytes", path.display())));
    }
    String::from_utf8(bytes).map_err(|_| JobFileError::invalid(format!("tilt.chart: {} is not valid UTF-8", path.display())))
}

fn remap_taper(requested: f64, chart: &TiltChart) -> Result<f64, JobFileError> {
    let first = chart.entries[0].0;
    let last = chart.entries[chart.entries.len() - 1].0;
    if requested < first - 1e-12 || requested > last + 1e-12 {
        return Err(JobFileError::invalid(format!("tilt.chart: requested taper {requested} deg is outside the cited table [{first}, {last}] deg")));
    }
    for window in chart.entries.windows(2) {
        let (x0, y0) = window[0];
        let (x1, y1) = window[1];
        if requested < x0 - 1e-12 {
            break;
        }
        if (requested - x0).abs() <= 1e-12 {
            return Ok(y0);
        }
        if requested <= x1 + 1e-12 {
            if (requested - x1).abs() <= 1e-12 {
                return Ok(y1);
            }
            let t = (requested - x0) / (x1 - x0);
            return Ok(y0 + t * (y1 - y0));
        }
    }
    if (requested - last).abs() <= 1e-12 {
        return Ok(chart.entries[chart.entries.len() - 1].1);
    }
    Err(JobFileError::invalid(format!("tilt.chart: requested taper {requested} deg is outside the cited table [{first}, {last}] deg")))
}

fn check_wire_operation(
    name: &str,
    depth: f64,
    step_down: f64,
    stock: &StockToLeave,
    finish: Option<&Finish>,
    entry: DepthEntry,
    params: &ProcessParams,
    compensation: Compensation,
    has_onion: bool,
) -> Result<(), JobFileError> {
    if !matches!(entry, DepthEntry::Plunge) {
        return Err(op_invalid(name, "a wire profile cannot use a ramp or helix entry"));
    }
    if finish.is_some() {
        return Err(op_invalid(name, "finish is not valid on a wire profile"));
    }
    if stock.wall() != 0.0 || stock.floor() != 0.0 {
        return Err(op_invalid(name, "stock_to_leave is not valid on a wire profile"));
    }
    if has_onion {
        return Err(op_invalid(name, "onion_skin is not valid on a wire profile"));
    }
    if !matches!(compensation, Compensation::Computed) {
        return Err(op_invalid(name, "a wire profile uses computed compensation"));
    }
    if step_down + 1e-12 < depth {
        return Err(op_invalid(name, "a wire profile cannot have multiple Z passes"));
    }
    if params.pierce_height_z().is_some() || params.cut_height_z().is_some() {
        return Err(op_invalid(name, "pierce_height and cut_height are not valid on a wire profile"));
    }
    let _ = depth;
    Ok(())
}

fn parse_spark_gap(value: &Value, scale: f64, what: &str) -> Result<f64, JobFileError> {
    let gap = as_f64(value, what).map_err(from_cli)? * scale;
    if !gap.is_finite() {
        return Err(JobFileError::invalid(format!("{what} must be finite")));
    }
    if gap < 0.0 {
        return Err(JobFileError::invalid(format!("{what} must be at least 0")));
    }
    cap_under(gap, MAX_MM, what)
}

fn parse_start_hole(value: &Value, scale: f64) -> Result<(f64, f64), JobFileError> {
    let map = object(value, "start_hole").map_err(from_cli)?;
    check_keys(map, &["x", "y"], "start_hole").map_err(from_cli)?;
    let x = as_f64(require(map, "x").map_err(from_cli)?, "start_hole x").map_err(from_cli)? * scale;
    let y = as_f64(require(map, "y").map_err(from_cli)?, "start_hole y").map_err(from_cli)? * scale;
    if !x.is_finite() || !y.is_finite() {
        return Err(JobFileError::invalid("start_hole coordinates must be finite"));
    }
    let x = cap_abs(x, MAX_MM, "start_hole x")?;
    let y = cap_abs(y, MAX_MM, "start_hole y")?;
    Ok((x, y))
}

fn cap_abs(value: f64, max: f64, what: &str) -> Result<f64, JobFileError> {
    if value.abs() > max {
        return Err(JobFileError::invalid(format!("{what} is outside ±{max} mm")));
    }
    Ok(value)
}

fn parse_skims(value: Option<&Value>, first_gap: f64, scale: f64) -> Result<Vec<WireSkim>, JobFileError> {
    let Some(value) = value else {
        return Ok(Vec::new());
    };
    let list = value.as_array().ok_or_else(|| JobFileError::invalid("skims must be an array"))?;
    if list.len() > 32 {
        return Err(JobFileError::invalid("skims has more than 32 passes"));
    }
    let mut out = Vec::with_capacity(list.len());
    let mut previous = first_gap;
    for (index, item) in list.iter().enumerate() {
        let map = object(item, "skim").map_err(from_cli)?;
        check_keys(map, &["spark_gap", "feeds", "power"], "skim").map_err(from_cli)?;
        let Some(gap_value) = optional(map, "spark_gap") else {
            return Err(JobFileError::invalid(format!("skims[{index}] must name spark_gap")));
        };
        let spark_gap = parse_spark_gap(gap_value, scale, "spark_gap")?;
        if spark_gap >= previous - 1e-12 {
            return Err(JobFileError::invalid("skim spark_gap must be smaller than the previous pass"));
        }
        let cut_feed = match optional(map, "feeds") {
            Some(feeds) => {
                let feeds_map = object(feeds, "feeds").map_err(from_cli)?;
                check_keys(feeds_map, &["cut"], "feeds").map_err(from_cli)?;
                Some(cap_feed(scale_f64(require(feeds_map, "cut").map_err(from_cli)?, scale, "cut feed")?)?)
            }
            None => None,
        };
        let power = match optional(map, "power") {
            Some(value) => Some(parse_power_fraction(value)?),
            None => None,
        };
        previous = spark_gap;
        out.push(WireSkim { spark_gap, cut_feed, power });
    }
    Ok(out)
}

fn parse_power_fraction(value: &Value) -> Result<f64, JobFileError> {
    let power = as_f64(value, "power").map_err(from_cli)?;
    if !power.is_finite() || !(0.0..=1.0).contains(&power) {
        return Err(JobFileError::invalid("power must be a finite number in 0..=1"));
    }
    Ok(power)
}

fn refuse_multiple_wire_tabs(value: &Value, name: &str) -> Result<(), JobFileError> {
    let map = object(value, "tabs").map_err(from_cli)?;
    if let Some(count) = optional(map, "count") {
        let count = as_f64(count, "tabs.count").map_err(from_cli)?;
        if (count - 1.0).abs() > 1e-9 {
            return Err(op_invalid(name, "a wire profile may have at most one tab"));
        }
    }
    Ok(())
}

fn apply_pierce_type(map: &Map<String, Value>, tool: &JobTool, kind: OperationKind, params: ProcessParams) -> Result<ProcessParams, JobFileError> {
    match optional(map, "pierce_type") {
        Some(_) if matches!(kind, OperationKind::LaserRaster) => Err(JobFileError::invalid("pierce_type is not valid on a laser raster")),
        Some(_) if tool.diameter().is_some() => Err(JobFileError::invalid("pierce_type is only valid on a laser or torch operation")),
        Some(_) if !matches!(kind, OperationKind::Profile { .. }) => Err(JobFileError::invalid("pierce_type is only valid on a profile")),
        Some(value) => {
            let name = as_str(value, "pierce_type").map_err(from_cli)?;
            set_pierce_type(params, name).map_err(from_cli)
        }
        None => Ok(params),
    }
}

/// `power` is the IR fraction 0..1. Optional on a kerf (laser or torch) operation. Omitted, the
/// IR leaves power unset and a `power_scale` post writes `S0`. Rejected on a diameter tool and on a
/// raster, whose image already sets per-move power.
fn apply_operation_power(
    map: &Map<String, Value>,
    tool: &JobTool,
    kind: OperationKind,
    params: ProcessParams,
) -> Result<ProcessParams, JobFileError> {
    let kerf = tool.diameter().is_none();
    match optional(map, "power") {
        Some(_) if matches!(kind, OperationKind::LaserRaster) => Err(JobFileError::invalid("power is not valid on a laser raster")),
        Some(_) if !kerf => Err(JobFileError::invalid("power is only valid on a laser or torch operation")),
        Some(value) if value.is_object() => Ok(params),
        Some(value) => {
            let power = as_f64(value, "power").map_err(from_cli)?;
            if !(power.is_finite() && (0.0..=1.0).contains(&power)) {
                return Err(JobFileError::invalid("power must be in 0..=1"));
            }
            params.power(Some(power)).map_err(|err| JobFileError::Invalid { message: err.to_string() })
        }
        None => Ok(params),
    }
}

fn copy_delay(params: &mut Map<String, Value>, timing: &Map<String, Value>, from: &str, to: &str) -> Result<(), JobFileError> {
    let Some(value) = optional(timing, from) else {
        return Ok(());
    };
    let seconds = as_f64(value, from).map_err(from_cli)?;
    if seconds > MAX_DELAY_S {
        return Err(JobFileError::invalid(format!("{from} is larger than {MAX_DELAY_S} s")));
    }
    params.insert(to.to_string(), number_value(seconds, from)?);
    Ok(())
}

fn copy_toggle(params: &mut Map<String, Value>, timing: &Map<String, Value>, key: &str) -> Result<(), JobFileError> {
    let Some(value) = optional(timing, key) else {
        return Ok(());
    };
    let on = as_bool(value, key).map_err(from_cli)?;
    params.insert(key.to_string(), Value::Bool(on));
    Ok(())
}

fn copy_height(params: &mut Map<String, Value>, op: &Map<String, Value>, key: &str, scale: f64) -> Result<(), JobFileError> {
    let Some(value) = optional(op, key) else {
        return Ok(());
    };
    let z = finite_height(scale_f64(value, scale, key)?, key)?;
    params.insert(key.to_string(), number_value(z, key)?);
    Ok(())
}

fn finite_height(z: f64, what: &str) -> Result<f64, JobFileError> {
    if !z.is_finite() {
        return Err(JobFileError::invalid(format!("{what} must be finite")));
    }
    if z.abs() > MAX_MM {
        return Err(JobFileError::invalid(format!("{what} is outside ±{MAX_MM} mm")));
    }
    Ok(z)
}

fn check_depth(depth: f64, step_down: f64) -> Result<(), JobFileError> {
    let depths = campanion_path::pass_depths(depth, step_down).map_err(depth_plan_error)?;
    if depths.is_empty() {
        return Err(JobFileError::invalid("depth plan is empty"));
    }
    Ok(())
}

/// Optional skin on a profile, pocket, face, engrave, drill or wrap.
///
/// The length is positive and strictly less than `depth`. Roughing passes use
/// `depth - onion_skin`, then one pass at `depth`. An omitted field stays `None`.
fn parse_onion_skin(
    map: &Map<String, Value>,
    kind: OperationKind,
    depth: f64,
    step_down: f64,
    finish: Option<&Finish>,
    start_depth: f64,
    scale: f64,
) -> Result<Option<f64>, JobFileError> {
    let Some(value) = optional(map, "onion_skin") else {
        return Ok(None);
    };
    if !matches!(
        kind,
        OperationKind::Profile { .. }
            | OperationKind::Pocket
            | OperationKind::Face
            | OperationKind::Engrave
            | OperationKind::Drill
            | OperationKind::Wrap
    ) {
        return Err(JobFileError::invalid("onion_skin is only valid on a profile, a pocket, a face, an engrave, a drill or a wrap"));
    }
    let skin = positive_length(value, scale, "onion_skin")?;
    if skin >= depth {
        return Err(JobFileError::invalid("onion_skin must be less than depth"));
    }
    if skin >= depth - start_depth {
        return Err(JobFileError::invalid("start_depth must be less than depth - onion_skin"));
    }
    check_onion_plan(depth - start_depth, step_down, skin)?;
    if let Some(finish) = finish {
        check_onion_plan(depth - start_depth, finish.step_down(), skin)?;
    }
    Ok(Some(skin))
}

fn check_onion_plan(depth: f64, step_down: f64, skin: f64) -> Result<(), JobFileError> {
    let plan = DepthPlan::new(0.0, depth, step_down, DepthEntry::Plunge).with_onion_skin(skin);
    plan.depths().map_err(depth_plan_error)?;
    Ok(())
}

fn depth_plan_error(err: impl std::fmt::Display) -> JobFileError {
    let message = err.to_string();
    let detail = message.strip_prefix("invalid input: ").unwrap_or(message.as_str());
    let detail = detail.replacen("total depth", "depth", 1);
    let detail = detail.replacen("step-down", "step_down", 1);
    JobFileError::invalid(detail.replacen("onion skin", "onion_skin", 1))
}

fn scale_key(map: &mut Map<String, Value>, key: &str, scale: f64) -> Result<(), JobFileError> {
    let Some(value) = optional(map, key) else {
        return Ok(());
    };
    let scaled = scale_f64(value, scale, key)?;
    map.insert(key.to_string(), number_value(scaled, key)?);
    Ok(())
}

fn scale_f64(value: &Value, scale: f64, what: &str) -> Result<f64, JobFileError> {
    let number = as_f64(value, what).map_err(from_cli)?;
    let scaled = number * scale;
    if scaled.is_finite() { Ok(scaled) } else { Err(JobFileError::invalid(format!("{what} must be finite"))) }
}

fn cap_feed(value: f64) -> Result<f64, JobFileError> {
    if value > MAX_FEED_MM_PER_MIN { Err(JobFileError::invalid(format!("feed is larger than {MAX_FEED_MM_PER_MIN} mm/min"))) } else { Ok(value) }
}

fn cap_under(value: f64, max: f64, what: &str) -> Result<f64, JobFileError> {
    if value > max { Err(JobFileError::invalid(format!("{what} is larger than {max}"))) } else { Ok(value) }
}

fn number_value(number: f64, what: &str) -> Result<Value, JobFileError> {
    let Some(json) = Number::from_f64(number) else {
        return Err(JobFileError::invalid(format!("{what} must be finite")));
    };
    Ok(Value::Number(json))
}

fn array<'a>(value: &'a Value, what: &str, max: usize) -> Result<&'a Vec<Value>, JobFileError> {
    let Some(list) = value.as_array() else {
        return Err(JobFileError::invalid(format!("{what} must be an array")));
    };
    if list.len() > max {
        return Err(JobFileError::invalid(format!("too many {what}: {} > {max}", list.len())));
    }
    Ok(list)
}

/// A component this close to zero, or to ±X, is treated as that direction.
const PLANE_DIR_EPS: f64 = 1e-9;

fn op_invalid(name: &str, detail: impl fmt::Display) -> JobFileError {
    JobFileError::invalid(format!("operation `{name}`: {detail}"))
}

fn named_field(name: &str, err: JobFileError) -> JobFileError {
    match err {
        JobFileError::Invalid { message } => {
            let detail = message.strip_prefix("invalid input: ").unwrap_or(message.as_str());
            if detail.starts_with("operation `") { JobFileError::Invalid { message } } else { op_invalid(name, detail) }
        }
        other => other,
    }
}

fn take_plane(name: &str, map: &Map<String, Value>, kind: &OperationKind, indexed: bool, scale: f64) -> Result<Option<WorkPlane>, JobFileError> {
    let Some(value) = optional(map, "plane") else {
        return Ok(None);
    };
    if let Some(type_name) = unsupported_plane(kind) {
        return Err(op_invalid(name, format!("plane is not supported on {type_name}")));
    }
    if indexed {
        return Err(op_invalid(name, "plane and index_deg cannot be combined"));
    }
    Ok(Some(parse_plane(name, value, scale)?))
}

fn unsupported_plane(kind: &OperationKind) -> Option<&'static str> {
    match kind {
        OperationKind::Wrap => Some("wrap"),
        OperationKind::RotaryFinish => Some("rotary_finish"),
        OperationKind::Surface => Some("surface"),
        OperationKind::Rough => Some("rough"),
        OperationKind::Waterline => Some("waterline"),
        _ => None,
    }
}

fn attach_plane(mut operation: Operation, plane: Option<WorkPlane>) -> Operation {
    operation.plane = plane;
    operation
}

fn parse_plane(name: &str, value: &Value, scale: f64) -> Result<WorkPlane, JobFileError> {
    let map = object(value, "plane").map_err(|err| named_field(name, from_cli(err)))?;
    check_keys(map, &["origin", "normal", "x_dir"], "plane").map_err(|err| named_field(name, from_cli(err)))?;
    let origin = parse_plane_origin(name, require(map, "origin").map_err(|err| named_field(name, from_cli(err)))?, scale)?;
    let normal = plane_normal(name, require(map, "normal").map_err(|err| named_field(name, from_cli(err)))?)?;
    let raw_x = match optional(map, "x_dir") {
        Some(value) => plane_vector(name, value, "plane x_dir")?,
        None => default_plane_x(normal),
    };
    let x_dir = match unit_direction(project_onto_plane(raw_x, normal)) {
        Ok(direction) => direction,
        Err(PlaneDirError::NotFinite) => return Err(op_invalid(name, "plane x_dir must be finite")),
        Err(PlaneDirError::Zero) => return Err(op_invalid(name, "plane x_dir is parallel to the normal")),
    };
    Ok(WorkPlane { origin, normal, x_dir })
}

fn parse_plane_origin(name: &str, value: &Value, scale: f64) -> Result<Vec3, JobFileError> {
    let list = array(value, "plane origin", 3).map_err(|err| named_field(name, err))?;
    if list.len() != 3 {
        return Err(op_invalid(name, "plane origin must be exactly 3 numbers"));
    }
    let mut coords = [0.0; 3];
    for (slot, item) in coords.iter_mut().zip(list.iter()) {
        let scaled = scale_f64(item, scale, "plane origin").map_err(|err| named_field(name, err))?;
        *slot = finite_height(scaled, "plane origin").map_err(|err| named_field(name, err))?;
    }
    Vec3::new(coords[0], coords[1], coords[2]).map_err(|err| JobFileError::Invalid { message: err.to_string() })
}

fn plane_normal(name: &str, value: &Value) -> Result<Vec3, JobFileError> {
    let raw = plane_vector(name, value, "plane normal")?;
    match unit_direction(raw) {
        Ok(direction) => Ok(direction),
        Err(PlaneDirError::NotFinite) => Err(op_invalid(name, "plane normal must be finite")),
        Err(PlaneDirError::Zero) => Err(op_invalid(name, "plane normal is zero")),
    }
}

/// Direction components. Not scaled by `units`.
fn plane_vector(name: &str, value: &Value, what: &str) -> Result<Vec3, JobFileError> {
    let list = array(value, what, 3).map_err(|err| named_field(name, err))?;
    if list.len() != 3 {
        return Err(op_invalid(name, format!("{what} must be exactly 3 numbers")));
    }
    let mut coords = [0.0; 3];
    for (slot, item) in coords.iter_mut().zip(list.iter()) {
        let number = as_f64(item, what).map_err(|err| named_field(name, from_cli(err)))?;
        if !number.is_finite() {
            return Err(op_invalid(name, format!("{what} must be finite")));
        }
        *slot = number;
    }
    Vec3::new(coords[0], coords[1], coords[2]).map_err(|err| JobFileError::Invalid { message: err.to_string() })
}

fn default_plane_x(normal: Vec3) -> Vec3 {
    let seed = if near_pm_x(normal) { Vec3::Y } else { Vec3::X };
    project_onto_plane(seed, normal)
}

fn near_pm_x(normal: Vec3) -> bool {
    let to_pos = hypot3(normal.x() - 1.0, normal.y(), normal.z());
    let to_neg = hypot3(normal.x() + 1.0, normal.y(), normal.z());
    to_pos <= PLANE_DIR_EPS || to_neg <= PLANE_DIR_EPS
}

fn project_onto_plane(vector: Vec3, normal: Vec3) -> Vec3 {
    let along = vector.x() * normal.x() + vector.y() * normal.y() + vector.z() * normal.z();
    match Vec3::new(vector.x() - normal.x() * along, vector.y() - normal.y() * along, vector.z() - normal.z() * along) {
        Ok(projected) => projected,
        Err(_) => Vec3::ZERO,
    }
}

enum PlaneDirError {
    Zero,
    NotFinite,
}

fn unit_direction(vector: Vec3) -> Result<Vec3, PlaneDirError> {
    let length_sq = vector.x() * vector.x() + vector.y() * vector.y() + vector.z() * vector.z();
    if !length_sq.is_finite() {
        return Err(PlaneDirError::NotFinite);
    }
    let length = length_sq.sqrt();
    if length <= PLANE_DIR_EPS {
        return Err(PlaneDirError::Zero);
    }
    Vec3::new(vector.x() / length, vector.y() / length, vector.z() / length).map_err(|_| PlaneDirError::NotFinite)
}

fn hypot3(x: f64, y: f64, z: f64) -> f64 {
    (x * x + y * y + z * z).sqrt()
}

fn load_kinematics(job_path: &Path, value: &Value) -> Result<Kinematics, JobFileError> {
    let relative = as_str(value, "kinematics").map_err(from_cli)?;
    if relative.is_empty() {
        return Err(JobFileError::invalid("kinematics: path is empty"));
    }
    let dir = job_path.parent().unwrap_or(Path::new(""));
    let path = dir.join(relative);
    let text = read_kinematics(&path)?;
    Kinematics::from_json(&text).map_err(|err| JobFileError::invalid(format!("kinematics: {}", kinematics_detail(err))))
}

fn read_kinematics(path: &Path) -> Result<String, JobFileError> {
    let file = File::open(path).map_err(|err| JobFileError::invalid(format!("kinematics: {}: {err}", path.display())))?;
    if let Ok(meta) = file.metadata()
        && meta.len() > MAX_JSON_BYTES as u64
    {
        return Err(JobFileError::invalid(format!("kinematics: {} is larger than {MAX_JSON_BYTES} bytes", path.display())));
    }
    let mut bytes = Vec::new();
    file.take(MAX_JSON_BYTES as u64 + 1)
        .read_to_end(&mut bytes)
        .map_err(|err| JobFileError::invalid(format!("kinematics: {}: {err}", path.display())))?;
    if bytes.len() > MAX_JSON_BYTES {
        return Err(JobFileError::invalid(format!("kinematics: {} is larger than {MAX_JSON_BYTES} bytes", path.display())));
    }
    String::from_utf8(bytes).map_err(|_| JobFileError::invalid(format!("kinematics: {} is not valid UTF-8", path.display())))
}

fn kinematics_detail(err: campanion_ir::IrError) -> String {
    match err {
        campanion_ir::IrError::InvalidInput(message) => message,
        other => other.to_string(),
    }
}

fn parse_solution(value: Option<&Value>) -> Result<SolutionPolicy, JobFileError> {
    let Some(value) = value else {
        return Ok(SolutionPolicy::Nearest);
    };
    match as_str(value, "solution").map_err(from_cli)? {
        "nearest" => Ok(SolutionPolicy::Nearest),
        "first_positive" => Ok(SolutionPolicy::FirstPositive),
        "first_negative" => Ok(SolutionPolicy::FirstNegative),
        _ => Err(JobFileError::invalid("solution must be \"nearest\", \"first_positive\" or \"first_negative\"")),
    }
}

fn check_reachable(kinematics: &Kinematics, policy: SolutionPolicy, operation: &Operation) -> Result<(), JobFileError> {
    let (tip, axis) = match operation.plane() {
        Some(plane) => (plane.origin(), plane.normal()),
        None => (Vec3::ZERO, Vec3::Z),
    };
    kinematics.choose(&ToolPose { tip, axis }, 0.0, policy.choice([0.0, 0.0])).map_err(|err| op_invalid(operation.name(), kinematics_detail(err)))?;
    Ok(())
}

fn at_index(kind: &str, index: usize, err: JobFileError) -> JobFileError {
    match err {
        JobFileError::Invalid { message } => {
            let detail = message.strip_prefix("invalid input: ").unwrap_or(message.as_str());
            // A plane error already names the operation. Keep that text.
            if detail.starts_with("operation `") {
                return JobFileError::Invalid { message };
            }
            JobFileError::invalid(format!("{kind} {index}: {detail}"))
        }
        other => other,
    }
}

fn from_cli(err: CliError) -> JobFileError {
    JobFileError::Invalid { message: err.to_string() }
}

fn fold_dots(path: &Path) -> PathBuf {
    let mut out = PathBuf::new();
    for component in path.components() {
        match component {
            Component::CurDir => {}
            Component::ParentDir => {
                let top = out.components().next_back().map(|component| match component {
                    Component::Normal(_) => DotFold::Named,
                    Component::ParentDir => DotFold::Parent,
                    Component::RootDir | Component::Prefix(_) | Component::CurDir => DotFold::Root,
                });
                match top {
                    Some(DotFold::Named) => {
                        out.pop();
                    }
                    Some(DotFold::Root) => {}
                    Some(DotFold::Parent) | None => out.push(Component::ParentDir),
                }
            }
            other => out.push(other),
        }
    }
    out
}

enum DotFold {
    Named,
    Parent,
    Root,
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::job::pierce_type_of;
    use campanion_ir::{Document, Program, SolutionPolicy, Vec3};
    use campanion_path::{ControllerSide, Tool as PathTool};
    use proptest::prelude::*;
    use std::fs;
    use std::path::Path;
    use std::time::{SystemTime, UNIX_EPOCH};

    const EMPTY_HASH: &str = "cbf29ce484222325";

    fn near(actual: f64, expected: f64) {
        assert!((actual - expected).abs() < 1e-9, "{actual} != {expected}");
    }

    fn write_job(name: &str, text: &str) -> PathBuf {
        let ticks = SystemTime::now().duration_since(UNIX_EPOCH).map(|duration| duration.as_nanos()).unwrap_or(0);
        let dir = std::env::temp_dir().join(format!("campanion-jobfile-{name}-{ticks}"));
        fs::create_dir_all(&dir).expect("temp dir");
        let path = dir.join("nested").join("job.json");
        fs::create_dir_all(path.parent().expect("parent")).expect("nested");
        fs::write(&path, text).expect("write job");
        path
    }

    fn envelope(source_path: &str, tools: &str, ops: &str) -> String {
        format!(
            r#"{{"format":"campanion-job/1","source":{{"path":"{source_path}","hash":"{EMPTY_HASH}"}},"units":"mm","tools":{tools},"operations":{ops}}}"#
        )
    }

    fn start_depth_text(extra: &str) -> String {
        envelope(
            "part.svg",
            r#"[{"id":1,"diameter":6}]"#,
            &format!(
                r#"[{{"name":"continue","type":"pocket","layers":["PART"],"tool_id":1,"depth":8,"step_down":2,"feeds":{{"cut":1000}}{extra}}}]"#
            ),
        )
    }

    #[test]
    fn pocket_start_depth_defaults_and_scales_in_job_units() {
        let default = load(&write_job("start-default", &start_depth_text(""))).expect("default");
        assert_eq!(default.operations()[0].start_depth(), 0.0);
        let inch = start_depth_text(r#", "start_depth":3"#).replace(r#""units":"mm""#, r#""units":"inch""#);
        let inch = load(&write_job("start-inch", &inch)).expect("inch");
        near(inch.operations()[0].start_depth(), 3.0 * 25.4);
        near(inch.operations()[0].depth(), 8.0 * 25.4);
    }

    #[test]
    fn pocket_start_depth_rejects_invalid_intervals_and_allowance_conflicts() {
        for (extra, needle) in [
            (r#", "start_depth":-1"#, "start_depth must be at least 0"),
            (r#", "start_depth":8"#, "start_depth must be less than depth"),
            (r#", "start_depth":9"#, "start_depth must be less than depth"),
            (r#", "start_depth":"3""#, "start_depth"),
            (r#", "start_depth":1e300"#, "start_depth"),
            (r#", "start_depth":7,"stock_to_leave":{"floor":1}"#, "stock_to_leave floor"),
            (r#", "start_depth":7.5,"stock_to_leave":{"floor":1},"finish":{}"#, "stock_to_leave floor"),
            (r#", "start_depth":7,"onion_skin":1"#, "depth - onion_skin"),
            (r#", "start_depth":7.5,"onion_skin":1,"finish":{}"#, "depth - onion_skin"),
        ] {
            let err = load(&write_job("start-invalid", &start_depth_text(extra))).expect_err("invalid pocket");
            assert!(err.to_string().contains(needle), "{extra}: {err}");
        }
        for hostile in ["NaN", "Infinity", "1e9999"] {
            assert!(load(&write_job("start-hostile", &start_depth_text(&format!(",\"start_depth\":{hostile}")))).is_err());
        }
    }

    #[test]
    fn start_depth_is_rejected_on_every_other_operation_even_when_zero() {
        for kind in
            ["profile", "drill", "engrave", "face", "chamfer", "surface", "rough", "waterline", "wrap", "rotary_finish", "laser_raster", "laser_fill"]
        {
            let mut text = start_depth_text(r#", "start_depth":0"#).replace(r#""type":"pocket""#, &format!("\"type\":\"{kind}\""));
            if matches!(kind, "profile" | "chamfer") {
                text = text.replace(r#""layers""#, r#""side":"outside","layers""#);
            }
            let err = load(&write_job("start-kind", &text)).expect_err("unsupported start_depth");
            assert!(err.to_string().contains("start_depth is only valid on a pocket"), "{kind}: {err}");
        }
    }

    #[test]
    fn pocket_start_depth_pass_limits_apply_to_remaining_material_and_finish() {
        let text = start_depth_text(r#", "start_depth":1999,"finish":{"step_down":0.001}"#)
            .replace(r#""depth":8"#, r#""depth":2000"#)
            .replace(r#""step_down":2"#, r#""step_down":0.001"#);
        load(&write_job("start-limit-ok", &text)).expect("1000 remaining passes");
        for text in [text.replace("1999", "1998"), text.replace("0.001", "0.0001"), text.replace("2000", "1000001")] {
            let err = load(&write_job("start-limit-bad", &text)).expect_err("bounded passes/depth");
            assert!(err.to_string().contains("too many depth passes") || err.to_string().contains("1000000"), "{err}");
        }
        let text = start_depth_text(r#", "start_depth":3,"onion_skin":1,"finish":{"step_down":0.001}"#);
        assert!(load(&write_job("start-finish-limit", &text)).is_err());
    }

    #[test]
    fn kerf_operations_accept_optional_power_in_zero_to_one() {
        let tools = r#"[{"id":1,"kerf":0.2}]"#;
        let missing = r#"{"name":"cut","type":"profile","layers":["L"],"side":"outside","tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":300}}"#;
        load(&write_job("power-missing", &op_job("mm", tools, missing))).expect("omitted power is allowed");
        for (name, op) in [
            (
                "power-ok",
                r#"{"name":"cut","type":"profile","layers":["L"],"side":"outside","tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":300},"power":0.2}"#,
            ),
            (
                "power-zero",
                r#"{"name":"cut","type":"profile","layers":["L"],"side":"outside","tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":300},"power":0}"#,
            ),
            (
                "power-full",
                r#"{"name":"cut","type":"profile","layers":["L"],"side":"outside","tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":300},"power":1}"#,
            ),
        ] {
            load(&write_job(name, &op_job("mm", tools, op))).unwrap_or_else(|err| panic!("{name}: {err}"));
        }
        for (op, needle) in [
            (
                r#"{"name":"cut","type":"profile","layers":["L"],"side":"outside","tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":300},"power":-0.1}"#,
                "power must be in 0..=1",
            ),
            (
                r#"{"name":"cut","type":"profile","layers":["L"],"side":"outside","tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":300},"power":1.01}"#,
                "power must be in 0..=1",
            ),
        ] {
            let err = load(&write_job("power-range", &op_job("mm", tools, op))).expect_err("range");
            assert!(err.to_string().contains(needle), "{op}: {err}");
        }
    }

    #[test]
    fn diameter_operations_reject_power() {
        let tools = r#"[{"id":1,"diameter":6}]"#;
        let op =
            r#"{"name":"cut","type":"profile","layers":["L"],"side":"outside","tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":300},"power":0.2}"#;
        let err = load(&write_job("power-mill", &op_job("mm", tools, op))).expect_err("mill");
        assert!(err.to_string().contains("power is only valid on a laser or torch operation"), "{err}");
    }

    #[test]
    fn fnv1a64_known_vectors() {
        assert_eq!(hash_bytes(b""), "cbf29ce484222325");
        assert_eq!(hash_bytes(b"a"), "af63dc4c8601ec8c");
        assert_eq!(hash_bytes(b"foobar"), "85944171f73967e8");
        assert_ne!(hash_bytes(b"foobar"), hash_bytes(b"foobas"));
    }

    #[test]
    fn loads_operations_and_detects_source_changes() {
        let text = r#"{
          "format": "campanion-job/1",
          "source": { "path": "../parts/plate.dxf", "hash": "CBF29CE484222325" },
          "units": "mm",
          "tools": [ { "id": 1, "diameter": 6.0 }, { "id": 2, "kerf": 1.2 } ],
          "operations": [
            {
              "name": "outer",
              "type": "profile",
              "layers": ["OUTLINE"],
              "side": "outside",
              "tool_id": 1,
              "depth": 3.0,
              "step_down": 1.5,
              "feeds": { "cut": 1000.0, "plunge": 300.0 },
              "timing": { "pierce_delay": 0.25 }
            },
            {
              "name": "holes",
              "type": "drill",
              "layers": ["HOLES"],
              "tool_id": 1,
              "depth": 10.0,
              "step_down": 10.0,
              "feeds": { "cut": 800.0 }
            },
            {
              "name": "mark",
              "type": "engrave",
              "layers": ["MARK", "TEXT"],
              "tool_id": 2,
              "depth": 0.2,
              "step_down": 0.2,
              "feeds": { "cut": 500.0 },
              "power": 1
            }
          ]
        }"#;
        let path = write_job("mm", text);
        let job = load(&path).expect("load");
        assert_eq!(job.format(), FORMAT_TAG);
        assert_eq!(job.units(), Units::Millimetre);
        assert_eq!(job.units().to_string(), "mm");
        assert_eq!(job.source().path(), "../parts/plate.dxf");
        assert_eq!(job.source().hash(), EMPTY_HASH);
        assert!(source_path(&job).ends_with("parts/plate.dxf"));
        assert!(!source_changed(&job, b""));
        assert!(source_changed(&job, b"a"));
        let updated = with_updated_hash(&job, b"a");
        assert_eq!(updated.source().hash(), hash_bytes(b"a"));
        assert!(!source_changed(&updated, b"a"));
        assert_eq!(job.source().hash(), EMPTY_HASH);
        assert_eq!(job.tolerance().linear(), Tolerance::DEFAULT_LINEAR_MM);
        assert_eq!(job.clearance(), 5.0);
        assert_eq!(job.retract(), 2.0);

        let diameter = job.tool(1).expect("tool 1");
        assert_eq!(diameter.path_tool(), PathTool::diameter(6.0));
        assert_eq!(diameter.ir().diameter(), Some(6.0));
        assert_eq!(diameter.ir().kerf(), None);
        assert_eq!(diameter.speed(), None);
        let kerf = job.tool(2).expect("tool 2");
        assert_eq!(kerf.path_tool(), PathTool::Kerf { width: 1.2 });
        assert_eq!(kerf.ir().kerf(), Some(1.2));

        let ops = job.operations();
        assert_eq!(ops.len(), 3);
        assert_eq!(ops[0].kind(), OperationKind::Profile { side: JobProfileSide::Outside });
        assert_eq!(ops[0].layers(), &["OUTLINE".to_string()]);
        assert_eq!(ops[0].depth(), 3.0);
        assert_eq!(ops[0].step_down(), 1.5);
        assert_eq!(ops[0].feeds().cut(), 1000.0);
        assert_eq!(ops[0].feeds().plunge(), Some(300.0));
        assert_eq!(ops[0].params().pierce_delay_s(), 0.25);
        assert_eq!(ops[0].params().post_delay_s(), 0.0);
        assert!(ops[0].params().pierce_process_on_during_delay());
        assert!(!ops[0].params().post_process_on_during_delay());
        assert_eq!(ops[0].params().pierce_height_z(), None);
        assert_eq!(ops[0].speed(), None);
        assert_eq!(ops[0].resolved_speed(diameter), None);
        assert_eq!(ops[0].entry(), DepthEntry::Plunge);
        assert_eq!(ops[1].kind(), OperationKind::Drill);
        assert_eq!(ops[1].entry(), DepthEntry::Plunge);
        assert_eq!(ops[1].feeds().plunge(), None);
        assert_eq!(ops[1].params().pierce_delay_s(), 0.0);
        assert!(ops[1].params().pierce_process_on_during_delay());
        assert!(!ops[1].params().post_process_on_during_delay());
        assert_eq!(ops[2].kind(), OperationKind::Engrave);
        assert_eq!(ops[2].layers().len(), 2);
        assert_eq!(ops[2].tool_id(), 2);
        assert_eq!(ops[2].entry(), DepthEntry::Plunge);

        let empty = load(&write_job("empty", &envelope("plate.dxf", "[]", "[]"))).expect("empty");
        assert!(empty.tools().is_empty());
        assert!(empty.operations().is_empty());
    }

    #[test]
    fn parses_tool_and_operation_speed() {
        let text = r#"{
          "format": "campanion-job/1",
          "source": { "path": "plate.dxf", "hash": "cbf29ce484222325" },
          "units": "mm",
          "tools": [
            { "id": 1, "diameter": 6.0, "speed": 12000 },
            { "id": 2, "diameter": 3.0, "speed": 8000 }
          ],
          "operations": [
            {
              "name": "slot",
              "type": "pocket",
              "layers": ["SLOT"],
              "tool_id": 2,
              "depth": 3.0,
              "step_down": 1.5,
              "feeds": { "cut": 1500.0 }
            },
            {
              "name": "outline",
              "type": "profile",
              "layers": ["OUTLINE"],
              "side": "outside",
              "tool_id": 1,
              "depth": 6.0,
              "step_down": 3.0,
              "speed": 9000,
              "feeds": { "cut": 1500.0 }
            }
          ]
        }"#;
        let job = load(&write_job("speed", text)).expect("load");
        let tool1 = job.tool(1).expect("tool 1");
        let tool2 = job.tool(2).expect("tool 2");
        assert_eq!(tool1.speed(), Some(12000.0));
        assert_eq!(tool2.speed(), Some(8000.0));
        let ops = job.operations();
        assert_eq!(ops[0].speed(), None);
        assert_eq!(ops[0].resolved_speed(tool2), Some(8000.0));
        assert_eq!(ops[1].speed(), Some(9000.0));
        assert_eq!(ops[1].resolved_speed(tool1), Some(9000.0));
        let params = ops[1].params_with_speed(tool1).expect("params");
        assert_eq!(params.speed_value(), Some(9000.0));

        let ceiling = envelope("plate.dxf", r#"[{"id":1,"diameter":6,"speed":100000}]"#, "[]");
        load(&write_job("speed-max", &ceiling)).expect("100000 rpm");

        for (label, tools) in [
            ("zero", r#"[{"id":1,"diameter":6,"speed":0}]"#),
            ("negative", r#"[{"id":1,"diameter":6,"speed":-1}]"#),
            ("too-fast", r#"[{"id":1,"diameter":6,"speed":100001}]"#),
        ] {
            let err = load(&write_job(label, &envelope("plate.dxf", tools, "[]"))).expect_err(label);
            assert!(err.to_string().contains("speed must be positive and at most 100000"), "{label}: {err}");
        }

        let op_job = envelope(
            "plate.dxf",
            r#"[{"id":1,"diameter":6}]"#,
            r#"[{"name":"a","type":"engrave","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"speed":0,"feeds":{"cut":1}}]"#,
        );
        let err = load(&write_job("op-zero", &op_job)).expect_err("op zero");
        assert!(err.to_string().contains("speed must be positive and at most 100000"), "{err}");
    }

    #[test]
    fn parses_cutter_sense_on_diameter_tools() {
        let upcut =
            load(&write_job("sense-upcut", &envelope("plate.dxf", r#"[{"id":1,"diameter":6,"cutter_sense":"upcut"}]"#, "[]"))).expect("upcut");
        let tool = upcut.tool(1).expect("tool");
        assert_eq!(tool.cutter_sense(), Some(CutterSense::Upcut));
        assert_eq!(tool.upcut_length(), None);
        assert_eq!(tool.ir().cutter_sense(), Some(IrCutterSense::Upcut));
        assert_eq!(tool.ir().upcut_length(), None);
        near(tool.path_tool().compensation_distance().expect("radius"), 3.0);

        let downcut =
            load(&write_job("sense-downcut", &envelope("plate.dxf", r#"[{"id":1,"diameter":6,"cutter_sense":"downcut"}]"#, "[]"))).expect("downcut");
        assert_eq!(downcut.tool(1).expect("tool").cutter_sense(), Some(CutterSense::Downcut));

        let compression = load(&write_job(
            "sense-compression",
            &envelope("plate.dxf", r#"[{"id":1,"diameter":6,"cutter_sense":"compression","upcut_length":12}]"#, "[]"),
        ))
        .expect("compression");
        let tool = compression.tool(1).expect("tool");
        assert_eq!(tool.cutter_sense(), Some(CutterSense::Compression));
        near(tool.upcut_length().expect("length"), 12.0);
        assert_eq!(tool.ir().cutter_sense(), Some(IrCutterSense::Compression));
        near(tool.ir().upcut_length().expect("ir length"), 12.0);
        near(tool.path_tool().compensation_distance().expect("radius"), 3.0);

        let omitted = load(&write_job("sense-omitted", &envelope("plate.dxf", r#"[{"id":1,"diameter":6}]"#, "[]"))).expect("omitted");
        let tool = omitted.tool(1).expect("tool");
        assert_eq!(tool.cutter_sense(), None);
        assert_eq!(tool.upcut_length(), None);
        let json = serde_json::to_string(tool.ir()).expect("json");
        assert!(!json.contains("cutter_sense"), "{json}");
        assert!(!json.contains("upcut_length"), "{json}");

        let with_assembly = load(&write_job(
            "sense-assembly",
            &envelope(
                "plate.dxf",
                r#"[{"id":1,"diameter":6,"cutter_sense":"compression","upcut_length":8,"assembly":{"stickout":20,"flute_length":10,"holder":[{"diameter":12,"length":8}]}}]"#,
                "[]",
            ),
        ))
        .expect("assembly");
        near(with_assembly.tool(1).expect("tool").upcut_length().expect("length"), 8.0);

        let inch = load(&write_job(
            "sense-inch",
            r#"{"format":"campanion-job/1","source":{"path":"plate.dxf","hash":"cbf29ce484222325"},"units":"inch","tools":[{"id":1,"diameter":0.25,"cutter_sense":"compression","upcut_length":0.5}],"operations":[]}"#,
        ))
        .expect("inch");
        near(inch.tool(1).expect("tool").upcut_length().expect("length"), 0.5 * 25.4);
    }

    #[test]
    fn cutter_sense_matches_bare_diameter_compensation() {
        let bare = load(&write_job("sense-comp-bare", &envelope("plate.dxf", r#"[{"id":1,"diameter":6}]"#, "[]"))).expect("bare");
        let sensed = load(&write_job(
            "sense-comp-set",
            &envelope("plate.dxf", r#"[{"id":1,"diameter":6,"cutter_sense":"compression","upcut_length":12}]"#, "[]"),
        ))
        .expect("sensed");
        let left = bare.tool(1).expect("bare").path_tool().compensation_distance().expect("bare radius");
        let right = sensed.tool(1).expect("sensed").path_tool().compensation_distance().expect("sensed radius");
        near(left, right);
        near(left, 3.0);
    }

    #[test]
    fn rejects_illegal_cutter_sense() {
        let too_long_flute = concat!(
            r#"[{"id":1,"diameter":6,"cutter_sense":"compression","upcut_length":12,"#,
            r#""assembly":{"stickout":20,"flute_length":10,"holder":[{"diameter":12,"length":8}]}}]"#
        );
        let cases = [
            (r#"[{"id":1,"diameter":6,"cutter_sense":"climb"}]"#, "unknown cutter_sense `climb`"),
            (r#"[{"id":1,"diameter":6,"cutter_sense":"upcut","upcut_length":1}]"#, "upcut_length is only valid with compression"),
            (r#"[{"id":1,"diameter":6,"cutter_sense":"downcut","upcut_length":1}]"#, "upcut_length is only valid with compression"),
            (r#"[{"id":1,"diameter":6,"cutter_sense":"compression"}]"#, "compression needs upcut_length"),
            (r#"[{"id":1,"diameter":6,"upcut_length":1}]"#, "upcut_length is only valid with compression"),
            (r#"[{"id":1,"kerf":1.2,"cutter_sense":"upcut"}]"#, "cutter_sense is only valid on a diameter tool"),
            (r#"[{"id":1,"kerf":1.2,"upcut_length":1}]"#, "cutter_sense is only valid on a diameter tool"),
            (r#"[{"id":1,"diameter":6,"cutter_sense":"compression","upcut_length":0}]"#, "upcut_length must be greater than 0"),
            (r#"[{"id":1,"diameter":6,"cutter_sense":"compression","upcut_length":-1}]"#, "upcut_length must be greater than 0"),
            (r#"[{"id":1,"diameter":6,"cutter_sense":"compression","upcut_length":601}]"#, "upcut_length must be at most diameter * 100"),
            (too_long_flute, "upcut_length must be at most flute_length"),
            (
                r#"[{"id":1,"diameter":6,"cutter_sense":"compression","upcut_length":21,"assembly":{"stickout":20,"holder":[{"diameter":12,"length":8}]}}]"#,
                "upcut_length must be at most stickout",
            ),
            (r#"[{"id":1,"diameter":6,"cutter_sense":"upcut","foo":1}]"#, "unknown tool field `foo`"),
        ];
        for (index, (tools, needle)) in cases.iter().enumerate() {
            let err = load(&write_job(&format!("sense-bad-{index}"), &envelope("plate.dxf", tools, "[]"))).expect_err(needle);
            assert!(invalid_detail(&err).contains(needle), "{needle}: {err}");
        }
    }

    #[test]
    fn tool_accepts_an_optional_name() {
        let job = load(&write_job("tool-name-ok", &envelope("plate.dxf", r#"[{"id":1,"name":"ortur_LU2-10A_455nm","kerf":0.1}]"#, "[]")))
            .expect("named kerf");
        assert_eq!(job.tool(1).expect("tool").ir().name(), Some("ortur_LU2-10A_455nm"));

        let mill =
            load(&write_job("tool-name-mill", &envelope("plate.dxf", r#"[{"id":1,"name":"endmill-6","diameter":6}]"#, "[]"))).expect("named mill");
        assert_eq!(mill.tool(1).expect("tool").ir().name(), Some("endmill-6"));

        let omitted = load(&write_job("tool-name-omit", &envelope("plate.dxf", r#"[{"id":1,"kerf":0.1}]"#, "[]"))).expect("omit");
        assert_eq!(omitted.tool(1).expect("tool").ir().name(), None);
    }

    #[test]
    fn tool_rejects_an_empty_name() {
        let err = load(&write_job("tool-name-empty", &envelope("plate.dxf", r#"[{"id":1,"name":"","kerf":0.1}]"#, "[]"))).expect_err("empty");
        assert!(invalid_detail(&err).contains("tool name is empty"), "{err}");
    }

    fn kerf_profile_text(tool_extra: &str, extra: &str) -> String {
        envelope(
            "plate.dxf",
            &format!(r#"[{{"id":1,{tool_extra}}}]"#),
            &format!(
                r#"[{{"name":"cut","type":"profile","layers":["L"],"side":"outside","tool_id":1,"depth":1,"step_down":1,"feeds":{{"cut":300}}{extra}}}]"#
            ),
        )
    }

    #[test]
    fn profile_accepts_abrasive_and_pierce_type_on_a_kerf() {
        let job = load(&write_job("wj-ok", &kerf_profile_text(r#""kerf":1.0"#, r#", "abrasive": true, "pierce_type": "stationary""#))).expect("ok");
        assert!(job.operations()[0].abrasive());
        assert_eq!(pierce_type_of(job.operations()[0].params()).as_deref(), Some("stationary"));

        let omitted = load(&write_job("wj-omit", &kerf_profile_text(r#""kerf":1.0"#, ""))).expect("omit");
        assert!(!omitted.operations()[0].abrasive());
        assert_eq!(pierce_type_of(omitted.operations()[0].params()), None);
    }

    #[test]
    fn profile_rejects_abrasive_and_unknown_pierce_type() {
        let err = load(&write_job("wj-mill", &kerf_profile_text(r#""diameter":6"#, r#", "abrasive": true"#))).expect_err("mill");
        assert!(invalid_detail(&err).contains("abrasive is only valid on a kerf tool"), "{err}");

        let err = load(&write_job("wj-type", &kerf_profile_text(r#""kerf":1.0"#, r#", "pierce_type": "unknown""#))).expect_err("type");
        assert!(invalid_detail(&err).contains("pierce_type must be stationary, wiggle, or low_pressure"), "{err}");
    }

    #[test]
    fn profile_accepts_preheat_and_min_preheat_on_a_kerf() {
        let job =
            load(&write_job("of-ok", &kerf_profile_text(r#""kerf":1.0"#, r#", "preheat": true, "min_preheat": 5, "timing": { "pierce_delay": 8 }"#)))
                .expect("ok");
        assert!(job.operations()[0].preheat());
        assert_eq!(job.operations()[0].min_preheat(), Some(5.0));
        assert_eq!(job.operations()[0].params().pierce_delay_s(), 8.0);

        let omitted = load(&write_job("of-omit", &kerf_profile_text(r#""kerf":1.0"#, ""))).expect("omit");
        assert!(!omitted.operations()[0].preheat());
        assert_eq!(omitted.operations()[0].min_preheat(), None);
    }

    #[test]
    fn profile_rejects_invalid_preheat() {
        let err = load(&write_job("of-mill", &kerf_profile_text(r#""diameter":6"#, r#", "preheat": true, "min_preheat": 5"#))).expect_err("mill");
        assert!(invalid_detail(&err).contains("preheat is only valid on a kerf tool"), "{err}");

        let err = load(&write_job("of-nomin", &kerf_profile_text(r#""kerf":1.0"#, r#", "preheat": true"#))).expect_err("nomin");
        assert!(invalid_detail(&err).contains("min_preheat is required when preheat is true"), "{err}");

        let err = load(&write_job("of-onlymin", &kerf_profile_text(r#""kerf":1.0"#, r#", "min_preheat": 5"#))).expect_err("onlymin");
        assert!(invalid_detail(&err).contains("min_preheat is only valid with preheat"), "{err}");

        let err = load(&write_job("of-mix", &kerf_profile_text(r#""kerf":1.0"#, r#", "abrasive": true, "preheat": true, "min_preheat": 5"#)))
            .expect_err("mix");
        assert!(invalid_detail(&err).contains("preheat cannot be combined with abrasive"), "{err}");
    }

    fn wire_profile_text(extra: &str) -> String {
        kerf_profile_text(r#""wire":0.25"#, &format!(r#", "spark_gap": 0.1, "start_hole": {{"x": -5, "y": 5}}{extra}"#))
    }

    #[test]
    fn profile_accepts_a_wire_tool_with_named_gaps_and_a_start_hole() {
        let job = load(&write_job(
            "wire-ok",
            &wire_profile_text(r#", "skims": [{"spark_gap": 0.05, "feeds": {"cut": 200}, "power": 0.4}], "flush": true"#),
        ))
        .expect("ok");
        let tool = job.tool(1).expect("tool");
        assert!(tool.is_wire());
        near(tool.wire_diameter().expect("wire"), 0.25);
        near(tool.path_tool().compensation_distance().expect("half kerf"), 0.125);
        let op = &job.operations()[0];
        near(op.spark_gap().expect("gap"), 0.1);
        assert_eq!(op.start_hole(), Some((-5.0, 5.0)));
        assert!(op.flush());
        assert_eq!(op.skims().len(), 1);
        near(op.skims()[0].spark_gap(), 0.05);
        near(op.skims()[0].cut_feed().expect("feed"), 200.0);
        near(op.skims()[0].power().expect("power"), 0.4);

        let inch = load(&write_job(
            "wire-inch",
            r#"{"format":"campanion-job/1","source":{"path":"plate.dxf","hash":"cbf29ce484222325"},"units":"inch","tools":[{"id":1,"wire":0.01}],"operations":[{"name":"cut","type":"profile","layers":["L"],"side":"outside","tool_id":1,"depth":0.25,"step_down":0.25,"feeds":{"cut":10},"spark_gap":0.002,"start_hole":{"x":-0.2,"y":0.1}}]}"#,
        ))
        .expect("inch");
        let scale = 25.4;
        near(inch.tool(1).expect("tool").wire_diameter().expect("wire"), 0.01 * scale);
        near(inch.operations()[0].spark_gap().expect("gap"), 0.002 * scale);
        let hole = inch.operations()[0].start_hole().expect("hole");
        near(hole.0, -0.2 * scale);
        near(hole.1, 0.1 * scale);
    }

    #[test]
    fn profile_rejects_invalid_wire_fields() {
        let cases = [
            (r#""wire":0.25, "kerf":0.3"#, "", "tool has both a wire and a diameter or kerf"),
            (r#""wire":0.25, "diameter":6"#, "", "tool has both a wire and a diameter or kerf"),
            (r#""wire":0.25"#, r#""#, "spark_gap is required on a wire profile"),
            (r#""wire":0.25"#, r#", "spark_gap": 0.1"#, "start_hole is required on a wire profile"),
            (
                r#""kerf":1.0"#,
                r#", "spark_gap": 0.1, "start_hole": {"x": -5, "y": 5}"#,
                "spark_gap, start_hole, skims and flush are only valid on a wire tool",
            ),
            (r#""wire":0.25"#, r#", "spark_gap": 0.1, "start_hole": {"x": -5, "y": 5}, "skims": [{"power": 0.4}]"#, "skims[0] must name spark_gap"),
            (
                r#""wire":0.25"#,
                r#", "spark_gap": 0.1, "start_hole": {"x": -5, "y": 5}, "skims": [{"spark_gap": 0.1}]"#,
                "skim spark_gap must be smaller than the previous pass",
            ),
            (
                r#""wire":0.25"#,
                r#", "spark_gap": 0.1, "start_hole": {"x": -5, "y": 5}, "skims": [{"spark_gap": 0.2}]"#,
                "skim spark_gap must be smaller than the previous pass",
            ),
            (
                r#""wire":0.25"#,
                r#", "spark_gap": 0.1, "start_hole": {"x": -5, "y": 5}, "tabs": {"count": 2, "width": 1}"#,
                "a wire profile may have at most one tab",
            ),
            (
                r#""wire":0.25"#,
                r#", "spark_gap": 0.1, "start_hole": {"x": -5, "y": 5}, "lead_in": {"type": "none"}"#,
                "a wire profile uses start_hole as the lead, not lead_in or lead_out",
            ),
            (
                r#""wire":0.25"#,
                r#", "spark_gap": 0.1, "start_hole": {"x": -5, "y": 5}, "preheat": true, "min_preheat": 5"#,
                "a wire profile cannot be combined with abrasive or preheat",
            ),
        ];
        for (index, (tool, extra, needle)) in cases.iter().enumerate() {
            let err = load(&write_job(&format!("wire-bad-{index}"), &kerf_profile_text(tool, extra))).expect_err(needle);
            assert!(invalid_detail(&err).contains(needle), "{needle}: {err}");
        }
        let err = load(&write_job(
            "wire-zpass",
            &envelope(
                "plate.dxf",
                r#"[{"id":1,"wire":0.25}]"#,
                r#"[{"name":"cut","type":"profile","layers":["L"],"side":"outside","tool_id":1,"depth":2,"step_down":1,"feeds":{"cut":300},"spark_gap":0.1,"start_hole":{"x":-5,"y":5}}]"#,
            ),
        ))
        .expect_err("z");
        assert!(invalid_detail(&err).contains("a wire profile cannot have multiple Z passes"), "{err}");
    }

    #[test]
    fn example_router_cutter_sense_job_loads() {
        let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/router_cutter_sense.job.json");
        let job = load(&path).expect("example");
        let tool = job.tool(1).expect("tool");
        assert_eq!(tool.cutter_sense(), Some(CutterSense::Compression));
        near(tool.upcut_length().expect("length"), 12.0);
        near(tool.path_tool().compensation_distance().expect("radius"), 3.0);
    }

    fn cutter_sense_config() -> ProptestConfig {
        ProptestConfig { cases: 24, max_shrink_iters: 20, rng_seed: proptest::test_runner::RngSeed::Fixed(0xC077_E5E1), ..ProptestConfig::default() }
    }

    fn ir_round_trip_tool(tool: &IrTool) -> IrTool {
        let program = Program::try_new(None, vec![tool.clone()], None, Vec::new(), Vec::new(), Vec::new(), None).expect("program");
        let doc = Document::new(program).expect("doc");
        let json = doc.to_json().expect("json");
        let loaded = Document::from_json(&json).expect("load");
        loaded.program().tools()[0].clone()
    }

    proptest! {
        #![proptest_config(cutter_sense_config())]
        #[test]
        fn diameter_tools_with_sense_round_trip_job_to_ir_json(
            diameter in 0.5f64..40.0,
            kind in 0u8..4,
            upcut_frac in 0.05f64..1.0,
            with_assembly in proptest::bool::ANY,
            stickout in 15.0f64..80.0,
            flute_frac in 0.2f64..1.0,
        ) {
            prop_assume!(diameter.is_finite() && stickout.is_finite());
            let (sense, length, assembly) = match kind {
                0 => (None, None, None),
                1 => (Some("upcut"), None, None),
                2 => (Some("downcut"), None, None),
                _ => {
                    let flute = if with_assembly { Some(stickout * flute_frac) } else { None };
                    let cap = flute.unwrap_or(diameter * 100.0);
                    let length = (cap * upcut_frac).max(1e-6);
                    let assembly = if with_assembly {
                        Some(format!(
                            r#","assembly":{{"stickout":{stickout},"flute_length":{},"holder":[{{"diameter":12,"length":8}}]}}"#,
                            flute.expect("flute")
                        ))
                    } else {
                        None
                    };
                    (Some("compression"), Some(length), assembly)
                }
            };
            let mut tool = format!(r#"{{"id":1,"diameter":{diameter}"#);
            if let Some(sense) = sense {
                tool.push_str(&format!(r#","cutter_sense":"{sense}""#));
            }
            if let Some(length) = length {
                tool.push_str(&format!(r#","upcut_length":{length}"#));
            }
            if let Some(assembly) = assembly {
                tool.push_str(&assembly);
            }
            tool.push('}');
            let job = load(&write_job("sense-prop", &envelope("plate.dxf", &format!("[{tool}]"), "[]"))).expect("load");
            let parsed = job.tool(1).expect("tool");
            let back = ir_round_trip_tool(parsed.ir());
            prop_assert_eq!(back.cutter_sense(), parsed.ir().cutter_sense());
            match (back.upcut_length(), parsed.ir().upcut_length()) {
                (None, None) => {}
                (Some(left), Some(right)) => prop_assert!((left - right).abs() < 1e-9, "{left} {right}"),
                other => prop_assert!(false, "upcut_length {other:?}"),
            }
            let json = serde_json::to_string(parsed.ir()).expect("json");
            if sense.is_none() {
                prop_assert!(!json.contains("cutter_sense"), "{json}");
                prop_assert!(!json.contains("upcut_length"), "{json}");
            } else {
                prop_assert!(json.contains("cutter_sense"), "{json}");
            }
            let expected = parsed.path_tool().compensation_distance().expect("radius");
            let bare = PathTool::diameter(diameter).compensation_distance().expect("bare");
            prop_assert!((expected - bare).abs() < 1e-12);
        }
    }

    #[test]
    fn converts_inches_heights_and_timing_toggles() {
        let text = r#"{
          "format": "campanion-job/1",
          "source": { "path": "plate.dxf", "hash": "cbf29ce484222325" },
          "units": "inch",
          "tolerance": { "linear": 0.001, "angular": 0.01, "chord": 0.002 },
          "tools": [ { "id": 3, "diameter": 0.25 } ],
          "operations": [
            {
              "name": "pocket",
              "type": "pocket",
              "layers": ["POCKET"],
              "tool_id": 3,
              "depth": 0.5,
              "step_down": 0.25,
              "feeds": { "cut": 10.0, "plunge": 2.0 },
              "pierce_height": 0.1,
              "cut_height": -0.05,
              "timing": {
                "pierce_delay": 0.4,
                "post_delay": 0.2,
                "pierce_process_on_during_delay": false,
                "post_process_on_during_delay": true
              }
            }
          ]
        }"#;
        let job = load(&write_job("inch", text)).expect("inch");
        assert_eq!(job.units(), Units::Inch);
        assert_eq!(job.clearance(), 5.0);
        assert_eq!(job.retract(), 2.0);
        near(job.tool(3).expect("tool").path_tool().compensation_distance().expect("radius"), 0.25 * 25.4 / 2.0);
        near(job.tolerance().linear(), 0.001 * 25.4);
        assert_eq!(job.tolerance().angular(), 0.01);
        near(job.tolerance().chord(), 0.002 * 25.4);
        let op = job.operations().first().expect("op");
        assert_eq!(op.kind(), OperationKind::Pocket);
        near(op.depth(), 0.5 * 25.4);
        near(op.step_down(), 0.25 * 25.4);
        near(op.feeds().cut(), 10.0 * 25.4);
        near(op.feeds().plunge().expect("plunge"), 2.0 * 25.4);
        near(op.params().pierce_height_z().expect("pierce"), 0.1 * 25.4);
        near(op.params().cut_height_z().expect("cut"), -0.05 * 25.4);
        assert_eq!(op.params().pierce_delay_s(), 0.4);
        assert_eq!(op.params().post_delay_s(), 0.2);
        assert!(!op.params().pierce_process_on_during_delay());
        assert!(op.params().post_process_on_during_delay());
    }

    fn tolerance_job(units: &str, tolerance: &str) -> String {
        let tolerance = if tolerance.is_empty() { String::new() } else { format!(r#","tolerance":{tolerance}"#) };
        format!(
            r#"{{"format":"campanion-job/1","source":{{"path":"plate.dxf","hash":"{EMPTY_HASH}"}},"units":"{units}"{tolerance},"tools":[],"operations":[]}}"#
        )
    }

    #[test]
    fn chord_defaults_to_job_tolerance_and_keeps_an_explicit_value() {
        let omitted = load(&write_job("tol-absent", &tolerance_job("mm", ""))).expect("no tolerance");
        assert_eq!(omitted.tolerance().linear(), Tolerance::DEFAULT_LINEAR_MM);
        assert_eq!(omitted.tolerance().angular(), Tolerance::DEFAULT_ANGULAR_RAD);
        assert_eq!(omitted.tolerance().chord(), 0.01);
        assert_eq!(omitted.tolerance().chord(), DEFAULT_JOB_CHORD_MM);

        let linear_only = load(&write_job("tol-linear", &tolerance_job("mm", r#"{"linear":0.001}"#))).expect("linear only");
        near(linear_only.tolerance().linear(), 0.001);
        assert_eq!(linear_only.tolerance().angular(), Tolerance::DEFAULT_ANGULAR_RAD);
        assert_eq!(linear_only.tolerance().chord(), 0.01);

        // The omitted chord is already millimetres, so inch jobs do not scale it.
        let inch_linear = load(&write_job("tol-inch-linear", &tolerance_job("inch", r#"{"linear":0.001}"#))).expect("inch linear");
        near(inch_linear.tolerance().linear(), 0.001 * 25.4);
        assert_eq!(inch_linear.tolerance().chord(), DEFAULT_JOB_CHORD_MM);

        let explicit = load(&write_job("tol-chord", &tolerance_job("mm", r#"{"linear":0.001,"chord":0.05}"#))).expect("explicit");
        near(explicit.tolerance().linear(), 0.001);
        assert_eq!(explicit.tolerance().chord(), 0.05);
    }

    #[test]
    fn inch_job_without_tolerance_keeps_millimetre_defaults() {
        // 0.01 mm is about 0.0004 in. Stored tolerances are millimetres, so these defaults
        // must not be multiplied by 25.4 when the job is written in inches.
        let job = load(&write_job("tol-inch-absent", &tolerance_job("inch", ""))).expect("inch defaults");
        assert_eq!(job.units(), Units::Inch);
        assert_eq!(job.tolerance().chord(), 0.01);
        assert_eq!(job.tolerance().chord(), DEFAULT_JOB_CHORD_MM);
        assert_eq!(job.tolerance().linear(), 1e-6);
        assert_eq!(job.tolerance().linear(), Tolerance::DEFAULT_LINEAR_MM);
        assert_eq!(job.tolerance().angular(), Tolerance::DEFAULT_ANGULAR_RAD);
    }

    fn source_job(path: &str, face: &str, units: &str) -> String {
        let face = if face.is_empty() { String::new() } else { format!(r#","face":{face}"#) };
        format!(
            r#"{{"format":"campanion-job/1","source":{{"path":"{path}","hash":"{EMPTY_HASH}"{face}}},"units":"{units}","tools":[],"operations":[]}}"#
        )
    }

    #[test]
    fn step_face_parses_unscaled_and_is_rejected_elsewhere() {
        let step = load(&write_job("step-face", &source_job("part.step", "[12.5, -3.0, 1.0]", "mm"))).expect("step");
        assert!(step.source().is_step());
        assert_eq!(step.source().path(), "part.step");
        assert_eq!(step.source().face(), Some([12.5, -3.0, 1.0]));

        let missing = load(&write_job("step-missing-face", &source_job("part.step", "", "mm")));
        let err = missing.expect_err("step without face");
        assert!(err.to_string().contains("a STEP source needs `face`: a point [x, y, z] in mm on the planar face to cut"), "{err}");
        assert!(matches!(err, JobFileError::Invalid { .. }), "{err:?}");

        let dxf = load(&write_job("dxf-face", &source_job("plate.dxf", "[0.0, 0.0, 0.0]", "mm")));
        let err = dxf.expect_err("dxf with face");
        assert!(err.to_string().contains("`face` only applies to STEP sources"), "{err}");
        assert!(matches!(err, JobFileError::Invalid { .. }), "{err:?}");

        let plain = load(&write_job("dxf-plain", &source_job("plate.dxf", "", "mm"))).expect("dxf");
        assert!(!plain.source().is_step());
        assert_eq!(plain.source().face(), None);

        // `.STP` is STEP. Face stays in model millimetres even when the job units are inches.
        let stp = load(&write_job("stp-face", &source_job("parts/Cover.STP", "[4.0, 5.0, 6.0]", "inch"))).expect("stp");
        assert!(stp.source().is_step());
        assert_eq!(stp.units(), Units::Inch);
        assert_eq!(stp.source().face(), Some([4.0, 5.0, 6.0]));

        let edge = load(&write_job("step-edge-face", &source_job("part.step", "[-1000000.0, 1000000.0, 0.0]", "mm"))).expect("edge");
        assert_eq!(edge.source().face(), Some([-1.0e6, 1.0e6, 0.0]));

        let short = load(&write_job("step-short-face", &source_job("part.step", "[1.0, 2.0]", "mm")));
        let err = short.expect_err("short face");
        assert!(err.to_string().contains("face must be exactly 3 numbers"), "{err}");

        let huge = load(&write_job("step-huge-face", &source_job("part.step", "[0.0, 0.0, 1000001.0]", "mm")));
        let err = huge.expect_err("huge face");
        assert!(err.to_string().contains("face is outside"), "{err}");
    }

    fn height_job(units_and_heights: &str) -> String {
        format!(
            r#"{{"format":"campanion-job/1","source":{{"path":"plate.dxf","hash":"{EMPTY_HASH}"}},{units_and_heights},"tools":[{{"id":1,"diameter":6}}],"operations":[{{"name":"a","type":"engrave","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"feeds":{{"cut":1}}}}]}}"#
        )
    }

    #[test]
    fn heights_default_explicit_and_reject_retract_above_clearance() {
        let defaults = load(&write_job("heights-default", &height_job(r#""units":"mm""#))).expect("defaults");
        assert_eq!(defaults.clearance(), 5.0);
        assert_eq!(defaults.retract(), 2.0);
        let updated = with_updated_hash(&defaults, b"a");
        assert_eq!(updated.clearance(), 5.0);
        assert_eq!(updated.retract(), 2.0);

        let empty = load(&write_job("heights-empty", &height_job(r#""units":"mm","heights":{}"#))).expect("empty heights");
        assert_eq!(empty.clearance(), 5.0);
        assert_eq!(empty.retract(), 2.0);

        let explicit = load(&write_job("heights-mm", &height_job(r#""units":"mm","heights":{"clearance":8.0,"retract":3.5}"#))).expect("explicit");
        near(explicit.clearance(), 8.0);
        near(explicit.retract(), 3.5);
        let kept = with_updated_hash(&explicit, b"x");
        near(kept.clearance(), 8.0);
        near(kept.retract(), 3.5);

        let equal = load(&write_job("heights-eq", &height_job(r#""units":"mm","heights":{"clearance":4,"retract":4}"#))).expect("equal");
        assert_eq!(equal.clearance(), 4.0);
        assert_eq!(equal.retract(), 4.0);

        let inches =
            load(&write_job("heights-inch", &height_job(r#""units":"inch","heights":{"clearance":0.5,"retract":0.1}"#))).expect("inch heights");
        near(inches.clearance(), 0.5 * 25.4);
        near(inches.retract(), 0.1 * 25.4);

        let clearance_only =
            load(&write_job("heights-clearance", &height_job(r#""units":"inch","heights":{"clearance":1}"#))).expect("clearance only");
        near(clearance_only.clearance(), 25.4);
        assert_eq!(clearance_only.retract(), 2.0);

        let above = load(&write_job("heights-above", &height_job(r#""units":"mm","heights":{"clearance":2.0,"retract":5.0}"#)));
        let err = above.expect_err("retract above clearance");
        assert!(err.to_string().contains("retract is above clearance"), "{err}");
        assert!(matches!(err, JobFileError::Invalid { .. }), "{err:?}");

        // 0.3 inch is 7.62 mm, which is above the unscaled 5 mm default clearance.
        let scaled_above = load(&write_job("heights-scaled-above", &height_job(r#""units":"inch","heights":{"retract":0.3}"#)));
        let err = scaled_above.expect_err("scaled retract above default clearance");
        assert!(err.to_string().contains("retract is above clearance"), "{err}");
    }

    fn entry_job(units: &str, entry: &str) -> String {
        let entry = if entry.is_empty() { String::new() } else { format!(",{entry}") };
        format!(
            r#"{{"format":"campanion-job/1","source":{{"path":"plate.dxf","hash":"{EMPTY_HASH}"}},"units":"{units}","tools":[{{"id":1,"diameter":6}}],"operations":[{{"name":"a","type":"pocket","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"feeds":{{"cut":1}}{entry}}}]}}"#
        )
    }

    #[test]
    fn entry_defaults_to_plunge_and_maps_ramp_and_helix() {
        let omitted = load(&write_job("entry-default", &entry_job("mm", ""))).expect("default");
        assert_eq!(omitted.operations()[0].entry(), DepthEntry::Plunge);
        assert_eq!(with_updated_hash(&omitted, b"a").operations()[0].entry(), DepthEntry::Plunge);

        let plunge = load(&write_job("entry-plunge", &entry_job("mm", r#""entry":{"type":"plunge"}"#))).expect("plunge");
        assert_eq!(plunge.operations()[0].entry(), DepthEntry::Plunge);

        let ramp = load(&write_job("entry-ramp", &entry_job("mm", r#""entry":{"type":"ramp","angle_deg":12.5}"#))).expect("ramp");
        match ramp.operations()[0].entry() {
            DepthEntry::Ramp { max_angle } => near(max_angle, 12.5_f64.to_radians()),
            other => panic!("ramp: {other:?}"),
        }

        // A right angle is allowed. Inches must not scale the angle.
        let vertical = load(&write_job("entry-ramp-90", &entry_job("inch", r#""entry":{"type":"ramp","angle_deg":90}"#))).expect("90");
        match vertical.operations()[0].entry() {
            DepthEntry::Ramp { max_angle } => near(max_angle, 90.0_f64.to_radians()),
            other => panic!("vertical ramp: {other:?}"),
        }

        let helix = load(&write_job("entry-helix", &entry_job("mm", r#""entry":{"type":"helix","radius":10,"angle_deg":30}"#))).expect("helix");
        match helix.operations()[0].entry() {
            DepthEntry::Helix { radius, pitch } => {
                near(radius, 10.0);
                // One turn drops 2π r tan(angle). 10 mm at 30° is about 36.276 mm.
                near(pitch, 10.0 * std::f64::consts::TAU * 30.0_f64.to_radians().tan());
                near(pitch, 36.275987284684355);
            }
            other => panic!("helix: {other:?}"),
        }

        let inch =
            load(&write_job("entry-helix-inch", &entry_job("inch", r#""entry":{"type":"helix","radius":0.5,"angle_deg":10}"#))).expect("inch helix");
        match inch.operations()[0].entry() {
            DepthEntry::Helix { radius, pitch } => {
                let radius_mm = 0.5 * 25.4;
                near(radius, radius_mm);
                near(pitch, radius_mm * std::f64::consts::TAU * 10.0_f64.to_radians().tan());
            }
            other => panic!("inch helix: {other:?}"),
        }
    }

    #[test]
    fn absolute_source_path_is_used_as_written() {
        let text = envelope(
            "/tmp/campanion-abs/plate.dxf",
            r#"[{"id":1,"diameter":6}]"#,
            r#"[{"name":"a","type":"profile","layers":["L"],"side":"outside","tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":1}}]"#,
        );
        let job = parse(&text, Path::new("/work/jobs/job.json")).expect("absolute source");
        assert_eq!(job.source().path(), "/tmp/campanion-abs/plate.dxf");
        assert_eq!(source_path(&job), PathBuf::from("/tmp/campanion-abs/plate.dxf"));
    }

    #[test]
    fn rejects_bad_format_tools_and_operations() {
        let missing = load(Path::new("campanion-jobfile-missing.json"));
        assert!(matches!(missing, Err(JobFileError::Io { .. })), "{missing:?}");

        let path = write_job("syntax", "{");
        assert!(matches!(load(&path), Err(JobFileError::Json { .. })));

        let path = write_job("empty-object", "{}");
        let err = load(&path).expect_err("format");
        assert!(err.to_string().contains("missing format tag"), "{err}");

        let path = write_job("tag", r#"{"format":"nope"}"#);
        assert!(matches!(load(&path), Err(JobFileError::UnknownFormat { .. })));

        let path = write_job("major", r#"{"format":"campanion-job/3"}"#);
        assert!(matches!(load(&path), Err(JobFileError::UnsupportedVersion { found: 3, supported: 2 })));

        let path = write_job("minor", r#"{"format":"campanion-job/1.1"}"#);
        assert!(matches!(load(&path), Err(JobFileError::UnknownFormat { .. })));

        let path = write_job("profile-job", include_str!("sample.job.json"));
        let err = load(&path).expect_err("old job");
        assert!(err.to_string().contains("missing format tag"), "{err}");

        let cases = [
            (envelope("..", "[]", "[]"), "name a file"),
            (envelope("plate.dxf", "[]", "[]").replace(EMPTY_HASH, "abc"), "16 hex"),
            (envelope("plate.dxf", r#"[{"id":1,"diameter":6,"kerf":1}]"#, "[]"), "both diameter and kerf"),
            (envelope("plate.dxf", r#"[{"id":1}]"#, "[]"), "diameter or a kerf"),
            (envelope("plate.dxf", r#"[{"id":1,"diameter":6},{"id":1,"kerf":1}]"#, "[]"), "repeated"),
            (
                envelope(
                    "plate.dxf",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"profile","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":1}}]"#,
                ),
                "needs a side",
            ),
            (
                envelope(
                    "plate.dxf",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"pocket","layers":["L"],"side":"inside","tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":1}}]"#,
                ),
                "only valid on a profile",
            ),
            (
                envelope(
                    "plate.dxf",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"slot","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":1}}]"#,
                ),
                "unknown operation type",
            ),
            (
                envelope(
                    "plate.dxf",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"drill","layers":["L"],"tool_id":9,"depth":1,"step_down":1,"feeds":{"cut":1}}]"#,
                ),
                "unknown tool",
            ),
            (
                envelope(
                    "plate.dxf",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"engrave","layers":[],"tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":1}}]"#,
                ),
                "at least one layer",
            ),
            (
                envelope(
                    "plate.dxf",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"engrave","layers":["L"],"tool_id":1,"depth":1,"step_down":0,"feeds":{"cut":1}}]"#,
                ),
                "step_down",
            ),
            (
                envelope(
                    "plate.dxf",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"engrave","layers":["L"],"tool_id":1,"depth":10,"step_down":0.001,"feeds":{"cut":1}}]"#,
                ),
                "too many depth passes",
            ),
            (
                envelope(
                    "plate.dxf",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"engrave","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":1},"entry":{"type":"ramp","angle_deg":0}}]"#,
                ),
                "angle_deg must be greater than 0 and at most 90",
            ),
            (
                envelope(
                    "plate.dxf",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"engrave","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":1},"entry":{"type":"ramp","angle_deg":-5}}]"#,
                ),
                "angle_deg must be greater than 0 and at most 90",
            ),
            (
                envelope(
                    "plate.dxf",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"engrave","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":1},"entry":{"type":"helix","radius":2,"angle_deg":90.1}}]"#,
                ),
                "angle_deg must be greater than 0 and at most 90",
            ),
            (
                envelope(
                    "plate.dxf",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"engrave","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":1},"entry":{"type":"helix","radius":0,"angle_deg":10}}]"#,
                ),
                "helix radius must be positive",
            ),
            (
                envelope(
                    "plate.dxf",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"engrave","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":1},"entry":{"type":"helix","radius":-1,"angle_deg":10}}]"#,
                ),
                "helix radius must be positive",
            ),
            (
                envelope(
                    "plate.dxf",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"engrave","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":1},"entry":{"type":"helix","radius":1000001,"angle_deg":10}}]"#,
                ),
                "helix radius is larger than",
            ),
            (
                envelope(
                    "plate.dxf",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"engrave","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":1},"entry":{"type":"helix","radius":1000000,"angle_deg":45}}]"#,
                ),
                "helix pitch is larger than",
            ),
            (
                envelope(
                    "plate.dxf",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"engrave","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":1},"entry":{"type":"spiral","angle_deg":10}}]"#,
                ),
                "unknown entry type",
            ),
            (
                envelope(
                    "plate.dxf",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"engrave","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":1},"entry":{"type":"ramp"}}]"#,
                ),
                "missing `angle_deg`",
            ),
            (
                envelope(
                    "plate.dxf",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"engrave","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":1},"entry":{"type":"helix","angle_deg":10}}]"#,
                ),
                "missing `radius`",
            ),
            (
                envelope(
                    "plate.dxf",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"engrave","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":1},"entry":{"type":"plunge","angle_deg":90}}]"#,
                ),
                "unknown entry field",
            ),
            (
                envelope(
                    "plate.dxf",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"engrave","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":1},"entry":[]}]"#,
                ),
                "entry must be an object",
            ),
        ];
        for (index, (text, needle)) in cases.iter().enumerate() {
            let path = write_job(&format!("bad-{index}"), text);
            let err = load(&path).expect_err(needle);
            assert!(err.to_string().contains(needle), "{needle}: {err}");
            assert!(matches!(err, JobFileError::Invalid { .. }), "{needle}: {err:?}");
        }
    }

    fn op_job(units: &str, tools: &str, op: &str) -> String {
        format!(
            r#"{{"format":"campanion-job/1","source":{{"path":"plate.dxf","hash":"{EMPTY_HASH}"}},"units":"{units}","tools":{tools},"operations":[{op}]}}"#
        )
    }

    #[test]
    fn parses_stepover_stock_to_leave_and_finish_in_mm_and_inches() {
        let mm = load(&write_job(
            "stl-mm",
            &op_job(
                "mm",
                r#"[{"id":1,"diameter":6}]"#,
                r#"{"name":"a","type":"pocket","layers":["L"],"tool_id":1,"depth":6,"step_down":2,"feeds":{"cut":1},"stepover":3,"stock_to_leave":{"wall":0.4,"floor":0.2},"finish":{"step_down":1.5,"floor":false}}"#,
            ),
        ))
        .expect("mm");
        let op = &mm.operations()[0];
        near(op.stepover().expect("stepover"), 3.0);
        near(op.stock_to_leave().wall(), 0.4);
        near(op.stock_to_leave().floor(), 0.2);
        let finish = op.finish().expect("finish");
        near(finish.step_down(), 1.5);
        assert!(!finish.floor());

        let inch = load(&write_job(
            "stl-inch",
            &op_job(
                "inch",
                r#"[{"id":1,"diameter":0.25}]"#,
                r#"{"name":"a","type":"pocket","layers":["L"],"tool_id":1,"depth":0.5,"step_down":0.25,"feeds":{"cut":1},"stepover":0.1,"stock_to_leave":{"wall":0.01,"floor":0.02},"finish":{"step_down":0.1,"floor":true}}"#,
            ),
        ))
        .expect("inch");
        let op = &inch.operations()[0];
        near(op.stepover().expect("stepover"), 0.1 * 25.4);
        near(op.stock_to_leave().wall(), 0.01 * 25.4);
        near(op.stock_to_leave().floor(), 0.02 * 25.4);
        let finish = op.finish().expect("finish");
        near(finish.step_down(), 0.1 * 25.4);
        assert!(finish.floor());

        let profile = load(&write_job(
            "stl-profile",
            &op_job(
                "mm",
                r#"[{"id":1,"diameter":6}]"#,
                r#"{"name":"a","type":"profile","layers":["L"],"side":"outside","tool_id":1,"depth":6,"step_down":2,"feeds":{"cut":1},"stock_to_leave":{"wall":0.5},"finish":{"step_down":2}}"#,
            ),
        ))
        .expect("profile");
        let op = &profile.operations()[0];
        assert_eq!(op.stepover(), None);
        near(op.stock_to_leave().wall(), 0.5);
        near(op.stock_to_leave().floor(), 0.0);
        let finish = op.finish().expect("finish");
        near(finish.step_down(), 2.0);
        assert!(finish.floor());
    }

    #[test]
    fn omitted_stepover_stock_to_leave_and_finish_use_defaults() {
        let omitted = load(&write_job(
            "stl-omitted",
            &op_job(
                "mm",
                r#"[{"id":1,"diameter":6}]"#,
                r#"{"name":"a","type":"pocket","layers":["L"],"tool_id":1,"depth":6,"step_down":2,"feeds":{"cut":1}}"#,
            ),
        ))
        .expect("omitted");
        let op = &omitted.operations()[0];
        assert_eq!(op.stepover(), None);
        assert_eq!(op.stock_to_leave(), StockToLeave::default());
        assert_eq!(op.stock_to_leave().wall(), 0.0);
        assert_eq!(op.stock_to_leave().floor(), 0.0);
        assert_eq!(op.finish(), None);

        let empty = load(&write_job(
            "stl-empty",
            &op_job(
                "mm",
                r#"[{"id":1,"diameter":6}]"#,
                r#"{"name":"a","type":"pocket","layers":["L"],"tool_id":1,"depth":6,"step_down":2,"feeds":{"cut":1},"stock_to_leave":{},"finish":{}}"#,
            ),
        ))
        .expect("empty objects");
        let op = &empty.operations()[0];
        assert_eq!(op.stepover(), None);
        assert_eq!(op.stock_to_leave().wall(), 0.0);
        assert_eq!(op.stock_to_leave().floor(), 0.0);
        let finish = op.finish().expect("finish");
        near(finish.step_down(), 6.0);
        assert!(finish.floor());
    }

    #[test]
    fn rejects_invalid_stepover_stock_to_leave_and_finish() {
        let diameter = r#"[{"id":1,"diameter":6}]"#;
        let kerf = r#"[{"id":1,"kerf":1.2}]"#;
        let cases = [
            (
                op_job(
                    "mm",
                    diameter,
                    r#"{"name":"a","type":"pocket","layers":["L"],"tool_id":1,"depth":6,"step_down":2,"feeds":{"cut":1},"stepover":0}"#,
                ),
                "stepover must be greater than 0",
            ),
            (
                op_job(
                    "mm",
                    diameter,
                    r#"{"name":"a","type":"pocket","layers":["L"],"tool_id":1,"depth":6,"step_down":2,"feeds":{"cut":1},"stepover":6.1}"#,
                ),
                "stepover is larger than the tool diameter",
            ),
            (
                op_job(
                    "mm",
                    diameter,
                    r#"{"name":"a","type":"profile","layers":["L"],"side":"outside","tool_id":1,"depth":6,"step_down":2,"feeds":{"cut":1},"stepover":1}"#,
                ),
                "stepover is only valid on a pocket",
            ),
            (
                op_job(
                    "mm",
                    kerf,
                    r#"{"name":"a","type":"pocket","layers":["L"],"tool_id":1,"depth":6,"step_down":2,"feeds":{"cut":1},"stepover":0.5}"#,
                ),
                "stepover is not valid with a kerf tool",
            ),
            (
                op_job(
                    "mm",
                    diameter,
                    r#"{"name":"a","type":"pocket","layers":["L"],"tool_id":1,"depth":6,"step_down":2,"feeds":{"cut":1},"stock_to_leave":{"wall":-0.1}}"#,
                ),
                "stock_to_leave wall must be at least 0",
            ),
            (
                op_job(
                    "mm",
                    diameter,
                    r#"{"name":"a","type":"pocket","layers":["L"],"tool_id":1,"depth":6,"step_down":2,"feeds":{"cut":1},"stock_to_leave":{"floor":6}}"#,
                ),
                "stock_to_leave floor must be less than depth",
            ),
            (
                op_job(
                    "mm",
                    diameter,
                    r#"{"name":"a","type":"drill","layers":["L"],"tool_id":1,"depth":6,"step_down":2,"feeds":{"cut":1},"finish":{}}"#,
                ),
                "finish is only valid on a profile or pocket",
            ),
            (
                op_job(
                    "mm",
                    diameter,
                    r#"{"name":"a","type":"profile","layers":["L"],"side":"outside","tool_id":1,"depth":6,"step_down":2,"feeds":{"cut":1},"finish":{"floor":true}}"#,
                ),
                "finish floor is only valid on a pocket",
            ),
            (
                op_job(
                    "mm",
                    diameter,
                    r#"{"name":"a","type":"pocket","layers":["L"],"tool_id":1,"depth":6,"step_down":2,"feeds":{"cut":1},"stock_to_leave":{"bar":1}}"#,
                ),
                "unknown stock_to_leave field",
            ),
            (
                op_job(
                    "mm",
                    diameter,
                    r#"{"name":"a","type":"pocket","layers":["L"],"tool_id":1,"depth":6,"step_down":2,"feeds":{"cut":1},"finish":{"step_down":0}}"#,
                ),
                "finish step_down must be positive",
            ),
            (
                op_job(
                    "mm",
                    diameter,
                    r#"{"name":"a","type":"pocket","layers":["L"],"tool_id":1,"depth":10,"step_down":10,"feeds":{"cut":1},"finish":{"step_down":0.001}}"#,
                ),
                "too many depth passes",
            ),
        ];
        for (index, (text, needle)) in cases.iter().enumerate() {
            let path = write_job(&format!("stl-bad-{index}"), text);
            let err = load(&path).expect_err(needle);
            assert!(err.to_string().contains(needle), "{needle}: {err}");
            assert!(matches!(err, JobFileError::Invalid { .. }), "{needle}: {err:?}");
        }
    }

    #[test]
    fn parses_face_angle_margin_and_stepover_in_mm_and_inches() {
        let diameter = r#"[{"id":1,"diameter":6}]"#;
        let explicit = load(&write_job(
            "face-mm",
            &op_job(
                "mm",
                diameter,
                r#"{"name":"a","type":"face","layers":["L"],"tool_id":1,"depth":0.5,"step_down":0.25,"feeds":{"cut":1},"stepover":4,"angle_deg":90,"margin":2}"#,
            ),
        ))
        .expect("mm face");
        let op = &explicit.operations()[0];
        assert_eq!(op.kind(), OperationKind::Face);
        near(op.stepover().expect("stepover"), 4.0);
        assert_eq!(op.face_angle(), std::f64::consts::FRAC_PI_2);
        near(op.margin(), 2.0);
        let equal = load(&write_job(
            "face-stepover-eq",
            &op_job(
                "mm",
                diameter,
                r#"{"name":"a","type":"face","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":1},"stepover":6}"#,
            ),
        ))
        .expect("stepover equal to diameter");
        near(equal.operations()[0].stepover().expect("stepover"), 6.0);
        assert_eq!(op.stock_to_leave(), StockToLeave::default());
        assert_eq!(op.finish(), None);

        let along_x = load(&write_job(
            "face-angle-0",
            &op_job(
                "mm",
                diameter,
                r#"{"name":"a","type":"face","layers":["L"],"tool_id":1,"depth":0.5,"step_down":0.25,"feeds":{"cut":1},"angle_deg":0,"margin":0}"#,
            ),
        ))
        .expect("angle 0");
        let op = &along_x.operations()[0];
        assert_eq!(op.face_angle(), 0.0);
        assert_eq!(op.margin(), 0.0);
        near(op.stepover().expect("default stepover"), 6.0 * FACE_STEPOVER_OF_DIAMETER);

        let omitted = load(&write_job(
            "face-defaults",
            &op_job("mm", diameter, r#"{"name":"a","type":"face","layers":["L"],"tool_id":1,"depth":0.5,"step_down":0.5,"feeds":{"cut":1}}"#),
        ))
        .expect("defaults");
        let op = &omitted.operations()[0];
        assert_eq!(op.face_angle(), 0.0);
        assert_eq!(op.margin(), 0.0);
        near(op.stepover().expect("default stepover"), 6.0 * 0.75);

        let inch_tool = r#"[{"id":1,"diameter":0.25}]"#;
        let inch = load(&write_job(
            "face-inch",
            &op_job(
                "inch",
                inch_tool,
                r#"{"name":"a","type":"face","layers":["L"],"tool_id":1,"depth":0.1,"step_down":0.05,"feeds":{"cut":1},"stepover":0.2,"angle_deg":90,"margin":0.05}"#,
            ),
        ))
        .expect("inch face");
        let op = &inch.operations()[0];
        assert_eq!(op.kind(), OperationKind::Face);
        assert_eq!(op.face_angle(), std::f64::consts::FRAC_PI_2);
        near(op.stepover().expect("stepover"), 0.2 * 25.4);
        near(op.margin(), 0.05 * 25.4);
        near(op.depth(), 0.1 * 25.4);

        let inch_default = load(&write_job(
            "face-inch-default",
            &op_job("inch", inch_tool, r#"{"name":"a","type":"face","layers":["L"],"tool_id":1,"depth":0.1,"step_down":0.1,"feeds":{"cut":1}}"#),
        ))
        .expect("inch defaults");
        let op = &inch_default.operations()[0];
        let diameter_mm = 0.25 * 25.4;
        near(inch_default.tool(1).expect("tool").diameter().expect("diameter"), diameter_mm);
        near(op.stepover().expect("default stepover"), diameter_mm * FACE_STEPOVER_OF_DIAMETER);
        assert_eq!(op.face_angle(), 0.0);
        assert_eq!(op.margin(), 0.0);

        // A pocket that omits stepover still stores none. Facing defaults do not leak.
        let pocket = load(&write_job(
            "face-pocket-untouched",
            &op_job("mm", diameter, r#"{"name":"a","type":"pocket","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":1}}"#),
        ))
        .expect("pocket");
        let op = &pocket.operations()[0];
        assert_eq!(op.stepover(), None);
        assert_eq!(op.face_angle(), 0.0);
        assert_eq!(op.margin(), 0.0);
    }

    #[test]
    fn rejects_face_fields_on_the_wrong_kind_and_bad_face_values() {
        let diameter = r#"[{"id":1,"diameter":6}]"#;
        let kerf = r#"[{"id":1,"kerf":1.2}]"#;
        let face = r#"{"name":"a","type":"face","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":1}"#;
        let cases = [
            (op_job("mm", diameter, &format!("{face},\"side\":\"outside\"}}")), "side is only valid on a profile"),
            (op_job("mm", kerf, &format!("{face}}}")), "face is not valid with a kerf tool"),
            (op_job("mm", kerf, &format!("{face},\"stepover\":0.5}}")), "face is not valid with a kerf tool"),
            (op_job("mm", diameter, &format!("{face},\"stepover\":0}}")), "stepover must be greater than 0"),
            (op_job("mm", diameter, &format!("{face},\"stepover\":6.1}}")), "stepover is larger than the tool diameter"),
            (op_job("mm", diameter, &format!("{face},\"angle_deg\":45}}")), "angle_deg must be 0 or 90"),
            (op_job("mm", diameter, &format!("{face},\"angle_deg\":180}}")), "angle_deg must be 0 or 90"),
            (op_job("mm", diameter, &format!("{face},\"angle_deg\":-90}}")), "angle_deg must be 0 or 90"),
            (op_job("mm", diameter, &format!("{face},\"angle_deg\":90.1}}")), "angle_deg must be 0 or 90"),
            (op_job("mm", diameter, &format!("{face},\"margin\":-0.1}}")), "margin must be at least 0"),
            (op_job("inch", r#"[{"id":1,"diameter":0.25}]"#, &format!("{face},\"margin\":-0.01}}")), "margin must be at least 0"),
            (op_job("mm", diameter, &format!("{face},\"margin\":1000001}}")), "margin is larger than"),
            (op_job("mm", diameter, &format!("{face},\"stock_to_leave\":{{\"wall\":0.1}}}}")), "stock_to_leave is only valid on a profile or pocket"),
            (op_job("mm", diameter, &format!("{face},\"finish\":{{}}}}")), "finish is only valid on a profile or pocket"),
            (
                op_job(
                    "mm",
                    diameter,
                    r#"{"name":"a","type":"pocket","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":1},"angle_deg":0}"#,
                ),
                "angle_deg is only valid on a face",
            ),
            (
                op_job(
                    "mm",
                    diameter,
                    r#"{"name":"a","type":"profile","layers":["L"],"side":"outside","tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":1},"angle_deg":90}"#,
                ),
                "angle_deg is only valid on a face",
            ),
            (
                op_job(
                    "mm",
                    diameter,
                    r#"{"name":"a","type":"engrave","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":1},"margin":1}"#,
                ),
                "margin is only valid on a face",
            ),
            (
                op_job(
                    "mm",
                    diameter,
                    r#"{"name":"a","type":"drill","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":1},"margin":0}"#,
                ),
                "margin is only valid on a face",
            ),
            (
                op_job(
                    "mm",
                    diameter,
                    r#"{"name":"a","type":"profile","layers":["L"],"side":"on","tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":1},"stepover":1}"#,
                ),
                "stepover is only valid on a pocket or a face",
            ),
        ];
        for (index, (text, needle)) in cases.iter().enumerate() {
            let path = write_job(&format!("face-bad-{index}"), text);
            let err = load(&path).expect_err(needle);
            assert!(err.to_string().contains(needle), "{needle}: {err}");
            assert!(matches!(err, JobFileError::Invalid { .. }), "{needle}: {err:?}");
        }
    }

    #[test]
    fn parses_chamfer_in_mm_and_inches() {
        let diameter = r#"[{"id":1,"diameter":6}]"#;
        let explicit = load(&write_job(
            "chamfer-mm",
            &op_job(
                "mm",
                diameter,
                r#"{"name":"a","type":"chamfer","layers":["L"],"side":"outside","tool_id":1,"width":0.5,"v_angle_deg":90,"tip_diameter":0.4,"tip_clearance":0.1,"feeds":{"cut":1}}"#,
            ),
        ))
        .expect("mm chamfer");
        let op = &explicit.operations()[0];
        assert_eq!(op.kind(), OperationKind::Chamfer { side: ProfileSide::Outside });
        near(op.width(), 0.5);
        near(op.v_angle(), 90.0_f64.to_radians());
        near(op.tip_diameter(), 0.4);
        near(op.tip_clearance(), 0.1);
        // 90°: tan(a/2) is 1, so the tip depth is width + clearance.
        near(op.depth(), 0.6);
        near(op.step_down(), 0.6);
        assert_eq!(op.stepover(), None);
        assert_eq!(op.face_angle(), 0.0);
        assert_eq!(op.margin(), 0.0);
        assert_eq!(op.stock_to_leave(), StockToLeave::default());
        assert_eq!(op.finish(), None);
        assert_eq!(op.entry(), DepthEntry::Plunge);

        let sharp = load(&write_job(
            "chamfer-60",
            &op_job(
                "mm",
                diameter,
                r#"{"name":"a","type":"chamfer","layers":["L"],"side":"inside","tool_id":1,"width":1.2,"v_angle_deg":60,"feeds":{"cut":1}}"#,
            ),
        ))
        .expect("60 degree");
        let op = &sharp.operations()[0];
        assert_eq!(op.kind(), OperationKind::Chamfer { side: ProfileSide::Inside });
        near(op.width(), 1.2);
        near(op.v_angle(), 60.0_f64.to_radians());
        assert_eq!(op.tip_diameter(), 0.0);
        assert_eq!(op.tip_clearance(), 0.0);
        let expected = 1.2 / (60.0_f64.to_radians() * 0.5).tan();
        near(op.depth(), expected);
        near(op.step_down(), expected);

        let under = load(&write_job(
            "chamfer-tip-under",
            &op_job(
                "mm",
                diameter,
                r#"{"name":"a","type":"chamfer","layers":["L"],"side":"outside","tool_id":1,"width":0.2,"v_angle_deg":90,"tip_diameter":5.999,"feeds":{"cut":1}}"#,
            ),
        ))
        .expect("tip just under the diameter");
        near(under.operations()[0].tip_diameter(), 5.999);

        let inch_tool = r#"[{"id":1,"diameter":0.25}]"#;
        let inch = load(&write_job(
            "chamfer-inch",
            &op_job(
                "inch",
                inch_tool,
                r#"{"name":"a","type":"chamfer","layers":["L"],"side":"inside","tool_id":1,"width":0.02,"v_angle_deg":90,"tip_diameter":0.01,"tip_clearance":0.004,"feeds":{"cut":1}}"#,
            ),
        ))
        .expect("inch chamfer");
        let op = &inch.operations()[0];
        assert_eq!(op.kind(), OperationKind::Chamfer { side: ProfileSide::Inside });
        near(op.width(), 0.02 * 25.4);
        near(op.v_angle(), 90.0_f64.to_radians());
        near(op.tip_diameter(), 0.01 * 25.4);
        near(op.tip_clearance(), 0.004 * 25.4);
        near(op.depth(), (0.02 + 0.004) * 25.4);
        near(op.step_down(), op.depth());

        let plain = load(&write_job(
            "chamfer-profile-zeros",
            &op_job(
                "mm",
                diameter,
                r#"{"name":"a","type":"profile","layers":["L"],"side":"outside","tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":1}}"#,
            ),
        ))
        .expect("profile");
        let op = &plain.operations()[0];
        assert_eq!(op.width(), 0.0);
        assert_eq!(op.v_angle(), 0.0);
        assert_eq!(op.tip_diameter(), 0.0);
        assert_eq!(op.tip_clearance(), 0.0);
        near(op.depth(), 1.0);
        near(op.step_down(), 1.0);
    }

    #[test]
    fn rejects_bad_chamfer_fields() {
        let diameter = r#"[{"id":1,"diameter":6}]"#;
        let kerf = r#"[{"id":1,"kerf":1.2}]"#;
        let inch_tool = r#"[{"id":1,"diameter":0.25}]"#;
        let cases = [
            (
                op_job(
                    "mm",
                    diameter,
                    r#"{"name":"a","type":"chamfer","layers":["L"],"side":"outside","tool_id":1,"v_angle_deg":90,"feeds":{"cut":1}}"#,
                ),
                "chamfer needs a width",
            ),
            (
                op_job("mm", diameter, r#"{"name":"a","type":"chamfer","layers":["L"],"side":"outside","tool_id":1,"width":0.5,"feeds":{"cut":1}}"#),
                "chamfer needs a v_angle_deg",
            ),
            (
                op_job("mm", diameter, r#"{"name":"a","type":"chamfer","layers":["L"],"tool_id":1,"width":0.5,"v_angle_deg":90,"feeds":{"cut":1}}"#),
                "chamfer needs a side",
            ),
            (
                op_job(
                    "mm",
                    diameter,
                    r#"{"name":"a","type":"chamfer","layers":["L"],"side":"on","tool_id":1,"width":0.5,"v_angle_deg":90,"feeds":{"cut":1}}"#,
                ),
                "chamfer side must be outside or inside",
            ),
            (
                op_job(
                    "mm",
                    diameter,
                    r#"{"name":"a","type":"chamfer","layers":["L"],"side":"outside","tool_id":1,"width":0,"v_angle_deg":90,"feeds":{"cut":1}}"#,
                ),
                "width must be greater than 0",
            ),
            (
                op_job(
                    "mm",
                    diameter,
                    r#"{"name":"a","type":"chamfer","layers":["L"],"side":"outside","tool_id":1,"width":-0.2,"v_angle_deg":90,"feeds":{"cut":1}}"#,
                ),
                "width must be greater than 0",
            ),
            (
                op_job(
                    "inch",
                    inch_tool,
                    r#"{"name":"a","type":"chamfer","layers":["L"],"side":"outside","tool_id":1,"width":-0.01,"v_angle_deg":90,"feeds":{"cut":1}}"#,
                ),
                "width must be greater than 0",
            ),
            (
                op_job(
                    "mm",
                    diameter,
                    r#"{"name":"a","type":"chamfer","layers":["L"],"side":"outside","tool_id":1,"width":0.5,"v_angle_deg":0,"feeds":{"cut":1}}"#,
                ),
                "v_angle_deg must be greater than 0 and less than 180",
            ),
            (
                op_job(
                    "mm",
                    diameter,
                    r#"{"name":"a","type":"chamfer","layers":["L"],"side":"outside","tool_id":1,"width":0.5,"v_angle_deg":180,"feeds":{"cut":1}}"#,
                ),
                "v_angle_deg must be greater than 0 and less than 180",
            ),
            (
                op_job(
                    "mm",
                    diameter,
                    r#"{"name":"a","type":"chamfer","layers":["L"],"side":"outside","tool_id":1,"width":0.5,"v_angle_deg":-10,"feeds":{"cut":1}}"#,
                ),
                "v_angle_deg must be greater than 0 and less than 180",
            ),
            (
                op_job(
                    "mm",
                    diameter,
                    r#"{"name":"a","type":"chamfer","layers":["L"],"side":"outside","tool_id":1,"width":0.5,"v_angle_deg":180.1,"feeds":{"cut":1}}"#,
                ),
                "v_angle_deg must be greater than 0 and less than 180",
            ),
            (
                op_job(
                    "mm",
                    diameter,
                    r#"{"name":"a","type":"chamfer","layers":["L"],"side":"outside","tool_id":1,"width":0.5,"v_angle_deg":90,"tip_diameter":-0.1,"feeds":{"cut":1}}"#,
                ),
                "tip_diameter must be at least 0",
            ),
            (
                op_job(
                    "mm",
                    diameter,
                    r#"{"name":"a","type":"chamfer","layers":["L"],"side":"outside","tool_id":1,"width":0.5,"v_angle_deg":90,"tip_diameter":6,"feeds":{"cut":1}}"#,
                ),
                "tip_diameter must be less than the tool diameter",
            ),
            (
                op_job(
                    "mm",
                    diameter,
                    r#"{"name":"a","type":"chamfer","layers":["L"],"side":"outside","tool_id":1,"width":0.5,"v_angle_deg":90,"tip_diameter":6.1,"feeds":{"cut":1}}"#,
                ),
                "tip_diameter must be less than the tool diameter",
            ),
            (
                op_job(
                    "inch",
                    inch_tool,
                    r#"{"name":"a","type":"chamfer","layers":["L"],"side":"outside","tool_id":1,"width":0.02,"v_angle_deg":90,"tip_diameter":0.25,"feeds":{"cut":1}}"#,
                ),
                "tip_diameter must be less than the tool diameter",
            ),
            (
                op_job(
                    "mm",
                    diameter,
                    r#"{"name":"a","type":"chamfer","layers":["L"],"side":"outside","tool_id":1,"width":0.5,"v_angle_deg":90,"tip_clearance":-0.2,"feeds":{"cut":1}}"#,
                ),
                "tip_clearance must be at least 0",
            ),
            (
                op_job(
                    "inch",
                    inch_tool,
                    r#"{"name":"a","type":"chamfer","layers":["L"],"side":"inside","tool_id":1,"width":0.02,"v_angle_deg":90,"tip_clearance":-0.001,"feeds":{"cut":1}}"#,
                ),
                "tip_clearance must be at least 0",
            ),
            (
                op_job(
                    "mm",
                    diameter,
                    r#"{"name":"a","type":"chamfer","layers":["L"],"side":"outside","tool_id":1,"width":0.5,"v_angle_deg":90,"depth":1,"feeds":{"cut":1}}"#,
                ),
                "depth is not valid on a chamfer; the depth follows from the geometry",
            ),
            (
                op_job(
                    "mm",
                    diameter,
                    r#"{"name":"a","type":"chamfer","layers":["L"],"side":"outside","tool_id":1,"width":0.5,"v_angle_deg":90,"step_down":0.5,"feeds":{"cut":1}}"#,
                ),
                "step_down is not valid on a chamfer; the depth follows from the geometry",
            ),
            (
                op_job(
                    "mm",
                    diameter,
                    r#"{"name":"a","type":"chamfer","layers":["L"],"side":"outside","tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":1}}"#,
                ),
                "depth is not valid on a chamfer; the depth follows from the geometry",
            ),
            (
                op_job(
                    "mm",
                    kerf,
                    r#"{"name":"a","type":"chamfer","layers":["L"],"side":"outside","tool_id":1,"width":0.5,"v_angle_deg":90,"feeds":{"cut":1}}"#,
                ),
                "chamfer is not valid with a kerf tool",
            ),
            (
                op_job(
                    "mm",
                    diameter,
                    r#"{"name":"a","type":"profile","layers":["L"],"side":"outside","tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":1},"width":0.5}"#,
                ),
                "width is only valid on a chamfer",
            ),
            (
                op_job(
                    "mm",
                    diameter,
                    r#"{"name":"a","type":"pocket","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":1},"v_angle_deg":90}"#,
                ),
                "v_angle_deg is only valid on a chamfer",
            ),
            (
                op_job(
                    "mm",
                    diameter,
                    r#"{"name":"a","type":"engrave","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":1},"tip_diameter":0}"#,
                ),
                "tip_diameter is only valid on a chamfer",
            ),
            (
                op_job(
                    "mm",
                    diameter,
                    r#"{"name":"a","type":"drill","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":1},"tip_clearance":0}"#,
                ),
                "tip_clearance is only valid on a chamfer",
            ),
            (
                op_job(
                    "mm",
                    diameter,
                    r#"{"name":"a","type":"face","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":1},"width":1}"#,
                ),
                "width is only valid on a chamfer",
            ),
            (
                op_job(
                    "mm",
                    diameter,
                    r#"{"name":"a","type":"chamfer","layers":["L"],"side":"outside","tool_id":1,"width":1000001,"v_angle_deg":90,"feeds":{"cut":1}}"#,
                ),
                "width is larger than",
            ),
        ];
        for (index, (text, needle)) in cases.iter().enumerate() {
            let path = write_job(&format!("chamfer-bad-{index}"), text);
            let err = load(&path).expect_err(needle);
            assert!(err.to_string().contains(needle), "{needle}: {err}");
            assert!(matches!(err, JobFileError::Invalid { .. }), "{needle}: {err:?}");
        }
    }

    #[test]
    fn parses_surface_shapes_and_rejects_the_wrong_source() {
        let text = envelope(
            "dome.stl",
            r#"[{"id":1,"diameter":6,"shape":"ball"},{"id":2,"diameter":10,"shape":{"bull":1}}]"#,
            r#"[{"name":"dome","type":"surface","tool_id":1,"stepover":1,"margin":0.5,"angle_deg":90,"stock_to_leave":0.2,"feeds":{"cut":1000,"plunge":300}}]"#,
        );
        let job = load(&write_job("surface-mm", &text)).expect("surface");
        assert!(job.source().is_stl());
        assert!(!job.source().is_step());
        let op = &job.operations()[0];
        assert_eq!(op.kind(), OperationKind::Surface);
        assert!(op.layers().is_empty());
        near(op.stepover().expect("stepover"), 1.0);
        near(op.sample_step().expect("sample"), 0.5);
        assert_eq!(op.floor_z(), None);
        near(op.margin(), 0.5);
        near(op.face_angle(), std::f64::consts::FRAC_PI_2);
        near(op.stock_to_leave().wall(), 0.0);
        near(op.stock_to_leave().floor(), 0.2);
        assert_eq!(op.depth(), 0.0);
        assert!(matches!(job.tool(1).expect("ball").shape(), ToolShape::Ball));
        match job.tool(2).expect("bull").shape() {
            ToolShape::Bull { corner_radius } => near(corner_radius, 1.0),
            other => panic!("expected a bull nose, got {other:?}"),
        }

        let inch = format!(
            r#"{{"format":"campanion-job/1","source":{{"path":"dome.STL","hash":"{EMPTY_HASH}"}},"units":"inch","tools":[{{"id":1,"diameter":0.25,"shape":"flat"}}],"operations":[{{"name":"cap","type":"surface","tool_id":1,"stepover":0.04,"sample_step":0.02,"floor_z":-0.1,"angle_deg":0,"stock_to_leave":0.01,"feeds":{{"cut":10}}}}]}}"#
        );
        let inch = load(&write_job("surface-inch", &inch)).expect("inch surface");
        assert!(inch.source().is_stl());
        let op = &inch.operations()[0];
        near(op.stepover().expect("stepover"), 0.04 * 25.4);
        near(op.sample_step().expect("sample"), 0.02 * 25.4);
        near(op.floor_z().expect("floor"), -0.1 * 25.4);
        near(op.face_angle(), 0.0);
        near(op.stock_to_leave().floor(), 0.01 * 25.4);
        assert!(inch.tool(1).expect("flat").shape().is_flat());

        let surface = r#"{"name":"a","type":"surface","tool_id":1,"stepover":1,"feeds":{"cut":1}}"#;
        let profile = r#"{"name":"a","type":"profile","layers":["L"],"side":"outside","tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":1}}"#;
        let cases = [
            (envelope("plate.dxf", r#"[{"id":1,"diameter":6,"shape":"ball"}]"#, &format!("[{surface}]")), "surface is only valid on an STL source"),
            (
                envelope("part.stl", r#"[{"id":1,"diameter":6}]"#, &format!("[{profile}]")),
                "an STL source only allows surface, rough, waterline or rotary_finish operations",
            ),
            (
                envelope("plate.dxf", r#"[{"id":1,"diameter":6,"shape":"ball"}]"#, &format!("[{profile}]")),
                "shape is only valid on a surface, rough or waterline operation",
            ),
            (envelope("part.stl", r#"[{"id":1,"kerf":1.2}]"#, &format!("[{surface}]")), "surface is not valid with a kerf tool"),
            (envelope("part.stl", r#"[{"id":1,"kerf":1.2,"shape":"ball"}]"#, "[]"), "shape is only valid on a diameter tool"),
            (envelope("part.stl", r#"[{"id":1,"diameter":6,"shape":{"bull":3}}]"#, "[]"), "bull corner radius must be less than the tool radius"),
            (
                envelope("part.stl", r#"[{"id":1,"diameter":6}]"#, r#"[{"name":"a","type":"surface","tool_id":1,"feeds":{"cut":1}}]"#),
                "surface needs a stepover or a scallop_height",
            ),
            (
                envelope(
                    "part.stl",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"surface","tool_id":1,"stepover":1,"layers":["L"],"feeds":{"cut":1}}]"#,
                ),
                "layers is not valid on a surface",
            ),
            (
                envelope(
                    "part.stl",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"surface","tool_id":1,"stepover":1,"depth":1,"feeds":{"cut":1}}]"#,
                ),
                "depth is not valid on a surface",
            ),
            (
                envelope(
                    "plate.dxf",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"pocket","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":1},"sample_step":0.5}]"#,
                ),
                "sample_step is only valid on a surface",
            ),
            (
                envelope(
                    "plate.dxf",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"face","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":1},"floor_z":0}]"#,
                ),
                "floor_z is only valid on a surface",
            ),
            (
                envelope(
                    "part.stl",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"surface","tool_id":1,"stepover":1,"stock_to_leave":{"wall":0.1},"feeds":{"cut":1}}]"#,
                ),
                "surface stock_to_leave must be a number",
            ),
        ];
        for (index, (text, needle)) in cases.iter().enumerate() {
            let path = write_job(&format!("surface-bad-{index}"), text);
            let err = load(&path).expect_err(needle);
            assert!(err.to_string().contains(needle), "{needle}: {err}");
        }
    }

    #[test]
    fn parses_scallop_height_in_mm_and_inches_and_rejects_both_or_neither() {
        let mm = envelope(
            "dome.stl",
            r#"[{"id":1,"diameter":6,"shape":"ball"}]"#,
            r#"[{"name":"dome","type":"surface","tool_id":1,"scallop_height":0.01,"feeds":{"cut":1}}]"#,
        );
        let job = load(&write_job("scallop-mm", &mm)).expect("mm scallop");
        let op = &job.operations()[0];
        assert_eq!(op.stepover(), None);
        assert_eq!(op.sample_step(), None);
        near(op.scallop_height().expect("scallop"), 0.01);

        let inch = format!(
            r#"{{"format":"campanion-job/1","source":{{"path":"dome.stl","hash":"{EMPTY_HASH}"}},"units":"inch","tools":[{{"id":1,"diameter":0.25,"shape":{{"bull":0.05}}}}],"operations":[{{"name":"cap","type":"surface","tool_id":1,"scallop_height":0.01,"sample_step":0.02,"feeds":{{"cut":10}}}}]}}"#
        );
        let inch = load(&write_job("scallop-inch", &inch)).expect("inch scallop");
        let op = &inch.operations()[0];
        assert_eq!(op.stepover(), None);
        near(op.scallop_height().expect("scallop"), 0.01 * 25.4);
        near(op.sample_step().expect("sample"), 0.02 * 25.4);

        // A flat tool loads. The run is what rejects a scallop on a flat.
        let flat = envelope(
            "dome.stl",
            r#"[{"id":1,"diameter":6,"shape":"flat"}]"#,
            r#"[{"name":"dome","type":"surface","tool_id":1,"scallop_height":0.2,"feeds":{"cut":1}}]"#,
        );
        let flat = load(&write_job("scallop-flat", &flat)).expect("flat scallop loads");
        assert!(flat.tool(1).expect("flat").shape().is_flat());
        near(flat.operations()[0].scallop_height().expect("scallop"), 0.2);
        assert_eq!(flat.operations()[0].stepover(), None);

        let cases = [
            (
                envelope(
                    "part.stl",
                    r#"[{"id":1,"diameter":6,"shape":"ball"}]"#,
                    r#"[{"name":"a","type":"surface","tool_id":1,"stepover":1,"scallop_height":0.01,"feeds":{"cut":1}}]"#,
                ),
                "surface takes stepover or scallop_height, not both",
            ),
            (
                envelope("part.stl", r#"[{"id":1,"diameter":6,"shape":"ball"}]"#, r#"[{"name":"a","type":"surface","tool_id":1,"feeds":{"cut":1}}]"#),
                "surface needs a stepover or a scallop_height",
            ),
            (
                envelope(
                    "part.stl",
                    r#"[{"id":1,"diameter":6,"shape":"ball"}]"#,
                    r#"[{"name":"a","type":"surface","tool_id":1,"scallop_height":0,"feeds":{"cut":1}}]"#,
                ),
                "scallop_height must be greater than 0",
            ),
            (
                envelope(
                    "part.stl",
                    r#"[{"id":1,"diameter":6,"shape":"ball"}]"#,
                    r#"[{"name":"a","type":"surface","tool_id":1,"scallop_height":-0.01,"feeds":{"cut":1}}]"#,
                ),
                "scallop_height must be greater than 0",
            ),
            (
                envelope(
                    "plate.dxf",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"pocket","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":1},"scallop_height":0.1}]"#,
                ),
                "scallop_height is only valid on a surface",
            ),
        ];
        for (index, (text, needle)) in cases.iter().enumerate() {
            let path = write_job(&format!("scallop-bad-{index}"), text);
            let err = load(&path).expect_err(needle);
            assert!(err.to_string().contains(needle), "{needle}: {err}");
            assert!(matches!(err, JobFileError::Invalid { .. }), "{needle}: {err:?}");
        }
    }

    #[test]
    fn parses_rough_and_rejects_other_kinds_keys() {
        let text = envelope(
            "dome.stl",
            r#"[{"id":1,"diameter":6,"shape":"flat"},{"id":2,"diameter":8,"shape":"ball"}]"#,
            r#"[{"name":"rough","type":"rough","tool_id":1,"step_down":2.5,"stepover":2.4,"stock_to_leave":0.3,"margin":1,"top_z":12,"floor_z":-1,"grid":0.4,"feeds":{"cut":1000,"plunge":300}}]"#,
        );
        let job = load(&write_job("rough-mm", &text)).expect("rough");
        assert!(job.source().is_stl());
        let op = &job.operations()[0];
        assert_eq!(op.kind(), OperationKind::Rough);
        assert!(op.layers().is_empty());
        near(op.step_down(), 2.5);
        near(op.stepover().expect("stepover"), 2.4);
        near(op.stock_to_leave().wall(), 0.0);
        near(op.stock_to_leave().floor(), 0.3);
        near(op.margin(), 1.0);
        near(op.top_z().expect("top"), 12.0);
        near(op.floor_z().expect("floor"), -1.0);
        near(op.grid().expect("grid"), 0.4);
        assert_eq!(op.depth(), 0.0);
        assert!(op.sample_step().is_none());
        assert!(op.scallop_height().is_none());
        assert!(matches!(op.entry(), DepthEntry::Plunge));
        assert!(job.tool(1).expect("flat").shape().is_flat());

        let ramp = envelope(
            "dome.stl",
            r#"[{"id":1,"diameter":6}]"#,
            r#"[{"name":"rough","type":"rough","tool_id":1,"step_down":1,"entry":{"type":"ramp","angle_deg":10},"feeds":{"cut":1}}]"#,
        );
        let ramp = load(&write_job("rough-ramp", &ramp)).expect("rough ramp");
        match ramp.operations()[0].entry() {
            DepthEntry::Ramp { max_angle } => near(max_angle, 10.0_f64.to_radians()),
            other => panic!("rough ramp: {other:?}"),
        }
        let helix = envelope(
            "dome.stl",
            r#"[{"id":1,"diameter":6}]"#,
            r#"[{"name":"rough","type":"rough","tool_id":1,"step_down":1,"entry":{"type":"helix","radius":2,"angle_deg":3},"feeds":{"cut":1}}]"#,
        );
        let helix = load(&write_job("rough-helix", &helix)).expect("rough helix");
        match helix.operations()[0].entry() {
            DepthEntry::Helix { radius, pitch } => {
                near(radius, 2.0);
                near(pitch, 2.0 * std::f64::consts::TAU * 3.0_f64.to_radians().tan());
            }
            other => panic!("rough helix: {other:?}"),
        }

        let defaults =
            envelope("dome.stl", r#"[{"id":1,"diameter":10}]"#, r#"[{"name":"rough","type":"rough","tool_id":1,"step_down":1,"feeds":{"cut":1}}]"#);
        let defaults = load(&write_job("rough-defaults", &defaults)).expect("defaults");
        let op = &defaults.operations()[0];
        near(op.stepover().expect("stepover"), 4.0);
        near(op.margin(), 5.0);
        near(op.stock_to_leave().floor(), 0.5);
        near(op.grid().expect("grid"), 0.5);
        assert_eq!(op.top_z(), None);
        assert_eq!(op.floor_z(), None);

        let fine = envelope(
            "part.stl",
            r#"[{"id":1,"diameter":6}]"#,
            r#"[{"name":"rough","type":"rough","tool_id":1,"step_down":1,"stepover":1,"feeds":{"cut":1}}]"#,
        );
        let fine = load(&write_job("rough-grid", &fine)).expect("grid");
        near(fine.operations()[0].grid().expect("grid"), 0.25);

        let inch = format!(
            r#"{{"format":"campanion-job/1","source":{{"path":"dome.STL","hash":"{EMPTY_HASH}"}},"units":"inch","tools":[{{"id":1,"diameter":0.25,"shape":"flat"}}],"operations":[{{"name":"cap","type":"rough","tool_id":1,"step_down":0.1,"stepover":0.08,"stock_to_leave":0.01,"margin":0.05,"top_z":0.4,"floor_z":-0.1,"grid":0.02,"feeds":{{"cut":10}}}}]}}"#
        );
        let inch = load(&write_job("rough-inch", &inch)).expect("inch rough");
        let op = &inch.operations()[0];
        near(op.step_down(), 0.1 * 25.4);
        near(op.stepover().expect("stepover"), 0.08 * 25.4);
        near(op.stock_to_leave().floor(), 0.01 * 25.4);
        near(op.margin(), 0.05 * 25.4);
        near(op.top_z().expect("top"), 0.4 * 25.4);
        near(op.floor_z().expect("floor"), -0.1 * 25.4);
        near(op.grid().expect("grid"), 0.02 * 25.4);

        let rough = r#"{"name":"a","type":"rough","tool_id":1,"step_down":1,"feeds":{"cut":1}}"#;
        let cases = [
            (envelope("plate.dxf", r#"[{"id":1,"diameter":6}]"#, &format!("[{rough}]")), "rough is only valid on an STL source"),
            (envelope("part.stl", r#"[{"id":1,"kerf":1.2}]"#, &format!("[{rough}]")), "rough is not valid with a kerf tool"),
            (
                envelope("part.stl", r#"[{"id":1,"diameter":6}]"#, r#"[{"name":"a","type":"rough","tool_id":1,"feeds":{"cut":1}}]"#),
                "rough needs a step_down",
            ),
            (
                envelope(
                    "part.stl",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"rough","tool_id":1,"step_down":1,"stepover":7,"feeds":{"cut":1}}]"#,
                ),
                "stepover is larger than the tool diameter",
            ),
            (
                envelope(
                    "part.stl",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"rough","tool_id":1,"step_down":1,"layers":["L"],"feeds":{"cut":1}}]"#,
                ),
                "layers is not valid on a rough",
            ),
            (
                envelope(
                    "part.stl",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"rough","tool_id":1,"step_down":1,"depth":1,"feeds":{"cut":1}}]"#,
                ),
                "depth is not valid on a rough",
            ),
            (
                envelope(
                    "part.stl",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"rough","tool_id":1,"step_down":1,"scallop_height":0.01,"feeds":{"cut":1}}]"#,
                ),
                "scallop_height is not valid on a rough",
            ),
            (
                envelope(
                    "part.stl",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"rough","tool_id":1,"step_down":1,"sample_step":0.2,"feeds":{"cut":1}}]"#,
                ),
                "sample_step is not valid on a rough",
            ),
            (
                envelope(
                    "part.stl",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"rough","tool_id":1,"step_down":1,"angle_deg":0,"feeds":{"cut":1}}]"#,
                ),
                "angle_deg is not valid on a rough",
            ),
            (
                envelope(
                    "part.stl",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"rough","tool_id":1,"step_down":1,"entry":{"type":"spiral","angle_deg":10},"feeds":{"cut":1}}]"#,
                ),
                "unknown entry type",
            ),
            (
                envelope(
                    "part.stl",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"rough","tool_id":1,"step_down":1,"stock_to_leave":{"wall":0.1},"feeds":{"cut":1}}]"#,
                ),
                "rough stock_to_leave must be a number",
            ),
            (
                envelope(
                    "part.stl",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"rough","tool_id":1,"step_down":1,"top_z":0,"floor_z":1,"feeds":{"cut":1}}]"#,
                ),
                "top_z must be above floor_z",
            ),
            (
                envelope(
                    "part.stl",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"surface","tool_id":1,"stepover":1,"top_z":1,"feeds":{"cut":1}}]"#,
                ),
                "top_z is not valid on a surface",
            ),
            (
                envelope(
                    "part.stl",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"surface","tool_id":1,"stepover":1,"grid":0.2,"feeds":{"cut":1}}]"#,
                ),
                "grid is not valid on a surface",
            ),
            (
                envelope(
                    "plate.dxf",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"face","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"top_z":1,"feeds":{"cut":1}}]"#,
                ),
                "top_z is only valid on a rough",
            ),
            (
                envelope(
                    "plate.dxf",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"pocket","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"grid":0.2,"feeds":{"cut":1}}]"#,
                ),
                "grid is only valid on a rough",
            ),
        ];
        for (index, (text, needle)) in cases.iter().enumerate() {
            let path = write_job(&format!("rough-bad-{index}"), text);
            let err = load(&path).expect_err(needle);
            assert!(err.to_string().contains(needle), "{needle}: {err}");
        }

        let ball = envelope(
            "part.stl",
            r#"[{"id":2,"diameter":8,"shape":"ball"}]"#,
            r#"[{"name":"a","type":"rough","tool_id":2,"step_down":1,"feeds":{"cut":1}}]"#,
        );
        let ball = load(&write_job("rough-ball", &ball)).expect("ball on rough");
        assert!(matches!(ball.tool(2).expect("ball").shape(), ToolShape::Ball));
        assert_eq!(ball.operations()[0].kind(), OperationKind::Rough);
    }

    #[test]
    fn parses_waterline_defaults_and_rejects_foreign_keys() {
        let text = envelope(
            "dome.stl",
            r#"[{"id":1,"diameter":6,"shape":"ball"}]"#,
            r#"[{"name":"walls","type":"waterline","tool_id":1,"step_down":0.5,"min_slope_deg":30,"margin":1,"top_z":12,"floor_z":0,"grid":0.4,"stock_to_leave":0.2,"feeds":{"cut":1000,"plunge":300}}]"#,
        );
        let job = load(&write_job("waterline-mm", &text)).expect("waterline");
        let op = &job.operations()[0];
        assert_eq!(op.kind(), OperationKind::Waterline);
        assert!(op.layers().is_empty());
        near(op.step_down(), 0.5);
        near(op.min_slope_deg(), 30.0);
        near(op.margin(), 1.0);
        near(op.top_z().expect("top"), 12.0);
        near(op.floor_z().expect("floor"), 0.0);
        near(op.grid().expect("grid"), 0.4);
        near(op.stock_to_leave().floor(), 0.2);
        near(op.stock_to_leave().wall(), 0.0);
        assert_eq!(op.stepover(), None);
        assert!(matches!(op.entry(), DepthEntry::Plunge));

        let defaults = envelope(
            "dome.stl",
            r#"[{"id":1,"diameter":10}]"#,
            r#"[{"name":"walls","type":"waterline","tool_id":1,"step_down":1,"feeds":{"cut":1}}]"#,
        );
        let defaults = load(&write_job("waterline-defaults", &defaults)).expect("defaults");
        let op = &defaults.operations()[0];
        near(op.margin(), 5.0);
        near(op.grid().expect("grid"), 0.25);
        near(op.stock_to_leave().floor(), 0.0);
        near(op.min_slope_deg(), 0.0);
        assert_eq!(op.top_z(), None);
        assert_eq!(op.floor_z(), None);

        let fine = envelope(
            "part.stl",
            r#"[{"id":1,"diameter":6}]"#,
            r#"[{"name":"walls","type":"waterline","tool_id":1,"step_down":0.1,"feeds":{"cut":1}}]"#,
        );
        let fine = load(&write_job("waterline-grid", &fine)).expect("fine grid");
        near(fine.operations()[0].grid().expect("grid"), 0.1);

        let inch = format!(
            r#"{{"format":"campanion-job/1","source":{{"path":"dome.STL","hash":"{EMPTY_HASH}"}},"units":"inch","tools":[{{"id":1,"diameter":0.25,"shape":"ball"}}],"operations":[{{"name":"walls","type":"waterline","tool_id":1,"step_down":0.1,"min_slope_deg":45,"margin":0.05,"top_z":0.4,"floor_z":0,"grid":0.02,"stock_to_leave":0.01,"feeds":{{"cut":10}}}}]}}"#
        );
        let inch = load(&write_job("waterline-inch", &inch)).expect("inch waterline");
        let op = &inch.operations()[0];
        near(op.step_down(), 0.1 * 25.4);
        near(op.min_slope_deg(), 45.0);
        near(op.margin(), 0.05 * 25.4);
        near(op.top_z().expect("top"), 0.4 * 25.4);
        near(op.floor_z().expect("floor"), 0.0);
        near(op.grid().expect("grid"), 0.02 * 25.4);
        near(op.stock_to_leave().floor(), 0.01 * 25.4);

        let inch_default = format!(
            r#"{{"format":"campanion-job/1","source":{{"path":"dome.stl","hash":"{EMPTY_HASH}"}},"units":"inch","tools":[{{"id":1,"diameter":0.25}}],"operations":[{{"name":"walls","type":"waterline","tool_id":1,"step_down":0.02,"feeds":{{"cut":1}}}}]}}"#
        );
        let inch_default = load(&write_job("waterline-inch-grid", &inch_default)).expect("inch default grid");
        // step_down is 0.508 mm, so the unscaled 0.25 mm cap is the default grid.
        near(inch_default.operations()[0].grid().expect("grid"), 0.25);
        near(inch_default.operations()[0].margin(), 0.125 * 25.4);

        let line = r#"{"name":"a","type":"waterline","tool_id":1,"step_down":1,"feeds":{"cut":1}}"#;
        let cases = [
            (envelope("plate.dxf", r#"[{"id":1,"diameter":6}]"#, &format!("[{line}]")), "waterline is only valid on an STL source"),
            (envelope("part.stl", r#"[{"id":1,"kerf":1.2}]"#, &format!("[{line}]")), "waterline is not valid with a kerf tool"),
            (
                envelope("part.stl", r#"[{"id":1,"diameter":6}]"#, r#"[{"name":"a","type":"waterline","tool_id":1,"feeds":{"cut":1}}]"#),
                "waterline needs a step_down",
            ),
            (
                envelope(
                    "part.stl",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"waterline","tool_id":1,"step_down":1,"layers":["L"],"feeds":{"cut":1}}]"#,
                ),
                "layers is not valid on a waterline",
            ),
            (
                envelope(
                    "part.stl",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"waterline","tool_id":1,"step_down":1,"stepover":1,"feeds":{"cut":1}}]"#,
                ),
                "stepover is not valid on a waterline",
            ),
            (
                envelope(
                    "part.stl",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"waterline","tool_id":1,"step_down":1,"min_slope_deg":91,"feeds":{"cut":1}}]"#,
                ),
                "min_slope_deg must lie in [0, 90]",
            ),
            (
                envelope(
                    "part.stl",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"waterline","tool_id":1,"step_down":1,"min_slope_deg":-1,"feeds":{"cut":1}}]"#,
                ),
                "min_slope_deg must lie in [0, 90]",
            ),
            (
                envelope(
                    "part.stl",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"waterline","tool_id":1,"step_down":1,"stock_to_leave":{"wall":0.1},"feeds":{"cut":1}}]"#,
                ),
                "waterline stock_to_leave must be a number",
            ),
            (
                envelope(
                    "part.stl",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"waterline","tool_id":1,"step_down":1,"top_z":0,"floor_z":1,"feeds":{"cut":1}}]"#,
                ),
                "top_z must be above floor_z",
            ),
            (
                envelope(
                    "plate.dxf",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"face","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"min_slope_deg":30,"feeds":{"cut":1}}]"#,
                ),
                "min_slope_deg is only valid on a waterline",
            ),
            (
                envelope(
                    "part.stl",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"surface","tool_id":1,"stepover":1,"min_slope_deg":30,"feeds":{"cut":1}}]"#,
                ),
                "min_slope_deg is not valid on a surface",
            ),
        ];
        for (index, (text, needle)) in cases.iter().enumerate() {
            let path = write_job(&format!("waterline-bad-{index}"), text);
            let err = load(&path).expect_err(needle);
            assert!(err.to_string().contains(needle), "{needle}: {err}");
        }
    }

    #[test]
    fn rotary_setup_and_index_angles_load_and_inches_scale_the_centre_only() {
        let text = r#"{
          "format": "campanion-job/1",
          "source": { "path": "dome.stl", "hash": "cbf29ce484222325" },
          "units": "inch",
          "rotary": {
            "axis": "b",
            "center": [1.0, 0.0, -2.0],
            "direction": "negative",
            "limits": { "min_deg": -30.0, "max_deg": 120.5 }
          },
          "tools": [ { "id": 1, "diameter": 0.25, "shape": "ball" } ],
          "operations": [
            {
              "name": "face",
              "type": "surface",
              "tool_id": 1,
              "stepover": 0.1,
              "index_deg": 90.0,
              "feeds": { "cut": 10.0 }
            },
            {
              "name": "other",
              "type": "rough",
              "tool_id": 1,
              "step_down": 0.05,
              "feeds": { "cut": 10.0 }
            }
          ]
        }"#;
        let job = load(&write_job("rotary-inch", text)).expect("rotary job");
        let setup = job.rotary().expect("rotary");
        assert_eq!(setup.axis(), RotaryAxisKind::B);
        assert_eq!(setup.direction(), RotaryDirection::Negative);
        near(setup.center().x(), 25.4);
        near(setup.center().y(), 0.0);
        near(setup.center().z(), -50.8);
        let limits = setup.limits().expect("limits");
        near(limits.min_deg(), -30.0);
        near(limits.max_deg(), 120.5);
        assert_eq!(job.operations()[0].index_deg(), Some(90.0));
        assert_eq!(job.operations()[1].index_deg(), None);

        let plain = envelope(
            "plate.dxf",
            r#"[{"id":1,"diameter":6}]"#,
            r#"[{"name":"outer","type":"profile","layers":["L"],"side":"outside","tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":1}}]"#,
        );
        let plain = load(&write_job("rotary-absent", &plain)).expect("plain");
        assert!(plain.rotary().is_none());
        assert_eq!(plain.operations()[0].index_deg(), None);
    }

    #[test]
    fn index_without_rotary_names_the_operation_and_bad_rotary_fields_fail() {
        let indexed = envelope(
            "plate.dxf",
            r#"[{"id":1,"diameter":6}]"#,
            r#"[{"name":"outer","type":"profile","layers":["L"],"side":"outside","tool_id":1,"depth":1,"step_down":1,"index_deg":45,"feeds":{"cut":1}}]"#,
        );
        let err = load(&write_job("index-without-rotary", &indexed)).expect_err("index");
        assert!(err.to_string().contains("operation `outer`"), "{err}");
        assert!(err.to_string().contains("index_deg needs a rotary setup"), "{err}");

        let base = |rotary: &str, op: &str| {
            format!(
                r#"{{"format":"campanion-job/1","source":{{"path":"dome.stl","hash":"{EMPTY_HASH}"}},"units":"mm","rotary":{rotary},"tools":[{{"id":1,"diameter":6,"shape":"ball"}}],"operations":[{op}]}}"#
            )
        };
        let op = r#"{"name":"face","type":"surface","tool_id":1,"stepover":1,"feeds":{"cut":1}}"#;
        let cases = [
            (base(r#"{"axis":"c","center":[0,0,0],"direction":"positive"}"#, op), "rotary axis must be"),
            (base(r#"{"axis":"a","center":[0,0,0],"direction":"cw"}"#, op), "rotary direction must be"),
            (base(r#"{"axis":"A","center":[0,0,0],"direction":"positive"}"#, op), "rotary axis must be"),
            (base(r#"{"axis":"a","center":[0,0],"direction":"positive"}"#, op), "exactly 3"),
            (base(r#"{"axis":"a","center":[0,0,0],"direction":"positive","limits":{"min_deg":10,"max_deg":10}}"#, op), "rotary limit"),
            (base(r#"{"axis":"a","center":[0,0,0],"direction":"positive","limits":{"min_deg":90,"max_deg":-90}}"#, op), "rotary limit"),
            (
                base(
                    r#"{"axis":"a","center":[0,0,0],"direction":"positive"}"#,
                    r#"{"name":"face","type":"surface","tool_id":1,"stepover":1,"index_deg":"90","feeds":{"cut":1}}"#,
                ),
                "index_deg must be a number",
            ),
        ];
        for (index, (text, needle)) in cases.iter().enumerate() {
            let err = load(&write_job(&format!("rotary-bad-{index}"), text)).expect_err(needle);
            assert!(err.to_string().contains(needle), "{needle}: {err}");
        }
    }

    fn rotary_job(units: &str, tools: &str, ops: &str) -> String {
        format!(
            r#"{{"format":"campanion-job/1","source":{{"path":"plate.dxf","hash":"{EMPTY_HASH}"}},"units":"{units}","rotary":{{"axis":"a","center":[0,0,0],"direction":"positive"}},"tools":{tools},"operations":{ops}}}"#
        )
    }

    #[test]
    fn wrap_loads_offsets_and_rejects_a_missing_rotary_or_a_bad_diameter() {
        let letters = r#"{"name":"letters","type":"wrap","layers":["LETTERS"],"tool_id":1,"depth":0.5,"step_down":0.25,"diameter":40,"feeds":{"cut":800,"plunge":200}}"#;
        let missing = envelope("plate.dxf", r#"[{"id":1,"diameter":3}]"#, &format!("[{letters}]"));
        let err = load(&write_job("wrap-no-rotary", &missing)).expect_err("rotary");
        assert!(err.to_string().contains("operation `letters`"), "{err}");
        assert!(err.to_string().contains("wrap needs a rotary setup"), "{err}");

        let loaded = load(&write_job("wrap-mm", &rotary_job("mm", r#"[{"id":1,"diameter":3}]"#, &format!("[{letters}]")))).expect("wrap");
        let op = &loaded.operations()[0];
        assert_eq!(op.kind(), OperationKind::Wrap);
        assert_eq!(op.cylinder_diameter(), Some(40.0));
        near(op.u_offset(), 0.0);
        near(op.v_offset(), 0.0);
        near(op.depth(), 0.5);
        near(op.step_down(), 0.25);
        assert!(op.index_deg().is_none());

        let inches = r#"{"name":"letters","type":"wrap","layers":["LETTERS"],"tool_id":1,"depth":0.1,"step_down":0.05,"diameter":1,"u_offset":0.5,"v_offset":-0.25,"feeds":{"cut":10,"plunge":4}}"#;
        let scaled = load(&write_job("wrap-inch", &rotary_job("inch", r#"[{"id":1,"diameter":0.125}]"#, &format!("[{inches}]")))).expect("inch wrap");
        let op = &scaled.operations()[0];
        near(op.cylinder_diameter().expect("diameter"), 25.4);
        near(op.u_offset(), 12.7);
        near(op.v_offset(), -6.35);
        near(op.depth(), 2.54);
        near(op.feeds().cut(), 254.0);

        let kerf = r#"{"name":"letters","type":"wrap","layers":["L"],"tool_id":2,"depth":1,"step_down":1,"diameter":40,"feeds":{"cut":1}}"#;
        let kerf_job = load(&write_job("wrap-kerf", &rotary_job("mm", r#"[{"id":2,"kerf":0.2}]"#, &format!("[{kerf}]")))).expect("kerf");
        assert_eq!(kerf_job.operations()[0].kind(), OperationKind::Wrap);

        let cases = [
            (
                envelope(
                    "plate.dxf",
                    r#"[{"id":1,"diameter":3}]"#,
                    r#"[{"name":"letters","type":"wrap","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":1}}]"#,
                ),
                "wrap needs a diameter",
            ),
            (
                rotary_job(
                    "mm",
                    r#"[{"id":1,"diameter":3}]"#,
                    r#"[{"name":"letters","type":"wrap","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"diameter":0,"feeds":{"cut":1}}]"#,
                ),
                "diameter must be greater than 0",
            ),
            (
                rotary_job(
                    "mm",
                    r#"[{"id":1,"diameter":3}]"#,
                    r#"[{"name":"letters","type":"wrap","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"diameter":-2,"feeds":{"cut":1}}]"#,
                ),
                "diameter must be greater than 0",
            ),
            (
                rotary_job(
                    "mm",
                    r#"[{"id":1,"diameter":3}]"#,
                    r#"[{"name":"letters","type":"wrap","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"diameter":"40","feeds":{"cut":1}}]"#,
                ),
                "diameter must be a number",
            ),
            (
                rotary_job(
                    "mm",
                    r#"[{"id":1,"diameter":3}]"#,
                    r#"[{"name":"letters","type":"wrap","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"diameter":1000001,"feeds":{"cut":1}}]"#,
                ),
                "diameter is larger than",
            ),
            (
                rotary_job(
                    "mm",
                    r#"[{"id":1,"diameter":3}]"#,
                    r#"[{"name":"letters","type":"wrap","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"diameter":40,"index_deg":90,"feeds":{"cut":1}}]"#,
                ),
                "index_deg is not valid on a wrap",
            ),
            (
                rotary_job(
                    "mm",
                    r#"[{"id":1,"diameter":3}]"#,
                    r#"[{"name":"mark","type":"engrave","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"diameter":40,"feeds":{"cut":1}}]"#,
                ),
                "diameter is only valid on a wrap",
            ),
            (
                rotary_job(
                    "mm",
                    r#"[{"id":1,"diameter":3}]"#,
                    r#"[{"name":"mark","type":"engrave","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"u_offset":1,"feeds":{"cut":1}}]"#,
                ),
                "u_offset is only valid on a wrap",
            ),
            (
                rotary_job(
                    "mm",
                    r#"[{"id":1,"diameter":3}]"#,
                    r#"[{"name":"mark","type":"engrave","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"v_offset":1,"feeds":{"cut":1}}]"#,
                ),
                "v_offset is only valid on a wrap",
            ),
            (
                rotary_job(
                    "mm",
                    r#"[{"id":1,"diameter":6,"shape":"ball"}]"#,
                    r#"[{"name":"face","type":"surface","tool_id":1,"stepover":1,"diameter":40,"feeds":{"cut":1}}]"#,
                ),
                "diameter is not valid on a surface",
            ),
            (
                rotary_job(
                    "mm",
                    r#"[{"id":1,"diameter":3,"shape":"ball"}]"#,
                    r#"[{"name":"letters","type":"wrap","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"diameter":40,"feeds":{"cut":1}}]"#,
                ),
                "shape is only valid on a surface",
            ),
            (
                format!(
                    r#"{{"format":"campanion-job/1","source":{{"path":"part.stl","hash":"{EMPTY_HASH}"}},"units":"mm","rotary":{{"axis":"a","center":[0,0,0],"direction":"positive"}},"tools":[{{"id":1,"diameter":6}}],"operations":[{{"name":"letters","type":"wrap","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"diameter":40,"feeds":{{"cut":1}}}}]}}"#
                ),
                "an STL source only allows surface, rough, waterline or rotary_finish",
            ),
        ];
        for (index, (text, needle)) in cases.iter().enumerate() {
            let err = load(&write_job(&format!("wrap-bad-{index}"), text)).expect_err(needle);
            assert!(err.to_string().contains(needle), "{needle}: {err}");
        }
    }

    fn invalid_detail(err: &JobFileError) -> String {
        let text = err.to_string();
        text.strip_prefix("invalid input: ").unwrap_or(&text).to_string()
    }

    fn write_beside(job: &Path, name: &str, text: &str) {
        fs::write(job.parent().expect("job dir").join(name), text).expect("beside");
    }

    fn example_kinematics() -> String {
        let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/table_table_bc.kin.json");
        fs::read_to_string(path).expect("example kinematics")
    }

    fn profile_op(name: &str, extra: &str) -> String {
        format!(
            r#"{{"name":"{name}","type":"profile","layers":["L"],"side":"outside","tool_id":1,"depth":1,"step_down":1{extra},"feeds":{{"cut":1}}}}"#
        )
    }

    fn kin_job(units: &str, kinematics: &str, solution: &str, rotary: &str, ops: &str) -> String {
        format!(
            r#"{{"format":"campanion-job/1","source":{{"path":"plate.dxf","hash":"{EMPTY_HASH}"}},"units":"{units}"{kinematics}{solution}{rotary},"tools":[{{"id":1,"diameter":6}}],"operations":[{ops}]}}"#
        )
    }

    #[test]
    fn kinematics_and_a_tilted_plane_load() {
        let kin = example_kinematics();
        let flat = profile_op("flat", r#","plane":{"origin":[1,2,3],"normal":[0,0,2]}"#);
        let side = profile_op("side", r#","plane":{"origin":[0,0,0],"normal":[1,0,0],"x_dir":[0,4,0]}"#);
        let plain = profile_op("plain", "");
        let text =
            kin_job("inch", r#","kinematics":"table_table_bc.kin.json""#, r#","solution":"first_positive""#, "", &format!("{flat},{side},{plain}"));
        let path = write_job("kin-plane", &text);
        write_beside(&path, "table_table_bc.kin.json", &kin);
        let job = load(&path).expect("load");
        let setup = job.five_axis().expect("five axis");
        assert_eq!(setup.policy, SolutionPolicy::FirstPositive);
        assert_eq!(setup.kinematics.name, "table_table_bc");
        let flat = job.operations()[0].plane().expect("flat");
        near(flat.origin().x(), 25.4);
        near(flat.origin().y(), 50.8);
        near(flat.origin().z(), 76.2);
        assert_eq!(flat.normal(), Vec3::Z);
        assert_eq!(flat.x_dir(), Vec3::X);
        let side = job.operations()[1].plane().expect("side");
        assert_eq!(side.normal(), Vec3::X);
        assert_eq!(side.x_dir(), Vec3::Y);
        assert!(job.operations()[2].plane().is_none());

        let omitted = kin_job("mm", r#","kinematics":"table_table_bc.kin.json""#, "", "", &profile_op("plain", ""));
        let path = write_job("kin-default-solution", &omitted);
        write_beside(&path, "table_table_bc.kin.json", &kin);
        assert_eq!(load(&path).expect("default").five_axis().expect("setup").policy, SolutionPolicy::Nearest);

        let negative = kin_job("mm", r#","kinematics":"table_table_bc.kin.json""#, r#","solution":"first_negative""#, "", &profile_op("plain", ""));
        let path = write_job("kin-negative", &negative);
        write_beside(&path, "table_table_bc.kin.json", &kin);
        assert_eq!(load(&path).expect("negative").five_axis().expect("setup").policy, SolutionPolicy::FirstNegative);
    }

    #[test]
    fn kinematics_and_plane_errors_name_the_failure() {
        let op = profile_op("outer", "");
        let missing = kin_job("mm", r#","kinematics":"missing.kin.json""#, "", "", &op);
        let err = load(&write_job("kin-missing", &missing)).expect_err("missing");
        assert!(invalid_detail(&err).starts_with("kinematics: "), "{err}");

        let bad = kin_job("mm", r#","kinematics":"bad.kin.json""#, "", "", &op);
        let path = write_job("kin-bad-json", &bad);
        write_beside(&path, "bad.kin.json", "{");
        let err = load(&path).expect_err("json");
        assert!(invalid_detail(&err).starts_with("kinematics: "), "{err}");

        let solution = kin_job("mm", "", r#","solution":"nearest""#, "", &op);
        let err = load(&write_job("solution-without-kin", &solution)).expect_err("solution");
        assert_eq!(invalid_detail(&err), "solution needs a kinematics file");

        let both =
            kin_job("mm", r#","kinematics":"table_table_bc.kin.json""#, "", r#","rotary":{"axis":"a","center":[0,0,0],"direction":"positive"}"#, &op);
        let path = write_job("kin-and-rotary", &both);
        write_beside(&path, "table_table_bc.kin.json", &example_kinematics());
        let err = load(&path).expect_err("combined");
        assert_eq!(invalid_detail(&err), "kinematics and rotary cannot be combined");

        let needs = kin_job("mm", "", "", "", &profile_op("outer", r#","plane":{"origin":[0,0,0],"normal":[0,0,1]}"#));
        let err = load(&write_job("plane-needs-kin", &needs)).expect_err("plane");
        assert_eq!(invalid_detail(&err), "operation `outer`: plane needs a kinematics file");

        let zero = kin_job("mm", "", "", "", &profile_op("outer", r#","plane":{"origin":[0,0,0],"normal":[0,0,0]}"#));
        let err = load(&write_job("plane-zero", &zero)).expect_err("zero");
        assert_eq!(invalid_detail(&err), "operation `outer`: plane normal is zero");

        let parallel = kin_job("mm", "", "", "", &profile_op("outer", r#","plane":{"origin":[0,0,0],"normal":[0,0,1],"x_dir":[0,0,2]}"#));
        let err = load(&write_job("plane-parallel", &parallel)).expect_err("parallel");
        assert_eq!(invalid_detail(&err), "operation `outer`: plane x_dir is parallel to the normal");

        let indexed = kin_job("mm", "", "", "", &profile_op("outer", r#","index_deg":10,"plane":{"origin":[0,0,0],"normal":[0,0,1]}"#));
        let err = load(&write_job("plane-index", &indexed)).expect_err("index");
        assert_eq!(invalid_detail(&err), "operation `outer`: plane and index_deg cannot be combined");

        let wrap = kin_job(
            "mm",
            "",
            "",
            "",
            r#"{"name":"letters","type":"wrap","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"diameter":40,"plane":{"origin":[0,0,0],"normal":[0,0,1]},"feeds":{"cut":1}}"#,
        );
        let err = load(&write_job("plane-wrap", &wrap)).expect_err("wrap");
        assert_eq!(invalid_detail(&err), "operation `letters`: plane is not supported on wrap");

        let finish = kin_job(
            "mm",
            "",
            "",
            "",
            r#"{"name":"spin","type":"rotary_finish","tool_id":1,"plane":{"origin":[0,0,0],"normal":[0,0,1]},"feeds":{"cut":1}}"#,
        );
        let err = load(&write_job("plane-rotary-finish", &finish)).expect_err("rotary finish");
        assert_eq!(invalid_detail(&err), "operation `spin`: plane is not supported on rotary_finish");

        let surface = kin_job(
            "mm",
            "",
            "",
            "",
            r#"{"name":"cap","type":"surface","tool_id":1,"stepover":1,"plane":{"origin":[0,0,0],"normal":[0,0,1]},"feeds":{"cut":1}}"#,
        );
        let err = load(&write_job("plane-surface", &surface)).expect_err("surface");
        assert_eq!(invalid_detail(&err), "operation `cap`: plane is not supported on surface");

        let tilt = kin_job(
            "mm",
            r#","kinematics":"table_table_bc.kin.json""#,
            "",
            "",
            &profile_op("tilt", r#","plane":{"origin":[1,2,3],"normal":[0,0,-1]}"#),
        );
        let path = write_job("plane-past-b", &tilt);
        write_beside(&path, "table_table_bc.kin.json", &example_kinematics());
        let err = load(&path).expect_err("limits");
        assert_eq!(invalid_detail(&err), "operation `tilt`: tool axis (0.000000, 0.000000, -1.000000) is outside the rotary limits");

        let tight = r#"{"name":"tight_b","rotaries":[{"letter":"B","carrier":"table","axis":{"x":0.0,"y":1.0,"z":0.0},"pivot":{"x":0.0,"y":0.0,"z":0.0},"limits":{"min_deg":10.0,"max_deg":20.0}},{"letter":"C","carrier":"table","axis":{"x":0.0,"y":0.0,"z":1.0},"pivot":{"x":0.0,"y":0.0,"z":0.0}}]}"#;
        let upright = kin_job("mm", r#","kinematics":"tight.kin.json""#, "", "", &profile_op("inner", ""));
        let path = write_job("plane-plus-z", &upright);
        write_beside(&path, "tight.kin.json", tight);
        let err = load(&path).expect_err("plus z");
        assert_eq!(invalid_detail(&err), "operation `inner`: tool axis (0.000000, 0.000000, 1.000000) is outside the rotary limits");
    }

    #[test]
    fn profile_tabs_scale_and_match_profile_document_errors() {
        let tools = r#"[{"id":1,"diameter":6}]"#;
        let deep = |extra: &str| {
            format!(
                r#"{{"name":"outer","type":"profile","layers":["L"],"side":"outside","tool_id":1,"depth":12,"step_down":12{extra},"feeds":{{"cut":1}}}}"#
            )
        };
        let loaded = load(&write_job("tabs-ok", &envelope("p.dxf", tools, &format!("[{}]", deep(r#","tabs":{"count":6,"width":10,"height":3}"#)))))
            .expect("tabs");
        let spec = loaded.operations()[0].tabs().expect("spec");
        assert!(matches!(spec.layout(), TabLayout::Count(6)));
        near(spec.width(), 10.0);
        assert_eq!(spec.tab_height(), Some(3.0));

        let zero = load(&write_job(
            "tabs-zero",
            &envelope("p.dxf", tools, &format!("[{}]", profile_op("outer", r#","tabs":{"count":2,"width":4,"height":0}"#))),
        ))
        .expect("zero height");
        assert_eq!(zero.operations()[0].tabs().expect("zero").tab_height(), Some(0.0));

        let full =
            load(&write_job("tabs-omit", &envelope("p.dxf", tools, &format!("[{}]", profile_op("outer", r#","tabs":{"spacing":12,"width":4}"#)))))
                .expect("omitted height");
        let spec = full.operations()[0].tabs().expect("spacing");
        assert!(matches!(spec.layout(), TabLayout::Spacing(spacing) if (spacing - 12.0).abs() < 1e-9));
        assert_eq!(spec.tab_height(), None);

        let inch = format!(
            r#"{{"format":"campanion-job/1","source":{{"path":"p.dxf","hash":"{EMPTY_HASH}"}},"units":"inch","tools":[{{"id":1,"diameter":0.25}}],"operations":[{{"name":"outer","type":"profile","layers":["L"],"side":"outside","tool_id":1,"depth":0.5,"step_down":0.5,"tabs":{{"count":6,"width":0.25,"height":0.125}},"feeds":{{"cut":40}}}}]}}"#
        );
        let inch = load(&write_job("tabs-inch", &inch)).expect("inch");
        let spec = inch.operations()[0].tabs().expect("inch spec");
        near(spec.width(), 0.25 * 25.4);
        near(spec.tab_height().expect("height"), 0.125 * 25.4);
        near(inch.operations()[0].depth(), 0.5 * 25.4);
        assert!(matches!(spec.layout(), TabLayout::Count(6)));

        let cases = [
            (profile_op("outer", r#","tabs":[]"#), "tabs must be an object"),
            (profile_op("outer", r#","tabs":{"count":1,"width":1,"depth":1}"#), "unknown tabs field `depth`"),
            (profile_op("outer", r#","tabs":{"count":1}"#), "missing `width`"),
            (profile_op("outer", r#","tabs":{"count":1,"width":"wide"}"#), "tab width must be a number"),
            (profile_op("outer", r#","tabs":{"count":1,"width":0}"#), "tab width must be positive"),
            (profile_op("outer", r#","tabs":{"count":1,"width":-2}"#), "tab width must be positive"),
            (profile_op("outer", r#","tabs":{"count":1.5,"width":1}"#), "tab count must be an integer"),
            (profile_op("outer", r#","tabs":{"count":0,"width":1}"#), "tab count must be positive"),
            (profile_op("outer", r#","tabs":{"count":5000,"width":1}"#), "tab count is out of range"),
            (profile_op("outer", r#","tabs":{"count":1,"spacing":5,"width":1}"#), "tabs have both count and spacing"),
            (profile_op("outer", r#","tabs":{"width":1}"#), "tabs need count or spacing"),
            (profile_op("outer", r#","tabs":{"spacing":0,"width":1}"#), "tab spacing must be positive"),
            (profile_op("outer", r#","tabs":{"spacing":-1,"width":1}"#), "tab spacing must be positive"),
            (profile_op("outer", r#","tabs":{"spacing":"far","width":1}"#), "tab spacing must be a number"),
            (profile_op("outer", r#","tabs":{"spacing":1,"width":1}"#), "tab spacing must be greater than the tab width"),
            (profile_op("outer", r#","tabs":{"count":1,"width":1,"height":"tall"}"#), "tab height must be a number"),
            (profile_op("outer", r#","tabs":{"count":1,"width":1,"height":-0.1}"#), "tab height must be >= 0"),
            (profile_op("outer", r#","tabs":{"count":1,"width":1,"height":1}"#), "tab height must be less than depth"),
            (profile_op("outer", r#","tabs":{"count":1,"width":1,"height":2}"#), "tab height must be less than depth"),
            (
                r#"{"name":"pocket","type":"pocket","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"tabs":{"count":1,"width":1},"feeds":{"cut":1}}"#.to_string(),
                "operation `pocket`: tabs is only valid on a profile",
            ),
            (
                r#"{"name":"holes","type":"drill","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"tabs":{"count":1,"width":1},"feeds":{"cut":1}}"#.to_string(),
                "operation `holes`: tabs is only valid on a profile",
            ),
            (
                r#"{"name":"mark","type":"engrave","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"tabs":{"count":1,"width":1},"feeds":{"cut":1}}"#.to_string(),
                "operation `mark`: tabs is only valid on a profile",
            ),
            (
                r#"{"name":"face","type":"face","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"tabs":{"count":1,"width":1},"feeds":{"cut":1}}"#.to_string(),
                "operation `face`: tabs is only valid on a profile",
            ),
            (
                r#"{"name":"edge","type":"chamfer","layers":["L"],"side":"outside","tool_id":1,"width":0.5,"v_angle_deg":90,"tabs":{"count":1,"width":1},"feeds":{"cut":1}}"#.to_string(),
                "operation `edge`: tabs is only valid on a profile",
            ),
        ];
        for (index, (op, needle)) in cases.iter().enumerate() {
            let err = load(&write_job(&format!("tabs-bad-{index}"), &envelope("p.dxf", tools, &format!("[{op}]")))).expect_err(needle);
            assert!(invalid_detail(&err).contains(needle), "{needle}: {err}");
        }

        let mesh_tools = r#"[{"id":1,"diameter":6,"shape":"ball"}]"#;
        let mesh_cases = [
            (
                r#"[{"name":"cap","type":"surface","tool_id":1,"stepover":1,"tabs":{"count":1,"width":1},"feeds":{"cut":1}}]"#,
                "operation `cap`: tabs is only valid on a profile",
            ),
            (
                r#"[{"name":"hog","type":"rough","tool_id":1,"step_down":1,"tabs":{"count":1,"width":1},"feeds":{"cut":1}}]"#,
                "operation `hog`: tabs is only valid on a profile",
            ),
            (
                r#"[{"name":"walls","type":"waterline","tool_id":1,"step_down":1,"tabs":{"count":1,"width":1},"feeds":{"cut":1}}]"#,
                "operation `walls`: tabs is only valid on a profile",
            ),
        ];
        for (index, (ops, needle)) in mesh_cases.iter().enumerate() {
            let err = load(&write_job(&format!("tabs-mesh-{index}"), &envelope("part.stl", mesh_tools, ops))).expect_err(needle);
            assert!(invalid_detail(&err).contains(needle), "{needle}: {err}");
        }

        let wrap = r#"{"name":"letters","type":"wrap","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"diameter":40,"tabs":{"count":1,"width":1},"feeds":{"cut":1}}"#;
        let err = load(&write_job("tabs-wrap", &rotary_job("mm", tools, &format!("[{wrap}]")))).expect_err("wrap");
        assert!(invalid_detail(&err).contains("operation `letters`: tabs is only valid on a profile"), "{err}");

        let spin = r#"{"name":"spin","type":"rotary_finish","tool_id":1,"stepover":1,"tabs":{"count":1,"width":1},"feeds":{"cut":1}}"#;
        let rotary = format!(
            r#"{{"format":"campanion-job/1","source":{{"path":"part.stl","hash":"{EMPTY_HASH}"}},"units":"mm","rotary":{{"axis":"a","center":[0,0,0],"direction":"positive"}},"tools":[{{"id":1,"diameter":6,"shape":"ball"}}],"operations":[{spin}]}}"#
        );
        let err = load(&write_job("tabs-rotary", &rotary)).expect_err("rotary");
        assert!(invalid_detail(&err).contains("operation `spin`: tabs is only valid on a profile"), "{err}");
    }

    #[test]
    fn profile_leads_parse_scale_and_reject_foreign_keys() {
        let tools = r#"[{"id":1,"diameter":6}]"#;
        let loaded = load(&write_job(
            "leads-ok",
            &envelope(
                "p.dxf",
                tools,
                &format!("[{}]", profile_op("outer", r#","lead_in":{"type":"arc","radius":2},"lead_out":{"type":"line","length":3}"#)),
            ),
        ))
        .expect("leads");
        assert_eq!(loaded.operations()[0].lead_in(), Some(Lead::Arc { radius: 2.0 }));
        assert_eq!(loaded.operations()[0].lead_out(), Some(Lead::Line { length: 3.0 }));

        let omitted = load(&write_job("leads-omit", &envelope("p.dxf", tools, &format!("[{}]", profile_op("outer", ""))))).expect("omit");
        assert_eq!(omitted.operations()[0].lead_in(), None);
        assert_eq!(omitted.operations()[0].lead_out(), None);

        let none = load(&write_job(
            "leads-none",
            &envelope("p.dxf", tools, &format!("[{}]", profile_op("outer", r#","lead_in":{"type":"none"},"lead_out":{"type":"none"}"#))),
        ))
        .expect("none");
        assert_eq!(none.operations()[0].lead_in(), Some(Lead::None));
        assert_eq!(none.operations()[0].lead_out(), Some(Lead::None));

        let inch = load(&write_job(
            "leads-inch",
            r#"{"format":"campanion-job/1","source":{"path":"p.dxf","hash":"cbf29ce484222325"},"units":"inch","tools":[{"id":1,"diameter":0.25}],"operations":[{"name":"outer","type":"profile","layers":["L"],"side":"outside","tool_id":1,"depth":0.5,"step_down":0.5,"lead_in":{"type":"perpendicular","length":0.25},"lead_out":{"type":"arc","radius":0.125},"feeds":{"cut":40}}]}"#,
        ))
        .expect("inch");
        assert_eq!(inch.operations()[0].lead_in(), Some(Lead::Perpendicular { length: 0.25 * 25.4 }));
        assert_eq!(inch.operations()[0].lead_out(), Some(Lead::Arc { radius: 0.125 * 25.4 }));

        let cases = [
            (profile_op("outer", r#","lead_in":{"type":"line"}"#), "missing `length`"),
            (profile_op("outer", r#","lead_in":{"type":"arc"}"#), "missing `radius`"),
            (profile_op("outer", r#","lead_in":{"type":"arc","radius":0}"#), "lead radius must be positive"),
            (profile_op("outer", r#","lead_in":{"type":"line","length":-1}"#), "lead length must be positive"),
            (profile_op("outer", r#","lead_in":{"type":"slant","length":1}"#), "unknown lead type `slant`"),
            (
                r#"{"name":"pocket","type":"pocket","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"lead_in":{"type":"none"},"feeds":{"cut":1}}"#
                    .to_string(),
                "operation `pocket`: leads are only valid on a profile",
            ),
        ];
        for (index, (op, needle)) in cases.iter().enumerate() {
            let err = load(&write_job(&format!("leads-bad-{index}"), &envelope("p.dxf", tools, &format!("[{op}]")))).expect_err(needle);
            assert!(invalid_detail(&err).contains(needle), "{needle}: {err}");
        }
    }

    #[test]
    fn profile_direction_compensation_and_auto_side_parse() {
        let tools = r#"[{"id":1,"diameter":6}]"#;
        let climb = load(&write_job("dir-omit", &envelope("p.dxf", tools, &format!("[{}]", profile_op("outer", ""))))).expect("omit");
        assert_eq!(climb.operations()[0].cut_direction(), CutDirection::Climb);
        assert_eq!(climb.operations()[0].compensation(), Compensation::Computed);

        let auto = load(&write_job(
            "dir-auto",
            &envelope("p.dxf", tools, &format!("[{}]", r#"{"name":"outer","type":"profile","layers":["L"],"side":"auto","tool_id":1,"depth":1,"step_down":1,"direction":"auto","compensation":"controller_left","feeds":{"cut":1}}"#)),
        ))
        .expect("auto");
        assert_eq!(auto.operations()[0].cut_direction(), CutDirection::Climb);
        assert_eq!(auto.operations()[0].compensation(), Compensation::Controller(ControllerSide::Left));
        assert_eq!(auto.operations()[0].kind(), OperationKind::Profile { side: JobProfileSide::Auto });

        let conv = load(&write_job(
            "dir-conv",
            &envelope("p.dxf", tools, &format!("[{}]", profile_op("outer", r#","direction":"conventional","compensation":"computed""#))),
        ))
        .expect("conv");
        assert_eq!(conv.operations()[0].cut_direction(), CutDirection::Conventional);

        let cases = [
            (profile_op("outer", r#","direction":"zigzag""#), "unknown direction `zigzag`"),
            (profile_op("outer", r#","compensation":"left""#), "unknown compensation `left`"),
            (
                profile_op("outer", r#","compensation":"controller_left","stock_to_leave":{"wall":1}"#),
                "controller compensation cannot be combined with stock_to_leave.wall",
            ),
            (
                r#"{"name":"pocket","type":"pocket","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"direction":"climb","feeds":{"cut":1}}"#
                    .to_string(),
                "direction is only valid on a profile or a rotary finish",
            ),
            (
                r#"{"name":"pocket","type":"pocket","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"compensation":"computed","feeds":{"cut":1}}"#
                    .to_string(),
                "operation `pocket`: compensation is only valid on a profile",
            ),
        ];
        for (index, (op, needle)) in cases.iter().enumerate() {
            let err = load(&write_job(&format!("dir-bad-{index}"), &envelope("p.dxf", tools, &format!("[{op}]")))).expect_err(needle);
            assert!(invalid_detail(&err).contains(needle), "{needle}: {err}");
        }
    }

    fn tool_axis_job(units: &str, shape: &str, kinematics: bool, axis: &str) -> String {
        let kin = if kinematics { r#","kinematics":"table_table_bc.kin.json""# } else { "" };
        format!(
            r#"{{"format":"campanion-job/1","source":{{"path":"dome.stl","hash":"{EMPTY_HASH}"}},"units":"{units}"{kin},"tools":[{{"id":1,"diameter":6,"shape":{shape}}}],"operations":[{{"name":"dome","type":"surface","tool_id":1,"stepover":2,{axis},"feeds":{{"cut":100}}}}]}}"#
        )
    }

    fn load_tool_axis(name: &str, text: &str, kinematics: bool) -> Result<JobFile, JobFileError> {
        let path = write_job(name, text);
        if kinematics {
            write_beside(&path, "table_table_bc.kin.json", &example_kinematics());
        }
        load(&path)
    }

    #[test]
    fn tool_axis_parses_modes_and_rejects_bad_input() {
        let lead = load_tool_axis(
            "axis-lead",
            &tool_axis_job("mm", r#""ball""#, true, r#""tool_axis":{"mode":"lead_tilt","lead_deg":10,"tilt_deg":-3}"#),
            true,
        )
        .expect("lead");
        let axis = lead.operations()[0].tool_axis().expect("axis");
        assert_eq!(axis.max_tilt_deg(), 60.0);
        assert_eq!(*axis.mode(), ToolAxisMode::LeadTilt { lead_deg: 10.0, tilt_deg: -3.0 });

        let tilted = load_tool_axis(
            "axis-tilt-cap",
            &tool_axis_job("mm", r#""ball""#, true, r#""tool_axis":{"mode":"lead_tilt","lead_deg":1,"tilt_deg":2,"max_tilt_deg":89.9}"#),
            true,
        )
        .expect("cap");
        assert_eq!(tilted.operations()[0].tool_axis().expect("axis").max_tilt_deg(), 89.9);

        let inch = load_tool_axis(
            "axis-inch",
            &tool_axis_job("inch", r#""ball""#, true, r#""tool_axis":{"mode":"toward_point","point":[1,0,0],"lead_deg":10,"max_tilt_deg":45}"#),
            true,
        );
        // `lead_deg` is not a toward_point field, so this must fail before scaling is the question.
        // A clean inch point is checked below. This call is only here so a stray key still names the field.
        let err = inch.expect_err("stray lead");
        assert_eq!(invalid_detail(&err), "operation `dome`: unknown tool_axis field `lead_deg`");

        let inch = load_tool_axis(
            "axis-inch-point",
            &tool_axis_job("inch", r#""ball""#, true, r#""tool_axis":{"mode":"toward_point","point":[1,0,2],"max_tilt_deg":45}"#),
            true,
        )
        .expect("inch point");
        match inch.operations()[0].tool_axis().expect("axis").mode() {
            ToolAxisMode::TowardPoint { point } => {
                assert_eq!(point.x(), 25.4);
                assert_eq!(point.y(), 0.0);
                assert_eq!(point.z(), 50.8);
            }
            other => panic!("mode {other:?}"),
        }
        assert_eq!(inch.operations()[0].tool_axis().expect("axis").max_tilt_deg(), 45.0);

        let curve = load_tool_axis(
            "axis-curve",
            &tool_axis_job("mm", r#""ball""#, true, r#""tool_axis":{"mode":"toward_curve","curve":[[0,0,10],[5,0,12]]}"#),
            true,
        )
        .expect("curve");
        match curve.operations()[0].tool_axis().expect("axis").mode() {
            ToolAxisMode::TowardCurve { curve } => assert_eq!(curve.len(), 2),
            other => panic!("mode {other:?}"),
        }

        let cases = [
            (
                tool_axis_job("mm", r#""flat""#, true, r#""tool_axis":{"mode":"lead_tilt","lead_deg":0,"tilt_deg":0}"#),
                "operation `dome`: tool_axis needs a ball tool",
            ),
            (
                tool_axis_job("mm", r#"{"bull":1}"#, true, r#""tool_axis":{"mode":"lead_tilt","lead_deg":0,"tilt_deg":0}"#),
                "operation `dome`: tool_axis needs a ball tool",
            ),
            (
                tool_axis_job("mm", r#""ball""#, false, r#""tool_axis":{"mode":"lead_tilt","lead_deg":1,"tilt_deg":0}"#),
                "operation `dome`: tool_axis needs a kinematics file",
            ),
            (
                tool_axis_job("mm", r#""ball""#, true, r#""tool_axis":{"mode":"sideways","lead_deg":0,"tilt_deg":0}"#),
                "operation `dome`: tool_axis mode must be \"lead_tilt\", \"toward_point\", \"away_from_point\" or \"toward_curve\"",
            ),
            (
                tool_axis_job("mm", r#""ball""#, true, r#""tool_axis":{"lead_deg":0,"tilt_deg":0}"#),
                "operation `dome`: tool_axis mode must be \"lead_tilt\", \"toward_point\", \"away_from_point\" or \"toward_curve\"",
            ),
            (
                tool_axis_job("mm", r#""ball""#, true, r#""tool_axis":{"mode":"lead_tilt","tilt_deg":0}"#),
                "operation `dome`: missing tool_axis lead_deg",
            ),
            (
                tool_axis_job("mm", r#""ball""#, true, r#""tool_axis":{"mode":"lead_tilt","lead_deg":"no","tilt_deg":0}"#),
                "operation `dome`: tool_axis lead_deg must be finite",
            ),
            (
                tool_axis_job("mm", r#""ball""#, true, r#""tool_axis":{"mode":"lead_tilt","lead_deg":1}"#),
                "operation `dome`: missing tool_axis tilt_deg",
            ),
            (
                tool_axis_job("mm", r#""ball""#, true, r#""tool_axis":{"mode":"lead_tilt","lead_deg":1,"tilt_deg":"no"}"#),
                "operation `dome`: tool_axis tilt_deg must be finite",
            ),
            (
                tool_axis_job("mm", r#""ball""#, true, r#""tool_axis":{"mode":"toward_point","point":[1,2]}"#),
                "operation `dome`: tool_axis point must be exactly 3 numbers",
            ),
            (
                tool_axis_job("mm", r#""ball""#, true, r#""tool_axis":{"mode":"away_from_point","point":[1,2,"no"]}"#),
                "operation `dome`: tool_axis point must be exactly 3 numbers",
            ),
            (
                tool_axis_job("inch", r#""ball""#, true, r#""tool_axis":{"mode":"toward_point","point":[1e308,0,0]}"#),
                "operation `dome`: tool_axis point must be finite",
            ),
            (
                tool_axis_job("mm", r#""ball""#, true, r#""tool_axis":{"mode":"toward_curve","curve":[[0,0,1]]}"#),
                "operation `dome`: tool_axis curve needs at least 2 points",
            ),
            (
                tool_axis_job("mm", r#""ball""#, true, r#""tool_axis":{"mode":"toward_curve","curve":[[0,0],[1,0,0]]}"#),
                "operation `dome`: tool_axis curve point must be exactly 3 numbers",
            ),
            (
                tool_axis_job("mm", r#""ball""#, true, r#""tool_axis":{"mode":"lead_tilt","lead_deg":0,"tilt_deg":0,"max_tilt_deg":0}"#),
                "operation `dome`: tool_axis max_tilt_deg must be in (0, 90)",
            ),
            (
                tool_axis_job("mm", r#""ball""#, true, r#""tool_axis":{"mode":"lead_tilt","lead_deg":0,"tilt_deg":0,"max_tilt_deg":90}"#),
                "operation `dome`: tool_axis max_tilt_deg must be in (0, 90)",
            ),
            (
                tool_axis_job("mm", r#""ball""#, true, r#""tool_axis":{"mode":"lead_tilt","lead_deg":0,"tilt_deg":0,"max_tilt_deg":-1}"#),
                "operation `dome`: tool_axis max_tilt_deg must be in (0, 90)",
            ),
            (
                tool_axis_job("mm", r#""ball""#, true, r#""tool_axis":{"mode":"lead_tilt","lead_deg":0,"tilt_deg":0,"foo":1}"#),
                "operation `dome`: unknown tool_axis field `foo`",
            ),
            (tool_axis_job("mm", r#""ball""#, true, r#""tool_axis":[]"#), "operation `dome`: tool_axis must be an object"),
        ];
        for (index, (text, needle)) in cases.iter().enumerate() {
            let err = load_tool_axis(&format!("axis-bad-{index}"), text, text.contains("kinematics")).expect_err(needle);
            assert_eq!(invalid_detail(&err), *needle, "{needle}: {err}");
        }

        let profile = format!(
            r#"{{"format":"campanion-job/1","source":{{"path":"plate.dxf","hash":"{EMPTY_HASH}"}},"units":"mm","tools":[{{"id":1,"diameter":6}}],"operations":[{{"name":"outer","type":"profile","layers":["L"],"side":"outside","tool_id":1,"depth":1,"step_down":1,"tool_axis":{{"mode":"lead_tilt","lead_deg":0,"tilt_deg":0}},"feeds":{{"cut":1}}}}]}}"#
        );
        let err = load(&write_job("axis-profile", &profile)).expect_err("profile");
        assert_eq!(invalid_detail(&err), "operation 0: tool_axis is only valid on a surface");

        let rough = envelope(
            "part.stl",
            r#"[{"id":1,"diameter":6,"shape":"ball"}]"#,
            r#"[{"name":"hog","type":"rough","tool_id":1,"step_down":1,"tool_axis":{"mode":"lead_tilt","lead_deg":0,"tilt_deg":0},"feeds":{"cut":1}}]"#,
        );
        let err = load(&write_job("axis-rough", &rough)).expect_err("rough");
        assert!(invalid_detail(&err).contains("tool_axis is only valid on a surface"), "{err}");
    }

    fn assembly_job(tools: &str, extra: &str) -> String {
        format!(
            r#"{{"format":"campanion-job/1","source":{{"path":"part.stl","hash":"{EMPTY_HASH}"}},"units":"mm","tools":{tools},"operations":[{{"name":"dome","type":"surface","tool_id":1,"stepover":2,"feeds":{{"cut":100}}}}]{extra}}}"#
        )
    }

    #[test]
    fn parses_assembly_fixtures_and_collision() {
        let tools = concat!(
            r#"[{"id":1,"diameter":6,"shape":"ball","assembly":{"#,
            r#""stickout":40,"flute_length":12,"shank_diameter":6,"#,
            r#""holder":[{"diameter":16,"length":20},{"diameter":25,"length":10}],"#,
            r#""head":{"diameter":50,"length":30}}}]"#
        );
        let extra = concat!(
            r#","fixtures":[{"name":"vise","box":{"min":[30,-20,-5],"max":[50,20,25]}},{"name":"jaw","path":"jaw.stl","hash":"CBF29CE484222325"}],"#,
            r#""collision":{"clearance":0.2,"sample_step":1.5,"max_angle_step_deg":2}"#
        );
        let job = load(&write_job("assembly-ok", &assembly_job(tools, extra))).expect("load");
        let assembly = job.tool(1).expect("tool").assembly().expect("assembly");
        near(assembly.stickout(), 40.0);
        near(assembly.flute_length(), 12.0);
        near(assembly.shank_diameter(), 6.0);
        assert_eq!(assembly.holder().len(), 2);
        near(assembly.holder()[0].diameter(), 16.0);
        near(assembly.holder()[1].length(), 10.0);
        near(assembly.head().expect("head").diameter(), 50.0);
        assert_eq!(job.fixtures().len(), 2);
        assert_eq!(job.fixtures()[0].name(), "vise");
        match job.fixtures()[1].kind() {
            FixtureKind::Stl { path, hash } => {
                assert_eq!(path, "jaw.stl");
                assert_eq!(hash, EMPTY_HASH);
            }
            other => panic!("{other:?}"),
        }
        near(job.collision().clearance(), 0.2);
        near(job.collision().sample_step(), 1.5);
        near(job.collision().max_angle_step_deg(), 2.0);
        assert!(job.has_assembly());
    }

    #[test]
    fn assembly_defaults_flute_and_shank_and_collision() {
        let tools = r#"[{"id":1,"diameter":6,"assembly":{"stickout":25,"holder":[{"diameter":12,"length":8}]}}]"#;
        let job = load(&write_job("assembly-defaults", &assembly_job(tools, ""))).expect("load");
        let assembly = job.tool(1).expect("tool").assembly().expect("assembly");
        near(assembly.flute_length(), 25.0);
        near(assembly.shank_diameter(), 6.0);
        assert!(assembly.head().is_none());
        near(job.collision().clearance(), 0.0);
        near(job.collision().sample_step(), 1.0);
        near(job.collision().max_angle_step_deg(), 1.0);
        assert!(job.fixtures().is_empty());
        assert!(job.stock().is_none());
        assert!(!job.stock_model_enabled());
        assert!(job.stock_model().cell().is_none());
    }

    #[test]
    fn parses_stock_box_and_model_options() {
        let extra = r#","stock":{"box":{"min":[-1,-2,-3],"max":[4,5,6]}},"stock_model":{"cell":0.4,"enabled":false}"#;
        let tools = r#"[{"id":1,"diameter":6,"shape":"ball"}]"#;
        let job = load(&write_job("stock-ok", &assembly_job(tools, extra))).expect("load");
        let stock = job.stock().expect("stock");
        near(stock.min().x(), -1.0);
        near(stock.max().z(), 6.0);
        near(job.stock_model().cell().expect("cell"), 0.4);
        assert_eq!(job.stock_model().enabled(), Some(false));
        assert!(!job.stock_model_enabled());
        let on = r#","stock":{"box":{"min":[0,0,0],"max":[1,1,1]}}"#;
        let implied = load(&write_job("stock-implied", &assembly_job(tools, on))).expect("load");
        assert!(implied.stock_model_enabled());
        assert!(implied.stock_model().cell().is_none());
    }

    #[test]
    fn rejects_stock_schema_errors() {
        let tools = r#"[{"id":1,"diameter":6,"shape":"ball"}]"#;
        let cases = [
            (r#","stock":{"min":[0,0,0],"max":[1,1,1]}"#, "unknown stock field `max`"),
            (r#","stock":{"box":{"min":[0,0,0],"max":[1,1,1],"pad":1}}"#, "unknown stock box field `pad`"),
            (r#","stock":{"box":{"min":[0,0,0],"max":[0,1,1]}}"#, "stock box max must be greater than min"),
            (r#","stock_model":{"cell":0}"#, "stock_model.cell must be greater than 0"),
            (r#","stock_model":{"enabled":"yes"}"#, "stock_model.enabled must be a boolean"),
            (r#","stock_model":{"cell":1,"grid":0.2}"#, "unknown stock_model field `grid`"),
            (r#","stock":{"box":{"min":[1,0,0],"max":[2,1,1]}},"foo":1"#, "unknown job field `foo`"),
        ];
        for (index, (extra, needle)) in cases.iter().enumerate() {
            let err = load(&write_job(&format!("stock-bad-{index}"), &assembly_job(tools, extra))).expect_err(needle);
            assert!(invalid_detail(&err).contains(needle), "{needle}: {err}");
        }
    }

    #[test]
    fn rejects_assembly_fixture_and_collision_errors() {
        let holder = r#"{"stickout":25,"holder":[{"diameter":12,"length":8}]}"#;
        let cases = [
            (
                assembly_job(r#"[{"id":1,"kerf":1.2,"assembly":{"stickout":10,"holder":[{"diameter":12,"length":8}]}}]"#, ""),
                "assembly is not valid on a kerf tool",
            ),
            (
                assembly_job(r#"[{"id":1,"diameter":6,"assembly":{"stickout":10,"flute_length":12,"holder":[{"diameter":12,"length":8}]}}]"#, ""),
                "flute_length must be at most stickout",
            ),
            (
                assembly_job(r#"[{"id":1,"diameter":6,"assembly":{"stickout":0,"holder":[{"diameter":12,"length":8}]}}]"#, ""),
                "stickout must be greater than 0",
            ),
            (
                assembly_job(r#"[{"id":1,"diameter":6,"assembly":{"stickout":10,"shank_diameter":-1,"holder":[{"diameter":12,"length":8}]}}]"#, ""),
                "shank_diameter must be at least 0",
            ),
            (assembly_job(r#"[{"id":1,"diameter":6,"assembly":{"stickout":10,"holder":[]}}]"#, ""), "holder needs at least one segment"),
            (
                assembly_job(r#"[{"id":1,"diameter":6,"assembly":{"stickout":10,"holder":[{"diameter":12,"length":8}],"foo":1}}]"#, ""),
                "unknown assembly field `foo`",
            ),
            (assembly_job(&format!(r#"[{{"id":1,"diameter":6,"assembly":{holder}}}]"#), r#","foo":1"#), "unknown job field `foo`"),
            (
                assembly_job(
                    &format!(r#"[{{"id":1,"diameter":6,"assembly":{holder}}}]"#),
                    r#","fixtures":[{"name":"","box":{"min":[0,0,0],"max":[1,1,1]}}]"#,
                ),
                "fixture name is empty",
            ),
            (
                assembly_job(
                    &format!(r#"[{{"id":1,"diameter":6,"assembly":{holder}}}]"#),
                    r#","fixtures":[{"name":"vise","box":{"min":[0,0,0],"max":[1,1,1]}},{"name":"vise","box":{"min":[2,2,2],"max":[3,3,3]}}]"#,
                ),
                "fixture name `vise` is repeated",
            ),
            (
                assembly_job(&format!(r#"[{{"id":1,"diameter":6,"assembly":{holder}}}]"#), r#","fixtures":[{"name":"vise"}]"#),
                "fixture needs a mesh (path and hash) or a box",
            ),
            (
                assembly_job(
                    &format!(r#"[{{"id":1,"diameter":6,"assembly":{holder}}}]"#),
                    r#","fixtures":[{"name":"vise","path":"jaw.stl","hash":"cbf29ce484222325","box":{"min":[0,0,0],"max":[1,1,1]}}]"#,
                ),
                "fixture cannot have both a mesh and a box",
            ),
            (
                assembly_job(
                    &format!(r#"[{{"id":1,"diameter":6,"assembly":{holder}}}]"#),
                    r#","fixtures":[{"name":"vise","path":"jaw.dxf","hash":"cbf29ce484222325"}]"#,
                ),
                "fixture path must be an STL file",
            ),
            (
                assembly_job(
                    &format!(r#"[{{"id":1,"diameter":6,"assembly":{holder}}}]"#),
                    r#","fixtures":[{"name":"vise","box":{"min":[1,0,0],"max":[0,1,1]}}]"#,
                ),
                "fixture box max must be at least min",
            ),
            (
                assembly_job(
                    &format!(r#"[{{"id":1,"diameter":6,"assembly":{holder}}}]"#),
                    r#","fixtures":[{"name":"vise","box":{"min":[0,0,0],"max":[1,1,1],"pad":1}}]"#,
                ),
                "unknown box field `pad`",
            ),
            (
                assembly_job(&format!(r#"[{{"id":1,"diameter":6,"assembly":{holder}}}]"#), r#","collision":{"clearance":-0.1}"#),
                "collision clearance must be at least 0",
            ),
            (
                assembly_job(&format!(r#"[{{"id":1,"diameter":6,"assembly":{holder}}}]"#), r#","collision":{"sample_step":0}"#),
                "collision sample_step must be greater than 0",
            ),
            (
                assembly_job(&format!(r#"[{{"id":1,"diameter":6,"assembly":{holder}}}]"#), r#","collision":{"max_angle_step_deg":0}"#),
                "collision max_angle_step_deg must be in (0, 180]",
            ),
            (
                assembly_job(&format!(r#"[{{"id":1,"diameter":6,"assembly":{holder}}}]"#), r#","collision":{"foo":1}"#),
                "unknown collision field `foo`",
            ),
        ];
        for (index, (text, needle)) in cases.iter().enumerate() {
            let err = load(&write_job(&format!("assembly-bad-{index}"), text)).expect_err(needle);
            assert!(err.to_string().contains(needle), "{needle}: {err}");
        }
    }

    #[test]
    fn onion_skin_parses_in_mm_and_inches_and_rejects_a_bad_value() {
        let tools = r#"[{"id":1,"diameter":6}]"#;
        let mm = load(&write_job(
            "onion-mm",
            &op_job(
                "mm",
                tools,
                r#"{"name":"a","type":"profile","layers":["L"],"side":"outside","tool_id":1,"depth":6,"step_down":2,"onion_skin":1,"feeds":{"cut":1}}"#,
            ),
        ))
        .expect("mm");
        near(mm.operations()[0].onion_skin().expect("skin"), 1.0);

        let inch = load(&write_job(
            "onion-inch",
            &op_job(
                "inch",
                r#"[{"id":1,"diameter":0.25}]"#,
                r#"{"name":"a","type":"profile","layers":["L"],"side":"outside","tool_id":1,"depth":1,"step_down":0.5,"onion_skin":0.1,"feeds":{"cut":1}}"#,
            ),
        ))
        .expect("inch");
        near(inch.operations()[0].onion_skin().expect("skin"), 2.54);
        near(inch.operations()[0].depth(), 25.4);

        let plain = load(&write_job(
            "onion-omit",
            &op_job(
                "mm",
                tools,
                r#"{"name":"a","type":"profile","layers":["L"],"side":"outside","tool_id":1,"depth":6,"step_down":2,"feeds":{"cut":1}}"#,
            ),
        ))
        .expect("omit");
        assert!(plain.operations()[0].onion_skin().is_none());

        for kind in ["pocket", "face", "engrave", "drill"] {
            let op =
                format!(r#"{{"name":"a","type":"{kind}","layers":["L"],"tool_id":1,"depth":5,"step_down":2,"onion_skin":1,"feeds":{{"cut":1}}}}"#);
            let job = load(&write_job(&format!("onion-{kind}"), &op_job("mm", tools, &op))).unwrap_or_else(|err| panic!("{kind}: {err}"));
            near(job.operations()[0].onion_skin().expect("skin"), 1.0);
        }

        let letters =
            r#"{"name":"letters","type":"wrap","layers":["L"],"tool_id":1,"depth":6,"step_down":2,"onion_skin":1,"diameter":40,"feeds":{"cut":1}}"#;
        let wrap = load(&write_job("onion-wrap", &rotary_job("mm", tools, &format!("[{letters}]")))).expect("wrap");
        near(wrap.operations()[0].onion_skin().expect("skin"), 1.0);

        let cases = [
            (
                op_job(
                    "mm",
                    tools,
                    r#"{"name":"a","type":"profile","layers":["L"],"side":"outside","tool_id":1,"depth":6,"step_down":2,"onion_skin":0,"feeds":{"cut":1}}"#,
                ),
                "onion_skin must be greater than 0",
            ),
            (
                op_job(
                    "mm",
                    tools,
                    r#"{"name":"a","type":"profile","layers":["L"],"side":"outside","tool_id":1,"depth":6,"step_down":2,"onion_skin":-1,"feeds":{"cut":1}}"#,
                ),
                "onion_skin must be greater than 0",
            ),
            (
                op_job(
                    "mm",
                    tools,
                    r#"{"name":"a","type":"profile","layers":["L"],"side":"outside","tool_id":1,"depth":6,"step_down":2,"onion_skin":6,"feeds":{"cut":1}}"#,
                ),
                "onion_skin must be less than depth",
            ),
            (
                op_job(
                    "mm",
                    tools,
                    r#"{"name":"a","type":"profile","layers":["L"],"side":"outside","tool_id":1,"depth":6,"step_down":2,"onion_skin":6.1,"feeds":{"cut":1}}"#,
                ),
                "onion_skin must be less than depth",
            ),
            (
                op_job(
                    "mm",
                    tools,
                    r#"{"name":"a","type":"profile","layers":["L"],"side":"outside","tool_id":1,"depth":1024,"step_down":1,"onion_skin":0.5,"feeds":{"cut":1}}"#,
                ),
                "too many depth passes",
            ),
            (
                op_job(
                    "mm",
                    tools,
                    r#"{"name":"a","type":"chamfer","layers":["L"],"side":"outside","tool_id":1,"width":0.5,"v_angle_deg":90,"onion_skin":0.1,"feeds":{"cut":1}}"#,
                ),
                "onion_skin is only valid on a profile, a pocket, a face, an engrave, a drill or a wrap",
            ),
            (
                envelope("dome.stl", r#"[{"id":1,"diameter":6}]"#, r#"[{"name":"a","type":"surface","tool_id":1,"onion_skin":1,"feeds":{"cut":1}}]"#),
                "onion_skin is not valid on a surface",
            ),
            (
                envelope("dome.stl", r#"[{"id":1,"diameter":6}]"#, r#"[{"name":"a","type":"rough","tool_id":1,"onion_skin":1,"feeds":{"cut":1}}]"#),
                "onion_skin is not valid on a rough",
            ),
            (
                envelope(
                    "dome.stl",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"waterline","tool_id":1,"onion_skin":1,"feeds":{"cut":1}}]"#,
                ),
                "onion_skin is not valid on a waterline",
            ),
            (
                envelope(
                    "dome.stl",
                    r#"[{"id":1,"diameter":6}]"#,
                    r#"[{"name":"a","type":"rotary_finish","tool_id":1,"onion_skin":1,"feeds":{"cut":1}}]"#,
                ),
                "onion_skin is not valid on a rotary finish",
            ),
        ];
        for (index, (text, needle)) in cases.iter().enumerate() {
            let err = load(&write_job(&format!("onion-bad-{index}"), text)).expect_err(needle);
            assert!(err.to_string().contains(needle), "{needle}: {err}");
        }
    }

    fn nest_job(units: &str, extra: &str) -> String {
        format!(
            r#"{{"format":"campanion-job/1","source":{{"path":"plate.dxf","hash":"{EMPTY_HASH}"}},"units":"{units}","tools":[{{"id":1,"diameter":6}}],"operations":[{{"name":"mark","type":"engrave","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"feeds":{{"cut":1}}}}]{extra}}}"#
        )
    }

    #[test]
    fn sheet_and_nest_round_trip() {
        let nest = r#"{"gap":0.1,"margin":0.2,"tool_radius":0.05,"keep_out":[{"min":[1,0],"max":[2,1]}],"parts":[{"name":"pad","width":0.5,"height":0.25},{"name":"mark","operations":["mark"],"rotation_step_deg":0}]}"#;
        let job = load(&write_job("nest-inch", &nest_job("inch", &format!(r#","sheet":{{"width":1,"height":2}},"nest":{nest}"#)))).expect("load");
        let sheet = job.sheet().expect("sheet");
        near(sheet.width(), 25.4);
        near(sheet.height(), 50.8);
        let nest = job.nest().expect("nest");
        near(nest.gap(), 2.54);
        near(nest.margin(), 5.08);
        near(nest.tool_radius().expect("radius"), 1.27);
        let clamp = nest.keep_outs()[0];
        near(clamp.min_x(), 25.4);
        near(clamp.min_y(), 0.0);
        near(clamp.max_x(), 50.8);
        near(clamp.max_y(), 25.4);
        assert_eq!(nest.parts()[0].name(), "pad");
        match nest.parts()[0].geom() {
            NestPartGeom::Rectangle { width, height } => {
                near(*width, 12.7);
                near(*height, 6.35);
            }
            other => panic!("{other:?}"),
        }
        near(nest.parts()[0].rotation_step_deg(), 90.0);
        assert_eq!(nest.parts()[1].name(), "mark");
        match nest.parts()[1].geom() {
            NestPartGeom::Operations { names } => assert_eq!(names.as_slice(), ["mark".to_string()]),
            other => panic!("{other:?}"),
        }
        near(nest.parts()[1].rotation_step_deg(), 0.0);

        let defaults = nest_job(
            "mm",
            r#","sheet":{"width":40,"height":20},"nest":{"parts":[{"name":"src","source":"other.dxf","hash":"ABCDEF0123456789","layers":["L"]}]}"#,
        );
        let job = load(&write_job("nest-defaults", &defaults)).expect("defaults");
        let nest = job.nest().expect("nest");
        near(nest.gap(), 0.0);
        near(nest.margin(), 0.0);
        assert!(nest.tool_radius().is_none());
        assert!(nest.keep_outs().is_empty());
        match &nest.parts()[0].geom() {
            NestPartGeom::Source { path, hash, layers } => {
                assert_eq!(path, "other.dxf");
                assert_eq!(hash, "abcdef0123456789");
                assert_eq!(layers.as_deref(), Some(["L".to_string()].as_slice()));
            }
            other => panic!("{other:?}"),
        }
        near(nest.parts()[0].rotation_step_deg(), 90.0);

        let sheet_only = format!(
            r#"{{"format":"campanion-job/1","source":{{"path":"plate.dxf","hash":"{EMPTY_HASH}"}},"units":"mm","tools":[],"operations":[],"sheet":{{"width":10,"height":20}}}}"#
        );
        let job = load(&write_job("sheet-only", &sheet_only)).expect("sheet");
        near(job.sheet().expect("sheet").width(), 10.0);
        near(job.sheet().expect("sheet").height(), 20.0);
        assert!(job.nest().is_none());
    }

    #[test]
    fn sheet_and_nest_errors_name_the_failure() {
        let cases = [
            (nest_job("mm", r#","sheet":{"width":10,"height":10,"pad":1}"#), "unknown sheet field `pad`"),
            (nest_job("mm", r#","sheet":{"width":10,"height":10},"nest":{"gap":0,"pad":1}"#), "unknown nest field `pad`"),
            (
                nest_job("mm", r#","sheet":{"width":10,"height":10},"nest":{"parts":[{"name":"a","width":1,"height":1,"pad":1}]}"#),
                "unknown nest part field `pad`",
            ),
            (
                nest_job("mm", r#","sheet":{"width":10,"height":10},"nest":{"keep_out":[{"min":[0,0],"max":[1,1],"pad":1}]}"#),
                "unknown keep-out field `pad`",
            ),
            (nest_job("mm", r#","nest":{"parts":[{"name":"a","width":1,"height":1}]}"#), "nest needs a sheet"),
            (
                nest_job("mm", r#","sheet":{"width":10,"height":10},"nest":{"parts":[{"name":"a","width":1,"height":1,"rotation_step_deg":45}]}"#),
                "rotation_step_deg must be 0, 90 or 180",
            ),
            (nest_job("mm", r#","sheet":{"width":10,"height":10},"nest":{"gap":-1}"#), "nest gap must be at least 0"),
            (nest_job("mm", r#","sheet":{"width":0,"height":10}"#), "sheet width must be greater than 0"),
            (
                nest_job("mm", r#","sheet":{"width":10,"height":10},"nest":{"keep_out":[{"min":[1,0],"max":[1,1]}]}"#),
                "keep-out max must be greater than min",
            ),
            (nest_job("mm", r#","sheet":{"width":10,"height":10},"nest":{"tool_radius":-1}"#), "nest tool_radius must be at least 0"),
            (
                nest_job(
                    "mm",
                    r#","sheet":{"width":10,"height":10},"nest":{"parts":[{"name":"a","width":1,"height":1},{"name":"a","width":1,"height":1}]}"#,
                ),
                "nest part name `a` is repeated",
            ),
            (
                nest_job("mm", r#","sheet":{"width":10,"height":10},"nest":{"parts":[{"name":"a","operations":["missing"]}]}"#),
                "unknown operation `missing`",
            ),
            (
                nest_job(
                    "mm",
                    r#","sheet":{"width":10,"height":10},"nest":{"parts":[{"name":"a","operations":["mark"]},{"name":"b","operations":["mark"]}]}"#,
                ),
                "operation `mark` is already nested",
            ),
            (nest_job("mm", r#","sheet":{"width":10,"height":10},"nest":{"parts":[{"name":"a","width":1}]}"#), "missing `height`"),
            (
                nest_job("mm", r#","sheet":{"width":10,"height":10},"nest":{"parts":[{"name":"a","width":1,"height":1,"layers":["L"]}]}"#),
                "layers need a source",
            ),
            (
                nest_job("mm", r#","sheet":{"width":10,"height":10},"nest":{"parts":[{"name":"a","width":1,"height":1,"operations":["mark"]}]}"#),
                "needs a source, operations, or width and height",
            ),
            (
                format!(
                    r#"{{"format":"campanion-job/1","source":{{"path":"plate.dxf","hash":"{EMPTY_HASH}"}},"units":"mm","rotary":{{"axis":"a","center":[0,0,0],"direction":"positive"}},"tools":[{{"id":1,"diameter":6}}],"operations":[{{"name":"mark","type":"engrave","layers":["L"],"tool_id":1,"depth":1,"step_down":1,"feeds":{{"cut":1}}}}],"sheet":{{"width":40,"height":40}},"nest":{{"parts":[{{"name":"a","operations":["mark"]}}]}}}}"#
                ),
                "nest cannot be combined with rotary",
            ),
            (
                format!(
                    r#"{{"format":"campanion-job/1","source":{{"path":"dome.stl","hash":"{EMPTY_HASH}"}},"units":"mm","tools":[{{"id":1,"diameter":6}}],"operations":[{{"name":"cap","type":"surface","tool_id":1,"stepover":2,"feeds":{{"cut":1}}}}],"sheet":{{"width":40,"height":40}},"nest":{{"parts":[{{"name":"a","width":10,"height":10}}]}}}}"#
                ),
                "nest is not valid on an STL source",
            ),
        ];
        for (index, (text, needle)) in cases.iter().enumerate() {
            let err = load(&write_job(&format!("nest-bad-{index}"), text)).expect_err(needle);
            assert!(invalid_detail(&err).contains(needle), "{needle}: {err}");
        }

        let kin = example_kinematics();
        let text = nest_job(
            "mm",
            r#","kinematics":"table_table_bc.kin.json","sheet":{"width":40,"height":40},"nest":{"parts":[{"name":"a","width":10,"height":10}]}"#,
        );
        let path = write_job("nest-kin", &text);
        write_beside(&path, "table_table_bc.kin.json", &kin);
        let err = load(&path).expect_err("kinematics");
        assert!(invalid_detail(&err).contains("nest cannot be combined with kinematics"), "{err}");
    }

    fn gantry_kinematics() -> String {
        let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/gantry_head_ab.kin.json");
        fs::read_to_string(path).expect("example gantry kinematics")
    }

    fn example_taper_chart() -> String {
        let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/example_taper_chart.json");
        fs::read_to_string(path).expect("example taper chart")
    }

    fn tilt_job(name: &str, extra_op: &str, extra_job: &str, chart: Option<&str>) -> PathBuf {
        let mut text = kerf_profile_text(r#""kerf":1.0"#, extra_op);
        text = text.replacen(r#""units":"mm""#, &format!(r#""units":"mm","kinematics":"gantry_head_ab.kin.json"{extra_job}"#), 1);
        let path = write_job(name, &text);
        write_beside(&path, "gantry_head_ab.kin.json", &gantry_kinematics());
        if let Some(chart) = chart {
            write_beside(&path, "example_taper_chart.json", chart);
        }
        path
    }

    #[test]
    fn profile_accepts_tilt_on_a_kerf_with_kinematics() {
        let job = load(&tilt_job("tilt-ok", r#", "tilt": { "lead_deg": 2, "taper_deg": 10 }"#, "", None)).expect("ok");
        let tilt = job.operations()[0].tilt().expect("tilt");
        assert!((tilt.lead_deg() - 2.0).abs() < 1e-12);
        assert!((tilt.requested_taper_deg() - 10.0).abs() < 1e-12);
        assert!((tilt.head_taper_deg() - 10.0).abs() < 1e-12);
        assert!(tilt.chart_reference().is_none());
    }

    #[test]
    fn profile_remaps_taper_from_a_cited_example_chart() {
        // The 9° head angle at a requested 10° is an example entry, not a measured machine.
        let job = load(&tilt_job(
            "tilt-chart",
            r#", "tilt": { "lead_deg": 0, "taper_deg": 10, "chart": "example_taper_chart.json" }"#,
            "",
            Some(&example_taper_chart()),
        ))
        .expect("chart");
        let tilt = job.operations()[0].tilt().expect("tilt");
        assert!((tilt.requested_taper_deg() - 10.0).abs() < 1e-12);
        assert!((tilt.head_taper_deg() - 9.0).abs() < 1e-12);
        assert!(tilt.chart_reference().expect("ref").contains("Example citation for tests only"));

        let mid = load(&tilt_job(
            "tilt-chart-mid",
            r#", "tilt": { "taper_deg": 15, "chart": "example_taper_chart.json" }"#,
            "",
            Some(&example_taper_chart()),
        ))
        .expect("mid");
        assert!((mid.operations()[0].tilt().expect("tilt").head_taper_deg() - 13.5).abs() < 1e-12);
    }

    #[test]
    fn profile_rejects_an_uncited_or_out_of_table_chart() {
        let no_ref = r#"{ "taper": [{ "requested_deg": 0, "head_deg": 0 }, { "requested_deg": 10, "head_deg": 9 }] }"#;
        let err = load(&tilt_job("tilt-noref", r#", "tilt": { "taper_deg": 5, "chart": "example_taper_chart.json" }"#, "", Some(no_ref)))
            .expect_err("noref");
        assert!(invalid_detail(&err).contains("needs a citation in `reference`"), "{err}");

        let empty_ref = r#"{ "reference": "  ", "taper": [{ "requested_deg": 0, "head_deg": 0 }, { "requested_deg": 10, "head_deg": 9 }] }"#;
        let err = load(&tilt_job("tilt-emptyref", r#", "tilt": { "taper_deg": 5, "chart": "example_taper_chart.json" }"#, "", Some(empty_ref)))
            .expect_err("emptyref");
        assert!(invalid_detail(&err).contains("needs a citation in `reference`"), "{err}");

        let err = load(&tilt_job(
            "tilt-outside",
            r#", "tilt": { "taper_deg": 25, "chart": "example_taper_chart.json" }"#,
            "",
            Some(&example_taper_chart()),
        ))
        .expect_err("outside");
        assert!(invalid_detail(&err).contains("outside the cited table"), "{err}");
    }

    #[test]
    fn profile_rejects_invalid_tilt() {
        let err = load(&write_job("tilt-nokin", &kerf_profile_text(r#""kerf":1.0"#, r#", "tilt": { "taper_deg": 10 }"#))).expect_err("nokin");
        assert!(invalid_detail(&err).contains("tilt needs a kinematics file"), "{err}");

        let mill = kerf_profile_text(r#""diameter":6"#, r#", "tilt": { "taper_deg": 10 }"#).replacen(
            r#""units":"mm""#,
            r#""units":"mm","kinematics":"gantry_head_ab.kin.json""#,
            1,
        );
        let path = write_job("tilt-mill", &mill);
        write_beside(&path, "gantry_head_ab.kin.json", &gantry_kinematics());
        let err = load(&path).expect_err("mill");
        assert!(invalid_detail(&err).contains("tilt is only valid on a kerf tool"), "{err}");

        let empty = kerf_profile_text(r#""kerf":1.0"#, r#", "tilt": {}"#).replacen(
            r#""units":"mm""#,
            r#""units":"mm","kinematics":"gantry_head_ab.kin.json""#,
            1,
        );
        let path = write_job("tilt-empty", &empty);
        write_beside(&path, "gantry_head_ab.kin.json", &gantry_kinematics());
        let err = load(&path).expect_err("empty");
        assert!(invalid_detail(&err).contains("tilt needs lead_deg or taper_deg"), "{err}");
    }
}

#[cfg(test)]
#[path = "jobfile/tool_shape_tests.rs"]
mod tool_shape_tests;

#[cfg(test)]
#[path = "jobfile/placement_tests.rs"]
mod placement_tests;
