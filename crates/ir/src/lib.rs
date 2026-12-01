//! Machine-neutral toolpath intermediate representation.
//!
//! A [`Document`] is JSON tagged [`FORMAT_TAG`]. It holds two levels:
//! - **Tool space** (cutter location): tool tip position and tool axis direction in the part frame.
//! - **Axis space**: joint targets for one machine of up to [`MAX_AXES`] axes, grouped into channels.
//!
//! Units are millimetres, radians and seconds. Feeds are millimetres per minute. Motion keeps
//! lines, arcs and helices. Process timing from `campanion-path` is stored on the process
//! parameters and, when a path is converted, expanded into process events and dwells in that order.
//! [`write_ngc`] prints a program as generic RS274/NGC text for tests. It is not a machine post.
//! The text ends with `M30`, or with `M2` when [`NgcOptions`] says so.
//!
//! # Rotary axis
//!
//! A program may name a 4th-axis setup ([`RotarySetup`]): A about part X or B about part Y, a
//! point on that axis, a direction sign, and optional travel limits in degrees. A [`Pose`] may
//! then carry a machine A/B angle in degrees (the value may exceed 360 for multi-turn motion).
//! Poses without an angle stay 3-axis. Helpers rotate part-frame geometry into the machine frame
//! and recover an index angle that turns a tool axis onto machine +Z. [`wrap_point`] maps a flat
//! `(u, v, w)` coordinate on a [`Cylinder`] into that frame; [`wrap_polyline`] splits the flat
//! path so each chord stays within tolerance. Surface feed is the flat-frame length. The IR does
//! not encode a particular controller.
//!
//! # Turning
//!
//! A program may name a lathe setup ([`TurningSetup`]) instead of a rotary table. The two cannot
//! be combined yet. Turning toolpaths stay ordinary [`ClPath`]s whose poses are in the part frame.
//! Z is the spindle axis, positive away from the chuck toward the tailstock and the tool. X is a
//! radius in millimetres, never a diameter. Y is 0 for XZ work. While face interpolation is on, Y
//! is Cartesian on the face; while cylinder interpolation is on, Y is the distance unrolled at
//! the mapping radius. A head that carries Y may also leave that plane while its C axis is
//! engaged and the pose names a fixed C angle. Diameter mode is a post setting
//! only; the IR never stores diameters in X. The pose axis is not interpreted for ordinary XZ
//! turning moves. Turning code passes [`Vec3::Z`] because a pose requires a unit axis. A tilting-B-head
//! toolpath replaces that axis with `(cos B, 0, sin B)` and records the angle on [`Event::HeadIndex`].
//! A single-point
//! thread is [`ClMotion::Thread`]: a straight move whose `lead` is millimetres per spindle
//! revolution. It is valid only when the program has a turning setup.
//!
//! Spindles are named (`main`, and further names such as `sub`). Each has its own optional C axis and a
//! work-zero offset along Z. A head, a turret or a tilting B head, carries X and Z and optionally Y
//! and B. Every turning toolpath has a binding that names its spindle, head and channel. An M10
//! lathe uses one spindle `main`, one head `turret1` and channel 0. Live tooling, Y, B and a
//! second spindle fit in these types: spindles and heads are lists, and the extra axes and flags
//! are optional fields. In a turning program [`Pose::rotary`] is the C angle in degrees (finite,
//! absolute value at most 99999). [`Event::CAxis`] engages that spindle as a positioning axis,
//! [`Event::SpindleBrake`] clamps it, [`Event::SpindleOrient`] turns it to an angle, and
//! [`Event::LiveToolOn`] starts the driven tool.
//! [`Event::ChuckClamp`], [`Event::SpindleSync`], [`Event::SpindleRun`] and [`Event::SpindleMove`]
//! transfer a part: chuck, synchronise, run either spindle, and move a spindle housing. A live-tool
//! event does not require a turning setup. Bar and tube stock runs from the finished front face at
//! Z = 0 back to Z = -length. Facing allowance comes from the operation, not from the stock value.
//! The IR stores the finished section on the turning setup when one is recorded.
//!
//! # Kinematics
//!
//! [`Kinematics`] names one or two rotary joints and a spindle direction. A program may store a
//! [`FiveAxisSetup`]: that model plus a [`SolutionPolicy`]. The setup cannot be combined with a
//! rotary table. Angles are degrees. [`Kinematics::forward`] maps a joint position and a tool
//! length to a tool tip and axis in the part frame. [`Kinematics::inverse`] lists joint solutions
//! for a pose, and [`Kinematics::choose`] picks one. [`SolutionPolicy::choice`] builds the
//! [`Choice`] that `choose` takes. A pose on a five-axis program keeps its part-frame tool axis
//! and has no rotary angle.
//!
//! # Continuous five-axis
//!
//! A [`ClPath`] may set [`ClPath::continuous`]. The default is false, and the flag is omitted
//! from JSON when it is false, so older files load unchanged. [`ClPath::laser_fill`] is the
//! same kind of flag: only a laser vector fill sets it, and a file that omits it is not a fill.
//! On a continuous toolpath the
//! verifier rejects a feed whose tool axis changes by more than [`Program::max_axis_step_deg`]
//! (default 5°, allowed range `(0, 90]`). The default step is also omitted from JSON.
//! [`solve_path`] turns a list of tool poses into joint positions: it keeps the rotary branch,
//! unwinds angles so a joint does not jump by 360°, and reports the first pose that leaves a
//! travel limit or that no rotary solution can reach. A toolpath may set
//! [`ClPath::singular_cone_deg`] (default 1°, allowed range `(0, 10]`, omitted from JSON at
//! the default). Inside that cone of the singular direction, `solve_path` holds the primary
//! rotary and lets the secondary rotary take the tilt. [`subdivide_path`] inserts joint-space
//! samples so each segment stays within a chord tolerance and a tool-axis tolerance.

//! Tools may carry an optional [`ToolShape`], tagged by `type`: `flat`, `ball`, `bull`
//! (`corner_radius` in millimetres), or `v_bit` (`angle` in radians and `tip_diameter` in
//! millimetres). A shape needs a diameter tool without kerf. Absence means unknown, so old
//! IR loads and serializes without adding a shape. Shape metadata does not imply that a
//! mesh verifier supports every profile.

#![deny(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::unimplemented, clippy::todo, clippy::unreachable)]

mod check;
mod convert;
mod fff_verify;
mod fff_wave;
mod geom;
mod kinematics;
mod machine;
mod motion;
mod ngc;
mod process;
mod program;
mod rotary;
mod schema;
mod spindle;
mod tool_shape;
mod turning;
mod verify;
mod wrap;

pub use convert::Import;
pub use fff_verify::{FffIssue, FffReport, FffVerifyOptions, verify_fff};
pub use fff_wave::{FffWaveCheck, FffWaveTemp, WAVE_END_COMMENT, WAVE_FRONT_COMMENT, WAVE_START_COMMENT, WaveIssue, wave_park_z};
pub use geom::{ArcSense, Plane, Pose, Vec3};
pub use kinematics::{
    Carrier, Choice, DEFAULT_SINGULAR_CONE_DEG, FiveAxisSetup, Joints, Kinematics, LinkSolid, MAX_MODEL_LINKS, MachineLink, MachineModel, Rigid,
    RotaryJoint, SolutionPolicy, ToolPose, solve_path, subdivide_path,
};
pub use machine::{Axis, AxisIndex, AxisKind, AxisLetter, AxisLimits, AxisName, Channel, KinematicNode, Machine};
pub use motion::{AxisBlock, AxisMotion, AxisTarget, ChannelProgram, ClBlock, ClMotion, ClPath, CompensationMode, Feeds, MoveRole, ProfileTab};
pub use ngc::{NgcOptions, ProgramEnd, write_ngc, write_ngc_with};
pub use process::{
    AssemblySegment, CoolantMode, CutterSense, Event, Heater, LiveDirection, ParamValue, PrintFeature, ProcessKind, ProcessParams, Tool, ToolAssembly,
};
pub use program::{DEFAULT_MAX_AXIS_STEP_DEG, Document, Fixture, FixtureBox, Program, SyncPoint};
pub use rotary::{
    RotaryAxisKind, RotaryDirection, RotaryLimits, RotarySetup, index_angle_for_axis, machine_to_part, part_to_machine, rotate_point, rotate_vector,
    unwrap_angle,
};
pub use schema::json_schema;
pub use spindle::hold_spindle;
pub use tool_shape::ToolShape;
pub use turning::{Hand, Head, HeadAxis, Insert, InsertShape, Spindle, SpindleSpeed, TurnBinding, TurnInsert, TurnSection, TurnStock, TurningSetup};
pub use verify::{Bounds, Issue, RefKind, VerifyOptions, VerifyReport, verify, verify_with};
pub use wrap::{Cylinder, unwrap_pose, wrap_point, wrap_polyline};

/// Crate version from the package manifest.
pub const VERSION: &str = env!("CARGO_PKG_VERSION");

/// Identifier for the current on-disk / interchange IR format.
///
/// A program that uses no `/2` feature ([`Event::HeadChange`] or a head on
/// [`Event::ToolChange`]) is still written as [`FORMAT_TAG_V1`], so single-head documents keep
/// their bytes and older builds can read them.
pub const FORMAT_TAG: &str = "campanion-ir/2";

/// Tag of the first IR format. This build still reads it.
pub const FORMAT_TAG_V1: &str = "campanion-ir/1";

/// Tag of an extruder (FFF) program: a feed with `extrude_mm`, or a heater, fan, layer or
/// feature event. A program without those keeps the `/2` or `/1` tag.
pub const FORMAT_TAG_V3: &str = "campanion-ir/3";

/// Newest major version this build reads and writes.
pub const FORMAT_MAJOR: u32 = 3;

/// Oldest major version this build reads.
pub const MIN_FORMAT_MAJOR: u32 = 1;

/// Hard cap on joint/axis count.
///
/// The target is 13 axes and 16 is the hard cap matching common controller joint limits.
pub const MAX_AXES: usize = 16;

/// Hard cap on channels in one machine.
pub const MAX_CHANNELS: usize = 16;

/// How many named axis letters exist before extras are indexed.
///
/// The letters are X Y Z A B C U V W, in that order.
pub const AXIS_LETTER_COUNT: usize = 9;

/// Result type for IR operations.
pub type Result<T> = std::result::Result<T, IrError>;

/// Errors from IR encode/decode and validation.
#[derive(Debug, thiserror::Error, PartialEq, Eq)]
pub enum IrError {
    /// The requested operation is not supported yet.
    #[error("not supported yet: {0}")]
    NotSupported(String),
    /// The caller supplied invalid input.
    #[error("invalid input: {0}")]
    InvalidInput(String),
    /// `format` names this family but the major version is not [`FORMAT_MAJOR`].
    #[error("unsupported IR major version {found}; this build reads majors 1 to {supported}")]
    UnsupportedVersion {
        /// Major version parsed from the document tag.
        found: u32,
        /// Major version this build accepts.
        supported: u32,
    },
    /// `format` is missing the `campanion-ir/` prefix or is otherwise not a version tag.
    #[error("unrecognised format tag `{0}`")]
    UnknownFormat(String),
    /// JSON parse or encode failed.
    #[error("json: {0}")]
    Json(String),
    /// A path operation failed while converting into the IR.
    #[error(transparent)]
    Path(#[from] campanion_path::PathError),
}

/// Accept majors [`MIN_FORMAT_MAJOR`] to [`FORMAT_MAJOR`] and their minor tags (`campanion-ir/1.2`).
///
/// A different major is [`IrError::UnsupportedVersion`]. Anything that is not a
/// `campanion-ir/<major>` tag is [`IrError::UnknownFormat`].
pub fn check_format(tag: &str) -> Result<()> {
    let Some(rest) = tag.strip_prefix("campanion-ir/") else {
        return Err(IrError::UnknownFormat(tag.to_string()));
    };
    let (major_token, minor) = match rest.split_once('.') {
        Some((major, minor)) => (major, Some(minor)),
        None => (rest, None),
    };
    let Some(major) = parse_major(major_token) else {
        return Err(IrError::UnknownFormat(tag.to_string()));
    };
    if !(MIN_FORMAT_MAJOR..=FORMAT_MAJOR).contains(&major) {
        return Err(IrError::UnsupportedVersion { found: major, supported: FORMAT_MAJOR });
    }
    if let Some(minor) = minor
        && !valid_minor(minor)
    {
        return Err(IrError::UnknownFormat(tag.to_string()));
    }
    Ok(())
}

/// Major version of a tag that [`check_format`] accepted.
pub(crate) fn format_major(tag: &str) -> Option<u32> {
    let rest = tag.strip_prefix("campanion-ir/")?;
    parse_major(rest.split_once('.').map_or(rest, |(major, _)| major))
}

fn parse_major(token: &str) -> Option<u32> {
    if token.is_empty() || !token.bytes().all(|byte| byte.is_ascii_digit()) {
        return None;
    }
    if token.len() > 1 && token.starts_with('0') {
        return None;
    }
    token.parse().ok()
}

fn valid_minor(minor: &str) -> bool {
    if minor.is_empty() || minor.starts_with('.') || minor.ends_with('.') || minor.contains("..") {
        return false;
    }
    minor.bytes().all(|byte| byte.is_ascii_digit() || byte == b'.')
}

#[cfg(test)]
mod kinematics_path_tests;
#[cfg(test)]
mod kinematics_tests;

#[cfg(test)]
mod tests;

#[cfg(test)]
mod turning_tests;
