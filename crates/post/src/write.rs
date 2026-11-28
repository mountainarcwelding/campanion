//! Write cutter-location programs as RS274/NGC text.
//!
//! A pose with a rotary angle is written in the machine frame. `X` `Y` `Z` are
//! [`campanion_ir::part_to_machine`] of the pose, and the A or B word is the continuous angle
//! stored on the IR. Feeds for those moves are described in the post crate README: inverse time
//! uses the straight-line distance between the part-frame tips.
//!
//! A continuous five-axis toolpath on a post with `five_axis.continuous` is solved with
//! [`campanion_ir::solve_path`] and [`campanion_ir::subdivide_path`]. Without TCP, written `X` `Y`
//! `Z` are the gauge point (tool length 0). With `tcp`, `X` `Y` `Z` are the part-frame tool tip
//! and the rotary words still come from that solution. Feeds are inverse time.
//!
//! A turning program is written in the part frame. X is a radius until the lathe block asks for
//! diameters. Y is a modal word and is never doubled when the post has `y_axis`; otherwise Y is
//! omitted, except during face and cylinder interpolation. While the C axis is engaged, `G0` and
//! `G1` append that letter after Z. ZX arcs do not carry a C word. A Y move may not share a block
//! with a C word. Arc offsets stay in the radius frame: `I` along X, `J` along Y, `K` along Z.
//! Face interpolation writes Cartesian X Y Z (and XY arcs). Cylinder interpolation writes X Y Z
//! with Y unrolled (and YZ arcs). Without those post blocks the same poses are split into X and C.
//! When `lathe.c_feed` is `inverse_time`, a `G1`, `G2` or `G3` that changes C is `G93` with
//! `F = 1 / minutes` from the part-frame cut length. The next move that does not change C returns
//! to `lathe.feed_mode` (`G94` when that word is empty).

use campanion_ir::{
    Carrier, Choice, ClBlock, ClMotion, ClPath, CompensationMode, CoolantMode, Event, FiveAxisSetup, Joints, LiveDirection, Plane, Pose, ProcessKind,
    ProcessParams, Program, RotaryAxisKind, RotarySetup, SpindleSpeed, ToolPose, TurningSetup, Vec3, part_to_machine, solve_path, subdivide_path,
};

use crate::def::{
    ArcMode, FiveAxisContinuous, FiveAxisMode, HEAD_CHANGE_BEGIN, HEAD_CHANGE_END, PostDef, ProcessWords, RotaryFeedMode, TcpContinuous,
    TcpRapidRotary,
};
use crate::error::{Result, invalid, unsupported};
use crate::fmt::{format_dim, format_fixed, xy_text_eq};
use crate::geom::{self, Xyz};
use crate::headchange::HeadChangeSetup;
use crate::interp::{self, PolarCurve, PolarFrame, PolarTarget};
use crate::rotary::{self, angles_equal};
use crate::toolchange::{ToolChangeSetup, ToolLength};

/// Controls how a [`PostDef`] writes arcs.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PostOptions {
    /// Chord error, in millimetres, when an arc or helix is written as lines.
    pub arc_tolerance: f64,
}

/// Write `program` with `post`.
///
/// Only cutter-location toolpaths are written. A channel program returns
/// [`crate::PostError::NotSupported`]. The string ends with a newline.
pub fn post_program(program: &Program, post: &PostDef, options: &PostOptions) -> Result<String> {
    post_program_with(program, post, options, &ToolChangeSetup::default())
}

/// Write `program` with `post` and the machine's tool-change values.
///
/// On a post with `tool_change_sequence`, each tool change retracts in machine coordinates to
/// `change.retract_z` (machine Z0 when unset), changes the tool, probes its length when
/// `change.length` is a probe, applies the length offset, and splits the next rapid into X Y,
/// then Z. A post without that block refuses a non-default `change` at the first tool change.
pub fn post_program_with(program: &Program, post: &PostDef, options: &PostOptions, change: &ToolChangeSetup) -> Result<String> {
    post_inner(program, post, options, change, &DEFAULT_HEADS, false)
}

/// Everything from the machine profile and job that a post needs beyond the program.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PostSetup {
    /// Safe tool-change values.
    pub change: ToolChangeSetup,
    /// Head-change values, by head id.
    pub heads: HeadChangeSetup,
    /// Write [`GENERIC_OUTPUT_NOTICE`] right after the header: the job has no machine profile.
    pub generic: bool,
}

/// Comment lines written right after the header of a program posted without a machine profile.
/// They carry no sequence number, so the rest of the program keeps its numbers.
pub const GENERIC_OUTPUT_NOTICE: [&str; 3] =
    ["GENERIC OUTPUT: no machine profile.", "Not checked against any machine.", "Review before running. Use at operator's discretion."];

/// [`post_program_with`] plus head changes and the generic-output notice.
///
/// A [`campanion_ir::Event::HeadChange`] needs a post with `head_change` and a
/// [`crate::HeadSetup`] with offset lines for the incoming head; otherwise it is refused.
/// With `setup.generic`, [`GENERIC_OUTPUT_NOTICE`] is written as comments right after the header.
pub fn post_program_setup(program: &Program, post: &PostDef, options: &PostOptions, setup: &PostSetup) -> Result<String> {
    post_inner(program, post, options, &setup.change, &setup.heads, setup.generic)
}

fn post_inner(
    program: &Program,
    post: &PostDef,
    options: &PostOptions,
    change: &ToolChangeSetup,
    heads: &HeadChangeSetup,
    generic: bool,
) -> Result<String> {
    change.check()?;
    if program
        .toolpaths()
        .iter()
        .any(|path| path.blocks().iter().any(|block| matches!(block, ClBlock::Motion(motion) if motion.extrude_mm().is_some())))
    {
        return Err(unsupported("this is an extruder (FFF) program; post it with an FFF post such as marlin_fff or prusa_fff"));
    }
    heads.check()?;
    if !options.arc_tolerance.is_finite() || options.arc_tolerance < 0.0 {
        return Err(invalid("arc_tolerance must be finite and >= 0"));
    }
    if !program.channel_programs().is_empty() {
        return Err(unsupported("channel programs are not supported; only cutter-location toolpaths are posted"));
    }
    check_thread_support(program, post)?;
    check_lathe_program(program, post)?;
    check_rotary_program(program, post)?;
    check_continuous(program, post)?;
    check_tilted_plane(program, post)?;
    let sections = crate::balance::channel_sections(program, post)?;
    let mut writer = Writer::new(post, options, program.rotary().copied(), program.turning(), program.five_axis());
    writer.change = change;
    writer.heads = heads;
    writer.per_move_power = program_has_move_power(program);
    let name = sanitize(program.name().unwrap_or(""));
    let number = post.program_number.clone().unwrap_or_default();
    let header_vars = [("program_name", name.as_str()), ("program_number", number.as_str()), ("date-free!", "")];
    writer.templates("header", &post.header, &header_vars)?;
    if generic {
        writer.generic_notice()?;
    }
    writer.begin_lathe()?;
    if let Some(sections) = sections {
        writer.begin_channels();
        for section in sections {
            writer.reset_for_channel();
            writer.channel_mark(section.channel, false)?;
            for index in section.paths {
                let Some(path) = program.toolpaths().get(index) else {
                    return Err(invalid("toolpath index is out of range"));
                };
                let index = u32::try_from(index).map_err(|_| invalid("too many toolpaths"))?;
                writer.toolpath(index, path)?;
            }
            writer.channel_mark(section.channel, true)?;
        }
    } else {
        for (index, path) in program.toolpaths().iter().enumerate() {
            let index = u32::try_from(index).map_err(|_| invalid("too many toolpaths"))?;
            writer.toolpath(index, path)?;
        }
    }
    writer.stop_processes()?;
    writer.templates("footer", &post.footer, &header_vars)?;
    writer.finish_mill_turn()?;
    writer.deselect_sub_at_end()?;
    if writer.pending_bar_feed.is_some() {
        writer.write_bar_feed()?;
    } else {
        writer.lathe_home()?;
    }
    writer.finish_five_axis()?;
    writer.templates("program_end", &post.program_end, &header_vars)?;
    crate::units::validate_written(&writer.out, post)?;
    Ok(writer.out)
}

#[derive(Clone)]
struct Active {
    key: String,
    speed: String,
    power: String,
}

/// Where torch-height control sits relative to the pierce dwell and process off.
#[derive(Clone, Copy, PartialEq, Eq)]
enum ThcPhase {
    /// No process is waiting on a pierce.
    Idle,
    /// Process is on. The pierce dwell has not been written yet.
    AwaitDwell,
    /// Pierce dwell is written. The next feed move turns height control on.
    AwaitCut,
    /// Height control is on.
    On,
}

/// One linearized pose of a continuous toolpath.
#[derive(Clone, Copy)]
struct ContSample {
    pose: ToolPose,
    rapid: bool,
    feed: Option<f64>,
    move_index: u32,
}

enum ContItem<'a> {
    Sample(ContSample),
    Event(&'a Event),
}

/// One motion end as the writer emits it.
struct Posted {
    /// `X` `Y` `Z` on the block. Machine frame when the pose carries an angle.
    xyz: Xyz,
    /// Part-frame tip. Inverse-time length is the distance between these.
    part: Xyz,
    /// Continuous A/B angle from the IR, when this pose has one.
    angle: Option<f64>,
    /// C angle in degrees on a turning pose. Written only on `G0` and `G1` while engaged.
    c: Option<f64>,
    /// Tool axis. Lathe live milling picks the plane from this.
    axis: Vec3,
}

fn plain(end: Xyz) -> Posted {
    Posted { xyz: end, part: end, angle: None, c: None, axis: Vec3::Z }
}

/// Which milling plane a Y move is using. `None` on the writer means the turning plane.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum MillPlane {
    /// Axial tool, XY. `face_plane`.
    Face,
    /// Radial tool, YZ. `side_plane`.
    Side,
}

/// A straight move, or an arc whose plane decides whether it mills.
enum LatheKind {
    Line,
    Arc(Plane),
}

/// Active face or cylinder frame, and whether the post has a native block for it.
#[derive(Clone, Copy, PartialEq)]
enum CartMode {
    Off,
    Face { native: bool },
    Cylinder { radius: f64, native: bool },
}

struct Writer<'a> {
    post: &'a PostDef,
    options: &'a PostOptions,
    out: String,
    /// Last block's end, rounded to the digits that were written. The next `I` `J` `K` uses this.
    pos: Option<Xyz>,
    /// Last programmed point before rounding. Split arcs are sampled from this so they stay on the
    /// original curve; `pos` is only where the machine was told to be.
    exact: Option<Xyz>,
    /// Last part-frame tip. Equals [`Self::exact`] when the pose has no rotary angle.
    part_tip: Option<Xyz>,
    /// Last IR angle, degrees. `None` until a pose carries one.
    angle: Option<f64>,
    /// True after `CAxis` engage, until disengage.
    c_engaged: bool,
    /// Continuous C in degrees. Reset to 0 on engage (Haas `G28 H0.` unwinds). Face fallback
    /// unwraps against this so a sweep does not jump by more than 180°.
    c_continuous: Option<f64>,
    /// Formatted C word last written. Cleared on disengage so the next engage writes it again.
    c_modal: Option<String>,
    /// Face or cylinder interpolation. `Off` is ordinary XZ turning.
    cart: CartMode,
    /// After interpolation turns off, the next move rewrites X, Y and Z. C is rewritten when the pose has one.
    force_axes: bool,
    /// Segments emitted for the fallback move in progress.
    polar_count: u32,
    /// True after a spindle brake clamp, until release. C may not move while it is set.
    /// This is the main (C-axis) brake. The secondary caliper brake is [`Self::sub_brake_clamped`].
    brake_clamped: bool,
    /// True after a secondary-spindle brake clamp, until release. It does not block C.
    sub_brake_clamped: bool,
    /// True after a live-tool start, until stop.
    live_on: bool,
    /// True after a tailstock advance, until retract. Not cleared between channels: the quill stays advanced.
    tailstock_engaged: bool,
    /// True after a steady-rest clamp, until unclamp. Not cleared between channels: the jaws stay closed.
    steady_rest_clamped: bool,
    /// True once the live-tool feed mode has been considered for this program.
    live_feed_written: bool,
    /// Formatted Y word last written. `None` means centreline 0 has not been written.
    y_modal: Option<String>,
    /// Milling plane selected by a Y move. `None` means the turning plane is current.
    mill_plane: Option<MillPlane>,
    /// Modal inverse-time feed (`G93` on LinuxCNC). Units per minute is the default.
    inverse_time: bool,
    setup: Option<RotarySetup>,
    /// Turning setup when this program is a lathe program. X in [`Self::pos`] stays a radius.
    turning: Option<&'a TurningSetup>,
    /// Index of the toolpath currently being written. Bindings use this index.
    path_index: u32,
    /// Spindle the previous toolpath left active. Starts as `main`.
    active_spindle: String,
    plane: Option<Plane>,
    /// Last `G0` or `G1`, cleared by an arc so the next line is not modal.
    linear: Option<&'static str>,
    feed: Option<String>,
    /// True after `lathe.thread.feed_mode` until `lathe.feed_mode` is written again.
    thread_feed_on: bool,
    line_no: u32,
    on: Vec<Active>,
    /// Processes a per-cut post turned off before a rapid. Restored before the next feed.
    suspended: Vec<Active>,
    thc_phase: ThcPhase,
    last_speed: String,
    last_power: String,
    /// True when any feed in the program carries per-move power. Missing power is then an error,
    /// and a process-on without power writes S0 instead of filling full scale.
    per_move_power: bool,
    /// A missing process power has already been warned on stderr for this program.
    warned_missing_power: bool,
    /// Power for the motion currently being written. Cleared when that motion is done.
    pending_move_power: Option<f64>,
    /// Plane after [`Self::begin_lathe`]. Each channel restores it without writing it again.
    channel_plane: Option<Plane>,
    /// Inverse-time flag after [`Self::begin_lathe`].
    channel_inverse: bool,
    /// Sync events write the post's wait lines.
    multi_channel: bool,
    /// Current tilting-B-head angle, degrees. Starts at 0 and resets with each channel.
    b_deg: f64,
    /// Five-axis kinematics, when the program has them and this post writes 3+2.
    five: Option<&'a FiveAxisSetup>,
    /// Rotary angles last indexed, degrees, in kinematics order. Starts at `[0, 0]`.
    rotary_angles: [f64; 2],
    /// Part-frame tool axis last indexed. Starts at +Z.
    tool_axis: Vec3,
    /// Tool axis locked for the toolpath in progress.
    path_axis: Vec3,
    /// True after `five_axis.on` (possibly empty) until `five_axis.off`.
    frame_active: bool,
    /// The next motion is the first one after an index: rapid X Y, then rapid Z.
    split_next: bool,
    /// True after the first motion of a five-axis program has been indexed.
    five_started: bool,
    /// Latest tool id from the path or a tool-change event. TCP `{tool}` needs it.
    tool_id: Option<u32>,
    /// Bar-feed lengths to write after the home lines. `None` until a bar-feed event. Last event wins.
    /// Not cleared between channels: the feed is a program-end command.
    pending_bar_feed: Option<(Option<f64>, Option<f64>)>,
    /// Controller compensation to write before the first feed of this path.
    pending_cutter_comp: Option<CompensationMode>,
    /// True after `cutter_comp.left` or `right` has been written on this path.
    cutter_comp_on: bool,
    /// Machine values for `tool_change_sequence`.
    change: &'a ToolChangeSetup,
    /// Flood or mist that is on, so a tool change can turn it off and back on.
    coolant_on: Option<CoolantMode>,
    /// The next motion is the first after a safe tool change: rapid X Y at the retract height, then Z.
    after_change: bool,
    /// Write the user's spin-up dwell after the next spindle start.
    spin_up_pending: bool,
    /// Machine values for `head_change`.
    heads: &'a HeadChangeSetup,
}

static DEFAULT_HEADS: std::sync::LazyLock<HeadChangeSetup> = std::sync::LazyLock::new(HeadChangeSetup::default);

static DEFAULT_CHANGE: std::sync::LazyLock<ToolChangeSetup> = std::sync::LazyLock::new(ToolChangeSetup::default);

impl<'a> Writer<'a> {
    fn new(
        post: &'a PostDef,
        options: &'a PostOptions,
        setup: Option<RotarySetup>,
        turning: Option<&'a TurningSetup>,
        five: Option<&'a FiveAxisSetup>,
    ) -> Self {
        let plane = if post.planes { header_plane(&post.header) } else { header_plane(&post.header).or(Some(Plane::Xy)) };
        let inverse_time = header_inverse(post);
        Self {
            post,
            options,
            out: String::new(),
            pos: None,
            exact: None,
            part_tip: None,
            angle: None,
            c_engaged: false,
            c_continuous: None,
            brake_clamped: false,
            sub_brake_clamped: false,
            c_modal: None,
            cart: CartMode::Off,
            force_axes: false,
            polar_count: 0,
            live_on: false,
            tailstock_engaged: false,
            steady_rest_clamped: false,
            live_feed_written: false,
            y_modal: None,
            mill_plane: None,
            inverse_time,
            setup,
            turning,
            path_index: 0,
            active_spindle: "main".to_string(),
            plane,
            linear: None,
            feed: None,
            thread_feed_on: false,
            line_no: post.line_numbers.start,
            on: Vec::new(),
            suspended: Vec::new(),
            thc_phase: ThcPhase::Idle,
            last_speed: String::new(),
            last_power: "0".to_string(),
            per_move_power: false,
            warned_missing_power: false,
            pending_move_power: None,
            channel_plane: plane,
            channel_inverse: inverse_time,
            multi_channel: false,
            b_deg: 0.0,
            five: if post.five_axis.is_some() { five } else { None },
            rotary_angles: [0.0, 0.0],
            tool_axis: Vec3::Z,
            path_axis: Vec3::Z,
            frame_active: false,
            split_next: false,
            five_started: false,
            tool_id: None,
            pending_bar_feed: None,
            pending_cutter_comp: None,
            cutter_comp_on: false,
            change: &DEFAULT_CHANGE,
            coolant_on: None,
            after_change: false,
            spin_up_pending: false,
            heads: &DEFAULT_HEADS,
        }
    }

    /// Remember the preamble so each channel starts from it, and write syncs as wait lines.
    fn begin_channels(&mut self) {
        self.multi_channel = true;
        self.channel_plane = self.plane;
        self.channel_inverse = self.inverse_time;
    }

    /// Drop modal and position state. The output buffer and line numbers continue.
    fn reset_for_channel(&mut self) {
        self.pos = None;
        self.exact = None;
        self.part_tip = None;
        self.angle = None;
        self.c_engaged = false;
        self.c_continuous = None;
        self.c_modal = None;
        self.cart = CartMode::Off;
        self.force_axes = false;
        self.polar_count = 0;
        self.brake_clamped = false;
        self.sub_brake_clamped = false;
        self.live_on = false;
        self.live_feed_written = false;
        self.y_modal = None;
        self.mill_plane = None;
        self.inverse_time = self.channel_inverse;
        self.path_index = 0;
        self.active_spindle = "main".to_string();
        self.plane = self.channel_plane;
        self.linear = None;
        self.feed = None;
        self.thread_feed_on = false;
        self.on.clear();
        self.suspended.clear();
        self.thc_phase = ThcPhase::Idle;
        self.last_speed.clear();
        self.last_power = "0".to_string();
        self.pending_move_power = None;
        self.b_deg = 0.0;
    }

    /// `start` when `end` is false, otherwise `end`. `{channel}` is 1-based.
    fn channel_mark(&mut self, channel: u16, end: bool) -> Result<()> {
        let Some(channels) = self.post.lathe.as_ref().and_then(|lathe| lathe.channels.clone()) else {
            return Err(invalid("channel sections need a channels block"));
        };
        let label = u32::from(channel).saturating_add(1).to_string();
        if end {
            self.templates("lathe.channels.end", &channels.end, &[("date-free!", "")])
        } else {
            self.templates("lathe.channels.start", &channels.start, &[("channel", label.as_str()), ("date-free!", "")])
        }
    }

    /// `{code}` is `wait_base + id`.
    fn write_sync_wait(&mut self, id: u32) -> Result<()> {
        let Some(channels) = self.post.lathe.as_ref().and_then(|lathe| lathe.channels.clone()) else {
            return self.comment(&format!("sync {id}"));
        };
        let code = channels.wait_base.checked_add(id).ok_or_else(|| invalid("sync wait code overflows"))?;
        let code = code.to_string();
        self.templates("lathe.channels.wait", &channels.wait, &[("code", code.as_str()), ("date-free!", "")])
    }

    /// Diameter or radius mode, the ZX plane, and the feed-mode word. Once, after the header.
    fn begin_lathe(&mut self) -> Result<()> {
        if self.turning.is_none() {
            return Ok(());
        }
        let Some(lathe) = self.post.lathe.clone() else {
            return Ok(());
        };
        self.templates("lathe.mode_lines", &lathe.mode_lines, &[("date-free!", "")])?;
        let plane_line = lathe.plane.clone();
        self.templates("lathe.plane", &[plane_line], &[("date-free!", "")])?;
        if !lathe.feed_mode.is_empty() {
            let feed_mode = lathe.feed_mode.clone();
            self.templates("lathe.feed_mode", &[feed_mode], &[("date-free!", "")])?;
        }
        if let Some(plane) = header_plane(&[lathe.plane]) {
            self.plane = Some(plane);
        }
        Ok(())
    }

    fn lathe_home(&mut self) -> Result<()> {
        if self.turning.is_none() {
            return Ok(());
        }
        let Some(lathe) = self.post.lathe.clone() else {
            return Ok(());
        };
        // Home is a G0 that does not change C. Inverse time ends before that move.
        if !lathe.home.is_empty() {
            self.leave_lathe_inverse()?;
        }
        self.templates("lathe.home", &lathe.home, &[("date-free!", "")])
    }

    fn curve_start(&self) -> Result<Xyz> {
        self.exact.or(self.pos).ok_or_else(|| invalid("arc needs a prior position"))
    }

    fn toolpath(&mut self, index: u32, path: &ClPath) -> Result<()> {
        self.path_index = index;
        if let Some(id) = path.tool_id() {
            self.tool_id = Some(id);
        }
        self.sync_spindle()?;
        self.pending_cutter_comp = match path.compensation() {
            CompensationMode::ControllerLeft | CompensationMode::ControllerRight => {
                self.require_cutter_comp(path.compensation())?;
                Some(path.compensation())
            }
            CompensationMode::Computed | CompensationMode::Off => None,
        };
        self.cutter_comp_on = false;
        if let Some(name) = path.name() {
            self.comment(&format!("toolpath {}", sanitize(name)))?;
        }
        if path.continuous() {
            if self.pending_cutter_comp.is_some() {
                return Err(unsupported("controller compensation is not supported on a continuous toolpath"));
            }
            self.continuous_toolpath(index, path)?;
            self.restore_feed_mode()?;
            return Ok(());
        }
        let mut first_motion = true;
        for block in path.blocks() {
            match block {
                ClBlock::Motion(motion) => {
                    if self.five.is_some() {
                        self.prepare_indexed(index, motion, first_motion)?;
                    }
                    first_motion = false;
                    self.motion(motion)?;
                }
                ClBlock::Event(event) => self.event(event)?,
            }
        }
        self.end_cutter_comp()?;
        self.restore_feed_mode()?;
        Ok(())
    }

    /// Inverse kinematics for a continuous toolpath: linearise arcs, solve, subdivide, write G0/G1.
    fn continuous_toolpath(&mut self, index: u32, path: &ClPath) -> Result<()> {
        let spec = self.post.five_axis.as_ref().and_then(|five| five.continuous.clone()).ok_or_else(|| continuous_unsupported(self.post))?;
        if spec.tcp.is_some() {
            return self.tcp_continuous_toolpath(index, path, spec);
        }
        let setup = self.five.ok_or_else(|| invalid("program has a continuous toolpath but no kinematics"))?;
        self.cancel_work_frame()?;
        self.split_next = false;
        self.five_started = true;

        let mut items = Vec::new();
        let mut prev: Option<Pose> = None;
        let mut move_index = 0u32;
        for block in path.blocks() {
            match block {
                ClBlock::Event(event) => items.push(ContItem::Event(event)),
                ClBlock::Motion(motion) => {
                    let samples = self.linearise_continuous_motion(motion, prev, spec.chord_tol, move_index)?;
                    if let Some(last) = samples.last() {
                        prev = Some(pose_from_tool(last.pose)?);
                    }
                    for sample in samples {
                        items.push(ContItem::Sample(sample));
                    }
                    move_index = move_index.saturating_add(1);
                }
            }
        }

        let originals: Vec<ContSample> = items
            .iter()
            .filter_map(|item| match item {
                ContItem::Sample(sample) => Some(*sample),
                ContItem::Event(_) => None,
            })
            .collect();
        if originals.is_empty() {
            for item in items {
                if let ContItem::Event(event) = item {
                    self.event(event)?;
                }
            }
            return Ok(());
        }

        let poses: Vec<ToolPose> = originals.iter().map(|sample| sample.pose).collect();
        // Tool length is 0: the IR tool table has no gauge length, so the gauge point is the tip
        // (`docs/kinematics.md`, `solve_path`).
        let start = Joints { xyz: Vec3::ZERO, angles: self.rotary_angles };
        let joints = solve_path(setup, &poses, Some(start), path.singular_cone_deg()).map_err(|err| invalid(err.to_string()))?;
        let name = path.name().unwrap_or("");
        let (sub_poses, sub_joints) =
            subdivide_path(setup, name, &poses, &joints, spec.chord_tol, spec.axis_tol_deg).map_err(|err| invalid(err.to_string()))?;
        if sub_poses.len() != sub_joints.len() {
            return Err(invalid("subdivide_path returned poses and joints of different lengths"));
        }

        let mut sub_i = 0usize;
        let mut saw_feed = false;
        for item in items {
            match item {
                ContItem::Event(event) => self.event(event)?,
                ContItem::Sample(sample) => {
                    while sub_i < sub_poses.len() && sub_poses[sub_i] != sample.pose {
                        self.continuous_move(&spec, sub_poses[sub_i], sub_joints[sub_i], sample, index, &mut saw_feed)?;
                        sub_i += 1;
                    }
                    if sub_i >= sub_poses.len() || sub_poses[sub_i] != sample.pose {
                        return Err(invalid("continuous subdivision lost a pose"));
                    }
                    self.continuous_move(&spec, sub_poses[sub_i], sub_joints[sub_i], sample, index, &mut saw_feed)?;
                    sub_i += 1;
                }
            }
        }
        if saw_feed {
            self.emit_line(&spec.inverse_time_off)?;
            self.inverse_time = false;
            self.feed = None;
        }
        Ok(())
    }

    /// Cancel G254 (or the post's `off` lines) so continuous output runs in G54, not a work frame.
    fn cancel_work_frame(&mut self) -> Result<()> {
        if !self.frame_active {
            return Ok(());
        }
        let spec = self.post.five_axis.clone().ok_or_else(|| invalid("five axis output is missing"))?;
        self.templates("five_axis.off", &spec.off, &[("date-free!", "")])?;
        self.frame_active = false;
        Ok(())
    }

    fn linearise_continuous_motion(&self, motion: &ClMotion, prev: Option<Pose>, chord_tol: f64, move_index: u32) -> Result<Vec<ContSample>> {
        match motion {
            ClMotion::Rapid { to, .. } => Ok(vec![ContSample { pose: tool_pose(*to), rapid: true, feed: None, move_index }]),
            ClMotion::Linear { to, feed, .. } => Ok(vec![ContSample { pose: tool_pose(*to), rapid: false, feed: Some(*feed), move_index }]),
            ClMotion::Arc { to, plane, center, sense, feed, .. } => {
                let start = prev.ok_or_else(|| invalid("arc needs a prior position"))?;
                self.linearise_continuous_curve(start, *to, *plane, xyz(*center), *sense, None, *feed, chord_tol, move_index)
            }
            ClMotion::Helix { to, plane, center, sense, sweep, feed, .. } => {
                let start = prev.ok_or_else(|| invalid("arc needs a prior position"))?;
                self.linearise_continuous_curve(start, *to, *plane, xyz(*center), *sense, Some(*sweep), *feed, chord_tol, move_index)
            }
            ClMotion::Thread { .. } => Err(invalid("continuous toolpath does not support threading")),
        }
    }

    fn linearise_continuous_curve(
        &self,
        start: Pose,
        end: Pose,
        plane: Plane,
        center: Xyz,
        sense: campanion_ir::ArcSense,
        sweep: Option<f64>,
        feed: f64,
        chord_tol: f64,
        move_index: u32,
    ) -> Result<Vec<ContSample>> {
        let part_start = tip(start);
        let part_end = tip(end);
        let sweep = if let Some(sweep) = sweep {
            geom::same_radius(part_start, part_end, center, plane, 0.0)?;
            if !(sweep.is_finite() && sweep > 0.0) {
                return Err(invalid("helix sweep must be positive"));
            }
            if sweep > std::f64::consts::TAU * 10_000.0 {
                return Err(invalid("helix has more than 10000 turns"));
            }
            sweep
        } else {
            geom::arc_sweep(part_start, part_end, center, plane, sense, 0.0)?
        };
        let radius = geom::in_plane_len(plane, part_start, center);
        let segments = geom::chord_segments(sweep, radius, chord_tol)?;
        let mut out = Vec::with_capacity(segments as usize);
        for index in 1..=segments {
            let t = if index == segments { 1.0 } else { f64::from(index) / f64::from(segments) };
            let part = geom::point_at(part_start, part_end, center, plane, sense, sweep, t, true);
            let axis = slerp_tool_axis(start.axis(), end.axis(), t)?;
            let tip = Vec3::new(part[0], part[1], part[2]).map_err(|err| invalid(err.to_string()))?;
            out.push(ContSample { pose: ToolPose { tip, axis }, rapid: false, feed: Some(feed), move_index });
        }
        Ok(out)
    }

    fn continuous_move(
        &mut self,
        spec: &FiveAxisContinuous,
        pose: ToolPose,
        joints: Joints,
        sample: ContSample,
        path_index: u32,
        saw_feed: &mut bool,
    ) -> Result<()> {
        if self.per_cut() {
            if sample.rapid {
                self.suspend_processes()?;
            } else {
                self.resume_processes()?;
            }
        }
        let part = [pose.tip.x(), pose.tip.y(), pose.tip.z()];
        let machine = [joints.xyz.x(), joints.xyz.y(), joints.xyz.z()];
        let length = self.part_tip.map(|start| geom::dist3(start, part)).unwrap_or(0.0);
        let da0 = (joints.angles[0] - self.rotary_angles[0]).abs();
        let da1 = (joints.angles[1] - self.rotary_angles[1]).abs();
        let angle_change = da0.hypot(da1);
        let tcp = spec.tcp.as_ref();
        let rotary_rapid = sample.rapid && angle_change > 1e-9;
        if rotary_rapid && tcp.is_some_and(|tcp| tcp.rapid_rotary == TcpRapidRotary::Error) {
            return Err(invalid(format!("toolpath {path_index} move {}: TCP rapid changes a rotary", sample.move_index)));
        }
        // TCP skips a zero rapid too: the approach already sits on the first tip.
        let zero = length <= 1e-6 && angle_change <= 1e-9;
        if zero && (!sample.rapid || tcp.is_some()) {
            self.part_tip = Some(part);
            self.rotary_angles = joints.angles;
            self.tool_axis = pose.axis;
            return Ok(());
        }
        // A TCP rapid that changes a rotary stays in G93 and is written as G1 at rapid_feed.
        // A linear rapid stays G0 and carries no rotary word.
        let write_g0 = sample.rapid && !(tcp.is_some() && rotary_rapid);
        let mut feed = None;
        if !write_g0 {
            if !*saw_feed {
                self.emit_line(&spec.inverse_time_on)?;
                self.inverse_time = true;
                self.feed = None;
                *saw_feed = true;
            }
            let programmed = if rotary_rapid { tcp.map(|tcp| tcp.rapid_feed) } else { sample.feed };
            feed = Some(self.continuous_inverse_feed(length, angle_change, programmed, path_index, sample.move_index)?);
        }
        let code = if write_g0 { "G0" } else { "G1" };
        let mut words = Vec::new();
        if !(self.post.modal_motion && self.linear == Some(code)) {
            words.push(code.to_string());
        }
        let xyz = if tcp.is_some() { part } else { machine };
        let rounded = self.push_axes(&mut words, xyz)?;
        if !(write_g0 && tcp.is_some()) {
            let rotaries = self.rotary_words(joints.angles)?;
            for word in rotaries.split_whitespace() {
                words.push(word.to_string());
            }
        }
        self.push_feed(&mut words, feed, true)?;
        self.linear = Some(code);
        self.pos = Some(rounded);
        self.exact = Some(xyz);
        self.part_tip = Some(part);
        self.rotary_angles = joints.angles;
        self.tool_axis = pose.axis;
        self.force_axes = false;
        self.emit_words(&words)
    }

    fn continuous_inverse_feed(&self, length: f64, angle_change_deg: f64, feed: Option<f64>, path_index: u32, move_index: u32) -> Result<f64> {
        if length > 1e-6 {
            let feed = feed.ok_or_else(|| invalid(format!("toolpath {path_index} move {move_index}: rotary-only move needs a feed")))?;
            let value = rotary::inverse_minutes_feed(feed, length)?;
            if value.abs() <= 1.0e9 {
                return Ok(value);
            }
        }
        if angle_change_deg <= 1e-6 {
            return Err(invalid(format!("toolpath {path_index} move {move_index}: rotary-only move needs a feed")));
        }
        let Some(feed) = feed else {
            return Err(invalid(format!("toolpath {path_index} move {move_index}: rotary-only move needs a feed")));
        };
        if self.post.rotary.is_none() {
            return Err(invalid(format!("toolpath {path_index} move {move_index}: rotary-only move needs a feed")));
        }
        rotary::inverse_minutes_feed(feed, angle_change_deg)
    }

    /// TCP continuous toolpath. Events before the first motion run first, so a tool change's
    /// length offset is on before TCP (G43 cancels G234).
    fn tcp_continuous_toolpath(&mut self, index: u32, path: &ClPath, spec: FiveAxisContinuous) -> Result<()> {
        let tcp = spec.tcp.clone().ok_or_else(|| invalid("tcp output is missing"))?;
        let setup = self.five.ok_or_else(|| invalid("program has a continuous toolpath but no kinematics"))?;
        self.split_next = false;
        self.five_started = true;

        let mut items = Vec::new();
        let mut prev: Option<Pose> = None;
        let mut move_index = 0u32;
        for block in path.blocks() {
            match block {
                ClBlock::Event(event) => items.push(ContItem::Event(event)),
                ClBlock::Motion(motion) => {
                    let samples = self.linearise_continuous_motion(motion, prev, spec.chord_tol, move_index)?;
                    if let Some(last) = samples.last() {
                        prev = Some(pose_from_tool(last.pose)?);
                    }
                    for sample in samples {
                        items.push(ContItem::Sample(sample));
                    }
                    move_index = move_index.saturating_add(1);
                }
            }
        }

        let originals: Vec<ContSample> = items
            .iter()
            .filter_map(|item| match item {
                ContItem::Sample(sample) => Some(*sample),
                ContItem::Event(_) => None,
            })
            .collect();
        if originals.is_empty() {
            for item in items {
                if let ContItem::Event(event) = item {
                    self.event(event)?;
                }
            }
            return Ok(());
        }

        let poses: Vec<ToolPose> = originals.iter().map(|sample| sample.pose).collect();
        // Solve from the commanded zero, not the previous toolpath. TCP indexes the rotaries
        // to 0 before the first move, and the branch has to match that.
        let start = Joints { xyz: Vec3::ZERO, angles: [0.0, 0.0] };
        let joints = solve_path(setup, &poses, Some(start), path.singular_cone_deg()).map_err(|err| invalid(err.to_string()))?;
        let name = path.name().unwrap_or("");
        let subdivided = subdivide_tcp(setup, name, &poses, &joints, spec.chord_tol, spec.axis_tol_deg)?;

        let approach = originals[0].pose.tip;
        let mut sub_i = 0usize;
        let mut saw_feed = false;
        let mut begun = false;
        for item in items {
            match item {
                ContItem::Event(event) => self.event(event)?,
                ContItem::Sample(sample) => {
                    if !begun {
                        self.begin_tcp(&tcp, approach)?;
                        begun = true;
                    }
                    while sub_i < subdivided.len() && !subdivided[sub_i].original {
                        let point = subdivided[sub_i];
                        self.continuous_move(&spec, point.pose, point.joints, sample, index, &mut saw_feed)?;
                        sub_i += 1;
                    }
                    if sub_i >= subdivided.len() || subdivided[sub_i].pose != sample.pose {
                        return Err(invalid("continuous subdivision lost a pose"));
                    }
                    let point = subdivided[sub_i];
                    self.continuous_move(&spec, point.pose, point.joints, sample, index, &mut saw_feed)?;
                    sub_i += 1;
                }
            }
        }
        if sub_i != subdivided.len() {
            return Err(invalid("continuous subdivision lost a pose"));
        }
        if saw_feed {
            self.emit_line(&spec.inverse_time_off)?;
            self.inverse_time = false;
            self.feed = None;
        }
        if begun {
            self.end_tcp(&tcp)?;
        }
        Ok(())
    }

    /// Cancel the work frame, retract, zero the rotaries, turn TCP on, then rapid to the first tip.
    ///
    /// The rapid is X and Y, then Z of that tip. The post has no separate clearance, so that Z is
    /// the retract height in the work frame. Rotaries stay at 0 through both rapids.
    fn begin_tcp(&mut self, tcp: &TcpContinuous, tip: Vec3) -> Result<()> {
        self.cancel_work_frame()?;
        let five = self.post.five_axis.clone().ok_or_else(|| invalid("five axis output is missing"))?;
        self.templates("five_axis.retract", &five.retract, &[("date-free!", "")])?;
        self.rotary_angles = [0.0, 0.0];
        self.tool_axis = Vec3::Z;
        let words = self.rotary_words([0.0, 0.0])?;
        self.templates("five_axis.index", &five.index, &[("rotaries", words.as_str()), ("date-free!", "")])?;
        let tool = self.tool_token(tcp)?;
        self.templates("five_axis.continuous.tcp.on", &tcp.on, &[("tool", tool.as_str()), ("program_name", ""), ("date-free!", "")])?;
        let part = [tip.x(), tip.y(), tip.z()];
        self.rapid_xy_then_z(Posted { xyz: part, part, angle: None, c: None, axis: Vec3::Z })
    }

    /// `off`, then `restore_length`, before any later non-TCP motion.
    fn end_tcp(&mut self, tcp: &TcpContinuous) -> Result<()> {
        let tool = self.tool_token(tcp)?;
        let vars = [("tool", tool.as_str()), ("program_name", ""), ("date-free!", "")];
        self.templates("five_axis.continuous.tcp.off", &tcp.off, &vars)?;
        self.templates("five_axis.continuous.tcp.restore_length", &tcp.restore_length, &vars)
    }

    /// Tool number for the TCP hooks. A hook that names `{tool}` needs a known tool: on Haas,
    /// `G234 H0` would run TCPC with no length offset and put the tip a tool length away.
    fn tool_token(&self, tcp: &TcpContinuous) -> Result<String> {
        match self.tool_id {
            Some(id) => Ok(id.to_string()),
            None => {
                let named = tcp.on.iter().chain(&tcp.off).chain(&tcp.restore_length).any(|line| line.contains("{tool}"));
                if named { Err(invalid("TCP output needs a tool number for {tool}, but the toolpath has no tool")) } else { Ok(String::new()) }
            }
        }
    }

    /// Index when this is the first five-axis toolpath, the frame is off, or the tool axis changed.
    ///
    /// Continuous output cancels the frame and leaves the rotaries tilted. A later indexed
    /// toolpath on that same axis still needs `index` and `on`, or the cut is written in the
    /// part frame while the table stays rotated. Every later pose in the toolpath must keep
    /// that axis. 3+2 positions the rotaries, then cuts.
    fn prepare_indexed(&mut self, index: u32, motion: &ClMotion, first: bool) -> Result<()> {
        let pose = motion_pose(motion);
        if first {
            if !self.frame_active || !self.five_started || axis_apart(pose.axis(), self.tool_axis) {
                self.index_to(Some(pose), true)?;
            }
            self.five_started = true;
            self.path_axis = pose.axis();
        } else if axis_apart(pose.axis(), self.path_axis) {
            return Err(invalid(format!("toolpath {index} changes tool axis inside a 3+2 move")));
        }
        Ok(())
    }

    /// `off` (when a frame is active), `retract`, `index`, then `on` when `approach` is set.
    ///
    /// `pose` is the part-frame tip and axis to solve. `None` indexes every rotary back to 0.
    fn index_to(&mut self, pose: Option<Pose>, approach: bool) -> Result<()> {
        let spec = self.post.five_axis.clone().ok_or_else(|| invalid("five axis output is missing"))?;
        if self.frame_active {
            self.templates("five_axis.off", &spec.off, &[("date-free!", "")])?;
        }
        self.templates("five_axis.retract", &spec.retract, &[("date-free!", "")])?;
        let angles = if let Some(pose) = pose {
            let setup = self.five.ok_or_else(|| invalid("program has tilted tool axes but no kinematics"))?;
            let tool = ToolPose { tip: pose.tip(), axis: pose.axis() };
            let joints = setup.kinematics.choose(&tool, 0.0, setup.policy.choice(self.rotary_angles)).map_err(|err| invalid(err.to_string()))?;
            self.tool_axis = pose.axis();
            joints.angles
        } else {
            self.tool_axis = Vec3::Z;
            [0.0, 0.0]
        };
        self.rotary_angles = angles;
        let words = self.rotary_words(angles)?;
        self.templates("five_axis.index", &spec.index, &[("rotaries", words.as_str()), ("date-free!", "")])?;
        if approach {
            self.templates("five_axis.on", &spec.on, &[("date-free!", "")])?;
        }
        self.frame_active = approach;
        self.split_next = approach;
        Ok(())
    }

    /// Cancel an active frame, retract, and index the rotaries to zero before program end.
    fn finish_five_axis(&mut self) -> Result<()> {
        if !self.frame_active {
            return Ok(());
        }
        self.index_to(None, false)
    }

    /// `{rotaries}` in kinematics order, for example `B30. C45.`.
    fn rotary_words(&self, angles: [f64; 2]) -> Result<String> {
        let setup = self.five.ok_or_else(|| invalid("program has tilted tool axes but no kinematics"))?;
        let spec = self.post.five_axis.as_ref().ok_or_else(|| invalid("five axis output is missing"))?;
        let mut words = Vec::new();
        for (index, joint) in setup.kinematics.rotaries.iter().enumerate() {
            let angle = angle_at(angles, index);
            let text = self.format_axis(angle, spec.decimals)?;
            words.push(format!("{}{text}", joint.letter));
        }
        Ok(words.join(" "))
    }

    /// Written XYZ while a 3+2 frame is active.
    ///
    /// Work mode is `R_table(angles) * tip` about the origin, pivots ignored. Machine mode is the
    /// gauge point from [`Kinematics::choose`](campanion_ir::Kinematics::choose) at tool length 0.
    fn frame_xyz(&self, tip: Vec3) -> Result<Xyz> {
        let spec = self.post.five_axis.as_ref().ok_or_else(|| invalid("five axis output is missing"))?;
        let setup = self.five.ok_or_else(|| invalid("program has tilted tool axes but no kinematics"))?;
        match spec.mode {
            FiveAxisMode::Work => {
                let point = table_about_origin(&setup.kinematics, self.rotary_angles, tip);
                Ok([point.x(), point.y(), point.z()])
            }
            FiveAxisMode::Machine => {
                let tool = ToolPose { tip, axis: self.tool_axis };
                let joints = setup.kinematics.choose(&tool, 0.0, Choice::Nearest(self.rotary_angles)).map_err(|err| invalid(err.to_string()))?;
                Ok([joints.xyz.x(), joints.xyz.y(), joints.xyz.z()])
            }
        }
    }

    /// Image of a part-frame offset under the active frame's linear map.
    fn frame_offset(&self, origin: Vec3, offset: Vec3) -> Result<Vec3> {
        let base = vec3_of(self.frame_xyz(origin)?)?;
        let shifted = Vec3::new(origin.x() + offset.x(), origin.y() + offset.y(), origin.z() + offset.z()).map_err(|err| invalid(err.to_string()))?;
        let image = vec3_of(self.frame_xyz(shifted)?)?;
        Vec3::new(image.x() - base.x(), image.y() - base.y(), image.z() - base.z()).map_err(|err| invalid(err.to_string()))
    }

    fn motion(&mut self, motion: &ClMotion) -> Result<()> {
        if !matches!(motion, ClMotion::Rapid { .. }) {
            self.ensure_cutter_comp()?;
        }
        self.pending_move_power = motion.power();
        let result = self.write_motion(motion);
        self.pending_move_power = None;
        result
    }

    fn write_motion(&mut self, motion: &ClMotion) -> Result<()> {
        if self.per_cut() {
            if matches!(motion, ClMotion::Rapid { .. }) {
                self.suspend_processes()?;
            } else {
                self.resume_processes()?;
            }
        }
        if self.split_next {
            self.split_next = false;
            let posted = self.posted_end(motion_pose(motion))?;
            return self.rapid_xy_then_z(posted);
        }
        if self.after_change {
            self.after_change = false;
            let ClMotion::Rapid { to, feed } = motion else {
                return Err(invalid("the first move after a tool change must be a rapid, so the tool can travel at the retract height"));
            };
            return self.rapid_after_change(*to, *feed);
        }
        if !matches!(self.cart, CartMode::Off) && matches!(motion, ClMotion::Thread { .. }) {
            return Err(invalid("thread move during interpolation"));
        }
        // Rapids stay in the thread feed mode. G0 has no feed word.
        if matches!(motion, ClMotion::Linear { .. } | ClMotion::Arc { .. } | ClMotion::Helix { .. }) {
            self.restore_feed_mode()?;
        }
        if self.interp_fallback() {
            return self.fallback_motion(motion);
        }
        if self.face_active() {
            self.reject_centre_motion(motion)?;
        }
        match motion {
            ClMotion::Rapid { to, feed } => self.linear_move("G0", self.posted_end(*to)?, *feed),
            ClMotion::Linear { to, feed, .. } => {
                self.thc_before_cut()?;
                self.linear_move("G1", self.posted_end(*to)?, Some(*feed))
            }
            ClMotion::Arc { to, plane, center, sense, feed, .. } => {
                self.thc_before_cut()?;
                self.arc(*to, *plane, xyz(*center), *sense, None, *feed)
            }
            ClMotion::Helix { to, plane, center, sense, sweep, feed, .. } => {
                self.thc_before_cut()?;
                self.arc(*to, *plane, xyz(*center), *sense, Some(*sweep), *feed)
            }
            ClMotion::Thread { to, lead } => self.thread_move(*to, *lead),
        }
    }

    /// `<code> X.. Z.. <lead_word><lead>`. The code is never modal. The next G0 or G1 is written
    /// in full. When the lead word is `F`, the modal feed is cleared so the next feed repeats it.
    fn thread_move(&mut self, to: Pose, lead: f64) -> Result<()> {
        self.leave_lathe_inverse()?;
        self.require_rpm_binding()?;
        let lathe = self.post.lathe.as_ref().ok_or_else(|| unsupported(format!("post `{}` does not support threading", self.post.id())))?;
        let thread =
            lathe.thread.as_ref().ok_or_else(|| unsupported(format!("post `{}` does not support synchronised threading", self.post.id())))?;
        if !thread.feed_mode.is_empty() && !self.thread_feed_on {
            let mode = thread.feed_mode.clone();
            self.templates("lathe.thread.feed_mode", &[mode], &[("date-free!", "")])?;
            self.thread_feed_on = true;
            self.feed = None;
        }
        if !(lead.is_finite() && lead > 0.0) {
            return Err(invalid("thread lead must be positive"));
        }
        let posted = self.posted_end(to)?;
        self.prepare_lathe_motion(posted.xyz, posted.c, posted.axis, LatheKind::Line)?;
        let mut words = vec![thread.code.clone()];
        let rounded = self.push_lathe_axes(&mut words, posted.xyz)?;
        // A thread stays a ZX move, so it carries no C word.
        let lead_text = self.format_length(lead, self.post.decimals.linear)?;
        words.push(format!("{}{lead_text}", thread.lead_word));
        self.linear = None;
        if thread.lead_word == "F" {
            self.feed = None;
        }
        self.pos = Some(rounded);
        self.exact = Some(posted.xyz);
        self.part_tip = Some(posted.part);
        self.angle = posted.angle;
        self.force_axes = false;
        self.emit_words(&words)
    }

    /// Write `lathe.feed_mode` after a thread run so the next feed move is not left in G99.
    fn restore_feed_mode(&mut self) -> Result<()> {
        if !self.thread_feed_on {
            return Ok(());
        }
        let lathe = self.post.lathe.as_ref().ok_or_else(|| invalid("thread feed mode needs a lathe post"))?;
        let mode = lathe.feed_mode.clone();
        self.templates("lathe.feed_mode", &[mode], &[("date-free!", "")])?;
        self.thread_feed_on = false;
        self.feed = None;
        Ok(())
    }

    fn require_rpm_binding(&self) -> Result<()> {
        let speed = self.turning.and_then(|turning| turning.binding_for(self.path_index)).and_then(|binding| binding.speed());
        match speed {
            Some(SpindleSpeed::Rpm { .. }) => Ok(()),
            _ => Err(invalid("threading needs a fixed rpm binding")),
        }
    }

    fn posted_end(&self, to: Pose) -> Result<Posted> {
        let part = tip(to);
        if self.frame_active {
            let xyz = self.frame_xyz(vec3_of(part)?)?;
            return Ok(Posted { xyz, part, angle: None, c: None, axis: to.axis() });
        }
        if self.turning.is_some() {
            if !matches!(self.cart, CartMode::Off) {
                self.reject_interp_rotary(to)?;
                return Ok(Posted { xyz: part, part, angle: None, c: None, axis: to.axis() });
            }
            self.guard_c(to.rotary())?;
            return Ok(Posted { xyz: part, part, angle: None, c: to.rotary(), axis: to.axis() });
        }
        let Some(angle) = to.rotary() else {
            return Ok(Posted { xyz: part, part, angle: None, c: None, axis: to.axis() });
        };
        let setup = self.setup.ok_or_else(|| invalid("rotary angle needs a rotary setup"))?;
        Ok(Posted { xyz: tip(part_to_machine(&setup, to, angle)), part, angle: Some(angle), c: None, axis: to.axis() })
    }

    /// A turning pose with a C angle needs a `c_axis` block and an engaged axis.
    ///
    /// The missing block is reported before the not-engaged state.
    fn guard_c(&self, angle: Option<f64>) -> Result<()> {
        if self.turning.is_none() || angle.is_none() {
            return Ok(());
        }
        let has_axis = self.post.lathe.as_ref().is_some_and(|lathe| lathe.c_axis.is_some());
        if !has_axis {
            return Err(unsupported(format!("post `{}` has no C axis", self.post.id())));
        }
        if !self.c_engaged {
            return Err(invalid("C angle needs the C axis engaged"));
        }
        Ok(())
    }

    /// Part-frame arc, or the same arc rotated into a principal machine plane.
    ///
    /// Equal start and end angles stay arcs when the rotated plane is XY, ZX, or YZ and the post
    /// can emit that arc. Any other rotary arc is chorded at [`PostOptions::arc_tolerance`]
    /// before the points are mapped with [`part_to_machine`].
    fn arc(&mut self, to: Pose, plane: Plane, center: Xyz, sense: campanion_ir::ArcSense, sweep: Option<f64>, feed: f64) -> Result<()> {
        if self.frame_active {
            return self.framed_arc(to, plane, center, sense, sweep, feed);
        }
        if self.turning.is_some() {
            if matches!(self.cart, CartMode::Off) {
                self.prepare_lathe_motion(tip(to), to.rotary(), to.axis(), LatheKind::Arc(plane))?;
                self.guard_c(to.rotary())?;
            } else {
                if !self.plane_allowed(plane) {
                    return Err(invalid("lathe arc must be in the zx plane"));
                }
                self.reject_interp_rotary(to)?;
            }
        }
        // A turning arc outside face and cylinder interpolation stays in the part ZX plane.
        // The C word is not written on that arc.
        if self.turning.is_some() || (self.angle.is_none() && to.rotary().is_none()) {
            let end = tip(to);
            if let Some(sweep) = sweep {
                let start = self.curve_start()?;
                geom::same_radius(start, end, center, plane, 0.0)?;
                if !(sweep.is_finite() && sweep > 0.0) {
                    return Err(invalid("helix sweep must be positive"));
                }
                if sweep > std::f64::consts::TAU * 10_000.0 {
                    return Err(invalid("helix has more than 10000 turns"));
                }
                return self.circular(sense, plane, end, center, sweep, feed, true, None);
            }
            let sweep = geom::arc_sweep(self.curve_start()?, end, center, plane, sense, 0.0)?;
            return self.circular(sense, plane, end, center, sweep, feed, false, None);
        }
        let part_start = self.part_tip.ok_or_else(|| invalid("arc needs a prior position"))?;
        let part_end = tip(to);
        let helical = sweep.is_some();
        let sweep = if let Some(sweep) = sweep {
            geom::same_radius(part_start, part_end, center, plane, 0.0)?;
            if !(sweep.is_finite() && sweep > 0.0) {
                return Err(invalid("helix sweep must be positive"));
            }
            if sweep > std::f64::consts::TAU * 10_000.0 {
                return Err(invalid("helix has more than 10000 turns"));
            }
            sweep
        } else {
            geom::arc_sweep(part_start, part_end, center, plane, sense, 0.0)?
        };
        let (start_angle, end_angle) = match (self.angle, to.rotary()) {
            (Some(start), Some(end)) => (start, end),
            _ => return Err(invalid("rotary arc needs an angle on both endpoints")),
        };
        if angles_equal(start_angle, end_angle)
            && let Some(mapped) =
                rotary::map_arc(&self.setup.ok_or_else(|| invalid("rotary angle needs a rotary setup"))?, end_angle, plane, sense, part_end, center)?
        {
            let start_m = self.exact.ok_or_else(|| invalid("arc needs a prior position"))?;
            let (_, _, start_axial) = geom::plane_uv(mapped.plane, start_m);
            let (_, _, end_axial) = geom::plane_uv(mapped.plane, mapped.end);
            let moves_axial = helical || (end_axial - start_axial).abs() > 1e-9;
            if self.can_emit_arc(mapped.plane, moves_axial) {
                self.leave_inverse()?;
                self.circular(mapped.sense, mapped.plane, mapped.end, mapped.center, sweep, feed, helical, Some(end_angle))?;
                self.part_tip = Some(part_end);
                self.angle = Some(end_angle);
                return Ok(());
            }
        }
        self.linearise_rotary(part_start, part_end, center, plane, sense, sweep, start_angle, end_angle, feed)
    }

    /// Arc mapped into the active 3+2 frame. A cardinal image stays an arc.
    fn framed_arc(&mut self, to: Pose, plane: Plane, center: Xyz, sense: campanion_ir::ArcSense, sweep: Option<f64>, feed: f64) -> Result<()> {
        let part_start = self.part_tip.ok_or_else(|| invalid("arc needs a prior position"))?;
        let part_end = tip(to);
        let helical = sweep.is_some();
        let sweep = if let Some(sweep) = sweep {
            geom::same_radius(part_start, part_end, center, plane, 0.0)?;
            if !(sweep.is_finite() && sweep > 0.0) {
                return Err(invalid("helix sweep must be positive"));
            }
            if sweep > std::f64::consts::TAU * 10_000.0 {
                return Err(invalid("helix has more than 10000 turns"));
            }
            sweep
        } else {
            geom::arc_sweep(part_start, part_end, center, plane, sense, 0.0)?
        };
        let normal = self.frame_offset(vec3_of(center)?, rotary::plane_normal(plane))?;
        let Some(normal) = unit_direction(normal) else {
            return Err(invalid("arc plane normal is zero"));
        };
        if let Some((mach_plane, flipped)) = rotary::principal_plane(normal) {
            let sense = if flipped { rotary::flip_sense(sense) } else { sense };
            let end = self.frame_xyz(vec3_of(part_end)?)?;
            let center_m = self.frame_xyz(vec3_of(center)?)?;
            let start_m = self.exact.ok_or_else(|| invalid("arc needs a prior position"))?;
            let (_, _, start_axial) = geom::plane_uv(mach_plane, start_m);
            let (_, _, end_axial) = geom::plane_uv(mach_plane, end);
            let moves_axial = helical || (end_axial - start_axial).abs() > 1e-9;
            if self.can_emit_arc(mach_plane, moves_axial) {
                self.circular(sense, mach_plane, end, center_m, sweep, feed, helical, None)?;
                self.part_tip = Some(part_end);
                return Ok(());
            }
        } else if !(self.options.arc_tolerance.is_finite() && self.options.arc_tolerance > 0.0) {
            return Err(invalid("arc is not in a cardinal plane after the 3+2 rotation"));
        }
        self.linearise_framed(part_start, part_end, center, plane, sense, sweep, feed)
    }

    fn linearise_framed(
        &mut self,
        start: Xyz,
        end: Xyz,
        center: Xyz,
        plane: Plane,
        sense: campanion_ir::ArcSense,
        sweep: f64,
        feed: f64,
    ) -> Result<()> {
        let radius = geom::in_plane_len(plane, start, center);
        let segments = geom::chord_segments(sweep, radius, self.options.arc_tolerance)?;
        let axis = self.tool_axis;
        for index in 1..=segments {
            let t = if index == segments { 1.0 } else { f64::from(index) / f64::from(segments) };
            let part = geom::point_at(start, end, center, plane, sense, sweep, t, true);
            let xyz = self.frame_xyz(vec3_of(part)?)?;
            self.linear_move("G1", Posted { xyz, part, angle: None, c: None, axis }, Some(feed))?;
        }
        Ok(())
    }

    /// First move after an index. Haas G254 wants X and Y in one block and Z in the next.
    fn rapid_xy_then_z(&mut self, posted: Posted) -> Result<()> {
        let letters: Vec<char> = self.post.axis_letters.chars().collect();
        let (Some(&lx), Some(&ly), Some(&lz)) = (letters.first(), letters.get(1), letters.get(2)) else {
            return Err(invalid("axis letters are missing"));
        };
        let rounded = self.round_xyz(posted.xyz)?;
        let x = self.format_length(rounded[0], self.post.decimals.linear)?;
        let y = self.format_length(rounded[1], self.post.decimals.linear)?;
        let z = self.format_length(rounded[2], self.post.decimals.linear)?;
        self.emit_words(&["G0".to_string(), format!("{lx}{x}"), format!("{ly}{y}")])?;
        self.linear = Some("G0");
        self.emit_words(&["G0".to_string(), format!("{lz}{z}")])?;
        self.linear = Some("G0");
        self.pos = Some(rounded);
        self.exact = Some(posted.xyz);
        self.part_tip = Some(posted.part);
        self.angle = None;
        self.force_axes = false;
        Ok(())
    }

    fn can_emit_arc(&self, plane: Plane, helical: bool) -> bool {
        if self.post.arc_mode() == ArcMode::Lines || (helical && !self.post.arcs.helix) {
            return false;
        }
        if !self.post.planes {
            let fixed = self.plane.unwrap_or(Plane::Xy);
            if plane != fixed {
                return false;
            }
        }
        true
    }

    fn linearise_rotary(
        &mut self,
        start: Xyz,
        end: Xyz,
        center: Xyz,
        plane: Plane,
        sense: campanion_ir::ArcSense,
        sweep: f64,
        start_angle: f64,
        end_angle: f64,
        feed: f64,
    ) -> Result<()> {
        let setup = self.setup.ok_or_else(|| invalid("rotary angle needs a rotary setup"))?;
        let samples = rotary::sample_curve(start, end, center, plane, sense, sweep, start_angle, end_angle, self.options.arc_tolerance)?;
        for sample in samples {
            let pose = rotary::pose_at(sample.part)?.with_rotary(sample.angle).map_err(|err| invalid(err.to_string()))?;
            let machine = tip(part_to_machine(&setup, pose, sample.angle));
            self.linear_move("G1", Posted { xyz: machine, part: sample.part, angle: Some(sample.angle), c: None, axis: Vec3::Z }, Some(feed))?;
        }
        Ok(())
    }

    fn circular(
        &mut self,
        sense: campanion_ir::ArcSense,
        plane: Plane,
        end: Xyz,
        center: Xyz,
        sweep: f64,
        feed: f64,
        helix: bool,
        angle: Option<f64>,
    ) -> Result<()> {
        // A lathe arc does not carry a C word, so it does not change C.
        if self.turning.is_some() {
            self.leave_lathe_inverse()?;
        }
        // Z is an in-plane axis on ZX and YZ. Omitting it posts a different curve.
        if self.post.drop_z() && matches!(plane, Plane::Zx | Plane::Yz) {
            return Err(unsupported("z_mode drop omits Z, so an arc in the ZX or YZ plane cannot be written"));
        }
        let start = self.curve_start()?;
        if !self.post.planes {
            let fixed = self.plane.unwrap_or(Plane::Xy);
            if plane != fixed {
                return Err(unsupported("planes is false and the arc is not in the header plane"));
            }
        }
        let (_, _, start_axial) = geom::plane_uv(plane, start);
        let (_, _, end_axial) = geom::plane_uv(plane, end);
        let helical = helix || (end_axial - start_axial).abs() > 1e-9;
        if self.post.arc_mode() == ArcMode::Lines || (helical && !self.post.arcs.helix) {
            return self.linearise_curve(sense, plane, start, end, center, sweep, feed);
        }
        let predicted = geom::point_at(start, end, center, plane, sense, sweep, 1.0, false);
        let radius = geom::in_plane_len(plane, start, center);
        if geom::dist3(predicted, end) > 1e-3_f64.max(radius * 1e-5) {
            return Err(invalid("arc end does not match the centre and sweep"));
        }
        let mut max_sweep = self.post.arcs.max_sweep_deg.to_radians();
        // An R word cannot describe a full circle. Split that turn into semicircles.
        if self.post.arc_mode() == ArcMode::R {
            max_sweep = max_sweep.min(std::f64::consts::PI);
        }
        let pieces = geom::piece_count(sweep, max_sweep)?;
        for index in 0..pieces {
            let last = index + 1 == pieces;
            let t1 = if last { 1.0 } else { max_sweep * f64::from(index + 1) / sweep };
            let tip = geom::point_at(start, end, center, plane, sense, sweep, t1, true);
            let from = self.pos.ok_or_else(|| invalid("arc needs a prior position"))?;
            let piece = if last { sweep - max_sweep * f64::from(index) } else { max_sweep };
            self.one_arc(sense, plane, from, tip, center, piece, feed, angle)?;
        }
        if angle.is_none() {
            self.part_tip = self.exact;
        }
        Ok(())
    }

    fn linearise_curve(
        &mut self,
        sense: campanion_ir::ArcSense,
        plane: Plane,
        start: Xyz,
        end: Xyz,
        center: Xyz,
        sweep: f64,
        feed: f64,
    ) -> Result<()> {
        let radius = geom::in_plane_len(plane, start, center);
        let segments = geom::chord_segments(sweep, radius, self.options.arc_tolerance)?;
        for index in 1..=segments {
            let t = if index == segments { 1.0 } else { f64::from(index) / f64::from(segments) };
            let tip = geom::point_at(start, end, center, plane, sense, sweep, t, true);
            self.linear_move("G1", plain(tip), Some(feed))?;
        }
        Ok(())
    }

    /// A controller reads equal endpoints as a full circle.
    fn one_arc(
        &mut self,
        sense: campanion_ir::ArcSense,
        plane: Plane,
        start: Xyz,
        end: Xyz,
        center: Xyz,
        sweep: f64,
        feed: f64,
        angle: Option<f64>,
    ) -> Result<()> {
        // A full turn must post with equal in-plane endpoints. Rounding the analytic end on
        // its own can step across a decimal boundary and leave a one-quantum arc.
        let full_turn = sweep >= std::f64::consts::TAU - 1e-8;
        let posted_end = if full_turn {
            let (su, sv, _) = geom::plane_uv(plane, start);
            let (_, _, axial) = geom::plane_uv(plane, end);
            geom::compose(plane, su, sv, axial)
        } else {
            end
        };
        let rounded = self.round_xyz(posted_end)?;
        if !full_turn && geom::in_plane_len(plane, start, rounded) <= 1e-12 && sweep < std::f64::consts::TAU - 1e-9 {
            let radius = geom::in_plane_len(plane, start, center);
            let sagitta = radius * (1.0 - (sweep * 0.5).cos());
            if angle.is_none()
                && !self.frame_active
                && self.turning.is_none()
                && sweep <= std::f64::consts::PI
                && sagitta <= self.options.arc_tolerance
            {
                // Repeating every rounded axis is not a move. A feed here is taken as the next
                // program block. A helix that still changes an axis stays a feed line.
                if geom::dist3(start, rounded) <= 1e-12 {
                    self.exact = Some(end);
                    return Ok(());
                }
                return self.linear_move("G1", plain(end), Some(feed));
            }
            return Err(invalid("arc end rounds onto its start"));
        }
        let programmed_end = end;
        let end = posted_end;
        // Rounded `R` can bow a minor arc past the program sweep. A chord within two quanta of
        // the diameter is read back as exactly 180°. Write that piece as lines instead.
        if self.post.arc_mode() == ArcMode::R && angle.is_none() && sweep <= std::f64::consts::PI {
            let curve_start = self.exact.unwrap_or(start);
            let ir_radius = geom::in_plane_len(plane, curve_start, center);
            let posted_radius = geom::in_plane_len(plane, start, center);
            let chord = geom::in_plane_len(plane, start, rounded);
            if chord > 1e-9 && ir_radius > 1e-12 {
                let magnitude = posted_radius.max(chord * 0.5);
                let quantum = self.post.linear_quantum();
                let r_text = self.format_length(magnitude, self.post.decimals.linear)?;
                let r_written = r_text.parse::<f64>().map_err(|_| invalid("axis value is not a number"))? * self.post.length_scale();
                let written = self.written_sense(sense, plane);
                let over = match geom::center_from_radius(start, rounded, r_written, written, plane, quantum) {
                    Ok(read_center) => {
                        let controller = geom::forward_delta(
                            geom::angle_of(plane, start, read_center),
                            geom::angle_of(plane, rounded, read_center),
                            matches!(written, campanion_ir::ArcSense::Ccw),
                        );
                        let allowance = 4.0 * quantum / ir_radius + 1e-3;
                        controller > sweep + allowance
                    }
                    Err(_) => true,
                };
                if over {
                    return self.linearise_curve(sense, plane, curve_start, end, center, sweep, feed);
                }
            }
        }
        // Rounded `IJK` offsets on a sub-quantum arc can leave both rounded ends at the same angle
        // about the written centre, which a controller cuts as a full circle (or the long way
        // round). Write any piece the controller would sweep past the program as lines instead.
        // Checked in program coordinates and sense; turning and frames rescale or remap axes.
        if self.post.arc_mode() == ArcMode::Ijk && angle.is_none() && !full_turn && !self.frame_active && self.turning.is_none() {
            let curve_start = self.exact.unwrap_or(start);
            let ir_radius = geom::in_plane_len(plane, curve_start, center);
            if ir_radius > 1e-12 {
                let quantum = self.post.linear_quantum();
                let mut read_center = start;
                for (offset, (axis, value)) in read_center.iter_mut().zip(start.iter().zip(center.iter())) {
                    let text = self.format_length(value - axis, self.post.decimals.linear)?;
                    *offset += text.parse::<f64>().map_err(|_| invalid("axis value is not a number"))? * self.post.length_scale();
                }
                let controller = geom::forward_delta(
                    geom::angle_of(plane, start, read_center),
                    geom::angle_of(plane, rounded, read_center),
                    matches!(sense, campanion_ir::ArcSense::Ccw),
                );
                let allowance = 4.0 * quantum / ir_radius + 1e-3;
                // `forward_delta` reads equal angles as 0; a controller cuts them as a full turn.
                let same_angle = controller <= 1e-12 && geom::in_plane_len(plane, start, rounded) > 1e-12;
                if same_angle || controller > sweep + allowance {
                    return self.linearise_curve(sense, plane, curve_start, end, center, sweep, feed);
                }
            }
        }
        let mut words = Vec::new();
        if self.post.planes && self.plane != Some(plane) {
            words.push(plane_word(plane).to_string());
        }
        words.push(sense_word(self.written_sense(sense, plane)).to_string());
        let rounded = self.push_axes(&mut words, end)?;
        self.push_rotary(&mut words, angle)?;
        match self.post.arc_mode() {
            ArcMode::R => {
                let radius = geom::in_plane_len(plane, start, center);
                let chord = geom::in_plane_len(plane, start, rounded);
                // Rounding can make the chord slightly longer than the diameter. Bump R so the
                // block still fits; a semicircle then reads back with its centre on the midpoint.
                let magnitude = if chord > 0.0 { radius.max(chord * 0.5) } else { radius };
                let signed = if sweep > std::f64::consts::PI + 1e-8 { -magnitude } else { magnitude };
                words.push(format!("R{}", self.format_length(signed, self.post.decimals.linear)?));
            }
            ArcMode::Ijk => {
                let offsets = [center[0] - start[0], center[1] - start[1], center[2] - start[2]];
                for (letter, index) in plane_centre_words(plane) {
                    let Some(mut value) = offsets.get(*index).copied() else {
                        return Err(invalid("arc offset is missing"));
                    };
                    if *letter == "K" && self.mirror_z() {
                        value = -value;
                    }
                    words.push(format!("{letter}{}", self.format_length(value, self.post.decimals.linear)?));
                }
            }
            ArcMode::Lines => return Err(invalid("line mode reached an arc block")),
        }
        self.push_feed(&mut words, Some(feed), false)?;
        self.push_move_power(&mut words, true)?;
        if self.post.planes {
            self.plane = Some(plane);
        }
        self.linear = None;
        self.pos = Some(rounded);
        self.exact = Some(programmed_end);
        self.force_axes = false;
        self.emit_words(&words)
    }

    fn linear_move(&mut self, code: &str, posted: Posted, feed: Option<f64>) -> Result<()> {
        // Face and cylinder interpolation carry their own Y frame and plane words.
        if self.turning.is_some() && matches!(self.cart, CartMode::Off) {
            self.prepare_lathe_motion(posted.xyz, posted.c, posted.axis, LatheKind::Line)?;
        }
        let rotating = rotary::angle_changes(self.angle, posted.angle);
        let c_moves = self.c_text_changes(posted.c)?;
        let c_turns = self.c_value_changes(posted.c)?;
        if self.omit_z_only(code, posted.xyz)? && !rotating && !c_moves {
            self.pos = Some(self.round_xyz(posted.xyz)?);
            self.exact = Some(posted.xyz);
            self.part_tip = Some(posted.part);
            self.angle = posted.angle;
            if let Some(c) = posted.c {
                self.c_continuous = Some(c);
            }
            return Ok(());
        }
        let (feed, force) = self.resolve_feed(code, feed, &posted, rotating, c_turns)?;
        let mut words = Vec::new();
        if !(self.post.modal_motion && self.linear == Some(code)) {
            words.push(code.to_string());
        }
        let rounded = self.push_axes(&mut words, posted.xyz)?;
        self.push_rotary(&mut words, posted.angle)?;
        self.push_c(&mut words, posted.c)?;
        self.push_feed(&mut words, feed, force)?;
        self.push_move_power(&mut words, code != "G0")?;
        self.linear = Some(if code == "G0" { "G0" } else { "G1" });
        self.pos = Some(rounded);
        self.exact = Some(posted.xyz);
        self.part_tip = Some(posted.part);
        self.angle = posted.angle;
        if let Some(c) = posted.c {
            self.c_continuous = Some(c);
        }
        self.force_axes = false;
        self.emit_words(&words)
    }

    /// Feed word for this block, and whether inverse time requires `F` on every block.
    ///
    /// A feed that changes the angle uses the post's rotary feed mode. Inverse time sets
    /// `F = feed / length`, where `length` is the straight-line distance between the part-frame
    /// tips (millimetres) and `feed` is the IR feed (millimetres per minute). That is `1 / T`
    /// with `T` in minutes. `degrees_per_minute` and `surface` write the IR feed unchanged.
    /// A feed that keeps the angle stays in millimetres per minute, which means leaving inverse
    /// time before the block. Mill rapids do not change the feed mode.
    ///
    /// A lathe `c_feed` of `inverse_time` uses the same `F` for a `G1` that changes C. Fallback
    /// moves measure the Cartesian part tip. Indexed moves measure the chord after C rotates the
    /// tip. A `G0`, `G2` or `G3` that does not change C, and a `G1` that does not, returns to
    /// `lathe.feed_mode`.
    fn resolve_feed(&mut self, code: &str, feed: Option<f64>, posted: &Posted, rotating: bool, c_turns: bool) -> Result<(Option<f64>, bool)> {
        if code == "G0" {
            if !c_turns {
                self.leave_lathe_inverse()?;
            }
            return Ok((feed, false));
        }
        let Some(feed) = feed else {
            return Ok((None, false));
        };
        let mill_inverse = rotating && self.post.rotary.as_ref().is_some_and(|rotary| rotary.mode() == RotaryFeedMode::InverseTime);
        let c_inverse = c_turns && self.lathe_c_inverse();
        if mill_inverse || c_inverse {
            let length = if c_inverse { self.lathe_cut_length(posted)? } else { self.part_length(posted)? };
            let value = rotary::inverse_minutes_feed(feed, length)?;
            self.enter_inverse()?;
            Ok((Some(value), true))
        } else {
            self.leave_inverse()?;
            Ok((Some(feed), false))
        }
    }

    fn part_length(&self, posted: &Posted) -> Result<f64> {
        let start = self.part_tip.ok_or_else(|| invalid("inverse time feed needs a prior position"))?;
        Ok(geom::dist3(start, posted.part))
    }

    /// Part-frame cut length for a C move. Fallback tips are already Cartesian.
    fn lathe_cut_length(&self, posted: &Posted) -> Result<f64> {
        let start = self.part_tip.ok_or_else(|| invalid("inverse time feed needs a prior position"))?;
        if self.interp_fallback() {
            return Ok(geom::dist3(start, posted.part));
        }
        let c0 = self.c_continuous.unwrap_or(0.0);
        let c1 = posted.c.unwrap_or(c0);
        Ok(rotary::lathe_indexed_length(start, posted.part, c0, c1))
    }

    fn lathe_c_inverse(&self) -> bool {
        self.post.lathe.as_ref().is_some_and(|lathe| lathe.c_feed_inverse())
    }

    fn enter_inverse(&mut self) -> Result<()> {
        if self.inverse_time {
            return Ok(());
        }
        let code = self.inverse_on_word()?;
        self.emit_line(&code)?;
        self.inverse_time = true;
        self.feed = None;
        Ok(())
    }

    fn leave_inverse(&mut self) -> Result<()> {
        if !self.inverse_time {
            return Ok(());
        }
        let code = self.inverse_off_word()?;
        self.emit_line(&code)?;
        self.inverse_time = false;
        self.feed = None;
        Ok(())
    }

    /// Leave inverse time on a lathe post. A mill post keeps the mode a rapid already had.
    fn leave_lathe_inverse(&mut self) -> Result<()> {
        if self.lathe_c_inverse() {
            self.leave_inverse()?;
        }
        Ok(())
    }

    fn inverse_on_word(&self) -> Result<String> {
        if self.lathe_c_inverse() {
            return Ok("G93".to_string());
        }
        self.post.rotary.as_ref().and_then(|rotary| rotary.inverse_time_on.clone()).ok_or_else(|| invalid("inverse time mode needs inverse_time_on"))
    }

    fn inverse_off_word(&self) -> Result<String> {
        if let Some(lathe) = self.post.lathe.as_ref()
            && lathe.c_feed_inverse()
        {
            return Ok(lathe.c_feed_off_word());
        }
        self.post
            .rotary
            .as_ref()
            .and_then(|rotary| rotary.inverse_time_off.clone())
            .ok_or_else(|| invalid("inverse time mode needs inverse_time_off"))
    }

    fn push_rotary(&self, words: &mut Vec<String>, angle: Option<f64>) -> Result<()> {
        let Some(angle) = angle else {
            return Ok(());
        };
        let rotary = self.post.rotary.as_ref().ok_or_else(|| unsupported(format!("post `{}` does not support a rotary axis", self.post.id())))?;
        let letter = match self.setup.map(|setup| setup.axis()) {
            Some(RotaryAxisKind::A) => 'A',
            Some(RotaryAxisKind::B) => 'B',
            None => return Err(invalid("rotary angle needs a rotary setup")),
        };
        let text = self.format_axis(angle, rotary.decimals)?;
        words.push(format!("{letter}{text}"));
        Ok(())
    }

    /// A Z-only rapid is omitted when `rapid_z` is false. With Z words omitted, a Z-only feed is
    /// omitted too: the block would have no axis word.
    fn omit_z_only(&self, code: &str, end: Xyz) -> Result<bool> {
        if self.force_axes {
            return Ok(false);
        }
        let Some(pos) = self.pos else {
            return Ok(false);
        };
        if !xy_text_eq(
            pos.map(|v| v / self.post.length_scale()),
            end.map(|v| v / self.post.length_scale()),
            self.post.decimals.linear,
            self.post.trailing_zeros,
            self.post.decimal_point,
        )? {
            return Ok(false);
        }
        let drop_rapid = code == "G0" && !self.post.process_feeds.rapid_z;
        Ok(drop_rapid || self.post.drop_z())
    }

    /// Convert an internal millimetre length to the post's output units.
    fn format_length(&self, value: f64, decimals: u8) -> Result<String> {
        self.format_axis(value / self.post.length_scale(), decimals)
    }

    /// Format a dimensional word already in output units, or an angle in degrees.
    fn format_axis(&self, value: f64, decimals: u8) -> Result<String> {
        format_dim(value, decimals, self.post.trailing_zeros, self.post.decimal_point)
    }

    fn round_xyz(&self, end: Xyz) -> Result<Xyz> {
        let mut rounded = [0.0; 3];
        for (index, slot) in rounded.iter_mut().enumerate() {
            let Some(value) = end.get(index).copied() else {
                return Err(invalid("axis value is missing"));
            };
            let text = self.format_length(value, self.post.decimals.linear)?;
            *slot = text.parse::<f64>().map_err(|_| invalid("axis value is not a number"))? * self.post.length_scale();
        }
        Ok(rounded)
    }

    /// Select a milling plane before a Y move, or restore the turning plane before a turning move.
    ///
    /// An XY or YZ arc counts as a Y move even when the endpoint Y is unchanged. A move that
    /// returns Y to 0 is still a Y move. The following centreline move restores `turn_plane`.
    fn prepare_lathe_motion(&mut self, end: Xyz, c: Option<f64>, axis: Vec3, kind: LatheKind) -> Result<()> {
        let y_text = self.format_length(end[1], self.post.decimals.linear)?;
        let y_changes = self.y_text_changes(&y_text)?;
        let zero = self.format_length(0.0, self.post.decimals.linear)?;
        match kind {
            LatheKind::Arc(plane) if plane != Plane::Zx => self.prepare_milling_arc(axis, plane, c),
            _ if y_changes => {
                self.y_letter()?;
                if !self.c_engaged {
                    return Err(invalid("Y move needs the C axis engaged"));
                }
                if self.c_text_changes(c)? {
                    return Err(invalid("C and Y in one move"));
                }
                let which = if axis_along_x(axis) { MillPlane::Side } else { MillPlane::Face };
                self.select_mill_plane(which)
            }
            // A later centreline move, not an X or Z step that keeps Y off centre, restores turning.
            _ if y_text == zero => self.restore_turn_plane(),
            _ => Ok(()),
        }
    }

    /// XY with an axial tool, or YZ with a radial tool, and C already engaged.
    fn prepare_milling_arc(&mut self, axis: Vec3, plane: Plane, c: Option<f64>) -> Result<()> {
        let has_y = self.post.lathe.as_ref().is_some_and(|lathe| lathe.y_axis.is_some());
        let aligned = has_y
            && self.c_engaged
            && match plane {
                Plane::Xy => axis_along_z(axis),
                Plane::Yz => axis_along_x(axis),
                Plane::Zx => false,
            };
        if !aligned {
            return Err(invalid("lathe arc must be in the zx plane"));
        }
        if self.c_text_changes(c)? {
            return Err(invalid("C and Y in one move"));
        }
        let which = if plane == Plane::Yz { MillPlane::Side } else { MillPlane::Face };
        self.select_mill_plane(which)
    }

    fn select_mill_plane(&mut self, which: MillPlane) -> Result<()> {
        let y_axis = self
            .post
            .lathe
            .as_ref()
            .and_then(|lathe| lathe.y_axis.as_ref())
            .ok_or_else(|| unsupported(format!("post `{}` has no Y axis", self.post.id())))?;
        let word = match which {
            MillPlane::Face => y_axis.face_plane.clone(),
            MillPlane::Side => y_axis.side_plane.clone(),
        };
        if self.mill_plane != Some(which) {
            self.emit_line(&word)?;
            self.mill_plane = Some(which);
        }
        self.plane = Some(match which {
            MillPlane::Face => Plane::Xy,
            MillPlane::Side => Plane::Yz,
        });
        Ok(())
    }

    fn restore_turn_plane(&mut self) -> Result<()> {
        if self.mill_plane.is_none() {
            return Ok(());
        }
        let word = self
            .post
            .lathe
            .as_ref()
            .and_then(|lathe| lathe.y_axis.as_ref())
            .map(|y_axis| y_axis.turn_plane.clone())
            .ok_or_else(|| unsupported(format!("post `{}` has no Y axis", self.post.id())))?;
        self.emit_line(&word)?;
        self.mill_plane = None;
        self.plane = Some(Plane::Zx);
        Ok(())
    }

    /// Haas returns Y to the centreline at a tool change. The next Y word is written again.
    fn park_y(&mut self) {
        self.y_modal = None;
        if let Some(pos) = self.pos.as_mut() {
            pos[1] = 0.0;
        }
        if let Some(exact) = self.exact.as_mut() {
            exact[1] = 0.0;
        }
        if let Some(part) = self.part_tip.as_mut() {
            part[1] = 0.0;
        }
    }

    fn y_letter(&self) -> Result<char> {
        let text = self
            .post
            .lathe
            .as_ref()
            .and_then(|lathe| lathe.y_axis.as_ref())
            .map(|y_axis| y_axis.letter.clone())
            .ok_or_else(|| unsupported(format!("post `{}` has no Y axis", self.post.id())))?;
        text.chars().next().ok_or_else(|| invalid("Y axis letter is empty"))
    }

    /// `None` modal means centreline 0 has not been written, which compares equal to a formatted 0.
    fn y_text_changes(&self, y_text: &str) -> Result<bool> {
        let zero = self.format_length(0.0, self.post.decimals.linear)?;
        let current = self.y_modal.as_deref().unwrap_or(zero.as_str());
        Ok(y_text != current)
    }

    fn push_axes(&mut self, words: &mut Vec<String>, end: Xyz) -> Result<Xyz> {
        if self.native_interp() {
            return self.push_interp_axes(words, end);
        }
        if self.turning.is_some() {
            return self.push_lathe_axes(words, end);
        }
        let letters = self.post.axis_letters.chars().collect::<Vec<_>>();
        let rounded = self.round_xyz(end)?;
        for (index, letter) in letters.iter().enumerate() {
            if self.post.drop_z() && index == 2 {
                continue;
            }
            let Some(value) = rounded.get(index).copied() else {
                return Err(invalid("axis value is missing"));
            };
            let text = self.format_length(value, self.post.decimals.linear)?;
            words.push(format!("{letter}{text}"));
        }
        Ok(rounded)
    }

    /// X is a diameter when the post asks for one. Y is modal and is never doubled when the post has
    /// `y_axis`; without it Y is written only after interpolation has cleared the modal axes. The
    /// stored point stays in the part frame, so the next `I` or `J` is a radius offset from the
    /// rounded start.
    fn push_lathe_axes(&mut self, words: &mut Vec<String>, end: Xyz) -> Result<Xyz> {
        let lathe = self.post.lathe.as_ref().ok_or_else(|| invalid("lathe motion needs a lathe post"))?;
        let letters = self.post.axis_letters.chars().collect::<Vec<_>>();
        let x_letter = letters.first().copied().ok_or_else(|| invalid("axis value is missing"))?;
        let z_letter = letters.get(2).copied().ok_or_else(|| invalid("axis value is missing"))?;
        let (dr, dz) = self.pivot_shift();
        let radius = end[0] + dr;
        let z_tip = end[2] + dz;
        let x_out = if lathe.diameter_mode { radius * 2.0 } else { radius };
        let x_text = self.format_length(x_out, self.post.decimals.linear)?;
        let y_text = self.format_length(end[1], self.post.decimals.linear)?;
        let z_out = if self.mirror_z() { -z_tip } else { z_tip };
        let z_text = self.format_length(z_out, self.post.decimals.linear)?;
        words.push(format!("{x_letter}{x_text}"));
        let has_y = lathe.y_axis.is_some();
        if has_y && (self.force_axes || self.y_text_changes(&y_text)?) {
            let letter = self.y_letter()?;
            words.push(format!("{letter}{y_text}"));
            self.y_modal = Some(y_text.clone());
        } else if !has_y && self.force_axes {
            let y_letter = letters.get(1).copied().ok_or_else(|| invalid("axis value is missing"))?;
            words.push(format!("{y_letter}{y_text}"));
        }
        words.push(format!("{z_letter}{z_text}"));
        let written_x = x_text.parse::<f64>().map_err(|_| invalid("axis value is not a number"))?;
        let mut stored_x = if lathe.diameter_mode { written_x * 0.5 } else { written_x };
        let stored_y = y_text.parse::<f64>().map_err(|_| invalid("axis value is not a number"))?;
        let mut stored_z = z_text.parse::<f64>().map_err(|_| invalid("axis value is not a number"))?;
        if self.mirror_z() {
            stored_z = -stored_z;
        }
        stored_x -= dr;
        stored_z -= dz;
        Ok([stored_x, stored_y, stored_z])
    }

    /// Pivot-mode shift of the tip, in radius and Z. Tip mode and B = 0 add nothing.
    fn pivot_shift(&self) -> (f64, f64) {
        let Some(b_head) = self.post.lathe.as_ref().and_then(|lathe| lathe.b_head.as_ref()) else {
            return (0.0, 0.0);
        };
        crate::def::b_pivot_offset(self.b_deg, &b_head.mode, b_head.pivot_length)
    }

    /// X Y Z in the active interpolation frame. Face X is a diameter only when the block says so.
    /// Cylinder X follows `diameter_mode`. Stored coordinates stay in the IR frame, so `I` `J` `K`
    /// are offsets from that point and are not doubled.
    fn push_interp_axes(&self, words: &mut Vec<String>, end: Xyz) -> Result<Xyz> {
        let letters = self.post.axis_letters.chars().collect::<Vec<_>>();
        let x_letter = letters.first().copied().ok_or_else(|| invalid("axis value is missing"))?;
        let y_letter = letters.get(1).copied().ok_or_else(|| invalid("axis value is missing"))?;
        let z_letter = letters.get(2).copied().ok_or_else(|| invalid("axis value is missing"))?;
        let x_diameter = self.interp_x_diameter();
        let x_out = if x_diameter { end[0] * 2.0 } else { end[0] };
        let x_text = self.format_length(x_out, self.post.decimals.linear)?;
        let y_text = self.format_length(end[1], self.post.decimals.linear)?;
        let z_text = self.format_length(end[2], self.post.decimals.linear)?;
        words.push(format!("{x_letter}{x_text}"));
        words.push(format!("{y_letter}{y_text}"));
        words.push(format!("{z_letter}{z_text}"));
        let written_x = x_text.parse::<f64>().map_err(|_| invalid("axis value is not a number"))?;
        let stored_x = if x_diameter { written_x * 0.5 } else { written_x };
        let stored_y = y_text.parse::<f64>().map_err(|_| invalid("axis value is not a number"))?;
        let stored_z = z_text.parse::<f64>().map_err(|_| invalid("axis value is not a number"))?;
        Ok([stored_x, stored_y, stored_z])
    }

    fn interp_x_diameter(&self) -> bool {
        let Some(lathe) = self.post.lathe.as_ref() else {
            return false;
        };
        match self.cart {
            CartMode::Face { native: true } => lathe.face_interp.as_ref().is_some_and(|face| face.x_diameter),
            CartMode::Cylinder { native: true, .. } => lathe.diameter_mode,
            _ => lathe.diameter_mode,
        }
    }

    /// G2/G3 in the IR picture. `arc_flip` swaps them only for the ZX lathe view, not for a face or a cylinder.
    /// Mirroring Z reverses a ZX or YZ arc, so that swaps G2 and G3 as well. Both swaps cancel.
    fn written_sense(&self, sense: campanion_ir::ArcSense, plane: Plane) -> campanion_ir::ArcSense {
        let turret = plane == Plane::Zx && self.turning.is_some() && self.post.lathe.as_ref().is_some_and(|lathe| lathe.arc_flip);
        let mirror = self.mirror_z() && matches!(plane, Plane::Zx | Plane::Yz);
        if turret == mirror {
            return sense;
        }
        match sense {
            campanion_ir::ArcSense::Cw => campanion_ir::ArcSense::Ccw,
            campanion_ir::ArcSense::Ccw => campanion_ir::ArcSense::Cw,
        }
    }

    fn push_feed(&mut self, words: &mut Vec<String>, feed: Option<f64>, force: bool) -> Result<()> {
        let Some(feed) = feed else {
            return Ok(());
        };
        if !(feed.is_finite() && feed > 0.0) {
            return Err(invalid("feed must be positive"));
        }
        let text = format_fixed(feed / self.post.length_scale(), self.post.decimals.feed, self.post.trailing_zeros)?;
        // A positive feed can still round to 0 at this post's F precision (`F0`, `F0.0000`).
        let written: f64 = text.parse().map_err(|_| invalid("feed is not a number"))?;
        if !(written.is_finite() && written > 0.0) {
            return Err(invalid("feed rounds to zero"));
        }
        if !force && self.feed.as_deref() == Some(text.as_str()) {
            return Ok(());
        }
        words.push(format!("F{text}"));
        self.feed = Some(text);
        Ok(())
    }

    /// S word for a feed that carries per-move power. A raster program must set every feed.
    fn push_move_power(&mut self, words: &mut Vec<String>, is_feed: bool) -> Result<()> {
        if !is_feed {
            return Ok(());
        }
        match self.pending_move_power {
            Some(power) => {
                let text = format_move_power(self.post, power)?;
                words.push(format!("S{text}"));
                self.last_power.clone_from(&text);
                Ok(())
            }
            None if self.per_move_power => Err(invalid("move power is required when other moves set power")),
            None => Ok(()),
        }
    }

    /// Process-on `{power}`. A program that uses per-move power writes `S0` when process-on omits power.
    /// A vector program on a `power_scale` post that omits process power writes `S0`, never full scale.
    fn process_on_power(&self, power: Option<f64>) -> Result<(String, bool)> {
        if self.per_move_power && power.is_none() {
            return format_power(self.post, Some(0.0));
        }
        format_power(self.post, power)
    }

    fn event(&mut self, event: &Event) -> Result<()> {
        if self.tailstock_engaged && matches!(event, Event::SpindleMove { .. } | Event::SpindleSync { .. } | Event::ChuckClamp { .. }) {
            return Err(invalid("retract the tailstock before a part transfer"));
        }
        if self.steady_rest_clamped && matches!(event, Event::SpindleMove { .. } | Event::SpindleSync { .. } | Event::ChuckClamp { .. }) {
            return Err(invalid("unclamp the steady rest before a part transfer"));
        }
        if self.turning.is_none()
            && matches!(
                event,
                Event::CAxis { .. }
                    | Event::SpindleBrake { .. }
                    | Event::SpindleOrient { .. }
                    | Event::LiveToolOn { .. }
                    | Event::LiveToolOff
                    | Event::FaceInterpolation { .. }
                    | Event::CylinderInterpolation { .. }
            )
        {
            return Err(unsupported(format!("post `{}` does not support mill-turn spindle modes", self.post.id())));
        }
        if self.turning.is_some() {
            self.reject_sub_cycle(event)?;
            match event {
                Event::ProcessOn { process: ProcessKind::Spindle, params } => return self.lathe_spindle_on(params),
                Event::ProcessOff { process: ProcessKind::Spindle } => return self.lathe_spindle_off(),
                Event::ToolChange { tool_id, .. } => return self.lathe_tool_change(*tool_id),
                Event::CAxis { engage, .. } => return self.c_axis(*engage),
                Event::SpindleBrake { spindle, clamp } => return self.spindle_brake(spindle, *clamp),
                Event::SpindleOrient { spindle, angle_deg } => return self.spindle_orient(spindle, *angle_deg),
                Event::LiveToolOn { rpm, direction } => return self.live_tool_on(*rpm, *direction),
                Event::LiveToolOff => return self.live_tool_off(),
                Event::FaceInterpolation { on } => return self.face_interpolation(*on),
                Event::CylinderInterpolation { radius } => return self.cylinder_interpolation(*radius),
                Event::ChuckClamp { spindle, clamp } => return self.chuck_clamp(spindle, *clamp),
                Event::SpindleSync { engage, phase_deg } => return self.spindle_sync(*engage, *phase_deg),
                Event::SpindleRun { spindle, rpm, reverse } => return self.spindle_run(spindle, *rpm, *reverse),
                Event::SpindleMove { spindle, z, machine, feed } => return self.spindle_move(spindle, *z, *machine, *feed),
                Event::HeadIndex { b_deg, .. } => return self.head_index(*b_deg),
                _ => {}
            }
        }
        match event {
            Event::ProcessOn { process, params } => {
                let lines = self.process_words(process)?.on.clone();
                let speed = format_speed(params.speed_value())?;
                let key = process_key(process);
                if self.per_cut() {
                    self.suspended.retain(|active| active.key != key);
                }
                // A hold post leaves a spindle that is already running at this speed on. Another
                // process-on is not a second start. A different speed writes the on template again
                // and does not stop. A per_cut post writes every on, including a repeated spindle.
                if !self.per_cut()
                    && self.turning.is_none()
                    && matches!(process, ProcessKind::Spindle)
                    && self.on.iter().any(|active| active.key == key && active.speed == speed)
                {
                    return Ok(());
                }
                let (power, missing) = self.process_on_power(params.power_value())?;
                self.note_on(process, &speed, &power);
                self.arm_thc();
                if missing {
                    self.comment(&format!("power was not set, using S{power}"))?;
                    if !self.warned_missing_power {
                        self.warned_missing_power = true;
                        eprintln!("warning: process power was not set; writing S{power} (beam off)");
                    }
                }
                self.emit_process("process.on", key, &lines, &speed, &power)?;
                if self.spin_up_pending && matches!(process, ProcessKind::Spindle) {
                    self.spin_up_pending = false;
                    if let Some(seconds) = self.change.spin_up_dwell {
                        self.dwell(seconds)?;
                    }
                }
                Ok(())
            }
            Event::ProcessOff { process } => {
                let key = process_key(process);
                let suspended = self.suspended.iter().any(|active| active.key == key);
                let running = self.on.iter().any(|active| active.key == key);
                // A per-cut rapid already wrote these off lines. The IR stop must not write them again.
                if suspended && !running {
                    self.suspended.retain(|active| active.key != key);
                    return Ok(());
                }
                self.suspended.retain(|active| active.key != key);
                let lines = self.process_words(process)?.off.clone();
                let active = self.on.iter().find(|on| on.key == key).cloned();
                let speed = active.as_ref().map(|on| on.speed.clone()).unwrap_or_default();
                let power = active.as_ref().map(|on| on.power.clone()).unwrap_or_else(|| "0".to_string());
                self.thc_before_off()?;
                self.note_off(process);
                self.emit_process("process.off", key, &lines, &speed, &power)
            }
            Event::Dwell { seconds } => {
                self.note_pierce_dwell();
                self.dwell(*seconds)
            }
            Event::ToolChange { tool_id, .. } => {
                self.tool_id = Some(*tool_id);
                if self.post.tool_change_sequence.is_some() {
                    return self.safe_tool_change(*tool_id);
                }
                if !self.change.is_default() {
                    return Err(unsupported(format!(
                        "post `{}` has no safe tool-change sequence, so the machine's tool_change settings cannot be written",
                        self.post.id()
                    )));
                }
                let lines = self.post.tool_change.clone();
                let tool = tool_id.to_string();
                self.templates("tool_change", &lines, &[("tool", tool.as_str()), ("program_name", ""), ("date-free!", "")])
            }
            Event::HeadChange { from, to } => self.head_change(from.as_deref(), to),
            Event::Coolant { mode } => self.coolant(*mode),
            Event::Comment { text } => self.comment(text),
            Event::Heater { .. } | Event::Fan { .. } | Event::Layer { .. } | Event::Feature { .. } => {
                Err(unsupported("this is an extruder (FFF) program; post it with an FFF post such as marlin_fff or prusa_fff"))
            }
            Event::Probe { toward, feed } => self.write_probe(toward.as_ref(), *feed),
            Event::ProgramStop { name } => self.write_program_stop(name),
            Event::Custom { name, .. } => self.comment(&format!("custom {}", sanitize(name))),
            Event::Sync { id } => {
                if self.multi_channel {
                    self.write_sync_wait(*id)
                } else {
                    self.comment(&format!("sync {id}"))
                }
            }
            Event::CAxis { .. }
            | Event::SpindleBrake { .. }
            | Event::SpindleOrient { .. }
            | Event::LiveToolOn { .. }
            | Event::LiveToolOff
            | Event::FaceInterpolation { .. }
            | Event::CylinderInterpolation { .. } => Err(unsupported(format!("post `{}` does not support mill-turn spindle modes", self.post.id()))),
            Event::ChuckClamp { .. } | Event::SpindleSync { .. } | Event::SpindleRun { .. } | Event::SpindleMove { .. } => {
                Err(unsupported(format!("post `{}` has no part transfer", self.post.id())))
            }
            Event::HeadIndex { b_deg, .. } => self.head_index(*b_deg),
            Event::Tailstock { engage } => self.tailstock(*engage),
            Event::SteadyRest { clamp } => self.steady_rest(*clamp),
            Event::PartsCatcher { extend } => self.parts_catcher(*extend),
            Event::BarFeed { part_length, min_clamp } => self.note_bar_feed(*part_length, *min_clamp),
        }
    }

    /// Remember a bar feed. The line is written with the program-end home, so it stays the last
    /// block before `program_end`. A comment is not written on that line: text that looks like
    /// `XXXX.YYYY` makes a Haas control look for a subprogram and alarm 314.
    fn note_bar_feed(&mut self, part_length: Option<f64>, min_clamp: Option<f64>) -> Result<()> {
        if self.post.lathe.as_ref().and_then(|lathe| lathe.bar_feed.as_ref()).is_none() {
            return Err(unsupported(format!("post `{}` has no bar feeder", self.post.id())));
        }
        self.pending_bar_feed = Some((part_length, min_clamp));
        Ok(())
    }

    /// Home lines, then one bar-feed line. Length words use the same format as X and Z.
    fn write_bar_feed(&mut self) -> Result<()> {
        let (part_length, min_clamp) =
            self.pending_bar_feed.take().ok_or_else(|| unsupported(format!("post `{}` has no bar feeder", self.post.id())))?;
        self.lathe_home()?;
        let bar = self
            .post
            .lathe
            .as_ref()
            .and_then(|lathe| lathe.bar_feed.clone())
            .ok_or_else(|| unsupported(format!("post `{}` has no bar feeder", self.post.id())))?;
        let mut words = vec![bar.code];
        if let Some(length) = part_length {
            let text = self.format_length(length, self.post.decimals.linear)?;
            words.push(format!("{}{text}", bar.part_length_word));
        }
        if let Some(clamp) = min_clamp {
            let text = self.format_length(clamp, self.post.decimals.linear)?;
            words.push(format!("{}{text}", bar.min_clamp_word));
        }
        self.emit_words(&words)
    }

    /// Advance or retract. A post with no `tailstock` block, including a mill post, cannot write the event.
    fn tailstock(&mut self, engage: bool) -> Result<()> {
        let lines = self
            .post
            .lathe
            .as_ref()
            .and_then(|lathe| lathe.tailstock.as_ref())
            .map(|tailstock| if engage { tailstock.advance.clone() } else { tailstock.retract.clone() })
            .ok_or_else(|| unsupported(format!("post `{}` has no tailstock", self.post.id())))?;
        let field_name = if engage { "lathe.tailstock.advance" } else { "lathe.tailstock.retract" };
        self.templates(field_name, &lines, &[("date-free!", "")])?;
        self.tailstock_engaged = engage;
        Ok(())
    }

    /// Clamp or unclamp. A post with no `steady_rest` block, including a mill post, cannot write the event.
    fn steady_rest(&mut self, clamp: bool) -> Result<()> {
        let lines = self
            .post
            .lathe
            .as_ref()
            .and_then(|lathe| lathe.steady_rest.as_ref())
            .map(|steady_rest| if clamp { steady_rest.clamp.clone() } else { steady_rest.unclamp.clone() })
            .ok_or_else(|| unsupported(format!("post `{}` has no steady rest", self.post.id())))?;
        let field_name = if clamp { "lathe.steady_rest.clamp" } else { "lathe.steady_rest.unclamp" };
        self.templates(field_name, &lines, &[("date-free!", "")])?;
        self.steady_rest_clamped = clamp;
        Ok(())
    }

    /// Extend or retract. A post with no `parts_catcher` block, including a mill post, cannot write the event.
    fn parts_catcher(&mut self, extend: bool) -> Result<()> {
        let lines = self
            .post
            .lathe
            .as_ref()
            .and_then(|lathe| lathe.parts_catcher.as_ref())
            .map(|parts_catcher| if extend { parts_catcher.extend.clone() } else { parts_catcher.retract.clone() })
            .ok_or_else(|| unsupported(format!("post `{}` has no parts catcher", self.post.id())))?;
        let field_name = if extend { "lathe.parts_catcher.extend" } else { "lathe.parts_catcher.retract" };
        self.templates(field_name, &lines, &[("date-free!", "")])
    }

    /// Index B. A post with no `b_head` block cannot write the event.
    fn head_index(&mut self, b_deg: f64) -> Result<()> {
        let index = {
            let lathe = self.post.lathe.as_ref().ok_or_else(|| unsupported(format!("post `{}` has no tilting B head", self.post.id())))?;
            let b_head = lathe.b_head.as_ref().ok_or_else(|| unsupported(format!("post `{}` has no tilting B head", self.post.id())))?;
            b_head.index.clone()
        };
        if !b_deg.is_finite() {
            return Err(invalid("number must be finite"));
        }
        let text = format_lathe_number_signed(b_deg, self.post)?;
        self.templates("lathe.b_head.index", &index, &[("b", text.as_str()), ("date-free!", "")])?;
        self.note_transfer_modal(&index, None);
        self.b_deg = b_deg;
        Ok(())
    }

    fn process_words(&self, process: &ProcessKind) -> Result<&ProcessWords> {
        let key = process_key(process);
        if let ProcessKind::Other(name) = process
            && let Some(allowed) = &self.post.auxiliaries
        {
            if !allowed.iter().any(|item| item == name) {
                let list = allowed.join(", ");
                let id = self.post.id();
                return Err(invalid(format!("post `{id}` does not accept auxiliary `{name}`; accepted: {list}")));
            }
            return self.post.process.get(key).ok_or_else(|| invalid(format!("process.{key} has no template")));
        }
        if let Some(words) = self.post.process.get(key) {
            return Ok(words);
        }
        if self.post.auxiliaries.is_none()
            && matches!(process, ProcessKind::Other(_))
            && let Some(words) = self.post.process.get("other")
        {
            return Ok(words);
        }
        Err(invalid(format!("process.{key} has no template")))
    }

    /// `G38.2` is motion group 1 on LinuxCNC, so the next block must restate `G0` or `G1`.
    /// The contact is not a part move: position stays where it was, and `F` becomes modal.
    fn write_probe(&mut self, toward: Option<&Pose>, feed: Option<f64>) -> Result<()> {
        let Some(code) = self.post.probe.as_ref().map(|probe| probe.code.clone()) else {
            return self.comment("probe");
        };
        let Some(pose) = toward else {
            return Err(invalid("probe needs a contact pose"));
        };
        let Some(feed) = feed else {
            return Err(invalid("probe needs a feed"));
        };
        let mut words = vec![code];
        let tip = pose.tip();
        self.push_axes(&mut words, [tip.x(), tip.y(), tip.z()])?;
        self.push_feed(&mut words, Some(feed), true)?;
        self.linear = None;
        self.emit_words(&words)
    }

    fn write_program_stop(&mut self, name: &str) -> Result<()> {
        if let Some(lines) = self.post.program_stop.as_ref().and_then(|stops| stops.get(name)) {
            return self.templates(&format!("program_stop.{name}"), lines, &[]);
        }
        if name.is_empty() { self.comment("program stop") } else { self.comment(&format!("program stop: {}", sanitize(name))) }
    }

    fn pin_text(&self, key: &str) -> String {
        let Some(out) = &self.post.digital_out else {
            return String::new();
        };
        match key {
            "vacuum" => out.vacuum_pin.to_string(),
            "dust" => out.dust_pin.to_string(),
            "abrasive" => out.abrasive_pin.map(|pin| pin.to_string()).unwrap_or_default(),
            "preheat" => out.preheat_pin.map(|pin| pin.to_string()).unwrap_or_default(),
            "cutting_oxygen" => out.cutting_oxygen_pin.map(|pin| pin.to_string()).unwrap_or_default(),
            _ => String::new(),
        }
    }

    fn note_on(&mut self, process: &ProcessKind, speed: &str, power: &str) {
        self.last_speed = speed.to_string();
        self.last_power = power.to_string();
        let key = process_key(process).to_string();
        if let Some(active) = self.on.iter_mut().find(|on| on.key == key) {
            active.speed = speed.to_string();
            active.power = power.to_string();
            return;
        }
        self.on.push(Active { key, speed: speed.to_string(), power: power.to_string() });
    }

    fn note_off(&mut self, process: &ProcessKind) {
        let key = process_key(process);
        self.on.retain(|on| on.key != key);
    }

    /// True when a running process must turn off before a rapid and on again before the next feed.
    fn per_cut(&self) -> bool {
        self.turning.is_none() && self.post.cycles_per_cut()
    }

    /// Turn running processes off before a rapid. `thc.off` is written first, as on an explicit stop.
    fn suspend_processes(&mut self) -> Result<()> {
        if self.on.is_empty() {
            return Ok(());
        }
        self.thc_before_off()?;
        let active = std::mem::take(&mut self.on);
        // Last-on first-off, so an auxiliary such as abrasive stops before the jet.
        for item in active.iter().rev() {
            let lines = self.lines_for_key(&item.key, false)?;
            self.emit_process("process.off", &item.key, &lines, &item.speed, &item.power)?;
        }
        self.suspended.extend(active);
        Ok(())
    }

    /// Turn processes suspended for travel back on before a feed. No pierce dwell is added here.
    fn resume_processes(&mut self) -> Result<()> {
        if self.suspended.is_empty() {
            return Ok(());
        }
        let active = std::mem::take(&mut self.suspended);
        for item in active {
            let lines = self.lines_for_key(&item.key, true)?;
            self.emit_process("process.on", &item.key, &lines, &item.speed, &item.power)?;
            self.last_speed.clone_from(&item.speed);
            self.last_power.clone_from(&item.power);
            self.on.push(item);
        }
        self.arm_thc();
        Ok(())
    }

    fn lines_for_key(&self, key: &str, on: bool) -> Result<Vec<String>> {
        let Some(words) = self.words_for_key(key) else {
            return Err(invalid(format!("process.{key} has no template")));
        };
        Ok(if on { words.on.clone() } else { words.off.clone() })
    }

    /// A post that lists `auxiliaries` does not fall back to `process.other`.
    fn words_for_key(&self, key: &str) -> Option<&ProcessWords> {
        if self.post.auxiliaries.is_some() {
            self.post.process.get(key)
        } else {
            self.post.process.get(key).or_else(|| self.post.process.get("other"))
        }
    }

    fn emit_process(&mut self, field_name: &str, key: &str, lines: &[String], speed: &str, power: &str) -> Result<()> {
        let pin = self.pin_text(key);
        self.templates(field_name, lines, &[("speed", speed), ("power", power), ("pin", pin.as_str()), ("program_name", ""), ("date-free!", "")])
    }

    fn arm_thc(&mut self) {
        if self.post.thc.is_none() {
            return;
        }
        if self.thc_phase == ThcPhase::Idle {
            self.thc_phase = ThcPhase::AwaitDwell;
        }
    }

    fn note_pierce_dwell(&mut self) {
        if self.thc_phase == ThcPhase::AwaitDwell {
            self.thc_phase = ThcPhase::AwaitCut;
        }
    }

    fn thc_before_cut(&mut self) -> Result<()> {
        if self.thc_phase != ThcPhase::AwaitCut {
            return Ok(());
        }
        self.emit_thc(true)?;
        self.thc_phase = ThcPhase::On;
        Ok(())
    }

    fn thc_before_off(&mut self) -> Result<()> {
        if self.thc_phase == ThcPhase::On {
            self.emit_thc(false)?;
        }
        self.thc_phase = ThcPhase::Idle;
        Ok(())
    }

    fn emit_thc(&mut self, on: bool) -> Result<()> {
        let Some(thc) = self.post.thc.clone() else {
            return Ok(());
        };
        let lines = if on { thc.on } else { thc.off };
        let field_name = if on { "thc.on" } else { "thc.off" };
        let speed = self.last_speed.clone();
        let power = self.last_power.clone();
        self.templates(field_name, &lines, &[("speed", speed.as_str()), ("power", power.as_str()), ("program_name", ""), ("date-free!", "")])
    }

    fn lathe_spindle_on(&mut self, params: &ProcessParams) -> Result<()> {
        if self.c_engaged {
            return Err(invalid("turning spindle start while the C axis is engaged"));
        }
        let lathe = self.post.lathe.clone().ok_or_else(|| invalid("lathe spindle needs a lathe post"))?;
        let speed = self.turning.and_then(|turning| turning.binding_for(self.path_index)).and_then(|binding| binding.speed());
        match speed {
            Some(SpindleSpeed::Css { surface_m_per_min, max_rpm }) => {
                let surface = format_lathe_number(surface_m_per_min, self.post)?;
                let max_rpm = format_lathe_number(max_rpm, self.post)?;
                self.templates("lathe.css", &lathe.css, &[("surface", surface.as_str()), ("max_rpm", max_rpm.as_str()), ("date-free!", "")])?;
            }
            Some(SpindleSpeed::Rpm { rpm }) => {
                let rpm = format_lathe_number(rpm, self.post)?;
                self.templates("lathe.rpm", &lathe.rpm, &[("rpm", rpm.as_str()), ("date-free!", "")])?;
            }
            None => {
                let Some(value) = params.speed_value() else {
                    return Err(invalid("lathe spindle speed is missing"));
                };
                let rpm = format_lathe_number(value, self.post)?;
                self.templates("lathe.rpm", &lathe.rpm, &[("rpm", rpm.as_str()), ("date-free!", "")])?;
            }
        }
        let lines = if self.lathe_reversed() { lathe.spindle_ccw } else { lathe.spindle_cw };
        self.templates("lathe.spindle", &lines, &[("date-free!", "")])?;
        self.note_on(&ProcessKind::Spindle, "", "0");
        self.arm_thc();
        Ok(())
    }

    fn lathe_spindle_off(&mut self) -> Result<()> {
        let lines = self.post.lathe.as_ref().map(|lathe| lathe.spindle_off.clone()).unwrap_or_default();
        self.thc_before_off()?;
        self.note_off(&ProcessKind::Spindle);
        self.templates("lathe.spindle_off", &lines, &[("date-free!", "")])
    }

    fn part_transfer(&self) -> Result<crate::def::TransferOutput> {
        self.post
            .lathe
            .as_ref()
            .and_then(|lathe| lathe.transfer.clone())
            .ok_or_else(|| unsupported(format!("post `{}` has no part transfer", self.post.id())))
    }

    fn require_transfer_spindle(&self, spindle: &str, transfer: &crate::def::TransferOutput) -> Result<()> {
        if spindle == "main" || spindle == transfer.spindle {
            Ok(())
        } else {
            Err(unsupported(format!("post `{}` has no spindle `{spindle}`", self.post.id())))
        }
    }

    fn chuck_clamp(&mut self, spindle: &str, clamp: bool) -> Result<()> {
        let transfer = self.part_transfer()?;
        self.require_transfer_spindle(spindle, &transfer)?;
        let (field_name, lines) = if spindle == "main" {
            if clamp { ("lathe.transfer.clamp_main", transfer.clamp_main) } else { ("lathe.transfer.unclamp_main", transfer.unclamp_main) }
        } else if clamp {
            ("lathe.transfer.clamp_sub", transfer.clamp_sub)
        } else {
            ("lathe.transfer.unclamp_sub", transfer.unclamp_sub)
        };
        self.templates(field_name, &lines, &[("date-free!", "")])
    }

    fn spindle_sync(&mut self, engage: bool, phase: Option<f64>) -> Result<()> {
        let transfer = self.part_transfer()?;
        if !engage {
            return self.templates("lathe.transfer.sync_off", &transfer.sync_off, &[("date-free!", "")]);
        }
        if let Some(phase) = phase {
            let text = format_lathe_number(phase, self.post)?;
            return self.templates("lathe.transfer.sync_on_phase", &transfer.sync_on_phase, &[("phase", text.as_str()), ("date-free!", "")]);
        }
        self.templates("lathe.transfer.sync_on", &transfer.sync_on, &[("date-free!", "")])
    }

    /// `rpm` 0 stops. A positive speed on `main` uses the rpm lines and the event's direction.
    /// The secondary spindle uses `sub_cw`, `sub_ccw` or `sub_stop` and does not mark the main spindle on.
    fn spindle_run(&mut self, spindle: &str, rpm: f64, reverse: bool) -> Result<()> {
        let transfer = self.part_transfer()?;
        self.require_transfer_spindle(spindle, &transfer)?;
        // While the sub is selected (Haas G14) the main spindle codes drive it, and the
        // secondary-spindle codes alarm (Haas NGC lathe manual 96-8910 §7.1.8).
        if spindle == "main" || self.on_sub() {
            return self.main_spindle_run(rpm, reverse);
        }
        if rpm == 0.0 {
            return self.templates("lathe.transfer.sub_stop", &transfer.sub_stop, &[("date-free!", "")]);
        }
        let text = format_lathe_number(rpm, self.post)?;
        let (field_name, lines) = if reverse { ("lathe.transfer.sub_ccw", transfer.sub_ccw) } else { ("lathe.transfer.sub_cw", transfer.sub_cw) };
        self.templates(field_name, &lines, &[("rpm", text.as_str()), ("date-free!", "")])
    }

    fn main_spindle_run(&mut self, rpm: f64, reverse: bool) -> Result<()> {
        if rpm == 0.0 {
            return self.lathe_spindle_off();
        }
        if self.c_engaged {
            return Err(invalid("turning spindle start while the C axis is engaged"));
        }
        let lathe = self.post.lathe.clone().ok_or_else(|| invalid("lathe spindle needs a lathe post"))?;
        let text = format_lathe_number(rpm, self.post)?;
        self.templates("lathe.rpm", &lathe.rpm, &[("rpm", text.as_str()), ("date-free!", "")])?;
        let lines = if reverse { lathe.spindle_ccw } else { lathe.spindle_cw };
        self.templates("lathe.spindle", &lines, &[("date-free!", "")])?;
        self.note_on(&ProcessKind::Spindle, "", "0");
        self.arm_thc();
        Ok(())
    }

    /// `machine` selects `move_machine`. A feed otherwise selects `move_feed`. Anything else is a rapid.
    fn spindle_move(&mut self, spindle: &str, z: f64, machine: bool, feed: Option<f64>) -> Result<()> {
        let transfer = self.part_transfer()?;
        self.require_transfer_spindle(spindle, &transfer)?;
        let z_text = format_lathe_number_signed(z, self.post)?;
        if machine {
            self.templates("lathe.transfer.move_machine", &transfer.move_machine, &[("z", z_text.as_str()), ("date-free!", "")])?;
            self.note_transfer_modal(&transfer.move_machine, None);
            return Ok(());
        }
        if let Some(feed) = feed {
            let feed_text = format_lathe_number(feed, self.post)?;
            self.templates(
                "lathe.transfer.move_feed",
                &transfer.move_feed,
                &[("z", z_text.as_str()), ("feed", feed_text.as_str()), ("date-free!", "")],
            )?;
            self.note_transfer_modal(&transfer.move_feed, Some(feed_text.as_str()));
            return Ok(());
        }
        self.templates("lathe.transfer.move_rapid", &transfer.move_rapid, &[("z", z_text.as_str()), ("date-free!", "")])?;
        self.note_transfer_modal(&transfer.move_rapid, None);
        Ok(())
    }

    /// Keep the writer's modal motion aligned with read-back. A `G53` or `G28` line does not change it.
    fn note_transfer_modal(&mut self, lines: &[String], feed_text: Option<&str>) {
        for line in lines {
            let Some(code) = transfer_modal_code(line) else {
                continue;
            };
            self.linear = Some(code);
            if code == "G1"
                && let Some(feed) = feed_text
            {
                self.feed = Some(feed.to_string());
            }
        }
    }

    /// Stop the running spindle, then select or deselect, before this toolpath's first line.
    ///
    /// The active name starts as `main`. A binding to any other name needs `lathe.sub_spindle`
    /// to name that spindle. Entering it writes `select`. Leaving it writes `deselect`.
    fn sync_spindle(&mut self) -> Result<()> {
        let Some(turning) = self.turning else {
            return Ok(());
        };
        let Some(binding) = turning.binding_for(self.path_index) else {
            return Ok(());
        };
        let name = binding.spindle().to_string();
        if name != "main" && !self.is_configured_sub(&name) {
            return Err(unsupported(format!("post `{}` has no spindle `{name}`", self.post.id())));
        }
        if name == self.active_spindle {
            return Ok(());
        }
        if self.spindle_running() {
            self.lathe_spindle_off()?;
        }
        if self.on_sub() {
            self.write_sub_lines(false)?;
        }
        if self.is_configured_sub(&name) {
            self.write_sub_lines(true)?;
        }
        self.active_spindle = name;
        Ok(())
    }

    /// `deselect` before the home and program-end lines when the program finishes on the sub.
    fn deselect_sub_at_end(&mut self) -> Result<()> {
        if self.turning.is_none() || !self.on_sub() {
            return Ok(());
        }
        self.write_sub_lines(false)?;
        self.active_spindle = "main".to_string();
        Ok(())
    }

    fn reject_sub_cycle(&self, event: &Event) -> Result<()> {
        let blocked = matches!(
            event,
            Event::CAxis { .. }
                | Event::SpindleBrake { .. }
                | Event::LiveToolOn { .. }
                | Event::FaceInterpolation { .. }
                | Event::CylinderInterpolation { .. }
        );
        if blocked && self.on_sub() {
            return Err(unsupported(format!(
                "post `{}`: live tooling and C axis on spindle `{}` are not supported",
                self.post.id(),
                self.active_spindle
            )));
        }
        Ok(())
    }

    fn spindle_running(&self) -> bool {
        self.on.iter().any(|active| active.key == "spindle")
    }

    fn on_sub(&self) -> bool {
        self.configured_sub_name().is_some_and(|name| name == self.active_spindle)
    }

    fn is_configured_sub(&self, name: &str) -> bool {
        self.configured_sub_name().is_some_and(|sub| sub == name)
    }

    fn configured_sub_name(&self) -> Option<&str> {
        self.post.lathe.as_ref()?.sub_spindle.as_ref().map(|sub| sub.spindle.as_str())
    }

    /// Negate Z, K, and the arc direction while the active spindle asks for it.
    fn mirror_z(&self) -> bool {
        self.on_sub() && self.post.lathe.as_ref().and_then(|lathe| lathe.sub_spindle.as_ref()).is_some_and(|sub| sub.mirror_z)
    }

    fn write_sub_lines(&mut self, select: bool) -> Result<()> {
        let Some(sub) = self.post.lathe.as_ref().and_then(|lathe| lathe.sub_spindle.clone()) else {
            return Ok(());
        };
        let (field_name, lines) = if select { ("lathe.sub_spindle.select", sub.select) } else { ("lathe.sub_spindle.deselect", sub.deselect) };
        self.templates(field_name, &lines, &[("date-free!", "")])
    }

    fn c_axis(&mut self, engage: bool) -> Result<()> {
        let lathe = self.post.lathe.clone().ok_or_else(|| invalid("C axis needs a lathe post"))?;
        let c_axis = lathe.c_axis.ok_or_else(|| unsupported(format!("post `{}` has no C axis", self.post.id())))?;
        if engage {
            self.templates("lathe.c_axis.engage", &c_axis.engage, &[("date-free!", "")])?;
            self.c_engaged = true;
            // Engage unwinds the spindle (Haas writes `G28 H0.`), so the next face angle starts at 0.
            self.c_continuous = Some(0.0);
        } else {
            self.restore_turn_plane()?;
            self.templates("lathe.c_axis.disengage", &c_axis.disengage, &[("date-free!", "")])?;
            self.c_engaged = false;
            self.c_modal = None;
        }
        Ok(())
    }

    /// Secondary spindle: the event name `sub`, or the name in `transfer` / `sub_spindle`.
    fn is_secondary_spindle(&self, spindle: &str) -> bool {
        if spindle == "sub" {
            return true;
        }
        let Some(lathe) = self.post.lathe.as_ref() else {
            return false;
        };
        lathe.transfer.as_ref().is_some_and(|transfer| transfer.spindle == spindle)
            || lathe.sub_spindle.as_ref().is_some_and(|sub| sub.spindle == spindle)
    }

    fn spindle_brake(&mut self, spindle: &str, clamp: bool) -> Result<()> {
        let lathe = self.post.lathe.clone().ok_or_else(|| invalid("spindle brake needs a lathe post"))?;
        if self.is_secondary_spindle(spindle) {
            let brake = lathe.brake_sub.ok_or_else(|| unsupported(format!("post `{}` has no secondary spindle brake", self.post.id())))?;
            let (field_name, lines) = if clamp { ("lathe.brake_sub.clamp", brake.clamp) } else { ("lathe.brake_sub.release", brake.release) };
            self.templates(field_name, &lines, &[("date-free!", "")])?;
            self.sub_brake_clamped = clamp;
            return Ok(());
        }
        let brake = lathe.brake.ok_or_else(|| unsupported(format!("post `{}` has no spindle brake", self.post.id())))?;
        let (field_name, lines) = if clamp { ("lathe.brake.clamp", brake.clamp) } else { ("lathe.brake.release", brake.release) };
        self.templates(field_name, &lines, &[("date-free!", "")])?;
        self.brake_clamped = clamp;
        Ok(())
    }

    /// `{angle}` is two decimal places. Orienting the secondary spindle while it is selected
    /// (Haas G14) is rejected: M119 alarms under G14.
    fn spindle_orient(&mut self, spindle: &str, angle: f64) -> Result<()> {
        let lathe = self.post.lathe.clone().ok_or_else(|| invalid("spindle orient needs a lathe post"))?;
        let orient = lathe.orient.ok_or_else(|| unsupported(format!("post `{}` has no spindle orient", self.post.id())))?;
        if self.is_secondary_spindle(spindle) && self.on_sub() {
            return Err(invalid("M119 is not allowed under G14"));
        }
        if !angle.is_finite() {
            return Err(invalid("orient angle must be finite"));
        }
        let angle_text = format!("{angle:.2}");
        let (field_name, line) =
            if self.is_secondary_spindle(spindle) { ("lathe.orient.sub", orient.sub) } else { ("lathe.orient.main", orient.main) };
        self.templates(field_name, &[line], &[("angle", angle_text.as_str()), ("date-free!", "")])
    }

    fn live_tool_on(&mut self, rpm: f64, direction: LiveDirection) -> Result<()> {
        let lathe = self.post.lathe.clone().ok_or_else(|| invalid("live tool needs a lathe post"))?;
        let live = lathe.live_tool.ok_or_else(|| unsupported(format!("post `{}` has no live tooling", self.post.id())))?;
        let rpm_text = format_live_rpm(rpm)?;
        if !self.live_feed_written {
            if !live.feed_mode.is_empty() && live.feed_mode != lathe.feed_mode {
                let line = live.feed_mode.clone();
                self.templates("lathe.live_tool.feed_mode", &[line], &[("date-free!", "")])?;
            }
            self.live_feed_written = true;
        }
        let (field_name, lines) = match direction {
            LiveDirection::Forward => ("lathe.live_tool.forward", live.forward),
            LiveDirection::Reverse => ("lathe.live_tool.reverse", live.reverse),
        };
        self.templates(field_name, &lines, &[("rpm", rpm_text.as_str()), ("date-free!", "")])?;
        self.live_on = true;
        Ok(())
    }

    fn live_tool_off(&mut self) -> Result<()> {
        let lathe = self.post.lathe.clone().ok_or_else(|| invalid("live tool needs a lathe post"))?;
        let live = lathe.live_tool.ok_or_else(|| unsupported(format!("post `{}` has no live tooling", self.post.id())))?;
        self.templates("lathe.live_tool.stop", &live.stop, &[("date-free!", "")])?;
        self.live_on = false;
        Ok(())
    }

    fn face_active(&self) -> bool {
        matches!(self.cart, CartMode::Face { .. })
    }

    fn native_interp(&self) -> bool {
        matches!(self.cart, CartMode::Face { native: true } | CartMode::Cylinder { native: true, .. })
    }

    fn interp_fallback(&self) -> bool {
        matches!(self.cart, CartMode::Face { native: false } | CartMode::Cylinder { native: false, .. })
    }

    fn plane_allowed(&self, plane: Plane) -> bool {
        match self.cart {
            CartMode::Face { .. } => matches!(plane, Plane::Xy | Plane::Zx),
            CartMode::Cylinder { .. } => matches!(plane, Plane::Yz | Plane::Zx),
            CartMode::Off => plane == Plane::Zx,
        }
    }

    fn reject_interp_rotary(&self, pose: Pose) -> Result<()> {
        if pose.rotary().is_none() {
            return Ok(());
        }
        let message = match self.cart {
            CartMode::Cylinder { .. } => "cylinder interpolation pose must not carry a rotary angle",
            _ => "face interpolation pose must not carry a rotary angle",
        };
        Err(invalid(message))
    }

    fn face_interpolation(&mut self, on: bool) -> Result<()> {
        if !on {
            if matches!(self.cart, CartMode::Face { .. }) {
                self.end_interpolation()?;
            }
            return Ok(());
        }
        if matches!(self.cart, CartMode::Cylinder { .. }) {
            return Err(invalid("face interpolation while cylinder interpolation is on"));
        }
        if self.prepare_interp(true)? {
            let lines = self.face_lines(true);
            self.templates("lathe.face_interp.on", &lines, &[("date-free!", "")])?;
            self.note_plane(&lines);
            self.cart = CartMode::Face { native: true };
        } else {
            self.cart = CartMode::Face { native: false };
        }
        Ok(())
    }

    fn cylinder_interpolation(&mut self, radius: Option<f64>) -> Result<()> {
        let Some(radius) = radius else {
            if matches!(self.cart, CartMode::Cylinder { .. }) {
                self.end_interpolation()?;
            }
            return Ok(());
        };
        if !(radius.is_finite() && radius > 0.0) {
            return Err(invalid("cylinder interpolation radius must be positive"));
        }
        if matches!(self.cart, CartMode::Face { .. }) {
            return Err(invalid("cylinder interpolation while face interpolation is on"));
        }
        if self.prepare_interp(false)? {
            let lines = self.cylinder_lines(true);
            let radius_text = self.format_length(radius, self.post.decimals.linear)?;
            let diameter_text = self.format_length(radius * 2.0, self.post.decimals.linear)?;
            self.templates(
                "lathe.cylinder_interp.on",
                &lines,
                &[("radius", radius_text.as_str()), ("diameter", diameter_text.as_str()), ("date-free!", "")],
            )?;
            self.note_plane(&lines);
            self.cart = CartMode::Cylinder { radius, native: true };
        } else {
            self.cart = CartMode::Cylinder { radius, native: false };
        }
        Ok(())
    }

    /// `true` when the post has a native block. A missing block with no C axis is reported before
    /// the not-engaged error.
    fn prepare_interp(&self, face: bool) -> Result<bool> {
        let lathe = self.post.lathe.as_ref().ok_or_else(|| invalid("interpolation needs a lathe post"))?;
        let native = if face { lathe.face_interp.is_some() } else { lathe.cylinder_interp.is_some() };
        if !native && lathe.c_axis.is_none() {
            return Err(unsupported(format!("post `{}` has no C axis", self.post.id())));
        }
        if !self.c_engaged {
            let message = if face { "face interpolation needs the C axis engaged" } else { "cylinder interpolation needs the C axis engaged" };
            return Err(invalid(message));
        }
        if self.brake_clamped {
            return Err(invalid("interpolation with the spindle brake clamped; release it first"));
        }
        Ok(native)
    }

    fn face_lines(&self, on: bool) -> Vec<String> {
        self.post
            .lathe
            .as_ref()
            .and_then(|lathe| lathe.face_interp.as_ref())
            .map(|face| if on { face.on.clone() } else { face.off.clone() })
            .unwrap_or_default()
    }

    fn cylinder_lines(&self, on: bool) -> Vec<String> {
        self.post
            .lathe
            .as_ref()
            .and_then(|lathe| lathe.cylinder_interp.as_ref())
            .map(|cylinder| if on { cylinder.on.clone() } else { cylinder.off.clone() })
            .unwrap_or_default()
    }

    fn end_interpolation(&mut self) -> Result<()> {
        match self.cart {
            CartMode::Off => return Ok(()),
            CartMode::Face { native: true } => {
                let lines = self.face_lines(false);
                self.templates("lathe.face_interp.off", &lines, &[("date-free!", "")])?;
                self.note_plane(&lines);
            }
            CartMode::Cylinder { native: true, .. } => {
                let lines = self.cylinder_lines(false);
                self.templates("lathe.cylinder_interp.off", &lines, &[("date-free!", "")])?;
                self.note_plane(&lines);
            }
            CartMode::Face { native: false } | CartMode::Cylinder { native: false, .. } => {}
        }
        self.leave_interp_state();
        Ok(())
    }

    fn leave_interp_state(&mut self) {
        if let Some(tip) = self.part_tip
            && let Ok(rounded) = self.round_xyz(tip)
        {
            self.pos = Some(rounded);
            self.exact = Some(tip);
        }
        self.cart = CartMode::Off;
        self.force_axes = true;
        self.c_modal = None;
        self.linear = None;
    }

    fn note_plane(&mut self, lines: &[String]) {
        if let Some(plane) = header_plane(lines) {
            self.plane = Some(plane);
        }
    }

    fn reject_centre_motion(&self, motion: &ClMotion) -> Result<()> {
        if !self.face_active() {
            return Ok(());
        }
        let end = tip(motion_pose(motion));
        let clearance = match motion {
            ClMotion::Rapid { .. } | ClMotion::Linear { .. } | ClMotion::Thread { .. } => match self.part_tip {
                Some(start) => interp::xy_segment_min(start, end),
                None => end[0].hypot(end[1]),
            },
            ClMotion::Arc { plane, center, sense, .. } => {
                let start = self.part_tip.ok_or_else(|| invalid("arc needs a prior position"))?;
                let center = xyz(*center);
                let sweep = geom::arc_sweep(start, end, center, *plane, *sense, 0.0)?;
                interp::xy_arc_min(start, end, center, *plane, *sense, sweep)
            }
            ClMotion::Helix { plane, center, sense, sweep, .. } => {
                let start = self.part_tip.ok_or_else(|| invalid("arc needs a prior position"))?;
                interp::xy_arc_min(start, end, xyz(*center), *plane, *sense, *sweep)
            }
        };
        interp::reject_centre(clearance)
    }

    fn fallback_motion(&mut self, motion: &ClMotion) -> Result<()> {
        let frame = match self.cart {
            CartMode::Face { native: false } => PolarFrame::Face,
            CartMode::Cylinder { radius, native: false } => PolarFrame::Cylinder { radius },
            _ => return Err(invalid("interpolation fallback is not active")),
        };
        match motion {
            ClMotion::Rapid { to, feed } => {
                self.reject_interp_rotary(*to)?;
                let end = tip(*to);
                self.reject_centre_span(self.part_tip, end)?;
                self.emit_fallback(frame, "G0", line_curve(self.part_tip, end), *feed)
            }
            ClMotion::Linear { to, feed, .. } => {
                self.thc_before_cut()?;
                self.reject_interp_rotary(*to)?;
                let end = tip(*to);
                self.reject_centre_span(self.part_tip, end)?;
                self.emit_fallback(frame, "G1", line_curve(self.part_tip, end), Some(*feed))
            }
            ClMotion::Arc { to, plane, center, sense, feed, .. } => {
                self.thc_before_cut()?;
                self.fallback_arc(frame, *to, *plane, xyz(*center), *sense, None, *feed)
            }
            ClMotion::Helix { to, plane, center, sense, sweep, feed, .. } => {
                self.thc_before_cut()?;
                self.fallback_arc(frame, *to, *plane, xyz(*center), *sense, Some(*sweep), *feed)
            }
            ClMotion::Thread { .. } => Err(invalid("thread move during interpolation")),
        }
    }

    fn fallback_arc(
        &mut self,
        frame: PolarFrame,
        to: Pose,
        plane: Plane,
        center: Xyz,
        sense: campanion_ir::ArcSense,
        sweep: Option<f64>,
        feed: f64,
    ) -> Result<()> {
        self.reject_interp_rotary(to)?;
        if !self.plane_allowed(plane) {
            return Err(invalid("lathe arc must be in the zx plane"));
        }
        let end = tip(to);
        let start = self.part_tip.ok_or_else(|| invalid("arc needs a prior position"))?;
        let sweep = if let Some(sweep) = sweep {
            geom::same_radius(start, end, center, plane, 0.0)?;
            if !(sweep.is_finite() && sweep > 0.0) {
                return Err(invalid("helix sweep must be positive"));
            }
            if sweep > std::f64::consts::TAU * 10_000.0 {
                return Err(invalid("helix has more than 10000 turns"));
            }
            sweep
        } else {
            geom::arc_sweep(start, end, center, plane, sense, 0.0)?
        };
        if self.face_active() {
            interp::reject_centre(interp::xy_arc_min(start, end, center, plane, sense, sweep))?;
        }
        self.emit_fallback(frame, "G1", PolarCurve::Arc { start, end, center, plane, sense, sweep }, Some(feed))
    }

    fn reject_centre_span(&self, start: Option<Xyz>, end: Xyz) -> Result<()> {
        if !self.face_active() {
            return Ok(());
        }
        let clearance = match start {
            Some(start) => interp::xy_segment_min(start, end),
            None => end[0].hypot(end[1]),
        };
        interp::reject_centre(clearance)
    }

    fn emit_fallback(&mut self, frame: PolarFrame, code: &str, curve: PolarCurve, feed: Option<f64>) -> Result<()> {
        self.polar_count = 0;
        let prev = self.c_continuous.unwrap_or(0.0);
        if matches!(curve, PolarCurve::Point { .. }) {
            let end = curve.at(1.0);
            let polar = interp::to_polar(frame, end, prev)?;
            return self.emit_polar(code, polar, end, feed);
        }
        self.polar_count = 0;
        self.emit_span(frame, curve, 0.0, 1.0, prev, code, feed, 0)?;
        Ok(())
    }

    fn emit_span(
        &mut self,
        frame: PolarFrame,
        curve: PolarCurve,
        t0: f64,
        t1: f64,
        prev_c: f64,
        code: &str,
        feed: Option<f64>,
        depth: u32,
    ) -> Result<f64> {
        let start = curve.at(t0);
        let end = curve.at(t1);
        let fits = self.span_fits(frame, start, end, |t| curve.at(t0 + (t1 - t0) * t), prev_c)?;
        if fits || geom::dist3(start, end) <= 1e-9 {
            let polar = interp::to_polar(frame, end, prev_c)?;
            self.emit_polar(code, polar, end, feed)?;
            return Ok(polar.c_deg);
        }
        if !(self.options.arc_tolerance.is_finite() && self.options.arc_tolerance > 0.0) {
            return Err(invalid("arc_tolerance must be positive to linearise an arc"));
        }
        if depth >= 24 || self.polar_count > 100_000 {
            return Err(invalid("arc linearises to more than 100000 segments"));
        }
        let mid = (t0 + t1) * 0.5;
        let mid_c = self.emit_span(frame, curve, t0, mid, prev_c, code, feed, depth + 1)?;
        self.emit_span(frame, curve, mid, t1, mid_c, code, feed, depth + 1)
    }

    /// True when linear interpolation in the polar frame stays within `arc_tolerance` of the real curve.
    fn span_fits<F>(&self, frame: PolarFrame, start: Xyz, end: Xyz, at: F, prev_c: f64) -> Result<bool>
    where
        F: Fn(f64) -> Xyz,
    {
        let tol = self.options.arc_tolerance.max(0.0);
        let p0 = interp::to_polar(frame, start, prev_c)?;
        let p1 = interp::to_polar(frame, end, p0.c_deg)?;
        for t in [0.25_f64, 0.5, 0.75] {
            let radius = p0.radius + (p1.radius - p0.radius) * t;
            let c_deg = p0.c_deg + (p1.c_deg - p0.c_deg) * t;
            let z = p0.z + (p1.z - p0.z) * t;
            if geom::dist3(interp::polar_to_cart(frame, radius, c_deg, z), at(t)) > tol {
                return Ok(false);
            }
        }
        Ok(true)
    }

    fn emit_polar(&mut self, code: &str, polar: PolarTarget, cart: Xyz, feed: Option<f64>) -> Result<()> {
        self.polar_count = self.polar_count.saturating_add(1);
        if self.polar_count > 100_000 {
            return Err(invalid("arc linearises to more than 100000 segments"));
        }
        let posted = Posted { xyz: [polar.radius, 0.0, polar.z], part: cart, angle: None, c: Some(polar.c_deg), axis: Vec3::Z };
        self.linear_move(code, posted, feed)?;
        // `linear_move` stores the written X radius. The part tip stays Cartesian so the next
        // chord is sampled from the original curve.
        self.exact = Some(cart);
        self.part_tip = Some(cart);
        self.c_continuous = Some(polar.c_deg);
        Ok(())
    }

    /// Cancel interpolation, stop a live tool that is still running, release a clamped brake,
    /// then disengage a C axis that is still engaged.
    ///
    /// Those lines are written after the footer and before [`Self::lathe_home`]. Interpolation
    /// ends first so G112/G107 cancel while the C axis is still engaged.
    fn finish_mill_turn(&mut self) -> Result<()> {
        self.end_interpolation()?;
        if self.live_on {
            self.live_tool_off()?;
        }
        if self.sub_brake_clamped {
            self.spindle_brake("sub", false)?;
        }
        if self.brake_clamped {
            self.spindle_brake("main", false)?;
        }
        if self.c_engaged {
            self.c_axis(false)?;
        }
        Ok(())
    }

    /// True when this block would write a C word that is not already modal.
    fn c_text_changes(&self, angle: Option<f64>) -> Result<bool> {
        if self.turning.is_none() || !self.c_engaged {
            return Ok(false);
        }
        let Some(angle) = angle else {
            return Ok(false);
        };
        let text = self.format_axis(angle, self.post.decimals.linear)?;
        Ok(self.c_modal.as_deref() != Some(text.as_str()))
    }

    /// True when the formatted C angle differs from the continuous angle already tracked.
    ///
    /// The first word after engage can introduce `C0` without the axis moving. Inverse time
    /// follows this value, not the mere presence of the word.
    fn c_value_changes(&self, angle: Option<f64>) -> Result<bool> {
        if self.turning.is_none() || !self.c_engaged {
            return Ok(false);
        }
        let Some(angle) = angle else {
            return Ok(false);
        };
        let prev = self.c_continuous.unwrap_or(0.0);
        let prev_text = self.format_axis(prev, self.post.decimals.linear)?;
        let next_text = self.format_axis(angle, self.post.decimals.linear)?;
        Ok(prev_text != next_text)
    }

    /// `<letter><angle>` after Z. Modal on the formatted linear-decimal text.
    fn push_c(&mut self, words: &mut Vec<String>, angle: Option<f64>) -> Result<()> {
        if !self.c_text_changes(angle)? {
            return Ok(());
        }
        let Some(angle) = angle else {
            return Ok(());
        };
        if self.brake_clamped && self.c_modal.is_some() {
            return Err(invalid("C move with the spindle brake clamped; release it first"));
        }
        let letter = self
            .post
            .lathe
            .as_ref()
            .and_then(|lathe| lathe.c_axis.as_ref())
            .map(|c_axis| c_axis.letter.clone())
            .ok_or_else(|| unsupported(format!("post `{}` has no C axis", self.post.id())))?;
        let text = self.format_axis(angle, self.post.decimals.linear)?;
        words.push(format!("{letter}{text}"));
        self.c_modal = Some(text);
        self.c_continuous = Some(angle);
        Ok(())
    }

    fn lathe_tool_change(&mut self, tool_id: u32) -> Result<()> {
        self.restore_turn_plane()?;
        self.park_y();
        let lines = self.post.lathe.as_ref().map(|lathe| lathe.tool_change.clone()).unwrap_or_default();
        let tool = tool_id.to_string();
        let tool2 = format!("{tool_id:02}");
        self.templates(
            "lathe.tool_change",
            &lines,
            &[("tool", tool.as_str()), ("tool2", tool2.as_str()), ("offset2", tool2.as_str()), ("date-free!", "")],
        )
    }

    fn lathe_reversed(&self) -> bool {
        let Some(turning) = self.turning else {
            return false;
        };
        let Some(binding) = turning.binding_for(self.path_index) else {
            return false;
        };
        turning.spindle(binding.spindle()).is_some_and(|spindle| spindle.reversed())
    }

    /// Process and coolant off, machine retract, change, optional probe, length offset, coolant
    /// back on. A process that was still running starts again with its speed after the offset,
    /// followed by the spin-up dwell when the user set one. Otherwise the dwell follows the next
    /// spindle start. The next motion is split by [`Self::rapid_after_change`].
    fn safe_tool_change(&mut self, tool_id: u32) -> Result<()> {
        let sequence = self.post.tool_change_sequence.clone().ok_or_else(|| invalid("tool change sequence is missing"))?;
        if self.cutter_comp_on {
            self.end_cutter_comp()?;
        }
        let restart: Vec<Active> = self.on.clone();
        let coolant = self.coolant_on;
        if !restart.is_empty() {
            self.stop_processes()?;
        }
        if coolant.is_some() {
            self.coolant(CoolantMode::Off)?;
        }
        let tool = tool_id.to_string();
        let retract = self.format_length(self.change.retract_or_home(), self.post.decimals.linear)?;
        self.templates("tool_change_sequence.retract", &sequence.retract, &[("retract_z", retract.as_str()), ("date-free!", "")])?;
        let tool_vars = [("tool", tool.as_str()), ("program_name", ""), ("date-free!", "")];
        let lines = self.post.tool_change.clone();
        self.templates("tool_change", &lines, &tool_vars)?;
        if let ToolLength::Probe(probe) = &self.change.length {
            let Some(probe_lines) = sequence.probe.clone() else {
                return Err(unsupported(format!(
                    "post `{}` cannot write a CAMpanion tool-length probe; set the machine's tool_change length to `controller` so the controller's M6 handling measures the tool",
                    self.post.id()
                )));
            };
            let approx = self.change.approx_lengths.get(&tool_id).copied().ok_or_else(|| {
                invalid(format!(
                    "tool {tool_id} has no approx_length; probe length mode needs the operator's approximate tool length to start the probe safely"
                ))
            })?;
            let retract_z = self.change.retract_or_home();
            let start_z = probe.setter_z + approx + probe.clearance;
            if !start_z.is_finite() || start_z > retract_z {
                return Err(invalid(format!(
                    "tool {tool_id}: probe start Z {start_z:.4} (setter_z + approx_length + clearance) is above the tool-change retract Z {retract_z:.4}; check the machine's probe values and the tool's approx_length"
                )));
            }
            let decimals = self.post.decimals.linear;
            let x = self.format_length(probe.x, decimals)?;
            let y = self.format_length(probe.y, decimals)?;
            let start = self.format_length(start_z, decimals)?;
            let travel = self.format_length(probe.clearance + probe.overtravel, decimals)?;
            let setter = self.format_length(probe.setter_z, decimals)?;
            let feed = format_fixed(probe.feed / self.post.length_scale(), self.post.decimals.feed, self.post.trailing_zeros)?;
            let vars = [
                ("tool", tool.as_str()),
                ("probe_x", x.as_str()),
                ("probe_y", y.as_str()),
                ("probe_start_z", start.as_str()),
                ("probe_travel", travel.as_str()),
                ("probe_feed", feed.as_str()),
                ("setter_z", setter.as_str()),
                ("retract_z", retract.as_str()),
                ("date-free!", ""),
            ];
            self.templates("tool_change_sequence.probe", &probe_lines, &vars)?;
            // A probe move leaves the control in its probe motion mode and the feed word changed.
            self.feed = None;
        }
        self.templates("tool_change_sequence.length", &sequence.length, &tool_vars)?;
        self.linear = None;
        self.pos = None;
        self.force_axes = true;
        if let Some(mode) = coolant {
            self.coolant(mode)?;
        }
        self.spin_up_pending = self.change.spin_up_dwell.is_some();
        for active in restart {
            let Some(words) = self.words_for_key(&active.key) else {
                return Err(invalid(format!("process.{} has no template", active.key)));
            };
            let on = words.on.clone();
            self.on.push(active.clone());
            self.emit_process("process.on", &active.key, &on, &active.speed, &active.power)?;
            if self.spin_up_pending && active.key == "spindle" {
                self.spin_up_pending = false;
                if let Some(seconds) = self.change.spin_up_dwell {
                    self.dwell(seconds)?;
                }
            }
        }
        self.after_change = true;
        Ok(())
    }

    /// Process and coolant off, machine retract with the outgoing head's Z, the incoming head's
    /// corridor, the outgoing head's park lines, then the incoming head's activate and offset
    /// lines. Every line between the two marker comments is the user's or the post's
    /// `head_change` block. The next motion is split by [`Self::rapid_after_change`].
    fn head_change(&mut self, from: Option<&str>, to: &str) -> Result<()> {
        let Some(words) = self.post.head_change.clone() else {
            return Err(unsupported(format!(
                "post `{}` has no head-change sequence, so a job on more than one head cannot be posted with it; use a post that has one (linuxcnc, linuxcnc_router, plasma or grbl)",
                self.post.id()
            )));
        };
        let incoming = self.heads.head(to).ok_or_else(|| {
            invalid(format!(
                "head `{to}` has no head_change setup in the machine profile; enter its offset lines before posting a job on more than one head"
            ))
        })?;
        if incoming.offset.is_empty() {
            return Err(invalid(format!(
                "head `{to}` has no head_change offset lines; enter the line that applies its offset (CAMpanion does not write offset values)"
            )));
        }
        let outgoing = match from {
            Some(id) => Some(self.heads.head(id).ok_or_else(|| invalid(format!("head `{id}` has no head_change setup in the machine profile")))?),
            None => None,
        };
        if self.cutter_comp_on {
            self.end_cutter_comp()?;
        }
        if !self.on.is_empty() || !self.suspended.is_empty() {
            self.stop_processes()?;
        }
        if self.coolant_on.is_some() {
            self.coolant(CoolantMode::Off)?;
        }
        let label = match from {
            Some(from) => format!("{HEAD_CHANGE_BEGIN}{} TO {}", sanitize(from), sanitize(to)),
            None => format!("{HEAD_CHANGE_BEGIN}TO {}", sanitize(to)),
        };
        self.comment(&label)?;
        let retract_z = outgoing.map_or(incoming.retract_z, |head| head.retract_z).unwrap_or(0.0);
        let retract = self.format_length(retract_z, self.post.decimals.linear)?;
        self.templates("head_change.retract", &words.retract, &[("retract_z", retract.as_str()), ("date-free!", "")])?;
        for point in &incoming.corridor {
            let x = self.format_length(point[0], self.post.decimals.linear)?;
            let y = self.format_length(point[1], self.post.decimals.linear)?;
            self.templates("head_change.waypoint", &words.waypoint, &[("x", x.as_str()), ("y", y.as_str()), ("date-free!", "")])?;
        }
        let mut user: Vec<String> = Vec::new();
        if let Some(head) = outgoing {
            user.extend(head.park.iter().cloned());
        }
        user.extend(incoming.activate.iter().cloned());
        user.extend(incoming.offset.iter().cloned());
        for line in user {
            self.emit_line(line.trim())?;
        }
        self.comment(HEAD_CHANGE_END)?;
        self.linear = None;
        self.feed = None;
        self.pos = None;
        self.force_axes = true;
        self.after_change = true;
        Ok(())
    }

    /// First move after a safe tool change: `G0 X Y` (and the rotary word) at the retract height,
    /// then the full rapid that lowers Z.
    fn rapid_after_change(&mut self, to: Pose, feed: Option<f64>) -> Result<()> {
        let posted = self.posted_end(to)?;
        let letters: Vec<char> = self.post.axis_letters.chars().collect();
        let (Some(&lx), Some(&ly)) = (letters.first(), letters.get(1)) else {
            return Err(invalid("axis letters are missing"));
        };
        let rounded = self.round_xyz(posted.xyz)?;
        let x = self.format_length(rounded[0], self.post.decimals.linear)?;
        let y = self.format_length(rounded[1], self.post.decimals.linear)?;
        let mut words = vec!["G0".to_string(), format!("{lx}{x}"), format!("{ly}{y}")];
        self.push_rotary(&mut words, posted.angle)?;
        self.emit_words(&words)?;
        self.linear = Some("G0");
        self.angle = posted.angle;
        self.pos = None;
        self.force_axes = true;
        self.linear_move("G0", posted, feed)
    }

    fn stop_processes(&mut self) -> Result<()> {
        // A per-cut rapid already stopped these. The program end must not start them again.
        self.suspended.clear();
        self.thc_before_off()?;
        let on = std::mem::take(&mut self.on);
        for active in on {
            if self.turning.is_some() && active.key == "spindle" {
                let lines = self.post.lathe.as_ref().map(|lathe| lathe.spindle_off.clone()).unwrap_or_default();
                self.templates("lathe.spindle_off", &lines, &[("date-free!", "")])?;
                continue;
            }
            let Some(words) = self.words_for_key(&active.key) else {
                return Err(invalid(format!("process.{} has no template", active.key)));
            };
            let off = words.off.clone();
            self.emit_process("process.off", &active.key, &off, &active.speed, &active.power)?;
        }
        Ok(())
    }

    fn dwell(&mut self, seconds: f64) -> Result<()> {
        if !(seconds.is_finite() && seconds >= 0.0) {
            return Err(invalid("dwell must be >= 0"));
        }
        // Mach4 rejects zero dwell words. An explicit zero IR delay is a no-op,
        // but a positive delay must not disappear through output rounding.
        if self.post.dwell.decimal_seconds && seconds == 0.0 {
            return Ok(());
        }
        let value = if self.post.dwell.unit == "ms" { seconds * 1000.0 } else { seconds };
        let mut text = format_fixed(value, self.post.decimals.dwell, self.post.trailing_zeros)?;
        if self.post.dwell.decimal_seconds && text.bytes().all(|b| b == b'0' || b == b'.') {
            return Err(invalid("positive dwell rounds to zero at the post's dwell precision"));
        }
        if self.post.dwell.decimal_seconds && !text.contains('.') {
            text.push_str(".0");
        }
        self.emit_line(&format!("G4 {}{text}", self.post.dwell.word))
    }

    fn coolant(&mut self, mode: CoolantMode) -> Result<()> {
        match mode {
            CoolantMode::Flood | CoolantMode::Mist => self.coolant_on = Some(mode),
            CoolantMode::Off => self.coolant_on = None,
            CoolantMode::Air | CoolantMode::ThroughTool | CoolantMode::Assist => {}
        }
        let lines = match mode {
            CoolantMode::Flood => self.post.coolant.flood.clone(),
            CoolantMode::Mist => self.post.coolant.mist.clone(),
            CoolantMode::Off => self.post.coolant.off.clone(),
            CoolantMode::Air => return self.comment("coolant air"),
            CoolantMode::ThroughTool => return self.comment("coolant through tool"),
            CoolantMode::Assist => return self.comment("coolant assist"),
        };
        self.templates("coolant", &lines, &[("program_name", ""), ("date-free!", "")])
    }

    fn require_cutter_comp(&self, mode: CompensationMode) -> Result<()> {
        let side = match mode {
            CompensationMode::ControllerLeft => "left",
            CompensationMode::ControllerRight => "right",
            CompensationMode::Computed | CompensationMode::Off => return Ok(()),
        };
        if self.post.cutter_comp.is_none() {
            return Err(unsupported(format!("controller {side} compensation is not supported")));
        }
        Ok(())
    }

    fn ensure_cutter_comp(&mut self) -> Result<()> {
        if self.cutter_comp_on {
            return Ok(());
        }
        let Some(mode) = self.pending_cutter_comp else {
            return Ok(());
        };
        let Some(comp) = self.post.cutter_comp.clone() else {
            return self.require_cutter_comp(mode);
        };
        let (field, lines) = match mode {
            CompensationMode::ControllerLeft => ("cutter_comp.left", comp.left),
            CompensationMode::ControllerRight => ("cutter_comp.right", comp.right),
            CompensationMode::Computed | CompensationMode::Off => return Ok(()),
        };
        let tool = self.cutter_comp_tool(&lines, &comp.off)?;
        self.templates(field, &lines, &[("tool", tool.as_str()), ("program_name", ""), ("date-free!", "")])?;
        self.cutter_comp_on = true;
        Ok(())
    }

    fn end_cutter_comp(&mut self) -> Result<()> {
        if !self.cutter_comp_on {
            return Ok(());
        }
        let Some(comp) = self.post.cutter_comp.clone() else {
            self.cutter_comp_on = false;
            return Ok(());
        };
        let tool = self.cutter_comp_tool(&comp.left, &comp.off)?;
        self.templates("cutter_comp.off", &comp.off, &[("tool", tool.as_str()), ("program_name", ""), ("date-free!", "")])?;
        self.cutter_comp_on = false;
        Ok(())
    }

    fn cutter_comp_tool(&self, on_lines: &[String], off_lines: &[String]) -> Result<String> {
        match self.tool_id {
            Some(id) => Ok(id.to_string()),
            None => {
                let named = on_lines.iter().chain(off_lines).any(|line| line.contains("{tool}"));
                if named {
                    Err(invalid("cutter compensation needs a tool number for {tool}, but the toolpath has no tool"))
                } else {
                    Ok(String::new())
                }
            }
        }
    }

    fn comment(&mut self, text: &str) -> Result<()> {
        let clean = sanitize(text);
        if clean.is_empty() {
            return Ok(());
        }
        match self.post.comments.style.as_str() {
            "paren" => self.emit_line(&format!("({clean})")),
            "semicolon" => self.emit_line(&format!("; {clean}")),
            _ => Ok(()),
        }
    }

    /// [`GENERIC_OUTPUT_NOTICE`] in the post's comment style, without sequence numbers.
    fn generic_notice(&mut self) -> Result<()> {
        for text in GENERIC_OUTPUT_NOTICE {
            let line = match self.post.comments.style.as_str() {
                "paren" => format!("({text})"),
                "semicolon" => format!("; {text}"),
                _ => continue,
            };
            if let Some(limit) = self.post.max_line_length
                && line.chars().count() > limit as usize
            {
                return Err(invalid(format!("line exceeds max_line_length {limit}")));
            }
            self.out.push_str(&line);
            self.out.push('\n');
        }
        Ok(())
    }

    fn templates(&mut self, field_name: &str, lines: &[String], vars: &[(&str, &str)]) -> Result<()> {
        for line in lines {
            let prepared = omit_absent_speed(line, vars);
            let text = substitute(field_name, &prepared, vars)?;
            if meaningless(&text) {
                continue;
            }
            self.emit_line(&text)?;
        }
        Ok(())
    }

    fn emit_words(&mut self, words: &[String]) -> Result<()> {
        self.emit_line(&words.join(" "))
    }

    fn emit_line(&mut self, body: &str) -> Result<()> {
        let mut line = String::new();
        if self.post.line_numbers.enabled && !unnumbered_tape_line(body) {
            line.push_str(&self.post.line_numbers.prefix);
            line.push_str(&self.line_no.to_string());
            self.line_no = self.line_no.saturating_add(self.post.line_numbers.step);
            if !body.is_empty() {
                line.push(' ');
                line.push_str(body);
            }
        } else {
            line.push_str(body);
        }
        if let Some(limit) = self.post.max_line_length
            && line.chars().count() > limit as usize
        {
            return Err(invalid(format!("line exceeds max_line_length {limit}")));
        }
        self.out.push_str(&line);
        self.out.push('\n');
        Ok(())
    }
}

fn format_param(value: Option<f64>) -> Result<f64> {
    let value = value.unwrap_or(0.0);
    if value.is_finite() && value >= 0.0 { Ok(value) } else { Err(invalid("process speed or power must be >= 0")) }
}

fn program_has_move_power(program: &Program) -> bool {
    program.toolpaths().iter().any(|path| path.blocks().iter().any(|block| matches!(block, ClBlock::Motion(motion) if motion.power().is_some())))
}

/// Scaled S text for a known IR power. Refuses a post that has no `power_scale`.
pub(crate) fn format_move_power(post: &PostDef, power: f64) -> Result<String> {
    if post.power_scale.is_none() {
        return Err(invalid("per-move power needs a post with power_scale"));
    }
    let (text, missing) = format_power(post, Some(power))?;
    debug_assert!(!missing);
    Ok(text)
}

/// `{power}` text for a process-on line.
///
/// With `power_scale`, the text is the integer `ir_power * power_scale`. A missing power is
/// written as `S0` (beam off) and flagged so the caller can comment the file and warn; it is
/// never filled at full scale. Without a scale the raw power is written with the feed decimals,
/// and a missing power is `0`.
fn format_power(post: &PostDef, power: Option<f64>) -> Result<(String, bool)> {
    let Some(scale) = post.power_scale else {
        let text = format_fixed(format_param(power)?, post.decimals.feed, post.trailing_zeros)?;
        return Ok((text, false));
    };
    let (value, missing) = match power {
        Some(value) => (value, false),
        None => (0.0, true),
    };
    if !(value.is_finite() && value >= 0.0) {
        return Err(invalid("process speed or power must be >= 0"));
    }
    let text = format_fixed(value * scale, 0, false)?;
    Ok((text, missing))
}

/// Live-tool `{rpm}`: rounded half away from zero, written with no decimal point.
fn format_live_rpm(rpm: f64) -> Result<String> {
    if !(rpm.is_finite() && rpm > 0.0 && rpm <= 100_000.0) {
        return Err(invalid("live tool rpm must be positive and at most 100000"));
    }
    let whole = rpm.round();
    if !(whole.is_finite() && (0.0..=100_000.0).contains(&whole)) {
        return Err(invalid("live tool rpm must be positive and at most 100000"));
    }
    Ok(format!("{}", whole as u64))
}

/// `{surface}`, `{max_rpm}` and `{rpm}`. A whole number is an integer. Anything else uses the feed decimals.
fn format_lathe_number(value: f64, post: &PostDef) -> Result<String> {
    if !(value.is_finite() && value >= 0.0) {
        return Err(invalid("spindle speed must be >= 0"));
    }
    let nearest = value.round();
    if (value - nearest).abs() <= 1e-6 { format_fixed(nearest, 0, false) } else { format_fixed(value, post.decimals.feed, post.trailing_zeros) }
}

/// Signed `{z}`. A whole number is an integer. A negative zero is `0`.
fn format_lathe_number_signed(value: f64, post: &PostDef) -> Result<String> {
    if !value.is_finite() {
        return Err(invalid("number must be finite"));
    }
    if value < 0.0 {
        let text = format_lathe_number(-value, post)?;
        if text == "0" { Ok(text) } else { Ok(format!("-{text}")) }
    } else {
        format_lathe_number(value, post)
    }
}

/// Motion code a transfer template leaves modal, when the line is not a machine move.
fn transfer_modal_code(line: &str) -> Option<&'static str> {
    let mut motion = None;
    let mut machine = false;
    for word in line.split_whitespace() {
        let upper = word.to_ascii_uppercase();
        if upper == "G28" || upper == "G53" {
            machine = true;
        }
        if upper == "G0" || upper == "G00" {
            motion = Some("G0");
        } else if upper == "G1" || upper == "G01" {
            motion = Some("G1");
        }
    }
    if machine { None } else { motion }
}

/// Spindle speed is a whole number of revolutions (`S12000`). An absent speed is an empty string
/// so [`omit_absent_speed`] can drop the `S` word instead of writing `S0`.
fn format_speed(value: Option<f64>) -> Result<String> {
    let Some(value) = value else {
        return Ok(String::new());
    };
    if !(value.is_finite() && value >= 0.0) {
        return Err(invalid("process speed or power must be >= 0"));
    }
    format_fixed(value, 0, false)
}

/// `M3 S{speed}` becomes `M3` when the process has no speed. A present speed, including zero, stays.
fn omit_absent_speed(line: &str, vars: &[(&str, &str)]) -> String {
    let absent = vars.iter().any(|(key, value)| *key == "speed" && value.is_empty());
    if !absent {
        return line.to_string();
    }
    let mut out = String::new();
    for word in line.split_whitespace() {
        if word == "S{speed}" {
            continue;
        }
        if !out.is_empty() {
            out.push(' ');
        }
        out.push_str(word);
    }
    out
}

fn process_key(kind: &ProcessKind) -> &str {
    match kind {
        ProcessKind::Spindle => "spindle",
        ProcessKind::Torch => "torch",
        ProcessKind::Laser => "laser",
        ProcessKind::Extruder => "extruder",
        ProcessKind::Knife => "knife",
        ProcessKind::Other(name) => name.as_str(),
    }
}

/// One TCP sample. `original` poses are the IR samples and compare equal to those poses.
/// Inserted samples are the part-frame midpoint and the forward axis of the lerped angles.
#[derive(Clone, Copy)]
struct TcpOut {
    pose: ToolPose,
    joints: Joints,
    original: bool,
}

/// Part-frame subdivision for TCP.
///
/// The control linearly interpolates the programmed tip and linearly interpolates the rotary
/// words. The tool axis along that move is the forward kinematics of the interpolated angles at
/// tool length 0. The tip therefore lies on the chord, so `chord_tol` does not insert samples on
/// a straight move. A sample is inserted when that forward axis leaves the slerp of the endpoint
/// forward axes by more than `axis_tol_deg`. Arcs are already chorded in the part frame.
fn subdivide_tcp(
    setup: &FiveAxisSetup,
    toolpath: &str,
    poses: &[ToolPose],
    joints: &[Joints],
    chord_tol_mm: f64,
    axis_tol_deg: f64,
) -> Result<Vec<TcpOut>> {
    if poses.len() != joints.len() {
        return Err(invalid(format!("toolpath `{toolpath}` poses and joints differ in length")));
    }
    let Some((&first_pose, rest_poses)) = poses.split_first() else {
        return Ok(Vec::new());
    };
    let Some((&first_joints, rest_joints)) = joints.split_first() else {
        return Ok(Vec::new());
    };
    let kin = &setup.kinematics;
    let mut out = Vec::with_capacity(poses.len());
    out.push(TcpOut { pose: first_pose, joints: first_joints, original: true });
    let mut prev_pose = first_pose;
    let mut prev_joints = first_joints;
    let mut inserted = 0usize;
    for (&pose, &end_joints) in rest_poses.iter().zip(rest_joints) {
        // Right half is pushed first so the left half is refined next. One segment finishes
        // before the next starts, so the samples stay in path order.
        let mut stack = vec![(prev_pose, prev_joints, pose, end_joints, true)];
        while let Some((left_pose, left_joints, right_pose, right_joints, right_original)) = stack.pop() {
            if tcp_segment_ok(kin, left_pose, left_joints, right_pose, right_joints, chord_tol_mm, axis_tol_deg)? {
                out.push(TcpOut { pose: right_pose, joints: right_joints, original: right_original });
                continue;
            }
            let mid_angles = lerp_angles(left_joints.angles, right_joints.angles);
            if angles_close(mid_angles, left_joints.angles) || angles_close(mid_angles, right_joints.angles) {
                out.push(TcpOut { pose: right_pose, joints: right_joints, original: right_original });
                continue;
            }
            inserted = inserted.saturating_add(1);
            if inserted > 10_000 {
                return Err(invalid(format!("toolpath `{toolpath}` inserts more than 10000 poses")));
            }
            let mid_tip = lerp_vec3(left_pose.tip, right_pose.tip, 0.5)?;
            let mid_axis = tcp_fk_axis(kin, mid_angles)?;
            let mid_pose = ToolPose { tip: mid_tip, axis: mid_axis };
            let mid_joints = Joints { xyz: mid_tip, angles: mid_angles };
            stack.push((mid_pose, mid_joints, right_pose, right_joints, right_original));
            stack.push((left_pose, left_joints, mid_pose, mid_joints, false));
        }
        prev_pose = pose;
        prev_joints = end_joints;
    }
    Ok(out)
}

fn tcp_segment_ok(
    kin: &campanion_ir::Kinematics,
    left_pose: ToolPose,
    left_joints: Joints,
    right_pose: ToolPose,
    right_joints: Joints,
    chord_tol_mm: f64,
    axis_tol_deg: f64,
) -> Result<bool> {
    if angles_close(left_joints.angles, right_joints.angles) {
        return Ok(true);
    }
    let left_axis = tcp_fk_axis(kin, left_joints.angles)?;
    let right_axis = tcp_fk_axis(kin, right_joints.angles)?;
    let mid_axis = tcp_fk_axis(kin, lerp_angles(left_joints.angles, right_joints.angles))?;
    let desired = slerp_tool_axis(left_axis, right_axis, 0.5)?;
    let axis_gap = axis_degrees(mid_axis, desired);
    // Both ends are programmed tips. Linear interpolation is the chord, so this gap is zero.
    // `chord_tol` still bounds it. Arc chords were already limited to `chord_tol`.
    let control_tip = lerp_vec3(left_pose.tip, right_pose.tip, 0.5)?;
    let chord_mid = lerp_vec3(left_pose.tip, right_pose.tip, 0.5)?;
    let tip_gap = gap3(control_tip, chord_mid);
    Ok(tip_gap <= chord_tol_mm && axis_gap <= axis_tol_deg)
}

fn tcp_fk_axis(kin: &campanion_ir::Kinematics, angles: [f64; 2]) -> Result<Vec3> {
    let pose = kin.forward(&Joints { xyz: Vec3::ZERO, angles }, 0.0).map_err(|err| invalid(err.to_string()))?;
    Ok(pose.axis)
}

fn lerp_angles(left: [f64; 2], right: [f64; 2]) -> [f64; 2] {
    [left[0] + (right[0] - left[0]) * 0.5, left[1] + (right[1] - left[1]) * 0.5]
}

fn angles_close(left: [f64; 2], right: [f64; 2]) -> bool {
    (left[0] - right[0]).abs() <= 1e-9 && (left[1] - right[1]).abs() <= 1e-9
}

fn lerp_vec3(left: Vec3, right: Vec3, t: f64) -> Result<Vec3> {
    Vec3::new(left.x() + (right.x() - left.x()) * t, left.y() + (right.y() - left.y()) * t, left.z() + (right.z() - left.z()) * t)
        .map_err(|err| invalid(err.to_string()))
}

fn gap3(left: Vec3, right: Vec3) -> f64 {
    let dx = left.x() - right.x();
    let dy = left.y() - right.y();
    let dz = left.z() - right.z();
    (dx * dx + dy * dy + dz * dz).sqrt()
}

fn axis_degrees(left: Vec3, right: Vec3) -> f64 {
    let dot = (left.x() * right.x() + left.y() * right.y() + left.z() * right.z()).clamp(-1.0, 1.0);
    let cx = left.y() * right.z() - left.z() * right.y();
    let cy = left.z() * right.x() - left.x() * right.z();
    let cz = left.x() * right.y() - left.y() * right.x();
    let sine = (cx * cx + cy * cy + cz * cz).sqrt();
    sine.atan2(dot).abs().to_degrees()
}

fn tool_pose(pose: Pose) -> ToolPose {
    ToolPose { tip: pose.tip(), axis: pose.axis() }
}

fn pose_from_tool(pose: ToolPose) -> Result<Pose> {
    Pose::new(pose.tip, pose.axis).map_err(|err| invalid(err.to_string()))
}

fn slerp_tool_axis(start: Vec3, end: Vec3, t: f64) -> Result<Vec3> {
    let start = unit_direction(start).ok_or_else(|| invalid("tool axis is zero"))?;
    let end = unit_direction(end).ok_or_else(|| invalid("tool axis is zero"))?;
    let cosine = (start.x() * end.x() + start.y() * end.y() + start.z() * end.z()).clamp(-1.0, 1.0);
    let theta = cosine.acos();
    let sin_theta = theta.sin();
    if sin_theta <= 1e-12 {
        if cosine > 0.0 {
            return Ok(start);
        }
        let helper = if start.x().abs() > 0.9 { Vec3::Y } else { Vec3::X };
        let cx = start.y() * helper.z() - start.z() * helper.y();
        let cy = start.z() * helper.x() - start.x() * helper.z();
        let cz = start.x() * helper.y() - start.y() * helper.x();
        let side = unit_direction(Vec3::new(cx, cy, cz).unwrap_or(Vec3::X)).unwrap_or(Vec3::X);
        let angle = t * std::f64::consts::PI;
        let (sin_t, cos_t) = angle.sin_cos();
        let x = start.x() * cos_t + side.x() * sin_t;
        let y = start.y() * cos_t + side.y() * sin_t;
        let z = start.z() * cos_t + side.z() * sin_t;
        return unit_direction(Vec3::new(x, y, z).unwrap_or(start)).ok_or_else(|| invalid("tool axis is zero"));
    }
    let w0 = ((1.0 - t) * theta).sin() / sin_theta;
    let w1 = (t * theta).sin() / sin_theta;
    let x = start.x() * w0 + end.x() * w1;
    let y = start.y() * w0 + end.y() * w1;
    let z = start.z() * w0 + end.z() * w1;
    unit_direction(Vec3::new(x, y, z).unwrap_or(start)).ok_or_else(|| invalid("tool axis is zero"))
}

fn tip(pose: Pose) -> Xyz {
    let point = pose.tip();
    [point.x(), point.y(), point.z()]
}

fn line_curve(start: Option<Xyz>, end: Xyz) -> PolarCurve {
    match start {
        Some(start) => PolarCurve::Line { start, end },
        None => PolarCurve::Point { end },
    }
}

fn xyz(point: Vec3) -> Xyz {
    [point.x(), point.y(), point.z()]
}

fn plane_word(plane: Plane) -> &'static str {
    match plane {
        Plane::Xy => "G17",
        Plane::Zx => "G18",
        Plane::Yz => "G19",
    }
}

fn sense_word(sense: campanion_ir::ArcSense) -> &'static str {
    match sense {
        campanion_ir::ArcSense::Cw => "G2",
        campanion_ir::ArcSense::Ccw => "G3",
    }
}

/// In-plane centre offsets only: `I J` on G17, `I K` on G18, `J K` on G19.
/// The helix still carries its axial endpoint (`Z` on G17) from the move itself.
fn plane_centre_words(plane: Plane) -> &'static [(&'static str, usize)] {
    match plane {
        Plane::Xy => &[("I", 0), ("J", 1)],
        Plane::Zx => &[("I", 0), ("K", 2)],
        Plane::Yz => &[("J", 1), ("K", 2)],
    }
}

/// `%` and `O0001` are tape framing, not sequence-numbered blocks.
fn unnumbered_tape_line(body: &str) -> bool {
    let body = body.trim();
    if body == "%" {
        return true;
    }
    let Some(digits) = body.strip_prefix('O') else {
        return false;
    };
    !digits.is_empty() && digits.bytes().all(|byte| byte.is_ascii_digit())
}

fn header_plane(lines: &[String]) -> Option<Plane> {
    let mut plane = None;
    for line in lines {
        for word in line.split_whitespace() {
            match word.to_ascii_uppercase().as_str() {
                "G17" => plane = Some(Plane::Xy),
                "G18" => plane = Some(Plane::Zx),
                "G19" => plane = Some(Plane::Yz),
                _ => {}
            }
        }
    }
    plane
}

fn substitute(field_name: &str, line: &str, vars: &[(&str, &str)]) -> Result<String> {
    let mut out = String::with_capacity(line.len());
    let mut rest = line;
    while let Some(start) = rest.find('{') {
        out.push_str(&rest[..start]);
        let after = &rest[start + 1..];
        let Some(end) = after.find('}') else {
            return Err(invalid(format!("{field_name} has an unclosed '{{'")));
        };
        let key = &after[..end];
        let Some((_, value)) = vars.iter().find(|(name, _)| *name == key) else {
            return Err(invalid(format!("{field_name} has unknown placeholder {{{key}}}")));
        };
        out.push_str(value);
        rest = &after[end + 1..];
    }
    out.push_str(rest);
    Ok(out)
}

fn meaningless(line: &str) -> bool {
    let trimmed = line.trim();
    trimmed.is_empty() || trimmed == "()" || trimmed == ";"
}

/// Mill posts, and lathe posts with no `thread` block, reject a program that contains a thread move.
fn check_thread_support(program: &Program, post: &PostDef) -> Result<()> {
    let has_thread =
        program.toolpaths().iter().any(|path| path.blocks().iter().any(|block| matches!(block, ClBlock::Motion(ClMotion::Thread { .. }))));
    if !has_thread {
        return Ok(());
    }
    match post.lathe.as_ref() {
        None => Err(unsupported(format!("post `{}` does not support threading", post.id()))),
        Some(lathe) if lathe.thread.is_none() => Err(unsupported(format!("post `{}` does not support synchronised threading", post.id()))),
        Some(_) => Ok(()),
    }
}

/// A turning program needs a lathe post, and a lathe post needs a turning program.
///
/// Lathe poses are part-frame XZ outside face and cylinder interpolation unless the post has
/// `lathe.y_axis`: `|y|` above `1e-6` then needs that block, and a rotary setup is rejected. XY
/// arcs are allowed in face mode, YZ arcs in cylinder mode, and both with a Y axis.
fn check_lathe_program(program: &Program, post: &PostDef) -> Result<()> {
    match (program.turning().is_some(), post.is_lathe()) {
        (true, false) => return Err(unsupported(format!("post `{}` is not a lathe post", post.id()))),
        (false, true) => return Err(unsupported(format!("lathe post `{}` needs a turning program", post.id()))),
        _ => {}
    }
    if program.turning().is_none() {
        return Ok(());
    }
    if program.rotary().is_some() {
        return Err(invalid("lathe program cannot have a rotary setup"));
    }
    let has_y = post.lathe.as_ref().is_some_and(|lathe| lathe.y_axis.is_some());
    for (path_i, path) in program.toolpaths().iter().enumerate() {
        let mut face = false;
        let mut cylinder = false;
        for (block_i, block) in path.blocks().iter().enumerate() {
            match block {
                ClBlock::Event(Event::FaceInterpolation { on }) => {
                    face = *on;
                    if *on {
                        cylinder = false;
                    }
                }
                ClBlock::Event(Event::CylinderInterpolation { radius }) => {
                    cylinder = radius.is_some();
                    if cylinder {
                        face = false;
                    }
                }
                _ => {}
            }
            if let Some(pose) = pose_of_block(block) {
                let y = pose.tip().y();
                if !y.is_finite() {
                    return Err(invalid(format!("toolpath {path_i} block {block_i} lathe pose y must be finite")));
                }
                if !face && !cylinder && y.abs() > 1e-6 && !has_y {
                    return Err(unsupported(format!("post `{}` has no Y axis", post.id())));
                }
            }
            if let ClBlock::Motion(ClMotion::Arc { plane, .. } | ClMotion::Helix { plane, .. }) = block {
                let allowed = if face {
                    matches!(plane, Plane::Xy | Plane::Zx)
                } else if cylinder {
                    matches!(plane, Plane::Yz | Plane::Zx)
                } else {
                    *plane == Plane::Zx || has_y
                };
                if !allowed {
                    return Err(invalid("lathe arc must be in the zx plane"));
                }
            }
        }
    }
    Ok(())
}

fn axis_along_x(axis: Vec3) -> bool {
    axis.x().abs() > 0.5 && axis.x().abs() >= axis.z().abs()
}

fn axis_along_z(axis: Vec3) -> bool {
    axis.z().abs() > 0.5 && axis.z().abs() >= axis.x().abs()
}

fn pose_of_block(block: &ClBlock) -> Option<Pose> {
    match block {
        ClBlock::Motion(motion) => Some(motion_pose(motion)),
        ClBlock::Event(Event::Probe { toward, .. }) => *toward,
        ClBlock::Event(_) => None,
    }
}

fn motion_pose(motion: &ClMotion) -> Pose {
    match motion {
        ClMotion::Rapid { to, .. }
        | ClMotion::Linear { to, .. }
        | ClMotion::Arc { to, .. }
        | ClMotion::Helix { to, .. }
        | ClMotion::Thread { to, .. } => *to,
    }
}

fn check_continuous(program: &Program, post: &PostDef) -> Result<()> {
    if !program.toolpaths().iter().any(ClPath::continuous) {
        return Ok(());
    }
    if !post.has_continuous_five_axis() {
        return Err(continuous_unsupported(post));
    }
    if program.five_axis().is_none() {
        return Err(invalid("program has a continuous toolpath but no kinematics"));
    }
    Ok(())
}

fn continuous_unsupported(post: &PostDef) -> crate::error::PostError {
    unsupported(format!("post `{}` has no continuous five-axis output", post.id()))
}

/// A tilted mill axis needs `five_axis` on the post and kinematics on the program.
fn check_tilted_plane(program: &Program, post: &PostDef) -> Result<()> {
    if program.turning().is_some() || program.rotary().is_some() {
        return Ok(());
    }
    let tilted = tool_axis_tilted(program);
    let Some(spec) = &post.five_axis else {
        if tilted {
            return Err(unsupported(format!("post `{}` has no tilted-plane output", post.id())));
        }
        return Ok(());
    };
    let Some(setup) = program.five_axis() else {
        if tilted {
            return Err(invalid("program has tilted tool axes but no kinematics"));
        }
        return Ok(());
    };
    if spec.mode == FiveAxisMode::Work
        && setup.kinematics.rotaries.iter().any(|joint| joint.carrier == Carrier::Head)
        && program.toolpaths().iter().any(|path| !path.continuous())
    {
        return Err(unsupported(format!("post `{}` work mode needs table rotaries only", post.id())));
    }
    Ok(())
}

fn tool_axis_tilted(program: &Program) -> bool {
    program.toolpaths().iter().any(|path| path.blocks().iter().any(block_axis_tilted))
}

fn block_axis_tilted(block: &ClBlock) -> bool {
    let ClBlock::Motion(motion) = block else {
        return false;
    };
    axis_apart(motion_pose(motion).axis(), Vec3::Z)
}

fn axis_apart(a: Vec3, b: Vec3) -> bool {
    let dx = a.x() - b.x();
    let dy = a.y() - b.y();
    let dz = a.z() - b.z();
    dx * dx + dy * dy + dz * dz > 1e-18
}

fn angle_at(angles: [f64; 2], index: usize) -> f64 {
    match index {
        0 => angles[0],
        1 => angles[1],
        _ => 0.0,
    }
}

fn vec3_of(point: Xyz) -> Result<Vec3> {
    Vec3::new(point[0], point[1], point[2]).map_err(|err| invalid(err.to_string()))
}

/// Table rotations about the origin, outer joint last. Pivots are ignored.
fn table_about_origin(kinematics: &campanion_ir::Kinematics, angles: [f64; 2], mut point: Vec3) -> Vec3 {
    let mut table = Vec::new();
    for (index, joint) in kinematics.rotaries.iter().enumerate() {
        if joint.carrier == Carrier::Table {
            table.push((index, joint.axis));
        }
    }
    for (index, axis) in table.into_iter().rev() {
        point = rotate_about_origin(axis, point, angle_at(angles, index));
    }
    point
}

/// Right-handed rotation of `point` about a unit `axis` through the origin.
fn rotate_about_origin(axis: Vec3, point: Vec3, angle_deg: f64) -> Vec3 {
    let Some(axis) = unit_direction(axis) else {
        return point;
    };
    let theta = angle_deg.to_radians();
    let (sin, cos) = theta.sin_cos();
    let along = axis.x() * point.x() + axis.y() * point.y() + axis.z() * point.z();
    let cx = axis.y() * point.z() - axis.z() * point.y();
    let cy = axis.z() * point.x() - axis.x() * point.z();
    let cz = axis.x() * point.y() - axis.y() * point.x();
    let x = point.x() * cos + cx * sin + axis.x() * along * (1.0 - cos);
    let y = point.y() * cos + cy * sin + axis.y() * along * (1.0 - cos);
    let z = point.z() * cos + cz * sin + axis.z() * along * (1.0 - cos);
    Vec3::new(x, y, z).unwrap_or(point)
}

fn unit_direction(v: Vec3) -> Option<Vec3> {
    let len = (v.x() * v.x() + v.y() * v.y() + v.z() * v.z()).sqrt();
    if !len.is_finite() || len < 1e-12 {
        return None;
    }
    Vec3::new(v.x() / len, v.y() / len, v.z() / len).ok()
}

fn check_rotary_program(program: &Program, post: &PostDef) -> Result<()> {
    // Turning C is a lathe angle, not a mill A/B axis.
    if program.turning().is_some() {
        return Ok(());
    }
    if !poses_use_rotary(program) {
        return Ok(());
    }
    let Some(rotary) = &post.rotary else {
        return Err(unsupported(format!("post `{}` does not support a rotary axis", post.id())));
    };
    let Some(setup) = program.rotary() else {
        return Err(invalid("rotary angle needs a rotary setup"));
    };
    if rotary.supports(setup.axis()) {
        return Ok(());
    }
    let name = match setup.axis() {
        RotaryAxisKind::A => "a",
        RotaryAxisKind::B => "b",
    };
    Err(unsupported(format!("post `{}` does not support rotary axis `{name}`", post.id())))
}

/// True when the header selects inverse time and does not later cancel it.
fn header_inverse(post: &PostDef) -> bool {
    let Some(rotary) = &post.rotary else {
        return false;
    };
    let on = rotary.inverse_time_on.as_deref();
    let off = rotary.inverse_time_off.as_deref();
    let mut enabled = false;
    for line in &post.header {
        for word in line.split_whitespace() {
            let word = word.to_ascii_uppercase();
            if Some(word.as_str()) == on {
                enabled = true;
            }
            if Some(word.as_str()) == off {
                enabled = false;
            }
        }
    }
    enabled
}

/// True when any cutter-location pose, including a probe target, carries a rotary angle.
fn poses_use_rotary(program: &Program) -> bool {
    program.toolpaths().iter().any(|path| path.blocks().iter().any(block_uses_rotary))
}

fn block_uses_rotary(block: &ClBlock) -> bool {
    match block {
        ClBlock::Motion(motion) => motion_uses_rotary(motion),
        ClBlock::Event(Event::Probe { toward: Some(pose), .. }) => pose.rotary().is_some(),
        ClBlock::Event(_) => false,
    }
}

fn motion_uses_rotary(motion: &ClMotion) -> bool {
    match motion {
        ClMotion::Rapid { to, .. }
        | ClMotion::Linear { to, .. }
        | ClMotion::Arc { to, .. }
        | ClMotion::Helix { to, .. }
        | ClMotion::Thread { to, .. } => to.rotary().is_some(),
    }
}

fn sanitize(text: &str) -> String {
    let mut out = String::with_capacity(text.len());
    for ch in text.chars() {
        match ch {
            '(' | ')' | ';' => {}
            '\n' | '\r' | '\t' => out.push(' '),
            ch if ch.is_control() => {}
            ch => out.push(ch),
        }
    }
    out
}
