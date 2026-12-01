//! On-disk document: format tag, tools, machine, toolpaths, channel programs and sync points.

use std::collections::{BTreeMap, BTreeSet};

use serde::{Deserialize, Serialize};

use crate::check::{self, optional_name};
use crate::geom::{Pose, Vec3};
use crate::kinematics::FiveAxisSetup;
use crate::machine::{Channel, Machine};
use crate::motion::{AxisBlock, ChannelProgram, ClBlock, ClMotion, ClPath};
use crate::process::{Event, Tool};
use crate::rotary::{RotarySetup, machine_to_part};
use crate::turning::{HeadAxis, TurningSetup};
use crate::{FORMAT_TAG, FORMAT_TAG_V1, FORMAT_TAG_V3, Result, check_format, format_major};

/// How close a pose tool axis must be to the part-frame image of machine +Z at that rotary angle.
const ROTARY_AXIS_TOL: f64 = 1e-6;

/// Slack for a turning pose outside face and cylinder interpolation on a head with no Y axis.
/// X may be negative when a face crosses the axis. A head that carries [`HeadAxis::Y`] may leave
/// the XZ plane by more than this while its C axis is engaged.
const TURNING_PLANE_TOL: f64 = 1e-6;

/// Channels that must arrive together. A sync event waits on this id.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SyncPoint {
    id: u32,
    channels: Vec<u16>,
}

impl SyncPoint {
    pub fn try_new(id: u32, channels: Vec<u16>) -> Result<Self> {
        let sync = Self { id, channels };
        sync.check_local()?;
        Ok(sync)
    }

    pub fn id(&self) -> u32 {
        self.id
    }

    pub fn channels(&self) -> &[u16] {
        &self.channels
    }

    pub(crate) fn check_local(&self) -> Result<()> {
        if self.channels.len() < 2 {
            return Err(check::invalid(format!("sync {} needs at least two channels", self.id)));
        }
        if self.channels.len() > crate::MAX_CHANNELS {
            return Err(check::invalid(format!("sync {} lists too many channels", self.id)));
        }
        let mut seen = BTreeSet::new();
        for channel in &self.channels {
            if !seen.insert(*channel) {
                return Err(check::invalid(format!("sync {} lists channel {channel} twice", self.id)));
            }
        }
        Ok(())
    }
}

/// Most fixtures stored on one program.
pub const MAX_FIXTURES: usize = 64;

/// Axis-aligned box in the part frame. `min` is not above `max` on any axis.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct FixtureBox {
    min: Vec3,
    max: Vec3,
}

impl FixtureBox {
    pub fn min(self) -> Vec3 {
        self.min
    }

    pub fn max(self) -> Vec3 {
        self.max
    }
}

/// Named obstacle in the part frame. An STL fixture is a path and a hash, not the mesh bytes.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Fixture {
    name: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    path: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    hash: Option<String>,
    #[serde(default, rename = "box", skip_serializing_if = "Option::is_none")]
    bounds: Option<FixtureBox>,
}

impl Fixture {
    /// Solid box. `max` is at least `min` on every axis.
    pub fn new_box(name: impl Into<String>, min: Vec3, max: Vec3) -> Result<Self> {
        let fixture = Self { name: name.into(), path: None, hash: None, bounds: Some(FixtureBox { min, max }) };
        fixture.check()?;
        Ok(fixture)
    }

    /// STL reference. The mesh is not stored. `path` ends in `.stl`.
    pub fn new_stl(name: impl Into<String>, path: impl Into<String>, hash: impl Into<String>) -> Result<Self> {
        let fixture = Self { name: name.into(), path: Some(path.into()), hash: Some(hash.into()), bounds: None };
        fixture.check()?;
        Ok(fixture)
    }

    pub fn name(&self) -> &str {
        &self.name
    }

    /// Box corners, when this fixture is a box.
    pub fn bounds(&self) -> Option<FixtureBox> {
        self.bounds
    }

    /// Path and hash, when this fixture is an STL reference.
    pub fn stl(&self) -> Option<(&str, &str)> {
        match (&self.path, &self.hash) {
            (Some(path), Some(hash)) => Some((path.as_str(), hash.as_str())),
            _ => None,
        }
    }

    fn check(&self) -> Result<()> {
        check::required_name(&self.name, "fixture name")?;
        match (&self.bounds, &self.path, &self.hash) {
            (Some(bounds), None, None) => {
                let what_min = "fixture box min";
                let what_max = "fixture box max";
                bounds.min.check(what_min)?;
                bounds.max.check(what_max)?;
                if bounds.max.x() < bounds.min.x() || bounds.max.y() < bounds.min.y() || bounds.max.z() < bounds.min.z() {
                    return Err(check::invalid("fixture box max must be at least min"));
                }
                Ok(())
            }
            (None, Some(path), Some(hash)) => {
                check::text_len(path, check::MAX_TEXT, "fixture path")?;
                if path.is_empty() {
                    return Err(check::invalid("fixture path is empty"));
                }
                if !path.to_ascii_lowercase().ends_with(".stl") {
                    return Err(check::invalid("fixture path must be an STL file"));
                }
                check::required_name(hash, "fixture hash")?;
                Ok(())
            }
            (Some(_), Some(_), _) | (Some(_), _, Some(_)) => Err(check::invalid("fixture cannot have both a mesh and a box")),
            _ => Err(check::invalid("fixture needs a mesh (path and hash) or a box")),
        }
    }
}

/// Largest tool-axis change, in degrees, allowed on one feed of a continuous toolpath.
pub const DEFAULT_MAX_AXIS_STEP_DEG: f64 = 5.0;

fn default_max_axis_step_deg() -> f64 {
    DEFAULT_MAX_AXIS_STEP_DEG
}

fn is_default_max_axis_step(value: &f64) -> bool {
    *value == DEFAULT_MAX_AXIS_STEP_DEG
}

/// Tools, machine, toolpaths and channel programs.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Program {
    #[serde(default)]
    name: Option<String>,
    tools: Vec<Tool>,
    #[serde(default)]
    machine: Option<Machine>,
    toolpaths: Vec<ClPath>,
    channel_programs: Vec<ChannelProgram>,
    syncs: Vec<SyncPoint>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    rotary: Option<RotarySetup>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    turning: Option<TurningSetup>,
    /// Five-axis kinematics. Absent on a 3-axis or rotary-table program.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    five_axis: Option<FiveAxisSetup>,
    /// Part-frame obstacles. Omitted when empty, so a program without fixtures is unchanged.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    fixtures: Vec<Fixture>,
    /// Largest tool-axis change, in degrees, on one feed of a continuous toolpath.
    ///
    /// The value is in `(0, 90]`. The default is 5. Omitted on disk when it is the default,
    /// so a file written before this setting still loads.
    #[serde(default = "default_max_axis_step_deg", skip_serializing_if = "is_default_max_axis_step")]
    max_axis_step_deg: f64,
}

impl Default for Program {
    fn default() -> Self {
        Self {
            name: None,
            tools: Vec::new(),
            machine: None,
            toolpaths: Vec::new(),
            channel_programs: Vec::new(),
            syncs: Vec::new(),
            rotary: None,
            turning: None,
            five_axis: None,
            fixtures: Vec::new(),
            max_axis_step_deg: DEFAULT_MAX_AXIS_STEP_DEG,
        }
    }
}

impl Program {
    pub fn try_new(
        name: Option<String>,
        tools: Vec<Tool>,
        machine: Option<Machine>,
        toolpaths: Vec<ClPath>,
        channel_programs: Vec<ChannelProgram>,
        syncs: Vec<SyncPoint>,
        rotary: Option<RotarySetup>,
    ) -> Result<Self> {
        let program = Self {
            name,
            tools,
            machine,
            toolpaths,
            channel_programs,
            syncs,
            rotary,
            turning: None,
            five_axis: None,
            fixtures: Vec::new(),
            max_axis_step_deg: DEFAULT_MAX_AXIS_STEP_DEG,
        };
        // A thread move, and a pose angle that a later [`Self::with_turning`] reads as C, are legal
        // on this intermediate. [`Self::with_turning`] and [`Document::new`] reject a thread, or an
        // angle, when the finished program still has neither a turning setup nor a rotary setup.
        program.check_structure()?;
        Ok(program)
    }

    pub fn name(&self) -> Option<&str> {
        self.name.as_deref()
    }

    pub fn tools(&self) -> &[Tool] {
        &self.tools
    }

    pub fn machine(&self) -> Option<&Machine> {
        self.machine.as_ref()
    }

    pub fn toolpaths(&self) -> &[ClPath] {
        &self.toolpaths
    }

    /// Append `paths` and re-validate. Tool lists must already be compatible (same ids).
    pub fn extend_toolpaths(mut self, paths: Vec<ClPath>) -> Result<Self> {
        self.toolpaths.extend(paths);
        self.check_structure()?;
        Ok(self)
    }

    /// Replace each toolpath's blocks, one list per toolpath in order, and re-validate.
    pub fn with_blocks(self, block_lists: Vec<Vec<ClBlock>>) -> Result<Self> {
        self.map_toolpaths(block_lists)
    }

    /// Replace each toolpath's blocks and re-validate.
    ///
    /// `block_lists` is one list per toolpath, in order. Name, tool, feeds, tabs, the continuous
    /// flag, the laser-fill flag and the singular cone stay.
    pub(crate) fn map_toolpaths(self, block_lists: Vec<Vec<ClBlock>>) -> Result<Self> {
        if block_lists.len() != self.toolpaths.len() {
            return Err(check::invalid("toolpath block lists do not match the program"));
        }
        let toolpaths = self
            .toolpaths
            .iter()
            .zip(block_lists)
            .map(|(path, blocks)| {
                ClPath::try_new(
                    path.name().map(str::to_string),
                    path.tool_id(),
                    path.compensation(),
                    path.feeds(),
                    path.pierce(),
                    path.tabs().to_vec(),
                    blocks,
                )
                .and_then(|rebuilt| {
                    rebuilt.with_continuous(path.continuous()).with_laser_fill(path.laser_fill()).with_singular_cone_deg(path.singular_cone_deg())
                })
            })
            .collect::<Result<Vec<_>>>()?;
        let program = Self { toolpaths, ..self };
        program.check()?;
        Ok(program)
    }

    pub fn channel_programs(&self) -> &[ChannelProgram] {
        &self.channel_programs
    }

    pub fn syncs(&self) -> &[SyncPoint] {
        &self.syncs
    }

    /// Fourth-axis table setup, when this program uses A or B.
    pub fn rotary(&self) -> Option<&RotarySetup> {
        self.rotary.as_ref()
    }

    /// Set or clear the fourth-axis setup and re-validate the program.
    pub fn with_rotary(self, rotary: Option<RotarySetup>) -> Result<Self> {
        let program = Self { rotary, ..self };
        program.check()?;
        Ok(program)
    }

    /// Five-axis kinematics, when this program names a machine model.
    pub fn five_axis(&self) -> Option<&FiveAxisSetup> {
        self.five_axis.as_ref()
    }

    /// Largest tool-axis step, in degrees, accepted on one feed of a continuous toolpath.
    ///
    /// The default is 5. The verifier uses this limit.
    pub fn max_axis_step_deg(&self) -> f64 {
        self.max_axis_step_deg
    }

    /// Replace [`Self::max_axis_step_deg`] and re-validate.
    ///
    /// `degrees` must be finite and in `(0, 90]`.
    pub fn with_max_axis_step_deg(self, degrees: f64) -> Result<Self> {
        let program = Self { max_axis_step_deg: degrees, ..self };
        program.check()?;
        Ok(program)
    }

    /// Part-frame obstacles. Empty when the program names none.
    pub fn fixtures(&self) -> &[Fixture] {
        &self.fixtures
    }

    /// Replace the fixture list and re-validate.
    pub fn with_fixtures(self, fixtures: Vec<Fixture>) -> Result<Self> {
        let program = Self { fixtures, ..self };
        program.check()?;
        Ok(program)
    }

    /// Store five-axis kinematics and re-validate.
    ///
    /// A program that already has a rotary setup is rejected: the two setups name different machines.
    pub fn with_five_axis(self, setup: FiveAxisSetup) -> Result<Self> {
        let program = Self { five_axis: Some(setup), ..self };
        program.check()?;
        Ok(program)
    }

    /// Lathe setup, when this program is a turning program.
    pub fn turning(&self) -> Option<&TurningSetup> {
        self.turning.as_ref()
    }

    /// Set or clear the lathe setup and re-validate the program.
    pub fn with_turning(self, turning: Option<TurningSetup>) -> Result<Self> {
        let program = Self { turning, ..self };
        program.check()?;
        Ok(program)
    }

    /// True when a toolpath has a [`crate::Event::HeadChange`] or a tool change that names its head.
    #[must_use]
    pub fn uses_v2(&self) -> bool {
        self.toolpaths.iter().any(|path| {
            path.blocks()
                .iter()
                .any(|block| matches!(block, crate::ClBlock::Event(crate::Event::HeadChange { .. } | crate::Event::ToolChange { head: Some(_), .. })))
        })
    }

    /// Whether this program needs `campanion-ir/3`: a feed with `extrude_mm`, or a heater, fan,
    /// layer or feature event.
    pub fn uses_v3(&self) -> bool {
        self.toolpaths.iter().any(|path| {
            path.blocks().iter().any(|block| match block {
                crate::ClBlock::Motion(motion) => motion.extrude_mm().is_some(),
                crate::ClBlock::Event(event) => matches!(
                    event,
                    crate::Event::Heater { .. } | crate::Event::Fan { .. } | crate::Event::Layer { .. } | crate::Event::Feature { .. }
                ),
            })
        })
    }

    pub(crate) fn check(&self) -> Result<()> {
        self.check_structure()?;
        self.check_threads_need_turning()?;
        check_angles_need_a_setup(self)?;
        Ok(())
    }

    fn check_structure(&self) -> Result<()> {
        check_max_axis_step(self.max_axis_step_deg)?;
        optional_name(&self.name, "program name")?;
        check_tools(&self.tools)?;
        check_fixtures(&self.fixtures)?;
        if let Some(machine) = &self.machine {
            machine.check()?;
        }
        if self.rotary.is_some() && self.turning.is_some() {
            return Err(check::invalid("rotary and turning setups cannot be combined yet"));
        }
        if self.rotary.is_some() && self.five_axis.is_some() {
            return Err(check::invalid("a program cannot have both a rotary setup and five-axis kinematics"));
        }
        if let Some(setup) = self.rotary {
            setup.check()?;
        }
        if let Some(setup) = &self.five_axis {
            setup.kinematics.check()?;
        }
        check_rotary_poses(self.rotary.as_ref(), self.turning.is_some(), &self.toolpaths)?;
        if let Some(turning) = &self.turning {
            turning.check()?;
        }
        if self.toolpaths.len() > check::MAX_TOOLPATHS {
            return Err(check::invalid(format!("too many toolpaths: {} > {}", self.toolpaths.len(), check::MAX_TOOLPATHS)));
        }
        let tool_ids: BTreeSet<u32> = self.tools.iter().map(Tool::id).collect();
        for path in &self.toolpaths {
            path.check()?;
            if let Some(tool_id) = path.tool_id()
                && !tool_ids.contains(&tool_id)
            {
                return Err(check::invalid(format!("toolpath references missing tool {tool_id}")));
            }
            for block in path.blocks() {
                if let Some(tool_id) = block.tool_change_id()
                    && !tool_ids.contains(&tool_id)
                {
                    return Err(check::invalid(format!("tool change references missing tool {tool_id}")));
                }
            }
        }
        if let Some(turning) = &self.turning {
            check_turning(turning, &self.toolpaths, &tool_ids, self.machine.as_ref())?;
            check_spindle_modes(turning, &self.toolpaths, &self.channel_programs)?;
        }
        check_channels(&self.machine, &self.channel_programs, &tool_ids)?;
        check_syncs(&self.machine, &self.syncs, &self.channel_programs, &self.toolpaths)?;
        Ok(())
    }

    /// A synchronised thread is a turning move. A program that still has no turning setup is invalid.
    fn check_threads_need_turning(&self) -> Result<()> {
        if self.turning.is_some() {
            return Ok(());
        }
        for (path_i, path) in self.toolpaths.iter().enumerate() {
            for (block_i, block) in path.blocks().iter().enumerate() {
                if matches!(block, ClBlock::Motion(ClMotion::Thread { .. })) {
                    return Err(check::invalid(format!("toolpath {path_i} block {block_i} thread motion needs a turning program")));
                }
            }
        }
        Ok(())
    }
}

fn check_fixtures(fixtures: &[Fixture]) -> Result<()> {
    if fixtures.len() > MAX_FIXTURES {
        return Err(check::invalid(format!("more than {MAX_FIXTURES} fixtures")));
    }
    let mut names = BTreeSet::new();
    for fixture in fixtures {
        fixture.check()?;
        if !names.insert(fixture.name()) {
            return Err(check::invalid(format!("fixture `{}` is listed twice", fixture.name())));
        }
    }
    Ok(())
}

fn check_tools(tools: &[Tool]) -> Result<()> {
    if tools.len() > check::MAX_TOOLS {
        return Err(check::invalid(format!("too many tools: {} > {}", tools.len(), check::MAX_TOOLS)));
    }
    let mut ids = BTreeSet::new();
    for tool in tools {
        tool.check()?;
        if !ids.insert(tool.id()) {
            return Err(check::invalid(format!("duplicate tool id {}", tool.id())));
        }
    }
    Ok(())
}

fn check_channels(machine: &Option<Machine>, programs: &[ChannelProgram], tool_ids: &BTreeSet<u32>) -> Result<()> {
    if programs.is_empty() {
        return Ok(());
    }
    let Some(machine) = machine else {
        return Err(check::invalid("channel program needs a machine"));
    };
    let mut seen = BTreeSet::new();
    for program in programs {
        if !seen.insert(program.channel()) {
            return Err(check::invalid(format!("duplicate program for channel {}", program.channel())));
        }
        let Some(channel) = machine.channels().iter().find(|channel| channel.id() == program.channel()) else {
            return Err(check::invalid(format!("channel program references missing channel {}", program.channel())));
        };
        if program.blocks().len() > check::MAX_BLOCKS {
            return Err(check::invalid(format!("too many blocks: {} > {}", program.blocks().len(), check::MAX_BLOCKS)));
        }
        for block in program.blocks() {
            block.check(channel.axes())?;
            if let Some(tool_id) = block.tool_change_id()
                && !tool_ids.contains(&tool_id)
            {
                return Err(check::invalid(format!("tool change references missing tool {tool_id}")));
            }
        }
    }
    Ok(())
}

fn check_syncs(machine: &Option<Machine>, syncs: &[SyncPoint], programs: &[ChannelProgram], toolpaths: &[ClPath]) -> Result<()> {
    if syncs.len() > check::MAX_SYNCS {
        return Err(check::invalid(format!("too many sync points: {} > {}", syncs.len(), check::MAX_SYNCS)));
    }
    // A cutter-location sync is a lathe channel wait. It does not need a machine or an
    // axis-space channel program. Those programs still require a sync point on the machine.
    let axis_sync = programs.iter().any(|program| program.blocks().iter().any(|block| block.sync_id().is_some()));
    if syncs.is_empty() && !axis_sync {
        return Ok(());
    }
    let Some(machine) = machine else {
        return Err(check::invalid("sync point needs a machine"));
    };
    let channel_ids: BTreeSet<u16> = machine.channels().iter().map(Channel::id).collect();
    let mut sync_ids = BTreeSet::new();
    let mut members: BTreeMap<u32, BTreeSet<u16>> = BTreeMap::new();
    for sync in syncs {
        sync.check_local()?;
        if !sync_ids.insert(sync.id) {
            return Err(check::invalid(format!("duplicate sync id {}", sync.id)));
        }
        for channel in sync.channels() {
            if !channel_ids.contains(channel) {
                return Err(check::invalid(format!("sync {} references missing channel {channel}", sync.id)));
            }
        }
        members.insert(sync.id, sync.channels().iter().copied().collect());
    }
    let mut seen_blocks: BTreeSet<(u16, u32)> = BTreeSet::new();
    for program in programs {
        for block in program.blocks() {
            let Some(id) = block.sync_id() else {
                continue;
            };
            let Some(channels) = members.get(&id) else {
                return Err(check::invalid(format!("sync block {id} has no sync point")));
            };
            if !channels.contains(&program.channel()) {
                return Err(check::invalid(format!("channel {} is not a member of sync {id}", program.channel())));
            }
            if !seen_blocks.insert((program.channel(), id)) {
                return Err(check::invalid(format!("channel {} waits at sync {id} more than once", program.channel())));
            }
        }
    }
    for sync in syncs {
        for channel in sync.channels() {
            if !seen_blocks.contains(&(*channel, sync.id)) {
                return Err(check::invalid(format!("channel {channel} never waits at sync {}", sync.id)));
            }
        }
    }
    for path in toolpaths {
        for block in path.blocks() {
            if let Some(id) = block.sync_id()
                && !sync_ids.contains(&id)
            {
                return Err(check::invalid(format!("sync block {id} has no sync point")));
            }
        }
    }
    Ok(())
}

fn check_rotary_poses(setup: Option<&RotarySetup>, turning: bool, toolpaths: &[ClPath]) -> Result<()> {
    for (path_i, path) in toolpaths.iter().enumerate() {
        for (block_i, block) in path.blocks().iter().enumerate() {
            let Some(pose) = block_pose(block) else {
                continue;
            };
            let Some(angle) = pose.rotary() else {
                continue;
            };
            if turning {
                if angle.abs() > 99_999.0 {
                    return Err(check::invalid(format!("toolpath {path_i} block {block_i} C angle {angle} is outside -99999..=99999")));
                }
                continue;
            }
            // `try_new` has no turning setup yet. [`check_angles_need_a_setup`] rejects an angle on
            // a finished program that also has no rotary setup.
            let Some(setup) = setup else {
                continue;
            };
            if let Some(limits) = setup.limits()
                && !limits.contains(angle)
            {
                return Err(check::invalid(format!(
                    "toolpath {path_i} block {block_i} rotary angle {angle} is outside limits {}..{}",
                    limits.min_deg(),
                    limits.max_deg()
                )));
            }
            let machine_z = Pose::from_parts(Vec3::ZERO, Vec3::Z, None);
            let expected = machine_to_part(setup, machine_z, angle).axis();
            if !vec_within(pose.axis(), expected, ROTARY_AXIS_TOL) {
                return Err(check::invalid(format!("toolpath {path_i} block {block_i} tool axis does not match rotary angle")));
            }
        }
    }
    Ok(())
}

fn check_turning(turning: &TurningSetup, toolpaths: &[ClPath], tool_ids: &BTreeSet<u32>, machine: Option<&Machine>) -> Result<()> {
    for binding in turning.bindings() {
        let index = binding.toolpath();
        if bound_path(toolpaths, index).is_none() {
            return Err(check::invalid(format!("turning binding toolpath {index} is outside 0..{}", toolpaths.len())));
        }
    }
    for insert in turning.inserts() {
        if !tool_ids.contains(&insert.tool_id()) {
            return Err(check::invalid(format!("turning insert references missing tool {}", insert.tool_id())));
        }
    }
    if let Some(machine) = machine {
        let axes: BTreeSet<u8> = machine.axes().iter().map(|axis| axis.id()).collect();
        let channels: BTreeSet<u16> = machine.channels().iter().map(|channel| channel.id()).collect();
        for spindle in turning.spindles() {
            if let Some(axis) = spindle.c_axis()
                && !axes.contains(&axis)
            {
                return Err(check::invalid(format!("turning spindle {} references missing axis {axis}", spindle.name())));
            }
        }
        for binding in turning.bindings() {
            if !channels.contains(&binding.channel()) {
                return Err(check::invalid(format!("turning binding references missing channel {}", binding.channel())));
            }
        }
    }
    for binding in turning.bindings() {
        let index = binding.toolpath();
        let Some(path) = bound_path(toolpaths, index) else {
            return Err(check::invalid(format!("turning binding toolpath {index} is outside 0..{}", toolpaths.len())));
        };
        check_turning_poses(turning, index, path)?;
    }
    Ok(())
}

/// A C-axis event names a spindle that already exists and has a C axis. A brake does too, except
/// spindle `sub`, whose caliper brake does not need a C axis. An orient names a spindle that exists.
fn check_spindle_modes(turning: &TurningSetup, toolpaths: &[ClPath], channels: &[ChannelProgram]) -> Result<()> {
    for path in toolpaths {
        for block in path.blocks() {
            if let ClBlock::Event(event) = block {
                check_spindle_event(turning, event)?;
            }
        }
    }
    for program in channels {
        for block in program.blocks() {
            if let AxisBlock::Event(event) = block {
                check_spindle_event(turning, event)?;
            }
        }
    }
    Ok(())
}

fn check_spindle_event(turning: &TurningSetup, event: &Event) -> Result<()> {
    match event {
        Event::CAxis { spindle, .. } => require_c_axis(turning, spindle),
        Event::SpindleBrake { spindle, .. } if spindle == "sub" => require_spindle(turning, spindle),
        Event::SpindleBrake { spindle, .. } => require_c_axis(turning, spindle),
        Event::SpindleOrient { spindle, .. } => require_spindle(turning, spindle),
        _ => Ok(()),
    }
}

fn require_spindle(turning: &TurningSetup, spindle: &str) -> Result<()> {
    match turning.spindle(spindle) {
        Some(_) => Ok(()),
        None => Err(check::invalid(format!("unknown spindle {spindle}"))),
    }
}

fn require_c_axis(turning: &TurningSetup, spindle: &str) -> Result<()> {
    match turning.spindle(spindle) {
        Some(found) if found.c_axis().is_some() => Ok(()),
        Some(_) => Err(check::invalid(format!("spindle {spindle} has no C axis"))),
        None => Err(check::invalid(format!("unknown spindle {spindle}"))),
    }
}

fn bound_path(toolpaths: &[ClPath], index: u32) -> Option<&ClPath> {
    usize::try_from(index).ok().and_then(|index| toolpaths.get(index))
}

/// `|Y|` above [`TURNING_PLANE_TOL`] is allowed inside face or cylinder interpolation (Y is the
/// Cartesian face coordinate or the unrolled distance). Outside them it needs a head with
/// [`HeadAxis::Y`] and an engaged C axis, and the pose must name that C angle. Successive Y moves
/// may use different angles. C and Y changing in one block is a post error, not an IR error. Arcs
/// in XY and YZ are ordinary motions: this check only looks at the tip.
fn check_turning_poses(turning: &TurningSetup, index: u32, path: &ClPath) -> Result<()> {
    let head_has_y =
        turning.binding_for(index).and_then(|binding| turning.head(binding.head())).is_some_and(|head| head.axes().contains(&HeadAxis::Y));
    let mut c_engaged = false;
    let mut face = false;
    let mut cylinder = false;
    for (block_i, block) in path.blocks().iter().enumerate() {
        match block {
            ClBlock::Event(Event::CAxis { engage, .. }) => c_engaged = *engage,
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
        let Some(pose) = block_pose(block) else {
            continue;
        };
        // Face and cylinder frames use Y. Outside those modes Y needs a Y head.
        if face || cylinder || pose.tip().y().abs() <= TURNING_PLANE_TOL {
            continue;
        }
        if !head_has_y {
            return Err(check::invalid(format!("toolpath {index} block {block_i} turning pose Y is not zero")));
        }
        if !c_engaged || pose.rotary().is_none() {
            return Err(check::invalid(format!("toolpath {index} block {block_i} turning pose Y needs an engaged C axis")));
        }
    }
    Ok(())
}

fn block_pose(block: &ClBlock) -> Option<&Pose> {
    match block {
        ClBlock::Motion(
            ClMotion::Rapid { to, .. }
            | ClMotion::Linear { to, .. }
            | ClMotion::Arc { to, .. }
            | ClMotion::Helix { to, .. }
            | ClMotion::Thread { to, .. },
        ) => Some(to),
        ClBlock::Event(Event::Probe { toward, .. }) => toward.as_ref(),
        ClBlock::Event(_) => None,
    }
}

fn vec_within(left: Vec3, right: Vec3, tol: f64) -> bool {
    let dx = left.x() - right.x();
    let dy = left.y() - right.y();
    let dz = left.z() - right.z();
    (dx * dx + dy * dy + dz * dz).sqrt() <= tol
}

fn check_max_axis_step(degrees: f64) -> Result<()> {
    if degrees.is_finite() && degrees > 0.0 && degrees <= 90.0 { Ok(()) } else { Err(check::invalid("max_axis_step_deg must be in (0, 90]")) }
}

/// A finished program that stores an angle needs a rotary setup or a turning setup.
fn check_angles_need_a_setup(program: &Program) -> Result<()> {
    if program.turning.is_some() || program.rotary.is_some() {
        return Ok(());
    }
    for (path_i, path) in program.toolpaths.iter().enumerate() {
        for (block_i, block) in path.blocks().iter().enumerate() {
            let Some(pose) = block_pose(block) else {
                continue;
            };
            if pose.rotary().is_some() {
                return Err(check::invalid(format!("toolpath {path_i} block {block_i} rotary angle needs a rotary setup")));
            }
        }
    }
    Ok(())
}

/// A toolpath document. This build writes `campanion-ir/2` when the program changes heads and
/// `campanion-ir/1` otherwise.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Document {
    format: String,
    program: Program,
}

impl Document {
    /// Wrap `program` with the lowest tag that holds it: [`FORMAT_TAG`] when it uses a `/2`
    /// feature, else [`FORMAT_TAG_V1`].
    pub fn new(program: Program) -> Result<Self> {
        let tag = if program.uses_v3() {
            FORMAT_TAG_V3
        } else if program.uses_v2() {
            FORMAT_TAG
        } else {
            FORMAT_TAG_V1
        };
        let doc = Self { format: tag.to_string(), program };
        doc.check()?;
        Ok(doc)
    }

    pub fn format(&self) -> &str {
        &self.format
    }

    pub fn program(&self) -> &Program {
        &self.program
    }

    /// Translate every tool-space pose and centre by `dx`, `dy`, `dz` millimetres.
    pub fn translate(&self, dx: f64, dy: f64, dz: f64) -> Result<Self> {
        if dx == 0.0 && dy == 0.0 && dz == 0.0 {
            return Ok(self.clone());
        }
        let mut program = self.program.clone();
        let mut toolpaths = Vec::with_capacity(program.toolpaths.len());
        for path in &program.toolpaths {
            toolpaths.push(path.translated(dx, dy, dz)?);
        }
        program.toolpaths = toolpaths;
        Self::new(program)
    }

    /// Axis-aligned XY bounds of tool tips, or `None` when the program has no motions.
    pub fn tip_bounds_xy(&self) -> Option<[f64; 4]> {
        let mut bounds: Option<[f64; 4]> = None;
        for path in &self.program.toolpaths {
            for block in path.blocks() {
                let ClBlock::Motion(motion) = block else { continue };
                let tip = match motion {
                    ClMotion::Rapid { to, .. }
                    | ClMotion::Linear { to, .. }
                    | ClMotion::Arc { to, .. }
                    | ClMotion::Helix { to, .. }
                    | ClMotion::Thread { to, .. } => to.tip(),
                };
                let x = tip.x();
                let y = tip.y();
                bounds = Some(match bounds {
                    None => [x, y, x, y],
                    Some([min_x, min_y, max_x, max_y]) => [min_x.min(x), min_y.min(y), max_x.max(x), max_y.max(y)],
                });
            }
        }
        bounds
    }

    /// Concatenate `other`'s toolpaths onto this document. Tools must match by id.
    pub fn append_toolpaths(self, other: &Document) -> Result<Self> {
        let program = self.program.extend_toolpaths(other.program.toolpaths.clone())?;
        Self::new(program)
    }

    /// Compact JSON.
    pub fn to_json(&self) -> Result<String> {
        self.check()?;
        serde_json::to_string(self).map_err(|err| crate::IrError::Json(err.to_string()))
    }

    /// Indented JSON.
    pub fn to_json_pretty(&self) -> Result<String> {
        self.check()?;
        serde_json::to_string_pretty(self).map_err(|err| crate::IrError::Json(err.to_string()))
    }

    /// Parse JSON, reject an unknown major version, then validate the document.
    pub fn from_json(text: &str) -> Result<Self> {
        if text.len() > check::MAX_JSON_BYTES {
            return Err(check::invalid(format!("json is larger than {} bytes", check::MAX_JSON_BYTES)));
        }
        let value: serde_json::Value = serde_json::from_str(text).map_err(|err| crate::IrError::Json(err.to_string()))?;
        let tag = match value.get("format") {
            Some(serde_json::Value::String(tag)) => tag.clone(),
            Some(_) => return Err(check::invalid("format tag must be a string")),
            None => return Err(check::invalid("missing format tag")),
        };
        check_format(&tag)?;
        let doc: Self = serde_json::from_value(value).map_err(|err| crate::IrError::Json(err.to_string()))?;
        doc.check()?;
        Ok(doc)
    }

    fn check(&self) -> Result<()> {
        check_format(&self.format)?;
        if format_major(&self.format) == Some(1) && self.program.uses_v2() {
            return Err(check::invalid("a head change or a head on a tool change needs campanion-ir/2"));
        }
        if format_major(&self.format).is_some_and(|major| major < 3) && self.program.uses_v3() {
            return Err(check::invalid("extrusion, heater, fan, layer and feature data need campanion-ir/3"));
        }
        self.program.check()
    }
}
