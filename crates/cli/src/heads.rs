//! Typed machine heads, typed tool cribs, and setup validation (multi-head Layer 1).
//!
//! A machine has one or more heads as peers. A spindle or extruder head may own one typed crib
//! (stored as `changer` in the profile). A spindle crib holds only cutters (mill tools) and an
//! extruder crib holds only nozzles (hot ends). Plasma, laser and every other head kind have no
//! crib. Each operation runs on one head; a cut-order block cannot mix heads.
//!
//! [`check_profile`] runs when a profile loads (rules P1 to P13). [`check_job_setup`] runs before
//! a job is planned (rules J1 to J13). J12 and J13 are the head-change rules (Layer 2): every
//! head of a multi-head job needs the user's offset lines, and heads that do not share X and Y
//! need a swap corridor. Every issue is collected and reported together. Nothing
//! here writes G-code, and no machine value is ever defaulted: a missing value is an error only
//! when a job needs it.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt;

use crate::jobfile::{JobFile, Operation, OperationKind};
use crate::profiles::{ChangerTool, MachineFile, MachineHead, MachineKind};

/// Axis letters a head may mark as shared with another head.
pub const AXIS_IDS: &[&str] = &["x", "y", "z", "a", "b", "c"];

/// Head kind, read from the profile's `kind` string.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum HeadKind {
    Spindle,
    Extruder,
    Plasma,
    Laser,
    Knife,
    Waterjet,
    Oxyfuel,
    /// Any other kind string. It has no crib type.
    Other(String),
}

impl HeadKind {
    /// Read a head kind. Unknown kinds become [`HeadKind::Other`].
    #[must_use]
    pub fn parse(kind: &str) -> Self {
        match kind {
            "spindle" => Self::Spindle,
            "extruder" => Self::Extruder,
            "plasma" => Self::Plasma,
            "laser" => Self::Laser,
            "knife" => Self::Knife,
            "waterjet" => Self::Waterjet,
            "oxyfuel" => Self::Oxyfuel,
            other => Self::Other(other.to_string()),
        }
    }

    /// The kind as written in the profile.
    #[must_use]
    pub fn as_str(&self) -> &str {
        match self {
            Self::Spindle => "spindle",
            Self::Extruder => "extruder",
            Self::Plasma => "plasma",
            Self::Laser => "laser",
            Self::Knife => "knife",
            Self::Waterjet => "waterjet",
            Self::Oxyfuel => "oxyfuel",
            Self::Other(other) => other,
        }
    }

    /// Spindle and extruder heads take a crib of their own type. Every other kind takes none.
    #[must_use]
    pub fn crib_type(&self) -> Option<CribType> {
        match self {
            Self::Spindle => Some(CribType::Spindle),
            Self::Extruder => Some(CribType::Extruder),
            _ => None,
        }
    }

    /// "a plasma head", "an extruder head".
    fn article(&self) -> &'static str {
        match self.as_str().chars().next() {
            Some('a' | 'e' | 'i' | 'o' | 'u') => "an",
            _ => "a",
        }
    }
}

/// The type of a tool crib. The tool kind follows it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CribType {
    /// Holds cutters (mill tools).
    Spindle,
    /// Holds nozzles (hot ends).
    Extruder,
}

impl CribType {
    /// File value: `spindle` or `extruder`.
    #[must_use]
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Spindle => "spindle",
            Self::Extruder => "extruder",
        }
    }

    /// Parse a stored crib type.
    pub fn parse(text: &str) -> Result<Self, String> {
        match text {
            "spindle" => Ok(Self::Spindle),
            "extruder" => Ok(Self::Extruder),
            other => Err(format!("crib must be spindle or extruder, not `{other}`")),
        }
    }

    /// The tool block key (and word) for this crib: `cutter` or `nozzle`.
    #[must_use]
    pub fn tool_word(self) -> &'static str {
        match self {
            Self::Spindle => "cutter",
            Self::Extruder => "nozzle",
        }
    }
}

/// Typed attributes of a crib tool. The variant must match the crib type.
#[derive(Debug, Clone, PartialEq)]
pub enum ToolAttrs {
    Cutter(CutterAttrs),
    Nozzle(NozzleAttrs),
}

impl ToolAttrs {
    /// The crib type this tool belongs in.
    #[must_use]
    pub fn crib_type(&self) -> CribType {
        match self {
            Self::Cutter(_) => CribType::Spindle,
            Self::Nozzle(_) => CribType::Extruder,
        }
    }
}

/// A mill tool in a spindle crib. Lengths are millimetres. Every value is user-entered.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct CutterAttrs {
    pub diameter: Option<f64>,
    /// Measured tool length.
    pub length: Option<f64>,
    /// Tool-length offset register.
    pub h: Option<u32>,
}

/// A hot end in an extruder crib. Lengths are millimetres. Every value is user-entered.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct NozzleAttrs {
    pub nozzle_diameter: Option<f64>,
    pub hotend: Option<String>,
    pub material: Option<String>,
    /// Active temperature.
    pub temp: Option<Temperature>,
    /// Standby temperature.
    pub standby: Option<Temperature>,
}

/// A temperature as entered. The unit is kept; nothing is converted.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Temperature {
    /// `None` when the file left the unit out (refused by P9).
    pub unit: Option<TempUnit>,
    pub value: f64,
}

/// Temperature unit.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TempUnit {
    C,
    F,
}

impl TempUnit {
    /// File value: `C` or `F`.
    #[must_use]
    pub fn as_str(self) -> &'static str {
        match self {
            Self::C => "C",
            Self::F => "F",
        }
    }

    /// Parse `C` or `F`.
    pub fn parse(text: &str) -> Result<Self, String> {
        match text {
            "C" => Ok(Self::C),
            "F" => Ok(Self::F),
            other => Err(format!("temperature unit must be C or F, not `{other}`")),
        }
    }
}

/// One setup problem. `rule` is the rule id (`P1`..`P13`, `J1`..`J13`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SetupIssue {
    pub rule: &'static str,
    pub message: String,
}

impl SetupIssue {
    fn new(rule: &'static str, message: impl Into<String>) -> Self {
        Self { rule, message: message.into() }
    }
}

impl fmt::Display for SetupIssue {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} ({})", self.message, self.rule)
    }
}

/// Join issues into one multi-line error text, one issue per line with its rule id at the end.
#[must_use]
pub fn issues_text(heading: &str, issues: &[SetupIssue]) -> String {
    let mut text = format!("{heading} ({} problem{}):", issues.len(), if issues.len() == 1 { "" } else { "s" });
    for issue in issues {
        text.push_str("\n  ");
        text.push_str(&issue.to_string());
    }
    text
}

fn head_list(profile: &MachineFile) -> String {
    profile.heads.iter().map(|head| head.id.as_str()).collect::<Vec<_>>().join(", ")
}

fn and_list(items: &[String]) -> String {
    match items {
        [] => String::new(),
        [one] => one.clone(),
        [first, second] => format!("{first} and {second}"),
        [rest @ .., last] => format!("{} and {last}", rest.join(", ")),
    }
}

/// "1 tool", "2 tools".
#[must_use]
pub fn count(n: usize, word: &str) -> String {
    if n == 1 { format!("1 {word}") } else { format!("{n} {word}s") }
}

fn positive(value: Option<f64>) -> bool {
    value.is_none_or(|value| value.is_finite() && value > 0.0)
}

/// Profile-load rules P1 to P13. Empty when the profile is valid.
#[must_use]
pub fn check_profile(profile: &MachineFile) -> Vec<SetupIssue> {
    let mut issues = Vec::new();
    if profile.kind == MachineKind::Resin {
        return issues;
    }
    // Machine-wide numbering: one T space and one offset (H) table per machine.
    let mut t_owner: BTreeMap<u32, (String, String)> = BTreeMap::new();
    let mut h_owner: BTreeMap<u32, (String, String)> = BTreeMap::new();
    let mut id_owner: BTreeMap<String, String> = BTreeMap::new();
    for head in &profile.heads {
        let kind = HeadKind::parse(&head.kind);
        let id = &head.id;
        check_shared_axes(profile, head, &mut issues);
        let Some(changer) = &head.changer else {
            continue;
        };
        match kind.crib_type() {
            None => issues.push(SetupIssue::new(
                "P1",
                format!(
                    "Head `{id}` is {} {} head and can't have a tool crib. Remove the crib or change the head kind.",
                    kind.article(),
                    kind.as_str()
                ),
            )),
            Some(expected) => {
                if let Some(crib) = changer.crib
                    && crib != expected
                {
                    issues.push(SetupIssue::new(
                        "P2",
                        format!(
                            "Head `{id}` is {} {} head. Its crib must be `{}`, not `{}`.",
                            kind.article(),
                            kind.as_str(),
                            expected.as_str(),
                            crib.as_str()
                        ),
                    ));
                }
            }
        }
        if changer.tools.is_empty() {
            issues.push(SetupIssue::new("P10", format!("Head `{id}`: the crib is empty. Add a tool or remove the crib.")));
        }
        let mut seen_here = BTreeSet::new();
        for tool in &changer.tools {
            let tid = &tool.id;
            if !seen_here.insert(tid.clone()) {
                issues.push(SetupIssue::new("P7", format!("Head `{id}`: tool id `{tid}` appears twice.")));
            } else if let Some(other) = id_owner.get(tid) {
                issues.push(SetupIssue::new(
                    "P7",
                    format!("Tool id `{tid}` is used on heads `{other}` and `{id}`. Crib tool ids must be unique on a machine."),
                ));
            } else {
                id_owner.insert(tid.clone(), id.clone());
            }
            if let Some(attrs) = &tool.attrs {
                let block = attrs.crib_type();
                match changer.crib {
                    None => issues.push(SetupIssue::new(
                        "P3",
                        format!(
                            "Head `{id}`, tool `{tid}`: a {} block needs a typed crib. Set the crib type to `{}`.",
                            block.tool_word(),
                            block.as_str()
                        ),
                    )),
                    Some(crib) if crib != block => issues.push(SetupIssue::new(
                        "P3",
                        format!("Head `{id}`, tool `{tid}`: a {} can't go in a {} crib.", block.tool_word(), crib.as_str()),
                    )),
                    Some(_) => {}
                }
                check_attr_numbers(id, tid, attrs, &mut issues);
            }
            if let Some(t) = tool.t {
                match t_owner.get(&t) {
                    Some((head_id, tool_id)) if head_id == id => {
                        issues.push(SetupIssue::new("P4", format!("Head `{id}`: T{t} is used by both `{tool_id}` and `{tid}`.")));
                    }
                    Some((head_id, _)) => {
                        issues.push(SetupIssue::new(
                            "P5",
                            format!("T{t} is used on heads `{head_id}` and `{id}`. This machine uses one tool-number space."),
                        ));
                    }
                    None => {
                        t_owner.insert(t, (id.clone(), tid.clone()));
                    }
                }
            }
            if let Some(ToolAttrs::Cutter(CutterAttrs { h: Some(h), .. })) = &tool.attrs {
                match h_owner.get(h) {
                    Some((head_id, tool_id)) if head_id == id => {
                        issues.push(SetupIssue::new("P6", format!("Head `{id}`: H{h} is used by both `{tool_id}` and `{tid}`.")));
                    }
                    Some((head_id, _)) => {
                        issues.push(SetupIssue::new(
                            "P6",
                            format!("H{h} is used on heads `{head_id}` and `{id}`. This machine uses one tool-offset table."),
                        ));
                    }
                    None => {
                        h_owner.insert(*h, (id.clone(), tid.clone()));
                    }
                }
            }
        }
    }
    if let Some(reference) = &profile.reference_head {
        match profile.heads.iter().find(|head| &head.id == reference) {
            None => issues
                .push(SetupIssue::new("P11", format!("Reference head `{reference}` isn't on this machine. Pick one of: {}.", head_list(profile)))),
            Some(head) => {
                if head.offset.is_some() {
                    issues.push(SetupIssue::new(
                        "P12",
                        format!("Head `{reference}` is the reference head, so it can't have an offset. Other heads' offsets are measured from it."),
                    ));
                }
            }
        }
    }
    issues
}

fn check_attr_numbers(head: &str, tool: &str, attrs: &ToolAttrs, issues: &mut Vec<SetupIssue>) {
    let mut bad = |field: &str| {
        issues.push(SetupIssue::new("P8", format!("Head `{head}`, tool `{tool}`: {field} must be a positive number.")));
    };
    match attrs {
        ToolAttrs::Cutter(cutter) => {
            if !positive(cutter.diameter) {
                bad("diameter");
            }
            if !positive(cutter.length) {
                bad("length");
            }
        }
        ToolAttrs::Nozzle(nozzle) => {
            if !positive(nozzle.nozzle_diameter) {
                bad("nozzle_diameter");
            }
            for (field, temp) in [("temp", nozzle.temp), ("standby", nozzle.standby)] {
                if let Some(temp) = temp {
                    if temp.unit.is_none() {
                        issues.push(SetupIssue::new("P9", format!("Head `{head}`, tool `{tool}`: {field} needs a unit, C or F.")));
                    }
                    if !temp.value.is_finite() {
                        issues.push(SetupIssue::new("P8", format!("Head `{head}`, tool `{tool}`: {field} must be a finite number.")));
                    }
                }
            }
        }
    }
}

fn check_shared_axes(profile: &MachineFile, head: &MachineHead, issues: &mut Vec<SetupIssue>) {
    let id = &head.id;
    let mut seen = BTreeSet::new();
    for axis in &head.shared_axes {
        if !AXIS_IDS.contains(&axis.as_str()) {
            issues.push(SetupIssue::new("P13", format!("Head `{id}`: shared axis `{axis}` isn't an axis. Use x, y, z, a, b or c.")));
            continue;
        }
        if !seen.insert(axis.as_str()) {
            issues.push(SetupIssue::new("P13", format!("Head `{id}`: shared axis `{axis}` is listed twice.")));
            continue;
        }
        let shared_with_other = profile.heads.iter().any(|other| other.id != head.id && other.shared_axes.iter().any(|a| a == axis));
        if !shared_with_other {
            issues.push(SetupIssue::new(
                "P13",
                format!("Head `{id}` shares axis `{axis}`, but no other head does. Mark it on every head that rides that axis, or remove it."),
            ));
        }
    }
}

/// Tools a GUI picker may offer for an operation on `head`: the head's typed crib, in file order.
/// A head with no crib, or with an untyped (legacy) changer, offers none.
#[must_use]
pub fn tools_for_op(head: &MachineHead) -> Vec<&ChangerTool> {
    let Some(changer) = &head.changer else {
        return Vec::new();
    };
    let Some(crib) = changer.crib else {
        return Vec::new();
    };
    if HeadKind::parse(&head.kind).crib_type() != Some(crib) {
        return Vec::new();
    }
    changer.tools.iter().filter(|tool| tool.attrs.as_ref().is_none_or(|attrs| attrs.crib_type() == crib)).collect()
}

/// The head a job runs on: `machine.head` when set; otherwise the one head every pinned operation
/// names; otherwise the first head. `None` when the profile has no heads or names an unknown one.
#[must_use]
pub fn job_head<'a>(job: &JobFile, profile: &'a MachineFile) -> Option<&'a MachineHead> {
    let find = |id: &str| profile.heads.iter().find(|head| head.id == id);
    if let Some(reference) = job.machine()
        && let Some(id) = &reference.head
    {
        return find(id);
    }
    let pinned: BTreeSet<&str> = job.operations().iter().filter_map(|op| op_head_pin(job, op)).collect();
    if pinned.len() == 1
        && let Some(id) = pinned.first()
    {
        return find(id);
    }
    profile.heads.first()
}

fn op_head_pin<'j>(job: &'j JobFile, op: &Operation) -> Option<&'j str> {
    job.operation_extras(op.name()).and_then(|extra| extra.head.as_deref())
}

/// Head ids each operation runs on, in operation order. `None` for an operation whose head can't
/// be resolved (reported by J1).
#[must_use]
pub fn op_heads<'a>(job: &JobFile, profile: &'a MachineFile) -> Vec<(String, Option<&'a MachineHead>)> {
    let default = job_head(job, profile);
    let any_pinned = job.operations().iter().any(|op| op_head_pin(job, op).is_some());
    let machine_head_set = job.machine().is_some_and(|reference| reference.head.is_some());
    job.operations()
        .iter()
        .map(|op| {
            let head = match op_head_pin(job, op) {
                Some(id) => profile.heads.iter().find(|head| head.id == id),
                None if any_pinned && !machine_head_set && profile.heads.len() > 1 => None,
                None => default,
            };
            (op.name().to_string(), head)
        })
        .collect()
}

/// Distinct heads used by the job's operations, in first-use order.
#[must_use]
pub fn used_heads<'a>(job: &JobFile, profile: &'a MachineFile) -> Vec<&'a MachineHead> {
    let mut out: Vec<&MachineHead> = Vec::new();
    for (_, head) in op_heads(job, profile) {
        if let Some(head) = head
            && !out.iter().any(|seen| seen.id == head.id)
        {
            out.push(head);
        }
    }
    out
}

/// Ops that cut material away with a rotating cutter and make no sense on a thermal head.
fn mill_only(kind: &OperationKind) -> bool {
    matches!(
        kind,
        OperationKind::Face
            | OperationKind::Chamfer { .. }
            | OperationKind::Surface
            | OperationKind::Rough
            | OperationKind::Waterline
            | OperationKind::Wrap
            | OperationKind::RotaryFinish
    )
}

fn op_kind_word(kind: &OperationKind) -> &'static str {
    match kind {
        OperationKind::Profile { .. } => "profile",
        OperationKind::Pocket => "pocket",
        OperationKind::Drill => "drill",
        OperationKind::Engrave => "engrave",
        OperationKind::Face => "face",
        OperationKind::Chamfer { .. } => "chamfer",
        OperationKind::Surface => "surface",
        OperationKind::Rough => "rough",
        OperationKind::Waterline => "waterline",
        OperationKind::Wrap => "wrap",
        OperationKind::RotaryFinish => "rotary_finish",
        OperationKind::LaserRaster => "laser_raster",
        OperationKind::LaserFill => "laser_fill",
    }
}

/// J4: can an operation of this kind run on this head kind? Checked only for pinned operations,
/// so jobs written before op-level heads behave as before.
fn process_mismatch(op: &Operation, head: &MachineHead) -> Option<String> {
    let kind = HeadKind::parse(&head.kind);
    let op_kind = op.kind();
    let name = op.name();
    let word = op_kind_word(&op_kind);
    let head_id = &head.id;
    if matches!(op_kind, OperationKind::LaserRaster) && kind != HeadKind::Laser {
        return Some(format!("Op `{name}` is a laser op and can't run on head `{head_id}`."));
    }
    if kind == HeadKind::Extruder {
        return Some(format!("Op `{name}` is a {word} op (cutting) and can't run on head `{head_id}`, an extruder head."));
    }
    if matches!(kind, HeadKind::Plasma | HeadKind::Laser | HeadKind::Oxyfuel | HeadKind::Waterjet) && mill_only(&op_kind) {
        return Some(format!(
            "Op `{name}` is a {word} op for a spindle and can't run on head `{head_id}`, {} {} head.",
            kind.article(),
            kind.as_str()
        ));
    }
    None
}

fn find_crib_tool<'a>(profile: &'a MachineFile, id: &str) -> Option<(&'a MachineHead, &'a ChangerTool)> {
    profile
        .heads
        .iter()
        .find_map(|head| head.changer.as_ref().and_then(|changer| changer.tools.iter().find(|tool| tool.id == id)).map(|tool| (head, tool)))
}

/// Job-setup rules J1 to J13 for `job` on `profile`. Empty when the setup is valid.
#[must_use]
pub fn check_job_setup(job: &JobFile, profile: &MachineFile) -> Vec<SetupIssue> {
    let mut issues = Vec::new();
    if profile.kind == MachineKind::Resin || profile.heads.is_empty() {
        return issues;
    }
    let heads_of_ops = op_heads(job, profile);
    let pick = head_list(profile);
    let mut used_crib_tools: Vec<(&MachineHead, &ChangerTool)> = Vec::new();
    let mut tools_per_head: BTreeMap<String, BTreeSet<u32>> = BTreeMap::new();
    for (op, (_, resolved)) in job.operations().iter().zip(heads_of_ops.iter()) {
        let name = op.name();
        let pinned = op_head_pin(job, op);
        let Some(head) = resolved else {
            match pinned {
                Some(id) => {
                    issues.push(SetupIssue::new("J1", format!("Op `{name}` names head `{id}`, which isn't on this machine. Pick one of: {pick}.")))
                }
                None => issues.push(SetupIssue::new("J1", format!("Op `{name}` needs a head. Pick one of: {pick}."))),
            }
            continue;
        };
        if pinned.is_some()
            && let Some(message) = process_mismatch(op, head)
        {
            issues.push(SetupIssue::new("J4", message));
        }
        let kind = HeadKind::parse(&head.kind);
        tools_per_head.entry(head.id.clone()).or_default().insert(op.tool_id());
        let tool = job.tools().iter().find(|tool| tool.id() == op.tool_id());
        let link = tool.and_then(|tool| tool.crib());
        let tool_id = op.tool_id();
        let head_id = &head.id;
        match (kind.crib_type(), &head.changer) {
            (None, _) => {
                if let Some(link) = link {
                    let capital = {
                        let mut chars = kind.as_str().chars();
                        chars.next().map(|first| first.to_uppercase().collect::<String>() + chars.as_str()).unwrap_or_default()
                    };
                    issues.push(SetupIssue::new(
                        "J3",
                        format!(
                            "Op `{name}` runs on head `{head_id}`, which has no tool crib, so its tool {tool_id} can't link to crib tool `{link}`. {capital} ops use a material instead."
                        ),
                    ));
                }
            }
            (Some(_), None) => {
                if let Some(link) = link
                    && find_crib_tool(profile, link).is_some()
                {
                    issues.push(SetupIssue::new("J2", format!("Op `{name}`: tool `{link}` isn't in the crib of head `{head_id}`.")));
                }
            }
            (Some(_), Some(changer)) => match changer.crib {
                None => {
                    if link.is_some() {
                        issues.push(SetupIssue::new(
                            "J8",
                            format!("Head `{head_id}` has an untyped changer. Set its crib type in Machines before using it."),
                        ));
                    }
                }
                Some(_) => match link {
                    None => {
                        let ids: Vec<&str> = tools_for_op(head).iter().map(|tool| tool.id.as_str()).collect();
                        issues.push(SetupIssue::new(
                            "J7",
                            format!("Op `{name}` runs on head `{head_id}`, which has a crib. Link its tool {tool_id} to one of: {}.", ids.join(", ")),
                        ));
                    }
                    Some(link) => match changer.tools.iter().find(|tool| tool.id == link) {
                        Some(crib_tool) => {
                            if !used_crib_tools.iter().any(|(h, t)| h.id == head.id && t.id == crib_tool.id) {
                                used_crib_tools.push((head, crib_tool));
                            }
                        }
                        None => {
                            if find_crib_tool(profile, link).is_some() {
                                issues.push(SetupIssue::new("J2", format!("Op `{name}`: tool `{link}` isn't in the crib of head `{head_id}`.")));
                            }
                        }
                    },
                },
            },
        }
    }
    // J2 (unknown link) and J9 (link disagrees) per job tool.
    for tool in job.tools() {
        let Some(link) = tool.crib() else {
            continue;
        };
        let id = tool.id();
        let Some((_, crib_tool)) = find_crib_tool(profile, link) else {
            issues.push(SetupIssue::new("J2", format!("Tool {id} links to `{link}`, which isn't in any crib on this machine.")));
            continue;
        };
        match &crib_tool.attrs {
            Some(ToolAttrs::Nozzle(_)) => {
                issues.push(SetupIssue::new("J9", format!("Tool {id} links to `{link}`, which is a nozzle, not a cutter. Fix one of them.")));
                continue;
            }
            Some(ToolAttrs::Cutter(cutter)) => {
                if let Some(crib_d) = cutter.diameter {
                    match tool.diameter() {
                        Some(job_d) if (job_d - crib_d).abs() <= 1e-6 => {}
                        Some(_) => {
                            issues.push(SetupIssue::new("J9", format!("Tool {id} links to `{link}`, but their diameters differ. Fix one of them.")))
                        }
                        None => issues.push(SetupIssue::new(
                            "J9",
                            format!(
                                "Tool {id} links to `{link}`, but tool {id} has no cutter diameter (it is a kerf or wire tool). Fix one of them."
                            ),
                        )),
                    }
                }
                if let Some(h) = cutter.h
                    && h != id
                {
                    issues.push(SetupIssue::new(
                        "J9",
                        format!("Tool {id} links to `{link}`, which uses H{h}, but the post writes the length offset as H{id}. Set h to {id} or leave it empty."),
                    ));
                }
            }
            None => {}
        }
        if let Some(t) = crib_tool.t
            && t != id
        {
            issues.push(SetupIssue::new(
                "J9",
                format!("Tool {id} links to `{link}`, which is T{t}. The job tool id is the posted T number, so set it to {t}."),
            ));
        }
    }
    // J5: a cut-order block runs on one head.
    for (index, block) in job.cut_blocks().iter().enumerate() {
        let mut first: Option<(&str, &str)> = None;
        for name in block {
            let Some((_, Some(head))) = heads_of_ops.iter().find(|(op, _)| op == name) else {
                continue;
            };
            match first {
                None => first = Some((name.as_str(), head.id.as_str())),
                Some((first_op, first_head)) if first_head != head.id => {
                    issues.push(SetupIssue::new(
                        "J5",
                        format!(
                            "Block {} in cut_order mixes heads: `{first_op}` is on `{first_head}` and `{name}` is on `{}`. Split the block.",
                            index + 1,
                            head.id
                        ),
                    ));
                    break;
                }
                Some(_) => {}
            }
        }
    }
    // J6: a crib tool a job uses must be complete.
    for (head, tool) in used_crib_tools {
        let mut missing: Vec<&str> = Vec::new();
        if tool.t.is_none() {
            missing.push("a T number");
        }
        match (&head.changer.as_ref().and_then(|changer| changer.crib), &tool.attrs) {
            (_, Some(ToolAttrs::Cutter(cutter))) => {
                if cutter.diameter.is_none() {
                    missing.push("a diameter");
                }
            }
            (_, Some(ToolAttrs::Nozzle(nozzle))) => {
                if nozzle.nozzle_diameter.is_none() {
                    missing.push("a nozzle diameter");
                }
                if nozzle.temp.is_none() {
                    missing.push("an active temperature");
                }
            }
            (Some(crate::heads::CribType::Spindle), None) => missing.push("a diameter"),
            (Some(crate::heads::CribType::Extruder), None) => {
                missing.push("a nozzle diameter");
                missing.push("an active temperature");
            }
            (None, None) => {}
        }
        for what in missing {
            issues.push(SetupIssue::new("J6", format!("Head `{}`, tool `{}`: needs {what} before a job can use it.", head.id, tool.id)));
        }
    }
    // J10: a multi-tool job on a tool-changing head needs a tool-change setup.
    for head in &profile.heads {
        let Some(tools) = tools_per_head.get(&head.id) else {
            continue;
        };
        if tools.len() > 1 && HeadKind::parse(&head.kind).crib_type().is_some() && head.tool_change.is_none() {
            let list: Vec<String> = tools.iter().map(u32::to_string).collect();
            issues.push(SetupIssue::new(
                "J10",
                format!(
                    "Ops on head `{}` use tools {}, but the head has no tool_change setup. Add one in the machine profile, or split the job by tool.",
                    head.id,
                    and_list(&list)
                ),
            ));
        }
    }
    // J11: more than one head needs one reference head and an offset for each other head.
    let used = used_heads(job, profile);
    if used.len() > 1 {
        let names: Vec<String> = used.iter().map(|head| head.id.clone()).collect();
        match profile.reference_head.as_deref().and_then(|id| profile.heads.iter().find(|head| head.id == id)) {
            None => issues.push(SetupIssue::new(
                "J11",
                format!(
                    "This job uses heads {}, so the machine needs a reference_head that the other heads' offsets are measured from.",
                    and_list(&names)
                ),
            )),
            Some(reference) => {
                for head in &used {
                    if head.id != reference.id && head.offset.is_none() {
                        issues.push(SetupIssue::new(
                            "J11",
                            format!("Head `{}` has no offset from reference head `{}`. Enter it in the machine profile.", head.id, reference.id),
                        ));
                    }
                }
            }
        }
        // J12 and J13 only matter where head-change G-code is written (plasma and laser heads);
        // other multi-head jobs are refused as not supported yet before posting.
        if used.iter().all(|head| head_change_supported(head)) {
            issues.extend(head_change_issues(&used, profile.reference_head.as_deref()));
        }
    }
    issues
}

/// J12 and J13 for the heads of a multi-head job.
fn head_change_issues(used: &[&MachineHead], reference: Option<&str>) -> Vec<SetupIssue> {
    let mut issues = Vec::new();
    // J12: every head needs its offset lines, the reference head included, so changing back to
    // it restores its offset. CAMpanion never writes offset values of its own.
    for head in used {
        let has_offset = head.head_change.as_ref().is_some_and(|change| !change.offset.is_empty());
        if has_offset {
            continue;
        }
        let what = if reference == Some(head.id.as_str()) {
            format!(
                "Head `{}` is the reference head but has no head_change offset lines. Enter the line that restores its own offset, so changing back to it undoes the other head's offset.",
                head.id
            )
        } else {
            format!(
                "Head `{}` has no head_change offset lines. Enter the line that applies its offset on your controller; CAMpanion does not write offset values.",
                head.id
            )
        };
        issues.push(SetupIssue::new("J12", what));
    }
    // J13: heads that do not share X and Y move separately and need a swap corridor.
    for head in used {
        let separate: Vec<String> =
            used.iter().filter(|other| other.id != head.id && !same_carriage(head, other)).map(|other| other.id.clone()).collect();
        if separate.is_empty() {
            continue;
        }
        let has_corridor = head.head_change.as_ref().is_some_and(|change| !change.corridor.is_empty());
        if !has_corridor {
            issues.push(SetupIssue::new(
                "J13",
                format!(
                    "Head `{}` doesn't share X and Y with {}, so they move separately. Enter a swap corridor (head_change.corridor, machine X Y points) for head `{}`.",
                    head.id,
                    and_list(&separate.iter().map(|id| format!("`{id}`")).collect::<Vec<_>>()),
                    head.id
                ),
            ));
        }
    }
    issues
}

/// True when both heads flag X and Y as shared: they ride one carriage and differ only by offset.
#[must_use]
pub fn same_carriage(a: &MachineHead, b: &MachineHead) -> bool {
    let shares = |head: &MachineHead, axis: &str| head.shared_axes.iter().any(|item| item == axis);
    ["x", "y"].iter().all(|axis| shares(a, axis) && shares(b, axis))
}

/// Head kinds that head-change G-code is written for in this release.
#[must_use]
pub fn head_change_supported(head: &MachineHead) -> bool {
    matches!(HeadKind::parse(&head.kind), HeadKind::Plasma | HeadKind::Laser)
}

/// One line per head for `campanion machine`.
#[must_use]
pub fn describe_head(profile: &MachineFile, head: &MachineHead) -> String {
    let kind = HeadKind::parse(&head.kind);
    let mut parts = vec![format!("kind {}", kind.as_str()), format!("process {}", head.process)];
    match (&head.changer, kind.crib_type()) {
        (None, None) => parts.push("no tool crib".to_string()),
        (None, Some(crib)) => parts.push(format!("no crib entered (takes a {} crib)", crib.as_str())),
        (Some(changer), _) => match changer.crib {
            None => parts.push(format!("untyped changer with {}", count(changer.tools.len(), "tool"))),
            Some(crib) => {
                let tools: Vec<String> = changer
                    .tools
                    .iter()
                    .map(|tool| match tool.t {
                        Some(t) => format!("{} (T{t})", tool.id),
                        None => format!("{} (no T)", tool.id),
                    })
                    .collect();
                parts.push(format!("{} crib: {}", crib.as_str(), tools.join(", ")));
            }
        },
    }
    let scale = if profile.units == "inch" { 25.4 } else { 1.0 };
    match (&profile.reference_head, head.offset) {
        (Some(reference), _) if *reference == head.id => parts.push("reference head".to_string()),
        (Some(reference), Some(offset)) => {
            parts.push(format!("offset from {reference}: X{} Y{} Z{} {}", offset.x / scale, offset.y / scale, offset.z / scale, profile.units))
        }
        (Some(reference), None) => parts.push(format!("no offset from {reference} entered")),
        (None, Some(offset)) => {
            parts.push(format!("offset X{} Y{} Z{} {} (no reference head)", offset.x / scale, offset.y / scale, offset.z / scale, profile.units))
        }
        (None, None) => {}
    }
    if !head.shared_axes.is_empty() {
        parts.push(format!("shared axes: {}", head.shared_axes.join(", ")));
    }
    format!("head {}: {}", head.id, parts.join("; "))
}

/// `campanion machine PROFILE.json [--job JOB.json] [-o OUT.json]`: load a profile (any version),
/// print its heads and cribs, run the profile rules, and with `--job` the job-setup rules.
/// `-o` writes the profile as `campanion-machine/3` when it has no setup problems.
pub(crate) fn machine_command(args: &[std::ffi::OsString]) -> Result<std::process::ExitCode, crate::error::CliError> {
    use crate::error::CliError;
    let mut file: Option<std::path::PathBuf> = None;
    let mut job_path: Option<std::path::PathBuf> = None;
    let mut out: Option<std::path::PathBuf> = None;
    let mut iter = args.iter();
    while let Some(arg) = iter.next() {
        let flag = arg.to_string_lossy();
        match flag.as_ref() {
            "--job" => job_path = Some(iter.next().ok_or_else(|| CliError::usage("--job needs a file"))?.into()),
            "-o" => out = Some(iter.next().ok_or_else(|| CliError::usage("-o needs a file"))?.into()),
            other if other.starts_with('-') => return Err(CliError::usage(format!("unknown machine flag `{other}`"))),
            _ => {
                if file.is_some() {
                    return Err(CliError::usage("machine takes one profile file"));
                }
                file = Some(arg.into());
            }
        }
    }
    let file = file.ok_or_else(|| CliError::usage("machine needs a profile file"))?;
    let text = std::fs::read_to_string(&file).map_err(|err| CliError::run(format!("{}: {err}", file.display())))?;
    let profile = crate::profiles::parse_profile_unchecked(&text).map_err(|err| CliError::run(format!("{}: {err}", file.display())))?;
    let tag =
        serde_json::from_str::<serde_json::Value>(&text).ok().and_then(|value| value.get("format").and_then(|tag| tag.as_str()).map(str::to_string));
    let mut report = String::new();
    let tag = tag.unwrap_or_default();
    if tag == crate::profiles::FORMAT_TAG {
        report.push_str(&format!("machine `{}` ({tag})\n", profile.name));
    } else {
        report.push_str(&format!("machine `{}` ({tag}, saved as {})\n", profile.name, crate::profiles::FORMAT_TAG));
    }
    report.push_str(&format!("type {}; units {}\n", profile.kind.as_str(), profile.units));
    match profile.bed {
        Some(bed) => {
            let scale = if profile.units == "inch" { 25.4 } else { 1.0 };
            report.push_str(&format!("bed {} x {} {}\n", bed.x / scale, bed.y / scale, profile.units));
        }
        None => report.push_str("bed not entered\n"),
    }
    if let Some(reference) = &profile.reference_head {
        report.push_str(&format!("reference head {reference}\n"));
    }
    for head in &profile.heads {
        report.push_str(&describe_head(&profile, head));
        report.push('\n');
    }
    let mut issues = check_profile(&profile);
    if let Some(job_path) = &job_path {
        let job = crate::jobfile::load(job_path).map_err(|err| CliError::run(format!("{}: {err}", job_path.display())))?;
        let job_issues = check_job_setup(&job, &profile);
        if job_issues.is_empty() {
            for (op, head) in op_heads(&job, &profile) {
                if let Some(head) = head {
                    report.push_str(&format!("op {op}: head {}\n", head.id));
                }
            }
            let used = used_heads(&job, &profile);
            if used.len() > 1 && !used.iter().all(|head| head_change_supported(head)) {
                report.push_str("job setup OK, but head-change G-code is only written for plasma and laser heads so far\n");
            } else {
                report.push_str("job setup OK\n");
            }
        }
        issues.extend(job_issues);
    }
    if issues.is_empty() {
        report.push_str("machine setup OK\n");
        if let Some(out) = &out {
            let json = serde_json::to_string_pretty(&crate::profiles::profile_to_json(&profile)).map_err(|err| CliError::run(err.to_string()))?;
            std::fs::write(out, format!("{json}\n")).map_err(|err| CliError::run(format!("{}: {err}", out.display())))?;
            report.push_str(&format!("wrote {}\n", out.display()));
        }
    }
    crate::write_stdout(&report)?;
    if issues.is_empty() { Ok(std::process::ExitCode::SUCCESS) } else { Err(CliError::run(issues_text("setup", &issues))) }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::profiles::{parse_profile, parse_profile_unchecked, profile_to_json};
    use std::path::Path;

    const PLASMA_LASER: &str = r#"{
        "format": "campanion-machine/3", "name": "Plasma and laser", "units": "mm", "type": "gantry",
        "reference_head": "plasma",
        "heads": [
            {"id": "plasma", "kind": "plasma", "process": "plasma", "shared_axes": ["x", "y"]},
            {"id": "laser", "kind": "laser", "process": "laser", "offset": {"x": 1, "y": 2, "z": 3}, "shared_axes": ["x", "y"]}
        ]
    }"#;

    /// A spindle with a typed crib and a plasma peer. `t` and `h` match the job tool ids below.
    const MILL_PLASMA: &str = r#"{
        "format": "campanion-machine/3", "name": "Mill and plasma", "units": "mm", "type": "gantry",
        "reference_head": "spindle",
        "heads": [
            {"id": "spindle", "kind": "spindle", "process": "milling",
             "tool_change": {"length": "controller"},
             "changer": {"crib": "spindle", "tools": [
                {"id": "em6", "name": "6 mm end mill", "t": 1, "cutter": {"diameter": 6, "length": 40, "h": 1}},
                {"id": "em3", "t": 2, "cutter": {"diameter": 3}}
             ]}},
            {"id": "plasma", "kind": "plasma", "process": "plasma", "offset": {"x": 100, "y": 0, "z": 0}}
        ]
    }"#;

    fn issues_of(text: &str) -> Vec<String> {
        let profile = parse_profile_unchecked(text).expect("parse");
        check_profile(&profile).iter().map(ToString::to_string).collect()
    }

    fn one_head_with_changer(kind: &str, process: &str, changer: &str) -> String {
        format!(
            r#"{{"format":"campanion-machine/3","name":"M","units":"mm","type":"gantry","heads":[{{"id":"{kind}","kind":"{kind}","process":"{process}","changer":{changer}}}]}}"#
        )
    }

    fn job(tools: &str, ops: &str, extra: &str) -> JobFile {
        let text = format!(
            r#"{{"format":"campanion-job/2","units":"mm",
            "parts":[{{"id":"p","source":{{"path":"part.svg","hash":"0000000000000000"}}}}],
            "tools":{tools},"operations":{ops}{extra}}}"#
        );
        crate::jobfile::parse(&text, Path::new("job.json")).expect("job")
    }

    fn op(name: &str, kind: &str, tool: u32, head: Option<&str>) -> String {
        let head = head.map(|head| format!(r#","head":"{head}""#)).unwrap_or_default();
        let side = if kind == "profile" { r#","side":"outside""# } else { "" };
        let stepover = if kind == "pocket" { r#","stepover":1.0"# } else { "" };
        format!(
            r#"{{"name":"{name}","type":"{kind}","layers":["0"]{side}{stepover},"tool_id":{tool},"depth":1.0,"step_down":1.0,"feeds":{{"cut":300.0,"plunge":100.0}}{head}}}"#
        )
    }

    /// Layer 1 rules only. The head-change rules J12 and J13 have their own test.
    fn job_issues(profile: &str, job: &JobFile) -> Vec<String> {
        let profile = parse_profile(profile).expect("profile");
        check_job_setup(job, &profile).iter().filter(|issue| issue.rule != "J12" && issue.rule != "J13").map(ToString::to_string).collect()
    }

    #[test]
    fn plasma_laser_peers_profile_is_valid_and_round_trips() {
        let profile = parse_profile(PLASMA_LASER).expect("valid");
        assert!(check_profile(&profile).is_empty());
        assert_eq!(profile.reference_head.as_deref(), Some("plasma"));
        assert!(profile.bed.is_none(), "no bed is invented");
        assert_eq!(profile.heads[1].shared_axes, vec!["x", "y"]);
        for head in &profile.heads {
            assert_eq!(HeadKind::parse(&head.kind).crib_type(), None);
            assert!(tools_for_op(head).is_empty());
        }
        let json = profile_to_json(&profile);
        assert_eq!(json["format"], "campanion-machine/3");
        assert_eq!(json["reference_head"], "plasma");
        assert_eq!(json["heads"][0]["shared_axes"], serde_json::json!(["x", "y"]));
        assert_eq!(parse_profile(&json.to_string()).expect("reparse"), profile);
    }

    #[test]
    fn v2_profile_migrates_to_v3_with_the_same_machine() {
        let v2 = r#"{"format":"campanion-machine/2","name":"Router","units":"inch","type":"gantry","bed":{"x":24,"y":18},
            "heads":[{"id":"spindle","kind":"spindle","process":"routing","offset":{"x":0,"y":0,"z":1},"safe_z":0.5,
                "changer":{"tools":[{"id":"t1","name":"End mill","sequence":"atc-1"}]},
                "tool_change":{"length":"controller","retract_z":-0.5}}]}"#;
        let profile = parse_profile(v2).expect("v2 loads");
        let changer = profile.heads[0].changer.as_ref().expect("changer");
        assert_eq!(changer.crib, None, "a v2 changer stays untyped");
        assert_eq!(changer.tools[0].t, None);
        assert!(profile.heads[0].shared_axes.is_empty());
        let json = profile_to_json(&profile);
        assert_eq!(json["format"], "campanion-machine/3");
        assert!(json["heads"][0]["changer"].get("crib").is_none(), "nothing is added to a legacy changer");
        assert!(json.get("reference_head").is_none());
        assert!((json["bed"]["x"].as_f64().expect("bed x") - 24.0).abs() < 1e-9);
        assert_eq!(parse_profile(&json.to_string()).expect("v3 reload"), profile);
    }

    #[test]
    fn v2_refuses_v3_only_keys() {
        let err = parse_profile(
            &one_head_with_changer("spindle", "milling", r#"{"crib":"spindle","tools":[{"id":"a"}]}"#).replace("machine/3", "machine/2"),
        )
        .expect_err("crib is v3");
        assert!(err.contains("crib"), "{err}");
        let err = parse_profile(
            r#"{"format":"campanion-machine/2","name":"M","units":"mm","type":"gantry","reference_head":"a","heads":[{"id":"a","process":"laser"}]}"#,
        )
        .expect_err("reference_head is v3");
        assert!(err.contains("reference_head"), "{err}");
    }

    #[test]
    fn legacy_untyped_changer_loads_round_trips_and_gets_j8_when_used() {
        let text = one_head_with_changer("spindle", "milling", r#"{"tools":[{"id":"t1"},{"id":"t2"}]}"#);
        let profile = parse_profile(&text).expect("legacy loads");
        let again = parse_profile(&profile_to_json(&profile).to_string()).expect("reload");
        assert_eq!(again, profile);
        assert!(tools_for_op(&profile.heads[0]).is_empty(), "an untyped changer offers no tools");
        let job = job(r#"[{"id":1,"diameter":6,"crib":"t1"}]"#, &format!("[{}]", op("pocket", "pocket", 1, None)), "");
        assert_eq!(
            job_issues(&text, &job),
            vec!["Head `spindle` has an untyped changer. Set its crib type in Machines before using it. (J8)".to_string()]
        );
        let unlinked = self::job(r#"[{"id":1,"diameter":6}]"#, &format!("[{}]", op("pocket", "pocket", 1, None)), "");
        assert!(job_issues(&text, &unlinked).is_empty(), "a job that does not use the changer is unchanged");
    }

    #[test]
    fn typed_crib_round_trips_and_scales_inches_but_not_temperatures() {
        let text = r#"{"format":"campanion-machine/3","name":"M","units":"inch","type":"gantry","heads":[
            {"id":"spindle","kind":"spindle","process":"milling","changer":{"crib":"spindle","tools":[
                {"id":"em","name":"quarter","t":3,"offset":{"x":0,"y":0,"z":2},"cutter":{"diameter":0.25,"length":2,"h":3}}]}},
            {"id":"indx","kind":"extruder","process":"fdm","changer":{"crib":"extruder","tools":[
                {"id":"n1","t":4,"nozzle":{"nozzle_diameter":0.02,"hotend":"brass","material":"PLA","temp":{"unit":"F","value":410},"standby":{"unit":"C","value":150}}}]}}]}"#;
        let profile = parse_profile(text).expect("parse");
        let spindle = profile.heads[0].changer.as_ref().expect("crib");
        assert_eq!(spindle.crib, Some(CribType::Spindle));
        let Some(ToolAttrs::Cutter(cutter)) = &spindle.tools[0].attrs else { panic!("cutter") };
        assert!((cutter.diameter.expect("d") - 6.35).abs() < 1e-9);
        assert!((cutter.length.expect("l") - 50.8).abs() < 1e-9);
        assert_eq!(cutter.h, Some(3));
        let indx = profile.heads[1].changer.as_ref().expect("crib");
        let Some(ToolAttrs::Nozzle(nozzle)) = &indx.tools[0].attrs else { panic!("nozzle") };
        assert_eq!(nozzle.temp, Some(Temperature { unit: Some(TempUnit::F), value: 410.0 }));
        assert!((nozzle.nozzle_diameter.expect("nd") - 0.508).abs() < 1e-9);
        let json = profile_to_json(&profile);
        let cutter_json = &json["heads"][0]["changer"]["tools"][0]["cutter"];
        assert!((cutter_json["diameter"].as_f64().expect("d") - 0.25).abs() < 1e-12);
        assert_eq!(json["heads"][1]["changer"]["tools"][0]["nozzle"]["temp"], serde_json::json!({"unit":"F","value":410.0}));
        assert_eq!(json["heads"][1]["changer"]["crib"], "extruder");
        assert_eq!(parse_profile(&json.to_string()).expect("reparse"), profile);
        assert_eq!(tools_for_op(&profile.heads[1]).len(), 1);
    }

    #[test]
    fn p1_plasma_or_laser_head_with_any_crib_is_refused() {
        for (kind, changer) in [("plasma", r#"{"tools":[{"id":"a"}]}"#), ("laser", r#"{"crib":"spindle","tools":[{"id":"a"}]}"#)] {
            let issues = issues_of(&one_head_with_changer(kind, kind, changer));
            assert!(
                issues.contains(&format!("Head `{kind}` is a {kind} head and can't have a tool crib. Remove the crib or change the head kind. (P1)")),
                "{issues:?}"
            );
        }
        let err = parse_profile(&one_head_with_changer("plasma", "plasma", r#"{"tools":[{"id":"a"}]}"#).replace("machine/3", "machine/2"))
            .expect_err("a legacy changer on a plasma head is refused on load");
        assert!(err.contains("(P1)"), "{err}");
    }

    #[test]
    fn p2_crib_type_must_match_head_kind() {
        let issues = issues_of(
            &one_head_with_changer("extruder", "fdm", r#"{"crib":"spindle","tools":[{"id":"a"}]}"#).replace("\"id\":\"extruder\"", "\"id\":\"indx\""),
        );
        assert_eq!(issues, vec!["Head `indx` is an extruder head. Its crib must be `extruder`, not `spindle`. (P2)".to_string()]);
    }

    #[test]
    fn p3_nozzle_in_spindle_crib_and_block_in_untyped_changer_are_refused() {
        let issues =
            issues_of(&one_head_with_changer("spindle", "milling", r#"{"crib":"spindle","tools":[{"id":"n1","nozzle":{"nozzle_diameter":0.4}}]}"#));
        assert_eq!(issues, vec!["Head `spindle`, tool `n1`: a nozzle can't go in a spindle crib. (P3)".to_string()]);
        let issues = issues_of(&one_head_with_changer("spindle", "milling", r#"{"tools":[{"id":"em6","cutter":{"diameter":6}}]}"#));
        assert_eq!(issues, vec!["Head `spindle`, tool `em6`: a cutter block needs a typed crib. Set the crib type to `spindle`. (P3)".to_string()]);
    }

    #[test]
    fn p4_p5_one_t_number_space_per_machine() {
        let issues =
            issues_of(&one_head_with_changer("spindle", "milling", r#"{"crib":"spindle","tools":[{"id":"em6","t":5},{"id":"drill3","t":5}]}"#));
        assert_eq!(issues, vec!["Head `spindle`: T5 is used by both `em6` and `drill3`. (P4)".to_string()]);
        let text = r#"{"format":"campanion-machine/3","name":"M","units":"mm","type":"gantry","heads":[
            {"id":"spindle","kind":"spindle","process":"milling","changer":{"crib":"spindle","tools":[{"id":"em6","t":5}]}},
            {"id":"indx","kind":"extruder","process":"fdm","changer":{"crib":"extruder","tools":[{"id":"n1","t":5}]}}]}"#;
        assert_eq!(issues_of(text), vec!["T5 is used on heads `spindle` and `indx`. This machine uses one tool-number space. (P5)".to_string()]);
    }

    #[test]
    fn p6_one_offset_table_per_machine() {
        let issues = issues_of(&one_head_with_changer(
            "spindle",
            "milling",
            r#"{"crib":"spindle","tools":[{"id":"em6","t":1,"cutter":{"h":5}},{"id":"drill3","t":2,"cutter":{"h":5}}]}"#,
        ));
        assert_eq!(issues, vec!["Head `spindle`: H5 is used by both `em6` and `drill3`. (P6)".to_string()]);
    }

    #[test]
    fn p7_tool_ids_are_unique_per_crib_and_per_machine() {
        let issues = issues_of(&one_head_with_changer("spindle", "milling", r#"{"crib":"spindle","tools":[{"id":"em6"},{"id":"em6"}]}"#));
        assert_eq!(issues, vec!["Head `spindle`: tool id `em6` appears twice. (P7)".to_string()]);
        let text = r#"{"format":"campanion-machine/3","name":"M","units":"mm","type":"gantry","heads":[
            {"id":"a","kind":"spindle","process":"milling","changer":{"crib":"spindle","tools":[{"id":"x"}]}},
            {"id":"b","kind":"spindle","process":"milling","changer":{"crib":"spindle","tools":[{"id":"x"}]}}]}"#;
        assert_eq!(issues_of(text), vec!["Tool id `x` is used on heads `a` and `b`. Crib tool ids must be unique on a machine. (P7)".to_string()]);
    }

    #[test]
    fn p8_p9_numbers_and_temperature_units() {
        let issues = issues_of(&one_head_with_changer(
            "spindle",
            "milling",
            r#"{"crib":"spindle","tools":[{"id":"em6","cutter":{"diameter":0,"length":-1}}]}"#,
        ));
        assert_eq!(
            issues,
            vec![
                "Head `spindle`, tool `em6`: diameter must be a positive number. (P8)".to_string(),
                "Head `spindle`, tool `em6`: length must be a positive number. (P8)".to_string()
            ]
        );
        let text = one_head_with_changer(
            "extruder",
            "fdm",
            r#"{"crib":"extruder","tools":[{"id":"n1","nozzle":{"nozzle_diameter":0.4,"temp":{"value":210}}}]}"#,
        )
        .replace("\"id\":\"extruder\"", "\"id\":\"indx\"");
        assert_eq!(issues_of(&text), vec!["Head `indx`, tool `n1`: temp needs a unit, C or F. (P9)".to_string()]);
        let err = parse_profile_unchecked(&one_head_with_changer("spindle", "milling", r#"{"crib":"spindle","tools":[{"id":"a","t":0}]}"#))
            .expect_err("T0 is not a tool number");
        assert!(err.contains("t must be a whole number of at least 1"), "{err}");
        let err = parse_profile_unchecked(&one_head_with_changer("spindle", "milling", r#"{"crib":"spindle","tools":[{"id":"a","t":1.5}]}"#))
            .expect_err("fractional T");
        assert!(err.contains("whole number"), "{err}");
        let err = parse_profile_unchecked(&one_head_with_changer(
            "extruder",
            "fdm",
            r#"{"crib":"extruder","tools":[{"id":"a","nozzle":{"temp":{"unit":"K","value":1}}}]}"#,
        ))
        .expect_err("K");
        assert!(err.contains("C or F"), "{err}");
    }

    #[test]
    fn p10_typed_crib_with_no_tools() {
        let issues = issues_of(&one_head_with_changer("spindle", "milling", r#"{"crib":"spindle","tools":[]}"#));
        assert_eq!(issues, vec!["Head `spindle`: the crib is empty. Add a tool or remove the crib. (P10)".to_string()]);
    }

    #[test]
    fn p11_p12_reference_head_and_p13_shared_axes() {
        let unknown = PLASMA_LASER.replace(r#""reference_head": "plasma""#, r#""reference_head": "torch""#);
        assert_eq!(issues_of(&unknown), vec!["Reference head `torch` isn't on this machine. Pick one of: plasma, laser. (P11)".to_string()]);
        let with_offset = PLASMA_LASER.replace(r#""reference_head": "plasma""#, r#""reference_head": "laser""#);
        assert_eq!(
            issues_of(&with_offset),
            vec!["Head `laser` is the reference head, so it can't have an offset. Other heads' offsets are measured from it. (P12)".to_string()]
        );
        let lonely = PLASMA_LASER.replacen(r#""shared_axes": ["x", "y"]"#, r#""shared_axes": ["x", "z", "q", "x"]"#, 1);
        assert_eq!(
            issues_of(&lonely),
            vec![
                "Head `plasma` shares axis `z`, but no other head does. Mark it on every head that rides that axis, or remove it. (P13)".to_string(),
                "Head `plasma`: shared axis `q` isn't an axis. Use x, y, z, a, b or c. (P13)".to_string(),
                "Head `plasma`: shared axis `x` is listed twice. (P13)".to_string(),
                "Head `laser` shares axis `y`, but no other head does. Mark it on every head that rides that axis, or remove it. (P13)".to_string(),
            ]
        );
    }

    #[test]
    fn parse_profile_reports_every_problem_together() {
        let text = r#"{"format":"campanion-machine/3","name":"Bad","units":"mm","type":"gantry","reference_head":"torch","heads":[
            {"id":"plasma","kind":"plasma","process":"plasma","changer":{"tools":[{"id":"a"}]}},
            {"id":"laser","kind":"laser","process":"laser","changer":{"crib":"extruder","tools":[{"id":"b"}]}}]}"#;
        let err = parse_profile(text).expect_err("refused");
        assert!(err.starts_with("machine profile `Bad` setup (3 problems):"), "{err}");
        assert_eq!(err.lines().count(), 4, "{err}");
        assert!(err.contains("(P1)") && err.contains("(P11)"), "{err}");
    }

    #[test]
    fn plasma_laser_job_ops_pin_heads_and_resolve() {
        let profile = parse_profile(PLASMA_LASER).expect("profile");
        let tools = r#"[{"id":1,"kerf":1.5},{"id":2,"kerf":0.1}]"#;
        let pinned = job(tools, &format!("[{},{}]", op("cut", "profile", 1, Some("plasma")), op("mark", "engrave", 2, Some("laser"))), "");
        let layer1: Vec<SetupIssue> = check_job_setup(&pinned, &profile).into_iter().filter(|issue| issue.rule != "J12").collect();
        assert!(layer1.is_empty(), "{layer1:?}");
        let used: Vec<&str> = used_heads(&pinned, &profile).iter().map(|head| head.id.as_str()).collect();
        assert_eq!(used, vec!["plasma", "laser"]);
        let laser_only = job(tools, &format!("[{}]", op("mark", "engrave", 2, Some("laser"))), "");
        assert_eq!(job_head(&laser_only, &profile).map(|head| head.id.as_str()), Some("laser"), "the one pinned head is the job head");
        let unpinned = job(tools, &format!("[{}]", op("mark", "engrave", 2, None)), "");
        assert_eq!(job_head(&unpinned, &profile).map(|head| head.id.as_str()), Some("plasma"), "no pin keeps the first-head default");
    }

    #[test]
    fn j12_offset_lines_and_j13_corridor() {
        let tools = r#"[{"id":1,"kerf":1.5},{"id":2,"kerf":0.1}]"#;
        let pinned = job(tools, &format!("[{},{}]", op("cut", "profile", 1, Some("plasma")), op("mark", "engrave", 2, Some("laser"))), "");
        let issues = |text: &str| -> Vec<String> {
            let profile = parse_profile(text).expect("profile");
            check_job_setup(&pinned, &profile).iter().map(ToString::to_string).collect()
        };
        // No head_change at all: both heads need offset lines, the reference head too.
        assert_eq!(
            issues(PLASMA_LASER),
            vec![
                "Head `plasma` is the reference head but has no head_change offset lines. Enter the line that restores its own offset, so changing back to it undoes the other head's offset. (J12)".to_string(),
                "Head `laser` has no head_change offset lines. Enter the line that applies its offset on your controller; CAMpanion does not write offset values. (J12)".to_string(),
            ]
        );
        let ready = PLASMA_LASER
            .replacen(r#""shared_axes": ["x", "y"]}"#, r#""shared_axes": ["x", "y"], "head_change": {"offset": ["G54"]}}"#, 1)
            .replacen(r#""shared_axes": ["x", "y"]}"#, r#""shared_axes": ["x", "y"], "head_change": {"offset": ["G55"]}}"#, 1);
        assert!(issues(&ready).is_empty(), "{:?}", issues(&ready));
        // Heads that don't share X and Y move separately and need a corridor.
        let separate = ready.replace(r#""shared_axes": ["x", "y"], "#, "");
        assert_eq!(
            issues(&separate),
            vec![
                "Head `plasma` doesn't share X and Y with `laser`, so they move separately. Enter a swap corridor (head_change.corridor, machine X Y points) for head `plasma`. (J13)".to_string(),
                "Head `laser` doesn't share X and Y with `plasma`, so they move separately. Enter a swap corridor (head_change.corridor, machine X Y points) for head `laser`. (J13)".to_string(),
            ]
        );
        let corridor = separate
            .replace(r#""offset": ["G54"]}"#, r#""offset": ["G54"], "corridor": [{"x": 10, "y": 20}]}"#)
            .replace(r#""offset": ["G55"]}"#, r#""offset": ["G55"], "corridor": [{"x": 30, "y": 20}]}"#);
        assert!(issues(&corridor).is_empty(), "{:?}", issues(&corridor));
        let profile = parse_profile(&corridor).expect("profile");
        let laser = profile.heads[1].head_change.clone().expect("head_change");
        assert_eq!(laser.corridor, vec![[30.0, 20.0]]);
        assert_eq!(laser.offset, vec!["G55".to_string()]);
        // It round-trips through the saved profile.
        let again = parse_profile(&profile_to_json(&profile).to_string()).expect("again");
        assert_eq!(again.heads[1].head_change, profile.heads[1].head_change);
    }

    #[test]
    fn head_change_lines_are_checked_on_load() {
        let with = |change: &str| {
            PLASMA_LASER.replacen(r#""shared_axes": ["x", "y"]}"#, &format!(r#""shared_axes": ["x", "y"], "head_change": {change}}}"#), 1)
        };
        assert!(parse_profile(&with(r#"{"offset": [""]}"#)).expect_err("empty").contains("empty line"));
        assert!(parse_profile(&with(r#"{"offset": ["%"]}"#)).expect_err("tape").contains("tape mark"));
        assert!(parse_profile(&with(r#"{"offset": ["G54\nG0 X0"]}"#)).expect_err("control").contains("control character"));
        assert!(parse_profile(&with(r#"{"park": ["(END HEAD CHANGE)"]}"#)).expect_err("marker").contains("HEAD CHANGE"));
        assert!(parse_profile(&with(r#"{"corridor": [{"x": 1}]}"#)).expect_err("corridor y").contains("corridor[0].y is required"));
        assert!(parse_profile(&with(r#"{"offsets": ["G54"]}"#)).is_err());
    }

    #[test]
    fn j1_to_j11_messages() {
        let tools = r#"[{"id":1,"kerf":1.5},{"id":2,"kerf":0.1}]"#;
        // J1: unknown head, and a missing head once ops are pinned.
        let j1 = job(
            tools,
            &format!("[{},{}]", op("outline", "profile", 1, Some("torch")), op("mark", "engrave", 2, None)),
            r#","cut_order":["outline","mark"]"#,
        );
        let mut with_pin = job_issues(PLASMA_LASER, &j1);
        with_pin.sort();
        assert_eq!(
            with_pin,
            vec![
                "Op `mark` needs a head. Pick one of: plasma, laser. (J1)".to_string(),
                "Op `outline` names head `torch`, which isn't on this machine. Pick one of: plasma, laser. (J1)".to_string(),
            ]
        );
        // J4: a spindle-only op on a thermal head; a raster op off a laser head.
        let j4 = job(r#"[{"id":1,"diameter":6}]"#, &format!("[{}]", op("face", "face", 1, Some("plasma"))), "");
        assert_eq!(
            job_issues(PLASMA_LASER, &j4),
            vec!["Op `face` is a face op for a spindle and can't run on head `plasma`, a plasma head. (J4)".to_string()]
        );
        // J5: one block, two heads.
        let j5 = job(
            r#"[{"id":1,"diameter":6,"crib":"em6"},{"id":2,"kerf":1.5}]"#,
            &format!("[{},{}]", op("face", "pocket", 1, Some("spindle")), op("outline", "profile", 2, Some("plasma"))),
            r#","cut_order":[["face","outline"]]"#,
        );
        assert_eq!(
            job_issues(MILL_PLASMA, &j5),
            vec!["Block 1 in cut_order mixes heads: `face` is on `spindle` and `outline` is on `plasma`. Split the block. (J5)".to_string()]
        );
        let split = job(
            r#"[{"id":1,"diameter":6,"crib":"em6"},{"id":2,"kerf":1.5}]"#,
            &format!("[{},{}]", op("face", "pocket", 1, Some("spindle")), op("outline", "profile", 2, Some("plasma"))),
            r#","cut_order":[["face"],["outline"]]"#,
        );
        assert!(job_issues(MILL_PLASMA, &split).is_empty(), "{:?}", job_issues(MILL_PLASMA, &split));
        // J2: a link to a tool on another head's crib or to no crib tool at all.
        let j2 = job(r#"[{"id":1,"diameter":6,"crib":"em9"}]"#, &format!("[{}]", op("pocket", "pocket", 1, Some("spindle"))), "");
        assert_eq!(job_issues(MILL_PLASMA, &j2), vec!["Tool 1 links to `em9`, which isn't in any crib on this machine. (J2)".to_string()]);
        // J6 and J9 on the same typed crib.
        let incomplete =
            MILL_PLASMA.replace(r#"{"id": "em3", "t": 2, "cutter": {"diameter": 3}}"#, r#"{"id": "em3", "cutter": {"length": 30, "h": 7}}"#);
        let j6 = job(r#"[{"id":2,"diameter":3,"crib":"em3"}]"#, &format!("[{}]", op("pocket", "pocket", 2, Some("spindle"))), "");
        assert_eq!(
            job_issues(&incomplete, &j6),
            vec![
                "Tool 2 links to `em3`, which uses H7, but the post writes the length offset as H2. Set h to 2 or leave it empty. (J9)".to_string(),
                "Head `spindle`, tool `em3`: needs a T number before a job can use it. (J6)".to_string(),
                "Head `spindle`, tool `em3`: needs a diameter before a job can use it. (J6)".to_string(),
            ]
        );
        let j9 = job(
            r#"[{"id":1,"diameter":6.5,"crib":"em6"},{"id":3,"diameter":3,"crib":"em3"}]"#,
            &format!("[{},{}]", op("a", "pocket", 1, Some("spindle")), op("b", "pocket", 3, Some("spindle"))),
            "",
        );
        assert_eq!(
            job_issues(MILL_PLASMA, &j9),
            vec![
                "Tool 1 links to `em6`, but their diameters differ. Fix one of them. (J9)".to_string(),
                "Tool 3 links to `em3`, which is T2. The job tool id is the posted T number, so set it to 2. (J9)".to_string(),
            ]
        );
        // J7: an op on a head with a typed crib names no crib tool.
        let j7 = job(r#"[{"id":1,"diameter":6}]"#, &format!("[{}]", op("pocket", "pocket", 1, Some("spindle"))), "");
        assert_eq!(
            job_issues(MILL_PLASMA, &j7),
            vec!["Op `pocket` runs on head `spindle`, which has a crib. Link its tool 1 to one of: em6, em3. (J7)".to_string()]
        );
        // J10: a multi-tool job on a spindle with no tool_change.
        let no_change = MILL_PLASMA.replace(r#""tool_change": {"length": "controller"},"#, "");
        let j10 = job(
            r#"[{"id":1,"diameter":6,"crib":"em6"},{"id":2,"diameter":3,"crib":"em3"}]"#,
            &format!("[{},{}]", op("a", "pocket", 1, Some("spindle")), op("b", "pocket", 2, Some("spindle"))),
            "",
        );
        assert!(job_issues(MILL_PLASMA, &j10).is_empty());
        assert_eq!(
            job_issues(&no_change, &j10),
            vec!["Ops on head `spindle` use tools 1 and 2, but the head has no tool_change setup. Add one in the machine profile, or split the job by tool. (J10)".to_string()]
        );
        // J11: two heads need a reference head and offsets.
        let two = job(
            r#"[{"id":1,"kerf":1.5},{"id":2,"kerf":0.1}]"#,
            &format!("[{},{}]", op("cut", "profile", 1, Some("plasma")), op("mark", "engrave", 2, Some("laser"))),
            "",
        );
        let no_reference = PLASMA_LASER.replace(r#""reference_head": "plasma","#, "");
        assert_eq!(
            job_issues(&no_reference, &two),
            vec![
                "This job uses heads plasma and laser, so the machine needs a reference_head that the other heads' offsets are measured from. (J11)"
                    .to_string()
            ]
        );
        let no_offset = PLASMA_LASER.replace(r#", "offset": {"x": 1, "y": 2, "z": 3}"#, "");
        assert_eq!(
            job_issues(&no_offset, &two),
            vec!["Head `laser` has no offset from reference head `plasma`. Enter it in the machine profile. (J11)".to_string()]
        );
    }

    #[test]
    fn j3_plasma_op_with_a_crib_link_is_refused_and_a_material_op_passes() {
        let linked = job(r#"[{"id":1,"diameter":6,"crib":"em6"}]"#, &format!("[{}]", op("outline", "profile", 1, Some("plasma"))), "");
        let issues = job_issues(MILL_PLASMA, &linked);
        assert_eq!(
            issues,
            vec!["Op `outline` runs on head `plasma`, which has no tool crib, so its tool 1 can't link to crib tool `em6`. Plasma ops use a material instead. (J3)".to_string()]
        );
        let plain = job(r#"[{"id":1,"kerf":1.5}]"#, &format!("[{}]", op("outline", "profile", 1, Some("plasma"))), "");
        assert!(job_issues(MILL_PLASMA, &plain).is_empty());
    }

    #[test]
    fn j2_link_to_another_heads_crib() {
        let text = r#"{"format":"campanion-machine/3","name":"Two spindles","units":"mm","type":"gantry","heads":[
            {"id":"a","kind":"spindle","process":"milling","changer":{"crib":"spindle","tools":[{"id":"x","t":1,"cutter":{"diameter":6}}]}},
            {"id":"b","kind":"spindle","process":"milling","changer":{"crib":"spindle","tools":[{"id":"y","t":2,"cutter":{"diameter":6}}]}}]}"#;
        let linked = job(r#"[{"id":2,"diameter":6,"crib":"y"}]"#, &format!("[{}]", op("pocket", "pocket", 2, Some("a"))), "");
        assert_eq!(job_issues(text, &linked), vec!["Op `pocket`: tool `y` isn't in the crib of head `a`. (J2)".to_string()]);
    }

    #[test]
    fn cut_order_blocks_keep_the_flat_order_and_v1_refuses_head_keys() {
        let tools = r#"[{"id":1,"kerf":1.5}]"#;
        let blocks = job(
            tools,
            &format!("[{},{},{}]", op("a", "profile", 1, None), op("b", "profile", 1, None), op("c", "profile", 1, None)),
            r#","cut_order":[["c","a"],"b"]"#,
        );
        assert_eq!(blocks.cut_order(), &["c".to_string(), "a".to_string(), "b".to_string()]);
        assert_eq!(blocks.cut_blocks(), &[vec!["c".to_string(), "a".to_string()]]);
        let v1 = r#"{"format":"campanion-job/1","source":{"path":"a.svg","hash":"0000000000000000"},"units":"mm","tools":[{"id":1,"kerf":1}],
            "operations":[{"name":"a","type":"profile","layers":["0"],"side":"outside","tool_id":1,"depth":1,"step_down":1,"feeds":{"cut":100},"head":"laser"}]}"#;
        let err = crate::jobfile::parse(v1, Path::new("job.json")).expect_err("v1");
        assert!(err.to_string().contains("operations[].head needs a campanion-job/2 file"), "{err}");
    }
}
