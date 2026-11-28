//! Checks for an extruder (FFF) program: the deposited-strand rules from the planar FFF plan.
//!
//! This runs only on a program that extrudes. Mill, lathe, torch and laser programs go through
//! [`crate::verify`] as before and are never passed here.
//!
//! Rules:
//! - Every tool tip stays inside the bed rectangle and between Z 0 and the build height.
//! - A move that pushes filament carries a length equal to its path length times the filament
//!   per millimetre of path declared for its feature (first-layer values on layer 0), within the
//!   relative tolerance.
//! - A travel (the non-extruding moves between two extruding moves) longer than the retraction
//!   threshold happens while retracted. A travel at or below the threshold is not retracted.
//! - A retraction is a move with no travel and a negative length. It is recovered by a move with
//!   no travel and the same positive length before the next extrusion. Nothing extrudes while
//!   retracted, and a second retraction before the recovery is an error.
//! - The nozzle has been heated with a wait before the first extrusion.
//! - Layer events count up from 0 with rising Z.
//! - When a volumetric limit is given, no extruding move exceeds it.
//! - The first approach must not move X/Y and Z in the same motion: from an unknown start,
//!   Z is raised to the user-supplied approach height, then XY travels at that height, then Z
//!   lowers to the first layer. A first XY travel below the approach height is refused.
//! - After the last extrusion the program must lift Z without moving XY, using a user-supplied
//!   height.
//! - With wave checks, wave overhang fronts stay inside the overhang, keep their spacing, start
//!   next to earlier material and print in order (see [`crate::FffWaveCheck`]).

use std::collections::BTreeMap;
use std::fmt;

use crate::{ClBlock, ClMotion, Event, Heater, PrintFeature, Program};

/// Limits and declared flows for [`verify_fff`]. Every value comes from the user's machine,
/// filament and process data; nothing here has a default.
#[derive(Clone, Debug, PartialEq)]
pub struct FffVerifyOptions {
    /// Bed rectangle in machine millimetres: `[x_min, x_max, y_min, y_max]`.
    pub bed: [f64; 4],
    /// Build height, millimetres.
    pub z_max: f64,
    /// A travel longer than this, millimetres, must be retracted.
    pub retract_min_travel: f64,
    /// Filament millimetres per millimetre of path, per feature, on layer 0.
    pub flow_first_layer: BTreeMap<PrintFeature, f64>,
    /// Filament millimetres per millimetre of path, per feature, on later layers.
    pub flow: BTreeMap<PrintFeature, f64>,
    /// Filament cross-section, square millimetres. Used for the volumetric check.
    pub filament_area: f64,
    /// Largest melt rate, cubic millimetres per second, when the user entered one.
    pub max_volumetric: Option<f64>,
    /// Relative tolerance on extrusion lengths, for example `1e-6`.
    pub relative_tolerance: f64,
    /// Absolute Z, millimetres, at which the first XY approach must travel. A user-supplied
    /// value (the job's `approach_height`, or first-layer height plus z-hop).
    pub approach_height: f64,
    /// Longest wipe, millimetres: a move that retracts while travelling in XY at constant Z is
    /// allowed when this is set and the moves of one wipe add up to at most this. `None`
    /// refuses any retraction while moving.
    pub wipe_max: Option<f64>,
    /// Features printed with a varying bead (gap fill): filament per millimetre may lie anywhere
    /// in `(min, max)`, given for layer 0 and for later layers. Overrides `flow` for the feature.
    pub flow_range: BTreeMap<PrintFeature, ((f64, f64), (f64, f64))>,
    /// Wave overhang checks, when the job has wave overhangs.
    pub wave: Option<crate::FffWaveCheck>,
}

/// One rule broken by an extruder program. `block` is the index within its toolpath.
#[derive(Clone, Debug, PartialEq)]
pub enum FffIssue {
    /// A tool tip lies outside the bed or the build height.
    OutOfBounds { toolpath: usize, block: usize, x: f64, y: f64, z: f64 },
    /// Extruded length differs from path length times the declared flow.
    ExtrusionMismatch { toolpath: usize, block: usize, expected: f64, found: f64 },
    /// No flow was declared for this feature on this layer.
    UndeclaredFlow { toolpath: usize, block: usize, feature: Option<PrintFeature> },
    /// A travel longer than the threshold was not retracted.
    UnretractedTravel { toolpath: usize, block: usize, length: f64 },
    /// A travel at or below the threshold was retracted.
    NeedlessRetraction { toolpath: usize, block: usize, length: f64 },
    /// Filament was pushed while retracted.
    ExtrudeWhileRetracted { toolpath: usize, block: usize },
    /// One wipe moved further than the allowed wipe distance.
    WipeTooLong { toolpath: usize, block: usize, length: f64, max: f64 },
    /// A second retraction before the first was recovered.
    DoubleRetraction { toolpath: usize, block: usize },
    /// A recovery with nothing retracted, or of a different length.
    BadRecovery { toolpath: usize, block: usize, retracted: f64, recovered: f64 },
    /// Filament was pulled back while moving. Wipe is not supported yet.
    RetractWhileMoving { toolpath: usize, block: usize },
    /// Extrusion before the nozzle was heated with a wait.
    ColdExtrusion { toolpath: usize, block: usize },
    /// Layer numbers do not count up from 0, or Z does not rise.
    LayerOrder { toolpath: usize, block: usize, index: u32, z: f64 },
    /// Melt rate above the user's limit.
    VolumetricTooHigh { toolpath: usize, block: usize, rate: f64, limit: f64 },
    /// A motion kind an extruder program cannot use yet (arc, helix, thread).
    UnsupportedMotion { toolpath: usize, block: usize },
    /// A value is not finite or not positive where it must be.
    BadOption { what: &'static str },
    /// The first approach commands X/Y and Z in the same move, or first establishes XY while lowering Z.
    CombinedFirstApproach { toolpath: usize, block: usize },
    /// The first XY travel is at a Z below the user-supplied approach height.
    FirstApproachTooLow { toolpath: usize, block: usize, z: f64, approach: f64 },
    /// The program extrudes and never lifts Z after the last extrusion.
    MissingEndLift,
    /// A wave overhang rule is broken.
    Wave(crate::WaveIssue),
}

impl fmt::Display for FffIssue {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::OutOfBounds { toolpath, block, x, y, z } => {
                write!(f, "toolpath {toolpath} block {block}: tip ({x:.3}, {y:.3}, {z:.3}) is outside the bed or build height")
            }
            Self::ExtrusionMismatch { toolpath, block, expected, found } => {
                write!(f, "toolpath {toolpath} block {block}: extruded {found:.5} mm, expected {expected:.5} mm from path length and flow")
            }
            Self::UndeclaredFlow { toolpath, block, feature } => match feature {
                Some(feature) => write!(f, "toolpath {toolpath} block {block}: no flow declared for {}", feature.as_str()),
                None => write!(f, "toolpath {toolpath} block {block}: extrusion before any feature event"),
            },
            Self::UnretractedTravel { toolpath, block, length } => {
                write!(f, "toolpath {toolpath} block {block}: travel of {length:.3} mm is longer than the retraction threshold and was not retracted")
            }
            Self::NeedlessRetraction { toolpath, block, length } => {
                write!(f, "toolpath {toolpath} block {block}: travel of {length:.3} mm is within the retraction threshold but was retracted")
            }
            Self::ExtrudeWhileRetracted { toolpath, block } => write!(f, "toolpath {toolpath} block {block}: extrusion while retracted"),
            Self::WipeTooLong { toolpath, block, length, max } => {
                write!(f, "toolpath {toolpath} block {block}: wipe of {length:.3} mm is longer than the {max:.3} mm wipe distance")
            }
            Self::DoubleRetraction { toolpath, block } => write!(f, "toolpath {toolpath} block {block}: retraction while already retracted"),
            Self::BadRecovery { toolpath, block, retracted, recovered } => {
                write!(f, "toolpath {toolpath} block {block}: recovered {recovered:.5} mm with {retracted:.5} mm retracted")
            }
            Self::RetractWhileMoving { toolpath, block } => write!(f, "toolpath {toolpath} block {block}: filament pulled back during a move"),
            Self::ColdExtrusion { toolpath, block } => {
                write!(f, "toolpath {toolpath} block {block}: extrusion before the nozzle was heated with a wait")
            }
            Self::LayerOrder { toolpath, block, index, z } => {
                write!(f, "toolpath {toolpath} block {block}: layer {index} at Z {z:.4} is out of order")
            }
            Self::VolumetricTooHigh { toolpath, block, rate, limit } => {
                write!(f, "toolpath {toolpath} block {block}: melt rate {rate:.3} mm³/s is above the limit {limit:.3} mm³/s")
            }
            Self::UnsupportedMotion { toolpath, block } => {
                write!(f, "toolpath {toolpath} block {block}: only straight moves are supported in an extruder program")
            }
            Self::BadOption { what } => write!(f, "verify option {what} is not valid"),
            Self::CombinedFirstApproach { toolpath, block } => {
                write!(
                    f,
                    "toolpath {toolpath} block {block}: first approach moves X/Y and Z together; raise to the approach height, travel in XY, then lower Z"
                )
            }
            Self::FirstApproachTooLow { toolpath, block, z, approach } => {
                write!(f, "toolpath {toolpath} block {block}: first XY travel is at Z {z:.3}, below the approach height {approach:.3}")
            }
            Self::MissingEndLift => write!(f, "the program has no Z lift after the last extrusion"),
            Self::Wave(issue) => write!(f, "{issue}"),
        }
    }
}

/// What [`verify_fff`] found.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct FffReport {
    /// Broken rules, in program order.
    pub issues: Vec<FffIssue>,
    /// Net filament pushed, millimetres (retractions and recoveries cancel).
    pub filament_mm: f64,
    /// Layer events seen.
    pub layers: u32,
    /// Programmed time from feeds and dwells only, seconds. Acceleration is not modelled.
    pub feed_time_s: f64,
    /// Extruding moves.
    pub extrude_moves: usize,
    /// Retractions.
    pub retractions: usize,
    /// Extruded path length per feature, millimetres.
    pub path_mm: BTreeMap<PrintFeature, f64>,
}

impl FffReport {
    /// True when no rule was broken.
    pub fn is_clean(&self) -> bool {
        self.issues.is_empty()
    }
}

/// Most issues recorded before the rest are dropped.
const MAX_ISSUES: usize = 1000;
/// Moves shorter than this, millimetres, count as standing still.
const STILL_MM: f64 = 1e-9;

struct Travel {
    length: f64,
    all_retracted: bool,
    any_retracted: bool,
    /// Retracted for a temperature reach-wait (M109 R) that is still held. That retract is
    /// not a travel retract, so a short move at park height must not be flagged as needless.
    park_held: bool,
}

impl Travel {
    fn new() -> Self {
        Self { length: 0.0, all_retracted: true, any_retracted: false, park_held: false }
    }
}

fn positive(value: f64) -> bool {
    value.is_finite() && value > 0.0
}

/// Check an extruder program against `options`.
pub fn verify_fff(program: &Program, options: &FffVerifyOptions) -> FffReport {
    let mut report = FffReport::default();
    let [x_min, x_max, y_min, y_max] = options.bed;
    let bad = |what| FffIssue::BadOption { what };
    if !(options.bed.iter().all(|v| v.is_finite()) && x_min < x_max && y_min < y_max) {
        report.issues.push(bad("bed"));
    }
    if !positive(options.z_max) {
        report.issues.push(bad("z_max"));
    }
    if !(options.retract_min_travel.is_finite() && options.retract_min_travel >= 0.0) {
        report.issues.push(bad("retract_min_travel"));
    }
    if !positive(options.filament_area) {
        report.issues.push(bad("filament_area"));
    }
    if !(options.relative_tolerance.is_finite() && options.relative_tolerance >= 0.0) {
        report.issues.push(bad("relative_tolerance"));
    }
    if !positive(options.approach_height) {
        report.issues.push(bad("approach_height"));
    }
    if options.wave.is_some_and(|w| !w.is_valid()) {
        report.issues.push(bad("wave"));
    }
    if !report.issues.is_empty() {
        return report;
    }
    let push = |report: &mut FffReport, issue: FffIssue| {
        if report.issues.len() < MAX_ISSUES {
            report.issues.push(issue);
        }
    };
    let mut pos: [Option<f64>; 3] = [None; 3];
    let mut last_tip: Option<[f64; 3]> = None;
    let mut xy_established = false;
    let mut z_at_last_extrude: Option<f64> = None;
    let mut lifted_after_extrude = false;
    let mut layer: Option<(u32, f64)> = None;
    let mut feature: Option<PrintFeature> = None;
    let mut heated = false;
    let mut cold_reported = false;
    let mut retracted = 0.0_f64;
    let mut wiping: Option<f64> = None;
    let mut travel = Travel::new();
    for (toolpath, path) in program.toolpaths().iter().enumerate() {
        for (block, item) in path.blocks().iter().enumerate() {
            match item {
                ClBlock::Event(event) => match event {
                    Event::Heater { heater: Heater::Nozzle, celsius, wait, reach } => {
                        if *celsius <= 0.0 {
                            heated = false;
                        } else if *wait {
                            heated = true;
                        }
                        // A retract already in force for a reach-wait is held through the
                        // subsequent travel at park Z; it is not a travel retract.
                        if *wait && *reach && retracted > 0.0 {
                            travel.park_held = true;
                        }
                    }
                    Event::Layer { index, z } => {
                        let ok = match layer {
                            None => *index == 0,
                            Some((last, last_z)) => *index == last.saturating_add(1) && *z > last_z,
                        };
                        if !ok {
                            push(&mut report, FffIssue::LayerOrder { toolpath, block, index: *index, z: *z });
                        }
                        layer = Some((*index, *z));
                        report.layers = report.layers.saturating_add(1);
                    }
                    Event::Feature { feature: next } => feature = Some(*next),
                    Event::Dwell { seconds } if seconds.is_finite() && *seconds > 0.0 => report.feed_time_s += seconds,
                    _ => {}
                },
                ClBlock::Motion(motion) => {
                    let (to, feed, extrude) = match motion {
                        ClMotion::Rapid { to, feed } => (to.tip(), *feed, None),
                        ClMotion::Linear { to, feed, extrude_mm, .. } => (to.tip(), Some(*feed), *extrude_mm),
                        ClMotion::Arc { .. } | ClMotion::Helix { .. } | ClMotion::Thread { .. } => {
                            push(&mut report, FffIssue::UnsupportedMotion { toolpath, block });
                            continue;
                        }
                    };
                    let end = [to.x(), to.y(), to.z()];
                    let xy_known = pos[0].is_some() && pos[1].is_some();
                    let z_diff = pos[2].is_none_or(|z| (z - end[2]).abs() > STILL_MM);
                    let xy_diff = match (pos[0], pos[1]) {
                        (Some(x), Some(y)) => (x - end[0]).abs() > STILL_MM || (y - end[1]).abs() > STILL_MM,
                        _ => true,
                    };
                    // When XY is still unknown and Z changes, only Z is commanded, matching the
                    // post: a G0 from an unknown start writes Z first and leaves X/Y unwritten.
                    let (cmd_xy, cmd_z) = if !xy_known && z_diff { (false, true) } else { (xy_diff, z_diff) };
                    if !xy_established && cmd_z && pos[2].is_some_and(|z| end[2] < z - STILL_MM) {
                        push(&mut report, FffIssue::CombinedFirstApproach { toolpath, block });
                    }
                    if !xy_established && cmd_xy {
                        if cmd_z {
                            push(&mut report, FffIssue::CombinedFirstApproach { toolpath, block });
                        }
                        let travel_z = pos[2].unwrap_or(end[2]);
                        if pos[2].is_none() || travel_z + 1e-9 < options.approach_height {
                            push(&mut report, FffIssue::FirstApproachTooLow { toolpath, block, z: travel_z, approach: options.approach_height });
                        }
                        xy_established = true;
                    }
                    let inside = end[0] >= x_min && end[0] <= x_max && end[1] >= y_min && end[1] <= y_max && end[2] >= 0.0 && end[2] <= options.z_max;
                    if !inside {
                        push(&mut report, FffIssue::OutOfBounds { toolpath, block, x: end[0], y: end[1], z: end[2] });
                    }
                    let (dxy, d3) = match last_tip {
                        Some(start) => {
                            let (dx, dy, dz) = (end[0] - start[0], end[1] - start[1], end[2] - start[2]);
                            ((dx * dx + dy * dy).sqrt(), (dx * dx + dy * dy + dz * dz).sqrt())
                        }
                        None => (0.0, 0.0),
                    };
                    if let Some(feed) = feed
                        && positive(feed)
                    {
                        report.feed_time_s += d3 / feed * 60.0;
                    }
                    if cmd_xy {
                        pos[0] = Some(end[0]);
                        pos[1] = Some(end[1]);
                    }
                    if cmd_z {
                        pos[2] = Some(end[2]);
                    }
                    last_tip = Some(end);
                    if z_at_last_extrude.is_some() && cmd_z && !cmd_xy && pos[2].is_some_and(|z| z > z_at_last_extrude.unwrap_or(z) + STILL_MM) {
                        lifted_after_extrude = true;
                    }
                    if !matches!(extrude, Some(l) if l < 0.0 && d3 > STILL_MM) {
                        wiping = None;
                    }
                    match extrude {
                        None => {
                            if dxy > STILL_MM {
                                travel.length += dxy;
                                if retracted > 0.0 {
                                    travel.any_retracted = true;
                                } else {
                                    travel.all_retracted = false;
                                }
                            }
                        }
                        Some(length) if d3 <= STILL_MM => {
                            if length < 0.0 {
                                if retracted > 0.0 {
                                    push(&mut report, FffIssue::DoubleRetraction { toolpath, block });
                                }
                                retracted += -length;
                                report.retractions += 1;
                            } else if length > 0.0 {
                                let tol = options.relative_tolerance * retracted.max(length) + 1e-9;
                                if retracted <= 0.0 || (length - retracted).abs() > tol {
                                    push(&mut report, FffIssue::BadRecovery { toolpath, block, retracted, recovered: length });
                                }
                                retracted = 0.0;
                            }
                            report.filament_mm += length;
                        }
                        Some(length) => {
                            if length < 0.0 {
                                let flat = (d3 - dxy).abs() <= STILL_MM;
                                match options.wipe_max {
                                    Some(max) if flat => {
                                        let so_far = match wiping {
                                            Some(w) => w,
                                            None => {
                                                if retracted > 0.0 {
                                                    push(&mut report, FffIssue::DoubleRetraction { toolpath, block });
                                                }
                                                report.retractions += 1;
                                                0.0
                                            }
                                        };
                                        let total = so_far + dxy;
                                        if total > max + 1e-6 {
                                            push(&mut report, FffIssue::WipeTooLong { toolpath, block, length: total, max });
                                        }
                                        wiping = Some(total);
                                        retracted += -length;
                                        // A wipe moves the nozzle while retracted: it counts as retracted travel.
                                        travel.length += dxy;
                                        travel.any_retracted = true;
                                    }
                                    _ => push(&mut report, FffIssue::RetractWhileMoving { toolpath, block }),
                                }
                                report.filament_mm += length;
                                continue;
                            }
                            if retracted > 0.0 {
                                push(&mut report, FffIssue::ExtrudeWhileRetracted { toolpath, block });
                            }
                            if !heated && !cold_reported {
                                push(&mut report, FffIssue::ColdExtrusion { toolpath, block });
                                cold_reported = true;
                            }
                            let first = layer.is_none_or(|(index, _)| index == 0);
                            let table = if first { &options.flow_first_layer } else { &options.flow };
                            let range = feature.and_then(|f| options.flow_range.get(&f)).map(|r| if first { r.0 } else { r.1 });
                            if let Some((lo, hi)) = range {
                                let tol = options.relative_tolerance * (d3 * hi).max(length) + 1e-9;
                                if length < d3 * lo - tol || length > d3 * hi + tol {
                                    let expected = if length < d3 * lo { d3 * lo } else { d3 * hi };
                                    push(&mut report, FffIssue::ExtrusionMismatch { toolpath, block, expected, found: length });
                                }
                            } else {
                                match feature.and_then(|f| table.get(&f)) {
                                    Some(per_mm) => {
                                        let expected = d3 * per_mm;
                                        let tol = options.relative_tolerance * expected.max(length) + 1e-9;
                                        if (length - expected).abs() > tol {
                                            push(&mut report, FffIssue::ExtrusionMismatch { toolpath, block, expected, found: length });
                                        }
                                    }
                                    None => push(&mut report, FffIssue::UndeclaredFlow { toolpath, block, feature }),
                                }
                            }
                            if let (Some(limit), Some(feed)) = (options.max_volumetric, feed)
                                && d3 > STILL_MM
                            {
                                let rate = length / d3 * options.filament_area * feed / 60.0;
                                if rate > limit * (1.0 + options.relative_tolerance) {
                                    push(&mut report, FffIssue::VolumetricTooHigh { toolpath, block, rate, limit });
                                }
                            }
                            if travel.length > STILL_MM {
                                if travel.length > options.retract_min_travel && !travel.all_retracted {
                                    push(&mut report, FffIssue::UnretractedTravel { toolpath, block, length: travel.length });
                                } else if travel.length <= options.retract_min_travel && travel.any_retracted && !travel.park_held {
                                    push(&mut report, FffIssue::NeedlessRetraction { toolpath, block, length: travel.length });
                                }
                            }
                            travel = Travel::new();
                            report.filament_mm += length;
                            report.extrude_moves += 1;
                            z_at_last_extrude = pos[2];
                            lifted_after_extrude = false;
                            if let Some(f) = feature {
                                *report.path_mm.entry(f).or_insert(0.0) += d3;
                            }
                        }
                    }
                }
            }
        }
    }
    if report.extrude_moves > 0 && !lifted_after_extrude {
        push(&mut report, FffIssue::MissingEndLift);
    }
    if let Some(c) = &options.wave {
        for issue in crate::fff_wave::check_waves(program, c) {
            push(&mut report, FffIssue::Wave(issue));
        }
    }
    report
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{ClPath, CompensationMode, Feeds, MoveRole, Pose, Vec3};

    // Example values for tests only. They describe no printer or filament.
    const APPROACH: f64 = 5.0;
    const FLOW: f64 = 0.05;

    fn pose(x: f64, y: f64, z: f64) -> Pose {
        Pose::new(Vec3::new(x, y, z).expect("tip"), Vec3::new(0.0, 0.0, 1.0).expect("axis")).expect("pose")
    }
    fn rapid(x: f64, y: f64, z: f64) -> ClBlock {
        ClBlock::Motion(ClMotion::Rapid { to: pose(x, y, z), feed: Some(6000.0) })
    }
    fn print(x: f64, y: f64, z: f64, e: f64) -> ClBlock {
        ClBlock::Motion(ClMotion::Linear { to: pose(x, y, z), feed: 1200.0, role: MoveRole::Cut, power: None, extrude_mm: Some(e) })
    }
    fn filament(x: f64, y: f64, z: f64, e: f64) -> ClBlock {
        let role = if e < 0.0 { MoveRole::Retract } else { MoveRole::Plunge };
        ClBlock::Motion(ClMotion::Linear { to: pose(x, y, z), feed: 1800.0, role, power: None, extrude_mm: Some(e) })
    }
    fn ev(event: Event) -> ClBlock {
        ClBlock::Event(event)
    }
    fn options() -> FffVerifyOptions {
        let flows: BTreeMap<PrintFeature, f64> = PrintFeature::ALL.iter().map(|f| (*f, FLOW)).collect();
        FffVerifyOptions {
            bed: [0.0, 100.0, 0.0, 100.0],
            z_max: 50.0,
            retract_min_travel: 2.0,
            flow_first_layer: flows.clone(),
            flow: flows,
            filament_area: 2.0,
            max_volumetric: None,
            relative_tolerance: 1e-6,
            approach_height: APPROACH,
            wipe_max: None,
            flow_range: BTreeMap::new(),
            wave: None,
        }
    }
    fn program(blocks: Vec<ClBlock>) -> Program {
        let path = ClPath::try_new(
            None,
            None,
            CompensationMode::Computed,
            Feeds::try_new(1200.0, None, None, None, None).expect("feeds"),
            None,
            Vec::new(),
            blocks,
        )
        .expect("path");
        Program::try_new(None, Vec::new(), None, vec![path], Vec::new(), Vec::new(), None).expect("program")
    }
    fn heat() -> Vec<ClBlock> {
        vec![
            ev(Event::Heater { heater: Heater::Nozzle, celsius: 200.0, wait: true, reach: false }),
            ev(Event::Layer { index: 0, z: 0.2 }),
            ev(Event::Feature { feature: PrintFeature::Perimeter }),
        ]
    }

    #[test]
    fn a_clean_square_passes_with_totals() {
        let mut blocks = heat();
        blocks.extend(first_approach(10.0, 10.0, 0.2));
        blocks.extend([
            print(20.0, 10.0, 0.2, 10.0 * FLOW),
            print(20.0, 20.0, 0.2, 10.0 * FLOW),
            print(10.0, 20.0, 0.2, 10.0 * FLOW),
            print(10.0, 10.0, 0.2, 10.0 * FLOW),
            filament(10.0, 10.0, 0.2, -0.8),
            rapid(50.0, 50.0, APPROACH),
            rapid(50.0, 50.0, 0.2),
            filament(50.0, 50.0, 0.2, 0.8),
            print(51.0, 50.0, 0.2, FLOW),
            rapid(52.0, 50.0, 0.2),
            print(53.0, 50.0, 0.2, FLOW),
            end_lift(53.0, 50.0),
        ]);
        let report = verify_fff(&program(blocks), &options());
        assert!(report.is_clean(), "{:?}", report.issues);
        assert!((report.filament_mm - 42.0 * FLOW).abs() < 1e-9);
        assert_eq!(report.extrude_moves, 6);
        assert_eq!(report.retractions, 1);
        assert_eq!(report.layers, 1);
        assert!((report.path_mm[&PrintFeature::Perimeter] - 42.0).abs() < 1e-9);
        assert!(report.feed_time_s > 0.0);
    }

    #[test]
    fn long_travel_must_retract_and_short_travel_must_not() {
        let mut long = heat();
        long.extend(first_approach(10.0, 10.0, 0.2));
        long.extend([
            print(11.0, 10.0, 0.2, FLOW),
            rapid(30.0, 10.0, 0.2),
            print(31.0, 10.0, 0.2, FLOW),
            filament(31.0, 10.0, 0.2, -0.8),
            end_lift(31.0, 10.0),
        ]);
        let report = verify_fff(&program(long), &options());
        assert!(matches!(report.issues.as_slice(), [FffIssue::UnretractedTravel { length, .. }] if (*length - 19.0).abs() < 1e-9));

        // Exactly at the threshold counts as short.
        let mut short = heat();
        short.extend(first_approach(10.0, 10.0, 0.2));
        short.extend([
            print(11.0, 10.0, 0.2, FLOW),
            filament(11.0, 10.0, 0.2, -0.5),
            rapid(13.0, 10.0, 0.2),
            filament(13.0, 10.0, 0.2, 0.5),
            print(14.0, 10.0, 0.2, FLOW),
            filament(14.0, 10.0, 0.2, -0.5),
            end_lift(14.0, 10.0),
        ]);
        let report = verify_fff(&program(short), &options());
        assert!(matches!(report.issues.as_slice(), [FffIssue::NeedlessRetraction { .. }]), "{:?}", report.issues);
    }

    #[test]
    fn a_short_travel_after_a_parked_reach_wait_is_not_needless() {
        let mut blocks = heat();
        blocks.extend(first_approach(10.0, 10.0, 0.2));
        blocks.extend([
            ev(Event::Feature { feature: PrintFeature::ExternalPerimeter }),
            print(11.0, 10.0, 0.2, FLOW),
            filament(11.0, 10.0, 0.2, -1.0),
            rapid(11.0, 10.0, 0.8),
            ev(Event::Heater { heater: Heater::Nozzle, celsius: 205.0, wait: true, reach: true }),
            rapid(11.5, 10.0, 0.8),
            rapid(11.5, 10.0, 0.2),
            filament(11.5, 10.0, 0.2, 1.0),
            print(12.5, 10.0, 0.2, FLOW),
            filament(12.5, 10.0, 0.2, -0.8),
            end_lift(12.5, 10.0),
        ]);
        let report = verify_fff(&program(blocks), &options());
        assert!(!report.issues.iter().any(|i| matches!(i, FffIssue::NeedlessRetraction { .. })), "{:?}", report.issues);
        assert!(report.is_clean(), "{:?}", report.issues);
    }

    #[test]
    fn extrusion_must_match_flow_and_have_a_feature() {
        let mut blocks = heat();
        blocks.extend(first_approach(10.0, 10.0, 0.2));
        blocks.extend([print(20.0, 10.0, 0.2, 10.0 * FLOW * 1.01), filament(20.0, 10.0, 0.2, -0.8), end_lift(20.0, 10.0)]);
        let report = verify_fff(&program(blocks), &options());
        assert!(matches!(report.issues.as_slice(), [FffIssue::ExtrusionMismatch { .. }]));

        let mut blocks = vec![ev(Event::Heater { heater: Heater::Nozzle, celsius: 200.0, wait: true, reach: false })];
        blocks.extend(first_approach(1.0, 1.0, 0.2));
        blocks.extend([print(2.0, 1.0, 0.2, FLOW), filament(2.0, 1.0, 0.2, -0.8), end_lift(2.0, 1.0)]);
        let report = verify_fff(&program(blocks), &options());
        assert!(matches!(report.issues.as_slice(), [FffIssue::UndeclaredFlow { feature: None, .. }]));
    }

    #[test]
    fn retraction_state_is_tracked() {
        let mut blocks = heat();
        blocks.extend(first_approach(10.0, 10.0, 0.2));
        blocks.extend([
            filament(10.0, 10.0, 0.2, -0.5),
            filament(10.0, 10.0, 0.2, -0.5),
            print(11.0, 10.0, 0.2, FLOW),
            filament(11.0, 10.0, 0.2, 0.3),
            filament(11.0, 10.0, 0.2, 0.3),
            end_lift(11.0, 10.0),
        ]);
        let report = verify_fff(&program(blocks), &options());
        let kinds: Vec<&str> = report
            .issues
            .iter()
            .map(|issue| match issue {
                FffIssue::DoubleRetraction { .. } => "double",
                FffIssue::ExtrudeWhileRetracted { .. } => "while",
                FffIssue::BadRecovery { .. } => "recovery",
                _ => "other",
            })
            .collect();
        assert_eq!(kinds, ["double", "while", "recovery", "recovery"]);
    }

    #[test]
    fn cold_extrusion_bounds_layers_and_volume_are_checked() {
        let mut blocks = vec![ev(Event::Layer { index: 0, z: 0.2 }), ev(Event::Feature { feature: PrintFeature::Skirt })];
        blocks.extend(first_approach(1.0, 1.0, 0.2));
        blocks.extend([print(2.0, 1.0, 0.2, FLOW), filament(2.0, 1.0, 0.2, -0.8), end_lift(2.0, 1.0)]);
        let report = verify_fff(&program(blocks), &options());
        assert!(matches!(report.issues.as_slice(), [FffIssue::ColdExtrusion { .. }]), "{:?}", report.issues);

        let mut blocks = heat();
        blocks.extend([rapid(-1.0, 10.0, 0.2), rapid(10.0, 10.0, 60.0), ev(Event::Layer { index: 2, z: 0.1 })]);
        let report = verify_fff(&program(blocks), &options());
        assert_eq!(report.issues.iter().filter(|i| matches!(i, FffIssue::OutOfBounds { .. })).count(), 2);
        assert_eq!(report.issues.iter().filter(|i| matches!(i, FffIssue::LayerOrder { .. })).count(), 1);

        let mut options = options();
        // 1200 mm/min = 20 mm/s; 0.05 mm filament per mm on a 2 mm² filament is 2 mm³/s.
        options.max_volumetric = Some(1.9);
        let mut blocks = heat();
        blocks.extend(first_approach(1.0, 1.0, 0.2));
        blocks.extend([print(2.0, 1.0, 0.2, FLOW), filament(2.0, 1.0, 0.2, -0.8), end_lift(2.0, 1.0)]);
        let report = verify_fff(&program(blocks.clone()), &options);
        assert!(matches!(report.issues.as_slice(), [FffIssue::VolumetricTooHigh { rate, .. }] if (*rate - 2.0).abs() < 1e-9), "{:?}", report.issues);
        options.max_volumetric = Some(2.0);
        assert!(verify_fff(&program(blocks), &options).is_clean());
    }

    #[test]
    fn bad_options_are_reported_without_walking() {
        let mut options = options();
        options.bed = [10.0, 0.0, 0.0, 10.0];
        options.z_max = f64::NAN;
        let report = verify_fff(&program(heat()), &options);
        assert_eq!(report.issues.len(), 2);
    }

    fn first_approach(x: f64, y: f64, layer_z: f64) -> [ClBlock; 3] {
        [rapid(x, y, APPROACH), rapid(x, y, APPROACH), rapid(x, y, layer_z)]
    }

    fn end_lift(x: f64, y: f64) -> ClBlock {
        rapid(x, y, APPROACH)
    }

    #[test]
    fn a_combined_xyz_first_approach_is_refused() {
        // One rapid that would post as G0 X Y Z from an unknown start.
        let mut blocks = heat();
        blocks.extend([
            rapid(10.0, 10.0, 0.4),
            rapid(10.0, 10.0, 0.2),
            print(20.0, 10.0, 0.2, 10.0 * FLOW),
            filament(20.0, 10.0, 0.2, -0.8),
            end_lift(20.0, 10.0),
        ]);
        let report = verify_fff(&program(blocks), &options());
        assert!(
            report.issues.iter().any(|i| matches!(i, FffIssue::CombinedFirstApproach { .. })),
            "expected CombinedFirstApproach, got {:?}",
            report.issues
        );
    }

    #[test]
    fn a_split_first_approach_at_the_user_height_and_an_end_lift_pass() {
        let mut blocks = heat();
        blocks.extend(first_approach(10.0, 10.0, 0.2));
        blocks.extend([print(20.0, 10.0, 0.2, 10.0 * FLOW), filament(20.0, 10.0, 0.2, -0.8), end_lift(20.0, 10.0)]);
        let report = verify_fff(&program(blocks), &options());
        assert!(report.is_clean(), "{:?}", report.issues);
    }

    #[test]
    fn a_first_xy_travel_below_the_approach_height_is_refused() {
        let mut blocks = heat();
        // Raise only to 0.4, then XY at 0.4, then down — below the user's 5 mm approach height.
        blocks.extend([
            rapid(10.0, 10.0, 0.4),
            rapid(10.0, 10.0, 0.4),
            rapid(10.0, 10.0, 0.2),
            print(20.0, 10.0, 0.2, 10.0 * FLOW),
            filament(20.0, 10.0, 0.2, -0.8),
            end_lift(20.0, 10.0),
        ]);
        let report = verify_fff(&program(blocks), &options());
        assert!(
            report.issues.iter().any(|i| matches!(i, FffIssue::FirstApproachTooLow { z, .. } if (*z - 0.4).abs() < 1e-9)),
            "expected FirstApproachTooLow at 0.4, got {:?}",
            report.issues
        );
    }

    #[test]
    fn a_print_with_no_end_lift_is_refused() {
        let mut blocks = heat();
        blocks.extend(first_approach(10.0, 10.0, 0.2));
        blocks.extend([print(20.0, 10.0, 0.2, 10.0 * FLOW), filament(20.0, 10.0, 0.2, -0.8)]);
        let report = verify_fff(&program(blocks), &options());
        assert!(report.issues.iter().any(|i| matches!(i, FffIssue::MissingEndLift)), "expected MissingEndLift, got {:?}", report.issues);
    }
}
