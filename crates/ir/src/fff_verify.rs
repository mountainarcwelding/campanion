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
}

impl Travel {
    fn new() -> Self {
        Self { length: 0.0, all_retracted: true, any_retracted: false }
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
    if !report.issues.is_empty() {
        return report;
    }
    let push = |report: &mut FffReport, issue: FffIssue| {
        if report.issues.len() < MAX_ISSUES {
            report.issues.push(issue);
        }
    };
    let mut pos: Option<[f64; 3]> = None;
    let mut layer: Option<(u32, f64)> = None;
    let mut feature: Option<PrintFeature> = None;
    let mut heated = false;
    let mut cold_reported = false;
    let mut retracted = 0.0_f64;
    let mut travel = Travel::new();
    for (toolpath, path) in program.toolpaths().iter().enumerate() {
        for (block, item) in path.blocks().iter().enumerate() {
            match item {
                ClBlock::Event(event) => match event {
                    Event::Heater { heater: Heater::Nozzle, celsius, wait } => {
                        if *celsius <= 0.0 {
                            heated = false;
                        } else if *wait {
                            heated = true;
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
                    let inside = end[0] >= x_min && end[0] <= x_max && end[1] >= y_min && end[1] <= y_max && end[2] >= 0.0 && end[2] <= options.z_max;
                    if !inside {
                        push(&mut report, FffIssue::OutOfBounds { toolpath, block, x: end[0], y: end[1], z: end[2] });
                    }
                    let (dxy, d3) = match pos {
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
                    pos = Some(end);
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
                                push(&mut report, FffIssue::RetractWhileMoving { toolpath, block });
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
                                } else if travel.length <= options.retract_min_travel && travel.any_retracted {
                                    push(&mut report, FffIssue::NeedlessRetraction { toolpath, block, length: travel.length });
                                }
                            }
                            travel = Travel::new();
                            report.filament_mm += length;
                            report.extrude_moves += 1;
                            if let Some(f) = feature {
                                *report.path_mm.entry(f).or_insert(0.0) += d3;
                            }
                        }
                    }
                }
            }
        }
    }
    report
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{ClPath, CompensationMode, Feeds, MoveRole, Pose, Vec3};

    // Example values for tests only. They describe no printer or filament.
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
            ev(Event::Heater { heater: Heater::Nozzle, celsius: 200.0, wait: true }),
            ev(Event::Layer { index: 0, z: 0.2 }),
            ev(Event::Feature { feature: PrintFeature::Perimeter }),
        ]
    }

    #[test]
    fn a_clean_square_passes_with_totals() {
        let mut blocks = heat();
        blocks.extend([
            rapid(10.0, 10.0, 0.2),
            print(20.0, 10.0, 0.2, 10.0 * FLOW),
            print(20.0, 20.0, 0.2, 10.0 * FLOW),
            print(10.0, 20.0, 0.2, 10.0 * FLOW),
            print(10.0, 10.0, 0.2, 10.0 * FLOW),
            filament(10.0, 10.0, 0.2, -0.8),
            rapid(50.0, 50.0, 0.2),
            filament(50.0, 50.0, 0.2, 0.8),
            print(51.0, 50.0, 0.2, FLOW),
            rapid(52.0, 50.0, 0.2),
            print(53.0, 50.0, 0.2, FLOW),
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
        long.extend([rapid(10.0, 10.0, 0.2), print(11.0, 10.0, 0.2, FLOW), rapid(30.0, 10.0, 0.2), print(31.0, 10.0, 0.2, FLOW)]);
        let report = verify_fff(&program(long), &options());
        assert!(matches!(report.issues.as_slice(), [FffIssue::UnretractedTravel { length, .. }] if (*length - 19.0).abs() < 1e-9));

        // Exactly at the threshold counts as short.
        let mut short = heat();
        short.extend([
            rapid(10.0, 10.0, 0.2),
            print(11.0, 10.0, 0.2, FLOW),
            filament(11.0, 10.0, 0.2, -0.5),
            rapid(13.0, 10.0, 0.2),
            filament(13.0, 10.0, 0.2, 0.5),
            print(14.0, 10.0, 0.2, FLOW),
        ]);
        let report = verify_fff(&program(short), &options());
        assert!(matches!(report.issues.as_slice(), [FffIssue::NeedlessRetraction { .. }]), "{:?}", report.issues);
    }

    #[test]
    fn extrusion_must_match_flow_and_have_a_feature() {
        let mut blocks = heat();
        blocks.extend([rapid(10.0, 10.0, 0.2), print(20.0, 10.0, 0.2, 10.0 * FLOW * 1.01)]);
        let report = verify_fff(&program(blocks), &options());
        assert!(matches!(report.issues.as_slice(), [FffIssue::ExtrusionMismatch { .. }]));

        let blocks = vec![ev(Event::Heater { heater: Heater::Nozzle, celsius: 200.0, wait: true }), rapid(1.0, 1.0, 0.2), print(2.0, 1.0, 0.2, FLOW)];
        let report = verify_fff(&program(blocks), &options());
        assert!(matches!(report.issues.as_slice(), [FffIssue::UndeclaredFlow { feature: None, .. }]));
    }

    #[test]
    fn retraction_state_is_tracked() {
        let mut blocks = heat();
        blocks.extend([
            rapid(10.0, 10.0, 0.2),
            filament(10.0, 10.0, 0.2, -0.5),
            filament(10.0, 10.0, 0.2, -0.5),
            print(11.0, 10.0, 0.2, FLOW),
            filament(11.0, 10.0, 0.2, 0.3),
            filament(11.0, 10.0, 0.2, 0.3),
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
        let blocks = vec![
            ev(Event::Layer { index: 0, z: 0.2 }),
            ev(Event::Feature { feature: PrintFeature::Skirt }),
            rapid(1.0, 1.0, 0.2),
            print(2.0, 1.0, 0.2, FLOW),
        ];
        let report = verify_fff(&program(blocks), &options());
        assert!(matches!(report.issues.as_slice(), [FffIssue::ColdExtrusion { .. }]));

        let mut blocks = heat();
        blocks.extend([rapid(-1.0, 10.0, 0.2), rapid(10.0, 10.0, 60.0), ev(Event::Layer { index: 2, z: 0.1 })]);
        let report = verify_fff(&program(blocks), &options());
        assert_eq!(report.issues.iter().filter(|i| matches!(i, FffIssue::OutOfBounds { .. })).count(), 2);
        assert_eq!(report.issues.iter().filter(|i| matches!(i, FffIssue::LayerOrder { .. })).count(), 1);

        let mut options = options();
        // 1200 mm/min = 20 mm/s; 0.05 mm filament per mm on a 2 mm² filament is 2 mm³/s.
        options.max_volumetric = Some(1.9);
        let mut blocks = heat();
        blocks.extend([rapid(1.0, 1.0, 0.2), print(2.0, 1.0, 0.2, FLOW)]);
        let report = verify_fff(&program(blocks.clone()), &options);
        assert!(matches!(report.issues.as_slice(), [FffIssue::VolumetricTooHigh { rate, .. }] if (*rate - 2.0).abs() < 1e-9));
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
}
