//! Laser vector fill: hatch and offset toolpaths posted like a raster travel, with process power.

use campanion_geom::Contour;
use campanion_ir::{ClBlock, ClMotion, ClPath, CompensationMode, Event, MoveRole, Pose, ProcessKind, Vec3};
use campanion_path::{FillSpec, FillStyle, Tool as PathTool, plan_vector_fill};

use crate::error::CliError;
use crate::jobfile::{FillStyle as JobFill, JobFile, JobTool, Operation};

/// Plan a fill and emit one toolpath. Rapids stay at the retract height. Cuts carry the
/// operation power when it is set, and the plunge and lift carry power 0 so a per-move post
/// does not burn while the head is only changing Z. An omitted power is left unset, and the
/// post writes S0.
pub(crate) fn cut(job: &JobFile, op: &Operation, tool: &JobTool, contours: &[Contour]) -> Result<ClPath, CliError> {
    let Some(geom) = op.fill() else {
        return Err(op_err(op, "laser fill is missing fill data"));
    };
    let inset = match tool.path_tool() {
        PathTool::Kerf { width } => PathTool::kerf(width).compensation_distance().map_err(|err| op_err(op, err))?,
        PathTool::Diameter { .. } => return Err(op_err(op, "laser fill needs a kerf tool")),
    };
    let spec = FillSpec { style: style_of(geom.style()), step: geom.step(), angle: geom.angle(), inset };
    let paths = plan_vector_fill(contours, &spec, &job.tolerance()).map_err(|err| op_err(op, err))?;
    let z = op.params().cut_height_z().unwrap_or(0.0);
    let retract = job.retract();
    let clearance = job.clearance();
    let feed = op.feeds().cut();
    let power = op.params().power_value();
    let mut blocks = Vec::new();
    let Some(first) = paths.first().and_then(|path| path.points.first()) else {
        return Err(op_err(op, "laser fill produced no cuts"));
    };
    let (x0, y0) = (first.x(), first.y());
    blocks.push(rapid(x0, y0, clearance)?);
    blocks.push(rapid(x0, y0, retract)?);
    blocks.push(ClBlock::Event(Event::ProcessOn { process: ProcessKind::Laser, params: op.params().clone() }));
    let mut begun = false;
    for path in &paths {
        let Some(start) = path.points.first() else {
            continue;
        };
        if path.points.len() < 2 {
            continue;
        }
        if begun {
            blocks.push(rapid(start.x(), start.y(), retract)?);
        }
        blocks.push(linear(start.x(), start.y(), z, feed, link_power(power))?);
        begun = true;
        let mut previous = *start;
        for point in path.points.iter().skip(1) {
            if previous.distance(*point) <= 1.0e-6 {
                continue;
            }
            blocks.push(linear(point.x(), point.y(), z, feed, power)?);
            previous = *point;
        }
        if path.closed && previous.distance(*start) > 1.0e-6 {
            blocks.push(linear(start.x(), start.y(), z, feed, power)?);
            previous = *start;
        }
        blocks.push(linear(previous.x(), previous.y(), retract, feed, link_power(power))?);
    }
    blocks.push(ClBlock::Event(Event::ProcessOff { process: ProcessKind::Laser }));
    let end = match blocks.iter().rev().find_map(end_xy) {
        Some(end) => end,
        None => (x0, y0),
    };
    blocks.push(rapid(end.0, end.1, clearance)?);
    ClPath::try_new(Some(op.name().to_string()), Some(op.tool_id()), CompensationMode::Off, op.feeds(), None, Vec::new(), blocks)
        .map_err(|err| op_err(op, err))
}

fn style_of(style: JobFill) -> FillStyle {
    match style {
        JobFill::Hatch => FillStyle::Hatch,
        JobFill::Offset => FillStyle::Offset,
        JobFill::Both => FillStyle::Both,
    }
}

/// Power on a plunge or lift. `None` when the operation omitted power, so the program stays a
/// vector program and the post does not require an S word on every feed.
fn link_power(cut_power: Option<f64>) -> Option<f64> {
    cut_power.map(|_| 0.0)
}

fn end_xy(block: &ClBlock) -> Option<(f64, f64)> {
    match block {
        ClBlock::Motion(ClMotion::Rapid { to, .. } | ClMotion::Linear { to, .. }) => Some((to.tip().x(), to.tip().y())),
        _ => None,
    }
}

fn rapid(x: f64, y: f64, z: f64) -> Result<ClBlock, CliError> {
    Ok(ClBlock::Motion(ClMotion::Rapid { to: pose(x, y, z)?, feed: None }))
}

fn linear(x: f64, y: f64, z: f64, feed: f64, power: Option<f64>) -> Result<ClBlock, CliError> {
    Ok(ClBlock::Motion(ClMotion::Linear { to: pose(x, y, z)?, feed, role: MoveRole::Cut, power, extrude_mm: None }))
}

fn op_err(op: &Operation, err: impl std::fmt::Display) -> CliError {
    CliError::run(format!("operation {}: {err}", op.name()))
}

fn pose(x: f64, y: f64, z: f64) -> Result<Pose, CliError> {
    let tip = Vec3::new(x, y, z).map_err(|err| CliError::run(err.to_string()))?;
    Pose::new(tip, Vec3::Z).map_err(|err| CliError::run(err.to_string()))
}
