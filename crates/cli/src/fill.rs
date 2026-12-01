//! Laser vector fill. Each burn is bracketed by process on and process off, the same way a
//! profile is, so a rapid is never posted while the beam is on. A post that still emits a
//! rapid with the beam on is refused before anything is written. That check runs in the shared
//! poster, so `run`, `post`, and a GUI export all see it. Fill also needs a post with
//! `power_scale`: otherwise the required power is dropped and the beam stays at the last `S`.

use campanion_geom::Contour;
use campanion_ir::{ClBlock, ClMotion, ClPath, CompensationMode, Event, MoveRole, Pose, ProcessKind, Program, Vec3};
use campanion_path::{FillSpec, FillStyle, Tool as PathTool, plan_vector_fill};
use campanion_post::PostDef;

use crate::error::CliError;
use crate::jobfile::{FillStyle as JobFill, JobFile, JobTool, Operation};

/// Plan a fill and emit one toolpath.
///
/// Approach rapids happen with the process off. Each hatch line or ring turns the process on,
/// plunges, burns, turns the process off, then rapids at the retract height. `power` is required
/// on the operation; this function does not invent one.
pub(crate) fn cut(job: &JobFile, op: &Operation, tool: &JobTool, contours: &[Contour]) -> Result<ClPath, CliError> {
    let Some(geom) = op.fill() else {
        return Err(op_err(op, "laser fill is missing fill data"));
    };
    if op.params().power_value().is_none() {
        return Err(op_err(op, "laser fill needs power"));
    }
    let inset = match tool.path_tool() {
        PathTool::Kerf { width } => PathTool::kerf(width).compensation_distance().map_err(|err| op_err(op, err))?,
        PathTool::Diameter { .. } => return Err(op_err(op, "laser fill needs a kerf tool")),
    };
    let kerf = inset * 2.0;
    if geom.step() > kerf + 1.0e-9 {
        crate::run::warn(&format!(
            "operation {}: fill step {:.4} mm is wider than the kerf {:.4} mm; uncut stripes will be left between passes",
            op.name(),
            geom.step(),
            kerf
        ))?;
    }
    let spec = FillSpec { style: style_of(geom.style()), step: geom.step(), angle: geom.angle(), inset };
    let paths = plan_vector_fill(contours, &spec, &job.tolerance()).map_err(|err| op_err(op, err))?;
    let z = op.params().cut_height_z().unwrap_or(0.0);
    let retract = job.retract();
    let clearance = job.clearance();
    let feed = op.feeds().cut();
    let mut blocks = Vec::new();
    let Some(first) = paths.iter().find(|path| path.points.len() >= 2).and_then(|path| path.points.first()) else {
        return Err(op_err(op, "laser fill produced no cuts"));
    };
    let (x0, y0) = (first.x(), first.y());
    blocks.push(rapid(x0, y0, clearance)?);
    blocks.push(rapid(x0, y0, retract)?);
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
        blocks.push(ClBlock::Event(Event::ProcessOn { process: ProcessKind::Laser, params: op.params().clone() }));
        if (retract - z).abs() > 1.0e-6 {
            blocks.push(linear(start.x(), start.y(), z, feed)?);
        }
        begun = true;
        let mut previous = *start;
        for point in path.points.iter().skip(1) {
            if previous.distance(*point) <= 1.0e-6 {
                continue;
            }
            blocks.push(linear(point.x(), point.y(), z, feed)?);
            previous = *point;
        }
        if path.closed && previous.distance(*start) > 1.0e-6 {
            blocks.push(linear(start.x(), start.y(), z, feed)?);
            previous = *start;
        }
        blocks.push(ClBlock::Event(Event::ProcessOff { process: ProcessKind::Laser }));
        if (z - retract).abs() > 1.0e-6 {
            blocks.push(rapid(previous.x(), previous.y(), retract)?);
        }
    }
    let end = match blocks.iter().rev().find_map(end_xy) {
        Some(end) => end,
        None => (x0, y0),
    };
    blocks.push(rapid(end.0, end.1, clearance)?);
    ClPath::try_new(Some(op.name().to_string()), Some(op.tool_id()), CompensationMode::Off, op.feeds(), None, Vec::new(), blocks)
        .map(|path| path.with_laser_fill(true))
        .map_err(|err| op_err(op, err))
}

/// Refuse a fill when the post cannot write the required power.
///
/// `None` is the default output. A post without `power_scale` drops the IR power, and the
/// controller keeps whatever `S` it last had. This does not invent an `S` word.
pub(crate) fn require_fill_power_post(post: Option<&PostDef>) -> Result<(), CliError> {
    let scale = post.and_then(|item| item.power_scale());
    if scale.is_some_and(|value| value.is_finite() && value > 0.0) {
        return Ok(());
    }
    let name = post.map(|item| item.id()).unwrap_or("default");
    Err(CliError::run(format!(
        "laser fill needs a post with power_scale so the required power is written as an S word; `{name}` has none, and the beam would stay at the controller's last S. Nothing is written"
    )))
}

/// True for a laser vector program (fill, profile, engrave). Raster sets power on each feed,
/// and that path is left to the post's own per-move `S` words.
pub(crate) fn guards_laser_rapids(program: &Program) -> bool {
    let mut laser = false;
    let mut per_move = false;
    for path in program.toolpaths() {
        for block in path.blocks() {
            match block {
                ClBlock::Event(Event::ProcessOn { process: ProcessKind::Laser, .. }) => laser = true,
                ClBlock::Motion(motion) if motion.power().is_some() => per_move = true,
                _ => {}
            }
        }
    }
    laser && !per_move
}

/// `Err` when a rapid is posted while the laser process is on.
///
/// Motion mode is modal: a line with axis words and no G word keeps the previous `G0` or `G1`.
/// `M5` clears the beam before a rapid on the same line. `M3` or `M4` with no `S`, or with `S`
/// above 0, arms it. `S0` on those words is off.
pub(crate) fn rapids_are_dark(text: &str) -> Result<(), String> {
    let mut beam = false;
    let mut rapid_mode = false;
    for line in text.lines() {
        let body = line.split('(').next().unwrap_or(line);
        let tokens: Vec<&str> = body.split_whitespace().collect();
        if tokens.is_empty() {
            continue;
        }
        if tokens.iter().any(|word| is_m(word, "5")) {
            beam = false;
        }
        if tokens.iter().any(|word| is_m(word, "3") || is_m(word, "4")) {
            beam = match s_value(&tokens) {
                Some(value) => value > 0.0,
                None => true,
            };
        }
        if let Some(mode) = tokens.iter().find_map(|word| motion_mode(word)) {
            rapid_mode = mode;
        }
        let moves = tokens.iter().any(|word| axis_word(word));
        if moves && rapid_mode && beam {
            return Err(format!("laser fill rapid with the beam on: {line}"));
        }
    }
    Ok(())
}

fn is_m(token: &str, number: &str) -> bool {
    let Some(rest) = token.strip_prefix('M') else {
        return false;
    };
    g_or_m_number(rest) == number
}

fn motion_mode(token: &str) -> Option<bool> {
    let rest = token.strip_prefix('G')?;
    match g_or_m_number(rest) {
        "0" => Some(true),
        "1" | "2" | "3" => Some(false),
        _ => None,
    }
}

fn g_or_m_number(rest: &str) -> &str {
    let trimmed = rest.trim_start_matches('0');
    if trimmed.is_empty() { "0" } else { trimmed }
}

fn axis_word(token: &str) -> bool {
    matches!(token.chars().next(), Some('X' | 'Y' | 'Z' | 'I' | 'J' | 'K' | 'A' | 'B' | 'C'))
}

fn s_value(tokens: &[&str]) -> Option<f64> {
    for token in tokens {
        let Some(rest) = token.strip_prefix('S') else {
            continue;
        };
        if rest.is_empty() {
            continue;
        }
        if let Ok(value) = rest.parse::<f64>() {
            return Some(value);
        }
    }
    None
}

fn linear(x: f64, y: f64, z: f64, feed: f64) -> Result<ClBlock, CliError> {
    Ok(ClBlock::Motion(ClMotion::Linear { to: pose(x, y, z)?, feed, role: MoveRole::Cut, power: None, extrude_mm: None }))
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
fn end_xy(block: &ClBlock) -> Option<(f64, f64)> {
    match block {
        ClBlock::Motion(ClMotion::Rapid { to, .. } | ClMotion::Linear { to, .. }) => Some((to.tip().x(), to.tip().y())),
        _ => None,
    }
}

fn rapid(x: f64, y: f64, z: f64) -> Result<ClBlock, CliError> {
    Ok(ClBlock::Motion(ClMotion::Rapid { to: pose(x, y, z)?, feed: None }))
}

fn op_err(op: &Operation, err: impl std::fmt::Display) -> CliError {
    CliError::run(format!("operation {}: {err}", op.name()))
}

fn pose(x: f64, y: f64, z: f64) -> Result<Pose, CliError> {
    let tip = Vec3::new(x, y, z).map_err(|err| CliError::run(err.to_string()))?;
    Pose::new(tip, Vec3::Z).map_err(|err| CliError::run(err.to_string()))
}
