//! Wave overhang checks for an extruder program (see `campanion-fff`'s `wave` module).
//!
//! Wave fronts are the moves under the `wave_overhang` feature. Before each front piece the
//! program carries a `WAVE_FRONT region=R index=K` comment. Rules, per layer:
//!
//! - **Inside the overhang**: every point of a front is at least `supported_width − tolerance`
//!   from every extrusion centre line of the layer below (fronts do not print over supported
//!   material).
//! - **Spacing**: every point of front `K ≥ 1` is at least `spacing − tolerance` from front
//!   `K − 1` of the same region; points at least `end_margin` along the piece from both of its
//!   ends are at most `spacing + tolerance` from it.
//! - **Start next to earlier material**: front 0 starts within `seed_reach` of the layer below's
//!   extrusions; front `K ≥ 1` starts within `line_width + tolerance` of front `K − 1`.
//! - **Order**: within a layer, a region's front indices never go down, and front `K ≥ 1`
//!   only prints after front `K − 1` of its region; every wave extrusion follows a front comment.
//! - **Temperature wait**: when the wave nozzle temperature differs from the normal one, each
//!   run of fronts must park (retract by `park_retract`, then lift by the user's `park_lift`,
//!   or z-hop, or to the user's approach height when that is above the layer and neither lift
//!   is set) and wait until the wave temperature is reached (`wait` and `reach`, posted as
//!   `M109 R`) before the first front, and park and wait the same way to restore the normal
//!   temperature after the last front. The filament stays retracted through the wait. The R form is used because
//!   Marlin's `M109 S` waits only when heating
//!   (<https://marlinfw.org/docs/gcode/M109.html>); Prusa-Firmware treats S and R the same and
//!   always waits for both cool-down and heat-up
//!   (<https://prusa3d.github.io/Prusa-Firmware-Doc/Prusa-Firmware/group__GCodes.html>).
//!
//! Points are taken at the move ends and every `spacing / 2` along each move.

use std::collections::{BTreeMap, HashMap};

use crate::{ClBlock, ClMotion, Event, Heater, PrintFeature, Program};

/// Comment before each run of wave fronts.
pub const WAVE_START_COMMENT: &str = "WAVE_OVERHANG_START";
/// Comment after each run of wave fronts.
pub const WAVE_END_COMMENT: &str = "WAVE_OVERHANG_END";
/// Start of the comment naming a front piece: `WAVE_FRONT region=R index=K`.
pub const WAVE_FRONT_COMMENT: &str = "WAVE_FRONT";

/// Wave checks. Lengths in millimetres; all from the user's wave settings except `tolerance`,
/// a geometry tolerance (offset arc chords and loop simplification), not machine data.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FffWaveCheck {
    /// The supported width: fronts stay at least this far from the layer below's centre lines.
    pub supported_width: f64,
    /// Front spacing.
    pub spacing: f64,
    /// Wave bead width.
    pub line_width: f64,
    /// Farthest front 0 may start from the layer below's centre lines.
    pub seed_reach: f64,
    /// Points this far along a piece from its ends are exempt from the upper spacing bound.
    pub end_margin: f64,
    /// Geometry tolerance.
    pub tolerance: f64,
    /// When set, and the two temperatures differ, each wave run must park and wait until the
    /// wave temperature is reached before the first front, and park and wait to restore the
    /// normal temperature after the last front. `None` skips this check.
    pub temp: Option<FffWaveTemp>,
}

/// Wave and restore nozzle temperatures, and the user heights used to park while waiting.
/// Degrees Celsius and millimetres; all from the user's machine and process data.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FffWaveTemp {
    /// Wave nozzle temperature, degrees Celsius.
    pub wave: f64,
    /// Normal nozzle temperature to restore, degrees Celsius.
    pub restore: f64,
    /// User z-hop, millimetres, when set. Used to park when `park_lift` is unset.
    pub zhop: Option<f64>,
    /// User approach height, millimetres. Used to park only when `park_lift` and `zhop` are
    /// unset and this height is above the layer.
    pub approach_height: f64,
    /// Filament millimetres that must be retracted before the wait, and held until after
    /// lowering.
    pub park_retract: f64,
    /// Optional extra lift above the layer, millimetres. When set, this is used instead of z-hop.
    pub park_lift: Option<f64>,
}

/// Park Z while the nozzle waits for a wave temperature change: the layer plus the user's
/// `park_lift`, or z-hop when that is unset, or the user's approach height when neither lift
/// is set and that height is above the layer. `None` when nothing would raise the nozzle
/// (the job must be refused rather than invent a lift).
pub fn wave_park_z(layer_z: f64, park_lift: Option<f64>, zhop: Option<f64>, approach_height: f64) -> Option<f64> {
    let hop = match park_lift {
        Some(h) if h.is_finite() && h > 0.0 => Some(h),
        Some(_) => return None,
        None => zhop,
    };
    if let Some(h) = hop {
        if h.is_finite() && h > 0.0 {
            let z = layer_z + h;
            return z.is_finite().then_some(z);
        }
        return None;
    }
    if approach_height.is_finite() && approach_height > layer_z { Some(approach_height) } else { None }
}

impl FffWaveCheck {
    pub(crate) fn is_valid(&self) -> bool {
        let pos = |v: f64| v.is_finite() && v > 0.0;
        let nonneg = |v: f64| v.is_finite() && v >= 0.0;
        let temp_ok = match self.temp {
            None => true,
            Some(t) => {
                let temp = |v: f64| v.is_finite() && (0.0..=1000.0).contains(&v);
                temp(t.wave)
                    && temp(t.restore)
                    && t.approach_height.is_finite()
                    && t.zhop.is_none_or(|h| h.is_finite() && h > 0.0)
                    && t.park_retract.is_finite()
                    && t.park_retract > 0.0
                    && t.park_lift.is_none_or(|h| h.is_finite() && h > 0.0)
            }
        };
        nonneg(self.supported_width)
            && pos(self.spacing)
            && pos(self.line_width)
            && pos(self.seed_reach)
            && nonneg(self.end_margin)
            && nonneg(self.tolerance)
            && temp_ok
    }
}

/// A broken wave rule, found by [`crate::verify_fff`].
#[derive(Clone, Debug, PartialEq)]
pub enum WaveIssue {
    /// A front point is over the layer below's material.
    OverSupported { layer: u32, region: u32, front: u32, distance: f64 },
    /// A front point is closer to, or (away from its ends) farther from, the front before.
    Spacing { layer: u32, region: u32, front: u32, distance: f64 },
    /// A front piece does not start next to earlier material.
    Unanchored { layer: u32, region: u32, front: u32, distance: f64, max: f64 },
    /// A front printed after a later one, or without the front before it.
    Order { layer: u32, region: u32, front: u32 },
    /// A wave extrusion with no front comment before it, or a malformed comment.
    Unmarked { layer: u32 },
    /// A wave temperature change (or the restore after) did not wait until the target was
    /// reached, including cooling (`wait` and `reach`).
    TempNoWait { layer: u32, restore: bool },
    /// A wave temperature wait happened at a Z that was not parked above the layer.
    TempUnparked { layer: u32, z: f64, min_z: f64, restore: bool },
    /// A wave temperature wait happened without the filament retracted by `park_retract`.
    TempNotRetracted { layer: u32, retracted: f64, need: f64, restore: bool },
}

impl std::fmt::Display for WaveIssue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::OverSupported { layer, region, front, distance } => write!(
                f,
                "layer {layer}: wave front {front} of region {region} comes within {distance:.3} mm of the layer below (inside the supported width)"
            ),
            Self::Spacing { layer, region, front, distance } => {
                write!(
                    f,
                    "layer {layer}: wave front {front} of region {region} is {distance:.3} mm from the front before; it should keep the spacing"
                )
            }
            Self::Unanchored { layer, region, front, distance, max } => write!(
                f,
                "layer {layer}: wave front {front} of region {region} starts {distance:.3} mm from earlier material (at most {max:.3} mm allowed)"
            ),
            Self::Order { layer, region, front } => write!(f, "layer {layer}: wave front {front} of region {region} printed out of order"),
            Self::Unmarked { layer } => write!(f, "layer {layer}: wave extrusion without a front marker"),
            Self::TempNoWait { layer, restore: false } => {
                write!(f, "layer {layer}: wave fronts start before the nozzle has waited for the wave temperature (M109 R, after parking)")
            }
            Self::TempNoWait { layer, restore: true } => {
                write!(f, "layer {layer}: later moves start before the nozzle has waited for the restored temperature (M109 R, after parking)")
            }
            Self::TempUnparked { layer, z, min_z, restore } => {
                let which = if *restore { "restored" } else { "wave" };
                write!(
                    f,
                    "layer {layer}: the {which} temperature wait is at Z {z:.3} mm; the nozzle must first lift to at least {min_z:.3} mm (park_lift, z-hop or approach height)"
                )
            }
            Self::TempNotRetracted { layer, retracted, need, restore } => {
                let which = if *restore { "restored" } else { "wave" };
                write!(
                    f,
                    "layer {layer}: the {which} temperature wait has {retracted:.3} mm retracted; at least {need:.3} mm (park_retract) is required before the wait"
                )
            }
        }
    }
}

type P = [f64; 2];

fn seg_dist(p: P, a: P, b: P) -> f64 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let len2 = dx * dx + dy * dy;
    let t = if len2 <= 0.0 { 0.0 } else { (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / len2).clamp(0.0, 1.0) };
    let (x, y) = (a[0] + t * dx - p[0], a[1] + t * dy - p[1]);
    (x * x + y * y).sqrt()
}

/// Segments in a coarse grid, for nearest-distance queries.
struct Grid {
    segs: Vec<(P, P)>,
    cell: f64,
    map: HashMap<(i64, i64), Vec<usize>>,
}

impl Grid {
    fn new(segs: Vec<(P, P)>, cell: f64) -> Self {
        let mut map: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
        for (i, (a, b)) in segs.iter().enumerate() {
            let (i0, i1) = ((a[0].min(b[0]) / cell).floor() as i64, (a[0].max(b[0]) / cell).floor() as i64);
            let (j0, j1) = ((a[1].min(b[1]) / cell).floor() as i64, (a[1].max(b[1]) / cell).floor() as i64);
            if (i1 - i0 + 1).saturating_mul(j1 - j0 + 1) > 1_000_000 {
                continue;
            }
            for ci in i0..=i1 {
                for cj in j0..=j1 {
                    map.entry((ci, cj)).or_default().push(i);
                }
            }
        }
        Self { segs, cell, map }
    }

    /// Nearest distance, or infinity when there is nothing within `limit`.
    fn dist(&self, p: P, limit: f64) -> f64 {
        let r = (limit / self.cell).ceil().clamp(0.0, 64.0) as i64;
        let (ci, cj) = ((p[0] / self.cell).floor() as i64, (p[1] / self.cell).floor() as i64);
        let mut best = f64::INFINITY;
        for di in -r..=r {
            for dj in -r..=r {
                if let Some(list) = self.map.get(&(ci + di, cj + dj)) {
                    for &i in list {
                        if let Some((a, b)) = self.segs.get(i) {
                            best = best.min(seg_dist(p, *a, *b));
                        }
                    }
                }
            }
        }
        best
    }
}

/// One wave front piece as printed.
struct Piece {
    region: u32,
    front: u32,
    points: Vec<P>,
}

#[derive(Default)]
struct Layer {
    index: u32,
    all: Vec<(P, P)>,
    pieces: Vec<Piece>,
    unmarked: bool,
    bad_order: Vec<(u32, u32)>,
}

fn parse_front(text: &str) -> Option<(u32, u32)> {
    let rest = text.strip_prefix(WAVE_FRONT_COMMENT)?;
    let mut region = None;
    let mut index = None;
    for word in rest.split_whitespace() {
        if let Some(v) = word.strip_prefix("region=") {
            region = v.parse().ok();
        } else if let Some(v) = word.strip_prefix("index=") {
            index = v.parse().ok();
        }
    }
    Some((region?, index?))
}

/// Run the wave rules over `program`.
pub(crate) fn check_waves(program: &Program, c: &FffWaveCheck) -> Vec<WaveIssue> {
    let mut layers: Vec<Layer> = Vec::new();
    let mut pos: Option<P> = None;
    let mut z: Option<f64> = None;
    let mut feature: Option<PrintFeature> = None;
    let mut marker: Option<(u32, u32)> = None;
    let mut marker_bad = false;
    let mut open_piece = false;
    let mut last_front: BTreeMap<u32, u32> = BTreeMap::new();
    let need_temp = c.temp.filter(|t| (t.wave - t.restore).abs() > 1e-9);
    let mut temp_issues: Vec<WaveIssue> = Vec::new();
    let mut in_wave_block = false;
    let mut saw_set = false;
    let mut saw_restore = false;
    let mut had_wave_extrusion = false;
    let mut layer_z = 0.0_f64;
    let mut layer_i = 0_u32;
    let close = |a: f64, b: f64| (a - b).abs() < 1e-9;
    let mut retracted = 0.0_f64;
    let park_min = |layer_z: f64, t: &FffWaveTemp| wave_park_z(layer_z, t.park_lift, t.zhop, t.approach_height);
    let parked = |z: Option<f64>, min_z: f64| z.is_some_and(|z| z + 1e-6 >= min_z);
    let flag_no_wait = |issues: &mut Vec<WaveIssue>, layer: u32, restore: bool| {
        if !issues.iter().any(|i| matches!(i, WaveIssue::TempNoWait { layer: l, restore: r } if *l == layer && *r == restore)) {
            issues.push(WaveIssue::TempNoWait { layer, restore });
        }
    };
    for block in program.toolpaths().iter().flat_map(|t| t.blocks()) {
        match block {
            ClBlock::Event(Event::Layer { index, z: next_z }) => {
                if in_wave_block {
                    if need_temp.is_some() && had_wave_extrusion && !saw_restore {
                        flag_no_wait(&mut temp_issues, layer_i, true);
                    }
                    in_wave_block = false;
                }
                layers.push(Layer { index: *index, ..Layer::default() });
                marker = None;
                open_piece = false;
                last_front.clear();
                layer_z = *next_z;
                layer_i = *index;
            }
            ClBlock::Event(Event::Feature { feature: f }) => {
                feature = Some(*f);
                open_piece = false;
            }
            ClBlock::Event(Event::Comment { text }) if text == WAVE_START_COMMENT => {
                if in_wave_block && need_temp.is_some() && had_wave_extrusion && !saw_restore {
                    flag_no_wait(&mut temp_issues, layer_i, true);
                }
                in_wave_block = true;
                saw_set = false;
                saw_restore = false;
                had_wave_extrusion = false;
            }
            ClBlock::Event(Event::Comment { text }) if text == WAVE_END_COMMENT => {
                if need_temp.is_some() && had_wave_extrusion && !saw_restore {
                    flag_no_wait(&mut temp_issues, layer_i, true);
                }
                in_wave_block = false;
            }
            ClBlock::Event(Event::Heater { heater: Heater::Nozzle, celsius, wait, reach }) => {
                if let Some(t) = need_temp
                    && in_wave_block
                {
                    if *wait && *reach && close(*celsius, t.wave) && !had_wave_extrusion {
                        let z_ok = match park_min(layer_z, &t) {
                            Some(min_z) if parked(z, min_z) => true,
                            Some(min_z) => {
                                temp_issues.push(WaveIssue::TempUnparked { layer: layer_i, z: z.unwrap_or(layer_z), min_z, restore: false });
                                false
                            }
                            None => {
                                temp_issues.push(WaveIssue::TempUnparked { layer: layer_i, z: z.unwrap_or(layer_z), min_z: layer_z, restore: false });
                                false
                            }
                        };
                        let r_ok = retracted + 1e-9 >= t.park_retract;
                        if !r_ok {
                            temp_issues.push(WaveIssue::TempNotRetracted { layer: layer_i, retracted, need: t.park_retract, restore: false });
                        }
                        if z_ok && r_ok {
                            saw_set = true;
                        }
                    } else if *wait && *reach && close(*celsius, t.restore) && had_wave_extrusion {
                        let z_ok = match park_min(layer_z, &t) {
                            Some(min_z) if parked(z, min_z) => true,
                            Some(min_z) => {
                                temp_issues.push(WaveIssue::TempUnparked { layer: layer_i, z: z.unwrap_or(layer_z), min_z, restore: true });
                                false
                            }
                            None => {
                                temp_issues.push(WaveIssue::TempUnparked { layer: layer_i, z: z.unwrap_or(layer_z), min_z: layer_z, restore: true });
                                false
                            }
                        };
                        let r_ok = retracted + 1e-9 >= t.park_retract;
                        if !r_ok {
                            temp_issues.push(WaveIssue::TempNotRetracted { layer: layer_i, retracted, need: t.park_retract, restore: true });
                        }
                        if z_ok && r_ok {
                            saw_restore = true;
                        }
                    }
                }
            }
            ClBlock::Event(Event::Comment { text }) if text.starts_with(WAVE_FRONT_COMMENT) => {
                marker = parse_front(text);
                marker_bad = marker.is_none();
                open_piece = false;
                if let (Some((region, front)), Some(layer)) = (marker, layers.last_mut()) {
                    let prev = last_front.get(&region).copied();
                    let ok = match prev {
                        Some(p) => front == p || front == p + 1,
                        None => front == 0,
                    };
                    if !ok {
                        layer.bad_order.push((region, front));
                    }
                    last_front.insert(region, prev.map_or(front, |p| p.max(front)));
                }
            }
            ClBlock::Motion(m) => {
                let (to, extrude) = match m {
                    ClMotion::Rapid { to, .. } => (to, None),
                    ClMotion::Linear { to, extrude_mm, .. } => (to, *extrude_mm),
                    _ => continue,
                };
                let tip = to.tip();
                let q = [tip.x(), tip.y()];
                z = Some(tip.z());
                let from = pos;
                pos = Some(q);
                let Some(a) = from else { continue };
                let moved = seg_dist(q, a, a) > 1e-9;
                if let Some(e) = extrude {
                    if e < 0.0 {
                        retracted += -e;
                    } else if e > 0.0 && !moved {
                        retracted = (retracted - e).max(0.0);
                    }
                }
                let extruding = extrude.is_some_and(|e| e > 0.0) && moved;
                if !extruding {
                    if moved {
                        open_piece = false;
                    }
                    continue;
                }
                if feature == Some(PrintFeature::WaveOverhang) {
                    if need_temp.is_some() && !saw_set {
                        flag_no_wait(&mut temp_issues, layer_i, false);
                    }
                    had_wave_extrusion = true;
                } else if in_wave_block && need_temp.is_some() && had_wave_extrusion && !saw_restore {
                    flag_no_wait(&mut temp_issues, layer_i, true);
                }
                let Some(layer) = layers.last_mut() else { continue };
                layer.all.push((a, q));
                if feature != Some(PrintFeature::WaveOverhang) {
                    continue;
                }
                match (marker, marker_bad) {
                    (Some((region, front)), false) => {
                        if open_piece && let Some(piece) = layer.pieces.last_mut() {
                            piece.points.push(q);
                        } else {
                            layer.pieces.push(Piece { region, front, points: vec![a, q] });
                            open_piece = true;
                        }
                    }
                    _ => layer.unmarked = true,
                }
            }
            _ => {}
        }
    }
    if in_wave_block && need_temp.is_some() && had_wave_extrusion && !saw_restore {
        flag_no_wait(&mut temp_issues, layer_i, true);
    }
    let mut issues = temp_issues;
    let cell = c.spacing.max(c.line_width).max(0.5);
    for (i, layer) in layers.iter().enumerate() {
        if layer.unmarked {
            issues.push(WaveIssue::Unmarked { layer: layer.index });
        }
        for (region, front) in &layer.bad_order {
            issues.push(WaveIssue::Order { layer: layer.index, region: *region, front: *front });
        }
        if layer.pieces.is_empty() {
            continue;
        }
        let below = i.checked_sub(1).and_then(|j| layers.get(j)).map(|l| Grid::new(l.all.clone(), cell));
        let mut fronts: BTreeMap<(u32, u32), Vec<(P, P)>> = BTreeMap::new();
        for p in &layer.pieces {
            fronts.entry((p.region, p.front)).or_default().extend(p.points.windows(2).filter_map(|w| match w {
                [a, b] => Some((*a, *b)),
                _ => None,
            }));
        }
        let grids: BTreeMap<(u32, u32), Grid> = fronts.into_iter().map(|(k, v)| (k, Grid::new(v, cell))).collect();
        for piece in &layer.pieces {
            let (layer_i, region, front) = (layer.index, piece.region, piece.front);
            let samples = sample(&piece.points, c.spacing / 2.0);
            let total = samples.last().map_or(0.0, |s| s.1);
            // Inside the overhang.
            if let Some(g) = &below {
                let worst = samples.iter().map(|(p, _)| g.dist(*p, c.supported_width + cell)).fold(f64::INFINITY, f64::min);
                if worst < c.supported_width - c.tolerance {
                    issues.push(WaveIssue::OverSupported { layer: layer_i, region, front, distance: worst });
                }
            }
            let Some(start) = piece.points.first().copied() else { continue };
            if front == 0 {
                let d = below.as_ref().map_or(f64::INFINITY, |g| g.dist(start, c.seed_reach + cell));
                if d > c.seed_reach {
                    issues.push(WaveIssue::Unanchored { layer: layer_i, region, front, distance: d, max: c.seed_reach });
                }
                continue;
            }
            let Some(prev) = grids.get(&(region, front - 1)) else {
                issues.push(WaveIssue::Order { layer: layer_i, region, front });
                continue;
            };
            let reach = c.line_width + c.tolerance;
            let d0 = prev.dist(start, reach + cell);
            if d0 > reach {
                issues.push(WaveIssue::Unanchored { layer: layer_i, region, front, distance: d0, max: reach });
            }
            let mut bad: Option<f64> = None;
            for (p, along) in &samples {
                let d = prev.dist(*p, c.spacing + c.line_width + cell);
                let interior = *along >= c.end_margin && total - along >= c.end_margin;
                if d < c.spacing - c.tolerance || (interior && d > c.spacing + c.tolerance) {
                    bad = Some(d);
                    break;
                }
            }
            if let Some(distance) = bad {
                issues.push(WaveIssue::Spacing { layer: layer_i, region, front, distance });
            }
        }
    }
    issues
}

/// Points along a polyline no more than `step` apart, with their distance along it.
fn sample(points: &[P], step: f64) -> Vec<(P, f64)> {
    let mut out = Vec::new();
    let mut along = 0.0;
    if let Some(first) = points.first() {
        out.push((*first, 0.0));
    }
    for w in points.windows(2) {
        let [a, b] = w else { continue };
        let len = seg_dist(*a, *b, *b);
        let n = ((len / step.max(1e-6)).ceil() as usize).clamp(1, 100_000);
        for k in 1..=n {
            let t = k as f64 / n as f64;
            out.push(([a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])], along + t * len));
        }
        along += len;
    }
    out
}

#[cfg(test)]
mod tests {
    #![allow(clippy::expect_used)]

    use super::*;
    use crate::{ClPath, CompensationMode, Feeds, MoveRole, Pose, Vec3};

    // Example geometry for tests only (not machine data).
    const CHECK: FffWaveCheck =
        FffWaveCheck { supported_width: 0.2, spacing: 0.5, line_width: 0.5, seed_reach: 1.5, end_margin: 1.0, tolerance: 0.02, temp: None };
    const TEMP: FffWaveTemp = FffWaveTemp { wave: 205.0, restore: 210.0, zhop: Some(0.2), approach_height: 5.0, park_retract: 1.0, park_lift: None };
    const PARK_RETRACT: f64 = 1.0;
    fn check_temp() -> FffWaveCheck {
        FffWaveCheck { temp: Some(TEMP), ..CHECK }
    }
    fn heater(celsius: f64, wait: bool, reach: bool) -> ClBlock {
        ev(Event::Heater { heater: Heater::Nozzle, celsius, wait, reach })
    }
    fn start() -> ClBlock {
        ev(Event::Comment { text: WAVE_START_COMMENT.into() })
    }
    fn end() -> ClBlock {
        ev(Event::Comment { text: WAVE_END_COMMENT.into() })
    }
    /// Good geometry with a parked reach-wait at the start and the restore after the last front.
    fn parked(fronts: &[(u32, f64, f64)]) -> Vec<ClBlock> {
        let mut b = vec![
            ev(Event::Layer { index: 0, z: 0.2 }),
            ev(Event::Feature { feature: PrintFeature::ExternalPerimeter }),
            rapid(0.25, 0.0, 0.2),
            print(0.25, 10.0, 0.2),
            ev(Event::Layer { index: 1, z: 0.4 }),
            start(),
            retract(0.25, 10.0, 0.2, -PARK_RETRACT),
            rapid(0.25, 10.0, 0.6),
            heater(205.0, true, true),
            ev(Event::Feature { feature: PrintFeature::WaveOverhang }),
        ];
        for (k, x, y0) in fronts {
            b.push(rapid(*x, *y0, 0.4));
            b.push(front(0, *k));
            b.push(print(*x, 10.0, 0.4));
        }
        let last_x = x(fronts.last().map(|f| f.0).unwrap_or(0));
        b.push(retract(last_x, 10.0, 0.4, -PARK_RETRACT));
        b.push(rapid(last_x, 10.0, 0.6));
        b.push(heater(210.0, true, true));
        b.push(end());
        b
    }
    fn retract(x: f64, y: f64, z: f64, e: f64) -> ClBlock {
        ClBlock::Motion(ClMotion::Linear { to: pose(x, y, z), feed: 2100.0, role: MoveRole::Retract, power: None, extrude_mm: Some(e) })
    }

    fn pose(x: f64, y: f64, z: f64) -> Pose {
        Pose::new(Vec3::new(x, y, z).expect("tip"), Vec3::new(0.0, 0.0, 1.0).expect("axis")).expect("pose")
    }
    fn rapid(x: f64, y: f64, z: f64) -> ClBlock {
        ClBlock::Motion(ClMotion::Rapid { to: pose(x, y, z), feed: Some(6000.0) })
    }
    fn print(x: f64, y: f64, z: f64) -> ClBlock {
        ClBlock::Motion(ClMotion::Linear { to: pose(x, y, z), feed: 120.0, role: MoveRole::Cut, power: None, extrude_mm: Some(0.01) })
    }
    fn ev(e: Event) -> ClBlock {
        ClBlock::Event(e)
    }
    fn front(region: u32, index: u32) -> ClBlock {
        ev(Event::Comment { text: format!("{WAVE_FRONT_COMMENT} region={region} index={index}") })
    }
    fn program(blocks: Vec<ClBlock>) -> Program {
        let path = ClPath::try_new(
            None,
            None,
            CompensationMode::Off,
            Feeds::try_new(1200.0, None, None, None, None).expect("feeds"),
            None,
            Vec::new(),
            blocks,
        )
        .expect("path");
        Program::try_new(None, Vec::new(), None, vec![path], Vec::new(), Vec::new(), None).expect("program")
    }
    /// Layer 0: a wall along x = 0.25, y 0..10. Layer 1: fronts at x = 0.25 + 0.2 + 0.25 + 0.5k
    /// from y 0 to 10 (each starts at y 0), shifted by `shift(k)`.
    fn ledge(fronts: &[(u32, f64, f64)]) -> Vec<ClBlock> {
        let mut b = vec![
            ev(Event::Layer { index: 0, z: 0.2 }),
            ev(Event::Feature { feature: PrintFeature::ExternalPerimeter }),
            rapid(0.25, 0.0, 0.2),
            print(0.25, 10.0, 0.2),
            ev(Event::Layer { index: 1, z: 0.4 }),
            ev(Event::Feature { feature: PrintFeature::WaveOverhang }),
        ];
        for (k, x, y0) in fronts {
            b.push(rapid(*x, *y0, 0.4));
            b.push(front(0, *k));
            b.push(print(*x, 10.0, 0.4));
        }
        b
    }
    fn x(k: u32) -> f64 {
        0.25 + 0.2 + 0.25 + 0.5 * f64::from(k)
    }

    #[test]
    fn good_fronts_pass() {
        let fronts: Vec<(u32, f64, f64)> = (0..5).map(|k| (k, x(k), 0.0)).collect();
        assert!(check_waves(&program(ledge(&fronts)), &CHECK).is_empty());
    }

    #[test]
    fn a_front_over_the_layer_below_is_flagged() {
        let fronts = vec![(0, 0.35, 0.0)];
        let issues = check_waves(&program(ledge(&fronts)), &CHECK);
        assert!(issues.iter().any(|i| matches!(i, WaveIssue::OverSupported { .. })), "{issues:?}");
    }

    #[test]
    fn fronts_too_close_or_too_far_are_flagged() {
        let close = vec![(0, x(0), 0.0), (1, x(0) + 0.3, 0.0)];
        let issues = check_waves(&program(ledge(&close)), &CHECK);
        assert!(issues.iter().any(|i| matches!(i, WaveIssue::Spacing { front: 1, .. })), "{issues:?}");
        let far = vec![(0, x(0), 0.0), (1, x(0) + 0.7, 0.0)];
        let issues = check_waves(&program(ledge(&far)), &CHECK);
        assert!(issues.iter().any(|i| matches!(i, WaveIssue::Spacing { front: 1, .. })), "{issues:?}");
    }

    #[test]
    fn a_front_starting_away_from_earlier_material_is_flagged() {
        // Front 1 starts 1 mm beyond the end of front 0.
        let mut b = ledge(&[(0, x(0), 0.0)]);
        b.push(rapid(x(1), 11.0, 0.4));
        b.push(front(0, 1));
        b.push(print(x(1), 0.0, 0.4));
        let issues = check_waves(&program(b), &CHECK);
        assert!(issues.iter().any(|i| matches!(i, WaveIssue::Unanchored { front: 1, .. })), "{issues:?}");
        // Front 0 far from the layer below.
        let issues = check_waves(&program(ledge(&[(0, 3.0, 0.0)])), &CHECK);
        assert!(issues.iter().any(|i| matches!(i, WaveIssue::Unanchored { front: 0, .. })), "{issues:?}");
    }

    #[test]
    fn fronts_out_of_order_are_flagged() {
        let fronts = vec![(0, x(0), 0.0), (2, x(2), 0.0), (1, x(1), 0.0)];
        let issues = check_waves(&program(ledge(&fronts)), &CHECK);
        assert!(issues.iter().any(|i| matches!(i, WaveIssue::Order { .. })), "{issues:?}");
    }

    #[test]
    fn a_wave_move_without_a_marker_is_flagged() {
        let mut b = ledge(&[]);
        b.push(rapid(x(0), 0.0, 0.4));
        b.push(print(x(0), 10.0, 0.4));
        let issues = check_waves(&program(b), &CHECK);
        assert_eq!(issues, vec![WaveIssue::Unmarked { layer: 1 }]);
    }

    #[test]
    fn parked_reach_waits_pass() {
        let fronts: Vec<(u32, f64, f64)> = (0..5).map(|k| (k, x(k), 0.0)).collect();
        let issues = check_waves(&program(parked(&fronts)), &check_temp());
        assert!(issues.iter().all(|i| !matches!(i, WaveIssue::TempNoWait { .. } | WaveIssue::TempUnparked { .. })), "{issues:?}");
        assert!(issues.is_empty(), "{issues:?}");
    }

    #[test]
    fn a_wave_temperature_without_a_wait_is_flagged() {
        let fronts: Vec<(u32, f64, f64)> = (0..5).map(|k| (k, x(k), 0.0)).collect();
        let mut b = ledge(&fronts);
        // Insert START + M104 (no wait) before the fronts, no restore.
        let insert_at = b.iter().position(|blk| matches!(blk, ClBlock::Event(Event::Feature { feature: PrintFeature::WaveOverhang }))).expect("feat");
        b.splice(insert_at..insert_at, [start(), heater(205.0, false, false)]);
        let issues = check_waves(&program(b), &check_temp());
        assert!(issues.iter().any(|i| matches!(i, WaveIssue::TempNoWait { layer: 1, restore: false })), "{issues:?}");
    }

    #[test]
    fn m109_s_does_not_count_as_a_reach_wait() {
        let fronts: Vec<(u32, f64, f64)> = (0..5).map(|k| (k, x(k), 0.0)).collect();
        let mut b = parked(&fronts);
        for blk in &mut b {
            if let ClBlock::Event(Event::Heater { wait, reach, .. }) = blk {
                *wait = true;
                *reach = false;
            }
        }
        let issues = check_waves(&program(b), &check_temp());
        assert!(issues.iter().any(|i| matches!(i, WaveIssue::TempNoWait { restore: false, .. })), "{issues:?}");
        assert!(issues.iter().any(|i| matches!(i, WaveIssue::TempNoWait { restore: true, .. })), "{issues:?}");
    }

    #[test]
    fn a_reach_wait_on_the_layer_is_flagged_as_unparked() {
        let fronts: Vec<(u32, f64, f64)> = (0..5).map(|k| (k, x(k), 0.0)).collect();
        let mut b = parked(&fronts);
        // Drop the park lifts so both waits happen at layer Z 0.4.
        b.retain(|blk| !matches!(blk, ClBlock::Motion(ClMotion::Rapid { to, .. }) if (to.tip().z() - 0.6).abs() < 1e-9));
        let issues = check_waves(&program(b), &check_temp());
        assert!(issues.iter().any(|i| matches!(i, WaveIssue::TempUnparked { restore: false, .. })), "{issues:?}");
        assert!(issues.iter().any(|i| matches!(i, WaveIssue::TempUnparked { restore: true, .. })), "{issues:?}");
    }

    #[test]
    fn a_missing_restore_wait_is_flagged() {
        let fronts: Vec<(u32, f64, f64)> = (0..5).map(|k| (k, x(k), 0.0)).collect();
        let mut b = parked(&fronts);
        b.retain(|blk| !matches!(blk, ClBlock::Event(Event::Heater { celsius, .. }) if (*celsius - 210.0).abs() < 1e-9));
        let issues = check_waves(&program(b), &check_temp());
        assert!(issues.iter().any(|i| matches!(i, WaveIssue::TempNoWait { restore: true, .. })), "{issues:?}");
    }

    #[test]
    fn wave_park_z_uses_park_lift_or_zhop_or_approach_and_refuses_when_none_would_raise() {
        assert!((wave_park_z(0.8, Some(0.6), Some(0.2), 5.0).expect("park_lift") - 1.4).abs() < 1e-12);
        assert!((wave_park_z(0.8, None, Some(0.2), 5.0).expect("hop") - 1.0).abs() < 1e-12);
        assert!((wave_park_z(0.8, None, None, 5.0).expect("approach") - 5.0).abs() < 1e-12);
        assert!(wave_park_z(7.0, None, None, 5.0).is_none(), "cannot park down to approach");
        assert!(wave_park_z(0.8, Some(0.0), Some(0.2), 5.0).is_none(), "park_lift must be a positive user value");
        assert!(wave_park_z(0.8, None, Some(0.0), 5.0).is_none(), "zhop must be a positive user value");
    }

    #[test]
    fn a_reach_wait_without_park_retract_is_flagged() {
        let fronts: Vec<(u32, f64, f64)> = (0..5).map(|k| (k, x(k), 0.0)).collect();
        let mut b = parked(&fronts);
        b.retain(|blk| !matches!(blk, ClBlock::Motion(ClMotion::Linear { extrude_mm: Some(e), .. }) if *e < 0.0));
        let issues = check_waves(&program(b), &check_temp());
        assert!(issues.iter().any(|i| matches!(i, WaveIssue::TempNotRetracted { restore: false, .. })), "{issues:?}");
        assert!(issues.iter().any(|i| matches!(i, WaveIssue::TempNotRetracted { restore: true, .. })), "{issues:?}");
    }
}
