//! Turn a [`SlicedPrint`] into an extruder IR program.
//!
//! Every value comes from [`PrintParams`], which the caller fills from the user's machine,
//! filament and process files. Order of the program:
//!
//! 1. Bed and nozzle first-layer targets without waiting, then the same with waiting, then the
//!    first-layer fan level.
//! 2. For each layer: a layer event; on layer 1 the normal temperatures (no wait); a fan event
//!    when the level changes; then each path. The first approach raises Z to the user-supplied
//!    approach height, travels in XY at that height, then lowers Z. Later, a travel longer than
//!    `retract_min_travel` retracts first (and lifts by the z-hop when set), travels as rapids,
//!    comes back down and recovers the same length. After the last extrusion the program retracts
//!    and lifts Z from a user value.
//! 3. Extruding moves carry `length × filament per millimetre`, where filament per millimetre is
//!    the bead area (see [`crate::bead_area`]) times the flow multiplier over the filament
//!    cross-section. Layer 0 uses the first-layer width and speed for every feature.
//! 4. With a minimum layer time, a layer that would print faster is slowed (extruding moves
//!    only) down to, at most, the minimum speed. With a volumetric limit, each feature's speed is
//!    capped so the melt rate stays at or below it.
//! 5. At the end: one retraction, fan off, nozzle and bed targets 0 without waiting.

use std::collections::BTreeMap;

use campanion_ir::{
    ClBlock, ClMotion, ClPath, CompensationMode, Event, Feeds, FffVerifyOptions, Heater, MoveRole, Pose, PrintFeature, Program, Vec3,
};

use crate::comb::Comb;
use crate::error::{FffError, Result, invalid};
use crate::plan::{PathKind, PrintPath, SlicedPrint};
use crate::poly::{self, P2};
use crate::settings::{SliceSettings, bead_area};

/// Speeds in millimetres per second.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Speeds {
    pub perimeter: f64,
    pub external_perimeter: f64,
    pub infill: f64,
    pub solid: f64,
    pub top: f64,
    /// Every extruding move on layer 0 (skirt and brim too).
    pub first_layer: f64,
    pub travel: f64,
    /// Vertical travel (layer changes and z-hop).
    pub z: f64,
}

/// Temperatures in degrees Celsius.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Temps {
    pub nozzle: f64,
    pub nozzle_first_layer: f64,
    pub bed: f64,
    pub bed_first_layer: f64,
}

/// How bridges print. Every value is the user's.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BridgeParams {
    /// Bridge extrusion as a fraction of the solid bead (1 = same as solid).
    pub flow_ratio: f64,
    /// Bridge speed, millimetres per second. Not slowed for layer cooling.
    pub speed: f64,
    /// Part fan while bridging, fraction of full speed.
    pub fan: f64,
}

/// Part fan as fractions of full speed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FanPlan {
    /// Level on layers below `from_layer`.
    pub first_layer: f64,
    /// First layer index that uses `normal`.
    pub from_layer: u32,
    /// Level from `from_layer` on.
    pub normal: f64,
}

/// Slow-down for small layers.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cooling {
    /// Seconds a layer should take at least.
    pub min_layer_time: f64,
    /// Never slow extruding moves below this, millimetres per second.
    pub min_speed: f64,
}

/// Everything the program builder needs. No field has a default.
#[derive(Clone, Debug, PartialEq)]
pub struct PrintParams {
    /// Filament diameter, millimetres.
    pub filament_diameter: f64,
    /// Flow multiplier (1 = nominal).
    pub flow_multiplier: f64,
    /// Retraction length, millimetres of filament. Zero turns retraction off.
    pub retract_length: f64,
    /// Retraction and recovery speed, millimetres of filament per second.
    pub retract_speed: f64,
    /// Travels longer than this, millimetres, are retracted.
    pub retract_min_travel: f64,
    /// Lift during retracted travels, millimetres.
    pub zhop: Option<f64>,
    /// Absolute Z for the first XY approach, millimetres. When absent, first-layer height
    /// plus `zhop` is used; if both are absent the job is refused.
    pub approach_height: Option<f64>,
    /// Wipe distance, millimetres: on a retraction after printing, move back along the path just
    /// printed for up to this far while retracting. `None` retracts in place.
    pub wipe: Option<f64>,
    /// Bridge values; required when the slice has bridge paths.
    pub bridge: Option<BridgeParams>,
    /// Relative Z lift after the last extrusion, millimetres. When absent, `zhop` is used;
    /// if both are absent the nozzle is lifted to `approach_height` when that is higher.
    pub end_lift: Option<f64>,
    pub speeds: Speeds,
    pub temps: Temps,
    pub fan: FanPlan,
    pub cooling: Option<Cooling>,
    /// Melt-rate limit, cubic millimetres per second.
    pub max_volumetric: Option<f64>,
}

/// IR feature for a path kind.
pub fn feature_of(kind: PathKind) -> PrintFeature {
    match kind {
        PathKind::ExternalPerimeter => PrintFeature::ExternalPerimeter,
        PathKind::Perimeter => PrintFeature::Perimeter,
        PathKind::Infill => PrintFeature::Infill,
        PathKind::Solid => PrintFeature::Solid,
        PathKind::Top => PrintFeature::Top,
        PathKind::Bottom => PrintFeature::Bottom,
        PathKind::Skirt => PrintFeature::Skirt,
        PathKind::Brim => PrintFeature::Brim,
        PathKind::Bridge => PrintFeature::Bridge,
        PathKind::InternalBridge => PrintFeature::InternalBridge,
    }
}

/// Every path kind.
pub const ALL_KINDS: [PathKind; 10] = [
    PathKind::ExternalPerimeter,
    PathKind::Perimeter,
    PathKind::Infill,
    PathKind::Solid,
    PathKind::Top,
    PathKind::Bottom,
    PathKind::Skirt,
    PathKind::Brim,
    PathKind::Bridge,
    PathKind::InternalBridge,
];

/// Extrusion width of a kind on a layer.
pub fn width_of(kind: PathKind, layer: usize, s: &SliceSettings) -> f64 {
    if layer == 0 {
        return s.widths.first_layer;
    }
    match kind {
        PathKind::ExternalPerimeter => s.widths.external_perimeter,
        PathKind::Perimeter => s.widths.perimeter,
        PathKind::Infill => s.widths.infill,
        PathKind::Solid | PathKind::Bottom | PathKind::Bridge | PathKind::InternalBridge => s.widths.solid,
        PathKind::Top => s.widths.top,
        PathKind::Skirt | PathKind::Brim => s.widths.first_layer,
    }
}

/// Filament cross-section, square millimetres.
pub fn filament_area(diameter: f64) -> f64 {
    std::f64::consts::PI * diameter * diameter / 4.0
}

/// Filament millimetres per millimetre of path for a bead of `width` × `height`.
pub fn filament_per_mm(width: f64, height: f64, p: &PrintParams) -> f64 {
    bead_area(width, height) * p.flow_multiplier / filament_area(p.filament_diameter)
}

fn speed_of(kind: PathKind, layer: usize, p: &PrintParams) -> f64 {
    if layer == 0 {
        return p.speeds.first_layer;
    }
    match kind {
        PathKind::ExternalPerimeter => p.speeds.external_perimeter,
        PathKind::Perimeter => p.speeds.perimeter,
        PathKind::Infill => p.speeds.infill,
        PathKind::Solid | PathKind::Bottom => p.speeds.solid,
        PathKind::Top => p.speeds.top,
        PathKind::Skirt | PathKind::Brim => p.speeds.first_layer,
        // Bridge paths need bridge values; build_program refuses them otherwise.
        PathKind::Bridge | PathKind::InternalBridge => p.bridge.map_or(p.speeds.solid, |b| b.speed),
    }
}

/// Whether a kind is printed with the bridge values.
pub fn is_bridge(kind: PathKind) -> bool {
    matches!(kind, PathKind::Bridge | PathKind::InternalBridge)
}

/// Filament per millimetre of a path of `kind`: bridges scale the bead by the bridge flow ratio.
fn kind_per_mm(kind: PathKind, width: f64, height: f64, p: &PrintParams) -> f64 {
    let base = filament_per_mm(width, height, p);
    match (is_bridge(kind), p.bridge) {
        (true, Some(b)) => base * b.flow_ratio,
        _ => base,
    }
}

impl PrintParams {
    /// Check every value; all problems are listed at once.
    pub fn validate(&self) -> Result<()> {
        let mut bad: Vec<String> = Vec::new();
        let mut positive = |name: &str, v: f64| {
            if !(v.is_finite() && v > 0.0) {
                bad.push(format!("{name} must be positive (got {v})"));
            }
        };
        positive("filament diameter", self.filament_diameter);
        positive("flow multiplier", self.flow_multiplier);
        positive("retract speed", self.retract_speed);
        let s = self.speeds;
        for (n, v) in [
            ("perimeter speed", s.perimeter),
            ("external perimeter speed", s.external_perimeter),
            ("infill speed", s.infill),
            ("solid speed", s.solid),
            ("top speed", s.top),
            ("first layer speed", s.first_layer),
            ("travel speed", s.travel),
            ("z speed", s.z),
        ] {
            positive(n, v);
        }
        if let Some(c) = self.cooling {
            positive("cooling min_layer_time", c.min_layer_time);
            positive("cooling min_speed", c.min_speed);
        }
        if let Some(v) = self.max_volumetric {
            positive("max volumetric speed", v);
        }
        if let Some(z) = self.zhop {
            positive("z-hop", z);
        }
        if let Some(z) = self.approach_height {
            positive("approach height", z);
        }
        if let Some(z) = self.end_lift {
            positive("end lift", z);
        }
        if self.approach_height.is_none() && self.zhop.is_none() {
            bad.push("approach_height is required when zhop is not set".into());
        }
        if self.end_lift.is_none() && self.zhop.is_none() && self.approach_height.is_none() {
            bad.push("end_lift is required when zhop and approach_height are not set".into());
        }
        if !(self.retract_length.is_finite() && self.retract_length >= 0.0) {
            bad.push("retract length must be zero or more".into());
        }
        if let Some(w) = self.wipe
            && !(w.is_finite() && w > 0.0)
        {
            bad.push("wipe distance must be a positive number".into());
        }
        if let Some(b) = self.bridge {
            if !(b.flow_ratio.is_finite() && b.flow_ratio > 0.0) {
                bad.push(format!("bridge flow ratio must be positive (got {})", b.flow_ratio));
            }
            if !(b.speed.is_finite() && b.speed > 0.0) {
                bad.push(format!("bridge speed must be positive (got {})", b.speed));
            }
            if !(b.fan.is_finite() && (0.0..=1.0).contains(&b.fan)) {
                bad.push(format!("bridge fan must be between 0 and 1 (got {})", b.fan));
            }
        }
        if !(self.retract_min_travel.is_finite() && self.retract_min_travel >= 0.0) {
            bad.push("retract min travel must be zero or more".into());
        }
        let t = self.temps;
        for (n, v) in [
            ("nozzle temp", t.nozzle),
            ("first-layer nozzle temp", t.nozzle_first_layer),
            ("bed temp", t.bed),
            ("first-layer bed temp", t.bed_first_layer),
        ] {
            if !(v.is_finite() && (0.0..=1000.0).contains(&v)) {
                bad.push(format!("{n} must be between 0 and 1000 °C (got {v})"));
            }
        }
        for (n, v) in [("fan first_layer", self.fan.first_layer), ("fan normal", self.fan.normal)] {
            if !(v.is_finite() && (0.0..=1.0).contains(&v)) {
                bad.push(format!("{n} must be between 0 and 1 (got {v})"));
            }
        }
        if bad.is_empty() { Ok(()) } else { Err(invalid(bad.join("; "))) }
    }
}

struct Builder<'a> {
    p: &'a PrintParams,
    blocks: Vec<ClBlock>,
    /// Commanded axes. After start G-code every axis is unknown, so the first
    /// approach can raise Z without writing X/Y.
    pos: [Option<f64>; 3],
    feature: Option<PathKind>,
    /// The path printed last (points, closed) when nothing has moved since, for a wipe.
    last_path: Option<(Vec<P2>, bool)>,
}

fn pose(x: f64, y: f64, z: f64) -> Result<Pose> {
    let tip = Vec3::new(x, y, z).map_err(ir)?;
    let axis = Vec3::new(0.0, 0.0, 1.0).map_err(ir)?;
    Pose::new(tip, axis).map_err(ir)
}

fn ir(err: campanion_ir::IrError) -> FffError {
    FffError::Invalid(format!("program: {err}"))
}

impl Builder<'_> {
    fn event(&mut self, e: Event) {
        self.blocks.push(ClBlock::Event(e));
    }

    fn tip(&self) -> Result<[f64; 3]> {
        match self.pos {
            [Some(x), Some(y), Some(z)] => Ok([x, y, z]),
            _ => Err(invalid("retraction or travel before the first approach has finished")),
        }
    }

    /// Rapid, commanding only the requested axes so a Z raise from an unknown start
    /// does not also write X and Y. The pose still carries the destination X/Y when
    /// known, for the post and for read-back after all axes are established.
    fn rapid(&mut self, to: [f64; 3], feed_mm_s: f64, cmd_xy: bool, cmd_z: bool) -> Result<()> {
        let xy_same = self.pos[0] == Some(to[0]) && self.pos[1] == Some(to[1]);
        let z_same = self.pos[2] == Some(to[2]);
        if (!cmd_xy || xy_same) && (!cmd_z || z_same) {
            return Ok(());
        }
        self.blocks.push(ClBlock::Motion(ClMotion::Rapid { to: pose(to[0], to[1], to[2])?, feed: Some(feed_mm_s * 60.0) }));
        if cmd_xy {
            self.pos[0] = Some(to[0]);
            self.pos[1] = Some(to[1]);
        }
        if cmd_z {
            self.pos[2] = Some(to[2]);
        }
        Ok(())
    }

    fn filament(&mut self, length: f64, role: MoveRole) -> Result<()> {
        let at = self.tip()?;
        self.blocks.push(ClBlock::Motion(ClMotion::Linear {
            to: pose(at[0], at[1], at[2])?,
            feed: self.p.retract_speed * 60.0,
            role,
            power: None,
            extrude_mm: Some(length),
        }));
        Ok(())
    }

    /// Travel to `to` at layer height `z`, routed inside the part through `comb` when both ends
    /// are in one region.
    fn travel(&mut self, to: P2, z: f64, comb: &Comb) -> Result<()> {
        let p = self.p;
        if self.pos.iter().any(Option::is_none) {
            // Start Z is unknown after the user's start G-code. Raise to the
            // approach height first, travel in XY at that height, then lower Z.
            let approach = approach_z(z, p)?;
            self.rapid([to[0], to[1], approach], p.speeds.z, false, true)?;
            self.rapid([to[0], to[1], approach], p.speeds.travel, true, false)?;
            return self.rapid([to[0], to[1], z], p.speeds.z, false, true);
        }
        let start = self.tip()?;
        let planned = {
            let from = [start[0], start[1]];
            let mut route = vec![from];
            route.extend(comb.route(from, to).unwrap_or_default());
            route.push(to);
            poly::path_length(&route, false)
        };
        let retract = planned > p.retract_min_travel && p.retract_length > 0.0;
        let trail = self.last_path.take();
        if retract {
            match (p.wipe, trail) {
                (Some(distance), Some((points, closed))) => self.wipe(&points, closed, distance, start[2])?,
                _ => self.filament(-p.retract_length, MoveRole::Retract)?,
            }
        }
        let cur = self.tip()?;
        let from = [cur[0], cur[1]];
        let via = comb.route(from, to).unwrap_or_default();
        let hop = if retract { p.zhop.unwrap_or(0.0) } else { 0.0 };
        let travel_z = z.max(cur[2]) + hop;
        self.rapid([cur[0], cur[1], travel_z], p.speeds.z, false, true)?;
        for q in via.iter().chain(std::iter::once(&to)) {
            self.rapid([q[0], q[1], travel_z], p.speeds.travel, true, false)?;
        }
        self.rapid([to[0], to[1], z], p.speeds.z, false, true)?;
        if retract {
            self.filament(p.retract_length, MoveRole::Plunge)?;
        }
        Ok(())
    }

    /// Retract while moving back over the path just printed, up to `distance`. The whole
    /// retraction is spread over the wipe, and the feed is capped so the filament is pulled no
    /// faster than the retraction speed.
    fn wipe(&mut self, points: &[P2], closed: bool, distance: f64, z: f64) -> Result<()> {
        let p = self.p;
        // Closed loops end where they start: carry on round the loop. Open paths: go back.
        let trail: Vec<P2> =
            if closed { points.iter().skip(1).chain(points.first()).copied().collect() } else { points.iter().rev().skip(1).copied().collect() };
        let mut cur = match (closed, points.first(), points.last()) {
            (true, Some(f), _) => *f,
            (false, _, Some(l)) => *l,
            _ => return self.filament(-p.retract_length, MoveRole::Retract),
        };
        let mut moves: Vec<(P2, f64)> = Vec::new();
        let mut left = distance;
        for q in trail {
            let d = poly::dist(cur, q);
            if d <= 0.0 {
                continue;
            }
            if d >= left {
                let t = left / d;
                let end = [cur[0] + t * (q[0] - cur[0]), cur[1] + t * (q[1] - cur[1])];
                moves.push((end, left));
                break;
            }
            moves.push((q, d));
            left -= d;
            cur = q;
        }
        let total: f64 = moves.iter().map(|m| m.1).sum();
        if total <= 1e-3 {
            return self.filament(-p.retract_length, MoveRole::Retract);
        }
        let feed = p.speeds.travel.min(total * p.retract_speed / p.retract_length);
        for (q, d) in moves {
            self.blocks.push(ClBlock::Motion(ClMotion::Linear {
                to: pose(q[0], q[1], z)?,
                feed: feed * 60.0,
                role: MoveRole::Retract,
                power: None,
                extrude_mm: Some(-p.retract_length * d / total),
            }));
            self.pos = [Some(q[0]), Some(q[1]), Some(z)];
        }
        Ok(())
    }

    /// Travel to the start of `path`, then set the fan.
    fn fan_before(&mut self, path: &PrintPath, z: f64, comb: &Comb, fraction: f64) -> Result<()> {
        if let Some(first) = path.points.first().copied() {
            self.travel(first, z, comb)?;
        }
        self.event(Event::Fan { fraction });
        Ok(())
    }

    fn path(&mut self, path: &PrintPath, z: f64, h: f64, feed_mm_s: f64, comb: &Comb) -> Result<()> {
        let Some(first) = path.points.first().copied() else { return Ok(()) };
        self.travel(first, z, comb)?;
        if self.feature != Some(path.kind) {
            self.event(Event::Feature { feature: feature_of(path.kind) });
            self.feature = Some(path.kind);
        }
        let per_mm = kind_per_mm(path.kind, path.width, h, self.p);
        let closing = if path.closed { Some(first) } else { None };
        let mut cur = first;
        for q in path.points.iter().skip(1).copied().chain(closing) {
            let length = poly::dist(cur, q);
            if length <= 0.0 {
                continue;
            }
            self.blocks.push(ClBlock::Motion(ClMotion::Linear {
                to: pose(q[0], q[1], z)?,
                feed: feed_mm_s * 60.0,
                role: MoveRole::Cut,
                power: None,
                extrude_mm: Some(length * per_mm),
            }));
            cur = q;
            self.pos = [Some(q[0]), Some(q[1]), Some(z)];
        }
        self.last_path = Some((path.points.clone(), path.closed));
        Ok(())
    }
}

fn layer_time(paths: &[PrintPath], p: &PrintParams, speed: &dyn Fn(PathKind, f64) -> f64) -> f64 {
    let mut t = 0.0;
    let mut cur: Option<P2> = None;
    for path in paths {
        let Some(first) = path.points.first().copied() else { continue };
        if let Some(c) = cur {
            t += poly::dist(c, first) / p.speeds.travel;
        }
        let mut len = poly::path_length(&path.points, path.closed);
        if len <= 0.0 {
            len = 0.0;
        }
        t += len / speed(path.kind, path.width);
        cur = if path.closed { Some(first) } else { path.points.last().copied() };
    }
    t
}

/// Build the extruder program.
pub fn build_program(print: &SlicedPrint, p: &PrintParams, name: Option<String>) -> Result<Program> {
    p.validate()?;
    let bridged = print.layers.iter().any(|l| l.paths.iter().any(|path| is_bridge(path.kind)));
    if bridged && p.bridge.is_none() {
        return Err(invalid("the slice has bridges: bridge flow ratio, speed and fan are required"));
    }
    let mut b = Builder { p, blocks: Vec::new(), pos: [None; 3], feature: None, last_path: None };
    let t = p.temps;
    b.event(Event::Heater { heater: Heater::Bed, celsius: t.bed_first_layer, wait: false });
    b.event(Event::Heater { heater: Heater::Nozzle, celsius: t.nozzle_first_layer, wait: false });
    b.event(Event::Heater { heater: Heater::Bed, celsius: t.bed_first_layer, wait: true });
    b.event(Event::Heater { heater: Heater::Nozzle, celsius: t.nozzle_first_layer, wait: true });
    let mut fan_level: Option<f64> = None;
    for layer in &print.layers {
        let index = u32::try_from(layer.index).map_err(|_| invalid("too many layers"))?;
        b.event(Event::Layer { index, z: layer.z });
        if layer.index == 1 {
            if t.nozzle != t.nozzle_first_layer {
                b.event(Event::Heater { heater: Heater::Nozzle, celsius: t.nozzle, wait: false });
            }
            if t.bed != t.bed_first_layer {
                b.event(Event::Heater { heater: Heater::Bed, celsius: t.bed, wait: false });
            }
        }
        let level = if index < p.fan.from_layer { p.fan.first_layer } else { p.fan.normal };
        if fan_level != Some(level) {
            b.event(Event::Fan { fraction: level });
            fan_level = Some(level);
        }
        let h = layer.height;
        let capped = |kind: PathKind, width: f64| -> f64 {
            let base = speed_of(kind, layer.index, p);
            let fil_area = filament_area(p.filament_diameter);
            match p.max_volumetric {
                Some(limit) => base.min(limit / (kind_per_mm(kind, width, h, p) * fil_area)),
                None => base,
            }
        };
        let mut slow = 1.0;
        if let Some(c) = p.cooling {
            let time = layer_time(&layer.paths, p, &capped);
            if time > 0.0 && time < c.min_layer_time {
                slow = time / c.min_layer_time;
            }
        }
        for path in &layer.paths {
            let base = capped(path.kind, path.width);
            // Bridges keep their own speed: slowing them for cooling would let them sag.
            let mut feed = if is_bridge(path.kind) { base } else { base * slow };
            if let Some(c) = p.cooling
                && !is_bridge(path.kind)
            {
                feed = feed.max(c.min_speed.min(base));
            }
            let want_fan = match (is_bridge(path.kind), p.bridge) {
                (true, Some(bp)) => bp.fan,
                _ => level,
            };
            if fan_level != Some(want_fan) {
                // Switch the fan where the nozzle is about to print the path, after the travel.
                b.fan_before(path, layer.z, &layer.comb, want_fan)?;
                fan_level = Some(want_fan);
            }
            b.path(path, layer.z, h, feed, &layer.comb)?;
        }
    }
    let last = b.tip().map_err(|_| invalid("nothing to print: the slice has no paths"))?;
    if p.retract_length > 0.0 {
        b.filament(-p.retract_length, MoveRole::Retract)?;
    }
    let first_z = print.layers.first().map_or(last[2], |layer| layer.z);
    let lift_to = end_z(last[2], first_z, p)?;
    b.rapid([last[0], last[1], lift_to], p.speeds.z, false, true)?;
    b.event(Event::Fan { fraction: 0.0 });
    b.event(Event::Heater { heater: Heater::Nozzle, celsius: 0.0, wait: false });
    b.event(Event::Heater { heater: Heater::Bed, celsius: 0.0, wait: false });
    let feeds = Feeds::try_new(p.speeds.perimeter * 60.0, None, None, None, None).map_err(ir)?;
    let mut toolpaths = Vec::new();
    let mut blocks = b.blocks;
    let mut part = 0usize;
    while !blocks.is_empty() {
        let rest = blocks.split_off(blocks.len().min(PATH_BLOCKS));
        let label = format!("fff part {part}");
        toolpaths.push(ClPath::try_new(Some(label), None, CompensationMode::Off, feeds, None, Vec::new(), blocks).map_err(ir)?);
        blocks = rest;
        part += 1;
    }
    Program::try_new(name, Vec::new(), None, toolpaths, Vec::new(), Vec::new(), None).map_err(ir)
}

/// Blocks per IR toolpath; long prints are split across toolpaths.
const PATH_BLOCKS: usize = 60_000;

/// Verify options for a program built by [`build_program`] from these settings.
pub fn verify_options(settings: &SliceSettings, p: &PrintParams, bed: [f64; 4], z_max: f64) -> FffVerifyOptions {
    let mut flow_first_layer = BTreeMap::new();
    let mut flow = BTreeMap::new();
    for kind in ALL_KINDS {
        flow_first_layer.insert(feature_of(kind), kind_per_mm(kind, width_of(kind, 0, settings), settings.first_layer_height, p));
        flow.insert(feature_of(kind), kind_per_mm(kind, width_of(kind, 1, settings), settings.layer_height, p));
    }
    FffVerifyOptions {
        bed,
        z_max,
        retract_min_travel: if p.retract_length > 0.0 { p.retract_min_travel } else { f64::MAX },
        flow_first_layer,
        flow,
        filament_area: filament_area(p.filament_diameter),
        max_volumetric: p.max_volumetric,
        relative_tolerance: 1e-9,
        approach_height: approach_z(settings.first_layer_height, p).unwrap_or(f64::NAN),
        wipe_max: if p.retract_length > 0.0 { p.wipe } else { None },
    }
}

/// Absolute Z of the first XY approach: the user's `approach_height`, or first-layer
/// height plus z-hop. Refused when neither is set, and when the height is below the first layer.
pub fn approach_z(first_layer_z: f64, p: &PrintParams) -> Result<f64> {
    let height = match (p.approach_height, p.zhop) {
        (Some(h), _) => h,
        (None, Some(hop)) => first_layer_z + hop,
        (None, None) => return Err(invalid("approach_height is required when zhop is not set")),
    };
    if !(height.is_finite() && height > 0.0) {
        return Err(invalid(format!("approach height must be positive (got {height})")));
    }
    if height + 1e-9 < first_layer_z {
        return Err(invalid(format!("approach height {height} mm is below the first-layer height {first_layer_z} mm")));
    }
    Ok(height)
}

/// Z after the end lift, from the last layer height and the user's end_lift, z-hop, or approach height.
pub fn end_z(last_z: f64, first_layer_z: f64, p: &PrintParams) -> Result<f64> {
    let approach = approach_z(first_layer_z, p)?;
    let lift = p.end_lift.or(p.zhop).unwrap_or(0.0);
    let height = (last_z + lift).max(approach);
    if height + 1e-9 < last_z {
        return Err(invalid("end lift must not lower the nozzle"));
    }
    if (height - last_z).abs() <= 1e-9 {
        return Err(invalid("end_lift is required when zhop is not set and the last layer is already at or above the approach height"));
    }
    Ok(height)
}
