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
//! 6. Wave overhang fronts (see [`crate::wave`]) print with the user's wave values: a fixed
//!    volume per millimetre of path (times the flow multiplier), the wave speed (not slowed for
//!    layer cooling, still capped by the melt-rate limit), the wave fan, and the wave travel
//!    speed between fronts. Each run of fronts is wrapped in `WAVE_OVERHANG_START` /
//!    `WAVE_OVERHANG_END` comments; when the wave nozzle temperature differs from the normal one
//!    it is set without waiting at the start and set back at the end. Before each front piece a
//!    `WAVE_FRONT region=R index=K` comment names its front, for the verifier.

use std::collections::BTreeMap;

use campanion_ir::{
    ClBlock, ClMotion, ClPath, CompensationMode, Event, Feeds, FffVerifyOptions, FffWaveCheck, FffWaveTemp, Heater, MoveRole, Pose, PrintFeature,
    Program, Vec3, wave_park_z,
};

use crate::comb::Comb;
use crate::error::{FffError, Result, invalid};
use crate::extrusion::ExtrusionProgram;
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

/// One step of the overhang slowdown table: a wall segment with at most `overlap` of its bead
/// resting on the layer below prints at no more than `speed`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OverhangSpeed {
    /// Supported fraction of the bead width, 0 to 1.
    pub overlap: f64,
    /// Speed cap, millimetres per second.
    pub speed: f64,
}

/// Support speeds, millimetres per second.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SupportSpeeds {
    pub support: f64,
    pub interface: f64,
}

/// How wave overhang fronts print. Every value is the user's; there are no defaults.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WaveParams {
    /// Plastic per millimetre of front, cubic millimetres (independent of layer height).
    pub flow_mm3_per_mm: f64,
    /// Front speed, millimetres per second.
    pub speed: f64,
    /// Travel speed between fronts, millimetres per second.
    pub travel_speed: f64,
    /// Part fan while printing fronts, fraction of full speed.
    pub fan: f64,
    /// Nozzle target while printing fronts, °C.
    pub nozzle_temp: f64,
    /// Filament millimetres to retract before a wave temperature park, held through the wait
    /// and recovered only after lowering, just before printing resumes. Required, no default.
    pub park_retract: f64,
    /// Optional lift above the layer while waiting, millimetres. When unset, z-hop is used.
    pub park_lift: Option<f64>,
}

/// Comment before each run of wave fronts.
pub const WAVE_START: &str = campanion_ir::WAVE_START_COMMENT;
/// Comment after each run of wave fronts.
pub const WAVE_END: &str = campanion_ir::WAVE_END_COMMENT;
/// Prefix of the comment naming each front piece: `WAVE_FRONT region=R index=K`.
pub const WAVE_FRONT: &str = campanion_ir::WAVE_FRONT_COMMENT;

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
    /// Overhang slowdown table for walls, sorted by `overlap`. Empty: no slowdown.
    pub overhang_speeds: Vec<OverhangSpeed>,
    /// Support speeds; required when the slice has support paths.
    pub support: Option<SupportSpeeds>,
    /// Gap fill speed, millimetres per second; required when the slice has gap fill.
    pub gap_fill_speed: Option<f64>,
    /// Wave overhang values; required when the slice has wave fronts.
    pub wave: Option<WaveParams>,
    /// Relative Z lift after the last extrusion, millimetres. When absent, `zhop` is used;
    /// if both are absent the nozzle is lifted to `approach_height` when that is higher.
    pub end_lift: Option<f64>,
    pub speeds: Speeds,
    pub temps: Temps,
    pub fan: FanPlan,
    pub cooling: Option<Cooling>,
    /// Melt-rate limit, cubic millimetres per second.
    pub max_volumetric: Option<f64>,
    /// Per-type flow, speed, fan and retraction. `None` keeps the shared speeds, the filament
    /// fan schedule, the filament retraction and one flow multiplier (bridges still scale by
    /// [`BridgeParams::flow_ratio`]).
    pub extrusion: Option<ExtrusionProgram>,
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
        PathKind::Support => PrintFeature::Support,
        PathKind::SupportInterface => PrintFeature::SupportInterface,
        PathKind::GapFill => PrintFeature::GapFill,
        PathKind::WaveOverhang => PrintFeature::WaveOverhang,
    }
}

/// Every path kind.
pub const ALL_KINDS: [PathKind; 14] = [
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
    PathKind::Support,
    PathKind::SupportInterface,
    PathKind::GapFill,
    PathKind::WaveOverhang,
];

/// Extrusion width of a kind on a layer.
pub fn width_of(kind: PathKind, layer: usize, s: &SliceSettings) -> f64 {
    match kind {
        // Skirt and brim keep their own width even on layer 0. A legacy job leaves the field
        // unset and they use the first-layer width, which is what those jobs asked for.
        PathKind::Skirt | PathKind::Brim => s.skirt_brim_width.unwrap_or(s.widths.first_layer),
        _ if layer == 0 => s.widths.first_layer,
        PathKind::ExternalPerimeter => s.widths.external_perimeter,
        PathKind::Perimeter => s.widths.perimeter,
        PathKind::Infill => s.widths.infill,
        PathKind::Bridge | PathKind::InternalBridge => s.bridge_line_width.unwrap_or(s.widths.solid),
        PathKind::Solid => s.internal_solid_width.unwrap_or(s.widths.solid),
        PathKind::Bottom => s.widths.solid,
        PathKind::GapFill => s.gap_fill_width.unwrap_or(s.widths.solid),
        PathKind::Top => s.widths.top,
        PathKind::Support => s.support.map_or(s.widths.solid, |sp| sp.line_width),
        PathKind::SupportInterface => s.support_interface_width.unwrap_or_else(|| s.support.map_or(s.widths.solid, |sp| sp.line_width)),
        PathKind::WaveOverhang => s.wave.map_or(s.widths.solid, |w| w.line_width),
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

fn speed_of(kind: PathKind, layer: usize, p: &PrintParams) -> Result<f64> {
    if kind != PathKind::WaveOverhang
        && let Some(e) = p.extrusion
    {
        return Ok(e.for_path(kind, layer)?.speed_mm_s);
    }
    if kind == PathKind::GapFill
        && let Some(speed) = p.gap_fill_speed
    {
        return Ok(speed);
    }
    if layer == 0 {
        return Ok(p.speeds.first_layer);
    }
    Ok(match kind {
        PathKind::ExternalPerimeter => p.speeds.external_perimeter,
        PathKind::Perimeter => p.speeds.perimeter,
        PathKind::Infill => p.speeds.infill,
        PathKind::Solid | PathKind::Bottom => p.speeds.solid,
        PathKind::Top => p.speeds.top,
        PathKind::Skirt | PathKind::Brim => p.speeds.first_layer,
        // Bridge paths need bridge values; build_program refuses them otherwise.
        PathKind::Bridge | PathKind::InternalBridge => p.bridge.map_or(p.speeds.solid, |b| b.speed),
        // Support and gap fill need their speeds; build_program refuses them otherwise.
        PathKind::Support => p.support.map_or(p.speeds.solid, |sp| sp.support),
        PathKind::SupportInterface => p.support.map_or(p.speeds.solid, |sp| sp.interface),
        PathKind::GapFill => p.gap_fill_speed.unwrap_or(p.speeds.solid),
        // Wave fronts need wave values; build_program refuses them otherwise.
        PathKind::WaveOverhang => p.wave.map_or(p.speeds.solid, |w| w.speed),
    })
}

/// Whether a kind is printed with the bridge values.
pub fn is_bridge(kind: PathKind) -> bool {
    matches!(kind, PathKind::Bridge | PathKind::InternalBridge)
}

/// Overhang speed cap for a segment with `fraction` of its bead supported, from the user's table:
/// the first row whose overlap is at or above the fraction. `None` when no row applies.
pub fn overhang_cap(fraction: f64, table: &[OverhangSpeed]) -> Option<f64> {
    table.iter().find(|o| fraction <= o.overlap + 1e-9).map(|o| o.speed)
}

/// Whether a kind keeps its own speed when a layer is slowed for cooling.
fn keeps_speed(kind: PathKind) -> bool {
    is_bridge(kind) || kind == PathKind::WaveOverhang
}

/// Filament per millimetre of a path of `kind`: bridges scale the bead by the bridge flow ratio;
/// wave fronts use the user's volume per millimetre.
fn kind_per_mm(kind: PathKind, width: f64, height: f64, layer: usize, p: &PrintParams) -> Result<f64> {
    if kind == PathKind::WaveOverhang
        && let Some(w) = p.wave
    {
        return Ok(w.flow_mm3_per_mm * p.flow_multiplier / filament_area(p.filament_diameter));
    }
    if let Some(e) = p.extrusion {
        let motion = e.for_path(kind, layer)?;
        return Ok(bead_area(width, motion.layer_height_mm) * motion.flow_ratio * p.flow_multiplier / filament_area(p.filament_diameter));
    }
    let base = filament_per_mm(width, height, p);
    Ok(match (is_bridge(kind), p.bridge) {
        (true, Some(b)) => base * b.flow_ratio,
        _ => base,
    })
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
        let mut prev = -1.0;
        for o in &self.overhang_speeds {
            if !(o.overlap.is_finite() && (0.0..=1.0).contains(&o.overlap)) {
                bad.push(format!("overhang overlap must be between 0 and 1 (got {})", o.overlap));
            }
            if !(o.speed.is_finite() && o.speed > 0.0) {
                bad.push(format!("overhang speed must be positive (got {})", o.speed));
            }
            if o.overlap <= prev {
                bad.push("overhang speed table must list each overlap once, in increasing order".into());
            }
            prev = o.overlap;
        }
        if let Some(sp) = self.support {
            for (n, v) in [("support speed", sp.support), ("support interface speed", sp.interface)] {
                if !(v.is_finite() && v > 0.0) {
                    bad.push(format!("{n} must be positive (got {v})"));
                }
            }
        }
        if let Some(v) = self.gap_fill_speed
            && !(v.is_finite() && v > 0.0)
        {
            bad.push(format!("gap fill speed must be positive (got {v})"));
        }
        if let Some(w) = self.wave {
            for (n, v) in [("wave flow", w.flow_mm3_per_mm), ("wave speed", w.speed), ("wave travel speed", w.travel_speed)] {
                if !(v.is_finite() && v > 0.0) {
                    bad.push(format!("{n} must be positive (got {v})"));
                }
            }
            if !(w.fan.is_finite() && (0.0..=1.0).contains(&w.fan)) {
                bad.push(format!("wave fan must be between 0 and 1 (got {})", w.fan));
            }
            if !(w.nozzle_temp.is_finite() && (0.0..=1000.0).contains(&w.nozzle_temp)) {
                bad.push(format!("wave nozzle temp must be between 0 and 1000 °C (got {})", w.nozzle_temp));
            }
            if !(w.park_retract.is_finite() && w.park_retract > 0.0) {
                bad.push(format!("wave park_retract must be positive (got {})", w.park_retract));
            }
            if let Some(h) = w.park_lift
                && !(h.is_finite() && h > 0.0)
            {
                bad.push(format!("wave park_lift must be positive when set (got {h})"));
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
    /// XY travel speed in use (the wave travel speed between fronts).
    travel_speed: f64,
    /// Filament millimetres still retracted for a wave temperature park. Recovered after
    /// lowering, just before printing resumes.
    parked_retract: Option<f64>,
    /// Retraction length of the path just printed, millimetres of filament.
    retract_length: f64,
    /// Retraction speed of the path just printed, millimetres of filament per second.
    retract_speed: f64,
    /// Last fan fraction written.
    fan: Option<f64>,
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

    fn set_fan(&mut self, fraction: f64) {
        if self.fan != Some(fraction) {
            self.event(Event::Fan { fraction });
            self.fan = Some(fraction);
        }
    }

    fn filament(&mut self, length: f64, role: MoveRole) -> Result<()> {
        let at = self.tip()?;
        self.blocks.push(ClBlock::Motion(ClMotion::Linear {
            to: pose(at[0], at[1], at[2])?,
            feed: self.retract_speed * 60.0,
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
        if let Some(recover) = self.parked_retract {
            // Already retracted and at park Z for a temperature wait: travel in XY at
            // the current Z, lower, then recover. Do not retract or hop again.
            let cur = self.tip()?;
            let from = [cur[0], cur[1]];
            let via = comb.route(from, to).unwrap_or_default();
            let travel_z = cur[2];
            for q in via.iter().chain(std::iter::once(&to)) {
                self.rapid([q[0], q[1], travel_z], self.travel_speed, true, false)?;
            }
            self.rapid([to[0], to[1], z], p.speeds.z, false, true)?;
            self.filament(recover, MoveRole::Plunge)?;
            self.parked_retract = None;
            return Ok(());
        }
        let start = self.tip()?;
        let planned = {
            let from = [start[0], start[1]];
            let mut route = vec![from];
            route.extend(comb.route(from, to).unwrap_or_default());
            route.push(to);
            poly::path_length(&route, false)
        };
        let retract = planned > p.retract_min_travel && self.retract_length > 0.0;
        let trail = self.last_path.take();
        if retract {
            match (p.wipe, trail) {
                (Some(distance), Some((points, closed))) => self.wipe(&points, closed, distance, start[2])?,
                _ => self.filament(-self.retract_length, MoveRole::Retract)?,
            }
        }
        let cur = self.tip()?;
        let from = [cur[0], cur[1]];
        let via = comb.route(from, to).unwrap_or_default();
        let hop = if retract { p.zhop.unwrap_or(0.0) } else { 0.0 };
        let travel_z = z.max(cur[2]) + hop;
        self.rapid([cur[0], cur[1], travel_z], p.speeds.z, false, true)?;
        for q in via.iter().chain(std::iter::once(&to)) {
            self.rapid([q[0], q[1], travel_z], self.travel_speed, true, false)?;
        }
        self.rapid([to[0], to[1], z], p.speeds.z, false, true)?;
        if retract {
            self.filament(self.retract_length, MoveRole::Plunge)?;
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
            _ => return self.filament(-self.retract_length, MoveRole::Retract),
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
            return self.filament(-self.retract_length, MoveRole::Retract);
        }
        let feed = p.speeds.travel.min(total * self.retract_speed / self.retract_length);
        for (q, d) in moves {
            self.blocks.push(ClBlock::Motion(ClMotion::Linear {
                to: pose(q[0], q[1], z)?,
                feed: feed * 60.0,
                role: MoveRole::Retract,
                power: None,
                extrude_mm: Some(-self.retract_length * d / total),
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
        self.set_fan(fraction);
        Ok(())
    }

    fn path(&mut self, path: &PrintPath, layer: usize, z: f64, h: f64, feed_mm_s: f64, comb: &Comb) -> Result<()> {
        let Some(first) = path.points.first().copied() else { return Ok(()) };
        self.travel(first, z, comb)?;
        if self.feature != Some(path.kind) {
            self.event(Event::Feature { feature: feature_of(path.kind) });
            self.feature = Some(path.kind);
        }
        let bead_h = path.bead_height.unwrap_or(h);
        let base_per_mm = kind_per_mm(path.kind, path.width, bead_h, layer, self.p)?;
        let closing = if path.closed { Some(first) } else { None };
        let mut cur = first;
        for (i, q) in path.points.iter().skip(1).copied().chain(closing).enumerate() {
            let length = poly::dist(cur, q);
            if length <= 0.0 {
                continue;
            }
            let overhanging = layer > 0 && path.support.get(i).is_some_and(|f| *f < 1.0 - 1e-6);
            let (per_mm, feed_mm_s) = if overhanging
                && let Some(program) = self.p.extrusion
                && let Some(oh) = program.overhang()
            {
                // Centre line stays the wall centre line. Volume uses the overhang card's width,
                // height and flow. Fan and speed switch for this segment only.
                self.set_fan(oh.fan);
                let per = bead_area(oh.line_width_mm, oh.layer_height_mm) * oh.flow_ratio * self.p.flow_multiplier
                    / filament_area(self.p.filament_diameter);
                let mut feed = oh.speed_mm_s;
                if let Some(limit) = self.p.max_volumetric
                    && per > 0.0
                {
                    feed = feed.min(limit / (per * filament_area(self.p.filament_diameter)));
                }
                (per, feed)
            } else {
                if let Some(program) = self.p.extrusion
                    && path.kind != PathKind::WaveOverhang
                {
                    self.set_fan(program.for_path(path.kind, layer)?.fan);
                }
                let per_mm = match path.widths.get(i) {
                    Some(w) => kind_per_mm(path.kind, *w, bead_h, layer, self.p)?,
                    None => base_per_mm,
                };
                let feed_mm_s = match path.support.get(i).and_then(|f| overhang_cap(*f, &self.p.overhang_speeds)) {
                    Some(cap) => feed_mm_s.min(cap),
                    None => feed_mm_s,
                };
                (per_mm, feed_mm_s)
            };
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
        if path.kind != PathKind::WaveOverhang
            && let Some(program) = self.p.extrusion
        {
            // Retraction happens when the path ends. A wall that contains overhang segments is
            // still one wall path, so it retracts with the wall card, not the overhang card.
            let motion = program.for_path(path.kind, layer)?;
            self.retract_length = motion.retract_length_mm;
            self.retract_speed = motion.retract_speed_mm_s;
        }
        self.last_path = Some((path.points.clone(), path.closed));
        Ok(())
    }

    /// Retract by the wave `park_retract`, lift to the park Z, and wait until `celsius` is
    /// reached (heating or cooling). Stays retracted at park Z; the next travel lowers and
    /// recovers just before printing resumes.
    fn park_and_reach(&mut self, celsius: f64) -> Result<()> {
        let wp = self.p.wave.ok_or_else(|| invalid("wave park values are required to wait for the wave temperature"))?;
        let at = self.tip()?;
        let Some(park) = wave_park_z(at[2], wp.park_lift, self.p.zhop, self.p.approach_height.unwrap_or(f64::NAN)) else {
            return Err(invalid(if wp.park_lift.is_some() || self.p.zhop.is_some() {
                "park_lift or zhop must be a positive height to park while the nozzle waits for the wave temperature"
            } else {
                "park_lift or zhop is required to park while the nozzle waits for the wave temperature when the layer is already at or above approach_height"
            }));
        };
        if self.parked_retract.is_some() {
            return Err(invalid("already parked for a wave temperature wait"));
        }
        // Leave the last path so a later travel does not wipe while retracted for the wait.
        self.last_path = None;
        self.filament(-wp.park_retract, MoveRole::Retract)?;
        self.rapid([at[0], at[1], park], self.p.speeds.z, false, true)?;
        self.event(Event::Heater { heater: Heater::Nozzle, celsius, wait: true, reach: true });
        self.parked_retract = Some(wp.park_retract);
        Ok(())
    }
}

/// Close a run of wave fronts: park and restore the normal nozzle target when it changed, then
/// the end comment.
fn end_wave(b: &mut Builder<'_>, nozzle: f64) -> Result<()> {
    if let Some(wp) = b.p.wave
        && wp.nozzle_temp != nozzle
    {
        b.park_and_reach(nozzle)?;
    }
    b.event(Event::Comment { text: WAVE_END.into() });
    Ok(())
}

fn layer_time(paths: &[PrintPath], p: &PrintParams, speed: &dyn Fn(PathKind, f64) -> Result<f64>) -> Result<f64> {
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
        t += len / speed(path.kind, path.width)?;
        cur = if path.closed { Some(first) } else { path.points.last().copied() };
    }
    Ok(t)
}

/// Build the extruder program.
pub fn build_program(print: &SlicedPrint, p: &PrintParams, name: Option<String>) -> Result<Program> {
    p.validate()?;
    let bridged = print.layers.iter().any(|l| l.paths.iter().any(|path| is_bridge(path.kind)));
    if bridged && p.bridge.is_none() {
        return Err(invalid("the slice has bridges: bridge flow ratio, speed and fan are required"));
    }
    let has = |k: PathKind| print.layers.iter().any(|l| l.paths.iter().any(|path| path.kind == k));
    if (has(PathKind::Support) || has(PathKind::SupportInterface)) && p.support.is_none() {
        return Err(invalid("the slice has supports: support and interface speeds are required"));
    }
    if has(PathKind::GapFill) && p.extrusion.is_none() && p.gap_fill_speed.is_none() {
        return Err(invalid("the slice has gap fill: gap fill speed is required"));
    }
    if has(PathKind::WaveOverhang) && p.wave.is_none() {
        return Err(invalid("the slice has wave overhangs: wave flow, speed, travel speed, fan, nozzle temperature and park_retract are required"));
    }
    let mut b = Builder {
        p,
        blocks: Vec::new(),
        pos: [None; 3],
        feature: None,
        last_path: None,
        travel_speed: p.speeds.travel,
        parked_retract: None,
        retract_length: p.retract_length,
        retract_speed: p.retract_speed,
        fan: None,
    };
    let mut in_wave = false;
    let t = p.temps;
    b.event(Event::Heater { heater: Heater::Bed, celsius: t.bed_first_layer, wait: false, reach: false });
    b.event(Event::Heater { heater: Heater::Nozzle, celsius: t.nozzle_first_layer, wait: false, reach: false });
    b.event(Event::Heater { heater: Heater::Bed, celsius: t.bed_first_layer, wait: true, reach: false });
    b.event(Event::Heater { heater: Heater::Nozzle, celsius: t.nozzle_first_layer, wait: true, reach: false });
    let mut fan_level: Option<f64> = None;
    for layer in &print.layers {
        let index = u32::try_from(layer.index).map_err(|_| invalid("too many layers"))?;
        b.event(Event::Layer { index, z: layer.z });
        if layer.index == 1 {
            if t.nozzle != t.nozzle_first_layer {
                b.event(Event::Heater { heater: Heater::Nozzle, celsius: t.nozzle, wait: false, reach: false });
            }
            if t.bed != t.bed_first_layer {
                b.event(Event::Heater { heater: Heater::Bed, celsius: t.bed, wait: false, reach: false });
            }
        }
        let level = if index < p.fan.from_layer { p.fan.first_layer } else { p.fan.normal };
        // Per-type fans replace the filament schedule. The schedule still runs when no cards are set.
        if p.extrusion.is_none() && fan_level != Some(level) {
            b.set_fan(level);
            fan_level = Some(level);
        }
        let h = layer.height;
        let capped = |kind: PathKind, width: f64, bead: f64| -> Result<f64> {
            let base = speed_of(kind, layer.index, p)?;
            let fil_area = filament_area(p.filament_diameter);
            let per = kind_per_mm(kind, width, bead, layer.index, p)?;
            Ok(match p.max_volumetric {
                Some(limit) if per > 0.0 => base.min(limit / (per * fil_area)),
                _ => base,
            })
        };
        let mut slow = 1.0;
        if let Some(c) = p.cooling {
            let time = layer_time(&layer.paths, p, &|kind, width| capped(kind, width, h))?;
            if time > 0.0 && time < c.min_layer_time {
                slow = time / c.min_layer_time;
            }
        }
        for path in &layer.paths {
            let is_wave = path.kind == PathKind::WaveOverhang;
            if in_wave && !is_wave {
                end_wave(&mut b, t.nozzle)?;
                in_wave = false;
            }
            if is_wave && let Some(wp) = p.wave {
                if in_wave {
                    b.travel_speed = wp.travel_speed;
                } else {
                    b.event(Event::Comment { text: WAVE_START.into() });
                    if wp.nozzle_temp != t.nozzle {
                        b.park_and_reach(wp.nozzle_temp)?;
                    }
                    in_wave = true;
                }
            }
            let bead = path.bead_height.unwrap_or(h);
            let base = capped(path.kind, path.width, bead)?;
            // Bridges and wave fronts keep their own speed: slowing them for cooling would let them sag.
            let mut feed = if keeps_speed(path.kind) { base } else { base * slow };
            if let Some(c) = p.cooling
                && !keeps_speed(path.kind)
            {
                feed = feed.max(c.min_speed.min(base));
            }
            let want_fan = if let Some(program) = p.extrusion {
                if is_wave { p.wave.map(|wp| wp.fan) } else { Some(program.for_path(path.kind, layer.index)?.fan) }
            } else {
                match (is_bridge(path.kind), p.bridge, is_wave, p.wave) {
                    (true, Some(bp), _, _) => Some(bp.fan),
                    (_, _, true, Some(wp)) => Some(wp.fan),
                    _ => Some(level),
                }
            };
            if let Some(want_fan) = want_fan
                && b.fan != Some(want_fan)
            {
                // Switch the fan where the nozzle is about to print the path, after the travel.
                b.fan_before(path, layer.z, &layer.comb, want_fan)?;
                fan_level = Some(want_fan);
            }
            if let Some((region, index)) = path.front {
                // Travel first so the comment sits right before the front's first extrusion.
                if let Some(first) = path.points.first().copied() {
                    b.travel(first, layer.z, &layer.comb)?;
                }
                b.event(Event::Comment { text: format!("{WAVE_FRONT} region={region} index={index}") });
            }
            b.path(path, layer.index, layer.z, h, feed, &layer.comb)?;
            b.travel_speed = p.speeds.travel;
        }
        if in_wave {
            end_wave(&mut b, t.nozzle)?;
            in_wave = false;
        }
    }
    let last = b.tip().map_err(|_| invalid("nothing to print: the slice has no paths"))?;
    if b.retract_length > 0.0 && b.parked_retract.is_none() {
        b.filament(-b.retract_length, MoveRole::Retract)?;
    }
    let first_z = print.layers.first().map_or(last[2], |layer| layer.z);
    let lift_to = end_z(last[2], first_z, p)?;
    b.rapid([last[0], last[1], lift_to], p.speeds.z, false, true)?;
    b.set_fan(0.0);
    b.event(Event::Heater { heater: Heater::Nozzle, celsius: 0.0, wait: false, reach: false });
    b.event(Event::Heater { heater: Heater::Bed, celsius: 0.0, wait: false, reach: false });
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
    let put = |table: &mut BTreeMap<_, _>, kind: PathKind, width: f64, height: f64, layer: usize| {
        if let Ok(per) = kind_per_mm(kind, width, height, layer, p) {
            table.insert(feature_of(kind), per);
        }
    };
    for kind in ALL_KINDS {
        put(&mut flow_first_layer, kind, width_of(kind, 0, settings), settings.first_layer_height, 0);
        let later_h = if kind == PathKind::Infill { settings.infill_height.unwrap_or(settings.layer_height) } else { settings.layer_height };
        put(&mut flow, kind, width_of(kind, 1, settings), later_h, 1);
    }
    let mut flow_range = BTreeMap::new();
    if let Some(g) = settings.gap_fill {
        // Gap fill beads run from the narrowest gap's bead to the solid width.
        let narrow = |h: f64| crate::settings::gap_bead_width(g.min_width, h);
        let end = |w: f64, h: f64, layer: usize| kind_per_mm(PathKind::GapFill, w, h, layer, p).unwrap_or_else(|_| filament_per_mm(w, h, p));
        let layer0 = (
            end(narrow(settings.first_layer_height), settings.first_layer_height, 0),
            end(settings.widths.first_layer, settings.first_layer_height, 0),
        );
        let later = (end(narrow(settings.layer_height), settings.layer_height, 1), end(settings.widths.solid, settings.layer_height, 1));
        flow_range.insert(PrintFeature::GapFill, (layer0, later));
    }
    if let Some(program) = p.extrusion
        && let Some(oh) = program.overhang()
    {
        // A wall segment uses either the wall rate or the overhang rate. The check accepts that span.
        for kind in [PathKind::ExternalPerimeter, PathKind::Perimeter] {
            let feature = feature_of(kind);
            let later_h = settings.layer_height;
            let Ok(wall) = kind_per_mm(kind, width_of(kind, 1, settings), later_h, 1, p) else { continue };
            let wall0 = flow_first_layer.get(&feature).copied().unwrap_or(wall);
            let over = bead_area(oh.line_width_mm, later_h) * oh.flow_ratio * p.flow_multiplier / filament_area(p.filament_diameter);
            let (lo, hi) = (wall.min(over), wall.max(over));
            if hi - lo > 1e-12 {
                flow_range.insert(feature, ((wall0, wall0), (lo, hi)));
            }
        }
    }
    FffVerifyOptions {
        flow_range,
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
        wave: settings.wave.map(|w| {
            let w_ext = settings.widths.external_perimeter;
            FffWaveCheck {
                supported_width: w.supported_width,
                spacing: w.line_spacing,
                line_width: w.line_width,
                // Front 0 lies half a spacing past the supported width from the outline below,
                // whose external wall centre line is half a wall width inside it (more at a
                // corner): a full wall width allows for that.
                seed_reach: w.supported_width + w.line_spacing / 2.0 + w_ext + WAVE_CHECK_TOLERANCE_MM,
                end_margin: 2.0 * w.line_width,
                tolerance: WAVE_CHECK_TOLERANCE_MM,
                temp: p.wave.map(|wp| FffWaveTemp {
                    wave: wp.nozzle_temp,
                    restore: p.temps.nozzle,
                    zhop: p.zhop,
                    approach_height: approach_z(settings.first_layer_height, p).unwrap_or(f64::NAN),
                    park_retract: wp.park_retract,
                    park_lift: wp.park_lift,
                }),
            }
        }),
    }
}

/// Geometry tolerance of the wave checks, millimetres: offset arc chords and loop
/// simplification, with margin. Not machine data.
pub const WAVE_CHECK_TOLERANCE_MM: f64 = 0.02;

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
