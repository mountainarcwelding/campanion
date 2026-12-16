//! `campanion fff <job.fff.json>`: planar FFF slicing to printer G-code.
//!
//! A `campanion-fff/1` job names a model (STL, or STEP through SolidCraft), a machine profile
//! whose head has an `fff` block, a `campanion-filament/1` file, an extruder post and the process
//! values. Nothing has a default: every missing value is listed at once and the job is refused.
//! The program is checked with the deposited-strand rules ([`campanion_ir::verify_fff`]) and the
//! written G-code is read back and compared with the program; any problem refuses the output.

use std::collections::BTreeMap;
use std::ffi::OsString;
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::process::ExitCode;

use campanion_fff::{
    BridgeParams, Bridges, Brim, CardSource, Cooling, ExtrusionType, ExtrusionTypeSet, FanPlan, GapFill, InfillPattern, LegacyBridge, LegacySources,
    OverhangSpeed, PrintParams, Retraction, Seam, Skirt, SliceSettings, SliceWarning, SlicedPrint, Speeds, Support, SupportPattern, SupportSpeeds,
    TYPE_COUNT, Temps, TopFill, TypeCard, Wave, WaveParams, Widths, apply_cards, build_program, migrate_legacy, refuse_unwired_combining,
    resolve_copies, usage_for_job, validate_cards, verify_options,
};
use campanion_ir::{Document, verify_fff};
use campanion_post::{EMode, FffPost, FffSetup, builtin_fff, builtin_fff_ids, compare_fff, load_fff_post, post_fff, read_back_fff};
use serde_json::{Map, Value};

use crate::error::CliError;
use crate::profiles::{self, HeadFff, ProfileStore};

/// Job format tag.
pub const FFF_FORMAT: &str = "campanion-fff/1";
/// Filament format tag.
pub const FILAMENT_FORMAT: &str = "campanion-filament/1";

/// Collects missing and bad values so they are reported together.
#[derive(Default)]
struct Keys {
    missing: Vec<String>,
    bad: Vec<String>,
}

impl Keys {
    fn num(&mut self, map: &Map<String, Value>, key: &str, path: &str) -> Option<f64> {
        match map.get(key) {
            None | Some(Value::Null) => {
                self.missing.push(format!("{path}{key}"));
                None
            }
            Some(v) => match v.as_f64().filter(|n| n.is_finite()) {
                Some(n) => Some(n),
                None => {
                    self.bad.push(format!("{path}{key} must be a number"));
                    None
                }
            },
        }
    }

    fn opt_num(&mut self, map: &Map<String, Value>, key: &str, path: &str) -> Option<f64> {
        if map.get(key).is_none_or(Value::is_null) {
            return None;
        }
        self.num(map, key, path)
    }

    fn whole(&mut self, map: &Map<String, Value>, key: &str, path: &str) -> Option<u32> {
        let n = self.num(map, key, path)?;
        if n >= 0.0 && n.fract() == 0.0 && n <= f64::from(u32::MAX) {
            Some(n as u32)
        } else {
            self.bad.push(format!("{path}{key} must be a whole number"));
            None
        }
    }

    fn text<'a>(&mut self, map: &'a Map<String, Value>, key: &str, path: &str) -> Option<&'a str> {
        match map.get(key) {
            None | Some(Value::Null) => {
                self.missing.push(format!("{path}{key}"));
                None
            }
            Some(v) => match v.as_str().filter(|s| !s.trim().is_empty()) {
                Some(s) => Some(s),
                None => {
                    self.bad.push(format!("{path}{key} must be non-empty text"));
                    None
                }
            },
        }
    }

    fn obj<'a>(&mut self, map: &'a Map<String, Value>, key: &str, path: &str, required: bool) -> Option<&'a Map<String, Value>> {
        match map.get(key) {
            None | Some(Value::Null) => {
                if required {
                    self.missing.push(format!("{path}{key}"));
                }
                None
            }
            Some(v) => match v.as_object() {
                Some(m) => Some(m),
                None => {
                    self.bad.push(format!("{path}{key} must be an object"));
                    None
                }
            },
        }
    }

    fn allow(&mut self, map: &Map<String, Value>, allowed: &[&str], path: &str) {
        for key in map.keys() {
            if !allowed.contains(&key.as_str()) {
                self.bad.push(format!("unknown field {path}{key}"));
            }
        }
    }

    fn finish(self, what: &str) -> Result<(), CliError> {
        let mut parts = Vec::new();
        if !self.missing.is_empty() {
            parts.push(format!("missing (no defaults are used): {}", self.missing.join(", ")));
        }
        if !self.bad.is_empty() {
            parts.push(self.bad.join("; "));
        }
        if parts.is_empty() { Ok(()) } else { Err(CliError::invalid(format!("{what}: {}", parts.join("; ")))) }
    }
}

/// Filament values from a `campanion-filament/1` file, temperatures in °C.
#[derive(Clone, Debug, PartialEq)]
pub struct Filament {
    pub name: String,
    pub diameter: f64,
    pub nozzle_temp: f64,
    pub nozzle_temp_first_layer: f64,
    pub bed_temp: f64,
    pub bed_temp_first_layer: f64,
    pub flow_multiplier: f64,
    pub retract_length: f64,
    pub retract_speed: f64,
    pub fan: FanPlan,
    pub cooling: Option<Cooling>,
    /// Grams per cubic centimetre, for the report.
    pub density: Option<f64>,
}

/// Parse a filament file. Every missing key is listed at once.
pub fn parse_filament(text: &str) -> Result<Filament, CliError> {
    let value: Value = serde_json::from_str(text).map_err(|err| CliError::invalid(format!("filament: {err}")))?;
    let map = value.as_object().ok_or_else(|| CliError::invalid("filament must be a JSON object"))?;
    if map.get("format").and_then(Value::as_str) != Some(FILAMENT_FORMAT) {
        return Err(CliError::invalid(format!("filament: format must be `{FILAMENT_FORMAT}`")));
    }
    let mut k = Keys::default();
    k.allow(
        map,
        &[
            "format",
            "name",
            "note",
            "diameter",
            "temp_unit",
            "nozzle_temp",
            "nozzle_temp_first_layer",
            "bed_temp",
            "bed_temp_first_layer",
            "flow_multiplier",
            "retract",
            "fan",
            "cooling",
            "density",
        ],
        "",
    );
    let name = k.text(map, "name", "").unwrap_or_default().to_string();
    let diameter = k.num(map, "diameter", "");
    let unit = k.text(map, "temp_unit", "");
    let to_c: fn(f64) -> f64 = match unit {
        Some("C") | None => |c| c,
        Some("F") => |f| (f - 32.0) * 5.0 / 9.0,
        Some(other) => {
            k.bad.push(format!("temp_unit must be `C` or `F`, not `{other}`"));
            |c| c
        }
    };
    let temps: Vec<Option<f64>> =
        ["nozzle_temp", "nozzle_temp_first_layer", "bed_temp", "bed_temp_first_layer"].iter().map(|key| k.num(map, key, "").map(to_c)).collect();
    let flow = k.num(map, "flow_multiplier", "");
    let retract = k.obj(map, "retract", "", true);
    let (mut rl, mut rs) = (None, None);
    if let Some(r) = retract {
        k.allow(r, &["length", "speed"], "retract.");
        rl = k.num(r, "length", "retract.");
        rs = k.num(r, "speed", "retract.");
    }
    let fan = k.obj(map, "fan", "", true);
    let (mut f1, mut ff, mut fnm) = (None, None, None);
    if let Some(f) = fan {
        k.allow(f, &["first_layer_percent", "from_layer", "normal_percent"], "fan.");
        f1 = k.num(f, "first_layer_percent", "fan.");
        ff = k.whole(f, "from_layer", "fan.");
        fnm = k.num(f, "normal_percent", "fan.");
    }
    let mut cooling = None;
    if let Some(c) = k.obj(map, "cooling", "", false) {
        k.allow(c, &["min_layer_time", "min_speed"], "cooling.");
        let t = k.num(c, "min_layer_time", "cooling.");
        let s = k.num(c, "min_speed", "cooling.");
        if let (Some(min_layer_time), Some(min_speed)) = (t, s) {
            cooling = Some(Cooling { min_layer_time, min_speed });
        }
    }
    let density = k.opt_num(map, "density", "");
    k.finish("filament")?;
    let get = |v: Option<f64>| v.unwrap_or(f64::NAN);
    let pct = |v: Option<f64>| -> Result<f64, CliError> {
        let v = get(v);
        if (0.0..=100.0).contains(&v) { Ok(v / 100.0) } else { Err(CliError::invalid("filament: fan percentages must be between 0 and 100")) }
    };
    let filament = Filament {
        name,
        diameter: get(diameter),
        nozzle_temp: get(temps.first().copied().flatten()),
        nozzle_temp_first_layer: get(temps.get(1).copied().flatten()),
        bed_temp: get(temps.get(2).copied().flatten()),
        bed_temp_first_layer: get(temps.get(3).copied().flatten()),
        flow_multiplier: get(flow),
        retract_length: get(rl),
        retract_speed: get(rs),
        fan: FanPlan { first_layer: pct(f1)?, from_layer: ff.unwrap_or(0), normal: pct(fnm)? },
        cooling,
        density,
    };
    if !(filament.diameter > 0.0) {
        return Err(CliError::invalid("filament: diameter must be positive"));
    }
    if let Some(d) = density
        && !(d > 0.0)
    {
        return Err(CliError::invalid("filament: density must be positive"));
    }
    Ok(filament)
}

/// Where the model goes on the bed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Placement {
    /// Centre of the model's XY bounds at the centre of the work area.
    BedCenter,
    /// Centre of the model's XY bounds at this point, millimetres.
    At([f64; 2]),
}

/// Process values from the job.
#[derive(Clone, Debug, PartialEq)]
pub struct Process {
    pub settings: SliceSettings,
    pub speeds: Speeds,
    pub retract_min_travel: f64,
    pub zhop: Option<f64>,
    pub approach_height: Option<f64>,
    pub end_lift: Option<f64>,
    pub wipe: Option<f64>,
    pub bridge: Option<BridgeParams>,
    pub support: Option<SupportSpeeds>,
    pub gap_fill_speed: Option<f64>,
    pub overhang_speeds: Vec<OverhangSpeed>,
    pub wave: Option<WaveParams>,
    /// Per-type cards, when the job has `process.extrusion_types`. Resolved in `run_job` after
    /// the filament is loaded, so a legacy migration can copy filament values the file contained.
    pub extrusion_request: Option<ExtrusionRequest>,
}

/// A `process.extrusion_types` block after preset files have been read. Copy links are resolved
/// once the legacy migration, if asked for, has filled the base cards.
#[derive(Clone, Debug, PartialEq)]
pub struct ExtrusionRequest {
    /// Fields written on each card. Blank fields do not erase a copy or a migration.
    pub explicit: [TypeCard; TYPE_COUNT],
    /// Where each card copies from.
    pub source: [CardSource; TYPE_COUNT],
    /// Present only when the key was in the file.
    pub top_thickness_mm: Option<f64>,
    /// Present only when the key was in the file.
    pub bottom_thickness_mm: Option<f64>,
    /// Present only when the key was in the file. Millimetres.
    pub infill_wall_overlap_mm: Option<f64>,
    /// Copy legacy process and filament values that the files actually contain, then apply `explicit`.
    pub migrate: bool,
    /// The top thickness key was present (the value may be 0).
    pub saw_top_thickness: bool,
    /// The bottom thickness key was present (the value may be 0).
    pub saw_bottom_thickness: bool,
    /// The card object was present, even if every field is blank.
    pub present: [bool; TYPE_COUNT],
}

/// A loaded FFF job.
#[derive(Clone, Debug)]
pub struct FffJob {
    pub model: PathBuf,
    pub machine: profiles::JobMachineRef,
    pub filament: PathBuf,
    pub post: Option<String>,
    pub placement: Placement,
    pub process: Process,
    pub name: Option<String>,
}

fn parse_process(map: &Map<String, Value>, k: &mut Keys, base: &Path) -> Option<Process> {
    let p = "process.";
    k.allow(
        map,
        &[
            "layer_height",
            "first_layer_height",
            "line_width",
            "perimeters",
            "top_layers",
            "bottom_layers",
            "infill",
            "speeds",
            "retract_min_travel",
            "seam",
            "seam_seed",
            "seam_point",
            "top_fill",
            "skirt",
            "brim",
            "zhop",
            "approach_height",
            "end_lift",
            "wipe",
            "bridge",
            "support",
            "gap_fill",
            "overhang_speeds",
            "wave",
            "extrusion_types",
        ],
        p,
    );
    let extrusion_request = parse_extrusion_request(map, k, base);
    let typed_only = extrusion_request.as_ref().is_some_and(|r| !r.migrate);
    let forbid_legacy = |k: &mut Keys, key: &str| {
        if typed_only && map.contains_key(key) {
            k.bad.push(format!(
                "process.{key} is set together with process.extrusion_types; remove it, or set extrusion_types.migrate_from_legacy to copy the legacy values"
            ));
        }
    };
    forbid_legacy(k, "layer_height");
    forbid_legacy(k, "first_layer_height");
    forbid_legacy(k, "line_width");
    forbid_legacy(k, "top_layers");
    forbid_legacy(k, "bottom_layers");
    let layer_height = if typed_only { Some(0.2) } else { k.num(map, "layer_height", p) };
    let first_layer_height = if typed_only { Some(0.2) } else { k.num(map, "first_layer_height", p) };
    let w_keys = ["external_perimeter", "perimeter", "infill", "solid", "top", "first_layer"];
    let widths: Option<Vec<Option<f64>>> = if typed_only {
        Some(vec![Some(0.45); 6])
    } else {
        k.obj(map, "line_width", p, true).map(|w| {
            k.allow(w, &w_keys, "process.line_width.");
            w_keys.iter().map(|key| k.num(w, key, "process.line_width.")).collect()
        })
    };
    let perimeters = k.whole(map, "perimeters", p);
    let top_layers = if typed_only { Some(0) } else { k.whole(map, "top_layers", p) };
    let bottom_layers = if typed_only { Some(0) } else { k.whole(map, "bottom_layers", p) };
    let (mut density, mut angle) = (None, None);
    let mut pattern = None;
    let mut infill_anchor = None;
    if let Some(i) = k.obj(map, "infill", p, true) {
        k.allow(i, &["density_percent", "angle_deg", "pattern", "anchor_length"], "process.infill.");
        infill_anchor = k.opt_num(i, "anchor_length", "process.infill.");
        if let Some(a) = infill_anchor
            && !(a.is_finite() && a > 0.0)
        {
            k.bad.push("process.infill.anchor_length must be more than 0 mm".into());
        }
        density = k.num(i, "density_percent", "process.infill.");
        angle = k.num(i, "angle_deg", "process.infill.");
        pattern = match k.text(i, "pattern", "process.infill.") {
            Some("lines") => Some(InfillPattern::Lines),
            Some("grid") => Some(InfillPattern::Grid),
            Some("gyroid") => Some(InfillPattern::Gyroid),
            Some(other) => {
                k.bad.push(format!("process.infill.pattern must be `lines`, `grid` or `gyroid`, not `{other}`"));
                None
            }
            None => None,
        };
    }
    let top_fill = match k.text(map, "top_fill", p) {
        Some("zigzag") => Some(TopFill::Zigzag),
        Some("monotonic") => Some(TopFill::Monotonic),
        Some(other) => {
            k.bad.push(format!("process.top_fill must be `zigzag` or `monotonic`, not `{other}`"));
            None
        }
        None => None,
    };
    let s_keys = ["perimeter", "external_perimeter", "infill", "solid", "top", "first_layer", "travel", "z"];
    let speeds: Option<Vec<Option<f64>>> = if typed_only {
        k.obj(map, "speeds", p, true).map(|s| {
            k.allow(s, &["travel", "z"], "process.speeds.");
            let travel = k.num(s, "travel", "process.speeds.");
            let z = k.num(s, "z", "process.speeds.");
            vec![Some(1.0), Some(1.0), Some(1.0), Some(1.0), Some(1.0), Some(1.0), travel, z]
        })
    } else {
        k.obj(map, "speeds", p, true).map(|s| {
            k.allow(s, &s_keys, "process.speeds.");
            s_keys.iter().map(|key| k.num(s, key, "process.speeds.")).collect()
        })
    };
    let retract_min_travel = k.num(map, "retract_min_travel", p);
    let seam_text = k.text(map, "seam", p);
    let has = |key: &str| map.get(key).is_some_and(|v| !v.is_null());
    if has("seam_seed") && seam_text != Some("random") {
        k.bad.push("process.seam_seed is only used with \"seam\": \"random\"".into());
    }
    if has("seam_point") && seam_text != Some("hint") {
        k.bad.push("process.seam_point is only used with \"seam\": \"hint\"".into());
    }
    let seam = match seam_text {
        Some("aligned") => Some(Seam::Aligned),
        Some("rear") => Some(Seam::Rear),
        Some("nearest") => Some(Seam::Nearest),
        Some("random") => k.whole(map, "seam_seed", p).map(|seed| Seam::Random { seed: u64::from(seed) }),
        Some("hint") => match map.get("seam_point") {
            None | Some(Value::Null) => {
                k.missing.push("process.seam_point (required with \"seam\": \"hint\")".into());
                None
            }
            Some(v) => match v.as_array().map(|a| a.iter().map(Value::as_f64).collect::<Option<Vec<f64>>>()) {
                Some(Some(xy)) if xy.len() == 2 && xy.iter().all(|n| n.is_finite()) => Some(Seam::Hint { point: [xy[0], xy[1]] }),
                _ => {
                    k.bad.push("process.seam_point must be [x, y] in bed millimetres".into());
                    None
                }
            },
        },
        Some(other) => {
            k.bad.push(format!("process.seam must be `aligned`, `rear`, `nearest`, `random` or `hint`, not `{other}`"));
            None
        }
        None => None,
    };
    let mut skirt = None;
    if let Some(s) = k.obj(map, "skirt", p, false) {
        k.allow(s, &["loops", "distance"], "process.skirt.");
        let loops = k.whole(s, "loops", "process.skirt.");
        let distance = k.num(s, "distance", "process.skirt.");
        if let (Some(loops), Some(distance)) = (loops, distance) {
            skirt = Some(Skirt { loops, distance });
        }
    }
    let mut brim = None;
    if let Some(b) = k.obj(map, "brim", p, false) {
        k.allow(b, &["loops"], "process.brim.");
        brim = k.whole(b, "loops", "process.brim.").map(|loops| Brim { loops });
    }
    let zhop = k.opt_num(map, "zhop", p);
    let approach_height = k.opt_num(map, "approach_height", p);
    let end_lift = k.opt_num(map, "end_lift", p);
    let mut wipe = None;
    if let Some(wm) = k.obj(map, "wipe", p, false) {
        k.allow(wm, &["distance"], "process.wipe.");
        wipe = k.num(wm, "distance", "process.wipe.");
        if let Some(d) = wipe
            && !(d.is_finite() && d > 0.0)
        {
            k.bad.push("process.wipe.distance must be a positive number of millimetres".into());
        }
    }
    let mut bridges = None;
    let mut bridge = None;
    if let Some(bm) = k.obj(map, "bridge", p, false) {
        let bp = "process.bridge.";
        if typed_only {
            k.allow(bm, &["internal"], bp);
        } else {
            k.allow(bm, &["internal", "flow_percent", "speed", "fan_percent"], bp);
        }
        let internal = match bm.get("internal") {
            Some(Value::Bool(b)) => Some(*b),
            None | Some(Value::Null) => {
                k.missing.push("process.bridge.internal".into());
                None
            }
            Some(_) => {
                k.bad.push("process.bridge.internal must be true or false".into());
                None
            }
        };
        if typed_only {
            if let Some(internal) = internal {
                bridges = Some(Bridges { internal });
            }
        } else {
            let flow = k.num(bm, "flow_percent", bp);
            let speed = k.num(bm, "speed", bp);
            let fan = k.num(bm, "fan_percent", bp);
            if let Some(f) = flow
                && !(f.is_finite() && f > 0.0)
            {
                k.bad.push("process.bridge.flow_percent must be more than 0".into());
            }
            if let Some(v) = speed
                && !(v.is_finite() && v > 0.0)
            {
                k.bad.push("process.bridge.speed must be more than 0 mm/s".into());
            }
            if let Some(f) = fan
                && !(f.is_finite() && (0.0..=100.0).contains(&f))
            {
                k.bad.push("process.bridge.fan_percent must be between 0 and 100".into());
            }
            if let (Some(internal), Some(flow), Some(speed), Some(fan)) = (internal, flow, speed, fan) {
                bridges = Some(Bridges { internal });
                bridge = Some(BridgeParams { flow_ratio: flow / 100.0, speed, fan: fan / 100.0 });
            }
        }
    }
    let positive = |k: &mut Keys, v: Option<f64>, name: &str| {
        if let Some(v) = v
            && !(v.is_finite() && v > 0.0)
        {
            k.bad.push(format!("{name} must be more than 0"));
        }
    };
    let mut gap_fill = None;
    let mut gap_fill_speed = None;
    if let Some(g) = k.obj(map, "gap_fill", p, false) {
        let gp = "process.gap_fill.";
        if typed_only {
            k.allow(g, &["min_width"], gp);
            let min_width = k.num(g, "min_width", gp);
            positive(k, min_width, "process.gap_fill.min_width");
            if let Some(min_width) = min_width {
                gap_fill = Some(GapFill { min_width });
            }
        } else {
            k.allow(g, &["min_width", "speed"], gp);
            let min_width = k.num(g, "min_width", gp);
            let speed = k.num(g, "speed", gp);
            positive(k, min_width, "process.gap_fill.min_width");
            positive(k, speed, "process.gap_fill.speed");
            if let (Some(min_width), Some(speed)) = (min_width, speed) {
                gap_fill = Some(GapFill { min_width });
                gap_fill_speed = Some(speed);
            }
        }
    }
    let mut support = None;
    let mut support_speeds = None;
    if let Some(sm) = k.obj(map, "support", p, false) {
        let sp = "process.support.";
        let support_keys: &[&str] = if typed_only {
            &["overhang_angle_deg", "pattern", "spacing", "angle_deg", "z_gap", "xy_gap", "interface_layers", "interface_spacing"]
        } else {
            &[
                "overhang_angle_deg",
                "pattern",
                "spacing",
                "angle_deg",
                "line_width",
                "z_gap",
                "xy_gap",
                "interface_layers",
                "interface_spacing",
                "speed",
                "interface_speed",
            ]
        };
        k.allow(sm, support_keys, sp);
        let angle = k.num(sm, "overhang_angle_deg", sp);
        let pattern = match k.text(sm, "pattern", sp) {
            Some("lines") => Some(SupportPattern::Lines),
            Some("grid") => Some(SupportPattern::Grid),
            Some(other) => {
                k.bad.push(format!("process.support.pattern must be `lines` or `grid`, not `{other}`"));
                None
            }
            None => None,
        };
        let spacing = k.num(sm, "spacing", sp);
        let line_angle = k.num(sm, "angle_deg", sp);
        let line_width = if typed_only { Some(0.45) } else { k.num(sm, "line_width", sp) };
        let z_gap = k.num(sm, "z_gap", sp);
        let xy_gap = k.num(sm, "xy_gap", sp);
        let interface_layers = k.whole(sm, "interface_layers", sp);
        let interface_spacing = k.num(sm, "interface_spacing", sp);
        let speed = if typed_only { Some(1.0) } else { k.num(sm, "speed", sp) };
        let interface_speed = if typed_only { Some(1.0) } else { k.num(sm, "interface_speed", sp) };
        for (v, n) in [
            (spacing, "process.support.spacing"),
            (line_width, "process.support.line_width"),
            (interface_spacing, "process.support.interface_spacing"),
            (speed, "process.support.speed"),
            (interface_speed, "process.support.interface_speed"),
        ] {
            positive(k, v, n);
        }
        if let Some(a) = angle
            && !(a > 0.0 && a < 90.0)
        {
            k.bad.push("process.support.overhang_angle_deg must be between 0 and 90 (exclusive)".into());
        }
        for (v, n) in [(z_gap, "process.support.z_gap"), (xy_gap, "process.support.xy_gap")] {
            if let Some(v) = v
                && !(v.is_finite() && v >= 0.0)
            {
                k.bad.push(format!("{n} must be zero or more"));
            }
        }
        if let (
            Some(overhang_angle_deg),
            Some(pattern),
            Some(spacing),
            Some(angle_deg),
            Some(line_width),
            Some(z_gap),
            Some(xy_gap),
            Some(interface_layers),
            Some(interface_spacing),
            Some(speed),
            Some(interface_speed),
        ) = (angle, pattern, spacing, line_angle, line_width, z_gap, xy_gap, interface_layers, interface_spacing, speed, interface_speed)
        {
            support =
                Some(Support { overhang_angle_deg, pattern, spacing, angle_deg, line_width, z_gap, xy_gap, interface_layers, interface_spacing });
            support_speeds = Some(SupportSpeeds { support: speed, interface: interface_speed });
        }
    }
    let mut wave = None;
    let mut wave_params = None;
    if let Some(wm) = k.obj(map, "wave", p, false) {
        // Every key is required: a wave block with a missing value is refused.
        let wp = "process.wave.";
        let keys = [
            "supported_width",
            "line_spacing",
            "line_width",
            "outer_perimeters",
            "perimeter_overlap",
            "min_area",
            "min_new_area",
            "max_fronts",
            "flow_mm3_per_mm",
            "speed",
            "travel_speed",
            "fan_percent",
            "nozzle_temp",
            "park_retract",
            "park_lift",
        ];
        k.allow(wm, &keys, wp);
        let supported_width = k.num(wm, "supported_width", wp);
        let line_spacing = k.num(wm, "line_spacing", wp);
        let line_width = k.num(wm, "line_width", wp);
        let outer_perimeters = k.whole(wm, "outer_perimeters", wp);
        let perimeter_overlap = k.num(wm, "perimeter_overlap", wp);
        let min_area = k.num(wm, "min_area", wp);
        let min_new_area = k.num(wm, "min_new_area", wp);
        let max_fronts = k.whole(wm, "max_fronts", wp);
        let flow = k.num(wm, "flow_mm3_per_mm", wp);
        let speed = k.num(wm, "speed", wp);
        let travel_speed = k.num(wm, "travel_speed", wp);
        let fan = k.num(wm, "fan_percent", wp);
        let nozzle_temp = k.num(wm, "nozzle_temp", wp);
        let park_retract = k.num(wm, "park_retract", wp);
        let park_lift = k.opt_num(wm, "park_lift", wp);
        for (v, n) in [
            (flow, "process.wave.flow_mm3_per_mm"),
            (speed, "process.wave.speed"),
            (travel_speed, "process.wave.travel_speed"),
            (park_retract, "process.wave.park_retract"),
        ] {
            positive(k, v, n);
        }
        if let Some(h) = park_lift
            && !(h.is_finite() && h > 0.0)
        {
            k.bad.push("process.wave.park_lift must be positive when set".into());
        }
        if let Some(f) = fan
            && !(f.is_finite() && (0.0..=100.0).contains(&f))
        {
            k.bad.push("process.wave.fan_percent must be between 0 and 100".into());
        }
        if let (
            Some(supported_width),
            Some(line_spacing),
            Some(line_width),
            Some(outer_perimeters),
            Some(perimeter_overlap),
            Some(min_area),
            Some(min_new_area),
            Some(max_fronts),
        ) = (supported_width, line_spacing, line_width, outer_perimeters, perimeter_overlap, min_area, min_new_area, max_fronts)
        {
            let w = Wave { supported_width, line_spacing, line_width, outer_perimeters, perimeter_overlap, min_area, min_new_area, max_fronts };
            if let Err(err) = w.validate() {
                k.bad.push(format!("process.{err}"));
            }
            wave = Some(w);
        }
        if let (Some(flow_mm3_per_mm), Some(speed), Some(travel_speed), Some(fan), Some(nozzle_temp), Some(park_retract)) =
            (flow, speed, travel_speed, fan, nozzle_temp, park_retract)
        {
            wave_params = Some(WaveParams { flow_mm3_per_mm, speed, travel_speed, fan: fan / 100.0, nozzle_temp, park_retract, park_lift });
        }
    }
    let mut overhang_speeds = Vec::new();
    match map.get("overhang_speeds") {
        None | Some(Value::Null) => {}
        Some(Value::Array(rows)) if !rows.is_empty() => {
            for (i, row) in rows.iter().enumerate() {
                let rp = format!("process.overhang_speeds[{i}].");
                let Some(r) = row.as_object() else {
                    k.bad.push(format!("process.overhang_speeds[{i}] must be an object"));
                    continue;
                };
                k.allow(r, &["overlap_percent", "speed"], &rp);
                let overlap = k.num(r, "overlap_percent", &rp);
                let speed = k.num(r, "speed", &rp);
                if let Some(o) = overlap
                    && !(o.is_finite() && (0.0..=100.0).contains(&o))
                {
                    k.bad.push(format!("{rp}overlap_percent must be between 0 and 100"));
                }
                positive(k, speed, &format!("{rp}speed"));
                if let (Some(o), Some(speed)) = (overlap, speed) {
                    overhang_speeds.push(OverhangSpeed { overlap: o / 100.0, speed });
                }
            }
            if overhang_speeds.windows(2).any(|w| w[1].overlap <= w[0].overlap) {
                k.bad.push("process.overhang_speeds must list overlap_percent in increasing order, each once".into());
            }
        }
        Some(_) => k.bad.push("process.overhang_speeds must be a non-empty list of {overlap_percent, speed}".into()),
    }
    if approach_height.is_none() && zhop.is_none() {
        k.missing.push("process.approach_height (required when zhop is not set)".into());
    }
    let w = widths?;
    let s = speeds?;
    let all = |v: &[Option<f64>]| -> Option<Vec<f64>> { v.iter().copied().collect() };
    let w = all(&w)?;
    let s = all(&s)?;
    let [external_perimeter, perimeter, infill, solid, top, first_layer] = <[f64; 6]>::try_from(w).ok()?;
    let speed = <[f64; 8]>::try_from(s).ok()?;
    Some(Process {
        settings: SliceSettings {
            layer_height: layer_height?,
            first_layer_height: first_layer_height?,
            widths: Widths { external_perimeter, perimeter, infill, solid, top, first_layer },
            perimeters: perimeters?,
            top_layers: top_layers?,
            bottom_layers: bottom_layers?,
            infill_density: density? / 100.0,
            infill_angle_deg: angle?,
            skirt,
            brim,
            seam: seam?,
            infill_pattern: pattern?,
            top_fill: top_fill?,
            bridges,
            infill_anchor,
            gap_fill,
            support,
            measure_overhangs: !overhang_speeds.is_empty(),
            wave,
            infill_wall_overlap_mm: None,
            infill_height: None,
            bridge_line_width: None,
            internal_solid_width: None,
            gap_fill_width: None,
            skirt_brim_width: None,
            support_interface_width: None,
        },
        speeds: Speeds {
            perimeter: speed[0],
            external_perimeter: speed[1],
            infill: speed[2],
            solid: speed[3],
            top: speed[4],
            first_layer: speed[5],
            travel: speed[6],
            z: speed[7],
        },
        retract_min_travel: retract_min_travel?,
        zhop,
        approach_height,
        end_lift,
        wipe,
        bridge,
        support: support_speeds,
        gap_fill_speed,
        overhang_speeds,
        wave: wave_params,
        extrusion_request,
    })
}

fn parse_extrusion_request(map: &Map<String, Value>, k: &mut Keys, base: &Path) -> Option<ExtrusionRequest> {
    let obj = k.obj(map, "extrusion_types", "process.", false)?;
    k.allow(
        obj,
        &[
            "migrate_from_legacy",
            "top_thickness_mm",
            "bottom_thickness_mm",
            "infill_wall_overlap_mm",
            "outer_wall",
            "inner_wall",
            "infill",
            "top",
            "bottom",
            "bridge",
            "overhang",
            "support",
            "support_interface",
            "first_layer",
            "gap_fill",
            "internal_solid_infill",
            "skirt_brim",
        ],
        "process.extrusion_types.",
    );
    let migrate = match obj.get("migrate_from_legacy") {
        None | Some(Value::Null) => false,
        Some(Value::Bool(v)) => *v,
        Some(_) => {
            k.bad.push("process.extrusion_types.migrate_from_legacy must be true or false".into());
            false
        }
    };
    let mut explicit = [TypeCard::blank(); TYPE_COUNT];
    let mut source = [CardSource::Own; TYPE_COUNT];
    let mut present = [false; TYPE_COUNT];
    for kind in ExtrusionType::ALL {
        let path = format!("process.extrusion_types.{}.", kind.key());
        let Some(card) = k.obj(obj, kind.key(), "process.extrusion_types.", false) else { continue };
        present[kind.index()] = true;
        let (fields, src) = parse_type_card(card, k, &path, base);
        explicit[kind.index()] = fields;
        source[kind.index()] = src;
    }
    let thickness = |key: &str, k: &mut Keys| -> (bool, Option<f64>) {
        let saw = obj.contains_key(key);
        if !saw {
            if !migrate {
                k.missing.push(format!("process.extrusion_types.{key}"));
            }
            return (false, None);
        }
        match obj.get(key) {
            Some(Value::Null) => {
                k.bad.push(format!("process.extrusion_types.{key} is null; a blank value is not used as 0 or any other number"));
                (true, None)
            }
            _ => (true, k.num(obj, key, "process.extrusion_types.")),
        }
    };
    let (saw_top_thickness, top_thickness_mm) = thickness("top_thickness_mm", k);
    let (saw_bottom_thickness, bottom_thickness_mm) = thickness("bottom_thickness_mm", k);
    let infill_wall_overlap_mm = if obj.contains_key("infill_wall_overlap_mm") {
        match obj.get("infill_wall_overlap_mm") {
            Some(Value::Null) => {
                k.bad.push("process.extrusion_types.infill_wall_overlap_mm is null; a blank value is not used as 0 or any other number".into());
                None
            }
            _ => k.num(obj, "infill_wall_overlap_mm", "process.extrusion_types."),
        }
    } else {
        None
    };
    Some(ExtrusionRequest {
        explicit,
        source,
        top_thickness_mm,
        bottom_thickness_mm,
        infill_wall_overlap_mm,
        migrate,
        saw_top_thickness,
        saw_bottom_thickness,
        present,
    })
}

fn parse_type_card(map: &Map<String, Value>, k: &mut Keys, path: &str, base: &Path) -> (TypeCard, CardSource) {
    k.allow(
        map,
        &["copy_from", "copy_from_preset", "layer_height_mm", "flow_percent", "speed_mm_s", "line_width_mm", "fan_percent", "retraction"],
        path,
    );
    let copy_from = map.get("copy_from").and_then(Value::as_str);
    let preset_path = map.get("copy_from_preset").and_then(Value::as_str);
    if copy_from.is_some() && preset_path.is_some() {
        k.bad.push(format!("{path}copy_from and copy_from_preset cannot both be set"));
    }
    if map.contains_key("copy_from") && copy_from.is_none() {
        k.bad.push(format!("{path}copy_from must be an extrusion type name"));
    }
    if map.contains_key("copy_from_preset") && preset_path.is_none() {
        k.bad.push(format!("{path}copy_from_preset must be a path"));
    }
    let mut fields = TypeCard::blank();
    let num = |k: &mut Keys, key: &str| -> Option<f64> {
        if !map.contains_key(key) {
            return None;
        }
        k.num(map, key, path)
    };
    fields.layer_height_mm = num(k, "layer_height_mm");
    fields.flow_percent = num(k, "flow_percent");
    fields.speed_mm_s = num(k, "speed_mm_s");
    fields.line_width_mm = num(k, "line_width_mm");
    fields.fan_percent = num(k, "fan_percent");
    if let Some(r) = k.obj(map, "retraction", path, false) {
        k.allow(r, &["length_mm", "speed_mm_s"], &format!("{path}retraction."));
        let mut one = |key: &str| if r.contains_key(key) { k.num(r, key, &format!("{path}retraction.")) } else { None };
        fields.retraction = Retraction { length_mm: one("length_mm"), speed_mm_s: one("speed_mm_s") };
    }
    let source = if let Some(name) = copy_from {
        match ExtrusionType::from_key(name) {
            Some(kind) => CardSource::Type(kind),
            None => {
                k.bad.push(format!("{path}copy_from `{name}` is not an extrusion type"));
                CardSource::Own
            }
        }
    } else if let Some(rel) = preset_path {
        match read_type_preset(&base.join(rel)) {
            Ok(card) => CardSource::Preset(card),
            Err(err) => {
                k.bad.push(format!("{path}copy_from_preset: {err}"));
                CardSource::Own
            }
        }
    } else {
        CardSource::Own
    };
    (fields, source)
}

/// A user-saved `campanion-fff-type/1` file. Omitted keys stay blank. No number is filled in.
fn read_type_preset(path: &Path) -> Result<TypeCard, String> {
    let text = std::fs::read_to_string(path).map_err(|err| format!("{}: {err}", path.display()))?;
    let value: Value = serde_json::from_str(&text).map_err(|err| format!("{}: {err}", path.display()))?;
    let map = value.as_object().ok_or_else(|| format!("{}: preset must be a JSON object", path.display()))?;
    if map.get("format").and_then(Value::as_str) != Some("campanion-fff-type/1") {
        return Err(format!("{}: format must be `campanion-fff-type/1`", path.display()));
    }
    for key in map.keys() {
        if !["format", "name", "note", "layer_height_mm", "flow_percent", "speed_mm_s", "line_width_mm", "fan_percent", "retraction"]
            .contains(&key.as_str())
        {
            return Err(format!("{}: unknown field {key}", path.display()));
        }
    }
    let num = |key: &str| -> Result<Option<f64>, String> {
        match map.get(key) {
            None | Some(Value::Null) => Ok(None),
            Some(v) => v.as_f64().filter(|n| n.is_finite()).map(Some).ok_or_else(|| format!("{}: {key} must be a number", path.display())),
        }
    };
    let mut retraction = Retraction::blank();
    if let Some(r) = map.get("retraction") {
        let r = r.as_object().ok_or_else(|| format!("{}: retraction must be an object", path.display()))?;
        for key in r.keys() {
            if key != "length_mm" && key != "speed_mm_s" {
                return Err(format!("{}: retraction: unknown field {key}", path.display()));
            }
        }
        let one = |key: &str| -> Result<Option<f64>, String> {
            match r.get(key) {
                None | Some(Value::Null) => Ok(None),
                Some(v) => {
                    v.as_f64().filter(|n| n.is_finite()).map(Some).ok_or_else(|| format!("{}: retraction.{key} must be a number", path.display()))
                }
            }
        };
        retraction.length_mm = one("length_mm")?;
        retraction.speed_mm_s = one("speed_mm_s")?;
    }
    Ok(TypeCard {
        layer_height_mm: num("layer_height_mm")?,
        flow_percent: num("flow_percent")?,
        speed_mm_s: num("speed_mm_s")?,
        line_width_mm: num("line_width_mm")?,
        fan_percent: num("fan_percent")?,
        retraction,
    })
}

/// Whether `text` is an FFF job (used by `campanion run`).
pub fn is_fff_job(text: &str) -> bool {
    serde_json::from_str::<Value>(text).ok().and_then(|v| v.get("format").and_then(Value::as_str).map(|f| f == FFF_FORMAT)).unwrap_or(false)
}

/// Parse an FFF job. Relative paths are resolved against `base`.
pub fn parse_job(text: &str, base: &Path) -> Result<FffJob, CliError> {
    let value: Value = serde_json::from_str(text).map_err(|err| CliError::invalid(format!("job: {err}")))?;
    let map = value.as_object().ok_or_else(|| CliError::invalid("job must be a JSON object"))?;
    if map.get("format").and_then(Value::as_str) != Some(FFF_FORMAT) {
        return Err(CliError::invalid(format!("job: format must be `{FFF_FORMAT}`")));
    }
    let mut k = Keys::default();
    k.allow(map, &["format", "name", "note", "model", "machine", "filament", "post", "placement", "process"], "");
    let model = k.text(map, "model", "").map(|m| base.join(m));
    let filament = k.text(map, "filament", "").map(|m| base.join(m));
    let post = map.get("post").and_then(Value::as_str).map(str::to_string);
    let name = map.get("name").and_then(Value::as_str).map(str::to_string);
    let machine = match map.get("machine") {
        Some(v) => match profiles::parse_job_machine_ref(v) {
            Ok(mut r) => {
                if let Some(path) = &r.path {
                    r.path = Some(base.join(path));
                }
                Some(r)
            }
            Err(err) => {
                k.bad.push(format!("machine: {err}"));
                None
            }
        },
        None => {
            k.missing.push("machine (an FFF job needs a machine profile with an extruder head)".into());
            None
        }
    };
    let placement = match k.obj(map, "placement", "", true) {
        Some(p) => {
            k.allow(p, &["bed_center", "x", "y"], "placement.");
            if p.get("bed_center").and_then(Value::as_bool) == Some(true) {
                if p.contains_key("x") || p.contains_key("y") {
                    k.bad.push("placement: give bed_center or x and y, not both".into());
                }
                Some(Placement::BedCenter)
            } else {
                let x = k.num(p, "x", "placement.");
                let y = k.num(p, "y", "placement.");
                x.zip(y).map(|(x, y)| Placement::At([x, y]))
            }
        }
        None => None,
    };
    let process = match k.obj(map, "process", "", true) {
        Some(p) => parse_process(p, &mut k, base),
        None => None,
    };
    k.finish("job")?;
    match (model, machine, filament, placement, process) {
        (Some(model), Some(machine), Some(filament), Some(placement), Some(process)) => {
            Ok(FffJob { model, machine, filament, post, placement, process, name })
        }
        _ => Err(CliError::invalid("job: incomplete")),
    }
}

/// Everything produced by an FFF job.
pub struct FffOutput {
    pub print: SlicedPrint,
    pub document: Document,
    pub gcode: String,
    pub report: String,
    pub warnings: Vec<String>,
}

fn fmt_num(v: f64) -> String {
    let mut t = format!("{v:.3}");
    while t.ends_with('0') {
        t.pop();
    }
    if t.ends_with('.') {
        t.pop();
    }
    t
}

fn load_post(spec: &str, base: &Path) -> Result<FffPost, CliError> {
    if let Some(post) = builtin_fff(spec) {
        return Ok(post);
    }
    let path = base.join(spec);
    if path.is_file() {
        let text = crate::job::read_text(&path)?;
        return load_fff_post(&text).map_err(|err| CliError::invalid(format!("post {}: {err}", path.display())));
    }
    Err(CliError::invalid(format!("`{spec}` is not an extruder post; built-in extruder posts: {}", builtin_fff_ids().join(", "))))
}

fn load_mesh(path: &Path) -> Result<campanion_mesh::Mesh, CliError> {
    let ext = path.extension().and_then(|e| e.to_str()).map(str::to_ascii_lowercase);
    let bytes = match ext.as_deref() {
        Some("step" | "stp") => {
            let cli = crate::step::find_cli().ok_or_else(crate::step::missing_cli_error)?;
            crate::step::step_to_stl(&cli, path)?
        }
        _ => crate::run::read_bytes(path)?,
    };
    campanion_mesh::parse_stl(&bytes).map_err(|err| CliError::run(format!("{}: STL: {err}", path.display())))
}

fn legacy_sources(job: &FffJob, filament: &Filament) -> LegacySources {
    let s = &job.process.settings;
    let speed = job.process.speeds;
    LegacySources {
        layer_height: Some(s.layer_height),
        first_layer_height: Some(s.first_layer_height),
        external_perimeter_width: Some(s.widths.external_perimeter),
        perimeter_width: Some(s.widths.perimeter),
        infill_width: Some(s.widths.infill),
        solid_width: Some(s.widths.solid),
        top_width: Some(s.widths.top),
        first_layer_width: Some(s.widths.first_layer),
        perimeter_speed: Some(speed.perimeter),
        external_perimeter_speed: Some(speed.external_perimeter),
        infill_speed: Some(speed.infill),
        solid_speed: Some(speed.solid),
        top_speed: Some(speed.top),
        first_layer_speed: Some(speed.first_layer),
        retract_length: Some(filament.retract_length),
        retract_speed: Some(filament.retract_speed),
        fan_first_layer_percent: Some(filament.fan.first_layer * 100.0),
        fan_normal_percent: Some(filament.fan.normal * 100.0),
        bridge: job.process.bridge.map(|b| LegacyBridge { flow_percent: b.flow_ratio * 100.0, speed: b.speed, fan_percent: b.fan * 100.0 }),
        support_line_width: s.support.map(|sp| sp.line_width),
        support_speed: job.process.support.map(|sp| sp.support),
        support_interface_speed: job.process.support.map(|sp| sp.interface),
        top_layers: Some(s.top_layers),
        bottom_layers: Some(s.bottom_layers),
        has_overhang_table: !job.process.overhang_speeds.is_empty(),
        gap_fill_speed: job.process.gap_fill_speed,
        has_gap_fill: job.process.settings.gap_fill.is_some(),
        has_skirt_or_brim: job.process.settings.skirt.is_some() || job.process.settings.brim.is_some(),
    }
}

/// Resolve per-type cards onto a copy of the process. Legacy jobs (no `extrusion_types`) are returned unchanged.
fn prepare_extrusion(
    job: &FffJob,
    filament: &Filament,
    nozzle_max_layer_height_mm: Option<f64>,
) -> Result<(SliceSettings, Speeds, Option<BridgeParams>, Option<SupportSpeeds>, Option<campanion_fff::ExtrusionProgram>, Vec<String>), CliError> {
    let Some(req) = &job.process.extrusion_request else {
        return Ok((job.process.settings.clone(), job.process.speeds, job.process.bridge, job.process.support, None, Vec::new()));
    };
    if req.present[ExtrusionType::Overhang.index()] && !job.process.overhang_speeds.is_empty() {
        return Err(CliError::invalid(
            "process.overhang_speeds and process.extrusion_types.overhang are both set; use one. The table is not copied onto the overhang card",
        ));
    }
    let mut base = if req.migrate {
        migrate_legacy(&legacy_sources(job, filament)).map_err(|err| CliError::invalid(err.to_string()))?
    } else {
        ExtrusionTypeSet::blank()
    };
    if req.saw_top_thickness {
        base.top_thickness_mm = req.top_thickness_mm;
    }
    if req.saw_bottom_thickness {
        base.bottom_thickness_mm = req.bottom_thickness_mm;
    }
    if req.infill_wall_overlap_mm.is_some() {
        base.infill_wall_overlap_mm = req.infill_wall_overlap_mm;
    }
    let set = resolve_copies(&base, &req.explicit, &req.source).map_err(|err| CliError::invalid(err.to_string()))?;
    let top_prints = set.top_thickness_mm.is_some_and(|t| t > 0.0);
    let bottom_prints = set.bottom_thickness_mm.is_some_and(|t| t > 0.0);
    let usage = usage_for_job(
        job.process.settings.perimeters,
        job.process.settings.infill_density > 0.0,
        top_prints,
        bottom_prints,
        job.process.settings.bridges.is_some(),
        job.process.settings.support.is_some(),
        req.present[ExtrusionType::Overhang.index()],
        job.process.settings.gap_fill.is_some(),
        top_prints || bottom_prints,
        job.process.settings.support.is_some_and(|sp| sp.interface_layers > 0),
        job.process.settings.skirt.is_some() || job.process.settings.brim.is_some(),
    );
    validate_cards(&set, &usage, nozzle_max_layer_height_mm).map_err(|err| CliError::invalid(err.to_string()))?;
    refuse_unwired_combining(&set, &usage).map_err(|err| CliError::invalid(err.to_string()))?;
    let applied = apply_cards(&set, &usage).map_err(|err| CliError::invalid(err.to_string()))?;
    let mut settings = job.process.settings.clone();
    settings.layer_height = applied.layer_height;
    settings.first_layer_height = applied.first_layer_height;
    settings.widths = applied.widths;
    settings.top_layers = applied.top_layers;
    settings.bottom_layers = applied.bottom_layers;
    settings.infill_height = applied.infill_height;
    settings.infill_wall_overlap_mm = applied.infill_wall_overlap_mm;
    settings.bridge_line_width = applied.bridge_line_width;
    settings.internal_solid_width = applied.internal_solid_width;
    settings.gap_fill_width = applied.gap_fill_width;
    settings.skirt_brim_width = applied.skirt_brim_width;
    settings.support_interface_width = applied.support_interface_width;
    settings.measure_overhangs = !job.process.overhang_speeds.is_empty() || req.present[ExtrusionType::Overhang.index()];
    if let Some(width) = applied.support_line_width
        && let Some(support) = settings.support.as_mut()
    {
        support.line_width = width;
    }
    let mut speeds = job.process.speeds;
    speeds.external_perimeter = applied.external_perimeter_speed;
    speeds.perimeter = applied.perimeter_speed;
    speeds.infill = applied.infill_speed;
    speeds.solid = applied.solid_speed;
    speeds.top = applied.top_speed;
    speeds.first_layer = applied.first_layer_speed;
    let bridge = applied.bridge.or(job.process.bridge);
    let support_speeds = match (applied.support_speed, applied.support_interface_speed) {
        (None, None) => job.process.support,
        // A missing side is a type that does not print. The struct still needs a number there;
        // extrusion uses the card, and a path of the missing type is refused.
        (Some(support), Some(interface)) => Some(SupportSpeeds { support, interface }),
        (Some(support), None) => Some(SupportSpeeds { support, interface: support }),
        (None, Some(interface)) => Some(SupportSpeeds { support: interface, interface }),
    };
    let mut warnings = vec![
        "filament fan is not used; each extrusion type sets its own fan_percent".to_string(),
        "filament retraction is not used for printing moves; each extrusion type sets its own retraction".to_string(),
    ];
    if filament.fan.from_layer > 1 {
        warnings.push(format!("filament fan.from_layer is {}; per-type fans do not keep that layer schedule", filament.fan.from_layer));
    }
    Ok((settings, speeds, bridge, support_speeds, Some(applied.program), warnings))
}

/// Run an FFF job end to end. `base` resolves relative paths.
pub fn run_job(job: &FffJob, base: &Path, store: &ProfileStore) -> Result<FffOutput, CliError> {
    let machine = profiles::load_job_ref(&job.machine, store)?;
    let head = profiles::selected_head(&machine, &job.machine)?;
    let fff: &HeadFff = head.fff.as_ref().ok_or_else(|| {
        CliError::invalid(format!(
            "machine `{}` head `{}` has no `fff` block (nozzle_diameter, filament_diameter, e_mode, start_gcode, end_gcode)",
            machine.name, head.id
        ))
    })?;
    let area = machine
        .work_area
        .ok_or_else(|| CliError::invalid(format!("machine `{}` needs work_area x_min, x_max, y_min, y_max and z_max for FFF", machine.name)))?;
    let mut missing = Vec::new();
    let mut pick = |name: &str, v: Option<f64>| {
        if v.is_none() {
            missing.push(format!("work_area.{name}"));
        }
        v.unwrap_or(f64::NAN)
    };
    let bed = [pick("x_min", area.x_min), pick("x_max", area.x_max), pick("y_min", area.y_min), pick("y_max", area.y_max)];
    let z_max = pick("z_max", area.z_max);
    if !missing.is_empty() {
        return Err(CliError::invalid(format!("machine `{}`: FFF needs {}", machine.name, missing.join(", "))));
    }
    let filament =
        parse_filament(&crate::job::read_text(&job.filament)?).map_err(|err| CliError::invalid(format!("{}: {err}", job.filament.display())))?;
    if (filament.diameter - fff.filament_diameter).abs() > 1e-6 {
        return Err(CliError::invalid(format!(
            "filament `{}` is {} mm but head `{}` takes {} mm filament",
            filament.name,
            fmt_num(filament.diameter),
            head.id,
            fmt_num(fff.filament_diameter)
        )));
    }
    let post_spec = job.post.clone().or_else(|| profiles::effective_post(&machine, head)).ok_or_else(|| {
        CliError::invalid(format!("no extruder post: set `post` in the job or on the head (built-in: {})", builtin_fff_ids().join(", ")))
    })?;
    let post = load_post(&post_spec, base)?;
    let mesh = load_mesh(&job.model)?;
    let bounds = mesh.bounds().map_err(|err| CliError::run(format!("mesh: {err}")))?;
    let (min, max) = (bounds.min(), bounds.max());
    let target = match job.placement {
        Placement::BedCenter => [(bed[0] + bed[1]) / 2.0, (bed[2] + bed[3]) / 2.0],
        Placement::At(p) => p,
    };
    let shift = [target[0] - (min.x + max.x) / 2.0, target[1] - (min.y + max.y) / 2.0];
    let (settings, speeds, bridge, support_speeds, extrusion, mut warnings) = prepare_extrusion(job, &filament, fff.max_layer_height)?;
    let settings = &settings;
    let w = settings.widths;
    for (name, width) in [
        ("external_perimeter", w.external_perimeter),
        ("perimeter", w.perimeter),
        ("infill", w.infill),
        ("solid", w.solid),
        ("top", w.top),
        ("first_layer", w.first_layer),
    ] {
        if width < fff.nozzle_diameter {
            warnings.push(format!("line_width.{name} {} mm is narrower than the {} mm nozzle", fmt_num(width), fmt_num(fff.nozzle_diameter)));
        }
    }
    if settings.layer_height > fff.nozzle_diameter || settings.first_layer_height > fff.nozzle_diameter {
        warnings.push(format!("a layer height is larger than the {} mm nozzle", fmt_num(fff.nozzle_diameter)));
    }
    let print = campanion_fff::slice(&mesh, settings, shift).map_err(|err| CliError::run(format!("slice: {err}")))?;
    warnings.extend(print.warnings.iter().map(SliceWarning::to_string));
    let params = PrintParams {
        filament_diameter: filament.diameter,
        flow_multiplier: filament.flow_multiplier,
        retract_length: extrusion
            .map(|program| {
                program.enabled.iter().zip(program.motion.iter()).filter(|(on, _)| **on).map(|(_, m)| m.retract_length_mm).fold(0.0, f64::max)
            })
            .unwrap_or(filament.retract_length),
        retract_speed: extrusion
            .and_then(|program| program.enabled.iter().zip(program.motion.iter()).find(|(on, _)| **on).map(|(_, m)| m.retract_speed_mm_s))
            .unwrap_or(filament.retract_speed),
        retract_min_travel: job.process.retract_min_travel,
        zhop: job.process.zhop,
        approach_height: job.process.approach_height,
        end_lift: job.process.end_lift,
        wipe: job.process.wipe,
        bridge,
        overhang_speeds: job.process.overhang_speeds.clone(),
        support: support_speeds,
        gap_fill_speed: job.process.gap_fill_speed,
        wave: job.process.wave,
        speeds,
        temps: Temps {
            nozzle: filament.nozzle_temp,
            nozzle_first_layer: filament.nozzle_temp_first_layer,
            bed: filament.bed_temp,
            bed_first_layer: filament.bed_temp_first_layer,
        },
        fan: filament.fan,
        cooling: filament.cooling,
        max_volumetric: fff.max_volumetric_speed,
        extrusion,
    };
    let program = build_program(&print, &params, job.name.clone()).map_err(|err| CliError::invalid(format!("program: {err}")))?;
    let options = verify_options(settings, &params, bed, z_max);
    let report = verify_fff(&program, &options);
    if !report.issues.is_empty() {
        let shown: Vec<String> = report.issues.iter().take(10).map(ToString::to_string).collect();
        return Err(CliError::run(format!(
            "the FFF checks failed ({} issue(s)); no G-code was written:\n  {}",
            report.issues.len(),
            shown.join("\n  ")
        )));
    }
    let mut placeholders = BTreeMap::new();
    for (key, v) in [
        ("nozzle_temp", filament.nozzle_temp),
        ("nozzle_temp_first_layer", filament.nozzle_temp_first_layer),
        ("bed_temp", filament.bed_temp),
        ("bed_temp_first_layer", filament.bed_temp_first_layer),
        ("nozzle_diameter", fff.nozzle_diameter),
        ("filament_diameter", fff.filament_diameter),
        ("layer_height", settings.layer_height),
        ("first_layer_height", settings.first_layer_height),
        ("max_layer_z", print.layers.last().map_or(0.0, |l| l.z)),
    ] {
        placeholders.insert(key.to_string(), fmt_num(v));
    }
    if !fff.start_gcode.iter().any(|l| l.trim_start().to_ascii_uppercase().starts_with("G28")) {
        warnings.push("the head's start_gcode has no G28: the printer must already be homed before this program moves".into());
    }
    let header = vec![
        format!("generated by CAMpanion {} (campanion fff); not yet proven on a printer, check before printing", env!("CARGO_PKG_VERSION")),
        format!("machine: {} head: {} filament: {}", machine.name, head.id, filament.name),
    ];
    let setup = FffSetup {
        e_mode: if fff.e_mode == "relative" { EMode::Relative } else { EMode::Absolute },
        start_gcode: fff.start_gcode.clone(),
        end_gcode: fff.end_gcode.clone(),
        nozzle_diameter: Some(fff.nozzle_diameter),
        printer_model: fff.printer_model.clone(),
        placeholders,
        header,
    };
    let gcode = post_fff(&program, &post, &setup).map_err(|err| CliError::run(format!("post {}: {err}", post.id)))?;
    let moves = read_back_fff(&gcode).map_err(|err| CliError::run(format!("read-back: {err}")))?;
    let matched = compare_fff(&program, &moves, &post).map_err(|err| CliError::run(format!("read-back: {err}")))?;
    let document = Document::new(program)?;
    let volume = report.filament_mm * campanion_fff::filament_area(filament.diameter);
    let mut text = String::new();
    text.push_str(&format!("layers: {}\n", report.layers));
    text.push_str(&format!("filament: {:.1} mm ({:.2} cm³)", report.filament_mm, volume / 1000.0));
    if let Some(d) = filament.density {
        text.push_str(&format!(", {:.1} g", volume / 1000.0 * d));
    }
    text.push('\n');
    let secs = report.feed_time_s.round() as u64;
    text.push_str(&format!("time (programmed feeds only, no acceleration): {}h {:02}m {:02}s\n", secs / 3600, (secs / 60) % 60, secs % 60));
    text.push_str(&format!("retractions: {}\n", report.retractions));
    if let Some(b) = print.bounds_xy() {
        text.push_str(&format!("xy bounds: X {:.2}..{:.2}  Y {:.2}..{:.2}; height {:.2} mm\n", b[0], b[2], b[1], b[3], print.model_height));
    }
    if !print.waves.is_empty() {
        let fronts: usize = print.waves.iter().map(|w| w.fronts).sum();
        let over: f64 = print.waves.iter().map(|w| w.overhang_area).sum();
        let covered: f64 = print.waves.iter().map(|w| w.covered_area).sum();
        let layers: std::collections::BTreeSet<usize> = print.waves.iter().map(|w| w.layer).collect();
        let pct = if over > 0.0 { covered / over * 100.0 } else { 0.0 };
        text.push_str(&format!(
            "wave overhangs: {} region(s) on {} layer(s), {fronts} fronts; {covered:.1} of {over:.1} mm² covered ({pct:.0}%)\n",
            print.waves.len(),
            layers.len()
        ));
    }
    text.push_str(&format!("checks: passed; read-back matched {matched} moves ({})\n", post.id));
    Ok(FffOutput { print, document, gcode, report: text, warnings })
}

struct Args {
    job: PathBuf,
    out: Option<PathBuf>,
    ir: Option<PathBuf>,
}

fn parse_args(args: &[OsString]) -> Result<Args, CliError> {
    let mut job = None;
    let mut out = None;
    let mut ir = None;
    let mut i = 0;
    while let Some(arg) = args.get(i) {
        i += 1;
        let flag = arg.to_str().ok_or_else(|| CliError::usage("arguments must be UTF-8"))?;
        match flag {
            "-o" | "--ir" => {
                let v =
                    args.get(i).and_then(|v| v.to_str()).filter(|v| !v.is_empty()).ok_or_else(|| CliError::usage(format!("{flag} needs a value")))?;
                i += 1;
                let slot = if flag == "-o" { &mut out } else { &mut ir };
                if slot.is_some() {
                    return Err(CliError::usage(format!("{flag} is already set")));
                }
                *slot = Some(PathBuf::from(v));
            }
            other if other.starts_with('-') => return Err(CliError::usage(format!("unknown argument `{other}`"))),
            other => {
                if job.is_some() {
                    return Err(CliError::usage("fff needs exactly one job file"));
                }
                job = Some(PathBuf::from(other));
            }
        }
    }
    Ok(Args { job: job.ok_or_else(|| CliError::usage("fff needs a job file"))?, out, ir })
}

/// `campanion fff <job> [-o out.gcode] [--ir out.json]`.
pub fn fff_command(args: &[OsString]) -> Result<ExitCode, CliError> {
    let args = parse_args(args)?;
    let text = crate::job::read_text(&args.job)?;
    let base = args.job.parent().map(Path::to_path_buf).unwrap_or_default();
    let job = parse_job(&text, &base)?;
    let store = ProfileStore::from_env()?;
    let output = run_job(&job, &base, &store)?;
    for warning in &output.warnings {
        crate::run::warn(warning)?;
    }
    if let Some(ir) = &args.ir {
        crate::run::write_output(ir, &output.document.to_json_pretty()?)?;
    }
    match &args.out {
        Some(path) => {
            crate::run::write_output(path, &output.gcode)?;
            let mut out = io::stdout().lock();
            out.write_all(output.report.as_bytes())?;
            out.flush()?;
        }
        None => {
            let mut out = io::stdout().lock();
            out.write_all(output.gcode.as_bytes())?;
            out.flush()?;
            let mut err = io::stderr().lock();
            err.write_all(output.report.as_bytes())?;
            err.flush()?;
        }
    }
    Ok(ExitCode::SUCCESS)
}
