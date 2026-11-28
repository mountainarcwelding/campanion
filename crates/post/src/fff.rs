//! Extruder (FFF) posts: a small, separate definition from the mill [`crate::PostDef`].
//!
//! An [`FffPost`] names a dialect (`marlin` or `prusa`), number formats and two switches. It
//! writes an extruder program (moves that carry `extrude_mm`, plus heater, fan, layer and feature
//! events) as printer G-code:
//!
//! 1. `G21`, `G90` and the extrusion mode (`M82` absolute or `M83` relative).
//! 2. With `printer_check` (Prusa only): `M862.3 P"model"` and `M862.1 P<nozzle>` when the setup
//!    supplies them.
//! 3. The heater and fan events at the very start of the program, so the nozzle is hot before the
//!    user's start G-code runs.
//! 4. The user's start G-code, verbatim, with `{name}` placeholders filled from the setup. An
//!    unknown placeholder is an error. `{{` and `}}` write literal braces.
//! 5. `G90`, the extrusion mode again and `G92 E0`, because the start G-code may change them.
//! 6. The program. Rapids are `G0`, feeds `G1`; only changed words are written. Feeds are
//!    millimetres per minute. With absolute E, `G92 E0` is written at every layer so E stays
//!    small. With `progress`, `M73 P<percent> R<minutes>` is written at every layer from the
//!    feed-time estimate (no acceleration), so it is approximate.
//! 7. The user's end G-code, verbatim with placeholders.
//!
//! The start and end G-code sections are fenced by comments so [`read_back_fff`] can skip them.

use std::collections::BTreeMap;
use std::fmt::Write as _;

use campanion_ir::{ClBlock, ClMotion, Event, Heater, Program};
use serde::Deserialize;

use crate::error::{Result, field, invalid, unsupported};

const START_BEGIN: &str = "; start_gcode begin";
const START_END: &str = "; start_gcode end";
const END_BEGIN: &str = "; end_gcode begin";
const END_END: &str = "; end_gcode end";

/// G-code dialect of an extruder post.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FffDialect {
    /// Marlin.
    Marlin,
    /// Prusa firmware (Marlin-derived, with M862 checks).
    Prusa,
}

/// Decimal places written for each word.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FffDecimals {
    /// X, Y and Z.
    pub xyz: u8,
    /// E.
    pub e: u8,
    /// F.
    pub feed: u8,
}

/// An extruder post definition.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FffPost {
    /// Short id, such as `marlin_fff`.
    pub id: String,
    /// Display name.
    pub name: String,
    /// What it writes.
    pub description: String,
    /// Documentation the words were checked against.
    pub references: Vec<String>,
    /// Dialect.
    pub dialect: FffDialect,
    /// Number formats.
    pub decimals: FffDecimals,
    /// Write `M73` progress at every layer.
    pub progress: bool,
    /// Write the Prusa `M862` printer and nozzle checks when the setup supplies the values.
    pub printer_check: bool,
}

/// Absolute or relative E.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EMode {
    /// `M82`: E is the total length since the last `G92 E0`.
    Absolute,
    /// `M83`: E is the length of each move.
    Relative,
}

/// Machine and job values the post needs. None has a default.
#[derive(Clone, Debug, PartialEq)]
pub struct FffSetup {
    /// Extrusion mode.
    pub e_mode: EMode,
    /// The user's start G-code lines.
    pub start_gcode: Vec<String>,
    /// The user's end G-code lines.
    pub end_gcode: Vec<String>,
    /// Nozzle diameter for `M862.1`, when known.
    pub nozzle_diameter: Option<f64>,
    /// Printer model for `M862.3`, when known.
    pub printer_model: Option<String>,
    /// Values for `{name}` placeholders in the start and end G-code.
    pub placeholders: BTreeMap<String, String>,
    /// Header comment lines (without the `;`).
    pub header: Vec<String>,
}

/// Parse and check an extruder post definition.
pub fn load_fff_post(json: &str) -> Result<FffPost> {
    let post: FffPost = serde_json::from_str(json).map_err(|err| crate::PostError::Json(err.to_string()))?;
    if post.id.trim().is_empty() {
        return Err(field("id", "must not be empty"));
    }
    if post.references.is_empty() {
        return Err(field("references", "list the documentation the words were checked against"));
    }
    for (name, value) in [("decimals.xyz", post.decimals.xyz), ("decimals.e", post.decimals.e), ("decimals.feed", post.decimals.feed)] {
        if value > 6 {
            return Err(field(name, "must be at most 6"));
        }
    }
    if post.printer_check && post.dialect != FffDialect::Prusa {
        return Err(field("printer_check", "M862 checks are Prusa firmware words; use the prusa dialect"));
    }
    Ok(post)
}

const MARLIN_FFF_JSON: &str = include_str!("../posts/marlin_fff.json");
const PRUSA_FFF_JSON: &str = include_str!("../posts/prusa_fff.json");

/// Ids of the built-in extruder posts.
pub fn builtin_fff_ids() -> &'static [&'static str] {
    &["marlin_fff", "prusa_fff"]
}

/// A built-in extruder post.
pub fn builtin_fff(id: &str) -> Option<FffPost> {
    let json = match id {
        "marlin_fff" => MARLIN_FFF_JSON,
        "prusa_fff" => PRUSA_FFF_JSON,
        _ => return None,
    };
    load_fff_post(json).ok()
}

fn num(value: f64, decimals: u8) -> String {
    let mut text = format!("{value:.prec$}", prec = usize::from(decimals));
    if text.contains('.') {
        while text.ends_with('0') {
            text.pop();
        }
        if text.ends_with('.') {
            text.pop();
        }
    }
    if text == "-0" { "0".into() } else { text }
}

fn round_to(value: f64, decimals: u8) -> f64 {
    let scale = 10f64.powi(i32::from(decimals));
    (value * scale).round() / scale
}

/// Fill `{name}` placeholders. `{{` and `}}` are literal braces.
pub fn fill_placeholders(line: &str, values: &BTreeMap<String, String>) -> Result<String> {
    let mut out = String::with_capacity(line.len());
    let mut chars = line.chars().peekable();
    while let Some(c) = chars.next() {
        match c {
            '{' if chars.peek() == Some(&'{') => {
                chars.next();
                out.push('{');
            }
            '}' if chars.peek() == Some(&'}') => {
                chars.next();
                out.push('}');
            }
            '{' => {
                let mut name = String::new();
                let mut closed = false;
                for n in chars.by_ref() {
                    if n == '}' {
                        closed = true;
                        break;
                    }
                    name.push(n);
                }
                if !closed {
                    return Err(invalid(format!("unclosed placeholder in G-code line: {line}")));
                }
                let Some(value) = values.get(name.trim()) else {
                    let known: Vec<&str> = values.keys().map(String::as_str).collect();
                    return Err(invalid(format!("unknown placeholder {{{name}}} in G-code line: {line} (known: {})", known.join(", "))));
                };
                out.push_str(value);
            }
            _ => out.push(c),
        }
    }
    Ok(out)
}

fn check_user_line(line: &str) -> Result<()> {
    if line.contains('\n') || line.contains('\r') {
        return Err(invalid("a start or end G-code entry has a line break; give one line per entry"));
    }
    Ok(())
}

struct Writer<'a> {
    post: &'a FffPost,
    setup: &'a FffSetup,
    out: String,
    pos: [Option<f64>; 3],
    feed: Option<f64>,
    /// Total E since the last reset, as written (rounded).
    e_written: f64,
    /// Total E since the last reset, exact.
    e_exact: f64,
    total_time_s: f64,
    elapsed_s: f64,
}

impl Writer<'_> {
    fn line(&mut self, text: &str) {
        self.out.push_str(text);
        self.out.push('\n');
    }

    fn mode(&mut self) {
        let m = match self.setup.e_mode {
            EMode::Absolute => "M82",
            EMode::Relative => "M83",
        };
        self.line(m);
    }

    fn temp(c: f64) -> String {
        num(c, 1)
    }

    fn event(&mut self, event: &Event) -> Result<()> {
        match event {
            Event::Heater { heater, celsius, wait, reach } => {
                if *reach && !*wait {
                    return Err(invalid("heater reach wait requires wait"));
                }
                if *reach && *heater != Heater::Nozzle {
                    return Err(invalid("M109 R is only written for the nozzle"));
                }
                let word = match (heater, wait) {
                    (Heater::Nozzle, false) => "M104",
                    (Heater::Nozzle, true) => "M109",
                    (Heater::Bed, false) => "M140",
                    (Heater::Bed, true) => "M190",
                };
                // Marlin: M109 R waits for cooling as well as heating; M109 S waits only when
                // heating. https://marlinfw.org/docs/gcode/M109.html
                // Prusa-Firmware: S and R are identical; M109 always waits for both cool-down
                // and heat-up. https://prusa3d.github.io/Prusa-Firmware-Doc/Prusa-Firmware/group__GCodes.html
                // Both posts therefore use R when `reach` is set.
                let param = if *reach { 'R' } else { 'S' };
                let text = format!("{word} {param}{}", Self::temp(*celsius));
                self.line(&text);
            }
            Event::Fan { fraction } => {
                let s = (fraction * 255.0).round().clamp(0.0, 255.0);
                if s == 0.0 {
                    self.line("M107");
                } else {
                    let text = format!("M106 S{}", num(s, 0));
                    self.line(&text);
                }
            }
            Event::Layer { index, z } => {
                let text = format!(";LAYER {index} Z {}", num(*z, self.post.decimals.xyz));
                self.line(&text);
                if self.setup.e_mode == EMode::Absolute {
                    self.line("G92 E0");
                    self.e_written = 0.0;
                    self.e_exact = 0.0;
                }
                if self.post.progress {
                    let pct = if self.total_time_s > 0.0 { (self.elapsed_s / self.total_time_s * 100.0).floor().clamp(0.0, 100.0) } else { 0.0 };
                    let remaining = ((self.total_time_s - self.elapsed_s).max(0.0) / 60.0).ceil();
                    let text = format!("M73 P{} R{}", num(pct, 0), num(remaining, 0));
                    self.line(&text);
                }
            }
            Event::Feature { feature } => {
                let text = format!(";FEATURE {}", feature.as_str());
                self.line(&text);
            }
            Event::Comment { text } => {
                let clean: String = text.chars().map(|c| if c == '\n' || c == '\r' { ' ' } else { c }).collect();
                let text = format!("; {clean}");
                self.line(&text);
            }
            other => return Err(unsupported(format!("an extruder post does not write this event: {other:?}"))),
        }
        Ok(())
    }

    fn motion(&mut self, motion: &ClMotion) -> Result<()> {
        let (to, feed, rapid, extrude) = match motion {
            ClMotion::Rapid { to, feed } => (*to, *feed, true, None),
            ClMotion::Linear { to, feed, extrude_mm, .. } => (*to, Some(*feed), false, *extrude_mm),
            _ => return Err(unsupported("an extruder post writes straight moves only (arcs, helices and threads are not supported)")),
        };
        if to.rotary().is_some() {
            return Err(unsupported("an extruder post has no rotary axis"));
        }
        let tip = to.tip();
        let d = self.post.decimals;
        let mut words = String::from(if rapid { "G0" } else { "G1" });
        let target = [round_to(tip.x(), d.xyz), round_to(tip.y(), d.xyz), round_to(tip.z(), d.xyz)];
        let xy_unknown = self.pos[0].is_none() || self.pos[1].is_none();
        let z_changes = self.pos[2] != Some(target[2]);
        let xy_changes = self.pos[0] != Some(target[0]) || self.pos[1] != Some(target[1]);
        // From an unknown start, never write X/Y and Z on the same line: raise (or move)
        // Z first and leave X/Y for a later motion at that height.
        let write_z = z_changes;
        let write_xy = xy_changes && !(xy_unknown && z_changes);
        let mut length_sq = 0.0;
        for (i, letter) in ['X', 'Y', 'Z'].into_iter().enumerate() {
            let value = target[i];
            if let Some(prev) = self.pos[i]
                && ((i < 2 && write_xy) || (i == 2 && write_z))
            {
                length_sq += (value - prev) * (value - prev);
            }
            let write = if i < 2 { write_xy } else { write_z };
            if write && self.pos[i] != Some(value) {
                let _ = write!(words, " {letter}{}", num(value, d.xyz));
                self.pos[i] = Some(value);
            }
        }
        if let Some(e) = extrude {
            self.e_exact += e;
            let next = round_to(self.e_exact, d.e);
            let delta = round_to(next - self.e_written, d.e);
            match self.setup.e_mode {
                EMode::Absolute => {
                    let _ = write!(words, " E{}", num(next, d.e));
                }
                EMode::Relative => {
                    let _ = write!(words, " E{}", num(delta, d.e));
                }
            }
            self.e_written = next;
        }
        if let Some(f) = feed {
            let f = round_to(f, d.feed);
            if self.feed != Some(f) {
                let _ = write!(words, " F{}", num(f, d.feed));
                self.feed = Some(f);
            }
            let length = length_sq.sqrt();
            let along = if length > 0.0 { length } else { extrude.map_or(0.0, f64::abs) };
            if f > 0.0 {
                self.elapsed_s += along / f * 60.0;
            }
        }
        if words.len() > 2 {
            self.line(&words);
        }
        Ok(())
    }
}

/// Feed time of the program in seconds, from lengths and feeds (no acceleration).
fn estimate_time_s(program: &Program) -> f64 {
    let mut pos: Option<[f64; 3]> = None;
    let mut total = 0.0;
    for block in program.toolpaths().iter().flat_map(|p| p.blocks()) {
        let ClBlock::Motion(motion) = block else { continue };
        let (to, feed, extrude) = match motion {
            ClMotion::Rapid { to, feed } => (*to, *feed, None),
            ClMotion::Linear { to, feed, extrude_mm, .. } => (*to, Some(*feed), *extrude_mm),
            _ => continue,
        };
        let t = to.tip();
        let p = [t.x(), t.y(), t.z()];
        let length = pos.map_or(0.0, |q| ((p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2) + (p[2] - q[2]).powi(2)).sqrt());
        let along = if length > 0.0 { length } else { extrude.map_or(0.0, f64::abs) };
        if let Some(f) = feed
            && f > 0.0
        {
            total += along / f * 60.0;
        }
        pos = Some(p);
    }
    total
}

/// Write an extruder program as printer G-code.
pub fn post_fff(program: &Program, post: &FffPost, setup: &FffSetup) -> Result<String> {
    if !program.channel_programs().is_empty() || program.rotary().is_some() || program.five_axis().is_some() || program.turning().is_some() {
        return Err(unsupported("an extruder post writes a plain three-axis tool-space program only"));
    }
    let blocks: Vec<&ClBlock> = program.toolpaths().iter().flat_map(|p| p.blocks()).collect();
    if !blocks.iter().any(|b| matches!(b, ClBlock::Motion(m) if m.extrude_mm().is_some_and(|e| e > 0.0))) {
        return Err(invalid("this program does not extrude; post it with a mill, lathe or cutting post"));
    }
    for line in setup.start_gcode.iter().chain(&setup.end_gcode).chain(&setup.header) {
        check_user_line(line)?;
    }
    if let Some(d) = setup.nozzle_diameter
        && !(d.is_finite() && d > 0.0)
    {
        return Err(invalid("nozzle diameter must be positive"));
    }
    if let Some(model) = &setup.printer_model
        && (model.is_empty() || model.contains('"') || model.chars().any(char::is_control))
    {
        return Err(invalid("printer model must be non-empty text without quotes"));
    }
    let mut w = Writer {
        post,
        setup,
        out: String::new(),
        pos: [None; 3],
        feed: None,
        e_written: 0.0,
        e_exact: 0.0,
        total_time_s: estimate_time_s(program),
        elapsed_s: 0.0,
    };
    for h in &setup.header {
        let text = format!("; {h}");
        w.line(&text);
    }
    let text = format!("; post: {} ({})", post.id, post.name);
    w.line(&text);
    w.line("G21");
    w.line("G90");
    w.mode();
    if post.printer_check {
        if let Some(model) = &setup.printer_model {
            let text = format!("M862.3 P\"{model}\"");
            w.line(&text);
        }
        if let Some(d) = setup.nozzle_diameter {
            let text = format!("M862.1 P{}", num(d, 2));
            w.line(&text);
        }
    }
    // Heating and fan events at the very start go before the user's start G-code.
    let first_motion = blocks.iter().position(|b| !matches!(b, ClBlock::Event(Event::Heater { .. } | Event::Fan { .. }))).unwrap_or(blocks.len());
    for block in blocks.iter().take(first_motion) {
        if let ClBlock::Event(event) = block {
            w.event(event)?;
        }
    }
    w.line(START_BEGIN);
    for line in &setup.start_gcode {
        let filled = fill_placeholders(line, &setup.placeholders)?;
        w.line(&filled);
    }
    w.line(START_END);
    w.line("G90");
    w.mode();
    w.line("G92 E0");
    for block in blocks.iter().skip(first_motion) {
        match block {
            ClBlock::Motion(m) => w.motion(m)?,
            ClBlock::Event(e) => w.event(e)?,
        }
    }
    w.line(END_BEGIN);
    for line in &setup.end_gcode {
        let filled = fill_placeholders(line, &setup.placeholders)?;
        w.line(&filled);
    }
    w.line(END_END);
    Ok(w.out)
}

/// A move read back from FFF G-code.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FffMove {
    /// `G0`.
    pub rapid: bool,
    /// End position, millimetres.
    pub to: [f64; 3],
    /// Filament length of this move (relative, whatever the file's mode).
    pub extrude: f64,
    /// Feed in effect, millimetres per minute.
    pub feed: Option<f64>,
    /// 1-based source line.
    pub line: usize,
}

fn word(token: &str) -> Option<(char, f64)> {
    let mut chars = token.chars();
    let letter = chars.next()?.to_ascii_uppercase();
    let value: f64 = chars.as_str().parse().ok()?;
    value.is_finite().then_some((letter, value))
}

/// Read back the moves this module wrote, skipping the start and end G-code sections.
pub fn read_back_fff(text: &str) -> Result<Vec<FffMove>> {
    let mut moves = Vec::new();
    let mut pos: [Option<f64>; 3] = [None; 3];
    let mut feed = None;
    let mut absolute_e = true;
    let mut e_total = 0.0;
    let mut skipping = false;
    for (index, raw) in text.lines().enumerate() {
        let trimmed = raw.trim();
        if trimmed == START_BEGIN || trimmed == END_BEGIN {
            skipping = true;
            continue;
        }
        if trimmed == START_END || trimmed == END_END {
            skipping = false;
            continue;
        }
        if skipping {
            continue;
        }
        let code = trimmed.split(';').next().unwrap_or("").trim();
        if code.is_empty() {
            continue;
        }
        let mut tokens = code.split_whitespace();
        let Some(head) = tokens.next() else { continue };
        match head.to_ascii_uppercase().as_str() {
            "M82" => absolute_e = true,
            "M83" => absolute_e = false,
            "G91" => return Err(invalid(format!("line {}: relative positioning is not expected in written moves", index + 1))),
            "G92" => {
                for t in tokens {
                    if let Some(('E', v)) = word(t) {
                        e_total = v;
                    } else {
                        return Err(invalid(format!("line {}: only G92 E is expected", index + 1)));
                    }
                }
            }
            "G0" | "G1" => {
                let rapid = head == "G0";
                let mut extrude = 0.0;
                for t in tokens {
                    let Some((letter, value)) = word(t) else { return Err(invalid(format!("line {}: bad word {t}", index + 1))) };
                    match letter {
                        'X' => pos[0] = Some(value),
                        'Y' => pos[1] = Some(value),
                        'Z' => pos[2] = Some(value),
                        'F' => feed = Some(value),
                        'E' => {
                            if absolute_e {
                                extrude = value - e_total;
                                e_total = value;
                            } else {
                                extrude = value;
                            }
                        }
                        _ => return Err(invalid(format!("line {}: unexpected word {t}", index + 1))),
                    }
                }
                let [Some(x), Some(y), Some(z)] = pos else {
                    // The first approach may raise Z before X and Y are known. Skip
                    // until all three have been written; later moves keep them.
                    continue;
                };
                moves.push(FffMove { rapid, to: [x, y, z], extrude, feed, line: index + 1 });
            }
            _ => {}
        }
    }
    Ok(moves)
}

/// Compare read-back moves with the program. Returns the number of moves matched.
///
/// Moves that change nothing at the written precision are left out on both sides.
pub fn compare_fff(program: &Program, moves: &[FffMove], post: &FffPost) -> Result<usize> {
    let tol_xyz = 0.5 * 10f64.powi(-i32::from(post.decimals.xyz)) + 1e-9;
    let tol_e = 10f64.powi(-i32::from(post.decimals.e)) * 1.5 + 1e-9;
    let mut expected: Vec<([f64; 3], f64, bool)> = Vec::new();
    for block in program.toolpaths().iter().flat_map(|p| p.blocks()) {
        let ClBlock::Motion(m) = block else { continue };
        let (to, rapid, e) = match m {
            ClMotion::Rapid { to, .. } => (*to, true, 0.0),
            ClMotion::Linear { to, extrude_mm, .. } => (*to, false, extrude_mm.unwrap_or(0.0)),
            _ => return Err(unsupported("arcs are not written by an extruder post")),
        };
        let t = to.tip();
        expected.push(([t.x(), t.y(), t.z()], e, rapid));
    }
    let mut keep_exp = Vec::new();
    let mut last: Option<[f64; 3]> = None;
    for (p, e, rapid) in expected {
        let moved = last.is_none_or(|q| (0..3).any(|i| (round_to(p[i], post.decimals.xyz) - round_to(q[i], post.decimals.xyz)).abs() > 0.0));
        if moved || e.abs() > 0.0 {
            keep_exp.push((p, e, rapid));
        }
        last = Some(p);
    }
    if keep_exp.len() != moves.len() {
        return Err(invalid(format!("read back {} moves but the program has {}", moves.len(), keep_exp.len())));
    }
    for (i, ((p, e, rapid), got)) in keep_exp.iter().zip(moves).enumerate() {
        if *rapid != got.rapid {
            return Err(invalid(format!("move {i} (line {}): rapid/feed mismatch", got.line)));
        }
        for k in 0..3 {
            if (p[k] - got.to[k]).abs() > tol_xyz {
                return Err(invalid(format!("move {i} (line {}): position {:?} differs from {:?}", got.line, got.to, p)));
            }
        }
        if (e - got.extrude).abs() > tol_e {
            return Err(invalid(format!("move {i} (line {}): E {} differs from {e}", got.line, got.extrude)));
        }
    }
    Ok(keep_exp.len())
}
