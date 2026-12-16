//! Layers, walls, skins, infill, skirt, brim, seams and print order.
//!
//! Layer `i` has top `first_layer_height + i·layer_height` (layer 0 tops at the first layer
//! height). It is cut at its mid-height and exists while that plane is below the model top.
//!
//! Walls are inward offsets of each island. The external wall's centre line sits half its width
//! inside the outline; each further wall sits one bead spacing further in (see
//! [`crate::bead_spacing`]). The infill area is what is left inside the last wall's material.
//!
//! Skins and infill run on scan lines at the layer's angle (`infill_angle_deg`, plus 90° on odd
//! layers). Along each line:
//! - **top** is where the layer above does not cover the area (when `top_layers > 0`);
//! - **bottom** is where the layer below does not (layer 0 is all bottom, when `bottom_layers > 0`);
//! - **solid** is the rest that is not covered by every one of the `top_layers` layers above and
//!   the `bottom_layers` layers below;
//! - **sparse infill** is the area covered by all of them, at spacing `bead spacing / density`.
//!
//! Lines start and end half a spacing inside the infill area, and pieces shorter than one line
//! width are dropped. Per island, walls print from the innermost to the external one, then the
//! skins and infill, each next piece the nearest one to the nozzle. Islands are visited nearest
//! first. On layer 0 the skirt and the brim print before the part.
//!
//! With wave overhangs on (see [`crate::wave`]), an island's overhang is filled with wave fronts
//! instead of skin: walls further in than the kept outer walls give way to the waves, skin and
//! infill keep out of the covered area, and the island prints as clipped inner walls, fills,
//! the fronts strictly in order, then the kept walls (innermost first), which lie against the
//! wave's outer edge.

use campanion_mesh::Mesh;

use crate::error::{FffError, Result, invalid};
use crate::poly::{self, P2};
use crate::region::{grow_all, intersect_all, islands_of, offset_island, regions_of, subtract_all, to_region};
use crate::scan::{self, EdgeSet, Spans};
use crate::settings::{InfillPattern, MAX_LAYERS, Seam, SliceSettings, TopFill, bead_spacing};
use crate::slice::{Island, WeldedMesh};
use crate::wave::{SIMPLIFY_FRONT_MM, WavePlan, WaveStop, plan_waves, simplify_open, split_runs};

/// What a printed path is.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum PathKind {
    /// Outermost wall (also the wall around a hole).
    ExternalPerimeter,
    /// Inner wall.
    Perimeter,
    /// Sparse infill.
    Infill,
    /// Solid infill.
    Solid,
    /// Top skin.
    Top,
    /// Bottom skin.
    Bottom,
    /// Skirt.
    Skirt,
    /// Brim.
    Brim,
    /// Skin across a gap with nothing under it.
    Bridge,
    /// The first solid layer over sparse infill.
    InternalBridge,
    /// Support under an overhang.
    Support,
    /// Dense support layers right under the part.
    SupportInterface,
    /// Fill of a gap too narrow for a full bead (variable width).
    GapFill,
    /// Wave overhang front.
    WaveOverhang,
}

/// One extrusion path, in print order. A closed path returns to its first point.
#[derive(Clone, Debug, PartialEq)]
pub struct PrintPath {
    /// What it is.
    pub kind: PathKind,
    /// Extrusion width, millimetres.
    pub width: f64,
    /// Points, millimetres. At least two.
    pub points: Vec<P2>,
    /// Closed loop.
    pub closed: bool,
    /// Per-segment widths, millimetres, for variable-width paths (gap fill). Empty: `width`.
    pub widths: Vec<f64>,
    /// Per-segment fraction of the bead resting on the layer below (walls, when overhangs are
    /// measured). Empty: fully supported.
    pub support: Vec<f64>,
    /// For wave fronts: `(region, front index)`. Fronts of one region print in index order.
    pub front: Option<(u32, u32)>,
    /// Bead height for extrusion volume when it is not this layer's height. `None` uses the layer.
    pub bead_height: Option<f64>,
}

impl PrintPath {
    /// A constant-width, fully supported path.
    pub fn new(kind: PathKind, width: f64, points: Vec<P2>, closed: bool) -> Self {
        Self { kind, width, points, closed, widths: Vec::new(), support: Vec::new(), front: None, bead_height: None }
    }
}

/// One printed layer.
#[derive(Clone, Debug, PartialEq)]
pub struct PrintLayer {
    /// Zero-based index.
    pub index: usize,
    /// Layer top, millimetres. Paths print at this Z.
    pub z: f64,
    /// Layer height, millimetres.
    pub height: f64,
    /// Paths in print order.
    pub paths: Vec<PrintPath>,
    /// Travel routing regions: the inside of each island's external perimeter centre line.
    pub comb: crate::comb::Comb,
}

/// Something the user should know about the slice. None of these stops the slice.
#[derive(Clone, Debug, PartialEq)]
pub enum SliceWarning {
    /// The mesh is not closed at this layer; open chains were joined or dropped.
    OpenMesh { layer: usize, joined: usize, dropped: usize },
    /// An island is too thin for one external wall and was left out.
    TooThin { layer: usize, area: f64, at: P2 },
    /// Skin printed over nothing (an overhang or bridge). Supports and bridges come later.
    OverAir { layer: usize, area: f64 },
    /// An island could not be offset (for example too many segments) and was left out.
    Skipped { layer: usize, message: String },
    /// An overhang has no supported edge, so no wave can start there. `supported`: supports
    /// are on and print under it.
    WaveUnseeded { layer: usize, area: f64, at: P2, supported: bool },
    /// Wave front pieces were left out because they would not touch the front before them.
    WaveDropped { layer: usize, pieces: usize },
}

impl std::fmt::Display for SliceWarning {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::OpenMesh { layer, joined, dropped } => {
                write!(f, "layer {layer}: the mesh is open here; {joined} gap(s) joined, {dropped} open chain(s) dropped")
            }
            Self::TooThin { layer, area, at } => write!(
                f,
                "layer {layer}: an island of {area:.3} mm² near ({:.2}, {:.2}) is too thin for one external wall and is not printed",
                at[0], at[1]
            ),
            Self::OverAir { layer, area } => {
                write!(f, "layer {layer}: about {area:.1} mm² of skin prints over nothing (needs support or a bridge; not handled yet)")
            }
            Self::Skipped { layer, message } => write!(f, "layer {layer}: an island was left out: {message}"),
            Self::WaveUnseeded { layer, area, at, supported } => {
                let tail = if *supported { "supports print under it" } else { "it needs support (process.support is off)" };
                write!(f, "layer {layer}: an overhang of {area:.1} mm² near ({:.2}, {:.2}) has no supported edge for waves; {tail}", at[0], at[1])
            }
            Self::WaveDropped { layer, pieces } => {
                write!(f, "layer {layer}: {pieces} wave front piece(s) left out because they would not touch the front before them")
            }
        }
    }
}

/// The whole slice.
#[derive(Clone, Debug, PartialEq)]
pub struct SlicedPrint {
    /// Layers, bottom first.
    pub layers: Vec<PrintLayer>,
    /// Warnings in layer order.
    pub warnings: Vec<SliceWarning>,
    /// Model height after placing it on the bed, millimetres.
    pub model_height: f64,
    /// Wave overhangs planned, in layer order.
    pub waves: Vec<WaveSummary>,
}

/// One island's waves on one layer.
#[derive(Clone, Debug, PartialEq)]
pub struct WaveSummary {
    /// Layer index.
    pub layer: usize,
    /// Region number (the island's index on the layer), as in [`PrintPath::front`].
    pub region: u32,
    /// Fronts planned.
    pub fronts: usize,
    /// Overhang area handed to the waves, square millimetres.
    pub overhang_area: f64,
    /// Area the fronts cover, square millimetres.
    pub covered_area: f64,
    /// Why propagation stopped.
    pub stop: WaveStop,
}

impl SlicedPrint {
    /// XY bounds of every path point.
    pub fn bounds_xy(&self) -> Option<[f64; 4]> {
        poly::bounds(self.layers.iter().flat_map(|l| l.paths.iter().flat_map(|p| p.points.iter())))
    }
}

/// Layer tops and heights for a model `height` tall.
pub fn plan_layers(height: f64, first: f64, layer: f64) -> Result<Vec<(f64, f64)>> {
    if !(height.is_finite() && height > 0.0) {
        return Err(invalid("the model has no height"));
    }
    let mut out = Vec::new();
    let mut top = first;
    let mut h = first;
    while top - h / 2.0 < height {
        if out.len() >= MAX_LAYERS {
            return Err(FffError::TooLarge(format!("more than {MAX_LAYERS} layers")));
        }
        out.push((top, h));
        h = layer;
        top = first + out.len() as f64 * layer;
    }
    Ok(out)
}

/// Slice `mesh`, moved by `shift_xy` and dropped so its lowest point is at Z 0.
pub fn slice(mesh: &Mesh, settings: &SliceSettings, shift_xy: [f64; 2]) -> Result<SlicedPrint> {
    settings.validate()?;
    let bounds = mesh.bounds().map_err(|err| invalid(format!("mesh: {err}")))?;
    let welded = WeldedMesh::new(mesh, [shift_xy[0], shift_xy[1], -bounds.min().z])?;
    let model_height = welded.max_z() - welded.min_z();
    let specs = plan_layers(model_height, settings.first_layer_height, settings.layer_height)?;
    let mut warnings = Vec::new();
    let mut raw: Vec<Vec<Island>> = Vec::with_capacity(specs.len());
    for (index, (top, h)) in specs.iter().enumerate() {
        let (islands, stats) = welded.cut(top - h / 2.0, index)?;
        if stats.joined > 0 || stats.dropped > 0 {
            warnings.push(SliceWarning::OpenMesh { layer: index, joined: stats.joined, dropped: stats.dropped });
        }
        raw.push(islands);
    }
    let mut summaries = Vec::new();
    let (waves, covered): (Vec<Vec<Option<WavePlan>>>, Vec<Vec<Island>>) = match settings.wave {
        Some(wv) => wave_pass(&raw, &specs, settings, &wv, &mut warnings, &mut summaries),
        None => (Vec::new(), Vec::new()),
    };
    let mut supports = match settings.support {
        Some(sp) => {
            let heights: Vec<f64> = specs.iter().map(|(_, h)| *h).collect();
            crate::support::support_paths(&raw, &heights, settings, &sp, &covered)?
        }
        None => Vec::new(),
    };
    let mut layers = Vec::with_capacity(specs.len());
    let mut cursor: Option<P2> = None;
    let mut last_seam: Option<P2> = None;
    for (index, (top, h)) in specs.iter().copied().enumerate() {
        let empty = Vec::new();
        let islands = raw.get(index).unwrap_or(&empty);
        let mut paths = Vec::new();
        if index == 0 {
            paths.extend(skirt_and_brim(islands, settings, h)?);
            if let Some(last) = paths.last() {
                cursor = last.points.first().copied();
            }
        }
        if let Some(sup) = supports.get_mut(index) {
            order_open(std::mem::take(sup), &mut cursor, &mut paths);
        }
        let mut parts = Vec::new();
        for (i, island) in islands.iter().enumerate() {
            let plan = waves.get(index).and_then(|l| l.get(i)).and_then(Option::as_ref);
            match island_paths(island, index, top, h, settings, &raw, plan, i as u32, &mut warnings) {
                Ok(Some(part)) => parts.push(part),
                Ok(None) => {}
                Err(err) => {
                    // An overlap that swallows the wall is not a skipped island: refuse the slice.
                    if err.to_string().contains("infill_wall_overlap_mm") {
                        return Err(err);
                    }
                    warnings.push(SliceWarning::Skipped { layer: index, message: err.to_string() });
                }
            }
        }
        order_parts(parts, index, &mut cursor, &mut last_seam, settings.seam, &mut paths);
        if settings.measure_overhangs
            && let Some(below) = index.checked_sub(1).and_then(|i| raw.get(i))
        {
            for path in paths.iter_mut().filter(|p| matches!(p.kind, PathKind::ExternalPerimeter | PathKind::Perimeter)) {
                measure_support(path, below);
            }
        }
        let w_ext = crate::program::width_of(PathKind::ExternalPerimeter, index, settings);
        let mut regions = Vec::new();
        for island in islands {
            // An island too thin to offset has no inside to route through; travels near it stay straight.
            if let Ok(offs) = offset_island(island, w_ext / 2.0) {
                regions.extend(offs);
            }
        }
        let comb = crate::comb::Comb::new(&regions, w_ext / 2.0).unwrap_or_default();
        layers.push(PrintLayer { index, z: top, height: h, paths, comb });
    }
    Ok(SlicedPrint { layers, warnings, model_height, waves: summaries })
}

/// Where the material of the kept outer walls ends: the inset, from the island outline, of the
/// inside edge of wall `kept − 1` (0 when no wall is kept). Matches the ring spacing of
/// [`island_paths`].
fn kept_wall_inset(layer: usize, h: f64, s: &SliceSettings, kept: u32) -> f64 {
    let kept = kept.min(s.perimeters);
    if kept == 0 {
        return 0.0;
    }
    let w_ext = crate::program::width_of(PathKind::ExternalPerimeter, layer, s);
    let w_per = crate::program::width_of(PathKind::Perimeter, layer, s);
    let (s_ext, s_per) = (bead_spacing(w_ext, h), bead_spacing(w_per, h));
    if kept == 1 {
        return w_ext / 2.0 + s_ext / 2.0;
    }
    w_ext / 2.0 + s_ext / 2.0 + s_per / 2.0 + (kept - 2) as f64 * s_per + s_per / 2.0
}

/// Plan the waves of every island on every layer above the first. Also returns, per layer, the
/// area that needs no support because of them: the covered area and the kept walls around it,
/// which are laid against the wave's edge.
fn wave_pass(
    raw: &[Vec<Island>],
    specs: &[(f64, f64)],
    s: &SliceSettings,
    wv: &crate::settings::Wave,
    warnings: &mut Vec<SliceWarning>,
    summaries: &mut Vec<WaveSummary>,
) -> (Vec<Vec<Option<WavePlan>>>, Vec<Vec<Island>>) {
    let mut out = Vec::with_capacity(raw.len());
    let mut waved = Vec::with_capacity(raw.len());
    for (layer, islands) in raw.iter().enumerate() {
        let mut row = Vec::with_capacity(islands.len());
        let mut held: Vec<Island> = Vec::new();
        let below = layer.checked_sub(1).and_then(|l| raw.get(l));
        let h = specs.get(layer).map_or(s.layer_height, |x| x.1);
        for (i, island) in islands.iter().enumerate() {
            let Some(below) = below else {
                row.push(None);
                continue;
            };
            let keep = kept_wall_inset(layer, h, s, wv.outer_perimeters);
            match plan_waves(island, below, keep, wv) {
                Ok(Some(plan)) => {
                    for u in &plan.unseeded {
                        let at = u.outer.first().copied().unwrap_or([0.0, 0.0]);
                        warnings.push(SliceWarning::WaveUnseeded { layer, area: u.area(), at, supported: s.support.is_some() });
                    }
                    if plan.dropped > 0 {
                        warnings.push(SliceWarning::WaveDropped { layer, pieces: plan.dropped });
                    }
                    if !plan.covered.is_empty() {
                        let grown = regions_of(&plan.covered)
                            .and_then(|c| grow_all(&c, keep + crate::region::SIMPLIFY_MM))
                            .and_then(|g| intersect_all(&g, &[to_region(island)?]));
                        match grown {
                            Ok(g) => held.extend(islands_of(&g)),
                            Err(_) => held.extend(plan.covered.iter().cloned()),
                        }
                    }
                    if !plan.fronts.is_empty() {
                        summaries.push(WaveSummary {
                            layer,
                            region: i as u32,
                            fronts: plan.fronts.len(),
                            overhang_area: plan.overhang_area,
                            covered_area: plan.covered_area,
                            stop: plan.stop,
                        });
                    }
                    row.push(Some(plan));
                }
                Ok(None) => row.push(None),
                Err(err) => {
                    warnings.push(SliceWarning::Skipped { layer, message: format!("wave overhang not planned: {err}") });
                    row.push(None);
                }
            }
        }
        out.push(row);
        waved.push(held);
    }
    (out, waved)
}

/// Walls and fill of one island before ordering.
struct Part {
    /// Wall loops, innermost first.
    walls: Vec<PrintPath>,
    /// Skin and infill segments.
    fills: Vec<PrintPath>,
    /// Monotonic top strokes, printed after the fills and in this order.
    ordered: Vec<PrintPath>,
    /// Wave fronts, printed after `ordered` and strictly in this order. When there are any,
    /// `walls` print last.
    waves: Vec<PrintPath>,
}

pub(crate) fn loops_of(island: &Island) -> impl Iterator<Item = &Vec<P2>> {
    std::iter::once(&island.outer).chain(island.holes.iter())
}

fn island_paths(
    island: &Island,
    layer: usize,
    z: f64,
    h: f64,
    s: &SliceSettings,
    raw: &[Vec<Island>],
    wave: Option<&WavePlan>,
    region: u32,
    warnings: &mut Vec<SliceWarning>,
) -> Result<Option<Part>> {
    let wave = wave.filter(|p| !p.fronts.is_empty() && !p.handled.is_empty());
    let handled: &[Island] = wave.map_or(&[][..], |p| p.handled.as_slice());
    let in_handled = |p: P2| handled.iter().any(|c| c.contains(p));
    let kept = s.wave.map_or(u32::MAX, |w| w.outer_perimeters);
    let mut clipped: Vec<PrintPath> = Vec::new();
    let w_ext = crate::program::width_of(PathKind::ExternalPerimeter, layer, s);
    let w_per = crate::program::width_of(PathKind::Perimeter, layer, s);
    let s_ext = bead_spacing(w_ext, h);
    let s_per = bead_spacing(w_per, h);
    let mut walls_by_ring: Vec<Vec<PrintPath>> = Vec::new();
    // (offset of the ring's centre line, its bead spacing) for each wall built.
    let mut rings: Vec<(f64, f64)> = Vec::new();
    let mut distance = w_ext / 2.0;
    let mut last_spacing = s_ext;
    for ring in 0..s.perimeters {
        if ring == 1 {
            distance += s_ext / 2.0 + s_per / 2.0;
            last_spacing = s_per;
        } else if ring > 1 {
            distance += s_per;
        }
        let offs = offset_island(island, distance)?;
        if offs.is_empty() {
            if ring == 0 {
                let at = island.outer.first().copied().unwrap_or([0.0, 0.0]);
                warnings.push(SliceWarning::TooThin { layer, area: island.area(), at });
                return Ok(None);
            }
            break;
        }
        let kind = if ring == 0 { PathKind::ExternalPerimeter } else { PathKind::Perimeter };
        let width = if ring == 0 { w_ext } else { w_per };
        let mut ring_paths = Vec::new();
        for off in &offs {
            for l in loops_of(off) {
                if l.len() < 3 {
                    continue;
                }
                if wave.is_some() && ring >= kept {
                    // Walls further in than the kept ones give way to the waves.
                    let runs = split_runs(l, true, (width / 4.0).max(1e-3), &|p| !in_handled(p));
                    if !matches!(runs.as_slice(), [(_, true)]) {
                        for (pts, closed) in runs {
                            if poly::path_length(&pts, closed) >= width {
                                clipped.push(PrintPath::new(kind, width, simplify_open(&pts, SIMPLIFY_FRONT_MM, closed), closed));
                            }
                        }
                        continue;
                    }
                }
                ring_paths.push(PrintPath::new(kind, width, l.clone(), true));
            }
        }
        walls_by_ring.push(ring_paths);
        rings.push((distance, if ring == 0 { s_ext } else { s_per }));
        if ring + 1 == s.perimeters {
            // Spacing of the last wall decides where its material ends.
            last_spacing = if ring == 0 { s_ext } else { s_per };
        }
    }
    let walls: Vec<PrintPath> = walls_by_ring.into_iter().rev().flatten().collect();
    // The infill area ends at the inside edge of the last wall, then steps back toward the wall
    // by the user's overlap (millimetres). Zero overlap is that inside edge.
    let overlap = s.infill_wall_overlap_mm.unwrap_or(0.0);
    let inset = distance + last_spacing / 2.0 - overlap;
    if inset < 0.0 {
        return Err(invalid(format!(
            "infill_wall_overlap_mm ({overlap} mm) is larger than the wall inset ({:.3} mm)",
            distance + last_spacing / 2.0
        )));
    }
    let mut fill_area = offset_island(island, inset)?;
    if wave.is_some() && !fill_area.is_empty() {
        fill_area = islands_of(&subtract_all(&regions_of(&fill_area)?, &regions_of(handled)?)?);
    }
    let (mut fills, ordered) = fill_paths(&fill_area, layer, z, h, s, raw, warnings)?;
    let gap_from = fills.len();
    if let Some(g) = s.gap_fill {
        let s_solid = bead_spacing(crate::program::width_of(PathKind::Solid, layer, s), h);
        for (k, (d, spacing)) in rings.iter().enumerate() {
            // Inside wall k's material; the next wall (or, inside the last wall, solid fill)
            // covers its opening by half the next bead spacing. What is left is gap.
            let inner = offset_island(island, d + spacing / 2.0)?;
            let r = rings.get(k + 1).map_or(s_solid, |next| next.1) / 2.0;
            let mut opening = Vec::new();
            for m in &inner {
                for c in offset_island(m, r)? {
                    opening.extend(offset_island(&c, -r)?);
                }
            }
            fills.extend(gap_fill_paths(&inner, &opening, layer, h, s, g));
        }
    }
    let mut waves = Vec::new();
    if let (Some(plan), Some(wv)) = (wave, s.wave) {
        // Gap fill does not go into the waves' area.
        let mut k = 0usize;
        fills.retain(|f| {
            k += 1;
            k <= gap_from || !f.points.iter().any(|p| in_handled(*p))
        });
        fills.extend(clipped);
        for (index, front) in plan.fronts.iter().enumerate() {
            for piece in front {
                let mut path = PrintPath::new(PathKind::WaveOverhang, wv.line_width, piece.points.clone(), piece.closed);
                path.front = Some((region, index as u32));
                waves.push(path);
            }
        }
    }
    Ok(Some(Part { walls, fills, ordered, waves }))
}

/// Coverage spans of the raw outlines of a range of layers, intersected; `None` layers count as
/// empty (not covered). An empty range covers everything.
fn coverage(sets: &[Option<EdgeSet>], y: f64) -> Spans {
    let mut out = scan::universe();
    for set in sets {
        match set {
            Some(set) => out = scan::intersect(&out, &set.spans(y)),
            None => return Vec::new(),
        }
        if out.is_empty() {
            break;
        }
    }
    out
}

pub(crate) fn rotated_loops(islands: &[Island], cos: f64, sin: f64) -> Vec<Vec<P2>> {
    islands.iter().flat_map(|i| loops_of(i).map(|l| l.iter().map(|p| poly::rotate(*p, cos, sin)).collect::<Vec<P2>>())).collect()
}

pub(crate) fn edge_set(loops: &[Vec<P2>]) -> EdgeSet {
    EdgeSet::new(loops.iter().map(Vec::as_slice), 1.0)
}

/// Skins and infill of one island's infill area: `(fills, ordered)`. `fills` are reordered for
/// short travel; `ordered` (monotonic tops) must print in the given order.
fn fill_paths(
    area: &[Island],
    layer: usize,
    z: f64,
    h: f64,
    s: &SliceSettings,
    raw: &[Vec<Island>],
    warnings: &mut Vec<SliceWarning>,
) -> Result<(Vec<PrintPath>, Vec<PrintPath>)> {
    if area.is_empty() {
        return Ok((Vec::new(), Vec::new()));
    }
    let layer_angle = s.infill_angle_deg + if layer % 2 == 1 { 90.0 } else { 0.0 };
    let mut over_air = 0.0;
    let mut fills = Vec::new();
    let mut ordered = Vec::new();
    // Bridging: the layer below counts as support only one solid bead spacing in from its edge,
    // so bridge lines run that far onto it at both ends (the anchor).
    let bridging = s.bridges.is_some() && layer > 0;
    let anchored_below: Option<Vec<Island>> = if bridging {
        let anchor = bead_spacing(crate::program::width_of(PathKind::Solid, layer, s), h);
        let below = raw.get(layer - 1).map_or(&[][..], Vec::as_slice);
        Some(below.iter().filter_map(|i| offset_island(i, anchor).ok()).flatten().collect())
    } else {
        None
    };
    let internal = layer > 0 && s.infill_density < 1.0 && s.bridges.is_some_and(|b| b.internal);
    let ctx = Ctx { below: anchored_below.as_deref(), internal };
    let mut skin_kinds = vec![PathKind::Top, PathKind::Bottom, PathKind::Solid];
    if internal {
        skin_kinds.push(PathKind::InternalBridge);
    }
    let skins = scan_pass(area, layer, h, s, raw, layer_angle, &skin_kinds, 1.0, &ctx, &mut over_air);
    for path in skins {
        if path.kind == PathKind::Top && s.top_fill == TopFill::Monotonic {
            ordered.push(path);
        } else {
            fills.push(path);
        }
    }
    if let Some(below) = ctx.below
        && let Some(angle) = bridge_angle(area, layer, h, s, below, layer_angle)
    {
        fills.extend(scan_pass(area, layer, h, s, raw, angle, &[PathKind::Bridge], 1.0, &ctx, &mut over_air));
    }
    let sparse_from = fills.len();
    let sparse = sparse_infill(layer, s);
    if s.infill_density > 0.0 && !matches!(sparse, SparseInfill::Skip) {
        match s.infill_pattern {
            InfillPattern::Lines => fills.extend(scan_pass(area, layer, h, s, raw, layer_angle, &[PathKind::Infill], 1.0, &ctx, &mut over_air)),
            InfillPattern::Grid => {
                // Both directions every layer at twice the spacing: the same material per layer.
                for angle in [s.infill_angle_deg, s.infill_angle_deg + 90.0] {
                    fills.extend(scan_pass(area, layer, h, s, raw, angle, &[PathKind::Infill], 2.0, &ctx, &mut over_air));
                }
            }
            InfillPattern::Gyroid => fills.extend(gyroid_pass(area, layer, z, h, s, raw, &ctx)?),
        }
        if let SparseInfill::Tall(ih) = sparse {
            for path in fills.iter_mut().skip(sparse_from) {
                path.bead_height = Some(ih);
            }
        }
    }
    if let Some(max_len) = s.infill_anchor
        && s.infill_density > 0.0
    {
        let width = crate::program::width_of(PathKind::Infill, layer, s);
        let line_spacing = bead_spacing(width, h) / s.infill_density * if s.infill_pattern == InfillPattern::Grid { 2.0 } else { 1.0 };
        let sparse = |p: P2| -> bool {
            let in_layer = |i: isize| usize::try_from(i).ok().and_then(|i| raw.get(i)).is_some_and(|isl| isl.iter().any(|x| x.contains(p)));
            let li = layer as isize;
            area.iter().any(|x| x.contains(p))
                && (1..=s.top_layers as isize).all(|k| in_layer(li + k))
                && (1..=s.bottom_layers as isize).all(|k| in_layer(li - k))
        };
        if let Some(rest) = fills.get_mut(sparse_from..) {
            anchor_ends(rest, area, max_len, width, bead_spacing(width, h), line_spacing / 2.0 + width, &sparse)?;
        }
    }
    if over_air > 0.0 {
        warnings.push(SliceWarning::OverAir { layer, area: over_air });
    }
    Ok((fills, ordered))
}

/// Gap fill of `inner` minus `opening`. Scan rows run in two frames, 0° and 90°; at each row a
/// gap span's midpoint is kept by the frame whose span through it is shorter (the one more
/// across the gap). The gap width there is `la·lb/√(la²+lb²)` from the two spans through the
/// point (exact for a straight strip). Widths below the user's minimum are skipped; beads are
/// [`gap_bead_width`] wide, at most the gap fill width. Rows are half a full bead spacing apart.
fn gap_fill_paths(inner: &[Island], opening: &[Island], layer: usize, h: f64, s: &SliceSettings, g: crate::settings::GapFill) -> Vec<PrintPath> {
    let wmax = crate::program::width_of(PathKind::GapFill, layer, s);
    let smax = bead_spacing(wmax, h);
    let step = smax / 2.0;
    if !(step.is_finite() && step > 0.0) {
        return Vec::new();
    }
    // Frame f maps a point p to rotate(p, cos, sin); back is rotate(p, cos, -sin).
    let frames = [(1.0, 0.0), (0.0, -1.0)];
    let sets: Vec<(EdgeSet, Vec<EdgeSet>)> = frames
        .iter()
        .map(|&(c, sn)| {
            let m = edge_set(&rotated_loops(inner, c, sn));
            let o = opening.iter().map(|i| edge_set(&rotated_loops(std::slice::from_ref(i), c, sn))).collect();
            (m, o)
        })
        .collect();
    let gap_spans = |f: usize, y: f64| -> Spans {
        let Some((m, o)) = sets.get(f) else { return Vec::new() };
        let covered = o.iter().fold(Vec::new(), |acc, set| scan::union(&acc, &set.spans(y)));
        scan::subtract(&m.spans(y), &covered)
    };
    let mut out = Vec::new();
    for (fa, &(ca, sa)) in frames.iter().enumerate() {
        let fb = 1 - fa;
        let Some(&(cb, sb)) = frames.get(fb) else { continue };
        let Some(b) = poly::bounds(rotated_loops(inner, ca, sa).iter().flatten()) else { continue };
        let k0 = (b[1] / step).floor() as i64 - 1;
        let k1 = (b[3] / step).ceil() as i64 + 1;
        if k1 - k0 > 2_000_000 {
            continue;
        }
        // (points in frame fa, bead widths at the points, last row)
        let mut chains: Vec<(Vec<P2>, Vec<f64>, i64)> = Vec::new();
        for k in k0..=k1 {
            let y = (k as f64 + 0.5) * step;
            let mut taken: Vec<usize> = Vec::new();
            for (x0, x1) in gap_spans(fa, y) {
                let la = x1 - x0;
                let mid = [(x0 + x1) / 2.0, y];
                let world = poly::rotate(mid, ca, -sa);
                let pb = poly::rotate(world, cb, sb);
                let lb = gap_spans(fb, pb[1]).into_iter().find(|(u0, u1)| pb[0] >= *u0 && pb[0] <= *u1).map_or(f64::INFINITY, |(u0, u1)| u1 - u0);
                let mine = if fa == 0 { la <= lb * (1.0 + 1e-6) } else { la * (1.0 + 1e-6) < lb };
                if !mine {
                    continue;
                }
                let gap = if lb.is_finite() { la * lb / la.hypot(lb) } else { la };
                if !(gap >= g.min_width) || gap > 2.0 * smax {
                    continue;
                }
                let bead = crate::settings::gap_bead_width(gap, h).min(wmax);
                let near = chains
                    .iter()
                    .enumerate()
                    .filter(|(i, c)| c.2 == k - 1 && !taken.contains(i))
                    .filter_map(|(i, c)| c.0.last().map(|q| (i, poly::dist(*q, mid))))
                    .filter(|(_, d)| *d <= 2.5 * step)
                    .min_by(|x, y| x.1.total_cmp(&y.1));
                match near.and_then(|(i, _)| chains.get_mut(i).map(|c| (i, c))) {
                    Some((i, c)) => {
                        c.0.push(mid);
                        c.1.push(bead);
                        c.2 = k;
                        taken.push(i);
                    }
                    None => {
                        taken.push(chains.len());
                        chains.push((vec![mid], vec![bead], k));
                    }
                }
            }
        }
        for (pts, beads, _) in chains {
            if pts.len() < 2 {
                continue;
            }
            let widths = beads.windows(2).map(|w| (w[0] + w[1]) / 2.0).collect();
            let points = pts.into_iter().map(|p| poly::rotate(p, ca, -sa)).collect();
            let mut path = PrintPath::new(PathKind::GapFill, wmax, points, false);
            path.widths = widths;
            out.push(path);
        }
    }
    out
}

/// Append open paths nearest-first from `cursor`, each flipped to start at its nearer end.
fn order_open(mut todo: Vec<PrintPath>, cursor: &mut Option<P2>, out: &mut Vec<PrintPath>) {
    while !todo.is_empty() {
        let at = cursor.unwrap_or([0.0, 0.0]);
        let mut best = (0usize, f64::INFINITY, false);
        for (i, p) in todo.iter().enumerate() {
            let (Some(a), Some(b)) = (p.points.first(), p.points.last()) else { continue };
            let (da, db) = (poly::dist(at, *a), poly::dist(at, *b));
            if da < best.1 {
                best = (i, da, false);
            }
            if db < best.1 {
                best = (i, db, true);
            }
        }
        let mut p = todo.swap_remove(best.0);
        if best.2 {
            p.points.reverse();
        }
        *cursor = p.points.last().copied();
        out.push(p);
    }
}

/// Signed distance from `p` to the outline of `islands`: positive inside.
fn signed_distance(p: P2, islands: &[Island]) -> f64 {
    let mut d = f64::INFINITY;
    for island in islands {
        for l in loops_of(island) {
            let n = l.len();
            for i in 0..n {
                if let (Some(a), Some(b)) = (l.get(i), l.get((i + 1) % n)) {
                    d = d.min(poly::point_segment_distance(p, *a, *b));
                }
            }
        }
    }
    if islands.iter().any(|i| i.contains(p)) { d } else { -d }
}

/// Fill `path.support` with the fraction of the bead resting on `below` for every segment.
/// The bead is taken as `width` wide across the segment: with signed distance `d` of a point to
/// the outline below, `clamp(d + width/2, 0, width) / width` of it is supported. A segment
/// whose samples (at most one width apart) are not all fully supported is split into pieces no
/// longer than one width, each with its own value.
fn measure_support(path: &mut PrintPath, below: &[Island]) {
    let w = path.width;
    if !(w > 0.0) || path.points.len() < 2 {
        return;
    }
    let fraction = |p: P2| (signed_distance(p, below) + w / 2.0).clamp(0.0, w) / w;
    let n = path.points.len();
    let segs = if path.closed { n } else { n - 1 };
    let mut points = Vec::with_capacity(n);
    let mut support = Vec::with_capacity(segs);
    for i in 0..segs {
        let (Some(a), Some(b)) = (path.points.get(i).copied(), path.points.get((i + 1) % n).copied()) else { break };
        points.push(a);
        let len = poly::dist(a, b);
        let pieces = ((len / w).ceil() as usize).max(1);
        let at = |t: f64| [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])];
        let values: Vec<f64> = (0..pieces).map(|k| fraction(at((k as f64 + 0.5) / pieces as f64))).collect();
        if values.iter().all(|v| *v >= 1.0) {
            support.push(1.0);
            continue;
        }
        for (k, v) in values.into_iter().enumerate() {
            if k > 0 {
                points.push(at(k as f64 / pieces as f64));
            }
            support.push(v);
        }
    }
    if !path.closed
        && let Some(last) = path.points.last()
    {
        points.push(*last);
    }
    path.points = points;
    path.support = support;
}

/// A loop walked by arc length.
struct ArcLoop {
    points: Vec<P2>,
    /// Arc length at each point; `cum[n]` is the perimeter (closing segment included).
    cum: Vec<f64>,
}

impl ArcLoop {
    fn new(points: Vec<P2>) -> Self {
        let mut cum = vec![0.0];
        let n = points.len();
        for i in 0..n {
            let (Some(a), Some(b)) = (points.get(i), points.get((i + 1) % n)) else { break };
            let last = cum.last().copied().unwrap_or(0.0);
            cum.push(last + poly::dist(*a, *b));
        }
        Self { points, cum }
    }

    fn perimeter(&self) -> f64 {
        self.cum.last().copied().unwrap_or(0.0)
    }

    /// Nearest point: (distance, arc length, point).
    fn project(&self, p: P2) -> Option<(f64, f64, P2)> {
        let n = self.points.len();
        let mut best: Option<(f64, f64, P2)> = None;
        for i in 0..n {
            let (Some(a), Some(b), Some(c0)) = (self.points.get(i), self.points.get((i + 1) % n), self.cum.get(i)) else { break };
            let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
            let len2 = dx * dx + dy * dy;
            let t = if len2 > 0.0 { (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / len2).clamp(0.0, 1.0) } else { 0.0 };
            let q = [a[0] + t * dx, a[1] + t * dy];
            let d = poly::dist(p, q);
            if best.is_none_or(|bst| d < bst.0) {
                best = Some((d, c0 + t * len2.sqrt(), q));
            }
        }
        best
    }

    /// Point at arc length `at` (wrapped).
    fn at(&self, at: f64) -> P2 {
        let per = self.perimeter();
        let a = if per > 0.0 { at.rem_euclid(per) } else { 0.0 };
        let n = self.points.len();
        for i in 0..n {
            let (Some(c0), Some(c1)) = (self.cum.get(i), self.cum.get(i + 1)) else { break };
            if a <= *c1 {
                let (Some(p), Some(q)) = (self.points.get(i), self.points.get((i + 1) % n)) else { break };
                let t = if c1 > c0 { (a - c0) / (c1 - c0) } else { 0.0 };
                return [p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1])];
            }
        }
        self.points.first().copied().unwrap_or([0.0, 0.0])
    }

    /// Points from arc length `from` for `len` in direction `dir` (+1 or −1), vertices included,
    /// sampled at most `step` apart; stops before the first sample where `keep` fails.
    fn walk(&self, from: f64, len: f64, dir: f64, step: f64, keep: &dyn Fn(P2) -> bool) -> Vec<P2> {
        let per = self.perimeter();
        let mut marks: Vec<f64> = Vec::new();
        let mut k = 1.0;
        while k * step < len {
            marks.push(k * step);
            k += 1.0;
        }
        for c in self.cum.iter().take(self.points.len()) {
            let d = if dir > 0.0 { (c - from).rem_euclid(per) } else { (from - c).rem_euclid(per) };
            if d > 1e-9 && d < len {
                marks.push(d);
            }
        }
        marks.push(len);
        marks.sort_by(f64::total_cmp);
        let mut out = vec![self.at(from)];
        for m in marks {
            let p = self.at(from + dir * m);
            if !keep(p) {
                break;
            }
            out.push(p);
        }
        out
    }
}

/// Continue each open path end along the edge of the infill area (inset by half a bead): at
/// most `max_len`, towards the larger free stretch, and stopping half a bead spacing short of
/// the midpoint to the neighbouring end on that edge. Ends further than `reach` from the edge,
/// or whose connector would cross the area's edge, are left as they are. Anchor points must
/// pass `keep` (the sparse region).
fn anchor_ends(
    paths: &mut [PrintPath],
    area: &[Island],
    max_len: f64,
    width: f64,
    spacing: f64,
    reach: f64,
    keep: &dyn Fn(P2) -> bool,
) -> Result<()> {
    let mut loops: Vec<ArcLoop> = Vec::new();
    for island in area {
        for off in offset_island(island, width / 2.0)? {
            loops.extend(loops_of(&off).filter(|l| l.len() >= 3).cloned().map(ArcLoop::new));
        }
    }
    let area_loops: Vec<Vec<P2>> = area.iter().flat_map(|i| loops_of(i).cloned()).collect();
    let area_set = edge_set(&area_loops);
    // (loop, arc length, point on loop, path, is start)
    let mut ends: Vec<(usize, f64, P2, usize, bool)> = Vec::new();
    for (pi, path) in paths.iter().enumerate() {
        if path.closed || path.points.len() < 2 {
            continue;
        }
        for (end, start) in [(path.points.first(), true), (path.points.last(), false)] {
            let Some(end) = end.copied() else { continue };
            let best =
                loops.iter().enumerate().filter_map(|(li, l)| l.project(end).map(|(d, a, q)| (d, li, a, q))).min_by(|x, y| x.0.total_cmp(&y.0));
            let Some((d, li, a, q)) = best else { continue };
            if d > reach || (d > 1e-9 && (area_set.crosses(end, q) || !keep([(end[0] + q[0]) / 2.0, (end[1] + q[1]) / 2.0]))) {
                continue;
            }
            ends.push((li, a, q, pi, start));
        }
    }
    // Anchor runs, worked out against the original ends before any path changes.
    let mut runs: Vec<(usize, bool, Vec<P2>)> = Vec::new();
    for (li, l) in loops.iter().enumerate() {
        let per = l.perimeter();
        let mut on: Vec<&(usize, f64, P2, usize, bool)> = ends.iter().filter(|e| e.0 == li).collect();
        on.sort_by(|x, y| x.1.total_cmp(&y.1));
        let n = on.len();
        for (k, e) in on.iter().enumerate() {
            let (fwd, back) = if n == 1 {
                (per, per)
            } else {
                let (Some(next), Some(prev)) = (on.get((k + 1) % n), on.get((k + n - 1) % n)) else { continue };
                ((next.1 - e.1).rem_euclid(per), (e.1 - prev.1).rem_euclid(per))
            };
            let (gap, dir) = if fwd >= back { (fwd, 1.0) } else { (back, -1.0) };
            let len = max_len.min(if n == 1 { per - spacing } else { gap / 2.0 - spacing / 2.0 });
            if len < width {
                continue;
            }
            let walk = l.walk(e.1, len, dir, width, keep);
            if walk.len() >= 2 {
                runs.push((e.3, e.4, walk));
            }
        }
    }
    for (pi, start, walk) in runs {
        let Some(path) = paths.get_mut(pi) else { continue };
        if start {
            let mut pts: Vec<P2> = walk.into_iter().rev().collect();
            pts.extend(path.points.iter().copied());
            path.points = poly::dedupe(&pts, 1e-9);
        } else {
            path.points.extend(walk);
            path.points = poly::dedupe(&path.points, 1e-9);
        }
    }
    Ok(())
}

/// Bridge planning for one layer's fill.
struct Ctx<'a> {
    /// When bridging: the layer below, inset by the anchor. It replaces that layer as support.
    below: Option<&'a [Island]>,
    /// Lay solid fill over sparse infill as an internal bridge.
    internal: bool,
}

/// Coverage sets of the `top_layers` above and `bottom_layers` below, in a frame turned by
/// `(cos, sin)`.
fn neighbour_sets(
    layer: usize,
    s: &SliceSettings,
    raw: &[Vec<Island>],
    cos: f64,
    sin: f64,
    ctx: &Ctx,
) -> (Vec<Option<EdgeSet>>, Vec<Option<EdgeSet>>) {
    let neighbour = |i: isize| -> Option<EdgeSet> {
        let index = usize::try_from(i).ok()?;
        let islands = raw.get(index)?;
        // When bridging, the layer directly below supports only its anchored (inset) area.
        let islands = match ctx.below {
            Some(below) if index + 1 == layer => below,
            _ => islands.as_slice(),
        };
        Some(edge_set(&rotated_loops(islands, cos, sin)))
    };
    let li = layer as isize;
    let above: Vec<Option<EdgeSet>> = (1..=s.top_layers as isize).map(|k| neighbour(li + k)).collect();
    let below: Vec<Option<EdgeSet>> = (1..=s.bottom_layers as isize).map(|k| neighbour(li - k)).collect();
    (above, below)
}

/// Whether sparse infill is printed on this layer, and at what bead height.
enum SparseInfill {
    /// No sparse infill on this fine layer (a taller infill bead covers it).
    Skip,
    /// Print at the layer height.
    Layer,
    /// Print at this taller bead height.
    Tall(f64),
}

/// Infill taller than the fine layer is printed on every Nth layer, at N times the height.
/// Layer 0 keeps the first-layer height.
fn sparse_infill(layer: usize, s: &SliceSettings) -> SparseInfill {
    let Some(ih) = s.infill_height else { return SparseInfill::Layer };
    if layer == 0 {
        return SparseInfill::Layer;
    }
    let n = (ih / s.layer_height).round();
    if n < 2.0 {
        return SparseInfill::Layer;
    }
    let step = n as usize;
    if step == 0 || !layer.is_multiple_of(step) { SparseInfill::Skip } else { SparseInfill::Tall(ih) }
}

/// Scan-line fill of `kinds` at `angle_deg`, line spacing scaled by `spacing_scale`.
#[allow(clippy::too_many_arguments)]
fn scan_pass(
    area: &[Island],
    layer: usize,
    h: f64,
    s: &SliceSettings,
    raw: &[Vec<Island>],
    angle_deg: f64,
    kinds: &[PathKind],
    spacing_scale: f64,
    ctx: &Ctx,
    over_air: &mut f64,
) -> Vec<PrintPath> {
    let angle = angle_deg.to_radians();
    // Work in a frame where scan lines are horizontal.
    let (cos_in, sin_in) = ((-angle).cos(), (-angle).sin());
    let (cos_out, sin_out) = (angle.cos(), angle.sin());
    let own = rotated_loops(area, cos_in, sin_in);
    let own_set = edge_set(&own);
    let Some(b) = poly::bounds(own.iter().flatten()) else { return Vec::new() };
    let (above_all, below_all) = neighbour_sets(layer, s, raw, cos_in, sin_in, ctx);
    // Layers whose coverage makes the layer below sparse infill: from `bottom_layers` under it
    // to `top_layers` over it, itself included. Empty unless internal bridges are on.
    let sparse_below: Vec<Option<EdgeSet>> = if ctx.internal {
        let lo = layer as isize - 1 - s.bottom_layers as isize;
        let hi = layer as isize - 1 + s.top_layers as isize;
        (lo..=hi).map(|i| usize::try_from(i).ok().and_then(|i| raw.get(i)).map(|islands| edge_set(&rotated_loops(islands, cos_in, sin_in)))).collect()
    } else {
        vec![None]
    };
    let bridging = ctx.below.is_some();
    let above_one: Vec<Option<EdgeSet>> = above_all.first().cloned().into_iter().collect();
    let below_one: Vec<Option<EdgeSet>> = below_all.first().cloned().into_iter().collect();
    let mut out = Vec::new();
    for &kind in kinds {
        let width = crate::program::width_of(kind, layer, s);
        let bead_h = if kind == PathKind::Infill { s.infill_height.filter(|_| layer > 0).unwrap_or(h) } else { h };
        let mut spacing = bead_spacing(width, bead_h) * spacing_scale;
        if kind == PathKind::Infill {
            if s.infill_density <= 0.0 {
                continue;
            }
            spacing /= s.infill_density;
        }
        if !(spacing.is_finite() && spacing > 0.0) {
            continue;
        }
        let k0 = (b[1] / spacing).floor() as i64 - 1;
        let k1 = (b[3] / spacing).ceil() as i64 + 1;
        if k1 - k0 > 2_000_000 {
            continue;
        }
        // Spans kept on each scan line, in scan order, then linked into zigzags.
        let mut rows: Vec<(f64, Vec<(f64, f64)>)> = Vec::new();
        for k in k0..=k1 {
            let y = (k as f64 + 0.5) * spacing;
            let inside = scan::shrink(&own_set.spans(y), spacing / 2.0);
            if inside.is_empty() {
                continue;
            }
            let cov_above1 = coverage(&above_one, y);
            let cov_below1 = coverage(&below_one, y);
            let solid = || {
                let mid = scan::intersect(&scan::intersect(&inside, &cov_above1), &cov_below1);
                let all = scan::intersect(&coverage(&above_all, y), &coverage(&below_all, y));
                scan::subtract(&mid, &all)
            };
            let keep = match kind {
                // When bridging, skin over nothing is a bridge, whatever is above it.
                PathKind::Top if bridging => scan::subtract(&scan::intersect(&inside, &cov_below1), &cov_above1),
                PathKind::Top => scan::subtract(&inside, &cov_above1),
                PathKind::Bottom if bridging => Vec::new(),
                PathKind::Bottom => scan::subtract(&scan::intersect(&inside, &cov_above1), &cov_below1),
                PathKind::Bridge => scan::subtract(&inside, &cov_below1),
                PathKind::Solid if ctx.internal => scan::subtract(&solid(), &coverage(&sparse_below, y)),
                PathKind::Solid => solid(),
                PathKind::InternalBridge => scan::intersect(&solid(), &coverage(&sparse_below, y)),
                _ => {
                    let all = scan::intersect(&coverage(&above_all, y), &coverage(&below_all, y));
                    scan::intersect(&inside, &all)
                }
            };
            let keep: Vec<(f64, f64)> = keep.into_iter().filter(|(x0, x1)| x1 - x0 >= width).collect();
            if kind == PathKind::Bottom && layer > 0 {
                *over_air += keep.iter().map(|(x0, x1)| (x1 - x0) * spacing).sum::<f64>();
            }
            rows.push((y, keep));
        }
        let chains = if kind == PathKind::Top && s.top_fill == TopFill::Monotonic {
            monotonic(&rows, spacing, &own_set)
        } else {
            zigzag(&rows, spacing, &own_set)
        };
        for chain in chains {
            let points = chain.into_iter().map(|p| poly::rotate(p, cos_out, sin_out)).collect();
            out.push(PrintPath::new(kind, width, points, false));
        }
    }
    out
}

/// Gyroid sparse infill, clipped to the infill area inset by half a line width and to the
/// region covered by every skin layer above and below (where sparse infill belongs).
fn gyroid_pass(area: &[Island], layer: usize, z: f64, h: f64, s: &SliceSettings, raw: &[Vec<Island>], ctx: &Ctx) -> Result<Vec<PrintPath>> {
    let width = crate::program::width_of(PathKind::Infill, layer, s);
    let bead_h = s.infill_height.filter(|_| layer > 0).unwrap_or(h);
    let spacing = bead_spacing(width, bead_h);
    let mut inset = Vec::new();
    for island in area {
        inset.extend(offset_island(island, width / 2.0)?);
    }
    let loops: Vec<Vec<P2>> = inset.iter().flat_map(|i| loops_of(i).cloned()).collect();
    let Some(b) = poly::bounds(loops.iter().flatten()) else { return Ok(Vec::new()) };
    let own = edge_set(&loops);
    let (above, below) = neighbour_sets(layer, s, raw, 1.0, 0.0, ctx);
    let inside = |p: P2| -> bool {
        let at = |spans: &Spans| spans.iter().any(|(x0, x1)| p[0] > *x0 && p[0] < *x1);
        at(&own.spans(p[1])) && at(&coverage(&above, p[1])) && at(&coverage(&below, p[1]))
    };
    let curves = crate::gyroid::infill(b, z, spacing, s.infill_density, width / 2.0, width, &inside);
    // Join pieces like zigzag lines: a connector of at most three line spacings that touches no
    // edge of the infill area (the area itself, not the inset, so ends on the inset stay clear).
    let area_loops: Vec<Vec<P2>> = area.iter().flat_map(|i| loops_of(i).cloned()).collect();
    let area_set = edge_set(&area_loops);
    let chains = join_pieces(curves, 3.0 * spacing / s.infill_density, &area_set);
    Ok(chains.into_iter().map(|points| PrintPath::new(PathKind::Infill, width, points, false)).collect())
}

/// Bridge direction for an infill area over `below` (the anchored support), tried at 0°, 1°, ...
/// 179° from `start_deg`. A run over nothing is anchored when it has support at both ends inside
/// the area. The direction with the least unanchored run length wins (within 1 % of the run
/// length over nothing); among those, the one whose longest run is shortest, so lines go from
/// support to support the short way. `None` when nothing in the area is over nothing.
fn bridge_angle(area: &[Island], layer: usize, h: f64, s: &SliceSettings, below: &[Island], start_deg: f64) -> Option<f64> {
    let width = crate::program::width_of(PathKind::Bridge, layer, s);
    let spacing = bead_spacing(width, h);
    if !(spacing.is_finite() && spacing > 0.0) {
        return None;
    }
    // (degrees, unanchored length, longest run)
    let mut best: Option<(f64, f64, f64)> = None;
    let mut tolerance = 0.0;
    for step in 0..180u32 {
        let deg = start_deg + f64::from(step);
        let angle = deg.to_radians();
        let (cos_in, sin_in) = ((-angle).cos(), (-angle).sin());
        let own = rotated_loops(area, cos_in, sin_in);
        let own_set = edge_set(&own);
        let below_set = edge_set(&rotated_loops(below, cos_in, sin_in));
        let b = poly::bounds(own.iter().flatten())?;
        let k0 = (b[1] / spacing).floor() as i64 - 1;
        let k1 = (b[3] / spacing).ceil() as i64 + 1;
        if k1 - k0 > 2_000_000 {
            return None;
        }
        let (mut longest, mut free, mut total) = (0.0_f64, 0.0_f64, 0.0_f64);
        for k in k0..=k1 {
            let y = (k as f64 + 0.5) * spacing;
            let support = below_set.spans(y);
            for span in scan::shrink(&own_set.spans(y), spacing / 2.0) {
                for (x0, x1) in scan::subtract(&vec![span], &support) {
                    let run = x1 - x0;
                    if run < width {
                        continue;
                    }
                    longest = longest.max(run);
                    total += run;
                    let anchored = x0 > span.0 + 1e-9 && x1 < span.1 - 1e-9;
                    if !anchored {
                        free += run;
                    }
                }
            }
        }
        if step == 0 {
            if total <= 0.0 {
                return None;
            }
            tolerance = 0.01 * total;
        }
        let better = match best {
            None => true,
            Some((_, best_free, best_longest)) => free < best_free - tolerance || (free <= best_free + tolerance && longest < best_longest - 1e-9),
        };
        if better {
            best = Some((deg, free, longest));
        }
    }
    best.map(|(deg, _, _)| deg)
}

/// Greedy nearest-end joining of open pieces. A piece joins the current chain when the gap from
/// the chain's end to the piece's nearer end is at most `max_gap` and touches no edge of `area`.
fn join_pieces(mut pieces: Vec<Vec<P2>>, max_gap: f64, area: &EdgeSet) -> Vec<Vec<P2>> {
    let mut out: Vec<Vec<P2>> = Vec::new();
    let mut chain: Vec<P2> = Vec::new();
    while !pieces.is_empty() {
        let Some(end) = chain.last().copied() else {
            chain = pieces.swap_remove(0);
            continue;
        };
        let mut best: Option<(usize, bool, f64)> = None;
        for (i, piece) in pieces.iter().enumerate() {
            let (Some(a), Some(b)) = (piece.first(), piece.last()) else { continue };
            for (flip, q) in [(false, a), (true, b)] {
                let d = poly::dist(end, *q);
                if best.is_none_or(|(_, _, bd)| d < bd) {
                    best = Some((i, flip, d));
                }
            }
        }
        let Some((i, flip, d)) = best else { break };
        let mut piece = pieces.swap_remove(i);
        if flip {
            piece.reverse();
        }
        let joins = d <= max_gap && piece.first().is_some_and(|q| !area.crosses(end, *q));
        if joins {
            chain.extend(piece);
        } else {
            out.push(std::mem::replace(&mut chain, piece));
        }
    }
    if !chain.is_empty() {
        out.push(chain);
    }
    out
}

/// Monotonic order (in the scan frame): every span of a row prints before any span of the next
/// row, so each line is laid against lines already printed on one side only. Direction alternates
/// row to row. Consecutive strokes are joined by an extruded connector under the same rule as
/// [`zigzag`] (at most three spacings, touching no edge); otherwise a new chain starts.
fn monotonic(rows: &[(f64, Vec<(f64, f64)>)], spacing: f64, area: &EdgeSet) -> Vec<Vec<P2>> {
    let mut out: Vec<Vec<P2>> = Vec::new();
    let mut chain: Vec<P2> = Vec::new();
    let mut forward = true;
    for (y, spans) in rows {
        if spans.is_empty() {
            continue;
        }
        let ordered: Vec<(f64, f64)> = if forward { spans.clone() } else { spans.iter().rev().map(|&(a, b)| (b, a)).collect() };
        for (x0, x1) in ordered {
            let (a, b) = ([x0, *y], [x1, *y]);
            let join = chain.last().is_some_and(|end| poly::dist(*end, a) <= 3.0 * spacing && !area.crosses(*end, a));
            if !join && !chain.is_empty() {
                out.push(std::mem::take(&mut chain));
            }
            chain.push(a);
            chain.push(b);
        }
        forward = !forward;
    }
    if !chain.is_empty() {
        out.push(chain);
    }
    out
}

/// Link scan-line spans into zigzag polylines (in the scan frame). A span on the next scan line
/// joins a chain when the connector from the chain's end to the span's nearer end is at most
/// three line spacings long and touches no edge of the area. Otherwise a new chain starts.
pub(crate) fn zigzag(rows: &[(f64, Vec<(f64, f64)>)], spacing: f64, area: &EdgeSet) -> Vec<Vec<P2>> {
    let mut done: Vec<Vec<P2>> = Vec::new();
    // Open chains that ended on the previous row.
    let mut open: Vec<Vec<P2>> = Vec::new();
    let mut last_y: Option<f64> = None;
    for (y, spans) in rows {
        let adjacent = last_y.is_some_and(|ly| (y - ly - spacing).abs() < spacing * 1e-6);
        if !adjacent {
            done.append(&mut open);
        }
        let mut next: Vec<Vec<P2>> = Vec::new();
        let mut taken = vec![false; open.len()];
        for &(x0, x1) in spans {
            let (a, b) = ([x0, *y], [x1, *y]);
            let mut joined = false;
            for (i, chain) in open.iter_mut().enumerate() {
                if taken.get(i).copied().unwrap_or(true) {
                    continue;
                }
                let Some(end) = chain.last().copied() else { continue };
                let (near, far) = if poly::dist(end, a) <= poly::dist(end, b) { (a, b) } else { (b, a) };
                if poly::dist(end, near) <= 3.0 * spacing && !area.crosses(end, near) {
                    chain.push(near);
                    chain.push(far);
                    if let Some(slot) = taken.get_mut(i) {
                        *slot = true;
                    }
                    joined = true;
                    break;
                }
            }
            if !joined {
                next.push(vec![a, b]);
            }
        }
        for (i, chain) in open.drain(..).enumerate() {
            if taken.get(i).copied().unwrap_or(false) {
                next.push(chain);
            } else {
                done.push(chain);
            }
        }
        open = next;
        last_y = Some(*y);
    }
    done.append(&mut open);
    done
}

fn skirt_and_brim(islands: &[Island], s: &SliceSettings, h: f64) -> Result<Vec<PrintPath>> {
    let mut out = Vec::new();
    // Skirt and brim share one card. A legacy job leaves that width unset and uses the first-layer width.
    let w = crate::program::width_of(PathKind::Skirt, 0, s);
    let spacing = bead_spacing(w, h);
    let mut brim_outer: Vec<P2> = Vec::new();
    let mut brims: Vec<PrintPath> = Vec::new();
    if let Some(brim) = s.brim {
        for island in islands {
            let solid = Island { outer: island.outer.clone(), holes: Vec::new() };
            // Outermost loop first, so the brim ends next to the part.
            for k in (0..brim.loops).rev() {
                let d = spacing / 2.0 + f64::from(k) * spacing;
                for off in offset_island(&solid, -d)? {
                    if k + 1 == brim.loops {
                        brim_outer.extend(off.outer.iter().copied());
                    }
                    brims.push(PrintPath::new(PathKind::Brim, w, off.outer, true));
                }
            }
        }
    }
    if let Some(skirt) = s.skirt {
        let mut pts: Vec<P2> = islands.iter().flat_map(|i| i.outer.iter().copied()).collect();
        pts.extend(brim_outer.iter().copied());
        let hull = poly::convex_hull(&pts);
        if hull.len() >= 3 {
            let base = Island { outer: hull, holes: Vec::new() };
            let edge = if s.brim.is_some() { spacing / 2.0 } else { 0.0 };
            for k in (0..skirt.loops).rev() {
                let d = edge + skirt.distance + w / 2.0 + f64::from(k) * spacing;
                for off in offset_island(&base, -d)? {
                    out.push(PrintPath::new(PathKind::Skirt, w, off.outer, true));
                }
            }
        }
    }
    out.extend(brims);
    Ok(out)
}

/// SplitMix64: a small, fixed pseudo-random mix, so a seed always gives the same seams.
fn mix(seed: u64, key: u64) -> u64 {
    let mut z = seed ^ key.wrapping_mul(0x9E37_79B9_7F4A_7C15);
    z = z.wrapping_add(0x9E37_79B9_7F4A_7C15);
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

fn nearest_vertex(points: &[P2], to: P2) -> usize {
    let mut best = 0usize;
    for (i, p) in points.iter().enumerate() {
        if points.get(best).is_some_and(|b| poly::dist(*p, to) < poly::dist(*b, to)) {
            best = i;
        }
    }
    best
}

/// Rotate a closed loop so it starts at its seam. `cursor` is the nozzle position (for
/// `Nearest`) and `key` identifies the loop (for `Random`).
fn place_seam_at(points: &[P2], mode: Seam, previous: Option<P2>, cursor: Option<P2>, key: u64) -> Vec<P2> {
    let n = points.len();
    if n < 3 {
        return points.to_vec();
    }
    let best = match mode {
        Seam::Nearest => match cursor.or(previous) {
            Some(c) => nearest_vertex(points, c),
            None => return place_seam(points, Seam::Rear, None),
        },
        Seam::Hint { point } => nearest_vertex(points, point),
        Seam::Random { seed } => (mix(seed, key) % n as u64) as usize,
        Seam::Aligned | Seam::Rear => return place_seam(points, mode, previous),
    };
    points[best..].iter().chain(points[..best].iter()).copied().collect()
}

/// Rotate a closed loop so it starts at its seam (aligned and rear).
fn place_seam(points: &[P2], mode: Seam, previous: Option<P2>) -> Vec<P2> {
    let n = points.len();
    if n < 3 {
        return points.to_vec();
    }
    let rear = |a: usize, b: usize| -> bool {
        let (pa, pb) = (points[a], points[b]);
        pa[1] > pb[1] || (pa[1] == pb[1] && pa[0] < pb[0])
    };
    let mut best = 0usize;
    match mode {
        Seam::Nearest | Seam::Random { .. } | Seam::Hint { .. } => {}
        Seam::Rear => {
            for i in 1..n {
                if rear(i, best) {
                    best = i;
                }
            }
        }
        Seam::Aligned => {
            // Material is on the left, so a concave corner turns right.
            let mut best_angle = -1.0_f64;
            for i in 0..n {
                let (p, c, q) = (points[(i + n - 1) % n], points[i], points[(i + 1) % n]);
                let (u, v) = ([c[0] - p[0], c[1] - p[1]], [q[0] - c[0], q[1] - c[1]]);
                let cross = u[0] * v[1] - u[1] * v[0];
                if cross >= 0.0 {
                    continue;
                }
                let angle = ((cross.abs()).atan2(u[0] * v[0] + u[1] * v[1]) * 1000.0).round() / 1000.0;
                let closer = |a: usize, b: usize| match previous {
                    Some(prev) => poly::dist(points[a], prev) < poly::dist(points[b], prev),
                    None => rear(a, b),
                };
                if angle > best_angle || (angle == best_angle && closer(i, best)) {
                    best_angle = angle;
                    best = i;
                }
            }
            if best_angle < 0.0 {
                best = 0;
                for i in 1..n {
                    let better = match previous {
                        Some(prev) => poly::dist(points[i], prev) < poly::dist(points[best], prev),
                        None => rear(i, best),
                    };
                    if better {
                        best = i;
                    }
                }
            }
        }
    }
    points[best..].iter().chain(points[..best].iter()).copied().collect()
}

fn order_parts(mut parts: Vec<Part>, layer: usize, cursor: &mut Option<P2>, last_seam: &mut Option<P2>, seam: Seam, out: &mut Vec<PrintPath>) {
    let mut loop_index = 0u64;
    let start_of = |part: &Part| part.walls.first().and_then(|w| w.points.first()).copied();
    let mut layer_seam: Option<P2> = None;
    while !parts.is_empty() {
        let pick = match *cursor {
            Some(c) => {
                let mut best = 0usize;
                let mut best_d = f64::INFINITY;
                for (i, part) in parts.iter().enumerate() {
                    let d = start_of(part).map_or(f64::INFINITY, |p| poly::dist(p, c));
                    if d < best_d {
                        best_d = d;
                        best = i;
                    }
                }
                best
            }
            None => 0,
        };
        let part = parts.swap_remove(pick);
        let waves = part.waves;
        let walls_last = !waves.is_empty();
        let mut place_walls = |walls: Vec<PrintPath>, cursor: &mut Option<P2>, out: &mut Vec<PrintPath>| {
            for mut wall in walls {
                let key = ((layer as u64) << 32) ^ loop_index;
                loop_index += 1;
                wall.points = place_seam_at(&wall.points, seam, *last_seam, *cursor, key);
                if wall.kind == PathKind::ExternalPerimeter && layer_seam.is_none() {
                    layer_seam = wall.points.first().copied();
                }
                *cursor = wall.points.first().copied();
                out.push(wall);
            }
        };
        let mut late_walls = Vec::new();
        if walls_last {
            late_walls = part.walls;
        } else {
            place_walls(part.walls, cursor, out);
        }
        let ordered = part.ordered;
        let mut fills = part.fills;
        while !fills.is_empty() {
            let c = cursor.unwrap_or([0.0, 0.0]);
            let mut best = 0usize;
            let mut best_d = f64::INFINITY;
            let mut flip = false;
            for (i, f) in fills.iter().enumerate() {
                if let (Some(a), Some(b)) = (f.points.first(), f.points.last()) {
                    let (da, db) = (poly::dist(*a, c), poly::dist(*b, c));
                    if da < best_d {
                        best_d = da;
                        best = i;
                        flip = false;
                    }
                    if db < best_d {
                        best_d = db;
                        best = i;
                        flip = true;
                    }
                }
            }
            let mut f = fills.swap_remove(best);
            if flip {
                f.points.reverse();
            }
            *cursor = f.points.last().copied();
            out.push(f);
        }
        for f in ordered {
            *cursor = f.points.last().copied();
            out.push(f);
        }
        for f in waves {
            *cursor = if f.closed { f.points.first().copied() } else { f.points.last().copied() };
            out.push(f);
        }
        place_walls(late_walls, cursor, out);
    }
    if layer_seam.is_some() {
        *last_seam = layer_seam;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn layer_plan_uses_mid_planes() {
        // Example values for tests only.
        let layers = plan_layers(1.0, 0.3, 0.2).expect("plan");
        let tops: Vec<f64> = layers.iter().map(|l| (l.0 * 1000.0).round() / 1000.0).collect();
        // Mid planes 0.15, 0.4, 0.6, 0.8 are below 1.0; the next (1.0) is not.
        assert_eq!(tops, vec![0.3, 0.5, 0.7, 0.9]);
        assert_eq!(layers[0].1, 0.3);
        assert_eq!(layers[1].1, 0.2);
        assert!(plan_layers(0.0, 0.2, 0.2).is_err());
    }

    #[test]
    fn rear_and_aligned_seams() {
        let square = vec![[0.0, 0.0], [10.0, 0.0], [10.0, 10.0], [0.0, 10.0]];
        let rear = place_seam(&square, Seam::Rear, None);
        assert_eq!(rear[0], [0.0, 10.0]);
        // An L shape has one concave corner at (5, 5).
        let l = vec![[0.0, 0.0], [10.0, 0.0], [10.0, 5.0], [5.0, 5.0], [5.0, 10.0], [0.0, 10.0]];
        assert_eq!(place_seam(&l, Seam::Aligned, None)[0], [5.0, 5.0]);
        // A convex loop follows the previous seam.
        assert_eq!(place_seam(&square, Seam::Aligned, Some([11.0, -1.0]))[0], [10.0, 0.0]);
    }
}
