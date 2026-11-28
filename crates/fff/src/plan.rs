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

use campanion_mesh::Mesh;

use crate::error::{FffError, Result, invalid};
use crate::poly::{self, P2};
use crate::region::offset_island;
use crate::scan::{self, EdgeSet, Spans};
use crate::settings::{MAX_LAYERS, Seam, SliceSettings, bead_spacing};
use crate::slice::{Island, WeldedMesh};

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
        let mut parts = Vec::new();
        for island in islands {
            match island_paths(island, index, h, settings, &raw, &mut warnings) {
                Ok(Some(part)) => parts.push(part),
                Ok(None) => {}
                Err(err) => warnings.push(SliceWarning::Skipped { layer: index, message: err.to_string() }),
            }
        }
        order_parts(parts, &mut cursor, &mut last_seam, settings.seam, &mut paths);
        layers.push(PrintLayer { index, z: top, height: h, paths });
    }
    Ok(SlicedPrint { layers, warnings, model_height })
}

/// Walls and fill of one island before ordering.
struct Part {
    /// Wall loops, innermost first.
    walls: Vec<PrintPath>,
    /// Skin and infill segments.
    fills: Vec<PrintPath>,
}

fn loops_of(island: &Island) -> impl Iterator<Item = &Vec<P2>> {
    std::iter::once(&island.outer).chain(island.holes.iter())
}

fn island_paths(
    island: &Island,
    layer: usize,
    h: f64,
    s: &SliceSettings,
    raw: &[Vec<Island>],
    warnings: &mut Vec<SliceWarning>,
) -> Result<Option<Part>> {
    let w_ext = crate::program::width_of(PathKind::ExternalPerimeter, layer, s);
    let w_per = crate::program::width_of(PathKind::Perimeter, layer, s);
    let s_ext = bead_spacing(w_ext, h);
    let s_per = bead_spacing(w_per, h);
    let mut walls_by_ring: Vec<Vec<PrintPath>> = Vec::new();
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
                if l.len() >= 3 {
                    ring_paths.push(PrintPath { kind, width, points: l.clone(), closed: true });
                }
            }
        }
        walls_by_ring.push(ring_paths);
        if ring + 1 == s.perimeters {
            // Spacing of the last wall decides where its material ends.
            last_spacing = if ring == 0 { s_ext } else { s_per };
        }
    }
    let walls: Vec<PrintPath> = walls_by_ring.into_iter().rev().flatten().collect();
    let fill_area = offset_island(island, distance + last_spacing / 2.0)?;
    let fills = fill_paths(&fill_area, layer, h, s, raw, warnings);
    Ok(Some(Part { walls, fills }))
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

fn rotated_loops(islands: &[Island], cos: f64, sin: f64) -> Vec<Vec<P2>> {
    islands.iter().flat_map(|i| loops_of(i).map(|l| l.iter().map(|p| poly::rotate(*p, cos, sin)).collect::<Vec<P2>>())).collect()
}

fn edge_set(loops: &[Vec<P2>]) -> EdgeSet {
    EdgeSet::new(loops.iter().map(Vec::as_slice), 1.0)
}

fn fill_paths(area: &[Island], layer: usize, h: f64, s: &SliceSettings, raw: &[Vec<Island>], warnings: &mut Vec<SliceWarning>) -> Vec<PrintPath> {
    if area.is_empty() {
        return Vec::new();
    }
    let angle = (s.infill_angle_deg + if layer % 2 == 1 { 90.0 } else { 0.0 }).to_radians();
    // Work in a frame where scan lines are horizontal.
    let (cos_in, sin_in) = ((-angle).cos(), (-angle).sin());
    let (cos_out, sin_out) = (angle.cos(), angle.sin());
    let own = rotated_loops(area, cos_in, sin_in);
    let own_set = edge_set(&own);
    let Some(b) = poly::bounds(own.iter().flatten()) else { return Vec::new() };
    let neighbour = |i: isize| -> Option<EdgeSet> {
        let index = usize::try_from(i).ok()?;
        let islands = raw.get(index)?;
        Some(edge_set(&rotated_loops(islands, cos_in, sin_in)))
    };
    let li = layer as isize;
    let above_all: Vec<Option<EdgeSet>> = (1..=s.top_layers as isize).map(|k| neighbour(li + k)).collect();
    let below_all: Vec<Option<EdgeSet>> = (1..=s.bottom_layers as isize).map(|k| neighbour(li - k)).collect();
    let above_one: Vec<Option<EdgeSet>> = above_all.first().cloned().into_iter().collect();
    let below_one: Vec<Option<EdgeSet>> = below_all.first().cloned().into_iter().collect();
    let mut out = Vec::new();
    let mut over_air = 0.0;
    // (kind, width) passes. Each pass keeps its own class of spans.
    let passes = [PathKind::Top, PathKind::Bottom, PathKind::Solid, PathKind::Infill];
    for kind in passes {
        let width = crate::program::width_of(kind, layer, s);
        let mut spacing = bead_spacing(width, h);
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
            let keep = match kind {
                PathKind::Top => scan::subtract(&inside, &cov_above1),
                PathKind::Bottom => scan::subtract(&scan::intersect(&inside, &cov_above1), &cov_below1),
                PathKind::Solid => {
                    let mid = scan::intersect(&scan::intersect(&inside, &cov_above1), &cov_below1);
                    let all = scan::intersect(&coverage(&above_all, y), &coverage(&below_all, y));
                    scan::subtract(&mid, &all)
                }
                _ => {
                    let all = scan::intersect(&coverage(&above_all, y), &coverage(&below_all, y));
                    scan::intersect(&inside, &all)
                }
            };
            let keep: Vec<(f64, f64)> = keep.into_iter().filter(|(x0, x1)| x1 - x0 >= width).collect();
            if kind == PathKind::Bottom && layer > 0 {
                over_air += keep.iter().map(|(x0, x1)| (x1 - x0) * spacing).sum::<f64>();
            }
            rows.push((y, keep));
        }
        for chain in zigzag(&rows, spacing, &own_set) {
            let points = chain.into_iter().map(|p| poly::rotate(p, cos_out, sin_out)).collect();
            out.push(PrintPath { kind, width, points, closed: false });
        }
    }
    if over_air > 0.0 {
        warnings.push(SliceWarning::OverAir { layer, area: over_air });
    }
    out
}

/// Link scan-line spans into zigzag polylines (in the scan frame). A span on the next scan line
/// joins a chain when the connector from the chain's end to the span's nearer end is at most
/// three line spacings long and touches no edge of the area. Otherwise a new chain starts.
fn zigzag(rows: &[(f64, Vec<(f64, f64)>)], spacing: f64, area: &EdgeSet) -> Vec<Vec<P2>> {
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
    let w = s.widths.first_layer;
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
                    brims.push(PrintPath { kind: PathKind::Brim, width: w, points: off.outer, closed: true });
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
                    out.push(PrintPath { kind: PathKind::Skirt, width: w, points: off.outer, closed: true });
                }
            }
        }
    }
    out.extend(brims);
    Ok(out)
}

/// Rotate a closed loop so it starts at its seam.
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

fn order_parts(mut parts: Vec<Part>, cursor: &mut Option<P2>, last_seam: &mut Option<P2>, seam: Seam, out: &mut Vec<PrintPath>) {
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
        for mut wall in part.walls {
            wall.points = place_seam(&wall.points, seam, *last_seam);
            if wall.kind == PathKind::ExternalPerimeter && layer_seam.is_none() {
                layer_seam = wall.points.first().copied();
            }
            *cursor = wall.points.first().copied();
            out.push(wall);
        }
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
