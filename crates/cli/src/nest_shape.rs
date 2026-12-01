//! Deterministic true-shape nesting on one sheet.
//!
//! Parts are still placed in input order. The first pose that fits wins: lowest Y, then lowest
//! X, then rotation index, the same order as the rectangle packer. A pose fits when every
//! vertex is inside the sheet margin, the filled regions do not overlap, and the boundaries
//! are at least `gap` apart (keep-outs use `tool_radius + gap`). The search is the rectangle
//! packer's bottom-left candidates plus translations that put a vertex of the moving part on a
//! vertex of a part already placed. It is not a yield optimiser. Open contours fall back to
//! the axis-aligned rectangle so a stray line cannot overlap a neighbour. A part that lands
//! inside another part's hole is refused: cutting the hole would free the slug, and this
//! packer does not reorder the job's operations.
//!
//! Arcs are chorded at the job chord tolerance (or the linear tolerance when the chord is 0).
//! The toolpaths themselves stay exact. The sheet test is the placed bounds, which are the true
//! axis-aligned extent, including the bulge of every arc. Chord vertices alone are not that test:
//! the arc between them can pass the margin. The collision outline is those chords grown by the
//! same tolerance, and only the gap, overlap and keep-out tests use it.

use campanion_geom::{Arc, BooleanOp, Contour, Line, Point, Region, Segment, Tolerance, boolean_regions, contours_to_regions, offset_region};

use crate::error::CliError;
use crate::nest::{self, FIT_EPS_MM, PackInput, PackPart, PackRect, Placement};

const MAX_RING_POINTS: usize = 2_048;
const MAX_CANDIDATES: usize = 100_000;

/// One filled region: a counter-clockwise outer and clockwise holes, in the drawing frame.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct RegionPoly {
    pub(crate) outer: Vec<(f64, f64)>,
    pub(crate) holes: Vec<Vec<(f64, f64)>>,
}

struct Prepared {
    rotation_deg: f64,
    width: f64,
    height: f64,
    /// Collision polygons, axis-aligned bounds minimum at the origin. Grown when the part has an arc.
    collision: Vec<RegionPoly>,
    /// True outline in the same frame. The sheet test uses this, so the margin is the real geometry.
    sheet: Vec<RegionPoly>,
}

struct Placed {
    pose: Placement,
    /// Grown when the part has an arc. Neighbours are tested against this.
    collision: Vec<RegionPoly>,
}

/// True outline for the sheet, and the outline used against neighbours.
///
/// With no arcs the two are the same. With an arc, `collision` is `sheet` grown by the chord
/// tolerance. An open contour, or a shape with no area, is empty so the packer uses the rectangle.
#[derive(Clone, Debug, Default)]
pub(crate) struct Outlines {
    pub(crate) sheet: Vec<RegionPoly>,
    pub(crate) collision: Vec<RegionPoly>,
}

/// Closed contours become regions. An open contour, or a shape with no area, is `Ok(empty)`
/// so the packer uses the rectangle instead.
pub(crate) fn regions_from_contours(name: &str, contours: &[Contour], tolerance: &Tolerance) -> Result<Outlines, CliError> {
    if contours.is_empty() || contours.iter().any(|contour| !contour.is_closed()) {
        return Ok(Outlines::default());
    }
    let mut oriented = Vec::with_capacity(contours.len());
    for contour in contours {
        let area = contour.signed_area().map_err(|err| CliError::run(format!("nest part `{name}`: {err}")))?;
        if area < 0.0 {
            oriented.push(contour.reversed());
        } else {
            oriented.push(contour.clone());
        }
    }
    let sheet_regions = contours_to_regions(&oriented, tolerance).map_err(|err| CliError::run(format!("nest part `{name}`: {err}")))?;
    let collision_regions = if contours.iter().any(|contour| contour.segments().iter().any(|segment| matches!(segment, Segment::Arc(_)))) {
        let grow = if tolerance.chord() > 0.0 { tolerance.chord() } else { tolerance.linear() };
        if !(grow.is_finite() && grow > 0.0) {
            return Err(CliError::run(format!("nest part `{name}` needs a positive chord tolerance to outline an arc")));
        }
        let mut grown = Vec::new();
        for region in &sheet_regions {
            // Negative offset expands the filled area, so a chorded arc cannot cross a neighbour.
            grown.extend(offset_region(region, -grow, tolerance).map_err(|err| CliError::run(format!("nest part `{name}`: {err}")))?);
        }
        grown
    } else {
        sheet_regions.clone()
    };
    let sheet = rings_of(name, &sheet_regions, tolerance)?;
    let collision = rings_of(name, &collision_regions, tolerance)?;
    Ok(Outlines { sheet, collision })
}

fn rings_of(name: &str, regions: &[Region], tolerance: &Tolerance) -> Result<Vec<RegionPoly>, CliError> {
    let mut out = Vec::new();
    for region in regions {
        let outer = ring_points(region.outer(), tolerance).map_err(|err| CliError::run(format!("nest part `{name}`: {err}")))?;
        if outer.len() < 3 {
            continue;
        }
        let mut holes = Vec::new();
        for hole in region.holes() {
            let ring = ring_points(hole, tolerance).map_err(|err| CliError::run(format!("nest part `{name}`: {err}")))?;
            if ring.len() >= 3 {
                holes.push(ring);
            }
        }
        out.push(RegionPoly { outer, holes });
    }
    let points: usize = out.iter().map(|region| region.outer.len() + region.holes.iter().map(Vec::len).sum::<usize>()).sum();
    if points > MAX_RING_POINTS {
        return Err(CliError::run(format!("nest part `{name}` has more than {MAX_RING_POINTS} corners")));
    }
    Ok(out)
}

/// Place every part by its contour. The same input returns the same placements.
pub(crate) fn pack(input: &PackInput) -> Result<Vec<Placement>, nest::NestError> {
    let mut placed = Vec::with_capacity(input.parts.len());
    for part in &input.parts {
        let Some(pose) = first_pose(input, &placed, part)? else {
            return Err(nest::NestError(format!(
                "nest: part `{}` does not fit on the sheet ({} x {} mm)",
                part.name, input.sheet_width, input.sheet_height
            )));
        };
        placed.push(pose);
    }
    let poses: Vec<Placement> = placed.iter().map(|item| item.pose.clone()).collect();
    check(input, &poses)?;
    Ok(poses)
}

/// Sheet, gap and keep-out clearance on the real outlines. Rectangles may overlap when the
/// shapes nest into each other; the outlines must not.
pub(crate) fn check(input: &PackInput, placements: &[Placement]) -> Result<(), nest::NestError> {
    if placements.len() != input.parts.len() {
        return Err(nest::NestError("nest: placement count does not match the parts".to_string()));
    }
    let mut placed = Vec::with_capacity(placements.len());
    for (place, part) in placements.iter().zip(input.parts.iter()) {
        if place.name != part.name {
            return Err(nest::NestError(format!("nest: placement `{}` is out of order", place.name)));
        }
        let prepared = prepare(part)?;
        let Some(shape) = prepared.iter().find(|item| (item.rotation_deg - place.rotation_deg).abs() <= 1e-6) else {
            return Err(nest::NestError(format!("nest: part `{}` uses a rotation the job did not allow", part.name)));
        };
        if (shape.width - place.width).abs() > FIT_EPS_MM || (shape.height - place.height).abs() > FIT_EPS_MM {
            return Err(nest::NestError(format!("nest: part `{}` placement size does not match its rotation", part.name)));
        }
        let collision = translate(&shape.collision, place.x, place.y);
        if !nest::inside_margin(input, place.x, place.y, place.width, place.height) || !on_sheet(input, &translate(&shape.sheet, place.x, place.y)) {
            return Err(nest::NestError(format!("nest: part `{}` lies outside the sheet", part.name)));
        }
        placed.push(collision);
    }
    for index in 0..placed.len() {
        let Some(polys) = placed.get(index) else {
            continue;
        };
        for other_index in (index + 1)..placed.len() {
            let Some(other) = placed.get(other_index) else {
                continue;
            };
            let a = placements.get(index).map(|item| item.name.as_str()).unwrap_or("");
            let b = placements.get(other_index).map(|item| item.name.as_str()).unwrap_or("");
            if regions_conflict(polys, other, input.gap)? {
                return Err(nest::NestError(format!("nest: parts `{a}` and `{b}` are closer than the gap ({} mm)", input.gap)));
            }
            // A part inside a hole does not overlap the host's filled area. Cutting that hole
            // frees the slug, and this packer does not reorder operations, so the contained
            // part cannot be guaranteed to be cut first.
            if part_in_hole(polys, other)? {
                return Err(hole_order_error(a, b));
            }
            if part_in_hole(other, polys)? {
                return Err(hole_order_error(b, a));
            }
        }
        let need = input.tool_radius + input.gap;
        for rect in &input.keep_out {
            if regions_conflict(polys, &keep_poly(rect), need)? {
                let name = placements.get(index).map(|item| item.name.as_str()).unwrap_or("");
                return Err(nest::NestError(format!("nest: part `{name}` is closer than {need} mm to a keep-out")));
            }
        }
    }
    Ok(())
}

fn first_pose(input: &PackInput, placed: &[Placed], part: &PackPart) -> Result<Option<Placed>, nest::NestError> {
    let prepared = prepare(part)?;
    let mut raw = Vec::new();
    let xs = nest::candidate_axis(
        input.margin,
        placed.iter().map(|item| item.pose.x + item.pose.width),
        input.keep_out.iter().map(|rect| rect.max_x),
        input.gap,
        input.tool_radius,
    );
    let ys = nest::candidate_axis(
        input.margin,
        placed.iter().map(|item| item.pose.y + item.pose.height),
        input.keep_out.iter().map(|rect| rect.max_y),
        input.gap,
        input.tool_radius,
    );
    for y in &ys {
        for x in &xs {
            raw.push((*x, *y));
        }
    }
    for item in placed {
        for poly in &item.collision {
            push_vertex_pairs(&mut raw, &poly.outer, &prepared, input.gap);
            for hole in &poly.holes {
                push_vertex_pairs(&mut raw, hole, &prepared, input.gap);
            }
        }
    }
    let need = input.tool_radius + input.gap;
    for rect in &input.keep_out {
        let corners = [(rect.min_x, rect.min_y), (rect.max_x, rect.min_y), (rect.max_x, rect.max_y), (rect.min_x, rect.max_y)];
        push_vertex_pairs(&mut raw, &corners, &prepared, need);
    }
    if raw.len() > MAX_CANDIDATES {
        return Err(nest::NestError(format!("nest: too many placement candidates: {} > {MAX_CANDIDATES}", raw.len())));
    }
    let unique = order_candidates(raw);
    for (x, y) in unique {
        for shape in &prepared {
            let collision = translate(&shape.collision, x, y);
            let sheet = translate(&shape.sheet, x, y);
            if pose_fits(input, placed, x, y, shape.width, shape.height, &collision, &sheet)? {
                return Ok(Some(Placed {
                    pose: Placement { name: part.name.clone(), x, y, rotation_deg: shape.rotation_deg, width: shape.width, height: shape.height },
                    collision,
                }));
            }
        }
    }
    Ok(None)
}

/// Lowest Y, then lowest X. The order is `total_cmp`, which is transitive.
///
/// Near-duplicate poses are dropped afterwards. Comparing them as equal inside `sort_by`
/// is not a total order: a chain of values each inside the float-key band of its neighbour
/// can have ends that are not equal, and the debug sort panics.
pub(crate) fn order_candidates(mut raw: Vec<(f64, f64)>) -> Vec<(f64, f64)> {
    raw.sort_by(|left, right| left.1.total_cmp(&right.1).then(left.0.total_cmp(&right.0)));
    let mut unique = Vec::new();
    for pose in raw {
        if unique.last().is_some_and(|prev: &(f64, f64)| {
            campanion_geom::cmp_float_key(prev.0, pose.0).then(campanion_geom::cmp_float_key(prev.1, pose.1)).is_eq()
        }) {
            continue;
        }
        unique.push(pose);
    }
    unique
}

fn push_vertex_pairs(raw: &mut Vec<(f64, f64)>, fixed: &[(f64, f64)], prepared: &[Prepared], clearance: f64) {
    for point in fixed {
        for shape in prepared {
            for poly in &shape.collision {
                for vertex in poly.outer.iter().chain(poly.holes.iter().flatten()) {
                    raw.push((point.0 - vertex.0, point.1 - vertex.1));
                    if clearance > 0.0 {
                        raw.push((point.0 - vertex.0 + clearance, point.1 - vertex.1));
                        raw.push((point.0 - vertex.0, point.1 - vertex.1 + clearance));
                        raw.push((point.0 - vertex.0 + clearance, point.1 - vertex.1 + clearance));
                    }
                }
            }
        }
    }
}

fn pose_fits(
    input: &PackInput,
    placed: &[Placed],
    x: f64,
    y: f64,
    width: f64,
    height: f64,
    collision: &[RegionPoly],
    sheet: &[RegionPoly],
) -> Result<bool, nest::NestError> {
    // The placed box is the true extent, arc bulge included. Chord vertices sit inside that
    // box, so they are not enough on their own. The grown outline is only for neighbours.
    if !nest::inside_margin(input, x, y, width, height) || !on_sheet(input, sheet) {
        return Ok(false);
    }
    for item in placed {
        if regions_conflict(collision, &item.collision, input.gap)? {
            return Ok(false);
        }
    }
    let need = input.tool_radius + input.gap;
    for rect in &input.keep_out {
        if regions_conflict(collision, &keep_poly(rect), need)? {
            return Ok(false);
        }
    }
    Ok(true)
}

fn on_sheet(input: &PackInput, polys: &[RegionPoly]) -> bool {
    polys.iter().all(|poly| ring_inside(input, &poly.outer) && poly.holes.iter().all(|hole| ring_inside(input, hole)))
}

fn ring_inside(input: &PackInput, ring: &[(f64, f64)]) -> bool {
    ring.iter().all(|(x, y)| {
        *x >= input.margin - FIT_EPS_MM
            && *y >= input.margin - FIT_EPS_MM
            && *x <= input.sheet_width - input.margin + FIT_EPS_MM
            && *y <= input.sheet_height - input.margin + FIT_EPS_MM
    })
}

fn keep_poly(rect: &PackRect) -> Vec<RegionPoly> {
    vec![RegionPoly {
        outer: vec![(rect.min_x, rect.min_y), (rect.max_x, rect.min_y), (rect.max_x, rect.max_y), (rect.min_x, rect.max_y)],
        holes: Vec::new(),
    }]
}

fn hole_order_error(inner: &str, host: &str) -> nest::NestError {
    nest::NestError(format!(
        "nest: part `{inner}` sits inside a hole of `{host}`. Cutting that hole would free the slug before `{inner}` is cut, and this nest cannot put `{inner}` first. Refusing the nest"
    ))
}

/// True when `inner` has filled area inside a hole of `host`. Edge contact with no area is not a hit.
fn part_in_hole(inner: &[RegionPoly], host: &[RegionPoly]) -> Result<bool, nest::NestError> {
    for region in host {
        for hole in &region.holes {
            let void = RegionPoly { outer: hole.clone(), holes: Vec::new() };
            for piece in inner {
                if areas_overlap(piece, &void)? {
                    return Ok(true);
                }
            }
        }
    }
    Ok(false)
}

fn regions_conflict(left: &[RegionPoly], right: &[RegionPoly], gap: f64) -> Result<bool, nest::NestError> {
    for a in left {
        for b in right {
            if polys_conflict(a, b, gap)? {
                return Ok(true);
            }
        }
    }
    Ok(false)
}

fn polys_conflict(a: &RegionPoly, b: &RegionPoly, gap: f64) -> Result<bool, nest::NestError> {
    if areas_overlap(a, b)? {
        return Ok(true);
    }
    if gap <= FIT_EPS_MM {
        return Ok(false);
    }
    Ok(boundary_distance(a, b) + FIT_EPS_MM < gap)
}

/// True when the filled areas share a positive area. Edge contact with no area is false.
pub(crate) fn areas_overlap(a: &RegionPoly, b: &RegionPoly) -> Result<bool, nest::NestError> {
    let tolerance = Tolerance::new(1.0e-6, 1.0e-6).map_err(|err| nest::NestError(format!("nest: {err}")))?;
    let left = poly_region(a, &tolerance)?;
    let right = poly_region(b, &tolerance)?;
    let parts = boolean_regions(BooleanOp::Intersection, &left, &right, &tolerance).map_err(|err| nest::NestError(format!("nest: {err}")))?;
    let mut area = 0.0;
    for part in &parts {
        area += part.area().map_err(|err| nest::NestError(format!("nest: {err}")))?.abs();
    }
    Ok(area > 1.0e-6)
}

fn poly_region(poly: &RegionPoly, tolerance: &Tolerance) -> Result<Region, nest::NestError> {
    let outer = ring_contour(&poly.outer, tolerance)?;
    let mut holes = Vec::new();
    for hole in &poly.holes {
        holes.push(ring_contour(hole, tolerance)?);
    }
    Region::try_new(outer, holes, tolerance).map_err(|err| nest::NestError(format!("nest: {err}")))
}

fn ring_contour(points: &[(f64, f64)], tolerance: &Tolerance) -> Result<Contour, nest::NestError> {
    if points.len() < 3 {
        return Err(nest::NestError("nest outline needs at least three corners".to_string()));
    }
    let mut segments = Vec::new();
    let count = points.len();
    for index in 0..count {
        let Some(start) = points.get(index) else {
            continue;
        };
        let Some(end) = points.get((index + 1) % count) else {
            continue;
        };
        if hypot(*start, *end) <= FIT_EPS_MM {
            continue;
        }
        let a = Point::new(start.0, start.1).map_err(|err| nest::NestError(format!("nest: {err}")))?;
        let b = Point::new(end.0, end.1).map_err(|err| nest::NestError(format!("nest: {err}")))?;
        let line = Line::new(a, b).map_err(|err| nest::NestError(format!("nest: {err}")))?;
        segments.push(Segment::Line(line));
    }
    if segments.len() < 3 {
        return Err(nest::NestError("nest outline needs at least three corners".to_string()));
    }
    Contour::try_new(segments, true, tolerance).map_err(|err| nest::NestError(format!("nest: {err}")))
}

fn boundary_distance(a: &RegionPoly, b: &RegionPoly) -> f64 {
    let mut best = f64::INFINITY;
    let a_rings = std::iter::once(a.outer.as_slice()).chain(a.holes.iter().map(Vec::as_slice));
    let b_rings: Vec<&[(f64, f64)]> = std::iter::once(b.outer.as_slice()).chain(b.holes.iter().map(Vec::as_slice)).collect();
    for left in a_rings {
        for right in &b_rings {
            best = best.min(ring_distance(left, right));
        }
    }
    best
}

fn ring_distance(left: &[(f64, f64)], right: &[(f64, f64)]) -> f64 {
    let mut best = f64::INFINITY;
    let n = left.len();
    let m = right.len();
    for i in 0..n {
        let (Some(a), Some(b)) = (left.get(i), left.get((i + 1) % n)) else {
            continue;
        };
        for j in 0..m {
            let (Some(c), Some(d)) = (right.get(j), right.get((j + 1) % m)) else {
                continue;
            };
            best = best.min(seg_distance(*a, *b, *c, *d));
        }
    }
    best
}

fn seg_distance(a: (f64, f64), b: (f64, f64), c: (f64, f64), d: (f64, f64)) -> f64 {
    point_seg(c, d, a).min(point_seg(c, d, b)).min(point_seg(a, b, c)).min(point_seg(a, b, d))
}

fn point_seg(a: (f64, f64), b: (f64, f64), point: (f64, f64)) -> f64 {
    let abx = b.0 - a.0;
    let aby = b.1 - a.1;
    let len2 = abx * abx + aby * aby;
    if len2 <= 1.0e-24 {
        return hypot(point, a);
    }
    let t = ((point.0 - a.0) * abx + (point.1 - a.1) * aby) / len2;
    let t = t.clamp(0.0, 1.0);
    hypot(point, (a.0 + abx * t, a.1 + aby * t))
}

fn hypot(a: (f64, f64), b: (f64, f64)) -> f64 {
    (a.0 - b.0).hypot(a.1 - b.1)
}

fn translate(polys: &[RegionPoly], x: f64, y: f64) -> Vec<RegionPoly> {
    polys
        .iter()
        .map(|poly| RegionPoly {
            outer: poly.outer.iter().map(|point| (point.0 + x, point.1 + y)).collect(),
            holes: poly.holes.iter().map(|hole| hole.iter().map(|point| (point.0 + x, point.1 + y)).collect()).collect(),
        })
        .collect()
}

fn prepare(part: &PackPart) -> Result<Vec<Prepared>, nest::NestError> {
    let mut prepared = Vec::with_capacity(part.rotations_deg.len());
    for rotation in &part.rotations_deg {
        let (width, height) = nest::placed_size(part.width, part.height, *rotation);
        let rectangle = vec![RegionPoly {
            outer: vec![
                (part.origin_x, part.origin_y),
                (part.origin_x + part.width, part.origin_y),
                (part.origin_x + part.width, part.origin_y + part.height),
                (part.origin_x, part.origin_y + part.height),
            ],
            holes: Vec::new(),
        }];
        let collision_source = if part.regions.is_empty() { rectangle.clone() } else { part.regions.clone() };
        // Empty sheet means the caller stored only the collision outline, which is also the true one.
        let sheet_source = if part.sheet.is_empty() { collision_source.clone() } else { part.sheet.clone() };
        let min_x = part.origin_x;
        let min_y = part.origin_y;
        let max_x = part.origin_x + part.width;
        let max_y = part.origin_y + part.height;
        let (rot_min_x, rot_min_y) = nest::rotated_aabb_min(min_x, min_y, max_x, max_y, *rotation);
        let center_x = (min_x + max_x) * 0.5;
        let center_y = (min_y + max_y) * 0.5;
        let map_point = |x: f64, y: f64| -> (f64, f64) {
            let (rx, ry) = nest::rotate_xy(x - center_x, y - center_y, *rotation);
            (center_x + rx - rot_min_x, center_y + ry - rot_min_y)
        };
        let map_polys = |source: &[RegionPoly]| -> Vec<RegionPoly> {
            source
                .iter()
                .map(|poly| RegionPoly {
                    outer: poly.outer.iter().map(|point| map_point(point.0, point.1)).collect(),
                    holes: poly.holes.iter().map(|hole| hole.iter().map(|point| map_point(point.0, point.1)).collect()).collect(),
                })
                .collect()
        };
        prepared.push(Prepared { rotation_deg: *rotation, width, height, collision: map_polys(&collision_source), sheet: map_polys(&sheet_source) });
    }
    if prepared.is_empty() {
        return Err(nest::NestError(format!("nest: part `{}` has no rotation", part.name)));
    }
    Ok(prepared)
}

fn ring_points(contour: &Contour, tolerance: &Tolerance) -> Result<Vec<(f64, f64)>, String> {
    let mut points = Vec::new();
    for segment in contour.segments() {
        match *segment {
            Segment::Line(line) => push_point(&mut points, line.start())?,
            Segment::Arc(arc) => sample_arc(arc, tolerance, &mut points)?,
        }
    }
    if let Some(segment) = contour.segments().last() {
        push_point(&mut points, segment.end())?;
    }
    if points.len() >= 2
        && let (Some(first), Some(last)) = (points.first().copied(), points.last().copied())
        && hypot(first, last) <= FIT_EPS_MM
    {
        points.pop();
    }
    let _ = tolerance;
    Ok(points)
}

fn sample_arc(arc: Arc, tolerance: &Tolerance, points: &mut Vec<(f64, f64)>) -> Result<(), String> {
    let chord = if tolerance.chord() > 0.0 { tolerance.chord() } else { tolerance.linear() };
    if !(chord.is_finite() && chord > 0.0) {
        return Err("nest contour needs a positive chord tolerance to sample an arc".into());
    }
    let steps = arc_steps(arc, chord)?;
    push_point(points, arc.start_point())?;
    for index in 1..steps {
        let t = f64::from(index as u32) / f64::from(steps as u32);
        push_point(points, arc.point_at(t))?;
    }
    Ok(())
}

fn arc_steps(arc: Arc, chord: f64) -> Result<usize, String> {
    let radius = arc.radius();
    let sweep = arc.sweep().abs();
    if radius <= chord {
        return Ok(1);
    }
    let ratio = (1.0 - chord / radius).clamp(-1.0, 1.0);
    let half = ratio.acos();
    if !half.is_finite() || half <= 0.0 {
        return Err("nest could not sample an arc".into());
    }
    let count = (sweep / (2.0 * half).max(1.0e-6)).ceil();
    if !count.is_finite() || !(1.0..=4_096.0).contains(&count) {
        return Err("nest arc needs more samples than the chord tolerance allows".into());
    }
    Ok((count as usize).max(1))
}

fn push_point(points: &mut Vec<(f64, f64)>, point: Point) -> Result<(), String> {
    let next = (point.x(), point.y());
    if points.last().is_some_and(|prev| hypot(*prev, next) <= FIT_EPS_MM) {
        return Ok(());
    }
    if points.len() >= MAX_RING_POINTS {
        return Err(format!("nest contour has more than {MAX_RING_POINTS} corners"));
    }
    points.push(next);
    Ok(())
}
