//! Deterministic true-shape nesting on one sheet.
//!
//! Parts are still placed in input order. The first pose that fits wins: lowest Y, then lowest
//! X, then rotation index, the same order as the rectangle packer. A pose fits when every
//! vertex is inside the sheet margin, the filled regions do not overlap, and the boundaries
//! are at least `gap` apart (keep-outs use `tool_radius + gap`). The search is the rectangle
//! packer's bottom-left candidates plus translations that put a vertex of the moving part on a
//! vertex of a part already placed. It is not a yield optimiser. Open contours fall back to
//! the axis-aligned rectangle so a stray line cannot overlap a neighbour.
//!
//! Arcs are chorded at the job chord tolerance (or the linear tolerance when the chord is 0).
//! The toolpaths themselves stay exact; only the packer's collision outline is chorded, and it
//! is grown by that tolerance so the true arc cannot cross a neighbour.

use campanion_geom::{Arc, Contour, Point, Segment, Tolerance, contours_to_regions, offset_region};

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
    /// Polygons with the axis-aligned bounds minimum at the origin.
    polys: Vec<RegionPoly>,
}

struct Placed {
    pose: Placement,
    polys: Vec<RegionPoly>,
}

/// Closed contours become regions. An open contour, or a shape with no area, is `Ok(empty)`
/// so the packer uses the rectangle instead.
pub(crate) fn regions_from_contours(name: &str, contours: &[Contour], tolerance: &Tolerance) -> Result<Vec<RegionPoly>, CliError> {
    if contours.is_empty() || contours.iter().any(|contour| !contour.is_closed()) {
        return Ok(Vec::new());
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
    let mut regions = contours_to_regions(&oriented, tolerance).map_err(|err| CliError::run(format!("nest part `{name}`: {err}")))?;
    if contours.iter().any(|contour| contour.segments().iter().any(|segment| matches!(segment, Segment::Arc(_)))) {
        let grow = if tolerance.chord() > 0.0 { tolerance.chord() } else { tolerance.linear() };
        if !(grow.is_finite() && grow > 0.0) {
            return Err(CliError::run(format!("nest part `{name}` needs a positive chord tolerance to outline an arc")));
        }
        let mut grown = Vec::new();
        for region in &regions {
            // Negative offset expands the filled area, so a chorded arc cannot cross a neighbour.
            grown.extend(offset_region(region, -grow, tolerance).map_err(|err| CliError::run(format!("nest part `{name}`: {err}")))?);
        }
        regions = grown;
    }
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
        let polys = translate(&shape.polys, place.x, place.y);
        if !on_sheet(input, &polys) {
            return Err(nest::NestError(format!("nest: part `{}` lies outside the sheet", part.name)));
        }
        placed.push(polys);
    }
    for index in 0..placed.len() {
        let Some(polys) = placed.get(index) else {
            continue;
        };
        for other_index in (index + 1)..placed.len() {
            let Some(other) = placed.get(other_index) else {
                continue;
            };
            if regions_conflict(polys, other, input.gap) {
                let a = placements.get(index).map(|item| item.name.as_str()).unwrap_or("");
                let b = placements.get(other_index).map(|item| item.name.as_str()).unwrap_or("");
                return Err(nest::NestError(format!("nest: parts `{a}` and `{b}` are closer than the gap ({} mm)", input.gap)));
            }
        }
        let need = input.tool_radius + input.gap;
        for rect in &input.keep_out {
            if regions_conflict(polys, &keep_poly(rect), need) {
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
        for poly in &item.polys {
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
    raw.sort_by(|left, right| campanion_geom::cmp_float_key(left.1, right.1).then(campanion_geom::cmp_float_key(left.0, right.0)));
    let mut unique = Vec::new();
    for pose in raw {
        if unique.last().is_some_and(|prev: &(f64, f64)| {
            campanion_geom::cmp_float_key(prev.0, pose.0).then(campanion_geom::cmp_float_key(prev.1, pose.1)).is_eq()
        }) {
            continue;
        }
        unique.push(pose);
    }
    for (x, y) in unique {
        for shape in &prepared {
            let polys = translate(&shape.polys, x, y);
            if pose_fits(input, placed, &polys) {
                return Ok(Some(Placed {
                    pose: Placement { name: part.name.clone(), x, y, rotation_deg: shape.rotation_deg, width: shape.width, height: shape.height },
                    polys,
                }));
            }
        }
    }
    Ok(None)
}

fn push_vertex_pairs(raw: &mut Vec<(f64, f64)>, fixed: &[(f64, f64)], prepared: &[Prepared], clearance: f64) {
    for point in fixed {
        for shape in prepared {
            for poly in &shape.polys {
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

fn pose_fits(input: &PackInput, placed: &[Placed], polys: &[RegionPoly]) -> bool {
    if !on_sheet(input, polys) {
        return false;
    }
    for item in placed {
        if regions_conflict(polys, &item.polys, input.gap) {
            return false;
        }
    }
    let need = input.tool_radius + input.gap;
    for rect in &input.keep_out {
        if regions_conflict(polys, &keep_poly(rect), need) {
            return false;
        }
    }
    true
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

fn regions_conflict(left: &[RegionPoly], right: &[RegionPoly], gap: f64) -> bool {
    for a in left {
        for b in right {
            if polys_conflict(a, b, gap) {
                return true;
            }
        }
    }
    false
}

fn polys_conflict(a: &RegionPoly, b: &RegionPoly, gap: f64) -> bool {
    if filled_overlap(a, b) {
        return true;
    }
    if gap <= FIT_EPS_MM {
        return false;
    }
    boundary_distance(a, b) + FIT_EPS_MM < gap
}

fn filled_overlap(a: &RegionPoly, b: &RegionPoly) -> bool {
    if a.outer.iter().any(|point| strictly_filled(b, *point)) || b.outer.iter().any(|point| strictly_filled(a, *point)) {
        return true;
    }
    // A shape can sit entirely in the other's material with every vertex on the boundary.
    if centroid(&a.outer).is_some_and(|point| strictly_filled(b, point)) || centroid(&b.outer).is_some_and(|point| strictly_filled(a, point)) {
        return true;
    }
    let a_rings = std::iter::once(a.outer.as_slice()).chain(a.holes.iter().map(Vec::as_slice));
    let b_rings: Vec<&[(f64, f64)]> = std::iter::once(b.outer.as_slice()).chain(b.holes.iter().map(Vec::as_slice)).collect();
    for ring in a_rings {
        for other in &b_rings {
            if rings_cross(ring, other) {
                return true;
            }
        }
    }
    false
}

fn centroid(ring: &[(f64, f64)]) -> Option<(f64, f64)> {
    let n = ring.len();
    if n < 3 {
        return None;
    }
    let mut twice = 0.0;
    let mut cx = 0.0;
    let mut cy = 0.0;
    for index in 0..n {
        let (Some(a), Some(b)) = (ring.get(index), ring.get((index + 1) % n)) else {
            continue;
        };
        let cross = a.0 * b.1 - b.0 * a.1;
        twice += cross;
        cx += (a.0 + b.0) * cross;
        cy += (a.1 + b.1) * cross;
    }
    if twice.abs() <= 1.0e-12 {
        return None;
    }
    Some((cx / (3.0 * twice), cy / (3.0 * twice)))
}

fn strictly_filled(poly: &RegionPoly, point: (f64, f64)) -> bool {
    strictly_inside(&poly.outer, point) && poly.holes.iter().all(|hole| !strictly_inside(hole, point))
}

fn strictly_inside(ring: &[(f64, f64)], point: (f64, f64)) -> bool {
    if near_ring(ring, point) {
        return false;
    }
    let mut crossings = 0i32;
    let n = ring.len();
    for index in 0..n {
        let (Some(a), Some(b)) = (ring.get(index), ring.get((index + 1) % n)) else {
            continue;
        };
        if (a.1 > point.1) != (b.1 > point.1) {
            let denom = b.1 - a.1;
            if denom.abs() <= f64::EPSILON {
                continue;
            }
            let x = a.0 + (point.1 - a.1) * (b.0 - a.0) / denom;
            if point.0 < x {
                crossings += 1;
            }
        }
    }
    crossings % 2 == 1
}

fn near_ring(ring: &[(f64, f64)], point: (f64, f64)) -> bool {
    let n = ring.len();
    for index in 0..n {
        let (Some(a), Some(b)) = (ring.get(index), ring.get((index + 1) % n)) else {
            continue;
        };
        if point_seg(*a, *b, point) <= FIT_EPS_MM {
            return true;
        }
    }
    false
}

fn rings_cross(left: &[(f64, f64)], right: &[(f64, f64)]) -> bool {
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
            if proper_cross(*a, *b, *c, *d) {
                return true;
            }
        }
    }
    false
}

fn proper_cross(a: (f64, f64), b: (f64, f64), c: (f64, f64), d: (f64, f64)) -> bool {
    let o1 = orient(a, b, c);
    let o2 = orient(a, b, d);
    let o3 = orient(c, d, a);
    let o4 = orient(c, d, b);
    o1 * o2 < 0.0 && o3 * o4 < 0.0
}

fn orient(a: (f64, f64), b: (f64, f64), c: (f64, f64)) -> f64 {
    (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)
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
        let source = if part.regions.is_empty() {
            vec![RegionPoly {
                outer: vec![
                    (part.origin_x, part.origin_y),
                    (part.origin_x + part.width, part.origin_y),
                    (part.origin_x + part.width, part.origin_y + part.height),
                    (part.origin_x, part.origin_y + part.height),
                ],
                holes: Vec::new(),
            }]
        } else {
            part.regions.clone()
        };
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
        let polys = source
            .iter()
            .map(|poly| RegionPoly {
                outer: poly.outer.iter().map(|point| map_point(point.0, point.1)).collect(),
                holes: poly.holes.iter().map(|hole| hole.iter().map(|point| map_point(point.0, point.1)).collect()).collect(),
            })
            .collect();
        prepared.push(Prepared { rotation_deg: *rotation, width, height, polys });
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
