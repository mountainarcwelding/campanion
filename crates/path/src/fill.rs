//! Laser vector fill of closed shapes: hatch lines, inward offsets, or both.
//!
//! The beam centre stays `inset` inside the boundary (half a kerf when the tool has one).
//! Hatch lines are parallel, spaced by `step`, and clipped to that region, including holes.
//! Offset fill traces the boundary and then each inward offset by `step`. This is not a
//! raster and it does not read an image. A missing step is rejected by the caller; this
//! function refuses a non-positive step.

use campanion_geom::{Arc, Contour, Point, Region, Segment, Tolerance, contours_to_regions, offset_region};

use crate::Result;
use crate::check::{finite, invalid, non_negative, positive};

/// Largest number of hatch lines or offset rings in one fill.
const MAX_FILL_PATHS: usize = 4_096;

/// Join hatch hits that land on the same vertex, in millimetres.
const HIT_JOIN_MM: f64 = 1.0e-7;

/// Which curves fill the shape.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FillStyle {
    /// Parallel lines at `angle` radians from +X.
    Hatch,
    /// The boundary, then successive inward offsets.
    Offset,
    /// Offset rings, then a hatch of the same inset region.
    Both,
}

/// Fill parameters. Lengths are millimetres. `angle` is radians.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FillSpec {
    /// Hatch, offset, or both.
    pub style: FillStyle,
    /// Distance between hatch lines, or between offset rings.
    pub step: f64,
    /// Hatch direction, radians from +X. Ignored by offset-only fills.
    pub angle: f64,
    /// How far the beam centre stays inside the boundary. Zero follows the boundary.
    pub inset: f64,
}

/// One laser pass. `closed` returns to the first point.
#[derive(Clone, Debug, PartialEq)]
pub struct FillPath {
    /// Points in travel order, millimetres.
    pub points: Vec<Point>,
    /// True when the pass is a closed ring.
    pub closed: bool,
}

/// Fill every closed contour. Even nesting depth is material and the next depth is a hole.
pub fn plan_vector_fill(contours: &[Contour], spec: &FillSpec, tolerance: &Tolerance) -> Result<Vec<FillPath>> {
    positive(spec.step, "fill step")?;
    finite(spec.angle, "fill angle")?;
    non_negative(spec.inset, "fill inset")?;
    if contours.is_empty() {
        return Err(invalid("laser fill has no contour"));
    }
    for contour in contours {
        if !contour.is_closed() {
            return Err(invalid("laser fill contour is open"));
        }
    }
    // A clockwise outline is still material. `contours_to_regions` drops a negative
    // contour that nothing contains, which is how an SVG Y-flip draws a square.
    let mut oriented = Vec::with_capacity(contours.len());
    let mut has_arc = false;
    for contour in contours {
        if contour.segments().iter().any(|segment| matches!(segment, Segment::Arc(_))) {
            has_arc = true;
        }
        let area = contour.signed_area()?;
        if area < 0.0 {
            oriented.push(contour.reversed());
        } else {
            oriented.push(contour.clone());
        }
    }
    // A chord of an arc lies on the hole side of the curve by up to the chord tolerance.
    // Inset the whole shape by that much more, straight edges included. A local inset only
    // next to the arc can still nick the curve at the junction, so the extra clearance is
    // the same chord tolerance on every edge. The beam centre stays at least `inset`
    // (half the kerf) off the true boundary, and a hole is never entered.
    let mut spec = *spec;
    if has_arc {
        let chord = if tolerance.chord() > 0.0 { tolerance.chord() } else { tolerance.linear() };
        if !(chord.is_finite() && chord > 0.0) {
            return Err(invalid("laser fill needs a positive chord tolerance to keep an arc off the boundary"));
        }
        spec.inset += chord;
    }
    let regions = contours_to_regions(&oriented, tolerance)?;
    if regions.is_empty() {
        return Err(invalid("laser fill has no closed area"));
    }
    let mut paths = Vec::new();
    for region in &regions {
        let inset = inset_regions(region, spec.inset, tolerance)?;
        if inset.is_empty() {
            return Err(invalid("laser fill does not fit inside the shape after the kerf inset"));
        }
        match spec.style {
            FillStyle::Hatch => {
                for piece in &inset {
                    hatch_region(piece, &spec, tolerance, &mut paths)?;
                }
            }
            FillStyle::Offset => offset_regions(&inset, spec.step, tolerance, &mut paths)?,
            FillStyle::Both => {
                offset_regions(&inset, spec.step, tolerance, &mut paths)?;
                for piece in &inset {
                    hatch_region(piece, &spec, tolerance, &mut paths)?;
                }
            }
        }
    }
    if paths.is_empty() {
        return Err(invalid("laser fill produced no cuts"));
    }
    if paths.len() > MAX_FILL_PATHS {
        return Err(invalid(format!("too many fill paths: limit is {MAX_FILL_PATHS}")));
    }
    Ok(paths)
}

fn inset_regions(region: &Region, inset: f64, tolerance: &Tolerance) -> Result<Vec<Region>> {
    if inset == 0.0 {
        return Ok(vec![region.clone()]);
    }
    Ok(offset_region(region, inset, tolerance)?)
}

fn offset_regions(regions: &[Region], step: f64, tolerance: &Tolerance, paths: &mut Vec<FillPath>) -> Result<()> {
    let mut current = regions.to_vec();
    let mut guard = 0usize;
    while !current.is_empty() {
        guard += 1;
        if guard > MAX_FILL_PATHS {
            return Err(invalid(format!("too many offset rings: limit is {MAX_FILL_PATHS}")));
        }
        for region in &current {
            push_ring(region.outer(), tolerance, paths)?;
            for hole in region.holes() {
                push_ring(hole, tolerance, paths)?;
            }
        }
        let mut next = Vec::new();
        for region in &current {
            next.extend(offset_region(region, step, tolerance)?);
        }
        current = next;
    }
    Ok(())
}

fn push_ring(contour: &Contour, tolerance: &Tolerance, paths: &mut Vec<FillPath>) -> Result<()> {
    let points = contour_points(contour, tolerance)?;
    if points.len() >= 2 {
        paths.push(FillPath { points, closed: true });
    }
    Ok(())
}

fn hatch_region(region: &Region, spec: &FillSpec, tolerance: &Tolerance, paths: &mut Vec<FillPath>) -> Result<()> {
    let mut edges = Vec::new();
    flatten_edges(region.outer(), spec.angle, tolerance, &mut edges)?;
    for hole in region.holes() {
        flatten_edges(hole, spec.angle, tolerance, &mut edges)?;
    }
    if edges.is_empty() {
        return Err(invalid("laser fill hatch has no boundary"));
    }
    let mut min_y = f64::INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    for (y0, y1) in edges.iter().map(|edge| (edge.y0, edge.y1)) {
        min_y = min_y.min(y0).min(y1);
        max_y = max_y.max(y0).max(y1);
    }
    if !min_y.is_finite() || !max_y.is_finite() || max_y - min_y <= HIT_JOIN_MM {
        return Ok(());
    }
    // Lines sit on the near inset boundary, then every `step`, and on the far boundary.
    // The far line is 1e-9 mm inside the edge so a scanline does not count that corner twice.
    // The user's step is not changed. A last gap shorter than `step` is only the closing edge.
    let top = max_y - 1.0e-9;
    let mut scan_y = min_y;
    let mut count = 0usize;
    let mut reverse = false;
    if top <= min_y {
        return emit_scan(min_y, &edges, spec.angle, false, 0.0, paths);
    }
    loop {
        count += 1;
        if count > MAX_FILL_PATHS {
            return Err(invalid(format!("too many fill lines: limit is {MAX_FILL_PATHS}")));
        }
        let at_top = (top - scan_y).abs() <= 1.0e-12;
        let inward = if scan_y <= (min_y + max_y) * 0.5 { 1.0e-6 } else { -1.0e-6 };
        emit_scan(scan_y, &edges, spec.angle, reverse, inward, paths)?;
        if at_top {
            break;
        }
        reverse = !reverse;
        let next = scan_y + spec.step;
        scan_y = if next >= top { top } else { next };
    }
    Ok(())
}

struct ScanEdge {
    x0: f64,
    y0: f64,
    x1: f64,
    y1: f64,
}

fn flatten_edges(contour: &Contour, angle: f64, tolerance: &Tolerance, edges: &mut Vec<ScanEdge>) -> Result<()> {
    let points = contour_points(contour, tolerance)?;
    if points.len() < 2 {
        return Ok(());
    }
    let mut prev = scan_of(points[0], angle)?;
    for point in points.iter().skip(1) {
        let next = scan_of(*point, angle)?;
        edges.push(ScanEdge { x0: prev.0, y0: prev.1, x1: next.0, y1: next.1 });
        prev = next;
    }
    let first = scan_of(points[0], angle)?;
    if (prev.0 - first.0).abs() > HIT_JOIN_MM || (prev.1 - first.1).abs() > HIT_JOIN_MM {
        edges.push(ScanEdge { x0: prev.0, y0: prev.1, x1: first.0, y1: first.1 });
    }
    Ok(())
}

fn contour_points(contour: &Contour, tolerance: &Tolerance) -> Result<Vec<Point>> {
    let mut points = Vec::new();
    for segment in contour.segments() {
        match *segment {
            Segment::Line(line) => push_point(&mut points, line.start())?,
            Segment::Arc(arc) => sample_arc(arc, tolerance, &mut points)?,
        }
    }
    if let Some(segment) = contour.segments().last() {
        let end = segment.end();
        if points.last().is_none_or(|prev| prev.distance(end) > HIT_JOIN_MM) {
            push_point(&mut points, end)?;
        }
    }
    if points.len() >= 2
        && let (Some(first), Some(last)) = (points.first().copied(), points.last().copied())
        && first.distance(last) <= HIT_JOIN_MM
    {
        points.pop();
    }
    Ok(points)
}

fn sample_arc(arc: Arc, tolerance: &Tolerance, points: &mut Vec<Point>) -> Result<()> {
    let chord = if tolerance.chord() > 0.0 { tolerance.chord() } else { tolerance.linear() };
    if !(chord.is_finite() && chord > 0.0) {
        return Err(invalid("laser fill needs a positive chord tolerance to sample an arc"));
    }
    let radius = arc.radius();
    let sweep = arc.sweep().abs();
    let steps = if radius <= chord {
        1
    } else {
        let ratio = (1.0 - chord / radius).clamp(-1.0, 1.0);
        let half = ratio.acos();
        if !half.is_finite() || half <= 0.0 {
            return Err(invalid("laser fill could not sample an arc"));
        }
        let step = (2.0 * half).max(1.0e-6);
        let count = (sweep / step).ceil();
        if !count.is_finite() || !(1.0..=4_096.0).contains(&count) {
            return Err(invalid("laser fill arc needs more samples than the chord tolerance allows"));
        }
        (count as usize).max(1)
    };
    push_point(points, arc.start_point())?;
    for index in 1..steps {
        let t = f64::from(index as u32) / f64::from(steps as u32);
        push_point(points, arc.point_at(t))?;
    }
    Ok(())
}

fn push_point(points: &mut Vec<Point>, point: Point) -> Result<()> {
    if points.last().is_some_and(|prev| prev.distance(point) <= HIT_JOIN_MM) {
        return Ok(());
    }
    points.push(point);
    Ok(())
}

fn scan_of(point: Point, angle: f64) -> Result<(f64, f64)> {
    let (sin_a, cos_a) = angle.sin_cos();
    Ok((point.x() * cos_a + point.y() * sin_a, -point.x() * sin_a + point.y() * cos_a))
}

fn world_of(x: f64, y: f64, angle: f64) -> Result<Point> {
    let (sin_a, cos_a) = angle.sin_cos();
    Point::new(x * cos_a - y * sin_a, x * sin_a + y * cos_a).map_err(|err| invalid(err.to_string()))
}

fn emit_scan(scan_y: f64, edges: &[ScanEdge], angle: f64, reverse: bool, inward: f64, paths: &mut Vec<FillPath>) -> Result<()> {
    let mut used = scan_y;
    let mut hits = scan_hits(scan_y, edges)?;
    // A line exactly on a rounded corner can touch once. Step 1e-6 mm into the region and retry.
    if hits.len() % 2 != 0 && inward != 0.0 {
        used = scan_y + inward;
        hits = scan_hits(used, edges)?;
    }
    if hits.len() % 2 != 0 {
        return Err(invalid(format!("laser fill hatch crossed the boundary an odd number of times at scan {scan_y}")));
    }
    let mut index = 0usize;
    while index + 1 < hits.len() {
        let (Some(&x0), Some(&x1)) = (hits.get(index), hits.get(index + 1)) else {
            break;
        };
        index += 2;
        if (x1 - x0).abs() <= HIT_JOIN_MM {
            continue;
        }
        let (from_x, to_x) = if reverse { (x1, x0) } else { (x0, x1) };
        let from = world_of(from_x, used, angle)?;
        let to = world_of(to_x, used, angle)?;
        paths.push(FillPath { points: vec![from, to], closed: false });
    }
    Ok(())
}

fn scan_hits(scan_y: f64, edges: &[ScanEdge]) -> Result<Vec<f64>> {
    let mut hits = Vec::new();
    for edge in edges {
        let dy = edge.y1 - edge.y0;
        if dy.abs() <= HIT_JOIN_MM {
            continue;
        }
        let (y_lo, y_hi) = if edge.y0 < edge.y1 { (edge.y0, edge.y1) } else { (edge.y1, edge.y0) };
        if scan_y < y_lo || scan_y >= y_hi {
            continue;
        }
        let t = (scan_y - edge.y0) / dy;
        if !t.is_finite() {
            return Err(invalid("laser fill hatch hit is not finite"));
        }
        hits.push(edge.x0 + t * (edge.x1 - edge.x0));
    }
    hits.sort_by(cmp_float);
    let mut merged = Vec::new();
    for hit in hits {
        if !hit.is_finite() {
            return Err(invalid("laser fill hatch hit is not finite"));
        }
        if merged.last().is_some_and(|prev: &f64| (hit - *prev).abs() <= HIT_JOIN_MM) {
            continue;
        }
        merged.push(hit);
    }
    Ok(merged)
}

fn cmp_float(left: &f64, right: &f64) -> std::cmp::Ordering {
    campanion_geom::cmp_float_key(*left, *right)
}

#[cfg(test)]
mod tests {
    use super::*;
    use campanion_geom::{Arc, Containment, Line, Point, Segment};

    fn tol() -> Tolerance {
        Tolerance::new(1.0e-6, 1.0e-6).unwrap()
    }

    fn circle(cx: f64, cy: f64, radius: f64, tolerance: &Tolerance) -> Contour {
        let center = Point::new(cx, cy).unwrap();
        let right = Arc::new(center, radius, 0.0, std::f64::consts::PI).unwrap();
        let left = Arc::new(center, radius, std::f64::consts::PI, std::f64::consts::PI).unwrap();
        Contour::try_new(vec![Segment::Arc(right), Segment::Arc(left)], true, tolerance).unwrap()
    }

    fn segment_distance_to_point(a: Point, b: Point, x: f64, y: f64) -> f64 {
        let abx = b.x() - a.x();
        let aby = b.y() - a.y();
        let len2 = abx * abx + aby * aby;
        if len2 <= 1.0e-24 {
            return (a.x() - x).hypot(a.y() - y);
        }
        let t = (((x - a.x()) * abx) + ((y - a.y()) * aby)) / len2;
        let t = t.clamp(0.0, 1.0);
        (a.x() + abx * t - x).hypot(a.y() + aby * t - y)
    }

    fn rect(x: f64, y: f64, width: f64, height: f64) -> Contour {
        let p = |px: f64, py: f64| Point::new(px, py).unwrap();
        let line = |a: Point, b: Point| Segment::Line(Line::new(a, b).unwrap());
        let a = p(x, y);
        let b = p(x + width, y);
        let c = p(x + width, y + height);
        let d = p(x, y + height);
        Contour::try_new(vec![line(a, b), line(b, c), line(c, d), line(d, a)], true, &tol()).unwrap()
    }

    fn spec(style: FillStyle, step: f64, angle: f64, inset: f64) -> FillSpec {
        FillSpec { style, step, angle, inset }
    }

    #[test]
    fn hatch_covers_a_square_and_stays_inside() {
        let shape = rect(0.0, 0.0, 10.0, 10.0);
        let paths = plan_vector_fill(std::slice::from_ref(&shape), &spec(FillStyle::Hatch, 2.0, 0.0, 0.0), &tol()).unwrap();
        assert!(paths.len() >= 4, "{:?}", paths.len());
        let mut ys = Vec::new();
        for path in &paths {
            assert!(!path.closed);
            assert_eq!(path.points.len(), 2);
            for point in &path.points {
                let where_ = shape.containment(*point, &tol()).unwrap();
                assert!(matches!(where_, Containment::Inside | Containment::Boundary), "{point:?} {where_:?}");
                assert!((point.y() - path.points[0].y()).abs() < 1.0e-6);
            }
            let mid_x = (path.points[0].x() + path.points[1].x()) * 0.5;
            let mid = Point::new(mid_x, path.points[0].y()).unwrap();
            let where_ = shape.containment(mid, &tol()).unwrap();
            let on_edge = path.points[0].y() <= 1.0e-6 || (10.0 - path.points[0].y()).abs() <= 1.0e-6;
            if on_edge {
                assert!(matches!(where_, Containment::Inside | Containment::Boundary), "{mid:?} {where_:?}");
            } else {
                assert_eq!(where_, Containment::Inside, "{mid:?}");
            }
            ys.push(path.points[0].y());
        }
        ys.sort_by(|a, b| a.total_cmp(b));
        for pair in ys.windows(2) {
            assert!((pair[1] - pair[0] - 2.0).abs() < 1.0e-6, "{ys:?}");
        }
    }

    #[test]
    fn hatch_splits_around_a_hole() {
        let outer = rect(0.0, 0.0, 20.0, 20.0);
        let hole = rect(7.0, 7.0, 6.0, 6.0);
        let paths = plan_vector_fill(&[outer, hole], &spec(FillStyle::Hatch, 2.0, 0.0, 0.0), &tol()).unwrap();
        let band: Vec<_> = paths
            .iter()
            .filter(|path| {
                let y = path.points[0].y();
                (9.0..11.0).contains(&y)
            })
            .collect();
        assert!(band.len() >= 2, "expected the hole to split a scan line, got {}", paths.len());
        for path in band {
            let x0 = path.points[0].x().min(path.points[1].x());
            let x1 = path.points[0].x().max(path.points[1].x());
            let crosses = x0 < 7.0 - 1.0e-6 && x1 > 13.0 + 1.0e-6;
            assert!(!crosses, "segment {x0}..{x1} crosses the hole");
        }
    }

    #[test]
    fn vertical_hatch_covers_both_edges() {
        let shape = rect(0.0, 0.0, 10.0, 10.0);
        let paths = plan_vector_fill(std::slice::from_ref(&shape), &spec(FillStyle::Hatch, 10.0, std::f64::consts::FRAC_PI_2, 0.0), &tol()).unwrap();
        assert_eq!(paths.len(), 2, "{paths:?}");
        let mut xs = Vec::new();
        for path in &paths {
            for point in &path.points {
                xs.push(point.x());
            }
        }
        let min_x = xs.iter().copied().fold(f64::INFINITY, f64::min);
        let max_x = xs.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        assert!((min_x - 0.0).abs() < 1.0e-6, "{min_x}");
        assert!((max_x - 10.0).abs() < 1.0e-6, "{max_x}");
    }

    #[test]
    fn hatch_reaches_both_edges_of_an_inset_square() {
        // step equals the kerf. The region is already inset, so the lines must meet its edges
        // rather than stopping step/2 short.
        let shape = rect(0.0, 0.0, 20.0, 20.0);
        let paths = plan_vector_fill(std::slice::from_ref(&shape), &spec(FillStyle::Hatch, 0.2, 0.0, 0.0), &tol()).unwrap();
        let mut min_y = f64::INFINITY;
        let mut max_y = f64::NEG_INFINITY;
        for path in &paths {
            for point in &path.points {
                min_y = min_y.min(point.y());
                max_y = max_y.max(point.y());
            }
        }
        assert!((min_y - 0.0).abs() < 1.0e-6, "near edge {min_y}");
        assert!((max_y - 20.0).abs() < 1.0e-6, "far edge {max_y}");
    }

    #[test]
    fn arc_chords_stay_outside_the_half_kerf() {
        let tol = Tolerance::with_chord(1.0e-6, 1.0e-6, 0.01).unwrap();
        let outer = rect(0.0, 0.0, 20.0, 20.0);
        let hole = circle(10.0, 10.0, 4.0, &tol);
        // Half kerf 0.1. Without the extra chord inset, a 0.01 mm chord reaches about 0.01 mm
        // inside that clearance.
        let paths = plan_vector_fill(&[outer, hole], &spec(FillStyle::Offset, 1.0, 0.0, 0.1), &tol).unwrap();
        let mut closest = f64::INFINITY;
        for path in &paths {
            let points = &path.points;
            for index in 0..points.len() {
                let Some(a) = points.get(index) else { continue };
                let b = if index + 1 == points.len() { if path.closed { points.first() } else { None } } else { points.get(index + 1) };
                let Some(b) = b else { continue };
                closest = closest.min(segment_distance_to_point(*a, *b, 10.0, 10.0));
            }
        }
        assert!(closest.is_finite(), "no path");
        assert!(closest + 1.0e-4 >= 4.1, "chord came within {closest} of the hole centre; half-kerf clearance is 4.1");
    }

    #[test]
    fn an_arc_insets_straight_edges_by_the_same_chord_tolerance() {
        // Bottom edge at Y = 20. Half a kerf of 0.1 puts a straight hatch at 20.10.
        // One arc elsewhere on the shape insets every edge by the 0.01 mm chord as well.
        let tol = Tolerance::with_chord(1.0e-6, 1.0e-6, 0.01).unwrap();
        let plain = rect(0.0, 20.0, 30.0, 20.0);
        let straight = plan_vector_fill(std::slice::from_ref(&plain), &spec(FillStyle::Hatch, 1.0, 0.0, 0.1), &tol).unwrap();
        let straight_y = lowest_y(&straight);
        assert!((straight_y - 20.10).abs() < 1.0e-6, "straight edge {straight_y}");

        let curved = plan_vector_fill(std::slice::from_ref(&square_with_side_arc(&tol)), &spec(FillStyle::Hatch, 1.0, 0.0, 0.1), &tol).unwrap();
        let curved_y = lowest_y(&curved);
        assert!((curved_y - 20.11).abs() < 1.0e-4, "arc inset the straight edge to {curved_y}");
        for path in &curved {
            for point in &path.points {
                assert!(point.y() + 1.0e-6 >= 20.11, "hatch entered the extra clearance at {point:?}");
            }
        }
    }

    fn lowest_y(paths: &[FillPath]) -> f64 {
        let mut min_y = f64::INFINITY;
        for path in paths {
            for point in &path.points {
                min_y = min_y.min(point.y());
            }
        }
        min_y
    }

    fn square_with_side_arc(tolerance: &Tolerance) -> Contour {
        let p = |x: f64, y: f64| Point::new(x, y).unwrap();
        let line = |a: Point, b: Point| Segment::Line(Line::new(a, b).unwrap());
        let a = p(0.0, 20.0);
        let b = p(30.0, 20.0);
        let c = p(30.0, 40.0);
        let d = p(0.0, 40.0);
        let center = Point::new(30.0, 30.0).unwrap();
        let bulge = Arc::new(center, 10.0, -std::f64::consts::FRAC_PI_2, std::f64::consts::PI).unwrap();
        Contour::try_new(vec![line(a, b), Segment::Arc(bulge), line(c, d), line(d, a)], true, tolerance).unwrap()
    }

    #[test]
    fn offset_rings_step_inward() {
        let shape = rect(0.0, 0.0, 10.0, 10.0);
        let paths = plan_vector_fill(&[shape], &spec(FillStyle::Offset, 2.0, 0.0, 0.0), &tol()).unwrap();
        assert!(paths.len() >= 2, "{:?}", paths.len());
        assert!(paths.iter().all(|path| path.closed));
        let mut spans = Vec::new();
        for path in &paths {
            let mut min_x = f64::INFINITY;
            let mut max_x = f64::NEG_INFINITY;
            for point in &path.points {
                assert!((0.0..=10.0).contains(&point.x()), "{point:?}");
                assert!((0.0..=10.0).contains(&point.y()), "{point:?}");
                min_x = min_x.min(point.x());
                max_x = max_x.max(point.x());
            }
            spans.push(max_x - min_x);
        }
        spans.sort_by(|a, b| a.total_cmp(b));
        let widest = spans.last().copied().unwrap();
        assert!((widest - 10.0).abs() < 0.05, "{spans:?}");
        assert!(spans.iter().any(|span| (*span - 6.0).abs() < 0.05), "missing the 2 mm inset ring in {spans:?}");
    }

    #[test]
    fn both_adds_hatch_lines_to_the_offset_rings() {
        let shape = rect(0.0, 0.0, 10.0, 10.0);
        let rings = plan_vector_fill(std::slice::from_ref(&shape), &spec(FillStyle::Offset, 2.0, 0.0, 0.0), &tol()).unwrap();
        let both = plan_vector_fill(std::slice::from_ref(&shape), &spec(FillStyle::Both, 2.0, 0.0, 0.0), &tol()).unwrap();
        assert!(both.len() > rings.len(), "both {} rings {}", both.len(), rings.len());
        assert!(both.iter().any(|path| !path.closed));
        assert!(both.iter().any(|path| path.closed));
    }

    #[test]
    fn inset_square_with_job_chord_still_hatches() {
        let tolerance = Tolerance::with_chord(1.0e-6, 1.0e-6, 0.01).unwrap();
        let shape = rect(0.0, 0.0, 10.0, 10.0);
        let paths = plan_vector_fill(std::slice::from_ref(&shape), &spec(FillStyle::Hatch, 0.2, 0.0, 0.1), &tolerance).unwrap();
        assert!(paths.len() > 4, "{}", paths.len());
    }

    #[test]
    fn open_contour_is_refused() {
        let p = |x, y| Point::new(x, y).unwrap();
        let line = Segment::Line(Line::new(p(0.0, 0.0), p(5.0, 0.0)).unwrap());
        let open = Contour::try_new(vec![line], false, &tol()).unwrap();
        let err = plan_vector_fill(&[open], &spec(FillStyle::Hatch, 1.0, 0.0, 0.0), &tol()).unwrap_err();
        assert!(err.to_string().contains("open"), "{err}");
    }
}
