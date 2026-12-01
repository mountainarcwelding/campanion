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
    for contour in contours {
        let area = contour.signed_area()?;
        if area < 0.0 {
            oriented.push(contour.reversed());
        } else {
            oriented.push(contour.clone());
        }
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
                    hatch_region(piece, spec, tolerance, &mut paths)?;
                }
            }
            FillStyle::Offset => offset_regions(&inset, spec.step, tolerance, &mut paths)?,
            FillStyle::Both => {
                offset_regions(&inset, spec.step, tolerance, &mut paths)?;
                for piece in &inset {
                    hatch_region(piece, spec, tolerance, &mut paths)?;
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
    let mut scan_y = min_y + spec.step * 0.5;
    let mut count = 0usize;
    let mut reverse = false;
    while scan_y < max_y - HIT_JOIN_MM {
        count += 1;
        if count > MAX_FILL_PATHS {
            return Err(invalid(format!("too many fill lines: limit is {MAX_FILL_PATHS}")));
        }
        emit_scan(scan_y, &edges, spec.angle, reverse, paths)?;
        reverse = !reverse;
        scan_y += spec.step;
    }
    if count == 0 {
        let mid = (min_y + max_y) * 0.5;
        emit_scan(mid, &edges, spec.angle, false, paths)?;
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

fn emit_scan(scan_y: f64, edges: &[ScanEdge], angle: f64, reverse: bool, paths: &mut Vec<FillPath>) -> Result<()> {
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
    if merged.len() % 2 != 0 {
        return Err(invalid("laser fill hatch crossed the boundary an odd number of times"));
    }
    let mut index = 0usize;
    while index + 1 < merged.len() {
        let (Some(&x0), Some(&x1)) = (merged.get(index), merged.get(index + 1)) else {
            break;
        };
        index += 2;
        if (x1 - x0).abs() <= HIT_JOIN_MM {
            continue;
        }
        let (from_x, to_x) = if reverse { (x1, x0) } else { (x0, x1) };
        let from = world_of(from_x, scan_y, angle)?;
        let to = world_of(to_x, scan_y, angle)?;
        paths.push(FillPath { points: vec![from, to], closed: false });
    }
    Ok(())
}

fn cmp_float(left: &f64, right: &f64) -> std::cmp::Ordering {
    campanion_geom::cmp_float_key(*left, *right)
}

#[cfg(test)]
mod tests {
    use super::*;
    use campanion_geom::{Containment, Line};

    fn tol() -> Tolerance {
        Tolerance::new(1.0e-6, 1.0e-6).unwrap()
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
            assert_eq!(shape.containment(mid, &tol()).unwrap(), Containment::Inside);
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
    fn vertical_hatch_runs_along_y() {
        let shape = rect(0.0, 0.0, 10.0, 10.0);
        let paths = plan_vector_fill(&[shape], &spec(FillStyle::Hatch, 10.0, std::f64::consts::FRAC_PI_2, 0.0), &tol()).unwrap();
        assert_eq!(paths.len(), 1, "{paths:?}");
        for point in &paths[0].points {
            assert!((point.x() - 5.0).abs() < 1.0e-6, "{point:?}");
        }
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
    fn open_contour_is_refused() {
        let p = |x, y| Point::new(x, y).unwrap();
        let line = Segment::Line(Line::new(p(0.0, 0.0), p(5.0, 0.0)).unwrap());
        let open = Contour::try_new(vec![line], false, &tol()).unwrap();
        let err = plan_vector_fill(&[open], &spec(FillStyle::Hatch, 1.0, 0.0, 0.0), &tol()).unwrap_err();
        assert!(err.to_string().contains("open"), "{err}");
    }
}
