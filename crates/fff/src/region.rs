//! Bridge between plain loops and `campanion-geom` regions, for offsets.

use campanion_geom::{BooleanOp, Contour, Line, Point, Region, Segment, Tolerance, boolean_regions, offset_region};

use crate::error::{FffError, Result};
use crate::poly::{self, P2};
use crate::slice::Island;

/// Chord error, millimetres, used when an offset arc is turned back into straight moves.
pub const ARC_CHORD_MM: f64 = 0.005;
/// Simplification tolerance, millimetres, applied to slice loops before offsetting.
pub const SIMPLIFY_MM: f64 = 0.0025;

fn tolerance() -> Tolerance {
    Tolerance::default()
}

fn contour(points: &[P2]) -> Result<Contour> {
    let tol = tolerance();
    let pts = poly::dedupe(points, 1e-6);
    let mut segments = Vec::with_capacity(pts.len());
    let n = pts.len();
    for i in 0..n {
        let (Some(a), Some(b)) = (pts.get(i), pts.get((i + 1) % n)) else { continue };
        let start = Point::new(a[0], a[1]).map_err(geom)?;
        let end = Point::new(b[0], b[1]).map_err(geom)?;
        segments.push(Segment::Line(Line::new(start, end).map_err(geom)?));
    }
    Contour::try_new(segments, true, &tol).map_err(geom)
}

fn geom(err: campanion_geom::GeomError) -> FffError {
    FffError::Invalid(format!("geometry: {err}"))
}

/// Island to region, after simplification.
pub fn to_region(island: &Island) -> Result<Region> {
    let outer = contour(&poly::simplify_loop(&island.outer, SIMPLIFY_MM))?;
    let mut holes = Vec::with_capacity(island.holes.len());
    for hole in &island.holes {
        holes.push(contour(&poly::simplify_loop(hole, SIMPLIFY_MM))?);
    }
    Region::try_new(outer, holes, &tolerance()).map_err(geom)
}

/// Contour to points; arcs become chords within [`ARC_CHORD_MM`].
pub fn flatten(contour: &Contour) -> Vec<P2> {
    let mut out: Vec<P2> = Vec::new();
    for segment in contour.segments() {
        match segment {
            Segment::Line(line) => out.push([line.start().x(), line.start().y()]),
            Segment::Arc(arc) => {
                let r = arc.radius();
                let sweep = arc.sweep().abs();
                let step = if r > ARC_CHORD_MM { 2.0 * (1.0 - ARC_CHORD_MM / r).acos() } else { sweep };
                let count = if step > 0.0 { (sweep / step).ceil().clamp(1.0, 512.0) as usize } else { 1 };
                for k in 0..count {
                    let p = arc.point_at(k as f64 / count as f64);
                    out.push([p.x(), p.y()]);
                }
            }
        }
    }
    poly::dedupe(&out, 1e-6)
}

/// Region to island (outer counter-clockwise, holes clockwise).
pub fn to_island(region: &Region) -> Island {
    let mut outer = flatten(region.outer());
    if poly::signed_area(&outer) < 0.0 {
        outer.reverse();
    }
    let holes = region
        .holes()
        .iter()
        .map(|h| {
            let mut pts = flatten(h);
            if poly::signed_area(&pts) > 0.0 {
                pts.reverse();
            }
            pts
        })
        .filter(|h| h.len() >= 3)
        .collect();
    Island { outer, holes }
}

/// Offset an island. Positive `distance` shrinks it; negative grows it.
pub fn offset_island(island: &Island, distance: f64) -> Result<Vec<Island>> {
    let region = to_region(island)?;
    let out = offset_region(&region, distance, &tolerance()).map_err(geom)?;
    Ok(out.iter().map(to_island).filter(|i| i.outer.len() >= 3).collect())
}

/// Regions of a set of islands.
pub fn regions_of(islands: &[Island]) -> Result<Vec<Region>> {
    islands.iter().map(to_region).collect()
}

/// Islands of a set of regions.
pub fn islands_of(regions: &[Region]) -> Vec<Island> {
    regions.iter().map(to_island).filter(|i| i.outer.len() >= 3).collect()
}

/// Total area of a set of disjoint regions, square millimetres.
pub fn area_of(regions: &[Region]) -> f64 {
    regions.iter().filter_map(|r| r.area().ok()).sum()
}

fn boxes_touch(a: &Region, b: &Region, margin: f64) -> bool {
    match (a.outer().bounding_box(), b.outer().bounding_box()) {
        (Ok(p), Ok(q)) => {
            p.min().x() <= q.max().x() + margin
                && q.min().x() <= p.max().x() + margin
                && p.min().y() <= q.max().y() + margin
                && q.min().y() <= p.max().y() + margin
        }
        _ => true,
    }
}

/// Union of any regions, as disjoint regions.
pub fn union_all(regions: Vec<Region>) -> Result<Vec<Region>> {
    let tol = tolerance();
    let mut out: Vec<Region> = Vec::new();
    for region in regions {
        let mut cur = region;
        loop {
            let mut merged = false;
            let mut i = 0;
            while i < out.len() {
                let Some(other) = out.get(i) else { break };
                if boxes_touch(&cur, other, 1e-9) {
                    let u = boolean_regions(BooleanOp::Union, &cur, other, &tol).map_err(geom)?;
                    if u.len() == 1
                        && let Some(one) = u.into_iter().next()
                    {
                        cur = one;
                        out.swap_remove(i);
                        merged = true;
                        continue;
                    }
                }
                i += 1;
            }
            if !merged {
                break;
            }
        }
        out.push(cur);
    }
    Ok(out)
}

/// Intersection of two sets of disjoint regions.
pub fn intersect_all(a: &[Region], b: &[Region]) -> Result<Vec<Region>> {
    let tol = tolerance();
    let mut out = Vec::new();
    for x in a {
        for y in b {
            if boxes_touch(x, y, 0.0) {
                out.extend(boolean_regions(BooleanOp::Intersection, x, y, &tol).map_err(geom)?);
            }
        }
    }
    Ok(out)
}

/// `a` minus `b`, for sets of disjoint regions.
pub fn subtract_all(a: &[Region], b: &[Region]) -> Result<Vec<Region>> {
    let tol = tolerance();
    let mut out = Vec::new();
    for x in a {
        let mut pieces = vec![x.clone()];
        for y in b {
            let mut next = Vec::new();
            for p in pieces {
                if boxes_touch(&p, y, 0.0) {
                    next.extend(boolean_regions(BooleanOp::Difference, &p, y, &tol).map_err(geom)?);
                } else {
                    next.push(p);
                }
            }
            pieces = next;
        }
        out.extend(pieces);
    }
    Ok(out)
}

/// Grow every region by `d` (negative shrinks) and union the result.
pub fn grow_all(regions: &[Region], d: f64) -> Result<Vec<Region>> {
    let tol = tolerance();
    let mut out = Vec::new();
    for r in regions {
        out.extend(offset_region(r, -d, &tol).map_err(geom)?);
    }
    if d > 0.0 { union_all(out) } else { Ok(out) }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn square_offsets_in_and_out() {
        let island = Island { outer: vec![[0.0, 0.0], [10.0, 0.0], [10.0, 10.0], [0.0, 10.0]], holes: Vec::new() };
        let inner = offset_island(&island, 1.0).expect("in");
        assert_eq!(inner.len(), 1);
        assert!((inner[0].area() - 64.0).abs() < 1e-6);
        let outer = offset_island(&island, -1.0).expect("out");
        // Rounded corners: 100 + 4*10 + pi.
        assert!((outer[0].area() - (140.0 + std::f64::consts::PI)).abs() < 0.05, "{}", outer[0].area());
        assert!(offset_island(&island, 6.0).expect("gone").is_empty());
    }

    #[test]
    fn hole_grows_when_the_island_shrinks() {
        let island = Island {
            outer: vec![[0.0, 0.0], [20.0, 0.0], [20.0, 20.0], [0.0, 20.0]],
            holes: vec![vec![[8.0, 8.0], [8.0, 12.0], [12.0, 12.0], [12.0, 8.0]]],
        };
        let inner = offset_island(&island, 1.0).expect("in");
        assert_eq!(inner.len(), 1);
        assert_eq!(inner[0].holes.len(), 1);
        let hole_area = -poly::signed_area(&inner[0].holes[0]);
        assert!((hole_area - (16.0 + 16.0 + std::f64::consts::PI)).abs() < 0.05, "{hole_area}");
    }
}
