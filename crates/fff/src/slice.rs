//! Mesh to closed layer contours.
//!
//! Vertices are welded on a fine grid first, so triangles that share a corner share an index.
//! Each layer is cut at its mid-height plane. A vertex exactly on the plane counts as above it, so
//! no triangle touches the plane at a single point. A triangle that crosses the plane contributes
//! one segment between its two crossing edges, directed so the solid is on its left (from the
//! triangle's winding). Segments are joined through the mesh edge they share: the end of one
//! segment and the start of the next lie on the same edge, so joining is exact rather than by
//! distance. Chains that stay open on a mesh with holes are joined end to start when the gap is
//! below [`JOIN_GAP_MM`], and otherwise dropped; both are counted.
//!
//! Loops are then nested by even-odd depth: depth 0 is an outer boundary, depth 1 a hole, depth
//! 2 an island inside a hole, and so on. Winding is corrected from the depth, so a mesh with
//! flipped normals still slices to the right regions.

use std::collections::HashMap;

use campanion_mesh::Mesh;

use crate::error::{FffError, Result};
use crate::poly::{self, P2};

/// Welding grid, millimetres. Vertices closer than this snap together.
pub const WELD_MM: f64 = 1e-6;
/// Largest gap, millimetres, closed between the ends of open chains.
pub const JOIN_GAP_MM: f64 = 1e-3;
/// Loops with less area than this, square millimetres, are dropped as slivers.
pub const MIN_LOOP_AREA_MM2: f64 = 1e-6;
/// Most vertices kept after welding.
const MAX_VERTICES: usize = 20_000_000;

/// A filled region on one layer: a counter-clockwise outer loop and clockwise holes.
#[derive(Clone, Debug, PartialEq)]
pub struct Island {
    /// Outer boundary, counter-clockwise.
    pub outer: Vec<P2>,
    /// Holes, clockwise.
    pub holes: Vec<Vec<P2>>,
}

impl Island {
    /// Area: outer minus holes.
    pub fn area(&self) -> f64 {
        poly::signed_area(&self.outer) + self.holes.iter().map(|h| poly::signed_area(h)).sum::<f64>()
    }

    /// Whether `p` is inside the outer and outside every hole.
    pub fn contains(&self, p: P2) -> bool {
        poly::contains(&self.outer, p) && !self.holes.iter().any(|h| poly::contains(h, p))
    }
}

/// What happened while slicing one layer.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SliceStats {
    /// Open chains closed across a gap below [`JOIN_GAP_MM`].
    pub joined: usize,
    /// Open chains that could not be closed and were dropped.
    pub dropped: usize,
}

/// A welded mesh, ready to cut at any plane.
#[derive(Clone, Debug)]
pub struct WeldedMesh {
    points: Vec<[f64; 3]>,
    triangles: Vec<[u32; 3]>,
    min_z: f64,
    max_z: f64,
}

impl WeldedMesh {
    /// Weld `mesh` and move it by `shift` (millimetres).
    pub fn new(mesh: &Mesh, shift: [f64; 3]) -> Result<Self> {
        let mut index: HashMap<[i64; 3], u32> = HashMap::new();
        let mut points: Vec<[f64; 3]> = Vec::new();
        let mut triangles = Vec::with_capacity(mesh.triangles().len());
        let mut id = |v: campanion_mesh::Vec3, points: &mut Vec<[f64; 3]>| -> Result<u32> {
            let p = [v.x + shift[0], v.y + shift[1], v.z + shift[2]];
            let key = [(p[0] / WELD_MM).round() as i64, (p[1] / WELD_MM).round() as i64, (p[2] / WELD_MM).round() as i64];
            if let Some(found) = index.get(&key) {
                return Ok(*found);
            }
            if points.len() >= MAX_VERTICES {
                return Err(FffError::TooLarge(format!("more than {MAX_VERTICES} vertices")));
            }
            let next = u32::try_from(points.len()).map_err(|_| FffError::TooLarge("vertex count".into()))?;
            points.push(p);
            index.insert(key, next);
            Ok(next)
        };
        for tri in mesh.triangles() {
            let a = id(tri.a, &mut points)?;
            let b = id(tri.b, &mut points)?;
            let c = id(tri.c, &mut points)?;
            if a != b && b != c && a != c {
                triangles.push([a, b, c]);
            }
        }
        let mut min_z = f64::INFINITY;
        let mut max_z = f64::NEG_INFINITY;
        for p in &points {
            min_z = min_z.min(p[2]);
            max_z = max_z.max(p[2]);
        }
        if triangles.is_empty() || !min_z.is_finite() || !max_z.is_finite() {
            return Err(FffError::Invalid("the mesh has no triangles".into()));
        }
        Ok(Self { points, triangles, min_z, max_z })
    }

    /// Lowest Z after the shift.
    pub fn min_z(&self) -> f64 {
        self.min_z
    }

    /// Highest Z after the shift.
    pub fn max_z(&self) -> f64 {
        self.max_z
    }

    /// XY bounds `[min_x, min_y, max_x, max_y]` of every vertex.
    pub fn bounds_xy(&self) -> [f64; 4] {
        let mut b = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
        for p in &self.points {
            b = [b[0].min(p[0]), b[1].min(p[1]), b[2].max(p[0]), b[3].max(p[1])];
        }
        b
    }

    fn point(&self, i: u32) -> [f64; 3] {
        self.points.get(i as usize).copied().unwrap_or([0.0; 3])
    }

    /// Cut at `z`. `layer` is only used in error messages.
    pub fn cut(&self, z: f64, layer: usize) -> Result<(Vec<Island>, SliceStats)> {
        let mut stats = SliceStats::default();
        // Segment: (from edge, to edge, from point, to point).
        let mut from_edge: HashMap<(u32, u32), Vec<usize>> = HashMap::new();
        let mut segments: Vec<((u32, u32), (u32, u32), P2, P2)> = Vec::new();
        for tri in &self.triangles {
            let p = [self.point(tri[0]), self.point(tri[1]), self.point(tri[2])];
            let above = [p[0][2] >= z, p[1][2] >= z, p[2][2] >= z];
            if above[0] == above[1] && above[1] == above[2] {
                continue;
            }
            let mut crossings: Vec<((u32, u32), P2)> = Vec::with_capacity(2);
            for (i, j) in [(0usize, 1usize), (1, 2), (2, 0)] {
                if above[i] != above[j] {
                    let (a, b) = (p[i], p[j]);
                    let t = (z - a[2]) / (b[2] - a[2]);
                    let point = [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])];
                    let key = if tri[i] < tri[j] { (tri[i], tri[j]) } else { (tri[j], tri[i]) };
                    crossings.push((key, point));
                }
            }
            let [(e1, p1), (e2, p2)] = match crossings.as_slice() {
                [first, second] => [*first, *second],
                _ => continue,
            };
            // Triangle normal from winding; the solid is to the left of the cut direction.
            let (u, v) = ([p[1][0] - p[0][0], p[1][1] - p[0][1], p[1][2] - p[0][2]], [p[2][0] - p[0][0], p[2][1] - p[0][1], p[2][2] - p[0][2]]);
            let n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2]];
            let d = [p2[0] - p1[0], p2[1] - p1[1]];
            let forward = d[0] * -n[1] + d[1] * n[0] >= 0.0;
            let seg = if forward { (e1, e2, p1, p2) } else { (e2, e1, p2, p1) };
            from_edge.entry(seg.0).or_default().push(segments.len());
            segments.push(seg);
        }
        let mut used = vec![false; segments.len()];
        let mut closed: Vec<Vec<P2>> = Vec::new();
        let mut open: Vec<Vec<P2>> = Vec::new();
        for start in 0..segments.len() {
            if used.get(start).copied().unwrap_or(true) {
                continue;
            }
            let mut chain: Vec<P2> = Vec::new();
            let mut current = start;
            let mut is_closed = false;
            let guard = segments.len() + 1;
            for _ in 0..guard {
                let Some(slot) = used.get_mut(current) else { break };
                *slot = true;
                let Some(seg) = segments.get(current) else { break };
                chain.push(seg.2);
                let next = from_edge.get(&seg.1).and_then(|list| list.iter().copied().find(|i| !used.get(*i).copied().unwrap_or(true)));
                match next {
                    Some(n) => current = n,
                    None => {
                        let first_edge = segments.get(start).map(|s| s.0);
                        if Some(seg.1) == first_edge {
                            is_closed = true;
                        } else {
                            chain.push(seg.3);
                        }
                        break;
                    }
                }
            }
            if is_closed {
                closed.push(chain);
            } else {
                open.push(chain);
            }
        }
        // Join open chains end to start when the gap is tiny.
        while let Some(mut chain) = open.pop() {
            while let (Some(first), Some(last)) = (chain.first().copied(), chain.last().copied()) {
                if chain.len() > 2 && poly::dist(first, last) <= JOIN_GAP_MM {
                    chain.pop();
                    closed.push(std::mem::take(&mut chain));
                    stats.joined += 1;
                    break;
                }
                let found = open.iter().position(|other| other.first().is_some_and(|p| poly::dist(*p, last) <= JOIN_GAP_MM));
                match found {
                    Some(i) => {
                        let other = open.swap_remove(i);
                        chain.extend(other.into_iter().skip(1));
                        stats.joined += 1;
                    }
                    None => {
                        stats.dropped += 1;
                        break;
                    }
                }
            }
        }
        let loops: Vec<Vec<P2>> = closed
            .into_iter()
            .map(|l| poly::dedupe(&l, WELD_MM))
            .filter(|l| l.len() >= 3 && poly::signed_area(l).abs() >= MIN_LOOP_AREA_MM2)
            .collect();
        let islands = nest(loops).map_err(|message| FffError::Layer { layer, message })?;
        Ok((islands, stats))
    }
}

/// Nest loops by even-odd depth and orient them: outers counter-clockwise, holes clockwise.
pub fn nest(loops: Vec<Vec<P2>>) -> std::result::Result<Vec<Island>, String> {
    let n = loops.len();
    let boxes: Vec<[f64; 4]> = loops.iter().map(|l| poly::bounds(l.iter()).unwrap_or([0.0; 4])).collect();
    let areas: Vec<f64> = loops.iter().map(|l| poly::signed_area(l).abs()).collect();
    // A loop's depth is how many other loops contain one of its points.
    let mut parents: Vec<Vec<usize>> = vec![Vec::new(); n];
    for i in 0..n {
        let Some(sample) = loops.get(i).and_then(|l| l.first()).copied() else { continue };
        for j in 0..n {
            if i == j {
                continue;
            }
            let (Some(bj), Some(lj)) = (boxes.get(j), loops.get(j)) else { continue };
            let inside_box = sample[0] >= bj[0] && sample[0] <= bj[2] && sample[1] >= bj[1] && sample[1] <= bj[3];
            if inside_box
                && areas.get(j) > areas.get(i)
                && poly::contains(lj, sample)
                && let Some(list) = parents.get_mut(i)
            {
                list.push(j);
            }
        }
    }
    let depth: Vec<usize> = parents.iter().map(Vec::len).collect();
    let mut islands: Vec<Island> = Vec::new();
    let mut island_of: HashMap<usize, usize> = HashMap::new();
    for i in 0..n {
        if depth.get(i).copied().unwrap_or(0) % 2 == 0 {
            let Some(mut outer) = loops.get(i).cloned() else { continue };
            if poly::signed_area(&outer) < 0.0 {
                outer.reverse();
            }
            island_of.insert(i, islands.len());
            islands.push(Island { outer, holes: Vec::new() });
        }
    }
    for i in 0..n {
        let d = depth.get(i).copied().unwrap_or(0);
        if d % 2 == 1 {
            // The direct parent is the containing loop with depth d - 1 and the smallest area.
            let parent = parents.get(i).and_then(|list| {
                list.iter()
                    .copied()
                    .filter(|j| depth.get(*j).copied() == Some(d - 1))
                    .min_by(|a, b| areas.get(*a).copied().unwrap_or(0.0).total_cmp(&areas.get(*b).copied().unwrap_or(0.0)))
            });
            let Some(parent) = parent else { return Err("a hole has no outer boundary".into()) };
            let Some(index) = island_of.get(&parent).copied() else { return Err("a hole's outer boundary is missing".into()) };
            let Some(mut hole) = loops.get(i).cloned() else { continue };
            if poly::signed_area(&hole) > 0.0 {
                hole.reverse();
            }
            if let Some(island) = islands.get_mut(index) {
                island.holes.push(hole);
            }
        }
    }
    Ok(islands)
}

#[cfg(test)]
mod tests {
    use super::*;
    use campanion_mesh::{Aabb, Triangle, Vec3};

    fn cube(min: [f64; 3], max: [f64; 3]) -> Vec<Triangle> {
        Aabb::from_corners(Vec3::new(min[0], min[1], min[2]), Vec3::new(max[0], max[1], max[2])).face_triangles().to_vec()
    }

    #[test]
    fn a_box_slices_to_one_square() {
        let mesh = Mesh::new(cube([0.0, 0.0, 0.0], [10.0, 20.0, 5.0])).expect("mesh");
        let welded = WeldedMesh::new(&mesh, [0.0; 3]).expect("weld");
        let (islands, stats) = welded.cut(2.5, 0).expect("cut");
        assert_eq!(islands.len(), 1);
        assert!(islands[0].holes.is_empty());
        assert!((islands[0].area() - 200.0).abs() < 1e-9);
        assert!(poly::signed_area(&islands[0].outer) > 0.0);
        assert_eq!(stats, SliceStats::default());
        // A vertex on the plane counts as above it, so a plane at the top face still gives the
        // section just below; a plane above the model gives nothing.
        let (top, _) = welded.cut(5.0, 0).expect("top");
        assert_eq!(top.len(), 1);
        let (over, _) = welded.cut(5.001, 0).expect("over");
        assert!(over.is_empty());
        let (below, _) = welded.cut(-1.0, 0).expect("below");
        assert!(below.is_empty());
    }

    #[test]
    fn flipped_normals_still_give_a_positive_island() {
        let tris: Vec<Triangle> = cube([0.0, 0.0, 0.0], [4.0, 4.0, 4.0]).into_iter().map(|t| Triangle { a: t.a, b: t.c, c: t.b }).collect();
        let welded = WeldedMesh::new(&Mesh::new(tris).expect("mesh"), [0.0; 3]).expect("weld");
        let (islands, _) = welded.cut(1.0, 0).expect("cut");
        assert_eq!(islands.len(), 1);
        assert!((islands[0].area() - 16.0).abs() < 1e-9);
    }

    #[test]
    fn nesting_assigns_holes_and_islands_in_holes() {
        let sq = |c: f64, s: f64| vec![[c - s, c - s], [c + s, c - s], [c + s, c + s], [c - s, c + s]];
        let islands = nest(vec![sq(0.0, 10.0), sq(0.0, 6.0), sq(0.0, 2.0)]).expect("nest");
        assert_eq!(islands.len(), 2);
        let big = islands.iter().find(|i| poly::signed_area(&i.outer) > 300.0).expect("big");
        assert_eq!(big.holes.len(), 1);
        assert!(poly::signed_area(&big.holes[0]) < 0.0);
        assert!((big.area() - (400.0 - 144.0)).abs() < 1e-9);
    }
}
