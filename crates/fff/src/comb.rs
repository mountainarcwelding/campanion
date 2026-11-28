//! Travel routing inside the part ("avoid crossing perimeters").
//!
//! Each region is the area inside an island's external perimeter centre line. A travel whose two
//! ends lie in the same region is routed so it never crosses that centre line: straight when
//! the straight move stays inside, otherwise the shortest path through the region's corners.
//! The corners used are those of the region shrunk by `margin` (and simplified by half of it),
//! so a routed path keeps clear of the external perimeter except at its ends. A travel between
//! different regions, or from outside every region (skirt, brim), cannot stay inside and is left
//! straight; the caller retracts and lifts for it as usual, unless an island holding neither
//! end is in the way: then the travel goes round it. Each island is an obstacle shaped as the
//! convex hull of its region grown by twice `margin` (to the external perimeter's outer edge,
//! and as far again); the travel takes the shortest path through obstacle corners that enters no
//! obstacle, and stays straight when there is none.

use std::collections::HashMap;

use crate::error::Result;
use crate::poly::{self, P2};
use crate::region::offset_island;
use crate::slice::Island;

const EPS: f64 = 1e-6;

/// One region: its boundary loops and its routing corners.
#[derive(Clone, Debug, PartialEq)]
struct Region {
    outer: Vec<P2>,
    holes: Vec<Vec<P2>>,
    edges: Vec<(P2, P2)>,
    nodes: Vec<P2>,
}

/// Routing regions of one layer.
#[derive(Clone, Debug, PartialEq, Default)]
pub struct Comb {
    regions: Vec<Region>,
    /// Convex obstacles for travel between islands, one per region.
    hulls: Vec<Vec<P2>>,
}

fn strictly_inside(l: &[P2], p: P2) -> bool {
    poly::contains(l, p) && !near_loop(l, p)
}

/// Shortest path from `a` to `b` round convex `obstacles` through their corners. Waypoints
/// strictly between the ends; `None` when the straight move is clear or no path was found.
fn around(obstacles: &[&Vec<P2>], a: P2, b: P2) -> Option<Vec<P2>> {
    let blocked = |p: P2, q: P2| {
        obstacles.iter().any(|h| {
            let n = h.len();
            (0..n).any(|i| proper(p, q, h[i], h[(i + 1) % n]))
                || [0.25, 0.5, 0.75].iter().any(|t| strictly_inside(h, [p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1])]))
        })
    };
    if !blocked(a, b) {
        return None;
    }
    let mut pts = vec![a, b];
    for h in obstacles {
        pts.extend(h.iter().copied().filter(|v| !obstacles.iter().any(|o| strictly_inside(o, *v))));
    }
    let n = pts.len();
    let mut g = vec![f64::INFINITY; n];
    let mut prev = vec![usize::MAX; n];
    let mut closed = vec![false; n];
    g[0] = 0.0;
    loop {
        let mut cur = usize::MAX;
        let mut best = f64::INFINITY;
        for i in 0..n {
            if !closed[i] && g[i].is_finite() {
                let f = g[i] + poly::dist(pts[i], b);
                if f < best {
                    best = f;
                    cur = i;
                }
            }
        }
        if cur == usize::MAX {
            return None;
        }
        if cur == 1 {
            break;
        }
        closed[cur] = true;
        for j in 0..n {
            if closed[j] || j == cur {
                continue;
            }
            let step = poly::dist(pts[cur], pts[j]);
            if g[cur] + step < g[j] && !blocked(pts[cur], pts[j]) {
                g[j] = g[cur] + step;
                prev[j] = cur;
            }
        }
    }
    let mut way = Vec::new();
    let mut at = prev[1];
    while at != 0 && at != usize::MAX {
        way.push(pts[at]);
        at = prev[at];
    }
    way.reverse();
    Some(way)
}

fn cross(o: P2, a: P2, b: P2) -> f64 {
    (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
}

/// Segments `a`-`b` and `c`-`d` cross at a point inside both (not at an end, not collinear).
fn proper(a: P2, b: P2, c: P2, d: P2) -> bool {
    let scale = poly::dist(a, b).max(poly::dist(c, d)).max(1.0);
    let tol = EPS * scale;
    let (d1, d2) = (cross(c, d, a), cross(c, d, b));
    let (d3, d4) = (cross(a, b, c), cross(a, b, d));
    ((d1 > tol && d2 < -tol) || (d1 < -tol && d2 > tol)) && ((d3 > tol && d4 < -tol) || (d3 < -tol && d4 > tol))
}

fn near_loop(l: &[P2], p: P2) -> bool {
    let n = l.len();
    (0..n).any(|i| poly::point_segment_distance(p, l[i], l[(i + 1) % n]) <= EPS)
}

impl Region {
    fn contains(&self, p: P2) -> bool {
        let in_outer = poly::contains(&self.outer, p) || near_loop(&self.outer, p);
        in_outer && self.holes.iter().all(|h| !poly::contains(h, p) || near_loop(h, p))
    }

    fn visible(&self, a: P2, b: P2) -> bool {
        if self.edges.iter().any(|(c, d)| proper(a, b, *c, *d)) {
            return false;
        }
        [0.25, 0.5, 0.75].iter().all(|t| self.contains([a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])]))
    }

    /// Shortest corner path from `a` to `b` (A* over corners, visibility tested lazily).
    fn route(&self, a: P2, b: P2) -> Option<Vec<P2>> {
        if self.visible(a, b) {
            return Some(Vec::new());
        }
        // Node 0 is the start, 1 the goal, then corners.
        let mut pts = vec![a, b];
        pts.extend(self.nodes.iter().copied());
        let n = pts.len();
        let mut g = vec![f64::INFINITY; n];
        let mut prev = vec![usize::MAX; n];
        let mut closed = vec![false; n];
        let mut seen: HashMap<(usize, usize), bool> = HashMap::new();
        g[0] = 0.0;
        loop {
            let mut cur = usize::MAX;
            let mut best = f64::INFINITY;
            for i in 0..n {
                if !closed[i] && g[i].is_finite() {
                    let f = g[i] + poly::dist(pts[i], b);
                    if f < best {
                        best = f;
                        cur = i;
                    }
                }
            }
            if cur == usize::MAX {
                return None;
            }
            if cur == 1 {
                break;
            }
            closed[cur] = true;
            for j in 0..n {
                if closed[j] || j == cur {
                    continue;
                }
                let step = poly::dist(pts[cur], pts[j]);
                if g[cur] + step >= g[j] {
                    continue;
                }
                let key = (cur.min(j), cur.max(j));
                let ok = *seen.entry(key).or_insert_with(|| self.visible(pts[cur], pts[j]));
                if ok {
                    g[j] = g[cur] + step;
                    prev[j] = cur;
                }
            }
        }
        let mut way = Vec::new();
        let mut at = prev[1];
        while at != 0 && at != usize::MAX {
            way.push(pts[at]);
            at = prev[at];
        }
        way.reverse();
        Some(way)
    }
}

fn reflex_nodes(loop_: &[P2], hole: bool, out: &mut Vec<P2>) {
    let n = loop_.len();
    if n < 3 {
        return;
    }
    let s = poly::signed_area(loop_).signum();
    for i in 0..n {
        let c = cross(loop_[(i + n - 1) % n], loop_[i], loop_[(i + 1) % n]) * s;
        // Outer loop: a turn against its orientation is a reflex corner of the region.
        // Hole loop: a convex corner of the hole is a reflex corner of the region.
        if (!hole && c < 0.0) || (hole && c > 0.0) {
            out.push(loop_[i]);
        }
    }
}

impl Comb {
    /// Regions from external perimeter centre-line islands; corners `margin` inside them.
    pub fn new(regions: &[Island], margin: f64) -> Result<Self> {
        let mut out = Vec::new();
        let mut hulls = Vec::new();
        for island in regions {
            let grown = if margin > 0.0 { offset_island(island, -2.0 * margin)? } else { vec![island.clone()] };
            let pts: Vec<P2> = grown.iter().flat_map(|g| g.outer.iter().copied()).collect();
            let hull = poly::convex_hull(&pts);
            if hull.len() >= 3 {
                hulls.push(hull);
            }
            let mut edges = Vec::new();
            for l in std::iter::once(&island.outer).chain(island.holes.iter()) {
                let n = l.len();
                for i in 0..n {
                    edges.push((l[i], l[(i + 1) % n]));
                }
            }
            let mut nodes = Vec::new();
            if margin > 0.0 {
                for inner in offset_island(island, margin)? {
                    let tol = margin / 2.0;
                    reflex_nodes(&poly::simplify_loop(&inner.outer, tol), false, &mut nodes);
                    for h in &inner.holes {
                        reflex_nodes(&poly::simplify_loop(h, tol), true, &mut nodes);
                    }
                }
            }
            out.push(Region { outer: island.outer.clone(), holes: island.holes.clone(), edges, nodes });
        }
        Ok(Self { regions: out, hulls })
    }

    /// Waypoints strictly between `a` and `b`: inside the region when both ends are in one,
    /// otherwise round any island in the way that holds neither end. `None` when the travel
    /// stays straight.
    pub fn route(&self, a: P2, b: P2) -> Option<Vec<P2>> {
        if let Some(region) = self.regions.iter().find(|r| r.contains(a) && r.contains(b)) {
            return region.route(a, b);
        }
        let obstacles: Vec<&Vec<P2>> =
            self.hulls.iter().filter(|h| !poly::contains(h, a) && !poly::contains(h, b) && !near_loop(h, a) && !near_loop(h, b)).collect();
        around(&obstacles, a, b)
    }

    /// Whether the segment crosses the boundary of a region containing both ends.
    pub fn crosses_inside(&self, a: P2, b: P2) -> bool {
        self.regions.iter().any(|r| r.contains(a) && r.contains(b) && !r.visible(a, b))
    }
}
