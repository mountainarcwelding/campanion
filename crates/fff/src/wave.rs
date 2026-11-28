//! Wave overhangs (clean room, from the published description only; see `docs/fdm-plan.md`).
//!
//! For one island on layer `n`, with `keep` the inset at which the kept outer walls' material
//! ends:
//!
//! - **Domain** `D` = the island inset by `keep`. **Supported** `S` = the layer below grown by
//!   the supported width. **Overhang** `O` = `D − S`; its pieces smaller than `min_area` are left
//!   to normal paths. The fronts grow in `G = (D ∩ S) ∪ (big pieces of O)`.
//! - **Propagation** (Huygens step): `C₀ = D ∩ S`; `C₁ = grow(C₀, spacing/2) ∩ G`, then
//!   `C_{k+1} = grow(C_k, spacing) ∩ G`. Growing a set by `d` is the union of disks of radius
//!   `d` on it, the envelope of the wavelets, so fronts bend round concave corners and holes.
//! - **Front** `F_k` is the boundary of `C_k` that lies inside the trim boundary (the island
//!   inset by `keep + width/2 − perimeter_overlap`) and not on the boundary of `G`. The first
//!   front sits half a spacing past the supported edge, so its bead lies against the layer's
//!   supported material; each later front is one spacing past the one before.
//! - **Stop** when a step adds less than `min_new_area`, when a front comes out empty, or after
//!   `max_fronts` fronts.
//! - **Order**: fronts print strictly in order. Within a front, each open piece starts at its
//!   best-supported point: the point nearest the previous front (for the first front, nearest
//!   the layer below). When that point is inside the piece, the piece is split there and both
//!   halves start at it. A piece with no point within one wave width of the previous front
//!   would not touch it and is dropped (and reported as uncovered).
//! - **Unseeded** pieces of the overhang (no supported edge, so no wave reaches them) are
//!   reported as needing support.

use campanion_geom::Region;

use crate::error::Result;
use crate::poly::{self, P2};
use crate::region::{area_of, flatten, grow_all, intersect_all, islands_of, offset_island, regions_of, subtract_all, to_region, union_all};
use crate::settings::Wave;
use crate::slice::Island;

/// Distance, millimetres, under which a front point counts as lying on the domain boundary.
/// A geometry tolerance, not machine data.
const ON_EDGE_MM: f64 = 1e-3;
/// Distance tolerance, millimetres, when comparing how well two points are supported (a few
/// times the arc chord error of the offsets).
/// Slack, millimetres, on the trim line, so a front lying on it survives the loop
/// simplification and arc chords of the offsets (`region::SIMPLIFY_MM + region::ARC_CHORD_MM`).
const TRIM_SLACK_MM: f64 = crate::region::SIMPLIFY_MM + crate::region::ARC_CHORD_MM + 0.0025;
const TIE_MM: f64 = 0.02;

/// Points closer than this, millimetres, to the line through their neighbours are dropped from
/// a front (a geometry tolerance, well under the arc chord error of the offsets).
pub(crate) const SIMPLIFY_FRONT_MM: f64 = 0.001;

/// Drop points within `tol` of the chord between kept neighbours (Douglas–Peucker). Closed
/// loops keep their first point.
pub(crate) fn simplify_open(points: &[P2], tol: f64, closed: bool) -> Vec<P2> {
    let mut pts: Vec<P2> = points.to_vec();
    if closed && let Some(first) = points.first() {
        pts.push(*first);
    }
    let n = pts.len();
    if n < 3 {
        return points.to_vec();
    }
    let mut keep = vec![false; n];
    if let Some(a) = keep.first_mut() {
        *a = true;
    }
    if let Some(z) = keep.last_mut() {
        *z = true;
    }
    let mut stack = vec![(0usize, n - 1)];
    while let Some((i, j)) = stack.pop() {
        if j <= i + 1 {
            continue;
        }
        let (Some(a), Some(b)) = (pts.get(i).copied(), pts.get(j).copied()) else { continue };
        let mut best = (0usize, -1.0);
        for k in i + 1..j {
            if let Some(p) = pts.get(k) {
                let d = poly::point_segment_distance(*p, a, b);
                if d > best.1 {
                    best = (k, d);
                }
            }
        }
        if best.1 > tol {
            if let Some(f) = keep.get_mut(best.0) {
                *f = true;
            }
            stack.push((i, best.0));
            stack.push((best.0, j));
        }
    }
    let mut out: Vec<P2> = pts.iter().zip(&keep).filter(|(_, k)| **k).map(|(p, _)| *p).collect();
    if closed {
        out.pop();
    }
    out
}

/// One printed piece of a front.
#[derive(Clone, Debug, PartialEq)]
pub struct Front {
    /// Points in print order, millimetres.
    pub points: Vec<P2>,
    /// A closed loop (returns to its first point).
    pub closed: bool,
}

/// Why propagation stopped.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WaveStop {
    /// The overhang is filled: a step added nothing, or a front came out empty.
    Saturated,
    /// A step added less than `min_new_area`.
    MinNewArea,
    /// `max_fronts` fronts were planned.
    MaxFronts,
}

/// Waves of one island on one layer.
#[derive(Clone, Debug, PartialEq)]
pub struct WavePlan {
    /// Fronts in print order; `fronts[k]` holds the pieces of front `k`, also in print order.
    pub fronts: Vec<Vec<Front>>,
    /// The part of the overhang the fronts' beads cover.
    pub covered: Vec<Island>,
    /// Overhang area handed to the waves, square millimetres.
    pub overhang_area: f64,
    /// Area of `covered`, square millimetres.
    pub covered_area: f64,
    /// Overhang pieces with no supported edge: they need support.
    pub unseeded: Vec<Island>,
    /// The part of the overhang the waves take over: `covered` grown by one wave width (the
    /// slivers between the last front and the kept walls), within the seeded overhang pieces.
    /// Skin, infill and the walls further in than the kept ones keep out of it.
    pub handled: Vec<Island>,
    /// Pieces dropped because no point was within one wave width of the previous front.
    pub dropped: usize,
    /// Why propagation stopped.
    pub stop: WaveStop,
}

/// Segments with a coarse grid, for nearest-distance queries.
pub(crate) struct Segments {
    segs: Vec<(P2, P2)>,
    cell: f64,
    grid: std::collections::HashMap<(i64, i64), Vec<usize>>,
}

impl Segments {
    pub(crate) fn new(polylines: &[(Vec<P2>, bool)], cell: f64) -> Self {
        let cell = if cell.is_finite() && cell > 0.0 { cell } else { 1.0 };
        let mut segs = Vec::new();
        for (pts, closed) in polylines {
            for w in pts.windows(2) {
                if let [a, b] = w {
                    segs.push((*a, *b));
                }
            }
            if *closed
                && pts.len() > 2
                && let (Some(a), Some(b)) = (pts.last(), pts.first())
            {
                segs.push((*a, *b));
            }
        }
        let mut grid: std::collections::HashMap<(i64, i64), Vec<usize>> = std::collections::HashMap::new();
        for (i, (a, b)) in segs.iter().enumerate() {
            let (x0, x1) = (a[0].min(b[0]), a[0].max(b[0]));
            let (y0, y1) = (a[1].min(b[1]), a[1].max(b[1]));
            let (i0, i1) = ((x0 / cell).floor() as i64, (x1 / cell).floor() as i64);
            let (j0, j1) = ((y0 / cell).floor() as i64, (y1 / cell).floor() as i64);
            if (i1 - i0 + 1) * (j1 - j0 + 1) > 1_000_000 {
                continue;
            }
            for ci in i0..=i1 {
                for cj in j0..=j1 {
                    grid.entry((ci, cj)).or_default().push(i);
                }
            }
        }
        Self { segs, cell, grid }
    }

    /// Distance from `p` to the nearest segment (infinite when there are none).
    pub(crate) fn dist(&self, p: P2) -> f64 {
        if self.segs.is_empty() {
            return f64::INFINITY;
        }
        let (ci, cj) = ((p[0] / self.cell).floor() as i64, (p[1] / self.cell).floor() as i64);
        let mut best = f64::INFINITY;
        let mut ring = 0i64;
        loop {
            for di in -ring..=ring {
                for dj in -ring..=ring {
                    if di.abs() != ring && dj.abs() != ring {
                        continue;
                    }
                    if let Some(list) = self.grid.get(&(ci + di, cj + dj)) {
                        for &i in list {
                            if let Some((a, b)) = self.segs.get(i) {
                                best = best.min(poly::point_segment_distance(p, *a, *b));
                            }
                        }
                    }
                }
            }
            // Everything not yet searched is at least `ring · cell` away.
            if best <= ring as f64 * self.cell || ring > 4096 {
                break;
            }
            ring += 1;
        }
        if best.is_finite() { best } else { self.segs.iter().map(|(a, b)| poly::point_segment_distance(p, *a, *b)).fold(f64::INFINITY, f64::min) }
    }
}

fn region_loops(regions: &[Region]) -> Vec<(Vec<P2>, bool)> {
    let mut out = Vec::new();
    for r in regions {
        out.push((flatten(r.outer()), true));
        for h in r.holes() {
            out.push((flatten(h), true));
        }
    }
    out
}

fn island_loops(islands: &[Island]) -> Vec<(Vec<P2>, bool)> {
    islands.iter().flat_map(|i| std::iter::once((i.outer.clone(), true)).chain(i.holes.iter().map(|h| (h.clone(), true)))).collect()
}

fn lerp(a: P2, b: P2, t: f64) -> P2 {
    [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])]
}

/// Split a loop or polyline into the runs where `keep` holds. Points are taken every `step`
/// at most; the ends of each run are found by bisection. Returns `(points, closed)`.
pub(crate) fn split_runs(points: &[P2], closed: bool, step: f64, keep: &dyn Fn(P2) -> bool) -> Vec<(Vec<P2>, bool)> {
    let mut dense: Vec<P2> = Vec::new();
    let n = points.len();
    if n < 2 {
        return Vec::new();
    }
    let edges = if closed { n } else { n - 1 };
    for i in 0..edges {
        let (Some(a), Some(b)) = (points.get(i), points.get((i + 1) % n)) else { continue };
        let len = poly::dist(*a, *b);
        let parts = ((len / step).ceil() as usize).clamp(1, 1_000_000);
        for k in 0..parts {
            dense.push(lerp(*a, *b, k as f64 / parts as f64));
        }
    }
    if !closed && let Some(last) = points.last() {
        dense.push(*last);
    }
    let flags: Vec<bool> = dense.iter().map(|p| keep(*p)).collect();
    if flags.iter().all(|f| *f) {
        return vec![(poly::dedupe(&dense, 1e-9), closed)];
    }
    let m = dense.len();
    let edge = |a: P2, b: P2| -> P2 {
        // `a` kept, `b` not: the crossing between them.
        let (mut lo, mut hi) = (0.0, 1.0);
        for _ in 0..32 {
            let mid = (lo + hi) / 2.0;
            if keep(lerp(a, b, mid)) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        lerp(a, b, lo)
    };
    // Start just after a dropped point so runs never wrap for closed loops.
    let start = if closed { flags.iter().position(|f| !*f).unwrap_or(0) } else { 0 };
    let count = m;
    let mut runs: Vec<(Vec<P2>, bool)> = Vec::new();
    let mut cur: Vec<P2> = Vec::new();
    for s in 0..count {
        let i = (start + s) % m;
        let (Some(p), Some(f)) = (dense.get(i), flags.get(i)) else { continue };
        let prev = if s == 0 && !closed { None } else { Some((i + m - 1) % m) };
        if *f {
            if cur.is_empty()
                && let Some(j) = prev
                && let (Some(q), Some(false)) = (dense.get(j), flags.get(j))
            {
                cur.push(edge(*p, *q));
            }
            cur.push(*p);
        } else if !cur.is_empty() {
            if let Some(last) = cur.last().copied() {
                cur.push(edge(last, *p));
            }
            runs.push((poly::dedupe(&std::mem::take(&mut cur), 1e-9), false));
        }
    }
    if !cur.is_empty() {
        if closed && let (Some(last), Some(first)) = (cur.last().copied(), dense.get(start)) {
            cur.push(edge(last, *first));
        }
        runs.push((poly::dedupe(&cur, 1e-9), false));
    }
    runs.retain(|(r, _)| r.len() >= 2);
    runs
}

/// Plan the waves of `island`, given the layer below and the kept walls' inset `keep`.
/// `None` when the island has no overhang of at least `min_area` inside its kept walls.
pub fn plan_waves(island: &Island, below: &[Island], keep: f64, w: &Wave) -> Result<Option<WavePlan>> {
    let domain: Vec<Region> = if keep > 0.0 { regions_of(&offset_island(island, keep)?)? } else { vec![to_region(island)?] };
    if domain.is_empty() {
        return Ok(None);
    }
    let below_regions = regions_of(below)?;
    let supported = if w.supported_width > 0.0 { grow_all(&below_regions, w.supported_width)? } else { union_all(below_regions)? };
    let overhang = subtract_all(&domain, &supported)?;
    let (big, small): (Vec<Region>, Vec<Region>) =
        overhang.into_iter().partition(|r| r.area().unwrap_or(0.0) >= w.min_area && r.area().unwrap_or(0.0) > 0.0);
    if big.is_empty() {
        return Ok(None);
    }
    let _ = small;
    let base = intersect_all(&domain, &supported)?;
    let mut grow_in = base.clone();
    grow_in.extend(big.iter().cloned());
    let grow_in = union_all(grow_in)?;
    let overhang_area = area_of(&big);
    let edge = Segments::new(&region_loops(&grow_in), w.line_spacing.max(0.5));
    // A hair outside the trim line so a front lying exactly on it is kept whole.
    let trim = offset_island(island, keep + w.line_width / 2.0 - w.perimeter_overlap - TRIM_SLACK_MM)?;
    let below_edge = Segments::new(&island_loops(below), w.line_spacing.max(0.5));
    let step = (w.line_spacing.min(w.line_width) / 4.0).max(1e-3);
    let keep_point = |p: P2| -> bool { trim.iter().any(|t| t.contains(p)) && edge.dist(p) > ON_EDGE_MM };
    let mut fronts: Vec<Vec<Front>> = Vec::new();
    let mut cur = base.clone();
    let mut last_emitted = base.clone();
    let mut cur_area = area_of(&cur);
    let mut stop = WaveStop::MaxFronts;
    let mut dropped = 0usize;
    let mut cursor: Option<P2> = None;
    if !cur.is_empty() {
        for k in 0..w.max_fronts as usize {
            let d = if k == 0 { w.line_spacing / 2.0 } else { w.line_spacing };
            let next = union_all(intersect_all(&grow_all(&cur, d)?, &grow_in)?)?;
            let next_area = area_of(&next);
            let added = next_area - cur_area;
            if added <= 1e-9 {
                stop = WaveStop::Saturated;
                break;
            }
            if added < w.min_new_area {
                stop = WaveStop::MinNewArea;
                break;
            }
            let mut pieces: Vec<(Vec<P2>, bool)> = Vec::new();
            for (pts, closed) in region_loops(&next) {
                pieces.extend(split_runs(&pts, closed, step, &keep_point));
            }
            pieces.retain(|(p, closed)| poly::path_length(p, *closed) >= w.line_width);
            let prev_front: Option<Segments> =
                fronts.last().map(|f| Segments::new(&f.iter().map(|x| (x.points.clone(), x.closed)).collect::<Vec<_>>(), w.line_spacing.max(0.5)));
            let support_of = |p: P2| -> f64 {
                match &prev_front {
                    Some(s) => s.dist(p),
                    None => below_edge.dist(p),
                }
            };
            let (front, lost) = order_front(pieces, &support_of, k > 0, w.line_width, &mut cursor);
            dropped += lost;
            if front.is_empty() {
                stop = WaveStop::Saturated;
                break;
            }
            fronts.push(front);
            cur = next;
            cur_area = next_area;
            last_emitted = cur.clone();
        }
    }
    let covered_regions = if fronts.is_empty() {
        Vec::new()
    } else {
        let grown = intersect_all(&grow_all(&last_emitted, w.line_spacing / 2.0)?, &grow_in)?;
        subtract_all(&grown, &supported)?
    };
    let covered_area = area_of(&covered_regions);
    let mut unseeded = Vec::new();
    let mut seeded = Vec::new();
    for piece in &big {
        let hit = area_of(&intersect_all(std::slice::from_ref(piece), &covered_regions)?);
        if hit <= 1e-9 {
            unseeded.extend(islands_of(std::slice::from_ref(piece)));
        } else {
            seeded.push(piece.clone());
        }
    }
    let handled =
        if covered_regions.is_empty() { Vec::new() } else { islands_of(&intersect_all(&grow_all(&covered_regions, w.line_width)?, &seeded)?) };
    let fronts = fronts
        .into_iter()
        .map(|f| f.into_iter().map(|p| Front { points: simplify_open(&p.points, SIMPLIFY_FRONT_MM, p.closed), closed: p.closed }).collect())
        .collect();
    Ok(Some(WavePlan { fronts, covered: islands_of(&covered_regions), overhang_area, covered_area, unseeded, handled, dropped, stop }))
}

/// Orient and order the pieces of one front. Each open piece starts at its best-supported
/// point (splitting it there when that point is inside); pieces are visited nearest first.
/// With `need_touch`, a piece whose best point is further than `width` from the previous
/// front is dropped. Returns the ordered pieces and the number dropped.
fn order_front(
    pieces: Vec<(Vec<P2>, bool)>,
    support_of: &dyn Fn(P2) -> f64,
    need_touch: bool,
    width: f64,
    cursor: &mut Option<P2>,
) -> (Vec<Front>, usize) {
    let mut ready: Vec<Front> = Vec::new();
    let mut dropped = 0usize;
    for (pts, closed) in pieces {
        let scores: Vec<f64> = pts.iter().map(|p| support_of(*p)).collect();
        let Some(best) = scores.iter().copied().reduce(f64::min) else { continue };
        if need_touch && best > width + TIE_MM {
            dropped += 1;
            continue;
        }
        if closed {
            ready.push(Front { points: pts, closed: true });
            continue;
        }
        let (first, last) = (scores.first().copied().unwrap_or(f64::INFINITY), scores.last().copied().unwrap_or(f64::INFINITY));
        if first <= best + TIE_MM || last <= best + TIE_MM {
            ready.push(Front { points: pts, closed: false });
            continue;
        }
        // Best point inside: print outward from it both ways.
        let i = scores.iter().position(|s| *s <= best).unwrap_or(0);
        let (Some(head), Some(tail)) = (pts.get(..=i), pts.get(i..)) else { continue };
        let mut a: Vec<P2> = head.to_vec();
        a.reverse();
        let b: Vec<P2> = tail.to_vec();
        for half in [a, b] {
            if half.len() >= 2 {
                ready.push(Front { points: half, closed: false });
            }
        }
    }
    // Visit nearest first. An open piece whose ends are equally supported may be flipped
    // for shorter travel; otherwise it starts at its better end.
    let mut out = Vec::new();
    while !ready.is_empty() {
        let c = cursor.unwrap_or([0.0, 0.0]);
        let mut pick = 0usize;
        let mut pick_d = f64::INFINITY;
        let mut pick_flip = false;
        for (i, f) in ready.iter().enumerate() {
            let (Some(a), Some(b)) = (f.points.first().copied(), f.points.last().copied()) else { continue };
            let (sa, sb) = (support_of(a), support_of(b));
            let candidates: Vec<(P2, bool)> = if f.closed {
                vec![(a, false)]
            } else if (sa - sb).abs() <= TIE_MM {
                vec![(a, false), (b, true)]
            } else if sa < sb {
                vec![(a, false)]
            } else {
                vec![(b, true)]
            };
            for (p, flip) in candidates {
                let d = if cursor.is_some() { poly::dist(p, c) } else { 0.0 };
                if d < pick_d {
                    pick_d = d;
                    pick = i;
                    pick_flip = flip;
                }
            }
        }
        let mut f = ready.swap_remove(pick);
        if f.closed {
            // Start the loop at the vertex nearest the nozzle.
            if let Some(c) = *cursor {
                let n = f.points.len();
                let mut best = 0usize;
                for (i, p) in f.points.iter().enumerate() {
                    if f.points.get(best).is_some_and(|q| poly::dist(*p, c) < poly::dist(*q, c)) {
                        best = i;
                    }
                }
                if best > 0 && best < n {
                    f.points.rotate_left(best);
                }
            }
            *cursor = f.points.first().copied();
        } else {
            if pick_flip {
                f.points.reverse();
            }
            *cursor = f.points.last().copied();
        }
        out.push(f);
    }
    (out, dropped)
}
