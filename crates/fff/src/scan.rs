//! Scan-line intervals on loops, and 1-D interval booleans.
//!
//! Skins and infill are found along scan lines instead of with area booleans: each line is cut
//! against the layer's own infill area and against the neighbouring layers' outlines, and the
//! intervals are combined in one dimension, which is exact and cannot fail on touching edges.

use crate::poly::P2;

/// Sorted, disjoint `[start, end]` intervals along one scan line.
pub type Spans = Vec<(f64, f64)>;

/// Edges of a set of closed loops, bucketed by Y for fast scan queries.
#[derive(Clone, Debug)]
pub struct EdgeSet {
    edges: Vec<(P2, P2)>,
    bins: Vec<Vec<u32>>,
    y0: f64,
    bin: f64,
}

impl EdgeSet {
    /// Build from loops (the closing edge is implied). `bin` is the bucket height, millimetres.
    pub fn new<'a>(loops: impl IntoIterator<Item = &'a [P2]>, bin: f64) -> Self {
        let mut edges = Vec::new();
        for l in loops {
            let n = l.len();
            for i in 0..n {
                let (Some(a), Some(b)) = (l.get(i), l.get((i + 1) % n)) else { continue };
                // Horizontal edges never cut a scan line but still count for [`Self::crosses`].
                if a != b {
                    edges.push((*a, *b));
                }
            }
        }
        let mut y0 = f64::INFINITY;
        let mut y1 = f64::NEG_INFINITY;
        for (a, b) in &edges {
            y0 = y0.min(a[1].min(b[1]));
            y1 = y1.max(a[1].max(b[1]));
        }
        let bin = if bin.is_finite() && bin > 0.0 { bin } else { 1.0 };
        let count = if edges.is_empty() { 0 } else { (((y1 - y0) / bin).floor() as usize).saturating_add(1).min(1_000_000) };
        let bin = if count == 1_000_000 { (y1 - y0) / 999_999.0 } else { bin };
        let mut bins: Vec<Vec<u32>> = vec![Vec::new(); count];
        for (index, (a, b)) in edges.iter().enumerate() {
            let lo = ((a[1].min(b[1]) - y0) / bin).floor().max(0.0) as usize;
            let hi = ((a[1].max(b[1]) - y0) / bin).floor().max(0.0) as usize;
            for slot in bins.iter_mut().take(hi.saturating_add(1)).skip(lo) {
                slot.push(index as u32);
            }
        }
        Self { edges, bins, y0, bin }
    }

    /// Whether the open segment `a`–`b` touches or crosses any edge.
    pub fn crosses(&self, a: P2, b: P2) -> bool {
        let lo = ((a[1].min(b[1]) - self.y0) / self.bin).floor().max(0.0) as usize;
        let hi = ((a[1].max(b[1]) - self.y0) / self.bin).floor().max(0.0) as usize;
        let mut seen = std::collections::BTreeSet::new();
        for slot in self.bins.iter().take(hi.saturating_add(1)).skip(lo) {
            for index in slot {
                if !seen.insert(*index) {
                    continue;
                }
                if let Some((p, q)) = self.edges.get(*index as usize)
                    && segments_touch(a, b, *p, *q)
                {
                    return true;
                }
            }
        }
        false
    }

    /// Even-odd inside spans on the line `Y = y`.
    pub fn spans(&self, y: f64) -> Spans {
        let mut xs: Vec<f64> = Vec::new();
        let slot = ((y - self.y0) / self.bin).floor();
        if slot < 0.0 {
            return Vec::new();
        }
        let Some(list) = self.bins.get(slot as usize) else { return Vec::new() };
        for index in list {
            let Some((a, b)) = self.edges.get(*index as usize) else { continue };
            // Half-open rule so a vertex on the line is counted once.
            if (a[1] > y) != (b[1] > y) {
                xs.push(a[0] + (y - a[1]) * (b[0] - a[0]) / (b[1] - a[1]));
            }
        }
        xs.sort_by(f64::total_cmp);
        xs.chunks_exact(2).filter_map(|pair| (pair[1] > pair[0]).then_some((pair[0], pair[1]))).collect()
    }
}

fn orient(a: P2, b: P2, c: P2) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

/// Closed segments `a`–`b` and `p`–`q` share a point.
fn segments_touch(a: P2, b: P2, p: P2, q: P2) -> bool {
    let (d1, d2, d3, d4) = (orient(p, q, a), orient(p, q, b), orient(a, b, p), orient(a, b, q));
    if ((d1 > 0.0 && d2 < 0.0) || (d1 < 0.0 && d2 > 0.0)) && ((d3 > 0.0 && d4 < 0.0) || (d3 < 0.0 && d4 > 0.0)) {
        return true;
    }
    let on = |s: P2, e: P2, r: P2, d: f64| {
        d == 0.0 && r[0] >= s[0].min(e[0]) && r[0] <= s[0].max(e[0]) && r[1] >= s[1].min(e[1]) && r[1] <= s[1].max(e[1])
    };
    on(p, q, a, d1) || on(p, q, b, d2) || on(a, b, p, d3) || on(a, b, q, d4)
}

/// Everything.
pub fn universe() -> Spans {
    vec![(f64::NEG_INFINITY, f64::INFINITY)]
}

/// Intersection of two span lists.
pub fn intersect(a: &Spans, b: &Spans) -> Spans {
    let mut out = Vec::new();
    let (mut i, mut j) = (0, 0);
    while let (Some(x), Some(y)) = (a.get(i), b.get(j)) {
        let lo = x.0.max(y.0);
        let hi = x.1.min(y.1);
        if hi > lo {
            out.push((lo, hi));
        }
        if x.1 < y.1 { i += 1 } else { j += 1 }
    }
    out
}

/// `a` minus `b`.
pub fn subtract(a: &Spans, b: &Spans) -> Spans {
    let mut out = Vec::new();
    for &(start, end) in a {
        let mut cur = start;
        for &(bs, be) in b {
            if be <= cur || bs >= end {
                continue;
            }
            if bs > cur {
                out.push((cur, bs));
            }
            cur = cur.max(be);
            if cur >= end {
                break;
            }
        }
        if cur < end {
            out.push((cur, end));
        }
    }
    out
}

/// Union of two span lists.
pub fn union(a: &Spans, b: &Spans) -> Spans {
    let mut all: Vec<(f64, f64)> = a.iter().chain(b.iter()).copied().collect();
    all.sort_by(|x, y| x.0.total_cmp(&y.0));
    let mut out: Spans = Vec::new();
    for (s, e) in all {
        match out.last_mut() {
            Some(last) if s <= last.1 => last.1 = last.1.max(e),
            _ => out.push((s, e)),
        }
    }
    out
}

/// Shrink every span by `d` at both ends; spans that vanish are dropped.
pub fn shrink(a: &Spans, d: f64) -> Spans {
    a.iter().filter_map(|&(s, e)| (e - s > 2.0 * d).then_some((s + d, e - d))).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn square_with_hole_spans() {
        let outer = vec![[0.0, 0.0], [10.0, 0.0], [10.0, 10.0], [0.0, 10.0]];
        let hole = vec![[4.0, 4.0], [4.0, 6.0], [6.0, 6.0], [6.0, 4.0]];
        let set = EdgeSet::new([outer.as_slice(), hole.as_slice()], 1.0);
        assert_eq!(set.spans(5.0), vec![(0.0, 4.0), (6.0, 10.0)]);
        assert_eq!(set.spans(1.0), vec![(0.0, 10.0)]);
        assert!(set.spans(11.0).is_empty());
        assert!(set.spans(-1.0).is_empty());
    }

    #[test]
    fn crossing_test_sees_edges() {
        let outer = vec![[0.0, 0.0], [10.0, 0.0], [10.0, 10.0], [0.0, 10.0]];
        let hole = vec![[4.0, 4.0], [4.0, 6.0], [6.0, 6.0], [6.0, 4.0]];
        let set = EdgeSet::new([outer.as_slice(), hole.as_slice()], 1.0);
        assert!(!set.crosses([1.0, 1.0], [1.0, 3.0]));
        assert!(set.crosses([5.0, 1.0], [5.0, 9.0]));
        assert!(set.crosses([9.0, 5.0], [11.0, 5.0]));
    }

    #[test]
    fn interval_booleans() {
        let a = vec![(0.0, 10.0)];
        let b = vec![(2.0, 3.0), (5.0, 12.0)];
        assert_eq!(intersect(&a, &b), vec![(2.0, 3.0), (5.0, 10.0)]);
        assert_eq!(subtract(&a, &b), vec![(0.0, 2.0), (3.0, 5.0)]);
        assert_eq!(intersect(&a, &universe()), a);
        assert!(subtract(&a, &universe()).is_empty());
        assert_eq!(shrink(&vec![(0.0, 10.0), (20.0, 20.5)], 1.0), vec![(1.0, 9.0)]);
        assert_eq!(union(&vec![(0.0, 2.0), (5.0, 6.0)], &vec![(1.0, 3.0), (6.0, 7.0), (9.0, 10.0)]), vec![(0.0, 3.0), (5.0, 7.0), (9.0, 10.0)]);
    }
}
