//! Plain polygon helpers: points are `[x, y]` millimetres, loops are open lists (the last point
//! joins the first).

/// A point in the layer plane, millimetres.
pub type P2 = [f64; 2];

/// Signed area: positive for counter-clockwise.
pub fn signed_area(points: &[P2]) -> f64 {
    let n = points.len();
    if n < 3 {
        return 0.0;
    }
    let mut sum = 0.0;
    for i in 0..n {
        let a = points[i];
        let b = points[(i + 1) % n];
        sum += a[0] * b[1] - b[0] * a[1];
    }
    sum / 2.0
}

/// Even-odd point-in-polygon. Points on an edge may go either way.
pub fn contains(points: &[P2], p: P2) -> bool {
    let n = points.len();
    let mut inside = false;
    let mut j = n.wrapping_sub(1);
    for i in 0..n {
        let (a, b) = (points[i], points[j % n]);
        if (a[1] > p[1]) != (b[1] > p[1]) {
            let x = a[0] + (p[1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1]);
            if p[0] < x {
                inside = !inside;
            }
        }
        j = i;
    }
    inside
}

/// Length of a path; closed paths include the closing edge.
pub fn path_length(points: &[P2], closed: bool) -> f64 {
    let mut total = 0.0;
    for pair in points.windows(2) {
        total += dist(pair[0], pair[1]);
    }
    if closed
        && points.len() > 2
        && let (Some(first), Some(last)) = (points.first(), points.last())
    {
        total += dist(*last, *first);
    }
    total
}

/// Euclidean distance.
pub fn dist(a: P2, b: P2) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2)).sqrt()
}

/// Axis-aligned bounds `[min_x, min_y, max_x, max_y]`, or `None` for no points.
pub fn bounds<'a>(points: impl IntoIterator<Item = &'a P2>) -> Option<[f64; 4]> {
    let mut out: Option<[f64; 4]> = None;
    for p in points {
        out = Some(match out {
            None => [p[0], p[1], p[0], p[1]],
            Some(b) => [b[0].min(p[0]), b[1].min(p[1]), b[2].max(p[0]), b[3].max(p[1])],
        });
    }
    out
}

/// Drop points closer than `eps` to the previous one, and a closing duplicate.
pub fn dedupe(points: &[P2], eps: f64) -> Vec<P2> {
    let mut out: Vec<P2> = Vec::with_capacity(points.len());
    for p in points {
        if out.last().is_none_or(|last| dist(*last, *p) > eps) {
            out.push(*p);
        }
    }
    while out.len() > 1 && out.first().zip(out.last()).is_some_and(|(a, b)| dist(*a, *b) <= eps) {
        out.pop();
    }
    out
}

/// Closed-loop Douglas-Peucker: keeps every point farther than `tol` from the simplified loop.
pub fn simplify_loop(points: &[P2], tol: f64) -> Vec<P2> {
    let n = points.len();
    if n < 4 || tol <= 0.0 {
        return points.to_vec();
    }
    // Anchor at the point farthest from the first one so the loop splits into two chains.
    let first = points[0];
    let mut far = 0usize;
    let mut far_d = -1.0;
    for (i, p) in points.iter().enumerate() {
        let d = dist(first, *p);
        if d > far_d {
            far_d = d;
            far = i;
        }
    }
    if far == 0 {
        return points.to_vec();
    }
    let mut keep = vec![false; n];
    keep[0] = true;
    keep[far] = true;
    simplify_chain(points, 0, far, tol, &mut keep);
    // Second chain: far..n then back to 0, handled with wrapped indices.
    let chain: Vec<P2> = points[far..].iter().copied().chain(std::iter::once(first)).collect();
    let mut keep2 = vec![false; chain.len()];
    let last = chain.len() - 1;
    simplify_chain(&chain, 0, last, tol, &mut keep2);
    for (offset, kept) in keep2.iter().enumerate().take(last) {
        if *kept {
            keep[far + offset] = true;
        }
    }
    points.iter().zip(keep).filter_map(|(p, k)| k.then_some(*p)).collect()
}

fn simplify_chain(points: &[P2], start: usize, end: usize, tol: f64, keep: &mut [bool]) {
    // Iterative to bound stack depth on hostile input.
    let mut stack = vec![(start, end)];
    while let Some((s, e)) = stack.pop() {
        if e <= s + 1 {
            continue;
        }
        let (a, b) = (points[s], points[e]);
        let mut best = 0.0;
        let mut index = s;
        for (i, p) in points.iter().enumerate().take(e).skip(s + 1) {
            let d = point_segment_distance(*p, a, b);
            if d > best {
                best = d;
                index = i;
            }
        }
        if best > tol {
            keep[index] = true;
            stack.push((s, index));
            stack.push((index, e));
        }
    }
}

/// Distance from `p` to segment `a`-`b`.
pub fn point_segment_distance(p: P2, a: P2, b: P2) -> f64 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let len2 = dx * dx + dy * dy;
    if len2 <= 0.0 {
        return dist(p, a);
    }
    let t = (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / len2).clamp(0.0, 1.0);
    dist(p, [a[0] + t * dx, a[1] + t * dy])
}

/// Rotate by `angle` radians about the origin.
pub fn rotate(p: P2, cos: f64, sin: f64) -> P2 {
    [p[0] * cos - p[1] * sin, p[0] * sin + p[1] * cos]
}

/// Convex hull (counter-clockwise, no repeated points), Andrew's monotone chain.
pub fn convex_hull(points: &[P2]) -> Vec<P2> {
    let mut pts: Vec<P2> = points.iter().copied().filter(|p| p[0].is_finite() && p[1].is_finite()).collect();
    pts.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    pts.dedup();
    if pts.len() < 3 {
        return pts;
    }
    let cross = |o: P2, a: P2, b: P2| (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
    let mut lower: Vec<P2> = Vec::new();
    for p in &pts {
        while lower.len() >= 2 && cross(lower[lower.len() - 2], lower[lower.len() - 1], *p) <= 0.0 {
            lower.pop();
        }
        lower.push(*p);
    }
    let mut upper: Vec<P2> = Vec::new();
    for p in pts.iter().rev() {
        while upper.len() >= 2 && cross(upper[upper.len() - 2], upper[upper.len() - 1], *p) <= 0.0 {
            upper.pop();
        }
        upper.push(*p);
    }
    lower.pop();
    upper.pop();
    lower.extend(upper);
    lower
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square(s: f64) -> Vec<P2> {
        vec![[0.0, 0.0], [s, 0.0], [s, s], [0.0, s]]
    }

    #[test]
    fn area_contains_and_length() {
        assert!((signed_area(&square(2.0)) - 4.0).abs() < 1e-12);
        let mut cw = square(2.0);
        cw.reverse();
        assert!((signed_area(&cw) + 4.0).abs() < 1e-12);
        assert!(contains(&square(2.0), [1.0, 1.0]));
        assert!(!contains(&square(2.0), [3.0, 1.0]));
        assert!((path_length(&square(2.0), true) - 8.0).abs() < 1e-12);
        assert!((path_length(&square(2.0), false) - 6.0).abs() < 1e-12);
    }

    #[test]
    fn simplify_keeps_corners_and_drops_collinear_points() {
        let mut pts = Vec::new();
        for i in 0..10 {
            pts.push([i as f64, 0.0]);
        }
        pts.extend([[10.0, 0.0], [10.0, 10.0], [0.0, 10.0]]);
        let out = simplify_loop(&pts, 1e-6);
        assert_eq!(out.len(), 4, "{out:?}");
        assert!((signed_area(&out) - 100.0).abs() < 1e-9);
    }

    #[test]
    fn hull_of_square_with_inner_points() {
        let mut pts = square(4.0);
        pts.push([2.0, 2.0]);
        pts.push([1.0, 3.0]);
        let hull = convex_hull(&pts);
        assert_eq!(hull.len(), 4);
        assert!((signed_area(&hull) - 16.0).abs() < 1e-12);
    }

    #[test]
    fn dedupe_drops_closing_duplicate() {
        let out = dedupe(&[[0.0, 0.0], [1.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 0.0]], 1e-9);
        assert_eq!(out.len(), 3);
    }
}
