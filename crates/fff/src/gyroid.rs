//! Gyroid infill: the cross-section of the gyroid surface
//! `sin x·cos y + sin y·cos z + sin z·cos x = 0` at each layer's height.
//!
//! The curves are traced with marching squares on a grid over the infill area and clipped to it.
//! The period is chosen so the curve length per unit area equals `density / bead spacing`, the
//! same material as straight lines at that density. The unit gyroid's curve length per area is
//! measured numerically once (averaged over a full period in Z), not taken from a table.

use std::collections::HashMap;
use std::sync::OnceLock;

use crate::poly::{self, P2};

fn field(x: f64, y: f64, z: f64) -> f64 {
    x.sin() * y.cos() + y.sin() * z.cos() + z.sin() * x.cos()
}

/// Contours of the gyroid at phase `zu` over a grid `nx × ny` cells of `step` mm from `origin`.
/// `k` converts millimetres to gyroid units (radians).
fn contours(origin: P2, nx: usize, ny: usize, step: f64, k: f64, zu: f64) -> Vec<Vec<P2>> {
    let at = |i: usize, j: usize| [origin[0] + i as f64 * step, origin[1] + j as f64 * step];
    let mut v = vec![0.0; (nx + 1) * (ny + 1)];
    for j in 0..=ny {
        for i in 0..=nx {
            let p = at(i, j);
            let mut f = field(p[0] * k, p[1] * k, zu);
            if f == 0.0 {
                f = f64::MIN_POSITIVE;
            }
            if let Some(slot) = v.get_mut(j * (nx + 1) + i) {
                *slot = f;
            }
        }
    }
    let val = |i: usize, j: usize| v.get(j * (nx + 1) + i).copied().unwrap_or(1.0);
    // Edge ids: horizontal (i,j)-(i+1,j) = 2·(j·(nx+1)+i), vertical (i,j)-(i,j+1) = that + 1.
    let hid = |i: usize, j: usize| 2 * (j * (nx + 1) + i) as u64;
    let vid = |i: usize, j: usize| 2 * (j * (nx + 1) + i) as u64 + 1;
    let mut points: HashMap<u64, P2> = HashMap::new();
    let mut links: HashMap<u64, Vec<u64>> = HashMap::new();
    let cross = |id: u64, a: P2, fa: f64, b: P2, fb: f64, points: &mut HashMap<u64, P2>| {
        points.entry(id).or_insert_with(|| {
            let t = fa / (fa - fb);
            [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])]
        });
    };
    for j in 0..ny {
        for i in 0..nx {
            let c = [(i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1)];
            let f: Vec<f64> = c.iter().map(|&(a, b)| val(a, b)).collect();
            let (Some(&f0), Some(&f1), Some(&f2), Some(&f3)) = (f.first(), f.get(1), f.get(2), f.get(3)) else { continue };
            let edges = [(hid(i, j), 0usize, 1usize), (vid(i + 1, j), 1, 2), (hid(i, j + 1), 3, 2), (vid(i, j), 0, 3)];
            let fv = [f0, f1, f2, f3];
            let mut crossed = Vec::new();
            for (e, (id, a, b)) in edges.iter().enumerate() {
                let (fa, fb) = (fv[*a], fv[*b]);
                if (fa > 0.0) != (fb > 0.0) {
                    let (pa, pb) = (at(c[*a].0, c[*a].1), at(c[*b].0, c[*b].1));
                    cross(*id, pa, fa, pb, fb, &mut points);
                    crossed.push(e);
                }
            }
            let mut segs: Vec<(usize, usize)> = Vec::new();
            match crossed.len() {
                2 => segs.push((crossed[0], crossed[1])),
                4 => {
                    let centre = (f0 + f1 + f2 + f3) / 4.0;
                    if (centre > 0.0) == (f0 > 0.0) {
                        segs.push((0, 1));
                        segs.push((2, 3));
                    } else {
                        segs.push((3, 0));
                        segs.push((1, 2));
                    }
                }
                _ => {}
            }
            for (a, b) in segs {
                let (ia, ib) = (edges[a].0, edges[b].0);
                links.entry(ia).or_default().push(ib);
                links.entry(ib).or_default().push(ia);
            }
        }
    }
    // Trace chains: open ones from their ends first, then closed loops.
    let mut keys: Vec<u64> = links.keys().copied().collect();
    keys.sort_unstable();
    let mut used: std::collections::HashSet<(u64, u64)> = std::collections::HashSet::new();
    let key = |a: u64, b: u64| if a < b { (a, b) } else { (b, a) };
    let mut out = Vec::new();
    let starts: Vec<u64> = keys.iter().copied().filter(|k| links.get(k).is_some_and(|l| l.len() == 1)).chain(keys.iter().copied()).collect();
    for start in starts {
        let mut chain = vec![start];
        let mut current = start;
        loop {
            let next = links.get(&current).and_then(|l| l.iter().copied().find(|n| !used.contains(&key(current, *n))));
            let Some(n) = next else { break };
            used.insert(key(current, n));
            chain.push(n);
            current = n;
        }
        if chain.len() >= 2 {
            out.push(chain.iter().filter_map(|id| points.get(id).copied()).collect());
        }
    }
    out
}

/// Curve length per unit area of the gyroid with period 2π, averaged over one period in Z.
pub fn unit_length_per_area() -> f64 {
    static VALUE: OnceLock<f64> = OnceLock::new();
    *VALUE.get_or_init(|| {
        let n = 256;
        let tau = std::f64::consts::TAU;
        let samples = 16;
        let mut total = 0.0;
        for s in 0..samples {
            let zu = tau * (s as f64 + 0.5) / samples as f64;
            for c in contours([0.0, 0.0], n, n, tau / n as f64, 1.0, zu) {
                total += poly::path_length(&c, false);
            }
        }
        total / (tau * tau) / samples as f64
    })
}

/// Gyroid curves over `bounds` (`[x0, y0, x1, y1]`) at height `z`, for line `spacing` and
/// `density`, clipped with `inside`. Pieces shorter than `min_len` are dropped. `step` is the
/// sampling grid, millimetres.
pub fn infill(bounds: [f64; 4], z: f64, spacing: f64, density: f64, step: f64, min_len: f64, inside: &dyn Fn(P2) -> bool) -> Vec<Vec<P2>> {
    if !(density > 0.0 && spacing > 0.0 && step > 0.0) {
        return Vec::new();
    }
    let tau = std::f64::consts::TAU;
    let period = tau * unit_length_per_area() * spacing / density;
    let k = tau / period;
    let mut step = step.min(period / 32.0);
    let (w, h) = (bounds[2] - bounds[0], bounds[3] - bounds[1]);
    // Keep the grid to at most 16 million cells by sampling more coarsely on huge areas.
    while (w / step).ceil() * (h / step).ceil() > 16.0e6 {
        step *= 2.0;
    }
    let nx = ((w / step).ceil() as usize).max(1) + 2;
    let ny = ((h / step).ceil() as usize).max(1) + 2;
    let origin = [bounds[0] - step, bounds[1] - step];
    let mut out = Vec::new();
    for curve in contours(origin, nx, ny, step, k, z * k) {
        let mut run: Vec<P2> = Vec::new();
        let mut prev: Option<(P2, bool)> = None;
        for p in curve {
            let now = inside(p);
            if let Some((q, was)) = prev
                && was != now
            {
                // Bisect to the boundary, keeping the inside end.
                let (mut a, mut b) = if was { (q, p) } else { (p, q) };
                for _ in 0..30 {
                    let m = [(a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0];
                    if inside(m) {
                        a = m;
                    } else {
                        b = m;
                    }
                }
                if was {
                    run.push(a);
                    flush(&mut run, min_len, &mut out);
                } else {
                    run.push(a);
                }
            }
            if now {
                run.push(p);
            }
            prev = Some((p, now));
        }
        flush(&mut run, min_len, &mut out);
    }
    out
}

fn flush(run: &mut Vec<P2>, min_len: f64, out: &mut Vec<Vec<P2>>) {
    let mut pts: Vec<P2> = Vec::with_capacity(run.len());
    for p in run.drain(..) {
        if pts.last().is_none_or(|last| poly::dist(*last, p) > 1e-9) {
            pts.push(p);
        }
    }
    if pts.len() >= 2 && poly::path_length(&pts, false) >= min_len {
        out.push(pts);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unit_length_is_measured_and_stable() {
        let l = unit_length_per_area();
        // Rough bounds only: the curves are lines of order one per π in each direction.
        assert!(l > 0.2 && l < 1.0, "{l}");
        // A finer grid agrees to within a fraction of a percent.
        let tau = std::f64::consts::TAU;
        let fine: f64 =
            contours([0.0, 0.0], 512, 512, tau / 512.0, 1.0, tau * 0.5 / 16.0).iter().map(|c| poly::path_length(c, false)).sum::<f64>() / (tau * tau);
        let coarse: f64 =
            contours([0.0, 0.0], 256, 256, tau / 256.0, 1.0, tau * 0.5 / 16.0).iter().map(|c| poly::path_length(c, false)).sum::<f64>() / (tau * tau);
        assert!((fine - coarse).abs() < 0.005 * fine, "{fine} vs {coarse}");
    }
}
