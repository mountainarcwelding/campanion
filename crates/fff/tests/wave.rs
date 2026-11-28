//! Wave overhang geometry: analytic cases and randomized properties.
#![allow(clippy::expect_used, clippy::unwrap_used, clippy::panic)]

use campanion_fff::poly::{self, P2};
use campanion_fff::wave::{WaveStop, plan_waves};
use campanion_fff::{Island, Wave};

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<P2> {
    vec![[x0, y0], [x1, y0], [x1, y1], [x0, y1]]
}

fn circle(c: P2, r: f64, n: usize, ccw: bool) -> Vec<P2> {
    let mut v: Vec<P2> = (0..n)
        .map(|i| {
            let a = std::f64::consts::TAU * i as f64 / n as f64;
            [c[0] + r * a.cos(), c[1] + r * a.sin()]
        })
        .collect();
    if !ccw {
        v.reverse();
    }
    v
}

fn island(outer: Vec<P2>) -> Island {
    Island { outer, holes: vec![] }
}

/// Test-only geometry (not machine data): spacing 0.5, width 0.5, no overlap, no kept walls.
fn wave() -> Wave {
    Wave {
        supported_width: 0.0,
        line_spacing: 0.5,
        line_width: 0.5,
        outer_perimeters: 0,
        perimeter_overlap: 0.0,
        min_area: 0.01,
        min_new_area: 0.0,
        max_fronts: 1000,
    }
}

fn dist_to_rect(p: P2, r: [f64; 4]) -> f64 {
    let dx = (r[0] - p[0]).max(0.0).max(p[0] - r[2]);
    let dy = (r[1] - p[1]).max(0.0).max(p[1] - r[3]);
    (dx * dx + dy * dy).sqrt()
}

#[test]
fn rectangle_ledge_gives_straight_fronts_from_the_edge() {
    let top = island(rect(0.0, 0.0, 30.0, 20.0));
    let below = vec![island(rect(0.0, 0.0, 20.0, 20.0))];
    let plan = plan_waves(&top, &below, 0.0, &wave()).unwrap().expect("overhang");
    assert_eq!(plan.fronts.len(), 20, "fronts at 20.25 .. 29.75");
    for (k, front) in plan.fronts.iter().enumerate() {
        assert_eq!(front.len(), 1, "front {k} is one line");
        let f = &front[0];
        assert!(!f.closed);
        let x = 20.25 + 0.5 * k as f64;
        for p in &f.points {
            assert!((p[0] - x).abs() < 1e-3, "front {k} at x {x}, got {p:?}");
            assert!(p[1] > 0.25 - 0.011 && p[1] < 19.75 + 0.011, "front {k} inside the trim, got {p:?}");
        }
        let len = poly::path_length(&f.points, false);
        assert!((len - 19.5).abs() < 0.025, "front {k} length {len}");
    }
    assert!((plan.overhang_area - 200.0).abs() < 0.01);
    assert!((plan.covered_area - 200.0).abs() < 0.5, "covered {}", plan.covered_area);
    assert!(plan.unseeded.is_empty());
    assert_eq!(plan.stop, WaveStop::Saturated);
}

#[test]
fn supported_width_moves_the_first_front_out() {
    let top = island(rect(0.0, 0.0, 30.0, 20.0));
    let below = vec![island(rect(0.0, 0.0, 20.0, 20.0))];
    let w = Wave { supported_width: 1.0, ..wave() };
    let plan = plan_waves(&top, &below, 0.0, &w).unwrap().expect("overhang");
    let x0 = plan.fronts[0][0].points[0][0];
    assert!((x0 - 21.25).abs() < 1e-3, "first front at 21.25, got {x0}");
    assert!((plan.overhang_area - 180.0).abs() < 0.01);
}

#[test]
fn kept_walls_trim_the_fronts() {
    let top = island(rect(0.0, 0.0, 30.0, 20.0));
    let below = vec![island(rect(0.0, 0.0, 20.0, 20.0))];
    let plan = plan_waves(&top, &below, 1.0, &wave()).unwrap().expect("overhang");
    // Domain is inset 1 mm; fronts stay 0.25 mm further in (less the 0.01 mm trim slack).
    for front in &plan.fronts {
        for f in front {
            for p in &f.points {
                assert!(p[0] <= 28.75 + 0.011 && p[1] >= 1.25 - 0.011 && p[1] <= 18.75 + 0.011, "{p:?}");
            }
        }
    }
    assert_eq!(plan.fronts.len(), 18);
}

#[test]
fn disk_on_a_smaller_disk_gives_closed_rings() {
    let top = island(circle([0.0, 0.0], 10.0, 720, true));
    let below = vec![island(circle([0.0, 0.0], 5.0, 360, true))];
    let plan = plan_waves(&top, &below, 0.0, &wave()).unwrap().expect("overhang");
    assert_eq!(plan.fronts.len(), 10, "rings at 5.25 .. 9.75");
    for (k, front) in plan.fronts.iter().enumerate() {
        assert_eq!(front.len(), 1);
        assert!(front[0].closed, "ring {k} closed");
        let r = 5.25 + 0.5 * k as f64;
        for p in &front[0].points {
            let d = (p[0] * p[0] + p[1] * p[1]).sqrt();
            assert!((d - r).abs() < 0.02, "ring {k} radius {r}, got {d}");
        }
    }
}

#[test]
fn fronts_bend_round_an_inside_corner_as_one_line() {
    // An L-shaped overhang wrapping two sides of a post.
    let top = island(rect(0.0, 0.0, 30.0, 30.0));
    let post = [0.0, 0.0, 20.0, 20.0];
    let below = vec![island(rect(post[0], post[1], post[2], post[3]))];
    let plan = plan_waves(&top, &below, 0.0, &wave()).unwrap().expect("overhang");
    // Fronts reach 10·√2 from the post's corner in the far corner of the ledge.
    assert!(plan.fronts.len() >= 27, "{}", plan.fronts.len());
    for (k, front) in plan.fronts.iter().enumerate() {
        assert_eq!(front.len(), 1, "front {k} is one continuous line round the corner");
        let want = 0.25 + 0.5 * k as f64;
        for p in &front[0].points {
            let d = dist_to_rect(*p, post);
            assert!((d - want).abs() < 0.01, "front {k} at {want} from the post, got {d} at {p:?}");
        }
    }
}

#[test]
fn a_hole_splits_fronts_and_they_join_behind_it() {
    let hole_c = [25.0, 10.0];
    let mut top = island(rect(0.0, 0.0, 30.0, 20.0));
    top.holes.push(circle(hole_c, 2.0, 180, false));
    let below = vec![island(rect(0.0, 0.0, 20.0, 20.0))];
    let plan = plan_waves(&top, &below, 0.0, &wave()).unwrap().expect("overhang");
    let counts: Vec<usize> = plan.fronts.iter().map(Vec::len).collect();
    assert_eq!(counts[0], 1, "{counts:?}");
    assert!(counts.contains(&2), "some fronts split round the hole: {counts:?}");
    for front in &plan.fronts {
        for f in front {
            for p in &f.points {
                let d = poly::dist(*p, hole_c);
                assert!(d >= 2.25 - 0.02, "front keeps half a width off the hole, got {d}");
            }
        }
    }
    assert!(plan.unseeded.is_empty());
}

#[test]
fn a_floating_island_is_unseeded() {
    let top = island(rect(50.0, 0.0, 60.0, 10.0));
    let below = vec![island(rect(0.0, 0.0, 20.0, 20.0))];
    let plan = plan_waves(&top, &below, 0.0, &wave()).unwrap().expect("overhang");
    assert!(plan.fronts.is_empty());
    assert_eq!(plan.unseeded.len(), 1);
    assert!(plan.covered.is_empty());
}

#[test]
fn small_overhangs_are_left_alone() {
    let top = island(rect(0.0, 0.0, 20.2, 20.0));
    let below = vec![island(rect(0.0, 0.0, 20.0, 20.0))];
    let w = Wave { min_area: 5.0, ..wave() };
    assert!(plan_waves(&top, &below, 0.0, &w).unwrap().is_none());
}

#[test]
fn front_cap_and_min_new_area_stop_propagation() {
    let top = island(rect(0.0, 0.0, 30.0, 20.0));
    let below = vec![island(rect(0.0, 0.0, 20.0, 20.0))];
    let capped = plan_waves(&top, &below, 0.0, &Wave { max_fronts: 5, ..wave() }).unwrap().expect("overhang");
    assert_eq!(capped.fronts.len(), 5);
    assert_eq!(capped.stop, WaveStop::MaxFronts);
    assert!((capped.covered_area - 50.0).abs() < 0.5, "covered {}", capped.covered_area);
    // Each step adds 10 mm² (20 × 0.5), the first 5 mm².
    let min = plan_waves(&top, &below, 0.0, &Wave { min_new_area: 7.0, ..wave() }).unwrap().expect("overhang");
    assert!(min.fronts.is_empty());
    assert_eq!(min.stop, WaveStop::MinNewArea);
}

#[test]
fn first_front_starts_at_an_end_and_later_fronts_alternate_for_short_travel() {
    let top = island(rect(0.0, 0.0, 30.0, 20.0));
    let below = vec![island(rect(0.0, 0.0, 20.0, 20.0))];
    let plan = plan_waves(&top, &below, 0.0, &wave()).unwrap().expect("overhang");
    for pair in plan.fronts.windows(2) {
        let end = *pair[0][0].points.last().unwrap();
        let start = pair[1][0].points[0];
        assert!(poly::dist(end, start) < 0.6, "next front starts beside the last end: {end:?} → {start:?}");
    }
}

/// Small deterministic generator (no external crates).
struct Lcg(u64);
impl Lcg {
    fn next(&mut self) -> f64 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        ((self.0 >> 11) as f64) / ((1u64 << 53) as f64)
    }
    fn range(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * self.next()
    }
}

#[test]
fn random_ledges_keep_spacing_and_stay_in_the_overhang() {
    let mut rng = Lcg(0x5eed_0037);
    for case in 0..12 {
        let bw = rng.range(8.0, 15.0);
        let bh = rng.range(8.0, 15.0);
        let below_poly = rect(0.0, 0.0, bw, bh);
        let tw = bw + rng.range(2.0, 6.0);
        let th = bh + rng.range(0.0, 4.0);
        let mut top = island(rect(-rng.range(0.0, 2.0), -rng.range(0.0, 2.0), tw, th));
        if case % 2 == 0 {
            let c = [bw + (tw - bw) / 2.0, bh / 2.0];
            let r = ((tw - bw) / 4.0).min(1.5);
            top.holes.push(circle(c, r, 90, false));
        }
        let w = Wave { line_spacing: rng.range(0.3, 0.45), line_width: 0.45, supported_width: rng.range(0.0, 0.4), ..wave() };
        let below = vec![island(below_poly.clone())];
        let plan = plan_waves(&top, &below, 0.0, &w).unwrap().expect("overhang");
        assert!(!plan.fronts.is_empty(), "case {case}");
        let r = [0.0, 0.0, bw, bh];
        for (k, front) in plan.fronts.iter().enumerate() {
            for f in front {
                for p in &f.points {
                    assert!(dist_to_rect(*p, r) >= w.supported_width + w.line_spacing / 2.0 - 0.01, "case {case} front {k} inside the overhang");
                    assert!(top.contains(*p), "case {case} inside the island");
                }
                if k > 0 {
                    let prev: Vec<(Vec<P2>, bool)> = plan.fronts[k - 1].iter().map(|x| (x.points.clone(), x.closed)).collect();
                    for p in &f.points {
                        let d = min_dist(*p, &prev);
                        assert!(d >= w.line_spacing - 0.01, "case {case} front {k} closer than the spacing: {d}");
                    }
                    let d0 = min_dist(f.points[0], &prev);
                    assert!(d0 <= w.line_width + 0.01, "case {case} front {k} starts touching the last front: {d0}");
                }
            }
        }
        assert!(plan.covered_area <= plan.overhang_area + 0.05, "case {case}");
        assert!(plan.covered_area > 0.6 * plan.overhang_area, "case {case}: {} of {}", plan.covered_area, plan.overhang_area);
    }
}

fn min_dist(p: P2, lines: &[(Vec<P2>, bool)]) -> f64 {
    let mut best = f64::INFINITY;
    for (pts, closed) in lines {
        for w in pts.windows(2) {
            best = best.min(poly::point_segment_distance(p, w[0], w[1]));
        }
        if *closed && pts.len() > 2 {
            best = best.min(poly::point_segment_distance(p, pts[pts.len() - 1], pts[0]));
        }
        if pts.len() == 1 {
            best = best.min(poly::dist(p, pts[0]));
        }
    }
    best
}
