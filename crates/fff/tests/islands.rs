//! Travel between islands goes round any island that holds neither end, instead of over its
//! perimeters. Example values for tests only.

#![allow(clippy::expect_used)]

mod common;

use campanion_fff::comb::Comb;
use campanion_fff::{Island, build_program, poly, slice};
use campanion_ir::{ClBlock, ClMotion};
use campanion_mesh::Mesh;
use common::*;

fn square(x0: f64, y0: f64, x1: f64, y1: f64) -> Island {
    Island { outer: vec![[x0, y0], [x1, y0], [x1, y1], [x0, y1]], holes: vec![] }
}

/// The segment passes through the open square (not just along its edge).
fn through(a: [f64; 2], b: [f64; 2], r: [f64; 4]) -> bool {
    (1..200).any(|k| {
        let t = k as f64 / 200.0;
        let p = [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])];
        p[0] > r[0] + 1e-6 && p[0] < r[2] - 1e-6 && p[1] > r[1] + 1e-6 && p[1] < r[3] - 1e-6
    })
}

#[test]
fn a_travel_goes_round_an_island_in_the_way() {
    let comb = Comb::new(&[square(0.0, 0.0, 5.0, 5.0), square(10.0, 0.0, 15.0, 5.0), square(20.0, 0.0, 25.0, 5.0)], 0.25).expect("comb");
    let (a, b) = ([2.5, 2.5], [22.5, 2.5]);
    let via = comb.route(a, b).expect("routed");
    assert!(!via.is_empty());
    let mut path = vec![a];
    path.extend(via);
    path.push(b);
    for w in path.windows(2) {
        // Clear of the middle island grown by the margin (the bead's outer edge).
        assert!(!through(w[0], w[1], [9.75, -0.25, 15.25, 5.25]), "{:?}-{:?} crosses the middle island", w[0], w[1]);
    }
    // The detour is the short way round: under 20 + 2·(the grown island's height).
    assert!(poly::path_length(&path, false) < 20.0 + 2.0 * 6.0, "{}", poly::path_length(&path, false));
    // Nothing in the way: straight.
    assert_eq!(comb.route([2.5, 2.5], [12.5, 2.5]), None);
    assert_eq!(comb.route([2.5, 2.5], [2.5, 20.0]), None);
}

#[test]
fn a_print_of_three_posts_never_travels_over_the_middle_one() {
    let mut tris = cube([0.0, 0.0, 0.0], [5.0, 5.0, 1.0]);
    tris.extend(cube([10.0, 0.0, 0.0], [15.0, 5.0, 1.0]));
    tris.extend(cube([20.0, 0.0, 0.0], [25.0, 5.0, 1.0]));
    tris.extend(cube([10.0, 20.0, 0.0], [15.0, 25.0, 1.0]));
    let s = settings();
    let print = slice(&Mesh::new(tris).expect("mesh"), &s, [50.0, 50.0]).expect("slice");
    let p = params();
    assert!(verify(&print, &s, &p).is_empty());
    let program = build_program(&print, &p, None).expect("program");
    let squares = [[50.0, 50.0, 55.0, 55.0], [60.0, 50.0, 65.0, 55.0], [70.0, 50.0, 75.0, 55.0], [60.0, 70.0, 65.0, 75.0]];
    let mut at: Option<[f64; 2]> = None;
    let mut checked = 0;
    for b in program.toolpaths().iter().flat_map(|t| t.blocks()) {
        let ClBlock::Motion(m) = b else { continue };
        let (to, rapid) = match m {
            ClMotion::Rapid { to, .. } => (to, true),
            ClMotion::Linear { to, .. } => (to, false),
            _ => continue,
        };
        let q = [to.tip().x(), to.tip().y()];
        if rapid && let Some(p0) = at {
            for r in squares {
                let holds = |p: [f64; 2]| p[0] >= r[0] - 1e-6 && p[0] <= r[2] + 1e-6 && p[1] >= r[1] - 1e-6 && p[1] <= r[3] + 1e-6;
                if !holds(p0) && !holds(q) && poly::dist(p0, q) > 1e-9 {
                    assert!(!through(p0, q, r), "travel {p0:?} -> {q:?} crosses {r:?}");
                    checked += 1;
                }
            }
        }
        at = Some(q);
    }
    assert!(checked > 0);
}
