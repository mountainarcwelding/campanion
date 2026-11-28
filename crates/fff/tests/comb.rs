//! Travel routing inside the part. All shapes are example values for tests only.

#![allow(clippy::expect_used)]

use campanion_fff::Island;
use campanion_fff::comb::Comb;
use campanion_fff::poly;

fn square(x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<[f64; 2]> {
    vec![[x0, y0], [x1, y0], [x1, y1], [x0, y1]]
}

fn u_shape() -> Island {
    Island { outer: vec![[0.0, 0.0], [20.0, 0.0], [20.0, 20.0], [14.0, 20.0], [14.0, 6.0], [6.0, 6.0], [6.0, 20.0], [0.0, 20.0]], holes: vec![] }
}

fn stays_inside(island: &Island, path: &[[f64; 2]]) {
    for w in path.windows(2) {
        for k in 1..20 {
            let t = k as f64 / 20.0;
            let p = [w[0][0] + t * (w[1][0] - w[0][0]), w[0][1] + t * (w[1][1] - w[0][1])];
            let on_edge = std::iter::once(&island.outer)
                .chain(island.holes.iter())
                .any(|l| (0..l.len()).any(|i| poly::point_segment_distance(p, l[i], l[(i + 1) % l.len()]) < 1e-6));
            let inside = poly::contains(&island.outer, p) && island.holes.iter().all(|h| !poly::contains(h, p));
            assert!(inside || on_edge, "{p:?} is outside");
        }
    }
}

#[test]
fn a_travel_across_the_notch_of_a_u_goes_round_it() {
    let u = u_shape();
    let comb = Comb::new(std::slice::from_ref(&u), 0.45).expect("comb");
    let (a, b) = ([3.0, 18.0], [17.0, 18.0]);
    let way = comb.route(a, b).expect("routed");
    assert!(!way.is_empty());
    let mut path = vec![a];
    path.extend(way.iter().copied());
    path.push(b);
    stays_inside(&u, &path);
    // Close to the shortest path round the notch corners (6,6) and (14,6), inset by the margin.
    let len = poly::path_length(&path, false);
    let shortest = poly::dist(a, [6.0, 6.0]) + 8.0 + poly::dist([14.0, 6.0], b);
    assert!(len >= shortest - 1e-9 && len < shortest + 2.0, "{len} vs {shortest}");
    assert!(!comb.crosses_inside(path[0], path[1]));
    assert!(comb.crosses_inside(a, b));
}

#[test]
fn a_travel_across_a_hole_goes_round_it_and_a_clear_one_stays_straight() {
    let plate = Island { outer: square(0.0, 0.0, 20.0, 20.0), holes: vec![square(6.0, 6.0, 14.0, 14.0).into_iter().rev().collect()] };
    let comb = Comb::new(std::slice::from_ref(&plate), 0.45).expect("comb");
    let (a, b) = ([10.0, 2.0], [10.0, 18.0]);
    let way = comb.route(a, b).expect("routed");
    let mut path = vec![a];
    path.extend(way);
    path.push(b);
    stays_inside(&plate, &path);
    assert_eq!(comb.route([1.0, 1.0], [19.0, 3.0]), Some(vec![]));
    // Ends on the boundary (an external perimeter start) count as inside.
    assert!(comb.route([0.0, 10.0], [10.0, 20.0]).is_some());
}

#[test]
fn a_travel_between_islands_or_from_outside_with_nothing_in_the_way_stays_straight() {
    let a = Island { outer: square(0.0, 0.0, 5.0, 5.0), holes: vec![] };
    let b = Island { outer: square(10.0, 0.0, 15.0, 5.0), holes: vec![] };
    let comb = Comb::new(&[a, b], 0.45).expect("comb");
    assert_eq!(comb.route([1.0, 1.0], [11.0, 1.0]), None);
    assert_eq!(comb.route([-3.0, 1.0], [1.0, 1.0]), None);
}
