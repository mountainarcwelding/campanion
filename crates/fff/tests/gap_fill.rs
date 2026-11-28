//! Gap fill: areas inside the walls too narrow for the next wall or for fill get one bead of
//! varying width down their middle. Example values for tests only.

#![allow(clippy::expect_used)]

mod common;

use campanion_fff::{GapFill, PathKind, PrintPath, SliceSettings, SlicedPrint, bead_spacing, build_program, gap_bead_width, poly, slice};
use campanion_mesh::Mesh;
use common::*;

/// A strip `width` wide and 20 mm long, turned `deg` about the origin, shifted to (100, 100).
fn strip(width: f64, deg: f64, s: &SliceSettings) -> SlicedPrint {
    let (c, sn) = (deg.to_radians().cos(), deg.to_radians().sin());
    let r = |x: f64, y: f64| [x * c - y * sn, x * sn + y * c];
    let outline = [r(0.0, 0.0), r(20.0, 0.0), r(20.0, width), r(0.0, width)];
    slice(&Mesh::new(prism(&outline, 0.0, 2.0)).expect("mesh"), s, [100.0, 100.0]).expect("slice")
}

fn gaps(print: &SlicedPrint, layer: usize) -> Vec<&PrintPath> {
    of(print, layer, PathKind::GapFill)
}

/// The gap inside two walls of a strip `width` wide.
fn expected_gap(width: f64) -> f64 {
    let s = bead_spacing(W, H);
    width - 2.0 * (W / 2.0 + s / 2.0 + s / 2.0 + s / 2.0)
}

fn check_strip(width: f64, deg: f64) {
    let mut s = settings();
    s.gap_fill = Some(GapFill { min_width: 0.1 });
    let print = strip(width, deg, &s);
    let gap = expected_gap(width);
    let bead = gap_bead_width(gap, H);
    let (c, sn) = (deg.to_radians().cos(), deg.to_radians().sin());
    for layer in [5, 6] {
        let paths = gaps(&print, layer);
        assert!(!paths.is_empty(), "{deg}°: no gap fill on layer {layer}");
        let mut along = 0.0;
        for p in &paths {
            assert_eq!(p.widths.len(), p.points.len() - 1);
            assert!(!p.closed);
            for (i, w) in p.points.windows(2).enumerate() {
                // Back to the strip's own frame.
                let local = |q: [f64; 2]| {
                    let (x, y) = (q[0] - 100.0, q[1] - 100.0);
                    [x * c + y * sn, -x * sn + y * c]
                };
                let (a, b) = (local(w[0]), local(w[1]));
                for q in [a, b] {
                    // Inside the gap everywhere; on its middle away from the gap's ends.
                    assert!((q[1] - width / 2.0).abs() <= gap / 2.0 + 1e-6, "{deg}°: point {q:?} outside the gap");
                    if q[0] > 1.5 && q[0] < 18.5 {
                        assert!((q[1] - width / 2.0).abs() < 1e-3, "{deg}°: point {q:?} off the middle");
                    }
                }
                let width_i = p.widths[i];
                assert!(width_i <= W + 1e-9 && width_i >= gap_bead_width(0.1, H) - 1e-9);
                if a[0] > 3.0 && a[0] < 17.0 && b[0] > 3.0 && b[0] < 17.0 {
                    assert!((width_i - bead).abs() < 2e-3, "{deg}°: width {width_i} for a {gap} mm gap (bead {bead})");
                    along += poly::dist(a, b);
                }
            }
        }
        assert!(along > 13.0, "{deg}°: only {along} mm filled in the middle");
    }
    let mut p = params();
    p.gap_fill_speed = Some(20.0);
    assert!(verify(&print, &s, &p).is_empty(), "{deg}°");
}

#[test]
fn a_strip_too_narrow_for_fill_gets_one_bead_down_its_middle() {
    check_strip(2.0, 0.0);
}

#[test]
fn the_middle_is_found_at_any_angle() {
    for deg in [30.0, 45.0, 60.0, 90.0, 125.0] {
        check_strip(2.0, deg);
    }
}

#[test]
fn gaps_narrower_than_the_minimum_stay_empty_and_off_means_none() {
    let mut s = settings();
    let print = strip(2.0, 0.0, &s);
    assert!(print.layers.iter().all(|l| l.paths.iter().all(|p| p.kind != PathKind::GapFill)));
    s.gap_fill = Some(GapFill { min_width: 0.4 });
    let print = strip(2.0, 0.0, &s);
    assert!(gaps(&print, 5).is_empty());
}

#[test]
fn gap_fill_needs_its_speed_and_a_positive_minimum() {
    let mut s = settings();
    s.gap_fill = Some(GapFill { min_width: 0.1 });
    let print = strip(2.0, 0.0, &s);
    let err = build_program(&print, &params(), None).expect_err("refused").to_string();
    assert!(err.contains("gap fill speed"), "{err}");
    s.gap_fill = Some(GapFill { min_width: 0.0 });
    assert!(s.validate().is_err());
}

#[test]
fn a_wide_plate_has_no_gap_fill_in_its_middle() {
    let mut s = settings();
    s.gap_fill = Some(GapFill { min_width: 0.1 });
    let print = slice(&Mesh::new(cube([0.0, 0.0, 0.0], [20.0, 20.0, 2.0])).expect("mesh"), &s, [0.0, 0.0]).expect("slice");
    for p in gaps(&print, 5) {
        for q in &p.points {
            let edge = q[0].min(20.0 - q[0]).min(q[1]).min(20.0 - q[1]);
            assert!(edge < 2.0, "gap fill at {q:?} in the open middle");
        }
    }
}

#[test]
fn a_plain_cube_gets_little_or_no_gap_fill() {
    let mut s = settings();
    s.gap_fill = Some(GapFill { min_width: 0.1 });
    let print = slice(&Mesh::new(cube([0.0, 0.0, 0.0], [20.0, 20.0, 2.0])).expect("mesh"), &s, [0.0, 0.0]).expect("slice");
    let total: f64 =
        print.layers.iter().flat_map(|l| l.paths.iter()).filter(|p| p.kind == PathKind::GapFill).map(|p| poly::path_length(&p.points, false)).sum();
    // Square corners leave at most slivers; nothing like a full line.
    assert!(total < 5.0, "{total} mm of gap fill in a plain cube");
}
