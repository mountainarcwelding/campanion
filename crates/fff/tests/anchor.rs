//! Sparse infill anchors: each sparse line end continues along the edge of the infill area for
//! at most the user's anchor length, never closer than one bead spacing to the next anchor.
//! Example values for tests only.

#![allow(clippy::expect_used)]

mod common;

use campanion_fff::{InfillPattern, PathKind, PrintPath, SliceSettings, SlicedPrint, bead_spacing, poly, slice};
use campanion_mesh::Mesh;
use common::*;

/// The 20 mm cube's infill-area edge, inset by half an infill bead: where anchors run.
fn anchor_rect() -> [f64; 4] {
    let s = bead_spacing(W, H);
    let d = W / 2.0 + s / 2.0 + s / 2.0 + s / 2.0 + W / 2.0;
    [d, d, 20.0 - d, 20.0 - d]
}

fn plate(s: &SliceSettings) -> SlicedPrint {
    slice(&Mesh::new(cube([0.0, 0.0, 0.0], [20.0, 20.0, 6.0])).expect("mesh"), s, [0.0, 0.0]).expect("slice")
}

/// Length of the run along the anchor edge from one end of `path` (`start` or end).
fn edge_run(path: &PrintPath, start: bool) -> f64 {
    let pts: Vec<[f64; 2]> = if start { path.points.clone() } else { path.points.iter().rev().copied().collect() };
    let mut run = 0.0;
    for w in pts.windows(2) {
        let on = |p: [f64; 2]| to_rect_edge(p, anchor_rect()) < 1e-4;
        let mid = [(w[0][0] + w[1][0]) / 2.0, (w[0][1] + w[1][1]) / 2.0];
        if !(on(w[0]) && on(w[1]) && on(mid)) {
            break;
        }
        run += poly::dist(w[0], w[1]);
    }
    run
}

fn check_layer(print: &SlicedPrint, layer: usize, max_len: f64) -> usize {
    let paths = of(print, layer, PathKind::Infill);
    assert!(!paths.is_empty(), "no infill on layer {layer}");
    let mut anchored = 0;
    for p in &paths {
        for (end, start) in [(p.points[0], true), (*p.points.last().expect("end"), false)] {
            assert!(to_rect_edge(end, anchor_rect()) < 1e-4, "layer {layer}: end {end:?} not on the infill edge");
            let run = edge_run(p, start);
            assert!(run <= max_len + 1e-6, "layer {layer}: anchor {run} longer than {max_len}");
            if run > 1e-6 {
                anchored += 1;
            }
        }
    }
    // Different paths stay a bead spacing apart at their ends.
    let spacing = bead_spacing(W, H);
    for (i, a) in paths.iter().enumerate() {
        for b in paths.iter().skip(i + 1) {
            for pa in [a.points[0], *a.points.last().expect("a")] {
                for w in b.points.windows(2) {
                    let d = poly::point_segment_distance(pa, w[0], w[1]);
                    assert!(d >= spacing * (1.0 - 1e-6), "layer {layer}: ends {d} mm apart");
                }
            }
        }
    }
    anchored
}

#[test]
fn sparse_line_ends_run_along_the_infill_edge_up_to_the_anchor_length() {
    let mut s = settings();
    let plain = plate(&s);
    // Without anchors the line ends stop short of the edge.
    let ends: Vec<[f64; 2]> = of(&plain, 15, PathKind::Infill).iter().map(|p| p.points[0]).collect();
    assert!(ends.iter().any(|e| to_rect_edge(*e, anchor_rect()) > 0.1), "{ends:?}");

    s.infill_anchor = Some(2.5);
    let print = plate(&s);
    let mut anchored = 0;
    for layer in 12..=17 {
        anchored += check_layer(&print, layer, 2.5);
    }
    assert!(anchored > 0);
    // Skin layers are untouched.
    assert_eq!(of(&print, 1, PathKind::Solid).len(), of(&plain, 1, PathKind::Solid).len());
    assert!(verify(&print, &s, &params()).is_empty());
}

#[test]
fn grid_and_gyroid_ends_are_anchored_too() {
    for pattern in [InfillPattern::Grid, InfillPattern::Gyroid] {
        let mut s = settings();
        s.infill_pattern = pattern;
        s.infill_anchor = Some(1.5);
        let print = plate(&s);
        let mut anchored = 0;
        for layer in 12..=17 {
            anchored += check_layer(&print, layer, 1.5);
        }
        assert!(anchored > 0, "{pattern:?}");
        assert!(verify(&print, &s, &params()).is_empty(), "{pattern:?}");
    }
}

#[test]
fn anchors_stay_out_of_solid_skin_next_to_the_sparse_area() {
    // A step: the left half rises higher, so at the step's top the right half is solid skin
    // while the left half is still sparse. Anchors must not run under the skin.
    let mut tris = cube([0.0, 0.0, 0.0], [20.0, 20.0, 3.0]);
    tris.extend(cube([0.0, 0.0, 3.0], [10.0, 20.0, 6.0]));
    let mut s = settings();
    s.infill_anchor = Some(5.0);
    let print = slice(&Mesh::new(tris).expect("mesh"), &s, [0.0, 0.0]).expect("slice");
    // Layer 13 (z 2.8) has the right half in its top skin band.
    for p in of(&print, 13, PathKind::Infill) {
        for q in &p.points {
            assert!(q[0] < 10.0 + 1e-6, "sparse point {q:?} under the skin");
        }
    }
    assert!(verify(&print, &s, &params()).is_empty());
}

#[test]
fn anchor_length_must_be_positive() {
    let mut s = settings();
    s.infill_anchor = Some(0.0);
    assert!(s.validate().is_err());
}
