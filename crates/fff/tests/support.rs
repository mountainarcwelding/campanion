//! Normal supports under overhangs: lines or grid, interface layers, Z and XY gaps, every value
//! the user's. Example values for tests only.

#![allow(clippy::expect_used)]

mod common;

use campanion_fff::{PathKind, PrintPath, SliceSettings, SlicedPrint, Support, SupportPattern, SupportSpeeds, build_program, slice};
use campanion_mesh::{Mesh, Triangle};
use common::*;

const XY_GAP: f64 = 0.6;

fn support(z_gap: f64, pattern: SupportPattern) -> Support {
    Support {
        overhang_angle_deg: 50.0,
        pattern,
        spacing: 2.0,
        angle_deg: 0.0,
        line_width: W,
        z_gap,
        xy_gap: XY_GAP,
        interface_layers: 2,
        interface_spacing: 0.6,
    }
}

/// A post (x 5..15) under a slab (x 0..20) from z 2 to 4; y 0..10.
fn tee() -> Vec<Triangle> {
    let mut tris = cube([5.0, 0.0, 0.0], [15.0, 10.0, 2.0]);
    tris.extend(cube([0.0, 0.0, 2.0], [20.0, 10.0, 4.0]));
    tris
}

fn sliced(tris: Vec<Triangle>, sp: Option<Support>) -> (SlicedPrint, SliceSettings) {
    let mut s = settings();
    s.support = sp;
    (slice(&Mesh::new(tris).expect("mesh"), &s, [50.0, 50.0]).expect("slice"), s)
}

fn kinds(print: &SlicedPrint, layer: usize, kind: PathKind) -> Vec<&PrintPath> {
    of(print, layer, kind)
}

fn long_segments(paths: &[&PrintPath], min: f64) -> Vec<([f64; 2], [f64; 2])> {
    paths.iter().flat_map(|p| p.points.windows(2).map(|w| (w[0], w[1]))).filter(|(a, b)| campanion_fff::poly::dist(*a, *b) > min).collect()
}

fn with_speeds() -> campanion_fff::PrintParams {
    let mut p = params();
    p.support = Some(SupportSpeeds { support: 50.0, interface: 30.0 });
    p
}

#[test]
fn supports_fill_under_the_overhang_with_interface_and_gaps() {
    let (print, s) = sliced(tee(), Some(support(0.2, SupportPattern::Lines)));
    // The slab starts on layer 10. One gap layer (9); interface on 8 and 7; support from 6 down.
    for layer in 0..=6 {
        assert!(!kinds(&print, layer, PathKind::Support).is_empty(), "no support on layer {layer}");
        assert!(kinds(&print, layer, PathKind::SupportInterface).is_empty(), "interface on layer {layer}");
    }
    for layer in 7..=8 {
        assert!(!kinds(&print, layer, PathKind::SupportInterface).is_empty(), "no interface on layer {layer}");
        assert!(kinds(&print, layer, PathKind::Support).is_empty(), "support on layer {layer}");
    }
    for layer in 9..print.layers.len() {
        assert!(kinds(&print, layer, PathKind::Support).is_empty() && kinds(&print, layer, PathKind::SupportInterface).is_empty(), "layer {layer}");
    }
    for layer in 0..=8 {
        for p in print.layers[layer].paths.iter().filter(|p| matches!(p.kind, PathKind::Support | PathKind::SupportInterface)) {
            assert_eq!(p.width, W);
            for q in p.points.iter().map(|q| [q[0] - 50.0, q[1] - 50.0]) {
                // Under the slab's overhang, clear of the post by the XY gap (bead edge included).
                assert!(q[0] >= -1e-6 && q[0] <= 20.0 + 1e-6 && q[1] >= -1e-6 && q[1] <= 10.0 + 1e-6, "{q:?}");
                assert!(q[0] <= 5.0 - XY_GAP - W / 2.0 + 1e-6 || q[0] >= 15.0 + XY_GAP + W / 2.0 - 1e-6, "layer {layer}: {q:?} inside the XY gap");
            }
        }
    }
    // Support lines run along the support angle (X), interface lines across it (Y).
    for (a, b) in long_segments(&kinds(&print, 3, PathKind::Support), 2.5) {
        assert!((a[1] - b[1]).abs() < 1e-9, "support segment {a:?}-{b:?}");
        assert!(((a[1] / 2.0) - 0.5).rem_euclid(1.0).min(1.0 - ((a[1] / 2.0) - 0.5).rem_euclid(1.0)) < 1e-6, "row {a:?} off the 2 mm grid");
    }
    let iface = long_segments(&kinds(&print, 8, PathKind::SupportInterface), 1.0);
    assert!(!iface.is_empty());
    for (a, b) in iface {
        assert!((a[0] - b[0]).abs() < 1e-9, "interface segment {a:?}-{b:?}");
    }
    // Printed before the part on each layer.
    let first_part = print.layers[3].paths.iter().position(|p| !matches!(p.kind, PathKind::Support | PathKind::SupportInterface)).expect("part");
    assert!(print.layers[3].paths[..first_part].iter().all(|p| p.kind == PathKind::Support));
    assert!(first_part > 0);
    let issues = verify(&print, &s, &with_speeds());
    assert!(issues.is_empty(), "{:?}", &issues[..issues.len().min(4)]);
}

#[test]
fn zero_z_gap_supports_right_under_the_part() {
    let (print, _) = sliced(tee(), Some(support(0.0, SupportPattern::Lines)));
    assert!(!kinds(&print, 9, PathKind::SupportInterface).is_empty());
    assert!(!kinds(&print, 8, PathKind::SupportInterface).is_empty());
    assert!(kinds(&print, 7, PathKind::SupportInterface).is_empty());
    assert!(!kinds(&print, 7, PathKind::Support).is_empty());
}

#[test]
fn grid_supports_run_both_ways_each_layer() {
    let (print, s) = sliced(tee(), Some(support(0.2, SupportPattern::Grid)));
    let segs = long_segments(&kinds(&print, 3, PathKind::Support), 2.5);
    assert!(segs.iter().any(|(a, b)| (a[1] - b[1]).abs() < 1e-9));
    assert!(segs.iter().any(|(a, b)| (a[0] - b[0]).abs() < 1e-9));
    let issues = verify(&print, &s, &with_speeds());
    assert!(issues.is_empty(), "{:?}", &issues[..issues.len().min(4)]);
}

#[test]
fn support_resting_on_the_part_keeps_the_z_gap_below_too() {
    // A plate (z 0..1) under the post and slab, lifted by 1 mm.
    let mut tris = cube([0.0, 0.0, 0.0], [20.0, 10.0, 1.0]);
    tris.extend(cube([5.0, 0.0, 1.0], [15.0, 10.0, 3.0]));
    tris.extend(cube([0.0, 0.0, 3.0], [20.0, 10.0, 5.0]));
    let (print, s) = sliced(tris, Some(support(0.2, SupportPattern::Lines)));
    // Plate top is layer 4; layer 5 is the bottom gap; support from layer 6 to 11 (slab on 15,
    // gap 14, interface 13 and 12).
    for layer in 0..=5 {
        assert!(kinds(&print, layer, PathKind::Support).is_empty(), "support on layer {layer}");
    }
    for layer in 6..=11 {
        assert!(!kinds(&print, layer, PathKind::Support).is_empty(), "no support on layer {layer}");
    }
    let issues = verify(&print, &s, &with_speeds());
    assert!(issues.is_empty(), "{:?}", &issues[..issues.len().min(4)]);
}

#[test]
fn steep_walls_within_the_angle_need_no_support() {
    let mut sp = support(0.2, SupportPattern::Lines);
    sp.overhang_angle_deg = 89.99;
    let (print, _) = sliced(tee(), Some(sp));
    assert!(print.layers.iter().all(|l| l.paths.iter().all(|p| !matches!(p.kind, PathKind::Support | PathKind::SupportInterface))));
    let (print, _) = sliced(tee(), None);
    assert!(print.layers.iter().all(|l| l.paths.iter().all(|p| !matches!(p.kind, PathKind::Support | PathKind::SupportInterface))));
}

#[test]
fn bad_support_values_are_refused() {
    let mut s = settings();
    s.support = Some(support(0.3, SupportPattern::Lines));
    let err = s.validate().expect_err("not whole layers").to_string();
    assert!(err.contains("z_gap"), "{err}");
    for change in [
        |sp: &mut Support| sp.spacing = 0.0,
        |sp: &mut Support| sp.overhang_angle_deg = 90.0,
        |sp: &mut Support| sp.xy_gap = -1.0,
        |sp: &mut Support| sp.line_width = 0.1,
        |sp: &mut Support| sp.interface_spacing = f64::NAN,
    ] {
        let mut sp = support(0.2, SupportPattern::Lines);
        change(&mut sp);
        s.support = Some(sp);
        assert!(s.validate().is_err(), "{sp:?}");
    }
    let (print, _) = sliced(tee(), Some(support(0.2, SupportPattern::Lines)));
    let err = build_program(&print, &params(), None).expect_err("needs speeds").to_string();
    assert!(err.contains("support"), "{err}");
}

#[test]
fn support_rows_beside_the_part_join_into_zigzags() {
    // Every row on a support layer ends on the XY gap beside the post; connectors may run there.
    let (print, _) = sliced(tee(), Some(support(0.2, SupportPattern::Lines)));
    let paths = kinds(&print, 3, PathKind::Support);
    // Two blocks (left and right of the post), each one zigzag.
    assert_eq!(paths.len(), 2, "{}", paths.len());
}
