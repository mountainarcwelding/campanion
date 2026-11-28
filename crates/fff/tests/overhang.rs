//! Overhang slowdown: each wall segment records how much of its bead rests on the layer below,
//! and the program caps its speed from the user's table. Example values for tests only.

#![allow(clippy::expect_used)]

mod common;

use campanion_fff::{OverhangSpeed, PathKind, SlicedPrint, build_program, slice};
use campanion_ir::{ClBlock, ClMotion, Event, MoveRole, PrintFeature};
use campanion_mesh::Mesh;
use common::*;

/// A 10 mm post (x 5..15) under a 20 mm slab (x 0..20) from z 2 to 4.
fn tee(measure: bool) -> (SlicedPrint, campanion_fff::SliceSettings) {
    let mut tris = cube([5.0, 0.0, 0.0], [15.0, 10.0, 2.0]);
    tris.extend(cube([0.0, 0.0, 2.0], [20.0, 10.0, 4.0]));
    let mut s = settings();
    s.measure_overhangs = measure;
    (slice(&Mesh::new(tris).expect("mesh"), &s, [50.0, 50.0]).expect("slice"), s)
}

fn table() -> Vec<OverhangSpeed> {
    vec![OverhangSpeed { overlap: 0.0, speed: 10.0 }, OverhangSpeed { overlap: 0.5, speed: 20.0 }]
}

#[test]
fn wall_segments_record_the_supported_fraction() {
    let (print, _) = tee(true);
    // Layer 10 is the slab's first layer: its ends hang over air.
    let ext = of(&print, 10, PathKind::ExternalPerimeter);
    assert_eq!(ext.len(), 1);
    let p = ext[0];
    let n = p.points.len();
    assert_eq!(p.support.len(), n, "one value per segment, closing segment included");
    let (mut air, mut held) = (0, 0);
    for i in 0..n {
        let a = p.points[i];
        let b = p.points[(i + 1) % n];
        let mid = [(a[0] + b[0]) / 2.0 - 50.0, (a[1] + b[1]) / 2.0 - 50.0];
        let f = p.support[i];
        assert!((0.0..=1.0).contains(&f), "{f}");
        if mid[0] < 4.0 || mid[0] > 16.0 {
            assert!(f < 1e-9, "segment at {mid:?} over air has {f}");
            air += 1;
        }
        if mid[0] > 6.0 && mid[0] < 14.0 {
            assert!(f > 1.0 - 1e-9, "segment at {mid:?} over the post has {f}");
            held += 1;
        }
    }
    assert!(air > 0 && held > 0);
    // The next layer rests on the slab: everything is supported.
    for p in of(&print, 11, PathKind::ExternalPerimeter) {
        assert!(p.support.iter().all(|f| *f > 1.0 - 1e-9));
    }
    // Off by default: nothing is measured.
    let (plain, _) = tee(false);
    assert!(plain.layers.iter().all(|l| l.paths.iter().all(|p| p.support.is_empty())));
}

#[test]
fn overhanging_segments_print_at_the_table_speed_and_verify() {
    let (print, s) = tee(true);
    let mut p = params();
    p.overhang_speeds = table();
    assert!(verify(&print, &s, &p).is_empty());
    let program = build_program(&print, &p, None).expect("program");
    let mut feature = None;
    let mut layer = 0;
    let mut slab_ext_feeds = Vec::new();
    for b in program.toolpaths().iter().flat_map(|t| t.blocks()) {
        match b {
            ClBlock::Event(Event::Feature { feature: f }) => feature = Some(*f),
            ClBlock::Event(Event::Layer { index, .. }) => layer = *index,
            ClBlock::Motion(ClMotion::Linear { feed, extrude_mm: Some(e), role: MoveRole::Cut, .. }) if *e > 0.0 && layer == 10 => {
                if feature == Some(PrintFeature::ExternalPerimeter) {
                    slab_ext_feeds.push(*feed / 60.0);
                }
            }
            _ => {}
        }
    }
    let slowest = slab_ext_feeds.iter().copied().fold(f64::INFINITY, f64::min);
    let fastest = slab_ext_feeds.iter().copied().fold(0.0, f64::max);
    assert!((slowest - 10.0).abs() < 1e-9, "{slowest}");
    assert!((fastest - 25.0).abs() < 1e-9, "{fastest}");
    // Without a table the same print keeps the wall speed.
    let program = build_program(&print, &params(), None).expect("program");
    let min_ext = program
        .toolpaths()
        .iter()
        .flat_map(|t| t.blocks())
        .filter_map(|b| match b {
            ClBlock::Motion(ClMotion::Linear { feed, extrude_mm: Some(e), role: MoveRole::Cut, .. }) if *e > 0.0 => Some(*feed / 60.0),
            _ => None,
        })
        .fold(f64::INFINITY, f64::min);
    assert!(min_ext >= 20.0 - 1e-9, "{min_ext}");
}

#[test]
fn table_must_be_increasing_and_in_range() {
    let (print, _) = tee(true);
    let mut p = params();
    p.overhang_speeds = vec![OverhangSpeed { overlap: 0.5, speed: 20.0 }, OverhangSpeed { overlap: 0.2, speed: 10.0 }];
    assert!(build_program(&print, &p, None).is_err());
    p.overhang_speeds = vec![OverhangSpeed { overlap: 1.5, speed: 20.0 }];
    assert!(build_program(&print, &p, None).is_err());
    p.overhang_speeds = vec![OverhangSpeed { overlap: 0.5, speed: 0.0 }];
    assert!(build_program(&print, &p, None).is_err());
}
