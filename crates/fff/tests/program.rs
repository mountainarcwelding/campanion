//! Program building and verification. All values are example values for tests only.

#![allow(clippy::expect_used)]

use campanion_fff::{Cooling, FanPlan, PrintParams, Seam, Skirt, SliceSettings, Speeds, Temps, Widths, build_program, slice, verify_options};
use campanion_ir::{ClBlock, ClMotion, Event, verify_fff};
use campanion_mesh::{Aabb, Mesh, Triangle, Vec3};

fn cube(min: [f64; 3], max: [f64; 3]) -> Vec<Triangle> {
    Aabb::from_corners(Vec3::new(min[0], min[1], min[2]), Vec3::new(max[0], max[1], max[2])).face_triangles().to_vec()
}

/// Example values for tests only.
fn settings() -> SliceSettings {
    let w = 0.45;
    SliceSettings {
        layer_height: 0.2,
        first_layer_height: 0.3,
        widths: Widths { external_perimeter: w, perimeter: w, infill: w, solid: w, top: w, first_layer: 0.5 },
        perimeters: 2,
        top_layers: 3,
        bottom_layers: 3,
        infill_density: 0.2,
        infill_angle_deg: 45.0,
        skirt: Some(Skirt { loops: 1, distance: 3.0 }),
        brim: None,
        seam: Seam::Aligned,
    }
}

/// Example values for tests only.
fn params() -> PrintParams {
    PrintParams {
        filament_diameter: 1.75,
        flow_multiplier: 1.0,
        retract_length: 0.8,
        retract_speed: 35.0,
        retract_min_travel: 1.0,
        zhop: Some(0.2),
        speeds: Speeds { perimeter: 45.0, external_perimeter: 25.0, infill: 80.0, solid: 60.0, top: 40.0, first_layer: 20.0, travel: 150.0, z: 10.0 },
        temps: Temps { nozzle: 215.0, nozzle_first_layer: 220.0, bed: 60.0, bed_first_layer: 65.0 },
        fan: FanPlan { first_layer: 0.0, from_layer: 2, normal: 1.0 },
        cooling: Some(Cooling { min_layer_time: 10.0, min_speed: 10.0 }),
        max_volumetric: Some(12.0),
    }
}

#[test]
fn a_two_part_print_verifies_clean() {
    let mut tris = cube([0.0, 0.0, 0.0], [20.0, 20.0, 3.0]);
    tris.extend(cube([30.0, 0.0, 0.0], [35.0, 5.0, 6.0]));
    let s = settings();
    let print = slice(&Mesh::new(tris).expect("mesh"), &s, [100.0, 100.0]).expect("slice");
    let p = params();
    let program = build_program(&print, &p, Some("example".into())).expect("program");
    let report = verify_fff(&program, &verify_options(&s, &p, [0.0, 250.0, 0.0, 210.0], 200.0));
    assert!(report.issues.is_empty(), "{:?}", &report.issues[..report.issues.len().min(5)]);
    assert_eq!(report.layers as usize, print.layers.len());
    assert!(report.retractions > 0);
    assert!(report.filament_mm > 0.0);
    // Small upper layers (only the 5 mm post) are slowed for the minimum layer time but not
    // below the minimum speed; check one feed on the last layer.
    let blocks: Vec<&ClBlock> = program.toolpaths().iter().flat_map(|t| t.blocks()).collect();
    let last_layer = blocks.iter().rposition(|b| matches!(b, ClBlock::Event(Event::Layer { .. }))).expect("layer");
    let feeds: Vec<f64> = blocks[last_layer..]
        .iter()
        .filter_map(|b| match b {
            ClBlock::Motion(ClMotion::Linear { feed, extrude_mm: Some(e), .. }) if *e > 0.0 => Some(*feed),
            _ => None,
        })
        .collect();
    assert!(feeds.iter().all(|f| *f >= 10.0 * 60.0 - 1e-9 && *f < 45.0 * 60.0), "{feeds:?}");
}

#[test]
fn missing_bed_room_is_found_by_verify() {
    let s = settings();
    let print = slice(&Mesh::new(cube([0.0, 0.0, 0.0], [20.0, 20.0, 1.0])).expect("mesh"), &s, [0.0, 0.0]).expect("slice");
    let p = params();
    let program = build_program(&print, &p, None).expect("program");
    // The skirt sits outside the part, below X 0.
    let report = verify_fff(&program, &verify_options(&s, &p, [0.0, 250.0, 0.0, 210.0], 200.0));
    assert!(report.issues.iter().any(|i| matches!(i, campanion_ir::FffIssue::OutOfBounds { .. })));
}

#[test]
fn bad_params_are_listed_together() {
    let mut p = params();
    p.speeds.travel = 0.0;
    p.temps.nozzle = f64::NAN;
    p.fan.normal = 2.0;
    let s = settings();
    let print = slice(&Mesh::new(cube([0.0, 0.0, 0.0], [20.0, 20.0, 1.0])).expect("mesh"), &s, [50.0, 50.0]).expect("slice");
    let err = build_program(&print, &p, None).expect_err("refused").to_string();
    assert!(err.contains("travel speed") && err.contains("nozzle temp") && err.contains("fan normal"), "{err}");
}
