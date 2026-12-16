//! Program building and verification. All values are example values for tests only.

#![allow(clippy::expect_used)]

use campanion_fff::{
    Cooling, FanPlan, InfillPattern, PrintParams, Seam, Skirt, SliceSettings, Speeds, Temps, TopFill, Widths, build_program, slice, verify_options,
};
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
        infill_pattern: InfillPattern::Lines,
        top_fill: TopFill::Zigzag,
        bridges: None,
        infill_anchor: None,
        gap_fill: None,
        support: None,
        measure_overhangs: false,
        wave: None,
        infill_wall_overlap_mm: None,
        infill_height: None,
        bridge_line_width: None,
        internal_solid_width: None,
        gap_fill_width: None,
        skirt_brim_width: None,
        support_interface_width: None,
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
        approach_height: Some(5.0),
        end_lift: None,
        wipe: None,
        bridge: None,
        speeds: Speeds { perimeter: 45.0, external_perimeter: 25.0, infill: 80.0, solid: 60.0, top: 40.0, first_layer: 20.0, travel: 150.0, z: 10.0 },
        temps: Temps { nozzle: 215.0, nozzle_first_layer: 220.0, bed: 60.0, bed_first_layer: 65.0 },
        fan: FanPlan { first_layer: 0.0, from_layer: 2, normal: 1.0 },
        cooling: Some(Cooling { min_layer_time: 10.0, min_speed: 10.0 }),
        max_volumetric: Some(12.0),
        overhang_speeds: Vec::new(),
        support: None,
        gap_fill_speed: None,
        wave: None,
        extrusion: None,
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

fn first_rapids(program: &campanion_ir::Program) -> Vec<([f64; 3], f64)> {
    program
        .toolpaths()
        .iter()
        .flat_map(|t| t.blocks())
        .filter_map(|b| match b {
            ClBlock::Motion(ClMotion::Rapid { to, feed }) => {
                let t = to.tip();
                Some(([t.x(), t.y(), t.z()], feed.unwrap_or(0.0)))
            }
            _ => None,
        })
        .collect()
}

fn last_motion_before_end_heaters(program: &campanion_ir::Program) -> Option<ClBlock> {
    let blocks: Vec<&ClBlock> = program.toolpaths().iter().flat_map(|t| t.blocks()).collect();
    let end = blocks.iter().rposition(|b| {
        matches!(b, ClBlock::Event(Event::Heater { celsius, .. }) if *celsius == 0.0)
            || matches!(b, ClBlock::Event(Event::Fan { fraction }) if *fraction == 0.0)
    })?;
    blocks[..end].iter().rev().find(|b| matches!(b, ClBlock::Motion(_))).copied().cloned()
}

#[test]
fn the_first_approach_raises_in_z_then_travels_in_xy_then_lowers() {
    let s = settings();
    let print = slice(&Mesh::new(cube([0.0, 0.0, 0.0], [10.0, 10.0, 1.0])).expect("mesh"), &s, [50.0, 50.0]).expect("slice");
    let program = build_program(&print, &params(), None).expect("program");
    let rapids = first_rapids(&program);
    assert!(rapids.len() >= 3, "need a Z raise, an XY travel and a Z down, got {rapids:?}");
    let ([_x0, _y0, z0], f0) = rapids[0];
    let ([x1, y1, z1], f1) = rapids[1];
    let ([x2, y2, z2], f2) = rapids[2];
    assert!((z0 - 5.0).abs() < 1e-9, "first move should raise to approach height, got {z0}");
    assert!((f0 - 10.0 * 60.0).abs() < 1e-9, "Z raise uses the Z speed, got {f0}");
    assert!((z1 - 5.0).abs() < 1e-9 && (f1 - 150.0 * 60.0).abs() < 1e-9, "second move is XY at the approach height at travel speed, got {rapids:?}");
    assert!((x2 - x1).abs() < 1e-9 && (y2 - y1).abs() < 1e-9, "Z down keeps XY, got {rapids:?}");
    assert!((z2 - print.layers[0].z).abs() < 1e-9, "then lower to the first layer, got {z2}");
    assert!((f2 - 10.0 * 60.0).abs() < 1e-9, "Z down uses the Z speed, got {f2}");
    let report = verify_fff(&program, &verify_options(&s, &params(), [0.0, 250.0, 0.0, 210.0], 200.0));
    assert!(report.issues.is_empty(), "{:?}", report.issues);
}

#[test]
fn the_program_lifts_z_at_the_end_from_a_user_value() {
    let s = settings();
    let print = slice(&Mesh::new(cube([0.0, 0.0, 0.0], [10.0, 10.0, 1.0])).expect("mesh"), &s, [50.0, 50.0]).expect("slice");
    let program = build_program(&print, &params(), None).expect("program");
    let last = last_motion_before_end_heaters(&program).expect("motion before heaters off");
    match last {
        ClBlock::Motion(ClMotion::Rapid { to, feed }) => {
            let t = to.tip();
            // zhop 0.2, last layer at 1.0 (or 0.9 midplane); end Z is last + zhop, at least approach 5.
            assert!(t.z() >= 5.0 - 1e-9, "end lift should reach at least the approach height, got {}", t.z());
            assert!((feed.unwrap_or(0.0) - 10.0 * 60.0).abs() < 1e-9, "end lift uses the Z speed");
        }
        other => panic!("expected a Z rapid lift, got {other:?}"),
    }
}

#[test]
fn a_job_without_approach_height_or_zhop_is_refused() {
    let mut p = params();
    p.approach_height = None;
    p.zhop = None;
    p.end_lift = None;
    let s = settings();
    let print = slice(&Mesh::new(cube([0.0, 0.0, 0.0], [10.0, 10.0, 1.0])).expect("mesh"), &s, [50.0, 50.0]).expect("slice");
    let err = build_program(&print, &p, None).expect_err("refused").to_string();
    assert!(err.contains("approach_height"), "{err}");
}
