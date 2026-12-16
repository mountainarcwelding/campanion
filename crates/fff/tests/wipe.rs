//! Wipe: on a retraction after printing, the nozzle moves back along the path it just printed
//! while the filament is pulled back. All values are example values for tests only.

#![allow(clippy::expect_used)]

use campanion_fff::{
    Cooling, FanPlan, InfillPattern, PrintParams, Seam, Skirt, SliceSettings, Speeds, Temps, TopFill, Widths, build_program, poly, slice,
    verify_options,
};
use campanion_ir::{ClBlock, ClMotion, FffIssue, verify_fff};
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

fn wiped(distance: f64) -> (campanion_ir::Program, PrintParams, SliceSettings) {
    let mut tris = cube([0.0, 0.0, 0.0], [20.0, 20.0, 2.0]);
    tris.extend(cube([30.0, 0.0, 0.0], [35.0, 5.0, 2.0]));
    let s = settings();
    let print = slice(&Mesh::new(tris).expect("mesh"), &s, [100.0, 100.0]).expect("slice");
    let mut p = params();
    p.wipe = Some(distance);
    (build_program(&print, &p, None).expect("program"), p, s)
}

#[test]
fn wipe_retracts_while_moving_back_over_the_last_path_and_verifies() {
    let (program, p, s) = wiped(1.5);
    let report = verify_fff(&program, &verify_options(&s, &p, [0.0, 250.0, 0.0, 210.0], 200.0));
    assert!(report.issues.is_empty(), "{:?}", &report.issues[..report.issues.len().min(5)]);
    // Collect wipe runs: consecutive moving moves with negative extrusion.
    let mut runs: Vec<(f64, f64)> = Vec::new(); // (distance, filament)
    let mut open: Option<(f64, f64)> = None;
    let mut cur: Option<[f64; 2]> = None;
    let mut printed: Vec<[[f64; 2]; 2]> = Vec::new();
    for tp in program.toolpaths() {
        for block in tp.blocks() {
            let ClBlock::Motion(m) = block else { continue };
            let (to, e) = match m {
                ClMotion::Rapid { to, .. } => (to.tip(), None),
                ClMotion::Linear { to, extrude_mm, .. } => (to.tip(), *extrude_mm),
                _ => continue,
            };
            let q = [to.x(), to.y()];
            let d = cur.map_or(0.0, |c| poly::dist(c, q));
            match e {
                Some(e) if e < 0.0 && d > 1e-9 => {
                    let c = cur.expect("position");
                    // Every wipe move runs along a segment that was printed.
                    let on = |pt: [f64; 2]| printed.iter().any(|s| poly::point_segment_distance(pt, s[0], s[1]) < 1e-6);
                    assert!(on(c) && on(q) && on([(c[0] + q[0]) / 2.0, (c[1] + q[1]) / 2.0]), "wipe {c:?} -> {q:?} is off the printed path");
                    let r = open.get_or_insert((0.0, 0.0));
                    r.0 += d;
                    r.1 += -e;
                }
                _ => {
                    if let Some(r) = open.take() {
                        runs.push(r);
                    }
                    if let Some(e) = e
                        && e > 0.0
                        && d > 1e-9
                    {
                        printed.push([cur.expect("position"), q]);
                    }
                }
            }
            cur = Some(q);
        }
    }
    assert!(runs.len() > 5, "{} wipes", runs.len());
    for (d, f) in &runs {
        assert!(*d <= 1.5 + 1e-6, "wipe of {d} mm");
        assert!((f - p.retract_length).abs() < 1e-6, "wipe retracted {f} mm");
    }
}

#[test]
fn a_wiped_program_needs_the_wipe_allowance_in_verify() {
    let (program, p, s) = wiped(1.5);
    let mut options = verify_options(&s, &p, [0.0, 250.0, 0.0, 210.0], 200.0);
    options.wipe_max = None;
    let report = verify_fff(&program, &options);
    assert!(report.issues.iter().any(|i| matches!(i, FffIssue::RetractWhileMoving { .. })));
    options.wipe_max = Some(0.5);
    let report = verify_fff(&program, &options);
    assert!(report.issues.iter().any(|i| matches!(i, FffIssue::WipeTooLong { .. })), "{:?}", report.issues.first());
}

#[test]
fn a_bad_wipe_distance_is_refused() {
    let mut p = params();
    for bad in [0.0, -1.0, f64::NAN] {
        p.wipe = Some(bad);
        assert!(p.validate().is_err(), "{bad}");
    }
}
