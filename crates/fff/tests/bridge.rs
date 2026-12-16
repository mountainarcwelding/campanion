//! Bridges: skin over nothing is printed as bridge lines across the shortest way over the gap,
//! with the user's bridge flow, speed and fan. Internal bridges: the first solid layer over
//! sparse infill. All values are example values for tests only.

#![allow(clippy::expect_used)]

use campanion_fff::{
    BridgeParams, Bridges, Cooling, FanPlan, InfillPattern, PathKind, PrintParams, Seam, SliceSettings, SliceWarning, SlicedPrint, Speeds, Temps,
    TopFill, Widths, build_program, filament_per_mm, slice, verify_options,
};
use campanion_ir::{ClBlock, ClMotion, Event, PrintFeature, verify_fff};
use campanion_mesh::{Aabb, Mesh, Triangle, Vec3};

fn cube(min: [f64; 3], max: [f64; 3]) -> Vec<Triangle> {
    Aabb::from_corners(Vec3::new(min[0], min[1], min[2]), Vec3::new(max[0], max[1], max[2])).face_triangles().to_vec()
}

/// Example values for tests only.
fn settings(bridges: Option<Bridges>) -> SliceSettings {
    let w = 0.45;
    SliceSettings {
        layer_height: 0.2,
        first_layer_height: 0.2,
        widths: Widths { external_perimeter: w, perimeter: w, infill: w, solid: w, top: w, first_layer: 0.5 },
        perimeters: 2,
        top_layers: 3,
        bottom_layers: 3,
        infill_density: 0.2,
        infill_angle_deg: 45.0,
        skirt: None,
        brim: None,
        seam: Seam::Aligned,
        infill_pattern: InfillPattern::Lines,
        top_fill: TopFill::Zigzag,
        bridges,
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
fn params(bridge: Option<BridgeParams>) -> PrintParams {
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
        bridge,
        speeds: Speeds { perimeter: 45.0, external_perimeter: 25.0, infill: 80.0, solid: 60.0, top: 40.0, first_layer: 20.0, travel: 150.0, z: 10.0 },
        temps: Temps { nozzle: 215.0, nozzle_first_layer: 220.0, bed: 60.0, bed_first_layer: 65.0 },
        fan: FanPlan { first_layer: 0.0, from_layer: 2, normal: 0.5 },
        cooling: Some(Cooling { min_layer_time: 10.0, min_speed: 10.0 }),
        max_volumetric: None,
        overhang_speeds: Vec::new(),
        support: None,
        gap_fill_speed: None,
        wave: None,
        extrusion: None,
    }
}

/// Example values for tests only.
const BRIDGE: BridgeParams = BridgeParams { flow_ratio: 0.8, speed: 30.0, fan: 1.0 };

/// Two 5 x 20 mm pillars 10 mm apart in X, 3 mm tall, under a 20 x 20 x 1 mm deck. The short
/// way across the gap is along X.
fn span_print(bridges: Option<Bridges>) -> SlicedPrint {
    let mut tris = cube([0.0, 0.0, 0.0], [5.0, 20.0, 3.0]);
    tris.extend(cube([15.0, 0.0, 0.0], [20.0, 20.0, 3.0]));
    tris.extend(cube([0.0, 0.0, 3.0], [20.0, 20.0, 4.0]));
    slice(&Mesh::new(tris).expect("mesh"), &settings(bridges), [100.0, 100.0]).expect("slice")
}

/// First layer whose cut is above the pillar tops.
fn deck_layer(print: &SlicedPrint) -> usize {
    print.layers.iter().position(|l| l.z - l.height / 2.0 > 3.0).expect("deck")
}

#[test]
fn skin_over_the_gap_is_bridged_along_the_short_way_and_anchored_on_both_sides() {
    let print = span_print(Some(Bridges { internal: false }));
    let deck = deck_layer(&print);
    let layer = &print.layers[deck];
    let bridges: Vec<_> = layer.paths.iter().filter(|p| p.kind == PathKind::Bridge).collect();
    assert!(!bridges.is_empty(), "no bridge paths on layer {deck}");
    assert!(layer.paths.iter().all(|p| p.kind != PathKind::Bottom), "bottom skin left on the bridge layer");
    // Long segments run along X (within 2 degrees).
    let mut long = 0;
    for p in &bridges {
        for w in p.points.windows(2) {
            let (dx, dy) = (w[1][0] - w[0][0], w[1][1] - w[0][1]);
            if dx.hypot(dy) > 5.0 {
                long += 1;
                assert!(dy.abs() <= dx.abs() * 2f64.to_radians().tan(), "segment {:?} -> {:?} is not across the gap", w[0], w[1]);
            }
        }
    }
    assert!(long > 10, "{long} long bridge lines");
    // Anchored: lines reach past both gap edges (x 105 and 115 on the bed) onto the pillars.
    let xs: Vec<f64> = bridges.iter().flat_map(|p| p.points.iter().map(|q| q[0])).collect();
    let (lo, hi) = xs.iter().fold((f64::MAX, f64::MIN), |(a, b), x| (a.min(*x), b.max(*x)));
    assert!(lo < 105.0 - 0.2 && hi > 115.0 + 0.2, "bridge lines span {lo}..{hi}");
    assert!(!print.warnings.iter().any(|w| matches!(w, SliceWarning::OverAir { layer, .. } if *layer == deck)), "{:?}", print.warnings);
    // The layer above the bridge is ordinary skin.
    assert!(print.layers[deck + 1].paths.iter().all(|p| p.kind != PathKind::Bridge));
}

#[test]
fn without_bridges_the_gap_is_reported_over_air() {
    let print = span_print(None);
    let deck = deck_layer(&print);
    assert!(print.layers.iter().all(|l| l.paths.iter().all(|p| p.kind != PathKind::Bridge && p.kind != PathKind::InternalBridge)));
    assert!(print.warnings.iter().any(|w| matches!(w, SliceWarning::OverAir { layer, .. } if *layer == deck)));
}

#[test]
fn bridge_paths_need_bridge_values() {
    let print = span_print(Some(Bridges { internal: false }));
    let err = build_program(&print, &params(None), None).expect_err("no bridge values");
    assert!(err.to_string().contains("bridge"), "{err}");
}

#[test]
fn bridges_print_with_the_bridge_flow_speed_and_fan_and_verify() {
    let s = settings(Some(Bridges { internal: false }));
    let print = span_print(Some(Bridges { internal: false }));
    let p = params(Some(BRIDGE));
    let program = build_program(&print, &p, None).expect("program");
    let report = verify_fff(&program, &verify_options(&s, &p, [0.0, 250.0, 0.0, 210.0], 200.0));
    assert!(report.issues.is_empty(), "{:?}", &report.issues[..report.issues.len().min(5)]);
    let per_mm = filament_per_mm(0.45, 0.2, &p) * BRIDGE.flow_ratio;
    let mut feature = None;
    let mut fan = None;
    let mut pos: Option<campanion_ir::Vec3> = None;
    let (mut bridge_moves, mut after_bridge_fan) = (0, Vec::new());
    for tp in program.toolpaths() {
        for block in tp.blocks() {
            match block {
                ClBlock::Event(Event::Feature { feature: f }) => {
                    if feature == Some(PrintFeature::Bridge) && *f != PrintFeature::Bridge {
                        after_bridge_fan.push(());
                    }
                    feature = Some(*f);
                }
                ClBlock::Event(Event::Fan { fraction }) => fan = Some(*fraction),
                ClBlock::Motion(m) => {
                    let (to, e, feed) = match m {
                        ClMotion::Rapid { to, .. } => (to.tip(), None, None),
                        ClMotion::Linear { to, extrude_mm, feed, .. } => (to.tip(), *extrude_mm, Some(*feed)),
                        _ => continue,
                    };
                    let len = pos.map_or(0.0, |from| ((to.x() - from.x()).powi(2) + (to.y() - from.y()).powi(2)).sqrt());
                    if let (Some(e), Some(feed)) = (e, feed)
                        && e > 0.0
                        && len > 1e-9
                        && feature == Some(PrintFeature::Bridge)
                    {
                        assert!((e - len * per_mm).abs() < 1e-6, "bridge flow {e} for {len} mm");
                        assert!((feed - BRIDGE.speed * 60.0).abs() < 1e-9, "bridge feed {feed}");
                        assert_eq!(fan, Some(BRIDGE.fan), "fan during the bridge");
                        bridge_moves += 1;
                    } else if let (Some(e), Some(_)) = (e, feed)
                        && e > 0.0
                        && len > 1e-9
                        && feature != Some(PrintFeature::Bridge)
                    {
                        let normal = fan.expect("fan");
                        assert!(normal == p.fan.normal || normal == p.fan.first_layer, "fan {normal} outside a bridge");
                    }
                    pos = Some(to);
                }
                _ => {}
            }
        }
    }
    assert!(bridge_moves > 10, "{bridge_moves} bridge moves");
}

/// A 20 x 20 x 4 mm box with sparse infill: the first solid layer under the top skins sits on
/// sparse infill.
fn box_print(bridges: Option<Bridges>) -> SlicedPrint {
    slice(&Mesh::new(cube([0.0, 0.0, 0.0], [20.0, 20.0, 4.0])).expect("mesh"), &settings(bridges), [100.0, 100.0]).expect("slice")
}

#[test]
fn internal_bridges_cover_sparse_infill_under_the_first_solid_layer() {
    let print = box_print(Some(Bridges { internal: true }));
    let with: Vec<usize> = print.layers.iter().filter(|l| l.paths.iter().any(|p| p.kind == PathKind::InternalBridge)).map(|l| l.index).collect();
    assert_eq!(with.len(), 1, "internal bridge layers {with:?}");
    let li = with[0];
    assert!(print.layers[li - 1].paths.iter().any(|p| p.kind == PathKind::Infill), "no sparse infill under layer {li}");
    assert!(print.layers[li].paths.iter().all(|p| p.kind != PathKind::Infill));
    // Off: no internal bridges, and no ordinary bridges in a box.
    let plain = box_print(Some(Bridges { internal: false }));
    assert!(plain.layers.iter().all(|l| l.paths.iter().all(|p| p.kind != PathKind::InternalBridge && p.kind != PathKind::Bridge)));
    // The program verifies with internal bridges.
    let s = settings(Some(Bridges { internal: true }));
    let p = params(Some(BRIDGE));
    let program = build_program(&print, &p, None).expect("program");
    let report = verify_fff(&program, &verify_options(&s, &p, [0.0, 250.0, 0.0, 210.0], 200.0));
    assert!(report.issues.is_empty(), "{:?}", report.issues.first());
}

#[test]
fn bad_bridge_values_are_refused() {
    for bad in [
        BridgeParams { flow_ratio: 0.0, ..BRIDGE },
        BridgeParams { flow_ratio: f64::NAN, ..BRIDGE },
        BridgeParams { speed: -1.0, ..BRIDGE },
        BridgeParams { fan: 1.5, ..BRIDGE },
    ] {
        assert!(params(Some(bad)).validate().is_err(), "{bad:?}");
    }
}

#[test]
fn bridges_prefer_lines_anchored_at_both_ends_over_a_shorter_free_run() {
    // Gap 24 mm in X between pillars; the deck is only 20 mm deep in Y. Lines along Y would be
    // shorter but end on the deck's free edges; lines along X land on a pillar at each end.
    let mut tris = cube([0.0, 0.0, 0.0], [8.0, 20.0, 3.0]);
    tris.extend(cube([32.0, 0.0, 0.0], [40.0, 20.0, 3.0]));
    tris.extend(cube([0.0, 0.0, 3.0], [40.0, 20.0, 4.0]));
    let print = slice(&Mesh::new(tris).expect("mesh"), &settings(Some(Bridges { internal: false })), [100.0, 100.0]).expect("slice");
    let deck = deck_layer(&print);
    let mut long = 0;
    for p in print.layers[deck].paths.iter().filter(|p| p.kind == PathKind::Bridge) {
        for w in p.points.windows(2) {
            let (dx, dy) = (w[1][0] - w[0][0], w[1][1] - w[0][1]);
            if dx.hypot(dy) > 5.0 {
                long += 1;
                assert!(dy.abs() <= dx.abs() * 2f64.to_radians().tan(), "segment {:?} -> {:?} is not pillar to pillar", w[0], w[1]);
            }
        }
    }
    assert!(long > 10, "{long} long bridge lines");
}
