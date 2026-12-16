//! Slicing tests on analytic parts. All settings here are example values for tests only.

#![allow(clippy::expect_used)]

use campanion_fff::{Brim, InfillPattern, PathKind, Seam, Skirt, SliceSettings, SliceWarning, SlicedPrint, TopFill, Widths, bead_area, poly, slice};
use campanion_mesh::{Aabb, Mesh, Triangle, Vec3};
use proptest::prelude::*;

fn cube(min: [f64; 3], max: [f64; 3]) -> Vec<Triangle> {
    Aabb::from_corners(Vec3::new(min[0], min[1], min[2]), Vec3::new(max[0], max[1], max[2])).face_triangles().to_vec()
}

/// Example values for tests only.
fn settings() -> SliceSettings {
    let w = 0.45;
    SliceSettings {
        layer_height: 0.2,
        first_layer_height: 0.2,
        widths: Widths { external_perimeter: w, perimeter: w, infill: w, solid: w, top: w, first_layer: w },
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

fn kinds(print: &SlicedPrint, layer: usize) -> Vec<PathKind> {
    let mut k: Vec<PathKind> = print.layers[layer].paths.iter().map(|p| p.kind).collect();
    k.sort();
    k.dedup();
    k
}

fn count(print: &SlicedPrint, layer: usize, kind: PathKind) -> usize {
    print.layers[layer].paths.iter().filter(|p| p.kind == kind).count()
}

fn length(points: &[[f64; 2]], closed: bool) -> f64 {
    let mut total: f64 = points.windows(2).map(|w| poly::dist(w[0], w[1])).sum();
    if closed && let (Some(a), Some(b)) = (points.first(), points.last()) {
        total += poly::dist(*a, *b);
    }
    total
}

#[test]
fn a_plate_gets_walls_skins_and_sparse_infill_in_the_right_layers() {
    let mesh = Mesh::new(cube([0.0, 0.0, 0.0], [20.0, 20.0, 2.0])).expect("mesh");
    let print = slice(&mesh, &settings(), [0.0, 0.0]).expect("slice");
    assert_eq!(print.layers.len(), 10);
    assert!(print.warnings.is_empty(), "{:?}", print.warnings);
    for (i, layer) in print.layers.iter().enumerate() {
        assert!((layer.z - (0.2 + 0.2 * i as f64)).abs() < 1e-9);
        assert_eq!(count(&print, i, PathKind::ExternalPerimeter), 1);
        assert_eq!(count(&print, i, PathKind::Perimeter), 1);
        // Walls first, innermost first, the external wall last of the walls.
        assert_eq!(layer.paths[0].kind, PathKind::Perimeter);
        assert_eq!(layer.paths[1].kind, PathKind::ExternalPerimeter);
    }
    // The external wall's centre line is half a width inside the outline.
    let ext = print.layers[3].paths.iter().find(|p| p.kind == PathKind::ExternalPerimeter).expect("ext");
    let b = poly::bounds(ext.points.iter()).expect("bounds");
    for (got, want) in b.iter().zip([0.225, 0.225, 19.775, 19.775]) {
        assert!((got - want).abs() < 1e-6, "{b:?}");
    }
    assert_eq!(kinds(&print, 0), vec![PathKind::ExternalPerimeter, PathKind::Perimeter, PathKind::Bottom]);
    assert_eq!(kinds(&print, 1), vec![PathKind::ExternalPerimeter, PathKind::Perimeter, PathKind::Solid]);
    assert_eq!(kinds(&print, 2), vec![PathKind::ExternalPerimeter, PathKind::Perimeter, PathKind::Solid]);
    for i in 3..=6 {
        assert_eq!(kinds(&print, i), vec![PathKind::ExternalPerimeter, PathKind::Perimeter, PathKind::Infill], "layer {i}");
    }
    assert_eq!(kinds(&print, 7), vec![PathKind::ExternalPerimeter, PathKind::Perimeter, PathKind::Solid]);
    assert_eq!(kinds(&print, 9), vec![PathKind::ExternalPerimeter, PathKind::Perimeter, PathKind::Top]);
    // Infill alternates direction by 90° per layer.
    let dir = |i: usize, kind| {
        let p = print.layers[i].paths.iter().find(|p| p.kind == kind).expect("fill");
        let (a, c) = (p.points[0], p.points[1]);
        ((c[1] - a[1]).atan2(c[0] - a[0]).to_degrees().rem_euclid(180.0) * 1000.0).round() / 1000.0
    };
    assert_eq!(dir(3, PathKind::Infill), 135.0);
    assert_eq!(dir(4, PathKind::Infill), 45.0);
    // Everything stays inside the part.
    let all = print.bounds_xy().expect("bounds");
    assert!(all[0] >= 0.0 && all[1] >= 0.0 && all[2] <= 20.0 && all[3] <= 20.0, "{all:?}");
}

#[test]
fn solid_fill_puts_down_about_the_part_volume() {
    let mut s = settings();
    s.infill_density = 1.0;
    let mesh = Mesh::new(cube([0.0, 0.0, 0.0], [20.0, 20.0, 2.0])).expect("mesh");
    let print = slice(&mesh, &s, [0.0, 0.0]).expect("slice");
    let volume: f64 = print.layers.iter().flat_map(|l| l.paths.iter().map(move |p| length(&p.points, p.closed) * bead_area(p.width, l.height))).sum();
    // Ends of lines and wall corners leave small gaps; within 5% of 800 mm³.
    assert!((volume - 800.0).abs() / 800.0 < 0.05, "{volume}");
}

#[test]
fn a_ledge_is_reported_as_printing_over_air() {
    let mut tris = cube([8.0, 8.0, 0.0], [12.0, 12.0, 4.0]);
    tris.extend(cube([0.0, 0.0, 4.0], [20.0, 20.0, 6.0]));
    let print = slice(&Mesh::new(tris).expect("mesh"), &settings(), [0.0, 0.0]).expect("slice");
    let over: Vec<usize> =
        print.warnings.iter().filter_map(|w| if let SliceWarning::OverAir { layer, .. } = w { Some(*layer) } else { None }).collect();
    // Layer 20 (top 4.2) is the first slab layer.
    assert_eq!(over, vec![20], "{:?}", print.warnings);
    assert!(print.layers[20].paths.iter().any(|p| p.kind == PathKind::Bottom));
    // Under the slab the pillar's top layers are skin.
    assert!(print.layers[19].paths.iter().all(|p| p.kind != PathKind::Infill));
}

#[test]
fn skirt_and_brim_only_on_the_first_layer() {
    let mut s = settings();
    s.skirt = Some(Skirt { loops: 2, distance: 3.0 });
    s.brim = Some(Brim { loops: 3 });
    let mesh = Mesh::new(cube([0.0, 0.0, 0.0], [10.0, 10.0, 1.0])).expect("mesh");
    let print = slice(&mesh, &s, [50.0, 50.0]).expect("slice");
    assert_eq!(count(&print, 0, PathKind::Skirt), 2);
    assert_eq!(count(&print, 0, PathKind::Brim), 3);
    assert_eq!(print.layers[0].paths[0].kind, PathKind::Skirt);
    for layer in 1..print.layers.len() {
        assert_eq!(count(&print, layer, PathKind::Skirt) + count(&print, layer, PathKind::Brim), 0);
    }
    // Brim: first loop centre half a spacing outside the outline; skirt beyond it.
    let brim = poly::bounds(print.layers[0].paths.iter().filter(|p| p.kind == PathKind::Brim).flat_map(|p| p.points.iter())).expect("b");
    let skirt = poly::bounds(print.layers[0].paths.iter().filter(|p| p.kind == PathKind::Skirt).flat_map(|p| p.points.iter())).expect("s");
    assert!(brim[0] < 50.0 && brim[0] > 48.0, "{brim:?}");
    assert!(skirt[0] < brim[0] - 3.0, "{skirt:?} {brim:?}");
}

#[test]
fn a_sliver_is_too_thin_and_reported() {
    let mut tris = cube([0.0, 0.0, 0.0], [10.0, 10.0, 1.0]);
    tris.extend(cube([20.0, 0.0, 0.0], [20.3, 10.0, 1.0]));
    let print = slice(&Mesh::new(tris).expect("mesh"), &settings(), [0.0, 0.0]).expect("slice");
    assert!(print.warnings.iter().any(|w| matches!(w, SliceWarning::TooThin { .. })));
    assert!(print.bounds_xy().expect("b")[2] < 10.0);
}

#[test]
fn rear_seam_starts_walls_at_the_back() {
    let mut s = settings();
    s.seam = Seam::Rear;
    let mesh = Mesh::new(cube([0.0, 0.0, 0.0], [10.0, 10.0, 1.0])).expect("mesh");
    let print = slice(&mesh, &s, [0.0, 0.0]).expect("slice");
    for layer in &print.layers {
        let ext = layer.paths.iter().find(|p| p.kind == PathKind::ExternalPerimeter).expect("ext");
        let max_y = ext.points.iter().map(|p| p[1]).fold(f64::MIN, f64::max);
        assert_eq!(ext.points[0][1], max_y);
    }
}

#[test]
fn bad_settings_are_refused() {
    let mesh = Mesh::new(cube([0.0, 0.0, 0.0], [10.0, 10.0, 1.0])).expect("mesh");
    let mut s = settings();
    s.layer_height = 0.0;
    assert!(slice(&mesh, &s, [0.0, 0.0]).is_err());
    let mut s = settings();
    s.widths.infill = 0.1; // narrower than the layer is tall
    assert!(slice(&mesh, &s, [0.0, 0.0]).is_err());
    let mut s = settings();
    s.infill_density = 1.5;
    assert!(slice(&mesh, &s, [0.0, 0.0]).is_err());
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 24, ..ProptestConfig::default() })]
    #[test]
    fn boxes_stay_inside_their_outline(x in 3.0f64..30.0, y in 3.0f64..30.0, z in 0.5f64..3.0, angle in 0.0f64..180.0, density in 0.05f64..1.0) {
        let mut s = settings();
        s.infill_angle_deg = angle;
        s.infill_density = density;
        let mesh = Mesh::new(cube([0.0, 0.0, 0.0], [x, y, z])).expect("mesh");
        let print = slice(&mesh, &s, [0.0, 0.0]).expect("slice");
        let b = print.bounds_xy().expect("bounds");
        prop_assert!(b[0] >= 0.2 && b[1] >= 0.2 && b[2] <= x - 0.2 && b[3] <= y - 0.2, "{b:?}");
        let mut last = 0.0;
        for layer in &print.layers {
            prop_assert!(layer.z > last);
            last = layer.z;
            for p in &layer.paths {
                prop_assert!(p.points.len() >= 2 && p.width > 0.0);
                prop_assert!(p.points.iter().all(|q| q[0].is_finite() && q[1].is_finite()));
            }
        }
        prop_assert!(last < z + 0.2 + 1e-9);
    }
}
