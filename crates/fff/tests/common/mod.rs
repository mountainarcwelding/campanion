//! Shared helpers for the v0.36 feature tests. Every value here is an example value for tests only.

#![allow(clippy::expect_used, dead_code)]

use campanion_fff::{
    FanPlan, InfillPattern, PathKind, PrintParams, PrintPath, Seam, SliceSettings, SlicedPrint, Speeds, Temps, TopFill, Widths, build_program,
    verify_options,
};
use campanion_ir::{FffIssue, verify_fff};
use campanion_mesh::{Aabb, Triangle, Vec3};

pub const W: f64 = 0.45;
pub const H: f64 = 0.2;

pub fn cube(min: [f64; 3], max: [f64; 3]) -> Vec<Triangle> {
    Aabb::from_corners(Vec3::new(min[0], min[1], min[2]), Vec3::new(max[0], max[1], max[2])).face_triangles().to_vec()
}

/// A closed prism over a counter-clockwise outline, from `z0` to `z1`.
pub fn prism(v: &[[f64; 2]], z0: f64, z1: f64) -> Vec<Triangle> {
    let p = |i: usize, z: f64| Vec3::new(v[i][0], v[i][1], z);
    let mut t = Vec::new();
    for i in 1..v.len() - 1 {
        t.push(Triangle { a: p(0, z1), b: p(i, z1), c: p(i + 1, z1) });
        t.push(Triangle { a: p(0, z0), b: p(i + 1, z0), c: p(i, z0) });
    }
    for i in 0..v.len() {
        let j = (i + 1) % v.len();
        t.push(Triangle { a: p(i, z0), b: p(j, z0), c: p(j, z1) });
        t.push(Triangle { a: p(i, z0), b: p(j, z1), c: p(i, z1) });
    }
    t
}

pub fn settings() -> SliceSettings {
    SliceSettings {
        layer_height: H,
        first_layer_height: H,
        widths: Widths { external_perimeter: W, perimeter: W, infill: W, solid: W, top: W, first_layer: W },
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

pub fn params() -> PrintParams {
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
        cooling: None,
        max_volumetric: None,
        overhang_speeds: Vec::new(),
        support: None,
        gap_fill_speed: None,
        wave: None,
        extrusion: None,
    }
}

pub fn of(print: &SlicedPrint, layer: usize, kind: PathKind) -> Vec<&PrintPath> {
    print.layers[layer].paths.iter().filter(|p| p.kind == kind).collect()
}

/// Build and verify; returns the issues.
pub fn verify(print: &SlicedPrint, s: &SliceSettings, p: &PrintParams) -> Vec<FffIssue> {
    let program = build_program(print, p, Some("example".into())).expect("program");
    verify_fff(&program, &verify_options(s, p, [0.0, 250.0, 0.0, 210.0], 200.0)).issues
}

/// Distance from `p` to the boundary of the axis-aligned rectangle `[x0, y0, x1, y1]`.
pub fn to_rect_edge(p: [f64; 2], r: [f64; 4]) -> f64 {
    let inside = p[0] >= r[0] && p[0] <= r[2] && p[1] >= r[1] && p[1] <= r[3];
    if inside {
        (p[0] - r[0]).min(r[2] - p[0]).min(p[1] - r[1]).min(r[3] - p[1])
    } else {
        let dx = (r[0] - p[0]).max(0.0).max(p[0] - r[2]);
        let dy = (r[1] - p[1]).max(0.0).max(p[1] - r[3]);
        dx.hypot(dy)
    }
}
