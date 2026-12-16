//! Travel stays inside the part: no travel inside one island crosses that island's external
//! perimeter on the same layer. All values are example values for tests only.

#![allow(clippy::expect_used)]

use campanion_fff::{
    Cooling, FanPlan, InfillPattern, PathKind, PrintParams, Seam, Skirt, SliceSettings, Speeds, Temps, TopFill, Widths, build_program, poly, slice,
};
use campanion_ir::{ClBlock, ClMotion};
use campanion_mesh::{Mesh, Triangle, Vec3};

fn u_prism(h: f64) -> Vec<Triangle> {
    let v = [[0.0, 0.0], [20.0, 0.0], [20.0, 20.0], [14.0, 20.0], [14.0, 6.0], [6.0, 6.0], [6.0, 20.0], [0.0, 20.0]];
    let caps = [(0, 1, 4), (0, 4, 5), (1, 2, 3), (1, 3, 4), (0, 5, 6), (0, 6, 7)];
    let p = |i: usize, z: f64| Vec3::new(v[i][0], v[i][1], z);
    let mut t = Vec::new();
    for (a, b, c) in caps {
        t.push(Triangle { a: p(a, h), b: p(b, h), c: p(c, h) });
        t.push(Triangle { a: p(a, 0.0), b: p(c, 0.0), c: p(b, 0.0) });
    }
    for i in 0..v.len() {
        let j = (i + 1) % v.len();
        t.push(Triangle { a: p(i, 0.0), b: p(j, 0.0), c: p(j, h) });
        t.push(Triangle { a: p(i, 0.0), b: p(j, h), c: p(i, h) });
    }
    t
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

fn cross(o: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
}

fn proper(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2]) -> bool {
    let t = 1e-6;
    let (d1, d2, d3, d4) = (cross(c, d, a), cross(c, d, b), cross(a, b, c), cross(a, b, d));
    ((d1 > t && d2 < -t) || (d1 < -t && d2 > t)) && ((d3 > t && d4 < -t) || (d3 < -t && d4 > t))
}

fn inside_or_on(l: &[[f64; 2]], p: [f64; 2]) -> bool {
    poly::contains(l, p) || (0..l.len()).any(|i| poly::point_segment_distance(p, l[i], l[(i + 1) % l.len()]) < 1e-6)
}

#[test]
fn travel_inside_a_u_never_crosses_its_external_perimeter() {
    for pattern in [InfillPattern::Lines, InfillPattern::Gyroid] {
        let mut s = settings();
        s.infill_pattern = pattern;
        s.skirt = None;
        let print = slice(&Mesh::new(u_prism(3.0)).expect("mesh"), &s, [0.0, 0.0]).expect("slice");
        let program = build_program(&print, &params(), None).expect("program");
        let mut travels: Vec<(f64, Vec<[f64; 2]>)> = Vec::new();
        let mut cur: Option<[f64; 3]> = None;
        let mut open: Option<Vec<[f64; 2]>> = None;
        for tp in program.toolpaths() {
            for block in tp.blocks() {
                let ClBlock::Motion(m) = block else { continue };
                match m {
                    ClMotion::Rapid { to, .. } => {
                        let q = [to.tip().x(), to.tip().y()];
                        if let Some(t) = open.as_mut()
                            && t.last() != Some(&q)
                        {
                            t.push(q);
                        }
                        cur = Some([to.tip().x(), to.tip().y(), to.tip().z()]);
                    }
                    ClMotion::Linear { to, extrude_mm: Some(e), .. }
                        if *e > 0.0 && cur.is_some_and(|c| c[0] != to.tip().x() || c[1] != to.tip().y()) =>
                    {
                        if let Some(t) = open.take() {
                            travels.push((to.tip().z(), t));
                        }
                        cur = Some([to.tip().x(), to.tip().y(), to.tip().z()]);
                        open = Some(vec![[to.tip().x(), to.tip().y()]]);
                    }
                    ClMotion::Linear { to, .. } => cur = Some([to.tip().x(), to.tip().y(), to.tip().z()]),
                    _ => {}
                }
            }
        }
        let mut routed = 0;
        let mut checked = 0;
        for (z, travel) in &travels {
            let Some(layer) = print.layers.iter().find(|l| (l.z - z).abs() < 1e-9) else { continue };
            let Some(ext) = layer.paths.iter().find(|p| p.kind == PathKind::ExternalPerimeter) else { continue };
            let (Some(a), Some(b)) = (travel.first(), travel.last()) else { continue };
            if !(inside_or_on(&ext.points, *a) && inside_or_on(&ext.points, *b)) {
                continue;
            }
            checked += 1;
            if travel.len() > 2 {
                routed += 1;
            }
            let n = ext.points.len();
            for w in travel.windows(2) {
                for i in 0..n {
                    assert!(
                        !proper(w[0], w[1], ext.points[i], ext.points[(i + 1) % n]),
                        "{pattern:?} z {z}: travel {travel:?} crosses the external perimeter"
                    );
                }
            }
        }
        assert!(checked > 50, "{pattern:?}: only {checked} travels checked");
        assert!(routed > 0, "{pattern:?}: no travel needed routing, so the test proves nothing");
    }
}
