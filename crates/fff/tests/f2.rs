//! F2 slicing options: seams (nearest, random, hint), monotonic tops, grid and gyroid infill.
//! All settings here are example values for tests only.

#![allow(clippy::expect_used)]

use campanion_fff::{InfillPattern, PathKind, PrintPath, Seam, SliceSettings, SlicedPrint, TopFill, Widths, poly, slice};
use campanion_mesh::{Aabb, Mesh, Triangle, Vec3};

fn cube(min: [f64; 3], max: [f64; 3]) -> Vec<Triangle> {
    Aabb::from_corners(Vec3::new(min[0], min[1], min[2]), Vec3::new(max[0], max[1], max[2])).face_triangles().to_vec()
}

/// A closed U-shaped prism (one island), `h` tall.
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

fn plate(s: &SliceSettings, h: f64) -> SlicedPrint {
    let mesh = Mesh::new(cube([0.0, 0.0, 0.0], [20.0, 20.0, h])).expect("mesh");
    slice(&mesh, s, [0.0, 0.0]).expect("slice")
}

fn of(print: &SlicedPrint, layer: usize, kind: PathKind) -> Vec<&PrintPath> {
    print.layers[layer].paths.iter().filter(|p| p.kind == kind).collect()
}

fn length(paths: &[&PrintPath]) -> f64 {
    paths.iter().map(|p| poly::path_length(&p.points, p.closed)).sum()
}

fn ext_starts(print: &SlicedPrint) -> Vec<[f64; 2]> {
    print
        .layers
        .iter()
        .filter_map(|l| l.paths.iter().find(|p| p.kind == PathKind::ExternalPerimeter).and_then(|p| p.points.first().copied()))
        .collect()
}

#[test]
fn hint_seam_starts_every_external_wall_at_the_vertex_nearest_the_point() {
    let mut s = settings();
    s.seam = Seam::Hint { point: [100.0, 100.0] };
    let print = plate(&s, 2.0);
    for start in ext_starts(&print) {
        assert!((start[0] - 19.775).abs() < 1e-6 && (start[1] - 19.775).abs() < 1e-6, "{start:?}");
    }
    s.seam = Seam::Hint { point: [-5.0, 0.0] };
    for start in ext_starts(&plate(&s, 2.0)) {
        assert!((start[0] - 0.225).abs() < 1e-6 && (start[1] - 0.225).abs() < 1e-6, "{start:?}");
    }
    s.seam = Seam::Hint { point: [f64::NAN, 0.0] };
    assert!(slice(&Mesh::new(cube([0.0; 3], [5.0, 5.0, 1.0])).expect("mesh"), &s, [0.0, 0.0]).is_err());
}

#[test]
fn nearest_seam_starts_each_wall_where_the_nozzle_is() {
    let mut s = settings();
    s.seam = Seam::Nearest;
    let print = plate(&s, 2.0);
    for i in 1..print.layers.len() {
        let end = print.layers[i - 1].paths.last().and_then(|p| p.points.last()).copied().expect("end");
        let first = &print.layers[i].paths[0];
        assert!(first.closed);
        let best = first.points.iter().map(|p| poly::dist(*p, end)).fold(f64::INFINITY, f64::min);
        assert!((poly::dist(first.points[0], end) - best).abs() < 1e-9, "layer {i}");
    }
}

#[test]
fn random_seam_is_repeatable_for_a_seed_and_moves_around() {
    let mut s = settings();
    s.seam = Seam::Random { seed: 7 };
    let a = ext_starts(&plate(&s, 2.0));
    assert_eq!(a, ext_starts(&plate(&s, 2.0)));
    let distinct: std::collections::BTreeSet<(i64, i64)> = a.iter().map(|p| ((p[0] * 1000.0) as i64, (p[1] * 1000.0) as i64)).collect();
    assert!(distinct.len() >= 2, "{a:?}");
    s.seam = Seam::Random { seed: 8 };
    assert_ne!(a, ext_starts(&plate(&s, 2.0)));
}

#[test]
fn monotonic_top_lines_are_laid_in_order_across_the_area() {
    let mut s = settings();
    s.top_fill = TopFill::Monotonic;
    // A U shape: zigzag chains would finish one arm before the other; monotonic must not.
    let mesh = Mesh::new(u_prism(2.0)).expect("mesh");
    let print = slice(&mesh, &s, [0.0, 0.0]).expect("slice");
    let last = print.layers.len() - 1;
    let tops = of(&print, last, PathKind::Top);
    assert!(!tops.is_empty());
    // Scan direction on the top layer, and the perpendicular "row" axis.
    let angle = (s.infill_angle_deg + if last % 2 == 1 { 90.0 } else { 0.0 }).to_radians();
    let (dir, normal) = ([angle.cos(), angle.sin()], [-angle.sin(), angle.cos()]);
    let mut previous = f64::NEG_INFINITY;
    let mut strokes = 0;
    for t in &tops {
        for w in t.points.windows(2) {
            let d = [w[1][0] - w[0][0], w[1][1] - w[0][1]];
            let along = (d[0] * dir[0] + d[1] * dir[1]).abs();
            if along < d[0].hypot(d[1]) * 0.999 {
                continue; // a connector between rows
            }
            strokes += 1;
            let offset = w[0][0] * normal[0] + w[0][1] * normal[1];
            assert!(offset >= previous - 1e-6, "a line was laid behind the sweep: {offset} < {previous}");
            previous = offset;
        }
    }
    assert!(strokes > 20);
    // The whole surface is still covered: same line length as zigzag, minus nothing.
    let mut z = settings();
    z.top_fill = TopFill::Zigzag;
    let zig = slice(&mesh, &z, [0.0, 0.0]).expect("slice");
    let stroke_len = |paths: &[&PrintPath]| -> f64 {
        paths
            .iter()
            .flat_map(|p| p.points.windows(2))
            .filter(|w| {
                let d = [w[1][0] - w[0][0], w[1][1] - w[0][1]];
                (d[0] * dir[0] + d[1] * dir[1]).abs() >= d[0].hypot(d[1]) * 0.999
            })
            .map(|w| poly::dist(w[0], w[1]))
            .sum()
    };
    let (a, b) = (stroke_len(&tops), stroke_len(&of(&zig, last, PathKind::Top)));
    assert!((a - b).abs() < 1e-6 * b.max(1.0), "{a} vs {b}");
}

#[test]
fn grid_infill_crosses_on_every_layer_with_about_the_same_material() {
    let mut s = settings();
    s.infill_pattern = InfillPattern::Grid;
    let grid = plate(&s, 3.0);
    let lines = plate(&settings(), 3.0);
    for layer in 4..8 {
        let infill = of(&grid, layer, PathKind::Infill);
        let mut dirs = std::collections::BTreeSet::new();
        for p in &infill {
            for w in p.points.windows(2) {
                let (dx, dy) = (w[1][0] - w[0][0], w[1][1] - w[0][1]);
                if dx.hypot(dy) > 2.0 {
                    let a = dy.atan2(dx).to_degrees().rem_euclid(180.0).round() as i64;
                    dirs.insert(a);
                }
            }
        }
        assert!(dirs.contains(&45) && dirs.contains(&135), "layer {layer}: {dirs:?}");
        let (g, l) = (length(&infill), length(&of(&lines, layer, PathKind::Infill)));
        assert!((g - l).abs() < 0.2 * l, "layer {layer}: grid {g} vs lines {l}");
    }
}

#[test]
fn gyroid_infill_stays_inside_changes_with_height_and_matches_the_density() {
    let mut s = settings();
    s.infill_pattern = InfillPattern::Gyroid;
    let gy = plate(&s, 4.0);
    let lines = plate(&settings(), 4.0);
    // Infill area: inside the second wall's material, 0.225 + 0.40 + 0.20 from each side, and
    // lines stay half a width further in.
    let lo = 0.225 + 0.4 + 0.2;
    let hi = 20.0 - lo;
    let mut total_g = 0.0;
    let mut total_l = 0.0;
    for layer in 4..14 {
        let infill = of(&gy, layer, PathKind::Infill);
        assert!(!infill.is_empty(), "layer {layer}");
        for p in &infill {
            assert!(!p.closed);
            for q in &p.points {
                assert!(q[0] > lo && q[0] < hi && q[1] > lo && q[1] < hi, "layer {layer}: {q:?}");
            }
            assert!(poly::path_length(&p.points, false) >= s.widths.infill - 1e-9);
        }
        total_g += length(&infill);
        total_l += length(&of(&lines, layer, PathKind::Infill));
    }
    eprintln!("gyroid {total_g:.1} mm vs lines {total_l:.1} mm");
    assert!((total_g - total_l).abs() < 0.25 * total_l, "gyroid {total_g} vs lines {total_l}");
    assert_ne!(of(&gy, 6, PathKind::Infill)[0].points, of(&gy, 7, PathKind::Infill)[0].points);
    // Clipped curve pieces are joined along the boundary like zigzag lines (short connectors that
    // stay inside), so a sparse layer is a handful of paths, not one per piece.
    let spacing = campanion_fff::bead_spacing(s.widths.infill, s.layer_height) / s.infill_density;
    for layer in 4..14 {
        let infill = of(&gy, layer, PathKind::Infill);
        assert!(infill.len() <= 4, "layer {layer}: {} paths", infill.len());
        for p in &infill {
            for w in p.points.windows(2) {
                assert!(poly::dist(w[0], w[1]) <= 3.0 * spacing + 1e-9, "layer {layer}: a jump of {}", poly::dist(w[0], w[1]));
            }
        }
    }
    // Repeatable.
    assert_eq!(gy, plate(&s, 4.0));
}
