//! Analytic checks for hollowing and grow-only anti-aliasing.
//! Every length and exposure here is test-only, not a print recommendation.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use campanion_mesh::{Aabb, Mesh, Triangle, Vec3};
use campanion_resin::pm7m::{LayerParams, M7_MAX, ResinSettings};
use campanion_resin::supports::{InputPoint, SupportParams, generate_supports};
use campanion_resin::{
    BuildOptions, DrainDirection, DrainHole, HollowInput, Placement, PreparedMesh, SliceGrid, antialias_spans, build_pm7m, build_pm7m_with,
    coverage_to_grey, encode_spans, encode_value_spans, hollow_layers, pw0, sampling_epsilon_mm,
};

fn grid() -> SliceGrid {
    // Test-only pitch. Not the printer.
    SliceGrid { width: 200, height: 200, pitch_x_mm: 0.25, pitch_y_mm: 0.25 }
}

fn box_mesh(min: Vec3, max: Vec3) -> Mesh {
    Mesh::new(Aabb::from_corners(min, max).face_triangles().to_vec()).expect("box")
}

fn settings(h: f64) -> ResinSettings {
    ResinSettings {
        layer_height_mm: h,
        bottom_layers: 1,
        bottom: LayerParams { exposure_s: 10.0, lift_height_mm: 4.0, lift_speed: 2.0 },
        normal: LayerParams { exposure_s: 2.0, lift_height_mm: 6.0, lift_speed: 4.0 },
        resin_name: "test-only".into(),
    }
}

fn hole(index: usize, p: [f64; 3], direction: DrainDirection, diameter: f64) -> DrainHole {
    DrainHole { index, x_mm: p[0], y_mm: p[1], z_mm: p[2], direction, diameter_mm: diameter }
}

fn center_is_void(layers: &[Vec<campanion_resin::Span>], grid: SliceGrid, layer: usize) -> bool {
    let cx = grid.width / 2;
    let cy = grid.height / 2;
    layers.get(layer).is_some_and(|spans| spans.iter().any(|s| s.row == cy && s.start <= cx && cx < s.end))
}

#[test]
fn box_wall_is_never_thinner_than_requested_and_has_a_floor_and_roof() {
    // Test-only: 20 mm box, 2 mm wall, 0.25 mm grid.
    let wall = 2.0;
    let h = 0.25;
    let mesh = box_mesh(Vec3::new(-10.0, -10.0, 0.0), Vec3::new(10.0, 10.0, 20.0));
    let prepared = PreparedMesh::new(&mesh, grid(), 80.0, h, Placement::Center).unwrap();
    let eps = sampling_epsilon_mm(grid(), h);
    let input = HollowInput {
        part_mesh: &mesh,
        support_mesh: None,
        plate_height_mm: 80.0,
        wall_mm: wall,
        drains: &[hole(1, [0.0, 0.0, 0.0], DrainDirection::Down, 2.0)],
        lift_mm: 0.0,
        fill_undrained: false,
        allow_cups: false,
        whole_mesh_is_part: false,
        cancel: None,
    };
    // Sitting on the plate, the floor drain is closed by the plate. The void itself is what we measure,
    // so allow the refusal and inspect the error only after a direct void check via allow... the carve
    // refuses before returning layers. Build the void through a lifted frame below; here, confirm refusal.
    let err = hollow_layers(&prepared, &input).unwrap_err();
    assert!(err.to_string().contains("trapped hollow"), "{err}");

    let lifted = box_mesh(Vec3::new(-10.0, -10.0, 4.0), Vec3::new(10.0, 10.0, 24.0));
    let count = prepared.layer_count();
    let frame = PreparedMesh::with_frame(&lifted, grid(), 80.0, h, (0.0, 0.0), 0.0, count + 16).unwrap();
    let input = HollowInput {
        part_mesh: &lifted,
        support_mesh: None,
        plate_height_mm: 80.0,
        wall_mm: wall,
        drains: &[hole(1, [0.0, 0.0, 4.0], DrainDirection::Down, 2.0)],
        lift_mm: 0.0,
        fill_undrained: false,
        allow_cups: false,
        whole_mesh_is_part: false,
        cancel: None,
    };
    let out = hollow_layers(&frame, &input).unwrap_or_else(|err| panic!("lifted drain should vent: {err}"));
    let mut void_pixels = 0u64;
    for (layer, spans) in frame_void_from_difference(&frame, &out.layers) {
        for span in spans {
            for col in span.start..span.end {
                let (x, y, z) = plate_point(col, span.row, layer, grid(), h);
                // The drain is a vertical hole on the axis. It is allowed to cross the wall.
                if x.hypot(y) <= 1.2 {
                    continue;
                }
                assert!(x.abs() <= 10.0 - wall + 1e-6, "x {x} closer than the wall");
                assert!(y.abs() <= 10.0 - wall + 1e-6, "y {y} closer than the wall");
                assert!(z >= 4.0 + wall - 1e-6 && z <= 24.0 - wall + 1e-6, "z {z} closer than the wall");
                void_pixels += 1;
            }
        }
    }
    assert!(void_pixels > 100, "expected a real void, pixels {void_pixels}, eps {eps}");
    // Off the drain axis, the floor and roof stay solid and the middle is open.
    assert!(pixel_lit(&out.layers, grid(), h, 5.0, 0.0, 4.0 + h), "floor was carved");
    assert!(pixel_lit(&out.layers, grid(), h, 5.0, 0.0, 23.5), "roof was carved");
    assert!(!pixel_lit(&out.layers, grid(), h, 5.0, 0.0, 14.0), "middle should be void");
}

fn frame_void_from_difference(frame: &PreparedMesh, final_layers: &[Vec<campanion_resin::Span>]) -> Vec<(usize, Vec<campanion_resin::Span>)> {
    let mut out = Vec::new();
    for layer in 0..frame.layer_count() {
        let before = frame.layer_spans(layer);
        let after = final_layers.get(layer).map(Vec::as_slice).unwrap_or(&[]);
        let gone = campanion_resin::slice::subtract_spans(&before, after);
        if !gone.is_empty() {
            out.push((layer, gone));
        }
    }
    out
}

fn pixel_lit(layers: &[Vec<campanion_resin::Span>], grid: SliceGrid, h: f64, x: f64, y: f64, z: f64) -> bool {
    let layer = (z / h).floor().max(0.0) as usize;
    let cx = f64::from(grid.width) / 2.0;
    let cy = f64::from(grid.height) / 2.0;
    let col = (cx + x / grid.pitch_x_mm).floor() as u32;
    let row = (cy - y / grid.pitch_y_mm).floor() as u32;
    layers.get(layer).is_some_and(|spans| spans.iter().any(|s| s.row == row && s.start <= col && col < s.end))
}

fn plate_point(col: u32, row: u32, layer: usize, grid: SliceGrid, h: f64) -> (f64, f64, f64) {
    let cx = f64::from(grid.width) / 2.0;
    let cy = f64::from(grid.height) / 2.0;
    let x = (f64::from(col) + 0.5 - cx) * grid.pitch_x_mm;
    let y = (cy - (f64::from(row) + 0.5)) * grid.pitch_y_mm;
    let z = (layer as f64 + 0.5) * h;
    (x, y, z)
}

#[test]
fn thin_box_is_left_solid_and_matches_the_plain_slice() {
    let mesh = box_mesh(Vec3::new(-1.5, -1.5, 0.0), Vec3::new(1.5, 1.5, 3.0));
    let prepared = PreparedMesh::new(&mesh, grid(), 80.0, 0.25, Placement::Center).unwrap();
    let input = HollowInput {
        part_mesh: &mesh,
        support_mesh: None,
        plate_height_mm: 80.0,
        wall_mm: 2.0,
        drains: &[hole(1, [0.0, 0.0, 0.0], DrainDirection::Down, 2.0)],
        lift_mm: 0.0,
        fill_undrained: false,
        allow_cups: false,
        whole_mesh_is_part: false,
        cancel: None,
    };
    let out = hollow_layers(&prepared, &input).unwrap();
    assert!(out.warnings.iter().any(|w| w.contains("no void")));
    for layer in 0..prepared.layer_count() {
        assert_eq!(out.layers.get(layer).unwrap(), &prepared.layer_spans(layer));
    }
}

#[test]
fn a_drain_that_misses_or_leaves_the_surface_writes_nothing() {
    let mesh = box_mesh(Vec3::new(-10.0, -10.0, 4.0), Vec3::new(10.0, 10.0, 24.0));
    let frame = PreparedMesh::with_frame(&mesh, grid(), 80.0, 0.25, (0.0, 0.0), 0.0, 96).unwrap();
    let mut input = HollowInput {
        part_mesh: &mesh,
        support_mesh: None,
        plate_height_mm: 80.0,
        wall_mm: 2.0,
        drains: &[hole(1, [0.0, 0.0, 24.0], DrainDirection::Vector(0.0, 0.0, 1.0), 2.0)],
        lift_mm: 0.0,
        fill_undrained: false,
        allow_cups: false,
        whole_mesh_is_part: false,
        cancel: None,
    };
    let err = hollow_layers(&frame, &input).unwrap_err();
    assert!(err.to_string().contains("does not enter") || err.to_string().contains("does not reach"), "{err}");
    let off = [hole(2, [0.0, 0.0, 40.0], DrainDirection::Down, 2.0)];
    input.drains = &off;
    let err = hollow_layers(&frame, &input).unwrap_err();
    assert!(err.to_string().contains("not on the model surface"), "{err}");
}

#[test]
fn top_drain_is_a_cup_unless_allowed_and_fill_closes_a_sealed_hollow() {
    let mesh = box_mesh(Vec3::new(-10.0, -10.0, 4.0), Vec3::new(10.0, 10.0, 24.0));
    let frame = PreparedMesh::with_frame(&mesh, grid(), 80.0, 0.25, (0.0, 0.0), 0.0, 96).unwrap();
    let drains = [hole(1, [0.0, 0.0, 24.0], DrainDirection::Down, 2.0)];
    let input = HollowInput {
        part_mesh: &mesh,
        support_mesh: None,
        plate_height_mm: 80.0,
        wall_mm: 2.0,
        drains: &drains,
        lift_mm: 0.0,
        fill_undrained: false,
        allow_cups: false,
        whole_mesh_is_part: false,
        cancel: None,
    };
    let err = hollow_layers(&frame, &input).unwrap_err();
    assert!(err.to_string().contains("hollow cup"), "{err}");
    assert!(err.to_string().contains("nearer the plate"), "{err}");
    let allowed = HollowInput { allow_cups: true, ..input };
    let out = hollow_layers(&frame, &allowed).unwrap();
    assert!(out.warnings.iter().any(|w| w.contains("hollow cup")));

    let seated = box_mesh(Vec3::new(-10.0, -10.0, 0.0), Vec3::new(10.0, 10.0, 20.0));
    let prepared = PreparedMesh::new(&seated, grid(), 80.0, 0.25, Placement::Center).unwrap();
    let drains = [hole(1, [0.0, 0.0, 0.0], DrainDirection::Down, 2.0)];
    let sealed = HollowInput {
        part_mesh: &seated,
        support_mesh: None,
        plate_height_mm: 80.0,
        wall_mm: 2.0,
        drains: &drains,
        lift_mm: 0.0,
        fill_undrained: true,
        allow_cups: false,
        whole_mesh_is_part: false,
        cancel: None,
    };
    let filled = hollow_layers(&prepared, &sealed).unwrap();
    assert!(filled.warnings.iter().any(|w| w.contains("filled undrained")));
    let mid = prepared.layer_count() / 2;
    assert!(
        center_is_void(std::slice::from_ref(filled.layers.get(mid).unwrap()), prepared.grid(), 0),
        "filled void should be solid at the centre again"
    );
}

#[test]
fn a_pillar_over_the_drain_is_named_and_not_hollowed() {
    let part = box_mesh(Vec3::new(-10.0, -10.0, 6.0), Vec3::new(10.0, 10.0, 26.0));
    let pillar = box_mesh(Vec3::new(-1.5, -1.5, 0.0), Vec3::new(1.5, 1.5, 6.0));
    let frame = PreparedMesh::with_frame(&part, grid(), 80.0, 0.25, (0.0, 0.0), 0.0, 104).unwrap();
    let drains = [hole(1, [0.0, 0.0, 6.0], DrainDirection::Down, 2.0)];
    let input = HollowInput {
        part_mesh: &part,
        support_mesh: Some(&pillar),
        plate_height_mm: 80.0,
        wall_mm: 2.0,
        drains: &drains,
        lift_mm: 0.0,
        fill_undrained: false,
        allow_cups: true,
        whole_mesh_is_part: false,
        cancel: None,
    };
    let err = hollow_layers(&frame, &input).unwrap_err();
    assert!(err.to_string().contains("drain 1 is blocked by supports"), "{err}");
}

#[test]
fn sphere_void_stays_inside_the_inset_sphere() {
    // Test-only radius and wall.
    let radius = 8.0;
    let wall = 2.0;
    let mesh = uv_sphere(Vec3::new(0.0, 0.0, radius), radius, 24, 36);
    let prepared = PreparedMesh::new(&mesh, grid(), 80.0, 0.5, Placement::Center).unwrap();
    let drains = [hole(1, [0.0, 0.0, 0.0], DrainDirection::Down, 2.0)];
    let input = HollowInput {
        part_mesh: &mesh,
        support_mesh: None,
        plate_height_mm: 80.0,
        wall_mm: wall,
        drains: &drains,
        lift_mm: 0.0,
        fill_undrained: true,
        allow_cups: true,
        whole_mesh_is_part: false,
        cancel: None,
    };
    // The sphere sits on the plate, so the bottom drain is trapped; fill it and still check any
    // remaining void (there should be none after a full fill). Use allow and a side drain instead.
    let drains = [hole(1, [radius, 0.0, radius], DrainDirection::Normal, 2.0)];
    let input = HollowInput { drains: &drains, fill_undrained: false, allow_cups: true, ..input };
    let out = hollow_layers(&prepared, &input).unwrap_or_else(|err| panic!("{err}"));
    let mut void_pixels = 0u64;
    for (layer, spans) in frame_void_from_difference(&prepared, &out.layers) {
        for span in spans {
            for col in span.start..span.end {
                let (x, y, z) = plate_point(col, span.row, layer, grid(), 0.5);
                // Skip the drain, which is a hole through the wall along +X at the equator.
                let axis = (y * y + (z - radius) * (z - radius)).sqrt();
                if axis <= 1.3 && x > 0.0 {
                    continue;
                }
                let d = (x * x + y * y + (z - radius) * (z - radius)).sqrt();
                assert!(d <= radius - wall + 1e-3, "void at ({x:.2},{y:.2},{z:.2}) dist {d} is within {wall} of the surface");
                void_pixels += 1;
            }
        }
    }
    assert!(void_pixels > 50, "sphere void pixels {void_pixels}");
}

fn uv_sphere(center: Vec3, radius: f64, stacks: usize, slices: usize) -> Mesh {
    let mut tris = Vec::new();
    for stack in 0..stacks {
        let v0 = std::f64::consts::PI * stack as f64 / stacks as f64;
        let v1 = std::f64::consts::PI * (stack + 1) as f64 / stacks as f64;
        for slice in 0..slices {
            let u0 = 2.0 * std::f64::consts::PI * slice as f64 / slices as f64;
            let u1 = 2.0 * std::f64::consts::PI * (slice + 1) as f64 / slices as f64;
            let p = |v: f64, u: f64| center.add(Vec3::new(radius * v.sin() * u.cos(), radius * v.sin() * u.sin(), radius * v.cos()));
            let (a, b, c, d) = (p(v0, u0), p(v1, u0), p(v1, u1), p(v0, u1));
            if stack != 0 {
                tris.push(Triangle { a, b: c, c: d });
            }
            if stack + 1 != stacks {
                tris.push(Triangle { a, b, c });
            }
        }
    }
    Mesh::new(tris).unwrap()
}

#[test]
fn unresolved_wall_or_drain_is_refused() {
    let mesh = box_mesh(Vec3::new(-5.0, -5.0, 0.0), Vec3::new(5.0, 5.0, 5.0));
    let prepared = PreparedMesh::new(&mesh, grid(), 80.0, 0.25, Placement::Center).unwrap();
    let drains = [hole(1, [0.0, 0.0, 0.0], DrainDirection::Down, 2.0)];
    let thin = HollowInput {
        part_mesh: &mesh,
        support_mesh: None,
        plate_height_mm: 80.0,
        wall_mm: 0.1,
        drains: &drains,
        lift_mm: 0.0,
        fill_undrained: false,
        allow_cups: false,
        whole_mesh_is_part: false,
        cancel: None,
    };
    assert!(hollow_layers(&prepared, &thin).unwrap_err().to_string().contains("cannot be resolved"));
    let narrow_drains = [hole(1, [0.0, 0.0, 0.0], DrainDirection::Down, 0.3)];
    let narrow = HollowInput { wall_mm: 2.0, drains: &narrow_drains, ..thin };
    assert!(hollow_layers(&prepared, &narrow).unwrap_err().to_string().contains("two pixel pitches"));
}

#[test]
fn raft_and_pillars_stay_solid_and_a_presupported_stl_is_refused() {
    // Test-only support sizes and wall. Not a recommendation.
    let part = box_mesh(Vec3::new(-6.0, -5.0, 0.0), Vec3::new(6.0, 5.0, 8.0));
    let params = SupportParams {
        raft_chamfer_angle_deg: 30.0,
        raft_thickness_mm: 5.0,
        raft_margin_mm: 2.0,
        raft_corner_relief_mm: 0.0,
        overhang_angle_deg: 45.0,
        support_spacing_mm: 8.0,
        tip_diameter_mm: 0.8,
        tip_length_mm: 1.0,
        pillar_diameter_mm: 1.2,
        foot_diameter_mm: 2.0,
        foot_height_mm: 0.6,
        part_lift_mm: 4.0,
    };
    let generated = generate_supports(&part, &params, &[InputPoint::new(4.0, 0.0, None)], false).unwrap();
    let mut tris = generated.raft.triangles().to_vec();
    tris.extend_from_slice(generated.pillars.triangles());
    tris.extend_from_slice(generated.braces.triangles());
    let supports = Mesh::new(tris).unwrap();
    let combined = PreparedMesh::new(&generated.mesh, grid(), 80.0, 0.5, Placement::Center).unwrap();
    let drains = [hole(1, [0.0, 0.0, 0.0], DrainDirection::Down, 2.0)];
    let split = HollowInput {
        part_mesh: &generated.part,
        support_mesh: Some(&supports),
        plate_height_mm: 80.0,
        wall_mm: 1.5,
        drains: &drains,
        lift_mm: 9.0,
        fill_undrained: false,
        allow_cups: true,
        whole_mesh_is_part: false,
        cancel: None,
    };
    let out = hollow_layers(&combined, &split).unwrap_or_else(|err| panic!("part hollow should vent: {err}"));
    assert!(pixel_lit(&out.layers, grid(), 0.5, 0.0, 0.0, 0.25), "the raft centre was carved");
    assert!(!pixel_lit(&out.layers, grid(), 0.5, 0.0, 0.0, 14.0), "the part interior should be void");
    let whole = HollowInput { part_mesh: &generated.mesh, support_mesh: None, whole_mesh_is_part: true, allow_cups: true, ..split };
    let err = hollow_layers(&combined, &whole).unwrap_err();
    assert!(err.to_string().contains("trapped hollow") || err.to_string().contains("blocked"), "{err}");
    assert!(err.to_string().contains("--supports --hollow"), "{err}");
}

#[test]
fn antialias_keeps_lit_pixels_and_greys_only_the_partial_outside() {
    // Test-only exposure values. The edge is placed at a known fraction of a pixel.
    let g = M7_MAX.grid();
    let f = 0.3;
    let col = 3240u32;
    let edge_px = f64::from(col) + 1.0 - f;
    let plate_x = (edge_px - f64::from(g.width) / 2.0) * g.pitch_x_mm;
    let mesh = box_mesh(Vec3::new(plate_x, -2.0, 0.0), Vec3::new(plate_x + 6.0, 2.0, 1.0));
    let prepared = PreparedMesh::new(&mesh, g, 300.0, 0.1, Placement::Keep).unwrap();
    let lit = prepared.layer_spans(2);
    let partial = prepared.partial_coverage(2);
    let greys = antialias_spans(&lit, &partial, &[], 1);
    let mut grey_cols = std::collections::BTreeSet::new();
    for span in &greys {
        if span.value == 15 {
            continue;
        }
        assert!(span.value >= 1 && span.value <= 8, "grey {}", span.value);
        for c in span.start..span.end {
            assert!(!lit.iter().any(|s| s.row == span.row && s.start <= c && c < s.end));
            grey_cols.insert(c);
        }
    }
    let expected = coverage_to_grey(f, 1);
    assert!(grey_cols.contains(&col), "missing the partial column {col} in {grey_cols:?}");
    let vals: Vec<u8> = greys.iter().filter(|s| s.value != 15 && s.start <= col && col < s.end).map(|s| s.value).collect();
    assert!(vals.len() > 4, "column {col} greys {vals:?}");
    assert!(vals[1..vals.len() - 1].iter().all(|v| *v == expected), "expected {expected} on column {col}, got {vals:?}");
    assert!(vals.first().is_some_and(|v| *v <= expected) && vals.last().is_some_and(|v| *v <= expected));
    let dropped = antialias_spans(&lit, &partial, &[], expected + 1);
    assert!(dropped.iter().all(|s| s.value == 15 || s.start > col || s.end <= col), "column {col} stayed grey under a higher threshold");
    let bytes = encode_value_spans(&greys, g.width, g.height).unwrap();
    let dense = pw0::decode(&bytes, g.width, g.height).unwrap();
    let mut masked = dense.clone();
    for px in &mut masked {
        if *px != 15 {
            *px = 0;
        }
    }
    let binary = encode_spans(&lit, g.width, g.height).unwrap();
    assert_eq!(pw0::encode(&masked).unwrap(), binary);
    let _ = settings(0.1);
}

#[test]
fn a_forty_five_degree_edge_stays_within_one_grey_level() {
    // Test-only triangle. The hypotenuse is x + y = 8 in plate millimetres.
    let g = grid();
    let mut tris = Vec::new();
    let p = |x, y, z| Vec3::new(x, y, z);
    let (a, b, c) = (p(0.0, 0.0, 0.0), p(8.0, 0.0, 0.0), p(0.0, 8.0, 0.0));
    let (d, e, f) = (p(0.0, 0.0, 1.0), p(8.0, 0.0, 1.0), p(0.0, 8.0, 1.0));
    tris.extend([
        Triangle { a, b, c },
        Triangle { a: d, b: f, c: e },
        Triangle { a, b: d, c: e },
        Triangle { a, b: e, c: b },
        Triangle { a, b: c, c: f },
        Triangle { a, b: f, c: d },
        Triangle { a: b, b: e, c: f },
        Triangle { a: b, b: f, c },
    ]);
    let mesh = Mesh::new(tris).unwrap();
    let prepared = PreparedMesh::new(&mesh, g, 80.0, 0.5, Placement::Keep).unwrap();
    let lit = prepared.layer_spans(0);
    let partial = prepared.partial_coverage(0);
    let greys = antialias_spans(&lit, &partial, &[], 1);
    let cx = f64::from(g.width) / 2.0;
    let cy = f64::from(g.height) / 2.0;
    let mut checked = 0u32;
    for span in &greys {
        if span.value == 15 {
            continue;
        }
        for col in span.start..span.end {
            let cov = triangle_coverage(col, span.row, cx, cy, g.pitch_x_mm, g.pitch_y_mm);
            let want = (15.0 * cov).round().clamp(0.0, 14.0) as i32;
            let got = i32::from(span.value);
            if want == 0 {
                continue;
            }
            assert!((got - want).abs() <= 1, "pixel {col},{} grey {got} analytic {want} coverage {cov}", span.row);
            checked += 1;
        }
    }
    assert!(checked > 8, "expected a stepped diagonal, checked {checked}");
}

fn triangle_coverage(col: u32, row: u32, cx: f64, cy: f64, pitch_x: f64, pitch_y: f64) -> f64 {
    let mut sum = 0.0;
    for sub in 0..8 {
        let py = f64::from(row) + (sub as f64 + 0.5) / 8.0;
        let y = (cy - py) * pitch_y;
        if !(0.0..=8.0).contains(&y) {
            continue;
        }
        let left = (f64::from(col) - cx) * pitch_x;
        let right = (f64::from(col) + 1.0 - cx) * pitch_x;
        let x1 = (8.0 - y).clamp(0.0, 8.0);
        let lo = left.max(0.0);
        let hi = right.min(x1);
        if hi > lo {
            sum += (hi - lo) / pitch_x;
        }
    }
    sum / 8.0
}

#[test]
fn aa_file_thresholded_at_15_matches_the_plain_build() {
    let mesh = box_mesh(Vec3::new(0.0, 0.0, 0.0), Vec3::new(8.0, 6.0, 2.0));
    let s = settings(0.1);
    let (plain, _) = build_pm7m(&mesh, &M7_MAX, &s, Placement::Center).unwrap();
    let opts = BuildOptions { aa_min_grey: Some(1), ..BuildOptions::default() };
    let (aa, report) = build_pm7m_with(&mesh, &M7_MAX, &s, Placement::Center, &opts).unwrap();
    let a = campanion_resin::read_pm7m(&plain).unwrap();
    let b = campanion_resin::read_pm7m(&aa).unwrap();
    assert_eq!(a.layers.len(), b.layers.len());
    for (i, (left, right)) in a.layer_images.iter().zip(b.layer_images.iter()).enumerate() {
        let ld = pw0::decode(left, 6480, 3600).unwrap();
        let rd = pw0::decode(right, 6480, 3600).unwrap();
        for (p, q) in ld.iter().zip(rd.iter()) {
            assert_eq!(*p == 15, *q == 15, "layer {i}");
            if *p == 15 {
                assert_eq!(*q, 15);
            } else if *q != 0 {
                assert!(*q < 15 && *q >= 1);
            }
        }
    }
    assert!(report.warnings.is_empty());
}
