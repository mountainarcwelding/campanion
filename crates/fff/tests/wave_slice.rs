//! Wave overhangs through the slicer and the program builder. Example values for tests only.

#![allow(clippy::expect_used, clippy::unwrap_used)]

mod common;

use campanion_fff::{
    PathKind, PrintParams, SliceSettings, SliceWarning, SlicedPrint, Support, SupportPattern, SupportSpeeds, WAVE_END, WAVE_FRONT, WAVE_START, Wave,
    WaveParams, build_program, slice,
};
use campanion_ir::{ClBlock, Event, Heater};
use campanion_mesh::{Mesh, Triangle};
use common::*;

const SHIFT: [f64; 2] = [50.0, 50.0];

/// A post (x 0..20) under a slab (x 0..30) from z 2 to 3; y 0..20. The slab starts on layer 10.
fn ledge() -> Vec<Triangle> {
    let mut tris = cube([0.0, 0.0, 0.0], [20.0, 20.0, 2.0]);
    tris.extend(cube([0.0, 0.0, 2.0], [30.0, 20.0, 3.0]));
    tris
}

fn wave() -> Wave {
    Wave {
        supported_width: 0.2,
        line_spacing: 0.35,
        line_width: 0.45,
        outer_perimeters: 1,
        perimeter_overlap: 0.05,
        min_area: 1.0,
        min_new_area: 0.05,
        max_fronts: 200,
    }
}

fn wave_params() -> WaveParams {
    WaveParams { flow_mm3_per_mm: 0.15, speed: 2.0, travel_speed: 30.0, fan: 1.0, nozzle_temp: 205.0, park_retract: 1.0, park_lift: None }
}

fn sliced(tris: Vec<Triangle>, w: Option<Wave>, sp: Option<Support>) -> (SlicedPrint, SliceSettings) {
    let mut s = settings();
    s.wave = w;
    s.support = sp;
    (slice(&Mesh::new(tris).expect("mesh"), &s, SHIFT).expect("slice"), s)
}

fn with_wave() -> PrintParams {
    let mut p = params();
    p.wave = Some(wave_params());
    p
}

#[test]
fn the_ledge_layer_prints_wave_fronts_in_order() {
    let (print, _) = sliced(ledge(), Some(wave()), None);
    let fronts = of(&print, 10, PathKind::WaveOverhang);
    assert!(fronts.len() >= 20, "fronts on the first slab layer: {}", fronts.len());
    let mut last = 0;
    for f in &fronts {
        let (_, k) = f.front.expect("front index");
        assert!(k >= last, "fronts strictly in order");
        last = k;
        assert!((f.width - 0.45).abs() < 1e-12);
        for p in &f.points {
            assert!(p[0] - SHIFT[0] > 20.0 + 0.2, "front over the overhang only: {p:?}");
        }
    }
    // First front is half a spacing past the supported edge (x = 20.2).
    let x0 = fronts[0].points[0][0] - SHIFT[0];
    assert!((x0 - 20.375).abs() < 0.01, "first front at 20.375, got {x0}");
    // Only the first slab layer overhangs.
    for layer in (0..print.layers.len()).filter(|l| *l != 10) {
        assert!(of(&print, layer, PathKind::WaveOverhang).is_empty(), "layer {layer}");
    }
    assert_eq!(print.waves.len(), 1);
    assert_eq!(print.waves[0].layer, 10);
    assert!(print.waves[0].covered_area > 0.9 * print.waves[0].overhang_area);
}

#[test]
fn skin_keeps_out_of_the_waves_and_kept_walls_print_last() {
    let (print, _) = sliced(ledge(), Some(wave()), None);
    let layer = &print.layers[10];
    for p in &layer.paths {
        if matches!(p.kind, PathKind::Bottom | PathKind::Solid | PathKind::Infill | PathKind::Bridge | PathKind::Top) {
            for q in &p.points {
                assert!(q[0] - SHIFT[0] < 20.2 + 0.5, "{:?} over the waves at {q:?}", p.kind);
            }
        }
    }
    let first_wave = layer.paths.iter().position(|p| p.kind == PathKind::WaveOverhang).expect("waves");
    let last_wave = layer.paths.iter().rposition(|p| p.kind == PathKind::WaveOverhang).expect("waves");
    assert!(layer.paths[..first_wave].iter().all(|p| p.kind != PathKind::ExternalPerimeter), "the kept wall prints after the waves");
    assert!(layer.paths[last_wave..].iter().any(|p| p.kind == PathKind::ExternalPerimeter));
    // The inner wall gives way to the waves: what is left of it is open and off the overhang.
    for p in layer.paths.iter().filter(|p| p.kind == PathKind::Perimeter && !p.closed) {
        for q in &p.points {
            assert!(q[0] - SHIFT[0] < 20.2 + 0.05, "{q:?}");
        }
    }
}

#[test]
fn without_waves_the_ledge_is_skin_over_air() {
    let (print, _) = sliced(ledge(), None, None);
    assert!(of(&print, 10, PathKind::WaveOverhang).is_empty());
    assert!(print.warnings.iter().any(|w| matches!(w, SliceWarning::OverAir { layer: 10, .. })));
    assert!(print.waves.is_empty());
}

#[test]
fn the_program_uses_the_wave_values_and_restores_the_normal_ones() {
    let (print, s) = sliced(ledge(), Some(wave()), None);
    let mut p = with_wave();
    p.fan.normal = 0.6;
    let program = build_program(&print, &p, None).expect("program");
    let events: Vec<&Event> =
        program.toolpaths().iter().flat_map(|t| t.blocks()).filter_map(|b| if let ClBlock::Event(e) = b { Some(e) } else { None }).collect();
    let start = events.iter().position(|e| matches!(e, Event::Comment { text } if text == WAVE_START)).expect("start");
    let end = events.iter().position(|e| matches!(e, Event::Comment { text } if text == WAVE_END)).expect("end");
    assert!(start < end);
    assert!(
        matches!(events[start + 1], Event::Heater { heater: Heater::Nozzle, celsius, wait: true, reach: true } if (*celsius - 205.0).abs() < 1e-9)
    );
    assert!(matches!(events[end - 1], Event::Heater { heater: Heater::Nozzle, celsius, wait: true, reach: true } if (*celsius - 215.0).abs() < 1e-9));
    assert!(events[start..end].iter().any(|e| matches!(e, Event::Fan { fraction } if (*fraction - 1.0).abs() < 1e-9)));
    let fronts = events[start..end].iter().filter(|e| matches!(e, Event::Comment { text } if text.starts_with(WAVE_FRONT))).count();
    assert_eq!(fronts, of(&print, 10, PathKind::WaveOverhang).len());
    assert!(verify(&print, &s, &p).is_empty(), "{:?}", verify(&print, &s, &p));

    // The wait is issued at park Z (layer + z-hop), with no wave extrusion before it.
    let hop = p.zhop.expect("zhop");
    let mut z = 0.0;
    let mut layer_z = 0.0;
    let mut in_wave = false;
    let mut saw_set = false;
    for b in program.toolpaths().iter().flat_map(|t| t.blocks()) {
        match b {
            ClBlock::Event(Event::Layer { z: next, .. }) => layer_z = *next,
            ClBlock::Event(Event::Comment { text }) if text == WAVE_START => in_wave = true,
            ClBlock::Event(Event::Heater { heater: Heater::Nozzle, celsius, wait: true, reach: true }) if in_wave && !saw_set => {
                assert!((*celsius - 205.0).abs() < 1e-9);
                assert!((z - (layer_z + hop)).abs() < 1e-9, "wait at park Z {z}, want {}", layer_z + hop);
                saw_set = true;
            }
            ClBlock::Motion(m) => {
                let (to, e) = match m {
                    campanion_ir::ClMotion::Rapid { to, .. } => (to, None),
                    campanion_ir::ClMotion::Linear { to, extrude_mm, .. } => (to, *extrude_mm),
                    _ => continue,
                };
                let t = to.tip();
                z = t.z();
                if in_wave && !saw_set && e.is_some_and(|v| v > 0.0) {
                    panic!("extrusion at Z {z} before the parked wait");
                }
            }
            _ => {}
        }
    }
    assert!(saw_set, "parked reach-wait");
}

#[test]
fn park_lift_raises_by_that_height_instead_of_zhop() {
    let (print, _) = sliced(ledge(), Some(wave()), None);
    let mut p = with_wave();
    if let Some(w) = p.wave.as_mut() {
        w.park_lift = Some(0.6);
    }
    let program = build_program(&print, &p, None).expect("program");
    let mut z = 0.0;
    let mut layer_z = 0.0;
    let mut in_wave = false;
    let mut saw = false;
    for b in program.toolpaths().iter().flat_map(|t| t.blocks()) {
        match b {
            ClBlock::Event(Event::Layer { z: next, .. }) => layer_z = *next,
            ClBlock::Event(Event::Comment { text }) if text == WAVE_START => in_wave = true,
            ClBlock::Event(Event::Heater { heater: Heater::Nozzle, wait: true, reach: true, .. }) if in_wave && !saw => {
                assert!((z - (layer_z + 0.6)).abs() < 1e-9, "wait at park_lift Z {z}, want {}", layer_z + 0.6);
                saw = true;
            }
            ClBlock::Motion(campanion_ir::ClMotion::Rapid { to, .. } | campanion_ir::ClMotion::Linear { to, .. }) => {
                z = to.tip().z();
            }
            _ => {}
        }
    }
    assert!(saw);
}

#[test]
fn a_wave_job_is_refused_when_park_retract_is_missing_or_not_positive() {
    let (print, _) = sliced(ledge(), Some(wave()), None);
    let mut p = with_wave();
    p.wave.as_mut().unwrap().park_retract = 0.0;
    let err = build_program(&print, &p, None).expect_err("must refuse");
    let msg = err.to_string();
    assert!(msg.contains("park_retract"), "{msg}");
}

#[test]
fn a_wave_job_is_refused_when_neither_zhop_nor_approach_would_raise_for_the_wait() {
    let (print, _) = sliced(ledge(), Some(wave()), None);
    let mut p = with_wave();
    p.zhop = None;
    p.approach_height = Some(0.5); // wave layer is well above this
    let err = build_program(&print, &p, None).expect_err("must refuse");
    let msg = err.to_string();
    assert!(msg.contains("zhop is required to park"), "{msg}");
    assert!(msg.contains("approach_height"), "{msg}");
}

#[test]
fn wave_moves_print_at_the_wave_speed_and_flow() {
    let (print, _) = sliced(ledge(), Some(wave()), None);
    let p = with_wave();
    let program = build_program(&print, &p, None).expect("program");
    let area = std::f64::consts::PI * 1.75 * 1.75 / 4.0;
    let mut in_wave = false;
    let mut checked = 0;
    let mut last: Option<[f64; 3]> = None;
    for b in program.toolpaths().iter().flat_map(|t| t.blocks()) {
        match b {
            ClBlock::Event(Event::Feature { feature }) => in_wave = *feature == campanion_ir::PrintFeature::WaveOverhang,
            ClBlock::Motion(campanion_ir::ClMotion::Linear { to, feed, extrude_mm: Some(e), .. }) => {
                let t = to.tip();
                let at = [t.x(), t.y(), t.z()];
                if in_wave
                    && *e > 0.0
                    && let Some(l) = last
                    && ((at[0] - l[0]).powi(2) + (at[1] - l[1]).powi(2)).sqrt() > 1e-9
                {
                    let len = ((at[0] - l[0]).powi(2) + (at[1] - l[1]).powi(2)).sqrt();
                    assert!((*feed - 120.0).abs() < 1e-9, "2 mm/s");
                    assert!((e / len - 0.15 / area).abs() < 1e-9, "0.15 mm³/mm");
                    checked += 1;
                }
                last = Some(at);
            }
            ClBlock::Motion(campanion_ir::ClMotion::Rapid { to, .. }) => {
                let t = to.tip();
                last = Some([t.x(), t.y(), t.z()]);
            }
            _ => {}
        }
    }
    assert!(checked >= 20, "{checked}");
}

#[test]
fn wave_fronts_without_wave_values_are_refused() {
    let (print, _) = sliced(ledge(), Some(wave()), None);
    let err = build_program(&print, &params(), None).expect_err("refused").to_string();
    assert!(err.contains("wave"), "{err}");
}

#[test]
fn bad_wave_settings_are_refused_all_at_once() {
    let mut s = settings();
    s.wave = Some(Wave { line_spacing: 0.6, line_width: 0.45, max_fronts: 0, perimeter_overlap: 0.3, ..wave() });
    let err = slice(&Mesh::new(ledge()).expect("mesh"), &s, SHIFT).expect_err("refused").to_string();
    for want in ["line_spacing", "max_fronts", "perimeter_overlap"] {
        assert!(err.contains(want), "{want} in {err}");
    }
}

fn support() -> Support {
    Support {
        overhang_angle_deg: 50.0,
        pattern: SupportPattern::Lines,
        spacing: 2.0,
        angle_deg: 0.0,
        line_width: W,
        z_gap: 0.2,
        xy_gap: 0.6,
        interface_layers: 0,
        interface_spacing: 0.6,
    }
}

#[test]
fn supports_are_not_printed_under_the_waves() {
    let (with, _) = sliced(ledge(), Some(wave()), Some(support()));
    let (without, _) = sliced(ledge(), None, Some(support()));
    let under = |print: &SlicedPrint| (0..10).map(|l| of(print, l, PathKind::Support).len()).sum::<usize>();
    assert!(under(&without) > 0);
    assert_eq!(under(&with), 0, "the waves cover the whole ledge");
}

#[test]
fn a_floating_slab_needs_support_or_gets_it() {
    // A slab beside the post, not touching it: no supported edge.
    let mut tris = cube([0.0, 0.0, 0.0], [10.0, 10.0, 3.0]);
    tris.extend(cube([15.0, 0.0, 2.0], [25.0, 10.0, 3.0]));
    let (print, _) = sliced(tris.clone(), Some(wave()), None);
    assert!(print.warnings.iter().any(|w| matches!(w, SliceWarning::WaveUnseeded { layer: 10, supported: false, .. })), "{:?}", print.warnings);
    assert!(print.warnings.iter().any(|w| w.to_string().contains("needs support")));
    let (sup, _) = sliced(tris, Some(wave()), Some(support()));
    assert!(sup.warnings.iter().any(|w| matches!(w, SliceWarning::WaveUnseeded { supported: true, .. })));
    assert!((0..10).any(|l| !of(&sup, l, PathKind::Support).is_empty()), "supports fall back under it");
    let mut p = with_wave();
    p.support = Some(SupportSpeeds { support: 50.0, interface: 30.0 });
    build_program(&sup, &p, None).expect("program");
}
