//! Per-type flow, speed, fan and taller infill reach the program that the post writes as G-code.
//! Example values for tests only.

#![allow(clippy::unwrap_used, clippy::expect_used)]

use campanion_fff::{
    ExtrusionType, ExtrusionTypeSet, InfillPattern, PathKind, Seam, SliceSettings, TopFill, TypeCard, apply_cards, bead_area, build_program,
    filament_area, slice, usage_for_job, verify_options,
};
use campanion_ir::{ClBlock, ClMotion, Event, PrintFeature, verify_fff};
use campanion_mesh::Mesh;

mod common;

use common::{cube, params};

fn card(h: f64, flow: f64, speed: f64, width: f64, fan: f64) -> TypeCard {
    TypeCard {
        layer_height_mm: Some(h),
        flow_percent: Some(flow),
        speed_mm_s: Some(speed),
        line_width_mm: Some(width),
        fan_percent: Some(fan),
        retraction: campanion_fff::Retraction { length_mm: Some(0.4), speed_mm_s: Some(30.0) },
    }
}

#[test]
fn per_type_flow_speed_and_fan_reach_the_program_and_infill_is_every_second_layer() {
    let mut set = ExtrusionTypeSet::blank();
    for kind in [ExtrusionType::OuterWall, ExtrusionType::InnerWall, ExtrusionType::Top, ExtrusionType::Bottom, ExtrusionType::FirstLayer] {
        *set.card_mut(kind) = card(0.2, 100.0, 25.0, 0.45, 30.0);
    }
    *set.card_mut(ExtrusionType::FirstLayer) = card(0.2, 100.0, 15.0, 0.5, 0.0);
    *set.card_mut(ExtrusionType::OuterWall) = card(0.2, 100.0, 25.0, 0.42, 30.0);
    *set.card_mut(ExtrusionType::InnerWall) = card(0.2, 100.0, 40.0, 0.42, 60.0);
    *set.card_mut(ExtrusionType::Infill) = card(0.4, 120.0, 80.0, 0.55, 100.0);
    *set.card_mut(ExtrusionType::Top) = card(0.2, 90.0, 35.0, 0.42, 80.0);
    *set.card_mut(ExtrusionType::Bottom) = card(0.2, 110.0, 30.0, 0.42, 40.0);
    set.top_thickness_mm = Some(0.2);
    set.bottom_thickness_mm = Some(0.2);
    set.infill_wall_overlap_mm = Some(0.05);
    let usage = usage_for_job(2, true, true, true, false, false, false);
    let applied = apply_cards(&set, &usage).expect("apply");
    assert_eq!(applied.infill_height, Some(0.4));
    assert_eq!(applied.top_layers, 1);
    assert_eq!(applied.bottom_layers, 1);

    let s = SliceSettings {
        layer_height: applied.layer_height,
        first_layer_height: applied.first_layer_height,
        widths: applied.widths,
        perimeters: 2,
        top_layers: applied.top_layers,
        bottom_layers: applied.bottom_layers,
        infill_density: 0.2,
        infill_angle_deg: 0.0,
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
        infill_wall_overlap_mm: applied.infill_wall_overlap_mm,
        infill_height: applied.infill_height,
        bridge_line_width: None,
    };
    let mesh = Mesh::new(cube([0.0, 0.0, 0.0], [20.0, 20.0, 4.0])).expect("mesh");
    let print = slice(&mesh, &s, [50.0, 50.0]).expect("slice");
    for layer in &print.layers {
        let infill = layer.paths.iter().filter(|p| p.kind == PathKind::Infill).count();
        if layer.index == 0 || layer.index % 2 != 0 {
            assert_eq!(infill, 0, "layer {}", layer.index);
        } else if (1..19).contains(&layer.index) {
            assert!(infill > 0, "layer {}", layer.index);
            assert!(layer.paths.iter().filter(|p| p.kind == PathKind::Infill).all(|p| p.bead_height == Some(0.4)));
        }
    }

    let mut p = params();
    p.cooling = None;
    p.max_volumetric = None;
    p.flow_multiplier = 1.0;
    p.extrusion = Some(applied.program);
    p.speeds.external_perimeter = applied.external_perimeter_speed;
    p.speeds.perimeter = applied.perimeter_speed;
    p.speeds.infill = applied.infill_speed;
    p.speeds.solid = applied.solid_speed;
    p.speeds.top = applied.top_speed;
    p.speeds.first_layer = applied.first_layer_speed;
    let program = build_program(&print, &p, Some("types".into())).expect("program");
    let report = verify_fff(&program, &verify_options(&s, &p, [0.0, 200.0, 0.0, 200.0], 200.0));
    assert!(report.issues.is_empty(), "{:?}", &report.issues[..report.issues.len().min(6)]);

    let per = |width, height, flow| bead_area(width, height) * flow / filament_area(1.75);
    let mut outer_ratio = None;
    let mut infill_ratio = None;
    let mut prev: Option<[f64; 3]> = None;
    let mut feature = None;
    let mut layer = 0u32;
    let mut fans = Vec::new();
    for tp in program.toolpaths() {
        for block in tp.blocks() {
            match block {
                ClBlock::Event(Event::Layer { index, .. }) => layer = *index,
                ClBlock::Event(Event::Feature { feature: f }) => feature = Some(*f),
                ClBlock::Event(Event::Fan { fraction }) => fans.push(*fraction),
                ClBlock::Motion(m) => {
                    let (tip, extruded, feed) = match m {
                        ClMotion::Linear { to, extrude_mm, feed, .. } => (to.tip(), *extrude_mm, *feed),
                        ClMotion::Rapid { to, .. } => (to.tip(), None, 0.0),
                        _ => {
                            prev = None;
                            continue;
                        }
                    };
                    let here = [tip.x(), tip.y(), tip.z()];
                    if let (Some(prev_p), Some(e)) = (prev, extruded)
                        && e > 0.0
                        && layer > 0
                    {
                        let d = ((here[0] - prev_p[0]).powi(2) + (here[1] - prev_p[1]).powi(2) + (here[2] - prev_p[2]).powi(2)).sqrt();
                        // A retraction recovery extrudes without moving. Only a real bead has length.
                        if d > 0.5 {
                            let ratio = e / d;
                            match feature {
                                Some(PrintFeature::ExternalPerimeter) if outer_ratio.is_none() => {
                                    assert!((feed - 25.0 * 60.0).abs() < 1e-6, "outer F {feed}");
                                    let want = per(0.42, 0.2, 1.0);
                                    assert!((ratio - want).abs() < 1e-6, "outer E/mm {ratio} want {want}");
                                    outer_ratio = Some(ratio);
                                }
                                Some(PrintFeature::Infill) if infill_ratio.is_none() => {
                                    assert!((feed - 80.0 * 60.0).abs() < 1e-6, "infill F {feed}");
                                    let want = per(0.55, 0.4, 1.2);
                                    assert!((ratio - want).abs() < 1e-6, "infill E/mm {ratio} want {want}");
                                    infill_ratio = Some(ratio);
                                }
                                _ => {}
                            }
                        }
                    }
                    prev = Some(here);
                }
                _ => {}
            }
        }
    }
    let (outer_ratio, infill_ratio) = (outer_ratio.expect("outer bead"), infill_ratio.expect("infill bead"));
    assert!((outer_ratio - infill_ratio).abs() > 1e-4, "E per mm should differ: outer {outer_ratio} infill {infill_ratio}");
    assert!(fans.contains(&0.0), "first-layer fan off: {fans:?}");
    assert!(fans.contains(&0.3), "outer fan 30%: {fans:?}");
    assert!(fans.contains(&1.0), "infill fan 100%: {fans:?}");
}
