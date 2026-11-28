//! Extruder posts: golden output, read-back and refusals. Temperatures, speeds and lengths here
//! are example values for tests only.

#![allow(clippy::expect_used)]

use std::collections::BTreeMap;
use std::path::PathBuf;

use campanion_ir::{ArcSense, ClBlock, ClMotion, ClPath, CompensationMode, Event, Feeds, Heater, MoveRole, Plane, Pose, PrintFeature, Program, Vec3};
use campanion_post::{EMode, FffSetup, PostOptions, builtin, builtin_fff, builtin_fff_ids, compare_fff, post_fff, post_program, read_back_fff};

fn pose(x: f64, y: f64, z: f64) -> Pose {
    Pose::new(Vec3::new(x, y, z).expect("tip"), Vec3::new(0.0, 0.0, 1.0).expect("axis")).expect("pose")
}

fn rapid(x: f64, y: f64, z: f64) -> ClBlock {
    ClBlock::Motion(ClMotion::Rapid { to: pose(x, y, z), feed: Some(9000.0) })
}

fn rapid_at(x: f64, y: f64, z: f64, feed: f64) -> ClBlock {
    ClBlock::Motion(ClMotion::Rapid { to: pose(x, y, z), feed: Some(feed) })
}

fn line(x: f64, y: f64, z: f64, e: f64, role: MoveRole) -> ClBlock {
    ClBlock::Motion(ClMotion::Linear {
        to: pose(x, y, z),
        feed: if role == MoveRole::Cut { 1200.0 } else { 2100.0 },
        role,
        power: None,
        extrude_mm: Some(e),
    })
}

fn ev(e: Event) -> ClBlock {
    ClBlock::Event(e)
}

/// A two-layer 10 mm square with one retracted travel. Example values for tests only.
fn square_program() -> Program {
    let mut b = vec![
        ev(Event::Heater { heater: Heater::Bed, celsius: 60.0, wait: false, reach: false }),
        ev(Event::Heater { heater: Heater::Nozzle, celsius: 215.0, wait: false, reach: false }),
        ev(Event::Heater { heater: Heater::Bed, celsius: 60.0, wait: true, reach: false }),
        ev(Event::Heater { heater: Heater::Nozzle, celsius: 215.0, wait: true, reach: false }),
        ev(Event::Fan { fraction: 0.0 }),
    ];
    let per = 0.0332;
    for (index, z) in [(0u32, 0.2), (1, 0.4)] {
        b.push(ev(Event::Layer { index, z }));
        if index == 1 {
            b.push(ev(Event::Fan { fraction: 0.5 }));
            b.push(line(30.0, 30.0, 0.2, -0.8, MoveRole::Retract));
        }
        if index == 0 {
            b.push(rapid_at(10.0, 10.0, 5.0, 600.0));
            b.push(rapid_at(10.0, 10.0, 5.0, 9000.0));
            b.push(rapid_at(10.0, 10.0, z, 600.0));
        } else {
            b.push(rapid(10.0, 10.0, z + 0.2));
            b.push(rapid(10.0, 10.0, z));
        }
        if index == 1 {
            b.push(line(10.0, 10.0, z, 0.8, MoveRole::Plunge));
        }
        b.push(ev(Event::Feature { feature: PrintFeature::ExternalPerimeter }));
        for (x, y) in [(20.0, 10.0), (20.0, 20.0), (10.0, 20.0), (10.0, 10.0)] {
            b.push(line(x, y, z, 10.0 * per, MoveRole::Cut));
        }
        b.push(ev(Event::Feature { feature: PrintFeature::Infill }));
        b.push(rapid(10.5, 10.5, z));
        b.push(line(19.5, 19.5, z, 12.7279 * per, MoveRole::Cut));
        if index == 1 {
            break;
        }
        b.push(line(19.5, 19.5, z, -0.8, MoveRole::Retract));
        b.push(rapid(30.0, 30.0, z));
    }
    b.push(line(19.5, 19.5, 0.4, -0.8, MoveRole::Retract));
    b.push(rapid_at(19.5, 19.5, 5.0, 600.0));
    b.push(ev(Event::Fan { fraction: 0.0 }));
    b.push(ev(Event::Heater { heater: Heater::Nozzle, celsius: 0.0, wait: false, reach: false }));
    b.push(ev(Event::Heater { heater: Heater::Bed, celsius: 0.0, wait: false, reach: false }));
    let feeds = Feeds::try_new(1200.0, None, None, None, None).expect("feeds");
    let path = ClPath::try_new(Some("square".into()), None, CompensationMode::Off, feeds, None, Vec::new(), b).expect("path");
    Program::try_new(Some("square".into()), Vec::new(), None, vec![path], Vec::new(), Vec::new(), None).expect("program")
}

fn setup(mode: EMode) -> FffSetup {
    let mut placeholders = BTreeMap::new();
    placeholders.insert("nozzle_temp_first_layer".to_string(), "215".to_string());
    FffSetup {
        e_mode: mode,
        start_gcode: vec!["G28 ; home".into(), "M109 S{nozzle_temp_first_layer}".into(), "; braces {{kept}}".into()],
        end_gcode: vec!["G91".into(), "G1 Z10 F600".into(), "G90".into(), "M84".into()],
        nozzle_diameter: Some(0.4),
        printer_model: Some("EXAMPLE".into()),
        placeholders,
        header: vec!["example program for tests only".into()],
    }
}

fn golden(name: &str) -> PathBuf {
    [env!("CARGO_MANIFEST_DIR"), "tests", "golden", name].iter().collect()
}

#[test]
fn fff_posts_match_goldens_and_read_back() -> Result<(), String> {
    let update = std::env::var("UPDATE_GOLDEN").ok().as_deref() == Some("1");
    let program = square_program();
    assert_eq!(builtin_fff_ids(), &["marlin_fff", "prusa_fff"]);
    for (id, mode) in [("marlin_fff", EMode::Absolute), ("prusa_fff", EMode::Relative)] {
        let post = builtin_fff(id).ok_or("post")?;
        let text = post_fff(&program, &post, &setup(mode)).map_err(|e| e.to_string())?;
        let path = golden(&format!("fff_square.{id}.gcode"));
        if update {
            std::fs::write(&path, &text).map_err(|e| e.to_string())?;
        } else {
            let want = std::fs::read_to_string(&path).map_err(|e| format!("{}: {e}", path.display()))?;
            assert_eq!(text, want, "{id}");
        }
        let moves = read_back_fff(&text).map_err(|e| e.to_string())?;
        let matched = compare_fff(&program, &moves, &post).map_err(|e| e.to_string())?;
        assert!(matched > 10);
        // Heating comes before the user's start G-code, the fan and E reset after it.
        let start = text.find("; start_gcode begin").ok_or("start")?;
        assert!(text.find("M109 S215").ok_or("m109")? < start);
        assert!(text.contains("M106 S128"));
        assert!(text.contains("M107"));
        assert!(text.contains("; braces {kept}"));
        assert_eq!(text.contains("M862.3 P\"EXAMPLE\""), id == "prusa_fff");
        assert_eq!(text.contains("M73 P"), id == "prusa_fff");
    }
    Ok(())
}

#[test]
fn unknown_placeholders_and_line_breaks_are_refused() {
    let post = builtin_fff("marlin_fff").expect("post");
    let mut s = setup(EMode::Absolute);
    s.start_gcode.push("M190 S[bed_temperature] {bed_temperature}".into());
    let err = post_fff(&square_program(), &post, &s).expect_err("refused").to_string();
    assert!(err.contains("unknown placeholder {bed_temperature}"), "{err}");
    let mut s = setup(EMode::Absolute);
    s.end_gcode.push("G1 Z5\nG1 Z6".into());
    assert!(post_fff(&square_program(), &post, &s).is_err());
}

#[test]
fn a_mill_program_is_refused_by_fff_posts_and_an_fff_program_by_mill_posts() {
    let feeds = Feeds::try_new(600.0, None, None, None, None).expect("feeds");
    let blocks = vec![
        rapid(0.0, 0.0, 5.0),
        ClBlock::Motion(ClMotion::Linear { to: pose(10.0, 0.0, 5.0), feed: 600.0, role: MoveRole::Cut, power: None, extrude_mm: None }),
    ];
    let path = ClPath::try_new(None, None, CompensationMode::Off, feeds, None, Vec::new(), blocks).expect("path");
    let mill = Program::try_new(None, Vec::new(), None, vec![path], Vec::new(), Vec::new(), None).expect("program");
    let post = builtin_fff("marlin_fff").expect("post");
    assert!(post_fff(&mill, &post, &setup(EMode::Absolute)).is_err());
    let linuxcnc = builtin("linuxcnc").expect("linuxcnc");
    let err = post_program(&square_program(), &linuxcnc, &PostOptions { arc_tolerance: 0.01 }).expect_err("refused").to_string();
    assert!(err.contains("FFF"), "{err}");
}

#[test]
fn arcs_are_refused() {
    let feeds = Feeds::try_new(600.0, None, None, None, None).expect("feeds");
    let blocks = vec![
        ev(Event::Heater { heater: Heater::Nozzle, celsius: 215.0, wait: true, reach: false }),
        rapid(0.0, 0.0, 0.2),
        line(1.0, 0.0, 0.2, 0.1, MoveRole::Cut),
        ClBlock::Motion(ClMotion::Arc {
            to: pose(3.0, 0.0, 0.2),
            plane: Plane::Xy,
            center: Vec3::new(2.0, 0.0, 0.2).expect("c"),
            sense: ArcSense::Ccw,
            feed: 600.0,
            role: MoveRole::Cut,
            power: None,
        }),
    ];
    let path = ClPath::try_new(None, None, CompensationMode::Off, feeds, None, Vec::new(), blocks).expect("path");
    let program = Program::try_new(None, Vec::new(), None, vec![path], Vec::new(), Vec::new(), None).expect("program");
    let err = post_fff(&program, &builtin_fff("prusa_fff").expect("post"), &setup(EMode::Relative)).expect_err("refused").to_string();
    assert!(err.contains("straight moves only"), "{err}");
}

/// Z raise, XY travel, Z down from an unknown start, then a short extrusion and an end lift.
fn approach_program() -> Program {
    let b = vec![
        ev(Event::Heater { heater: Heater::Nozzle, celsius: 215.0, wait: true, reach: false }),
        ev(Event::Layer { index: 0, z: 0.2 }),
        ev(Event::Feature { feature: PrintFeature::ExternalPerimeter }),
        ClBlock::Motion(ClMotion::Rapid { to: pose(10.0, 10.0, 5.0), feed: Some(600.0) }),
        ClBlock::Motion(ClMotion::Rapid { to: pose(10.0, 10.0, 5.0), feed: Some(9000.0) }),
        ClBlock::Motion(ClMotion::Rapid { to: pose(10.0, 10.0, 0.2), feed: Some(600.0) }),
        line(20.0, 10.0, 0.2, 0.332, MoveRole::Cut),
        line(20.0, 10.0, 0.2, -0.8, MoveRole::Retract),
        ClBlock::Motion(ClMotion::Rapid { to: pose(20.0, 10.0, 5.0), feed: Some(600.0) }),
        ev(Event::Fan { fraction: 0.0 }),
        ev(Event::Heater { heater: Heater::Nozzle, celsius: 0.0, wait: false, reach: false }),
    ];
    let feeds = Feeds::try_new(1200.0, None, None, None, None).expect("feeds");
    let path = ClPath::try_new(Some("approach".into()), None, CompensationMode::Off, feeds, None, Vec::new(), b).expect("path");
    Program::try_new(Some("approach".into()), Vec::new(), None, vec![path], Vec::new(), Vec::new(), None).expect("program")
}

#[test]
fn the_first_approach_is_written_as_z_then_xy_then_z() {
    let post = builtin_fff("marlin_fff").expect("post");
    let text = post_fff(&approach_program(), &post, &setup(EMode::Absolute)).expect("post");
    let start = text.split("; start_gcode end").nth(1).expect("after start");
    let body: Vec<&str> =
        start.lines().filter(|l| l.starts_with('G') && !l.starts_with("G90") && !l.starts_with("G92") && !l.starts_with("G21")).collect();
    assert!(body.contains(&"G0 Z5 F600"), "expected a Z-only raise, got {body:?}");
    assert!(body.contains(&"G0 X10 Y10 F9000"), "expected an XY travel at the approach height, got {body:?}");
    assert!(body.contains(&"G0 Z0.2 F600"), "expected a Z-down, got {body:?}");
    assert!(!body.iter().any(|l| l.starts_with("G0") && l.contains('X') && l.contains('Z')), "no combined XYZ first approach, got {body:?}");
    let z_line = body.iter().position(|l| *l == "G0 Z5 F600").expect("z");
    let xy_line = body.iter().position(|l| *l == "G0 X10 Y10 F9000").expect("xy");
    let down_line = body.iter().position(|l| *l == "G0 Z0.2 F600").expect("down");
    assert!(z_line < xy_line && xy_line < down_line, "order Z, XY, Z down: {body:?}");
    assert!(text.contains("G0 Z5 F600\nG0 X10 Y10 F9000\nG0 Z0.2 F600"), "{text}");
    let moves = read_back_fff(&text).expect("read-back");
    compare_fff(&approach_program(), &moves, &post).expect("compare");
}

#[test]
fn prusa_fff_also_splits_the_first_approach() {
    let post = builtin_fff("prusa_fff").expect("post");
    let text = post_fff(&approach_program(), &post, &setup(EMode::Relative)).expect("post");
    assert!(text.contains("G0 Z5 F600\nG0 X10 Y10 F9000\nG0 Z0.2 F600"), "{text}");
    let moves = read_back_fff(&text).expect("read-back");
    compare_fff(&approach_program(), &moves, &post).expect("compare");
}

#[test]
fn a_reach_wait_is_written_as_m109_r() {
    let feeds = Feeds::try_new(1200.0, None, None, None, None).expect("feeds");
    let blocks = vec![
        ev(Event::Heater { heater: Heater::Nozzle, celsius: 205.0, wait: true, reach: true }),
        rapid_at(10.0, 10.0, 1.0, 600.0),
        line(20.0, 10.0, 1.0, 0.3, MoveRole::Cut),
        ev(Event::Heater { heater: Heater::Nozzle, celsius: 215.0, wait: true, reach: false }),
    ];
    let path = ClPath::try_new(Some("reach".into()), None, CompensationMode::Off, feeds, None, Vec::new(), blocks).expect("path");
    let program = Program::try_new(Some("reach".into()), Vec::new(), None, vec![path], Vec::new(), Vec::new(), None).expect("program");
    for id in ["marlin_fff", "prusa_fff"] {
        let post = builtin_fff(id).expect("post");
        let mode = if id == "prusa_fff" { EMode::Relative } else { EMode::Absolute };
        let text = post_fff(&program, &post, &setup(mode)).expect("post");
        assert!(text.contains("M109 R205"), "{id}: {text}");
        assert!(text.contains("M109 S215"), "{id}: {text}");
        assert!(!text.contains("M109 S205"), "{id}: {text}");
    }
}
