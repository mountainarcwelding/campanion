use campanion_ir::{
    ArcSense, ClBlock, ClMotion, ClPath, CompensationMode, CoolantMode, Event, Feeds, Head, HeadAxis, MoveRole, Plane, Pose, ProcessKind,
    ProcessParams, Program, RotaryAxisKind, RotaryDirection, RotarySetup, Spindle, SpindleSpeed, Tool, TurnBinding, TurningSetup, Vec3,
    machine_to_part, part_to_machine,
};

use crate::{PostOptions, audit, builtin, builtin_ids, compare, load_post, post_program, read_back};

fn pose(x: f64, y: f64, z: f64) -> Pose {
    Pose::new(Vec3::new(x, y, z).expect("tip"), Vec3::Z).expect("pose")
}

fn at(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3::new(x, y, z).expect("point")
}

fn path(blocks: Vec<ClBlock>) -> ClPath {
    ClPath::try_new(
        Some("outer".into()),
        None,
        CompensationMode::Off,
        Feeds::try_new(100.0, None, None, None, None).expect("feeds"),
        None,
        Vec::new(),
        blocks,
    )
    .expect("path")
}

fn program(blocks: Vec<ClBlock>) -> Program {
    Program::try_new(Some("plate".into()), Vec::new(), None, vec![path(blocks)], Vec::new(), Vec::new(), None).expect("program")
}

fn options() -> PostOptions {
    PostOptions { arc_tolerance: 0.05 }
}

fn linux() -> crate::PostDef {
    builtin("linuxcnc").expect("linuxcnc")
}

fn a_setup() -> RotarySetup {
    RotarySetup::new(RotaryAxisKind::A, Vec3::ZERO, RotaryDirection::Positive, None).expect("setup")
}

/// Part-frame pose whose tool axis is machine +Z turned back by `angle`.
fn turned(setup: RotarySetup, x: f64, y: f64, z: f64, angle: f64) -> Pose {
    let tip = at(x, y, z);
    let spindle = Pose::new(Vec3::ZERO, Vec3::Z).expect("spindle");
    let axis = machine_to_part(&setup, spindle, angle).axis();
    Pose::new(tip, axis).expect("pose").with_rotary(angle).expect("angle")
}

fn with_rotary(setup: RotarySetup, blocks: Vec<ClBlock>) -> Program {
    Program::try_new(Some("plate".into()), Vec::new(), None, vec![path(blocks)], Vec::new(), Vec::new(), Some(setup)).expect("program")
}

fn linux_json() -> serde_json::Value {
    serde_json::from_str(include_str!("../posts/linuxcnc.json")).expect("json")
}

/// LinuxCNC JSON with a different rotary feed mode. Inverse-time codes stay only for that mode.
fn post_with_mode(mode: &str) -> crate::PostDef {
    let mut raw = linux_json();
    raw["rotary"]["feed_mode"] = serde_json::json!(mode);
    if mode != "inverse_time" {
        let rotary = raw["rotary"].as_object_mut().expect("rotary");
        rotary.remove("inverse_time_on");
        rotary.remove("inverse_time_off");
    }
    load_post(&raw.to_string()).expect(mode)
}

#[test]
fn rotary_angles_need_a_post_that_names_the_axis() {
    let blocks = vec![ClBlock::Motion(ClMotion::Rapid { to: pose(1.0, 2.0, 5.0), feed: None })];
    let plain = program(blocks.clone());
    let posted = post_program(&plain, &linux(), &options()).expect("plain");

    let setup = a_setup();
    let with_setup = with_rotary(setup, blocks);
    assert_eq!(post_program(&with_setup, &linux(), &options()).expect("no angles"), posted);

    // A-positive 90° maps (0, 0, 5) to machine (0, -5, 0).
    let rotary = with_rotary(setup, vec![ClBlock::Motion(ClMotion::Rapid { to: turned(setup, 0.0, 0.0, 5.0, 90.0), feed: None })]);
    for id in builtin_ids() {
        let post = builtin(id).expect(id);
        if post.is_lathe() {
            continue;
        }
        if post.rotary_axes().contains(&RotaryAxisKind::A) {
            let text = post_program(&rotary, &post, &options()).expect(id);
            let angle = g_word('A', 90.0, post.rotary.as_ref().expect("rotary").decimals, post.trailing_zeros, post.decimal_point);
            let coords = format!(
                "{} {} {}",
                g_word('X', 0.0, post.linear_decimals(), post.trailing_zeros, post.decimal_point),
                g_word('Y', -5.0, post.linear_decimals(), post.trailing_zeros, post.decimal_point),
                g_word('Z', 0.0, post.linear_decimals(), post.trailing_zeros, post.decimal_point),
            );
            assert!(text.split_whitespace().any(|token| token == angle), "{id}: {text}");
            assert!(text.contains(&coords), "{id}: {text}");
            compare(&rotary, &read_back(&text, &post).expect("read"), 1e-3, &post).expect("compare");
        } else {
            let err = post_program(&rotary, &post, &options()).expect_err(id);
            let text = err.to_string();
            assert!(text.contains(&format!("post `{id}` does not support a rotary axis")), "{id}: {text}");
        }
    }

    let zero = pose(1.0, 2.0, 5.0).with_rotary(0.0).expect("zero");
    let zero_program = with_rotary(setup, vec![ClBlock::Motion(ClMotion::Rapid { to: zero, feed: None })]);
    let err = post_program(&zero_program, &builtin("grbl").expect("grbl"), &options()).expect_err("zero angle");
    assert!(err.to_string().contains("post `grbl` does not support a rotary axis"), "{err}");
    let zero_text = post_program(&zero_program, &linux(), &options()).expect("zero on linuxcnc");
    assert!(zero_text.contains("A0.000"), "{zero_text}");
    compare(&zero_program, &read_back(&zero_text, &linux()).expect("read"), 1e-3, &linux()).expect("compare");

    let b_setup = RotarySetup::new(RotaryAxisKind::B, Vec3::ZERO, RotaryDirection::Positive, None).expect("b");
    let b_program = with_rotary(b_setup, vec![ClBlock::Motion(ClMotion::Rapid { to: turned(b_setup, 0.0, 0.0, 5.0, 0.0), feed: None })]);
    let err = post_program(&b_program, &linux(), &options()).expect_err("b axis");
    assert!(err.to_string().contains("post `linuxcnc` does not support rotary axis `b`"), "{err}");
}

#[test]
fn tilted_tool_axis_has_no_post_output() {
    let axis = Vec3::new(0.0, -1.0, 0.0).expect("axis");
    let to = Pose::new(Vec3::new(1.0, 2.0, 3.0).expect("tip"), axis).expect("pose");
    let program = program(vec![ClBlock::Motion(ClMotion::Rapid { to, feed: None })]);
    let err = post_program(&program, &builtin("haas").expect("haas"), &options()).expect_err("tilt");
    assert!(err.to_string().contains("post `haas` has no tilted-plane output"), "{err}");
}

#[test]
fn builtins_load_and_match_ids() {
    assert_eq!(
        builtin_ids(),
        &[
            "linuxcnc",
            "linuxcnc_router",
            "linuxcnc_5ax",
            "linuxcnc_5ax_tcp",
            "grbl",
            "mach3",
            "mach4",
            "fanuc",
            "haas",
            "haas_umc",
            "haas_umc_tcpc",
            "plasma",
            "waterjet",
            "oxyfuel",
            "wire_edm",
            "grbl_laser",
            "linuxcnc_lathe",
            "fanuc_lathe",
            "haas_lathe",
            "grbl_lathe",
            "generic_lathe_2ch",
        ]
    );
    for id in builtin_ids() {
        let post = builtin(id).expect(id);
        assert_eq!(post.id(), *id);
        assert!(!post.name().is_empty());
    }
    assert_eq!(builtin("linuxcnc").expect("linuxcnc").linear_decimals(), 4);
    assert_eq!(builtin("linuxcnc").expect("linuxcnc").max_line_length(), Some(256));
    assert_eq!(builtin("linuxcnc").expect("linuxcnc").rotary_axes(), vec![RotaryAxisKind::A]);
    assert!(builtin("grbl").expect("grbl").rotary_axes().is_empty());
    assert!(builtin("linuxcnc_router").expect("linuxcnc_router").rotary_axes().is_empty());
    assert_eq!(builtin("mach3").expect("mach3").rotary_axes(), vec![RotaryAxisKind::A]);
    assert_eq!(builtin("fanuc").expect("fanuc").rotary_axes(), vec![RotaryAxisKind::A]);
    assert_eq!(builtin("haas").expect("haas").rotary_axes(), vec![RotaryAxisKind::A]);
    assert!(builtin("plasma").expect("plasma").rotary_axes().is_empty());
    assert_eq!(builtin("waterjet").expect("waterjet").rotary_axes(), vec![RotaryAxisKind::A, RotaryAxisKind::B]);
    assert_eq!(builtin("oxyfuel").expect("oxyfuel").rotary_axes(), vec![RotaryAxisKind::A, RotaryAxisKind::B]);
    assert!(builtin("wire_edm").expect("wire_edm").rotary_axes().is_empty());
    assert!(builtin("grbl_laser").expect("grbl_laser").rotary_axes().is_empty());
    assert_eq!(builtin("linuxcnc").expect("linuxcnc").process_cycle, "hold");
    assert!(!builtin("mach3").expect("mach3").cycles_per_cut());
    assert!(builtin("plasma").expect("plasma").cycles_per_cut());
    assert!(builtin("waterjet").expect("waterjet").cycles_per_cut());
    assert!(builtin("oxyfuel").expect("oxyfuel").cycles_per_cut());
    assert!(builtin("wire_edm").expect("wire_edm").cycles_per_cut());
    assert!(builtin("grbl_laser").expect("grbl_laser").cycles_per_cut());
    assert!(builtin("plasma").expect("plasma").description().contains("process_cycle is per_cut"), "plasma description");
    assert!(builtin("waterjet").expect("waterjet").description().contains("process_cycle is per_cut"), "waterjet description");
    assert!(builtin("oxyfuel").expect("oxyfuel").description().contains("process_cycle is per_cut"), "oxyfuel description");
    assert!(builtin("wire_edm").expect("wire_edm").description().contains("process_cycle is per_cut"), "wire_edm description");
    assert!(builtin("grbl_laser").expect("grbl_laser").description().contains("process_cycle is per_cut"), "laser description");
    assert!(builtin("linuxcnc_lathe").expect("linuxcnc_lathe").is_lathe());
    assert!(builtin("linuxcnc_lathe").expect("linuxcnc_lathe").rotary_axes().is_empty());
    assert!(builtin("fanuc_lathe").expect("fanuc_lathe").is_lathe());
    assert!(builtin("fanuc_lathe").expect("fanuc_lathe").rotary_axes().is_empty());
    assert_eq!(builtin("fanuc_lathe").expect("fanuc_lathe").name(), "Fanuc lathe");
    assert_eq!(builtin("fanuc_lathe").expect("fanuc_lathe").linear_decimals(), 3);
    assert_eq!(builtin("fanuc_lathe").expect("fanuc_lathe").max_line_length(), Some(80));
    assert!(builtin("haas_lathe").expect("haas_lathe").is_lathe());
    assert!(builtin("haas_lathe").expect("haas_lathe").rotary_axes().is_empty());
    assert_eq!(builtin("haas_lathe").expect("haas_lathe").name(), "Haas lathe");
    assert_eq!(builtin("haas_lathe").expect("haas_lathe").linear_decimals(), 3);
    assert_eq!(builtin("haas_lathe").expect("haas_lathe").max_line_length(), Some(80));
    assert!(builtin("grbl_lathe").expect("grbl_lathe").is_lathe());
    assert!(builtin("grbl_lathe").expect("grbl_lathe").rotary_axes().is_empty());
    assert_eq!(builtin("grbl_lathe").expect("grbl_lathe").name(), "grblHAL lathe");
    assert_eq!(builtin("grbl_lathe").expect("grbl_lathe").linear_decimals(), 4);
    assert_eq!(builtin("grbl_lathe").expect("grbl_lathe").max_line_length(), Some(256));
    assert!(!builtin("linuxcnc").expect("linuxcnc").is_lathe());
    assert_eq!(builtin("grbl").expect("grbl").linear_decimals(), 4);
    assert_eq!(builtin("mach3").expect("mach3").linear_decimals(), 4);
    assert_eq!(builtin("mach3").expect("mach3").max_line_length(), Some(256));
    assert_eq!(builtin("fanuc").expect("fanuc").linear_decimals(), 3);
    assert_eq!(builtin("fanuc").expect("fanuc").max_line_length(), Some(80));
    assert_eq!(builtin("haas").expect("haas").linear_decimals(), 3);
    assert_eq!(builtin("haas").expect("haas").max_line_length(), Some(80));
    for id in ["fanuc", "haas", "haas_umc", "haas_umc_tcpc", "fanuc_lathe", "haas_lathe", "generic_lathe_2ch"] {
        assert!(builtin(id).expect(id).decimal_point, "{id}");
    }
    for id in
        ["linuxcnc", "linuxcnc_router", "linuxcnc_5ax", "linuxcnc_5ax_tcp", "grbl", "mach3", "plasma", "grbl_laser", "linuxcnc_lathe", "grbl_lathe"]
    {
        assert!(!builtin(id).expect(id).decimal_point, "{id}");
    }
    assert!(builtin("centroid").is_none());
}

#[test]
fn validation_names_the_field() {
    let mut raw = serde_json::from_str::<serde_json::Value>(include_str!("../posts/linuxcnc.json")).expect("json");
    raw["units"] = serde_json::json!("cm");
    let err = load_post(&raw.to_string()).expect_err("units");
    assert!(err.to_string().contains("units"), "{err}");
    raw["units"] = serde_json::json!("mm");
    raw["nope"] = serde_json::json!(1);
    let err = load_post(&raw.to_string()).expect_err("unknown");
    assert!(err.to_string().contains("nope") || err.to_string().contains("unknown field"), "{err}");
    raw.as_object_mut().expect("object").remove("nope");
    raw["arcs"]["max_sweep_deg"] = serde_json::json!(0);
    let err = load_post(&raw.to_string()).expect_err("sweep");
    assert!(err.to_string().contains("arcs.max_sweep_deg"), "{err}");
    raw["arcs"]["max_sweep_deg"] = serde_json::json!(360);
    raw["header"] = serde_json::json!(["{date}"]);
    let err = load_post(&raw.to_string()).expect_err("date");
    assert!(err.to_string().contains("header"), "{err}");
    assert!(err.to_string().contains("date"), "{err}");
    raw["header"] = serde_json::json!(["{not_a_thing}"]);
    let err = load_post(&raw.to_string()).expect_err("placeholder");
    assert!(err.to_string().contains("header"), "{err}");
    raw["header"] = serde_json::json!(["T{tool}"]);
    let err = load_post(&raw.to_string()).expect_err("tool in header");
    assert!(err.to_string().contains("tool"), "{err}");
    raw["header"] = serde_json::json!(["O{program_number}"]);
    let err = load_post(&raw.to_string()).expect_err("number missing");
    assert!(err.to_string().contains("program_number"), "{err}");
    raw["program_number"] = serde_json::json!("12A");
    let err = load_post(&raw.to_string()).expect_err("number digits");
    assert!(err.to_string().contains("program_number"), "{err}");
    raw["program_number"] = serde_json::json!("0001");
    raw["tool_change"] = serde_json::json!(["T{tool} M6", "G43 H{tool}"]);
    load_post(&raw.to_string()).expect("tool and program number");
}

#[test]
fn linuxcnc_preamble_and_modal_lines() {
    let blocks = vec![
        ClBlock::Motion(ClMotion::Rapid { to: pose(0.0, 0.0, 5.0), feed: None }),
        ClBlock::Motion(ClMotion::Linear { to: pose(10.0, 0.0, 5.0), feed: 250.0, role: MoveRole::Cut, power: None, extrude_mm: None }),
        ClBlock::Motion(ClMotion::Linear { to: pose(12.0, 0.0, 5.0), feed: 250.0, role: MoveRole::Cut, power: None, extrude_mm: None }),
        ClBlock::Event(Event::Dwell { seconds: 0.5 }),
        ClBlock::Event(Event::ProcessOn { process: ProcessKind::Spindle, params: ProcessParams::new() }),
        ClBlock::Event(Event::ProcessOff { process: ProcessKind::Spindle }),
    ];
    let program = program(blocks);
    let text = post_program(&program, &linux(), &options()).expect("post");
    assert!(text.lines().next().unwrap().starts_with("N10 (plate)"), "{text}");
    assert!(text.contains("G21\n") || text.contains("G21 "), "{text}");
    assert!(text.contains("G64 P0.01"), "{text}");
    assert!(text.contains("G40"), "{text}");
    assert!(text.contains("G49"), "{text}");
    assert!(text.contains("\nN") && text.trim_end().ends_with("M2"), "{text}");
    assert!(text.contains("G1 X10.0000 Y0.0000 Z5.0000 F250.0000"), "{text}");
    assert!(text.contains("X12.0000 Y0.0000 Z5.0000\n") || text.contains("X12.0000 Y0.0000 Z5.0000 "), "{text}");
    assert!(!text.contains("G1 X12.0000"), "{text}");
    assert!(text.contains("G4 P0.500"), "{text}");
    assert!(text.lines().any(|line| line.split_whitespace().any(|word| word == "M3")), "{text}");
    assert!(!text.contains("M3 S"), "{text}");
    assert!(text.contains("M5"), "{text}");
    let moves = read_back(&text, &linux()).expect("read");
    compare(&program, &moves, 1e-3, &linux()).expect("compare");
    for line in text.lines() {
        assert!(line.chars().count() <= 256, "{line}");
    }
}

#[test]
fn spindle_speed_is_an_integer() {
    let params = ProcessParams::new().speed(Some(12_000.0)).expect("speed");
    let blocks = vec![
        ClBlock::Motion(ClMotion::Rapid { to: pose(0.0, 0.0, 1.0), feed: None }),
        ClBlock::Event(Event::ProcessOn { process: ProcessKind::Spindle, params }),
        ClBlock::Event(Event::ProcessOff { process: ProcessKind::Spindle }),
    ];
    let text = post_program(&program(blocks), &linux(), &options()).expect("post");
    assert!(text.lines().any(|line| line.split_whitespace().any(|word| word == "S12000")), "{text}");
    assert!(!text.contains("S12000."), "{text}");
}

#[test]
fn grbl_comments_tool_change_and_has_no_line_numbers() {
    let tool = Tool::try_new(4, None, None, None).expect("tool");
    let blocks =
        vec![ClBlock::Motion(ClMotion::Rapid { to: pose(1.0, 2.0, 3.0), feed: None }), ClBlock::Event(Event::ToolChange { tool_id: 4, head: None })];
    let path = path(blocks.clone());
    let program = Program::try_new(None, vec![tool], None, vec![path], Vec::new(), Vec::new(), None).expect("program");
    let post = builtin("grbl").expect("grbl");
    let text = post_program(&program, &post, &options()).expect("post");
    assert!(text.starts_with("G21\n"), "{text}");
    assert!(text.contains("(tool 4)"), "{text}");
    assert!(!text.contains("M6"), "{text}");
    assert!(!text.lines().any(|line| line.starts_with('N')), "{text}");
    assert!(text.trim_end().ends_with("M30"), "{text}");
    assert!(text.contains("X1 Y2 Z3") || text.contains("X1.0 Y2.0 Z3.0") || text.contains("X1.0000"), "{text}");
    let moves = read_back(&text, &post).expect("read");
    compare(&program, &moves, 1e-3, &post).expect("compare");
}

fn word_letters(line: &str) -> Vec<char> {
    line.split_whitespace().filter_map(|word| word.chars().next()).collect()
}

#[test]
fn arc_centre_words_stay_in_plane() {
    let blocks = vec![
        ClBlock::Motion(ClMotion::Rapid { to: pose(10.0, 0.0, 0.0), feed: None }),
        ClBlock::Motion(ClMotion::Arc {
            to: pose(0.0, 10.0, 0.0),
            plane: Plane::Xy,
            center: at(0.0, 0.0, 0.0),
            sense: ArcSense::Ccw,
            feed: 80.0,
            role: MoveRole::Cut,
            power: None,
        }),
        ClBlock::Motion(ClMotion::Helix {
            to: pose(0.0, 10.0, -2.0),
            plane: Plane::Xy,
            center: at(0.0, 0.0, 0.0),
            sense: ArcSense::Ccw,
            sweep: std::f64::consts::TAU,
            feed: 40.0,
            role: MoveRole::Cut,
            power: None,
        }),
    ];
    let text = post_program(&program(blocks), &linux(), &options()).expect("post");
    let xy: Vec<_> = text.lines().filter(|line| line.split_whitespace().any(|word| word == "G2" || word == "G3")).collect();
    assert!(xy.len() >= 2, "{text}");
    for line in &xy {
        let letters = word_letters(line);
        assert!(letters.contains(&'I') && letters.contains(&'J'), "{line}");
        assert!(!letters.contains(&'K'), "{line}");
    }
    let helix = xy.last().copied().expect("helix");
    assert!(helix.contains("Z-2.0000"), "{helix}");

    let zx_blocks = vec![
        ClBlock::Motion(ClMotion::Rapid { to: pose(0.0, 0.0, 1.0), feed: None }),
        ClBlock::Motion(ClMotion::Arc {
            to: pose(1.0, 0.0, 0.0),
            plane: Plane::Zx,
            center: Vec3::ZERO,
            sense: ArcSense::Ccw,
            feed: 30.0,
            role: MoveRole::Cut,
            power: None,
        }),
    ];
    let zx_program = program(zx_blocks);
    let zx = post_program(&zx_program, &linux(), &options()).expect("post");
    let zx_line = zx.lines().find(|line| line.contains("G3")).expect("arc");
    let letters = word_letters(zx_line);
    assert!(letters.contains(&'I') && letters.contains(&'K'), "{zx_line}");
    assert!(!letters.contains(&'J'), "{zx_line}");
    let moves = read_back(&zx, &linux()).expect("read");
    compare(&zx_program, &moves, 1e-3, &linux()).expect("compare");

    let yz_blocks = vec![
        ClBlock::Motion(ClMotion::Rapid { to: pose(0.0, 1.0, 0.0), feed: None }),
        ClBlock::Motion(ClMotion::Arc {
            to: pose(0.0, 0.0, 1.0),
            plane: Plane::Yz,
            center: Vec3::ZERO,
            sense: ArcSense::Ccw,
            feed: 20.0,
            role: MoveRole::Cut,
            power: None,
        }),
    ];
    let yz_program = program(yz_blocks);
    let yz = post_program(&yz_program, &linux(), &options()).expect("post");
    let yz_line = yz.lines().find(|line| line.split_whitespace().any(|word| word == "G3")).expect("arc");
    let letters = word_letters(yz_line);
    assert!(letters.contains(&'J') && letters.contains(&'K'), "{yz_line}");
    assert!(!letters.contains(&'I'), "{yz_line}");
    compare(&yz_program, &read_back(&yz, &linux()).expect("read"), 1e-3, &linux()).expect("compare");
}

fn sequence_numbers(text: &str) -> Vec<u32> {
    text.lines()
        .filter_map(|line| {
            let rest = line.strip_prefix('N')?;
            let token = rest.split_whitespace().next()?;
            token.parse().ok()
        })
        .collect()
}

fn arc_lines(text: &str) -> Vec<&str> {
    text.lines().filter(|line| line.split_whitespace().any(|word| word == "G2" || word == "G3")).collect()
}

#[test]
fn mach3_header_is_unnumbered_and_ends_with_m30() {
    let blocks = vec![
        ClBlock::Motion(ClMotion::Rapid { to: pose(1.0, 2.0, 3.0), feed: None }),
        ClBlock::Event(Event::ToolChange { tool_id: 7, head: None }),
        ClBlock::Event(Event::Dwell { seconds: 0.5 }),
        ClBlock::Event(Event::ProcessOn { process: ProcessKind::Spindle, params: ProcessParams::new() }),
    ];
    let posted = Program::try_new(
        Some("plate".into()),
        vec![Tool::try_new(7, None, None, None).expect("tool")],
        None,
        vec![path(blocks)],
        Vec::new(),
        Vec::new(),
        None,
    )
    .expect("program");
    let post = builtin("mach3").expect("mach3");
    let text = post_program(&posted, &post, &options()).expect("post");
    for code in ["G21", "G90", "G17", "G40", "G49", "G80"] {
        assert!(text.lines().any(|line| line == code), "{code} missing in {text}");
    }
    // Safe tool change: machine-home retract, change, then the length offset for that tool.
    assert!(text.contains("G53 G0 Z0\nT7 M6\nG43 H7\n"), "{text}");
    assert!(text.contains("G4 P0.5"), "{text}");
    assert!(text.lines().any(|line| line == "M3"), "{text}");
    assert!(!text.contains('%'), "{text}");
    assert!(!text.lines().any(|line| line.starts_with('N') || line.starts_with('O')), "{text}");
    assert!(text.trim_end().ends_with("M30"), "{text}");
    let moves = read_back(&text, &post).expect("read");
    compare(&program(vec![ClBlock::Motion(ClMotion::Rapid { to: pose(1.0, 2.0, 3.0), feed: None })]), &moves, 1e-3, &post).expect("compare");
}

#[test]
fn fanuc_splits_full_circles_and_linearises_helices() {
    let params = ProcessParams::new().speed(Some(8_000.0)).expect("speed");
    let blocks = vec![
        ClBlock::Motion(ClMotion::Rapid { to: pose(10.0, 0.0, 0.0), feed: None }),
        ClBlock::Event(Event::ToolChange { tool_id: 2, head: None }),
        ClBlock::Event(Event::Dwell { seconds: 0.25 }),
        ClBlock::Event(Event::ProcessOn { process: ProcessKind::Spindle, params }),
        ClBlock::Motion(ClMotion::Arc {
            to: pose(10.0, 0.0, 0.0),
            plane: Plane::Xy,
            center: Vec3::ZERO,
            sense: ArcSense::Ccw,
            feed: 100.0,
            role: MoveRole::Cut,
            power: None,
        }),
        ClBlock::Motion(ClMotion::Helix {
            to: pose(10.0, 0.0, -1.0),
            plane: Plane::Xy,
            center: Vec3::ZERO,
            sense: ArcSense::Ccw,
            sweep: std::f64::consts::TAU,
            feed: 80.0,
            role: MoveRole::Cut,
            power: None,
        }),
    ];
    let posted = Program::try_new(
        Some("plate".into()),
        vec![Tool::try_new(2, None, None, None).expect("tool")],
        None,
        vec![path(blocks)],
        Vec::new(),
        Vec::new(),
        None,
    )
    .expect("program");
    let post = builtin("fanuc").expect("fanuc");
    let text = post_program(&posted, &post, &options()).expect("post");
    assert!(text.starts_with("%\nO0001\n"), "{text}");
    assert!(text.trim_end().ends_with('%'), "{text}");
    assert!(text.contains("G21 G90 G17 G40 G49 G80"), "{text}");
    assert!(text.contains("T2 M6"), "{text}");
    assert!(text.contains("G43 H2"), "{text}");
    assert!(text.contains("G4 P250"), "{text}");
    assert!(text.contains("M3 S8000"), "{text}");
    assert!(text.contains("M30\n%"), "{text}");
    let numbers = sequence_numbers(&text);
    assert_eq!(numbers.first().copied(), Some(10), "{text}");
    for pair in numbers.windows(2) {
        assert_eq!(pair[1] - pair[0], 10, "{text}");
    }
    assert!(!text.lines().any(|line| line.starts_with('%') && line.contains('N')), "{text}");
    assert!(text.lines().any(|line| line == "O0001"), "{text}");
    let arcs = arc_lines(&text);
    assert_eq!(arcs.len(), 2, "{text}");
    for line in arcs {
        assert!(line.split_whitespace().any(|word| word.starts_with('R') && word != "R"), "{line}");
        assert!(!line.split_whitespace().any(|word| matches!(word.chars().next(), Some('I' | 'J' | 'K'))), "{line}");
    }
    assert!(text.contains("G1 "), "{text}");
    assert!(text.split_whitespace().any(|word| word == "Z-1."), "{text}");
    let moves = read_back(&text, &post).expect("read");
    compare(&posted, &moves, 1e-3, &post).expect("compare");
}

#[test]
fn haas_keeps_ijk_helices_and_five_digit_program_number() {
    let blocks = vec![
        ClBlock::Motion(ClMotion::Rapid { to: pose(10.0, 0.0, 0.0), feed: None }),
        ClBlock::Motion(ClMotion::Arc {
            to: pose(10.0, 0.0, 0.0),
            plane: Plane::Xy,
            center: Vec3::ZERO,
            sense: ArcSense::Cw,
            feed: 50.0,
            role: MoveRole::Cut,
            power: None,
        }),
        ClBlock::Motion(ClMotion::Helix {
            to: pose(10.0, 0.0, -1.0),
            plane: Plane::Xy,
            center: Vec3::ZERO,
            sense: ArcSense::Cw,
            sweep: std::f64::consts::TAU,
            feed: 40.0,
            role: MoveRole::Cut,
            power: None,
        }),
    ];
    let posted = program(blocks);
    let post = builtin("haas").expect("haas");
    let text = post_program(&posted, &post, &options()).expect("post");
    assert!(text.starts_with("%\nO00001\n"), "{text}");
    assert!(text.trim_end().ends_with('%'), "{text}");
    assert!(text.contains("M30\n%"), "{text}");
    let arcs = arc_lines(&text);
    assert_eq!(arcs.len(), 2, "{text}");
    for line in &arcs {
        let letters = word_letters(line);
        assert!(letters.contains(&'I') && letters.contains(&'J'), "{line}");
        assert!(!letters.contains(&'K'), "{line}");
        assert!(!line.split_whitespace().any(|word| word.starts_with('R')), "{line}");
    }
    assert!(arcs[1].split_whitespace().any(|word| word == "Z-1."), "{text}");
    let moves = read_back(&text, &post).expect("read");
    compare(&posted, &moves, 1e-3, &post).expect("compare");
}

/// Fanuc and Haas read a word with no decimal point as least-input increments.
/// `X52.` and `Z0.` and `I0.` stay pointed; `F100` and `P500` do not.
#[test]
fn fanuc_and_haas_keep_a_decimal_point_on_dimensional_words() {
    let blocks = vec![
        ClBlock::Motion(ClMotion::Rapid { to: pose(52.0, 0.0, 5.0), feed: None }),
        ClBlock::Event(Event::Dwell { seconds: 0.5 }),
        ClBlock::Motion(ClMotion::Linear { to: pose(52.0, 0.0, 0.0), feed: 100.0, role: MoveRole::Cut, power: None, extrude_mm: None }),
        ClBlock::Motion(ClMotion::Arc {
            to: pose(47.0, 5.0, 0.0),
            plane: Plane::Xy,
            center: at(52.0, 5.0, 0.0),
            sense: ArcSense::Cw,
            feed: 100.0,
            role: MoveRole::Cut,
            power: None,
        }),
    ];
    let posted = program(blocks);

    let fanuc = builtin("fanuc").expect("fanuc");
    let fanuc_text = post_program(&posted, &fanuc, &options()).expect("fanuc");
    assert_pointed_axes(&fanuc_text);
    assert!(has_word(&fanuc_text, "R5."), "{fanuc_text}");
    assert!(!has_word(&fanuc_text, "R5"), "{fanuc_text}");
    compare(&posted, &read_back(&fanuc_text, &fanuc).expect("read"), 1e-3, &fanuc).expect("fanuc compare");

    let mut raw = serde_json::from_str::<serde_json::Value>(include_str!("../posts/fanuc.json")).expect("json");
    raw["arcs"]["mode"] = serde_json::json!("ijk");
    let fanuc_ijk = load_post(&raw.to_string()).expect("fanuc ijk");
    let ijk_text = post_program(&posted, &fanuc_ijk, &options()).expect("ijk");
    assert_pointed_axes(&ijk_text);
    assert!(has_word(&ijk_text, "I0."), "{ijk_text}");
    assert!(!has_word(&ijk_text, "I0"), "{ijk_text}");
    compare(&posted, &read_back(&ijk_text, &fanuc_ijk).expect("read"), 1e-3, &fanuc_ijk).expect("ijk compare");

    let haas = builtin("haas").expect("haas");
    let haas_text = post_program(&posted, &haas, &options()).expect("haas");
    assert_pointed_axes(&haas_text);
    assert!(has_word(&haas_text, "I0."), "{haas_text}");
    assert!(!has_word(&haas_text, "I0"), "{haas_text}");
    compare(&posted, &read_back(&haas_text, &haas).expect("read"), 1e-3, &haas).expect("haas compare");

    let parsed = read_back("G0 X52. Y0. Z0.\nG0 X0.\n", &fanuc).expect("trailing point");
    match parsed.first() {
        Some(crate::ReadMove::Rapid { end, .. }) => {
            assert_eq!(end[0], 52.0);
            assert_eq!(end[1], 0.0);
            assert_eq!(end[2], 0.0);
        }
        other => panic!("expected a rapid, got {other:?}"),
    }
    match parsed.get(1) {
        Some(crate::ReadMove::Rapid { end, .. }) => assert_eq!(end[0], 0.0),
        other => panic!("expected a second rapid, got {other:?}"),
    }
}

fn assert_pointed_axes(text: &str) {
    assert!(has_word(text, "X52."), "{text}");
    assert!(has_word(text, "Z0."), "{text}");
    assert!(has_word(text, "F100"), "{text}");
    assert!(has_word(text, "P500"), "{text}");
    assert!(!has_word(text, "X52"), "{text}");
    assert!(!has_word(text, "Z0"), "{text}");
    assert!(!has_word(text, "F100."), "{text}");
    assert!(!has_word(text, "P500."), "{text}");
}

fn round_trip(post_json: &str, blocks: Vec<ClBlock>, tol: f64) {
    let post = load_post(post_json).expect("post");
    let program = program(blocks);
    let text = post_program(&program, &post, &options()).expect("post");
    let moves = read_back(&text, &post).expect("read");
    compare(&program, &moves, tol, &post).expect("compare");
}

#[test]
fn ijk_arc_helix_and_full_circle_round_trip() {
    let blocks = vec![
        ClBlock::Motion(ClMotion::Rapid { to: pose(10.0, 0.0, 0.0), feed: None }),
        ClBlock::Motion(ClMotion::Arc {
            to: pose(0.0, 10.0, 0.0),
            plane: Plane::Xy,
            center: at(0.0, 0.0, 0.0),
            sense: ArcSense::Ccw,
            feed: 80.0,
            role: MoveRole::Cut,
            power: None,
        }),
        ClBlock::Motion(ClMotion::Arc {
            to: pose(0.0, 10.0, 0.0),
            plane: Plane::Xy,
            center: at(0.0, 0.0, 0.0),
            sense: ArcSense::Cw,
            feed: 80.0,
            role: MoveRole::Cut,
            power: None,
        }),
        ClBlock::Motion(ClMotion::Helix {
            to: pose(0.0, 10.0, -2.0),
            plane: Plane::Xy,
            center: at(0.0, 0.0, 0.0),
            sense: ArcSense::Ccw,
            sweep: std::f64::consts::TAU * 2.0,
            feed: 40.0,
            role: MoveRole::Cut,
            power: None,
        }),
    ];
    round_trip(include_str!("../posts/linuxcnc.json"), blocks, 1e-3);
}

#[test]
fn zx_arc_and_r_mode_and_lines_round_trip() {
    let blocks = vec![
        ClBlock::Motion(ClMotion::Rapid { to: pose(0.0, 0.0, 1.0), feed: None }),
        ClBlock::Motion(ClMotion::Arc {
            to: pose(1.0, 0.0, 0.0),
            plane: Plane::Zx,
            center: Vec3::ZERO,
            sense: ArcSense::Ccw,
            feed: 30.0,
            role: MoveRole::Cut,
            power: None,
        }),
    ];
    round_trip(include_str!("../posts/grbl.json"), blocks, 1e-3);

    let mut raw = serde_json::from_str::<serde_json::Value>(include_str!("../posts/grbl.json")).expect("json");
    raw["arcs"]["mode"] = serde_json::json!("r");
    raw["arcs"]["max_sweep_deg"] = serde_json::json!(180);
    let r_blocks = vec![
        ClBlock::Motion(ClMotion::Rapid { to: pose(1.0, 0.0, 0.0), feed: None }),
        ClBlock::Motion(ClMotion::Arc {
            to: pose(0.0, -1.0, 0.0),
            plane: Plane::Xy,
            center: Vec3::ZERO,
            sense: ArcSense::Ccw,
            feed: 20.0,
            role: MoveRole::Cut,
            power: None,
        }),
    ];
    round_trip(&raw.to_string(), r_blocks, 1e-3);

    raw["arcs"]["mode"] = serde_json::json!("lines");
    raw["arcs"]["helix"] = serde_json::json!(false);
    let line_blocks = vec![
        ClBlock::Motion(ClMotion::Rapid { to: pose(10.0, 0.0, 0.0), feed: None }),
        ClBlock::Motion(ClMotion::Arc {
            to: pose(-10.0, 0.0, 0.0),
            plane: Plane::Xy,
            center: Vec3::ZERO,
            sense: ArcSense::Ccw,
            feed: 20.0,
            role: MoveRole::Cut,
            power: None,
        }),
        ClBlock::Motion(ClMotion::Helix {
            to: pose(-10.0, 0.0, -1.0),
            plane: Plane::Xy,
            center: Vec3::ZERO,
            sense: ArcSense::Cw,
            sweep: std::f64::consts::TAU,
            feed: 15.0,
            role: MoveRole::Cut,
            power: None,
        }),
    ];
    round_trip(&raw.to_string(), line_blocks, 1e-3);
}

#[test]
fn channel_programs_are_rejected() {
    let program: Program =
        serde_json::from_str(r#"{"tools":[],"toolpaths":[],"channel_programs":[{"channel":0,"blocks":[]}],"syncs":[]}"#).expect("json");
    let err = post_program(&program, &linux(), &options()).expect_err("channel");
    assert!(err.to_string().contains("not supported"), "{err}");
}

#[test]
fn controller_compensation_is_rejected_without_cutter_comp() {
    let blocks = vec![ClBlock::Motion(ClMotion::Rapid { to: pose(0.0, 0.0, 0.0), feed: None })];
    let path = ClPath::try_new(
        None,
        None,
        CompensationMode::ControllerLeft,
        Feeds::try_new(10.0, None, None, None, None).expect("feeds"),
        None,
        Vec::new(),
        blocks,
    )
    .expect("path");
    let program = Program::try_new(None, Vec::new(), None, vec![path], Vec::new(), Vec::new(), None).expect("program");
    let err = post_program(&program, &builtin("grbl").expect("grbl"), &options()).expect_err("comp");
    assert!(err.to_string().contains("controller left compensation is not supported"), "{err}");
}

fn spindle_speed(speed: f64) -> ProcessParams {
    ProcessParams::new().speed(Some(speed)).expect("speed")
}

/// One spindle start, two cuts, rapids between them, and a stop after the last retract.
fn held_spindle() -> Program {
    program(vec![
        ClBlock::Motion(ClMotion::Rapid { to: pose(0.0, 0.0, 5.0), feed: None }),
        ClBlock::Event(Event::ProcessOn { process: ProcessKind::Spindle, params: spindle_speed(12_000.0) }),
        ClBlock::Event(Event::Dwell { seconds: 0.5 }),
        ClBlock::Motion(ClMotion::Linear { to: pose(10.0, 0.0, 0.0), feed: 1000.0, role: MoveRole::Cut, power: None, extrude_mm: None }),
        ClBlock::Motion(ClMotion::Rapid { to: pose(10.0, 0.0, 5.0), feed: None }),
        ClBlock::Motion(ClMotion::Rapid { to: pose(30.0, 0.0, 5.0), feed: None }),
        ClBlock::Motion(ClMotion::Linear { to: pose(40.0, 0.0, 0.0), feed: 1000.0, role: MoveRole::Cut, power: None, extrude_mm: None }),
        ClBlock::Motion(ClMotion::Rapid { to: pose(40.0, 0.0, 5.0), feed: None }),
        ClBlock::Event(Event::ProcessOff { process: ProcessKind::Spindle }),
        ClBlock::Event(Event::Dwell { seconds: 0.25 }),
    ])
}

fn word_code(word: &str, letter: char) -> Option<f64> {
    let rest = word.strip_prefix(letter)?;
    if rest.is_empty() { None } else { rest.parse().ok() }
}

/// `G0` / `feed` / `on` / `off` in write order. A modal axis line keeps the previous motion.
fn motion_marks(text: &str) -> Vec<&'static str> {
    let mut motion: Option<u8> = None;
    let mut marks = Vec::new();
    for line in text.lines() {
        let stripped = without_comments(line);
        let words: Vec<&str> =
            stripped.split_whitespace().filter(|word| !(word.starts_with('N') && word[1..].chars().all(|ch| ch.is_ascii_digit()))).collect();
        if words.is_empty() {
            continue;
        }
        if let Some(code) = words.iter().find_map(|word| word_code(word, 'M'))
            && code.fract() == 0.0
        {
            let m = code as u16;
            let spindle = words.iter().find_map(|word| word_code(word, 'S'));
            if m == 5 {
                marks.push("off");
            } else if m == 3 || (m == 4 && spindle != Some(0.0)) {
                marks.push("on");
            }
        }
        if let Some(code) = words.iter().find_map(|word| word_code(word, 'G'))
            && code.fract() == 0.0
            && (0.0..4.0).contains(&code)
        {
            motion = Some(code as u8);
        }
        let moved = words.iter().any(|word| matches!(word.chars().next(), Some('X' | 'Y' | 'Z')));
        if moved {
            match motion {
                Some(0) => marks.push("G0"),
                Some(1..=3) => marks.push("feed"),
                _ => {}
            }
        }
    }
    marks
}

fn assert_dark_travel(marks: &[&str], text: &str) {
    let mut lit = false;
    let mut ons = 0usize;
    let mut offs = 0usize;
    let mut cuts = 0usize;
    let mut travels = 0usize;
    let mut pending = false;
    for mark in marks {
        match *mark {
            "on" => {
                lit = true;
                ons += 1;
            }
            "off" => {
                assert!(lit, "process-off while already off\n{text}");
                lit = false;
                offs += 1;
            }
            "G0" => {
                assert!(!lit, "rapid while the process is on\n{text}");
                if cuts > 0 {
                    pending = true;
                }
            }
            "feed" => {
                assert!(lit, "feed while the process is off\n{text}");
                if pending {
                    travels += 1;
                    pending = false;
                }
                cuts += 1;
            }
            _ => {}
        }
    }
    assert!(ons >= 2 && offs == ons && travels >= 1, "ons {ons} offs {offs} travels {travels} marks {marks:?}\n{text}");
}

fn count_word(text: &str, word: &str) -> usize {
    text.lines().map(|line| without_comments(line).split_whitespace().filter(|token| *token == word).count()).sum()
}

fn without_comments(line: &str) -> String {
    let mut out = String::new();
    let mut chars = line.chars();
    while let Some(ch) = chars.next() {
        if ch == '(' {
            for inner in chars.by_ref() {
                if inner == ')' {
                    break;
                }
            }
            continue;
        }
        if ch == ';' {
            break;
        }
        out.push(ch);
    }
    out
}

fn assert_no_z_word(text: &str) {
    for line in text.lines() {
        for word in without_comments(line).split_whitespace() {
            assert!(!word.starts_with('Z'), "unexpected Z word in {line}");
        }
    }
}

fn torch_params(power: Option<f64>) -> ProcessParams {
    ProcessParams::new().power(power).expect("power").pierce_delay(0.5, true).expect("pierce").post_delay(0.25, false).expect("post")
}

fn torch_cut(power: Option<f64>) -> Program {
    let blocks = vec![
        ClBlock::Motion(ClMotion::Rapid { to: pose(10.0, 10.0, 8.0), feed: None }),
        ClBlock::Motion(ClMotion::Rapid { to: pose(10.0, 10.0, 3.0), feed: None }),
        ClBlock::Event(Event::ProcessOn { process: ProcessKind::Torch, params: torch_params(power) }),
        ClBlock::Event(Event::Dwell { seconds: 0.5 }),
        ClBlock::Motion(ClMotion::Linear { to: pose(10.0, 10.0, 1.2), feed: 300.0, role: MoveRole::Plunge, power: None, extrude_mm: None }),
        ClBlock::Motion(ClMotion::Linear { to: pose(40.0, 10.0, 1.2), feed: 1200.0, role: MoveRole::Cut, power: None, extrude_mm: None }),
        ClBlock::Motion(ClMotion::Arc {
            to: pose(50.0, 20.0, 1.2),
            plane: Plane::Xy,
            center: at(40.0, 20.0, 1.2),
            sense: ArcSense::Ccw,
            feed: 1200.0,
            role: MoveRole::Cut,
            power: None,
        }),
        ClBlock::Event(Event::ProcessOff { process: ProcessKind::Torch }),
        ClBlock::Event(Event::Dwell { seconds: 0.25 }),
        ClBlock::Motion(ClMotion::Rapid { to: pose(50.0, 20.0, 8.0), feed: None }),
    ];
    program(blocks)
}

fn g_word(letter: char, value: f64, decimals: u8, trailing_zeros: bool, decimal_point: bool) -> String {
    format!("{letter}{}", crate::fmt::format_dim(value, decimals, trailing_zeros, decimal_point).expect("number"))
}

fn has_word(text: &str, word: &str) -> bool {
    text.split_whitespace().any(|token| token == word)
}

fn line_with_word(text: &str, word: &str) -> usize {
    text.lines()
        .position(|line| without_comments(line).split_whitespace().any(|token| token == word))
        .unwrap_or_else(|| panic!("missing {word} in {text}"))
}

fn line_with_words(text: &str, words: &[&str]) -> usize {
    text.lines()
        .position(|line| {
            let stripped = without_comments(line);
            words.iter().all(|word| stripped.split_whitespace().any(|token| token == *word))
        })
        .unwrap_or_else(|| panic!("missing {words:?} in {text}"))
}

#[test]
fn cutting_fields_are_validated() {
    let mut raw = serde_json::from_str::<serde_json::Value>(include_str!("../posts/grbl.json")).expect("json");
    raw["z_mode"] = serde_json::json!("float");
    let err = load_post(&raw.to_string()).expect_err("z");
    assert!(err.to_string().contains("z_mode"), "{err}");
    raw["z_mode"] = serde_json::json!("drop");
    raw["power_scale"] = serde_json::json!(-1.0);
    let err = load_post(&raw.to_string()).expect_err("scale");
    assert!(err.to_string().contains("power_scale"), "{err}");
    raw["power_scale"] = serde_json::json!(1.0e12);
    let err = load_post(&raw.to_string()).expect_err("scale range");
    assert!(err.to_string().contains("power_scale"), "{err}");
    raw["power_scale"] = serde_json::json!(1000);
    raw["process_feeds"] = serde_json::json!({"rapid_z": false, "plunge": 1});
    let err = load_post(&raw.to_string()).expect_err("feeds");
    assert!(err.to_string().contains("plunge") || err.to_string().contains("unknown"), "{err}");
    raw["process_feeds"] = serde_json::json!({});
    let err = load_post(&raw.to_string()).expect_err("rapid_z");
    assert!(err.to_string().contains("rapid_z"), "{err}");
    raw["process_feeds"] = serde_json::json!({"rapid_z": false});
    raw["thc"] = serde_json::json!({"on": ["T{tool}"], "off": []});
    let err = load_post(&raw.to_string()).expect_err("thc");
    assert!(err.to_string().contains("thc.on"), "{err}");
    raw["thc"] = serde_json::json!({"on": [], "off": []});
    let post = load_post(&raw.to_string()).expect("cutting fields");
    assert!(post.drop_z());
    assert!(!post.process_feeds.rapid_z);
    assert_eq!(post.power_scale, Some(1000.0));
    assert_eq!(post.process_cycle, "hold");
    raw["process_cycle"] = serde_json::json!("always");
    let err = load_post(&raw.to_string()).expect_err("cycle");
    assert!(err.to_string().contains("process_cycle"), "{err}");
    assert!(err.to_string().contains("per_cut"), "{err}");
}

#[test]
fn plasma_fires_the_torch_and_linearises_helices() {
    let post = builtin("plasma").expect("plasma");
    let text = post_program(&torch_cut(Some(0.8)), &post, &options()).expect("post");
    for code in ["G21", "G90", "G17", "G40", "G49", "G64 P0.05"] {
        assert!(text.contains(code), "{code} missing in {text}");
    }
    assert!(text.contains("M3 S1"), "{text}");
    assert!(!text.contains("S0.8") && !text.contains("S800"), "{text}");
    assert!(text.contains("G4 P0.500"), "{text}");
    assert!(text.contains("G4 P0.250"), "{text}");
    assert!(text.trim_end().ends_with("M2"), "{text}");
    let pierce = line_with_words(&text, &["G4", "P0.500"]);
    let cut = line_with_word(&text, "G1");
    let off = line_with_word(&text, "M5");
    let posted = line_with_words(&text, &["G4", "P0.250"]);
    assert!(line_with_word(&text, "S1") < pierce && pierce < cut && cut < off && off < posted, "{text}");
    let moves = read_back(&text, &post).expect("read");
    compare(&torch_cut(Some(0.8)), &moves, 1e-3, &post).expect("compare");

    let helix = program(vec![
        ClBlock::Motion(ClMotion::Rapid { to: pose(10.0, 0.0, 0.0), feed: None }),
        ClBlock::Motion(ClMotion::Helix {
            to: pose(10.0, 0.0, -1.0),
            plane: Plane::Xy,
            center: Vec3::ZERO,
            sense: ArcSense::Ccw,
            sweep: std::f64::consts::TAU,
            feed: 80.0,
            role: MoveRole::Cut,
            power: None,
        }),
    ]);
    let helix_text = post_program(&helix, &post, &options()).expect("helix");
    assert!(arc_lines(&helix_text).is_empty(), "{helix_text}");
    assert!(helix_text.contains("G1 "), "{helix_text}");
    assert!(helix_text.contains("Z-1.0000"), "{helix_text}");
    compare(&helix, &read_back(&helix_text, &post).expect("read"), 1e-3, &post).expect("compare");

    let arc = text.lines().find(|line| line.split_whitespace().any(|word| word == "G3")).expect("arc");
    let letters = word_letters(arc);
    assert!(letters.contains(&'I') && letters.contains(&'J'), "{arc}");
    assert!(!letters.contains(&'K'), "{arc}");
}

#[test]
fn grbl_laser_drops_z_and_scales_power() {
    let post = builtin("grbl_laser").expect("grbl_laser");
    assert_eq!(post.power_scale, Some(1000.0));
    assert!(post.drop_z());
    assert!(!post.process_feeds.rapid_z);
    let text = post_program(&torch_cut(Some(0.8)), &post, &options()).expect("post");
    assert!(text.lines().take(5).any(|line| line == "G21"), "{text}");
    assert!(text.lines().any(|line| line == "G90"), "{text}");
    assert!(text.lines().any(|line| line == "G17"), "{text}");
    assert!(text.lines().any(|line| line == "M4 S0"), "{text}");
    assert!(text.contains("M4 S800"), "{text}");
    assert!(!text.contains("power missing"), "{text}");
    assert!(text.trim_end().ends_with("M30"), "{text}");
    assert_no_z_word(&text);
    let rapids = text.lines().filter(|line| without_comments(line).split_whitespace().any(|word| word == "G0")).count();
    assert_eq!(rapids, 1, "Z-only rapids stay in the file:\n{text}");
    compare(&torch_cut(Some(0.8)), &read_back(&text, &post).expect("read"), 1e-3, &post).expect("compare");

    let missing = post_program(&torch_cut(None), &post, &options()).expect("missing power defaults to S0");
    assert!(missing.contains("power was not set, using S0"), "{missing}");
    assert!(missing.contains("M4 S0"), "{missing}");
    assert!(!missing.contains("S1000"), "{missing}");
    audit(&missing, &post).unwrap_or_else(|err| panic!("{err}\n{missing}"));

    let zero = ProcessParams::new().power(Some(0.0)).expect("zero");
    let off = program(vec![
        ClBlock::Motion(ClMotion::Rapid { to: pose(1.0, 2.0, 3.0), feed: None }),
        ClBlock::Event(Event::ProcessOn { process: ProcessKind::Laser, params: zero }),
        ClBlock::Motion(ClMotion::Linear { to: pose(4.0, 2.0, 0.0), feed: 100.0, role: MoveRole::Cut, power: None, extrude_mm: None }),
        ClBlock::Event(Event::ProcessOff { process: ProcessKind::Laser }),
    ]);
    let zero_text = post_program(&off, &post, &options()).expect("zero");
    assert!(zero_text.contains("M4 S0\n"), "{zero_text}");
    assert!(!zero_text.contains("power missing"), "{zero_text}");
    assert_no_z_word(&zero_text);
    let half = ProcessParams::new().power(Some(0.5)).expect("half");
    let half_program = program(vec![
        ClBlock::Motion(ClMotion::Rapid { to: pose(0.0, 0.0, 1.0), feed: None }),
        ClBlock::Event(Event::ProcessOn { process: ProcessKind::Laser, params: half }),
        ClBlock::Event(Event::ProcessOff { process: ProcessKind::Laser }),
    ]);
    let half_text = post_program(&half_program, &post, &options()).expect("half");
    assert!(half_text.contains("M4 S500"), "{half_text}");
    assert!(!half_text.contains("power missing"), "{half_text}");
}

#[test]
fn grbl_laser_rejects_an_arc_that_needs_z() {
    let post = builtin("grbl_laser").expect("grbl_laser");
    let zx = program(vec![
        ClBlock::Motion(ClMotion::Rapid { to: pose(0.0, 0.0, 1.0), feed: None }),
        ClBlock::Motion(ClMotion::Arc {
            to: pose(1.0, 0.0, 0.0),
            plane: Plane::Zx,
            center: Vec3::ZERO,
            sense: ArcSense::Ccw,
            feed: 100.0,
            role: MoveRole::Cut,
            power: None,
        }),
    ]);
    let err = post_program(&zx, &post, &options()).expect_err("zx");
    assert!(err.to_string().contains("z_mode drop"), "{err}");
    let xy = program(vec![
        ClBlock::Motion(ClMotion::Rapid { to: pose(0.0, 0.0, 1.0), feed: None }),
        ClBlock::Motion(ClMotion::Arc {
            to: pose(1.0, 1.0, 1.0),
            plane: Plane::Xy,
            center: Vec3::new(0.0, 1.0, 1.0).expect("center"),
            sense: ArcSense::Ccw,
            feed: 100.0,
            role: MoveRole::Cut,
            power: None,
        }),
    ]);
    let text = post_program(&xy, &post, &options()).expect("xy");
    assert!(text.contains("G3") || text.contains("G2"), "{text}");
    assert_no_z_word(&text);
}

#[test]
fn thc_lines_follow_the_pierce_dwell() {
    let mut raw = serde_json::from_str::<serde_json::Value>(include_str!("../posts/plasma.json")).expect("json");
    raw["thc"] = serde_json::json!({"on": ["(THC ON)"], "off": ["(THC OFF)"]});
    let post = load_post(&raw.to_string()).expect("post");
    let text = post_program(&torch_cut(Some(0.8)), &post, &options()).expect("post");
    let pierce = line_with_words(&text, &["G4", "P0.500"]);
    let on = text.lines().position(|line| line.contains("THC ON")).expect("thc on");
    let cut = line_with_word(&text, "G1");
    let off = text.lines().position(|line| line.contains("THC OFF")).expect("thc off");
    let torch_off = line_with_word(&text, "M5");
    assert!(pierce + 1 == on && on < cut && cut < off && off + 1 == torch_off, "{text}");
    compare(&torch_cut(Some(0.8)), &read_back(&text, &post).expect("read"), 1e-3, &post).expect("compare");

    let bare = program(vec![
        ClBlock::Motion(ClMotion::Rapid { to: pose(0.0, 0.0, 1.0), feed: None }),
        ClBlock::Event(Event::ProcessOn { process: ProcessKind::Torch, params: ProcessParams::new() }),
        ClBlock::Motion(ClMotion::Linear { to: pose(5.0, 0.0, 1.0), feed: 100.0, role: MoveRole::Cut, power: None, extrude_mm: None }),
        ClBlock::Event(Event::ProcessOff { process: ProcessKind::Torch }),
    ]);
    let bare_text = post_program(&bare, &post, &options()).expect("bare");
    assert!(!bare_text.contains("THC"), "{bare_text}");

    let dwell_first = program(vec![
        ClBlock::Motion(ClMotion::Rapid { to: pose(0.0, 0.0, 1.0), feed: None }),
        ClBlock::Event(Event::Dwell { seconds: 0.2 }),
        ClBlock::Event(Event::ProcessOn { process: ProcessKind::Torch, params: ProcessParams::new() }),
        ClBlock::Motion(ClMotion::Linear { to: pose(5.0, 0.0, 1.0), feed: 100.0, role: MoveRole::Cut, power: None, extrude_mm: None }),
        ClBlock::Event(Event::ProcessOff { process: ProcessKind::Torch }),
    ]);
    let dwell_first_text = post_program(&dwell_first, &post, &options()).expect("dwell first");
    assert!(!dwell_first_text.contains("THC"), "{dwell_first_text}");

    let open = program(vec![
        ClBlock::Motion(ClMotion::Rapid { to: pose(0.0, 0.0, 2.0), feed: None }),
        ClBlock::Event(Event::ProcessOn { process: ProcessKind::Torch, params: torch_params(Some(1.0)) }),
        ClBlock::Event(Event::Dwell { seconds: 0.5 }),
        ClBlock::Motion(ClMotion::Linear { to: pose(3.0, 0.0, 2.0), feed: 100.0, role: MoveRole::Cut, power: None, extrude_mm: None }),
    ]);
    let open_text = post_program(&open, &post, &options()).expect("open");
    let on = open_text.lines().position(|line| line.contains("THC ON")).expect("thc on");
    let off = open_text.lines().position(|line| line.contains("THC OFF")).expect("thc off");
    let end_off = line_with_word(&open_text, "M5");
    assert!(line_with_word(&open_text, "G4") < on && on < line_with_word(&open_text, "G1") && off + 1 == end_off, "{open_text}");
    assert!(open_text.trim_end().ends_with("M2"), "{open_text}");
}

#[test]
fn per_cut_turns_a_held_spindle_off_before_each_rapid() {
    let program = held_spindle();
    let plasma = builtin("plasma").expect("plasma");
    let text = post_program(&program, &plasma, &options()).expect("plasma");
    let marks = motion_marks(&text);
    assert_dark_travel(&marks, &text);
    assert_eq!(count_word(&text, "G4"), 2, "pierce dwell only on the cut that has one\n{text}");
    assert!(text.contains("M3 S12000"), "{text}");
    assert!(!text.contains("M3 S12000\nM3"), "no doubled start\n{text}");
    let off_at = marks.iter().rposition(|mark| *mark == "off").expect("off");
    let rapid_at = marks.iter().rposition(|mark| *mark == "G0").expect("rapid");
    assert!(off_at < rapid_at, "stop stays before the retract\n{marks:?}\n{text}");
    compare(&program, &read_back(&text, &plasma).expect("read"), 1e-3, &plasma).expect("compare");

    let laser = builtin("grbl_laser").expect("grbl_laser");
    let laser_text = post_program(&program, &laser, &options()).expect("laser defaults to S0");
    assert!(laser_text.contains("power was not set, using S0"), "{laser_text}");
    assert!(laser_text.contains("M4 S0"), "{laser_text}");
    assert!(!laser_text.contains("S1000"), "{laser_text}");
    audit(&laser_text, &laser).unwrap_or_else(|err| panic!("{err}\n{laser_text}"));

    let mut raw = serde_json::from_str::<serde_json::Value>(include_str!("../posts/plasma.json")).expect("json");
    raw["thc"] = serde_json::json!({"on": ["(THC ON)"], "off": ["(THC OFF)"]});
    let thc = load_post(&raw.to_string()).expect("thc");
    let thc_text = post_program(&program, &thc, &options()).expect("thc post");
    assert_eq!(thc_text.matches("THC ON").count(), 1, "{thc_text}");
    assert_eq!(thc_text.matches("THC OFF").count(), 1, "{thc_text}");
    let thc_off = thc_text.lines().position(|line| line.contains("THC OFF")).expect("thc off");
    let first_stop = thc_text.lines().position(|line| without_comments(line).split_whitespace().any(|word| word == "M5")).expect("m5");
    assert_eq!(thc_off + 1, first_stop, "{thc_text}");

    let mill = post_program(&program, &linux(), &options()).expect("linuxcnc");
    let mill_marks = motion_marks(&mill);
    assert_eq!(mill_marks.iter().filter(|mark| **mark == "on").count(), 1, "{mill}");
    assert_eq!(mill_marks.iter().filter(|mark| **mark == "off").count(), 1, "{mill}");
    let mill_off = mill_marks.iter().rposition(|mark| *mark == "off").expect("off");
    let mill_rapid = mill_marks.iter().rposition(|mark| *mark == "G0").expect("rapid");
    assert!(mill_off > mill_rapid, "mill stop follows the retract\n{mill_marks:?}\n{mill}");
}

#[test]
fn hold_skips_a_repeated_spindle_on_and_per_cut_writes_it() {
    let params = spindle_speed(12_000.0);
    let blocks = vec![
        ClBlock::Event(Event::ProcessOn { process: ProcessKind::Spindle, params: params.clone() }),
        ClBlock::Motion(ClMotion::Linear { to: pose(1.0, 0.0, 0.0), feed: 100.0, role: MoveRole::Cut, power: None, extrude_mm: None }),
        ClBlock::Event(Event::ProcessOn { process: ProcessKind::Spindle, params }),
        ClBlock::Motion(ClMotion::Linear { to: pose(2.0, 0.0, 0.0), feed: 100.0, role: MoveRole::Cut, power: None, extrude_mm: None }),
        ClBlock::Event(Event::ProcessOff { process: ProcessKind::Spindle }),
    ];
    let program = program(blocks);
    let mill = post_program(&program, &linux(), &options()).expect("linuxcnc");
    assert_eq!(count_word(&mill, "M3"), 1, "{mill}");
    assert_eq!(count_word(&mill, "M5"), 1, "{mill}");
    let plasma = post_program(&program, &builtin("plasma").expect("plasma"), &options()).expect("plasma");
    assert_eq!(count_word(&plasma, "M3"), 2, "{plasma}");
    assert_eq!(count_word(&plasma, "M5"), 1, "{plasma}");
}

#[test]
fn rapid_z_false_drops_only_z_rapids() {
    let mut raw = serde_json::from_str::<serde_json::Value>(include_str!("../posts/linuxcnc.json")).expect("json");
    raw["process_feeds"] = serde_json::json!({"rapid_z": false});
    let post = load_post(&raw.to_string()).expect("post");
    let blocks = vec![
        ClBlock::Motion(ClMotion::Rapid { to: pose(0.0, 0.0, 5.0), feed: None }),
        ClBlock::Motion(ClMotion::Rapid { to: pose(0.0, 0.0, 1.0), feed: None }),
        ClBlock::Motion(ClMotion::Linear { to: pose(10.0, 0.0, 1.0), feed: 200.0, role: MoveRole::Cut, power: None, extrude_mm: None }),
        ClBlock::Motion(ClMotion::Linear { to: pose(10.0, 0.0, 0.0), feed: 50.0, role: MoveRole::Plunge, power: None, extrude_mm: None }),
    ];
    let posted = program(blocks);
    let text = post_program(&posted, &post, &options()).expect("post");
    assert!(text.contains("Z5.0000"), "{text}");
    assert!(text.contains("Z1.0000"), "{text}");
    assert!(text.contains("Z0.0000"), "{text}");
    let z_only = text.lines().filter(|line| without_comments(line).contains("X0.0000 Y0.0000 Z1.0000")).count();
    assert_eq!(z_only, 0, "{text}");
    compare(&posted, &read_back(&text, &post).expect("read"), 1e-3, &post).expect("compare");
}

/// Rapid at 0°, then a 50 mm feed to 90° (F = 100/50 = 2), then a feed that keeps 90°.
fn angled_travel() -> Program {
    let setup = a_setup();
    let blocks = vec![
        ClBlock::Motion(ClMotion::Rapid { to: turned(setup, 0.0, 0.0, 5.0, 0.0), feed: None }),
        ClBlock::Motion(ClMotion::Linear {
            to: turned(setup, 50.0, 0.0, 5.0, 90.0),
            feed: 100.0,
            role: MoveRole::Cut,
            power: None,
            extrude_mm: None,
        }),
        ClBlock::Motion(ClMotion::Linear {
            to: turned(setup, 60.0, 0.0, 5.0, 90.0),
            feed: 100.0,
            role: MoveRole::Cut,
            power: None,
            extrude_mm: None,
        }),
    ];
    with_rotary(setup, blocks)
}

#[test]
fn rotary_feed_modes_write_the_documented_f_word() {
    let program = angled_travel();
    for mode in ["inverse_time", "degrees_per_minute", "surface"] {
        let post = post_with_mode(mode);
        let text = post_program(&program, &post, &options()).unwrap_or_else(|err| panic!("{mode}: {err}"));
        if mode == "inverse_time" {
            let on = line_with_word(&text, "G93");
            let rotating = line_with_words(&text, &["A90.000", "F2.0000"]);
            let off = line_with_word(&text, "G94");
            let held = line_with_words(&text, &["A90.000", "F100.0000"]);
            assert!(on < rotating && rotating < off && off < held, "{mode}: {text}");
            assert!(text.contains("X50.0000 Y-5.0000 Z0.0000"), "{text}");
        } else {
            assert!(!text.contains("G93") && !text.contains("G94"), "{mode}: {text}");
            assert!(text.contains("F100.0000"), "{mode}: {text}");
            assert!(!text.contains("F2.0000"), "{mode}: {text}");
        }
        compare(&program, &read_back(&text, &post).expect("read"), 1e-3, &post).unwrap_or_else(|err| panic!("{mode}: {err}"));
    }
}

/// Mach3 keeps the IR feed. Fanuc and Haas switch to inverse time with G93 and back with G94.
#[test]
fn mach3_fanuc_and_haas_write_their_rotary_feed_modes() {
    let program = angled_travel();
    let mach3 = builtin("mach3").expect("mach3");
    let mach3_rotary = mach3.rotary.as_ref().expect("mach3 rotary");
    assert_eq!(mach3_rotary.feed_mode, "degrees_per_minute");
    assert!(mach3_rotary.inverse_time_on.is_none() && mach3_rotary.inverse_time_off.is_none());
    let mach3_text = post_program(&program, &mach3, &options()).expect("mach3");
    assert!(!mach3_text.contains("G93") && !mach3_text.contains("G94"), "{mach3_text}");
    assert!(mach3_text.split_whitespace().any(|word| word == "F100"), "{mach3_text}");
    assert!(!mach3_text.split_whitespace().any(|word| word == "F2" || word.starts_with("F2.")), "{mach3_text}");
    assert!(has_word(&mach3_text, "A90"), "{mach3_text}");
    assert!(!has_word(&mach3_text, "A90."), "{mach3_text}");
    compare(&program, &read_back(&mach3_text, &mach3).expect("read"), 1e-3, &mach3).expect("mach3 compare");

    for id in ["fanuc", "haas"] {
        let post = builtin(id).expect(id);
        let rotary = post.rotary.as_ref().expect("rotary");
        assert_eq!(rotary.feed_mode, "inverse_time");
        assert_eq!(rotary.inverse_time_on.as_deref(), Some("G93"));
        assert_eq!(rotary.inverse_time_off.as_deref(), Some("G94"));
        let text = post_program(&program, &post, &options()).expect(id);
        let on = line_with_word(&text, "G93");
        let rotating = line_with_words(&text, &["A90.", "F2"]);
        let off = line_with_word(&text, "G94");
        let held = line_with_words(&text, &["A90.", "F100"]);
        assert!(on < rotating && rotating < off && off < held, "{id}: {text}");
        assert!(has_word(&text, "A90."), "{id}: {text}");
        assert!(!has_word(&text, "A90"), "{id}: {text}");
        assert!(has_word(&text, "F100") && has_word(&text, "F2"), "{id}: {text}");
        assert!(!has_word(&text, "F100.") && !has_word(&text, "F2."), "{id}: {text}");
        compare(&program, &read_back(&text, &post).expect("read"), 1e-3, &post).unwrap_or_else(|err| panic!("{id}: {err}"));
    }
}

#[test]
fn inverse_time_needs_part_frame_travel() {
    let setup = a_setup();
    let blocks = vec![
        ClBlock::Motion(ClMotion::Rapid { to: turned(setup, 1.0, 2.0, 3.0, 0.0), feed: None }),
        ClBlock::Motion(ClMotion::Linear { to: turned(setup, 1.0, 2.0, 3.0, 15.0), feed: 100.0, role: MoveRole::Cut, power: None, extrude_mm: None }),
    ];
    let err = post_program(&with_rotary(setup, blocks), &linux(), &options()).expect_err("zero length");
    assert!(err.to_string().contains("positive distance"), "{err}");
}

#[test]
fn rapids_keep_inverse_time_until_the_next_plain_feed() {
    let setup = a_setup();
    let blocks = vec![
        ClBlock::Motion(ClMotion::Rapid { to: turned(setup, 0.0, 0.0, 5.0, 0.0), feed: None }),
        ClBlock::Motion(ClMotion::Linear {
            to: turned(setup, 10.0, 0.0, 5.0, 10.0),
            feed: 100.0,
            role: MoveRole::Cut,
            power: None,
            extrude_mm: None,
        }),
        ClBlock::Motion(ClMotion::Rapid { to: turned(setup, 10.0, 0.0, 5.0, 20.0), feed: None }),
        ClBlock::Motion(ClMotion::Linear {
            to: turned(setup, 20.0, 0.0, 5.0, 20.0),
            feed: 100.0,
            role: MoveRole::Cut,
            power: None,
            extrude_mm: None,
        }),
    ];
    let program = with_rotary(setup, blocks);
    let text = post_program(&program, &linux(), &options()).expect("post");
    let on = line_with_word(&text, "G93");
    let rotating = line_with_words(&text, &["A10.000", "F10.0000"]);
    let rapid = line_with_words(&text, &["G0", "A20.000"]);
    let off = line_with_word(&text, "G94");
    let held = line_with_words(&text, &["A20.000", "F100.0000"]);
    assert!(on < rotating && rotating < rapid && rapid < off && off < held, "{text}");
    assert_eq!(text.lines().filter(|line| without_comments(line).split_whitespace().any(|word| word == "G94")).count(), 1, "{text}");
    compare(&program, &read_back(&text, &linux()).expect("read"), 1e-3, &linux()).expect("compare");
}

#[test]
fn equal_angles_stay_arcs_and_a_changing_angle_is_linearised() {
    let setup = a_setup();
    let held = with_rotary(
        setup,
        vec![
            ClBlock::Motion(ClMotion::Rapid { to: turned(setup, 10.0, 0.0, 0.0, 0.0), feed: None }),
            ClBlock::Motion(ClMotion::Arc {
                to: turned(setup, 0.0, 10.0, 0.0, 0.0),
                plane: Plane::Xy,
                center: Vec3::ZERO,
                sense: ArcSense::Ccw,
                feed: 80.0,
                role: MoveRole::Cut,
                power: None,
            }),
        ],
    );
    let held_text = post_program(&held, &linux(), &options()).expect("held");
    let held_arc = arc_lines(&held_text);
    assert_eq!(held_arc.len(), 1, "{held_text}");
    assert!(held_arc[0].contains("G3") && held_arc[0].contains("A0.000"), "{held_text}");
    assert!(!held_arc[0].contains("G18") && !held_text.contains("G93"), "{held_text}");
    compare(&held, &read_back(&held_text, &linux()).expect("read"), 1e-3, &linux()).expect("compare");

    // A+90° sends part +Z to machine -Y, so this XY CCW quarter becomes G18 G2.
    let turned_arc = with_rotary(
        setup,
        vec![
            ClBlock::Motion(ClMotion::Rapid { to: turned(setup, 10.0, 0.0, 0.0, 90.0), feed: None }),
            ClBlock::Motion(ClMotion::Arc {
                to: turned(setup, 0.0, 10.0, 0.0, 90.0),
                plane: Plane::Xy,
                center: Vec3::ZERO,
                sense: ArcSense::Ccw,
                feed: 80.0,
                role: MoveRole::Cut,
                power: None,
            }),
        ],
    );
    let turned_text = post_program(&turned_arc, &linux(), &options()).expect("turned");
    let line = arc_lines(&turned_text).into_iter().next().expect("arc");
    assert!(line.contains("G18") && line.contains("G2"), "{line}");
    assert!(line.contains("X0.0000 Y0.0000 Z10.0000 A90.000"), "{line}");
    assert!(line.contains("I-10.0000") && line.contains("K0.0000"), "{line}");
    assert!(!word_letters(line).contains(&'J'), "{line}");
    assert!(!turned_text.contains("G93"), "{turned_text}");
    let end = part_to_machine(&setup, turned(setup, 0.0, 10.0, 0.0, 90.0), 90.0).tip();
    assert!((end.x()).abs() < 1e-9 && (end.y()).abs() < 1e-9 && (end.z() - 10.0).abs() < 1e-9, "{end:?}");
    compare(&turned_arc, &read_back(&turned_text, &linux()).expect("read"), 1e-3, &linux()).expect("compare");

    let changing = with_rotary(
        setup,
        vec![
            ClBlock::Motion(ClMotion::Rapid { to: turned(setup, 10.0, 0.0, 0.0, 0.0), feed: None }),
            ClBlock::Motion(ClMotion::Arc {
                to: turned(setup, 0.0, 10.0, 0.0, 30.0),
                plane: Plane::Xy,
                center: Vec3::ZERO,
                sense: ArcSense::Ccw,
                feed: 40.0,
                role: MoveRole::Cut,
                power: None,
            }),
        ],
    );
    let tight = crate::PostOptions { arc_tolerance: 0.0005 };
    let changing_text = post_program(&changing, &linux(), &tight).expect("changing");
    assert!(arc_lines(&changing_text).is_empty(), "{changing_text}");
    assert!(changing_text.contains("G93") && changing_text.contains("G1 "), "{changing_text}");
    compare(&changing, &read_back(&changing_text, &linux()).expect("read"), 1e-3, &linux()).expect("compare");
}

#[test]
fn b_axis_uses_the_b_word_and_reads_back() {
    let mut raw = linux_json();
    raw["rotary"]["axes"] = serde_json::json!(["b"]);
    let post = load_post(&raw.to_string()).expect("b post");
    let setup = RotarySetup::new(RotaryAxisKind::B, Vec3::ZERO, RotaryDirection::Positive, None).expect("b");
    let end_pose = turned(setup, 10.0, 0.0, 0.0, 90.0);
    let program = with_rotary(
        setup,
        vec![
            ClBlock::Motion(ClMotion::Rapid { to: turned(setup, 0.0, 0.0, 5.0, 0.0), feed: None }),
            ClBlock::Motion(ClMotion::Linear { to: end_pose, feed: 100.0, role: MoveRole::Cut, power: None, extrude_mm: None }),
        ],
    );
    let text = post_program(&program, &post, &options()).expect("post");
    assert!(text.contains("B0.000") && text.contains("B90.000"), "{text}");
    assert!(!text.lines().any(|line| without_comments(line).split_whitespace().any(|word| word.starts_with('A'))), "{text}");
    let machine = part_to_machine(&setup, end_pose, 90.0).tip();
    let coords = format!("X{:.4} Y{:.4} Z{:.4}", machine.x(), machine.y(), machine.z());
    assert!(text.contains(&coords), "{coords} missing in {text}");
    compare(&program, &read_back(&text, &post).expect("read"), 1e-3, &post).expect("compare");
}

#[test]
fn rotary_schema_is_validated() {
    let mut raw = linux_json();
    raw["rotary"]["axes"] = serde_json::json!([]);
    let err = load_post(&raw.to_string()).expect_err("empty");
    assert!(err.to_string().contains("rotary.axes"), "{err}");

    raw["rotary"]["axes"] = serde_json::json!(["c"]);
    let err = load_post(&raw.to_string()).expect_err("c");
    assert!(err.to_string().contains("rotary.axes"), "{err}");

    raw["rotary"]["axes"] = serde_json::json!(["a", "a"]);
    let err = load_post(&raw.to_string()).expect_err("duplicate");
    assert!(err.to_string().contains("rotary.axes"), "{err}");

    raw["rotary"]["axes"] = serde_json::json!(["A", "b"]);
    let post = load_post(&raw.to_string()).expect("both");
    assert_eq!(post.rotary_axes(), vec![RotaryAxisKind::A, RotaryAxisKind::B]);

    raw["rotary"]["decimals"] = serde_json::json!(9);
    let err = load_post(&raw.to_string()).expect_err("decimals");
    assert!(err.to_string().contains("rotary.decimals"), "{err}");

    raw = linux_json();
    raw["rotary"]["feed_mode"] = serde_json::json!("degrees_per_minute");
    let err = load_post(&raw.to_string()).expect_err("codes with dpm");
    assert!(err.to_string().contains("inverse_time_on"), "{err}");

    raw["rotary"].as_object_mut().expect("rotary").remove("inverse_time_on");
    raw["rotary"].as_object_mut().expect("rotary").remove("inverse_time_off");
    raw["rotary"]["feed_mode"] = serde_json::json!("surface");
    load_post(&raw.to_string()).expect("surface");

    raw["rotary"]["feed_mode"] = serde_json::json!("inverse_time");
    let err = load_post(&raw.to_string()).expect_err("missing on");
    assert!(err.to_string().contains("rotary.inverse_time_on"), "{err}");

    raw["rotary"]["inverse_time_on"] = serde_json::json!("G93");
    let err = load_post(&raw.to_string()).expect_err("missing off");
    assert!(err.to_string().contains("rotary.inverse_time_off"), "{err}");

    raw["rotary"]["inverse_time_off"] = serde_json::json!("G93");
    let err = load_post(&raw.to_string()).expect_err("same code");
    assert!(err.to_string().contains("inverse_time_off"), "{err}");

    raw["rotary"]["nope"] = serde_json::json!(1);
    let err = load_post(&raw.to_string()).expect_err("unknown");
    assert!(err.to_string().contains("nope") || err.to_string().contains("unknown field"), "{err}");
}

fn five_json() -> serde_json::Value {
    serde_json::from_str(include_str!("../posts/linuxcnc_5ax.json")).expect("json")
}

#[test]
fn five_axis_continuous_schema_is_validated() {
    let mut raw = five_json();
    load_post(&raw.to_string()).expect("defaults");
    raw["five_axis"]["continuous"]["feed"] = serde_json::json!("degrees_per_minute");
    let err = load_post(&raw.to_string()).expect_err("feed");
    assert!(err.to_string().contains("five_axis.continuous.feed"), "{err}");

    raw = five_json();
    raw["five_axis"]["continuous"]["inverse_time_off"] = serde_json::json!("G93");
    let err = load_post(&raw.to_string()).expect_err("same");
    assert!(err.to_string().contains("inverse_time_off"), "{err}");

    raw = five_json();
    raw["five_axis"]["continuous"]["chord_tol"] = serde_json::json!(0.0);
    let err = load_post(&raw.to_string()).expect_err("chord");
    assert!(err.to_string().contains("chord_tol"), "{err}");

    raw = five_json();
    raw["five_axis"]["continuous"]["axis_tol_deg"] = serde_json::json!(-1.0);
    let err = load_post(&raw.to_string()).expect_err("axis");
    assert!(err.to_string().contains("axis_tol_deg"), "{err}");

    raw = five_json();
    raw["five_axis"]["continuous"].as_object_mut().expect("cont").remove("chord_tol");
    raw["five_axis"]["continuous"].as_object_mut().expect("cont").remove("axis_tol_deg");
    load_post(&raw.to_string()).expect("optional tols");

    raw = five_json();
    raw["five_axis"].as_object_mut().expect("five").remove("continuous");
    load_post(&raw.to_string()).expect("indexed only");

    raw = five_json();
    raw["five_axis"]["continuous"]["tcp"] = serde_json::json!({
        "on": ["G234 H{tool}"],
        "off": ["G49"],
        "rapid_rotary": "feed",
        "restore_length": ["G43 H{tool}"]
    });
    load_post(&raw.to_string()).expect("tcp defaults");

    raw["five_axis"]["continuous"]["tcp"]["rapid_rotary"] = serde_json::json!("plunge");
    let err = load_post(&raw.to_string()).expect_err("rapid");
    assert!(err.to_string().contains("unknown variant") || err.to_string().contains("rapid_rotary"), "{err}");

    raw["five_axis"]["continuous"]["tcp"]["rapid_rotary"] = serde_json::json!("error");
    raw["five_axis"]["continuous"]["tcp"]["rapid_feed"] = serde_json::json!(0.0);
    let err = load_post(&raw.to_string()).expect_err("feed");
    assert!(err.to_string().contains("rapid_feed"), "{err}");

    raw["five_axis"]["continuous"]["tcp"]["rapid_feed"] = serde_json::json!(5000.0);
    raw["five_axis"]["continuous"]["tcp"]["nope"] = serde_json::json!(1);
    let err = load_post(&raw.to_string()).expect_err("unknown");
    assert!(err.to_string().contains("nope") || err.to_string().contains("unknown field"), "{err}");

    raw["five_axis"]["continuous"]["tcp"].as_object_mut().expect("tcp").remove("nope");
    raw["five_axis"]["continuous"]["tcp"]["on"] = serde_json::json!(["G234 H{nope}"]);
    let err = load_post(&raw.to_string()).expect_err("placeholder");
    assert!(err.to_string().contains("unknown placeholder"), "{err}");

    raw["five_axis"]["continuous"]["tcp"]["on"] = serde_json::json!([]);
    raw["five_axis"]["continuous"]["tcp"]["off"] = serde_json::json!([]);
    raw["five_axis"]["continuous"]["tcp"]["restore_length"] = serde_json::json!([]);
    load_post(&raw.to_string()).expect("empty hooks");
}

#[test]
fn long_lines_are_rejected() {
    let mut raw = serde_json::from_str::<serde_json::Value>(include_str!("../posts/grbl.json")).expect("json");
    raw["max_line_length"] = serde_json::json!(8);
    let post = load_post(&raw.to_string()).expect("post");
    let blocks = vec![ClBlock::Motion(ClMotion::Rapid { to: pose(100.0, 0.0, 0.0), feed: None })];
    let err = post_program(&program(blocks), &post, &options()).expect_err("length");
    assert!(err.to_string().contains("max_line_length"), "{err}");
}

fn haas_lathe() -> crate::PostDef {
    builtin("haas_lathe").expect("haas_lathe")
}

fn xz_pose(x: f64, z: f64) -> Pose {
    pose(x, 0.0, z)
}

fn thread_block(x: f64, z: f64, lead: f64) -> ClBlock {
    ClBlock::Motion(ClMotion::Thread { to: xz_pose(x, z), lead })
}

fn named_lathe_path(name: &str, blocks: Vec<ClBlock>) -> ClPath {
    ClPath::try_new(
        Some(name.into()),
        None,
        CompensationMode::Off,
        Feeds::try_new(100.0, None, None, None, None).expect("feeds"),
        None,
        Vec::new(),
        blocks,
    )
    .expect("path")
}

fn rpm_binding(toolpath: u32) -> TurnBinding {
    TurnBinding::try_new(toolpath, "main", "turret1", 0).expect("binding").with_speed(Some(SpindleSpeed::rpm(800.0).expect("rpm"))).expect("speed")
}

fn lathe_program(paths: Vec<ClPath>) -> Program {
    let spindle = Spindle::try_new("main", None, 0.0, 3_000.0).expect("spindle");
    let head = Head::try_new("turret1", vec![HeadAxis::X, HeadAxis::Z], 12, false).expect("head");
    let bindings = (0..paths.len()).map(|index| rpm_binding(u32::try_from(index).expect("index"))).collect();
    let setup = TurningSetup::try_new(vec![spindle], vec![head], None, Vec::new(), bindings).expect("turning");
    Program::try_new(Some("thread".into()), Vec::new(), None, paths, Vec::new(), Vec::new(), None)
        .expect("program")
        .with_turning(Some(setup))
        .expect("lathe")
}

fn code_on(line: &str, code: &str) -> bool {
    line.split_whitespace().any(|token| token == code)
}

/// One G99 before the first G32 of a run, then G98 before the next G1, with no G1 between them.
#[test]
fn haas_thread_run_writes_g99_before_g32_and_g98_before_the_next_g1() {
    let program = lathe_program(vec![named_lathe_path(
        "pass",
        vec![
            ClBlock::Motion(ClMotion::Linear { to: xz_pose(11.0, 1.0), feed: 100.0, role: MoveRole::Cut, power: None, extrude_mm: None }),
            thread_block(9.0, -12.0, 2.5),
            ClBlock::Motion(ClMotion::Rapid { to: xz_pose(11.0, -12.0), feed: None }),
            thread_block(9.0, -20.0, 2.5),
            ClBlock::Motion(ClMotion::Linear { to: xz_pose(8.0, -21.0), feed: 80.0, role: MoveRole::Cut, power: None, extrude_mm: None }),
        ],
    )]);
    let post = haas_lathe();
    let text = post_program(&program, &post, &options()).expect("post");
    let lines: Vec<&str> = text.lines().collect();
    let g99: Vec<usize> = lines.iter().enumerate().filter(|(_, line)| code_on(line, "G99")).map(|(index, _)| index).collect();
    assert_eq!(g99.len(), 1, "{text}");
    let g32: Vec<usize> = lines.iter().enumerate().filter(|(_, line)| code_on(line, "G32")).map(|(index, _)| index).collect();
    assert!(g32.len() >= 2, "{text}");
    assert!(g99[0] < g32[0], "{text}");
    let g1_after = lines.iter().enumerate().skip(g32[0]).find(|(_, line)| code_on(line, "G1")).map(|(index, _)| index).expect("g1 after thread");
    let g98 = lines[g99[0] + 1..g1_after].iter().position(|line| code_on(line, "G98")).map(|index| g99[0] + 1 + index).expect("g98");
    assert!(lines[g99[0] + 1..g98].iter().all(|line| !code_on(line, "G1")), "{text}");
    assert!(g32.iter().all(|index| *index < g98), "{text}");
    compare(&program, &read_back(&text, &post).expect("read"), 1e-3, &post).expect("compare");
}

/// A toolpath that ends on a thread or a rapid still writes G98 before the next toolpath.
#[test]
fn haas_thread_feed_is_restored_before_the_next_toolpath() {
    let post = haas_lathe();
    for end_on_rapid in [false, true] {
        let mut blocks = vec![ClBlock::Motion(ClMotion::Rapid { to: xz_pose(11.0, 1.0), feed: None }), thread_block(9.0, -12.0, 2.5)];
        if end_on_rapid {
            blocks.push(ClBlock::Motion(ClMotion::Rapid { to: xz_pose(11.0, 1.0), feed: None }));
        }
        let program = lathe_program(vec![
            named_lathe_path("pass", blocks),
            named_lathe_path(
                "next",
                vec![ClBlock::Motion(ClMotion::Linear { to: xz_pose(8.0, -13.0), feed: 80.0, role: MoveRole::Cut, power: None, extrude_mm: None })],
            ),
        ]);
        let text = post_program(&program, &post, &options()).expect("post");
        let lines: Vec<&str> = text.lines().collect();
        let g99: Vec<usize> = lines.iter().enumerate().filter(|(_, line)| code_on(line, "G99")).map(|(index, _)| index).collect();
        assert_eq!(g99.len(), 1, "{text}");
        let next = lines.iter().position(|line| line.contains("(toolpath next)")).expect("next toolpath");
        assert!(g99[0] < next, "{text}");
        let g98 = lines[g99[0] + 1..next].iter().rposition(|line| code_on(line, "G98")).map(|index| g99[0] + 1 + index).expect("g98");
        assert!(lines[g99[0] + 1..g98].iter().all(|line| !code_on(line, "G1")), "{text}");
        compare(&program, &read_back(&text, &post).expect("read"), 1e-3, &post).expect("compare");
    }
}

#[test]
fn thread_feed_mode_needs_lathe_feed_mode() {
    let mut raw: serde_json::Value = serde_json::from_str(include_str!("../posts/haas_lathe.json")).expect("json");
    raw["lathe"]["feed_mode"] = serde_json::json!("");
    raw["lathe"]["thread"]["feed_mode"] = serde_json::json!("G99");
    let err = load_post(&raw.to_string()).expect_err("empty feed mode");
    let text = err.to_string();
    assert!(text.contains("lathe.thread.feed_mode"), "{text}");
    assert!(text.contains("needs lathe.feed_mode to return to"), "{text}");
}

#[test]
fn reader_rejects_a_feed_move_in_haas_thread_feed_mode() {
    let err = read_back("G99\nG1 X10. Z-1. F100.\n", &haas_lathe()).expect_err("feed");
    assert!(err.to_string().contains("feed move in thread feed mode"), "{err}");
}

#[test]
fn a_positive_feed_that_rounds_to_zero_is_rejected() {
    let blocks = vec![
        ClBlock::Motion(ClMotion::Rapid { to: pose(0.0, 0.0, 1.0), feed: None }),
        ClBlock::Motion(ClMotion::Linear { to: pose(1.0, 0.0, 1.0), feed: 0.00004, role: MoveRole::Cut, power: None, extrude_mm: None }),
    ];
    let program = program(blocks);
    for id in ["linuxcnc", "linuxcnc_router", "grbl", "mach3", "mach4", "fanuc", "haas", "plasma", "grbl_laser"] {
        let post = builtin(id).expect(id);
        let err = post_program(&program, &post, &options()).expect_err(id);
        assert!(err.to_string().contains("feed rounds to zero"), "{id}: {err}");
    }
}

fn router() -> crate::PostDef {
    builtin("linuxcnc_router").expect("linuxcnc_router")
}

fn router_json() -> serde_json::Value {
    serde_json::from_str(include_str!("../posts/linuxcnc_router.json")).expect("json")
}

fn probe_cut() -> Program {
    let toward = pose(1.0, 2.0, -10.0);
    let spindle = ProcessParams::new().speed(Some(12_000.0)).expect("speed");
    program(vec![
        ClBlock::Event(Event::ProcessOn { process: ProcessKind::Other("vacuum".into()), params: ProcessParams::new() }),
        ClBlock::Event(Event::Probe { toward: Some(toward), feed: Some(80.0) }),
        ClBlock::Motion(ClMotion::Rapid { to: pose(0.0, 0.0, 5.0), feed: None }),
        ClBlock::Event(Event::ProcessOn { process: ProcessKind::Spindle, params: spindle }),
        ClBlock::Motion(ClMotion::Linear { to: pose(10.0, 0.0, 5.0), feed: 80.0, role: MoveRole::Cut, power: None, extrude_mm: None }),
        ClBlock::Event(Event::ProcessOff { process: ProcessKind::Spindle }),
        ClBlock::Event(Event::ProcessOff { process: ProcessKind::Other("vacuum".into()) }),
    ])
}

fn word_line<'a>(text: &'a str, token: &str) -> &'a str {
    text.lines().find(|line| line.split_whitespace().any(|word| word == token)).unwrap_or_else(|| panic!("{token} missing\n{text}"))
}

#[test]
fn linuxcnc_router_probe_writes_g38_2_and_restates_motion() {
    let post = router();
    let program = probe_cut();
    let text = post_program(&program, &post, &options()).expect("post");
    let probe = word_line(&text, "G38.2");
    for word in ["X1.0000", "Y2.0000", "Z-10.0000", "F80.0000"] {
        assert!(probe.split_whitespace().any(|token| token == word), "{probe}");
    }
    assert!(!text.contains("(probe)"), "{text}");
    let rapid = word_line(&text, "G0");
    let cut = word_line(&text, "G1");
    assert!(text.find(probe).unwrap() < text.find(rapid).unwrap() && text.find(rapid).unwrap() < text.find(cut).unwrap(), "{text}");
    assert!(cut.split_whitespace().all(|word| !word.starts_with('F')), "{cut}");
    assert!(word_line(&text, "M64").split_whitespace().any(|word| word == "P0"), "{text}");
    assert!(word_line(&text, "M65").split_whitespace().any(|word| word == "P0"), "{text}");
    compare(&program, &read_back(&text, &post).expect("read"), 1e-3, &post).expect("compare");
}

#[test]
fn linuxcnc_router_probe_requires_a_pose_and_a_feed() {
    let post = router();
    let missing_pose = program(vec![ClBlock::Event(Event::Probe { toward: None, feed: Some(40.0) })]);
    let err = post_program(&missing_pose, &post, &options()).expect_err("pose");
    assert!(err.to_string().contains("probe needs a contact pose"), "{err}");
    let missing_both = program(vec![ClBlock::Event(Event::Probe { toward: None, feed: None })]);
    let err = post_program(&missing_both, &post, &options()).expect_err("both");
    assert!(err.to_string().contains("probe needs a contact pose"), "{err}");
    let missing_feed = program(vec![ClBlock::Event(Event::Probe { toward: Some(pose(0.0, 0.0, -1.0)), feed: None })]);
    let err = post_program(&missing_feed, &post, &options()).expect_err("feed");
    assert!(err.to_string().contains("probe needs a feed"), "{err}");
}

#[test]
fn linuxcnc_still_comments_a_probe_and_falls_back_to_other() {
    let post = linux();
    let params = ProcessParams::new().speed(Some(1000.0)).expect("speed");
    let program = program(vec![
        ClBlock::Event(Event::ProcessOn { process: ProcessKind::Other("vacuum".into()), params }),
        ClBlock::Event(Event::Probe { toward: Some(pose(1.0, 2.0, -3.0)), feed: Some(50.0) }),
        ClBlock::Event(Event::ProcessOff { process: ProcessKind::Other("vacuum".into()) }),
    ]);
    let text = post_program(&program, &post, &options()).expect("post");
    assert!(text.contains("(probe)"), "{text}");
    assert!(!text.contains("G38"), "{text}");
    assert!(!text.contains("M64"), "{text}");
    assert!(text.split_whitespace().any(|word| word == "M3"), "{text}");
    assert!(text.split_whitespace().any(|word| word == "S1000"), "{text}");
}

#[test]
fn linuxcnc_router_refuses_an_unknown_auxiliary() {
    let program = program(vec![ClBlock::Event(Event::ProcessOn { process: ProcessKind::Other("waterjet".into()), params: ProcessParams::new() })]);
    let err = post_program(&program, &router(), &options()).expect_err("waterjet");
    let text = err.to_string();
    assert!(text.contains("post `linuxcnc_router` does not accept auxiliary `waterjet`"), "{text}");
    assert!(text.contains("accepted: vacuum, dust"), "{text}");
}

#[test]
fn linuxcnc_router_pin_numbers_and_g38_3_are_post_data() {
    let mut raw = router_json();
    raw["digital_out"] = serde_json::json!({});
    let defaults = load_post(&raw.to_string()).expect("defaults");
    let open = program(vec![
        ClBlock::Event(Event::ProcessOn { process: ProcessKind::Other("vacuum".into()), params: ProcessParams::new() }),
        ClBlock::Event(Event::ProcessOn { process: ProcessKind::Other("dust".into()), params: ProcessParams::new() }),
    ]);
    let text = post_program(&open, &defaults, &options()).expect("defaults");
    assert!(word_line(&text, "M64").split_whitespace().any(|word| word == "P0"), "{text}");
    assert!(text.lines().any(|line| line.split_whitespace().any(|word| word == "M64") && line.split_whitespace().any(|word| word == "P1")), "{text}");
    assert!(
        text.lines().filter(|line| line.split_whitespace().any(|word| word == "M65") && line.split_whitespace().any(|word| word == "P0")).count()
            == 1,
        "{text}"
    );

    raw["digital_out"] = serde_json::json!({ "vacuum_pin": 4, "dust_pin": 7 });
    raw["probe"]["code"] = serde_json::json!("G38.3");
    let post = load_post(&raw.to_string()).expect("override");
    let program = program(vec![
        ClBlock::Event(Event::ProcessOn { process: ProcessKind::Other("vacuum".into()), params: ProcessParams::new() }),
        ClBlock::Event(Event::ProcessOn { process: ProcessKind::Other("dust".into()), params: ProcessParams::new() }),
        ClBlock::Event(Event::Probe { toward: Some(pose(0.0, 0.0, -2.0)), feed: Some(30.0) }),
    ]);
    let text = post_program(&program, &post, &options()).expect("override");
    assert!(text.split_whitespace().any(|word| word == "G38.3"), "{text}");
    assert!(!text.split_whitespace().any(|word| word == "G38.2"), "{text}");
    assert!(text.lines().any(|line| line.split_whitespace().any(|word| word == "M64") && line.split_whitespace().any(|word| word == "P4")), "{text}");
    assert!(text.lines().any(|line| line.split_whitespace().any(|word| word == "M64") && line.split_whitespace().any(|word| word == "P7")), "{text}");
    assert!(text.lines().any(|line| line.split_whitespace().any(|word| word == "M65") && line.split_whitespace().any(|word| word == "P4")), "{text}");
    compare(&program, &read_back(&text, &post).expect("read"), 1e-3, &post).expect("compare");

    raw["probe"]["code"] = serde_json::json!("G38.4");
    let err = load_post(&raw.to_string()).expect_err("g38.4");
    assert!(err.to_string().contains("probe.code"), "{err}");
    raw["probe"]["code"] = serde_json::json!("G38.2");
    raw["digital_out"]["vacuum_pin"] = serde_json::json!(1000);
    let err = load_post(&raw.to_string()).expect_err("pin");
    assert!(err.to_string().contains("digital_out.vacuum_pin"), "{err}");
}

fn waterjet() -> crate::def::PostDef {
    builtin("waterjet").expect("waterjet")
}

fn abrasive_cut(held_through_rapid: bool) -> Program {
    let mut blocks = vec![
        ClBlock::Motion(ClMotion::Rapid { to: pose(0.0, 0.0, 5.0), feed: None }),
        ClBlock::Event(Event::ProcessOn { process: ProcessKind::Torch, params: torch_params(None) }),
        ClBlock::Event(Event::Dwell { seconds: 0.5 }),
        ClBlock::Event(Event::ProcessOn { process: ProcessKind::Other("abrasive".into()), params: ProcessParams::new() }),
        ClBlock::Motion(ClMotion::Linear { to: pose(10.0, 0.0, 0.0), feed: 1000.0, role: MoveRole::Cut, power: None, extrude_mm: None }),
    ];
    if held_through_rapid {
        blocks.push(ClBlock::Motion(ClMotion::Rapid { to: pose(20.0, 0.0, 5.0), feed: None }));
        blocks.push(ClBlock::Motion(ClMotion::Linear { to: pose(30.0, 0.0, 0.0), feed: 1000.0, role: MoveRole::Cut, power: None, extrude_mm: None }));
    } else {
        blocks.push(ClBlock::Event(Event::ProcessOff { process: ProcessKind::Other("abrasive".into()) }));
        blocks.push(ClBlock::Event(Event::ProcessOff { process: ProcessKind::Torch }));
        blocks.push(ClBlock::Motion(ClMotion::Rapid { to: pose(20.0, 0.0, 5.0), feed: None }));
        blocks.push(ClBlock::Event(Event::ProcessOn { process: ProcessKind::Torch, params: torch_params(None) }));
        blocks.push(ClBlock::Event(Event::Dwell { seconds: 0.5 }));
        blocks.push(ClBlock::Event(Event::ProcessOn { process: ProcessKind::Other("abrasive".into()), params: ProcessParams::new() }));
        blocks.push(ClBlock::Motion(ClMotion::Linear { to: pose(30.0, 0.0, 0.0), feed: 1000.0, role: MoveRole::Cut, power: None, extrude_mm: None }));
    }
    blocks.push(ClBlock::Event(Event::ProcessOff { process: ProcessKind::Other("abrasive".into()) }));
    blocks.push(ClBlock::Event(Event::ProcessOff { process: ProcessKind::Torch }));
    program(blocks)
}

/// Jet, abrasive, dwell, feed and rapid marks in program order.
fn waterjet_marks(text: &str) -> Vec<&'static str> {
    let mut marks = Vec::new();
    for line in text.lines() {
        let stripped = without_comments(line);
        let words: Vec<&str> = stripped.split_whitespace().collect();
        if words.contains(&"M64") {
            marks.push("abrasive-on");
        } else if words.contains(&"M65") {
            marks.push("abrasive-off");
        } else if words.contains(&"M3") {
            marks.push("jet-on");
        } else if words.contains(&"M5") {
            marks.push("jet-off");
        } else if words.iter().any(|word| word.starts_with('G') && (*word == "G4" || *word == "G04")) {
            marks.push("dwell");
        } else if words.iter().any(|word| *word == "G0" || *word == "G00") {
            marks.push("rapid");
        } else if words.iter().any(|word| *word == "G1" || *word == "G01") {
            marks.push("feed");
        }
    }
    marks
}

fn assert_waterjet_invariants(marks: &[&str], text: &str) {
    assert!(!marks.is_empty(), "{text}");
    let mut jet = false;
    let mut abrasive = false;
    for mark in marks {
        match *mark {
            "jet-on" => {
                assert!(
                    !jet,
                    "doubled jet on
{marks:?}
{text}"
                );
                jet = true;
            }
            "jet-off" => {
                assert!(
                    !abrasive,
                    "abrasive still on at jet off
{marks:?}
{text}"
                );
                assert!(
                    jet,
                    "jet off while off
{marks:?}
{text}"
                );
                jet = false;
            }
            "abrasive-on" => {
                assert!(
                    jet,
                    "abrasive on while jet off
{marks:?}
{text}"
                );
                assert!(
                    !abrasive,
                    "doubled abrasive on
{marks:?}
{text}"
                );
                abrasive = true;
            }
            "abrasive-off" => {
                assert!(
                    abrasive,
                    "abrasive off while off
{marks:?}
{text}"
                );
                abrasive = false;
            }
            "rapid" => {
                assert!(
                    !jet && !abrasive,
                    "process on during rapid
{marks:?}
{text}"
                );
            }
            "feed" => {
                assert!(
                    jet && abrasive,
                    "cut without jet and abrasive
{marks:?}
{text}"
                );
            }
            "dwell" => {}
            _ => panic!("unknown mark {mark}"),
        }
    }
    assert!(
        !jet && !abrasive,
        "process left on
{marks:?}
{text}"
    );
}

#[test]
fn waterjet_event_order_is_jet_pierce_abrasive_cut_abrasive_jet() {
    let post = waterjet();
    let program = abrasive_cut(false);
    let text = post_program(&program, &post, &options()).expect("post");
    let marks = waterjet_marks(&text);
    assert_eq!(
        marks,
        [
            "rapid",
            "jet-on",
            "dwell",
            "abrasive-on",
            "feed",
            "abrasive-off",
            "jet-off",
            "rapid",
            "jet-on",
            "dwell",
            "abrasive-on",
            "feed",
            "abrasive-off",
            "jet-off",
        ],
        "{text}"
    );
    assert_waterjet_invariants(&marks, &text);
    assert!(word_line(&text, "M64").split_whitespace().any(|word| word == "P0"), "{text}");
    assert!(word_line(&text, "M65").split_whitespace().any(|word| word == "P0"), "{text}");
    assert!(text.contains("M3 S1"), "{text}");
    compare(&program, &read_back(&text, &post).expect("read"), 1e-3, &post).expect("compare");
    audit(&text, &post).expect("audit");
}

#[test]
fn waterjet_per_cut_stops_abrasive_before_the_jet_on_a_held_rapid() {
    let post = waterjet();
    let program = abrasive_cut(true);
    let text = post_program(&program, &post, &options()).expect("post");
    let marks = waterjet_marks(&text);
    assert_eq!(
        marks,
        [
            "rapid",
            "jet-on",
            "dwell",
            "abrasive-on",
            "feed",
            "abrasive-off",
            "jet-off",
            "rapid",
            "jet-on",
            "abrasive-on",
            "feed",
            "abrasive-off",
            "jet-off",
        ],
        "{text}"
    );
    assert_waterjet_invariants(&marks, &text);
    // Resume after a rapid does not invent a pierce dwell.
    let dwells = text.lines().filter(|line| without_comments(line).split_whitespace().any(|word| word == "G4")).count();
    assert_eq!(dwells, 1, "{text}");
    audit(&text, &post).expect("audit");
}

#[test]
fn waterjet_refuses_an_unknown_auxiliary() {
    let program = program(vec![ClBlock::Event(Event::ProcessOn { process: ProcessKind::Other("vacuum".into()), params: ProcessParams::new() })]);
    let err = post_program(&program, &waterjet(), &options()).expect_err("vacuum");
    let text = err.to_string();
    assert!(text.contains("post `waterjet` does not accept auxiliary `vacuum`"), "{text}");
    assert!(text.contains("accepted: abrasive"), "{text}");
}

#[test]
fn waterjet_abrasive_pin_is_post_data() {
    let mut raw: serde_json::Value = serde_json::from_str(include_str!("../posts/waterjet.json")).expect("json");
    raw["digital_out"]["abrasive_pin"] = serde_json::json!(3);
    let post = load_post(&raw.to_string()).expect("post");
    let program = abrasive_cut(false);
    let text = post_program(&program, &post, &options()).expect("post");
    assert!(text.lines().any(|line| line.split_whitespace().any(|word| word == "M64") && line.split_whitespace().any(|word| word == "P3")), "{text}");
    raw["digital_out"]["abrasive_pin"] = serde_json::json!(1000);
    let err = load_post(&raw.to_string()).expect_err("pin");
    assert!(err.to_string().contains("digital_out.abrasive_pin"), "{err}");
    raw["digital_out"] = serde_json::json!({});
    let err = load_post(&raw.to_string()).expect_err("missing pin");
    assert!(err.to_string().contains("digital_out.abrasive_pin"), "{err}");
}

fn oxyfuel() -> crate::def::PostDef {
    builtin("oxyfuel").expect("oxyfuel")
}

fn oxyfuel_cut(held_through_rapid: bool) -> Program {
    let mut blocks = vec![
        ClBlock::Motion(ClMotion::Rapid { to: pose(0.0, 0.0, 5.0), feed: None }),
        ClBlock::Event(Event::ProcessOn { process: ProcessKind::Torch, params: torch_params(None) }),
        ClBlock::Event(Event::ProcessOn { process: ProcessKind::Other("preheat".into()), params: ProcessParams::new() }),
        ClBlock::Event(Event::Dwell { seconds: 8.0 }),
        ClBlock::Event(Event::ProcessOn { process: ProcessKind::Other("cutting_oxygen".into()), params: ProcessParams::new() }),
        ClBlock::Motion(ClMotion::Linear { to: pose(10.0, 0.0, 0.0), feed: 400.0, role: MoveRole::Cut, power: None, extrude_mm: None }),
    ];
    if held_through_rapid {
        blocks.push(ClBlock::Motion(ClMotion::Rapid { to: pose(20.0, 0.0, 5.0), feed: None }));
        blocks.push(ClBlock::Motion(ClMotion::Linear { to: pose(30.0, 0.0, 0.0), feed: 400.0, role: MoveRole::Cut, power: None, extrude_mm: None }));
    } else {
        blocks.push(ClBlock::Event(Event::ProcessOff { process: ProcessKind::Other("cutting_oxygen".into()) }));
        blocks.push(ClBlock::Event(Event::ProcessOff { process: ProcessKind::Other("preheat".into()) }));
        blocks.push(ClBlock::Event(Event::ProcessOff { process: ProcessKind::Torch }));
        blocks.push(ClBlock::Motion(ClMotion::Rapid { to: pose(20.0, 0.0, 5.0), feed: None }));
        blocks.push(ClBlock::Event(Event::ProcessOn { process: ProcessKind::Torch, params: torch_params(None) }));
        blocks.push(ClBlock::Event(Event::ProcessOn { process: ProcessKind::Other("preheat".into()), params: ProcessParams::new() }));
        blocks.push(ClBlock::Event(Event::Dwell { seconds: 8.0 }));
        blocks.push(ClBlock::Event(Event::ProcessOn { process: ProcessKind::Other("cutting_oxygen".into()), params: ProcessParams::new() }));
        blocks.push(ClBlock::Motion(ClMotion::Linear { to: pose(30.0, 0.0, 0.0), feed: 400.0, role: MoveRole::Cut, power: None, extrude_mm: None }));
    }
    blocks.push(ClBlock::Event(Event::ProcessOff { process: ProcessKind::Other("cutting_oxygen".into()) }));
    blocks.push(ClBlock::Event(Event::ProcessOff { process: ProcessKind::Other("preheat".into()) }));
    blocks.push(ClBlock::Event(Event::ProcessOff { process: ProcessKind::Torch }));
    program(blocks)
}

fn pin_word(line: &str) -> Option<&str> {
    line.split_whitespace().find(|word| word.starts_with('P') && word.len() > 1)
}

fn oxyfuel_marks(text: &str) -> Vec<&'static str> {
    let mut marks = Vec::new();
    for line in text.lines() {
        let stripped = without_comments(line);
        let words: Vec<&str> = stripped.split_whitespace().collect();
        if words.contains(&"M64") || words.contains(&"M65") {
            let pin = pin_word(&stripped).unwrap_or("");
            match (words.contains(&"M64"), pin) {
                (true, "P0") => marks.push("preheat-on"),
                (false, "P0") => marks.push("preheat-off"),
                (true, "P1") => marks.push("oxygen-on"),
                (false, "P1") => marks.push("oxygen-off"),
                _ => marks.push("unknown-aux"),
            }
        } else if words.contains(&"M3") {
            marks.push("torch-on");
        } else if words.contains(&"M5") {
            marks.push("torch-off");
        } else if words.iter().any(|word| word.starts_with('G') && (*word == "G4" || *word == "G04")) {
            marks.push("dwell");
        } else if words.iter().any(|word| *word == "G0" || *word == "G00") {
            marks.push("rapid");
        } else if words.iter().any(|word| *word == "G1" || *word == "G01") {
            marks.push("feed");
        }
    }
    marks
}

fn assert_oxyfuel_invariants(marks: &[&str], text: &str) {
    assert!(!marks.is_empty(), "{text}");
    let mut torch = false;
    let mut preheat = false;
    let mut oxygen = false;
    for mark in marks {
        match *mark {
            "torch-on" => {
                assert!(!torch, "doubled torch on\n{marks:?}\n{text}");
                torch = true;
            }
            "torch-off" => {
                assert!(!oxygen, "oxygen still on at torch off\n{marks:?}\n{text}");
                assert!(!preheat, "preheat still on at torch off\n{marks:?}\n{text}");
                assert!(torch, "torch off while off\n{marks:?}\n{text}");
                torch = false;
            }
            "preheat-on" => {
                assert!(torch, "preheat on while torch off\n{marks:?}\n{text}");
                assert!(!preheat, "doubled preheat on\n{marks:?}\n{text}");
                preheat = true;
            }
            "preheat-off" => {
                assert!(!oxygen, "oxygen still on at preheat off\n{marks:?}\n{text}");
                assert!(preheat, "preheat off while off\n{marks:?}\n{text}");
                preheat = false;
            }
            "oxygen-on" => {
                assert!(torch && preheat, "oxygen on without torch and preheat\n{marks:?}\n{text}");
                assert!(!oxygen, "doubled oxygen on\n{marks:?}\n{text}");
                oxygen = true;
            }
            "oxygen-off" => {
                assert!(oxygen, "oxygen off while off\n{marks:?}\n{text}");
                oxygen = false;
            }
            "rapid" => {
                assert!(!torch && !preheat && !oxygen, "process on during rapid\n{marks:?}\n{text}");
            }
            "feed" => {
                assert!(torch && preheat && oxygen, "cut without torch, preheat and cutting oxygen\n{marks:?}\n{text}");
            }
            "dwell" => {}
            _ => panic!("unknown mark {mark}\n{text}"),
        }
    }
    assert!(!torch && !preheat && !oxygen, "process left on\n{marks:?}\n{text}");
}

#[test]
fn oxyfuel_event_order_is_preheat_dwell_oxygen_cut() {
    let post = oxyfuel();
    let program = oxyfuel_cut(false);
    let text = post_program(&program, &post, &options()).expect("post");
    let marks = oxyfuel_marks(&text);
    assert_eq!(
        marks,
        [
            "rapid",
            "torch-on",
            "preheat-on",
            "dwell",
            "oxygen-on",
            "feed",
            "oxygen-off",
            "preheat-off",
            "torch-off",
            "rapid",
            "torch-on",
            "preheat-on",
            "dwell",
            "oxygen-on",
            "feed",
            "oxygen-off",
            "preheat-off",
            "torch-off",
        ],
        "{text}"
    );
    assert_oxyfuel_invariants(&marks, &text);
    assert!(text.contains("M3 S1"), "{text}");
    assert!(text.contains("G4 P8.000") || text.contains("G4 P8"), "{text}");
    compare(&program, &read_back(&text, &post).expect("read"), 1e-3, &post).expect("compare");
    audit(&text, &post).expect("audit");
}

#[test]
fn oxyfuel_per_cut_stops_oxygen_before_preheat_on_a_held_rapid() {
    let post = oxyfuel();
    let program = oxyfuel_cut(true);
    let text = post_program(&program, &post, &options()).expect("post");
    let marks = oxyfuel_marks(&text);
    assert_eq!(
        marks,
        [
            "rapid",
            "torch-on",
            "preheat-on",
            "dwell",
            "oxygen-on",
            "feed",
            "oxygen-off",
            "preheat-off",
            "torch-off",
            "rapid",
            "torch-on",
            "preheat-on",
            "oxygen-on",
            "feed",
            "oxygen-off",
            "preheat-off",
            "torch-off",
        ],
        "{text}"
    );
    assert_oxyfuel_invariants(&marks, &text);
    // Resume after a rapid does not invent a preheat dwell; the job-file path writes one in the IR.
    let dwells = text.lines().filter(|line| without_comments(line).split_whitespace().any(|word| word == "G4")).count();
    assert_eq!(dwells, 1, "{text}");
    audit(&text, &post).expect("audit");
}

#[test]
fn oxyfuel_refuses_an_unknown_auxiliary() {
    let program = program(vec![ClBlock::Event(Event::ProcessOn { process: ProcessKind::Other("abrasive".into()), params: ProcessParams::new() })]);
    let err = post_program(&program, &oxyfuel(), &options()).expect_err("abrasive");
    let text = err.to_string();
    assert!(text.contains("post `oxyfuel` does not accept auxiliary `abrasive`"), "{text}");
    assert!(text.contains("accepted: cutting_oxygen") || text.contains("accepted: preheat"), "{text}");
}

#[test]
fn oxyfuel_pins_are_post_data() {
    let mut raw: serde_json::Value = serde_json::from_str(include_str!("../posts/oxyfuel.json")).expect("json");
    raw["digital_out"]["preheat_pin"] = serde_json::json!(4);
    raw["digital_out"]["cutting_oxygen_pin"] = serde_json::json!(5);
    let post = load_post(&raw.to_string()).expect("post");
    let program = oxyfuel_cut(false);
    let text = post_program(&program, &post, &options()).expect("post");
    assert!(text.lines().any(|line| line.split_whitespace().any(|word| word == "M64") && line.split_whitespace().any(|word| word == "P4")), "{text}");
    assert!(text.lines().any(|line| line.split_whitespace().any(|word| word == "M64") && line.split_whitespace().any(|word| word == "P5")), "{text}");
    raw["digital_out"]["preheat_pin"] = serde_json::json!(1000);
    let err = load_post(&raw.to_string()).expect_err("pin");
    assert!(err.to_string().contains("digital_out.preheat_pin"), "{err}");
    raw["digital_out"]["preheat_pin"] = serde_json::json!(4);
    raw["digital_out"] = serde_json::json!({});
    let err = load_post(&raw.to_string()).expect_err("missing pin");
    assert!(err.to_string().contains("digital_out.preheat_pin") || err.to_string().contains("digital_out.cutting_oxygen_pin"), "{err}");
}

fn wire_edm() -> crate::def::PostDef {
    builtin("wire_edm").expect("wire_edm")
}

fn wire_params(power: Option<f64>) -> ProcessParams {
    ProcessParams::new().power(power).expect("power")
}

fn wire_cut(held_through_rapid: bool) -> Program {
    let process = ProcessKind::Other("wire_edm".into());
    let mut blocks = vec![
        ClBlock::Motion(ClMotion::Rapid { to: pose(0.0, 0.0, 0.0), feed: None }),
        ClBlock::Event(Event::Coolant { mode: CoolantMode::Flood }),
        ClBlock::Event(Event::ProcessOn { process: process.clone(), params: wire_params(Some(0.6)) }),
        ClBlock::Motion(ClMotion::Linear { to: pose(10.0, 0.0, 0.0), feed: 200.0, role: MoveRole::Cut, power: None, extrude_mm: None }),
    ];
    if held_through_rapid {
        blocks.push(ClBlock::Motion(ClMotion::Rapid { to: pose(20.0, 0.0, 0.0), feed: None }));
        blocks.push(ClBlock::Motion(ClMotion::Linear { to: pose(30.0, 0.0, 0.0), feed: 200.0, role: MoveRole::Cut, power: None, extrude_mm: None }));
    } else {
        blocks.push(ClBlock::Event(Event::ProcessOff { process: process.clone() }));
        blocks.push(ClBlock::Event(Event::ProgramStop { name: "wire_stop".into() }));
        blocks.push(ClBlock::Motion(ClMotion::Rapid { to: pose(20.0, 0.0, 0.0), feed: None }));
        blocks.push(ClBlock::Event(Event::ProcessOn { process: process.clone(), params: wire_params(Some(0.4)) }));
        blocks.push(ClBlock::Motion(ClMotion::Linear { to: pose(30.0, 0.0, 0.0), feed: 120.0, role: MoveRole::Cut, power: None, extrude_mm: None }));
    }
    blocks.push(ClBlock::Event(Event::ProcessOff { process }));
    blocks.push(ClBlock::Event(Event::Coolant { mode: CoolantMode::Off }));
    program(blocks)
}

fn wire_marks(text: &str) -> Vec<&'static str> {
    let mut marks = Vec::new();
    for line in text.lines() {
        let stripped = without_comments(line);
        let words: Vec<&str> = stripped.split_whitespace().collect();
        if words.contains(&"M8") {
            marks.push("flush-on");
        } else if words.contains(&"M9") {
            marks.push("flush-off");
        } else if words.contains(&"M0") {
            marks.push("stop");
        } else if words.contains(&"M3") {
            marks.push("wire-on");
        } else if words.contains(&"M5") {
            marks.push("wire-off");
        } else if words.iter().any(|word| *word == "G0" || *word == "G00") {
            marks.push("rapid");
        } else if words.iter().any(|word| *word == "G1" || *word == "G01") {
            marks.push("feed");
        }
    }
    marks
}

fn assert_wire_invariants(marks: &[&str], text: &str) {
    assert!(!marks.is_empty(), "{text}");
    let mut wire = false;
    for mark in marks {
        match *mark {
            "wire-on" => {
                assert!(!wire, "doubled wire on\n{marks:?}\n{text}");
                wire = true;
            }
            "wire-off" => {
                assert!(wire, "wire off while off\n{marks:?}\n{text}");
                wire = false;
            }
            "rapid" => assert!(!wire, "wire on during a rapid\n{marks:?}\n{text}"),
            "stop" => assert!(!wire, "program stop while wire on\n{marks:?}\n{text}"),
            _ => {}
        }
    }
}

#[test]
fn wire_edm_writes_on_off_flush_and_program_stop() {
    let text = post_program(&wire_cut(false), &wire_edm(), &options()).expect("post");
    let marks = wire_marks(&text);
    assert_wire_invariants(&marks, &text);
    assert!(text.contains("M3 S0.6000"), "{text}");
    assert!(text.contains("M3 S0.4000"), "{text}");
    assert!(marks.contains(&"flush-on"), "{text}");
    assert!(marks.contains(&"flush-off"), "{text}");
    assert!(marks.contains(&"stop"), "{text}");
    assert!(text.lines().any(|line| line.split_whitespace().any(|word| word == "M0")), "{text}");
}

#[test]
fn wire_edm_turns_the_wire_off_on_a_held_rapid() {
    let text = post_program(&wire_cut(true), &wire_edm(), &options()).expect("post");
    let marks = wire_marks(&text);
    assert_wire_invariants(&marks, &text);
    assert!(marks.windows(3).any(|w| w == ["wire-off", "rapid", "wire-on"] || w == ["feed", "wire-off", "rapid"]), "{marks:?}\n{text}");
}

#[test]
fn wire_edm_refuses_an_unknown_auxiliary() {
    let process = ProcessKind::Other("abrasive".into());
    let program = program(vec![ClBlock::Event(Event::ProcessOn { process, params: ProcessParams::new() })]);
    let err = post_program(&program, &wire_edm(), &options()).expect_err("aux");
    assert!(err.to_string().contains("does not accept auxiliary `abrasive`"), "{err}");
}

#[test]
fn unnamed_program_stop_is_a_comment_when_the_post_has_no_template() {
    let program = program(vec![
        ClBlock::Motion(ClMotion::Rapid { to: pose(0.0, 0.0, 0.0), feed: None }),
        ClBlock::Event(Event::ProgramStop { name: "wire_stop".into() }),
    ]);
    let text = post_program(&program, &linux(), &options()).expect("post");
    assert!(text.contains("(program stop: wire_stop)"), "{text}");
    assert!(!text.lines().any(|line| without_comments(line).split_whitespace().any(|word| word == "M0")), "{text}");
}
