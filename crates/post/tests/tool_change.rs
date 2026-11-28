//! Safe mill tool change on the LinuxCNC and Mach posts: G53 retract, G43 after every change,
//! X Y then Z after the change, and the optional tool-length probe from user machine values.

#![allow(clippy::expect_used)]

use std::collections::BTreeMap;

use campanion_ir::{
    ClBlock, ClMotion, ClPath, CompensationMode, CoolantMode, Event, Feeds, MoveRole, Pose, ProcessKind, ProcessParams, Program, Tool, Vec3,
};
use campanion_post::{PostOptions, ProbeSetup, ToolChangeSetup, ToolLength, audit, builtin, compare, post_program, post_program_with, read_back};

const SAFE_POSTS: [&str; 4] = ["linuxcnc", "linuxcnc_router", "mach3", "mach4"];

fn pose(x: f64, y: f64, z: f64) -> Pose {
    Pose::new(Vec3::new(x, y, z).expect("point"), Vec3::Z).expect("pose")
}

fn rapid(x: f64, y: f64, z: f64) -> ClBlock {
    ClBlock::Motion(ClMotion::Rapid { to: pose(x, y, z), feed: None })
}

fn cut(x: f64, y: f64, z: f64) -> ClBlock {
    ClBlock::Motion(ClMotion::Linear { to: pose(x, y, z), feed: 300.0, role: MoveRole::Cut, power: None, extrude_mm: None })
}

fn spindle_on(speed: f64) -> ClBlock {
    ClBlock::Event(Event::ProcessOn { process: ProcessKind::Spindle, params: ProcessParams::new().speed(Some(speed)).expect("speed") })
}

fn spindle_off() -> ClBlock {
    ClBlock::Event(Event::ProcessOff { process: ProcessKind::Spindle })
}

/// One toolpath per change: tool 1, tool 2, then tool 1 again. Each path rapids to clearance
/// over its start, plunges, cuts, and retracts with the spindle off.
fn three_change_program() -> Program {
    let feeds = Feeds::try_new(300.0, None, None, None, None).expect("feeds");
    let mut paths = Vec::new();
    for (index, (tool, speed)) in [(1u32, 12000.0), (2, 8000.0), (1, 12000.0)].into_iter().enumerate() {
        let x = 10.0 * (index as f64 + 1.0);
        let blocks = vec![
            ClBlock::Event(Event::ToolChange { tool_id: tool, head: None }),
            rapid(x, 20.0, 5.0),
            spindle_on(speed),
            cut(x, 20.0, -1.0),
            cut(x + 5.0, 20.0, -1.0),
            rapid(x + 5.0, 20.0, 5.0),
            spindle_off(),
        ];
        paths.push(ClPath::try_new(Some(format!("op{index}")), Some(tool), CompensationMode::Off, feeds, None, Vec::new(), blocks).expect("path"));
    }
    let tools = vec![Tool::try_new(1, None, Some(6.0), None).expect("tool 1"), Tool::try_new(2, None, Some(3.0), None).expect("tool 2")];
    Program::try_new(Some("changes".into()), tools, None, paths, Vec::new(), Vec::new(), None).expect("program")
}

fn options() -> PostOptions {
    PostOptions { arc_tolerance: 0.01 }
}

/// Lines with line numbers removed.
fn bodies(text: &str) -> Vec<String> {
    text.lines()
        .map(|line| {
            let line = line.trim();
            match line.strip_prefix('N') {
                Some(rest) if rest.starts_with(|c: char| c.is_ascii_digit()) => {
                    rest.trim_start_matches(|c: char| c.is_ascii_digit()).trim_start().to_string()
                }
                _ => line.to_string(),
            }
        })
        .collect()
}

fn verify(program: &Program, text: &str, id: &str) {
    let post = builtin(id).expect("post");
    let moves = read_back(text, &post).map_err(|err| format!("{id} read_back: {err}\n{text}")).expect("read_back");
    compare(program, &moves, 0.001, &post).map_err(|err| format!("{id} compare: {err}\n{text}")).expect("compare");
    audit(text, &post).map_err(|err| format!("{id} audit: {err}\n{text}")).expect("audit");
}

fn probe_setup() -> ToolChangeSetup {
    ToolChangeSetup {
        retract_z: Some(-2.0),
        length: ToolLength::Probe(ProbeSetup { x: -10.0, y: -20.0, setter_z: -150.0, clearance: 10.0, overtravel: 15.0, feed: 100.0 }),
        spin_up_dwell: None,
        approx_lengths: BTreeMap::from([(1, 50.0), (2, 40.0)]),
    }
}

#[test]
fn every_change_writes_g53_retract_change_and_g43_on_each_safe_post() {
    let program = three_change_program();
    for id in SAFE_POSTS {
        let post = builtin(id).expect("post");
        let text = post_program(&program, &post, &options()).expect("post");
        let lines = bodies(&text);
        let changes: Vec<usize> = lines.iter().enumerate().filter(|(_, line)| line.ends_with(" M6")).map(|(index, _)| index).collect();
        assert_eq!(changes.len(), 3, "{id}: {text}");
        for (&at, tool) in changes.iter().zip([1, 2, 1]) {
            let before = lines.get(at - 1).expect("retract line");
            assert!(before.starts_with("G53 G0 Z0"), "{id}: default retract is machine Z0 (top of travel): {before}");
            assert_eq!(lines.get(at).map(String::as_str), Some(format!("T{tool} M6").as_str()), "{id}");
            assert_eq!(lines.get(at + 1).map(String::as_str), Some(format!("G43 H{tool}").as_str()), "{id}: G43 right after the change");
        }
        verify(&program, &text, id);
    }
}

#[test]
fn first_move_after_a_change_is_x_y_then_a_separate_z() {
    let program = three_change_program();
    for id in SAFE_POSTS {
        let post = builtin(id).expect("post");
        let text = post_program(&program, &post, &options()).expect("post");
        let lines = bodies(&text);
        for (index, line) in lines.iter().enumerate().filter(|(_, line)| line.starts_with("G43 H")) {
            let xy = lines.get(index + 1).expect("xy line");
            let z = lines.get(index + 2).expect("z line");
            assert!(xy.starts_with("G0 X") && xy.contains(" Y") && !xy.contains('Z'), "{id}: X Y rapid has no Z after {line}: {xy}");
            assert!(z.contains('Z') && !z.starts_with("G1"), "{id}: Z comes down in its own rapid: {z}");
            let xy_words: Vec<&str> = xy.split_whitespace().skip(1).collect();
            for word in xy_words {
                assert!(z.split_whitespace().any(|w| w == word), "{id}: Z move keeps X Y {word}: {z}");
            }
        }
    }
}

#[test]
fn user_retract_override_replaces_machine_zero() {
    let program = three_change_program();
    let setup = ToolChangeSetup { retract_z: Some(-12.5), ..Default::default() };
    for id in SAFE_POSTS {
        let post = builtin(id).expect("post");
        let text = post_program_with(&program, &post, &options(), &setup).expect("post");
        let retracts: Vec<String> = bodies(&text).into_iter().filter(|line| line.starts_with("G53")).collect();
        assert_eq!(retracts.len(), 3, "{id}: {text}");
        for line in retracts {
            assert!(line.starts_with("G53 G0 Z-12.5"), "{id}: {line}");
        }
        verify(&program, &text, id);
    }
}

#[test]
fn linuxcnc_probe_cycle_uses_only_user_values_and_round_trips() {
    let program = three_change_program();
    for id in ["linuxcnc", "linuxcnc_router"] {
        let post = builtin(id).expect("post");
        let text = post_program_with(&program, &post, &options(), &probe_setup()).expect("post");
        let lines = bodies(&text);
        let first = lines.iter().position(|line| line == "T1 M6").expect("T1 M6");
        let expected = [
            "G53 G0 Z-2.0000",
            "T1 M6",
            "G49",
            "G53 G0 X-10.0000 Y-20.0000",
            // setter_z + approx_length + clearance = -150 + 50 + 10
            "G53 G0 Z-90.0000",
            // clearance + overtravel = 25
            "G38.2 Z[#5422-25.0000] F100.0000",
            "G10 L1 P1 Z[#5063+#5023-#5422-[-150.0000]]",
            "G53 G0 Z-2.0000",
            "G43 H1",
            "G0 X10.0000 Y20.0000",
            "X10.0000 Y20.0000 Z5.0000",
        ];
        assert_eq!(&lines[first - 1..first - 1 + expected.len()], expected, "{id}: {text}");
        assert!(lines.iter().any(|line| line == "G53 G0 Z-100.0000"), "{id}: tool 2 starts 40 + 10 above the setter: {text}");
        assert_eq!(lines.iter().filter(|line| line.starts_with("G38.2")).count(), 3, "{id}");
        verify(&program, &text, id);
    }
}

#[test]
fn probe_mode_refuses_a_tool_without_approx_length() {
    let program = three_change_program();
    let mut setup = probe_setup();
    setup.approx_lengths.remove(&2);
    let post = builtin("linuxcnc").expect("post");
    let err = post_program_with(&program, &post, &options(), &setup).expect_err("missing approx_length").to_string();
    assert!(err.contains("tool 2 has no approx_length"), "{err}");
}

#[test]
fn probe_mode_refuses_invalid_or_unsafe_probe_values() {
    let program = three_change_program();
    let post = builtin("linuxcnc").expect("post");
    for (name, change) in [
        ("feed", ProbeSetup { x: 0.0, y: 0.0, setter_z: -150.0, clearance: 10.0, overtravel: 15.0, feed: 0.0 }),
        ("clearance", ProbeSetup { x: 0.0, y: 0.0, setter_z: -150.0, clearance: -1.0, overtravel: 15.0, feed: 100.0 }),
        ("overtravel", ProbeSetup { x: 0.0, y: 0.0, setter_z: -150.0, clearance: 10.0, overtravel: f64::NAN, feed: 100.0 }),
    ] {
        let mut setup = probe_setup();
        setup.length = ToolLength::Probe(change);
        let err = post_program_with(&program, &post, &options(), &setup).expect_err(name).to_string();
        assert!(err.contains(name), "{name}: {err}");
    }
    // A probe start above the retract height would rapid into the top of travel.
    let mut setup = probe_setup();
    setup.length = ToolLength::Probe(ProbeSetup { x: 0.0, y: 0.0, setter_z: -20.0, clearance: 10.0, overtravel: 15.0, feed: 100.0 });
    let err = post_program_with(&program, &post, &options(), &setup).expect_err("start above retract").to_string();
    assert!(err.contains("above the tool-change retract"), "{err}");
}

#[test]
fn mach_posts_refuse_a_campanion_probe_cycle() {
    let program = three_change_program();
    for id in ["mach3", "mach4"] {
        let post = builtin(id).expect("post");
        assert!(!post.can_probe_tool_length());
        let err = post_program_with(&program, &post, &options(), &probe_setup()).expect_err(id).to_string();
        assert!(err.contains("cannot write a CAMpanion tool-length probe"), "{id}: {err}");
    }
}

#[test]
fn posts_without_the_sequence_keep_their_output_and_refuse_machine_values() {
    let program = three_change_program();
    let post = builtin("haas").expect("haas");
    let text = post_program(&program, &post, &options()).expect("haas");
    assert!(!text.contains("G53"), "{text}");
    assert_eq!(text.matches("G43 H").count(), 3, "{text}");
    let setup = ToolChangeSetup { retract_z: Some(-5.0), ..Default::default() };
    let err = post_program_with(&program, &post, &options(), &setup).expect_err("haas with tool_change").to_string();
    assert!(err.contains("no safe tool-change sequence"), "{err}");
}

#[test]
fn spindle_and_coolant_stop_before_the_change_and_restart_after_with_user_dwell() {
    let feeds = Feeds::try_new(300.0, None, None, None, None).expect("feeds");
    let blocks = vec![
        ClBlock::Event(Event::ToolChange { tool_id: 1, head: None }),
        rapid(0.0, 0.0, 5.0),
        spindle_on(12000.0),
        ClBlock::Event(Event::Coolant { mode: CoolantMode::Flood }),
        cut(0.0, 0.0, -1.0),
        rapid(0.0, 0.0, 5.0),
        // No process-off or coolant-off from the program: the change must stop both itself.
        ClBlock::Event(Event::ToolChange { tool_id: 2, head: None }),
        rapid(10.0, 0.0, 5.0),
        spindle_on(12000.0),
        cut(10.0, 0.0, -1.0),
        rapid(10.0, 0.0, 5.0),
        spindle_off(),
        ClBlock::Event(Event::Coolant { mode: CoolantMode::Off }),
    ];
    let path = ClPath::try_new(None, None, CompensationMode::Off, feeds, None, Vec::new(), blocks).expect("path");
    let tools = vec![Tool::try_new(1, None, Some(6.0), None).expect("tool"), Tool::try_new(2, None, Some(3.0), None).expect("tool")];
    let program = Program::try_new(Some("hold".into()), tools, None, vec![path], Vec::new(), Vec::new(), None).expect("program");
    let setup = ToolChangeSetup { spin_up_dwell: Some(2.0), ..Default::default() };
    let post = builtin("linuxcnc").expect("post");
    let text = post_program_with(&program, &post, &options(), &setup).expect("post");
    let lines = bodies(&text);
    let second = lines.iter().position(|line| line == "T2 M6").expect("T2 M6");
    assert_eq!(
        &lines[second - 3..second + 6],
        ["M5", "M9", "G53 G0 Z0.0000", "T2 M6", "G43 H2", "M8", "M3 S12000", "G4 P2.000", "G0 X10.0000 Y0.0000"],
        "{text}"
    );
    // The first change also dwells once after the program starts the spindle.
    let first = lines.iter().position(|line| line == "M3 S12000").expect("first M3");
    assert_eq!(lines.get(first + 1).map(String::as_str), Some("G4 P2.000"), "{text}");
    verify(&program, &text, "linuxcnc");
}

#[test]
fn a_feed_straight_after_a_change_is_refused() {
    let feeds = Feeds::try_new(300.0, None, None, None, None).expect("feeds");
    let blocks = vec![ClBlock::Event(Event::ToolChange { tool_id: 1, head: None }), cut(0.0, 0.0, -1.0)];
    let path = ClPath::try_new(None, None, CompensationMode::Off, feeds, None, Vec::new(), blocks).expect("path");
    let program =
        Program::try_new(None, vec![Tool::try_new(1, None, Some(6.0), None).expect("tool")], None, vec![path], Vec::new(), Vec::new(), None)
            .expect("program");
    for id in SAFE_POSTS {
        let post = builtin(id).expect("post");
        let err = post_program(&program, &post, &options()).expect_err(id).to_string();
        assert!(err.contains("first move after a tool change must be a rapid"), "{id}: {err}");
    }
}

#[test]
fn audit_and_read_back_refuse_a_hand_edited_probe_expression() {
    let program = three_change_program();
    let post = builtin("linuxcnc").expect("post");
    let text = post_program_with(&program, &post, &options(), &probe_setup()).expect("post");
    // An expression that is not this post's template is not silently skipped.
    let edited = text.replacen("G10 L1 P1 Z[#5063+#5023-#5422-[-150.0000]]", "G10 L1 P1 Z[#5063+1]", 1);
    assert!(read_back(&edited, &post).is_err());
    assert!(audit(&edited, &post).is_err());
}
