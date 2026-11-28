//! Head change on a multi-head machine: process off, machine retract, the user's corridor, park,
//! activate and offset lines, then X Y and Z. Read-back and audit skip the user's lines. Also the
//! generic-output notice.

#![allow(clippy::expect_used)]

use std::collections::BTreeMap;

use campanion_ir::{
    ClBlock, ClMotion, ClPath, CompensationMode, CoolantMode, Event, Feeds, MoveRole, Pose, ProcessKind, ProcessParams, Program, Tool, Vec3,
};
use campanion_post::{
    GENERIC_OUTPUT_NOTICE, HeadChangeSetup, HeadSetup, PostOptions, PostSetup, audit, builtin, compare, load_post, post_program, post_program_setup,
    read_back,
};

fn pose(x: f64, y: f64, z: f64) -> Pose {
    Pose::new(Vec3::new(x, y, z).expect("point"), Vec3::Z).expect("pose")
}

fn rapid(x: f64, y: f64, z: f64) -> ClBlock {
    ClBlock::Motion(ClMotion::Rapid { to: pose(x, y, z), feed: None })
}

fn cut(x: f64, y: f64, z: f64) -> ClBlock {
    ClBlock::Motion(ClMotion::Linear { to: pose(x, y, z), feed: 900.0, role: MoveRole::Cut, power: None, extrude_mm: None })
}

fn torch_on() -> ClBlock {
    ClBlock::Event(Event::ProcessOn { process: ProcessKind::Torch, params: ProcessParams::new() })
}

fn head_change(from: Option<&str>, to: &str) -> ClBlock {
    ClBlock::Event(Event::HeadChange { from: from.map(str::to_string), to: to.to_string() })
}

/// Plasma, laser, plasma. The second path leaves its process and coolant on, so the head change
/// has to turn them off itself.
fn program() -> Program {
    let feeds = Feeds::try_new(900.0, None, None, None, None).expect("feeds");
    let heads = ["plasma", "laser", "plasma"];
    let mut paths = Vec::new();
    for (index, head) in heads.into_iter().enumerate() {
        let x = 20.0 * (index as f64 + 1.0);
        let mut blocks = vec![head_change(if index == 0 { None } else { Some(heads[index - 1]) }, head), rapid(x, 10.0, 5.0)];
        if index == 1 {
            blocks.push(ClBlock::Event(Event::Coolant { mode: CoolantMode::Flood }));
        }
        blocks.extend([torch_on(), cut(x, 10.0, 0.0), cut(x + 5.0, 10.0, 0.0)]);
        if index != 1 {
            blocks.extend([ClBlock::Event(Event::ProcessOff { process: ProcessKind::Torch }), rapid(x + 5.0, 10.0, 5.0)]);
        }
        paths.push(ClPath::try_new(Some(format!("op{index}")), Some(1), CompensationMode::Off, feeds, None, Vec::new(), blocks).expect("path"));
    }
    let tools = vec![Tool::try_new(1, None, None, Some(1.5)).expect("tool")];
    Program::try_new(Some("heads".into()), tools, None, paths, Vec::new(), Vec::new(), None).expect("program")
}

fn setup() -> PostSetup {
    let mut heads = BTreeMap::new();
    heads.insert(
        "plasma".to_string(),
        HeadSetup {
            retract_z: Some(-3.0),
            corridor: Vec::new(),
            park: vec!["M65 P1".into()],
            activate: vec!["M64 P0".into()],
            offset: vec!["G54".into()],
        },
    );
    heads.insert(
        "laser".to_string(),
        HeadSetup {
            retract_z: None,
            corridor: vec![[100.0, 250.0]],
            park: Vec::new(),
            activate: vec!["M64 P1".into()],
            offset: vec!["G10 L2 P2 X10 Y20".into(), "G55".into()],
        },
    );
    PostSetup { heads: HeadChangeSetup { heads }, ..Default::default() }
}

fn options() -> PostOptions {
    PostOptions { arc_tolerance: 0.01 }
}

fn bodies(text: &str) -> Vec<String> {
    text.lines()
        .map(|line| match line.trim().strip_prefix('N') {
            Some(rest) if rest.starts_with(|c: char| c.is_ascii_digit()) => {
                rest.trim_start_matches(|c: char| c.is_ascii_digit()).trim_start().to_string()
            }
            _ => line.trim().to_string(),
        })
        .collect()
}

fn block_after<'a>(lines: &'a [String], marker: &str, count: usize) -> &'a [String] {
    let start = lines.iter().position(|line| line == marker).expect("head-change marker in the output");
    &lines[start..start + count]
}

#[test]
fn linuxcnc_writes_the_sequence_and_reads_back() {
    let post = builtin("linuxcnc").expect("post");
    let program = program();
    let text = post_program_setup(&program, &post, &options(), &setup()).expect("post");
    let lines = bodies(&text);
    // Program start: first head's retract, activate and offset; no park (no head was working).
    assert_eq!(
        block_after(&lines, "(HEAD CHANGE TO plasma)", 5),
        ["(HEAD CHANGE TO plasma)", "G53 G0 Z-3.0000", "M64 P0", "G54", "(END HEAD CHANGE)"]
    );
    // Plasma to laser: plasma retract Z, laser corridor, plasma park, laser activate, both offset lines.
    assert_eq!(
        block_after(&lines, "(HEAD CHANGE plasma TO laser)", 10),
        [
            "(HEAD CHANGE plasma TO laser)",
            "G53 G0 Z-3.0000",
            "G53 G0 X100.0000 Y250.0000",
            "M65 P1",
            "M64 P1",
            "G10 L2 P2 X10 Y20",
            "G55",
            "(END HEAD CHANGE)",
            "G0 X40.0000 Y10.0000",
            "X40.0000 Y10.0000 Z5.0000",
        ]
    );
    // Laser to plasma: the laser left its process and flood on. Both stop before the block, and
    // the laser has no retract_z, so machine Z0 (top of travel) is written.
    let start = lines.iter().position(|line| line == "(HEAD CHANGE laser TO plasma)").expect("third change");
    assert_eq!(lines[start - 2..start], ["M5".to_string(), "M9".to_string()]);
    assert_eq!(lines[start + 1], "G53 G0 Z0.0000");
    let moves = read_back(&text, &post).expect("read back");
    compare(&program, &moves, 0.01, &post).expect("compare");
    audit(&text, &post).expect("audit");
}

#[test]
fn plasma_and_grbl_posts_write_head_changes_and_audit_passes() {
    for id in ["plasma", "grbl", "linuxcnc_router"] {
        let post = builtin(id).expect("post");
        let program = program();
        let text = post_program_setup(&program, &post, &options(), &setup()).unwrap_or_else(|err| panic!("{id}: {err}"));
        assert_eq!(text.matches("HEAD CHANGE ").count(), 3, "{id}\n{text}");
        assert_eq!(text.matches("END HEAD CHANGE").count(), 3, "{id}\n{text}");
        let moves = read_back(&text, &post).unwrap_or_else(|err| panic!("{id}: {err}"));
        compare(&program, &moves, 0.01, &post).unwrap_or_else(|err| panic!("{id}: {err}"));
        audit(&text, &post).unwrap_or_else(|err| panic!("{id}: audit {err}"));
    }
}

#[test]
fn head_change_refuses_missing_values_and_posts_without_a_sequence() {
    let program = program();
    let post = builtin("plasma").expect("post");
    let err = post_program_setup(&program, &post, &options(), &PostSetup::default()).expect_err("no setup");
    assert!(err.to_string().contains("head `plasma` has no head_change setup in the machine profile"), "{err}");
    let mut no_offset = setup();
    no_offset.heads.heads.get_mut("laser").expect("laser").offset.clear();
    let err = post_program_setup(&program, &post, &options(), &no_offset).expect_err("no offset");
    assert!(err.to_string().contains("head `laser` has no head_change offset lines"), "{err}");
    let mut bad = setup();
    bad.heads.heads.get_mut("laser").expect("laser").park = vec!["G0 X0\nM30".into()];
    assert!(post_program_setup(&program, &post, &options(), &bad).is_err());
    for id in ["fanuc", "haas", "mach3", "grbl_laser", "oxyfuel", "waterjet"] {
        let post = builtin(id).expect("post");
        assert!(!post.has_head_change(), "{id}");
        let err = post_program_setup(&program, &post, &options(), &setup()).expect_err(id);
        assert!(err.to_string().contains("has no head-change sequence"), "{id}: {err}");
    }
    // Plain posting has no head setups at all.
    assert!(post_program(&program, &builtin("linuxcnc").expect("post"), &options()).is_err());
}

#[test]
fn read_back_refuses_an_unclosed_head_change() {
    let post = builtin("plasma").expect("post");
    let text = post_program_setup(&program(), &post, &options(), &setup()).expect("post");
    let cut = text.replacen("(END HEAD CHANGE)", "(note)", 1);
    assert!(read_back(&cut, &post).is_err());
    assert!(audit(&cut, &post).is_err());
}

#[test]
fn post_definition_head_change_is_checked() {
    let linuxcnc = include_str!("../posts/linuxcnc.json");
    let edit = |from: &str, to: &str| load_post(&linuxcnc.replace(from, to));
    assert!(edit(r#""waypoint": ["G53 G0 X{x} Y{y}"]"#, r#""waypoint": ["G53 G0 X{x}"]"#).is_err());
    assert!(
        edit(
            r#""retract": ["G53 G0 Z{retract_z}"],
    "waypoint""#,
            r#""retract": ["G53 G0 Z0"],
    "waypoint""#
        )
        .is_err()
    );
    assert!(edit(r#""comments": { "style": "paren" }"#, r#""comments": { "style": "none" }"#).is_err());
    assert!(edit(r#""waypoint": ["G53 G0 X{x} Y{y}"]"#, r#""waypoint": ["G53 G0 X{x} Y{y} T{tool}"]"#).is_err());
}

#[test]
fn generic_notice_follows_the_header_without_sequence_numbers() {
    let feeds = Feeds::try_new(900.0, None, None, None, None).expect("feeds");
    let path = ClPath::try_new(
        Some("cut".into()),
        Some(1),
        CompensationMode::Off,
        feeds,
        None,
        Vec::new(),
        vec![
            rapid(0.0, 0.0, 5.0),
            torch_on(),
            cut(10.0, 0.0, 0.0),
            ClBlock::Event(Event::ProcessOff { process: ProcessKind::Torch }),
            rapid(10.0, 0.0, 5.0),
        ],
    )
    .expect("path");
    let tools = vec![Tool::try_new(1, None, None, Some(1.5)).expect("tool")];
    let program = Program::try_new(Some("plate".into()), tools, None, vec![path], Vec::new(), Vec::new(), None).expect("program");
    let generic = PostSetup { generic: true, ..Default::default() };
    for id in ["plasma", "fanuc", "grbl_laser", "haas"] {
        let post = builtin(id).expect("post");
        let plain = post_program(&program, &post, &options()).expect("plain");
        let text = post_program_setup(&program, &post, &options(), &generic).expect("generic");
        let notice: String = GENERIC_OUTPUT_NOTICE.iter().map(|line| format!("({line})\n")).collect();
        assert_eq!(text.replacen(&notice, "", 1), plain, "{id}: only the notice differs");
        let at = text.find(&notice).expect("notice");
        // Right after the header: the first line of the first toolpath follows it.
        assert!(text[at + notice.len()..].lines().next().expect("next").contains("toolpath"), "{id}\n{text}");
        if post.is_lathe() {
            continue;
        }
        let moves = read_back(&text, &post).expect("read back");
        compare(&program, &moves, 0.01, &post).expect("compare");
        audit(&text, &post).unwrap_or_else(|err| panic!("{id}: {err}"));
    }
}
