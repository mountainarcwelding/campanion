//! `campanion fff` end to end: golden G-code for both extruder posts, read-back, refusals.
//! Every printer, filament and process value here is an example value for tests only. Nothing
//! here has been printed.

#![allow(clippy::unwrap_used, clippy::expect_used)]

use std::path::{Path, PathBuf};
use std::process::{Command, Output};

use serde_json::{Value, json};

fn tmp(name: &str) -> PathBuf {
    let dir = std::env::var_os("CARGO_TARGET_TMPDIR").map(PathBuf::from).unwrap_or_else(std::env::temp_dir).join("fff_e2e").join(name);
    std::fs::create_dir_all(&dir).expect("tmp dir");
    dir
}

fn examples() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples/fff")
}

fn run(args: &[&str]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_campanion")).args(args).env("CAMPANION_CONFIG_DIR", tmp("config")).output().expect("run campanion")
}

fn text(out: &Output) -> String {
    format!("{}{}", String::from_utf8_lossy(&out.stdout), String::from_utf8_lossy(&out.stderr))
}

/// Binary STL of an axis-aligned box.
fn box_stl(path: &Path, size: [f32; 3]) {
    let [x, y, z] = size;
    let v = [[0.0, 0.0, 0.0], [x, 0.0, 0.0], [x, y, 0.0], [0.0, y, 0.0], [0.0, 0.0, z], [x, 0.0, z], [x, y, z], [0.0, y, z]];
    let faces = [(0, 3, 2), (0, 2, 1), (4, 5, 6), (4, 6, 7), (0, 1, 5), (0, 5, 4), (1, 2, 6), (1, 6, 5), (2, 3, 7), (2, 7, 6), (3, 0, 4), (3, 4, 7)];
    let mut bytes = vec![0u8; 80];
    bytes.extend_from_slice(&(faces.len() as u32).to_le_bytes());
    for (a, b, c) in faces {
        bytes.extend_from_slice(&[0u8; 12]);
        for i in [a, b, c] {
            for coord in v[i] {
                bytes.extend_from_slice(&f32::to_le_bytes(coord));
            }
        }
        bytes.extend_from_slice(&[0u8; 2]);
    }
    std::fs::write(path, bytes).expect("write stl");
}

fn read_json(path: &Path) -> Value {
    serde_json::from_str(&std::fs::read_to_string(path).expect("read")).expect("json")
}

/// A 10 x 10 x 1 mm box job on the example printer. Returns the job path.
fn cube_job(dir: &Path, post: &str, edit: impl FnOnce(&mut Value, &mut Value, &mut Value)) -> PathBuf {
    box_stl(&dir.join("cube10.stl"), [10.0, 10.0, 1.0]);
    let mut job = read_json(&examples().join("example.fff.json"));
    let mut machine = read_json(&examples().join("example_printer.machine.json"));
    let mut filament = read_json(&examples().join("example_pla.filament.json"));
    job["model"] = json!("cube10.stl");
    job["name"] = json!("cube10");
    job["post"] = json!(post);
    job["machine"] = json!({ "path": "printer.machine.json", "head": "e0" });
    job["filament"] = json!("pla.filament.json");
    edit(&mut job, &mut machine, &mut filament);
    std::fs::write(dir.join("printer.machine.json"), serde_json::to_string_pretty(&machine).unwrap()).unwrap();
    std::fs::write(dir.join("pla.filament.json"), serde_json::to_string_pretty(&filament).unwrap()).unwrap();
    let path = dir.join("cube.fff.json");
    std::fs::write(&path, serde_json::to_string_pretty(&job).unwrap()).unwrap();
    path
}

fn golden(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/golden").join(name)
}

fn check_golden(name: &str, gcode: &str) {
    let normalized = gcode.replace(env!("CARGO_PKG_VERSION"), "{version}");
    let path = golden(name);
    if std::env::var("UPDATE_GOLDEN").ok().as_deref() == Some("1") {
        std::fs::write(&path, &normalized).unwrap();
    } else {
        let want = std::fs::read_to_string(&path).expect("golden file (UPDATE_GOLDEN=1 creates it)");
        assert_eq!(normalized, want, "{name} differs from its golden file (UPDATE_GOLDEN=1 to regenerate after review)");
    }
}

#[test]
fn marlin_absolute_e_matches_golden_and_writes_ir_v3() {
    let dir = tmp("marlin");
    let job = cube_job(&dir, "marlin_fff", |_, _, _| {});
    let out_path = dir.join("cube.gcode");
    let ir_path = dir.join("cube.ir.json");
    let out = run(&["fff", job.to_str().unwrap(), "-o", out_path.to_str().unwrap(), "--ir", ir_path.to_str().unwrap()]);
    assert!(out.status.success(), "{}", text(&out));
    let report = String::from_utf8_lossy(&out.stdout);
    assert!(report.contains("layers: 5"), "{report}");
    assert!(report.contains("checks: passed"), "{report}");
    let gcode = std::fs::read_to_string(&out_path).unwrap();
    assert!(gcode.contains("M82\n") && !gcode.contains("M83\n"));
    assert!(gcode.contains("not yet proven on a printer"));
    let after_start = gcode.split("; start_gcode end").nth(1).expect("start");
    assert!(after_start.contains("G0 Z5 F600\n"), "{after_start}");
    let combined = after_start.lines().any(|l| l.starts_with("G0") && l.contains('X') && l.contains('Z'));
    assert!(!combined, "first approach must not combine X/Y and Z:\n{after_start}");
    check_golden("fff_cube10.marlin_fff.gcode", &gcode);
    let ir = std::fs::read_to_string(&ir_path).unwrap();
    assert!(ir.contains("\"campanion-ir/3\""));
    assert!(ir.contains("\"extrude_mm\""));
}

#[test]
fn prusa_relative_e_with_printer_checks_matches_golden() {
    let dir = tmp("prusa");
    let job = cube_job(&dir, "prusa_fff", |_, machine, _| {
        machine["heads"][0]["fff"]["e_mode"] = json!("relative");
        machine["heads"][0]["post"] = json!("prusa_fff");
    });
    let out = run(&["fff", job.to_str().unwrap()]);
    assert!(out.status.success(), "{}", text(&out));
    let gcode = String::from_utf8_lossy(&out.stdout).to_string();
    assert!(String::from_utf8_lossy(&out.stderr).contains("checks: passed"));
    assert!(gcode.contains("M83\n"));
    assert!(gcode.contains("M862.3 P\"EXAMPLE\"\nM862.1 P0.4\n"));
    assert!(gcode.contains("M73 P0 R"));
    check_golden("fff_cube10.prusa_fff.gcode", &gcode);
}

#[test]
fn run_dispatches_an_fff_job() {
    let dir = tmp("run");
    let job = cube_job(&dir, "marlin_fff", |_, _, _| {});
    let out_path = dir.join("run.gcode");
    let out = run(&["run", job.to_str().unwrap(), "-o", out_path.to_str().unwrap()]);
    assert!(out.status.success(), "{}", text(&out));
    assert!(std::fs::read_to_string(&out_path).unwrap().contains(";LAYER 4 Z 1"));
}

#[test]
fn every_missing_value_is_listed_at_once() {
    let dir = tmp("missing");
    let job = cube_job(&dir, "marlin_fff", |job, _, _| {
        let p = job["process"].as_object_mut().unwrap();
        p.remove("layer_height");
        p.remove("seam");
        p.remove("top_fill");
        p["infill"].as_object_mut().unwrap().remove("pattern");
        p["speeds"].as_object_mut().unwrap().remove("travel");
        job.as_object_mut().unwrap().remove("placement");
    });
    let out = run(&["fff", job.to_str().unwrap()]);
    assert!(!out.status.success());
    let msg = text(&out);
    for key in [
        "process.layer_height",
        "process.seam",
        "process.top_fill",
        "process.infill.pattern",
        "process.speeds.travel",
        "placement",
        "no defaults are used",
    ] {
        assert!(msg.contains(key), "{key} not in: {msg}");
    }
    let dir = tmp("missing-filament");
    let job = cube_job(&dir, "marlin_fff", |_, _, filament| {
        let f = filament.as_object_mut().unwrap();
        f.remove("retract");
        f.remove("nozzle_temp");
    });
    let out = run(&["fff", job.to_str().unwrap()]);
    assert!(!out.status.success());
    let msg = text(&out);
    assert!(msg.contains("retract") && msg.contains("nozzle_temp"), "{msg}");
}

#[test]
fn machine_and_filament_mismatches_are_refused() {
    let dir = tmp("diameter");
    let job = cube_job(&dir, "marlin_fff", |_, _, filament| filament["diameter"] = json!(2.85));
    let msg = text(&run(&["fff", job.to_str().unwrap()]));
    assert!(msg.contains("takes 1.75 mm filament"), "{msg}");

    let dir = tmp("no-fff-block");
    let job = cube_job(&dir, "marlin_fff", |_, machine, _| {
        machine["heads"][0].as_object_mut().unwrap().remove("fff");
    });
    let msg = text(&run(&["fff", job.to_str().unwrap()]));
    assert!(msg.contains("has no `fff` block"), "{msg}");

    let dir = tmp("no-z-max");
    let job = cube_job(&dir, "marlin_fff", |_, machine, _| {
        machine["work_area"].as_object_mut().unwrap().remove("z_max");
    });
    let msg = text(&run(&["fff", job.to_str().unwrap()]));
    assert!(msg.contains("work_area.z_max"), "{msg}");

    let dir = tmp("mill-post");
    let job = cube_job(&dir, "linuxcnc", |_, _, _| {});
    let msg = text(&run(&["fff", job.to_str().unwrap()]));
    assert!(msg.contains("is not an extruder post"), "{msg}");
}

#[test]
fn a_part_off_the_bed_is_refused_and_nothing_is_written() {
    let dir = tmp("off-bed");
    let job = cube_job(&dir, "marlin_fff", |job, _, _| job["placement"] = json!({ "x": 2.0, "y": 110.0 }));
    let out_path = dir.join("never.gcode");
    let out = run(&["fff", job.to_str().unwrap(), "-o", out_path.to_str().unwrap()]);
    assert!(!out.status.success());
    let msg = text(&out);
    assert!(msg.contains("FFF checks failed") && msg.contains("outside the bed"), "{msg}");
    assert!(!out_path.exists());
}

#[test]
fn fahrenheit_temperatures_are_converted_exactly() {
    let dir = tmp("fahrenheit");
    let job = cube_job(&dir, "marlin_fff", |_, _, filament| {
        filament["temp_unit"] = json!("F");
        filament["nozzle_temp"] = json!(410);
        filament["nozzle_temp_first_layer"] = json!(419);
        filament["bed_temp"] = json!(140);
        filament["bed_temp_first_layer"] = json!(140);
    });
    let out = run(&["fff", job.to_str().unwrap()]);
    assert!(out.status.success(), "{}", text(&out));
    let gcode = String::from_utf8_lossy(&out.stdout);
    assert!(gcode.contains("M109 S215\n") && gcode.contains("M190 S60\n") && gcode.contains("M104 S210\n"), "{gcode}");
}

#[test]
fn step_input_needs_solidcraft() {
    let dir = tmp("step");
    let job = cube_job(&dir, "marlin_fff", |job, _, _| job["model"] = json!("part.step"));
    std::fs::write(dir.join("part.step"), "ISO-10303-21;\nEND-ISO-10303-21;\n").unwrap();
    let out = Command::new(env!("CARGO_BIN_EXE_campanion"))
        .args(["fff", job.to_str().unwrap()])
        .env("CAMPANION_CONFIG_DIR", tmp("config"))
        .env("CAMPANION_SOLIDCRAFT_CLI", dir.join("missing-solidcraft-cli"))
        .env("PATH", "")
        .output()
        .unwrap();
    assert!(!out.status.success());
    assert!(text(&out).contains("solidcraft-cli"), "{}", text(&out));
}

#[test]
fn the_shipped_example_job_slices_and_checks_clean() {
    let out = run(&["fff", examples().join("example.fff.json").to_str().unwrap(), "-o", tmp("example").join("example.gcode").to_str().unwrap()]);
    assert!(out.status.success(), "{}", text(&out));
    let report = String::from_utf8_lossy(&out.stdout);
    assert!(report.contains("layers: 50") && report.contains("checks: passed"), "{report}");
}

#[test]
fn approach_height_is_required_when_zhop_is_absent() {
    let dir = tmp("no-approach");
    let job = cube_job(&dir, "marlin_fff", |job, _, _| {
        job["process"].as_object_mut().unwrap().remove("zhop");
        job["process"].as_object_mut().unwrap().remove("approach_height");
    });
    let out = run(&["fff", job.to_str().unwrap()]);
    assert!(!out.status.success());
    let msg = text(&out);
    assert!(msg.contains("approach_height"), "{msg}");
}

/// A 10 x 10 x 2.4 mm box (12 layers: bottoms, sparse infill, tops) with F2 options.
fn tall_job(name: &str, edit: impl FnOnce(&mut serde_json::Map<String, Value>)) -> (PathBuf, PathBuf) {
    let dir = tmp(name);
    let job = cube_job(&dir, "marlin_fff", |job, _, _| edit(job["process"].as_object_mut().unwrap()));
    box_stl(&dir.join("cube10.stl"), [10.0, 10.0, 2.4]);
    (dir, job)
}

#[test]
fn grid_infill_monotonic_tops_and_a_seam_hint_match_golden() {
    let (dir, job) = tall_job("f2-grid", |p| {
        p["infill"]["pattern"] = json!("grid");
        p.insert("top_fill".into(), json!("monotonic"));
        p.insert("seam".into(), json!("hint"));
        p.insert("seam_point".into(), json!([200.0, 200.0]));
    });
    let out_path = dir.join("f2.gcode");
    let out = run(&["fff", job.to_str().unwrap(), "-o", out_path.to_str().unwrap()]);
    assert!(out.status.success(), "{}", text(&out));
    assert!(String::from_utf8_lossy(&out.stdout).contains("checks: passed"));
    check_golden("fff_box_f2.marlin_fff.gcode", &std::fs::read_to_string(&out_path).unwrap());
}

#[test]
fn gyroid_infill_and_random_and_nearest_seams_pass_the_checks() {
    for (name, seam, extra) in [("f2-gyroid", "random", Some(("seam_seed", json!(42)))), ("f2-nearest", "nearest", None)] {
        let (dir, job) = tall_job(name, |p| {
            p["infill"]["pattern"] = json!("gyroid");
            p.insert("seam".into(), json!(seam));
            if let Some((k, v)) = extra {
                p.insert(k.into(), v);
            }
        });
        let out_path = dir.join("f2.gcode");
        let out = run(&["fff", job.to_str().unwrap(), "-o", out_path.to_str().unwrap()]);
        assert!(out.status.success(), "{}", text(&out));
        assert!(String::from_utf8_lossy(&out.stdout).contains("checks: passed"), "{}", text(&out));
        let gcode = std::fs::read_to_string(&out_path).unwrap();
        assert!(gcode.contains(";TYPE:Internal infill") || gcode.contains("infill"), "no infill in {name}");
        // Repeatable for the same job.
        let again = dir.join("again.gcode");
        assert!(run(&["fff", job.to_str().unwrap(), "-o", again.to_str().unwrap()]).status.success());
        assert_eq!(gcode, std::fs::read_to_string(&again).unwrap());
    }
}

#[test]
fn f2_options_refuse_missing_or_bad_values() {
    let cases: Vec<(&str, Box<dyn Fn(&mut serde_json::Map<String, Value>)>, &str)> = vec![
        (
            "f2-no-seed",
            Box::new(|p| {
                p.insert("seam".into(), json!("random"));
            }),
            "process.seam_seed",
        ),
        (
            "f2-no-point",
            Box::new(|p| {
                p.insert("seam".into(), json!("hint"));
            }),
            "process.seam_point",
        ),
        (
            "f2-bad-point",
            Box::new(|p| {
                p.insert("seam".into(), json!("hint"));
                p.insert("seam_point".into(), json!([1.0]));
            }),
            "seam_point must be [x, y]",
        ),
        (
            "f2-stray-seed",
            Box::new(|p| {
                p.insert("seam_seed".into(), json!(3));
            }),
            "seam_seed is only used",
        ),
        (
            "f2-bad-pattern",
            Box::new(|p| {
                p["infill"]["pattern"] = json!("honeycomb");
            }),
            "process.infill.pattern must be",
        ),
        (
            "f2-bad-top",
            Box::new(|p| {
                p.insert("top_fill".into(), json!("concentric"));
            }),
            "process.top_fill must be",
        ),
    ];
    for (name, edit, want) in cases {
        let (_, job) = tall_job(name, |p| edit(p));
        let out = run(&["fff", job.to_str().unwrap()]);
        assert!(!out.status.success(), "{name}");
        assert!(text(&out).contains(want), "{name}: {}", text(&out));
    }
}

#[test]
fn wipe_retracts_while_moving_and_reads_back_clean_on_both_posts() {
    let (dir, job) = tall_job("f3-wipe-marlin", |p| {
        p.insert("wipe".into(), json!({"distance": 1.5}));
    });
    let out_path = dir.join("wipe.gcode");
    let out = run(&["fff", job.to_str().unwrap(), "-o", out_path.to_str().unwrap()]);
    assert!(out.status.success(), "{}", text(&out));
    assert!(String::from_utf8_lossy(&out.stdout).contains("checks: passed"), "{}", text(&out));
    let gcode = std::fs::read_to_string(&out_path).unwrap();
    // Marlin absolute E: a wipe move carries X/Y and an E lower than the one before it.
    let mut last_e = 0.0_f64;
    let mut wipes = 0;
    for line in gcode.lines() {
        let words: Vec<&str> = line.split(';').next().unwrap_or("").split_whitespace().collect();
        if words.first() == Some(&"G92") {
            last_e = 0.0;
        }
        if words.first() != Some(&"G1") {
            continue;
        }
        let e = words.iter().find_map(|w| w.strip_prefix('E')).and_then(|v| v.parse::<f64>().ok());
        let moves = words.iter().any(|w| w.starts_with('X') || w.starts_with('Y'));
        if let Some(e) = e {
            if moves && e < last_e - 1e-9 {
                wipes += 1;
            }
            last_e = e;
        }
    }
    assert!(wipes > 5, "{wipes} wipe moves");
    check_golden("fff_box_wipe.marlin_fff.gcode", &gcode);

    let dir = tmp("f3-wipe-prusa");
    let job = cube_job(&dir, "prusa_fff", |job, machine, _| {
        job["process"]["wipe"] = json!({"distance": 1.5});
        machine["heads"][0]["fff"]["e_mode"] = json!("relative");
        machine["heads"][0]["post"] = json!("prusa_fff");
    });
    box_stl(&dir.join("cube10.stl"), [10.0, 10.0, 2.4]);
    let out = run(&["fff", job.to_str().unwrap()]);
    assert!(out.status.success(), "{}", text(&out));
    assert!(String::from_utf8_lossy(&out.stderr).contains("checks: passed"), "{}", text(&out));
    let gcode = String::from_utf8_lossy(&out.stdout).to_string();
    let relative_wipe = gcode.lines().any(|l| l.starts_with("G1 X") && l.contains(" E-"));
    assert!(relative_wipe, "no relative-E wipe move");
}

#[test]
fn a_bad_wipe_distance_is_refused() {
    for (name, wipe, needle) in [
        ("f3-wipe-zero", json!({"distance": 0}), "process.wipe.distance"),
        ("f3-wipe-missing", json!({}), "process.wipe.distance"),
        ("f3-wipe-stray", json!({"distance": 1, "speed": 30}), "process.wipe.speed"),
    ] {
        let (_dir, job) = tall_job(name, |p| {
            p.insert("wipe".into(), wipe.clone());
        });
        let out = run(&["fff", job.to_str().unwrap()]);
        assert!(!out.status.success(), "{name} was accepted");
        let msg = text(&out);
        assert!(msg.contains(needle), "{name}: {msg}");
    }
}

/// Binary STL of several axis-aligned boxes, each `(min, max)`.
fn boxes_stl(path: &Path, boxes: &[([f32; 3], [f32; 3])]) {
    let faces = [(0, 3, 2), (0, 2, 1), (4, 5, 6), (4, 6, 7), (0, 1, 5), (0, 5, 4), (1, 2, 6), (1, 6, 5), (2, 3, 7), (2, 7, 6), (3, 0, 4), (3, 4, 7)];
    let mut bytes = vec![0u8; 80];
    bytes.extend_from_slice(&((faces.len() * boxes.len()) as u32).to_le_bytes());
    for (lo, hi) in boxes {
        let v = [
            [lo[0], lo[1], lo[2]],
            [hi[0], lo[1], lo[2]],
            [hi[0], hi[1], lo[2]],
            [lo[0], hi[1], lo[2]],
            [lo[0], lo[1], hi[2]],
            [hi[0], lo[1], hi[2]],
            [hi[0], hi[1], hi[2]],
            [lo[0], hi[1], hi[2]],
        ];
        for (a, b, c) in faces {
            bytes.extend_from_slice(&[0u8; 12]);
            for i in [a, b, c] {
                for coord in v[i] {
                    bytes.extend_from_slice(&f32::to_le_bytes(coord));
                }
            }
            bytes.extend_from_slice(&[0u8; 2]);
        }
    }
    std::fs::write(path, bytes).expect("write stl");
}

/// Two pillars under a deck: the deck's first layer is a bridge. Example values for tests only.
fn bridge_job(name: &str, bridge: Option<Value>) -> (PathBuf, PathBuf) {
    let dir = tmp(name);
    let job = cube_job(&dir, "marlin_fff", |job, _, _| {
        if let Some(b) = bridge {
            job["process"]["bridge"] = b;
        }
    });
    boxes_stl(
        &dir.join("cube10.stl"),
        &[([0.0, 0.0, 0.0], [4.0, 12.0, 1.6]), ([10.0, 0.0, 0.0], [14.0, 12.0, 1.6]), ([0.0, 0.0, 1.6], [14.0, 12.0, 2.4])],
    );
    (dir, job)
}

#[test]
fn bridges_print_with_their_own_flow_speed_and_fan_and_match_golden() {
    let (dir, job) = bridge_job("f3-bridge", Some(json!({"internal": true, "flow_percent": 80, "speed": 25, "fan_percent": 60})));
    let out_path = dir.join("bridge.gcode");
    let out = run(&["fff", job.to_str().unwrap(), "-o", out_path.to_str().unwrap()]);
    assert!(out.status.success(), "{}", text(&out));
    let report = String::from_utf8_lossy(&out.stdout).to_string();
    assert!(report.contains("checks: passed"), "{}", text(&out));
    assert!(!text(&out).contains("prints over nothing"), "{}", text(&out));
    let gcode = std::fs::read_to_string(&out_path).unwrap();
    let at = gcode.find(";FEATURE bridge").expect("bridge feature");
    assert!(gcode.contains(";FEATURE internal_bridge"), "the deck over the pillars' sparse infill has internal bridges");
    assert!(gcode[at..].lines().take(3).any(|l| l.contains("F1500")), "bridge feed 25 mm/s");
    // Every printing move of a bridge runs with the bridge fan (60 % = S153), every other
    // printing move from layer 2 with the normal fan (S255).
    let (mut fan, mut feature, mut layer) = (0u32, String::new(), 0u32);
    let (mut bridged, mut normal) = (0, 0);
    for line in gcode.lines() {
        if let Some(v) = line.strip_prefix("M106 S") {
            fan = v.parse().unwrap();
        } else if line == "M107" {
            fan = 0;
        } else if let Some(f) = line.strip_prefix(";FEATURE ") {
            feature = f.to_string();
        } else if let Some(rest) = line.strip_prefix(";LAYER ") {
            layer = rest.split_whitespace().next().unwrap().parse().unwrap();
        } else if line.starts_with("G1 ") && (line.contains('X') || line.contains('Y')) && !line.contains(" E-") && line.contains(" E") {
            if feature.ends_with("bridge") {
                assert_eq!(fan, 153, "{line} in {feature}");
                bridged += 1;
            } else if layer >= 2 {
                assert_eq!(fan, 255, "{line} in {feature} on layer {layer}");
                normal += 1;
            }
        }
    }
    assert!(bridged > 10 && normal > 10, "{bridged} bridge moves, {normal} other moves");
    check_golden("fff_bridge.marlin_fff.gcode", &gcode);
}

#[test]
fn without_bridge_values_the_gap_is_reported() {
    let (dir, job) = bridge_job("f3-no-bridge", None);
    let out_path = dir.join("plain.gcode");
    let out = run(&["fff", job.to_str().unwrap(), "-o", out_path.to_str().unwrap()]);
    assert!(out.status.success(), "{}", text(&out));
    assert!(text(&out).contains("prints over nothing"), "{}", text(&out));
    assert!(!std::fs::read_to_string(&out_path).unwrap().contains(";FEATURE bridge"));
}

#[test]
fn bad_or_missing_bridge_values_are_refused() {
    for (name, bridge, needle) in [
        ("f3-bridge-missing", json!({"internal": false, "speed": 25, "fan_percent": 100}), "process.bridge.flow_percent"),
        ("f3-bridge-no-internal", json!({"flow_percent": 80, "speed": 25, "fan_percent": 100}), "process.bridge.internal"),
        ("f3-bridge-zero", json!({"internal": false, "flow_percent": 0, "speed": 25, "fan_percent": 100}), "flow_percent must be more than 0"),
        ("f3-bridge-fan", json!({"internal": false, "flow_percent": 80, "speed": 25, "fan_percent": 120}), "fan_percent must be between"),
        ("f3-bridge-stray", json!({"internal": false, "flow_percent": 80, "speed": 25, "fan_percent": 100, "angle": 0}), "process.bridge.angle"),
    ] {
        let (_dir, job) = bridge_job(name, Some(bridge));
        let out = run(&["fff", job.to_str().unwrap()]);
        assert!(!out.status.success(), "{name} was accepted");
        assert!(text(&out).contains(needle), "{name}: {}", text(&out));
    }
}

#[test]
fn the_shipped_bridge_example_slices_and_checks_clean() {
    let out_path = tmp("f3-bridge-example").join("bridge.gcode");
    let job = examples().join("example_bridge.fff.json");
    let out = run(&["fff", job.to_str().unwrap(), "-o", out_path.to_str().unwrap()]);
    assert!(out.status.success(), "{}", text(&out));
    assert!(String::from_utf8_lossy(&out.stdout).contains("checks: passed"), "{}", text(&out));
    assert!(!text(&out).contains("prints over nothing"), "{}", text(&out));
    let gcode = std::fs::read_to_string(&out_path).unwrap();
    assert!(gcode.contains(";FEATURE bridge") && gcode.contains(";FEATURE internal_bridge"));
}

fn v036_process() -> Vec<(&'static str, Value)> {
    vec![
        ("gap_fill", json!({"min_width": 0.1, "speed": 20})),
        (
            "support",
            json!({"overhang_angle_deg": 50, "pattern": "grid", "spacing": 2.0, "angle_deg": 0, "line_width": 0.45, "z_gap": 0.2,
                   "xy_gap": 0.6, "interface_layers": 2, "interface_spacing": 0.6, "speed": 50, "interface_speed": 30}),
        ),
        ("overhang_speeds", json!([{"overlap_percent": 0, "speed": 7}, {"overlap_percent": 50, "speed": 12}])),
    ]
}

fn support_job(name: &str, edit: impl FnOnce(&mut Value)) -> (PathBuf, PathBuf) {
    let dir = tmp(name);
    let job = cube_job(&dir, "marlin_fff", |job, _, _| {
        for (k, v) in v036_process() {
            job["process"][k] = v;
        }
        job["process"]["infill"]["anchor_length"] = json!(2.5);
        edit(job);
    });
    // A post under a slab that overhangs both ends, and a 2 mm fin beside it.
    boxes_stl(
        &dir.join("cube10.stl"),
        &[([3.0, 0.0, 0.0], [7.0, 4.0, 1.2]), ([0.0, 0.0, 1.2], [10.0, 4.0, 2.0]), ([0.0, 7.0, 0.0], [10.0, 9.0, 1.0])],
    );
    (dir, job)
}

#[test]
fn supports_gap_fill_anchors_and_overhang_speeds_match_golden() {
    let (dir, job) = support_job("v036-support", |_| {});
    let out_path = dir.join("support.gcode");
    let out = run(&["fff", job.to_str().unwrap(), "-o", out_path.to_str().unwrap()]);
    assert!(out.status.success(), "{}", text(&out));
    assert!(String::from_utf8_lossy(&out.stdout).contains("checks: passed"), "{}", text(&out));
    let gcode = std::fs::read_to_string(&out_path).unwrap();
    for f in [";FEATURE support\n", ";FEATURE support_interface\n", ";FEATURE gap_fill\n"] {
        assert!(gcode.contains(f), "missing {f}");
    }
    // Overhang slowdown: the slab's first layer (6) has extruding wall moves at the 7 mm/s table
    // speed, and no earlier layer does.
    let slab = gcode.split(";LAYER 6 ").nth(1).and_then(|t| t.split(";LAYER 7 ").next()).expect("layer 6");
    let early = gcode.split(";LAYER 6 ").next().expect("before layer 6");
    let slow = |t: &str| t.lines().any(|l| l.starts_with("G1 X") && l.contains(" E") && l.ends_with(" F420"));
    assert!(slow(slab) && !slow(early), "overhang speed not where expected");
    check_golden("support_marlin.gcode", &gcode);
}

#[test]
fn the_shipped_support_example_slices_and_checks_clean() {
    let out_path = tmp("v036-support-example").join("support.gcode");
    let job = examples().join("example_support.fff.json");
    let out = run(&["fff", job.to_str().unwrap(), "-o", out_path.to_str().unwrap()]);
    assert!(out.status.success(), "{}", text(&out));
    assert!(String::from_utf8_lossy(&out.stdout).contains("checks: passed"), "{}", text(&out));
    let gcode = std::fs::read_to_string(&out_path).unwrap();
    for f in [";FEATURE support\n", ";FEATURE support_interface\n", ";FEATURE gap_fill\n"] {
        assert!(gcode.contains(f), "missing {f}");
    }
}

#[test]
fn v036_options_refuse_missing_or_bad_values() {
    let cases: Vec<(&str, Box<dyn Fn(&mut Value)>, &str)> = vec![
        (
            "v036-no-speed",
            Box::new(|j| {
                if let Some(m) = j["process"]["support"].as_object_mut() {
                    m.remove("speed");
                }
            }),
            "process.support.speed",
        ),
        ("v036-bad-pattern", Box::new(|j| j["process"]["support"]["pattern"] = json!("tree")), "process.support.pattern must be"),
        ("v036-z-gap", Box::new(|j| j["process"]["support"]["z_gap"] = json!(0.3)), "z_gap"),
        ("v036-angle", Box::new(|j| j["process"]["support"]["overhang_angle_deg"] = json!(90)), "overhang_angle_deg"),
        ("v036-gap-min", Box::new(|j| j["process"]["gap_fill"]["min_width"] = json!(0)), "process.gap_fill.min_width"),
        (
            "v036-gap-speed",
            Box::new(|j| {
                if let Some(m) = j["process"]["gap_fill"].as_object_mut() {
                    m.remove("speed");
                }
            }),
            "process.gap_fill.speed",
        ),
        ("v036-anchor", Box::new(|j| j["process"]["infill"]["anchor_length"] = json!(-1)), "anchor_length"),
        (
            "v036-order",
            Box::new(|j| j["process"]["overhang_speeds"] = json!([{"overlap_percent": 50, "speed": 15}, {"overlap_percent": 10, "speed": 10}])),
            "increasing order",
        ),
        ("v036-range", Box::new(|j| j["process"]["overhang_speeds"] = json!([{"overlap_percent": 150, "speed": 15}])), "overlap_percent"),
        ("v036-empty", Box::new(|j| j["process"]["overhang_speeds"] = json!([])), "overhang_speeds"),
        ("v036-unknown", Box::new(|j| j["process"]["support"]["density"] = json!(15)), "unknown field process.support.density"),
    ];
    for (name, edit, want) in cases {
        let (_, job) = support_job(name, |j| edit(j));
        let out = run(&["fff", job.to_str().unwrap()]);
        assert!(!out.status.success(), "{name}");
        assert!(text(&out).contains(want), "{name}: {}", text(&out));
    }
}

fn wave_block() -> Value {
    json!({"supported_width": 0.2, "line_spacing": 0.35, "line_width": 0.45, "outer_perimeters": 1, "perimeter_overlap": 0.05,
           "min_area": 1.0, "min_new_area": 0.05, "max_fronts": 400, "flow_mm3_per_mm": 0.15, "speed": 2, "travel_speed": 30,
           "fan_percent": 100, "nozzle_temp": 205, "park_retract": 1.0, "park_lift": 0.6})
}

/// A small ledge: a 6 x 6 x 0.6 mm post under a 9 x 6 x 0.4 mm slab (3 mm overhang).
fn wave_job(name: &str, edit: impl FnOnce(&mut Value)) -> PathBuf {
    let dir = tmp(name);
    let job = cube_job(&dir, "marlin_fff", |job, _, _| {
        job["process"]["wave"] = wave_block();
        job["process"].as_object_mut().unwrap().remove("skirt");
        edit(job);
    });
    boxes_stl(&dir.join("cube10.stl"), &[([0.0, 0.0, 0.0], [6.0, 6.0, 0.6]), ([0.0, 0.0, 0.6], [9.0, 6.0, 1.0])]);
    job
}

#[test]
fn a_wave_ledge_matches_golden() {
    let job = wave_job("f3-wave-golden", |_| {});
    let out_path = job.with_file_name("wave.gcode");
    let out = run(&["fff", job.to_str().unwrap(), "-o", out_path.to_str().unwrap()]);
    assert!(out.status.success(), "{}", text(&out));
    let stdout = String::from_utf8_lossy(&out.stdout);
    assert!(stdout.contains("wave overhangs: 1 region(s) on 1 layer(s)"), "{stdout}");
    let gcode = std::fs::read_to_string(&out_path).unwrap();
    assert!(gcode.contains(";FEATURE wave_overhang\n"));
    assert!(gcode.contains("; WAVE_OVERHANG_START\n"), "start comment");
    let start = gcode.find("; WAVE_OVERHANG_START\n").expect("start");
    let wait = gcode[start..].find("M109 R205\n").expect("wave temperature wait (M109 R)");
    let first_front = gcode[start..].find("; WAVE_FRONT").expect("first front");
    assert!(wait < first_front, "the wait must finish before the first front");
    // Park (a Z lift) comes after START and before the wait, with no extrusion in between.
    let head = &gcode[start..start + wait];
    assert!(head.contains("G0 Z"), "lift to park before waiting");
    assert!(head.contains("G1 E"), "park_retract before the lift and wait");
    assert!(!head.contains("\nG1 X") && !head.contains("\nG1 Y"), "no XY extrusion before the wait: {head}");
    // Stay retracted through the wait: no recover between M109 R205 and the following Z lift or XY travel.
    let after_wait = &gcode[start + wait + "M109 R205\n".len()..start + first_front];
    let recover_before_travel = after_wait.split("G0 ").next().unwrap_or(after_wait);
    assert!(
        !recover_before_travel.contains("G1 E") || recover_before_travel.trim().is_empty(),
        "must not recover before travelling at park Z: {after_wait}"
    );
    let restore = gcode[start..].find("M109 R210\n").expect("restored temperature wait (M109 R)");
    let end = gcode[start..].find("; WAVE_OVERHANG_END\n").expect("end comment");
    assert!(first_front < restore && restore < end, "restore wait after the fronts and before the end comment");
    let before_restore = &gcode[start + first_front..start + restore];
    assert!(before_restore.rfind("G0 Z").is_some(), "lift to park before the restore wait");
    assert!(gcode.contains("; WAVE_FRONT region=0 index=0\n"));
    check_golden("fff_wave_ledge.marlin_fff.gcode", &gcode);
}

#[test]
fn the_shipped_wave_example_slices_and_checks_clean() {
    let out_path = tmp("f3-wave-example").join("wave.gcode");
    let job = examples().join("example_wave.fff.json");
    let out = run(&["fff", job.to_str().unwrap(), "-o", out_path.to_str().unwrap()]);
    assert!(out.status.success(), "{}", text(&out));
    let stdout = String::from_utf8_lossy(&out.stdout);
    assert!(stdout.contains("checks: passed") && stdout.contains("wave overhangs:"), "{}", text(&out));
    assert!(!text(&out).contains("no supported edge"), "{}", text(&out));
    let gcode = std::fs::read_to_string(&out_path).unwrap();
    assert!(gcode.matches("; WAVE_FRONT ").count() > 30);
}

#[test]
fn wave_options_refuse_missing_or_bad_values() {
    let keys = [
        "supported_width",
        "line_spacing",
        "line_width",
        "outer_perimeters",
        "perimeter_overlap",
        "min_area",
        "min_new_area",
        "max_fronts",
        "flow_mm3_per_mm",
        "speed",
        "travel_speed",
        "fan_percent",
        "nozzle_temp",
        "park_retract",
    ];
    for key in keys {
        let job = wave_job(&format!("f3-wave-no-{key}"), |j| {
            j["process"]["wave"].as_object_mut().unwrap().remove(key);
        });
        let out = run(&["fff", job.to_str().unwrap()]);
        assert!(!out.status.success(), "{key}");
        assert!(text(&out).contains(&format!("process.wave.{key}")), "{key}: {}", text(&out));
    }
    let bad: Vec<(&str, Box<dyn Fn(&mut Value)>, &str)> = vec![
        ("f3-wave-wide", Box::new(|j| j["process"]["wave"]["line_spacing"] = json!(0.6)), "fronts would not touch"),
        ("f3-wave-fan", Box::new(|j| j["process"]["wave"]["fan_percent"] = json!(120)), "process.wave.fan_percent"),
        ("f3-wave-speed", Box::new(|j| j["process"]["wave"]["speed"] = json!(0)), "process.wave.speed"),
        ("f3-wave-fronts", Box::new(|j| j["process"]["wave"]["max_fronts"] = json!(0)), "max_fronts"),
        ("f3-wave-unknown", Box::new(|j| j["process"]["wave"]["arc_mode"] = json!(true)), "arc_mode"),
        ("f3-wave-park-retract", Box::new(|j| j["process"]["wave"]["park_retract"] = json!(0)), "process.wave.park_retract"),
        ("f3-wave-park-lift", Box::new(|j| j["process"]["wave"]["park_lift"] = json!(0)), "process.wave.park_lift"),
    ];
    for (name, edit, needle) in bad {
        let job = wave_job(name, edit);
        let out = run(&["fff", job.to_str().unwrap()]);
        assert!(!out.status.success(), "{name}");
        assert!(text(&out).contains(needle), "{name}: {}", text(&out));
    }
}

fn type_card(height: f64, flow: f64, speed: f64, width: f64, fan: f64) -> Value {
    json!({
        "layer_height_mm": height,
        "flow_percent": flow,
        "speed_mm_s": speed,
        "line_width_mm": width,
        "fan_percent": fan,
        "retraction": { "length_mm": 0.4, "speed_mm_s": 30.0 }
    })
}

fn drop_legacy_motion(process: &mut serde_json::Map<String, Value>) {
    process.remove("layer_height");
    process.remove("first_layer_height");
    process.remove("line_width");
    process.remove("top_layers");
    process.remove("bottom_layers");
    let speeds = process.get_mut("speeds").and_then(Value::as_object_mut).unwrap();
    let travel = speeds.get("travel").cloned().unwrap();
    let z = speeds.get("z").cloned().unwrap();
    speeds.clear();
    speeds.insert("travel".into(), travel);
    speeds.insert("z".into(), z);
}

/// First long extrusion of `feature` above layer 0: `(F, filament mm per path mm)`.
fn bead_sample(gcode: &str, feature: &str, min_layer: i32) -> Option<(f64, f64)> {
    let mut layer = 0i32;
    let mut current = String::new();
    let mut e = 0.0;
    let mut xy: Option<(f64, f64)> = None;
    for line in gcode.lines() {
        if let Some(rest) = line.strip_prefix(";LAYER ") {
            layer = rest.split_whitespace().next().unwrap_or("0").parse().unwrap_or(0);
            e = 0.0;
        } else if let Some(rest) = line.strip_prefix(";FEATURE ") {
            current = rest.trim().to_string();
        } else if layer >= min_layer && current == feature && line.starts_with("G1 ") {
            let mut x = None;
            let mut y = None;
            let mut next_e = None;
            let mut f = None;
            for word in line.split_whitespace().skip(1) {
                let (axis, num) = word.split_at(1);
                let n: f64 = num.parse().unwrap_or(f64::NAN);
                match axis {
                    "X" => x = Some(n),
                    "Y" => y = Some(n),
                    "E" => next_e = Some(n),
                    "F" => f = Some(n),
                    _ => {}
                }
            }
            let nx = x.or(xy.map(|p| p.0));
            let ny = y.or(xy.map(|p| p.1));
            if let (Some(nx), Some(ny), Some(ne), Some(f), Some((px, py))) = (nx, ny, next_e, f, xy) {
                let d = ((nx - px).powi(2) + (ny - py).powi(2)).sqrt();
                let de = ne - e;
                if d > 0.5 && de > 0.0 {
                    return Some((f, de / d));
                }
            }
            if let Some(ne) = next_e {
                e = ne;
            }
            if x.is_some() || y.is_some() {
                xy = Some((x.or(xy.map(|p| p.0)).unwrap_or(0.0), y.or(xy.map(|p| p.1)).unwrap_or(0.0)));
            }
        } else if line.starts_with("G0 ") || line.starts_with("G1 ") {
            let mut x = None;
            let mut y = None;
            let mut next_e = None;
            for word in line.split_whitespace().skip(1) {
                let (axis, num) = word.split_at(1);
                let n: f64 = num.parse().unwrap_or(f64::NAN);
                match axis {
                    "X" => x = Some(n),
                    "Y" => y = Some(n),
                    "E" => next_e = Some(n),
                    _ => {}
                }
            }
            if let Some(ne) = next_e {
                e = ne;
            }
            if let (Some(x), Some(y)) = (x, y) {
                xy = Some((x, y));
            }
        }
    }
    None
}

#[test]
fn per_type_cards_change_gcode_and_blanks_are_refused_by_name() {
    let dir = tmp("types-blank");
    let job = cube_job(&dir, "marlin_fff", |job, _, _| {
        let process = job["process"].as_object_mut().unwrap();
        drop_legacy_motion(process);
        process.insert(
            "extrusion_types".into(),
            json!({
                "top_thickness_mm": 0.4,
                "bottom_thickness_mm": 0.4,
                "outer_wall": { "layer_height_mm": 0.2, "flow_percent": 100, "line_width_mm": 0.45, "fan_percent": 30,
                    "retraction": { "length_mm": 0.4, "speed_mm_s": 30 } }
            }),
        );
    });
    let msg = text(&run(&["fff", job.to_str().unwrap()]));
    assert!(msg.contains("outer_wall.speed_mm_s is blank"), "{msg}");
    assert!(msg.contains("not used as 0"), "{msg}");
    assert!(msg.contains("inner_wall.layer_height_mm is blank"), "{msg}");

    let dir = tmp("types-migrate");
    let job = cube_job(&dir, "marlin_fff", |job, _, _| {
        job["process"]["extrusion_types"] = json!({ "migrate_from_legacy": true });
    });
    let msg = text(&run(&["fff", job.to_str().unwrap()]));
    assert!(msg.contains("outer_wall.flow_percent is blank"), "{msg}");
    assert!(msg.contains("not used as 0"), "{msg}");

    let dir = tmp("types-gcode");
    box_stl(&dir.join("part.stl"), [20.0, 20.0, 4.0]);
    let outer = type_card(0.2, 100.0, 25.0, 0.45, 30.0);
    let job = cube_job(&dir, "marlin_fff", |job, machine, filament| {
        job["model"] = json!("part.stl");
        filament.as_object_mut().unwrap().remove("cooling");
        machine["heads"][0]["fff"]["max_layer_height"] = json!(0.28);
        let process = job["process"].as_object_mut().unwrap();
        drop_legacy_motion(process);
        process.insert(
            "extrusion_types".into(),
            json!({
                "top_thickness_mm": 0.4,
                "bottom_thickness_mm": 0.4,
                "outer_wall": outer,
                "inner_wall": { "copy_from": "outer_wall" },
                "infill": type_card(0.2, 150.0, 80.0, 0.45, 100.0),
                "top": type_card(0.2, 100.0, 35.0, 0.45, 80.0),
                "bottom": type_card(0.2, 100.0, 30.0, 0.45, 40.0),
                "internal_solid_infill": type_card(0.2, 115.0, 44.0, 0.5, 65.0),
                "skirt_brim": type_card(0.2, 108.0, 16.0, 0.52, 10.0),
                "first_layer": type_card(0.2, 100.0, 15.0, 0.5, 0.0)
            }),
        );
    });
    let out = run(&["fff", job.to_str().unwrap()]);
    assert!(out.status.success(), "{}", text(&out));
    let gcode = String::from_utf8_lossy(&out.stdout).to_string();
    assert!(gcode.contains("M107\n"), "{gcode}");
    assert!(gcode.contains("M106 S77\n"), "outer fan 30% -> S77:\n{gcode}");
    assert!(gcode.contains("M106 S255\n"), "infill fan 100%:\n{gcode}");
    let outer_bead = bead_sample(&gcode, "external_perimeter", 1).expect("outer bead");
    let inner_bead = bead_sample(&gcode, "perimeter", 1).expect("inner bead");
    let infill_bead = bead_sample(&gcode, "infill", 1).expect("infill bead");
    let solid_bead = bead_sample(&gcode, "solid", 1).expect("solid bead");
    let skirt_bead = bead_sample(&gcode, "skirt", 0).expect("skirt bead");
    assert!((outer_bead.0 - 25.0 * 60.0).abs() < 1e-6, "outer F {}", outer_bead.0);
    assert!((inner_bead.0 - 25.0 * 60.0).abs() < 1e-6, "copy_from should give the inner wall the outer speed, F {}", inner_bead.0);
    assert!((infill_bead.0 - 80.0 * 60.0).abs() < 1e-6, "infill F {}", infill_bead.0);
    assert!((infill_bead.1 / outer_bead.1 - 1.5).abs() < 1e-3, "infill flow 150% vs outer 100%: {} vs {}", infill_bead.1, outer_bead.1);
    assert!((solid_bead.0 - 44.0 * 60.0).abs() < 1e-6, "internal solid F {}", solid_bead.0);
    assert!((skirt_bead.0 - 16.0 * 60.0).abs() < 1e-6, "skirt F {}", skirt_bead.0);
    assert!((skirt_bead.0 - 15.0 * 60.0).abs() > 1.0, "skirt must not use the first-layer speed");
}
