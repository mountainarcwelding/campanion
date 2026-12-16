//! Lathe face, rough and finish: normal stock to leave, required speeds, and rapids outside the blank.

use std::path::{Path, PathBuf};
use std::process::{Command, Output};

fn workspace_root() -> Result<PathBuf, String> {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..").canonicalize().map_err(|err| err.to_string())
}

fn temp_path(name: &str) -> PathBuf {
    let dir = std::env::var_os("CARGO_TARGET_TMPDIR").map(PathBuf::from).unwrap_or_else(std::env::temp_dir);
    dir.join(name)
}

fn text(bytes: &[u8]) -> Result<String, String> {
    String::from_utf8(bytes.to_vec()).map_err(|err| err.to_string())
}

fn path_arg(path: &Path) -> Result<String, String> {
    path.to_str().map(str::to_string).ok_or_else(|| format!("path is not utf-8: {}", path.display()))
}

fn campanion(args: &[&str]) -> Result<Output, String> {
    Command::new(env!("CARGO_BIN_EXE_campanion")).args(args).output().map_err(|err| err.to_string())
}

fn assert_rejects(body: &str, file_name: &str, needle: &str) -> Result<(), String> {
    let job = temp_path(file_name);
    std::fs::write(&job, body).map_err(|err| err.to_string())?;
    let out = temp_path(&format!("{file_name}.nc"));
    let _ = std::fs::remove_file(&out);
    let output = campanion(&["lathe", &path_arg(&job)?, "-o", &path_arg(&out)?])?;
    let stderr = text(&output.stderr)?;
    if output.status.code() == Some(101) || stderr.to_ascii_lowercase().contains("panicked") {
        return Err(format!("lathe panicked: {stderr}"));
    }
    if output.status.code() != Some(1) {
        return Err(format!("exit {:?}, expected 1\n{stderr}", output.status.code()));
    }
    if !stderr.contains(needle) {
        return Err(format!("stderr missing {needle}: {stderr}"));
    }
    if out.exists() {
        return Err(format!("failed job wrote {}", out.display()));
    }
    Ok(())
}

fn tool() -> &'static str {
    r#"{ "id": 1, "station": 1, "shape": "c80", "nose_radius": 0.8, "orientation_deg": 45, "hand": "right", "tip": "centre" }"#
}

fn shell(source: &str, operations: &str) -> String {
    format!(
        r#"{{
        "format": "campanion-lathe/1",
        "source": {{ "path": "{source}", "layer": "PROFILE" }},
        "units": "mm",
        "stock": {{ "kind": "bar", "diameter": 50, "length": 60, "front_allowance": 1.0 }},
        "spindle": {{ "max_rpm": 3000 }},
        "tools": [{tool}],
        "operations": [{operations}],
        "tolerance": {{ "linear": 0.001, "chord": 0.01 }},
        "clearance": 2.0
    }}"#,
        source = source,
        operations = operations,
        tool = tool(),
    )
}

#[test]
fn blank_stock_to_leave_is_refused() -> Result<(), String> {
    let root = workspace_root()?;
    let dxf = path_arg(&root.join("examples/shaft.dxf"))?;
    let rough = r#"{ "name": "rough", "type": "rough", "tool_id": 1, "side": "outside", "depth_of_cut": 2, "clearance": 2, "retract": 1, "feed": 200, "speed": { "rpm": 1000 } }"#;
    assert_rejects(&shell(&dxf, rough), "lathe-blank-leave.json", "missing `stock_to_leave`")?;
    let finish = r#"{ "name": "finish", "type": "finish", "tool_id": 1, "side": "outside", "feed": 100, "speed": { "rpm": 1200 } }"#;
    assert_rejects(&shell(&dxf, finish), "lathe-blank-finish.json", "missing `stock_to_leave`")?;
    Ok(())
}

#[test]
fn css_without_max_rpm_is_refused() -> Result<(), String> {
    let root = workspace_root()?;
    let dxf = path_arg(&root.join("examples/shaft.dxf"))?;
    let face = r#"{ "name": "face", "type": "face", "tool_id": 1, "start_diameter": 50, "end_diameter": 0, "z": 0, "depth_of_cut": 0.5, "feed": 150, "speed": { "css": 180 } }"#;
    assert_rejects(&shell(&dxf, face), "lathe-css-no-cap.json", "css needs max_rpm")?;
    let capped = r#"{ "name": "face", "type": "face", "tool_id": 1, "start_diameter": 50, "end_diameter": 0, "z": 0, "depth_of_cut": 0.5, "feed": 150, "speed": { "css": 180, "max_rpm": 4000 } }"#;
    assert_rejects(&shell(&dxf, capped), "lathe-css-over-cap.json", "above spindle max_rpm")?;
    Ok(())
}

#[test]
fn missing_insert_orientation_is_refused() -> Result<(), String> {
    let root = workspace_root()?;
    let dxf = path_arg(&root.join("examples/shaft.dxf"))?;
    let bare = r#"{ "id": 1, "station": 1, "shape": "c80", "nose_radius": 0.8, "hand": "right", "tip": "centre" }"#;
    let face = r#"{ "name": "face", "type": "face", "tool_id": 1, "start_diameter": 50, "end_diameter": 0, "z": 0, "depth_of_cut": 0.5, "feed": 150, "speed": { "rpm": 800 } }"#;
    let job = format!(
        r#"{{
        "format": "campanion-lathe/1",
        "source": {{ "path": "{dxf}", "layer": "PROFILE" }},
        "units": "mm",
        "stock": {{ "kind": "bar", "diameter": 50, "length": 60, "front_allowance": 1 }},
        "spindle": {{ "max_rpm": 3000 }},
        "tools": [{bare}],
        "operations": [{face}],
        "clearance": 2
    }}"#
    );
    assert_rejects(&job, "lathe-no-orientation.json", "missing `orientation_deg`")?;
    Ok(())
}

#[test]
fn posted_finish_stays_on_size_and_rapids_stay_out_of_the_blank() -> Result<(), String> {
    let root = workspace_root()?;
    let dxf = path_arg(&root.join("examples/shaft.dxf"))?;
    let ops = r#"{ "name": "rough", "type": "rough", "tool_id": 1, "side": "outside", "depth_of_cut": 2.0, "stock_to_leave": 0.3, "clearance": 2.0, "retract": 1.0, "feed": 200, "speed": { "rpm": 1000 } }, { "name": "finish", "type": "finish", "tool_id": 1, "side": "outside", "stock_to_leave": 0, "feed": 120, "speed": { "rpm": 1500 } }"#;
    let job = temp_path("lathe-allowance-job.json");
    std::fs::write(&job, shell(&dxf, ops)).map_err(|err| err.to_string())?;

    let diameter_nc = temp_path("lathe-allowance-diameter.nc");
    let output = campanion(&["lathe", &path_arg(&job)?, "-o", &path_arg(&diameter_nc)?, "--post", "linuxcnc_lathe"])?;
    if output.status.code() != Some(0) {
        return Err(format!("diameter post failed: {}", text(&output.stderr)?));
    }
    let diameter = std::fs::read_to_string(&diameter_nc).map_err(|err| err.to_string())?;
    // linuxcnc_lathe writes diameter X. The Ø30 journal is radius 15; a 0.8 nose centre sits at 15.8.
    assert!(has_x_near(&diameter, 31.6, 0.05), "diameter mode did not put the journal at X 31.6 (2 × 15.8):\n{diameter}");
    // Finish allowance 0 ends on the Ø40, nose centre at radius 20.8, which is X 41.6, at the back face Z -60.
    let finish = section_after(&diameter, "(toolpath finish)");
    assert!(has_move_near(&finish, 41.6, -60.0, 0.15), "finish did not end on the final profile:\n{finish}");
    assert_rapids_outside(&diameter, true, -60.0, 1.0, 25.0)?;

    let post_src = std::fs::read_to_string(root.join("crates/post/posts/linuxcnc_lathe.json")).map_err(|err| err.to_string())?;
    let radius_post =
        post_src.replace("\"diameter_mode\": true", "\"diameter_mode\": false").replace("\"mode_lines\": [\"G7\"]", "\"mode_lines\": [\"G8\"]");
    let post_path = temp_path("linuxcnc_lathe_radius.json");
    std::fs::write(&post_path, radius_post).map_err(|err| err.to_string())?;
    let radius_nc = temp_path("lathe-allowance-radius.nc");
    let output = campanion(&["lathe", &path_arg(&job)?, "-o", &path_arg(&radius_nc)?, "--post", &path_arg(&post_path)?])?;
    if output.status.code() != Some(0) {
        return Err(format!("radius post failed: {}", text(&output.stderr)?));
    }
    let radius = std::fs::read_to_string(&radius_nc).map_err(|err| err.to_string())?;
    assert!(has_x_near(&radius, 15.8, 0.05), "radius mode did not keep the journal at X 15.8:\n{radius}");
    assert!(!has_x_near(&radius, 31.6, 0.05), "radius mode wrote a diameter X:\n{radius}");
    assert_rapids_outside(&radius, false, -60.0, 1.0, 25.0)?;
    Ok(())
}

fn section_after(program: &str, marker: &str) -> String {
    match program.split_once(marker) {
        Some((_, rest)) => rest.to_string(),
        None => String::new(),
    }
}

fn has_x_near(program: &str, x: f64, tol: f64) -> bool {
    moves_of(program).into_iter().any(|(_, mx, _)| (mx - x).abs() <= tol)
}

fn has_move_near(program: &str, x: f64, z: f64, tol: f64) -> bool {
    moves_of(program).into_iter().any(|(_, mx, mz)| (mx - x).abs() <= tol && (mz - z).abs() <= tol)
}

/// `(rapid, x_word, z)`.
fn moves_of(program: &str) -> Vec<(bool, f64, f64)> {
    let mut rapid = false;
    let mut x = None;
    let mut z = None;
    let mut found = Vec::new();
    for line in program.lines() {
        // G53 is a machine-coordinate home, not a move in the work blank.
        if line.contains("G53") {
            continue;
        }
        let code = strip_comment(line);
        let mut saw_motion = false;
        for (letter, value) in words(&code) {
            match letter {
                'G' if (value - 0.0).abs() < 1e-6 => rapid = true,
                'G' if (value - 1.0).abs() < 1e-6 || (value - 2.0).abs() < 1e-6 || (value - 3.0).abs() < 1e-6 => rapid = false,
                'X' => {
                    x = Some(value);
                    saw_motion = true;
                }
                'Z' => {
                    z = Some(value);
                    saw_motion = true;
                }
                _ => {}
            }
        }
        if saw_motion && let (Some(x), Some(z)) = (x, z) {
            found.push((rapid, x, z));
        }
    }
    found
}

fn assert_rapids_outside(program: &str, diameter_mode: bool, z_back: f64, z_front: f64, outer_radius: f64) -> Result<(), String> {
    let mut previous: Option<(f64, f64)> = None;
    for (rapid, x_word, z) in moves_of(program) {
        let radius = if diameter_mode { x_word * 0.5 } else { x_word };
        if rapid {
            if let Some((z0, r0)) = previous
                && segment_inside(z0, r0, z, radius, z_back, z_front, outer_radius)
            {
                return Err(format!("rapid entered stock from ({z0}, {r0}) to ({z}, {radius})"));
            }
            if z > z_back && z < z_front && radius > 0.0 && radius < outer_radius {
                return Err(format!("rapid ended in stock at ({z}, {radius})"));
            }
        }
        previous = Some((z, radius));
    }
    Ok(())
}

fn segment_inside(z0: f64, r0: f64, z1: f64, r1: f64, z_back: f64, z_front: f64, outer_radius: f64) -> bool {
    for i in 0..=48 {
        let t = i as f64 / 48.0;
        let z = z0 + t * (z1 - z0);
        let radius = r0 + t * (r1 - r0);
        if z > z_back && z < z_front && radius > 0.0 && radius < outer_radius {
            return true;
        }
    }
    false
}

fn strip_comment(line: &str) -> String {
    match line.find('(') {
        Some(index) => line[..index].to_string(),
        None => line.to_string(),
    }
}

fn words(line: &str) -> Vec<(char, f64)> {
    let mut out = Vec::new();
    let bytes = line.as_bytes();
    let mut index = 0;
    while index < bytes.len() {
        let letter = bytes[index] as char;
        if !letter.is_ascii_alphabetic() {
            index += 1;
            continue;
        }
        index += 1;
        let start = index;
        if index < bytes.len() && (bytes[index] == b'+' || bytes[index] == b'-') {
            index += 1;
        }
        while index < bytes.len() && (bytes[index].is_ascii_digit() || bytes[index] == b'.') {
            index += 1;
        }
        if let Ok(value) = line[start..index].parse::<f64>() {
            out.push((letter.to_ascii_uppercase(), value));
        }
    }
    out
}
