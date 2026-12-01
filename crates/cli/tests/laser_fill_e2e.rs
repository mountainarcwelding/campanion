//! Vector laser fill posted with `grbl_laser`.
//!
//! The power, feed and kerf below are test numbers, not a machine.

#![allow(clippy::expect_used)]

use std::fs;
use std::path::PathBuf;
use std::process::Command;

fn fnv(bytes: &[u8]) -> String {
    let mut hash = 0xcbf2_9ce4_8422_2325u64;
    for byte in bytes {
        hash ^= u64::from(*byte);
        hash = hash.wrapping_mul(0x1000_0000_01b3);
    }
    format!("{hash:016x}")
}

fn campanion() -> Command {
    Command::new(env!("CARGO_BIN_EXE_campanion"))
}

fn temp_dir(name: &str) -> Result<PathBuf, String> {
    let root = std::env::var_os("CARGO_TARGET_TMPDIR").map(PathBuf::from).unwrap_or_else(std::env::temp_dir);
    let dir = root.join(name);
    if dir.exists() {
        fs::remove_dir_all(&dir).map_err(|err| err.to_string())?;
    }
    fs::create_dir_all(&dir).map_err(|err| err.to_string())?;
    Ok(dir)
}

fn square_svg() -> &'static str {
    r#"<svg xmlns="http://www.w3.org/2000/svg" width="10mm" height="10mm" viewBox="0 0 10 10"><g id="PART"><rect x="0" y="0" width="10" height="10"/></g></svg>"#
}

fn job(svg_hash: &str, fill: &str, power: &str) -> String {
    format!(
        r#"{{
          "format": "campanion-job/1",
          "source": {{"path": "part.svg", "hash": "{svg_hash}"}},
          "units": "mm",
          "heights": {{"clearance": 5, "retract": 2}},
          "tools": [{{"id": 1, "kerf": 0.2}}],
          "operations": [{{
            "name": "fill",
            "type": "laser_fill",
            "layers": ["PART"],
            "tool_id": 1,
            {power}
            "fill": {fill},
            "feeds": {{"cut": 800}}
          }}]
        }}"#
    )
}

fn assert_beam_off_on_travels(text: &str) -> Result<(), String> {
    let mut beam_on = false;
    for line in text.lines() {
        let body = line.split('(').next().unwrap_or(line);
        let tokens: Vec<&str> = body.split_whitespace().collect();
        if tokens.contains(&"G0") && beam_on {
            return Err(format!("beam on during rapid: {line}\n{text}"));
        }
        if tokens.contains(&"M5") {
            beam_on = false;
        }
        if let Some(word) = tokens.iter().find(|word| word.starts_with('S') && word.len() > 1) {
            let value: f64 = word[1..].parse().unwrap_or(-1.0);
            if tokens.iter().any(|token| *token == "M4" || *token == "G1") && value >= 0.0 {
                beam_on = value > 0.0;
            }
        }
    }
    Ok(())
}

#[test]
fn hatch_covers_the_square_and_rapids_are_dark() -> Result<(), String> {
    let dir = temp_dir("campanion-laser-fill-e2e")?;
    let svg = square_svg();
    fs::write(dir.join("part.svg"), svg).map_err(|err| err.to_string())?;
    let text = job(&fnv(svg.as_bytes()), r#"{"style": "hatch", "step": 2, "angle_deg": 0}"#, r#""power": 0.4,"#);
    fs::write(dir.join("job.json"), text).map_err(|err| err.to_string())?;
    let out = dir.join("out.nc");
    let result = campanion()
        .args(["run", dir.join("job.json").to_str().expect("utf8"), "-o", out.to_str().expect("utf8"), "--post", "grbl_laser"])
        .output()
        .map_err(|err| err.to_string())?;
    let stderr = String::from_utf8_lossy(&result.stderr);
    if result.status.code() != Some(0) {
        return Err(format!("run failed: {stderr}"));
    }
    let posted = fs::read_to_string(&out).map_err(|err| err.to_string())?;
    assert!(posted.contains("S400"), "{posted}");
    assert!(!posted.contains("S1000"), "{posted}");
    assert_beam_off_on_travels(&posted)?;
    let mut ys = Vec::new();
    for line in posted.lines() {
        let body = line.split('(').next().unwrap_or(line);
        if !body.split_whitespace().any(|word| word == "G1") {
            continue;
        }
        if let Some(word) = body.split_whitespace().find(|word| word.starts_with('Y')) {
            let y: f64 = word[1..].parse().map_err(|err| format!("{err}"))?;
            if ys.last().is_none_or(|prev: &f64| (prev - y).abs() > 0.2) {
                ys.push(y);
            }
        }
    }
    let inside = ys.iter().filter(|y| **y > 0.05 && **y < 9.95).count();
    assert!(inside >= 3, "hatch did not cover the square, Y values {ys:?}\n{posted}");
    Ok(())
}

#[test]
fn omitted_power_posts_s0_and_a_missing_step_writes_nothing() -> Result<(), String> {
    let dir = temp_dir("campanion-laser-fill-refuse")?;
    let svg = square_svg();
    fs::write(dir.join("part.svg"), svg).map_err(|err| err.to_string())?;
    let hash = fnv(svg.as_bytes());
    let dark = job(&hash, r#"{"style": "offset", "step": 2}"#, "");
    fs::write(dir.join("dark.json"), dark).map_err(|err| err.to_string())?;
    let out = dir.join("dark.nc");
    let result = campanion()
        .args(["run", dir.join("dark.json").to_str().expect("utf8"), "-o", out.to_str().expect("utf8"), "--post", "grbl_laser"])
        .output()
        .map_err(|err| err.to_string())?;
    let stderr = String::from_utf8_lossy(&result.stderr);
    if result.status.code() != Some(0) {
        return Err(format!("run failed: {stderr}"));
    }
    let posted = fs::read_to_string(&out).map_err(|err| err.to_string())?;
    assert!(posted.contains("S0"), "{posted}");
    assert!(!posted.contains("S1000"), "{posted}");
    assert!(stderr.contains("power was not set"), "{stderr}");
    assert_beam_off_on_travels(&posted)?;

    let missing = job(&hash, r#"{"style": "hatch"}"#, r#""power": 0.4,"#);
    fs::write(dir.join("missing.json"), missing).map_err(|err| err.to_string())?;
    let refused = dir.join("missing.nc");
    let result = campanion()
        .args(["run", dir.join("missing.json").to_str().expect("utf8"), "-o", refused.to_str().expect("utf8"), "--post", "grbl_laser"])
        .output()
        .map_err(|err| err.to_string())?;
    let stderr = String::from_utf8_lossy(&result.stderr);
    assert_ne!(result.status.code(), Some(0), "{stderr}");
    assert!(stderr.contains("step") || stderr.contains("fill"), "{stderr}");
    assert!(!refused.exists(), "refused job wrote {}", refused.display());
    Ok(())
}
