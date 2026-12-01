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

#[test]
fn rapids_stay_dark_on_the_default_output_and_on_mill_posts() -> Result<(), String> {
    let dir = temp_dir("campanion-laser-fill-posts")?;
    let svg = square_svg();
    fs::write(dir.join("part.svg"), svg).map_err(|err| err.to_string())?;
    // step equals the kerf so the stripe warning stays quiet and the check is only the beam.
    let text = job(&fnv(svg.as_bytes()), r#"{"style": "hatch", "step": 0.2}"#, r#""power": 0.4,"#);
    fs::write(dir.join("job.json"), &text).map_err(|err| err.to_string())?;
    let posts: &[Option<&str>] = &[None, Some("grbl"), Some("linuxcnc"), Some("mach3"), Some("haas"), Some("grbl_laser")];
    for post in posts {
        let name = post.unwrap_or("default");
        let out = dir.join(format!("{name}.nc"));
        let mut args = vec![
            "run".to_string(),
            dir.join("job.json").to_str().expect("utf8").to_string(),
            "-o".to_string(),
            out.to_str().expect("utf8").to_string(),
        ];
        if let Some(id) = post {
            args.push("--post".to_string());
            args.push((*id).to_string());
        }
        let arg_refs: Vec<&str> = args.iter().map(String::as_str).collect();
        let result = campanion().args(&arg_refs).output().map_err(|err| err.to_string())?;
        let stderr = String::from_utf8_lossy(&result.stderr);
        if result.status.code() != Some(0) {
            return Err(format!("{name} failed: {stderr}"));
        }
        let posted = fs::read_to_string(&out).map_err(|err| err.to_string())?;
        assert_beam_off_on_travels(&posted).map_err(|err| format!("{name}: {err}"))?;
        assert!(posted.contains("G0"), "{name} posted no rapid\n{posted}");
        assert!(posted.contains("M5"), "{name} never turned the beam off\n{posted}");
    }
    Ok(())
}

fn assert_beam_off_on_travels(text: &str) -> Result<(), String> {
    let mut beam_on = false;
    let mut rapid_mode = false;
    for line in text.lines() {
        let body = line.split('(').next().unwrap_or(line);
        let tokens: Vec<&str> = body.split_whitespace().collect();
        if tokens.is_empty() {
            continue;
        }
        if tokens.iter().any(|word| m_number(word) == Some("5")) {
            beam_on = false;
        }
        if tokens.iter().any(|word| matches!(m_number(word), Some("3" | "4"))) {
            let power = tokens.iter().find_map(|word| word.strip_prefix('S').and_then(|rest| rest.parse::<f64>().ok()));
            beam_on = power.map(|value| value > 0.0).unwrap_or(true);
        }
        if let Some(rapid) = tokens.iter().find_map(|word| g_rapid(word)) {
            rapid_mode = rapid;
        }
        let moves = tokens.iter().any(|word| matches!(word.chars().next(), Some('X' | 'Y' | 'Z')));
        if moves && rapid_mode && beam_on {
            return Err(format!("beam on during rapid: {line}\n{text}"));
        }
    }
    Ok(())
}

fn m_number(token: &str) -> Option<&str> {
    let rest = token.strip_prefix('M')?;
    Some(code_number(rest))
}

fn g_rapid(token: &str) -> Option<bool> {
    let rest = token.strip_prefix('G')?;
    match code_number(rest) {
        "0" => Some(true),
        "1" | "2" | "3" => Some(false),
        _ => None,
    }
}

fn code_number(rest: &str) -> &str {
    let trimmed = rest.trim_start_matches('0');
    if trimmed.is_empty() { "0" } else { trimmed }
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
    assert!(stderr.contains("uncut stripes"), "{stderr}");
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
fn omitted_power_and_a_missing_step_write_nothing() -> Result<(), String> {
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
    assert_ne!(result.status.code(), Some(0), "{stderr}");
    assert!(stderr.contains("power"), "{stderr}");
    assert!(!out.exists(), "omitted power wrote {}", out.display());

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
