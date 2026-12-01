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
fn fill_is_refused_when_the_post_cannot_write_power() -> Result<(), String> {
    let dir = temp_dir("campanion-laser-fill-posts")?;
    let svg = square_svg();
    fs::write(dir.join("part.svg"), svg).map_err(|err| err.to_string())?;
    let text = job(&fnv(svg.as_bytes()), r#"{"style": "hatch", "step": 0.2}"#, r#""power": 0.4,"#);
    fs::write(dir.join("job.json"), &text).map_err(|err| err.to_string())?;
    let posts: &[Option<&str>] = &[None, Some("grbl"), Some("linuxcnc"), Some("mach3"), Some("haas"), Some("plasma")];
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
        assert_ne!(result.status.code(), Some(0), "{name} wrote a fill with no S word: {stderr}");
        assert!(stderr.contains("power_scale"), "{name}: {stderr}");
        assert!(!out.exists(), "{name} wrote {}", out.display());
    }
    Ok(())
}

#[test]
fn grbl_laser_writes_the_scaled_fill_power() -> Result<(), String> {
    let dir = temp_dir("campanion-laser-fill-scale")?;
    let svg = square_svg();
    fs::write(dir.join("part.svg"), svg).map_err(|err| err.to_string())?;
    let text = job(&fnv(svg.as_bytes()), r#"{"style": "hatch", "step": 0.2}"#, r#""power": 0.4,"#);
    fs::write(dir.join("job.json"), &text).map_err(|err| err.to_string())?;
    let out = dir.join("out.nc");
    let result = campanion()
        .args(["run", dir.join("job.json").to_str().expect("utf8"), "-o", out.to_str().expect("utf8"), "--post", "grbl_laser"])
        .output()
        .map_err(|err| err.to_string())?;
    let stderr = String::from_utf8_lossy(&result.stderr);
    if result.status.code() != Some(0) {
        return Err(format!("grbl_laser failed: {stderr}"));
    }
    let posted = fs::read_to_string(&out).map_err(|err| err.to_string())?;
    assert!(posted.contains("M4 S400"), "{posted}");
    assert_beam_off_on_travels(&posted)?;
    Ok(())
}

#[test]
fn post_refuses_a_fill_when_the_beam_stays_on_for_a_rapid() -> Result<(), String> {
    let dir = temp_dir("campanion-laser-fill-post")?;
    let svg = square_svg();
    fs::write(dir.join("part.svg"), svg).map_err(|err| err.to_string())?;
    let text = job(&fnv(svg.as_bytes()), r#"{"style": "hatch", "step": 0.2}"#, r#""power": 0.4,"#);
    fs::write(dir.join("job.json"), &text).map_err(|err| err.to_string())?;
    let ir = dir.join("fill.json");
    let good = dir.join("good.nc");
    let ran = campanion()
        .args([
            "run",
            dir.join("job.json").to_str().expect("utf8"),
            "-o",
            good.to_str().expect("utf8"),
            "--ir",
            ir.to_str().expect("utf8"),
            "--post",
            "grbl_laser",
        ])
        .output()
        .map_err(|err| err.to_string())?;
    let stderr = String::from_utf8_lossy(&ran.stderr);
    if ran.status.code() != Some(0) {
        return Err(format!("seed run failed: {stderr}"));
    }
    let source = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../post/posts/grbl_laser.json");
    let mut spec = fs::read_to_string(&source).map_err(|err| err.to_string())?;
    let laser_off = "\"laser\": { \"on\": [\"M4 S{power}\"], \"off\": [\"M5\"] }";
    let comment_off = "\"laser\": { \"on\": [\"M4 S{power}\"], \"off\": [\"(beam off)\"] }";
    if !spec.contains(laser_off) {
        return Err("grbl_laser laser off template changed".into());
    }
    spec = spec.replace(laser_off, comment_off);
    let bad_post = dir.join("comment_off.json");
    fs::write(&bad_post, spec).map_err(|err| err.to_string())?;
    let refused = dir.join("bad.nc");
    let posted = campanion()
        .args(["post", ir.to_str().expect("utf8"), "--post", bad_post.to_str().expect("utf8"), "-o", refused.to_str().expect("utf8")])
        .output()
        .map_err(|err| err.to_string())?;
    let stderr = String::from_utf8_lossy(&posted.stderr);
    assert_ne!(posted.status.code(), Some(0), "{stderr}");
    assert!(stderr.contains("beam"), "{stderr}");
    assert!(!refused.exists(), "campanion post wrote {}", refused.display());
    let ran_bad = campanion()
        .args([
            "run",
            dir.join("job.json").to_str().expect("utf8"),
            "-o",
            dir.join("run-bad.nc").to_str().expect("utf8"),
            "--post",
            bad_post.to_str().expect("utf8"),
        ])
        .output()
        .map_err(|err| err.to_string())?;
    let stderr = String::from_utf8_lossy(&ran_bad.stderr);
    assert_ne!(ran_bad.status.code(), Some(0), "{stderr}");
    assert!(stderr.contains("beam"), "{stderr}");
    assert!(!dir.join("run-bad.nc").exists(), "campanion run wrote the hot rapid");
    Ok(())
}

#[test]
fn post_refuses_a_fill_ir_when_the_post_cannot_write_power() -> Result<(), String> {
    let dir = temp_dir("campanion-laser-fill-post-power")?;
    let svg = square_svg();
    fs::write(dir.join("part.svg"), svg).map_err(|err| err.to_string())?;
    let text = job(&fnv(svg.as_bytes()), r#"{"style": "hatch", "step": 0.2}"#, r#""power": 0.4,"#);
    fs::write(dir.join("job.json"), &text).map_err(|err| err.to_string())?;
    let ir = dir.join("fill.json");
    let seeded = dir.join("seed.nc");
    let ran = campanion()
        .args([
            "run",
            dir.join("job.json").to_str().expect("utf8"),
            "-o",
            seeded.to_str().expect("utf8"),
            "--ir",
            ir.to_str().expect("utf8"),
            "--post",
            "grbl_laser",
        ])
        .output()
        .map_err(|err| err.to_string())?;
    let stderr = String::from_utf8_lossy(&ran.stderr);
    if ran.status.code() != Some(0) {
        return Err(format!("seed run failed: {stderr}"));
    }
    let ir_text = fs::read_to_string(&ir).map_err(|err| err.to_string())?;
    assert!(ir_text.contains("\"laser_fill\":true") || ir_text.contains("\"laser_fill\": true"), "{ir_text}");
    for id in ["grbl", "linuxcnc", "mach3", "haas", "plasma"] {
        let out = dir.join(format!("{id}.nc"));
        let posted = campanion()
            .args(["post", ir.to_str().expect("utf8"), "--post", id, "-o", out.to_str().expect("utf8")])
            .output()
            .map_err(|err| err.to_string())?;
        let stderr = String::from_utf8_lossy(&posted.stderr);
        assert_ne!(posted.status.code(), Some(0), "{id} accepted a fill: {stderr}");
        assert!(stderr.contains("power_scale"), "{id}: {stderr}");
        assert!(!out.exists(), "{id} wrote {}", out.display());
    }
    let custom = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../post/posts/grbl.json");
    let custom_out = dir.join("custom.nc");
    let posted = campanion()
        .args(["post", ir.to_str().expect("utf8"), "--post", custom.to_str().expect("utf8"), "-o", custom_out.to_str().expect("utf8")])
        .output()
        .map_err(|err| err.to_string())?;
    let stderr = String::from_utf8_lossy(&posted.stderr);
    assert_ne!(posted.status.code(), Some(0), "custom grbl post accepted a fill: {stderr}");
    assert!(stderr.contains("power_scale"), "{stderr}");
    assert!(!custom_out.exists(), "custom post wrote {}", custom_out.display());
    let laser = dir.join("laser.nc");
    let posted = campanion()
        .args(["post", ir.to_str().expect("utf8"), "--post", "grbl_laser", "-o", laser.to_str().expect("utf8")])
        .output()
        .map_err(|err| err.to_string())?;
    let stderr = String::from_utf8_lossy(&posted.stderr);
    if posted.status.code() != Some(0) {
        return Err(format!("grbl_laser post failed: {stderr}"));
    }
    let text = fs::read_to_string(&laser).map_err(|err| err.to_string())?;
    assert!(text.contains("M4 S400"), "{text}");
    assert_beam_off_on_travels(&text)?;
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

#[test]
fn an_arc_insets_the_straight_hatch_by_the_chord_tolerance() -> Result<(), String> {
    let dir = temp_dir("campanion-laser-fill-chord")?;
    let straight = r#"<svg xmlns="http://www.w3.org/2000/svg" width="30mm" height="20mm" viewBox="0 0 30 20"><g id="PART"><path d="M 0 0 H 30 V 20 H 0 Z"/></g></svg>"#;
    // One rounded corner. The opposite edge stays straight, and the whole shape takes the extra 0.01 mm.
    let curved = r#"<svg xmlns="http://www.w3.org/2000/svg" width="30mm" height="20mm" viewBox="0 0 30 20"><g id="PART"><path d="M 0 0 H 25 A 5 5 0 0 1 30 5 V 20 H 0 Z"/></g></svg>"#;
    let straight_y = hatch_min_y(&dir, "straight.svg", straight)?;
    let curved_y = hatch_min_y(&dir, "curved.svg", curved)?;
    assert!((straight_y - 0.1).abs() < 1.0e-4, "straight hatch Y {straight_y}");
    assert!((curved_y - straight_y - 0.01).abs() < 1.0e-3, "arc hatch Y {curved_y}, straight {straight_y}");
    Ok(())
}

fn hatch_min_y(dir: &std::path::Path, file: &str, svg: &str) -> Result<f64, String> {
    fs::write(dir.join(file), svg).map_err(|err| err.to_string())?;
    let text = job(&fnv(svg.as_bytes()), r#"{"style": "hatch", "step": 1}"#, r#""power": 0.4,"#).replace("part.svg", file);
    let job_path = dir.join(format!("{file}.json"));
    fs::write(&job_path, text).map_err(|err| err.to_string())?;
    let out = dir.join(format!("{file}.nc"));
    let result = campanion()
        .args(["run", job_path.to_str().expect("utf8"), "-o", out.to_str().expect("utf8"), "--post", "grbl_laser"])
        .output()
        .map_err(|err| err.to_string())?;
    let stderr = String::from_utf8_lossy(&result.stderr);
    if result.status.code() != Some(0) {
        return Err(format!("{file} failed: {stderr}"));
    }
    let posted = fs::read_to_string(&out).map_err(|err| err.to_string())?;
    let mut min_y = f64::INFINITY;
    for line in posted.lines() {
        let body = line.split('(').next().unwrap_or(line);
        if !body.split_whitespace().any(|word| word == "G1" || word.starts_with("G1")) {
            continue;
        }
        if let Some(word) = body.split_whitespace().find(|word| word.starts_with('Y')) {
            let y: f64 = word[1..].parse().map_err(|err| format!("{err}"))?;
            min_y = min_y.min(y);
        }
    }
    if !min_y.is_finite() {
        return Err(format!("{file} posted no hatch Y\n{posted}"));
    }
    Ok(min_y)
}
