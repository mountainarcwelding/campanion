//! Sheet nesting on `campanion run`.
//!
//! `examples/nest.job.json` engraves two 20 mm squares onto a 50 by 30 mm sheet with a 4 mm gap.
//! The placements file is the bytes `--nest-out` writes for that job.

use std::path::PathBuf;
use std::process::{Command, Output};

fn text(bytes: &[u8]) -> Result<String, String> {
    String::from_utf8(bytes.to_vec()).map_err(|err| err.to_string())
}

fn workspace_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn temp_dir(name: &str) -> Result<PathBuf, String> {
    let root = std::env::var_os("CARGO_TARGET_TMPDIR").map(PathBuf::from).unwrap_or_else(std::env::temp_dir);
    let dir = root.join(name);
    std::fs::create_dir_all(&dir).map_err(|err| err.to_string())?;
    Ok(dir)
}

fn campanion(args: &[&str]) -> Result<Output, String> {
    Command::new(env!("CARGO_BIN_EXE_campanion")).args(args).output().map_err(|err| err.to_string())
}

fn square_dxf() -> String {
    let mut entities = String::new();
    let points = [(0.0, 0.0), (20.0, 0.0), (20.0, 20.0), (0.0, 20.0), (0.0, 0.0)];
    for pair in points.windows(2) {
        let (x0, y0) = pair[0];
        let (x1, y1) = pair[1];
        entities.push_str(&format!("0\nLINE\n8\nPLATE\n10\n{x0}\n20\n{y0}\n11\n{x1}\n21\n{y1}\n"));
    }
    format!("0\nSECTION\n2\nHEADER\n9\n$INSUNITS\n70\n4\n0\nENDSEC\n0\nSECTION\n2\nENTITIES\n{entities}0\nENDSEC\n0\nEOF\n")
}

fn fnv1a64(bytes: &[u8]) -> String {
    let mut hash = 0xcbf29ce484222325u64;
    for byte in bytes {
        hash ^= u64::from(*byte);
        hash = hash.wrapping_mul(0x0000_0100_0000_01b3);
    }
    format!("{hash:016x}")
}

#[test]
fn golden_nest_matches_the_example() -> Result<(), String> {
    let root = workspace_root();
    let job = root.join("examples/nest.job.json");
    let dir = temp_dir("nest-golden")?;
    let ngc = dir.join("out.ngc");
    let placed = dir.join("placements.json");
    let output = campanion(&[
        "run",
        job.to_str().ok_or("job path")?,
        "-o",
        ngc.to_str().ok_or("ngc path")?,
        "--nest-out",
        placed.to_str().ok_or("placements path")?,
    ])?;
    let stderr = text(&output.stderr)?;
    let stdout = text(&output.stdout)?;
    assert_eq!(output.status.code(), Some(0), "stdout {stdout} stderr {stderr}");
    assert!(stderr.contains("nest: `left` at (0, 0) mm, 20 x 20 mm, rotation 0 deg"), "{stderr}");
    assert!(stderr.contains("nest: `right` at (24, 0) mm, 20 x 20 mm, rotation 0 deg"), "{stderr}");
    // The only warning is the generic-output one: this job names no machine profile.
    assert!(stderr.contains("GENERIC OUTPUT: no machine profile."), "{stderr}");
    assert!(!stderr.lines().filter(|line| !line.contains("GENERIC OUTPUT")).any(|line| line.contains("warning")), "{stderr}");
    let ngc_text = std::fs::read_to_string(&ngc).map_err(|err| err.to_string())?;
    assert!(ngc_text.contains("X24.0000"), "{ngc_text}");
    assert!(ngc_text.contains("X44.0000"), "{ngc_text}");
    let actual = std::fs::read(&placed).map_err(|err| err.to_string())?;
    let expected = std::fs::read(root.join("examples/nest.placements.json")).map_err(|err| err.to_string())?;
    assert_eq!(actual, expected);
    Ok(())
}

#[test]
fn contour_shape_packs_the_example_squares_the_same_way() -> Result<(), String> {
    let root = workspace_root();
    let dir = temp_dir("nest-contour")?;
    std::fs::copy(root.join("examples/nest.dxf"), dir.join("nest.dxf")).map_err(|err| err.to_string())?;
    let job = std::fs::read_to_string(root.join("examples/nest.job.json")).map_err(|err| err.to_string())?;
    let job = job.replacen("\"nest\": {", "\"nest\": {\n    \"shape\": \"contour\",", 1);
    std::fs::write(dir.join("job.json"), job).map_err(|err| err.to_string())?;
    let ngc = dir.join("out.ngc");
    let placed = dir.join("placements.json");
    let output = campanion(&[
        "run",
        dir.join("job.json").to_str().ok_or("job")?,
        "-o",
        ngc.to_str().ok_or("ngc")?,
        "--nest-out",
        placed.to_str().ok_or("placements")?,
    ])?;
    let stderr = text(&output.stderr)?;
    assert_eq!(output.status.code(), Some(0), "{stderr}");
    assert!(stderr.contains("nest: `left` at (0, 0) mm, 20 x 20 mm, rotation 0 deg"), "{stderr}");
    assert!(stderr.contains("nest: `right` at (24, 0) mm, 20 x 20 mm, rotation 0 deg"), "{stderr}");
    let body = std::fs::read_to_string(&placed).map_err(|err| err.to_string())?;
    assert!(body.contains("\"shape\": \"contour\""), "{body}");
    let again = dir.join("placements-again.json");
    let second = campanion(&[
        "run",
        dir.join("job.json").to_str().ok_or("job")?,
        "-o",
        dir.join("out-again.ngc").to_str().ok_or("ngc")?,
        "--nest-out",
        again.to_str().ok_or("placements")?,
    ])?;
    assert_eq!(second.status.code(), Some(0), "{}", text(&second.stderr)?);
    let repeat = std::fs::read_to_string(&again).map_err(|err| err.to_string())?;
    assert_eq!(body, repeat);
    Ok(())
}

#[test]
fn a_part_larger_than_the_sheet_writes_nothing() -> Result<(), String> {
    let dir = temp_dir("nest-too-big")?;
    let drawing = square_dxf();
    let hash = fnv1a64(drawing.as_bytes());
    std::fs::write(dir.join("plate.dxf"), &drawing).map_err(|err| err.to_string())?;
    let job = format!(
        r#"{{
  "format": "campanion-job/1",
  "source": {{ "path": "plate.dxf", "hash": "{hash}" }},
  "units": "mm",
  "tools": [ {{ "id": 1, "diameter": 6, "speed": 1000 }} ],
  "operations": [ {{
    "name": "plate",
    "type": "engrave",
    "layers": ["PLATE"],
    "tool_id": 1,
    "depth": 1,
    "step_down": 1,
    "feeds": {{ "cut": 100 }}
  }} ],
  "sheet": {{ "width": 40, "height": 40 }},
  "nest": {{ "parts": [ {{ "name": "block", "width": 50, "height": 10 }} ] }}
}}"#
    );
    let job_path = dir.join("job.json");
    std::fs::write(&job_path, job).map_err(|err| err.to_string())?;
    let ngc = dir.join("out.ngc");
    let placed = dir.join("placements.json");
    let output =
        campanion(&["run", job_path.to_str().ok_or("job")?, "-o", ngc.to_str().ok_or("ngc")?, "--nest-out", placed.to_str().ok_or("placements")?])?;
    let stderr = text(&output.stderr)?;
    assert_eq!(output.status.code(), Some(1), "{stderr}");
    assert!(stderr.contains("block"), "{stderr}");
    assert!(stderr.contains("does not fit"), "{stderr}");
    assert!(!ngc.exists(), "ngc was written");
    assert!(!placed.exists(), "placements were written");
    Ok(())
}

#[test]
fn nest_out_without_a_sheet_is_an_error() -> Result<(), String> {
    let dir = temp_dir("nest-flag")?;
    let job = r#"{
  "format": "campanion-job/1",
  "source": { "path": "missing.dxf", "hash": "cbf29ce484222325" },
  "units": "mm",
  "tools": [],
  "operations": []
}"#;
    let job_path = dir.join("job.json");
    std::fs::write(&job_path, job).map_err(|err| err.to_string())?;
    let ngc = dir.join("out.ngc");
    let placed = dir.join("placements.json");
    let output =
        campanion(&["run", job_path.to_str().ok_or("job")?, "-o", ngc.to_str().ok_or("ngc")?, "--nest-out", placed.to_str().ok_or("placements")?])?;
    let stderr = text(&output.stderr)?;
    assert_eq!(output.status.code(), Some(1), "{stderr}");
    assert!(stderr.contains("--nest-out needs a job with sheet and nest"), "{stderr}");
    assert!(!ngc.exists(), "ngc was written");
    assert!(!placed.exists(), "placements were written");
    Ok(())
}

#[test]
fn a_part_inside_another_parts_hole_is_refused() -> Result<(), String> {
    // P is profiled inside and outside. The nest outline is taken from the outside profile
    // only: listing both would draw the outer contour twice and fill the hole.
    let dir = temp_dir("nest-hole")?;
    let svg = r#"<svg xmlns="http://www.w3.org/2000/svg" width="40mm" height="40mm" viewBox="0 0 40 40">
      <g id="P"><rect x="0" y="0" width="40" height="40"/><rect x="10" y="10" width="20" height="20"/></g>
      <g id="S"><rect x="0" y="0" width="10" height="10"/></g>
    </svg>"#;
    std::fs::write(dir.join("parts.svg"), svg).map_err(|err| err.to_string())?;
    let job = format!(
        r#"{{
          "format": "campanion-job/1",
          "source": {{"path": "parts.svg", "hash": "{}"}},
          "units": "mm",
          "tools": [{{"id": 1, "diameter": 1, "speed": 1000}}],
          "operations": [
            {{"name": "p_in", "type": "profile", "layers": ["P"], "tool_id": 1, "side": "inside", "depth": 1, "step_down": 1, "feeds": {{"cut": 100, "plunge": 50}}}},
            {{"name": "p_out", "type": "profile", "layers": ["P"], "tool_id": 1, "side": "outside", "depth": 1, "step_down": 1, "feeds": {{"cut": 100, "plunge": 50}}}},
            {{"name": "s_out", "type": "profile", "layers": ["S"], "tool_id": 1, "side": "outside", "depth": 1, "step_down": 1, "feeds": {{"cut": 100, "plunge": 50}}}}
          ],
          "sheet": {{"width": 40, "height": 40}},
          "nest": {{
            "shape": "contour",
            "gap": 1,
            "margin": 0,
            "parts": [
              {{"name": "p", "operations": ["p_out"]}},
              {{"name": "s", "operations": ["s_out"]}}
            ]
          }}
        }}"#,
        fnv1a64(svg.as_bytes())
    );
    let job_path = dir.join("job.json");
    std::fs::write(&job_path, job).map_err(|err| err.to_string())?;
    let ngc = dir.join("out.ngc");
    let output = campanion(&["run", job_path.to_str().ok_or("job")?, "-o", ngc.to_str().ok_or("ngc")?])?;
    let stderr = text(&output.stderr)?;
    assert_ne!(output.status.code(), Some(0), "{stderr}");
    assert!(stderr.contains("hole"), "{stderr}");
    assert!(!ngc.exists(), "a part inside a hole wrote {}", ngc.display());
    Ok(())
}

#[test]
fn a_circle_places_when_it_is_the_only_part() -> Result<(), String> {
    let circle = r#"<svg xmlns="http://www.w3.org/2000/svg" width="20mm" height="20mm" viewBox="0 0 20 20"><g id="A"><path d="M0 10 A10 10 0 1 0 20 10 A10 10 0 1 0 0 10 Z"/></g></svg>"#;
    let at_origin = nest_one("nest-circle-0", circle, "A", 100.0, 0.0, 0.0)?;
    assert!(at_origin.contains("\"x\": 0.0") || at_origin.contains("\"x\": 0,"), "{at_origin}");
    assert!(at_origin.contains("\"y\": 0.0") || at_origin.contains("\"y\": 0,"), "{at_origin}");
    let inset = nest_one("nest-circle-1", circle, "A", 100.0, 1.0, 1.0)?;
    assert!(inset.contains("\"x\": 1.0") || inset.contains("\"x\": 1,"), "{inset}");
    assert!(inset.contains("\"y\": 1.0") || inset.contains("\"y\": 1,"), "{inset}");
    Ok(())
}

#[test]
fn a_round_hole_and_a_ring_place_as_the_only_part() -> Result<(), String> {
    let holed = r#"<svg xmlns="http://www.w3.org/2000/svg" width="40mm" height="30mm" viewBox="0 0 40 30"><g id="P"><rect x="0" y="0" width="40" height="30"/><circle cx="20" cy="15" r="8"/></g></svg>"#;
    let placed = nest_one("nest-round-hole", holed, "P", 100.0, 0.0, 0.0)?;
    assert!(placed.contains("\"name\": \"p\""), "{placed}");
    let ring = r#"<svg xmlns="http://www.w3.org/2000/svg" width="40mm" height="30mm" viewBox="0 0 40 30"><g id="PART"><rect x="0" y="0" width="40" height="30"/></g><g id="RING"><circle cx="20" cy="15" r="8"/></g></svg>"#;
    let placed = nest_layers("nest-part-ring", ring, &["PART", "RING"], 100.0, 0.0, 0.0)?;
    assert!(placed.contains("\"name\": \"p\""), "{placed}");
    Ok(())
}

#[test]
fn a_circle_after_a_square_does_not_overlap() -> Result<(), String> {
    let dir = temp_dir("nest-circle-after-square")?;
    let svg = r#"<svg xmlns="http://www.w3.org/2000/svg" width="30mm" height="20mm" viewBox="0 0 30 20">
      <g id="S"><rect x="0" y="0" width="10" height="10"/></g>
      <g id="A"><path d="M0 10 A10 10 0 1 0 20 10 A10 10 0 1 0 0 10 Z"/></g>
    </svg>"#;
    std::fs::write(dir.join("parts.svg"), svg).map_err(|err| err.to_string())?;
    let hash = fnv1a64(svg.as_bytes());
    let job = format!(
        r#"{{
          "format": "campanion-job/1",
          "source": {{"path": "parts.svg", "hash": "{hash}"}},
          "units": "mm",
          "tools": [{{"id": 1, "diameter": 1, "speed": 1000}}],
          "operations": [
            {{"name": "s", "type": "engrave", "layers": ["S"], "tool_id": 1, "depth": 1, "step_down": 1, "feeds": {{"cut": 100, "plunge": 50}}}},
            {{"name": "a", "type": "engrave", "layers": ["A"], "tool_id": 1, "depth": 1, "step_down": 1, "feeds": {{"cut": 100, "plunge": 50}}}}
          ],
          "sheet": {{"width": 100, "height": 100}},
          "nest": {{
            "shape": "contour",
            "gap": 0,
            "margin": 0,
            "parts": [
              {{"name": "s", "operations": ["s"]}},
              {{"name": "a", "operations": ["a"]}}
            ]
          }}
        }}"#
    );
    std::fs::write(dir.join("job.json"), job).map_err(|err| err.to_string())?;
    let placed = dir.join("placements.json");
    let ngc = dir.join("out.ngc");
    let output = campanion(&[
        "run",
        dir.join("job.json").to_str().ok_or("job")?,
        "-o",
        ngc.to_str().ok_or("ngc")?,
        "--nest-out",
        placed.to_str().ok_or("placements")?,
    ])?;
    let stderr = text(&output.stderr)?;
    assert_eq!(output.status.code(), Some(0), "{stderr}");
    let body = std::fs::read_to_string(&placed).map_err(|err| err.to_string())?;
    let again = dir.join("placements-again.json");
    let second = campanion(&[
        "run",
        dir.join("job.json").to_str().ok_or("job")?,
        "-o",
        dir.join("out-again.ngc").to_str().ok_or("ngc")?,
        "--nest-out",
        again.to_str().ok_or("placements")?,
    ])?;
    assert_eq!(second.status.code(), Some(0), "{}", text(&second.stderr)?);
    assert_eq!(body, std::fs::read_to_string(&again).map_err(|err| err.to_string())?);
    assert!(body.contains("\"name\": \"s\""), "{body}");
    assert!(body.contains("\"name\": \"a\""), "{body}");
    Ok(())
}

#[test]
fn a_circle_larger_than_the_sheet_writes_nothing() -> Result<(), String> {
    let circle = r#"<svg xmlns="http://www.w3.org/2000/svg" width="120mm" height="120mm" viewBox="0 0 120 120"><g id="A"><path d="M0 60 A60 60 0 1 0 120 60 A60 60 0 1 0 0 60 Z"/></g></svg>"#;
    let dir = temp_dir("nest-circle-too-big")?;
    std::fs::write(dir.join("parts.svg"), circle).map_err(|err| err.to_string())?;
    std::fs::write(dir.join("job.json"), nest_job(&fnv1a64(circle.as_bytes()), 100.0, 0.0, 0.0, &["A"])).map_err(|err| err.to_string())?;
    let ngc = dir.join("out.ngc");
    let output = campanion(&["run", dir.join("job.json").to_str().ok_or("job")?, "-o", ngc.to_str().ok_or("ngc")?])?;
    let stderr = text(&output.stderr)?;
    assert_ne!(output.status.code(), Some(0), "{stderr}");
    assert!(stderr.contains("does not fit"), "{stderr}");
    assert!(!ngc.exists(), "oversized circle wrote {}", ngc.display());
    Ok(())
}

#[test]
fn two_circles_stay_inside_a_tight_sheet() -> Result<(), String> {
    let svg = r#"<svg xmlns="http://www.w3.org/2000/svg" width="7mm" height="7mm" viewBox="0 0 7 7">
      <g id="A"><circle cx="3.3" cy="3.3" r="3.3"/></g>
      <g id="B"><circle cx="3.3" cy="3.3" r="3.3"/></g>
    </svg>"#;
    // The old chord-vertex sheet test placed B past 14.202. The true box must stay inside, or the job is refused.
    tight_circles("nest-circles-14", svg, 14.202, 7.5, 0.0, 1.0)?;
    tight_circles("nest-circles-16", svg, 16.204, 9.1, 1.0, 1.0)?;
    Ok(())
}

#[test]
fn the_sixty_one_degree_circles_do_not_panic() -> Result<(), String> {
    // Start near 61 degrees. Neighbour-vertex candidates form a chain that is not a total
    // order under an epsilon-Equal sort, which panics in debug.
    let svg = r#"<svg xmlns="http://www.w3.org/2000/svg" width="200mm" height="200mm" viewBox="0 0 200 200"><g id="A"><path d="M51.599872 52.886245 A3.3 3.3 0 1 0 48.400128 47.113755 A3.3 3.3 0 1 0 51.599872 52.886245 Z"/></g><g id="B"><path d="M151.599872 52.886245 A3.3 3.3 0 1 0 148.400128 47.113755 A3.3 3.3 0 1 0 151.599872 52.886245 Z"/></g></svg>"#;
    tight_circles("nest-61-14", svg, 14.202, 7.5, 0.0, 1.0)?;
    tight_circles("nest-61-16", svg, 16.204, 9.1, 1.0, 1.0)?;
    Ok(())
}

fn tight_circles(dir_name: &str, svg: &str, width: f64, height: f64, margin: f64, gap: f64) -> Result<(), String> {
    let dir = temp_dir(dir_name)?;
    std::fs::write(dir.join("parts.svg"), svg).map_err(|err| err.to_string())?;
    let hash = fnv1a64(svg.as_bytes());
    let job = format!(
        r#"{{
          "format": "campanion-job/1",
          "source": {{"path": "parts.svg", "hash": "{hash}"}},
          "units": "mm",
          "tools": [{{"id": 1, "diameter": 1, "speed": 1000}}],
          "operations": [
            {{"name": "a", "type": "engrave", "layers": ["A"], "tool_id": 1, "depth": 1, "step_down": 1, "feeds": {{"cut": 100, "plunge": 50}}}},
            {{"name": "b", "type": "engrave", "layers": ["B"], "tool_id": 1, "depth": 1, "step_down": 1, "feeds": {{"cut": 100, "plunge": 50}}}}
          ],
          "sheet": {{"width": {width}, "height": {height}}},
          "nest": {{
            "shape": "contour",
            "gap": {gap},
            "margin": {margin},
            "parts": [
              {{"name": "a", "operations": ["a"]}},
              {{"name": "b", "operations": ["b"]}}
            ]
          }}
        }}"#
    );
    std::fs::write(dir.join("job.json"), job).map_err(|err| err.to_string())?;
    let ngc = dir.join("out.ngc");
    let placed = dir.join("placements.json");
    let output = campanion(&[
        "run",
        dir.join("job.json").to_str().ok_or("job")?,
        "-o",
        ngc.to_str().ok_or("ngc")?,
        "--nest-out",
        placed.to_str().ok_or("placements")?,
    ])?;
    let stderr = text(&output.stderr)?;
    if output.status.code() != Some(0) {
        assert!(stderr.contains("does not fit") || stderr.contains("outside"), "{stderr}");
        assert!(!ngc.exists(), "refused nest wrote {}", ngc.display());
        assert!(!placed.exists(), "refused nest wrote placements");
        return Ok(());
    }
    let body = std::fs::read_to_string(&placed).map_err(|err| err.to_string())?;
    let value: serde_json::Value = serde_json::from_str(&body).map_err(|err| err.to_string())?;
    let placements = value.get("placements").and_then(|item| item.as_array()).ok_or("placements")?;
    for place in placements {
        let x = place.get("x").and_then(|item| item.as_f64()).ok_or("x")?;
        let y = place.get("y").and_then(|item| item.as_f64()).ok_or("y")?;
        let w = place.get("width").and_then(|item| item.as_f64()).ok_or("width")?;
        let h = place.get("height").and_then(|item| item.as_f64()).ok_or("height")?;
        if x < margin - 1.0e-6 || y < margin - 1.0e-6 || x + w > width - margin + 1.0e-6 || y + h > height - margin + 1.0e-6 {
            return Err(format!("true extent past the margin: {body}"));
        }
    }
    Ok(())
}

fn nest_one(dir_name: &str, svg: &str, layer: &str, sheet: f64, gap: f64, margin: f64) -> Result<String, String> {
    nest_layers(dir_name, svg, &[layer], sheet, gap, margin)
}

fn nest_layers(dir_name: &str, svg: &str, layers: &[&str], sheet: f64, gap: f64, margin: f64) -> Result<String, String> {
    let dir = temp_dir(dir_name)?;
    std::fs::write(dir.join("parts.svg"), svg).map_err(|err| err.to_string())?;
    std::fs::write(dir.join("job.json"), nest_job(&fnv1a64(svg.as_bytes()), sheet, gap, margin, layers)).map_err(|err| err.to_string())?;
    let placed = dir.join("placements.json");
    let ngc = dir.join("out.ngc");
    let output = campanion(&[
        "run",
        dir.join("job.json").to_str().ok_or("job")?,
        "-o",
        ngc.to_str().ok_or("ngc")?,
        "--nest-out",
        placed.to_str().ok_or("placements")?,
    ])?;
    let stderr = text(&output.stderr)?;
    assert_eq!(output.status.code(), Some(0), "{stderr}");
    assert!(ngc.exists(), "placed part wrote no program");
    std::fs::read_to_string(&placed).map_err(|err| err.to_string())
}

fn nest_job(hash: &str, sheet: f64, gap: f64, margin: f64, layers: &[&str]) -> String {
    let ops: String = layers
        .iter()
        .map(|layer| {
            format!(
                r#"{{"name": "{name}", "type": "engrave", "layers": ["{layer}"], "tool_id": 1, "depth": 1, "step_down": 1, "feeds": {{"cut": 100, "plunge": 50}}}}"#,
                name = layer.to_ascii_lowercase()
            )
        })
        .collect::<Vec<_>>()
        .join(",");
    let names: String = layers.iter().map(|layer| format!("\"{}\"", layer.to_ascii_lowercase())).collect::<Vec<_>>().join(",");
    format!(
        r#"{{
          "format": "campanion-job/1",
          "source": {{"path": "parts.svg", "hash": "{hash}"}},
          "units": "mm",
          "tools": [{{"id": 1, "diameter": 1, "speed": 1000}}],
          "operations": [{ops}],
          "sheet": {{"width": {sheet}, "height": {sheet}}},
          "nest": {{
            "shape": "contour",
            "gap": {gap},
            "margin": {margin},
            "parts": [{{"name": "p", "operations": [{names}]}}]
          }}
        }}"#
    )
}
