//! Multi-head Layer 1: typed heads and cribs, setup rules, and unchanged posted output.

use std::path::{Path, PathBuf};
use std::process::{Command, Output};

const PART_SVG: &str = concat!(
    r#"<svg xmlns="http://www.w3.org/2000/svg" width="120mm" height="80mm" viewBox="0 0 120 80">"#,
    r#"<g id="OUTLINE"><rect x="10" y="10" width="100" height="60"/></g>"#,
    r#"<g id="SLOT"><rect x="40" y="30" width="40" height="20"/></g>"#,
    "</svg>",
);

fn temp_dir(name: &str) -> Result<PathBuf, String> {
    let dir = std::env::var_os("CARGO_TARGET_TMPDIR").map(PathBuf::from).unwrap_or_else(std::env::temp_dir);
    let path = dir.join(name);
    std::fs::create_dir_all(&path).map_err(|err| err.to_string())?;
    Ok(path)
}

fn text(bytes: &[u8]) -> Result<String, String> {
    String::from_utf8(bytes.to_vec()).map_err(|err| err.to_string())
}

fn campanion(cwd: &Path, args: &[&str]) -> Result<Output, String> {
    Command::new(env!("CARGO_BIN_EXE_campanion")).args(args).current_dir(cwd).output().map_err(|err| err.to_string())
}

fn fnv1a64(bytes: &[u8]) -> String {
    let mut hash = 0xcbf29ce484222325u64;
    for byte in bytes {
        hash ^= u64::from(*byte);
        hash = hash.wrapping_mul(0x0000_0100_0000_01b3);
    }
    format!("{hash:016x}")
}

fn write(dir: &Path, name: &str, body: &str) -> Result<String, String> {
    let path = dir.join(name);
    std::fs::write(&path, body).map_err(|err| err.to_string())?;
    path.to_str().map(str::to_string).ok_or_else(|| "path is not utf-8".to_string())
}

/// A campanion-job/2 on `part.svg` with the given tools, operations and machine profile path.
fn job(tools: &str, operations: &str, machine: &str) -> String {
    let hash = fnv1a64(PART_SVG.as_bytes());
    format!(
        r#"{{"format":"campanion-job/2","units":"mm","parts":[{{"id":"p","source":{{"path":"part.svg","hash":"{hash}"}}}}],
        "tools":{tools},"operations":{operations},"machine":{machine}}}"#
    )
}

fn run(dir: &Path, job_text: &str, out: &str, post: &str) -> Result<(Option<i32>, String, String), String> {
    write(dir, "job.json", job_text)?;
    let out_path = dir.join(out);
    let _ = std::fs::remove_file(&out_path);
    let out_arg = out_path.to_str().ok_or("path")?.to_string();
    let output = campanion(dir, &["run", "job.json", "-o", &out_arg, "--post", post])?;
    let nc = std::fs::read_to_string(&out_path).unwrap_or_default();
    Ok((output.status.code(), nc, text(&output.stderr)?))
}

fn posted(dir: &Path, job_text: &str, out: &str, post: &str) -> Result<String, String> {
    let (code, nc, stderr) = run(dir, job_text, out, post)?;
    if code != Some(0) {
        return Err(format!("{post} exit {code:?}: {stderr}"));
    }
    Ok(nc)
}

const MILL_OPS: &str = r#"[
  {"name":"slot","type":"pocket","layers":["SLOT"],"tool_id":2,"depth":3.0,"step_down":1.5,"stepover":1.2,
   "entry":{"type":"ramp","angle_deg":5},"feeds":{"cut":1500.0,"plunge":500.0}SLOT_HEAD},
  {"name":"outline","type":"profile","layers":["OUTLINE"],"side":"outside","tool_id":1,"depth":6.0,"step_down":3.0,
   "entry":{"type":"ramp","angle_deg":5},"feeds":{"cut":1500.0,"plunge":500.0}OUTLINE_HEAD}
]"#;

fn mill_ops(head: &str) -> String {
    MILL_OPS.replace("SLOT_HEAD", head).replace("OUTLINE_HEAD", head)
}

const MILL_V2: &str = r#"{"format":"campanion-machine/2","name":"Mill","units":"mm","type":"gantry",
  "heads":[{"id":"spindle","process":"milling","tool_change":{"length":"controller"}}]}"#;

/// The same mill as v3, with a typed crib whose T numbers match the job tool ids, and a plasma peer.
const MILL_V3: &str = r#"{"format":"campanion-machine/3","name":"Mill","units":"mm","type":"gantry","reference_head":"spindle",
  "heads":[
    {"id":"spindle","kind":"spindle","process":"milling","tool_change":{"length":"controller"},
     "changer":{"crib":"spindle","tools":[{"id":"em6","t":1,"cutter":{"diameter":6.0,"h":1}},{"id":"em3","t":2,"cutter":{"diameter":3.0}}]}},
    {"id":"plasma","kind":"plasma","process":"plasma"}]}"#;

const PLASMA_LASER: &str = r#"{"format":"campanion-machine/3","name":"Plasma and laser","units":"mm","type":"gantry","reference_head":"plasma",
  "heads":[
    {"id":"plasma","kind":"plasma","process":"plasma","shared_axes":["x","y"]},
    {"id":"laser","kind":"laser","process":"laser","shared_axes":["x","y"]}]}"#;

const LASER_V2: &str = r#"{"format":"campanion-machine/2","name":"Laser","units":"mm","type":"gantry",
  "heads":[{"id":"laser","process":"laser"}]}"#;

fn laser_op(head: &str) -> String {
    format!(
        r#"[{{"name":"mark","type":"engrave","layers":["SLOT"],"tool_id":1,"depth":0.2,"step_down":0.2,"feeds":{{"cut":600.0}},
        "power":{{"unit":"percent","value":40}}{head}}}]"#
    )
}

#[test]
fn single_head_jobs_post_byte_identical() -> Result<(), String> {
    let dir = temp_dir("campanion-heads-identical")?;
    write(&dir, "part.svg", PART_SVG)?;
    // A two-tool mill job: v2 profile, no links, against v3 typed crib with crib links.
    let v2 = write(&dir, "mill2.json", MILL_V2)?;
    let v3 = write(&dir, "mill3.json", MILL_V3)?;
    let plain_tools = r#"[{"id":1,"diameter":6.0,"speed":12000},{"id":2,"diameter":3.0,"speed":8000}]"#;
    let linked_tools = r#"[{"id":1,"diameter":6.0,"speed":12000,"crib":"em6"},{"id":2,"diameter":3.0,"speed":8000,"crib":"em3"}]"#;
    for post in ["linuxcnc", "mach3", "haas"] {
        let before = posted(&dir, &job(plain_tools, &mill_ops(""), &format!(r#"{{"path":"{v2}"}}"#)), "before.nc", post)?;
        let after =
            posted(&dir, &job(linked_tools, &mill_ops(r#","head":"spindle""#), &format!(r#"{{"path":"{v3}","head":"spindle"}}"#)), "after.nc", post)?;
        if before != after {
            return Err(format!("{post}: typed crib changed the G-code\n--- v2\n{before}\n--- v3\n{after}"));
        }
        if !before.contains("M6") {
            return Err(format!("{post}: expected a tool change\n{before}"));
        }
    }
    // A laser job: single-head v2 laser profile against the laser head of a plasma + laser machine,
    // picked only by the op-level head.
    let laser = write(&dir, "laser2.json", LASER_V2)?;
    let peers = write(&dir, "peers.json", PLASMA_LASER)?;
    let tools = r#"[{"id":1,"kerf":0.1}]"#;
    let before = posted(&dir, &job(tools, &laser_op(""), &format!(r#"{{"path":"{laser}"}}"#)), "laser_before.nc", "grbl_laser")?;
    let after = posted(&dir, &job(tools, &laser_op(r#","head":"laser""#), &format!(r#"{{"path":"{peers}"}}"#)), "laser_after.nc", "grbl_laser")?;
    if before != after {
        return Err(format!("laser head of a peer machine changed the G-code\n--- v2\n{before}\n--- v3\n{after}"));
    }
    Ok(())
}

#[test]
fn a_job_on_two_heads_is_checked_then_refused_until_head_change_output_exists() -> Result<(), String> {
    let dir = temp_dir("campanion-heads-two")?;
    write(&dir, "part.svg", PART_SVG)?;
    let peers = write(&dir, "peers.json", &PLASMA_LASER.replace(r#""process":"laser","#, r#""process":"laser","offset":{"x":50,"y":0,"z":0},"#))?;
    let ops = r#"[
      {"name":"cut","type":"profile","layers":["OUTLINE"],"side":"outside","tool_id":1,"depth":6.0,"step_down":6.0,"feeds":{"cut":1500.0},"head":"plasma"},
      {"name":"mark","type":"engrave","layers":["SLOT"],"tool_id":2,"depth":0.2,"step_down":0.2,"feeds":{"cut":600.0},"power":{"unit":"percent","value":40},"head":"laser"}]"#;
    let text_job = job(r#"[{"id":1,"kerf":1.5},{"id":2,"kerf":0.1}]"#, ops, &format!(r#"{{"path":"{peers}"}}"#));
    let (code, nc, stderr) = run(&dir, &text_job, "two.nc", "plasma")?;
    if code == Some(0) || !nc.is_empty() {
        return Err(format!("a two-head job was posted: {code:?}\n{nc}"));
    }
    if !stderr.contains("not supported yet: this job runs on more than one head (plasma, laser)") {
        return Err(stderr);
    }
    // `campanion machine --job` checks the same setup without posting.
    let job_path = write(&dir, "two.json", &text_job)?;
    let output = campanion(&dir, &["machine", &peers, "--job", &job_path])?;
    let stdout = text(&output.stdout)?;
    if output.status.code() != Some(0) || !stdout.contains("op cut: head plasma") || !stdout.contains("op mark: head laser") {
        return Err(format!("{:?}\n{stdout}\n{}", output.status.code(), text(&output.stderr)?));
    }
    if !stdout.contains("posting a job on more than one head is not supported yet") {
        return Err(stdout);
    }
    Ok(())
}

#[test]
fn setup_problems_refuse_the_job_with_every_message() -> Result<(), String> {
    let dir = temp_dir("campanion-heads-refuse")?;
    write(&dir, "part.svg", PART_SVG)?;
    // Multi-tool job on a spindle with no tool-change setup.
    let no_change = write(&dir, "nochange.json", &MILL_V2.replace(r#","tool_change":{"length":"controller"}"#, ""))?;
    let tools = r#"[{"id":1,"diameter":6.0,"speed":12000},{"id":2,"diameter":3.0,"speed":8000}]"#;
    let (code, nc, stderr) = run(&dir, &job(tools, &mill_ops(""), &format!(r#"{{"path":"{no_change}"}}"#)), "j10.nc", "linuxcnc")?;
    if code == Some(0) || !nc.is_empty() {
        return Err(format!("multi-tool job without tool_change was posted\n{nc}"));
    }
    if !stderr.contains("Ops on head `spindle` use tools 1 and 2, but the head has no tool_change setup.") || !stderr.contains("(J10)") {
        return Err(stderr);
    }
    // A plasma op linked to a crib tool with a different T and H, reported together.
    let v3 = write(&dir, "mill3.json", MILL_V3)?;
    let ops = r#"[{"name":"outline","type":"profile","layers":["OUTLINE"],"side":"outside","tool_id":3,"depth":6.0,"step_down":6.0,"feeds":{"cut":1500.0},"head":"plasma"}]"#;
    let (code, _, stderr) = run(&dir, &job(r#"[{"id":3,"diameter":6.0,"crib":"em6"}]"#, ops, &format!(r#"{{"path":"{v3}"}}"#)), "j3.nc", "plasma")?;
    if code == Some(0) {
        return Err("linked plasma op was posted".to_string());
    }
    for want in [
        "job setup on machine `Mill` (3 problems):",
        "Tool 3 links to `em6`, which uses H1, but the post writes the length offset as H3. Set h to 3 or leave it empty. (J9)",
        "Op `outline` runs on head `plasma`, which has no tool crib, so its tool 3 can't link to crib tool `em6`. Plasma ops use a material instead. (J3)",
        "Tool 3 links to `em6`, which is T1. The job tool id is the posted T number, so set it to 1. (J9)",
    ] {
        if !stderr.contains(want) {
            return Err(format!("missing `{want}` in\n{stderr}"));
        }
    }
    Ok(())
}

#[test]
fn machine_command_lists_peers_migrates_and_refuses_bad_setups() -> Result<(), String> {
    let dir = temp_dir("campanion-heads-machine")?;
    let peers = write(&dir, "peers.json", PLASMA_LASER)?;
    let out = dir.join("peers3.json");
    let out_arg = out.to_str().ok_or("path")?.to_string();
    let output = campanion(&dir, &["machine", &peers, "-o", &out_arg])?;
    let stdout = text(&output.stdout)?;
    if output.status.code() != Some(0) {
        return Err(format!("{stdout}\n{}", text(&output.stderr)?));
    }
    for want in [
        "bed not entered",
        "reference head plasma",
        "head plasma: kind plasma; process plasma; no tool crib; reference head; shared axes: x, y",
        "head laser: kind laser; process laser; no tool crib; no offset from plasma entered; shared axes: x, y",
        "machine setup OK",
    ] {
        if !stdout.contains(want) {
            return Err(format!("missing `{want}` in\n{stdout}"));
        }
    }
    let written = std::fs::read_to_string(&out).map_err(|err| err.to_string())?;
    if !written.contains("\"campanion-machine/3\"") {
        return Err(written);
    }
    // A v2 file with an untyped changer on a plasma head is refused, with the rule id.
    let legacy = write(
        &dir,
        "legacy.json",
        r#"{"format":"campanion-machine/2","name":"Old","units":"mm","type":"gantry","heads":[{"id":"plasma","process":"plasma","changer":{"tools":[{"id":"a"}]}}]}"#,
    )?;
    let output = campanion(&dir, &["machine", &legacy])?;
    let stderr = text(&output.stderr)?;
    if output.status.code() == Some(0)
        || !stderr.contains("Head `plasma` is a plasma head and can't have a tool crib. Remove the crib or change the head kind. (P1)")
    {
        return Err(format!("{:?}\n{stderr}", output.status.code()));
    }
    if !text(&output.stdout)?.contains("(campanion-machine/2, saved as campanion-machine/3)") {
        return Err("v2 migration note missing".to_string());
    }
    Ok(())
}
