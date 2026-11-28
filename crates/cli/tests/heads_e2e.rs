//! Multi-head Layers 1 and 2: typed heads and cribs, setup rules, unchanged single-head output,
//! head-change G-code for plasma and laser peers, and the generic-output notice.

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

/// Plasma and laser on one carriage, with every head-change value entered. The numbers and lines
/// are test values; each one must come back in the posted program unchanged.
const PLASMA_LASER_READY: &str = r#"{"format":"campanion-machine/3","name":"Plasma and laser","units":"mm","type":"gantry","reference_head":"plasma",
  "heads":[
    {"id":"plasma","kind":"plasma","process":"plasma","shared_axes":["x","y"],
     "head_change":{"retract_z":-2.5,"park":["M65 P1"],"activate":["M64 P0"],"offset":["G54"]}},
    {"id":"laser","kind":"laser","process":"laser","offset":{"x":50,"y":0,"z":0},"shared_axes":["x","y"],
     "head_change":{"retract_z":-7.25,"park":["M65 P0"],"activate":["M64 P1"],"offset":["G55"]}}]}"#;

const TWO_HEAD_OPS: &str = r#"[
  {"name":"cut","type":"profile","layers":["OUTLINE"],"side":"outside","tool_id":1,"depth":6.0,"step_down":6.0,"feeds":{"cut":1500.0},"head":"plasma"},
  {"name":"mark","type":"engrave","layers":["SLOT"],"tool_id":2,"depth":0.2,"step_down":0.2,"feeds":{"cut":600.0},"power":{"unit":"percent","value":40},"head":"laser"},
  {"name":"slot","type":"profile","layers":["SLOT"],"side":"inside","tool_id":1,"depth":6.0,"step_down":6.0,"feeds":{"cut":1500.0},"head":"plasma"}]"#;

const TWO_HEAD_TOOLS: &str = r#"[{"id":1,"kerf":1.5},{"id":2,"kerf":0.1}]"#;

fn two_head_job(profile_path: &str) -> String {
    job(TWO_HEAD_TOOLS, TWO_HEAD_OPS, &format!(r#"{{"path":"{profile_path}"}}"#))
}

/// The lines from each `HEAD CHANGE` comment through the first move that lowers Z after it, with
/// the sequence number removed.
fn head_change_blocks(nc: &str) -> Vec<Vec<String>> {
    let lines: Vec<String> = nc
        .lines()
        .map(|line| match line.split_once(' ') {
            Some((number, rest)) if number.starts_with('N') && number[1..].chars().all(|ch| ch.is_ascii_digit()) => rest.to_string(),
            _ => line.to_string(),
        })
        .collect();
    let mut blocks = Vec::new();
    let mut index = 0;
    while index < lines.len() {
        if lines[index].starts_with("(HEAD CHANGE") {
            let mut block = Vec::new();
            let mut saw_xy = false;
            while index < lines.len() {
                let line = lines[index].clone();
                index += 1;
                let done = saw_xy && line.contains('Z');
                if line.starts_with("G0 X") {
                    saw_xy = true;
                }
                block.push(line);
                if done {
                    break;
                }
            }
            blocks.push(block);
        } else {
            index += 1;
        }
    }
    blocks
}

#[test]
fn plasma_laser_job_posts_the_head_change_sequence_from_the_profile() -> Result<(), String> {
    let dir = temp_dir("campanion-heads-l2")?;
    write(&dir, "part.svg", PART_SVG)?;
    let peers = write(&dir, "peers.json", PLASMA_LASER_READY)?;
    write(&dir, "job.json", &two_head_job(&peers))?;
    let out = dir.join("two.nc");
    let ir = dir.join("two.ir.json");
    let output = campanion(&dir, &["run", "job.json", "-o", out.to_str().ok_or("path")?, "--post", "plasma", "--ir", ir.to_str().ok_or("path")?])?;
    let stderr = text(&output.stderr)?;
    if output.status.code() != Some(0) {
        return Err(stderr);
    }
    if stderr.contains("GENERIC OUTPUT") {
        return Err(format!("a profile job got the generic warning: {stderr}"));
    }
    let nc = std::fs::read_to_string(&out).map_err(|err| err.to_string())?;
    if nc.contains("GENERIC OUTPUT") {
        return Err(format!("a profile job got the generic notice\n{nc}"));
    }
    let blocks = head_change_blocks(&nc);
    let want: Vec<Vec<&str>> = vec![
        // Program start: select the first head. Retract with its own Z, activate, offset.
        vec!["(HEAD CHANGE TO plasma)", "G53 G0 Z-2.5000", "M64 P0", "G54", "(END HEAD CHANGE)", "T1 M6"],
        // Plasma to laser: plasma's retract Z, plasma park, laser activate, laser offset.
        vec!["(HEAD CHANGE plasma TO laser)", "G53 G0 Z-2.5000", "M65 P1", "M64 P1", "G55", "(END HEAD CHANGE)", "T2 M6"],
        // Laser back to plasma: laser's retract Z, laser park, plasma activate, plasma offset.
        vec!["(HEAD CHANGE laser TO plasma)", "G53 G0 Z-7.2500", "M65 P0", "M64 P0", "G54", "(END HEAD CHANGE)", "T1 M6"],
    ];
    if blocks.len() != want.len() {
        return Err(format!("expected {} head changes, got {}\n{nc}", want.len(), blocks.len()));
    }
    for (got, want) in blocks.iter().zip(&want) {
        if got.len() != want.len() + 2 || got[..want.len()] != want[..] {
            return Err(format!("head change\n got  {got:?}\n want {want:?} then G0 X Y, then Z\n{nc}"));
        }
        // After the change: a rapid in X and Y only, then a separate move that lowers Z.
        let xy = &got[want.len()];
        let z = &got[want.len() + 1];
        if !xy.starts_with("G0 X") || xy.contains('Z') || !z.contains('Z') || z.contains("G53") {
            return Err(format!("expected G0 X Y then Z after the change, got `{xy}` / `{z}`"));
        }
    }
    // Process off comes before every head change: no torch or laser is on across it.
    let numbered: Vec<&str> = nc.lines().collect();
    for (index, line) in numbered.iter().enumerate() {
        if line.contains("(HEAD CHANGE ") && line.contains(" TO ") && !line.contains("(HEAD CHANGE TO") {
            let before = numbered[..index].iter().rev().find(|line| line.contains("M3") || line.contains("M5")).copied().unwrap_or("");
            if !before.contains("M5") {
                return Err(format!("process is not off before `{line}`: last was `{before}`"));
            }
        }
    }
    let ir_text = std::fs::read_to_string(&ir).map_err(|err| err.to_string())?;
    for want in [r#""format": "campanion-ir/2""#, r#""type": "head_change""#, r#""from": "plasma""#, r#""head": "laser""#] {
        if !ir_text.contains(want) {
            return Err(format!("IR is missing {want}"));
        }
    }
    // Audit reads the program, skipping the user's lines inside each block.
    let audit = campanion(&dir, &["audit", out.to_str().ok_or("path")?, "--post", "plasma"])?;
    if audit.status.code() != Some(0) {
        return Err(format!("audit: {}", text(&audit.stderr)?));
    }
    // The other posts with a head-change sequence write the same blocks in their own number format.
    for (post, retract) in [("linuxcnc", "G53 G0 Z-7.2500"), ("grbl", "G53 G0 Z-7.25")] {
        let nc = posted(&dir, &two_head_job(&peers), &format!("two.{post}.nc"), post)?;
        let blocks = head_change_blocks(&nc);
        if blocks.len() != 3 || !blocks[2].iter().any(|line| line == retract) || !blocks[2].iter().any(|line| line == "G54") {
            return Err(format!("{post}: unexpected head changes {blocks:?}\n{nc}"));
        }
    }
    // `campanion machine --job` checks the same setup without posting.
    let job_path = write(&dir, "two.json", &two_head_job(&peers))?;
    let output = campanion(&dir, &["machine", &peers, "--job", &job_path])?;
    let stdout = text(&output.stdout)?;
    if output.status.code() != Some(0)
        || !stdout.contains("op cut: head plasma")
        || !stdout.contains("op mark: head laser")
        || !stdout.contains("job setup OK\n")
    {
        return Err(format!("{:?}\n{stdout}\n{}", output.status.code(), text(&output.stderr)?));
    }
    Ok(())
}

#[test]
fn head_change_refuses_missing_values_and_posts_without_a_sequence() -> Result<(), String> {
    let dir = temp_dir("campanion-heads-l2-refuse")?;
    write(&dir, "part.svg", PART_SVG)?;
    // No head_change on either head: no offset line is made up.
    let bare = write(&dir, "bare.json", &PLASMA_LASER.replace(r#""process":"laser","#, r#""process":"laser","offset":{"x":50,"y":0,"z":0},"#))?;
    let (code, nc, stderr) = run(&dir, &two_head_job(&bare), "bare.nc", "plasma")?;
    if code == Some(0) || !nc.is_empty() {
        return Err(format!("posted without offset lines: {code:?}\n{nc}"));
    }
    for want in ["Head `plasma` is the reference head but has no head_change offset lines.", "Head `laser` has no head_change offset lines.", "(J12)"]
    {
        if !stderr.contains(want) {
            return Err(format!("missing `{want}` in\n{stderr}"));
        }
    }
    // A head_change block with no offset line is refused the same way.
    let no_offset = write(&dir, "nooffset.json", &PLASMA_LASER_READY.replace(r#","offset":["G55"]"#, ""))?;
    let (code, _, stderr) = run(&dir, &two_head_job(&no_offset), "nooffset.nc", "plasma")?;
    if code == Some(0) || !stderr.contains("Head `laser` has no head_change offset lines.") {
        return Err(format!("{code:?}\n{stderr}"));
    }
    // Heads on separate carriages need a corridor.
    let separate = write(&dir, "separate.json", &PLASMA_LASER_READY.replace(r#""shared_axes":["x","y"],"#, ""))?;
    let (code, _, stderr) = run(&dir, &two_head_job(&separate), "separate.nc", "plasma")?;
    if code == Some(0) || !stderr.contains("doesn't share X and Y with `plasma`, so they move separately.") || !stderr.contains("(J13)") {
        return Err(format!("{code:?}\n{stderr}"));
    }
    // With a corridor on each head, its points are written in machine coordinates.
    let corridor = PLASMA_LASER_READY
        .replace(r#""shared_axes":["x","y"],"#, "")
        .replace(r#""offset":["G54"]"#, r#""offset":["G54"],"corridor":[{"x":5,"y":400},{"x":5,"y":10}]"#)
        .replace(r#""offset":["G55"]"#, r#""offset":["G55"],"corridor":[{"x":900,"y":400}]"#);
    let corridor = write(&dir, "corridor.json", &corridor)?;
    let nc = posted(&dir, &two_head_job(&corridor), "corridor.nc", "plasma")?;
    let blocks = head_change_blocks(&nc);
    let to_laser = blocks.get(1).ok_or("no second head change")?;
    let want = ["(HEAD CHANGE plasma TO laser)", "G53 G0 Z-2.5000", "G53 G0 X900.0000 Y400.0000", "M65 P1", "M64 P1", "G55", "(END HEAD CHANGE)"];
    if to_laser[..want.len()] != want {
        return Err(format!("corridor block {to_laser:?}"));
    }
    let to_plasma = blocks.get(2).ok_or("no third head change")?;
    if !to_plasma.iter().any(|line| line == "G53 G0 X5.0000 Y400.0000") || !to_plasma.iter().any(|line| line == "G53 G0 X5.0000 Y10.0000") {
        return Err(format!("corridor block {to_plasma:?}"));
    }
    // Posts without a head-change sequence refuse the job, and so does output without a post.
    let ready = write(&dir, "ready.json", PLASMA_LASER_READY)?;
    for post in ["grbl_laser", "fanuc", "mach3"] {
        let (code, nc, stderr) = run(&dir, &two_head_job(&ready), &format!("refused.{post}.nc"), post)?;
        if code == Some(0)
            || !nc.is_empty()
            || !stderr.contains(&format!("post `{post}` has no head-change sequence, so a job on more than one head cannot be posted with it"))
        {
            return Err(format!("{post}: {code:?}\n{stderr}"));
        }
    }
    write(&dir, "job.json", &two_head_job(&ready))?;
    let output = campanion(&dir, &["run", "job.json", "-o", dir.join("nopost.nc").to_str().ok_or("path")?])?;
    if output.status.code() == Some(0) || !text(&output.stderr)?.contains("this job runs on more than one head; post it with --post") {
        return Err(format!("no-post run: {:?} {}", output.status.code(), text(&output.stderr)?));
    }
    // Head-change G-code is written for plasma and laser heads only so far.
    let mill = write(
        &dir,
        "mill3.json",
        &MILL_V3.replace(
            r#"{"id":"plasma","kind":"plasma","process":"plasma"}"#,
            r#"{"id":"plasma","kind":"plasma","process":"plasma","offset":{"x":100,"y":0,"z":0}}"#,
        ),
    )?;
    let ops = r#"[
      {"name":"face","type":"pocket","layers":["SLOT"],"tool_id":1,"depth":1.0,"step_down":1.0,"stepover":1.2,"feeds":{"cut":1500.0,"plunge":500.0},"head":"spindle"},
      {"name":"outline","type":"profile","layers":["OUTLINE"],"side":"outside","tool_id":3,"depth":6.0,"step_down":6.0,"feeds":{"cut":1500.0},"head":"plasma"}]"#;
    let (code, _, stderr) = run(
        &dir,
        &job(r#"[{"id":1,"diameter":6.0,"speed":12000,"crib":"em6"},{"id":3,"kerf":1.5}]"#, ops, &format!(r#"{{"path":"{mill}"}}"#)),
        "mixed.nc",
        "linuxcnc",
    )?;
    if code == Some(0) || !stderr.contains("not supported yet: this job runs on more than one head (spindle (spindle), plasma (plasma)). Head-change G-code is only written for plasma and laser heads so far") {
        return Err(format!("spindle + plasma: {code:?}\n{stderr}"));
    }
    Ok(())
}

#[test]
fn head_change_setup_leaves_single_head_output_byte_identical() -> Result<(), String> {
    let dir = temp_dir("campanion-heads-l2-single")?;
    write(&dir, "part.svg", PART_SVG)?;
    let bare = write(&dir, "bare.json", PLASMA_LASER)?;
    let ready = write(&dir, "ready.json", PLASMA_LASER_READY)?;
    let tools = r#"[{"id":1,"kerf":0.1}]"#;
    for post in ["grbl_laser", "plasma", "linuxcnc"] {
        let before = posted(&dir, &job(tools, &laser_op(r#","head":"laser""#), &format!(r#"{{"path":"{bare}"}}"#)), "single_before.nc", post)?;
        let after = posted(&dir, &job(tools, &laser_op(r#","head":"laser""#), &format!(r#"{{"path":"{ready}"}}"#)), "single_after.nc", post)?;
        if before != after || before.contains("HEAD CHANGE") {
            return Err(format!("{post}: head_change setup changed a single-head job\n--- before\n{before}\n--- after\n{after}"));
        }
    }
    Ok(())
}

#[test]
fn no_profile_jobs_get_the_generic_output_notice_and_warning() -> Result<(), String> {
    let dir = temp_dir("campanion-heads-generic")?;
    write(&dir, "part.svg", PART_SVG)?;
    let tools = r#"[{"id":1,"kerf":0.1}]"#;
    let no_profile = format!(
        r#"{{"format":"campanion-job/2","units":"mm","parts":[{{"id":"p","source":{{"path":"part.svg","hash":"{}"}}}}],"tools":{tools},"operations":{}}}"#,
        fnv1a64(PART_SVG.as_bytes()),
        laser_op("")
    );
    let notice =
        "(GENERIC OUTPUT: no machine profile.)\n(Not checked against any machine.)\n(Review before running. Use at operator's discretion.)\n";
    for (post, header_end) in [("grbl_laser", "M4 S0\n"), ("plasma", "N70 G64 P0.05\n"), ("fanuc", "")] {
        let (code, nc, stderr) = run(&dir, &no_profile, &format!("generic.{post}.nc"), post)?;
        if code != Some(0) {
            return Err(format!("{post}: {stderr}"));
        }
        if !nc.contains(notice) || (!header_end.is_empty() && !nc.contains(&format!("{header_end}{notice}"))) {
            return Err(format!("{post}: notice is not right after the header\n{nc}"));
        }
        if !stderr.contains("campanion: warning: GENERIC OUTPUT: no machine profile. Not checked against any machine. Review before running; use at operator's discretion.") {
            return Err(format!("{post}: stderr {stderr}"));
        }
    }
    // The notice lines carry no sequence number, so the numbered program after them is unchanged.
    let laser = write(&dir, "laser2.json", LASER_V2)?;
    let profiled = posted(&dir, &job(tools, &laser_op(""), &format!(r#"{{"path":"{laser}"}}"#)), "profiled.nc", "plasma")?;
    let (_, generic, _) = run(&dir, &no_profile, "generic2.plasma.nc", "plasma")?;
    if generic.replacen(notice, "", 1) != profiled || profiled.contains("GENERIC") {
        return Err(format!("only the notice should differ\n--- generic\n{generic}\n--- profiled\n{profiled}"));
    }
    // Without --post, the plain NGC output starts with the notice.
    write(&dir, "job.json", &no_profile)?;
    let out = dir.join("plain.ngc");
    let output = campanion(&dir, &["run", "job.json", "-o", out.to_str().ok_or("path")?])?;
    let plain = std::fs::read_to_string(&out).map_err(|err| err.to_string())?;
    if output.status.code() != Some(0) || !plain.starts_with(notice) {
        return Err(format!("plain output\n{plain}"));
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
