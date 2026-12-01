//! Shipped placeholder calibration models in `examples/cal/`.
//!
//! None of these has been printed or measured. The FDM slice, when it runs, copies
//! printer, filament and process values from `examples/fff/example.fff.json` (example
//! values for tests only). That G-code is not a golden of a proven print.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::cast_possible_truncation)]

use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::process::{Command, Output};

use campanion_mesh::{Mesh, Vec3};
use serde_json::{Value, json};

/// README sizes, millimetres: X, Y, Z. `fdm` models may be sliced with the example FFF job.
const MODELS: &[(&str, [f64; 3], bool)] = &[
    ("cal_dim", [50.0, 40.0, 20.0], true),
    ("cal_fdm_bridge", [41.0, 32.0, 8.5], true),
    ("cal_sla_fine", [48.0, 24.0, 8.0], false),
    ("cal_sla_support", [48.0, 16.0, 8.5], false),
    ("wave_ledge", [32.0, 30.0, 7.0], true),
    ("cal_wave_angles", [48.5, 16.392, 12.0], true),
];

/// Binary STL rounding. `cal_wave_angles` stores 16.392 mm as a float32 about 0.0003 mm larger.
const BBOX_TOL_MM: f64 = 1e-3;
/// Same weld grid as the FFF slicer and resin `is_watertight`.
const WELD_MM: f64 = 1e-6;

fn cal_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples/cal")
}

fn fff_examples() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples/fff")
}

fn tmp(name: &str) -> PathBuf {
    let dir = std::env::var_os("CARGO_TARGET_TMPDIR").map(PathBuf::from).unwrap_or_else(std::env::temp_dir).join("cal_models").join(name);
    std::fs::create_dir_all(&dir).expect("tmp dir");
    dir
}

fn run(args: &[&str]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_campanion")).args(args).env("CAMPANION_CONFIG_DIR", tmp("config")).output().expect("run campanion")
}

fn text(out: &Output) -> String {
    format!("{}{}", String::from_utf8_lossy(&out.stdout), String::from_utf8_lossy(&out.stderr))
}

fn read_json(path: &Path) -> Value {
    serde_json::from_str(&std::fs::read_to_string(path).expect("read")).expect("json")
}

/// Every welded edge belongs to exactly two triangles. This is the closed mesh the slicer can cut
/// into loops without joining or dropping open chains.
fn watertight(mesh: &Mesh) -> bool {
    let mut vertices: HashMap<(i64, i64, i64), u32> = HashMap::new();
    let mut ids = Vec::new();
    let mut next = 0u32;
    let quant = |v: f64| -> Option<i64> {
        let n = (v / WELD_MM).round();
        if n.is_finite() { Some(n as i64) } else { None }
    };
    let key = |p: Vec3| -> Option<(i64, i64, i64)> {
        if p.x.is_finite() && p.y.is_finite() && p.z.is_finite() { Some((quant(p.x)?, quant(p.y)?, quant(p.z)?)) } else { None }
    };
    for tri in mesh.triangles() {
        for p in [tri.a, tri.b, tri.c] {
            let Some(k) = key(p) else { return false };
            if let Some(&id) = vertices.get(&k) {
                ids.push(id);
            } else {
                let id = next;
                next = match next.checked_add(1) {
                    Some(n) => n,
                    None => return false,
                };
                vertices.insert(k, id);
                ids.push(id);
            }
        }
    }
    let mut counts: HashMap<(u32, u32), u32> = HashMap::new();
    let mut i = 0usize;
    while i + 2 < ids.len() {
        let (Some(&a), Some(&b), Some(&c)) = (ids.get(i), ids.get(i + 1), ids.get(i + 2)) else { break };
        for (u, v) in [(a, b), (b, c), (c, a)] {
            if u == v {
                continue;
            }
            let edge = if u < v { (u, v) } else { (v, u) };
            let count = counts.entry(edge).or_insert(0);
            *count = count.saturating_add(1);
        }
        i += 3;
    }
    !counts.is_empty() && counts.values().all(|c| *c == 2)
}

fn near(got: f64, want: f64) -> bool {
    (got - want).abs() <= BBOX_TOL_MM
}

#[test]
fn each_shipped_stl_loads_is_watertight_and_matches_the_readme_bbox() {
    for (name, size, _) in MODELS {
        let path = cal_dir().join(format!("{name}.stl"));
        assert!(path.is_file(), "{name}: missing {}", path.display());
        let bytes = std::fs::read(&path).unwrap_or_else(|err| panic!("{name}: {err}"));
        let mesh = campanion_mesh::parse_stl(&bytes).unwrap_or_else(|err| panic!("{name}: STL: {err}"));
        assert!(!mesh.triangles().is_empty(), "{name}: the slicer would refuse an empty mesh");
        assert!(watertight(&mesh), "{name}: not watertight enough for the slicer to load");
        let bounds = mesh.bounds().unwrap_or_else(|err| panic!("{name}: {err}"));
        let min = bounds.min();
        let max = bounds.max();
        let got = [max.x - min.x, max.y - min.y, max.z - min.z];
        assert!(
            near(got[0], size[0]) && near(got[1], size[1]) && near(got[2], size[2]),
            "{name}: bbox {got:?} mm, README {size:?} mm (tolerance {BBOX_TOL_MM})"
        );
        assert!(
            near(min.x, 0.0) && near(min.y, 0.0) && near(min.z, 0.0),
            "{name}: origin is the minimum corner, got min ({}, {}, {})",
            min.x,
            min.y,
            min.z
        );
    }
}

/// Slice each FDM placeholder with the example printer, filament and process. Acceptance only:
/// the written G-code is not pinned.
#[test]
fn fdm_placeholders_slice_with_the_example_job() {
    let example = fff_examples().join("example.fff.json");
    for (name, _, fdm) in MODELS {
        if !fdm {
            continue;
        }
        let dir = tmp(name);
        std::fs::copy(fff_examples().join("example_printer.machine.json"), dir.join("example_printer.machine.json")).expect("printer");
        std::fs::copy(fff_examples().join("example_pla.filament.json"), dir.join("example_pla.filament.json")).expect("filament");
        let stl_name = format!("{name}.stl");
        std::fs::copy(cal_dir().join(&stl_name), dir.join(&stl_name)).expect("stl");
        let mut job = read_json(&example);
        job["name"] = json!(name);
        job["model"] = json!(stl_name);
        let job_path = dir.join("job.fff.json");
        std::fs::write(&job_path, serde_json::to_string_pretty(&job).unwrap()).unwrap();
        let out_path = dir.join("out.gcode");
        let out = run(&["fff", job_path.to_str().unwrap(), "-o", out_path.to_str().unwrap()]);
        assert!(out.status.success(), "{name}: {}", text(&out));
        assert!(text(&out).contains("checks: passed"), "{name}: {}", text(&out));
        let gcode = std::fs::read_to_string(&out_path).unwrap_or_else(|err| panic!("{name}: {err}"));
        assert!(gcode.contains("G1 ") || gcode.contains("G0 "), "{name}: no moves written");
    }
}
