//! `send` and `link`: upload CAMpanion FFF G-code to PrusaLink over its documented v1 API.
//!
//! Upload only by default. The print starts only with `--start`. Connection settings live in
//! `<config>/prusalink/NAME.json` (`campanion-prusalink/1`), entered by the user with
//! `campanion link set`; nothing is guessed. The password is stored in that file in plain text,
//! readable only by its owner (0600), and is never printed.

use std::ffi::OsString;
use std::io::{self, Read, Write};
use std::path::{Path, PathBuf};
use std::process::ExitCode;

use campanion_link::{LinkSettings, UploadOptions, is_campanion_fff_gcode, load_settings, save_settings, upload};

use crate::error::CliError;
use crate::profiles::{ProfileStore, valid_profile_id};

/// `<config>/prusalink`.
pub fn link_dir(store: &ProfileStore) -> PathBuf {
    store.root().join("prusalink")
}

/// `<config>/prusalink/NAME.json`, after checking the name.
pub fn link_path(store: &ProfileStore, name: &str) -> Result<PathBuf, CliError> {
    if !valid_profile_id(name) {
        return Err(CliError::usage("a PrusaLink name must start with a letter or digit and contain only letters, digits, '.', '_' or '-'"));
    }
    Ok(link_dir(store).join(format!("{name}.json")))
}

/// Saved PrusaLink names, sorted.
pub fn link_names(store: &ProfileStore) -> Vec<String> {
    let mut names: Vec<String> = std::fs::read_dir(link_dir(store))
        .map(|rd| {
            rd.filter_map(|e| e.ok())
                .filter_map(|e| {
                    let p = e.path();
                    (p.extension().and_then(|x| x.to_str()) == Some("json"))
                        .then(|| p.file_stem().and_then(|s| s.to_str()).map(str::to_string))
                        .flatten()
                })
                .filter(|n| valid_profile_id(n))
                .collect()
        })
        .unwrap_or_default();
    names.sort();
    names
}

fn arg_str(a: &OsString) -> Result<&str, CliError> {
    a.to_str().ok_or_else(|| CliError::usage("arguments must be UTF-8"))
}

/// Default remote name: the local file name, which must end in `.gcode`.
pub fn default_remote_name(file: &Path) -> Result<String, CliError> {
    file.file_name()
        .and_then(|n| n.to_str())
        .map(str::to_string)
        .filter(|n| n.to_ascii_lowercase().ends_with(".gcode"))
        .ok_or_else(|| CliError::usage("the file name does not end in .gcode; give --name REMOTE.gcode"))
}

/// Check the file is CAMpanion FFF output before it goes anywhere.
pub fn read_gcode(file: &Path) -> Result<Vec<u8>, CliError> {
    let bytes = std::fs::read(file).map_err(|e| CliError::run(format!("cannot read {}: {e}", file.display())))?;
    if !is_campanion_fff_gcode(&bytes) {
        return Err(CliError::run(format!(
            "{} does not start with the CAMpanion FFF header; `send` uploads only G-code written by `campanion fff`",
            file.display()
        )));
    }
    Ok(bytes)
}

/// `campanion send FILE.gcode --link NAME [--name REMOTE.gcode] [--overwrite] [--start]`
pub fn send_command(args: &[OsString]) -> Result<ExitCode, CliError> {
    let mut file = None;
    let mut link = None;
    let mut remote = None;
    let mut overwrite = false;
    let mut start = false;
    let mut it = args.iter();
    while let Some(a) = it.next() {
        match arg_str(a)? {
            "--link" => link = Some(arg_str(it.next().ok_or_else(|| CliError::usage("--link needs a name"))?)?.to_string()),
            "--name" => remote = Some(arg_str(it.next().ok_or_else(|| CliError::usage("--name needs a file name"))?)?.to_string()),
            "--overwrite" => overwrite = true,
            "--start" => start = true,
            s if s.starts_with('-') => return Err(CliError::usage(format!("send: unknown option {s}"))),
            s => {
                if file.replace(PathBuf::from(s)).is_some() {
                    return Err(CliError::usage("send takes one G-code file"));
                }
            }
        }
    }
    let file = file.ok_or_else(|| CliError::usage("send needs a G-code file"))?;
    let link = link.ok_or_else(|| CliError::usage("send needs --link NAME (create one with `campanion link set`)"))?;
    let store = ProfileStore::from_env()?;
    let path = link_path(&store, &link)?;
    if !path.exists() {
        return Err(CliError::run(format!(
            "no PrusaLink settings named `{link}` in {}; create them with `campanion link set {link} …`",
            link_dir(&store).display()
        )));
    }
    let settings = load_settings(&path).map_err(|e| CliError::run(format!("{}: {e}", path.display())))?;
    let remote_name = match remote {
        Some(r) => r,
        None => default_remote_name(&file)?,
    };
    let gcode = read_gcode(&file)?;
    let mut err = io::stderr();
    let _ = writeln!(err, "campanion: this G-code has not been proven on a printer; check it before printing.");
    let options = UploadOptions { remote_name, overwrite, start };
    let outcome = upload(&settings, &gcode, &options).map_err(|e| CliError::run(e.to_string()))?;
    let what = if outcome.started { "uploaded and asked PrusaLink to start printing" } else { "uploaded (not started)" };
    let _ = writeln!(io::stdout(), "{what}: {} on {}", outcome.path, settings.host);
    Ok(ExitCode::SUCCESS)
}

/// `campanion link set NAME --host H --username U --storage S --password-stdin`,
/// `campanion link list`, `campanion link show NAME`.
pub fn link_command(args: &[OsString]) -> Result<ExitCode, CliError> {
    let Some((sub, rest)) = args.split_first() else {
        return Err(CliError::usage("link needs set, list or show"));
    };
    let store = ProfileStore::from_env()?;
    match arg_str(sub)? {
        "list" => {
            let mut out = io::stdout();
            for n in link_names(&store) {
                let _ = writeln!(out, "{n}");
            }
            Ok(ExitCode::SUCCESS)
        }
        "show" => {
            let [name] = rest else { return Err(CliError::usage("link show NAME")) };
            let path = link_path(&store, arg_str(name)?)?;
            let s = load_settings(&path).map_err(|e| CliError::run(e.to_string()))?;
            let _ = writeln!(
                io::stdout(),
                "host: {}\nusername: {}\npassword: (set, not shown)\nstorage: {}\nfile: {}",
                s.host,
                s.username,
                s.storage,
                path.display()
            );
            Ok(ExitCode::SUCCESS)
        }
        "set" => {
            let Some((name, rest)) = rest.split_first() else {
                return Err(CliError::usage("link set NAME --host H --username U --storage S --password-stdin"));
            };
            let name = arg_str(name)?.to_string();
            let path = link_path(&store, &name)?;
            let (mut host, mut username, mut storage, mut pw_stdin) = (None, None, None, false);
            let mut it = rest.iter();
            while let Some(a) = it.next() {
                let mut val = |flag: &str| -> Result<String, CliError> {
                    Ok(arg_str(it.next().ok_or_else(|| CliError::usage(format!("{flag} needs a value")))?)?.to_string())
                };
                match arg_str(a)? {
                    "--host" => host = Some(val("--host")?),
                    "--username" => username = Some(val("--username")?),
                    "--storage" => storage = Some(val("--storage")?),
                    "--password-stdin" => pw_stdin = true,
                    "--password" => return Err(CliError::usage("passwords are not taken on the command line; pipe it with --password-stdin")),
                    s => return Err(CliError::usage(format!("link set: unknown argument {s}"))),
                }
            }
            let mut missing = Vec::new();
            if host.is_none() {
                missing.push("--host");
            }
            if username.is_none() {
                missing.push("--username");
            }
            if storage.is_none() {
                missing.push("--storage");
            }
            if !pw_stdin {
                missing.push("--password-stdin");
            }
            if !missing.is_empty() {
                return Err(CliError::usage(format!("link set is missing: {}", missing.join(", "))));
            }
            let mut password = String::new();
            io::stdin().read_to_string(&mut password)?;
            let password = password.trim_end_matches(['\r', '\n']).to_string();
            let settings = LinkSettings {
                name: name.clone(),
                host: host.unwrap_or_default(),
                username: username.unwrap_or_default(),
                password,
                storage: storage.unwrap_or_default().trim_matches('/').to_string(),
            };
            save_settings(&path, &settings).map_err(|e| CliError::run(e.to_string()))?;
            let _ = writeln!(io::stdout(), "saved {} (owner-only; the password is stored in plain text there)", path.display());
            Ok(ExitCode::SUCCESS)
        }
        s => Err(CliError::usage(format!("link: unknown subcommand {s}"))),
    }
}
