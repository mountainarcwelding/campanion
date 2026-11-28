//! Upload to PrusaLink through its documented v1 API.
//!
//! Endpoints used, all from Prusa's OpenAPI specification (`spec/openapi.yaml`, Prusa-Link-Web):
//!
//! * `GET /api/version` — must report `capabilities.upload-by-put: true`.
//! * `GET /api/v1/storage` — the chosen storage must be listed, `available`, and not `read_only`.
//! * `PUT /api/v1/files/{storage}/{path}` — the G-code as `application/octet-stream`, with
//!   `Print-After-Upload: ?0` (the default) or `?1` only when the caller asks to start, and
//!   `Overwrite: ?0` unless the caller asks to replace an existing file. `201 Created` is success.
//!
//! Every request uses HTTP Digest (`digestAuth` in the spec).

use std::fmt;
use std::path::Path;

use serde_json::Value;

use crate::digest::{self, Challenge};
use crate::error::{LinkError, Result};
use crate::http::{self, Endpoint, Response};

/// Format tag of the settings file.
pub const LINK_FORMAT: &str = "campanion-prusalink/1";

/// One PrusaLink host, as entered by the user. Every value is required; nothing is defaulted.
#[derive(Clone, PartialEq, Eq)]
pub struct LinkSettings {
    /// Optional label shown in the GUI.
    pub name: String,
    /// `host`, `host:port` or `http://host[:port]`.
    pub host: String,
    pub username: String,
    pub password: String,
    /// Storage name as PrusaLink lists it, without the slash (e.g. the storage at path `/local`
    /// is `local`).
    pub storage: String,
}

impl fmt::Debug for LinkSettings {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("LinkSettings")
            .field("name", &self.name)
            .field("host", &self.host)
            .field("username", &self.username)
            .field("password", &"<hidden>")
            .field("storage", &self.storage)
            .finish()
    }
}

fn settings_err(msg: impl Into<String>) -> LinkError {
    LinkError::Settings(msg.into())
}

/// Parse a `campanion-prusalink/1` settings document, listing every missing value at once.
pub fn parse_settings(text: &str) -> Result<LinkSettings> {
    let v: Value = serde_json::from_str(text).map_err(|e| settings_err(format!("PrusaLink settings are not valid JSON: {e}")))?;
    let obj = v.as_object().ok_or_else(|| settings_err("PrusaLink settings must be a JSON object"))?;
    match obj.get("format").and_then(Value::as_str) {
        Some(LINK_FORMAT) => {}
        Some(other) => return Err(settings_err(format!("PrusaLink settings format `{other}` is not `{LINK_FORMAT}`"))),
        None => return Err(settings_err(format!("PrusaLink settings need \"format\": \"{LINK_FORMAT}\""))),
    }
    let mut missing = Vec::new();
    let mut get = |key: &'static str| match obj.get(key).and_then(Value::as_str).map(str::trim) {
        Some(s) if !s.is_empty() => s.to_string(),
        _ => {
            missing.push(key);
            String::new()
        }
    };
    let host = get("host");
    let username = get("username");
    let password = get("password");
    let storage = get("storage");
    if !missing.is_empty() {
        return Err(settings_err(format!("PrusaLink settings are missing: {}", missing.join(", "))));
    }
    let name = obj.get("name").and_then(Value::as_str).unwrap_or("").trim().to_string();
    let settings = LinkSettings { name, host, username, password, storage: storage.trim_matches('/').to_string() };
    validate(&settings)?;
    Ok(settings)
}

/// Check values without contacting the host.
pub fn validate(settings: &LinkSettings) -> Result<()> {
    Endpoint::parse(&settings.host)?;
    if settings.username.is_empty() || settings.password.is_empty() {
        return Err(settings_err("PrusaLink user name and password are both required"));
    }
    if settings.storage.is_empty() || settings.storage.contains(['/', '\\']) || settings.storage.chars().any(char::is_control) {
        return Err(settings_err(format!("PrusaLink storage `{}` must be one name such as the one PrusaLink lists", settings.storage)));
    }
    Ok(())
}

/// Read a settings file.
pub fn load_settings(path: &Path) -> Result<LinkSettings> {
    let text = std::fs::read_to_string(path).map_err(|e| settings_err(format!("could not read PrusaLink settings {}: {e}", path.display())))?;
    parse_settings(&text)
}

/// The settings as a `campanion-prusalink/1` document.
pub fn settings_json(settings: &LinkSettings) -> String {
    let v = serde_json::json!({
        "format": LINK_FORMAT,
        "name": settings.name,
        "host": settings.host,
        "username": settings.username,
        "password": settings.password,
        "storage": settings.storage,
    });
    serde_json::to_string_pretty(&v).unwrap_or_default() + "\n"
}

/// Write a settings file readable only by its owner (mode 0600 on Unix).
pub fn save_settings(path: &Path, settings: &LinkSettings) -> Result<()> {
    validate(settings)?;
    if let Some(dir) = path.parent() {
        std::fs::create_dir_all(dir).map_err(|e| settings_err(format!("could not create {}: {e}", dir.display())))?;
    }
    let text = settings_json(settings);
    let mut options = std::fs::OpenOptions::new();
    options.write(true).create(true).truncate(true);
    #[cfg(unix)]
    {
        use std::os::unix::fs::OpenOptionsExt;
        options.mode(0o600);
    }
    let mut file = options.open(path).map_err(|e| settings_err(format!("could not write {}: {e}", path.display())))?;
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        file.set_permissions(std::fs::Permissions::from_mode(0o600))
            .map_err(|e| settings_err(format!("could not restrict {}: {e}", path.display())))?;
    }
    use std::io::Write;
    file.write_all(text.as_bytes()).map_err(|e| settings_err(format!("could not write {}: {e}", path.display())))
}

/// What to do with the upload.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct UploadOptions {
    /// File name on the printer, relative to the storage root (folders allowed with `/`).
    pub remote_name: String,
    /// Replace a file with the same name (`Overwrite: ?1`). Off unless asked.
    pub overwrite: bool,
    /// Start printing once uploaded (`Print-After-Upload: ?1`). Off unless asked.
    pub start: bool,
}

/// What the host accepted.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct UploadOutcome {
    /// Path on the printer, such as `/local/part.gcode`.
    pub path: String,
    /// The print was asked to start.
    pub started: bool,
}

/// True when the text starts with the header CAMpanion's FFF posts write.
pub fn is_campanion_fff_gcode(bytes: &[u8]) -> bool {
    let first = bytes.split(|b| *b == b'\n').next().unwrap_or(&[]);
    let first = String::from_utf8_lossy(first);
    first.starts_with("; generated by CAMpanion") && first.contains("(campanion fff)")
}

fn remote_segments(name: &str) -> Result<Vec<&str>> {
    let bad = |why: &str| settings_err(format!("remote file name `{}`: {why}", name.escape_debug()));
    if name.is_empty() {
        return Err(bad("empty"));
    }
    if name.starts_with('/') || name.contains('\\') {
        return Err(bad("give a path relative to the storage, with `/` between folders"));
    }
    if name.chars().any(char::is_control) {
        return Err(bad("control characters are not allowed"));
    }
    if !name.to_ascii_lowercase().ends_with(".gcode") {
        return Err(bad("must end in .gcode"));
    }
    let segments: Vec<&str> = name.split('/').collect();
    if segments.iter().any(|s| s.is_empty() || *s == "." || *s == "..") {
        return Err(bad("empty, `.` and `..` path parts are not allowed"));
    }
    Ok(segments)
}

struct Session<'a> {
    endpoint: Endpoint,
    settings: &'a LinkSettings,
    challenge: Option<Challenge>,
    nc: u32,
}

fn is_stale(header: &str) -> bool {
    let h = header.to_ascii_lowercase().replace(' ', "");
    h.contains("stale=true") || h.contains("stale=\"true\"")
}

impl Session<'_> {
    fn request(&mut self, method: &str, target: &str, extra: &[(&str, String)], body: &[u8]) -> Result<Response> {
        let mut retried = false;
        loop {
            let mut headers: Vec<(&str, String)> = extra.to_vec();
            if let Some(ch) = &self.challenge {
                self.nc += 1;
                let auth = digest::authorization(
                    ch,
                    &self.settings.username,
                    &self.settings.password,
                    method,
                    target,
                    self.nc,
                    &digest::client_nonce(self.nc),
                )?;
                headers.push(("Authorization", auth));
            }
            let resp = http::send(&self.endpoint, method, target, &headers, body)?;
            if resp.status != 401 {
                return Ok(resp);
            }
            let header = resp.header("www-authenticate").unwrap_or("").to_string();
            let can_retry = !retried && (self.challenge.is_none() || is_stale(&header));
            if !can_retry {
                return Err(LinkError::Refused(
                    "PrusaLink refused the user name or password (HTTP 401); check them in the PrusaLink settings".into(),
                ));
            }
            if header.is_empty() {
                return Err(LinkError::Protocol("PrusaLink answered 401 without a digest challenge".into()));
            }
            self.challenge = Some(Challenge::parse(&header)?);
            self.nc = 0;
            retried = true;
        }
    }

    fn get_json(&mut self, target: &str) -> Result<Value> {
        let resp = self.request("GET", target, &[("Accept", "application/json".into())], &[])?;
        if resp.status != 200 {
            return Err(LinkError::Refused(format!("PrusaLink answered HTTP {} to GET {target}", resp.status)));
        }
        serde_json::from_slice(&resp.body).map_err(|e| LinkError::Protocol(format!("GET {target} did not return JSON: {e}")))
    }
}

/// Upload G-code. Refuses (without uploading) when the host lacks `upload-by-put`, or the
/// storage is missing, unavailable or read-only.
pub fn upload(settings: &LinkSettings, gcode: &[u8], options: &UploadOptions) -> Result<UploadOutcome> {
    validate(settings)?;
    let segments = remote_segments(&options.remote_name)?;
    let mut session = Session { endpoint: Endpoint::parse(&settings.host)?, settings, challenge: None, nc: 0 };

    let version = session.get_json("/api/version")?;
    if version.pointer("/capabilities/upload-by-put").and_then(Value::as_bool) != Some(true) {
        return Err(LinkError::Refused("this PrusaLink does not report the upload-by-put capability, so CAMpanion will not upload to it".into()));
    }

    let storage = session.get_json("/api/v1/storage")?;
    let list =
        storage.get("storage_list").and_then(Value::as_array).ok_or_else(|| LinkError::Protocol("GET /api/v1/storage has no storage_list".into()))?;
    let want = format!("/{}", settings.storage);
    let entry = list.iter().find(|s| s.get("path").and_then(Value::as_str).map(|p| p.trim_end_matches('/')) == Some(want.as_str()));
    let Some(entry) = entry else {
        let paths: Vec<&str> = list.iter().filter_map(|s| s.get("path").and_then(Value::as_str)).collect();
        return Err(LinkError::Refused(format!(
            "PrusaLink has no storage at {want}; it lists: {}",
            if paths.is_empty() { "none".into() } else { paths.join(", ") }
        )));
    };
    if entry.get("available").and_then(Value::as_bool) != Some(true) {
        return Err(LinkError::Refused(format!("PrusaLink storage {want} is not available")));
    }
    if entry.get("read_only").and_then(Value::as_bool) == Some(true) {
        return Err(LinkError::Refused(format!("PrusaLink storage {want} is read-only")));
    }

    let encoded: Vec<String> = segments.iter().map(|s| http::encode_segment(s)).collect();
    let target = format!("/api/v1/files/{}/{}", http::encode_segment(&settings.storage), encoded.join("/"));
    let flag = |b: bool| if b { "?1".to_string() } else { "?0".to_string() };
    let headers = [
        ("Content-Type", "application/octet-stream".to_string()),
        ("Print-After-Upload", flag(options.start)),
        ("Overwrite", flag(options.overwrite)),
    ];
    let resp = session.request("PUT", &target, &headers, gcode)?;
    match resp.status {
        200 | 201 | 204 => Ok(UploadOutcome { path: format!("{want}/{}", options.remote_name), started: options.start }),
        409 => Err(LinkError::Refused(format!(
            "PrusaLink answered 409 Conflict for {want}/{}: the file already exists (choose overwrite to replace it) or the printer is busy",
            options.remote_name
        ))),
        404 => Err(LinkError::Refused(format!("PrusaLink answered 404 Not Found for storage {want}"))),
        s => Err(LinkError::Refused(format!("PrusaLink answered HTTP {s} to the upload"))),
    }
}
