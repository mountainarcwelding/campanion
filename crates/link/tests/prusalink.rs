//! PrusaLink v1 upload against a local mock server that follows Prusa's published OpenAPI spec:
//! HTTP Digest on every request, `GET /api/version`, `GET /api/v1/storage`, `PUT /api/v1/files/…`.
//! The host, user name and password here are test values for a server on 127.0.0.1 only.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use std::collections::BTreeMap;
use std::io::{BufRead, BufReader, Read, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::{Arc, Mutex};
use std::thread;

use campanion_link::{LinkSettings, UploadOptions, parse_settings, upload};
use md5::{Digest, Md5};

const USER: &str = "test-user";
const PASSWORD: &str = "test-password";
const REALM: &str = "Printer API";

#[derive(Clone, Debug)]
struct Seen {
    method: String,
    target: String,
    headers: BTreeMap<String, String>,
    body: Vec<u8>,
    authorized: bool,
}

#[derive(Clone)]
struct Mock {
    upload_by_put: bool,
    storage: &'static str,
    put_status: u16,
    stale_first_put: bool,
    qop: bool,
}

impl Default for Mock {
    fn default() -> Self {
        Self {
            upload_by_put: true,
            storage: r#"{"storage_list":[{"name":"PrusaLink gcodes","type":"LOCAL","path":"/local","available":true,"read_only":false}]}"#,
            put_status: 201,
            stale_first_put: false,
            qop: true,
        }
    }
}

fn md5_hex(s: &str) -> String {
    Md5::digest(s.as_bytes()).iter().map(|b| format!("{b:02x}")).collect()
}

fn param(header: &str, key: &str) -> Option<String> {
    for part in header.trim_start_matches("Digest ").split(", ") {
        if let Some((k, v)) = part.split_once('=')
            && k.trim() == key
        {
            return Some(v.trim_matches('"').to_string());
        }
    }
    None
}

fn check_auth(header: Option<&String>, method: &str, target: &str, nonce: &str, qop: bool) -> bool {
    let Some(h) = header else { return false };
    if param(h, "username").as_deref() != Some(USER) || param(h, "uri").as_deref() != Some(target) || param(h, "nonce").as_deref() != Some(nonce) {
        return false;
    }
    let ha1 = md5_hex(&format!("{USER}:{REALM}:{PASSWORD}"));
    let ha2 = md5_hex(&format!("{method}:{target}"));
    let want = if qop {
        let nc = param(h, "nc").unwrap_or_default();
        let cnonce = param(h, "cnonce").unwrap_or_default();
        md5_hex(&format!("{ha1}:{nonce}:{nc}:{cnonce}:auth:{ha2}"))
    } else {
        md5_hex(&format!("{ha1}:{nonce}:{ha2}"))
    };
    param(h, "response").as_deref() == Some(want.as_str())
}

fn read_request(stream: &mut TcpStream) -> Option<(String, String, BTreeMap<String, String>, Vec<u8>)> {
    let mut reader = BufReader::new(stream.try_clone().ok()?);
    let mut line = String::new();
    if reader.read_line(&mut line).ok()? == 0 {
        return None;
    }
    let mut parts = line.split_whitespace();
    let method = parts.next()?.to_string();
    let target = parts.next()?.to_string();
    let mut headers = BTreeMap::new();
    loop {
        let mut h = String::new();
        reader.read_line(&mut h).ok()?;
        let h = h.trim_end();
        if h.is_empty() {
            break;
        }
        let (k, v) = h.split_once(':')?;
        headers.insert(k.trim().to_ascii_lowercase(), v.trim().to_string());
    }
    let len: usize = headers.get("content-length").and_then(|v| v.parse().ok()).unwrap_or(0);
    let mut body = vec![0u8; len];
    reader.read_exact(&mut body).ok()?;
    Some((method, target, headers, body))
}

fn respond(stream: &mut TcpStream, status: u16, extra: &str, body: &str) {
    let reason = match status {
        200 => "OK",
        201 => "Created",
        401 => "Unauthorized",
        409 => "Conflict",
        _ => "Status",
    };
    let text = format!("HTTP/1.1 {status} {reason}\r\nContent-Length: {}\r\nConnection: close\r\n{extra}\r\n{body}", body.len());
    let _ = stream.write_all(text.as_bytes());
}

/// Start the mock; returns its `host:port` and the requests it saw.
fn serve(mock: Mock) -> (String, Arc<Mutex<Vec<Seen>>>) {
    let listener = TcpListener::bind("127.0.0.1:0").expect("bind");
    let addr = listener.local_addr().expect("addr").to_string();
    let seen = Arc::new(Mutex::new(Vec::new()));
    let log = Arc::clone(&seen);
    thread::spawn(move || {
        let mut nonce_counter = 0u32;
        let mut nonce = format!("nonce{nonce_counter}");
        let mut stale_sent = false;
        for stream in listener.incoming() {
            let Ok(mut stream) = stream else { continue };
            let Some((method, target, headers, body)) = read_request(&mut stream) else { continue };
            let challenge = |nonce: &str, stale: bool| {
                let qop = if mock.qop { ", qop=\"auth\"" } else { "" };
                let stale = if stale { ", stale=true" } else { "" };
                format!("WWW-Authenticate: Digest realm=\"{REALM}\", nonce=\"{nonce}\"{qop}{stale}\r\n")
            };
            let mut authorized = check_auth(headers.get("authorization"), &method, &target, &nonce, mock.qop);
            if authorized && method == "PUT" && mock.stale_first_put && !stale_sent {
                stale_sent = true;
                nonce_counter += 1;
                nonce = format!("nonce{nonce_counter}");
                log.lock().unwrap().push(Seen { method, target, headers, body, authorized: false });
                respond(&mut stream, 401, &challenge(&nonce, true), "stale");
                continue;
            }
            if !authorized {
                log.lock().unwrap().push(Seen { method, target, headers, body, authorized });
                respond(&mut stream, 401, &challenge(&nonce, false), "Unauthorized");
                continue;
            }
            authorized = true;
            log.lock().unwrap().push(Seen { method: method.clone(), target: target.clone(), headers, body, authorized });
            match (method.as_str(), target.as_str()) {
                ("GET", "/api/version") => {
                    let caps = if mock.upload_by_put { r#","capabilities":{"upload-by-put":true}"# } else { "" };
                    respond(&mut stream, 200, "Content-Type: application/json\r\n", &format!(r#"{{"api":"2.0.0","text":"PrusaLink"{caps}}}"#));
                }
                ("GET", "/api/v1/storage") => respond(&mut stream, 200, "Content-Type: application/json\r\n", mock.storage),
                ("PUT", _) => respond(&mut stream, mock.put_status, "", ""),
                _ => respond(&mut stream, 404, "", "not found"),
            }
        }
    });
    (addr, seen)
}

fn settings(host: &str) -> LinkSettings {
    let text = format!(
        r#"{{"format":"campanion-prusalink/1","name":"test printer","host":"{host}","username":"{USER}","password":"{PASSWORD}","storage":"local"}}"#
    );
    parse_settings(&text).expect("settings")
}

fn gcode() -> Vec<u8> {
    b"; generated by CAMpanion (campanion fff); not yet proven on a printer\nG28\nG0 Z5 F600\n".to_vec()
}

fn puts(seen: &Arc<Mutex<Vec<Seen>>>) -> Vec<Seen> {
    seen.lock().unwrap().iter().filter(|s| s.method == "PUT" && s.authorized).cloned().collect()
}

#[test]
fn upload_only_by_default_with_digest_auth() {
    let (host, seen) = serve(Mock::default());
    let outcome =
        upload(&settings(&host), &gcode(), &UploadOptions { remote_name: "part one.gcode".into(), overwrite: false, start: false }).expect("upload");
    assert!(!outcome.started);
    assert_eq!(outcome.path, "/local/part one.gcode");
    let puts = puts(&seen);
    assert_eq!(puts.len(), 1);
    let put = &puts[0];
    assert_eq!(put.target, "/api/v1/files/local/part%20one.gcode");
    assert_eq!(put.headers.get("print-after-upload").map(String::as_str), Some("?0"));
    assert_eq!(put.headers.get("overwrite").map(String::as_str), Some("?0"));
    assert_eq!(put.headers.get("content-type").map(String::as_str), Some("application/octet-stream"));
    assert_eq!(put.headers.get("content-length"), Some(&gcode().len().to_string()));
    assert_eq!(put.body, gcode());
    // The password itself never goes over the wire.
    let all = seen.lock().unwrap();
    assert!(all.iter().all(|s| s.headers.values().all(|v| !v.contains(PASSWORD))));
    assert!(all.iter().all(|s| s.method != "POST"));
}

#[test]
fn start_is_explicit_and_overwrite_is_explicit() {
    let (host, seen) = serve(Mock::default());
    let outcome = upload(&settings(&host), &gcode(), &UploadOptions { remote_name: "a.gcode".into(), overwrite: true, start: true }).expect("upload");
    assert!(outcome.started);
    let put = &puts(&seen)[0];
    assert_eq!(put.headers.get("print-after-upload").map(String::as_str), Some("?1"));
    assert_eq!(put.headers.get("overwrite").map(String::as_str), Some("?1"));
}

#[test]
fn a_server_without_qop_is_handled() {
    let (host, seen) = serve(Mock { qop: false, ..Mock::default() });
    upload(&settings(&host), &gcode(), &UploadOptions { remote_name: "a.gcode".into(), overwrite: false, start: false }).expect("upload");
    assert_eq!(puts(&seen).len(), 1);
}

#[test]
fn a_stale_nonce_is_retried_once() {
    let (host, seen) = serve(Mock { stale_first_put: true, ..Mock::default() });
    upload(&settings(&host), &gcode(), &UploadOptions { remote_name: "a.gcode".into(), overwrite: false, start: false }).expect("upload");
    assert_eq!(puts(&seen).len(), 1);
}

#[test]
fn a_wrong_password_is_refused_without_uploading() {
    let (host, seen) = serve(Mock::default());
    let mut s = settings(&host);
    s.password = "not-the-password".into();
    let err =
        upload(&s, &gcode(), &UploadOptions { remote_name: "a.gcode".into(), overwrite: false, start: false }).expect_err("refused").to_string();
    assert!(err.contains("user name or password"), "{err}");
    assert!(puts(&seen).is_empty());
    assert!(!err.contains("not-the-password"));
}

#[test]
fn a_host_without_upload_by_put_is_refused() {
    let (host, seen) = serve(Mock { upload_by_put: false, ..Mock::default() });
    let err = upload(&settings(&host), &gcode(), &UploadOptions { remote_name: "a.gcode".into(), overwrite: false, start: false })
        .expect_err("refused")
        .to_string();
    assert!(err.contains("upload-by-put"), "{err}");
    assert!(seen.lock().unwrap().iter().all(|s| s.method != "PUT"));
}

#[test]
fn a_missing_or_read_only_storage_is_refused() {
    let read_only = r#"{"storage_list":[{"type":"LOCAL","path":"/local","available":true,"read_only":true}]}"#;
    let (host, seen) = serve(Mock { storage: read_only, ..Mock::default() });
    let err = upload(&settings(&host), &gcode(), &UploadOptions { remote_name: "a.gcode".into(), overwrite: false, start: false })
        .expect_err("refused")
        .to_string();
    assert!(err.contains("read-only"), "{err}");
    let other = r#"{"storage_list":[{"type":"USB","path":"/usb","available":true,"read_only":false}]}"#;
    let (host2, _) = serve(Mock { storage: other, ..Mock::default() });
    let err = upload(&settings(&host2), &gcode(), &UploadOptions { remote_name: "a.gcode".into(), overwrite: false, start: false })
        .expect_err("refused")
        .to_string();
    assert!(err.contains("/local") && err.contains("/usb"), "{err}");
    assert!(seen.lock().unwrap().iter().all(|s| s.method != "PUT"));
}

#[test]
fn an_existing_file_or_busy_printer_is_reported() {
    let (host, _) = serve(Mock { put_status: 409, ..Mock::default() });
    let err = upload(&settings(&host), &gcode(), &UploadOptions { remote_name: "a.gcode".into(), overwrite: false, start: false })
        .expect_err("refused")
        .to_string();
    assert!(err.contains("409") && err.contains("overwrite"), "{err}");
}

#[test]
fn settings_list_every_missing_value_and_refuse_https_and_bad_names() {
    let err = parse_settings(r#"{"format":"campanion-prusalink/1"}"#).expect_err("refused").to_string();
    for key in ["host", "username", "password", "storage"] {
        assert!(err.contains(key), "{key} not in {err}");
    }
    let err = parse_settings(r#"{"format":"campanion-prusalink/1","host":"https://p","username":"u","password":"p","storage":"local"}"#)
        .expect_err("refused")
        .to_string();
    assert!(err.contains("https"), "{err}");
    let (host, _) = serve(Mock::default());
    for bad in ["../x.gcode", "/abs.gcode", "", "x.stl", "a\nb.gcode"] {
        let r = upload(&settings(&host), &gcode(), &UploadOptions { remote_name: bad.into(), overwrite: false, start: false });
        assert!(r.is_err(), "{bad:?} accepted");
    }
}

#[test]
fn settings_debug_output_hides_the_password() {
    let s = settings("127.0.0.1:1");
    let shown = format!("{s:?}");
    assert!(!shown.contains(PASSWORD), "{shown}");
}
