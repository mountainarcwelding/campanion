//! HTTP Digest access authentication with MD5 (RFC 2617, RFC 7616).
//!
//! PrusaLink's v1 API declares `digestAuth` (HTTP, scheme `digest`). Only the MD5 algorithm and
//! the `auth` quality of protection (or none) are handled; anything else is refused.

use md5::{Digest, Md5};

use crate::error::{LinkError, Result};

/// A parsed `WWW-Authenticate: Digest …` challenge.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Challenge {
    pub realm: String,
    pub nonce: String,
    pub opaque: Option<String>,
    /// The server offered `qop=auth`.
    pub qop_auth: bool,
}

fn protocol(msg: impl Into<String>) -> LinkError {
    LinkError::Protocol(msg.into())
}

/// Split `k="v", k2=v2` pairs, honouring quoted commas.
fn params(text: &str) -> Vec<(String, String)> {
    let mut out = Vec::new();
    let mut rest = text.trim();
    while !rest.is_empty() {
        let Some(eq) = rest.find('=') else { break };
        let key = rest[..eq].trim().trim_start_matches(',').trim().to_ascii_lowercase();
        rest = rest[eq + 1..].trim_start();
        let value;
        if let Some(stripped) = rest.strip_prefix('"') {
            let mut v = String::new();
            let mut chars = stripped.char_indices();
            let mut end = stripped.len();
            while let Some((i, c)) = chars.next() {
                match c {
                    '\\' => {
                        if let Some((_, n)) = chars.next() {
                            v.push(n);
                        }
                    }
                    '"' => {
                        end = i + 1;
                        break;
                    }
                    _ => v.push(c),
                }
            }
            value = v;
            rest = stripped[end.min(stripped.len())..].trim_start();
        } else {
            let end = rest.find(',').unwrap_or(rest.len());
            value = rest[..end].trim().to_string();
            rest = &rest[end..];
        }
        rest = rest.trim_start_matches(',').trim_start();
        out.push((key, value));
    }
    out
}

impl Challenge {
    /// Parse a `WWW-Authenticate` header value.
    pub fn parse(header: &str) -> Result<Self> {
        let header = header.trim();
        let (scheme, rest) = header.split_once(' ').unwrap_or((header, ""));
        if !scheme.eq_ignore_ascii_case("digest") {
            return Err(protocol(format!("the host asked for `{scheme}` authentication; only HTTP Digest is supported")));
        }
        let mut realm = None;
        let mut nonce = None;
        let mut opaque = None;
        let mut qop_auth = false;
        let mut qop_offered = false;
        for (key, value) in params(rest) {
            match key.as_str() {
                "realm" => realm = Some(value),
                "nonce" => nonce = Some(value),
                "opaque" => opaque = Some(value),
                "algorithm" if !value.eq_ignore_ascii_case("md5") => {
                    return Err(protocol(format!("digest algorithm `{value}` is not supported (MD5 only)")));
                }
                "qop" => {
                    qop_offered = true;
                    qop_auth = value.split(',').any(|q| q.trim().eq_ignore_ascii_case("auth"));
                }
                _ => {}
            }
        }
        if qop_offered && !qop_auth {
            return Err(protocol("the host offers only digest qop values other than `auth`"));
        }
        let realm = realm.ok_or_else(|| protocol("digest challenge has no realm"))?;
        let nonce = nonce.ok_or_else(|| protocol("digest challenge has no nonce"))?;
        Ok(Self { realm, nonce, opaque, qop_auth })
    }
}

fn hex_md5(text: &str) -> String {
    Md5::digest(text.as_bytes()).iter().map(|b| format!("{b:02x}")).collect()
}

fn quote(value: &str) -> Result<String> {
    if value.contains(['"', '\\', '\r', '\n']) {
        return Err(LinkError::Settings("user names and paths with quotes, backslashes or line breaks cannot be sent in a digest header".into()));
    }
    Ok(format!("\"{value}\""))
}

/// The `Authorization` header value for one request.
pub fn authorization(challenge: &Challenge, user: &str, password: &str, method: &str, uri: &str, nc: u32, cnonce: &str) -> Result<String> {
    let ha1 = hex_md5(&format!("{user}:{}:{password}", challenge.realm));
    let ha2 = hex_md5(&format!("{method}:{uri}"));
    let mut out =
        format!("Digest username={}, realm={}, nonce={}, uri={}", quote(user)?, quote(&challenge.realm)?, quote(&challenge.nonce)?, quote(uri)?);
    let response = if challenge.qop_auth {
        let nc_text = format!("{nc:08x}");
        let r = hex_md5(&format!("{ha1}:{}:{nc_text}:{cnonce}:auth:{ha2}", challenge.nonce));
        out.push_str(&format!(", qop=auth, nc={nc_text}, cnonce={}", quote(cnonce)?));
        r
    } else {
        hex_md5(&format!("{ha1}:{}:{ha2}", challenge.nonce))
    };
    out.push_str(&format!(", response=\"{response}\", algorithm=MD5"));
    if let Some(opaque) = &challenge.opaque {
        out.push_str(&format!(", opaque={}", quote(opaque)?));
    }
    Ok(out)
}

/// A client nonce from the clock, the process id and a counter, hashed. It only has to be
/// unique per request; it is not a secret.
pub fn client_nonce(counter: u32) -> String {
    let nanos = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_nanos()).unwrap_or(0);
    hex_md5(&format!("{nanos}:{}:{counter}", std::process::id()))[..16].to_string()
}
