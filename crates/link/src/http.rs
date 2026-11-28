//! A minimal HTTP/1.1 client over `std::net`, enough for PrusaLink's local API.
//!
//! Plain `http://` only: PrusaLink serves its local API over plain HTTP on the LAN, and this
//! client refuses `https://` rather than pretending to verify certificates. No timeouts are set
//! beyond the operating system's defaults, because no documented value exists to choose from.

use std::io::{BufRead, BufReader, Read, Write};
use std::net::TcpStream;

use crate::error::{LinkError, Result};

/// Where to connect: `host:port`, as text for the `Host` header and the socket.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Endpoint {
    pub host: String,
    pub port: u16,
}

impl Endpoint {
    /// Parse `host`, `host:port`, `http://host[:port][/]`. `https://` and other schemes, paths,
    /// user info and query strings are refused.
    pub fn parse(text: &str) -> Result<Self> {
        let bad = |why: &str| LinkError::Settings(format!("host `{text}`: {why}"));
        let t = text.trim();
        let lower = t.to_ascii_lowercase();
        let rest = if lower.starts_with("https://") {
            return Err(bad("https is not supported; PrusaLink's local API is plain http on your network"));
        } else if lower.starts_with("http://") {
            &t[7..]
        } else if t.contains("://") {
            return Err(bad("only http:// is supported"));
        } else {
            t
        };
        let rest = rest.strip_suffix('/').unwrap_or(rest);
        if rest.is_empty() {
            return Err(bad("no host name"));
        }
        if rest.contains(['/', '?', '#', '@', ' ', '\t', '\r', '\n']) {
            return Err(bad("give only a host name or address and an optional port"));
        }
        let (host, port) = if let Some(v6) = rest.strip_prefix('[') {
            let (h, after) = v6.split_once(']').ok_or_else(|| bad("unclosed `[`"))?;
            let port = match after.strip_prefix(':') {
                Some(p) => p.parse().map_err(|_| bad("bad port"))?,
                None if after.is_empty() => 80,
                None => return Err(bad("unexpected text after `]`")),
            };
            (format!("[{h}]"), port)
        } else if let Some((h, p)) = rest.rsplit_once(':') {
            if h.contains(':') {
                return Err(bad("write IPv6 addresses in brackets, like [fe80::1]"));
            }
            (h.to_string(), p.parse().map_err(|_| bad("bad port"))?)
        } else {
            (rest.to_string(), 80)
        };
        if host.is_empty() || port == 0 {
            return Err(bad("no host name or port 0"));
        }
        Ok(Self { host, port })
    }

    fn host_header(&self) -> String {
        if self.port == 80 { self.host.clone() } else { format!("{}:{}", self.host, self.port) }
    }

    fn socket(&self) -> String {
        format!("{}:{}", self.host, self.port)
    }
}

/// A response: status, lower-cased headers and the body.
#[derive(Clone, Debug)]
pub struct Response {
    pub status: u16,
    pub headers: Vec<(String, String)>,
    pub body: Vec<u8>,
}

impl Response {
    /// First header with this (lower-case) name.
    pub fn header(&self, name: &str) -> Option<&str> {
        self.headers.iter().find(|(k, _)| k == name).map(|(_, v)| v.as_str())
    }
}

fn net(e: std::io::Error) -> LinkError {
    LinkError::Network(e.to_string())
}

/// Send one request on a fresh connection (`Connection: close`) and read the response.
pub fn send(endpoint: &Endpoint, method: &str, target: &str, headers: &[(&str, String)], body: &[u8]) -> Result<Response> {
    let mut stream =
        TcpStream::connect(endpoint.socket()).map_err(|e| LinkError::Network(format!("could not connect to {}: {e}", endpoint.socket())))?;
    let mut head = format!("{method} {target} HTTP/1.1\r\nHost: {}\r\nConnection: close\r\nUser-Agent: campanion\r\n", endpoint.host_header());
    for (k, v) in headers {
        head.push_str(&format!("{k}: {v}\r\n"));
    }
    if !body.is_empty() || method == "PUT" || method == "POST" {
        head.push_str(&format!("Content-Length: {}\r\n", body.len()));
    }
    head.push_str("\r\n");
    stream.write_all(head.as_bytes()).map_err(net)?;
    stream.write_all(body).map_err(net)?;
    stream.flush().map_err(net)?;
    read_response(stream, method == "HEAD")
}

fn read_response(stream: TcpStream, head_only: bool) -> Result<Response> {
    let mut reader = BufReader::new(stream);
    let mut line = String::new();
    reader.read_line(&mut line).map_err(net)?;
    let mut parts = line.split_whitespace();
    let version = parts.next().unwrap_or("");
    if !version.starts_with("HTTP/1.") {
        return Err(LinkError::Protocol(format!("not an HTTP/1.x response: {:?}", line.trim_end())));
    }
    let status: u16 = parts.next().and_then(|s| s.parse().ok()).ok_or_else(|| LinkError::Protocol("response has no status code".into()))?;
    let mut headers = Vec::new();
    loop {
        let mut h = String::new();
        if reader.read_line(&mut h).map_err(net)? == 0 {
            break;
        }
        let h = h.trim_end();
        if h.is_empty() {
            break;
        }
        if let Some((k, v)) = h.split_once(':') {
            headers.push((k.trim().to_ascii_lowercase(), v.trim().to_string()));
        }
    }
    let mut response = Response { status, headers, body: Vec::new() };
    if head_only || status == 204 || status == 304 || (100..200).contains(&status) {
        return Ok(response);
    }
    let chunked = response.header("transfer-encoding").is_some_and(|v| v.to_ascii_lowercase().contains("chunked"));
    if chunked {
        loop {
            let mut size_line = String::new();
            reader.read_line(&mut size_line).map_err(net)?;
            let size_text = size_line.trim().split(';').next().unwrap_or("");
            let size = usize::from_str_radix(size_text, 16).map_err(|_| LinkError::Protocol("bad chunk size".into()))?;
            if size == 0 {
                break;
            }
            let start = response.body.len();
            response.body.resize(start + size, 0);
            reader.read_exact(&mut response.body[start..]).map_err(net)?;
            let mut crlf = [0u8; 2];
            reader.read_exact(&mut crlf).map_err(net)?;
        }
    } else if let Some(len) = response.header("content-length") {
        let len: usize = len.parse().map_err(|_| LinkError::Protocol("bad Content-Length".into()))?;
        response.body.resize(len, 0);
        reader.read_exact(&mut response.body).map_err(net)?;
    } else {
        reader.read_to_end(&mut response.body).map_err(net)?;
    }
    Ok(response)
}

/// Percent-encode one path segment (RFC 3986 unreserved characters pass through).
pub fn encode_segment(segment: &str) -> String {
    let mut out = String::new();
    for b in segment.bytes() {
        if b.is_ascii_alphanumeric() || matches!(b, b'-' | b'.' | b'_' | b'~') {
            out.push(b as char);
        } else {
            out.push_str(&format!("%{b:02X}"));
        }
    }
    out
}
