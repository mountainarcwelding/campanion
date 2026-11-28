//! HTTP Digest (RFC 2617 / RFC 7616, MD5) against the published RFC 2617 example.

#![allow(clippy::expect_used)]

use campanion_link::digest::{Challenge, authorization};

#[test]
fn rfc2617_example_response_matches() {
    let header = r#"Digest realm="testrealm@host.com", qop="auth,auth-int", nonce="dcd98b7102dd2f0e8b11d0f600bfb0c093", opaque="5ccc069c403ebaf9f0171e9517f40e41""#;
    let challenge = Challenge::parse(header).expect("challenge");
    assert_eq!(challenge.realm, "testrealm@host.com");
    let auth = authorization(&challenge, "Mufasa", "Circle Of Life", "GET", "/dir/index.html", 1, "0a4f113b").expect("auth");
    assert!(auth.contains(r#"response="6629fae49393a05397450978507c4ef1""#), "{auth}");
    assert!(auth.contains("qop=auth,") && auth.contains("nc=00000001") && auth.contains(r#"cnonce="0a4f113b""#), "{auth}");
    assert!(auth.contains(r#"opaque="5ccc069c403ebaf9f0171e9517f40e41""#), "{auth}");
}

#[test]
fn a_challenge_without_qop_uses_the_rfc2069_form() {
    let challenge = Challenge::parse(r#"Digest realm="r", nonce="n""#).expect("challenge");
    let auth = authorization(&challenge, "u", "p", "PUT", "/api/v1/files/local/a.gcode", 1, "c").expect("auth");
    // MD5(MD5(u:r:p):n:MD5(PUT:/api/v1/files/local/a.gcode))
    let ha1 = md5_hex("u:r:p");
    let ha2 = md5_hex("PUT:/api/v1/files/local/a.gcode");
    let want = md5_hex(&format!("{ha1}:n:{ha2}"));
    assert!(auth.contains(&format!(r#"response="{want}""#)), "{auth}");
    assert!(!auth.contains("qop="), "{auth}");
}

#[test]
fn non_digest_and_unsupported_algorithms_are_refused() {
    assert!(Challenge::parse(r#"Basic realm="x""#).is_err());
    assert!(Challenge::parse(r#"Digest realm="r", nonce="n", algorithm=SHA-256"#).is_err());
    assert!(Challenge::parse(r#"Digest realm="r""#).is_err());
}

fn md5_hex(s: &str) -> String {
    use md5::{Digest, Md5};
    Md5::digest(s.as_bytes()).iter().map(|b| format!("{b:02x}")).collect()
}
