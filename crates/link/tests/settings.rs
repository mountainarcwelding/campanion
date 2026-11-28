//! The settings file round-trips, is written owner-only, and has no defaults.

#![allow(clippy::expect_used)]

use campanion_link::{LinkSettings, load_settings, save_settings};

#[test]
fn saved_settings_round_trip_and_are_owner_only() {
    let dir = tempfile::tempdir().expect("tempdir");
    let path = dir.path().join("prusalink").join("bench.json");
    let s = LinkSettings { name: "bench".into(), host: "192.0.2.10".into(), username: "u".into(), password: "p".into(), storage: "local".into() };
    save_settings(&path, &s).expect("save");
    assert_eq!(load_settings(&path).expect("load"), s);
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        let mode = std::fs::metadata(&path).expect("meta").permissions().mode() & 0o777;
        assert_eq!(mode, 0o600);
    }
}

#[test]
fn incomplete_settings_are_not_saved() {
    let dir = tempfile::tempdir().expect("tempdir");
    let path = dir.path().join("x.json");
    let s = LinkSettings { name: String::new(), host: "192.0.2.10".into(), username: "u".into(), password: String::new(), storage: "local".into() };
    assert!(save_settings(&path, &s).is_err());
    assert!(!path.exists());
}
