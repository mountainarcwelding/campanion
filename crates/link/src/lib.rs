//! Send G-code to a printer host over its documented local API.
//!
//! Only PrusaLink's v1 API is supported, as published in Prusa's OpenAPI specification
//! (`spec/openapi.yaml` in the Prusa-Link-Web repository): HTTP Digest authentication,
//! `GET /api/version` for the `upload-by-put` capability, `GET /api/v1/storage` for the target
//! storage, and `PUT /api/v1/files/{storage}/{path}` for the upload. The print starts only when
//! the caller asks for it (`Print-After-Upload: ?1`).
//!
//! Every connection value (host, user name, password, storage) comes from the user's own
//! settings file. Nothing is guessed and no example credential is shipped.

#![deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

pub mod digest;
mod error;
pub mod http;
pub mod prusalink;

pub use error::{LinkError, Result};
pub use prusalink::{
    LINK_FORMAT, LinkSettings, UploadOptions, UploadOutcome, is_campanion_fff_gcode, load_settings, parse_settings, save_settings, settings_json,
    upload, validate,
};
