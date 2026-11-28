//! Errors.

use thiserror::Error;

/// Result alias.
pub type Result<T> = std::result::Result<T, LinkError>;

/// What went wrong talking to the printer host.
#[derive(Debug, Error)]
pub enum LinkError {
    /// The settings file is missing values or has bad ones.
    #[error("{0}")]
    Settings(String),
    /// The network connection failed.
    #[error("{0}")]
    Network(String),
    /// The host answered with something this client does not accept.
    #[error("{0}")]
    Protocol(String),
    /// The host refused the request.
    #[error("{0}")]
    Refused(String),
}
