//! Errors from slicing.

/// Result type for this crate.
pub type Result<T> = std::result::Result<T, FffError>;

/// Why a slice could not be made.
#[derive(Debug, thiserror::Error, PartialEq)]
pub enum FffError {
    /// A setting or input is out of range.
    #[error("invalid input: {0}")]
    Invalid(String),
    /// The mesh cannot be sliced at some layer.
    #[error("layer {layer}: {message}")]
    Layer {
        /// Zero-based layer.
        layer: usize,
        /// What went wrong.
        message: String,
    },
    /// A limit that keeps hostile input bounded was reached.
    #[error("too large: {0}")]
    TooLarge(String),
}

pub(crate) fn invalid(message: impl Into<String>) -> FffError {
    FffError::Invalid(message.into())
}
