//! Error type shared by every module of the planner.

use std::fmt;

/// Errors returned by planner computations and input parsing.
#[derive(Debug)]
pub enum PlannerError {
    /// An input value is outside its physical or mathematical domain
    /// (non-positive mass, structural coefficient >= 1, NaN, ...).
    InvalidInput(String),
    /// The request is well formed but physically impossible, e.g. a
    /// stage asked for more delta-v than its structural coefficient
    /// allows even with zero payload.
    Infeasible(String),
    /// A text input (CSV row, stage specification, CLI option) could
    /// not be parsed.
    Parse(String),
    /// An underlying I/O operation failed.
    Io(std::io::Error),
}

impl fmt::Display for PlannerError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            PlannerError::InvalidInput(msg) => write!(f, "invalid input: {msg}"),
            PlannerError::Infeasible(msg) => write!(f, "infeasible: {msg}"),
            PlannerError::Parse(msg) => write!(f, "parse error: {msg}"),
            PlannerError::Io(err) => write!(f, "io error: {err}"),
        }
    }
}

impl std::error::Error for PlannerError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            PlannerError::Io(err) => Some(err),
            _ => None,
        }
    }
}

impl From<std::io::Error> for PlannerError {
    fn from(err: std::io::Error) -> Self {
        PlannerError::Io(err)
    }
}

/// Convenience alias for results returned by this crate.
pub type Result<T> = std::result::Result<T, PlannerError>;

/// Reject NaN, infinite, and non-positive values with a named message.
pub(crate) fn ensure_positive_finite(name: &str, value: f64) -> Result<f64> {
    if value.is_finite() && value > 0.0 {
        Ok(value)
    } else {
        Err(PlannerError::InvalidInput(format!(
            "{name} must be a positive finite number, got {value}"
        )))
    }
}

/// Reject NaN, infinite, and negative values with a named message.
pub(crate) fn ensure_nonnegative_finite(name: &str, value: f64) -> Result<f64> {
    if value.is_finite() && value >= 0.0 {
        Ok(value)
    } else {
        Err(PlannerError::InvalidInput(format!(
            "{name} must be a non-negative finite number, got {value}"
        )))
    }
}
