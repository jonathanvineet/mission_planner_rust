//! Error type shared by every mp-core operation.

use mavlink::dialects::ardupilotmega::{MavMissionResult, MavResult};

/// Anything that can go wrong in a vehicle-session operation. Never produced by a panic.
#[derive(Debug, thiserror::Error)]
pub enum CoreError {
    #[error("link error: {0}")]
    Link(#[from] mp_mavlink::LinkError),
    #[error("timed out: {0}")]
    Timeout(String),
    #[error("cancelled")]
    Cancelled,
    #[error("no target vehicle (no heartbeat seen yet)")]
    NoTarget,
    #[error("command {command} rejected: {result:?}")]
    CommandRejected { command: String, result: MavResult },
    #[error("mission protocol error: {0:?}")]
    Mission(MavMissionResult),
    #[error("parameter {name} rejected: requested {requested}, vehicle has {actual}")]
    ParamRejected {
        name: String,
        requested: f64,
        actual: f64,
    },
    #[error("unknown parameter {0}")]
    UnknownParam(String),
    #[error("FTP error: {0}")]
    Ftp(String),
    #[error("protocol error: {0}")]
    Protocol(String),
    #[error("parse error: {0}")]
    Parse(String),
    #[error("invalid argument: {0}")]
    InvalidArgument(String),
    #[error("io error: {0}")]
    Io(#[from] std::io::Error),
    #[error("background task ended unexpectedly")]
    TaskLost,
}

pub type Result<T, E = CoreError> = std::result::Result<T, E>;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn errors_display() {
        let e = CoreError::CommandRejected {
            command: "ARM".into(),
            result: MavResult::MAV_RESULT_DENIED,
        };
        assert!(e.to_string().contains("ARM"));
        let e: CoreError = mp_mavlink::LinkError::Closed.into();
        assert!(matches!(e, CoreError::Link(_)));
        let e: CoreError = std::io::Error::other("x").into();
        assert!(e.to_string().contains("io"));
    }
}
