//! Error types for `dora-rtos-bridge`.

use crate::transport::RecvError;
use dora_node_rtos::wire::WireError;
use thiserror::Error;

/// Unified error type returned by `dora-rtos-bridge` configuration, codec,
/// transport, and runtime operations.
#[derive(Debug, Error)]
pub enum BridgeError {
    #[error("config error: {0}")]
    Config(String),

    #[error("codec error: {0}")]
    Codec(String),

    #[error("wire protocol error: {0}")]
    Wire(#[from] WireError),

    #[error("transport error: {0}")]
    Transport(#[from] RecvError),

    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),
}

pub type BridgeResult<T> = Result<T, BridgeError>;
