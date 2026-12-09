//! Host-side configuration, Arrow ↔ wire codec, transports, and bridge runtime
//! for `dora-node-rtos`.

pub mod codec;
pub mod config;
pub mod error;

pub use error::{BridgeError, BridgeResult};
