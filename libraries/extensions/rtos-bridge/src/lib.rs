//! Host-side configuration, Arrow ↔ wire codec, transports, and bridge runtime
//! for `dora-node-rtos`.

pub mod bridge;
pub mod codec;
pub mod config;
pub mod error;
pub mod transport;

pub use bridge::{BridgeEvent, RtosBridge};
pub use error::{BridgeError, BridgeResult};
