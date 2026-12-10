//! Transport abstraction and Stage 1 backends (`loopback`, `shm_ring`, `rpmsg`).

pub mod loopback;
pub mod rpmsg;
pub mod shm_ring;

pub use loopback::LoopbackTransport;
#[cfg(target_os = "linux")]
pub use rpmsg::RpmsgTransport;
pub use shm_ring::ShmRingTransport;

use crate::codec::CompiledPortCodec;
use crate::config::{BridgeConfig, TransportConfig};
use crate::error::BridgeError;
use std::fmt;

/// Non-fatal vs fatal outcome for transport send/receive operations.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum RecvError {
    Empty,
    Transient(String),
    PeerOffline,
    Fatal(String),
}

impl fmt::Display for RecvError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Empty => write!(f, "no frame available"),
            Self::Transient(msg) => write!(f, "transient transport error: {msg}"),
            Self::PeerOffline => write!(f, "RTOS peer offline"),
            Self::Fatal(msg) => write!(f, "fatal transport error: {msg}"),
        }
    }
}

impl std::error::Error for RecvError {}

/// Live peer metadata reported by a transport backend.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct PeerMeta {
    pub peer_online: bool,
    pub rtos_boot_epoch: u32,
    pub banner: String,
    pub tick_jitter_max_ns: u32,
    pub rtos_ticks: u64,
}

/// Host-side raw frame transport trait shared by `loopback`, `shm_ring`, and `rpmsg`.
pub trait RtosTransport: Send {
    fn send_raw(&mut self, frame: &[u8]) -> Result<(), RecvError>;
    fn try_recv_raw(&mut self, out: &mut [u8]) -> Result<usize, RecvError>;

    fn drain_logs(&mut self, out: &mut [u8]) -> usize {
        let _ = out;
        0
    }

    fn poll_peer_meta(&mut self) -> PeerMeta;
    fn max_frame_bytes(&self) -> usize;

    fn max_tx_frame_bytes(&self) -> usize {
        self.max_frame_bytes()
    }

    fn max_rx_frame_bytes(&self) -> usize {
        self.max_frame_bytes()
    }
}

impl<T: RtosTransport + ?Sized> RtosTransport for Box<T> {
    fn send_raw(&mut self, frame: &[u8]) -> Result<(), RecvError> {
        (**self).send_raw(frame)
    }

    fn try_recv_raw(&mut self, out: &mut [u8]) -> Result<usize, RecvError> {
        (**self).try_recv_raw(out)
    }

    fn drain_logs(&mut self, out: &mut [u8]) -> usize {
        (**self).drain_logs(out)
    }

    fn poll_peer_meta(&mut self) -> PeerMeta {
        (**self).poll_peer_meta()
    }

    fn max_frame_bytes(&self) -> usize {
        (**self).max_frame_bytes()
    }

    fn max_tx_frame_bytes(&self) -> usize {
        (**self).max_tx_frame_bytes()
    }

    fn max_rx_frame_bytes(&self) -> usize {
        (**self).max_rx_frame_bytes()
    }
}

/// Opens the configured [`RtosTransport`] backend for `config`.
pub fn open_transport(config: &BridgeConfig) -> Result<Box<dyn RtosTransport>, BridgeError> {
    config.validate()?;
    match &config.transport {
        TransportConfig::Loopback { max_payload } => {
            let echo_map = build_loopback_echo_map(config, *max_payload)?;
            Ok(Box::new(LoopbackTransport::new(
                *max_payload,
                &config.safety,
                echo_map,
            )))
        }
        TransportConfig::ShmRing {
            device,
            map_size,
            map_offset,
            connect_timeout_ms: _,
        } => Ok(Box::new(ShmRingTransport::open(
            device,
            *map_size,
            *map_offset,
        )?)),
        TransportConfig::Rpmsg {
            device,
            max_payload,
        } => {
            #[cfg(target_os = "linux")]
            {
                Ok(Box::new(RpmsgTransport::open(device, *max_payload)?))
            }
            #[cfg(not(target_os = "linux"))]
            {
                let _ = (device, max_payload);
                Err(BridgeError::Transport(RecvError::Fatal(
                    "rpmsg transport is only supported on Linux".to_string(),
                )))
            }
        }
    }
}

fn build_loopback_echo_map(
    config: &BridgeConfig,
    max_payload: usize,
) -> Result<Vec<(u16, u16)>, BridgeError> {
    let mut pairs = Vec::new();
    for inp in &config.inputs {
        let in_codec = CompiledPortCodec::compile(inp, max_payload)?;
        for out in &config.outputs {
            if out.port_id == inp.port_id {
                let out_codec = CompiledPortCodec::compile(out, max_payload)?;
                if in_codec.wire_size() == out_codec.wire_size() {
                    pairs.push((inp.port_id, out.port_id));
                }
            }
        }
    }
    if pairs.is_empty() && config.inputs.len() == 1 && config.outputs.len() == 1 {
        let in_codec = CompiledPortCodec::compile(&config.inputs[0], max_payload)?;
        let out_codec = CompiledPortCodec::compile(&config.outputs[0], max_payload)?;
        if in_codec.wire_size() == out_codec.wire_size() {
            pairs.push((in_codec.port_id(), out_codec.port_id()));
        }
    }
    Ok(pairs)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::parse_config_yaml;

    #[test]
    fn open_transport_builds_loopback_with_echo_map_and_handles_rpmsg_platform_gate() {
        let yaml = r#"
transport:
  kind: loopback
  max_payload: 256
inputs:
  - dora_id: cmd_vel
    port_id: 16
    encoding: pod
    packed: true
    fields:
      - { name: vx, type: f32 }
      - { name: wz, type: f32 }
outputs:
  - dora_id: odom_echo
    port_id: 17
    encoding: pod
    packed: true
    fields:
      - { name: vx, type: f32 }
      - { name: wz, type: f32 }
"#;
        let cfg = parse_config_yaml(yaml).expect("parse cfg");
        let mut tp = open_transport(&cfg).expect("open loopback");
        assert_eq!(tp.max_frame_bytes(), 256 + 26);
        assert!(tp.poll_peer_meta().peer_online);

        let rpmsg_yaml = r#"
transport:
  kind: rpmsg
  device: /dev/nonexistent_rpmsg_test_0
"#;
        let rpmsg_cfg = parse_config_yaml(rpmsg_yaml).expect("parse rpmsg");
        let res = open_transport(&rpmsg_cfg);
        assert!(res.is_err());
    }
}
