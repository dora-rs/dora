//! YAML configuration schema and validation for `dora-rtos-bridge`.

use crate::codec::CompiledPortCodec;
use crate::error::BridgeError;
use dora_node_rtos::shm::SHM_HEADER_LEN;
use serde::Deserialize;
use std::collections::HashSet;

/// Default maximum payload bytes for the in-memory loopback transport.
pub const DEFAULT_LOOPBACK_MAX_PAYLOAD: usize = 1024;

/// Default maximum payload bytes for Linux RPMsg (`496 - 24B header - 2B CRC`).
pub const DEFAULT_RPMSG_MAX_PAYLOAD: usize = 470;

/// Top-level bridge configuration parsed from YAML.
#[derive(Debug, Clone, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BridgeConfig {
    pub transport: TransportConfig,
    #[serde(default)]
    pub safety: SafetyConfig,
    #[serde(default)]
    pub status_output: Option<String>,
    /// Optional Dora input ID that triggers `PORT_WATCHDOG_CFG` with
    /// `WDG_CFG_CLEAR_SAFE_STOP_LATCH` whenever a message arrives on that port.
    #[serde(default)]
    pub clear_latch_input: Option<String>,
    #[serde(default)]
    pub inputs: Vec<PortConfig>,
    #[serde(default)]
    pub outputs: Vec<PortConfig>,
}

/// Transport backend configuration selected by `transport.kind`.
#[derive(Debug, Clone, PartialEq, Eq, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum TransportConfig {
    Loopback {
        #[serde(default = "default_loopback_max_payload")]
        max_payload: usize,
    },
    ShmRing {
        device: String,
        map_size: usize,
        #[serde(default)]
        map_offset: usize,
        #[serde(default)]
        connect_timeout_ms: u64,
    },
    Rpmsg {
        device: String,
        #[serde(default = "default_rpmsg_max_payload")]
        max_payload: usize,
    },
}

/// Host safety, heartbeat, watchdog, and polling configuration.
#[derive(Debug, Clone, PartialEq, Eq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct SafetyConfig {
    pub crc: bool,
    pub heartbeat_hz: u32,
    pub heartbeat_refreshes_watchdog: bool,
    pub watchdog_timeout_ms: u32,
    pub recovery_frames: u32,
    pub stale_cmd_ms: u32,
    pub safe_stop_on_exit: bool,
    /// When `true`, the bridge sets `WDG_CFG_CLEAR_SAFE_STOP_LATCH` on its initial
    /// `PORT_WATCHDOG_CFG` handshake so a controlled dataflow restart can resume
    /// an RTOS core previously latched by `safe_stop_on_exit` without rebooting it.
    pub clear_latch_on_start: bool,
    pub poll_interval_us: u64,
    pub status_hz: u32,
    pub log_poll_ms: u64,
}

impl Default for SafetyConfig {
    fn default() -> Self {
        Self {
            crc: true,
            heartbeat_hz: 20,
            heartbeat_refreshes_watchdog: false,
            watchdog_timeout_ms: 100,
            recovery_frames: 1,
            stale_cmd_ms: 0,
            safe_stop_on_exit: true,
            clear_latch_on_start: false,
            poll_interval_us: 100,
            status_hz: 10,
            log_poll_ms: 50,
        }
    }
}

/// Wire payload encoding mode for a configured port.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PortEncoding {
    #[default]
    Bytes,
    Pod,
}

/// Single field specification inside a `pod`-encoded port.
#[derive(Debug, Clone, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PodFieldSpec {
    pub name: String,
    #[serde(rename = "type")]
    pub field_type: String,
}

/// Directional port mapping between a Dora `dora_id` and an RTOS wire `port_id`.
#[derive(Debug, Clone, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PortConfig {
    pub dora_id: String,
    pub port_id: u16,
    #[serde(default)]
    pub encoding: PortEncoding,
    #[serde(default = "default_true")]
    pub packed: bool,
    #[serde(default)]
    pub fields: Vec<PodFieldSpec>,
}

fn default_loopback_max_payload() -> usize {
    DEFAULT_LOOPBACK_MAX_PAYLOAD
}

fn default_rpmsg_max_payload() -> usize {
    DEFAULT_RPMSG_MAX_PAYLOAD
}

fn default_true() -> bool {
    true
}

impl TransportConfig {
    /// Returns the compile-time payload ceiling enforced on POD port schemas.
    pub fn max_payload(&self) -> usize {
        match self {
            Self::Loopback { max_payload } | Self::Rpmsg { max_payload, .. } => *max_payload,
            Self::ShmRing { .. } => usize::from(u16::MAX),
        }
    }
}

impl BridgeConfig {
    /// Validates transport parameters, port uniqueness, reserved port IDs, and POD schemas.
    pub fn validate(&self) -> Result<(), BridgeError> {
        validate_transport(&self.transport)?;
        validate_safety(&self.safety, &self.transport)?;
        if let Some(status_out) = &self.status_output
            && status_out.trim().is_empty()
        {
            return Err(BridgeError::Config(
                "status_output must not be empty when set".to_string(),
            ));
        }
        if let Some(clear_in) = &self.clear_latch_input
            && clear_in.trim().is_empty()
        {
            return Err(BridgeError::Config(
                "clear_latch_input must not be empty when set".to_string(),
            ));
        }

        let max_payload = self.transport.max_payload();
        validate_ports(
            &self.inputs,
            "inputs",
            max_payload,
            self.clear_latch_input.as_deref(),
        )?;
        validate_ports(
            &self.outputs,
            "outputs",
            max_payload,
            self.status_output.as_deref(),
        )?;
        Ok(())
    }
}

fn validate_transport(transport: &TransportConfig) -> Result<(), BridgeError> {
    match transport {
        TransportConfig::Loopback { max_payload } => validate_max_payload(*max_payload, "loopback"),
        TransportConfig::Rpmsg {
            device,
            max_payload,
        } => {
            if device.trim().is_empty() {
                return Err(BridgeError::Config(
                    "rpmsg transport requires non-empty 'device'".to_string(),
                ));
            }
            validate_max_payload(*max_payload, "rpmsg")
        }
        TransportConfig::ShmRing {
            device,
            map_size,
            map_offset,
            connect_timeout_ms: _,
        } => {
            if device.trim().is_empty() {
                return Err(BridgeError::Config(
                    "shm_ring transport requires non-empty 'device'".to_string(),
                ));
            }
            if *map_size < SHM_HEADER_LEN {
                return Err(BridgeError::Config(format!(
                    "shm_ring map_size ({map_size}) must be at least SHM_HEADER_LEN ({SHM_HEADER_LEN})"
                )));
            }
            if !map_offset.is_multiple_of(8) {
                return Err(BridgeError::Config(format!(
                    "shm_ring map_offset ({map_offset}) must be 8-byte aligned"
                )));
            }
            if map_offset.checked_add(*map_size).is_none() {
                return Err(BridgeError::Config(
                    "shm_ring map_offset + map_size overflows usize".to_string(),
                ));
            }
            Ok(())
        }
    }
}

fn validate_safety(safety: &SafetyConfig, transport: &TransportConfig) -> Result<(), BridgeError> {
    if !safety.crc
        && matches!(
            transport,
            TransportConfig::ShmRing { .. } | TransportConfig::Rpmsg { .. }
        )
    {
        return Err(BridgeError::Config(
            "safety.crc=false is rejected for shm_ring and rpmsg transports because default C/Rust RTOS peers enforce require_crc=true and would silently drop every host frame as bad_crc; keep safety.crc=true".to_string(),
        ));
    }
    if safety.watchdog_timeout_ms == 0 {
        return Err(BridgeError::Config(
            "safety.watchdog_timeout_ms must be > 0".to_string(),
        ));
    }
    if safety.stale_cmd_ms > 0 && safety.heartbeat_hz == 0 {
        return Err(BridgeError::Config(
            "safety.stale_cmd_ms > 0 requires safety.heartbeat_hz > 0".to_string(),
        ));
    }
    Ok(())
}

fn validate_max_payload(max_payload: usize, kind: &str) -> Result<(), BridgeError> {
    if max_payload == 0 || max_payload > usize::from(u16::MAX) {
        return Err(BridgeError::Config(format!(
            "{kind} max_payload ({max_payload}) must be in 1..={}",
            u16::MAX
        )));
    }
    Ok(())
}

fn validate_ports(
    ports: &[PortConfig],
    direction: &str,
    max_payload: usize,
    reserved_dora_id: Option<&str>,
) -> Result<(), BridgeError> {
    let mut seen_dora_ids = HashSet::with_capacity(ports.len() + 1);
    if let Some(reserved) = reserved_dora_id {
        seen_dora_ids.insert(reserved);
    }
    let mut seen_port_ids = HashSet::with_capacity(ports.len());

    for port in ports {
        if port.dora_id.trim().is_empty() {
            return Err(BridgeError::Config(format!(
                "{direction} port {} has empty dora_id",
                port.port_id
            )));
        }
        if !seen_dora_ids.insert(port.dora_id.as_str()) {
            return Err(BridgeError::Config(format!(
                "duplicate {direction} dora_id '{}'",
                port.dora_id
            )));
        }
        if !seen_port_ids.insert(port.port_id) {
            return Err(BridgeError::Config(format!(
                "duplicate {direction} port_id {}",
                port.port_id
            )));
        }
        CompiledPortCodec::compile(port, max_payload)?;
    }
    Ok(())
}

/// Parses and validates a `dora-rtos-bridge` YAML configuration string.
pub fn parse_config_yaml(yaml: &str) -> Result<BridgeConfig, BridgeError> {
    let cfg: BridgeConfig = serde_yaml::from_str(yaml)
        .map_err(|err| BridgeError::Config(format!("invalid YAML config: {err}")))?;
    cfg.validate()?;
    Ok(cfg)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_loopback_yaml_with_defaults() {
        let yaml = r#"
transport:
  kind: loopback
"#;
        let cfg = parse_config_yaml(yaml).expect("valid loopback YAML must parse");
        assert_eq!(
            cfg.transport,
            TransportConfig::Loopback {
                max_payload: DEFAULT_LOOPBACK_MAX_PAYLOAD
            }
        );
        assert_eq!(
            cfg.safety,
            SafetyConfig {
                crc: true,
                heartbeat_hz: 20,
                heartbeat_refreshes_watchdog: false,
                watchdog_timeout_ms: 100,
                recovery_frames: 1,
                stale_cmd_ms: 0,
                safe_stop_on_exit: true,
                clear_latch_on_start: false,
                poll_interval_us: 100,
                status_hz: 10,
                log_poll_ms: 50,
            }
        );
        assert_eq!(cfg.status_output, None);
        assert_eq!(cfg.clear_latch_input, None);
        assert!(cfg.inputs.is_empty());
        assert!(cfg.outputs.is_empty());
    }

    #[test]
    fn parses_shm_ring_yaml_with_map_offset_and_spec_ports() {
        let yaml = r#"
transport:
  kind: shm_ring
  device: /dev/rk3588_amp_shm
  map_size: 2031616
  map_offset: 65536
  connect_timeout_ms: 0

safety:
  crc: true
  heartbeat_hz: 20
  heartbeat_refreshes_watchdog: false
  watchdog_timeout_ms: 100
  recovery_frames: 1
  stale_cmd_ms: 0
  safe_stop_on_exit: true
  poll_interval_us: 100
  status_hz: 10
  log_poll_ms: 50

status_output: rtos_status

inputs:
  - dora_id: cmd_vel
    port_id: 16
    encoding: pod
    packed: true
    fields:
      - { name: vx, type: f32 }
      - { name: wz, type: f32 }

outputs:
  - dora_id: odom_state
    port_id: 17
    encoding: pod
    packed: true
    fields:
      - { name: vx, type: f32 }
      - { name: wz, type: f32 }
      - { name: rtos_ticks, type: u64 }
"#;
        let cfg = parse_config_yaml(yaml).expect("valid shm_ring YAML must parse");
        assert_eq!(
            cfg.transport,
            TransportConfig::ShmRing {
                device: "/dev/rk3588_amp_shm".to_string(),
                map_size: 2_031_616,
                map_offset: 65_536,
                connect_timeout_ms: 0,
            }
        );
        assert_eq!(cfg.status_output.as_deref(), Some("rtos_status"));
        assert_eq!(cfg.inputs.len(), 1);
        assert_eq!(cfg.inputs[0].dora_id, "cmd_vel");
        assert_eq!(cfg.inputs[0].port_id, 16);
        assert_eq!(cfg.inputs[0].encoding, PortEncoding::Pod);
        assert!(cfg.inputs[0].packed);
        assert_eq!(cfg.inputs[0].fields.len(), 2);
        assert_eq!(cfg.outputs.len(), 1);
        assert_eq!(cfg.outputs[0].port_id, 17);
        assert_eq!(cfg.outputs[0].fields.len(), 3);

        // Minimal shm_ring defaults map_offset and connect_timeout_ms to 0.
        let minimal_shm = r#"
transport:
  kind: shm_ring
  device: /tmp/test_shm
  map_size: 131072
"#;
        let min_cfg = parse_config_yaml(minimal_shm).expect("minimal shm_ring must parse");
        assert_eq!(
            min_cfg.transport,
            TransportConfig::ShmRing {
                device: "/tmp/test_shm".to_string(),
                map_size: 131_072,
                map_offset: 0,
                connect_timeout_ms: 0,
            }
        );
    }

    #[test]
    fn parses_rpmsg_yaml_with_defaults() {
        let yaml = r#"
transport:
  kind: rpmsg
  device: /dev/rpmsg0
inputs:
  - dora_id: raw_cmd
    port_id: 16
"#;
        let cfg = parse_config_yaml(yaml).expect("valid rpmsg YAML must parse");
        assert_eq!(
            cfg.transport,
            TransportConfig::Rpmsg {
                device: "/dev/rpmsg0".to_string(),
                max_payload: DEFAULT_RPMSG_MAX_PAYLOAD,
            }
        );
        assert_eq!(cfg.inputs[0].encoding, PortEncoding::Bytes);
        assert!(cfg.inputs[0].packed);
    }

    #[test]
    fn rejects_reserved_port_id() {
        for reserved in [0u16, 1, 4, 15] {
            let yaml = format!(
                r#"
transport:
  kind: loopback
inputs:
  - dora_id: ctrl
    port_id: {reserved}
"#
            );
            let err = parse_config_yaml(&yaml).expect_err("reserved port_id must fail");
            assert!(
                matches!(err, BridgeError::Config(_)),
                "expected BridgeError::Config for port_id {reserved}, got {err:?}"
            );
        }
    }

    #[test]
    fn rejects_duplicate_port_id_per_direction_but_allows_across_directions() {
        let dup_in = r#"
transport:
  kind: loopback
inputs:
  - dora_id: a
    port_id: 16
  - dora_id: b
    port_id: 16
"#;
        assert!(matches!(
            parse_config_yaml(dup_in),
            Err(BridgeError::Config(_))
        ));

        let dup_out = r#"
transport:
  kind: loopback
outputs:
  - dora_id: a
    port_id: 20
  - dora_id: b
    port_id: 20
"#;
        assert!(matches!(
            parse_config_yaml(dup_out),
            Err(BridgeError::Config(_))
        ));

        let cross_dir = r#"
transport:
  kind: loopback
inputs:
  - dora_id: cmd
    port_id: 16
outputs:
  - dora_id: telemetry
    port_id: 16
"#;
        assert!(parse_config_yaml(cross_dir).is_ok());
    }

    #[test]
    fn rejects_duplicate_dora_id_and_status_collision() {
        let dup_dora_in = r#"
transport:
  kind: loopback
inputs:
  - dora_id: cmd
    port_id: 16
  - dora_id: cmd
    port_id: 17
"#;
        assert!(matches!(
            parse_config_yaml(dup_dora_in),
            Err(BridgeError::Config(_))
        ));

        let status_collision = r#"
transport:
  kind: loopback
status_output: rtos_status
outputs:
  - dora_id: rtos_status
    port_id: 16
"#;
        assert!(matches!(
            parse_config_yaml(status_collision),
            Err(BridgeError::Config(_))
        ));
    }

    #[test]
    fn rejects_invalid_pod_ports_and_exceeding_max_payload() {
        let empty_pod = r#"
transport:
  kind: loopback
inputs:
  - dora_id: cmd
    port_id: 16
    encoding: pod
    fields: []
"#;
        assert!(matches!(
            parse_config_yaml(empty_pod),
            Err(BridgeError::Config(_))
        ));

        let bad_type = r#"
transport:
  kind: loopback
inputs:
  - dora_id: cmd
    port_id: 16
    encoding: pod
    fields:
      - { name: label, type: string }
"#;
        assert!(matches!(
            parse_config_yaml(bad_type),
            Err(BridgeError::Config(_))
        ));

        let oversized_pod = r#"
transport:
  kind: loopback
  max_payload: 8
inputs:
  - dora_id: cmd
    port_id: 16
    encoding: pod
    packed: true
    fields:
      - { name: seq, type: u32 }
      - { name: vx, type: f32 }
      - { name: wz, type: f32 }
"#;
        assert!(matches!(
            parse_config_yaml(oversized_pod),
            Err(BridgeError::Config(_))
        ));

        let bytes_with_fields = r#"
transport:
  kind: loopback
inputs:
  - dora_id: raw
    port_id: 16
    encoding: bytes
    fields:
      - { name: x, type: u8 }
"#;
        assert!(matches!(
            parse_config_yaml(bytes_with_fields),
            Err(BridgeError::Config(_))
        ));
    }

    #[test]
    fn rejects_unknown_fields_and_invalid_transport_params() {
        let unknown_safety = r#"
transport:
  kind: loopback
safety:
  watchdog_timeout: 100
"#;
        assert!(matches!(
            parse_config_yaml(unknown_safety),
            Err(BridgeError::Config(_))
        ));

        let zero_payload = r#"
transport:
  kind: loopback
  max_payload: 0
"#;
        assert!(matches!(
            parse_config_yaml(zero_payload),
            Err(BridgeError::Config(_))
        ));

        let empty_device = r#"
transport:
  kind: rpmsg
  device: "   "
"#;
        assert!(matches!(
            parse_config_yaml(empty_device),
            Err(BridgeError::Config(_))
        ));

        let tiny_shm = r#"
transport:
  kind: shm_ring
  device: /dev/shm0
  map_size: 64
"#;
        assert!(matches!(
            parse_config_yaml(tiny_shm),
            Err(BridgeError::Config(_))
        ));

        let unaligned_offset_shm = r#"
transport:
  kind: shm_ring
  device: /dev/shm0
  map_size: 131072
  map_offset: 4
"#;
        assert!(matches!(
            parse_config_yaml(unaligned_offset_shm),
            Err(BridgeError::Config(_))
        ));

        let zero_watchdog = r#"
transport:
  kind: loopback
safety:
  watchdog_timeout_ms: 0
"#;
        assert!(matches!(
            parse_config_yaml(zero_watchdog),
            Err(BridgeError::Config(_))
        ));

        let stale_without_hb = r#"
transport:
  kind: loopback
safety:
  heartbeat_hz: 0
  stale_cmd_ms: 50
"#;
        assert!(matches!(
            parse_config_yaml(stale_without_hb),
            Err(BridgeError::Config(_))
        ));

        let shm_no_crc = r#"
transport:
  kind: shm_ring
  device: /dev/shm0
  map_size: 131072
safety:
  crc: false
"#;
        assert!(matches!(
            parse_config_yaml(shm_no_crc),
            Err(BridgeError::Config(_))
        ));

        let rpmsg_no_crc = r#"
transport:
  kind: rpmsg
  device: /dev/rpmsg0
safety:
  crc: false
"#;
        assert!(matches!(
            parse_config_yaml(rpmsg_no_crc),
            Err(BridgeError::Config(_))
        ));

        let empty_clear_latch = r#"
transport:
  kind: loopback
clear_latch_input: "  "
"#;
        assert!(matches!(
            parse_config_yaml(empty_clear_latch),
            Err(BridgeError::Config(_))
        ));

        let clear_latch_collision = r#"
transport:
  kind: loopback
clear_latch_input: clear_latch
inputs:
  - dora_id: clear_latch
    port_id: 16
"#;
        assert!(matches!(
            parse_config_yaml(clear_latch_collision),
            Err(BridgeError::Config(_))
        ));

        let valid_clear_latch = r#"
transport:
  kind: loopback
safety:
  clear_latch_on_start: true
clear_latch_input: clear_safe_stop
inputs:
  - dora_id: cmd_vel
    port_id: 16
"#;
        let parsed = parse_config_yaml(valid_clear_latch).expect("valid clear_latch config");
        assert!(parsed.safety.clear_latch_on_start);
        assert_eq!(parsed.clear_latch_input.as_deref(), Some("clear_safe_stop"));
    }

    #[test]
    fn rejects_clear_latch_input_nested_under_safety() {
        // `clear_latch_input` is a top-level key; nesting it under `safety:` must
        // fail loudly (and name the field) rather than being silently ignored.
        let misplaced_clear_latch = r#"
transport:
  kind: loopback
safety:
  clear_latch_input: clear_safe_stop
"#;
        let result = parse_config_yaml(misplaced_clear_latch);
        assert!(
            matches!(&result, Err(BridgeError::Config(msg)) if msg.contains("clear_latch_input")),
            "expected a config error naming clear_latch_input, got {result:?}"
        );
    }
}
