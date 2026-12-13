//! Host bridge runtime engine: framing, Arrow port codec dispatch, heartbeat/RTT,
//! epoch re-sync, log draining, and 21-field `rtos_status` Arrow `StructArray`.

use crate::codec::CompiledPortCodec;
use crate::config::{BridgeConfig, SafetyConfig};
use crate::error::BridgeError;
use crate::transport::{PeerMeta, RecvError, RtosTransport};
use arrow::array::{Array, ArrayRef, BooleanArray, StructArray, UInt32Array, UInt64Array};
use arrow::datatypes::{DataType, Field, Fields};
use dora_node_rtos::watchdog::DoraRtosStateSnapshot;
use dora_node_rtos::wire::{
    CRC_LEN, FLAG_HAS_CRC, FLAG_RESET_SEQ, FRAME_HEADER_LEN, FrameHeader, HeartbeatPayload,
    PORT_HEARTBEAT, PORT_SAFE_STOP, PORT_STATE_REQ, PORT_STATE_RSP, PORT_USER_BASE,
    PORT_WATCHDOG_CFG, WDG_CFG_CLEAR_SAFE_STOP_LATCH, WDG_CFG_HEARTBEAT_REFRESHES,
    WDG_CFG_RESET_STATS, WatchdogCfgPayload, WireError, decode_frame_checked, encode_frame,
    frame_wire_len,
};
use std::collections::HashMap;
use std::sync::{Arc, LazyLock};
use std::time::{Duration, Instant};

const MAX_POLL_FRAMES_PER_CALL: usize = 1024;
const MAX_LOG_DRAIN_PASSES: usize = 16;
const LOG_SCRATCH_BYTES: usize = 4096;
const MAX_LOG_ACCUM_BYTES: usize = 16_384;
const MIN_LIVENESS_TIMEOUT: Duration = Duration::from_millis(150);

static STATUS_FIELDS: LazyLock<Fields> = LazyLock::new(|| {
    Fields::from(vec![
        Field::new("peer_online", DataType::Boolean, false),
        Field::new("rtos_boot_epoch", DataType::UInt32, false),
        Field::new("link_state", DataType::UInt32, false),
        Field::new("watchdog_timeout_ms", DataType::UInt32, false),
        Field::new("stale_cmd_ms", DataType::UInt32, false),
        Field::new("valid_frames", DataType::UInt32, false),
        Field::new("bad_crc_frames", DataType::UInt32, false),
        Field::new("seq_gaps", DataType::UInt32, false),
        Field::new("stale_frames", DataType::UInt32, false),
        Field::new("watchdog_trips", DataType::UInt32, false),
        Field::new("recoveries", DataType::UInt32, false),
        Field::new("last_rx_seq", DataType::UInt32, false),
        Field::new("last_recovery_us", DataType::UInt32, false),
        Field::new("tick_jitter_max_ns", DataType::UInt32, false),
        Field::new("rtos_ticks", DataType::UInt64, false),
        Field::new("tx_drops", DataType::UInt32, false),
        Field::new("rx_drops", DataType::UInt32, false),
        Field::new("host_tx_frames", DataType::UInt64, false),
        Field::new("host_rx_frames", DataType::UInt64, false),
        Field::new("host_crc_errors", DataType::UInt64, false),
        Field::new("last_rtt_us", DataType::UInt32, false),
    ])
});

/// Events produced by [`RtosBridge::poll_once`].
#[derive(Debug, Clone)]
pub enum BridgeEvent {
    UserOutput { dora_id: String, array: ArrayRef },
    Status(ArrayRef),
    RtosLog(String),
    PeerEpochChanged(u32),
}

/// Host bridge engine binding a [`BridgeConfig`] and port codecs to an [`RtosTransport`].
pub struct RtosBridge<T: RtosTransport> {
    config: BridgeConfig,
    transport: T,
    inputs: Vec<CompiledPortCodec>,
    input_by_id: HashMap<String, usize>,
    outputs: Vec<CompiledPortCodec>,
    output_by_port: HashMap<u16, usize>,
    start: Instant,
    tx_seq: u32,
    next_reset_seq: bool,
    clear_latch_on_first_attach: bool,
    peer_online: bool,
    known_epoch: Option<u32>,
    last_live_at: Instant,
    last_observed_rtos_ticks: u64,
    last_log_drain_at: Option<Instant>,
    last_meta: PeerMeta,
    last_snapshot: DoraRtosStateSnapshot,
    has_snapshot: bool,
    host_tx_frames: u64,
    host_rx_frames: u64,
    host_crc_errors: u64,
    last_rtt_us: u32,
    tx_buf: Vec<u8>,
    rx_buf: Vec<u8>,
    log_scratch: Vec<u8>,
    log_accum: Vec<u8>,
    pending_events: Vec<BridgeEvent>,
}

impl<T: RtosTransport> RtosBridge<T> {
    /// Creates a new bridge engine, validating `config` and initial transport attachment.
    pub fn new(config: BridgeConfig, transport: T) -> Result<Self, BridgeError> {
        config.validate()?;
        let max_payload = config.transport.max_payload();

        let mut inputs = Vec::with_capacity(config.inputs.len());
        let mut input_by_id = HashMap::with_capacity(config.inputs.len());
        for (idx, port) in config.inputs.iter().enumerate() {
            input_by_id.insert(port.dora_id.clone(), idx);
            inputs.push(CompiledPortCodec::compile(port, max_payload)?);
        }

        let mut outputs = Vec::with_capacity(config.outputs.len());
        let mut output_by_port = HashMap::with_capacity(config.outputs.len());
        for (idx, port) in config.outputs.iter().enumerate() {
            output_by_port.insert(port.port_id, idx);
            outputs.push(CompiledPortCodec::compile(port, max_payload)?);
        }

        let init_tx_cap = transport.max_tx_frame_bytes().max(256);
        let init_rx_cap = transport.max_rx_frame_bytes().max(256);

        let clear_latch_on_first_attach = config.safety.clear_latch_on_start;
        let mut bridge = Self {
            config,
            transport,
            inputs,
            input_by_id,
            outputs,
            output_by_port,
            start: Instant::now(),
            tx_seq: 1,
            next_reset_seq: true,
            clear_latch_on_first_attach,
            peer_online: false,
            known_epoch: None,
            last_live_at: Instant::now(),
            last_observed_rtos_ticks: 0,
            last_log_drain_at: None,
            last_meta: PeerMeta::default(),
            last_snapshot: DoraRtosStateSnapshot::default(),
            has_snapshot: false,
            host_tx_frames: 0,
            host_rx_frames: 0,
            host_crc_errors: 0,
            last_rtt_us: 0,
            tx_buf: vec![0u8; init_tx_cap],
            rx_buf: vec![0u8; init_rx_cap],
            log_scratch: vec![0u8; LOG_SCRATCH_BYTES],
            log_accum: Vec::with_capacity(512),
            pending_events: Vec::new(),
        };

        bridge.ensure_peer_synced_queued()?;

        Ok(bridge)
    }

    /// Encodes a Dora Arrow array for `dora_id` and transmits it over the RTOS transport.
    pub fn send_user_arrow(&mut self, dora_id: &str, arr: &dyn Array) -> Result<(), BridgeError> {
        self.ensure_peer_synced_queued()?;
        let Some(&idx) = self.input_by_id.get(dora_id) else {
            return Err(BridgeError::Config(format!(
                "unknown input port dora_id '{dora_id}'"
            )));
        };
        let port_id = self.inputs[idx].port_id();
        let payload = self.inputs[idx].encode_arrow(arr)?;
        self.send_frame(port_id, &payload, false)
    }

    /// Polls transport meta, incoming frames, and log ring once, returning decoded events.
    pub fn poll_once(&mut self) -> Result<Vec<BridgeEvent>, BridgeError> {
        let mut events = std::mem::take(&mut self.pending_events);

        if let Some(epoch) = self.sync_peer_state()? {
            events.push(BridgeEvent::PeerEpochChanged(epoch));
        }

        let needed_rx = self.transport.max_rx_frame_bytes().max(256);
        if self.rx_buf.len() < needed_rx {
            self.rx_buf.resize(needed_rx, 0);
        }

        for _ in 0..MAX_POLL_FRAMES_PER_CALL {
            let n = match self.transport.try_recv_raw(&mut self.rx_buf) {
                Ok(n) => n,
                Err(RecvError::Empty) => break,
                Err(RecvError::PeerOffline) => {
                    self.peer_online = false;
                    self.last_meta.peer_online = false;
                    break;
                }
                Err(RecvError::Transient(msg)) => {
                    tracing::warn!("transient transport RX error: {msg}");
                    break;
                }
                Err(RecvError::Fatal(msg)) => {
                    return Err(BridgeError::Transport(RecvError::Fatal(msg)));
                }
            };

            let (hdr, payload_len) =
                match decode_frame_checked(&self.rx_buf[..n], self.config.safety.crc) {
                    Ok((hdr, payload)) => (hdr, payload.len()),
                    Err(WireError::MissingCrc) => {
                        self.host_crc_errors += 1;
                        tracing::warn!("host RX frame missing required CRC flag");
                        continue;
                    }
                    Err(WireError::BadCrc { expected, actual }) => {
                        self.host_crc_errors += 1;
                        tracing::warn!(
                            "host RX CRC mismatch (expected 0x{expected:04x}, got 0x{actual:04x})"
                        );
                        continue;
                    }
                    Err(err) => {
                        tracing::warn!("host RX malformed wire frame: {err}");
                        continue;
                    }
                };

            self.host_rx_frames += 1;
            self.handle_decoded_frame(hdr, payload_len, &mut events);
        }

        if self.should_drain_logs() {
            self.drain_log_events(&mut events);
        }
        Ok(events)
    }

    /// Immediately drains available RTOS log bytes into [`BridgeEvent::RtosLog`] events,
    /// resetting the `safety.log_poll_ms` throttle timestamp.
    pub fn drain_logs_now(&mut self) -> Vec<BridgeEvent> {
        let mut events = Vec::new();
        self.drain_log_events(&mut events);
        events
    }

    /// Returns the next [`Instant`] at which [`Self::poll_once`] will drain RTOS logs,
    /// or `None` when log draining is unthrottled (`log_poll_ms == 0`) or immediately due.
    pub fn next_log_poll_at(&self) -> Option<Instant> {
        if self.config.safety.log_poll_ms == 0 {
            return None;
        }
        self.last_log_drain_at
            .map(|last| last + Duration::from_millis(self.config.safety.log_poll_ms))
    }

    /// Returns the configured peer liveness timeout derived from `safety.heartbeat_hz`
    /// and `safety.watchdog_timeout_ms`.
    pub fn liveness_timeout(&self) -> Duration {
        liveness_timeout_for(&self.config.safety)
    }

    /// Sends a `PORT_HEARTBEAT` frame containing the current monotonic host timestamp.
    pub fn send_heartbeat(&mut self) -> Result<(), BridgeError> {
        self.ensure_peer_synced_queued()?;
        let hb = HeartbeatPayload {
            host_ts_ns: self.host_now_ns(),
            rtos_ts_ns: 0,
        };
        self.send_frame(PORT_HEARTBEAT, &hb.to_le_bytes(), false)
    }

    /// Sends a `PORT_STATE_REQ` frame requesting an immediate `PORT_STATE_RSP` snapshot.
    pub fn request_state(&mut self) -> Result<(), BridgeError> {
        self.send_synced_frame(PORT_STATE_REQ, &[])
    }

    /// Sends a `PORT_WATCHDOG_CFG` frame reflecting `config.safety` and latch/stat flags.
    pub fn send_watchdog_cfg(
        &mut self,
        clear_latch: bool,
        reset_stats: bool,
    ) -> Result<(), BridgeError> {
        self.ensure_peer_synced_queued()?;
        self.send_watchdog_cfg_internal(clear_latch, reset_stats, false)
    }

    /// Sends an explicit latched `PORT_SAFE_STOP` frame.
    pub fn send_safe_stop(&mut self) -> Result<(), BridgeError> {
        self.send_synced_frame(PORT_SAFE_STOP, &[])
    }

    /// Builds a 1-row 21-field Arrow `StructArray` representing `rtos_status`.
    pub fn build_status_arrow(&self) -> ArrayRef {
        let snap = &self.last_snapshot;
        let peer_online = self.is_peer_live();
        let columns: Vec<ArrayRef> = vec![
            Arc::new(BooleanArray::from(vec![peer_online])),
            Arc::new(UInt32Array::from(vec![self.last_meta.rtos_boot_epoch])),
            Arc::new(UInt32Array::from(vec![snap.link_state])),
            Arc::new(UInt32Array::from(vec![snap.watchdog_timeout_ms])),
            Arc::new(UInt32Array::from(vec![snap.stale_cmd_ms])),
            Arc::new(UInt32Array::from(vec![snap.valid_frames])),
            Arc::new(UInt32Array::from(vec![snap.bad_crc_frames])),
            Arc::new(UInt32Array::from(vec![snap.seq_gaps])),
            Arc::new(UInt32Array::from(vec![snap.stale_frames])),
            Arc::new(UInt32Array::from(vec![snap.watchdog_trips])),
            Arc::new(UInt32Array::from(vec![snap.recoveries])),
            Arc::new(UInt32Array::from(vec![snap.last_rx_seq])),
            Arc::new(UInt32Array::from(vec![snap.last_recovery_us])),
            Arc::new(UInt32Array::from(vec![snap.tick_jitter_max_ns])),
            Arc::new(UInt64Array::from(vec![snap.rtos_ticks])),
            Arc::new(UInt32Array::from(vec![snap.tx_drops])),
            Arc::new(UInt32Array::from(vec![snap.rx_drops])),
            Arc::new(UInt64Array::from(vec![self.host_tx_frames])),
            Arc::new(UInt64Array::from(vec![self.host_rx_frames])),
            Arc::new(UInt64Array::from(vec![self.host_crc_errors])),
            Arc::new(UInt32Array::from(vec![self.last_rtt_us])),
        ];
        Arc::new(StructArray::new(STATUS_FIELDS.clone(), columns, None))
    }

    /// Returns a reference to the bridge configuration.
    pub fn config(&self) -> &BridgeConfig {
        &self.config
    }

    /// Returns a reference to the underlying transport.
    pub fn transport(&self) -> &T {
        &self.transport
    }

    /// Returns a mutable reference to the underlying transport.
    pub fn transport_mut(&mut self) -> &mut T {
        &mut self.transport
    }

    /// Consumes the bridge and returns the underlying transport.
    pub fn into_transport(self) -> T {
        self.transport
    }

    /// Returns the most recently observed peer metadata.
    pub fn peer_meta(&self) -> &PeerMeta {
        &self.last_meta
    }

    fn host_now_ns(&self) -> u64 {
        let elapsed = u64::try_from(self.start.elapsed().as_nanos()).unwrap_or(u64::MAX);
        // Offset by 1 s so valid host timestamps are always non-zero (0 disables stale checks).
        1_000_000_000u64.saturating_add(elapsed)
    }

    fn validate_pod_capacities(&self) -> Result<(), BridgeError> {
        let tx_cap = self.transport.max_tx_frame_bytes();
        let rx_cap = self.transport.max_rx_frame_bytes();
        let overhead = FRAME_HEADER_LEN + CRC_LEN;

        validate_direction_pod_capacities(&self.inputs, "input", tx_cap, overhead)?;
        validate_direction_pod_capacities(&self.outputs, "output", rx_cap, overhead)?;
        Ok(())
    }

    fn ensure_peer_synced_queued(&mut self) -> Result<(), BridgeError> {
        if let Some(epoch) = self.sync_peer_state()? {
            self.pending_events
                .push(BridgeEvent::PeerEpochChanged(epoch));
        }
        Ok(())
    }

    fn send_synced_frame(&mut self, port_id: u16, payload: &[u8]) -> Result<(), BridgeError> {
        self.ensure_peer_synced_queued()?;
        self.send_frame(port_id, payload, false)
    }

    fn sync_peer_state(&mut self) -> Result<Option<u32>, BridgeError> {
        let meta = self.transport.poll_peer_meta();
        if !meta.peer_online {
            self.peer_online = false;
            self.last_meta.peer_online = false;
            return Ok(None);
        }

        let newly_attached = !self.peer_online || self.known_epoch != Some(meta.rtos_boot_epoch);
        if self.known_epoch != Some(meta.rtos_boot_epoch) {
            self.last_snapshot = DoraRtosStateSnapshot::default();
            self.has_snapshot = false;
        }
        if newly_attached || meta.rtos_ticks != self.last_observed_rtos_ticks {
            self.last_observed_rtos_ticks = meta.rtos_ticks;
            self.last_live_at = Instant::now();
        }
        self.peer_online = true;
        self.last_meta = meta.clone();
        self.last_meta.peer_online = self.is_peer_live();
        if !self.has_snapshot {
            self.last_snapshot.rtos_ticks = meta.rtos_ticks;
            self.last_snapshot.tick_jitter_max_ns = meta.tick_jitter_max_ns;
        }

        if !newly_attached {
            return Ok(None);
        }

        self.validate_pod_capacities()?;
        let tx_cap = self.transport.max_tx_frame_bytes().max(256);
        let rx_cap = self.transport.max_rx_frame_bytes().max(256);
        if self.tx_buf.len() < tx_cap {
            self.tx_buf.resize(tx_cap, 0);
        }
        if self.rx_buf.len() < rx_cap {
            self.rx_buf.resize(rx_cap, 0);
        }

        self.tx_seq = 1;
        self.next_reset_seq = true;
        let clear_latch = self.clear_latch_on_first_attach;
        match self.send_watchdog_cfg_internal(clear_latch, false, true) {
            Ok(()) => {
                self.clear_latch_on_first_attach = false;
                self.known_epoch = Some(meta.rtos_boot_epoch);
                Ok(Some(meta.rtos_boot_epoch))
            }
            Err(err) => {
                // If the peer dropped off mid-handshake, retry cleanly on the next poll.
                if !self.transport.poll_peer_meta().peer_online {
                    self.peer_online = false;
                    self.last_meta.peer_online = false;
                    Ok(None)
                } else {
                    Err(err)
                }
            }
        }
    }

    fn send_watchdog_cfg_internal(
        &mut self,
        clear_latch: bool,
        reset_stats: bool,
        force_reset_seq: bool,
    ) -> Result<(), BridgeError> {
        let mut flags = 0u32;
        if reset_stats {
            flags |= WDG_CFG_RESET_STATS;
        }
        if clear_latch {
            flags |= WDG_CFG_CLEAR_SAFE_STOP_LATCH;
        }
        if self.config.safety.heartbeat_refreshes_watchdog {
            flags |= WDG_CFG_HEARTBEAT_REFRESHES;
        }
        let cfg_payload = WatchdogCfgPayload {
            watchdog_timeout_ms: self.config.safety.watchdog_timeout_ms,
            stale_cmd_ms: self.config.safety.stale_cmd_ms,
            flags,
            recovery_frames: self.config.safety.recovery_frames.max(1),
        };
        self.send_frame(
            PORT_WATCHDOG_CFG,
            &cfg_payload.to_le_bytes(),
            force_reset_seq,
        )
    }

    fn send_frame(
        &mut self,
        port_id: u16,
        payload: &[u8],
        force_reset_seq: bool,
    ) -> Result<(), BridgeError> {
        let has_crc = self.config.safety.crc;
        let needed = frame_wire_len(payload.len(), has_crc)
            .ok_or(BridgeError::Wire(WireError::PayloadTooLarge))?;
        if self.tx_buf.len() < needed {
            self.tx_buf.resize(needed, 0);
        }

        let mut flags = if has_crc { FLAG_HAS_CRC } else { 0 };
        if force_reset_seq || self.next_reset_seq {
            flags |= FLAG_RESET_SEQ;
        }
        let hdr = FrameHeader::new(port_id, self.tx_seq, 0, flags, self.host_now_ns());
        let encoded_len = encode_frame(&hdr, payload, &mut self.tx_buf)?;

        self.transport
            .send_raw(&self.tx_buf[..encoded_len])
            .map_err(|err| {
                if matches!(err, RecvError::PeerOffline) {
                    self.peer_online = false;
                    self.last_meta.peer_online = false;
                }
                BridgeError::Transport(err)
            })?;

        self.tx_seq = self.tx_seq.wrapping_add(1);
        self.host_tx_frames += 1;
        self.next_reset_seq = false;
        Ok(())
    }

    fn handle_decoded_frame(
        &mut self,
        hdr: FrameHeader,
        payload_len: usize,
        events: &mut Vec<BridgeEvent>,
    ) {
        let payload = &self.rx_buf[FRAME_HEADER_LEN..FRAME_HEADER_LEN + payload_len];
        match hdr.port_id {
            PORT_HEARTBEAT => match HeartbeatPayload::decode(payload) {
                Ok(hb) => {
                    self.note_peer_live();
                    let now_ns = self.host_now_ns();
                    if hb.host_ts_ns > 0 && now_ns >= hb.host_ts_ns {
                        let rtt_us = (now_ns - hb.host_ts_ns) / 1_000;
                        self.last_rtt_us = u32::try_from(rtt_us).unwrap_or(u32::MAX);
                    }
                }
                Err(err) => {
                    tracing::warn!("invalid PORT_HEARTBEAT payload: {err}");
                }
            },
            PORT_STATE_RSP => match DoraRtosStateSnapshot::decode(payload) {
                Ok(snap) => {
                    self.note_peer_live();
                    self.last_snapshot = snap;
                    self.has_snapshot = true;
                    events.push(BridgeEvent::Status(self.build_status_arrow()));
                }
                Err(err) => {
                    tracing::warn!("invalid PORT_STATE_RSP payload: {err}");
                }
            },
            p if p < PORT_USER_BASE => {
                tracing::debug!("ignoring unhandled system port_id {p}");
            }
            user_port => match self.output_by_port.get(&user_port).copied() {
                Some(idx) => {
                    let dora_id = self.outputs[idx].dora_id().to_string();
                    match self.outputs[idx].decode_to_arrow(payload) {
                        Ok(array) => {
                            self.note_peer_live();
                            events.push(BridgeEvent::UserOutput { dora_id, array });
                        }
                        Err(err) => {
                            tracing::warn!(
                                "failed to decode output port '{dora_id}' ({user_port}): {err}"
                            );
                        }
                    }
                }
                None => {
                    tracing::warn!("received unconfigured RTOS output port_id {user_port}");
                }
            },
        }
    }

    fn is_peer_live(&self) -> bool {
        self.peer_online && self.last_live_at.elapsed() <= self.liveness_timeout()
    }

    fn note_peer_live(&mut self) {
        self.last_live_at = Instant::now();
        self.last_meta.peer_online = self.peer_online;
    }

    fn should_drain_logs(&self) -> bool {
        if self.config.safety.log_poll_ms == 0 {
            return true;
        }
        self.last_log_drain_at.is_none_or(|last| {
            last.elapsed() >= Duration::from_millis(self.config.safety.log_poll_ms)
        })
    }

    fn drain_log_events(&mut self, events: &mut Vec<BridgeEvent>) {
        self.last_log_drain_at = Some(Instant::now());
        for _ in 0..MAX_LOG_DRAIN_PASSES {
            let n = self.transport.drain_logs(&mut self.log_scratch);
            if n == 0 {
                break;
            }
            self.log_accum.extend_from_slice(&self.log_scratch[..n]);
            while let Some(nl_pos) = self.log_accum.iter().position(|&b| b == b'\n') {
                let mut line_bytes: Vec<u8> = self.log_accum.drain(..=nl_pos).collect();
                if line_bytes.ends_with(b"\n") {
                    line_bytes.pop();
                }
                if line_bytes.ends_with(b"\r") {
                    line_bytes.pop();
                }
                emit_log_line(&line_bytes, events);
            }
            if self.log_accum.len() >= MAX_LOG_ACCUM_BYTES {
                let overflow = std::mem::take(&mut self.log_accum);
                emit_log_line(&overflow, events);
            }
        }
        if !self.log_accum.is_empty() {
            let tail = std::mem::take(&mut self.log_accum);
            emit_log_line(&tail, events);
        }
    }
}

fn liveness_timeout_for(safety: &SafetyConfig) -> Duration {
    let hb_window = if safety.heartbeat_hz > 0 {
        Duration::from_nanos(3_000_000_000u64 / u64::from(safety.heartbeat_hz))
    } else {
        Duration::ZERO
    };
    let wdg_window = Duration::from_millis(u64::from(safety.watchdog_timeout_ms).saturating_mul(3));
    hb_window.max(wdg_window).max(MIN_LIVENESS_TIMEOUT)
}

fn validate_direction_pod_capacities(
    codecs: &[CompiledPortCodec],
    direction: &str,
    max_frame_bytes: usize,
    overhead: usize,
) -> Result<(), BridgeError> {
    for codec in codecs {
        if let Some(wire_size) = codec.wire_size() {
            let needed = wire_size.checked_add(overhead).ok_or_else(|| {
                BridgeError::Config(format!(
                    "pod {direction} port '{}' frame size overflows",
                    codec.dora_id()
                ))
            })?;
            if needed > max_frame_bytes {
                return Err(BridgeError::Config(format!(
                    "pod {direction} port '{}' requires {needed} frame bytes (wire_size {wire_size} + {overhead}B overhead), exceeding transport capacity ({max_frame_bytes} bytes)",
                    codec.dora_id()
                )));
            }
        }
    }
    Ok(())
}

fn emit_log_line(bytes: &[u8], events: &mut Vec<BridgeEvent>) {
    if bytes.is_empty() {
        return;
    }
    let line = String::from_utf8_lossy(bytes).into_owned();
    tracing::info!(target: "rtos_log", "{line}");
    events.push(BridgeEvent::RtosLog(line));
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::{BridgeConfig, SafetyConfig, TransportConfig, parse_config_yaml};
    use crate::transport::LoopbackTransport;
    #[cfg(unix)]
    use crate::transport::ShmRingTransport;
    use arrow::array::{BooleanArray, Float32Array, StructArray, UInt32Array, UInt64Array};
    use arrow::datatypes::{DataType, Field, Fields};
    #[cfg(unix)]
    use dora_node_rtos::ring::{SpscControlBlock, SpscSlotRing};
    #[cfg(unix)]
    use dora_node_rtos::shm::{ShmLayoutConfig, init_shm_region};
    #[cfg(unix)]
    use dora_node_rtos::wire::{PORT_WATCHDOG_CFG, WatchdogCfgPayload, decode_frame};
    #[cfg(unix)]
    use std::io::{Seek, SeekFrom, Write};
    use std::sync::Arc;
    use std::time::Duration;
    #[cfg(unix)]
    use tempfile::NamedTempFile;

    fn make_cmd_vel_arrow(vx: f32, wz: f32) -> ArrayRef {
        let fields = Fields::from(vec![
            Field::new("vx", DataType::Float32, false),
            Field::new("wz", DataType::Float32, false),
        ]);
        Arc::new(StructArray::new(
            fields,
            vec![
                Arc::new(Float32Array::from(vec![vx])),
                Arc::new(Float32Array::from(vec![wz])),
            ],
            None,
        ))
    }

    fn status_u32(st: &StructArray, col: &str) -> u32 {
        st.column_by_name(col)
            .unwrap_or_else(|| panic!("missing column {col}"))
            .as_any()
            .downcast_ref::<UInt32Array>()
            .unwrap_or_else(|| panic!("column {col} not UInt32"))
            .value(0)
    }

    fn status_u64(st: &StructArray, col: &str) -> u64 {
        st.column_by_name(col)
            .unwrap_or_else(|| panic!("missing column {col}"))
            .as_any()
            .downcast_ref::<UInt64Array>()
            .unwrap_or_else(|| panic!("column {col} not UInt64"))
            .value(0)
    }

    fn status_bool(st: &StructArray, col: &str) -> bool {
        st.column_by_name(col)
            .unwrap_or_else(|| panic!("missing column {col}"))
            .as_any()
            .downcast_ref::<BooleanArray>()
            .unwrap_or_else(|| panic!("column {col} not Boolean"))
            .value(0)
    }

    #[test]
    fn loopback_e2e_watchdog_and_status() {
        let yaml = r#"
transport:
  kind: loopback
  max_payload: 512
safety:
  watchdog_timeout_ms: 100
  heartbeat_refreshes_watchdog: false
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
  - dora_id: odom_echo
    port_id: 17
    encoding: pod
    packed: true
    fields:
      - { name: vx, type: f32 }
      - { name: wz, type: f32 }
"#;
        let cfg = parse_config_yaml(yaml).expect("parse cfg");
        let tp = LoopbackTransport::new(512, &cfg.safety, [(16, 17)]);
        let mut bridge = RtosBridge::new(cfg, tp).expect("bridge new");

        let boot_events = bridge.poll_once().expect("initial poll");
        assert!(
            boot_events
                .iter()
                .any(|e| matches!(e, BridgeEvent::PeerEpochChanged(1)))
        );

        // Send valid user frame -> enters ONLINE and echoes output.
        bridge
            .send_user_arrow("cmd_vel", make_cmd_vel_arrow(1.5, -0.25).as_ref())
            .expect("send cmd_vel");
        let evs = bridge.poll_once().expect("poll echo");
        let echo = evs
            .iter()
            .find_map(|e| match e {
                BridgeEvent::UserOutput { dora_id, array } if dora_id == "odom_echo" => Some(array),
                _ => None,
            })
            .expect("expected odom_echo output");
        let st_echo = echo.as_any().downcast_ref::<StructArray>().expect("struct");
        assert_eq!(
            st_echo
                .column_by_name("vx")
                .unwrap()
                .as_any()
                .downcast_ref::<Float32Array>()
                .unwrap()
                .value(0),
            1.5
        );

        // Poll PORT_STATE_REQ over >120 ms without user frames -> MUST still trip 100 ms watchdog!
        for _ in 0..4 {
            std::thread::sleep(Duration::from_millis(35));
            bridge.request_state().expect("state req");
            bridge.send_heartbeat().expect("hb");
            let _ = bridge.poll_once().expect("poll");
        }

        bridge.request_state().expect("final state req");
        let evs = bridge.poll_once().expect("poll tripped status");
        let status_arr = evs
            .iter()
            .rev()
            .find_map(|e| match e {
                BridgeEvent::Status(arr) => Some(arr.clone()),
                _ => None,
            })
            .expect("expected Status event");
        let status = status_arr
            .as_any()
            .downcast_ref::<StructArray>()
            .expect("status StructArray");
        assert_eq!(status.num_columns(), 21);
        assert!(status_bool(status, "peer_online"));
        assert_eq!(status_u32(status, "rtos_boot_epoch"), 1);
        assert_eq!(status_u32(status, "link_state"), 2); // WATCHDOG_SAFE_STOP
        assert!(status_u32(status, "watchdog_trips") >= 1);
        assert!(status_u64(status, "host_tx_frames") > 0);
        assert!(status_u64(status, "host_rx_frames") > 0);

        // Send a valid user frame -> recovers to ONLINE.
        bridge
            .send_user_arrow("cmd_vel", make_cmd_vel_arrow(0.5, 0.1).as_ref())
            .expect("send recovery cmd_vel");
        bridge.request_state().expect("state req after recovery");
        let evs = bridge.poll_once().expect("poll recovery");
        let status_arr = evs
            .iter()
            .rev()
            .find_map(|e| match e {
                BridgeEvent::Status(arr) => Some(arr.clone()),
                _ => None,
            })
            .expect("expected recovery Status event");
        let status = status_arr
            .as_any()
            .downcast_ref::<StructArray>()
            .expect("status StructArray");
        assert_eq!(status_u32(status, "link_state"), 1); // ONLINE
        assert!(status_u32(status, "recoveries") >= 1);
    }

    #[cfg(unix)]
    #[test]
    fn shm_ring_handles_boot_and_midrun_reboot_epoch() {
        let map_size = 128 * 1024;
        let map_offset = 0x10000;
        let mut f = NamedTempFile::new().expect("tempfile");
        f.as_file_mut()
            .set_len((map_offset + map_size) as u64)
            .expect("set_len");

        let cfg = BridgeConfig {
            transport: TransportConfig::ShmRing {
                device: f.path().to_string_lossy().into_owned(),
                map_size,
                map_offset,
                connect_timeout_ms: 0,
            },
            safety: SafetyConfig::default(),
            status_output: Some("rtos_status".to_string()),
            clear_latch_input: None,
            inputs: vec![],
            outputs: vec![],
        };

        let mut tp = ShmRingTransport::open(f.path(), map_size, map_offset).expect("open zeroed");
        assert!(!tp.poll_peer_meta().peer_online);

        let mut bridge = RtosBridge::new(cfg, tp).expect("bridge on zeroed shm");
        assert!(bridge.poll_once().expect("poll waiting").is_empty());
        let st0 = bridge.build_status_arrow();
        let st0 = st0.as_any().downcast_ref::<StructArray>().unwrap();
        assert!(!status_bool(st0, "peer_online"));

        // Map raw SHM so test can initialize epochs and inspect tx_ring directly.
        let page = unsafe { libc::sysconf(libc::_SC_PAGESIZE) } as usize;
        let delta = map_offset % page;
        let raw_map = unsafe {
            libc::mmap(
                std::ptr::null_mut(),
                map_size + delta,
                libc::PROT_READ | libc::PROT_WRITE,
                libc::MAP_SHARED,
                std::os::fd::AsRawFd::as_raw_fd(f.as_file()),
                (map_offset - delta) as libc::off_t,
            )
        };
        assert_ne!(raw_map, libc::MAP_FAILED);
        let shm_base = unsafe { raw_map.cast::<u8>().add(delta) };

        // Boot epoch 1.
        let epoch1 = unsafe {
            init_shm_region(
                shm_base,
                map_size,
                &ShmLayoutConfig::default(),
                b"boot-epoch-1",
            )
        }
        .expect("init epoch 1");
        assert_eq!(epoch1, 1);

        let evs1 = bridge.poll_once().expect("poll epoch 1");
        assert!(
            evs1.iter()
                .any(|e| matches!(e, BridgeEvent::PeerEpochChanged(1)))
        );
        assert!(bridge.transport_mut().poll_peer_meta().peer_online);

        // Verify PORT_WATCHDOG_CFG was automatically pushed into tx_ring.
        let layout = dora_node_rtos::shm::compute_shm_layout(&ShmLayoutConfig::default()).unwrap();
        let mut tx_ring = unsafe {
            SpscSlotRing::from_raw(
                shm_base
                    .add(layout.tx_ring_offset as usize)
                    .cast::<SpscControlBlock>(),
                shm_base.add(layout.tx_slots_offset as usize),
                64,
                512,
            )
        }
        .unwrap();
        let mut frame_buf = [0u8; 512];
        let n1 = tx_ring
            .try_pop(&mut frame_buf)
            .expect("ring ok")
            .expect("watchdog cfg on epoch 1");
        let (h1, p1) = decode_frame(&frame_buf[..n1]).expect("decode wdg cfg 1");
        assert_eq!(h1.port_id, PORT_WATCHDOG_CFG);
        let w1 = WatchdogCfgPayload::decode(p1).expect("wdg payload 1");
        assert_eq!(w1.watchdog_timeout_ms, 100);

        // Clear magic = 0 (PeerRebooting).
        f.as_file_mut()
            .seek(SeekFrom::Start(map_offset as u64))
            .unwrap();
        f.as_file_mut().write_all(&[0u8; 4]).unwrap();
        f.as_file_mut().flush().unwrap();

        let _ = bridge.poll_once().expect("poll during reboot");
        assert!(!bridge.transport_mut().poll_peer_meta().peer_online);
        let st_reboot = bridge.build_status_arrow();
        let st_reboot = st_reboot.as_any().downcast_ref::<StructArray>().unwrap();
        assert!(!status_bool(st_reboot, "peer_online"));

        // Re-init with epoch 2 (restore epoch 1 header magic first so init_shm_region bumps 1 -> 2).
        let mut hdr_bytes = [0u8; dora_node_rtos::shm::SHM_HEADER_LEN];
        unsafe { dora_node_rtos::ring::shm_copy_from(shm_base, &mut hdr_bytes) };
        let mut hdr = dora_node_rtos::shm::DoraRtosShmHeader::from_le_bytes(hdr_bytes);
        hdr.magic = dora_node_rtos::shm::SHM_MAGIC;
        hdr.rtos_boot_epoch = 1;
        unsafe { dora_node_rtos::ring::shm_copy_to(shm_base, &hdr.to_le_bytes()) };
        let epoch2 = unsafe {
            init_shm_region(
                shm_base,
                map_size,
                &ShmLayoutConfig::default(),
                b"boot-epoch-2",
            )
        }
        .expect("init epoch 2");
        assert_eq!(epoch2, 2);

        let evs2 = bridge.poll_once().expect("poll epoch 2");
        assert!(
            evs2.iter()
                .any(|e| matches!(e, BridgeEvent::PeerEpochChanged(2)))
        );

        let mut tx_ring2 = unsafe {
            SpscSlotRing::from_raw(
                shm_base
                    .add(layout.tx_ring_offset as usize)
                    .cast::<SpscControlBlock>(),
                shm_base.add(layout.tx_slots_offset as usize),
                64,
                512,
            )
        }
        .unwrap();
        let n2 = tx_ring2
            .try_pop(&mut frame_buf)
            .expect("ring ok")
            .expect("watchdog cfg resent on epoch 2");
        let (h2, _) = decode_frame(&frame_buf[..n2]).expect("decode wdg cfg 2");
        assert_eq!(h2.port_id, PORT_WATCHDOG_CFG);
        assert_ne!(h2.flags & dora_node_rtos::wire::FLAG_RESET_SEQ, 0);

        unsafe {
            libc::munmap(raw_map, map_size + delta);
        }
    }

    #[cfg(unix)]
    #[test]
    fn shm_ring_rejects_oversized_pod_wire_size_on_attach() {
        let map_size = 128 * 1024;
        let map_offset = 0x10000;
        let f = NamedTempFile::new().expect("tempfile");
        f.as_file()
            .set_len((map_offset + map_size) as u64)
            .expect("set_len");

        let mut region = vec![0u8; map_size];
        let small_layout = ShmLayoutConfig {
            tx_slot_count: 16,
            tx_slot_stride: 32, // 32 - 4 - 26 = 2 bytes max payload
            rx_slot_count: 16,
            rx_slot_stride: 512,
            log_ring_capacity: 4096,
        };
        unsafe {
            init_shm_region(
                region.as_mut_ptr(),
                region.len(),
                &small_layout,
                b"tiny-slots",
            )
        }
        .expect("init small shm");

        {
            let mut file = f.as_file();
            file.seek(SeekFrom::Start(map_offset as u64)).unwrap();
            file.write_all(&region).unwrap();
            file.flush().unwrap();
        }

        let yaml = format!(
            r#"
transport:
  kind: shm_ring
  device: {}
  map_size: {}
  map_offset: {}
inputs:
  - dora_id: cmd_vel
    port_id: 16
    encoding: pod
    packed: true
    fields:
      - {{ name: vx, type: f32 }}
      - {{ name: wz, type: f32 }}
"#,
            f.path().display(),
            map_size,
            map_offset
        );
        let cfg = parse_config_yaml(&yaml).expect("yaml parses (u16::MAX ceiling at parse time)");
        let tp = ShmRingTransport::open(f.path(), map_size, map_offset).expect("open");
        let err = RtosBridge::new(cfg, tp)
            .err()
            .expect("8B POD must fail on 32B SHM slot_stride");
        assert!(
            matches!(err, BridgeError::Config(_) | BridgeError::Transport(_)),
            "unexpected error variant: {err:?}"
        );
    }

    #[cfg(unix)]
    #[test]
    fn shm_ring_rejects_oversized_output_pod_on_late_attach() {
        let map_size = 128 * 1024;
        let map_offset = 0x10000;
        let f = NamedTempFile::new().expect("tempfile");
        f.as_file()
            .set_len((map_offset + map_size) as u64)
            .expect("set_len");

        let yaml = format!(
            r#"
transport:
  kind: shm_ring
  device: {}
  map_size: {}
  map_offset: {}
outputs:
  - dora_id: odom_state
    port_id: 17
    encoding: pod
    packed: true
    fields:
      - {{ name: vx, type: f32 }}
      - {{ name: wz, type: f32 }}
"#,
            f.path().display(),
            map_size,
            map_offset
        );
        let cfg = parse_config_yaml(&yaml).expect("yaml parses");
        let tp = ShmRingTransport::open(f.path(), map_size, map_offset).expect("open zeroed");
        let mut bridge = RtosBridge::new(cfg, tp).expect("waiting peer succeeds");

        // Now peer initializes SHM with rx_slot_stride = 32 (max 2B payload), smaller than 8B odom_state.
        let mut region = vec![0u8; map_size];
        let small_rx_layout = ShmLayoutConfig {
            tx_slot_count: 16,
            tx_slot_stride: 512,
            rx_slot_count: 16,
            rx_slot_stride: 32,
            log_ring_capacity: 4096,
        };
        unsafe {
            init_shm_region(
                region.as_mut_ptr(),
                region.len(),
                &small_rx_layout,
                b"tiny-rx-slots",
            )
        }
        .expect("init shm");
        {
            let mut file = f.as_file();
            file.seek(SeekFrom::Start(map_offset as u64)).unwrap();
            file.write_all(&region).unwrap();
            file.flush().unwrap();
        }

        let err = bridge
            .poll_once()
            .expect_err("8B output POD must fail on 32B rx_slot_stride attach");
        assert!(
            matches!(err, BridgeError::Config(_) | BridgeError::Transport(_)),
            "unexpected error variant: {err:?}"
        );
    }

    #[test]
    fn loopback_logs_heartbeat_rtt_and_safe_stop_latch_clear() {
        let yaml = r#"
transport:
  kind: loopback
  max_payload: 512
safety:
  watchdog_timeout_ms: 500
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
  - dora_id: odom_echo
    port_id: 17
    encoding: pod
    packed: true
    fields:
      - { name: vx, type: f32 }
      - { name: wz, type: f32 }
"#;
        let cfg = parse_config_yaml(yaml).expect("parse cfg");
        let tp = LoopbackTransport::new(512, &cfg.safety, [(16, 17)]);
        let mut bridge = RtosBridge::new(cfg, tp).expect("bridge new");

        // Initial poll receives boot log and epoch 1.
        let evs = bridge.poll_once().expect("poll boot");
        assert!(
            evs.iter()
                .any(|e| matches!(e, BridgeEvent::RtosLog(s) if s.contains("loopback ready")))
        );

        // Heartbeat echo measures RTT cleanly.
        bridge.send_heartbeat().expect("send hb");
        let _ = bridge.poll_once().expect("poll hb");

        // Explicit safe stop latches WATCHDOG_SAFE_STOP and suppresses user frames.
        bridge.send_safe_stop().expect("send_safe_stop");
        bridge
            .send_user_arrow("cmd_vel", make_cmd_vel_arrow(2.0, 1.0).as_ref())
            .expect("send while latched");
        bridge.request_state().expect("request_state");
        let evs = bridge.poll_once().expect("poll latched");
        assert!(
            !evs.iter()
                .any(|e| matches!(e, BridgeEvent::UserOutput { .. })),
            "latched safe_stop must suppress echo"
        );
        let st_arr = evs
            .iter()
            .rev()
            .find_map(|e| match e {
                BridgeEvent::Status(arr) => Some(arr.clone()),
                _ => None,
            })
            .expect("status");
        let st = st_arr.as_any().downcast_ref::<StructArray>().unwrap();
        assert_eq!(status_u32(st, "link_state"), 2);

        // Clear latch and verify user frame delivers echo and returns to ONLINE.
        bridge
            .send_watchdog_cfg(true, false)
            .expect("clear safe_stop latch");
        bridge
            .send_user_arrow("cmd_vel", make_cmd_vel_arrow(2.0, 1.0).as_ref())
            .expect("send unlatched");
        bridge.request_state().expect("request_state");
        let evs = bridge.poll_once().expect("poll recovered");
        assert!(evs.iter().any(
            |e| matches!(e, BridgeEvent::UserOutput { dora_id, .. } if dora_id == "odom_echo")
        ));
        let st_arr2 = evs
            .iter()
            .rev()
            .find_map(|e| match e {
                BridgeEvent::Status(arr) => Some(arr.clone()),
                _ => None,
            })
            .expect("status");
        let st2 = st_arr2.as_any().downcast_ref::<StructArray>().unwrap();
        assert_eq!(status_u32(st2, "link_state"), 1);
    }

    #[cfg(unix)]
    #[test]
    fn control_sends_sync_epoch_before_frame_after_reboot() {
        use dora_node_rtos::watchdog::{FrameAction, LinkState, WatchdogConfig, WatchdogFsm};
        use dora_node_rtos::wire::{
            FLAG_RESET_SEQ, PORT_HEARTBEAT, PORT_SAFE_STOP, PORT_STATE_REQ,
        };

        let map_size = 128 * 1024;
        let map_offset = 0x10000;
        let f = NamedTempFile::new().expect("tempfile");
        f.as_file()
            .set_len((map_offset + map_size) as u64)
            .expect("set_len");

        let yaml = format!(
            r#"
transport:
  kind: shm_ring
  device: {}
  map_size: {}
  map_offset: {}
inputs:
  - dora_id: cmd_vel
    port_id: 16
    encoding: pod
    packed: true
    fields:
      - {{ name: vx, type: f32 }}
      - {{ name: wz, type: f32 }}
"#,
            f.path().display(),
            map_size,
            map_offset
        );
        let cfg = parse_config_yaml(&yaml).expect("parse cfg");

        let page = unsafe { libc::sysconf(libc::_SC_PAGESIZE) } as usize;
        let delta = map_offset % page;
        let raw_map = unsafe {
            libc::mmap(
                std::ptr::null_mut(),
                map_size + delta,
                libc::PROT_READ | libc::PROT_WRITE,
                libc::MAP_SHARED,
                std::os::fd::AsRawFd::as_raw_fd(f.as_file()),
                (map_offset - delta) as libc::off_t,
            )
        };
        assert_ne!(raw_map, libc::MAP_FAILED);
        let shm_base = unsafe { raw_map.cast::<u8>().add(delta) };
        let layout = dora_node_rtos::shm::compute_shm_layout(&ShmLayoutConfig::default()).unwrap();

        // Boot epoch 1 and drain initial handshake.
        let epoch1 =
            unsafe { init_shm_region(shm_base, map_size, &ShmLayoutConfig::default(), b"epoch-1") }
                .expect("init epoch 1");
        assert_eq!(epoch1, 1);

        let tp = ShmRingTransport::open(f.path(), map_size, map_offset).expect("open shm");
        let mut bridge = RtosBridge::new(cfg, tp).expect("bridge new");
        let evs1 = bridge.poll_once().expect("poll epoch 1");
        assert!(
            evs1.iter()
                .any(|e| matches!(e, BridgeEvent::PeerEpochChanged(1)))
        );

        // Reboot to epoch 2 WITHOUT calling bridge.poll_once() first.
        let epoch2 =
            unsafe { init_shm_region(shm_base, map_size, &ShmLayoutConfig::default(), b"epoch-2") }
                .expect("init epoch 2");
        assert_eq!(epoch2, 2);

        // Call send_safe_stop() immediately after reboot before poll_once().
        bridge
            .send_safe_stop()
            .expect("send_safe_stop after reboot");

        // Subsequent poll_once() must report PeerEpochChanged(2) and NOT send a late FLAG_RESET_SEQ.
        let evs2 = bridge.poll_once().expect("poll after send_safe_stop");
        assert!(
            evs2.iter()
                .any(|e| matches!(e, BridgeEvent::PeerEpochChanged(2))),
            "expected PeerEpochChanged(2) after send_safe_stop, got {evs2:?}"
        );

        // Also send a normal user command after poll_once() to verify latch stays intact.
        bridge
            .send_user_arrow("cmd_vel", make_cmd_vel_arrow(1.0, 0.5).as_ref())
            .expect("send cmd_vel");

        // Drain epoch-2 tx_ring and verify exact frame ordering and WatchdogFsm latch behavior.
        let mut tx_ring2 = unsafe {
            SpscSlotRing::from_raw(
                shm_base
                    .add(layout.tx_ring_offset as usize)
                    .cast::<SpscControlBlock>(),
                shm_base.add(layout.tx_slots_offset as usize),
                64,
                512,
            )
        }
        .unwrap();

        let mut frames = Vec::new();
        let mut buf = [0u8; 512];
        while let Some(n) = tx_ring2.try_pop(&mut buf).expect("ring ok") {
            let (hdr, payload) = decode_frame(&buf[..n]).expect("valid frame");
            frames.push((hdr, payload.to_vec()));
        }
        assert_eq!(
            frames.len(),
            3,
            "expected [PORT_WATCHDOG_CFG, PORT_SAFE_STOP, cmd_vel], got {} frames",
            frames.len()
        );
        assert_eq!(frames[0].0.port_id, PORT_WATCHDOG_CFG);
        assert_ne!(frames[0].0.flags & FLAG_RESET_SEQ, 0);
        assert_eq!(frames[0].0.seq, 1);

        assert_eq!(frames[1].0.port_id, PORT_SAFE_STOP);
        assert_eq!(frames[1].0.flags & FLAG_RESET_SEQ, 0);
        assert_eq!(frames[1].0.seq, 2);

        assert_eq!(frames[2].0.port_id, 16);
        assert_eq!(frames[2].0.seq, 3);

        // Replay frames through WatchdogFsm to prove safe_stop_latched stays latched.
        let mut fsm = WatchdogFsm::new(WatchdogConfig::default());
        assert_eq!(
            fsm.on_valid_frame(&frames[0].0, 1_000_000),
            FrameAction::SystemHandled
        );
        assert_eq!(
            fsm.on_valid_frame(&frames[1].0, 2_000_000),
            FrameAction::SystemHandled
        );
        assert!(fsm.is_latched());
        assert_eq!(fsm.state(), LinkState::WatchdogSafeStop);
        assert_eq!(
            fsm.on_valid_frame(&frames[2].0, 3_000_000),
            FrameAction::SuppressLatched
        );
        assert!(fsm.is_latched());
        assert_eq!(fsm.state(), LinkState::WatchdogSafeStop);

        // Reboot to epoch 3 and call send_heartbeat(), request_state(), and send_watchdog_cfg()
        // across epochs before poll_once() to verify all control send methods sync first.
        let epoch3 =
            unsafe { init_shm_region(shm_base, map_size, &ShmLayoutConfig::default(), b"epoch-3") }
                .expect("init epoch 3");
        assert_eq!(epoch3, 3);

        bridge
            .send_heartbeat()
            .expect("send_heartbeat after reboot");
        let evs3 = bridge.poll_once().expect("poll after send_heartbeat");
        assert!(
            evs3.iter()
                .any(|e| matches!(e, BridgeEvent::PeerEpochChanged(3))),
            "expected PeerEpochChanged(3) after send_heartbeat, got {evs3:?}"
        );

        let mut tx_ring3 = unsafe {
            SpscSlotRing::from_raw(
                shm_base
                    .add(layout.tx_ring_offset as usize)
                    .cast::<SpscControlBlock>(),
                shm_base.add(layout.tx_slots_offset as usize),
                64,
                512,
            )
        }
        .unwrap();
        let mut hb_frames = Vec::new();
        while let Some(n) = tx_ring3.try_pop(&mut buf).expect("ring ok") {
            let (hdr, _) = decode_frame(&buf[..n]).expect("valid frame");
            hb_frames.push(hdr);
        }
        assert_eq!(hb_frames.len(), 2);
        assert_eq!(hb_frames[0].port_id, PORT_WATCHDOG_CFG);
        assert_ne!(hb_frames[0].flags & FLAG_RESET_SEQ, 0);
        assert_eq!(hb_frames[1].port_id, PORT_HEARTBEAT);
        assert_eq!(hb_frames[1].flags & FLAG_RESET_SEQ, 0);

        // Epoch 4: request_state() before poll_once().
        let epoch4 =
            unsafe { init_shm_region(shm_base, map_size, &ShmLayoutConfig::default(), b"epoch-4") }
                .expect("init epoch 4");
        assert_eq!(epoch4, 4);
        bridge.request_state().expect("request_state after reboot");
        let evs4 = bridge.poll_once().expect("poll after request_state");
        assert!(
            evs4.iter()
                .any(|e| matches!(e, BridgeEvent::PeerEpochChanged(4)))
        );
        let mut req_frames = Vec::new();
        while let Some(n) = tx_ring3.try_pop(&mut buf).expect("ring ok") {
            let (hdr, _) = decode_frame(&buf[..n]).expect("valid frame");
            req_frames.push(hdr);
        }
        assert_eq!(req_frames.len(), 2);
        assert_eq!(req_frames[0].port_id, PORT_WATCHDOG_CFG);
        assert_ne!(req_frames[0].flags & FLAG_RESET_SEQ, 0);
        assert_eq!(req_frames[1].port_id, PORT_STATE_REQ);

        // Epoch 5: send_watchdog_cfg() before poll_once().
        let epoch5 =
            unsafe { init_shm_region(shm_base, map_size, &ShmLayoutConfig::default(), b"epoch-5") }
                .expect("init epoch 5");
        assert_eq!(epoch5, 5);
        bridge
            .send_watchdog_cfg(true, false)
            .expect("send_watchdog_cfg after reboot");
        let evs5 = bridge.poll_once().expect("poll after send_watchdog_cfg");
        assert!(
            evs5.iter()
                .any(|e| matches!(e, BridgeEvent::PeerEpochChanged(5)))
        );
        let mut wdg_frames = Vec::new();
        while let Some(n) = tx_ring3.try_pop(&mut buf).expect("ring ok") {
            let (hdr, _) = decode_frame(&buf[..n]).expect("valid frame");
            wdg_frames.push(hdr);
        }
        assert_eq!(wdg_frames.len(), 2);
        assert_eq!(wdg_frames[0].port_id, PORT_WATCHDOG_CFG);
        assert_ne!(wdg_frames[0].flags & FLAG_RESET_SEQ, 0);
        assert_eq!(wdg_frames[1].port_id, PORT_WATCHDOG_CFG);
        assert_eq!(wdg_frames[1].flags & FLAG_RESET_SEQ, 0);

        unsafe {
            libc::munmap(raw_map, map_size + delta);
        }
    }

    #[test]
    fn epoch_bump_resets_stale_snapshot_before_next_state_rsp() {
        use dora_node_rtos::wire::{FLAG_HAS_CRC, FrameHeader, PORT_STATE_RSP, encode_frame};
        use std::collections::VecDeque;

        struct MockEpochTransport {
            meta: PeerMeta,
            rx_frames: VecDeque<Vec<u8>>,
        }

        impl RtosTransport for MockEpochTransport {
            fn send_raw(&mut self, _frame: &[u8]) -> Result<(), RecvError> {
                if !self.meta.peer_online {
                    return Err(RecvError::PeerOffline);
                }
                Ok(())
            }

            fn try_recv_raw(&mut self, out: &mut [u8]) -> Result<usize, RecvError> {
                if !self.meta.peer_online {
                    return Err(RecvError::PeerOffline);
                }
                let Some(frame) = self.rx_frames.pop_front() else {
                    return Err(RecvError::Empty);
                };
                out[..frame.len()].copy_from_slice(&frame);
                Ok(frame.len())
            }

            fn poll_peer_meta(&mut self) -> PeerMeta {
                self.meta.clone()
            }

            fn max_frame_bytes(&self) -> usize {
                512
            }
        }

        let cfg = BridgeConfig {
            transport: TransportConfig::Loopback { max_payload: 256 },
            safety: SafetyConfig::default(),
            status_output: Some("rtos_status".to_string()),
            clear_latch_input: None,
            inputs: vec![],
            outputs: vec![],
        };
        let tp = MockEpochTransport {
            meta: PeerMeta {
                peer_online: true,
                rtos_boot_epoch: 1,
                banner: "epoch-1".to_string(),
                tick_jitter_max_ns: 100,
                rtos_ticks: 10,
            },
            rx_frames: VecDeque::new(),
        };
        let mut bridge = RtosBridge::new(cfg, tp).expect("bridge new");

        // Epoch 1 reports a populated PORT_STATE_RSP snapshot.
        let snap1 = DoraRtosStateSnapshot {
            link_state: 2,
            watchdog_timeout_ms: 100,
            stale_cmd_ms: 0,
            valid_frames: 42,
            bad_crc_frames: 1,
            seq_gaps: 2,
            stale_frames: 3,
            watchdog_trips: 4,
            recoveries: 1,
            last_rx_seq: 9,
            last_recovery_us: 250,
            tick_jitter_max_ns: 555,
            rtos_ticks: 999,
            tx_drops: 5,
            rx_drops: 6,
        };
        let mut frame_buf = [0u8; 256];
        let hdr = FrameHeader::new(PORT_STATE_RSP, 1, 0, FLAG_HAS_CRC, 1_000_000);
        let n = encode_frame(&hdr, &snap1.to_le_bytes(), &mut frame_buf).expect("encode snap1");
        bridge
            .transport_mut()
            .rx_frames
            .push_back(frame_buf[..n].to_vec());

        let evs1 = bridge.poll_once().expect("poll epoch 1");
        assert!(
            evs1.iter()
                .any(|e| matches!(e, BridgeEvent::PeerEpochChanged(1)))
        );
        let st1_arr = bridge.build_status_arrow();
        let st1 = st1_arr.as_any().downcast_ref::<StructArray>().unwrap();
        assert_eq!(status_u32(st1, "rtos_boot_epoch"), 1);
        assert_eq!(status_u32(st1, "link_state"), 2);
        assert_eq!(status_u32(st1, "valid_frames"), 42);
        assert_eq!(status_u32(st1, "watchdog_trips"), 4);

        // Epoch bumps 1 -> 2 without a new PORT_STATE_RSP yet: stale epoch-1 snapshot must reset.
        bridge.transport_mut().meta = PeerMeta {
            peer_online: true,
            rtos_boot_epoch: 2,
            banner: "epoch-2".to_string(),
            tick_jitter_max_ns: 321,
            rtos_ticks: 17,
        };
        let evs2 = bridge.poll_once().expect("poll epoch 2");
        assert!(
            evs2.iter()
                .any(|e| matches!(e, BridgeEvent::PeerEpochChanged(2)))
        );

        let st2_arr = bridge.build_status_arrow();
        let st2 = st2_arr.as_any().downcast_ref::<StructArray>().unwrap();
        assert!(status_bool(st2, "peer_online"));
        assert_eq!(status_u32(st2, "rtos_boot_epoch"), 2);
        assert_eq!(status_u32(st2, "link_state"), 0);
        assert_eq!(status_u32(st2, "valid_frames"), 0);
        assert_eq!(status_u32(st2, "watchdog_trips"), 0);
        assert_eq!(status_u32(st2, "recoveries"), 0);
        assert_eq!(status_u64(st2, "rtos_ticks"), 17);
        assert_eq!(status_u32(st2, "tick_jitter_max_ns"), 321);
    }

    #[test]
    fn poll_once_strict_crc_rejects_missing_crc_flag() {
        use dora_node_rtos::wire::{FLAG_HAS_CRC, FrameHeader, encode_frame};
        use std::collections::VecDeque;

        struct MockRxTransport {
            rx_frames: VecDeque<Vec<u8>>,
        }

        impl RtosTransport for MockRxTransport {
            fn send_raw(&mut self, _frame: &[u8]) -> Result<(), RecvError> {
                Ok(())
            }

            fn try_recv_raw(&mut self, out: &mut [u8]) -> Result<usize, RecvError> {
                let Some(frame) = self.rx_frames.pop_front() else {
                    return Err(RecvError::Empty);
                };
                out[..frame.len()].copy_from_slice(&frame);
                Ok(frame.len())
            }

            fn poll_peer_meta(&mut self) -> PeerMeta {
                PeerMeta {
                    peer_online: true,
                    rtos_boot_epoch: 1,
                    banner: "mock-crc".to_string(),
                    tick_jitter_max_ns: 0,
                    rtos_ticks: 1,
                }
            }

            fn max_frame_bytes(&self) -> usize {
                512
            }
        }

        let make_cfg = |crc: bool| {
            parse_config_yaml(&format!(
                r#"
transport:
  kind: loopback
  max_payload: 256
safety:
  crc: {crc}
status_output: rtos_status
outputs:
  - dora_id: odom_echo
    port_id: 17
    encoding: pod
    packed: true
    fields:
      - {{ name: vx, type: f32 }}
      - {{ name: wz, type: f32 }}
"#
            ))
            .expect("parse cfg")
        };

        let mut payload = [0u8; 8];
        payload[..4].copy_from_slice(&1.25f32.to_le_bytes());
        payload[4..8].copy_from_slice(&(-0.5f32).to_le_bytes());

        let mut buf = [0u8; 128];
        let un_crc_hdr = FrameHeader::new(17, 1, 0, 0, 1_000_000);
        let n_nocrc = encode_frame(&un_crc_hdr, &payload, &mut buf).expect("encode no-crc");
        let nocrc_frame = buf[..n_nocrc].to_vec();

        let crc_hdr = FrameHeader::new(17, 2, 0, FLAG_HAS_CRC, 2_000_000);
        let n_crc = encode_frame(&crc_hdr, &payload, &mut buf).expect("encode crc");
        let crc_frame = buf[..n_crc].to_vec();

        // 1. Strict CRC enabled (`safety.crc == true`): frame missing FLAG_HAS_CRC is rejected.
        let tp_strict = MockRxTransport {
            rx_frames: VecDeque::from([nocrc_frame.clone(), crc_frame]),
        };
        let mut bridge_strict = RtosBridge::new(make_cfg(true), tp_strict).expect("bridge strict");
        let evs = bridge_strict.poll_once().expect("poll strict");
        let user_outputs: Vec<_> = evs
            .iter()
            .filter(|e| matches!(e, BridgeEvent::UserOutput { .. }))
            .collect();
        assert_eq!(
            user_outputs.len(),
            1,
            "only the CRC-protected frame should be accepted"
        );
        let st_arr = bridge_strict.build_status_arrow();
        let st = st_arr.as_any().downcast_ref::<StructArray>().unwrap();
        assert_eq!(status_u64(st, "host_crc_errors"), 1);
        assert_eq!(status_u64(st, "host_rx_frames"), 1);

        // 2. Strict CRC disabled (`safety.crc == false`): un-CRC'd frame is accepted.
        let tp_relaxed = MockRxTransport {
            rx_frames: VecDeque::from([nocrc_frame]),
        };
        let mut bridge_relaxed =
            RtosBridge::new(make_cfg(false), tp_relaxed).expect("bridge relaxed");
        let evs_relaxed = bridge_relaxed.poll_once().expect("poll relaxed");
        assert!(
            evs_relaxed
                .iter()
                .any(|e| matches!(e, BridgeEvent::UserOutput { .. }))
        );
        let st_rel_arr = bridge_relaxed.build_status_arrow();
        let st_rel = st_rel_arr.as_any().downcast_ref::<StructArray>().unwrap();
        assert_eq!(status_u64(st_rel, "host_crc_errors"), 0);
        assert_eq!(status_u64(st_rel, "host_rx_frames"), 1);
    }

    #[cfg(unix)]
    #[test]
    fn shm_ring_detects_hung_rtos_core_when_ticks_freeze_and_recovers_on_tick_advance() {
        let map_size = 128 * 1024;
        let map_offset = 0x10000;
        let f = NamedTempFile::new().expect("tempfile");
        f.as_file()
            .set_len((map_offset + map_size) as u64)
            .expect("set_len");

        let page = unsafe { libc::sysconf(libc::_SC_PAGESIZE) } as usize;
        let delta = map_offset % page;
        let raw_map = unsafe {
            libc::mmap(
                std::ptr::null_mut(),
                map_size + delta,
                libc::PROT_READ | libc::PROT_WRITE,
                libc::MAP_SHARED,
                std::os::fd::AsRawFd::as_raw_fd(f.as_file()),
                (map_offset - delta) as libc::off_t,
            )
        };
        assert_ne!(raw_map, libc::MAP_FAILED);
        let shm_base = unsafe { raw_map.cast::<u8>().add(delta) };

        let epoch = unsafe {
            init_shm_region(
                shm_base,
                map_size,
                &ShmLayoutConfig::default(),
                b"liveness-peer",
            )
        }
        .expect("init shm");
        assert_eq!(epoch, 1);

        let yaml = format!(
            r#"
transport:
  kind: shm_ring
  device: {}
  map_size: {}
  map_offset: {}
safety:
  watchdog_timeout_ms: 50
  heartbeat_hz: 50
status_output: rtos_status
"#,
            f.path().display(),
            map_size,
            map_offset
        );
        let cfg = parse_config_yaml(&yaml).expect("parse cfg");
        let tp = ShmRingTransport::open(f.path(), map_size, map_offset).expect("open shm");
        let mut bridge = RtosBridge::new(cfg, tp).expect("bridge new");
        assert_eq!(bridge.liveness_timeout(), Duration::from_millis(150));

        // Initially peer is online and live.
        let evs0 = bridge.poll_once().expect("poll0");
        assert!(
            evs0.iter()
                .any(|e| matches!(e, BridgeEvent::PeerEpochChanged(1)))
        );
        let st0 = bridge.build_status_arrow();
        let st0 = st0.as_any().downcast_ref::<StructArray>().unwrap();
        assert!(status_bool(st0, "peer_online"));

        // Freeze rtos_ticks at 0 and sleep past liveness_timeout (150 ms).
        std::thread::sleep(Duration::from_millis(175));
        let evs1 = bridge.poll_once().expect("poll hung");
        assert!(
            !evs1
                .iter()
                .any(|e| matches!(e, BridgeEvent::PeerEpochChanged(_))),
            "hung peer must not spuriously re-emit PeerEpochChanged"
        );
        let st1 = bridge.build_status_arrow();
        let st1 = st1.as_any().downcast_ref::<StructArray>().unwrap();
        assert!(
            !status_bool(st1, "peer_online"),
            "hung peer with frozen rtos_ticks must report peer_online=false"
        );
        assert!(!bridge.peer_meta().peer_online);

        // Advance rtos_ticks at header offset 0x38 -> peer_online flips back to true.
        let new_ticks = 42u64.to_le_bytes();
        unsafe { dora_node_rtos::ring::shm_copy_to(shm_base.add(0x38), &new_ticks) };

        let evs2 = bridge.poll_once().expect("poll recovered");
        assert!(
            !evs2
                .iter()
                .any(|e| matches!(e, BridgeEvent::PeerEpochChanged(_))),
            "resumed tick advance on same epoch must not re-emit PeerEpochChanged"
        );
        let st2 = bridge.build_status_arrow();
        let st2 = st2.as_any().downcast_ref::<StructArray>().unwrap();
        assert!(
            status_bool(st2, "peer_online"),
            "advancing rtos_ticks must restore peer_online=true"
        );
        assert_eq!(status_u64(st2, "rtos_ticks"), 42);

        // Freeze rtos_ticks at 42 again and sleep past liveness_timeout -> drops back to false.
        std::thread::sleep(Duration::from_millis(175));
        let _ = bridge.poll_once().expect("poll hung again");
        let st3 = bridge.build_status_arrow();
        let st3 = st3.as_any().downcast_ref::<StructArray>().unwrap();
        assert!(!status_bool(st3, "peer_online"));

        // Inject a valid PORT_HEARTBEAT frame into rx_ring with rtos_ticks still frozen -> recovers!
        let layout = dora_node_rtos::shm::compute_shm_layout(&ShmLayoutConfig::default()).unwrap();
        let mut rx_ring = unsafe {
            SpscSlotRing::from_raw(
                shm_base
                    .add(layout.rx_ring_offset as usize)
                    .cast::<SpscControlBlock>(),
                shm_base.add(layout.rx_slots_offset as usize),
                64,
                512,
            )
        }
        .unwrap();
        let hb = dora_node_rtos::wire::HeartbeatPayload {
            host_ts_ns: 1_000_000_000,
            rtos_ts_ns: 500,
        };
        let hb_hdr = dora_node_rtos::wire::FrameHeader::new(
            dora_node_rtos::wire::PORT_HEARTBEAT,
            1,
            0,
            dora_node_rtos::wire::FLAG_HAS_CRC,
            500,
        );
        let mut hb_buf = [0u8; 64];
        let hb_n =
            dora_node_rtos::wire::encode_frame(&hb_hdr, &hb.to_le_bytes(), &mut hb_buf).unwrap();
        assert!(rx_ring.try_push(&hb_buf[..hb_n]));

        let _ = bridge.poll_once().expect("poll recovered via heartbeat");
        let st4 = bridge.build_status_arrow();
        let st4 = st4.as_any().downcast_ref::<StructArray>().unwrap();
        assert!(
            status_bool(st4, "peer_online"),
            "valid RX frame must restore peer_online=true even while rtos_ticks is unchanged"
        );

        unsafe {
            libc::munmap(raw_map, map_size + delta);
        }
    }

    #[test]
    fn log_poll_ms_throttles_log_draining() {
        use std::collections::VecDeque;

        struct MockLogTransport {
            logs: VecDeque<u8>,
            drain_calls: usize,
        }

        impl RtosTransport for MockLogTransport {
            fn send_raw(&mut self, _frame: &[u8]) -> Result<(), RecvError> {
                Ok(())
            }

            fn try_recv_raw(&mut self, _out: &mut [u8]) -> Result<usize, RecvError> {
                Err(RecvError::Empty)
            }

            fn drain_logs(&mut self, out: &mut [u8]) -> usize {
                self.drain_calls += 1;
                let n = out.len().min(self.logs.len());
                for slot in &mut out[..n] {
                    if let Some(b) = self.logs.pop_front() {
                        *slot = b;
                    }
                }
                n
            }

            fn poll_peer_meta(&mut self) -> PeerMeta {
                PeerMeta {
                    peer_online: true,
                    rtos_boot_epoch: 1,
                    banner: "log-mock".to_string(),
                    tick_jitter_max_ns: 0,
                    rtos_ticks: 1,
                }
            }

            fn max_frame_bytes(&self) -> usize {
                256
            }
        }

        let cfg = parse_config_yaml(
            r#"
transport:
  kind: loopback
safety:
  log_poll_ms: 80
"#,
        )
        .expect("parse cfg");

        let mut tp = MockLogTransport {
            logs: VecDeque::new(),
            drain_calls: 0,
        };
        tp.logs.extend(b"boot line\n");
        let mut bridge = RtosBridge::new(cfg, tp).expect("bridge new");

        // First poll drains immediately (`last_log_drain_at == None`).
        let evs1 = bridge.poll_once().expect("poll 1");
        assert!(
            evs1.iter()
                .any(|e| matches!(e, BridgeEvent::RtosLog(s) if s == "boot line"))
        );
        let calls_after_first = bridge.transport().drain_calls;
        assert!(calls_after_first >= 1);
        assert!(bridge.next_log_poll_at().is_some());

        // Write a second log line and poll immediately (< 80 ms) -> throttled, must not drain.
        bridge.transport_mut().logs.extend(b"second line\n");
        let evs2 = bridge.poll_once().expect("poll 2 throttled");
        assert!(
            !evs2.iter().any(|e| matches!(e, BridgeEvent::RtosLog(_))),
            "log draining should be throttled within log_poll_ms"
        );
        assert_eq!(bridge.transport().drain_calls, calls_after_first);

        // Sleep past log_poll_ms -> next poll drains the queued log line.
        std::thread::sleep(Duration::from_millis(90));
        let evs3 = bridge.poll_once().expect("poll 3 after interval");
        assert!(
            evs3.iter()
                .any(|e| matches!(e, BridgeEvent::RtosLog(s) if s == "second line"))
        );
        assert!(bridge.transport().drain_calls > calls_after_first);

        // Immediate helper bypasses throttle.
        bridge.transport_mut().logs.extend(b"forced line\n");
        let forced = bridge.drain_logs_now();
        assert!(
            forced
                .iter()
                .any(|e| matches!(e, BridgeEvent::RtosLog(s) if s == "forced line"))
        );
    }
}
