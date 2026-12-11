//! In-memory simulated RTOS peer powered by `dora_node_rtos::node::DoraRtosNode`.

use crate::config::SafetyConfig;
use crate::transport::{PeerMeta, RecvError, RtosTransport};
use dora_node_rtos::node::{DoraRtosNode, RtosLink, UserInput};
use dora_node_rtos::ring::RingPopError;
use dora_node_rtos::watchdog::{DoraRtosStateSnapshot, LinkState, WatchdogConfig};
use dora_node_rtos::wire::{CRC_LEN, FRAME_HEADER_LEN, FrameHeader};
use std::collections::{HashMap, VecDeque};
use std::time::Instant;

const SMALL_NODE_MAX_PAYLOAD: usize = 2048;
const SMALL_NODE_MAX_FRAME: usize = SMALL_NODE_MAX_PAYLOAD + FRAME_HEADER_LEN + CRC_LEN;
const LARGE_NODE_MAX_FRAME: usize = u16::MAX as usize + FRAME_HEADER_LEN + CRC_LEN;
const MAX_HOST_HEADER_HISTORY: usize = 1024;
const MAX_LOG_BUF_BYTES: usize = 64 * 1024;

#[derive(Default)]
struct LoopbackLink {
    rx_queue: VecDeque<Vec<u8>>,
    tx_queue: VecDeque<Vec<u8>>,
    log_buf: VecDeque<u8>,
    host_headers: VecDeque<FrameHeader>,
}

impl RtosLink for LoopbackLink {
    fn try_recv(&mut self, out: &mut [u8]) -> Option<usize> {
        self.try_recv_checked(out).ok().flatten()
    }

    fn try_recv_checked(&mut self, out: &mut [u8]) -> Result<Option<usize>, RingPopError> {
        let Some(front) = self.rx_queue.pop_front() else {
            return Ok(None);
        };
        if front.len() > out.len() {
            return Err(RingPopError::BufferTooSmall(front.len()));
        }
        out[..front.len()].copy_from_slice(&front);
        Ok(Some(front.len()))
    }

    fn try_send(&mut self, frame: &[u8]) -> bool {
        self.tx_queue.push_back(frame.to_vec());
        true
    }

    fn write_log(&mut self, msg: &[u8]) -> usize {
        let free = MAX_LOG_BUF_BYTES.saturating_sub(self.log_buf.len());
        let n = msg.len().min(free);
        self.log_buf.extend(&msg[..n]);
        n
    }
}

enum LoopbackNode {
    Small(Box<DoraRtosNode<LoopbackLink, SMALL_NODE_MAX_FRAME>>),
    Large(Box<DoraRtosNode<LoopbackLink, LARGE_NODE_MAX_FRAME>>),
}

macro_rules! with_node {
    ($node:expr, $inner:ident => $body:expr) => {
        match $node {
            LoopbackNode::Small($inner) => $body,
            LoopbackNode::Large($inner) => $body,
        }
    };
}

impl LoopbackNode {
    fn new(max_payload: usize, link: LoopbackLink, cfg: WatchdogConfig, use_crc: bool) -> Self {
        if max_payload <= SMALL_NODE_MAX_PAYLOAD {
            Self::Small(Box::new(
                DoraRtosNode::new(link, cfg)
                    .with_crc(use_crc)
                    .with_require_crc(use_crc),
            ))
        } else {
            Self::Large(Box::new(
                DoraRtosNode::new(link, cfg)
                    .with_crc(use_crc)
                    .with_require_crc(use_crc),
            ))
        }
    }

    fn set_rtos_metrics(&mut self, rtos_ticks: u64, tick_jitter_max_ns: u32) {
        with_node!(self, n => n.set_rtos_metrics(rtos_ticks, tick_jitter_max_ns))
    }

    fn tick(&mut self, now_ns: u64) -> bool {
        with_node!(self, n => n.tick(now_ns))
    }

    fn poll_input(&mut self, now_ns: u64, payload_out: &mut [u8]) -> Option<UserInput> {
        with_node!(self, n => n.poll_input(now_ns, payload_out))
    }

    fn send_output(&mut self, port_id: u16, payload: &[u8], now_ns: u64) -> bool {
        with_node!(self, n => n.send_output(port_id, payload, now_ns))
    }

    fn log(&mut self, msg: &[u8]) {
        with_node!(self, n => n.log(msg))
    }

    fn state(&self) -> LinkState {
        with_node!(self, n => n.watchdog().state())
    }

    fn is_latched(&self) -> bool {
        with_node!(self, n => n.watchdog().is_latched())
    }

    fn snapshot(&self) -> DoraRtosStateSnapshot {
        with_node!(self, n => n.snapshot())
    }

    fn link(&self) -> &LoopbackLink {
        with_node!(self, n => n.link())
    }

    fn link_mut(&mut self) -> &mut LoopbackLink {
        with_node!(self, n => n.link_mut())
    }
}

/// In-memory loopback transport running a real [`dora_node_rtos::node::DoraRtosNode`].
pub struct LoopbackTransport {
    node: LoopbackNode,
    echo_port_map: HashMap<u16, u16>,
    max_frame_bytes: usize,
    payload_scratch: Vec<u8>,
    start: Instant,
    prev_state: LinkState,
}

impl LoopbackTransport {
    /// Creates an in-memory simulated RTOS peer echoing mapped input `port_id`s to output `port_id`s.
    pub fn new(
        max_payload: usize,
        safety_cfg: &SafetyConfig,
        echo_port_map: impl IntoIterator<Item = (u16, u16)>,
    ) -> Self {
        let clamped_payload = max_payload.clamp(1, usize::from(u16::MAX));
        let wdg_cfg = WatchdogConfig {
            timeout_ms: safety_cfg.watchdog_timeout_ms,
            stale_cmd_ms: safety_cfg.stale_cmd_ms,
            recovery_frames: safety_cfg.recovery_frames.max(1),
            heartbeat_refreshes_watchdog: safety_cfg.heartbeat_refreshes_watchdog,
        };
        let mut node = LoopbackNode::new(
            clamped_payload,
            LoopbackLink::default(),
            wdg_cfg,
            safety_cfg.crc,
        );
        node.log(b"dora-node-rtos loopback ready\n");

        Self {
            node,
            echo_port_map: echo_port_map.into_iter().collect(),
            max_frame_bytes: clamped_payload + FRAME_HEADER_LEN + CRC_LEN,
            payload_scratch: vec![0u8; clamped_payload],
            start: Instant::now(),
            prev_state: LinkState::Init,
        }
    }

    /// Returns recent host->RTOS frame headers observed by this loopback peer.
    pub fn recorded_host_headers(&self) -> Vec<FrameHeader> {
        self.node.link().host_headers.iter().copied().collect()
    }

    /// Returns a current snapshot of the embedded simulated RTOS node.
    pub fn snapshot(&self) -> DoraRtosStateSnapshot {
        self.node.snapshot()
    }

    fn now_ns(&self) -> u64 {
        let ns = self.start.elapsed().as_nanos();
        u64::try_from(ns).unwrap_or(u64::MAX)
    }

    fn step(&mut self) {
        let now_ns = self.now_ns();
        let rtos_ticks = now_ns / 1_000_000;
        self.node.set_rtos_metrics(rtos_ticks, 0);

        if self.node.tick(now_ns) {
            self.node.log(b"WATCHDOG_SAFE_STOP tripped\n");
        }

        while let Some(input) = self.node.poll_input(now_ns, &mut self.payload_scratch) {
            if let Some(&out_port) = self.echo_port_map.get(&input.port_id) {
                let _ = self.node.send_output(
                    out_port,
                    &self.payload_scratch[..input.payload_len],
                    now_ns,
                );
            }
        }

        let cur_state = self.node.state();
        if cur_state != self.prev_state {
            match cur_state {
                LinkState::Online
                    if matches!(
                        self.prev_state,
                        LinkState::WatchdogSafeStop | LinkState::Recovering
                    ) =>
                {
                    self.node.log(b"link recovered ONLINE\n");
                }
                LinkState::WatchdogSafeStop if self.node.is_latched() => {
                    self.node.log(b"explicit PORT_SAFE_STOP latched\n");
                }
                _ => {}
            }
            self.prev_state = cur_state;
        }
    }
}

impl RtosTransport for LoopbackTransport {
    fn send_raw(&mut self, frame: &[u8]) -> Result<(), RecvError> {
        if frame.len() > self.max_frame_bytes {
            return Err(RecvError::Transient(format!(
                "frame length {} exceeds loopback max_frame_bytes {}",
                frame.len(),
                self.max_frame_bytes
            )));
        }

        let link = self.node.link_mut();
        if frame.len() >= FRAME_HEADER_LEN
            && let Ok(hdr_bytes) = <[u8; FRAME_HEADER_LEN]>::try_from(&frame[..FRAME_HEADER_LEN])
        {
            if link.host_headers.len() >= MAX_HOST_HEADER_HISTORY {
                link.host_headers.pop_front();
            }
            link.host_headers
                .push_back(FrameHeader::from_le_bytes(hdr_bytes));
        }
        link.rx_queue.push_back(frame.to_vec());
        self.step();
        Ok(())
    }

    fn try_recv_raw(&mut self, out: &mut [u8]) -> Result<usize, RecvError> {
        self.step();
        let Some(front) = self.node.link_mut().tx_queue.pop_front() else {
            return Err(RecvError::Empty);
        };
        if front.len() > out.len() {
            return Err(RecvError::Transient(format!(
                "loopback rx frame length {} exceeds output buffer {}",
                front.len(),
                out.len()
            )));
        }
        out[..front.len()].copy_from_slice(&front);
        Ok(front.len())
    }

    fn drain_logs(&mut self, out: &mut [u8]) -> usize {
        self.step();
        if out.is_empty() {
            return 0;
        }
        let log_buf = &mut self.node.link_mut().log_buf;
        let to_read = out.len().min(log_buf.len());
        for dst in &mut out[..to_read] {
            if let Some(b) = log_buf.pop_front() {
                *dst = b;
            }
        }
        to_read
    }

    fn poll_peer_meta(&mut self) -> PeerMeta {
        self.step();
        PeerMeta {
            peer_online: true,
            rtos_boot_epoch: 1,
            banner: "dora-node-rtos-loopback".to_string(),
            tick_jitter_max_ns: 0,
            rtos_ticks: self.now_ns() / 1_000_000,
        }
    }

    fn max_frame_bytes(&self) -> usize {
        self.max_frame_bytes
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use dora_node_rtos::watchdog::DoraRtosStateSnapshot;
    use dora_node_rtos::wire::{
        FLAG_HAS_CRC, FrameHeader, PORT_STATE_REQ, PORT_STATE_RSP, PORT_USER_BASE, decode_frame,
        encode_frame,
    };

    #[test]
    fn loopback_exercises_wire_crc_watchdog_echo_and_logs() {
        let safety = SafetyConfig::default();
        let mut tp = LoopbackTransport::new(1024, &safety, [(PORT_USER_BASE, PORT_USER_BASE + 1)]);
        assert_eq!(tp.max_frame_bytes(), 1024 + 26);

        let meta = tp.poll_peer_meta();
        assert!(meta.peer_online);
        assert_eq!(meta.rtos_boot_epoch, 1);

        // Drain initial boot log message written by simulated RTOS peer.
        let mut log_buf = [0u8; 512];
        let log_n = tp.drain_logs(&mut log_buf);
        assert!(log_n > 0);

        // Send valid user frame and expect echo on mapped output port.
        let mut frame = [0u8; 64];
        let hdr = FrameHeader::new(PORT_USER_BASE, 1, 0, FLAG_HAS_CRC, 1_000_000);
        let n = encode_frame(&hdr, &[1, 2, 3, 4], &mut frame).expect("encode");
        tp.send_raw(&frame[..n]).expect("send valid");

        let mut rx = [0u8; 128];
        let rx_n = tp.try_recv_raw(&mut rx).expect("recv echo");
        let (rx_hdr, rx_payload) = decode_frame(&rx[..rx_n]).expect("decode echo");
        assert_eq!(rx_hdr.port_id, PORT_USER_BASE + 1);
        assert_eq!(rx_payload, &[1, 2, 3, 4]);

        // Inject corrupted CRC frame; must increment bad_crc_frames and not echo.
        let mut bad = frame;
        bad[n - 1] ^= 0x55;
        tp.send_raw(&bad[..n]).expect("send bad crc");
        assert_eq!(tp.try_recv_raw(&mut rx), Err(RecvError::Empty));

        // Request state snapshot and verify bad_crc_frames == 1.
        let req_hdr = FrameHeader::new(PORT_STATE_REQ, 2, 0, FLAG_HAS_CRC, 2_000_000);
        let req_n = encode_frame(&req_hdr, &[], &mut frame).expect("encode req");
        tp.send_raw(&frame[..req_n]).expect("send req");

        let rsp_n = tp.try_recv_raw(&mut rx).expect("recv state rsp");
        let (rsp_hdr, rsp_payload) = decode_frame(&rx[..rsp_n]).expect("decode rsp");
        assert_eq!(rsp_hdr.port_id, PORT_STATE_RSP);
        let snap = DoraRtosStateSnapshot::decode(rsp_payload).expect("decode snapshot");
        assert_eq!(snap.bad_crc_frames, 1);
        assert_eq!(snap.valid_frames, 2); // 1 user + 1 state_req
    }
}
